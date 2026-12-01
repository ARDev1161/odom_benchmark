"""Replay candidate using recorded wheel states and generated controller parameters.
No truth, controller odometry, commands or fitted-to-truth geometry.
Nominal kinematics are not calibrated measurement covariances.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def flatten(node, prefix=""):
    out = {}
    for k, v in node.items():
        key = prefix + str(k)
        if isinstance(v, dict):
            out.update(flatten(v, key + "."))
        else:
            out[key] = v
    return out


def blocks(node, key):
    if isinstance(node, dict):
        for k, v in node.items():
            if str(k).split("/")[-1] == key and isinstance(v, dict):
                yield v
            yield from blocks(v, key)


def positive(p, key, default=None):
    v = p.get(key, default)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
        raise ValueError("invalid geometry: " + key)
    return float(v)


def model(robot, params, names):
    p = flatten(params)
    if p.get("base_frame_id", "base_link") != "base_link":
        raise ValueError("unsupported base frame")
    if robot == "jackal":
        left, right = p.get("left_wheel_names"), p.get("right_wheel_names")
        if not isinstance(left, list) or not isinstance(right, list) or len(left) != 2 or len(right) != 2:
            raise ValueError("expected two independently named wheels per side")
        order = left + right
        radius = positive(p, "wheel_radius")
        lr = radius * positive(p, "left_wheel_radius_multiplier", 1.)
        rr = radius * positive(p, "right_wheel_radius_multiplier", 1.)
        separation = positive(p, "wheel_separation") * positive(p, "wheel_separation_multiplier", 1.)
        geometry = dict(kind="differential", joints=order, left_radius=lr, right_radius=rr,
                        effective_separation=separation, observed_components=["vx", "wz"])
    elif robot == "ridgeback":
        order = []
        for corner in ("front_left", "front_right", "rear_left", "rear_right"):
            k = corner + "_wheel_"
            order.append(p.get(k + "state_joint_name") or p.get(k + "command_joint_name"))
        offset = [p.get("kinematics.base_frame_offset." + k, 0.) for k in ("x", "y", "theta")]
        if any(not isinstance(x, (int, float)) or not math.isfinite(x) or abs(x)>1e-9 for x in offset):
            raise ValueError("nonzero center/base offset requires explicit transform")
        geometry = dict(kind="mecanum", joints=order,
                        radius=positive(p, "kinematics.wheels_radius"),
                        lever=positive(p, "kinematics.sum_of_robot_center_projection_on_X_Y_axis"),
                        observed_components=["vx", "vy", "wz"])
    else:
        raise ValueError("unsupported robot")
    if len(set(order)) != 4 or set(order) != set(names):
        raise ValueError("controller/recorded joint identity mismatch")
    return geometry


def twist(g, values):
    a,b,c,d = (values[n] for n in g["joints"])
    if not all(math.isfinite(x) for x in (a,b,c,d)):
        raise ValueError("nonfinite wheel state")
    if g["kind"] == "differential":
        l = .5*(a+b)*g["left_radius"]
        r = .5*(c+d)*g["right_radius"]
        # No lateral measurement, not a zero-variance nonholonomic constraint.
        return (.5*(l+r), None, (r-l)/g["effective_separation"])
    scale = g["radius"]/4
    return (scale*(a+b+c+d), scale*(-a+b+c-d), scale*(-a+b-c+d)/g["lever"])


def discover(root, inventory, robot, names):
    import yaml
    found = []
    types = set()
    used = []
    expected = ("diff_drive_controller/DiffDriveController" if robot == "jackal"
                else "mecanum_drive_controller/MecanumDriveController")
    for name, digest in inventory["generated_description_hashes"].items():
        path = (root/name).resolve()
        if not path.is_relative_to(root.resolve()) or sha(path) != digest:
            raise ValueError("generated description hash mismatch")
        if path.suffix != ".yaml":
            continue
        doc = yaml.safe_load(path.read_text())
        if not isinstance(doc, dict):
            continue
        for block in blocks(doc, "controller_manager"):
            params = flatten(block.get("ros__parameters", {}))
            value = params.get("platform_velocity_controller.type")
            if value:
                types.add(value)
        for block in blocks(doc, "platform_velocity_controller"):
            if "ros__parameters" not in block:
                continue
            # Any incomplete or unsupported candidate is explicit failure.
            found.append(model(robot, block["ros__parameters"], names))
            used.append(dict(path=name, sha256=digest))
    if types != {expected}:
        raise ValueError("controller type unverified: " + repr(types))
    if not found or any(g != found[0] for g in found):
        raise ValueError("missing or conflicting generated geometry")
    return found[0], used, expected


def run(root, raw, robot, out):
    inv = json.loads((raw/"inventory.json").read_text())
    rec = json.loads((root/"recording.json").read_text())
    if inv.get("robot") != robot or rec.get("robot") != robot or rec.get("pass") is not True:
        raise ValueError("capture identity")
    if inv["raw_capture_hashes"] != rec["file_sha256"]:
        raise ValueError("raw artifact provenance mismatch")
    for name, digest in rec["file_sha256"].items():
        path = (root/name).resolve()
        if not path.is_relative_to(root.resolve()) or sha(path) != digest:
            raise ValueError("original capture hash mismatch")
    source = raw/"wheel_raw.csv"
    if sha(source) != inv["output_hashes"]["wheel_raw.csv"]:
        raise ValueError("wheel export hash mismatch")
    names = sorted(inv["wheel_consistency"]["wheels"])
    g, used, controller = discover(root, inv, robot, names)
    joint_topics = [s for s in inv["sources"].values() if s["kind"] == "joints"]
    if len(joint_topics) != 1 or joint_topics[0]["frame"] != "base_link":
        raise ValueError("joint frame")
    nominal_ns = joint_topics[0]["median_period_ns"]
    if not math.isfinite(nominal_ns) or nominal_ns <= 0:
        raise ValueError("invalid nominal period")
    out.mkdir(parents=True,exist_ok=True)
    previous = None
    gaps = 0
    ambiguous = 0
    count = 0
    squares = [0.,0.,0.]
    max_gap = 0
    with source.open(newline="") as f, (out/"wheel_twist.csv").open("w",newline="") as dst:
        rows = csv.DictReader(f)
        required = {"stamp_ns"} | {n+":"+k for n in names for k in ("rate_rad_s","position_rad")}
        if set(rows.fieldnames or []) != required or len(rows.fieldnames) != len(required):
            raise ValueError("wheel export schema")
        writer = csv.writer(dst,lineterminator="\n")
        writer.writerow(["stamp_ns","vx_m_s","vy_m_s","wz_rad_s","previous_stamp_ns",
                         "interval_valid","interval_vx_m_s","interval_vy_m_s","interval_wz_rad_s"])
        for row in rows:
            t = int(row["stamp_ns"])
            rates = {n:float(row[n+":rate_rad_s"]) for n in names}
            positions = {n:float(row[n+":position_rad"]) for n in names}
            if t <= 0 or not all(math.isfinite(v) for v in positions.values()):
                raise ValueError("invalid stamp/position")
            v = twist(g,rates)
            delta_v = (None,None,None)
            valid = False
            if previous:
                pt, pp, pr = previous
                dt = (t-pt)*1e-9
                if dt <= 0:
                    raise ValueError("nonincreasing wheel time")
                max_gap=max(max_gap,t-pt)
                if t-pt > 3*nominal_ns:
                    gaps += 1
                elif any(max(abs(rates[n]),abs(pr[n]))*dt >= math.pi for n in names):
                    ambiguous += 1
                else:
                    delta_v = twist(g,{n:math.remainder(positions[n]-pp[n],2*math.pi)/dt for n in names})
                    valid = True
            writer.writerow([t,*v,previous[0] if previous else None,int(valid),*delta_v])
            previous=t,positions,rates
            count += 1
            for i,x in enumerate(v):
                if x is not None:
                    squares[i]+=x*x
    if count < 5 or count != joint_topics[0]["samples"]:
        raise ValueError("wheel count mismatch")
    rms=[math.sqrt(x/count) if k in g["observed_components"] else None
         for x,k in zip(squares,("vx","vy","wz"))]
    report=dict(robot=robot,controller=controller,geometry=g,parameter_sources=used,
                wheel_export_sha256=sha(source),source_hashes=inv["raw_capture_hashes"],
                output_sha256=sha(out/"wheel_twist.csv"),samples=count,
                nominal_period_ns=nominal_ns,max_gap_ns=max_gap,interval_gaps=gaps,
                ambiguous_intervals=ambiguous,twist_rms=rms,
                lateral_excitation="not_assessed" if robot=="jackal" else ("present" if rms[1]>.02 else "low"),
                geometry_basis="generated_controller_parameters_not_physical_calibration",
                covariance_status="not_calibrated",replay_ready=False)
    (out/"wheel_kinematics.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("CLEARPATH_WHEEL_KINEMATICS",json.dumps({k:v for k,v in report.items() if k!="source_hashes"}))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for arg in ("recording","raw","output"):
        p.add_argument("--"+arg,type=Path,required=True)
    p.add_argument("--robot",choices=("jackal","ridgeback"),required=True)
    a=p.parse_args()
    run(a.recording,a.raw,a.robot,a.output)
