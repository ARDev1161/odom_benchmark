"""Evaluate tangential velocity of Go2 foot material points at Gazebo floor contacts."""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
from xml.etree import ElementTree as ET

LEGS = ("lf", "rf", "lh", "rh")
WINDOWS = (("prewalk", 1., 2.), ("entry", 2., 3.5), ("left", 3.5, 6.),
           ("right", 6., 8.5), ("exit", 8.5, 9.), ("postwalk", 9., 10.))


def material_speed(origin, linear, angular, point, normal):
    if not all(len(v) == 3 and all(math.isfinite(x) for x in v)
               for v in (origin, linear, angular, point, normal)):
        return None
    n = math.hypot(*normal)
    if not .9 <= n <= 1.1 or abs(normal[2]/n) < .99:
        return None
    nx, ny, nz = (v/n for v in normal)
    x, y, z = (p-o for p,o in zip(point, origin))
    wx, wy, wz = angular
    vx = linear[0] + wy*z-wz*y
    vy = linear[1] + wz*x-wx*z
    vz = linear[2] + wx*y-wy*x
    dot = vx*nx + vy*ny + vz*nz
    return math.hypot(vx-dot*nx, vy-dot*ny, vz-dot*nz)


def distribution(values):
    if not values:
        return None
    vals = sorted(values)
    return {name: vals[max(0,math.ceil(q*len(vals))-1)]
            for name,q in (("p50",.50),("p95",.95),("max",1.))}


def score(rows, start, windows=WINDOWS):
    fields = ("recorded_ticks","observed_contact_ticks","valid_contact_ticks","ambiguous_contact_ticks",
              "no_floor_report_ticks","unavailable_ticks","multi_point_ticks","persistent_contact_ticks",
              "persistent_ticks_above_0_05_m_s")
    counts = {(name, leg): Counter() for name, _, _ in windows for leg in LEGS}
    speeds = {key: [] for key in counts}
    previous = {}
    for r in rows:
        leg, t, tick, dt = (r[k] for k in ("leg","stamp_ns","tick","dt_ns"))
        if leg not in LEGS or dt <= 0:
            raise ValueError("invalid foot/physics step")
        old_tick, old_t, old_valid = previous.get(leg, (-1,-1,False))
        if tick <= old_tick or t <= old_t:
            raise ValueError("foot tick or stamp not strictly increasing")
        phase = next((name for name,a,b in windows if start+int(a*1e9) <= t < start+int(b*1e9)), None)
        c = counts[(phase,leg)] if phase else Counter()
        c["recorded_ticks"] += 1
        valid = False
        state = r["state"]
        if state in ("contact", "contact_no_twist"):
            c["observed_contact_ticks"] += 1
            points = r["points"]
            c["multi_point_ticks"] += len(points)>1
            v = [material_speed(r["origin"],r["linear"],r["angular"],p,n)
                 for p,n in points] if state == "contact" else []
            valid = bool(v) and all(s is not None for s in v)
            if not valid:
                c["ambiguous_contact_ticks"] += 1
            else:
                c["valid_contact_ticks"] += 1
                if old_valid and old_tick+1 == tick and t-old_t == dt:
                    c["persistent_contact_ticks"] += 1
                    c["persistent_ticks_above_0_05_m_s"] += max(v) > .05
                    if phase:
                        speeds[phase,leg].append(max(v))
        elif state == "no_floor_report":
            c["no_floor_report_ticks"] += 1
        elif state == "unavailable":
            c["unavailable_ticks"] += 1
        else:
            raise ValueError(f"unknown observation state {state}")
        previous[leg] = tick, t, valid
    return {phase: {leg: dict(
        {name: counts[phase,leg][name] for name in fields},
        valid_fraction_of_observed=(counts[phase,leg]["valid_contact_ticks"] /
            counts[phase,leg]["observed_contact_ticks"]) if counts[phase,leg]["observed_contact_ticks"] else None,
        persistent_speed_m_s=distribution(speeds[phase,leg]))
        for leg in LEGS} for phase,_,_ in windows}


def instrument(model, world, mapping, output):
    parsed = ET.parse(model)
    script = parsed.getroot().find("model")
    scene = ET.parse(world).getroot().find("world[@name='default']")
    ground = scene.find("model[@name='ground_plane']")
    link = ground.find("link[@name='link']")
    floor = link.find("collision[@name='collision']")
    if (ground.findtext("static","").strip().lower() not in ("true","1") or
            floor.find("geometry/plane") is None or
            tuple(map(float, floor.findtext("geometry/plane/normal","0 0 1").split())) != (0.,0.,1.) or
            any(any(float(x) != 0. for x in e.findtext("pose","0 0 0 0 0 0").split())
                for e in (ground, link, floor))):
        raise ValueError("expected a stationary world-aligned named floor plane")
    plugin_file = Path(os.environ["GO2_SLIP_PLUGIN"]).resolve(strict=True)
    plugin = ET.SubElement(script, "plugin", name="m11::Go2MaterialSlip", filename=str(plugin_file))
    ET.SubElement(plugin,"output").text = str(output.resolve())
    for leg in LEGS:
        for name in ("link","collision"):
            ET.SubElement(plugin,f"{leg}_{name}").text = mapping[leg][name]
    parsed.write(model, encoding="unicode")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--instrument", action="store_true")
    args = parser.parse_args()
    d = args.directory
    if args.instrument:
        instrument(d/"go2-contact.sdf",d/"headless.sdf",
                   json.loads((d/"contact_mapping.json").read_text()),d/"material_samples.jsonl")
        return
    capture = json.loads((d/"summary.json").read_text())
    surface = json.loads((d/"surface.json").read_text())
    with (d/"material_samples.jsonl").open() as f:
        phases = score((json.loads(l) for l in f), capture["capture_start_stamp_ns"])
    report = dict(surface=surface, upright=capture["figure_s"], estimator_input=False,
                  exact_post_update_joins=True, floor_at_rest=True,
                  statistic="max material-point tangent speed per foot/tick; positive contacts on immediately consecutive physics ticks",
                  reference_threshold_m_s=.05, phases=phases)
    (d/"material_slip.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print("GO2_MATERIAL_SLIP",json.dumps(report,allow_nan=False),flush=True)
    for phase in ("left","right"):
        if any(r["persistent_contact_ticks"] < 20 or
               r["valid_fraction_of_observed"] < .90 for r in phases[phase].values()):
            raise ValueError(f"{phase}: inadequate exact contact kinematics for one or more feet")


if __name__ == "__main__":
    main()
