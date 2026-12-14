"""Evaluator only: classify baseline-admitted timestamps, no estimator change."""
from collections import Counter
import json
from pathlib import Path
import sys

from passive_range import (
    MOUNTS, PROFILES, RATE_NS, WHEEL_NS, dot, geometry, label_contact,
    projected_position, ray_axis, rotate, wheel_dwell,
)


def load(dir_path, name):
    with (dir_path / (name + ".jsonl")).open() as f:
        return [json.loads(line) for line in f]


def collect(root):
    output = {}
    for case in ("nominal", "slip"):
        for profile in ("holdout_flat", "holdout_raised"):
            path = root / (case + "-" + profile)
            wheels = load(path, "wheel_kinematics")
            contacts = load(path, "wheel_support_eval")
            truth = load(path, "truth")
            compared = {d["stamp_ns"]:d for d in load(path, "range_comparison")}
            assert len(wheels)==len(contacts)==len(truth)==6000
            assert all(w["stamp_ns"] == c["stamp_ns"] == t["stamp_ns"] == i*WHEEL_NS
                       for i,(w,c,t) in enumerate(zip(wheels, contacts, truth, strict=True)))
            phase = PROFILES[profile][2]
            n,_ = geometry(profile)
            groups = {}
            for lo, hi in ((3500,4000),(4000,4250),(4250,5000)):
                totals = {label: Counter({k:0 for k in
                          ("no_pair","no_wheel_pair","flag","not_flagged")})
                          for label in ("both_slipping","both_low_slip","other")}
                example = []
                for i in range(lo*1_000_000//WHEEL_NS,hi*1_000_000//WHEEL_NS):
                    if not wheel_dwell(wheels,i): continue
                    stamp = i*WHEEL_NS
                    d = compared.get(stamp - (stamp-phase)%RATE_NS)
                    label = label_contact(contacts[i])
                    if d is None: verdict = "no_pair"
                    elif d["disagrees"] is None: verdict = "no_wheel_pair"
                    elif d["disagrees"]: verdict = "flag"
                    else: verdict = "not_flagged"
                    totals[label][verdict] += 1
                    if label != "both_low_slip" or verdict == "flag":
                        example.append([stamp,label,verdict])
                groups[f"{lo}:{hi}"] = {"totals": totals, "examples":example}
            start,end = truth[3500//2],truth[5000//2-1]
            suspected_floor = []
            for ray in load(path,"range_observations"):
                stamp = ray["stamp_ns"]
                if not (4250_000_000 <= stamp < 5000_000_000 and stamp in compared):
                    continue
                q = ray["imu_quat_wxyz"]
                xyz = truth[stamp//WHEEL_NS]["position"]
                axis = rotate(q, ray_axis(profile))
                if axis[2] >= 0: continue
                ideal_floor = [-(xyz[2]+rotate(q,mount)[2])/axis[2] for mount in MOUNTS]
                residual = max(abs(a-b) for a,b in zip(ray["range_m"], ideal_floor, strict=True))
                if residual < 1e-9:
                    p = projected_position(q, ray["range_m"], profile)
                    suspected_floor.append(dict(stamp_ns=stamp, floor_distance_residual_m=residual,
                        plane_projection_error_m=p-dot(n,xyz),
                        range_velocity_m_s=compared[stamp]["range_normal_m_s"],
                        baseline_dwell=compared[stamp]["baseline_dwell"]))
            output[case+"/"+profile] = {
                "accepted_endpoint_consistent_with_floor": suspected_floor,
                "projected_displacement_m": dot(n, [b-a for a,b in zip(start["position"],end["position"],strict=True)]),
                "audit": groups,
                "range_score":json.loads((path/"range_score.json").read_text()),
                "nominal_motion":json.loads((path/"summary.json").read_text())["forward_distance_m"],
            }
    return output


if __name__ == "__main__":
    print(json.dumps(collect(Path(sys.argv[1])), indent=2, sort_keys=True, allow_nan=False))
