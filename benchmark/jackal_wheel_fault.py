"""Offline wheel measurement fault holds; ground truth is scorer-only."""
from pathlib import Path
import argparse
import csv
import json
import math
import subprocess

SEC = 10**9


def overlay(source, dest, start, end, mode):
    if start >= end or mode not in {"wheel_gain", "yaw_control"}:
        raise ValueError("invalid fault window or mode")
    n = 0
    with source.open() as src, dest.open("w") as dst:
        dst.write(next(src))
        for line in src:
            fields = line.rstrip("\n").split(",")
            if fields[1:3] == ["wheel", "wheel_twist"] and start <= int(fields[0]) < end:
                idx = 4 if mode == "wheel_gain" else 6
                x = float(fields[idx])
                fields[idx] = repr(x * 1.5 if idx == 4 else x + .30)
                line = ",".join(fields)+"\n"
                n += 1
            dst.write(line)
    return n


def assess(fixture, exe, out):
    from audit_jackal_bounded_fallback import MASK, digest, errors
    from audit_jackal_lateral_support import remove_gap, rows
    from evaluator import validate
    from jackal_turn_windows import from_events
    from jackal_warehouse_input import verify
    from run_clearpath_replay_matrix import aligned_truth

    source = fixture/"events/events.csv"
    verify(source, fixture)
    out.mkdir(parents=True, exist_ok=True)
    captures = {}
    def run(backend, policy, name, events):
        prefix = out/(backend+"-"+policy+"-"+name)
        paths = [Path(str(prefix)+s) for s in (".jsonl",".json")]
        subprocess.run([str(exe.resolve()), str(events), MASK, backend, policy,
                        *map(str, paths)], check=True, stdout=subprocess.DEVNULL)
        return rows(paths[0]), json.loads(paths[1].read_text())

    for section,start,angle in from_events(source):
        end = start+2*SEC
        fault_a, fault_b = start+600_000_000, start+1_400_000_000
        broken = out/(section+".csv")
        trials = {"nominal":source, "drop":broken}
        removed = remove_gap(source, broken, start, end)
        assert removed > 0
        counts = {}
        for name,base,mode in (("gain_drop",broken,"wheel_gain"),
                               ("yaw_drop",broken,"yaw_control"),
                               ("gain_lidar",source,"wheel_gain")):
            trials[name] = dest = out/(section+"-"+name+".csv")
            counts[name] = overlay(base,dest,fault_a,fault_b,mode)
            assert counts[name] > 0
        for backend in ("mherb.ekf","mherb.ukf"):
            group = {}
            for policy in ("ungated","jackal_bounded"):
                group[policy] = {k:run(backend,policy,section+"-"+k,v) for k,v in trials.items()}
                for name, (data, summary) in group[policy].items():
                    base = "nominal" if name=="gain_lidar" else "drop"
                    if name in (base, "nominal"):
                        continue
                    reference = group[policy][base][0]
                    assert [r["stamp_ns"] for r in reference] == [r["stamp_ns"] for r in data]
                    assert [r for r in reference if r["stamp_ns"]<fault_a] == [r for r in data if r["stamp_ns"]<fault_a]
            for k in trials:
                assert group["jackal_bounded"][k][1]["sources"] == group["ungated"][k][1]["sources"]
            captures[section,backend] = start,end,fault_a,fault_b,removed,counts,group

    rec = json.loads((fixture/"recording.json").read_text())
    truth_path = fixture/"truth.jsonl"
    assert digest(truth_path) == rec["file_sha256"]["truth.jsonl"]
    truth = rows(truth_path)
    validate(truth, True)
    cases = []
    for (section,backend),(start,end,fault_a,fault_b,removed,counts,group) in captures.items():
        case = dict(section=section,backend=backend,start_ns=start,removed=removed,changed_wheel_events=counts,policies={})
        for policy,results in group.items():
            ref = aligned_truth(truth,results["nominal"][1]["initial_stamp_ns"])
            case["policies"][policy] = stats = {}
            for name,(data,summary) in results.items():
                assert summary["initial_stamp_ns"]==results["nominal"][1]["initial_stamp_ns"]
                active = [r for r in data if fault_a<=r["stamp_ns"]<fault_b]
                whole = [r for r in data if start<=r["stamp_ns"]<end]
                assert len(whole)==100 and len(active)==40
                recover = next((r["stamp_ns"] for r in data if r["stamp_ns"]>=end and r["valid"] and r["vy_observed"]), None)
                stat = dict(valid_outage=sum(r["valid"] for r in whole),
                            valid_fault=sum(r["valid"] for r in active),
                            modeled_fault=sum(r.get("model_vy",False) for r in active),
                            recovery_ms=(recover-end)/1e6 if recover is not None else None,
                            fault_absolute=errors(data,ref,fault_a,fault_b))
                base = results["nominal" if name in {"nominal","gain_lidar"} else "drop"][0]
                for t0,t1,key in ((fault_a,fault_b,"fault_matched"),(end,end+SEC,"after_matched")):
                    ok = {r["stamp_ns"] for r in data if r["valid"] and t0<=r["stamp_ns"]<t1}
                    common = ok & {r["stamp_ns"] for r in base if r["valid"]}
                    stat[key] = [errors([r for r in d if r["stamp_ns"] in common],ref,t0,t1) for d in (base,data)]
                stats[name] = stat
        cases.append(case)
    (out/"report.json").write_text(json.dumps(dict(events_sha256=digest(source),cases=cases),indent=2,allow_nan=False)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for arg in ("fixture","exe","output"):
        p.add_argument(arg,type=Path)
    a=p.parse_args()
    assess(a.fixture,a.exe,a.output)
