"""Replay benchmark-only Jackal model fallback; Gazebo truth is evaluator-only."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
from jackal_turn_windows import from_events
from jackal_warehouse_input import verify as verify_warehouse
from bisect import bisect_left

from audit_jackal_lateral_support import LIDAR, SOURCE_HASH, remove_gap, require, rows
from evaluator import interpolate, validate, yaw
from run_clearpath_replay_matrix import aligned_truth

MASK = "imu," + LIDAR + ",wheel"
BUDGET = 3_000_000_000
RECORDING_HASH = "8f646e23466159885c9ce4b2857b4a71fd18520707a9c53a549aa94e4deb006b"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def errors(data, truth, start, end):
    timestamps = [r["stamp_ns"] for r in truth]
    squared = [0.] * 3
    n = 0
    for r in data:
        if not (start <= r["stamp_ns"] < end and r["valid"]):
            continue
        target = interpolate(truth, timestamps, r["stamp_ns"], 100_000_000)
        if target is None:
            continue
        dx, dy = [a-b for a, b in zip(r["xyz"][:2], target["xyz"][:2])]
        h = yaw(target["quat_xyzw"])
        dh = math.remainder(yaw(r["quat_xyzw"]) - h, 2*math.pi)
        n += 1
        for i, x in enumerate((math.hypot(dx,dy), -math.sin(h)*dx+math.cos(h)*dy, dh)):
            squared[i] += x*x
    return dict(matched_ticks=n, **{name: math.sqrt(x/n) if n else None for name,x in
                zip(("position_rmse_m", "lateral_rmse_m", "yaw_rmse_rad"), squared)})


def audit(source, recording, exe, out, office=False, warehouse=False):
    rec = recording/"recording.json"
    if warehouse:
        verify_warehouse(source, recording)
        selected = from_events(source)
    elif office:
        metadata = json.loads(source.with_name("events.json").read_text())
        require(metadata["robot"] == "jackal" and metadata["seed"] == 2, "wrong office fixture")
        require(metadata["events_sha256"] == digest(source), "office events provenance")
        require(metadata["recording_sha256"] == digest(rec) ==
                "a06027c04569f20292eba15c2cfe6c8cfd412dee65df466668d9258988c9f631",
                "office recording provenance")
        selected = from_events(source)
    else:
        require(digest(source) == SOURCE_HASH, "wrong sensor events")
        require(digest(rec) == RECORDING_HASH, "wrong recording")
    turn_holdout = office or warehouse
    path = recording/"truth.jsonl"
    require(digest(path) == json.loads(rec.read_text())["file_sha256"]["truth.jsonl"], "wrong truth")
    truth = rows(path)
    validate(truth, True)
    out.mkdir(parents=True, exist_ok=True)

    def run(backend, name, events, enabled, mask=MASK):
        timeline, summary = [out/(backend+"-"+name+extension) for extension in (".jsonl",".json")]
        subprocess.run([str(exe.resolve()), str(events), mask, backend,
                        "jackal_bounded" if enabled else "ungated",
                        str(timeline), str(summary)], check=True)
        return rows(timeline), json.loads(summary.read_text())

    cases = []
    for backend in ("mherb.ekf", "mherb.ukf"):
        nominal, baseline = run(backend, "nominal", source, False)
        paired_nominal, bs = run(backend, "nominal-opt-in", source, True)
        require(baseline["sources"] == bs["sources"], "nominal sensor admission changed")
        require(len(nominal) == len(paired_nominal) and (turn_holdout or len(nominal) == 15625), "wrong clock grid")
        for a, b in zip(nominal, paired_nominal):
            if not turn_holdout:
                require(not b.get("model_vy"), "nominal prior unexpectedly active")
                require(all(a[k] == b[k] for k in a), "nominal estimate changed")
        wheels, _ = run(backend, "wheel-gyro", source, True, "imu,wheel")
        require(all(not r["valid"] and not r["model_vy"] and not r["vy_observed"] for r in wheels),
                "unarmed startup fabricated support")
        reference = aligned_truth(truth, baseline["initial_stamp_ns"])
        clock = [r["stamp_ns"] for r in nominal]
        windows = [(section, start, 2, angle) for section,start,angle in selected] if turn_holdout else [
            (f"p{pct}", clock[len(clock)*pct//100], length, None)
            for pct,length in ((25,2),(50,2),(75,2),(50,5))]
        for section, begin, length, angle in windows:
            end = begin + length*1_000_000_000
            name = f"{section}-{length}s"
            masked = out/(name+".csv")
            removed = remove_gap(source, masked, begin, end)
            require(removed > 0, "no LiDAR events in blackout")
            strict, st = run(backend, name+"-strict", masked, False)
            candidate, ct = run(backend, name+"-bounded", masked, True)
            require(st["sources"] == ct["sources"], "physical admission changed")
            require(st["initial_stamp_ns"] == ct["initial_stamp_ns"] == baseline["initial_stamp_ns"], "gauge changed")
            require([r["stamp_ns"] for r in strict] == [r["stamp_ns"] for r in candidate] == clock, "changed clock")
            require(all(a["vy_observed"] == b["vy_observed"] for a,b in zip(strict,candidate)), "physical vy changed")
            require(all(not r["trajectory_gap"] for r in candidate), "unexpected trajectory gap")
            first = bisect_left(clock, begin)
            if turn_holdout:
                require(candidate[:first] == paired_nominal[:first], "masked run changed before blackout")
            else:
                require(all(not r["model_vy"] for r in candidate[:first]), "armed before physical blackout")
            modeled = [r for r in candidate[first:] if r["model_vy"] and
                       (not turn_holdout or r["stamp_ns"] < end or not r["vy_observed"] and
                        r["stamp_ns"] < end+500_000_000)]
            require(turn_holdout or bool(modeled), "fallback did not exercise model on blackout")
            for r in modeled:
                require(r["valid"] and not r["vy_observed"] and
                        .01 <= r["lateral_variance"] <= .06 and
                        r["lateral_output_variance"] >= r["lateral_variance"],
                        "invalid labelled prior or covariance")
            begin_model = modeled[0]["stamp_ns"] if modeled else begin
            last_model = modeled[-1]["stamp_ns"] if modeled else begin
            require(last_model - begin_model < BUDGET, "model exceeded published duration budget")
            recover = next((r["stamp_ns"] for r in candidate if r["stamp_ns"] >= end and r["vy_observed"] and r["valid"]), None)
            if not turn_holdout:
                require(recover is not None and recover-end <= 500_000_000 and last_model < recover, "physical recovery missing")
            if length == 5:
                tail = [r for r in candidate if begin_model+BUDGET <= r["stamp_ns"] < end]
                require(tail and all(not r["valid"] and not r["model_vy"] for r in tail),
                        "long outage did not expire")
            shared_clock = {a["stamp_ns"] for a,b in zip(strict,candidate) if a["valid"] and b["valid"]}
            shared = lambda data: [r for r in data if r["stamp_ns"] in shared_clock]
            modeled_clock = {r["stamp_ns"] for r in modeled}
            nominal_model_clock = [r for r in nominal if r["stamp_ns"] in modeled_clock]
            cases.append(dict(backend=backend, location_pct=None if turn_holdout else int(section[1:]), blackout_s=length,
                              section=section, start_ns=begin, measured_gyro_turn_rad=angle,
                              nominal_model_ticks=sum(r["model_vy"] for r in paired_nominal[first:bisect_left(clock,end)]),
                              nominal_valid_ticks=sum(r["valid"] for r in nominal[first:bisect_left(clock,end)]),
                              lidar_removed=removed, model_ticks=len(modeled),
                              first_model_ms=(begin_model-begin)/1e6,
                              model_span_ms=(last_model-begin_model)/1e6,
                              recover_ms=(recover-end)/1e6 if recover is not None else None,
                              maximum_prior_variance=max((r["lateral_variance"] for r in modeled), default=None),
                              masked_strict_valid_ticks=sum(r["valid"] for r in strict[first:bisect_left(clock,end)]),
                              masked_bounded_valid_ticks=sum(r["valid"] for r in candidate[first:bisect_left(clock,end)]),
                              common_valid_strict=errors(shared(strict),reference,begin,end+3_000_000_000),
                              common_valid_bounded=errors(shared(candidate),reference,begin,end+3_000_000_000),
                              model_only_bounded=errors(modeled,reference,begin_model,recover if recover is not None else end+500_000_000),
                              same_stamps_unmasked_nominal=errors(nominal_model_clock,reference,begin_model,recover if recover is not None else end+500_000_000)))
    report = dict(scope="exact libodom core; benchmark adapter only; no traction or navigation claim",
                  events_sha256=digest(source), recording_sha256=digest(rec), cases=cases)
    (out/"jackal-bounded-fallback.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print("JACKAL_BOUNDED_FALLBACK", json.dumps(report, allow_nan=False))


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for x in ("source","recording","exe","output"):
        p.add_argument(x,type=Path)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--office", action="store_true")
    mode.add_argument("--warehouse", action="store_true")
    a=p.parse_args()
    audit(a.source,a.recording,a.exe,a.output,a.office,a.warehouse)
