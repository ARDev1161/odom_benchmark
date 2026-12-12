"""Evaluator-only handoff audit on the Jackal office fallback replay."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics

from audit_jackal_bounded_fallback import errors
from jackal_warehouse_input import PIN
from run_clearpath_replay_matrix import aligned_truth

TICK_NS = 20_000_000
WINDOWS = (50, 150)
MAX_RETURN_NS = 500_000_000
MAX_EXCESS_STEP_M = 0.001  # Pilot guard, not a hardware acceptance limit.


def require(condition, message):
    if not condition:
        raise ValueError(message)


def xy(a, b):
    return math.dist(a["xyz"][:2], b["xyz"][:2])


def check_handoff(end_ns, strict, bounded, nominal):
    grid = [r["stamp_ns"] for r in bounded]
    require(grid == [r["stamp_ns"] for r in strict] == [r["stamp_ns"] for r in nominal],
            "different replay clocks")
    require(all(a < b for a,b in zip(grid, grid[1:])), "unordered clock ticks")
    require(not any(r["vy_observed"] and r["model_vy"] for r in bounded), "dual lateral sources")
    require(all(a["vy_observed"] == b["vy_observed"] for a,b in zip(strict, bounded)),
            "physical source availability differs")
    idx = next((i for i,r in enumerate(bounded)
                if grid[i] >= end_ns and r["vy_observed"] and r["valid"]), None)
    require(idx is not None and idx > 0 and grid[idx]-end_ns <= MAX_RETURN_NS,
            "physical recovery missing or late")
    require(bounded[idx-1]["valid"] and bounded[idx-1]["model_vy"] and
            not bounded[idx-1]["trajectory_gap"], "missing adjacent valid modeled handoff")
    require(nominal[idx-1]["valid"] and nominal[idx]["valid"], "nominal handoff baseline invalid")
    step = xy(bounded[idx], bounded[idx-1])
    nominal_step = xy(nominal[idx], nominal[idx-1])
    require(math.isfinite(step) and math.isfinite(nominal_step) and
            step <= nominal_step + MAX_EXCESS_STEP_M, "excess transition increment")
    cohort = list(zip(strict[idx:idx+max(WINDOWS)], bounded[idx:idx+max(WINDOWS)],
                      nominal[idx:idx+max(WINDOWS)]))
    require(len(cohort) == max(WINDOWS), "truncated recovery")
    stamps = grid[idx-1:idx+max(WINDOWS)]
    require(all(b-a == TICK_NS for a,b in zip(stamps, stamps[1:])),
            "nonconsecutive handoff/recovery ticks")
    require(all(s["valid"] and b["valid"] and n["valid"] and b["vy_observed"]
                and not b["model_vy"] and not b["trajectory_gap"] for s,b,n in cohort),
            "post-return dropout, fallback reentry, or unmatched comparator")
    return grid[idx], [cohort[:n] for n in WINDOWS], step, nominal_step


def rows(path):
    with path.open() as f:
        return list(map(json.loads, f))


def audit(results, recording, warehouse=False):
    report = json.loads((results/"jackal-bounded-fallback.json").read_text())
    truth_path = recording/"truth.jsonl"
    rec = (recording/"recording.json").read_bytes()
    expected = PIN.recording if warehouse else "a06027c04569f20292eba15c2cfe6c8cfd412dee65df466668d9258988c9f631"
    require(hashlib.sha256(rec).hexdigest() == report["recording_sha256"] == expected,
            "wrong recording provenance")
    require(hashlib.sha256(truth_path.read_bytes()).hexdigest() ==
            json.loads(rec)["file_sha256"]["truth.jsonl"], "truth digest mismatch")
    truth = rows(truth_path)
    output = []
    seen = set()
    for case in report["cases"]:
        backend, section = case["backend"], case["section"]
        require(backend in ("mherb.ekf", "mherb.ukf") and section in ("left", "right", "straight")
                and case["blackout_s"] == 2 and (backend, section) not in seen, "unexpected office case")
        seen.add((backend, section))
        prefix = f"{backend}-{section}-2s"
        strict, bounded, nominal = [rows(results/(name+".jsonl")) for name in
                                    (prefix+"-strict", prefix+"-bounded", backend+"-nominal-opt-in")]
        stamps = [json.loads((results/(name+".json")).read_text())["initial_stamp_ns"]
                  for name in (prefix+"-strict", prefix+"-bounded", backend+"-nominal-opt-in")]
        require(stamps[0] and len(set(stamps)) == 1, "different estimator origins")
        reference = aligned_truth(truth, stamps[0])
        end = case["start_ns"] + 2_000_000_000
        try:
            at, cohorts, step, nominal_step = check_handoff(end, strict, bounded, nominal)
        except ValueError as exc:
            if not warehouse:
                raise
            output.append(dict(backend=backend, section=section, handoff_pass=False,
                               reason=str(exc), recover_ms=case["recover_ms"]))
            continue
        windows = []
        for cohort in cohorts:
            gt = {profile: errors([pair[i] for pair in cohort], reference, at, at+len(cohort)*TICK_NS)
                  for i,profile in enumerate(("strict", "bounded", "nominal_opt_in"))}
            require(all(v["matched_ticks"] == len(cohort) for v in gt.values()),
                    "incomplete evaluator truth for common ticks")
            versus_nominal = {profile: math.sqrt(statistics.fmean(xy(p[i],p[2])**2 for p in cohort))
                              for i,profile in enumerate(("strict", "bounded"))}
            windows.append(dict(ticks=len(cohort), gt=gt, xy_rmse_to_unmasked_estimator_m=versus_nominal))
        case_result = dict(backend=backend, section=section, recover_ms=(at-end)/1e6,
                           handoff_step_m=step, nominal_step_m=nominal_step, windows=windows)
        if warehouse:
            case_result["handoff_pass"] = True
        output.append(case_result)
    require(len(seen) == 6, "missing office cases")
    site = "warehouse/serpentine" if warehouse else "office"
    return dict(scope=f"Jackal simulated {site}; evaluator only; fixed initial gauge", cases=output)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("results", type=Path)
    p.add_argument("recording", type=Path)
    p.add_argument("--warehouse", action="store_true")
    a = p.parse_args()
    report = audit(a.results, a.recording, a.warehouse)
    print(json.dumps(report, indent=2, allow_nan=False))
