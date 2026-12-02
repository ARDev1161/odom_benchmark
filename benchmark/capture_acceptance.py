"""Audit immutable nominal capture artifacts against the route-aware plan.
Capture acceptance only: no replay, calibration, or estimator accuracy claim.
Run on extracted artifact directories, never on estimator input.
"""
import argparse
import hashlib
import json
import re
from pathlib import Path
from matrix import stable_id
from route_matrix import build
from routes import catalog
from capture_profile import evidence


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def read(path):
    return json.loads(path.read_text())


def audit_capture(root, expected, catalog_hash):
    p = read(root / "capture-provenance.json")
    m = read(root / "recording.json")
    require(p.get("schema") == 1, "unsupported provenance schema")
    key = tuple(p.get(k) for k in ("robot", "profile", "world", "route", "seed"))
    require(key in expected, "unexpected capture cell")
    cell = expected[key]
    require(type(p["seed"]) is int, "noninteger seed")
    require(p.get("route_revision") == cell["route_revision"], "route revision mismatch")
    require(p.get("route_catalog_sha256") == catalog_hash, "route catalog mismatch")
    require(re.fullmatch(r"[0-9a-f]{40}", p.get("source_commit") or ""), "source commit missing")
    for field in ("github_run_id", "github_run_attempt"):
        require(re.fullmatch(r"[1-9][0-9]*", str(p.get(field))), "missing " + field)
    require(m.get("pass") is True, "recording did not pass")
    require(p.get("recording_report_sha256") == sha(root / "recording.json"), "recording report hash mismatch")
    hashes = m.get("file_sha256")
    require(isinstance(hashes, dict) and hashes == p.get("recorded_file_sha256"), "hash inventory mismatch")
    require("truth.jsonl" in hashes and "sensors/metadata.yaml" in hashes and
            any(k.startswith("sensors/") and k.endswith(".mcap") for k in hashes), "missing capture files")
    # An additional untracked MCAP must not silently enter a replay.
    actual = {str(f.relative_to(root)) for f in (root / "sensors").rglob("*")
              if f.is_file() and (f.suffix == ".mcap" or f.name == "metadata.yaml")}
    require(actual == {k for k in hashes if k.startswith("sensors/") and
                       (k.endswith(".mcap") or k.endswith("/metadata.yaml"))}, "bag inventory mismatch")
    for name, digest in hashes.items():
        f = (root / name).resolve()
        require(f.is_relative_to(root.resolve()) and f.is_file(), "missing or escaping capture file")
        require(sha(f) == digest, "capture hash mismatch: " + name)
    robot, profile, world, route, seed = key
    profile_hashes=evidence(root,m,robot,profile,world)
    require(profile_hashes==p.get("profile_file_sha256",{}),"profile fixture hash mismatch")
    if robot == "x500":
        flight = m.get("flight", {})
        require(flight.get("success") is True and
                all(flight.get(k) == v for k, v in (("world", world), ("route", route), ("seed", seed))),
                "flight identity or completion mismatch")
        require(m.get("transport", {}).get("continuous_imu_pass") is True, "X500 IMU continuity")
        require(m.get("route_metrics", {}).get("pass_route") is True, "X500 route metrics")
        route_report = root / "route-metrics.json"
        require(read(route_report) == m["route_metrics"], "flight metrics mismatch")
    else:
        require(m.get("seed") == seed and m.get("route_mode") is True and
                m.get("completed") is True, "ground capture identity or completion mismatch")
        if robot != "turtlebot3":
            require(m.get("robot") == robot, "Clearpath robot mismatch")
        route_report = root / "route-result.json"
        rr = read(route_report)
        require(rr.get("success") is True and rr.get("world") == world and rr.get("route") == route,
                "ground route identity or completion mismatch")
    # Keep source and recording identity separately; never equate a planned cell
    # with an immutable measured artifact.
    return dict(dataset_id=cell["dataset_id"], capture_id=stable_id(p),
                robot=robot, profile=key[1], world=world, route=route, seed=seed,
                route_revision=cell["route_revision"], source_commit=p["source_commit"],
                github_run_id=str(p["github_run_id"]), github_run_attempt=str(p["github_run_attempt"]),
                provenance_sha256=sha(root / "capture-provenance.json"),
                recording_report_sha256=p["recording_report_sha256"],
                route_report_sha256=sha(route_report), file_sha256=hashes,
                profile_file_sha256=profile_hashes,
                sensor_counts=m.get("counts", {}), sensor_frames=m.get("frames", {}),
                replay_status="not_assessed")


def audit(roots, plan, catalog_hash, seeds=None):
    expected = {tuple(c[k] for k in ("robot", "profile", "world", "route", "seed")): c
                for c in plan["recordings"] if seeds is None or c["seed"] in seeds}
    accepted = {}
    rejected = []
    for root in sorted(set(roots)):
        try:
            row = audit_capture(root, expected, catalog_hash)
            key = row["dataset_id"]
            accepted.setdefault(key, []).append(row)
        except (OSError, ValueError, KeyError, TypeError) as e:
            rejected.append(dict(root=str(root), reason=str(e)))
    duplicate_cells = sorted(k for k, rows in accepted.items() if len(rows) != 1)
    # Reusing identical sensor MCAP bytes for different cells is not an
    # independent simulation, even if someone changes the sidecar identity.
    by_bag = {}
    for key, rows in accepted.items():
        for row in rows:
            bag = tuple(sorted(v for k, v in row["file_sha256"].items() if k.endswith(".mcap")))
            by_bag.setdefault(bag, set()).add(key)
    reused_cells = sorted({k for ids in by_bag.values() if len(ids) > 1 for k in ids})
    excluded = set(duplicate_cells) | set(reused_cells)
    valid = {k: rows[0] for k, rows in accepted.items() if k not in excluded}
    missing = sorted(c["dataset_id"] for c in expected.values() if c["dataset_id"] not in valid)
    commits = sorted({v["source_commit"] for v in valid.values()})
    runs = sorted({(v["github_run_id"], v["github_run_attempt"]) for v in valid.values()})
    return dict(schema=1, scope="capture_only", expected=len(expected), accepted=len(valid),
                coverage_complete=bool(expected) and not missing and not rejected,
                homogeneous_source_revision=len(commits) == 1,
                source_commits=commits, source_runs=[list(r) for r in runs],
                duplicate_cells=duplicate_cells, reused_sensor_bag_cells=reused_cells,
                missing_dataset_ids=missing, rejected=rejected,
                captures=[valid[k] for k in sorted(valid)], estimator_acceptance="not_assessed")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True, help="Extracted artifact directories")
    parser.add_argument("--seeds", type=int, default=5)
    parser.add_argument("--seed", type=int, action="append", help="Audit a subset of planned seeds")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--require-complete", action="store_true")
    parser.add_argument("--profile", choices=("nominal","downward_camera","all"), default="nominal")
    args = parser.parse_args()
    if args.seed is not None and any(not 0 <= s < args.seeds for s in args.seed):
        parser.error("seed outside plan")
    plan = build(catalog(), args.seeds, variants=args.profile!="nominal")
    if args.profile!="all":plan["recordings"]=[c for c in plan["recordings"] if c["profile"]==args.profile]
    roots = [p.parent for p in args.root.rglob("capture-provenance.json")]
    report = audit(roots, plan, sha(Path(__file__).with_name("routes.json")), args.seed)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    print(f'{report["accepted"]}/{report["expected"]} accepted captures; estimator not assessed')
    if args.require_complete and (not report["coverage_complete"] or not report["homogeneous_source_revision"]):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
