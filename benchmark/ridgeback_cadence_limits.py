"""Evaluator-only #140 attribution: frozen RF2O vs pose references on exact scan supports."""
import argparse
from bisect import bisect_left
from collections import Counter
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile

from clearpath_rf2o_pairs import truth_delta
from evaluator import interpolate, load, validate
from export_clearpath_scans import geometry, sha
from ridgeback_disagreement_holdout import THRESHOLD_MPS
from ridgeback_frozen_contact import STEP, associate, labels_from_capture
from ridgeback_lateral_disagreement import CAL_S, LIDARS, NS, PAIR_MAX_NS, RUN, integrate, read_events, replay

ARTIFACTS = {
    "nominal": (16540735148, "a9b5306a5dc7045dc14cb5c8a18d1c9061158a829c65c702eca3f72ffa592fcd"),
    "low_mu": (16538228537, "e97c0b276107150eb3c72e5b9fbe3e494386160eaf1db2321bc8647b19d11ea6"),
}
BAG = "recording/sensors/sensors_0.mcap"
FILES = (BAG, "recording/sensors/metadata.yaml", "recording/recording.json",
         "recording/truth.jsonl", "events/events.csv", "events/events.json",
         "native-material/material.jsonl", "scan-sources.json")
TRUTH_MAX_GAP_NS = 40_000_000


def cadence(stamps, min_period, stride):
    if stride not in (1, 2) or min_period < 0 or any(b <= a for a, b in zip(stamps, stamps[1:])):
        raise ValueError("scan cadence")
    kept = []
    for t in stamps:
        if not kept or t-kept[-1] >= min_period:
            kept.append(t)
    return list(zip(kept[::stride], kept[1::stride]))


def episodes_from(stamps, labels, start, end):
    episodes = []
    for t, label in zip(stamps, labels, strict=True):
        if label is True and start <= t < end:
            if episodes and t == episodes[-1][1]:
                episodes[-1] = (episodes[-1][0], t+STEP)
            else:
                episodes.append((t, t+STEP))
    return episodes


def summarize(trace, episodes, floor):
    rows = list(associate(trace, floor))
    available = [r for r in rows if r[3] is not None]
    alarms = [r for r in rows if r[4] is True]
    coverage = lambda r, lo, hi: r[1] < hi and lo <= r[2]  # (pair start, pair end]
    episode_rows = []
    for lo, hi in episodes:
        in_time = [r for r in available if lo <= r[0] < hi]
        overlapping = [r for r in available if coverage(r, lo, hi)]
        events = [r[0]-lo for r in in_time if r[4] is True]
        episode_rows.append(dict(start_ns=lo, end_exclusive_ns=hi,
                                 usable_emissions_during=len(in_time),
                                 alarm_supports_overlapping=sum(r[4] is True for r in overlapping),
                                 alarms_emitted_during=len(events),
                                 first_alarm_delay_ns=min(events, default=None),
                                 overlapping_votes_mps=[r[3] for r in overlapping]))
    return dict(attempted=len(rows), usable=len(available), alarm_emissions=len(alarms),
                outside_episode_alarms=sum(not any(lo <= r[0] < hi for lo, hi in episodes) for r in alarms),
                vote_period_ns=dict(Counter(str(b[2]-a[2]) for a, b in zip(rows, rows[1:]))),
                pair_span_ns=dict(Counter(str(r[2]-r[1]) for r in rows)), episodes=episode_rows)


def oracle_rows(wheels, clocks, supports, truth):
    """Counterfactual score, never part of original detector or a sensor estimator."""
    times = [r["stamp_ns"] for r in truth]
    wt = [w.stamp for w in wheels]
    for start, end in supports:
        i = bisect_left(clocks, end)
        if i >= len(clocks):
            continue
        now = clocks[i]
        a, b = (interpolate(truth, times, t, TRUTH_MAX_GAP_NS) for t in (start, end))
        wy = integrate(wheels, start, end, wt)
        residual = None
        if a is not None and b is not None and wy is not None and now-end <= PAIR_MAX_NS:
            residual = (wy-truth_delta(a, b)[1])/((end-start)/NS)
        yield now, start, end, residual


def native_stamps(root, manifest):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    sources = manifest["sources"]
    topics = {sources[f]["topic"]: f for f in LIDARS}
    stamps = {f: [] for f in LIDARS}
    with AnyReader([root/"recording/sensors"], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as reader:
        conns = [c for c in reader.connections if c.topic in topics]
        if len(conns) != len(topics) or any(c.msgtype != "sensor_msgs/msg/LaserScan" for c in conns):
            raise ValueError("missing or ambiguous native lidar")
        for c, log_ns, payload in reader.messages(connections=conns):
            f = topics[c.topic]
            msg = reader.deserialize(payload, c.msgtype)
            t = msg.header.stamp.sec*NS + msg.header.stamp.nanosec
            if (msg.header.frame_id != f or t != log_ns or tuple(sources[f]["geometry"]) != geometry(msg)
                    or (stamps[f] and stamps[f][-1] >= t)):
                raise ValueError("native lidar identity or timestamp")
            stamps[f].append(t)
    if any(len(stamps[f]) != sources[f]["raw_count"] for f in LIDARS):
        raise ValueError("native lidar count")
    return stamps


def audit(root):
    def read(name):
        return json.loads((root/name).read_text())

    rec, source, events = map(read, ("recording/recording.json", "scan-sources.json", "events/events.json"))
    raw = (root/"events/events.csv").read_text()
    rec_hash = sha(root/"recording/recording.json")
    if (rec["robot"] != "ridgeback" or rec.get("pass") is not True
            or source["recording_sha256"] != rec_hash or events["recording_sha256"] != rec_hash
            or events["events_sha256"] != sha(root/"events/events.csv")
            or rec["file_sha256"]["sensors/sensors_0.mcap"] != sha(root/BAG)
            or rec["file_sha256"]["truth.jsonl"] != sha(root/"recording/truth.jsonl")):
        raise ValueError("archive lineage")
    anchor, end = rec["motion_start_ns"], rec["motion_end_ns"]
    if rec.get("command_prelude_s") != 32 or end-anchor != 42*NS:
        raise ValueError("unexpected #140 capture window")
    start, floor = anchor+32*NS, anchor+CAL_S*NS

    wheels, pairs, clocks = read_events(raw)
    measured, _ = replay(wheels, pairs, clocks)
    stamps = native_stamps(root, source)
    truth = load(root/"recording/truth.jsonl")
    validate(truth, True)
    material_times, material_labels = labels_from_capture(root/"native-material/material.jsonl")
    episodes = episodes_from(material_times, material_labels, start, end)
    result = dict(command_start_ns=start, capture_end_ns=end, sources={})
    for f in LIDARS:
        period = source["sources"][f]["min_period_ns"]
        exact_supports = [(p.start, p.end) for p in pairs[f]]
        if cadence(stamps[f], period, 2) != exact_supports:
            raise ValueError("published supports differ from native-timestamp reconstruction")
        arms = {
            "actual_rf2o_sparse": measured[f],
            "pose_reference_sparse": oracle_rows(wheels, clocks, exact_supports, truth),
            "pose_reference_contiguous_decimated": oracle_rows(wheels, clocks, cadence(stamps[f], period, 1), truth),
            "pose_reference_contiguous_native": oracle_rows(wheels, clocks, cadence(stamps[f], 0, 1), truth),
        }
        source_report = {}
        for name, rows in arms.items():
            rows = [r for r in rows if start <= r[1] < r[2] < end and r[0] < end]
            if not rows:
                raise ValueError("missing route supports")
            source_report[name] = summarize(rows, episodes, floor)
        result["sources"][f] = source_report
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for key in ARTIFACTS:
        p.add_argument("--"+key.replace("_", "-"), type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    report = dict(parent_head="4aab455c46986238a175000635e440f9faa8c27b",
                  threshold_mps=THRESHOLD_MPS, consecutive_votes=RUN,
                  truth_max_gap_ns=TRUTH_MAX_GAP_NS, surfaces={})
    for key, (artifact_id, digest) in ARTIFACTS.items():
        archive = getattr(a, key)
        if sha(archive) != digest:
            raise ValueError("archive SHA-256 mismatch: "+key)
        with TemporaryDirectory() as tmp, ZipFile(archive) as z:
            for name in FILES:
                z.extract(name, tmp)
            report["surfaces"][key] = dict(artifact_id=artifact_id, sha256=digest, **audit(Path(tmp)))
    a.output.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
