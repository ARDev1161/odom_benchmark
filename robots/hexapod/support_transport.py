"""Measure Gazebo evaluator-loopback contact state, not ROS/DDS or a robot sensor."""
import argparse
from itertools import groupby
import json
from pathlib import Path
import signal
import socket
from statistics import median
import time

LEGS = tuple(f"leg_{side}{i}" for side in "lr" for i in (1, 2, 3))
PERIOD_NS = 10_000_000

def decode(payload):
    t, tx, feet = payload.decode("ascii").split()
    if not t.isdigit() or not tx.isdigit() or len(feet) != 6 or set(feet) - set("01?"):
        raise ValueError("malformed support datagram")
    return int(t), int(tx), feet


def capture(output, ready):
    stopped = False
    def stop(*_):
        nonlocal stopped
        stopped = True
    signal.signal(signal.SIGTERM, stop)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock, output.open("w", buffering=1) as f:
        sock.bind(("127.0.0.1", 0))
        sock.settimeout(.2)
        temp = ready.with_suffix(".tmp")
        temp.write_text(str(sock.getsockname()[1]))
        temp.replace(ready)
        while not stopped:
            try:
                payload, _ = sock.recvfrom(256)
            except socket.timeout:
                continue
            rx = time.monotonic_ns()
            stamp, tx, feet = decode(payload)
            print(json.dumps(dict(stamp_ns=stamp, tx_ns=tx, rx_ns=rx, feet=feet)), file=f)


def audit(native, wire):
    if not wire:
        raise ValueError("no delivered support observations")
    delays = []
    seen = set()
    stride = sorted(native)
    prev_stamp, prev_tx, prev_rx = -1, -1, -1
    for r in wire:
        t, tx, rx = (r[k] for k in ("stamp_ns", "tx_ns", "rx_ns"))
        if t <= prev_stamp or tx <= prev_tx or rx <= prev_rx or tx > rx or native.get(t) != r["feet"]:
            raise ValueError("noncausal, unordered or inconsistent support observation")
        prev_stamp, prev_tx, prev_rx = t, tx, rx
        delays.append(rx-tx)
        seen.add(t)
    return dict(delivered=len(wire), first_stamp_ns=wire[0]["stamp_ns"],
                last_stamp_ns=wire[-1]["stamp_ns"], available_native=len(stride),
                missing_between_receipts=sum(wire[0]["stamp_ns"] < t < wire[-1]["stamp_ns"] and t not in seen for t in stride),
                delay_ns=dict(median=median(delays), p95=sorted(delays)[(95*len(delays)-1)//100], max=max(delays)))


def rows(file):
    with file.open() as f:
        yield from map(json.loads, f)


def score(folder):
    native, wall = {}, {}
    mode = {"no_floor_report": "0", "unavailable": "?", "contact": "1", "contact_no_twist": "1"}
    for t, g in groupby(rows(folder/"material_samples.jsonl"), lambda r:r["stamp_ns"]):
        feet = {r["leg"]:r for r in g}
        if set(feet) != set(LEGS):
            raise ValueError("incomplete native support frame")
        timing = {r["read_steady_ns"] for r in feet.values()}
        if len(timing) != 1:
            raise ValueError("inconsistent native timestamp")
        wall[t], = timing
        if t % PERIOD_NS == 0:
            native[t] = "".join(mode[feet[i]["state"]] for i in LEGS)
    wire = list(rows(folder/"support-wire.jsonl"))
    out = audit(native,wire)
    start,end=json.loads((folder/"report.json").read_text())["phase_bounds_ns"]["clockwise_arc"]
    trigger,release=map(int,(folder/"pulse_schedule.txt").read_text().split())
    if not (start < trigger < release < end):
        raise ValueError("pulse placed outside clockwise arc")
    near = [r for r in wire if trigger <= r["stamp_ns"] <= release+600_000_000 and r["feet"]=="000000"]
    pred = [r["stamp_ns"] for r in rows(folder/"predictions.jsonl")
            if trigger <= r["stamp_ns"] <= release+600_000_000 and r["velocity_m_s"] is not None]
    out["wire_unknown_arc"]=sum(start<=r["stamp_ns"]<end and "?" in r["feet"] for r in wire)
    out["all_clear_near_pulse"]=len(near)
    out["first_all_clear_relative_ns"]=near[0]["stamp_ns"]-trigger if near else None
    out["first_all_clear_vs_first_subsequent_fk_acquisition_ns"]=None
    if near:
        first=next((t for t in pred if t>=near[0]["stamp_ns"]),None)
        if first in wall:
            out["first_all_clear_vs_first_subsequent_fk_acquisition_ns"]=near[0]["rx_ns"]-wall[first]
    return out


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("path",type=Path)
    p.add_argument("--ready",type=Path)
    a=p.parse_args()
    if a.ready:
        capture(a.path,a.ready)
    else:
        print(json.dumps(score(a.path),indent=2,sort_keys=True))
