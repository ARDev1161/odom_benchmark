"""TRON1 sensor-only short-window longitudinal velocity-change check."""
import argparse
from collections import deque
import json
import math
from pathlib import Path

from wheel_kinematics import UpTracker, cross
from wheel_support import records

DT_NS = 2_000_000
WINDOW_NS = 100_000_000
PERSIST_NS = 20_000_000
THRESHOLD_M_S = .12


class Monitor:
    def __init__(self):
        self.rows = deque()
        self.last = None
        self.since = None

    def feed(self, stamp, accel_x, wheel_x):
        if self.last is not None and stamp <= self.last:
            raise ValueError("non-monotonic diagnostic clock")
        if (self.last is not None and stamp-self.last != DT_NS
                or accel_x is None or wheel_x is None):
            self.rows.clear()
            self.since = None
        self.last = stamp
        if accel_x is None or wheel_x is None:
            return None, None
        if not all(map(math.isfinite, (accel_x, wheel_x))):
            raise ValueError("nonfinite diagnostic input")
        integral = 0.
        if self.rows:
            _, previous_a, _, integral = self.rows[-1]
            integral += (previous_a+accel_x)*.5*DT_NS*1e-9
        self.rows.append((stamp, accel_x, wheel_x, integral))
        while stamp-self.rows[0][0] > WINDOW_NS:
            self.rows.popleft()
        first, _, start_v, start_i = self.rows[0]
        if stamp-first != WINDOW_NS:
            return None, None
        residual = integral-start_i-(wheel_x-start_v)
        if abs(residual) < THRESHOLD_M_S:
            self.since = None
        elif self.since is None:
            self.since = stamp
        return residual, self.since is not None and stamp-self.since >= PERSIST_NS


def diagnostic(sensor_rows, wheel_rows):
    # Pinned fixture: accelerometer aligned and coincident with base_Link.
    up_tracker = UpTracker(9.81)
    monitor = Monitor()
    for sensor, wheel in zip(sensor_rows, wheel_rows, strict=True):
        stamp = sensor["stamp_ns"]
        if wheel["stamp_ns"] != stamp:
            raise ValueError("sensor/kinematics timestamp mismatch")
        gyro, accel = sensor["gyro"], sensor["accel"]
        up = up_tracker.feed(stamp, gyro, accel)
        v = wheel["articulated_xyz_m_s"]
        available = up is not None and v is not None
        # d(v_body)/dt = a_body - omega x v_body. Uses measured gyro and
        # wheel velocity for rotating axes, so not independent absolute speed.
        a = accel[0]-9.81*up[0]-cross(gyro, v)[0] if available else None
        residual, flag = monitor.feed(stamp, a, v[0] if available else None)
        yield dict(stamp_ns=stamp, residual_m_s=residual, alarm=flag,
                   wheel_alarm=wheel["left_right_delta_m_s"] > .15 if v is not None else None)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("causal", type=Path)
    a = p.parse_args()
    with (a.causal/"sensors.jsonl").open() as s, (a.causal/"wheel_kinematics.jsonl").open() as w, (a.causal/"imu_delta.jsonl").open("w") as out:
        for row in diagnostic(records(s), records(w)):
            out.write(json.dumps(row, allow_nan=False)+"\n")


if __name__ == "__main__":
    main()
