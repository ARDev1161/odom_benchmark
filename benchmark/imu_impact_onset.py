"""Experimental, sensor-only 15-ms impact onset branch; not a safety signal."""
from bisect import bisect_left
from math import hypot, isfinite

from imu_impact import Event, _linear, _monotonic


ONSET_ACCEL = 3.0            # m/s² horizontal onset
ONSET_STEP = 2.0             # m/s² horizontal sample-to-sample change
MIN_PLANAR_DV = .055         # m/s over the first three 200-Hz intervals
REFRACTORY = .120            # s; do not double-count the recovery lobe
MAX_IMU_INTERVAL = .0075
MAX_WHEEL_AGE = .025
WINDOW_INTERVALS = 3


def detect(imu, wheels=(), mode='imu_only'):
    """Use causal block-average IMU samples (nominal 200 Hz) and wheel timestamps.

    A sample stamped t is the mean over its prior intersample interval.
    An estimate covers the first three intervals from the trigger (inclusive).
    A wheel verdict waits for the first at/after-end wheel sample, up to 25 ms.
    """
    if mode not in ('imu_only', 'imu_wheels'):
        raise ValueError('invalid detection mode')
    if not _monotonic([s.t for s in imu]):
        raise ValueError('non-monotonic IMU')
    wt = [w.t for w in wheels]
    if mode == 'imu_wheels' and not _monotonic(wt):
        raise ValueError('non-monotonic wheels')
    acc = [_linear(s) for s in imu]
    blocked_until = float('-inf')
    events = []
    for i in range(1, len(imu) - WINDOW_INTERVALS + 1):
        now, prev = acc[i], acc[i - 1]
        start = imu[i].t
        if (start < blocked_until or now is None or prev is None
                or hypot(*now[:2]) < ONSET_ACCEL
                or hypot(now[0] - prev[0], now[1] - prev[1]) < ONSET_STEP):
            continue
        blocked_until = start + REFRACTORY
        j = i + WINDOW_INTERVALS - 1
        end = imu[j].t
        intervals = [imu[k].t - imu[k-1].t for k in range(i, j+1)]
        if (max(intervals) > MAX_IMU_INTERVAL or
                any(acc[k] is None or imu[k].clipped is not False
                    for k in range(i-1, j+1))):
            events.append(Event(start, end, 'uncertain', None, None, 'invalid_imu'))
            continue
        block = acc[i:j+1]
        delta = tuple(sum(a[axis] * dt for a, dt in zip(block, intervals)) for axis in range(3))
        horiz = sum(hypot(*a[:2]) * dt for a, dt in zip(block, intervals))
        vertical = sum(abs(a[2]) * dt for a, dt in zip(block, intervals))
        planar = hypot(*delta[:2])
        if planar < MIN_PLANAR_DV or planar < 0.7 * horiz or planar < 1.5 * vertical:
            continue
        pre = post = -1
        if mode == 'imu_wheels':
            pre = bisect_left(wt, imu[i-1].t) - 1
            post = bisect_left(wt, end)
            if (pre < 0 or post == len(wt) or wt[post] - end > MAX_WHEEL_AGE
                    or imu[i-1].t - wt[pre] > MAX_WHEEL_AGE
                    or not all(isfinite(wheels[k].vx) for k in (pre, post))):
                timeout = end + MAX_WHEEL_AGE
                if imu[-1].t >= timeout:
                    events.append(Event(start, timeout, 'uncertain', delta, None,
                                        'wheel_window_unavailable'))
                continue
        changed = wheels[post].vx - wheels[pre].vx if pre >= 0 else None
        ready = max(end, wt[post]) if pre >= 0 else end
        # Longitudinal wheel evidence can veto a moving, correlated deceleration
        # but says nothing about lateral velocity or the cause of a deceleration.
        braking = (changed is not None and abs(wheels[pre].vx) >= .12
                   and abs(delta[0]) > 2 * abs(delta[1])
                   and delta[0] * wheels[pre].vx < 0
                   and abs(wheels[post].vx) < abs(wheels[pre].vx)
                   and abs(changed - delta[0]) < .025)
        label, reason = (('braking', 'correlated_longitudinal_change') if braking else
                         ('probable_impact', 'short_horizontal_onset'))
        events.append(Event(start, ready, label, delta, changed, reason))
    return events
