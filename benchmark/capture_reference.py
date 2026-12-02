"""Recorder-only time support check. Never use reference poses in the estimator."""
from bisect import bisect_left

MAX_TRUTH_GAP_NS = 100_000_000

def bracketed(stamps, target, max_gap_ns=MAX_TRUTH_GAP_NS):
    """An exact truth sample, or two samples with bounded interpolation gap."""
    if target <= 0 or max_gap_ns <= 0 or not stamps:
        return False
    i = bisect_left(stamps, target)
    if i < len(stamps) and stamps[i] == target:
        return True
    return 0 < i < len(stamps) and 0 < stamps[i] - stamps[i-1] <= max_gap_ns

def reference_report(truth, floor_ns, sensor_bounds):
    """Report initial gauge support by physical stream; no pose fitting."""
    stamps = [v["stamp_ns"] for v in truth]
    if any(b <= a for a,b in zip(stamps,stamps[1:])):
        raise ValueError("reference timestamps not strictly increasing")
    first = {k: int(v[0]) for k,v in sensor_bounds.items()}
    covered = {k: t > floor_ns and bracketed(stamps,t) for k,t in first.items()}
    return dict(
        capture_floor_ns=floor_ns,
        first_truth_ns=stamps[0] if stamps else None,
        last_truth_ns=stamps[-1] if stamps else None,
        first_sensor_ns=first,
        last_sensor_ns={k:int(v[1]) for k,v in sensor_bounds.items()},
        first_sensor_truth_bracket=covered,
        initial_truth_covered=bool(covered) and all(covered.values()),
        max_truth_interpolation_gap_ns=MAX_TRUTH_GAP_NS)

class InitialSupport:
    """Bounded, timestamp-only startup buffer for each physical stream.

    Do not discard any sample after the first supported sample is admitted.
    Before admission, wait for the next reference timestamp (not pose).
    Missing reference support remains a recording failure if never resolved.
    """
    def __init__(self, limit=512):
        self.limit=limit
        self.pending={}
        self.dropped={}
        self.admitted=set()

    def offer(self, name, stamp, payload):
        if name in self.admitted:
            return [(stamp,payload)]
        q=self.pending.setdefault(name,[])
        if len(q)>=self.limit:
            raise RuntimeError("initial reference buffer exhausted: "+name)
        q.append((stamp,payload))
        return []

    def flush(self, stamps):
        if not stamps:
            return []
        out=[]
        for name,q in self.pending.items():
            if name in self.admitted:
                continue
            while q and q[0][0]<=stamps[-1]:
                t,_=q[0]
                if bracketed(stamps,t):
                    self.admitted.add(name)
                    out.extend((name,s,p) for s,p in q)
                    q.clear()
                    break
                q.pop(0)
                self.dropped[name]=self.dropped.get(name,0)+1
        return out
