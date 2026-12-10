"""Simulation interventions and a separate no-oracle stress-test score."""
import argparse
import json
from pathlib import Path
from score_wheel_kinematics import rmse, world_to_body
from wheel_kinematics import add, mul, norm
from wheel_support import records

CASES = ("left_unloaded", "both_low_traction")
WINDOW = (4000, 4250)
SLIP = .08                       # evaluator definition, not an estimator input
DISAGREEMENT = .15               # fixed before the fault captures


class Fault:
    def __init__(self, case, model, floor, left, right):
        if case not in CASES:
            raise ValueError("unknown scenario")
        self.model, self.case, self.left = model, case, left
        self.geoms = (floor, left, right)
        self.bits = (model.geom_contype[left], model.geom_conaffinity[left])
        self.friction = [list(model.geom_friction[g]) for g in self.geoms]
        self.active = False
        for i in range(model.npair):
            if {int(model.pair_geom1[i]), int(model.pair_geom2[i])} in ({floor,left},{floor,right}):
                raise ValueError("explicit wheel-floor pair would bypass intervention")

    def update(self, t_ms):
        enabled = WINDOW[0] <= t_ms < WINDOW[1]
        if enabled == self.active:
            return
        m = self.model
        if self.case == "left_unloaded":
            m.geom_contype[self.left], m.geom_conaffinity[self.left] = (0, 0) if enabled else self.bits
        else:
            # MuJoCo's equal-priority contact mixing uses the larger value.
            for g, old in zip(self.geoms, self.friction):
                m.geom_friction[g] = [.002]*3 if enabled else old
        self.active = enabled


def calc(estimated, truth, support, case, min_rows=20):
    n = len(truth)
    if case not in CASES or not (n==len(estimated)==len(support)) or n<3:
        raise ValueError("bad scorer input")
    for i, (e,t,s) in enumerate(zip(estimated,truth,support)):
        if e["stamp_ns"] != t["stamp_ns"] or t["stamp_ns"] != s["stamp_ns"]:
            raise ValueError("unequal timestamps")
        if i and t["stamp_ns"]-truth[i-1]["stamp_ns"] not in (1_000_000,2_000_000):
            raise ValueError("non-contiguous sensor clock")
    phases={"prefault": [], "fault": [], "postfault": []}
    first_valid=None
    first_safe=None
    for i in range(1,n-1):
        t=truth[i]
        ms=t["stamp_ns"]/1e6
        bucket="prefault" if ms<WINDOW[0] else "fault" if ms<WINDOW[1] else "postfault"
        if ms<3500 or ms>=5000:
            continue
        left,right=support[i]["left"],support[i]["right"]
        slips=[p["max_slip_m_s"] for p in (left,right) if p is not None]
        both=left is not None and right is not None
        peak=max(slips,default=0.)
        harmful=not both or peak>=SLIP
        achieved=(left is None and right is not None) if case=="left_unloaded" else (
            both and min(slips)>=SLIP)
        e=estimated[i]
        estimate=e["articulated_xyz_m_s"]
        accept=estimate is not None and e["left_right_delta_m_s"]<=DISAGREEMENT
        delta_t=(truth[i+1]["stamp_ns"]-truth[i-1]["stamp_ns"])*1e-9
        v=mul(add(truth[i+1]["position"],mul(truth[i-1]["position"],-1)),1/delta_t)
        err=None if estimate is None else add(estimate,mul(world_to_body(t["quat_wxyz"],v),-1))
        phases[bucket].append((harmful,achieved,peak,accept,err))
        if bucket=="postfault" and accept:
            if first_valid is None:
                first_valid=ms-WINDOW[1]
            if first_safe is None and not harmful and norm(err[:2])<=.08:
                first_safe=ms-WINDOW[1]
    result={}
    for label, rows in phases.items():
        errors=[r[4] for r in rows if r[4] is not None]
        gated=[r[4] for r in rows if r[3]]
        result[label]=dict(rows=len(rows), harmful=sum(r[0] for r in rows), achieved=sum(r[1] for r in rows),
                           peak_contact_slip_m_s=max((r[2] for r in rows),default=0.),
                           unfiltered=len(errors), disagreement_accepted=len(gated),
                           unfiltered_harmful=sum(r[0] and r[4] is not None for r in rows),
                           harmful_accepted=sum(r[0] and r[3] for r in rows),
                           good_withheld=sum(not r[0] and not r[3] for r in rows),
                           rmse_xy_m_s_unfiltered=rmse(errors), rmse_xy_m_s_accepted=rmse(gated))
    if result["fault"]["achieved"]<min_rows:
        raise ValueError(f"target perturbation not achieved for {case}: {result['fault']}")
    result.update(case=case, peak_threshold_m_s=SLIP, disagreement_threshold_m_s=DISAGREEMENT,
                  first_postfault_accepted_ms=first_valid, first_postfault_accurate_and_supported_ms=first_safe,
                  oracle_in_gate=False)
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture",type=Path)
    p.add_argument("case",choices=CASES)
    a=p.parse_args()
    streams=[]
    for name in ("wheel_kinematics.jsonl","truth.jsonl","wheel_support_eval.jsonl"):
        with (a.capture/name).open() as f:
            streams.append(list(records(f)))
    r=calc(*streams,a.case)
    s=json.dumps(r,allow_nan=False)
    (a.capture/"fault_score.json").write_text(s+"\n")
    print("TRON1_WHEEL_FAULT",s)


if __name__=="__main__":
    main()
