"""Score TRON1 wheel diagnostics; simulator state may only enter this file."""
import argparse
import json
import math
from pathlib import Path
from wheel_support import records
from wheel_kinematics import add, cross, mul, norm


def world_to_body(wxyz, v):
    w,*xyz=wxyz
    neg=mul(xyz,-1.)
    twice=mul(cross(neg,v),2.)
    return add(add(v,mul(twice,w)),cross(neg,twice))


def rmse(errors):
    if not errors:
        return None
    return [math.sqrt(sum(e[i]**2 for e in errors)/len(errors)) for i in range(2)]


def calc(estimated, truth, support):
    n=len(truth)
    if not (n==len(estimated)==len(support)==6000):
        raise ValueError("missing scored stream or fixture length changed")
    for i in range(n):
        ts=truth[i]["stamp_ns"]
        if not (ts==estimated[i]["stamp_ns"]==support[i]["stamp_ns"]):
            raise ValueError("timestamp mismatch")
        if i>0 and ts-truth[i-1]["stamp_ns"]!=2_000_000:
            raise ValueError("unexpected evaluation timebase")
    report={}
    for phase in range(4):
        # Central differences use the next truth row only in this scorer.
        span=range(max(1,phase*1500),min(n-1,(phase+1)*1500))
        errors={"spin_common":[],"articulated_common":[],"spin_dual":[],"articulated_dual":[]}
        ready=0
        dual=0
        disagreements=[]
        max_dual_slip=[]
        for i in span:
            row=estimated[i]
            articulated=row["articulated_xyz_m_s"]
            left=support[i]["left"]
            right=support[i]["right"]
            both=left is not None and right is not None
            dual+=both
            if articulated is None:
                continue
            ready+=1
            before=truth[i-1]["position"]
            after=truth[i+1]["position"]
            v_world=mul(add(after,mul(before,-1.)),250.)
            v_body=world_to_body(truth[i]["quat_wxyz"],v_world)
            x=row["spin_proxy_xy_m_s"]
            if not all(math.isfinite(z) for z in (*x,*articulated,*v_body)):
                raise ValueError("nonfinite score")
            a=add(x,mul(v_body,-1.))
            b=add(articulated[:2],mul(v_body,-1.))
            errors["spin_common"].append(a)
            errors["articulated_common"].append(b)
            disagreements.append(row["left_right_delta_m_s"])
            if both:
                errors["spin_dual"].append(a)
                errors["articulated_dual"].append(b)
                max_dual_slip.append(max(left["max_slip_m_s"],right["max_slip_m_s"]))
        report[f"{phase*3}_{(phase+1)*3}s"]=dict(
            eligible_reference_rows=len(span), common_rows=ready,
            physical_dual_support_rows=dual,
            common_and_dual_rows=len(errors["spin_dual"]),
            wheel_disagreement_peak_m_s=max(disagreements,default=None),
            dual_support_slip_peak_m_s=max(max_dual_slip,default=None),
            xy_rmse_m_s={k:rmse(e) for k,e in errors.items()})
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture",type=Path)
    a=p.parse_args()
    streams=[]
    for name in ("wheel_kinematics.jsonl","truth.jsonl","wheel_support_eval.jsonl"):
        with (a.capture/name).open() as f:
            streams.append(list(records(f)))
    r=calc(*streams)
    if not all(r[phase]["common_rows"] > 0 for phase in r):
        raise ValueError("no opportunity to compare in one of the four phases")
    s=json.dumps(r,allow_nan=False)
    (a.capture/"wheel_kinematics_score.json").write_text(s+"\n")
    print("TRON1_WHEEL_KINEMATICS_AB",s)


if __name__=="__main__":
    main()
