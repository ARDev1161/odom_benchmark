"""Controlled GNSS fault injection on actual recorded fixes, no truth input.
Noise covariance is conditional on the raw fix; it is NOT receiver calibration.
"""
import argparse
import json
import math
import random
from pathlib import Path
A=6378137.
E2=.0066943799901413165
SIGMA=(.5,.5,1.)
PROFILES=("gaussian","outage","multipath")

def perturb(lines,profile,seed,fault_start_s=3.,fault_duration_s=3.):
    if profile not in PROFILES:raise ValueError("profile")
    if not math.isfinite(fault_start_s) or not math.isfinite(fault_duration_s) or fault_start_s<0 or fault_duration_s<=0:
        raise ValueError("fault window")
    end_s=fault_start_s+fault_duration_s
    rng=random.Random(seed)
    first=None;last=0;diagnostics=[]
    for line in lines:
        t,lat,lon,h,status,n,*cov=line.split()
        t=int(t);lat,lon,h=map(float,(lat,lon,h));status=int(status);n=int(n)
        if t<=last or n!=len(cov):raise ValueError("bad fix")
        last=t
        if first is None:first=t
        elapsed=(t-first)/1e9
        if status<0 or not all(map(math.isfinite,(lat,lon,h))):
            diagnostics.append(dict(stamp_ns=t,kind="original_no_fix"))
            yield line,diagnostics[-1];continue
        # Draw for every originally valid fix, even a subsequently masked one.
        # This preserves identical Gaussian noise outside the outage window.
        enu=[rng.gauss(0,s) for s in SIGMA]
        if profile=="outage" and fault_start_s<=elapsed<end_s:
            diagnostics.append(dict(stamp_ns=t,kind="injected_no_fix"))
            yield f"{t} nan nan nan -1 0",diagnostics[-1];continue
        # Persistent unmodeled bias, intentionally not included in reported R.
        if profile=="multipath" and fault_start_s<=elapsed<end_s:enu[0]+=4;enu[1]-=3
        phi=math.radians(lat);s=math.sin(phi)
        N=A/math.sqrt(1-E2*s*s);M=A*(1-E2)/(1-E2*s*s)**1.5
        east_scale=(N+h)*math.cos(phi)
        if abs(east_scale)<1:raise ValueError("polar approximation unsupported")
        lat2=lat+math.degrees(enu[1]/(M+h))
        lon2=(lon+math.degrees(enu[0]/east_scale)+180)%360-180
        h2=h+enu[2]
        R=[SIGMA[0]**2,0,0,0,SIGMA[1]**2,0,0,0,SIGMA[2]**2]
        if n==9:
            # Keep independent known raw uncertainty; if unknown, this remains
            # a conditional synthetic-noise profile, not a real receiver model.
            raw=list(map(float,cov))
            if not all(map(math.isfinite,raw)):raise ValueError("nonfinite covariance")
            R=[x+y for x,y in zip(R,raw)]
        record=dict(stamp_ns=t,kind="multipath" if profile=="multipath" and fault_start_s<=elapsed<end_s else "gaussian",
                    injected_enu_m=enu,raw_covariance_known=n==9)
        diagnostics.append(record)
        yield " ".join(map(str,[t,lat2,lon2,h2,status,9,*R])),record

def main():
    p=argparse.ArgumentParser();p.add_argument("--input",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    p.add_argument("--profile",choices=PROFILES,required=True);p.add_argument("--seed",type=int,required=True)
    p.add_argument("--fault-start-s",type=float,default=3.);p.add_argument("--fault-duration-s",type=float,default=3.);a=p.parse_args()
    rows=list(perturb(a.input.read_text().splitlines(),a.profile,a.seed,a.fault_start_s,a.fault_duration_s))
    a.output.write_text("".join(l+"\n" for l,_ in rows))
    a.output.with_suffix(".injection.jsonl").write_text("".join(json.dumps(d)+"\n" for _,d in rows))
    a.output.with_suffix(".profile.json").write_text(json.dumps(dict(profile=a.profile,seed=a.seed,sigma_enu_m=SIGMA,
          fault_start_s=a.fault_start_s,fault_duration_s=a.fault_duration_s,
          covariance_scope="conditional injected noise; not calibrated receiver uncertainty",truth_input=False),indent=2)+"\n")
if __name__=="__main__":main()
