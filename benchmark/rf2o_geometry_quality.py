"""Offline LiDAR quality evidence, no ground truth or estimator input.

Point-to-line normal matrix from adjacent returns is a geometric proxy,
not the RF2O Hessian or a calibrated covariance. Registration residuals
are diagnostic only; they cannot detect every aliased or repetitive scene.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import numpy as np
from export_clearpath_scans import sha


def cloud(g,ranges):
    n,amin,step,amax,lo,hi=g
    r=np.asarray(ranges,dtype=float)
    if len(r)!=n or not 64<=n<=8192 or step<=0 or not 0<=lo<hi:
        raise ValueError("invalid scan")
    angle=amin+step*np.arange(n)
    valid=np.isfinite(r)&(r>0)&(r>=lo)&(r<=hi)
    points=np.column_stack((r*np.cos(angle),r*np.sin(angle)))
    points[~valid]=0
    return points,valid


def normals(g,ranges):
    points,valid=cloud(g,ranges)
    # Central differences use only original neighboring beams. Do not
    # bridge missing returns or large range discontinuities.
    p=points[1:-1]
    d=points[2:]-points[:-2]
    length=np.linalg.norm(d,axis=1)
    distance=np.linalg.norm(p,axis=1)
    # Distance discontinuity cutoff proportional to beam spacing, with
    # a 5 cm numerical floor; explicitly an exploratory geometry heuristic.
    limit=np.maximum(.05,8*distance*g[2])
    adjacent=(np.linalg.norm(p-points[:-2],axis=1)<=limit)&(np.linalg.norm(points[2:]-p,axis=1)<=limit)
    ok=valid[:-2]&valid[1:-1]&valid[2:]&adjacent&(length>1e-9)
    normal=np.zeros_like(points)
    normal[1:-1][ok]=np.column_stack((-d[ok,1],d[ok,0]))/length[ok,None]
    good=np.zeros(len(points),dtype=bool)
    good[1:-1]=ok
    return points,valid,normal,good


def metrics(g,ranges):
    points,valid,n,good=normals(g,ranges)
    m=dict(valid_fraction=float(np.mean(valid)),normal_fraction=float(np.mean(good)),
           translation_min_eigen=None,translation_condition_ratio=None,
           se2_min_eigen=None,se2_condition_ratio=None,lever_scale_m=None)
    if np.count_nonzero(good)<3:return m
    p=points[good];normal=n[good]
    # Translation information normalized by all beams, not just successful
    # normals; separate coverage from angular distribution.
    H=normal.T@normal/len(points)
    v=np.maximum(np.linalg.eigvalsh(H),0.)
    scale=max(.1,float(np.median(np.linalg.norm(p,axis=1))))
    j=np.column_stack((normal,(-normal[:,0]*p[:,1]+normal[:,1]*p[:,0])/scale))
    w=np.maximum(np.linalg.eigvalsh(j.T@j/len(points)),0.)
    m.update(translation_min_eigen=float(v[0]),translation_condition_ratio=float(v[0]/v[-1]) if v[-1]>0 else 0.,
             se2_min_eigen=float(w[0]),se2_condition_ratio=float(w[0]/w[-1]) if w[-1]>0 else 0.,lever_scale_m=scale)
    return m


def directed_residual(g_src,r_src,g_dst,r_dst,delta):
    """Transform source points to target axes; compare target angular bin.
    Search adjacent bins only; no broad nearest-neighbor matching.
    """
    src,valid=cloud(g_src,r_src)
    dst,dvalid,n,good=normals(g_dst,r_dst)
    x,y,h=delta;c,s=math.cos(h),math.sin(h)
    q=src[valid]@np.array([[c,s],[-s,c]])+np.array([x,y])
    if not len(q):return np.empty(0),0
    amin,step=g_dst[1:3]
    angle=np.arctan2(q[:,1],q[:,0])
    center=amin+.5*(len(dst)-1)*step
    angle=center+np.arctan2(np.sin(angle-center),np.cos(angle-center))
    idx=np.rint((angle-amin)/step).astype(int)
    inside=(idx>=0)&(idx<len(dst))
    idx=idx[inside];q=q[inside]
    support=good[idx]
    idx=idx[support];q=q[support]
    if not len(q):return np.empty(0),int(np.count_nonzero(valid))
    # Keep all valid correspondences, including large residuals. Dropping
    # residual outliers would hide failed registration.
    res=np.abs(np.sum((q-dst[idx])*n[idx],axis=1))
    return res,int(np.count_nonzero(valid))


def residuals(ga,ra,gb,rb,delta):
    from fixed_sensor_geometry import se2_inverse
    # RF2O returns T_sensor_a_sensor_b. Map b points to a, and inverse.
    r1,n1=directed_residual(gb,rb,ga,ra,delta)
    r2,n2=directed_residual(ga,ra,gb,rb,se2_inverse(delta))
    r=np.concatenate((r1,r2))
    return dict(registration_support=float(len(r)/max(1,n1+n2)),
                registration_median_m=float(np.median(r)) if len(r) else None,
                registration_p90_m=float(np.quantile(r,.9)) if len(r) else None)


def read_scans(path):
    last=0
    with path.open() as f:
        for line in f:
            v=line.split()
            stamp,n=int(v[0]),int(v[1]);g=(n,*map(float,v[2:7]))
            if stamp<=last or len(v)!=n+7:raise ValueError("scan export")
            last=stamp
            yield stamp,g,np.array(v[7:],dtype=float)


def run(scans,pairs,out):
    manifest=json.loads((scans/"scan-sources.json").read_text())
    prod=json.loads((pairs/"base-pairs.json").read_text())
    if prod["scan_manifest_sha256"]!=sha(scans/"scan-sources.json"):raise ValueError("scan lineage")
    out.mkdir(parents=True,exist_ok=True)
    reports={}
    for frame,s in manifest["sources"].items():
        path=scans/s["file"]
        source=pairs/(frame+"-sensor-pairs.csv")
        p=prod["sources"][frame]
        if sha(path)!=s["sha256"] or p["scan_sha256"]!=s["sha256"] or sha(source)!=p["sensor_pairs_sha256"]:
            raise ValueError("scan/pair hash")
        dst=out/(frame+"-quality.jsonl");count=0
        stream=iter(read_scans(path))
        with source.open() as f,dst.open("w") as writer:
            for row in csv.DictReader(f):
                a,ga,ra=next(stream);b,gb,rb=next(stream)
                if (a,b)!=(int(row["start_ns"]),int(row["end_ns"])):raise ValueError("pair endpoints")
                ma,mb=metrics(ga,ra),metrics(gb,rb)
                q=dict(start_ns=a,end_ns=b,status=row["status"],first=ma,second=mb)
                if row["status"]=="ok":
                    delta=tuple(float(row[k]) for k in ("dx","dy","dyaw"))
                    if not all(math.isfinite(x) for x in delta):raise ValueError("nonfinite pair")
                    q.update(residuals(ga,ra,gb,rb,delta))
                writer.write(json.dumps(q,allow_nan=False)+"\n");count+=1
        if count!=s["kept_count"]//2:raise ValueError("pair coverage")
        reports[frame]=dict(file=dst.name,sha256=sha(dst),count=count,physical_id=s["physical_id"],
                            sensor_pairs_sha256=p["sensor_pairs_sha256"])
    report=dict(robot=manifest["robot"],seed=manifest["seed"],sources=reports,
                scan_manifest_sha256=sha(scans/"scan-sources.json"),pair_manifest_sha256=sha(pairs/"base-pairs.json"),
                calibrated=False,quality_gate_enabled=False)
    (out/"quality-manifest.json").write_text(json.dumps(report,indent=2)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for a in ("scans","pairs","output"):p.add_argument("--"+a,type=Path,required=True)
    a=p.parse_args();run(a.scans,a.pairs,a.output)
