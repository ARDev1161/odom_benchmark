"""Benchmark-only Go2 depth-fit input thinning; no pipeline/default changes."""
import argparse
import json
import time
from hashlib import sha256
from io import BytesIO
from pathlib import Path
from zipfile import ZipFile

import numpy as np

PINS = {
    "corridor": (84, "dbec49585dffced2176278bbcf600ca7507d95c2a81eec349099e8fff394a3c9"),
    "strafe": (84, "20f80a32b311d38f2997deb176198698fb65951a4fef8eeb6ee63784e6e9d3d0"),
    "outage": (101, "ade7e472c3d0c755bfc437c7ffea8a91b57532b53828cbd2d45f5ca248267805"),
}


def sparse(cloud, phase):
    p, n = cloud
    if phase not in (0, 1) or p.shape != n.shape:
        raise ValueError("invalid phase or point/normal shapes")
    return p[phase::2], n[phase::2]


def indices(a, b):
    a, b = np.asarray(a, bool), np.asarray(b, bool)
    if a.shape != b.shape:
        raise ValueError("pair masks on different grids")
    return dict(shared=np.flatnonzero(a & b).tolist(),
                lost=np.flatnonzero(a & ~b).tolist(),
                gained=np.flatnonzero(~a & b).tolist())


def audit(name, archive, out, reverse=False):
    from depth_registration import unproject, paired_fit, evaluate
    from scipy.spatial.transform import Rotation, Slerp

    archive_data = archive.read_bytes()
    pin = PINS[name]
    if sha256(archive_data).hexdigest() != pin[1]:
        raise ValueError("wrong capture archive")
    with ZipFile(BytesIO(archive_data)) as z:
        if z.testzip() is not None:
            raise ValueError("bad capture CRC")
        inputs = {}
        manifest = [k for k in z.namelist() if k.endswith("SHA256SUMS")]
        if len(manifest) > 1:
            raise ValueError("ambiguous manifest")
        if manifest:
            for raw_line in z.read(manifest[0]).decode().splitlines():
                expected, key = raw_line.split()
                inputs[key] = expected
                # Verify as needed on reading inputs; do not read truth before fitting.
        def read(key):
            match = [k for k in z.namelist() if k == key or k.endswith("/" + key)]
            if len(match) != 1:
                raise ValueError("capture file is absent or ambiguous")
            data = z.read(match[0])
            if key in inputs and sha256(data).hexdigest() != inputs[key]:
                raise ValueError(key + " hash mismatch")
            return data
        depth = read("d455-depth.npz")
        with np.load(BytesIO(depth), allow_pickle=False) as d:
            stamps = d["stamp_ns"]
            if len(stamps) != pin[0] or np.any(np.diff(stamps) <= 0):
                raise ValueError("wrong or nonmonotonic sensor stamps")
            stride = int(d["sampling_stride"])
            clouds = [unproject(frame, d["K_full"], stride) for frame in d["depth_m"]]
        labels = ("stock","even","odd")
        bank = dict(stock=clouds, even=[sparse(c,0) for c in clouds],
                    odd=[sparse(c,1) for c in clouds])
        fits={n:[] for n in labels}
        times={n:[] for n in labels}
        for i in range(len(stamps)-1):
            order=labels[i%3:]+labels[:i%3]
            if reverse:
                order=order[::-1]
            for label in order:
                ta=time.process_time_ns()
                fit=paired_fit(bank[label][i],bank[label][i+1],diagnostics=True)
                times[label].append((time.process_time_ns()-ta)/1e6)
                fits[label].append(fit)
        # Serialize all predictions with no reference data in memory.
        comp={key:dict(estimate=[np.r_[t,r.as_rotvec()].tolist() for t,r,_,_ in ff],
                       accepted=[v.tolist() for _,_,v,_ in ff],
                       geometry=[g.tolist() for _,_,_,g in ff]) for key,ff in fits.items()}
        ztruth=read("truth.jsonl")
        truth=[json.loads(line) for line in ztruth.splitlines()]
    by_mode={m:evaluate(stamps, ff, truth) for m,ff in fits.items()}
    tref=np.array([x["stamp_ns"] for x in truth],dtype=np.int64)
    sec,q=(tref-tref[0])/1e9,(stamps-tref[0])/1e9
    tx=np.column_stack([np.interp(q,sec,p) for p in np.asarray([r["xyz"] for r in truth]).T])
    rot=Slerp(sec,Rotation.from_quat([x["quat_xyzw"] for x in truth]))(q)
    target_t=rot[:-1].inv().apply(np.diff(tx,axis=0))
    target_yaw=(rot[:-1].inv()*rot[1:]).as_rotvec()[:,2]
    def mask(m):
        return np.all(np.asarray(comp[m]["accepted"])[:,[0,1,5]],axis=1)
    contrasts={}
    for label in labels[1:]:
        d=contrasts[label]=indices(mask("stock"),mask(label))
        d["scores"]=[]
        for mode in ("stock",label):
            x=np.array(comp[mode]["estimate"]); sel=d["shared"]
            dx=x[sel,:2]-target_t[sel,:2]
            dy=x[sel,5]-target_yaw[sel]
            d["scores"].append(dict(xy_mm=float(1000*np.sqrt(np.mean((dx**2).sum(1)))),
                 yaw_deg=float(np.rad2deg(np.sqrt(np.mean(dy**2))))) if sel else None)
    actual = np.diff(stamps)/1e6
    counts={label:[len(p) for p,_ in bank[label]] for label in labels}
    numeric=dict(case=name,archive_sha256=pin[1],depth_sha256=sha256(depth).hexdigest(),
                 reference_sha256=sha256(ztruth).hexdigest(),stamps=stamps.tolist(),producer_stride=stride,
                 per_frame_points=counts,modes=by_mode,contrasts=contrasts,predictions=comp)
    timing={label:dict(p50=float(np.median(values)),p95=float(np.percentile(values,95)),
                       median_cloud=float(np.median(counts[label])),
                       pairs_cpu_below_native_interval=int(sum(np.asarray(values)<actual)),
                       total_ms=float(sum(values))) for label,values in times.items()}
    out.mkdir(parents=True,exist_ok=True)
    for key,data in (("numeric",numeric),("timing",timing)):
        (out/f"{name}-{key}.json").write_text(json.dumps(data,sort_keys=True,allow_nan=False)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("name",choices=PINS)
    for argument in ("archive","out"):
        p.add_argument(argument,type=Path)
    p.add_argument("--reverse",action="store_true")
    a=p.parse_args()
    audit(a.name,a.archive,a.out,a.reverse)
