from pathlib import Path
p=Path('headless.py')
s=p.read_text()
def rep(a,b):
 global s
 assert s.count(a)==1,a
 s=s.replace(a,b)
rep('from passive_range import PROFILES, RATE_NS, SENSOR_NAMES, fixture_xml', '''from passive_range import RATE_NS
from range_association import PROFILES, SENSOR_NAMES, fixture_xml''')
rep('                    .19 if 2.8 <= t < 8.6 else 0.,','                    .21 if 2.65 <= t < 8.45 else 0.,')
rep('                    -.23 if 3.2 <= t < 6.8 else 0.,','                    .19 if 3.05 <= t < 6.65 else 0.,')
rep('    with range_log as ranging,', '''    range_truth = ((out / "range_surface_truth.jsonl").open("w") if range_profile else nullcontext())
    with range_truth as surfaces, range_log as ranging,''')
rep('                append(ranging, dict(stamp_ns=stamp, imu_quat_wxyz=imu_quat,\n                                     range_m=[float(data.sensor(name).data[0]) for name in SENSOR_NAMES]))', '''                ranges=[float(data.sensor(name).data[0]) for name in SENSOR_NAMES]
                append(ranging,dict(stamp_ns=stamp,imu_quat_wxyz=imu_quat,range_m=ranges))
                labels=[]
                for name,measured in zip(SENSOR_NAMES,ranges,strict=True):
                    site=data.site(name)
                    id_out=np.array([-1],dtype=np.int32)
                    distance=mujoco.mj_ray(model,data,site.xpos,
                                           site.xmat.reshape(3,3)[:,2].copy(),
                                           None,True,int(model.site_bodyid[site.id]),id_out)
                    if not math.isclose(distance,measured,rel_tol=1e-10,abs_tol=1e-10):
                        raise RuntimeError(f"range truth inconsistent {name} {measured} {distance}")
                    labels.append(mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,int(id_out[0]))
                                  if id_out[0]>=0 else None)
                append(surfaces,dict(stamp_ns=stamp,geom_names=labels))''')
Path('capture_association.py').write_text(s)
