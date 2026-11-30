"""Generate explicit platform-specific route-control parameters."""
import argparse
from pathlib import Path
import yaml
def config(robot):
    data=yaml.safe_load(Path("robots/nav2/turtlebot3.yaml").read_text())
    ns={"jackal":"j100_0000","ridgeback":"r100_0000"}[robot]
    data["controller_server"]["ros__parameters"]["enable_stamped_cmd_vel"]=True
    cost=data["local_costmap"]["local_costmap"]["ros__parameters"]
    # Conservative circumscribed footprint; geometric route clearance is 1m.
    cost["robot_radius"]=.45 if robot=="jackal" else .65
    layer=cost["obstacle_layer"]
    scan=layer.pop("scan")
    names=["scan0"]+(["scan1"] if robot=="ridgeback" else [])
    layer["observation_sources"]=" ".join(names)
    for i,n in enumerate(names):
        layer[n]=dict(scan,topic=f"/{ns}/sensors/lidar2d_{i}/scan")
    return data
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--robot",choices=["jackal","ridgeback"],required=True)
    p.add_argument("--output",type=Path,required=True);a=p.parse_args()
    a.output.write_text(yaml.safe_dump(config(a.robot),sort_keys=False))
