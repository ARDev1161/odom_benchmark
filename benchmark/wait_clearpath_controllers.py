"""Simulator-only readiness gate. No motion until both official controllers active.
Wait for original spawner, then retry only missing lifecycle transitions.
"""
import argparse
import time
import rclpy
from controller_manager_msgs.srv import ListControllers,LoadController,ConfigureController,SwitchController

def main():
    p=argparse.ArgumentParser();p.add_argument("--namespace",required=True);a=p.parse_args()
    rclpy.init();node=rclpy.create_node("benchmark_controller_gate")
    names=("joint_state_broadcaster","platform_velocity_controller")
    prefix="/"+a.namespace+"/controller_manager/"
    clients={key:node.create_client(cls,prefix+key) for key,cls in (
        ("list_controllers",ListControllers),("load_controller",LoadController),
        ("configure_controller",ConfigureController),("switch_controller",SwitchController))}
    def call(key,req,timeout=15):
        c=clients[key]
        if not c.wait_for_service(timeout_sec=timeout):raise RuntimeError(key+" unavailable")
        f=c.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=timeout)
        if not f.done():f.cancel();raise RuntimeError(key+" timeout")
        return f.result()
    def states():
        s={x.name:x.state for x in call("list_controllers",ListControllers.Request()).controller}
        print("CONTROLLER_STATE",s,flush=True)
        return s
    try:
        # Give the official launch spawner its normal timeout. A slow first
        # renderer/physics initialization must not consume the motion interval.
        deadline=time.monotonic()+90
        while time.monotonic()<deadline:
            try:
                s=states()
                if all(s.get(n)=="active" for n in names):
                    print("CLEARPATH_CONTROLLERS_ACTIVE",flush=True);return
            except RuntimeError as e:print(str(e),flush=True)
            time.sleep(2)
        for attempt in range(3):
            try:
                s=states()
                for n in names:
                    if n not in s:
                        req=LoadController.Request();req.name=n
                        if not call("load_controller",req,40).ok:raise RuntimeError("load "+n)
                s=states()
                for n in names:
                    if s.get(n)=="unconfigured":
                        req=ConfigureController.Request();req.name=n
                        if not call("configure_controller",req,40).ok:raise RuntimeError("configure "+n)
                s=states();missing=[n for n in names if s.get(n)!="active"]
                if missing:
                    if any(s.get(n)!="inactive" for n in missing):raise RuntimeError("not configured")
                    req=SwitchController.Request();req.activate_controllers=missing
                    req.strictness=SwitchController.Request.STRICT;req.activate_asap=True;req.timeout.sec=60
                    if not call("switch_controller",req,75).ok:raise RuntimeError("switch rejected")
                if all(states().get(n)=="active" for n in names):
                    print("CLEARPATH_CONTROLLERS_ACTIVE",flush=True);return
            except RuntimeError as e:print("CONTROLLER_RETRY",attempt,str(e),flush=True)
        raise RuntimeError("official wheel controllers not active")
    finally:node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
