"""Nav2 fixed-route simulation driver. Controller reference is isolated from evaluated odometry.
Never launch on a physical robot. No reference pose/odom/TF in recorded sensor bag.
"""
import argparse
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped,PoseStamped
from nav_msgs.msg import Odometry,Path as NavPath
from nav2_msgs.action import FollowPath
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from action_msgs.msg import GoalStatus
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster,Buffer
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from rclpy.time import Time
from routes import catalog,dense_segment,length,validate_route
from evaluator import yaw

def ns(t):return t.sec*10**9+t.nanosec
def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def quaternion(q,a):q.z=math.sin(a/2);q.w=math.cos(a/2)
def main():
    p=argparse.ArgumentParser();p.add_argument("--world",required=True);p.add_argument("--route",required=True)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--robot",choices=["turtlebot3","jackal","ridgeback"],default="turtlebot3");a=p.parse_args()
    c=catalog();route=c["routes"][a.world][a.route];validate_route(a.world,route,c["shared_clearance_m"])
    points=route["points"]
    rclpy.init();node=rclpy.create_node("benchmark_nav2_driver")
    tf=TransformBroadcaster(node);static=StaticTransformBroadcaster(node)
    mount=TransformStamped();mount.header.frame_id="route_base";mount.child_frame_id="base_scan"
    mount.transform.translation.x=-.064;mount.transform.translation.z=.121;mount.transform.rotation.w=1.
    ns_robot={"jackal":"j100_0000","ridgeback":"r100_0000"}.get(a.robot)
    model=ns_robot+"/robot" if ns_robot else "turtlebot3_waffle_pi"
    mount_buffer=Buffer()
    mount_sub=None
    if ns_robot:
        def on_static(msg):
            for t in msg.transforms:mount_buffer.set_transform_static(t,"clearpath_description")
        qos=QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        mount_sub=node.create_subscription(TFMessage,"/"+ns_robot+"/tf_static",on_static,qos)
    else:static.sendTransform(mount)
    pub=node.create_publisher(Odometry,"/route_control/odom",10)
    state={"pose":None,"stamp":None,"travel":0.,"previous":None}
    def truth(m):
        for t in m.transforms:
            if ns_robot:
                if t.child_frame_id.lstrip("/")!=model:continue
            elif t.child_frame_id.split("/")[-1].split("::")[-1]!=model:continue
            ts=ns(t.header.stamp);old=state["stamp"]
            if ts<=0 or (old is not None and ts<=ns(old)):continue
            x,y=t.transform.translation.x,t.transform.translation.y
            q=t.transform.rotation;h=yaw([q.x,q.y,q.z,q.w]);prev=state["pose"]
            od=Odometry();od.header.stamp=t.header.stamp;od.header.frame_id="route_world";od.child_frame_id="route_base"
            od.pose.pose.position.x=x;od.pose.pose.position.y=y;quaternion(od.pose.pose.orientation,h)
            if prev is not None:
                dt=(ts-ns(old))/1e9
                dx,dy=x-prev[0],y-prev[1]
                od.twist.twist.linear.x=(math.cos(h)*dx+math.sin(h)*dy)/dt
                od.twist.twist.linear.y=(-math.sin(h)*dx+math.cos(h)*dy)/dt
                od.twist.twist.angular.z=wrap(h-prev[2])/dt
                state["travel"]+=math.hypot(dx,dy)
            state["pose"]=(x,y,h);state["stamp"]=t.header.stamp
            tr=TransformStamped();tr.header=od.header;tr.child_frame_id=od.child_frame_id
            tr.transform.translation.x=x;tr.transform.translation.y=y;tr.transform.rotation=od.pose.pose.orientation
            tf.sendTransform(tr);pub.publish(od)
    sub=node.create_subscription(TFMessage,"/benchmark/truth",truth,qos_profile_sensor_data)
    client=node.create_client(ChangeState,"/controller_server/change_state")
    action=ActionClient(node,FollowPath,"/follow_path")
    results=[];success=False;error=None
    def wait(predicate,timeout):
        end=time.monotonic()+timeout
        while not predicate():
            if time.monotonic()>end:raise RuntimeError("route controller timeout")
            rclpy.spin_once(node,timeout_sec=.02)
    def result(f,timeout):
        wait(f.done,timeout)
        return f.result()
    try:
        wait(lambda:state["pose"] is not None and client.service_is_ready() and (a.output/"route-ready").exists(),120)
        if ns_robot:
            frames=["lidar2d_0_laser"]+(["lidar2d_1_laser"] if a.robot=="ridgeback" else [])
            wait(lambda:all(mount_buffer.can_transform("base_link",f,Time()) for f in frames),30)
            transforms=[]
            for f in frames:
                t=mount_buffer.lookup_transform("base_link",f,Time())
                t.header.frame_id="route_base";transforms.append(t)
            static.sendTransform(transforms)
            (a.output/"controller-mounts.json").write_text(json.dumps([
                dict(frame=t.child_frame_id,xyz=[t.transform.translation.x,t.transform.translation.y,t.transform.translation.z],
                     quat_xyzw=[t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w])
                for t in transforms],indent=2)+"\n")
        for i in (Transition.TRANSITION_CONFIGURE,Transition.TRANSITION_ACTIVATE):
            req=ChangeState.Request();req.transition.id=i
            if not result(client.call_async(req),60).success:raise RuntimeError("Nav2 lifecycle failed")
        wait(action.server_is_ready,30)
        before=state["travel"]
        for index,(start,end) in enumerate(zip(points,points[1:]),1):
            h=math.atan2(end[1]-start[1],end[0]-start[0])
            path=NavPath();path.header.frame_id="route_world";path.header.stamp=state["stamp"]
            for x,y in dense_segment(start,end):
                pose=PoseStamped();pose.header=path.header
                pose.pose.position.x=x;pose.pose.position.y=y;quaternion(pose.pose.orientation,h)
                path.poses.append(pose)
            goal=FollowPath.Goal();goal.path=path;goal.controller_id="FollowPath";goal.goal_checker_id="goal_checker"
            handle=result(action.send_goal_async(goal),30)
            if not handle.accepted:raise RuntimeError("Nav2 rejected segment")
            future=handle.get_result_async()
            try:done=result(future,math.dist(start,end)/.12+120)
            except Exception:
                handle.cancel_goal_async();raise
            miss=math.dist(state["pose"][:2],end)
            row={"segment":index,"goal":end,"actual":state["pose"][:2],"error_m":miss,
                 "action_status":done.status,"error_code":done.result.error_code}
            results.append(row);print("NAV2_ROUTE_SEGMENT",json.dumps(row),flush=True)
            if done.status!=GoalStatus.STATUS_SUCCEEDED or done.result.error_code!=0 or miss>.35:
                raise RuntimeError("Nav2 segment failed")
        travel=state["travel"]-before
        if travel<.90*length(points) or travel>1.35*length(points):raise RuntimeError("travel length outside route envelope")
        success=True
    except Exception as e:error=str(e)
    finally:
        report={"success":success,"world":a.world,"route":a.route,"planned_length_m":length(points),
                "actual_travel_m":state["travel"],"segments":results,"error":error,
                "controller_reference":"isolated simulator truth, not estimated odometry"}
        tmp=a.output/"route-result.tmp";tmp.write_text(json.dumps(report,indent=2)+"\n");tmp.replace(a.output/"route-result.json")
        print("NAV2_ROUTE_RESULT",json.dumps(report),flush=True)
        node.destroy_node();rclpy.shutdown()
    if not success:raise RuntimeError(error)
if __name__=="__main__":main()
