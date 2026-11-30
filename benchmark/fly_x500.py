"""Loopback-only PX4 SITL flight controller. No evaluator truth input."""
import argparse
import asyncio
import json
import math
import os
from pathlib import Path
from mavsdk import System
from mavsdk.offboard import OffboardError, PositionNedYaw
from routes import catalog,validate_route,length

async def first(stream,predicate,timeout):
    async def wait():
        async for value in stream:
            if predicate(value):return value
        raise RuntimeError("telemetry ended")
    return await asyncio.wait_for(wait(),timeout)
async def enter_offboard(drone, hold):
    # MAVSDK may stop automatic setpoint transmission on a non-Offboard
    # heartbeat before start(). Prime explicitly, then set and start without
    # a sleep between the RPCs. Retry only the transient entry failures.
    for attempt in range(3):
        for _ in range(40):
            await drone.offboard.set_position_ned(hold)
            await asyncio.sleep(.05)
        await drone.offboard.set_position_ned(hold)
        try:
            await drone.offboard.start()
            return
        except OffboardError as exc:
            result = exc._result.result
            print("OFFBOARD_ENTRY_RETRY", attempt + 1, str(result), flush=True)
            if attempt == 2 or getattr(result, "name", "") not in (
                "NO_SETPOINT_SET", "COMMAND_DENIED"
            ):
                raise

async def fly(out,world,route,seed):
    if os.environ.get("M11_SIM_ONLY")!="1":raise RuntimeError("simulation only")
    points=None
    if route:
        c=catalog();spec=c["routes"][world][route];validate_route(world,spec,c["shared_clearance_m"])
        points=spec["points"]
        if points[0]!=[0,0] or points[-1]!=[0,0]:raise ValueError("expected common origin loop")
    drone=System()
    await drone.connect(system_address="udpin://127.0.0.1:14540")
    await first(drone.core.connection_state(),lambda x:x.is_connected,90)
    await first(drone.telemetry.health(),lambda x:x.is_global_position_ok and x.is_home_position_ok and x.is_local_position_ok,120)
    start=await first(drone.telemetry.position_velocity_ned(),lambda x:True,10)
    origin=start.position
    for _ in range(60):
        if (out/"flight-ready").exists():break
        await asyncio.sleep(1)
    else:raise RuntimeError("recorder not ready")
    armed=False;success=False;error=None;targets=[]
    try:
        await drone.action.set_takeoff_altitude(1.5)
        await drone.action.arm();armed=True
        await drone.action.takeoff()
        await first(drone.telemetry.position_velocity_ned(),lambda p:p.position.down_m<origin.down_m-1.15,45)
        await enter_offboard(drone, PositionNedYaw(origin.north_m,origin.east_m,origin.down_m-1.5,0.))
        # Same XY waypoint list as ground robots, ENU -> NED. Stop at
        # each corner to avoid cutting through obstacles. No truth feedback.
        # Bound simulator speed and acceleration to a gentle nominal flight.
        if route:
            await drone.param.set_param_float("MPC_XY_VEL_MAX",1.0)
            await drone.param.set_param_float("MPC_ACC_HOR_MAX",1.0)
        for east,north in (points[1:] if route else ((1.5,0.),(1.5,1.5),(0.,0.))):
            target=(origin.north_m+north,origin.east_m+east,origin.down_m-1.5)
            await drone.offboard.set_position_ned(PositionNedYaw(*target,0.))
            p=await first(drone.telemetry.position_velocity_ned(),lambda v:math.dist((v.position.north_m,v.position.east_m,v.position.down_m),target)<(.22 if route else .25) and (not route or math.hypot(v.velocity.north_m_s,v.velocity.east_m_s)<.35),90 if route else 45)
            targets.append({"goal_xy":[east,north],"target_ned":target,"controller_position_ned":[p.position.north_m,p.position.east_m,p.position.down_m]})
            print("X500_WAYPOINT",json.dumps(targets[-1]),flush=True)
        await drone.offboard.stop()
        await drone.action.land()
        await first(drone.telemetry.in_air(),lambda x:not x,45)
        success=True;armed=False
    except Exception as e:error=str(e)
    finally:
        if armed:
            try:await asyncio.wait_for(drone.action.land(),5)
            except Exception:pass
        report={"success":success,"error":error,"targets":targets,"world":world,"route":route,"seed":seed,
                "planned_length_m":length(points) if route else None,"reference":"PX4 internal estimated NED, control only"}
        tmp=out/"flight-result.tmp";tmp.write_text(json.dumps(report,indent=2)+"\n");tmp.replace(out/"flight-result.json")
        print("PX4_SITL_FLIGHT_RESULT",json.dumps(report),flush=True)
    if not success:raise RuntimeError(error)
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--output",type=Path,required=True)
    p.add_argument("--world",default="calibration_arena");p.add_argument("--route");p.add_argument("--seed",type=int,default=0)
    a=p.parse_args();asyncio.run(fly(a.output,a.world,a.route,a.seed))
