"""Loopback-only PX4 SITL flight controller. No evaluator truth input."""
import argparse
import asyncio
import json
import math
import os
from pathlib import Path
from mavsdk import System
from mavsdk.offboard import PositionNedYaw

async def first(stream,predicate,timeout):
    async def wait():
        async for value in stream:
            if predicate(value):return value
        raise RuntimeError("telemetry ended")
    return await asyncio.wait_for(wait(),timeout)
async def fly(out):
    if os.environ.get("M11_SIM_ONLY")!="1":raise RuntimeError("simulation only")
    drone=System()
    await drone.connect(system_address="udpin://127.0.0.1:14540")
    await first(drone.core.connection_state(),lambda x:x.is_connected,90)
    await first(drone.telemetry.health(),lambda x:x.is_global_position_ok and x.is_home_position_ok,120)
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
        await drone.offboard.set_position_ned(PositionNedYaw(origin.north_m,origin.east_m,origin.down_m-1.5,0.))
        await asyncio.sleep(1)
        await drone.offboard.start()
        for east,north in ((1.5,0.),(1.5,1.5),(0.,0.)):
            target=(origin.north_m+north,origin.east_m+east,origin.down_m-1.5)
            await drone.offboard.set_position_ned(PositionNedYaw(*target,0.))
            p=await first(drone.telemetry.position_velocity_ned(),lambda v:math.dist((v.position.north_m,v.position.east_m,v.position.down_m),target)<.25,45)
            targets.append({"target_ned":target,"controller_position_ned":[p.position.north_m,p.position.east_m,p.position.down_m]})
        await drone.offboard.stop()
        await drone.action.land()
        await first(drone.telemetry.in_air(),lambda x:not x,45)
        success=True;armed=False
    except Exception as e:error=str(e)
    finally:
        if armed:
            try:await asyncio.wait_for(drone.action.land(),5)
            except Exception:pass
        report={"success":success,"error":error,"targets":targets,"reference":"PX4 internal estimated NED, control only"}
        tmp=out/"flight-result.tmp";tmp.write_text(json.dumps(report,indent=2)+"\n");tmp.replace(out/"flight-result.json")
        print("PX4_SITL_FLIGHT_RESULT",json.dumps(report),flush=True)
    if not success:raise RuntimeError(error)
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--output",type=Path,required=True);a=p.parse_args();asyncio.run(fly(a.output))
