#!/usr/bin/env python3
"""Run vendor WF_TRON1A MuJoCo dynamics + CPU ONNX policy without SDK or GUI."""
import argparse
from contextlib import nullcontext
import hashlib
import importlib.util
import json
import math
import subprocess
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import mujoco
import numpy as np

from wheel_support import SupportProbe
from fault_support import CASES, Fault
from passive_range import PROFILES, RATE_NS, SENSOR_NAMES, fixture_xml

ROBOT_SHA = "8e44031d1e7aebb54e493f100c9d10a6963d9855"
POLICY_SHA = "f15f78343a6ac0e908720a26b3dc4d8a5efc6843"
RL_TYPE = "isaaclab"
ROBOT_TYPE = "WF_TRON1A"


class LocalTransport:
    """Only an actuator command holder. There is no socket or hardware route."""

    cmd = None

    def subscribeRobotState(self, callback):
        self.on_joints = callback

    def subscribeImuData(self, callback):
        self.on_imu = callback

    def subscribeSensorJoy(self, callback):
        pass

    def subscribeDiagnosticValue(self, callback):
        pass

    def publishRobotCmd(self, command):
        self.cmd = command


def upstream_controller(path):
    # Vendor controller imports SDK data types even though update() just needs
    # mutable fields and callbacks. Never import or load the vendor binary SDK.
    names = (
        "limxsdk", "limxsdk.robot", "limxsdk.robot.Rate", "limxsdk.robot.Robot",
        "limxsdk.robot.RobotType", "limxsdk.datatypes",
    )
    for name in names:
        sys.modules[name] = ModuleType(name)
        if "." in name:
            parent, child = name.rsplit(".", 1)
            setattr(sys.modules[parent], child, sys.modules[name])
    types = sys.modules["limxsdk.datatypes"]
    types.RobotCmd = types.RobotState = types.SensorJoy = types.DiagnosticValue = SimpleNamespace
    types.ImuData = lambda: SimpleNamespace(quat=[0.0, 0.0, 0.0, 1.0])
    spec = importlib.util.spec_from_file_location("vendor_wheelfoot", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.WheelfootController


def verify_checkout(path, expected):
    cmd = ["git", "-C", str(path)]
    if subprocess.check_output(cmd + ["rev-parse", "HEAD"], text=True).strip() != expected:
        raise ValueError(f"wrong revision at {path}; expected {expected}")
    if subprocess.check_output(cmd + ["status", "--porcelain"], text=True).strip():
        raise ValueError(f"dirty upstream checkout at {path}")


def capture(robot, policy, out, wheel_support_eval=False, fault_case=None, range_profile=None,
            holdout_trajectory=False):
    verify_checkout(robot, ROBOT_SHA)
    verify_checkout(policy, POLICY_SHA)
    xml = robot / "pointfoot" / ROBOT_TYPE / "xml/robot.xml"
    controller_dir = policy / "controllers"
    model_root = controller_dir / "model"
    model = (mujoco.MjModel.from_xml_path(str(xml.resolve())) if range_profile is None
             else mujoco.MjModel.from_xml_string(fixture_xml(xml, range_profile)))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    robot_io = LocalTransport()
    controller = upstream_controller(controller_dir / "WheelfootController.py")(
        str(model_root), robot_io, ROBOT_TYPE, RL_TYPE, True,
    )
    joints = [model.joint(name) for name in controller.joint_names]
    # Upstream's hardware stand-up sequence is not a reliable fixture. Begin
    # unsupported on level ground in the neutral model pose, with one mm
    # clearance below both wheels. No constraints or post-start resets.
    wheels = [model.geom(f"wheel_{side}_collision") for side in ("L", "R")]
    clearances = [data.geom(g.id).xpos[2] - g.size[0] for g in wheels]
    if not math.isclose(*clearances, abs_tol=1e-6):
        raise ValueError("neutral wheel plane not level")
    data.qpos[2] += 0.001 - clearances[0]
    mujoco.mj_forward(model, data)
    controller.mode = "WALK"
    qidx = [int(j.qposadr[0]) for j in joints]
    vidx = [int(j.dofadr[0]) for j in joints]
    actuators = [model.actuator(name).id for name in controller.joint_names]
    if len(actuators) != 8 or len(set(actuators)) != 8:
        raise ValueError("unexpected train configuration")
    steps_per_sample = round(1 / (controller.loop_frequency * model.opt.timestep))
    if not math.isclose(steps_per_sample * model.opt.timestep, 1 / controller.loop_frequency):
        raise ValueError("nonintegral physics/controller rate ratio")
    base = data.body("base_Link")
    output_period = 1 / controller.loop_frequency
    out.mkdir(parents=True, exist_ok=True)
    initial_z_m = float(data.qpos[2])
    up_cos = []
    knots = {}
    probe = SupportProbe(model) if wheel_support_eval else None
    fault = Fault(fault_case, model, model.geom('floor').id, *(g.id for g in wheels)) if fault_case else None
    support_log = ((out / "wheel_support_eval.jsonl").open("w") if probe else nullcontext())

    range_log = ((out / "range_observations.jsonl").open("w") if range_profile else nullcontext())
    with range_log as ranging, (out / "sensors.jsonl").open("w") as sensor_log, (out / "truth.jsonl").open("w") as truth_log, support_log as evaluation:
        for i in range(12 * controller.loop_frequency):
            t = i * output_period
            if fault is not None:
                fault.update(round(t * 1000))
                # Deterministic in-plane disturbance only in the low-traction fixture.
                data.xfrc_applied[model.body('base_Link').id, 0] = 70.0 if fault.active and fault_case == 'both_low_traction' else 0.0
                mujoco.mj_forward(model, data)
            stamp = round(data.time * 1e9)
            q = data.qpos[qidx].tolist()
            dq = data.qvel[vidx].tolist()
            gyro = data.sensor("gyro").data.tolist()
            accel = data.sensor("acc").data.tolist()
            imu_quat = data.sensor("quat").data.tolist()
            robot_io.on_joints(SimpleNamespace(q=q, dq=dq, stamp=stamp))
            robot_io.on_imu(SimpleNamespace(quat=imu_quat, gyro=gyro, acc=accel, stamp=stamp))
            # Predetermined commands, no ground-truth feedback to the policy.
            controller.commands[:] = (
                0.25 if 3 <= t < 9 else 0.0,
                0.0,
                0.35 if 6 <= t < 9 else 0.0,
            )
            if holdout_trajectory:
                controller.commands[:] = (
                    .19 if 2.8 <= t < 8.6 else 0.,
                    0.,
                    -.23 if 3.2 <= t < 6.8 else 0.,
                )
            controller.update()
            cmd = robot_io.cmd

            # Log truth only to the independent evaluator file. The measured
            # export does not carry fixture orientation or any causal GT input.
            pose = base.xpos.tolist()
            truth_quat = base.xquat.tolist()
            yaw = math.atan2(base.xmat[3], base.xmat[0])
            append = lambda f, x: f.write(json.dumps(x, allow_nan=False) + "\n")
            if ranging is not None and stamp % RATE_NS == PROFILES[range_profile][2]:
                append(ranging, dict(stamp_ns=stamp, imu_quat_wxyz=imu_quat,
                                     range_m=[float(data.sensor(name).data[0]) for name in SENSOR_NAMES]))
            append(sensor_log, dict(stamp_ns=stamp, q=q, dq=dq, gyro=gyro, accel=accel))
            append(truth_log, dict(stamp_ns=stamp, position=pose, quat_wxyz=truth_quat))
            if probe is not None:
                append(evaluation, probe.read(model, data, stamp))
            up_cos.append(float(base.xmat[8]))
            if i in (3 * controller.loop_frequency, 6 * controller.loop_frequency, 9 * controller.loop_frequency):
                knots[round(t)] = (np.asarray(pose[:2]), yaw)
            # Simulate true substep PD update with held policy targets.
            for _ in range(steps_per_sample):
                torques = (
                    np.asarray(cmd.Kp) * (np.asarray(cmd.q) - data.qpos[qidx])
                    + np.asarray(cmd.Kd) * (np.asarray(cmd.dq) - data.qvel[vidx])
                    + np.asarray(cmd.tau)
                )
                if not np.isfinite(torques).all():
                    raise ValueError("non-finite torque")
                data.ctrl[actuators] = torques
                mujoco.mj_step(model, data)
            # Ensure state-derived sensors and world transforms are synchronized
            # with the resulting state, not the previous substep.
            mujoco.mj_forward(model, data)
    heading = knots[3][1]
    displacement = knots[6][0] - knots[3][0]
    turn = knots[9][1] - knots[6][1]
    model_hashes = {
        kind: hashlib.sha256((model_root / ROBOT_TYPE / "policy" / RL_TYPE / f"{kind}.onnx").read_bytes()).hexdigest()
        for kind in ("policy", "encoder")
    }
    summary = dict(
        platform=ROBOT_TYPE, simulator="mujoco", simulator_version=mujoco.__version__,
        robot_sha=ROBOT_SHA, controller_sha=POLICY_SHA, model_sha256=model_hashes,
        sample_rate_hz=controller.loop_frequency, joint_names=controller.joint_names,
        imu_site="imu", position_units="m", accel_units="m/s^2", gyro_units="rad/s",
        min_up_cos=min(up_cos), initial_z_m=initial_z_m,
        forward_distance_m=float(displacement @ [math.cos(heading), math.sin(heading)]),
        turn_rad=math.atan2(math.sin(turn), math.cos(turn)),
    )
    if probe is not None:
        summary["wheel_geometry"] = probe.geometry
    if holdout_trajectory:
        summary["trajectory"] = "turn_holdout"
    if range_profile is not None:
        summary["range_fixture"] = range_profile
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot", type=Path)
    parser.add_argument("policy", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--wheel-support-eval", action="store_true",
                        help="record a separate simulator-only wheel support evaluator stream")
    parser.add_argument('--fault-eval', choices=CASES, help='simulation-only perturbation; separate evaluator required')
    parser.add_argument("--range-profile", choices=PROFILES, help="opt in to the simulation-only ranging fixture")
    parser.add_argument("--holdout-trajectory", action="store_true")
    args = parser.parse_args()
    if args.fault_eval and not args.wheel_support_eval:
        parser.error('--fault-eval requires --wheel-support-eval')
    capture(args.robot, args.policy, args.output, wheel_support_eval=args.wheel_support_eval, fault_case=args.fault_eval,
            range_profile=args.range_profile, holdout_trajectory=args.holdout_trajectory)


if __name__ == "__main__":
    main()
