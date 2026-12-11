"""Offline rigid-body check of the frozen impact CLI with PyBullet 3.2.7."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

DT = .001
G = 9.80665
RADIUS = .09
MASS = 8.
DURATION = 3.
HERE = Path(__file__).resolve().parent

CASES = {
    'parked': ('rest', 0.),
    'steady': ('straight', 0.),
    'brake_ramp': ('brake_ramp', 0.),
    'brake_step': ('brake_step', 0.),
    'turn': ('turn', 0.),
    'floor_ridge': ('ridge', 0.),
    'front_barrier': ('wall', 0.),
    'stationary_side_push_slow': ('push', .55),
    'stationary_side_push_fast': ('push', 1.2),
    'stationary_front_push': ('push_x', .8),
}

def dot(a, b):
    return sum(x*y for x, y in zip(a, b))

def relative(pb, rot, vector):
    r = pb.getMatrixFromQuaternion(rot)
    return tuple(dot(r[i::3], vector) for i in range(3))

def setup(pb, kind, *, floor_friction=.9, ridge_height=.012):
    pb.setGravity(0, 0, -G)
    pb.setPhysicsEngineParameter(fixedTimeStep=DT, numSolverIterations=80,
                                 deterministicOverlappingPairs=1)

    def box(half, pos, mass=0.):
        shape = pb.createCollisionShape(pb.GEOM_BOX, halfExtents=half)
        return pb.createMultiBody(baseMass=mass, baseCollisionShapeIndex=shape,
                                  basePosition=pos)

    floor = box((7, 7, .05), (0, 0, -.05))
    pb.changeDynamics(floor, -1, lateralFriction=floor_friction)
    hull = pb.createCollisionShape(pb.GEOM_BOX, halfExtents=(.21, .145, .055))
    wheel = pb.createCollisionShape(
        pb.GEOM_CYLINDER, radius=RADIUS, height=.043,
        collisionFrameOrientation=pb.getQuaternionFromEuler((math.pi / 2, 0, 0)))
    positions = [(x, y, -.06) for x in (.145, -.145) for y in (.172, -.172)]
    robot = pb.createMultiBody(
        baseMass=MASS, baseCollisionShapeIndex=hull, basePosition=(0, 0, .15),
        linkMasses=[.22]*4, linkCollisionShapeIndices=[wheel]*4,
        linkVisualShapeIndices=[-1]*4, linkPositions=positions,
        linkOrientations=[(0, 0, 0, 1)]*4,
        linkInertialFramePositions=[(0, 0, 0)]*4,
        linkInertialFrameOrientations=[(0, 0, 0, 1)]*4,
        linkParentIndices=[0]*4, linkJointTypes=[pb.JOINT_REVOLUTE]*4,
        linkJointAxis=[(0, 1, 0)]*4)
    pb.changeDynamics(robot, -1, lateralFriction=.3, linearDamping=.01, angularDamping=.03)
    for wheel_index in range(4):
        pb.changeDynamics(robot, wheel_index, lateralFriction=.9, jointDamping=.002)

    target = None
    if kind == 'wall':
        target = box((.05, .4, .16), (.80, 0, .16))
    if kind == 'ridge':
        target = box((.024, .4, .011), (.66, 0, ridge_height-.011))
    if kind in ('push', 'push_x'):
        # A free heavy slider strikes from a known side; only initial velocity is set.
        pos = (0, .85, .075) if kind == 'push' else (.85, 0, .075)
        target = box((.10, .10, .075), pos, mass=12.)
        pb.changeDynamics(target, -1, lateralFriction=.01, linearDamping=0.)
    return robot, target

def simulate(case, phase=0):
    import pybullet as engine
    kind, strength = CASES[case]
    if engine.isConnected():
        raise RuntimeError('run the benchmark in its own process')
    engine.connect(engine.DIRECT)
    try:
        return _record(engine, kind, strength, phase)
    finally:
        engine.disconnect()

def _record(pb, kind, strength, phase, *, floor_friction=.9, ridge_height=.012,
            drive_speed=.58, motor_force=1.4, turn_duration=.20,
            wheel_phase=3, states_sink=None, command_sink=None, brake_tick=None):
    robot, target = setup(pb, kind, floor_friction=floor_friction, ridge_height=ridge_height)
    push = kind.startswith('push')
    stationary = push or kind == 'rest'
    imu, wheels, states = [], [], []
    last_angs = [0.]*4
    last_wheel_t = 0.
    contact = []
    previous_speed = 0.
    for tick in range(1, round(DURATION / DT)+1):
        t = tick * DT
        speed = drive_speed * min(max((t-.30) / .55, 0.), 1.)
        if (kind == 'brake_step' or (kind == 'wall' and brake_tick is not None)) and (
                tick >= (1500 if brake_tick is None else brake_tick)):
            speed = 0.
        if kind == 'brake_ramp' and t >= 1.5:
            speed *= max(0., 1.-(t-1.5)/.32)
        speeds = [speed]*4
        if kind == 'turn' and t >= 1.5:
            q = min(1., (t-1.5)/turn_duration)
            speeds = [speed*(1.-.7*q), speed*(1.+.7*q)] * 2
        if command_sink is not None:
            commanded = 0. if stationary else sum(speeds) / 4
            command_sink.append((t, previous_speed, commanded))
            previous_speed = commanded
        for i, vx in enumerate(speeds):
            pb.setJointMotorControl2(
                robot, i, pb.VELOCITY_CONTROL,
                targetVelocity=0. if stationary else vx / RADIUS,
                force=0. if stationary else motor_force)
        if tick == 550 and push:
            pb.resetBaseVelocity(target, (0, -strength, 0) if kind == 'push'
                                 else (-strength, 0, 0))
        pb.stepSimulation()
        _, attitude = pb.getBasePositionAndOrientation(robot)
        velocity, _ = pb.getBaseVelocity(robot)
        states.append((t, attitude, velocity))
        if target is not None:
            normal_force = sum(p[9] for p in pb.getContactPoints(robot, target))
            if normal_force > 1.:
                contact.append((tick, normal_force))
        # Exclude only initial simulator-only placement settling; drive begins at .30 s.
        if tick >= 200 and (tick-phase) % 5 == 0:
            previous = states[-6][2]
            a_world = [(v-u)/(.005) for v, u in zip(velocity, previous)]
            imu.append({'t': t, 'force': relative(pb, attitude,
                        (a_world[0], a_world[1], a_world[2]+G)),
                        'gravity': relative(pb, attitude, (0., 0., -G)),
                        'clipped': False})
        if (tick-wheel_phase) % 10 == 0:
            cpr = 2048
            angs = [round(s[0]*cpr/(2*math.pi))*2*math.pi/cpr
                    for s in pb.getJointStates(robot, list(range(4)))]
            if last_wheel_t:
                vx = RADIUS * sum(a-b for a,b in zip(angs,last_angs)) / (4*(t-last_wheel_t))
                wheels.append({'t': t, 'vx': vx})
            last_angs, last_wheel_t = angs, t

    if states_sink is not None:
        states_sink.extend(states)

    # These values are evaluation-only, not written into sensor recording.
    onset_tick = contact[0][0] if contact else None
    dv = None
    pre_speed = None
    if onset_tick is not None:
        _, att, before = states[max(0, onset_tick-2)]
        _, _, after = states[min(len(states)-1, onset_tick-1+40)]
        pre_speed = math.hypot(*before)
        dv = relative(pb, att, tuple(b-a for a,b in zip(before, after)))
    speed_before_command = math.hypot(*states[1498][2])
    speed_after_command = math.hypot(*states[1999][2])
    yaw_change = pb.getEulerFromQuaternion(states[-1][1])[2] - pb.getEulerFromQuaternion(states[1498][1])[2]
    return (
        {'frame': 'base_link', 'imu': imu, 'wheels': wheels},
        {'onset_s': onset_tick*DT if onset_tick else None, 'delta_v_mps': dv,
         'pre_speed_mps': pre_speed,
         'peak_contact_n': max((force for _, force in contact), default=0.),
         'speed_at_1_499_mps': speed_before_command,
         'speed_at_2_mps': speed_after_command, 'yaw_change_rad_1_499_to_3': yaw_change,
         'case_kind': kind, 'is_impact': kind in ('wall', 'push', 'push_x')})

def compare(phases=(0,)):
    res = {'truth': {}, 'modes': {m: {'misses': 0, 'false_alarms': 0,
            'cases': {}} for m in ('imu_only', 'imu_wheels')}}
    with tempfile.TemporaryDirectory() as td:
        recording = Path(td)/'recording.json'
        for phase in phases:
            for case in CASES:
                name = case if phase == 0 else f'{case}@{phase}ms'
                sensors, truth = simulate(case, phase)
                res['truth'][name] = truth
                recording.write_text(json.dumps(sensors, allow_nan=False), encoding='utf-8')
                run = subprocess.run(
                    [sys.executable, str(HERE/'imu_impact.py'), '--recording', str(recording)],
                    check=True, capture_output=True, text=True)
                for mode, events in json.loads(run.stdout).items():
                    row = res['modes'][mode]
                    alarms = [e for e in events if e['label']=='probable_impact']
                    onset = truth['onset_s']
                    matched = next((e for e in alarms if truth['is_impact'] and onset is not None
                                    and 0. <= e['start_s']-onset <= .040), None)
                    row['misses'] += int(truth['is_impact'] and matched is None)
                    row['false_alarms'] += len(alarms) - int(matched is not None)
                    out = {'events': events, 'detected': matched is not None}
                    if matched:
                        a, b = matched['delta_v'], truth['delta_v_mps']
                        denom = math.hypot(*a)*math.hypot(*b)
                        angle = math.degrees(math.acos(max(-1., min(1., dot(a,b)/denom)))) if denom else None
                        out.update(direction_error_deg=angle, latency_ms=1000*(matched['ready_s']-onset))
                    row['cases'][name] = out
    return res

def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--all-phases', action='store_true',
                     help='Sweep the five possible 1-ms IMU sampling phase offsets')
    args = cli.parse_args()
    print(json.dumps(compare(range(5) if args.all_phases else (0,)), indent=2, allow_nan=False))

if __name__ == '__main__':
    main()
