#!/usr/bin/env python3
"""C21N experimental 5-joint IK, OFFLINE READ-ONLY.

Reads the exact C21N fresh-target logic and MoveIt offline model.
Writes NO c21_fresh_plan.json; sends NO serial/motor/gripper commands.
A mathematical candidate is NOT safe or authorized for C21MOVE.
"""
import os
import sys
import json
import math
import time
import argparse
from pathlib import Path
from datetime import datetime, timezone
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent
# Original C21N reference and earlier successful MODEL-only grasp.
EARLIER_PLAN_Q = np.array([1.080535, -1.2, 0.778436, -0.18, 1.6013], dtype=float)
BASE_LO = np.array([.94, -1.205, .69, -1.08, 1.40], dtype=float)
BASE_HI = np.array([1.17, -.70, 1.25, -.18, 1.70], dtype=float)
POSITION_LIMIT_M = .006
ORIENTATION_LIMIT_DEG = 12.0  # Conservative hypothesis around prior model grasp; not physical calibration


def orientation_deg(chain, q, reference_rotation):
    rot = chain.fk(q)[:3, :3]
    return math.degrees(Rotation.from_matrix(reference_rotation.T @ rot).magnitude())


def find_candidates(chain, target, guard, max_results=4):
    target = np.asarray(target, dtype=float)
    ref_rot = chain.fk(EARLIER_PLAN_Q)[:3, :3]
    original = np.array([1.0736048885981044, -1.2, .9305379603766826,
                         -.6044361506238767, 1.6013], dtype=float)
    seeds = [
        EARLIER_PLAN_Q,
        original,
        [1.09, -1.10, .85, -.35, 1.58],
        [1.11, -1.00, .95, -.48, 1.53],
        [1.10, -.85, .80, -.55, 1.45],
        [1.16, -1.18, 1.06, -.18, 1.65],
    ]
    found = []
    for weight in (0.0, .008, .025, .055):
        for seed in seeds:
            x0 = np.clip(np.asarray(seed, dtype=float), BASE_LO + 1e-7, BASE_HI - 1e-7)
            def residual(q):
                pos = chain.proxy(q) - target
                # Orientation penalty keeps the reference grasp facing roughly the same direction.
                rot_error = Rotation.from_matrix(ref_rot.T @ chain.fk(q)[:3, :3]).as_rotvec()
                # Small regularizer discourages drifting far from earlier proposed grasp.
                return np.r_[pos, rot_error * weight, (q - EARLIER_PLAN_Q) * .0001]
            opt = least_squares(residual, x0, bounds=(BASE_LO, BASE_HI),
                                max_nfev=280, xtol=1e-9, ftol=1e-9, gtol=1e-9)
            q = np.asarray(opt.x)
            position_error_m = float(np.linalg.norm(chain.proxy(q) - target))
            orient_deg = float(orientation_deg(chain, q, ref_rot))
            forbidden = guard(q.tolist())
            rec = dict(q=q.tolist(), error_mm=position_error_m * 1000,
                       orientation_deg=orient_deg, guard_reason=str(forbidden) if forbidden else '',
                       eligible=bool(position_error_m <= POSITION_LIMIT_M
                                     and orient_deg <= ORIENTATION_LIMIT_DEG and not forbidden),
                       weight=weight)
            if not any(np.max(np.abs(np.asarray(old['q']) - q)) < .002 for old in found):
                found.append(rec)
    found.sort(key=lambda r: (not r['eligible'], r['error_mm'], r['orientation_deg']))
    return found[:max_results], found


def guarded_sweep(start, goal, guard):
    q = np.array(start, dtype=float)
    for joint in (0, 2, 4, 3, 1):
        nxt = q.copy(); nxt[joint] = goal[joint]
        n = max(2, math.ceil(abs(float(nxt[joint] - q[joint])) / .004))
        for k in range(n+1):
            test = q.copy(); test[joint] = q[joint] + (nxt[joint] - q[joint]) * k / n
            reason = guard(test.tolist())
            if reason:
                return f'APPROACH A{joint} sample {k}/{n}: {reason}'
        q = nxt
    return ''


def main():
    parser = argparse.ArgumentParser(description='READ-ONLY five-axis IK diagnostic; never enables execution')
    parser.add_argument('--full-audit', action='store_true', help='check full cyclic paths with offline MoveIt; can take time')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '37':
        raise RuntimeError('Set ROS_DOMAIN_ID=37 (offline MoveIt only)')
    # Keep exact C21N modules and transform; do not silently invent calibration.
    from plan_fresh_moveit import (REFERENCE_MID, REFERENCE_PROXY,
                                   E, OLD_E_PROXY, READY)
    from dynamic_target_c21e import fresh_empirical_target
    from lateral_c21k import corrected_target, LEFT_M
    from sequential_gate_c20k import guard
    from fk_core import Chain
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rcl_interfaces.msg import ParameterType

    detection = json.loads((ROOT / 'c21_live_detection.json').read_text())
    base = detection['/arm_orbbec/contacts_base_readonly']['payload']
    camera = detection['/task1/arm_camera/bag_grasp_candidates']['payload']
    ready = json.loads((ROOT / 'c21_live_ready.json').read_text())
    age = (datetime.now(timezone.utc) - datetime.fromisoformat(ready['capture_utc'])).total_seconds()
    if not (0 <= age <= 180):
        raise RuntimeError('READY/camera snapshot older than 3 minutes; refresh via ./PLAN_FRESH.sh')
    if base['status'] != 'BOTH_CONTACTS_MEASURED' or camera['status'] != 'BOTH_CONTACTS_MEASURED':
        raise RuntimeError('Two DIRECT contacts required; do not use estimated or missing contacts')
    q0 = np.asarray(ready['q'][:5], dtype=float)
    if max(abs(q0 - READY)) > .03 or abs(float(ready['q'][5]) - .04) > .003:
        raise RuntimeError('Current snapshot not READY with gripper OPEN')
    if guard(q0.tolist()):
        raise RuntimeError('READY fails original incident guard: ' + str(guard(q0.tolist())))
    L = np.asarray(base['left_base_xyz_m'], dtype=float)
    R = np.asarray(base['right_base_xyz_m'], dtype=float)
    midpoint = (L + R) / 2
    target, delta, shift = fresh_empirical_target(midpoint, REFERENCE_MID, REFERENCE_PROXY)
    target, offset = corrected_target(target, L, R, LEFT_M)
    print('===== C21N 5-JOINT OFFLINE IK TEST =====')
    print('Live READY:', q0.round(6).tolist())
    print('Measured midpoint:', midpoint.round(6).tolist())
    print('C21N corrected grasp proxy target:', target.round(6).tolist())
    print('A0-A4 will all vary within conservative exploratory bounds.')
    print('Allowed model posture drift:', ORIENTATION_LIMIT_DEG, 'degrees from earlier model grasp')
    print('WARNING: camera/arm mount and physical shield clearance are NOT verified.')

    rclpy.init()
    node = rclpy.create_node('c21n_five_joint_ik_offline_readonly')
    try:
        client = node.create_client(GetParameters, '/move_group/get_parameters')
        if not client.wait_for_service(timeout_sec=12):
            raise RuntimeError('Offline MoveIt /move_group/get_parameters not available on domain37')
        req = GetParameters.Request(names=['allow_trajectory_execution', 'moveit_manage_controllers',
                                           'robot_description', 'robot_description_semantic'])
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=15)
        if not future.done() or future.exception():
            raise RuntimeError('Offline MoveIt parameters unavailable')
        params = future.result().values
        if len(params) != 4:
            raise RuntimeError('Missing offline MoveIt parameters')
        exe, ctrl, robot_desc, semantic = params
        if exe.type != ParameterType.PARAMETER_BOOL or exe.bool_value \
           or ctrl.type != ParameterType.PARAMETER_BOOL or ctrl.bool_value:
            raise RuntimeError('OFFLINE EXECUTION IS NOT DISABLED: refusing test')
        chain = Chain(robot_desc.string_value)
        if np.linalg.norm(chain.proxy(E) - OLD_E_PROXY) > .002:
            raise RuntimeError('URDF differs from C21N historical reference; STOP')
        import xml.etree.ElementTree as ET
        group = ET.fromstring(semantic.string_value).find("group[@name='arm']")
        if group is None or group.find('chain') is None or group.find('chain').get('tip_link') != 'gripper_base':
            raise RuntimeError('Unexpected MoveIt planning group')
        shown, all_candidates = find_candidates(chain, target, guard, 6)
        for i, result in enumerate(shown, 1):
            status = 'KINEMATIC PASS' if result['eligible'] else 'REJECT'
            print(f"{i}. [{status}] error={result['error_mm']:.2f}mm, "
                  f"orientation delta={result['orientation_deg']:.1f}deg, "
                  f"guard={result['guard_reason'] or 'OK'}")
            print('   A0-A4:', [round(v, 6) for v in result['q']])
        passing = []
        for result in all_candidates:
            if result['eligible']:
                reason = guarded_sweep(q0, np.asarray(result['q']), guard)
                if not reason:
                    passing.append(result)
                else:
                    print('REJECT: ordered APPROACH violates guard:', reason)
        if not passing:
            print('RESULT: NO CONSERVATIVE 5-JOINT KINEMATIC + GUARD SOLUTION')
        else:
            best = passing[0]
            print('RESULT: 5-JOINT KINEMATIC + GUARD CANDIDATE FOUND')
            print('Candidate A0-A4:', [round(v, 6) for v in best['q']])
            print(f"Position error {best['error_mm']:.2f}mm; "
                  f"model orientation delta {best['orientation_deg']:.1f}deg")
            if args.full_audit:
                # Match production's full sequential cycle. This is an OFFLINE model check,
                # not a guarantee of actual physical shield/handle clearance.
                from moveit_msgs.srv import GetStateValidity
                from sensor_msgs.msg import JointState
                from fk_core import JOINTS
                svc = node.create_client(GetStateValidity, '/check_state_validity')
                if not svc.wait_for_service(timeout_sec=12):
                    raise RuntimeError('Offline MoveIt collision service missing')
                q = q0.copy(); nchecked = 0
                def check_state(state, label):
                    nonlocal nchecked
                    forbidden = guard(state.tolist())
                    if forbidden:
                        raise RuntimeError(f'{label} violates guard: {forbidden}')
                    js = JointState(); js.name = list(JOINTS) + ['left_finger_joint']
                    js.position = [float(v) for v in state] + [.04]
                    sr = GetStateValidity.Request(); sr.group_name='arm'; sr.robot_state.joint_state = js
                    fut = svc.call_async(sr); rclpy.spin_until_future_complete(node, fut, timeout_sec=8)
                    if not fut.done() or fut.exception():
                        raise RuntimeError('MoveIt collision service failed at ' + label)
                    nchecked += 1
                    if not fut.result().valid:
                        raise RuntimeError('MoveIt collision at ' + label)
                def move_one(axis, val, tag):
                    nonlocal q
                    prev = q.copy(); n = max(2, math.ceil(abs(float(val-q[axis])) / .004))
                    for i in range(n+1):
                        s = prev.copy(); s[axis] = prev[axis] + (val-prev[axis]) * i/n
                        check_state(s, f'{tag} A{axis} {i}/{n}')
                    q[axis] = val
                check_state(q, 'READY')
                for axis in (0,2,4,3,1): move_one(axis, best['q'][axis], 'APPROACH')
                for v in (-1.185,-1.170,-1.050,-.700,-1.050,-1.170,-1.185,-1.2):
                    move_one(1,v,'LIFT_AND_LOWER')
                for axis in (1,3,4,2,0): move_one(axis, READY[axis], 'RETURN')
                print('OFFLINE MOVEIT FULL-CYCLE PASS:', nchecked, 'states')
            else:
                print('FULL MOVEIT COLLISION AUDIT NOT PERFORMED. Use --full-audit to check.')
        print('NO EXECUTABLE PLAN CREATED. NO SERIAL OR MOTOR COMMANDS. DO NOT ISSUE C21MOVE.')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print('[C21N 5-JOINT DIAGNOSTIC BLOCKED]', str(exc), file=sys.stderr)
        sys.exit(2)
