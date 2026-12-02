#!/usr/bin/env python3
"""Wei Heng C21N V7 coordinated HOLD pose, path certificate identifiers.

Pure data and kinematics-independent joint planning; never opens serial or ROS.
The P commands used by the controller approximate this path with short,
encoder-confirmed full-pose steps rather than jumping directly to its endpoint.
"""
import hashlib
import json
import math

TARGET = (1.060000, 0.200000, 0.400000, -1.500000, -0.200000)
GRIP = .005
V6_HOLD_A1 = -.700
MAX_AXIS_INCREMENT = .012
MAX_FEEDBACK_DEVIATION = .026
# The physical firmware's actual hardware joint limits, *not* the C20J grasp corridor.
FIRMWARE_LIMITS = ((.02,2.65),(-1.60,.30),(-1.23,1.60),(-1.54,1.26),(-1.55,3.14))


def firmware_guard(q):
    if len(q)<5 or not all(math.isfinite(x) for x in q[:5]):
        return 'invalid/nonfinite V7 joint feedback'
    for j,(lo,hi) in enumerate(FIRMWARE_LIMITS):
        if not lo-.008 <= q[j] <= hi+.008:
            return 'A%d outside ESP32 firmware limits'%j
    if q[1]<-1.10 and q[3]<-1.15:
        return 'forbidden C20C2 A1/A3 physical collision combination'
    return None


def pose_path(grasp_goal):
    if len(grasp_goal)!=5:raise ValueError('expected exactly five grasp joint values')
    start=tuple(float(v) for v in grasp_goal)
    start=(start[0],V6_HOLD_A1,*start[2:])
    if firmware_guard(start) or firmware_guard(TARGET):raise ValueError('V7 start/end violates firmware or incident guard')
    step=max(abs(a-b) for a,b in zip(start,TARGET))
    count=max(2,math.ceil(step/MAX_AXIS_INCREMENT))
    result=[]
    for i in range(count+1):
        t=i/count
        q=tuple(a+(b-a)*t for a,b in zip(start,TARGET))
        if firmware_guard(q):raise ValueError('V7 joint guard failed at sample '+str(i))
        result.append(q)
    result[-1] = TARGET
    return result


def path_key(goal):
    data={'revision':'V7_SIMULTANEOUS_A2_040_V1',
          'grasp_q':[round(float(x),8) for x in goal],
          'target_q':list(TARGET), 'grip_m':GRIP,
          'step':MAX_AXIS_INCREMENT}
    return hashlib.sha256(json.dumps(data,sort_keys=True,separators=(',',':')).encode()).hexdigest()


def validate_audit_receipt(receipt, goal, plan_hash):
    if not isinstance(receipt,dict) or receipt.get('status')!='PASSED':
        raise ValueError('V7 attached-bag/shield collision audit missing or failed')
    if receipt.get('path_key') != path_key(goal) or receipt.get('plan_sha256') != plan_hash:
        raise ValueError('V7 audit is not for this exact fresh bag/IK plan')
    if not receipt.get('attached_bag_checked') or not receipt.get('measured_shield_checked'):
        raise ValueError('V7 audit lacks attached bag or measured front-shield geometry')
    if receipt.get('checked_states',0) < 2*(len(pose_path(goal))-1):
        raise ValueError('V7 audit insufficient path samples')
    if receipt.get('motion_execution_enabled') is not False:
        raise ValueError('V7 audit must be produced with MoveIt hardware execution disabled')
    return receipt
