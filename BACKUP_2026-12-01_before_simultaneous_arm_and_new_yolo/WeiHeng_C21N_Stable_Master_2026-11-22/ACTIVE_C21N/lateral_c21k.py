#!/usr/bin/env python3
"""C21K: 15mm lateral target correction in *camera-labeled handle-left* direction.

The base-link left vector derives from fresh converter LEFT/RIGHT contact positions.
This is a lateral empirical tweak, NOT camera-extrinsic calibration. No hardware access.
"""
import numpy as np
LEFT_M = .015
# 26 Nov (user request, bigger competition bags): adaptive extension. The validated
# 15 mm applies to the friend's bag (horizontal contact gap 75.1 mm). For wider handles
# the grasp keeps the same distance from the LEFT contact: +1 mm per mm of extra gap.
# First real big-bag try (gap ~100 mm) missed 2-3 cm to the robot's right with 15 mm.
REF_GAP_H_M = .0751
GAP_DEADBAND_M = .003
MAX_LEFT_M = .050

# 26 Nov second big-bag try: lateral OK with adaptive_left_m, but the pads went 2-3 cm PAST
# the handle (too far forward). Extra pull-back along the original C21N forward direction,
# applied AFTER the unchanged +13 mm C21N target: 1.1 mm per mm of extra handle gap
# (22.9 mm extra gap -> ~25 mm). Friend's bag (no extra gap) -> 0 mm, unchanged.
FORWARD_PULLBACK_PER_M = 1.1
MAX_FORWARD_PULLBACK_M = .040

# 28 Nov (user: "for whatever reason, make it dynamic"): the fixed 50-110 mm handle-gap window
# refused the competition bag at 115 mm (it measured 106-117 mm across runs), and the fixed
# 50 mm / 40 mm caps stopped the adaptation for wider bags. Now everything follows the measured
# gap: any gap from MIN_GAP_M (two distinct handles) to MAX_GAP_M (nonsense guard) is accepted,
# and the caps grow with the bag (never past half the gap = the handle itself).
# Backup: DYNAMIC_HANDLE_GAP_ORIGINAL_BACKUP_20261128
MIN_GAP_M = .020
MAX_GAP_M = .400


def _gap_m(left_base,right_base):
    L=np.asarray(left_base,dtype=float).reshape(3);R=np.asarray(right_base,dtype=float).reshape(3)
    return float(np.linalg.norm(L[:2]-R[:2]))


def max_left_m(gap):
    return max(MAX_LEFT_M, gap/2)


def max_pullback_m(gap):
    return max(MAX_FORWARD_PULLBACK_M, gap/2)

def adaptive_forward_pullback_m(left_base,right_base):
    L=np.asarray(left_base,dtype=float).reshape(3);R=np.asarray(right_base,dtype=float).reshape(3)
    gap=float(np.linalg.norm(L[:2]-R[:2]))
    extra=gap-REF_GAP_H_M
    if extra<=GAP_DEADBAND_M:
        return 0.0
    return min(FORWARD_PULLBACK_PER_M*extra,max_pullback_m(gap))

def adaptive_left_m(left_base,right_base):
    L=np.asarray(left_base,dtype=float).reshape(3);R=np.asarray(right_base,dtype=float).reshape(3)
    gap=float(np.linalg.norm(L[:2]-R[:2]))
    extra=gap-REF_GAP_H_M
    if extra<=GAP_DEADBAND_M:
        return LEFT_M
    return min(LEFT_M+extra,max_left_m(gap))

def left_offset_from_contacts(left_base,right_base,offset_m=LEFT_M):
    L=np.asarray(left_base,dtype=float).reshape(3)
    R=np.asarray(right_base,dtype=float).reshape(3)
    if not np.isfinite(L).all() or not np.isfinite(R).all():
        raise ValueError('Invalid contacts')
    horizontal=L[:2]-R[:2]
    norm=float(np.linalg.norm(horizontal))
    if norm<MIN_GAP_M or norm>MAX_GAP_M:
        raise ValueError('Cannot infer camera-left in base frame: horizontal contact separation %.0f mm '
                         'outside %.0f-%.0f mm' % (norm*1000, MIN_GAP_M*1000, MAX_GAP_M*1000))
    if not 0.010 <= offset_m <= max_left_m(norm):
        raise ValueError('Correction must be between 10 and %d mm' % round(max_left_m(norm)*1000))
    v=np.array([horizontal[0]/norm,horizontal[1]/norm,0.0],float)*offset_m
    return v

def corrected_target(target,left_base,right_base,offset_m=LEFT_M):
    t=np.asarray(target,dtype=float).reshape(3)
    shift=left_offset_from_contacts(left_base,right_base,offset_m)
    return t+shift,shift


# 26 Nov (user request, dynamic pickup): wrist A4 (roll about the gripper axis; it does
# not move the fingertip) follows the measured handle yaw. With the handle at the
# validated reference yaw, A4 stays exactly at the C21N value (1.6013).
MAX_HANDLE_YAW_DEV_DEG = 60.0
A4_FIRMWARE = (-1.55 + .025, 3.14 - .025)

def _jaw_yaw_deg(chain, q):
    import math
    R = chain.fk(q)[:3, :3]
    return math.degrees(math.atan2(R[1, 1], R[0, 1]))   # jaw closing axis = gripper local y

def _wrap90(d):
    return (d + 90.0) % 180.0 - 90.0   # jaws are symmetric: 180 deg apart is the same grip

def align_wrist_to_handle(chain, goal, handle_yaw_deg, ref_yaw_deg):
    """Return (A4, residual_deg): turn the jaws by the handle's deviation from the reference."""
    goal = np.asarray(goal, dtype=float).copy()
    dev = handle_yaw_deg - ref_yaw_deg
    if abs(dev) > MAX_HANDLE_YAW_DEV_DEG:
        raise ValueError('handle yaw %.1f deg off reference (> %.0f)' % (dev, MAX_HANDLE_YAW_DEV_DEG))
    want = _jaw_yaw_deg(chain, goal) + dev
    best = None
    for d in np.arange(-3.2, 3.2, 0.002):   # offsets from the C21N value; d=0 is included exactly
        a4 = goal[4] + round(d, 3)
        if not A4_FIRMWARE[0] <= a4 <= A4_FIRMWARE[1]:
            continue
        q = goal.copy(); q[4] = a4
        e = abs(_wrap90(_jaw_yaw_deg(chain, q) - want))
        # Among all wrist angles that match the handle (<0.5 deg), take the one CLOSEST to
        # the C21N wrist angle: the 180-deg-flipped solution would turn the gripper (and its
        # camera) over. 26 Nov: an earlier tie-break picked A4 -1.30 instead of 1.85.
        if e < 0.5 and (best is None or abs(a4 - goal[4]) < abs(best[1] - goal[4])):
            best = (None, a4, e)
    if best is None:
        raise ValueError('no wrist angle within firmware range matches the handle yaw')
    if abs(best[1] - goal[4]) > 1.3:
        raise ValueError('wrist would turn %.2f rad from C21N; refusing' % (best[1] - goal[4]))
    return float(best[1]), float(best[2])
