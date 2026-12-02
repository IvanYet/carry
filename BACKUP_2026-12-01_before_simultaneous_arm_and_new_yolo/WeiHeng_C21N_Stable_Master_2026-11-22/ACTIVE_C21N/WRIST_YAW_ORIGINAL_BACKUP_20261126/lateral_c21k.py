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

def adaptive_forward_pullback_m(left_base,right_base):
    L=np.asarray(left_base,dtype=float).reshape(3);R=np.asarray(right_base,dtype=float).reshape(3)
    extra=float(np.linalg.norm(L[:2]-R[:2]))-REF_GAP_H_M
    if extra<=GAP_DEADBAND_M:
        return 0.0
    return min(FORWARD_PULLBACK_PER_M*extra,MAX_FORWARD_PULLBACK_M)

def adaptive_left_m(left_base,right_base):
    L=np.asarray(left_base,dtype=float).reshape(3);R=np.asarray(right_base,dtype=float).reshape(3)
    gap=float(np.linalg.norm(L[:2]-R[:2]))
    extra=gap-REF_GAP_H_M
    if extra<=GAP_DEADBAND_M:
        return LEFT_M
    return min(LEFT_M+extra,MAX_LEFT_M)

def left_offset_from_contacts(left_base,right_base,offset_m=LEFT_M):
    L=np.asarray(left_base,dtype=float).reshape(3)
    R=np.asarray(right_base,dtype=float).reshape(3)
    if not np.isfinite(L).all() or not np.isfinite(R).all():
        raise ValueError('Invalid contacts')
    if not 0.010 <= offset_m <= MAX_LEFT_M:
        raise ValueError('Correction must be between 10 and %d mm' % round(MAX_LEFT_M*1000))
    horizontal=L[:2]-R[:2]
    norm=float(np.linalg.norm(horizontal))
    if norm<.05 or norm>.11:
        raise ValueError('Cannot infer camera-left in base frame: horizontal contact separation invalid')
    v=np.array([horizontal[0]/norm,horizontal[1]/norm,0.0],float)*offset_m
    return v

def corrected_target(target,left_base,right_base,offset_m=LEFT_M):
    t=np.asarray(target,dtype=float).reshape(3)
    shift=left_offset_from_contacts(left_base,right_base,offset_m)
    return t+shift,shift
