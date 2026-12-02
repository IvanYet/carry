#!/usr/bin/env python3
"""C21M: fresh base-frame midpoint with C20J empirical correction, 35mm shorter forward reach.

The original successful proxy contains a +48 mm forward advance. Subtract 35mm
along the SAME original base-frame forward unit vector to obtain +13 mm effective
forward correction, preserving all other reference offset components. This is a
fixed empirical adjustment, not a camera extrinsics calibration. Read-only math.
"""
import numpy as np

LEGACY_FORWARD_M = .048
RETREAT_FROM_LEGACY_M = .035
EFFECTIVE_FORWARD_M = LEGACY_FORWARD_M - RETREAT_FROM_LEGACY_M
# Original C20J successful forward direction in base_link XY, normalized below.
FORWARD_UNIT_BASE = np.array([0.5273628617781424, 0.8496401661981193, 0.0], dtype=float)
FORWARD_UNIT_BASE = FORWARD_UNIT_BASE / np.linalg.norm(FORWARD_UNIT_BASE)

def fresh_empirical_target(mid,reference_mid,successful_proxy):
    mid=np.asarray(mid,dtype=float).reshape(3)
    reference_mid=np.asarray(reference_mid,dtype=float).reshape(3)
    successful_proxy=np.asarray(successful_proxy,dtype=float).reshape(3)
    if not (np.isfinite(mid).all() and np.isfinite(reference_mid).all() and np.isfinite(successful_proxy).all()):
        raise ValueError('nonfinite base-frame coordinate in fresh target')
    delta=mid-reference_mid
    # Explicitly retract the fingertip proxy 35mm relative to previously successful
    # +48mm target while keeping its measured-height difference and current bag shift.
    target=successful_proxy+delta-RETREAT_FROM_LEGACY_M*FORWARD_UNIT_BASE
    return target,delta,float(np.linalg.norm(delta))
