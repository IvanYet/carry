#!/usr/bin/env python3
"""C21K: 15mm lateral target correction in *camera-labeled handle-left* direction.

The base-link left vector derives from fresh converter LEFT/RIGHT contact positions.
This is a lateral empirical tweak, NOT camera-extrinsic calibration. No hardware access.
"""
import numpy as np
LEFT_M = .015

def left_offset_from_contacts(left_base,right_base,offset_m=LEFT_M):
    L=np.asarray(left_base,dtype=float).reshape(3)
    R=np.asarray(right_base,dtype=float).reshape(3)
    if not np.isfinite(L).all() or not np.isfinite(R).all():
        raise ValueError('Invalid contacts')
    if not 0.010 <= offset_m <= 0.020:
        raise ValueError('Correction must be between 10 and 20 mm')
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
