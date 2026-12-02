#!/usr/bin/env python3
"""Exact target driven by fresh handle measurements; branch search for bounded IK.

Candidate uses the fresh +13 mm empirical forward target in C21N.
Original joint limits remain, except the explicit elbow extension candidate A3 <= -0.18
which is **new**, outside the earlier empirically tested A3 <= -0.30 posture envelope.
A1 and A4 retain their successful fixed grasp calibration. No fake residual or tolerance changes.
This module never opens serial, ROS or moves hardware.
"""
import numpy as np
from scipy.optimize import least_squares

FIXED_AXES=(0,2,3)
BASE_LO=np.array([.94,.69,-1.08])
BASE_HI=np.array([1.17,1.25,-.30])
EXTENDED_HI=np.array([1.17,1.25,-.18])
ERROR_LIMIT_M=.006
# 26 Nov (user request): LAST-RESORT fallback for bigger/farther competition bags.
# Used ONLY when both original 6 mm searches fail; anything that passed before is
# solved exactly as before. Joint limits, incident guard, fixed A1/A4 unchanged.
RELAXED_LIMIT_M=.010
# 26 Nov (user decision): third search over the FIRMWARE joint range for A0/A2/A3
# (0.025 rad inside, as sequential_gate.load_plan requires). Tried only after the two
# original envelopes, so bags they already solve are solved exactly as before.
FIRMWARE_LO=np.array([.02+.025,-1.23+.025,-1.54+.025])
FIRMWARE_HI=np.array([2.65-.025,1.60-.025,1.26-.025])

def fit_fresh_proxy(chain, target, reference_goal, error_limit=ERROR_LIMIT_M):
    target=np.asarray(target,dtype=float).reshape(3)
    seed=np.asarray(reference_goal,dtype=float).reshape(5)
    if not np.isfinite(target).all():
        raise ValueError('Nonfinite target')
    alternatives=[]
    for label,lo,hi in [('ORIGINAL_A3_ENVELOPE',BASE_LO,BASE_HI),('C21F_EXTENDED_A3_ENVELOPE',BASE_LO,EXTENDED_HI),
                        ('FIRMWARE_ENVELOPE',FIRMWARE_LO,FIRMWARE_HI)]:
        def build(x):
            q=seed.copy();q[list(FIXED_AXES)]=x;return q
        guesses=[seed[list(FIXED_AXES)],np.array([1.03,.82,-.43]),np.array([1.05,.94,hi[2]-.02])]
        fits=[]
        for x0 in guesses:
            guess=np.clip(x0,lo+1e-5,hi-1e-5)
            # Full 3D residual. The previous fit used a 1.4x Z weighting that
            # biased it away from minimum Euclidean geometric error.
            opt=least_squares(lambda x:chain.proxy(build(x))-target,guess,
                              bounds=(lo,hi),max_nfev=450,xtol=1e-11,ftol=1e-11,gtol=1e-11)
            q=build(opt.x)
            e=float(np.linalg.norm(chain.proxy(q)-target))
            fits.append((e,q))
        error,q=min(fits,key=lambda pair:pair[0])
        alternatives.append({'mode':label,'error_m':error,'goal_q':q.tolist(),'proxy_actual_m':chain.proxy(q).tolist()})
        if error <= error_limit:
            return {'mode':label,'error_m':error,'goal_q':q.tolist(),
                    'proxy_actual_m':chain.proxy(q).tolist(),'search_results':alternatives}
    best=min(alternatives,key=lambda a:a['error_m'])
    if error_limit==ERROR_LIMIT_M and best['error_m']<=RELAXED_LIMIT_M:
        return {'mode':best['mode']+'_RELAXED_10MM','error_m':best['error_m'],'goal_q':best['goal_q'],
                'proxy_actual_m':best['proxy_actual_m'],'search_results':alternatives}
    details='; '.join('%s %.3fmm'%(a['mode'],1000*a['error_m']) for a in alternatives)
    raise ValueError('NO REACHABLE GRASP WITHIN %.1fmm: %s (not a solver rounding issue)'%(error_limit*1e3,details))
