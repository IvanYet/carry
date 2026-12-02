#!/usr/bin/env python3
"""Offline regression only: reproduces latest measured fresh target."""
import numpy as np
from pathlib import Path
from fk_core import Chain
from fresh_ik_c21f import fit_fresh_proxy
from sequential_gate_c20k import guard
root=Path(__file__).resolve().parent
chain=Chain(root/'reference_arm_model.urdf')
ref=np.array([1.0736048885981044,-1.2,.9305379603766826,-.6044361506238767,1.6013])
assert np.linalg.norm(chain.proxy(ref)-[.3020887286089328,.5491227387317361,-.04555420044336177])<.002
# Exact target copied from observed failed C21E planning transcript, no fabricated measurement.
target=np.array([.3525374604177117,.5628098785650644,-.03484666043503014])
fit=fit_fresh_proxy(chain,target,ref)
assert fit['mode']=='C21F_EXTENDED_A3_ENVELOPE'
assert fit['search_results'][0]['error_m']>.006
assert fit['error_m']<.006
q=fit['goal_q']
assert -.30 < q[3] <= -.18+1e-8, q
assert guard(q) is None,guard(q)
assert abs(q[1]+1.2)<1e-8 and abs(q[4]-1.6013)<1e-8
print('C21F FRESH IK TEST PASS; old guard error %.2f mm; new error %.2f mm'%(fit['search_results'][0]['error_m']*1000,fit['error_m']*1000))
print('New bounded IK q:',np.round(q,6).tolist())
print('NOT A MOVEIT OR PHYSICAL CLEARANCE PASS — no ROS or motor access')
