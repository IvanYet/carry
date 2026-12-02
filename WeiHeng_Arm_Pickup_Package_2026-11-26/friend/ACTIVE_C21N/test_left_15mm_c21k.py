#!/usr/bin/env python3
"""Offline-only test of C21K lateral target geometry."""
import numpy as np
from pathlib import Path
from lateral_c21k import left_offset_from_contacts, corrected_target
from dynamic_target_c21e import fresh_empirical_target
from fk_core import Chain
from fresh_ik_c21f import fit_fresh_proxy
L=[.2492911107317407,.504976121464032,-.11987245084863629]
R=[.3125126498727421,.464466311533825,-.11539758905620773]
t=np.array([.3525374604177117,.5628098785650644,-.03484666043503014])
out,delta=corrected_target(t,L,R)
assert np.isclose(np.linalg.norm(delta),.015)
assert abs(delta[2])<1e-15
assert np.dot(delta[:2],(np.array(L)-np.array(R))[:2])>0
assert np.allclose(out,t+delta)
# Prior scanned pose confirms the lateral correction still permits a bounded IK candidate.
chain=Chain(Path(__file__).with_name('reference_arm_model.urdf').read_text())
ref=np.array([1.0736048885981044,-1.2,.9305379603766826,-.6044361506238767,1.6013])
sol=fit_fresh_proxy(chain,out,ref)
assert sol['error_m']<=.006
print('C21K PASS: camera-left 15.0mm, base shift',np.round(delta,5).tolist(),
      'old-scan IK error',round(sol['error_m']*1000,3),'mm')
print('C21K PASS: preserves 6mm IK gate and C21F extended-envelope search; NO motors, ROS or serial')
