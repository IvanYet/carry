#!/usr/bin/env python3
"""Offline regression: exactly 35 mm backward from original +48 mm C20J; 20mm backward from C21M, preserving 15mm camera-left shift."""
import numpy as np
from pathlib import Path
from dynamic_target_c21e import fresh_empirical_target, FORWARD_UNIT_BASE, RETREAT_FROM_LEGACY_M, EFFECTIVE_FORWARD_M
from lateral_c21k import corrected_target
from fk_core import Chain
from fresh_ik_c21f import fit_fresh_proxy
from cycle_preflight_c21c import load_recent_plan
from datetime import datetime,timezone
import tempfile,json
refmid=np.array([.2613,.4856,-.1382]);refproxy=np.array([.3020887286089328,.5491227387317361,-.04555420044336177])
assert abs(np.linalg.norm(FORWARD_UNIT_BASE)-1)<1e-12
assert abs(EFFECTIVE_FORWARD_M-.013)<1e-12
L=np.array([.2492911107317407,.504976121464032,-.11987245084863629])
R=np.array([.3125126498727421,.464466311533825,-.11539758905620773])
mid=(L+R)/2
new,delta,_=fresh_empirical_target(mid,refmid,refproxy)
old=refproxy+(mid-refmid)
assert abs(np.linalg.norm(new-old)-.035)<1e-12
assert np.allclose(new-old,-.035*FORWARD_UNIT_BASE)
assert new[2]==old[2]
new_lateral,shift=corrected_target(new,L,R)
old_lateral,oldshift=corrected_target(old,L,R)
assert np.allclose(oldshift,shift)
assert np.allclose(new_lateral-old_lateral,-.035*FORWARD_UNIT_BASE)
# Explicitly confirm 20mm change from the previous C21M target.
previous_c21m = old_lateral-.015*FORWARD_UNIT_BASE
assert np.allclose(new_lateral-previous_c21m,-.020*FORWARD_UNIT_BASE)
assert abs(np.linalg.norm(new_lateral-previous_c21m)-.020)<1e-12
chain=Chain(Path(__file__).with_name('reference_arm_model.urdf').read_text())
seed=[1.0736048885981044,-1.2,.9305379603766826,-.6044361506238767,1.6013]
ik=fit_fresh_proxy(chain,new_lateral,seed)
assert ik['error_m']<=.006
print('C21N FORWARD13 PASS: -35mm along original forward, -20mm vs C21M, +15mm camera-left unchanged')
print('C21M reference candidate IK error mm:',round(ik['error_m']*1000,4))
print('NO SERIAL, ROS OR MOTOR COMMANDS')
