#!/usr/bin/env python3
"""Offline regression, no ROS/serial/motor access."""
import numpy as np
from dynamic_target_c21e import fresh_empirical_target, FORWARD_UNIT_BASE, RETREAT_FROM_LEGACY_M
from fk_core import Chain
from sequential_gate_c20k import guard
from scipy.optimize import least_squares
from pathlib import Path
reference_mid=np.array([.2613,.4856,-.1382]); reference_proxy=np.array([.3020887286089328,.5491227387317361,-.04555420044336177])
new_mid=np.array([0.30983743653964974,0.4993922747517715,-0.11560119336261948])
proxy,delta,dist=fresh_empirical_target(new_mid,reference_mid,reference_proxy)
assert dist>.045, 'Regression did not exercise beyond old 45 mm cap'
assert np.allclose(proxy-reference_proxy,delta-RETREAT_FROM_LEGACY_M*FORWARD_UNIT_BASE,rtol=0,atol=1e-10)
assert np.allclose(proxy,new_mid+(reference_proxy-reference_mid)-RETREAT_FROM_LEGACY_M*FORWARD_UNIT_BASE,rtol=0,atol=1e-10)
assert np.all(np.isfinite(proxy))
print('C21E DYNAMIC TEST PASS: fresh midpoint drift %.2fmm, target %s'%(dist*1000,proxy.round(6).tolist()))
print('NO ROS, SERIAL OR MOTOR ACCESS')
