#!/usr/bin/env python3
"""Offline-only regression. Does not connect to ESP32."""
from cycle_gate_c21v7 import MoveGripCycle
from cycle_gate_c21 import READY
from v7_path import TARGET,GRIP,pose_path,firmware_guard
plan={'start':list(READY),'goal':[1.04,-1.2,.95,-.70,1.6013]}
try:MoveGripCycle(plan)
except ValueError as e:assert 'certificate' in str(e)
else:raise AssertionError('default should still require certificate')
c=MoveGripCycle(plan,certificate=None,experimental=True)
assert TARGET==(1.06,.2,.4,-1.5,-.2),TARGET
assert c.v7_experimental and len(c.v7_forward)>100
assert c.v7_forward[-1][2]==.4
assert all(firmware_guard(q) is None for q in c.v7_forward)
assert GRIP==.005
print('PASS: explicit operator-trial opt-in allows V7 without audit file')
print('PASS: default still demands audit, A2 target .400, firmware/incident guards intact')
print('OFFLINE ONLY: no serial, no ROS, no physical collision validation')
