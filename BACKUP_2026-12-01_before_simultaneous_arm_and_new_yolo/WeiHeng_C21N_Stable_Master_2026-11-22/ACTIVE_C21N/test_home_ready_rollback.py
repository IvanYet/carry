#!/usr/bin/env python3
"""OFFLINE ONLY: exercise the ACTUAL installed C21N guard using known ESP32 J2 feedback."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from home_ready_gate_c21g import HomeReadyGate, classify_start, READY, ARRIVAL_TOL, arrival_tolerance
from sequential_gate_c20k import guard

home=[.0475,.3003,-1.2004,1.2590,-1.5152]
a0stopped=[1.0511,.3003,-1.2004,1.2590,-1.5152]
assert classify_start(home)=='SWITCH_HOME'
assert classify_start(a0stopped)=='PARTIAL_A0'
assert abs(arrival_tolerance(0)-.020)<1e-9  # 28 Nov (user): was .012
assert classify_start([1.0762,.3003,-1.2004,1.2590,-1.5152])=='PARTIAL_A0'  # 28 Nov overshoot case
assert all(abs(arrival_tolerance(i)-.008)<1e-9 for i in range(1,5))
assert HomeReadyGate(home).start_mode=='SWITCH_HOME'
assert HomeReadyGate(a0stopped).start_mode=='PARTIAL_A0'
# From interrupted A0, skip the already settled A0 and stage exactly A1.
g=HomeReadyGate(a0stopped)
cmds, notes=g.request(1.,2,a0stopped+[.04],1.,True,False)
assert cmds==['?'],(cmds,notes)
cmds,_=g.on_info(1.01,'I control Serial; CAN online',2,a0stopped+[.04],1.01)
assert cmds==['V 1.00'],cmds
cmds,_=g.on_info(1.02,'I speed scale 1.00',2,a0stopped+[.04],1.02)
assert cmds==['A 1 -0.350000'],cmds
# Starting from switch HOME still commands A0 first.
f=HomeReadyGate(home)
f.request(1.,2,home+[.04],1.,True,False)
f.on_info(1.01,'I control Serial; CAN online',2,home+[.04],1.01)
cmds,_=f.on_info(1.02,'I speed scale 1.00',2,home+[.04],1.02)
assert cmds==['A 0 1.060000'],cmds
# A0 at 1.0511 must settle for >=0.55s, and then A1 begins.
partial=list(home)+[.04];partial[0]=1.0511
cmds,_=f.tick(1.20,2,partial,1.20,'Serial',1.20)
assert not any(c.startswith('A 1 ') for c in cmds)
cmds,_=f.tick(1.80,2,partial,1.80,'Serial',1.80)
assert cmds==['A 1 -0.350000'],cmds
# Unsafe/unrelated joint configurations must still fail.
for bad in [
 [1.50,.3003,-1.2004,1.2590,-1.5152],
 [1.0511,.30,-1.00,1.2590,-1.5152],
 [1.0511,.30,-1.2004,.900,-1.5152],
 [1.0511,.304,-1.2004,1.2590,-1.5152],
]:
 try:HomeReadyGate(bad)
 except (ValueError,AssertionError):pass
 else:raise AssertionError('Unsafe joint combination unexpectedly accepted '+str(bad))
assert guard(READY) is None
print('C21N OFFLINE REGRESSION PASS: home, interrupted A0, near-limit A1 readback, A0 settle, guards')
print('NO SERIAL / ROS / MOTOR MOVEMENT')
