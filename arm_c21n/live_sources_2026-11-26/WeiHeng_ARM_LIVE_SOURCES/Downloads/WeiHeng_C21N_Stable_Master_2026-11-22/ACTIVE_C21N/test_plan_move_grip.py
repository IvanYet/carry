#!/usr/bin/env python3
"""Offline state-machine simulation; does not open ROS or serial."""
import ast
from pathlib import Path
for f in Path(__file__).resolve().parent.glob('*.py'):
    ast.parse(f.read_text(), filename=str(f))
from cycle_gate_c21g import MoveGripCycle
from home_ready_gate_c21g import HomeReadyGate,READY
from sequential_gate_c20k import guard
q=list(READY)+[.04]
plan={'start':list(READY),'goal':[1.047068,-1.2,.978929,-.630214,1.6013]}
c=MoveGripCycle(plan)
now=1.
assert c.request(now,2,q,now,True)[0]==['?']
assert c.on_info(now+.01,'I control Serial',2,q,now+.01)[0]==['V 1.00']
assert c.on_info(now+.02,'I speed scale 1.00',2,q,now+.02)[0][0].startswith('A 0 ')
now+=.02
for _ in range(15000):
    now+=.05
    if c.phase=='AWAIT_ALIGNMENT':break
    assert c.phase!='ABORTED',c.last_error
    if c.phase=='MOVING':
        kind,j,target=c.stage
        k=j if kind=='A' else 5
        q[k]+=(target-q[k])*.24
        if abs(target-q[k])<.0003:q[k]=target
    c.tick(now,2,q,now,'Serial',now)
assert c.phase=='AWAIT_ALIGNMENT',c.phase
assert abs(q[5]-.04)<.003,'arm movement unexpectedly auto-closed gripper'
assert c.confirm_grip(now,2,q,now,True)[0]==[],'confirm grip should not work before close'
assert c.confirm_alignment(now,2,q,now,True)[0][0].startswith('P ')
for _ in range(15000):
    now+=.05
    if c.phase=='AWAIT_GRIP':break
    assert c.phase!='ABORTED',c.last_error
    if c.phase=='MOVING':
        kind,j,target=c.stage;k=j if kind=='A' else 5
        q[k]+=(target-q[k])*.24
        if abs(target-q[k])<.0003:q[k]=target
    c.tick(now,2,q,now,'Serial',now)
assert c.phase=='AWAIT_GRIP',c.phase
assert abs(q[5]-.005)<.003
# Complete remaining originally working lift/lower/release/READY workflow.
for _ in range(20000):
    now+=.05
    if c.phase=='DONE':break
    assert c.phase!='ABORTED',c.last_error
    if c.phase=='AWAIT_GRIP':
        c.confirm_grip(now,2,q,now,True)
        continue
    if c.phase=='AWAIT_SUPPORT':
        c.confirm_supported(now,2,q,now,True)
        continue
    if c.phase=='MOVING':
        kind,j,target=c.stage;k=j if kind=='A' else 5
        q[k]+=(target-q[k])*.24
        if abs(target-q[k])<.0003:q[k]=target
    c.tick(now,2,q,now,'Serial',now)
assert c.phase=='DONE',c.phase
assert max(abs(q[k]-READY[k]) for k in range(5))<.009
assert abs(q[5]-.04)<.003
# Reject alignment command when not actually at joint goal.
d=MoveGripCycle(plan)
d.phase='AWAIT_ALIGNMENT';qbad=list(READY)+[.04]
assert d.confirm_alignment(now,2,qbad,now,True)[0]==['X']
# Already READY is a no-motion C21READY, avoids a new sequence.
g=HomeReadyGate(READY)
assert g.request(now,2,list(READY)+[.04],now,True,False)[0]==['?']
assert g.on_info(now+.01,'I control Serial',2,list(READY)+[.04],now+.01)[0]==['V 1.00']
assert g.on_info(now+.02,'I speed scale 1.00',2,list(READY)+[.04],now+.02)[0]==['X']
# Test dynamic READY from a non-READY but guarded homed pose.
home=[1.05,-.8,.85,-1.4,-.21,.04]
assert guard(home[:5]) is None
rh=HomeReadyGate(home[:5]);now=1.
assert rh.request(now,2,home,now,True,False)[0]==['?']
assert rh.on_info(now+.01,'I control Serial',2,home,now+.01)[0]==['V 1.00']
assert rh.on_info(now+.02,'I speed scale 1.00',2,home,now+.02)[0][0].startswith('A 0 ')
for _ in range(15000):
    now+=.05
    if rh.phase=='DONE':break
    assert rh.phase!='ABORTED',rh.phase
    if rh.phase=='MOVING':
        j=(0,1,2,3,4)[rh.index];t=READY[j]
        home[j]+=(t-home[j])*.23
        if abs(home[j]-t)<.0003:home[j]=t
    rh.tick(now,2,home,now,'Serial',now)
assert rh.phase=='DONE',rh.phase
print('C21G PASS: post-home READY, fresh-plan approach, alignment pause, separate grip, full cycle, abort safeguards')
print('NO SERIAL, ROS OR MOTOR ACCESS')
