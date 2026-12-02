#!/usr/bin/env python3
"""Read-only simulation of the exact user-reported HOMED -> READY transition."""
from home_ready_gate_c21g import HomeReadyGate, HOME_SWITCH_POSE, READY, classify_start, physical_limit_guard
from sequential_gate_c20k import guard
q=list(HOME_SWITCH_POSE)+[.04]
assert guard(q[:5]) is not None  # old C21G bug reproduced
assert classify_start(q)=='SWITCH_HOME'
c=HomeReadyGate(q[:5]);now=5.0
cmds,notes=c.request(now,2,q,now,True,False)
assert cmds==['?'] and c.phase=='WAIT_SOURCE'
cmds,_=c.on_info(now+.01,'I control Serial; CAN online',2,q,now+.01)
assert cmds==['V 1.00']
cmds,_=c.on_info(now+.02,'I speed scale 1.00',2,q,now+.02)
assert cmds==['A 0 1.060000'],cmds
sent=list(cmds)
for k in range(10000):
    now+=.05
    assert c.phase!='ABORTED',f'ABORTED stage {c.index}'
    if c.phase=='DONE':break
    if c.phase=='MOVING':
        j=(0,1,2,3,4)[c.index];goal=READY[j]
        q[j]+=(goal-q[j])*.25
        if abs(goal-q[j])<.0003:q[j]=goal
    assert physical_limit_guard(q[:5]) is None
    cmds,_=c.tick(now,2,q,now,'Serial',now)
    sent += [v for v in cmds if v.startswith('A ')]
assert c.phase=='DONE',c.phase
assert sent==['A 0 1.060000','A 1 -0.350000','A 2 0.900000','A 3 -1.500000','A 4 -0.200000'],sent
assert max(abs(q[i]-READY[i]) for i in range(5))<.009
assert guard(q[:5]) is None
for p in [(1.05,.3,-1.2,1.25,-1.51),(.05,-1.4,-1.2,-1.3,-1.5),(.05,.3,-1.2,1.25,3.0)]:
    try:HomeReadyGate(p)
    except (ValueError,AssertionError):pass
    else:raise AssertionError('unexpected start accepted: '+repr(p))
r=HomeReadyGate(HOME_SWITCH_POSE)
assert not r.request(1.,2,list(HOME_SWITCH_POSE)+[.005],1.,True,False)[0]
assert not r.request(1.,2,list(HOME_SWITCH_POSE)+[.04],1.,False,False)[0]
print('C21I PASS: exact A0,A1,A2,A3,A4 homed -> READY sequence, firmware limits, known incident guard, encoder-gated staging')
print('NO SERIAL OR MOTOR ACCESS')
