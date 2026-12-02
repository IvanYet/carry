#!/usr/bin/env python3
"""Offline regression of actual J2 0.0480,0.3001,-1.1996,1.2604,-1.5099."""
from home_ready_gate_c21g import HomeReadyGate, READY, ORDER, HOME_READBACK_EPS
import time
home=[.0480,.3001,-1.1996,1.2604,-1.5099,.0400]
assert ORDER==(0,1,2,3,4)
gate=HomeReadyGate(home[:5])
assert gate.start_mode=='SWITCH_HOME'
now=1.0
assert gate.request(now,2,home,now,True,False)[0]==['?']
assert gate.on_info(now+.01,'I control Serial; CAN online',2,home,now+.01)[0]==['V 1.00']
cmds,_=gate.on_info(now+.02,'I speed scale 1.00',2,home,now+.02)
assert cmds==['A 0 1.060000'],cmds
commands=cmds[:]
for i in range(14000):
    now+=.05
    if gate.phase=='DONE':break
    assert gate.phase!='ABORTED', (gate.index,gate.phase)
    if gate.phase=='MOVING':
        j=ORDER[gate.index]; target=READY[j]
        home[j]+=(target-home[j])*.25
        if abs(home[j]-target)<.0003:home[j]=target
    cmds,_=gate.tick(now,2,home,now,'Serial',now)
    commands.extend([c for c in cmds if c.startswith('A ')])
assert gate.phase=='DONE', gate.phase
assert commands==['A 0 1.060000','A 1 -0.350000','A 2 0.900000','A 3 -1.500000','A 4 -0.200000'], commands
# Reject anything materially outside firmware limits, even when near switch pose.
for bad in ([.0480,.3100,-1.1996,1.2604,-1.5099], [.0480,.3001,-1.1996,1.2700,-1.5099], [.0480,-1.25,-1.1996,-1.30,-1.5099]):
    try: HomeReadyGate(bad)
    except (ValueError,AssertionError): pass
    else: raise AssertionError('unsafe feedback accepted: '+str(bad))
print('C21J PASS: real homed J2 encoder rounding accepted (A1 +0.0001, A3 +0.0004)')
print('C21J PASS: exact A0,A1,A2,A3,A4; feedback-checked; larger over-limit rejected')
print('NO SERIAL OR MOTOR ACCESS')
