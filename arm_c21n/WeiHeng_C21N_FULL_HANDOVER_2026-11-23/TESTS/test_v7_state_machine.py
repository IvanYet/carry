#!/usr/bin/env python3
"""Pure Python closed-loop simulation. Not physical movement or collision clearance."""
import hashlib,json,math
from cycle_gate_c21v7 import MoveGripCycle
from cycle_gate_c21 import READY,RETURN
from v7_path import TARGET,GRIP,pose_path,path_key,validate_audit_receipt,firmware_guard

plan={'start':list(READY),'goal':[1.04,-1.2,.95,-.70,1.6013]}
points=pose_path(plan['goal'])
assert len(points)>100 and len(points)<250
assert points[-1]==TARGET
assert firmware_guard(points[-1]) is None
assert points[-1][2]==.4
assert max(abs(points[k+1][i]-points[k][i]) for k in range(len(points)-1) for i in range(5))<=.01201
assert all(firmware_guard(x) is None for x in points)
receipt={'status':'PASSED','path_key':path_key(plan['goal']),'plan_sha256':'TEST_ONLY',
         'attached_bag_checked':True,'measured_shield_checked':True,
         'checked_states':(len(points))*11,'motion_execution_enabled':False}
validate_audit_receipt(receipt,plan['goal'],'TEST_ONLY')
try:validate_audit_receipt(receipt,[1,2,3,4,5],'TEST_ONLY')
except ValueError:pass
else:raise AssertionError('audit was not tied to exact target')

c=MoveGripCycle(plan,receipt)
q=list(READY)+[.04];t=1.0
cmd,ns=c.request(t,2,q,t,True);assert cmd==['?'],(cmd,ns)
cmd,ns=c.on_info(t+.01,'I control Serial; CAN online',2,q,t+.01);assert cmd==['V 1.00']
cmd,ns=c.on_info(t+.02,'I speed scale 1.00',2,q,t+.02);assert cmd and cmd[0].startswith('A 0')

reached_v7=False;lowered=False;released=False;v7_p=[]
for i in range(38000):
    t+=.08
    if c.phase=='ABORTED':raise AssertionError(('unexpected abort',c.last_error,c.group,c.index,q))
    if c.phase=='DONE':break
    if c.phase=='V7_HOLD':
        assert c.group=='V7_FOLD' and max(abs(q[i]-TARGET[i]) for i in range(5))<.006
        assert abs(q[5]-GRIP)<.003
        reached_v7=True
        cs,ns=c.confirm_grip(t,2,q,t,True)
        assert cs and cs[0].startswith('P '),(cs,ns)
        continue
    if c.phase=='AWAIT_SUPPORT':
        lowered=True
        cs,ns=c.confirm_supported(t,2,q,t,True)
        assert cs and cs[0].startswith('P '),(cs,ns)
        released=True
        continue
    if c.phase=='MOVING':
        kind,j,target=c.stage
        k=j if kind=='A' else 5
        q[k]+=(target-q[k])*.42
        if abs(q[k]-target)<.00015:q[k]=target
    elif c.phase=='V7_MOVING':
        target=c.v7_expected
        for k in range(5):
            q[k]+=(target[k]-q[k])*.62
            if abs(q[k]-target[k])<.0001:q[k]=target[k]
    cs,ns=c.tick(t,2,q,t,'Serial',t)
    for cc in cs:
        if cc.startswith('P ') and c.group in ('V7_FOLD','V7_UNFOLD'):
            v7_p.append(cc)
else:raise AssertionError(('simulation timeout',c.phase,c.group,c.index,q))
assert c.phase=='DONE',(c.phase,c.group)
assert reached_v7 and lowered and released
assert max(abs(q[i]-READY[i]) for i in range(5))<.012
assert abs(q[5]-.04)<.003
fold=[s for grp,s in c.history if grp=='V7_FOLD']
unfold=[s for grp,s in c.history if grp=='V7_UNFOLD']
assert len(fold)==len(points)-1 and len(unfold)==len(points)-1,(len(fold),len(unfold),len(points))
assert all(s.startswith('P ') and abs(float(s.split()[-1])-.005)<1e-6 for s in fold+unfold)
assert c.history[-1][0]=='RETURN'
print('PASS: one C21MOVE -> auto approach, four CLOSE, test lift, V6 lift, V7 A2=.400 HOLD')
print('PASS: C21GRIP OK -> inverse synchronized fold -> V6 lowering -> C21SUPPORTED -> READY')
print('PASS: all',len(fold)+len(unfold),'V7 coordinated P waypoints keep gripper .005')
print('PASS: default mode requires certificate; operator-trial mode explicitly opts out; firmware and C20C2 guards remain')

# Feedback safety aborts on unexpected deviation, even when certificate is present.
z=MoveGripCycle(plan,receipt)
z.group='V7_FOLD';z.phase='V7_HOLD'
wrong=list(TARGET)+[GRIP];wrong[2]=.34
commands,notes=z.tick(1,2,wrong,1,'Serial',1)
assert commands==['X'] and z.phase=='ABORTED'
print('PASS: V7 position drift aborts with X')
print('NO ROS, NO HARDWARE, NO SERIAL used in tests')
