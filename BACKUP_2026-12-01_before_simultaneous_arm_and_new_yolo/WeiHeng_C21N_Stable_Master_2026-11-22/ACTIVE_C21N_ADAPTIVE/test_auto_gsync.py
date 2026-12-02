#!/usr/bin/env python3
"""Offline C21D state-machine regression tests; no ROS or serial calls."""
from posthome_gsync_c21d import AutoPostHomeOpen

q=(1.05,-.3,.9,-1.5,-.2,.005)
w=[(10.0,q[:5]),(10.5,q[:5]),(11.0,q[:5])]
# Normal successful H: no P before homed+settled+fresh Serial ? reply.
g=AutoPostHomeOpen();g.begin(9.0)
assert g.tick(10.0,1,None,10.0,[],None,None)==([],[])
g.acknowledge()
cmd,note=g.tick(11.0,2,q,11.0,w,None,None)
assert cmd==['?'] and g.phase=='source_probe'
assert g.tick(11.1,2,q,11.1,w,'RC',11.05)[0]==[] and g.phase=='failed'
assert g.failure.startswith('firmware authority')
# Success: fresh Serial and stable pose, automatic check and P confirm
h=AutoPostHomeOpen();h.begin(9.0);h.acknowledge()
cmd,_=h.tick(11.0,2,q,11.0,w,None,None);assert cmd==['?']
cmd,notes=h.tick(11.08,2,q,11.08,w,'Serial',11.07)
assert not cmd and h.phase=='preview' and 'CHECK PASS' in notes[0]
cmd,_=h.tick(11.10,2,q,11.10,w,'Serial',11.07);assert not cmd
cmd,notes=h.tick(11.25,2,q,11.25,w,'Serial',11.07)
assert len(cmd)==1 and cmd[0]=='P 1.05000 -0.30000 0.90000 -1.50000 -0.20000 0.04000' and h.phase=='verify'
cmd,notes=h.tick(11.70,2,q[:-1]+(.04,),11.70,w,'Serial',11.07)
assert not cmd and h.phase=='done' and 'unlocked' in notes[0].lower()
# Already open => no P command, still unlock
j=AutoPostHomeOpen();j.begin(9);j.acknowledge()
cmd,notes=j.tick(11,2,q[:-1]+(.04,),11,w,None,None)
assert not cmd and j.phase=='done'
# Stale output, moved axis, and no acknowledgement must fail closed / avoid P
k=AutoPostHomeOpen();k.begin(9.0);k.acknowledge();k.tick(11,2,q,11,w,None,None)
cmd,notes=k.tick(11.1,2,q,11.1,w,None,None);assert not cmd
cmd,notes=k.tick(17.1,2,q,17.1,w,None,None);assert not cmd and k.phase=='failed'
m=AutoPostHomeOpen();m.begin(9);m.acknowledge();m.tick(11,2,q,11,w,None,None)
cmd,notes=m.tick(11.1,2,(1.07,)+q[1:],11.1,w,'Serial',11.08)
assert not cmd and m.phase=='failed'
# State machine supports resetting after error and X operator abort
m.cancel();assert m.phase=='idle';m.begin(20);assert m.phase=='homing'
print('C21D AUTO GSYNC PASS: H->J2->?->CHECK->P->open; RC/stale/moving/already-open/abort guards')
print('NO SERIAL OR MOTOR MOVEMENT')

# C21N patch: lost first control line -> 2nd '?' probe -> explicit Serial reply -> P.
u=AutoPostHomeOpen();u.begin(9);u.acknowledge()
cmd,_=u.tick(11,2,q,11,w,None,None);assert cmd==['?']
cmd,notes=u.tick(12.05,2,q,12.05,w,None,None)
assert cmd==['?'] and u.phase=='source_probe' and 'retrying' in notes[0]
cmd,notes=u.tick(12.10,2,q,12.10,w,'Serial',12.09)
assert not cmd and u.phase=='preview'
cmd,notes=u.tick(12.40,2,q,12.40,w,'Serial',12.09)
assert len(cmd)==1 and cmd[0].startswith('P ') and u.phase=='verify'
# If all '?' control replies are lost, the gate must NEVER send P.
v=AutoPostHomeOpen();v.begin(9);v.acknowledge();v.tick(11,2,q,11,w,None,None)
all_commands=[]
for t in (12.05,13.10,14.15,15.2,16.25,17.1):
    cmd,notes=v.tick(t,2,q,t,w,None,None)
    all_commands.extend(cmd)
assert v.phase=='failed' and 'P ' not in ' '.join(all_commands)
assert all(c=='?' for c in all_commands)
# An explicit RC authority reply MUST fail closed even on a retry.
r=AutoPostHomeOpen();r.begin(9);r.acknowledge();r.tick(11,2,q,11,w,None,None)
r.tick(12.05,2,q,12.05,w,None,None)
cmd,notes=r.tick(12.10,2,q,12.10,w,'RC',12.09)
assert not cmd and r.phase=='failed'
print('C21N GSYNC RETRY PASS: missed initial line, retry, explicit Serial authority, RC rejection, timeout without P')
