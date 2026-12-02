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
cmd,notes=k.tick(14.1,2,q,14.1,w,None,None);assert not cmd and k.phase=='failed'
m=AutoPostHomeOpen();m.begin(9);m.acknowledge();m.tick(11,2,q,11,w,None,None)
cmd,notes=m.tick(11.1,2,(1.07,)+q[1:],11.1,w,'Serial',11.08)
assert not cmd and m.phase=='failed'
# State machine supports resetting after error and X operator abort
m.cancel();assert m.phase=='idle';m.begin(20);assert m.phase=='homing'
print('C21D AUTO GSYNC PASS: H->J2->?->CHECK->P->open; RC/stale/moving/already-open/abort guards')
print('NO SERIAL OR MOTOR MOVEMENT')
