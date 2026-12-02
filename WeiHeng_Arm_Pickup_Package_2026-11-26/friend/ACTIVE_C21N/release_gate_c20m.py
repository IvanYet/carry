#!/usr/bin/env python3
"""Supported-surface gripper release sequencer; never creates arm-axis motion.

Must run INSIDE the existing C20K/C20L single-serial-owner bridge.
Operators must first place bag physically on support at destination.
Gripper feedback is reported command position, not grip force/contact.
"""
import math

class ReleaseGate:
    def __init__(self):
        self.active=False
        self.phase='IDLE'
        self.target=None
        self.due=0.0
        self.start_q=None
        self.initial_grip=None
        self.steps=0

    def abort(self, reason):
        self.active=False
        self.phase='ABORTED'
        return 'STOPPED: '+reason+'; no further P commands'

    def request(self,now,state,q,last_j,stationary,controller_busy):
        if self.active:return False,'BLOCKED: release already running'
        if controller_busy:return False,'BLOCKED: bridge motion or gripper command in progress'
        if state!=2 or q is None or len(q)!=6 or last_j is None or now-last_j>.25:
            return False,'BLOCKED: fresh homed J2 feedback required'
        if not stationary:return False,'BLOCKED: arm must be stationary at placed destination'
        if not all(math.isfinite(float(x)) for x in q):
            return False,'BLOCKED: invalid feedback'
        if not (-.001<=q[5]<=.0075):
            return False,'BLOCKED: gripper must be closed (nominal 0.005m or 0.000m) before supported release'
        self.active=True
        self.phase='NEXT'
        self.due=now
        self.start_q=list(q[:5])
        self.steps=0
        self.initial_grip=float(q[5])
        self.target=None
        return True,'ACCEPTED: operator confirmed BAG SUPPORTED; opening in 10mm stages, no arm motion'

    def tick(self,now,state,q,last_j,pending,monitor):
        if not self.active:return None,None
        if state!=2 or q is None or len(q)!=6 or last_j is None or now-last_j>.30:
            return None,self.abort('lost J2 feedback; check robot')
        if not all(math.isfinite(float(x)) for x in q):
            return None,self.abort('invalid J2 feedback')
        if max(abs(q[j]-self.start_q[j]) for j in range(5))>.018:
            return None,self.abort('unexpected arm-axis change >0.018rad')
        if self.phase=='IN_FLIGHT':
            if pending or monitor:return None,None
            # C20L gripper monitor has finished after allowing servo time.
            if abs(q[5]-self.target)>.003:
                return None,self.abort('gripper did not report target position')
            self.phase='NEXT'
            self.due=now+.35
            if self.target>=.039:
                self.active=False
                self.phase='DONE'
                return None,'RELEASE COMPLETE: gripper reports 0.040m OPEN; confirm bag is left on support'
            return None,'Step %d complete at %.3fm; next step pending'%(self.steps,self.target)
        if self.phase=='NEXT' and now>=self.due:
            if pending or monitor:return None,self.abort('unexpected competing gripper command')
            expected=self.initial_grip if self.steps==0 else self.steps*.01
            if abs(q[5]-expected)>.003:
                return None,self.abort('gripper starting position changed')
            self.steps+=1
            self.target=round(self.steps*.01,3)
            if self.steps>4 or self.target>.04:
                return None,self.abort('unexpected release step index')
            self.phase='IN_FLIGHT'
            return self.target,'Release step %d/4 target %.3fm'%(self.steps,self.target)
        return None,None
