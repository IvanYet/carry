#!/usr/bin/env python3
"""C21G: same monitored C21 full cycle, but MOTOR APPROACH NEVER AUTO-GRIPS.
MOVE -> AWAIT_ALIGNMENT -> explicit C21GRIP -> CLOSE -> TEST_LIFT -> AWAIT_GRIP.
No serial/ROS owned by this module.
"""
from cycle_gate_c21 import Cycle, OPEN_GRIP

class MoveGripCycle(Cycle):
    def _next(self, now, q):
        if self.group=='APPROACH' and self.index>=len(self.seq['APPROACH']):
            self.stage=None
            self.phase='AWAIT_ALIGNMENT'
            self.alignment_pose=list(q[:5])
            return ['X'], ['MOVE COMPLETE — arm is stationary, gripper OPEN. Inspect both fingers and handle. Type C21GRIP only if the handle is between the jaws; otherwise C21STOP.']
        return super()._next(now,q)

    def confirm_alignment(self,now,state,q,last_j,stationary):
        if self.phase!='AWAIT_ALIGNMENT':
            return [],['BLOCKED: C21GRIP requires completed C21MOVE and alignment pause']
        why=self._valid(now,state,q,last_j)
        if why:return self.abort(why)
        if not stationary:return [],['BLOCKED: arm not stationary yet']
        if max(abs(q[k]-self.plan['goal'][k]) for k in range(5))>.015:
            return self.abort('arm departed from fresh planned grasp pose')
        if abs(q[5]-OPEN_GRIP)>.003:
            return self.abort('gripper not OPEN 0.040 before closing')
        return self._begin_group(now,q,'CLOSE')

    def tick(self,now,state,q,last_j,source,source_at):
        if self.phase=='AWAIT_ALIGNMENT':
            why=self._valid(now,state,q,last_j)
            if why:return self.abort(why)
            if max(abs(q[k]-self.plan['goal'][k]) for k in range(5))>.022:
                return self.abort('unexpected joint motion while waiting for alignment')
            if abs(q[5]-OPEN_GRIP)>.003:return self.abort('gripper position changed before approved grip')
            if source!='Serial' or source_at is None or now-source_at>1.7:
                return self.abort('Serial control source lost while paused')
            if self.poll is None or now-self.poll>=.55:
                self.poll=now
                return ['?'],[]
            return [],[]
        return super().tick(now,state,q,last_j,source,source_at)
