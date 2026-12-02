#!/usr/bin/env python3
"""C21N V7 physical controller: V6 auto pick -> coordinated fold -> exact V7 hold.

Requires a *fresh* MoveIt attached-bag/shield collision audit receipt.
C21MOVE -> approach -> V5 auto-grip -> test-lift -> V6 A1=-.7 lift
        -> V7 coordinated fold -> HOLD A0=1.06 A1=.2 A2=.4 A3=-1.5 A4=-.2.
C21GRIP OK -> inverse fold -> V6 lowering -> C21SUPPORTED -> V6 release/READY.
Does not itself own ROS or serial. All movement commands pass through existing owner.
"""
import math
from cycle_gate_c21g import MoveGripCycle as V6Cycle
from cycle_gate_c21 import GRASP_GRIP
from v7_path import (TARGET,GRIP,pose_path,firmware_guard,
                     MAX_FEEDBACK_DEVIATION)

class MoveGripCycle(V6Cycle):
    def __init__(self,plan,certificate=None,experimental=False):
        self.v7_experimental=bool(experimental)
        if not self.v7_experimental and (not isinstance(certificate,dict) or certificate.get('status')!='PASSED'):
            raise ValueError('V7: no verified attached-bag/shield audit certificate')
        super().__init__(plan)  # all existing V5 gripper, V6 stage and return guards retained
        self.v7_forward=pose_path(self.plan['goal'])
        self.v7_reverse=list(reversed(self.v7_forward))
        self.v7_waypoints=None
        self.v7_expected=None
        self.v7_previous=None
        self.v7_seen=None
        self.v7_best=None
        self.v7_last_progress=None
        self.v7_settled=None
        self.v7_j_count=0
        self.v7_last_j_stamp=None

    def _valid(self,now,state,q,last_j):
        if self.group in ('V7_FOLD','V7_UNFOLD') or self.phase=='V7_HOLD':
            if state!=2 or q is None or len(q)!=6 or last_j is None or now-last_j>.28:
                return 'V7 lost fresh homed J2 feedback'
            if any(not math.isfinite(float(x)) for x in q):return 'V7 nonfinite feedback'
            reason=firmware_guard(q[:5])
            if reason:return reason
            if abs(q[5]-GRIP)>.003:return 'V7 gripper no longer at nominal closed position'
            return None
        return super()._valid(now,state,q,last_j)

    def _begin_v7(self,group,now,q):
        self.group=group
        self.phase='V7_MOVING'
        self.index=0
        self.stage=None
        self.v7_waypoints=self.v7_forward if group=='V7_FOLD' else self.v7_reverse
        if max(abs(q[i]-self.v7_waypoints[0][i]) for i in range(5))>.025:
            return self.abort('V7 start does not match planned post-lift/retracted pose')
        if abs(q[5]-GRIP)>.003:return self.abort('V7 requires closed gripper')
        return self._next_v7(now,q)

    def _next(self,now,q):
        # Extend the *actual* working V6 full-auto state machine without altering
        # four-step CLOSE or short test lift (both physically confirmed successful).
        if self.group=='AUTO_LIFT' and self.index>=len(self.seq['AUTO_LIFT']):
            return self._begin_v7('V7_FOLD',now,q)
        return super()._next(now,q)

    def _next_v7(self,now,q):
        # Command synchronized full-pose P targets in <=0.012rad increments.
        # Every step must reach settled, fresh readback before the next dispatch.
        if self.index>=len(self.v7_waypoints)-1:
            self.stage=None
            if self.group=='V7_FOLD':
                self.phase='V7_HOLD'
                return ['X'],[('V7 LIFTED HOLD COMPLETE: A0=1.060 A1=+0.200 '
                              'A2=0.400 A3=-1.500 A4=-0.200 GRIP=0.005. '
                              'C21GRIP OK starts reverse folding and lowering.')]
            # The operator had already confirmed the V7 hold in C21GRIP OK.
            # After inverse fold, resume the unchanged V6 A1 lowering checkpoints.
            return self._begin_group(now,q,'LIFT_AND_LOWER')
        self.v7_previous=self.v7_waypoints[self.index]
        self.v7_expected=self.v7_waypoints[self.index+1]
        target=self.v7_expected
        self.stage=('P5',None,tuple(target))
        self.command_sent=now
        self.v7_best=max(abs(q[i]-target[i]) for i in range(5))
        self.v7_last_progress=now
        self.v7_settled=None
        self.v7_j_count=0
        self.v7_last_j_stamp=None
        cmd='P '+' '.join(f'{x:.6f}' for x in target)+f' {GRIP:.5f}'
        self.history.append((self.group,cmd))
        return [cmd],['%s COORDINATED %d/%d: %s'%(
            self.group,self.index+1,len(self.v7_waypoints)-1,cmd)]

    def tick(self,now,state,q,last_j,source,source_at):
        if self.phase in ('V7_MOVING','V7_HOLD'):
            if not self.active:return [],[]
            why=self._valid(now,state,q,last_j)
            if why:return self.abort(why)
            if source!='Serial' or source_at is None or now-source_at>1.7:
                return self.abort('V7 serial authority lost/stale')
            if self.phase=='V7_HOLD':
                if max(abs(q[i]-TARGET[i]) for i in range(5))>.025:
                    return self.abort('V7 hold drifted from lifted posture')
                if self.poll is None or now-self.poll>=.55:
                    self.poll=now
                    return ['?'],[]
                return [],[]
            for i in range(5):
                lo=min(self.v7_previous[i],self.v7_expected[i])-MAX_FEEDBACK_DEVIATION
                hi=max(self.v7_previous[i],self.v7_expected[i])+MAX_FEEDBACK_DEVIATION
                if q[i]<lo or q[i]>hi:
                    return self.abort('V7 A%d left monitored small-step corridor'%i)
            distance=max(abs(q[i]-self.v7_expected[i]) for i in range(5))
            if distance<self.v7_best-.0015:
                self.v7_best=distance;self.v7_last_progress=now
            if now-self.command_sent>6.0:
                return self.abort('V7 coordinated waypoint timeout')
            if distance>.012 and now-self.v7_last_progress>3.0:
                return self.abort('V7 encoder progress stalled')
            if last_j is not None and last_j!=self.v7_last_j_stamp:
                self.v7_last_j_stamp=last_j
                self.v7_j_count+=1
            if distance<=.006:
                if self.v7_settled is None:self.v7_settled=now
                if now-self.v7_settled>=.40 and self.v7_j_count>=3:
                    self.index+=1
                    return self._next_v7(now,q)
            else:self.v7_settled=None
            if self.poll is None or now-self.poll>=.55:
                self.poll=now
                return ['?'],[]
            return [],[]
        return super().tick(now,state,q,last_j,source,source_at)

    def confirm_grip(self,now,state,q,last_j,stationary):
        if self.phase!='V7_HOLD':
            return [],['BLOCKED: C21GRIP OK only after V7 LIFTED HOLD COMPLETE']
        why=self._valid(now,state,q,last_j)
        if why:return self.abort(why)
        if not stationary:return [],['BLOCKED: hold must settle before reverse fold/lower']
        if max(abs(q[i]-TARGET[i]) for i in range(5))>.015:
            return [],['BLOCKED: not at V7 lifted holding posture']
        return self._begin_v7('V7_UNFOLD',now,q)
