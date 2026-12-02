#!/usr/bin/env python3
"""C20N supervised reverse of verified C20 pickup lift; NO serial access.

Moves ONLY A1 to reverse the exact earlier lift waypoints. Does NOT release
until a separate operator-supported confirmation. No force/ground sensors.
"""
import math
from sequential_gate_c20k import guard, load_plan

REVERSE_LIFT = (-1.050000, -1.170000, -1.185000, -1.200000)
LIFT_START = -0.700000
TOL = .010
class PlaceGate:
    def __init__(self, plan):
        self.goal=list(plan['goal'])
        self.phase='IDLE'
        self.active=False
        self.index=0
        self.requested=None
        self.stage_start=None
        self.initial=None
        self.best=None
        self.last_improved=None
        self.settled=None
        self.source_poll=None
        self.speed_at=None
        self.place_pose=None

    def check(self,now,state,q,last_j,starting=False):
        if state!=2 or q is None or len(q)!=6 or last_j is None or now-last_j>.30:
            return 'stale/invalid homed J2 feedback'
        if not all(math.isfinite(float(x)) for x in q):return 'non-finite joint feedback'
        if not (-.001<=q[5]<=.0075):return 'gripper not closed (expected nominal 0.005m; allowed -0.001..0.0075m)'
        for j in (0,2,3,4):
            if abs(q[j]-self.goal[j])>.035:
                return f'A{j} differs from known pickup pose'
        if starting and abs(q[1]-LIFT_START)>.035:
            return 'A1 not at the known full-lift -0.700rad position'
        if q[1]<-1.212 or q[1]>-.665:return 'A1 outside reversed-lift envelope'
        return guard(q[:5],slack=.008)

    def request(self,now,state,q,last_j,stationary,busy):
        if self.phase!='IDLE':return [],['BLOCKED: place already started/completed; no repeat']
        if busy:return [],['BLOCKED: bridge is already controlling another action']
        why=self.check(now,state,q,last_j,True)
        if why:return [],['BLOCKED: '+why]
        if not stationary:return [],['BLOCKED: 0.8s stationary feedback needed']
        self.active=True;self.phase='WAIT_SOURCE';self.requested=now;self.source_poll=now
        self.start_pose=list(q)
        return ['?'],['Accepted reverse lift: A1 -0.700 -> -1.050 -> -1.170 -> -1.185 -> -1.200; gripper remains CLOSED']

    def abort(self,reason):
        if not self.active:return [],['No active C20N place to stop']
        self.active=False;self.phase='ABORTED'
        return ['X'],['PLACE ABORTED: '+reason+'; X sent; no automatic resume']

    def on_info(self,now,line,state,q,last_j):
        if not self.active:return [],[]
        if line.startswith('F '):return self.abort('firmware fault '+line)
        if line.startswith('I control '):
            source=line[len('I control '):].split(';',1)[0].strip()
            if source!='Serial':return self.abort('control authority changed to '+source)
            if self.phase=='WAIT_SOURCE' and now>=self.requested:
                why=self.check(now,state,q,last_j)
                if why:return self.abort(why)
                self.phase='WAIT_SPEED';self.speed_at=now
                return ['V 1.00'],['Serial authority confirmed; setting firmware speed 1.00']
        if self.phase=='WAIT_SPEED' and line.startswith('I speed scale '):
            try:speed=float(line[len('I speed scale '):].split()[0])
            except Exception:return self.abort('speed acknowledgement invalid')
            if abs(speed-1.0)>.001:return self.abort('firmware speed not 1.00')
            why=self.check(now,state,q,last_j)
            if why:return self.abort(why)
            self.phase='MOVING';return self.next_stage(now,q)
        return [],[]

    def next_stage(self,now,q):
        if self.index==len(REVERSE_LIFT):
            self.active=False;self.phase='AWAIT_SUPPORT';self.place_pose=list(q[:5])
            return ['X'],['LOWERING COMPLETE: A1 at -1.200 rad. Gripper still CLOSED. Confirm bag is physically SUPPORTED before C20RELEASE SUPPORTED.']
        target=REVERSE_LIFT[self.index]
        if abs(q[1]-target)>.40:return self.abort('unexpected A1 jump')
        self.initial=list(q[:5]);self.stage_start=now;self.last_improved=now
        self.best=abs(q[1]-target);self.settled=None
        return [f'A 1 {target:.6f}'],[f'LOWER {self.index+1}/4: A1 -> {target:.6f}']

    def tick(self,now,state,q,last_j,source,source_at):
        if not self.active:return [],[]
        why=self.check(now,state,q,last_j)
        if why:return self.abort(why)
        if self.phase=='WAIT_SOURCE' and now-self.requested>2.0:
            return self.abort('Serial source confirmation timeout')
        if self.phase=='WAIT_SPEED' and now-self.speed_at>2.0:
            return self.abort('speed confirmation timeout')
        if self.phase=='MOVING':
            if source!='Serial' or source_at is None or now-source_at>1.7:
                return self.abort('stale or changed control authority')
            if any(abs(q[j]-self.initial[j])>.026 for j in (0,2,3,4)):
                return self.abort('unexpected movement of another arm joint')
            target=REVERSE_LIFT[self.index]
            distance=abs(q[1]-target)
            if distance<self.best-.002:
                self.best=distance;self.last_improved=now
            if q[1]>self.initial[1]+.025:
                return self.abort('A1 moved in wrong direction')
            if now-self.stage_start>30:
                return self.abort('A1 stage timeout')
            if distance>.025 and now-self.last_improved>4.5:
                return self.abort('A1 encoder stopped progressing')
            if distance<=TOL:
                if self.settled is None:self.settled=now
                if now-self.settled>=.55:
                    self.index+=1
                    return self.next_stage(now,q)
            else:self.settled=None
        if self.source_poll is None or now-self.source_poll>=.55:
            self.source_poll=now
            return ['?'],[]
        return [],[]

    def release_ready(self,now,state,q,last_j,stationary):
        if self.phase!='AWAIT_SUPPORT' or self.place_pose is None:
            return 'reverse lowering did not complete'
        why=self.check(now,state,q,last_j)
        if why:return why
        if not stationary:return 'arm has not settled'
        if abs(q[1]-(-1.2))>.013:return 'A1 not at pickup floor position'
        if max(abs(q[j]-self.place_pose[j]) for j in range(5))>.017:
            return 'arm moved after floor placement'
        return None
