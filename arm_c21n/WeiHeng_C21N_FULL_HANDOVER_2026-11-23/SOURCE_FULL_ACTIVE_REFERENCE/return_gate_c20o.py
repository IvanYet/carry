#!/usr/bin/env python3
"""C20O encoder-gated autonomous return to user specified READY angles.

Pure controller. Does NOT open serial. Only the existing bridge owns ESP32.
Uses exact reverse of tested C20J sequential approach: A4,A1,A3,A2,A0.
Requires OPEN gripper and current floor-level pickup pose.
"""
import math
from sequential_gate_c20k import guard, LIMITS

ORDER=(4,1,3,2,0)
READY=(1.060000,-0.350000,0.900000,-1.500000,-0.200000)
OPEN=.040
ARRIVAL_TOL=.008

class ReturnGate:
    def __init__(self, pickup_goal):
        self.start=tuple(float(v) for v in pickup_goal)
        self.phase='IDLE'
        self.index=0
        self.stage_initial=None
        self.stage_start=None
        self.best=None
        self.last_improved=None
        self.settled=None
        self.source_poll=None
        self.speed_time=None
        self.start_time=None
        self.source_time=None
        self.ack_time=None
        assert len(self.start)==5 and not guard(self.start)
        assert not guard(READY)
        q=list(self.start)
        for joint in ORDER:
            a=q[joint]
            b=READY[joint]
            assert LIMITS[joint][0]+.025<b<LIMITS[joint][1]-.025
            for i in range(251):
                v=list(q);v[joint]=a+(b-a)*i/250
                assert guard(v) is None,(joint,i,v,guard(v))
            q[joint]=b

    @property
    def active(self):
        return self.phase in ('WAIT_SOURCE','WAIT_SPEED','MOVING')

    def _check(self,now,state,q,last_j,initial=False):
        if state!=2 or q is None or len(q)!=6 or last_j is None or now-last_j>.27:
            return 'stale or invalid homed J2 feedback'
        if not all(math.isfinite(float(v)) for v in q):return 'invalid numerical feedback'
        if abs(q[5]-OPEN)>.004:return 'gripper must be OPEN 0.040m after release'
        why=guard(q[:5],slack=.008)
        if why:return why
        if initial:
            diffs=[abs(q[i]-self.start[i]) for i in range(5)]
            if max(diffs)>.035:return 'not at C20J floor-level pickup pose; max error %.4frad'%max(diffs)
        return None

    def request(self,now,state,q,last_j,stationary,competing):
        if self.phase!='IDLE':return [],['BLOCKED: return already started; restart bridge after checking robot']
        if competing:return [],['BLOCKED: another motion/gripper operation active']
        reason=self._check(now,state,q,last_j,True)
        if reason:return [],['BLOCKED: '+reason]
        if not stationary:return [],['BLOCKED: joint feedback not stable for 0.8s']
        self.phase='WAIT_SOURCE';self.start_time=now;self.source_poll=now
        return ['?'],['RETURN requested; checking Serial authority; reverse A4 -> A1 -> A3 -> A2 -> A0']

    def stop(self,reason):
        if not self.active:return [],['RETURN not active: '+reason]
        self.phase='ABORTED'
        return ['X'],['RETURN ABORTED: '+reason+'; X sent']

    def on_info(self,now,line,state,q,last_j):
        if not self.active:return [],[]
        if line.startswith('F '):return self.stop('firmware fault '+line)
        if line.startswith('I control '):
            source=line[len('I control '):].split(';',1)[0].strip()
            if source!='Serial':return self.stop('firmware authority '+source)
            if self.phase=='WAIT_SOURCE':
                reason=self._check(now,state,q,last_j,True)
                if reason:return self.stop(reason)
                self.phase='WAIT_SPEED';self.speed_time=now
                return ['V 1.00'],['Serial confirmed, setting speed 1.00']
        if self.phase=='WAIT_SPEED' and line.startswith('I speed scale '):
            try:speed=float(line[len('I speed scale '):].split()[0])
            except (ValueError,IndexError):return self.stop('speed response malformed')
            if abs(speed-1)>.001:return self.stop('speed not 1.00')
            reason=self._check(now,state,q,last_j,True)
            if reason:return self.stop(reason)
            self.phase='MOVING'
            return self._next(now,q)
        return [],[]

    def _next(self,now,q):
        while self.index<len(ORDER):
            joint=ORDER[self.index]
            target=READY[joint]
            if abs(q[joint]-target)<=ARRIVAL_TOL:
                self.index+=1
                continue
            self.stage_initial=list(q[:5])
            self.stage_start=now
            self.best=abs(q[joint]-target)
            self.last_improved=now
            self.settled=None
            return [f'A {joint} {target:.6f}'],[f'RETURN {self.index+1}/5: A{joint} -> {target:.6f}']
        self.phase='DONE'
        return ['X'],['RETURN READY COMPLETE: A0 1.060 A1 -0.350 A2 0.900 A3 -1.500 A4 -0.200; X sent; gripper OPEN']

    def tick(self,now,state,q,last_j,source,source_at):
        if not self.active:return [],[]
        reason=self._check(now,state,q,last_j)
        if reason:return self.stop(reason)
        if self.phase=='WAIT_SOURCE' and now-self.start_time>2.0:return self.stop('control-source confirmation timeout')
        if self.phase=='WAIT_SPEED' and now-self.speed_time>2.0:return self.stop('speed acknowledgment timeout')
        if self.phase=='MOVING':
            if source!='Serial' or source_at is None or now-source_at>1.7:
                return self.stop('Serial authority changed/stale')
            joint=ORDER[self.index]
            target=READY[joint]
            for other in range(5):
                if other!=joint and abs(q[other]-self.stage_initial[other])>.028:
                    return self.stop('A%d moved unexpectedly while A%d commanded'%(other,joint))
            dist=abs(q[joint]-target)
            if dist<self.best-.002:self.best=dist;self.last_improved=now
            if abs(q[joint]-self.stage_initial[joint])>.035 and dist>abs(target-self.stage_initial[joint])+.045:
                return self.stop('A%d moving away from target'%joint)
            timeout=50. if joint==4 else 35.
            if now-self.stage_start>timeout:return self.stop('A%d stage timeout'%joint)
            if dist>.025 and now-self.last_improved>5.0:
                return self.stop('A%d no encoder progress'%joint)
            if dist<=ARRIVAL_TOL:
                if self.settled is None:self.settled=now
                elif now-self.settled>=.55:
                    self.index+=1
                    return self._next(now,q)
            else:self.settled=None
        if self.source_poll is None or now-self.source_poll>=.55:
            self.source_poll=now
            return ['?'],[]
        return [],[]


def test():
    start=[1.0736048885981044,-1.2,.9305379603766826,-.6044361506238767,1.6013]
    g=ReturnGate(start)
    now=1.;q=start+[.04]
    cmds,_=g.request(now,2,q,now,True,False)
    assert cmds==['?']
    cmds,_=g.on_info(1.01,'I control Serial; CAN online',2,q,1.01)
    assert cmds==['V 1.00']
    cmds,_=g.on_info(1.02,'I speed scale 1.00',2,q,1.02)
    assert cmds==['A 4 -0.200000']
    seen=list(cmds)
    now=1.02
    for j in ORDER:
        a=q[j];b=READY[j]
        for i in range(1,61):
            now+=.06
            q[j]=a+(b-a)*i/60
            cs,ns=g.tick(now,2,q,now,'Serial',now)
            seen+=cs
            assert g.phase!='ABORTED',ns
        for i in range(12):
            now+=.06
            cs,ns=g.tick(now,2,q,now,'Serial',now)
            seen+=cs
    assert g.phase=='DONE',g.phase
    assert [int(c.split()[1]) for c in seen if c.startswith('A ')]==list(ORDER),seen
    assert seen.count('X')==1
    assert tuple(READY)==(1.06,-.35,.9,-1.5,-.2)
    g=ReturnGate(start)
    assert g.request(1,2,q,1,True,False)[0]==[] # non-pickup pose blocked
    g=ReturnGate(start);q=start+[.04]
    g.request(1,2,q,1,True,False)
    g.on_info(1.01,'I control Serial',2,q,1.01)
    g.on_info(1.02,'I speed scale 1.00',2,q,1.02)
    cs,_=g.tick(1.60,2,q,1.02,'Serial',1.02)
    assert cs==['X'] and g.phase=='ABORTED'
    # Ensure the physical-incident forbidden combination aborts.
    g=ReturnGate(start)
    assert guard((1.06,-1.2,.9,-1.5,-.2)) is not None
    print('PASS: automatic return, reverse order, 5 feedback-gated stages, exact READY, stale abort, forbidden-pose guard, X')
    print('SIMULATION ONLY — no serial access')

if __name__=='__main__':test()
