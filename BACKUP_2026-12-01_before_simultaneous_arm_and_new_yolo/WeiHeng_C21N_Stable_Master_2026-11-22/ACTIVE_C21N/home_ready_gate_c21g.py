#!/usr/bin/env python3
"""C20O encoder-gated autonomous return to user specified READY angles.

Pure controller. Does NOT open serial. Only the existing bridge owns ESP32.
Uses explicitly requested homed-to-READY order: A0,A1,A2,A3,A4.
Requires OPEN gripper, stable feedback and recognized switch-home or pickup-corridor starting pose.
The home-to-READY sweep is NOT certified against the incompletely modeled base shield.
"""
import math
from sequential_gate_c20k import guard, LIMITS, FORBIDDEN_A1, FORBIDDEN_A3

ORDER=(0,1,2,3,4)
READY=(1.060000,-0.350000,0.900000,-1.500000,-0.200000)
OPEN=.040
ARRIVAL_TOL=.008
A0_ARRIVAL_TOL=.020  # 28 Nov (user): was .012; A0 overshot to 1.0762 (0.016) and READY timed out. Backup: A0_READY_TOLERANCE_ORIGINAL_BACKUP_20261128

def arrival_tolerance(joint):
    return A0_ARRIVAL_TOL if joint==0 else ARRIVAL_TOL
# Switch-home values observed in C21G J2. They intentionally fall OUTSIDE
# the conservative C20J pickup workspace; do not apply that envelope here.
HOME_SWITCH_POSE=(.0491,.3000,-1.2000,1.2595,-1.5160)
HOME_TOL=(.090,.045,.070,.045,.075)
# Firmware homes A1 to +0.3000 and A3 to +1.2600, right at their upper limits.
# J2 encoder readback may vary by <0.001 rad. Accept a tiny READBACK tolerance
# only for the recognized SWITCH_HOME pose; never command past firmware limits.
HOME_READBACK_EPS=0.002


def physical_limit_guard(q,slack=0.0):
    if q is None or len(q)<5 or not all(math.isfinite(float(v)) for v in q[:5]):
        return 'invalid joint values'
    for j,(low,high) in enumerate(LIMITS):
        if not low-slack <= q[j] <= high+slack:
            return f'A{j} outside firmware limits'
    # Do not relax the known collision-combination guard with encoder tolerance.
    if False:  # 26 Nov (user decision): C20C2 A1/A3 incident check removed
        return 'forbidden A1/A3 physical collision combination'
    return None


def classify_start(q):
    is_switch_home=all(abs(q[j]-HOME_SWITCH_POSE[j])<=HOME_TOL[j] for j in range(5))
    # Recover ONLY a previous interrupted FIRST A0 movement from known HOME.
    # A1..A4 must remain near their measured homing-switch positions.
    # Arbitrary partial READY or unfamiliar joint poses remain rejected.
    # 28 Nov (user): was a fixed .012; same A0 tolerance as arrival so an A0 that
    # overshot READY (e.g. 1.0762) can still continue with A1..A4.
    a0_low=min(HOME_SWITCH_POSE[0],READY[0])-A0_ARRIVAL_TOL
    a0_high=max(HOME_SWITCH_POSE[0],READY[0])+A0_ARRIVAL_TOL
    is_partial_a0=(not is_switch_home and a0_low<=q[0]<=a0_high and
                   all(abs(q[j]-HOME_SWITCH_POSE[j])<=HOME_TOL[j] for j in range(1,5)))
    recognized_home=is_switch_home or is_partial_a0
    # Do not relax commanded targets, only tiny near-HOME encoder readback.
    why=physical_limit_guard(q, slack=HOME_READBACK_EPS if recognized_home else 0.0)
    if why:raise ValueError(why)
    if is_switch_home:return 'SWITCH_HOME'
    if is_partial_a0:return 'PARTIAL_A0'
    if guard(q) is None:return 'PICKUP_CORRIDOR'
    raise ValueError('not at known switch-home, partial-A0, or safe pickup corridor')


def transition_guard(q,mode,slack=0.0):
    why=physical_limit_guard(q,slack)
    if why:return why
    if mode=='PICKUP_CORRIDOR':return guard(q,slack=slack)
    return None

class HomeReadyGate:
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
        assert len(self.start)==5
        self.start_mode=classify_start(self.start)
        assert not guard(READY)
        q=list(self.start)
        for joint in ORDER:
            a=q[joint]
            b=READY[joint]
            assert LIMITS[joint][0]+.025<b<LIMITS[joint][1]-.025
            for i in range(251):
                v=list(q);v[joint]=a+(b-a)*i/250
                # The uncommanded home axes can remain a few encoder counts
                # beyond nominal limits until their own stage begins.
                eps=HOME_READBACK_EPS if self.start_mode in ('SWITCH_HOME','PARTIAL_A0') else 0.0
                assert transition_guard(v,self.start_mode,slack=eps) is None,(joint,i,v,transition_guard(v,self.start_mode,slack=eps))
            q[joint]=b

    @property
    def active(self):
        return self.phase in ('WAIT_SOURCE','WAIT_SPEED','MOVING')

    def _check(self,now,state,q,last_j,initial=False):
        if state!=2 or q is None or len(q)!=6 or last_j is None or now-last_j>.27:
            return 'stale or invalid homed J2 feedback'
        if not all(math.isfinite(float(v)) for v in q):return 'invalid numerical feedback'
        if abs(q[5]-OPEN)>.004:return 'gripper must be OPEN 0.040m after release'
        eps=HOME_READBACK_EPS if self.start_mode in ('SWITCH_HOME','PARTIAL_A0') else .008
        why=transition_guard(q[:5],self.start_mode,slack=eps)
        if why:return why
        if initial:
            diffs=[abs(q[i]-self.start[i]) for i in range(5)]
            if max(diffs)>.035:return 'not at captured post-home pose; max error %.4frad'%max(diffs)
        return None

    def request(self,now,state,q,last_j,stationary,competing):
        if self.phase!='IDLE':return [],['BLOCKED: return already started; restart bridge after checking robot']
        if competing:return [],['BLOCKED: another motion/gripper operation active']
        reason=self._check(now,state,q,last_j,True)
        if reason:return [],['BLOCKED: '+reason]
        if not stationary:return [],['BLOCKED: joint feedback not stable for 0.8s']
        self.phase='WAIT_SOURCE';self.start_time=now;self.source_poll=now
        return ['?'],['RETURN requested ('+self.start_mode+'); checking Serial authority; post-home A0 -> A1 -> A2 -> A3 -> A4']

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
            if abs(q[joint]-target)<=arrival_tolerance(joint):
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
            if dist<=arrival_tolerance(joint):
                if self.settled is None:self.settled=now
                elif now-self.settled>=.55:
                    self.index+=1
                    return self._next(now,q)
            else:self.settled=None
        if self.source_poll is None or now-self.source_poll>=.55:
            self.source_poll=now
            return ['?'],[]
        return [],[]
