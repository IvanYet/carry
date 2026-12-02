#!/usr/bin/env python3
"""C21: single-owner bridge sequence state-machine. NO serial/ROS in this file.

Uses passed-in freshly planned C21B/C21C approach, gripper, A1 lift,
reverse lower, release, and reverse return. Does not update bag pose from camera.
Requires visual GRIP and SUPPORTED confirmations because no force/contact sensor.
"""
import math
import os
from sequential_gate_c20k import guard, LIMITS

READY=(1.060000,-.350000,.900000,-1.500000,-.200000)
GRASP_GRIP=.005
OPEN_GRIP=.040
APPROACH=(0,2,4,3,1) # C21L wrist-first while A1 is at READY
RETURN=(1,3,4,2,0) # Retract before rotating wrist back
# 29 Nov (user): the gripper stopped right above the handles with A1 at the fixed -1.200 ->
# grasp A1 is now one setting (default -1.28, env C21_GRASP_A1). Test lift / lower follow it
# (+0.015 / +0.030 above it as before); the carry height -0.70 is unchanged.
# Backup: GRASP_A1_ORIGINAL_BACKUP_20261129
GRASP_A1=float(os.environ.get('C21_GRASP_A1','-1.28'))
LIFT=(GRASP_A1+.015,GRASP_A1+.030,-1.050,-.700)
LOWER=(-1.050,GRASP_A1+.030,GRASP_A1+.015,GRASP_A1)
CLOSE=(.030,.020,.010,.005)
RELEASE=(.010,.020,.030,.040)
# C21N_V5: gripper stage P commands HOLD the same previously approved IK arm target,
# instead of re-targeting all five motors at slightly-changing encoder feedback.
# The normal <=0.015rad check at C21GRIP acceptance remains unchanged.
# Closing stage progression requires fresh, settled gripper feedback; a separate
# gross arm-pose guard remains active to catch unexpected joint movements.
CLOSE_MAX_ANCHOR_DRIFT=.035  # gross safety stop, not an arrival/advancement threshold
CLOSE_MAX_PLAN_ERROR=.040    # independent bound from the approved fresh IK target
RETURN_ARRIVAL_TOL=.012  # V6 recovery: match motor arrival tolerance, including A0
# 27 Nov (user decision): the base A0 settles 0.009-0.015 rad short on larger moves (needed when
# the base turns to face a bag). A0 ARRIVAL only (the move is still always commanded; the
# 'already reached, skip' check keeps 0.012): 0.015 = the V6 pre-grip AUTO_PLAN_ERROR. Others keep 0.012.
A0_ARRIVAL_TOL=.015
# 28 Nov (user: "JUST KEEP INCREASING THE TOLERANCE"): the base A0 has ~0.05-0.07 rad of slack
# (ran 0.055 past a 0.04 rad approach move -> 'A0 encoder not progressing'). Every A0-only
# arrival / plan-error check in the cycle now uses A0_TOL. Other joints are unchanged.
# Backup: A0_CYCLE_TOLERANCE_ORIGINAL_BACKUP_20261128
A0_TOL=.100
A0_ARRIVAL_TOL=A0_TOL


def joints_within(q,goal,joints,tol):
    """|q-goal| <= tol for every joint in `joints`, A0 allowed up to A0_TOL."""
    return all(abs(q[k]-goal[k])<=(max(tol,A0_TOL) if k==0 else tol) for k in joints)
RELEASE_A0_FLOOR=.045  # 26 Nov: was .900 (C20J A0 corridor); now firmware .02 + .025 so grasps at other base angles can release


def arm(axis,target):return ('A',axis,float(target))
def grip(target):return ('P',None,float(target))


class Cycle:
    def __init__(self,plan):
        self.plan=plan
        self.seq={
            'APPROACH':[arm(i,plan['goal'][i]) for i in APPROACH],
            'CLOSE':[grip(x) for x in CLOSE],
            'TEST_LIFT':[arm(1,x) for x in LIFT[:2]],
            'LIFT_AND_LOWER':[arm(1,x) for x in LIFT[2:]+LOWER],
            'RELEASE':[grip(x) for x in RELEASE],
            'RETURN':[arm(i,READY[i]) for i in RETURN]
        }
        self._validate_all_stages()
        self.phase='IDLE'
        self.group=None
        self.index=0
        self.stage=None
        self.initial=None
        self.command_sent=None
        self.best=None
        self.last_progress=None
        self.settled=None
        self.started=None
        self.poll=None
        self.speed_start=None
        self.last_error=None
        self.history=[]
        self.close_seen_at=None
        self.close_seen_count=0
        self.close_last_report=None
        self.close_anchor=None  # frozen A0..A4 at C21GRIP acceptance
        self.release_hold=None  # frozen actual floor-supported arm axes for all RELEASE P commands

    @property
    def active(self):
        return self.phase not in ('IDLE','DONE','ABORTED')

    def _validate_all_stages(self):
        # Static conservative incident guard over exact sequential revolute paths.
        q=list(self.plan['start'])
        for group in ('APPROACH','CLOSE','TEST_LIFT','LIFT_AND_LOWER','RELEASE','RETURN'):
            for typ,j,target in self.seq[group]:
                if typ!='A':continue
                lo,hi=LIMITS[j]
                assert lo+.02 <= target <= hi-.02,(group,j,target)
                initial=q[j]
                for k in range(501):
                    test=list(q)
                    test[j]=initial+(target-initial)*k/500
                    assert guard(test) is None,(group,j,k,guard(test))
                q[j]=target
        assert all(abs(q[k]-READY[k])<1e-5 for k in range(5))
        assert abs(self.plan['goal'][1]-GRASP_A1)<1e-5

    def _valid(self,now,state,q,last_j):
        if state!=2 or q is None or len(q)!=6 or last_j is None or now-last_j>.28:
            return 'lost fresh J2 feedback'
        if not all(math.isfinite(float(x)) for x in q):return 'nonfinite J2 feedback'
        reason=guard(q[:5],slack=.008)
        # V6 RETURN FIX: avoid aborting gripper release/return solely because
        # A0's encoder settles ~0.01rad below the old C20J .94 workspace edge.
        # Only tolerate this after the arm has reached the approved pickup
        # pose, and only if A0 remains <=.030rad from THIS fresh plan's goal.
        # Other joint guards + the C20C2 forbidden A1/A3 combination stay.
        post_grip = self.group in ('LIFT_AND_LOWER','RELEASE','RETURN') or self.phase=='AWAIT_SUPPORT'
        if (post_grip and reason=='A0 outside conservative C20J limits'
                and RELEASE_A0_FLOOR <= q[0] <= self.plan['goal'][0]+A0_TOL
                and abs(q[0]-self.plan['goal'][0]) <= A0_TOL):
            projected=list(q[:5]);projected[0]=max(.94,projected[0])
            reason=guard(projected,slack=.008)
        if reason:return reason
        if not -.002<=q[5]<=.042:return 'gripper feedback outside range'
        return None

    def request(self,now,state,q,last_j,stationary):
        if self.phase!='IDLE':return [],['BLOCKED: cycle already started; restart bridge only after inspecting pose']
        why=self._valid(now,state,q,last_j)
        if why:return [],['BLOCKED: '+why]
        if not stationary:return [],['BLOCKED: READY not stationary for 0.8s']
        # 26 Nov: READY may be turned on the base (A0) to face a bag found by the A0 scan; A1..A4 must still be READY. The start must still match the plan's own start (next check, all 5 joints).
        if max(abs(q[i]-READY[i]) for i in range(1,5))>.030:
            return [],['BLOCKED: starting pose differs from READY target']
        if max(abs(q[i]-self.plan['start'][i]) for i in range(5))>.030:
            return [],['BLOCKED: not at C20J validated starting envelope']
        if abs(q[5]-OPEN_GRIP)>.003:
            return [],['BLOCKED: gripper must report OPEN 0.040m']
        self.phase='WAIT_SOURCE'; self.started=now;self.poll=now
        return ['?'],['C21 START accepted; verifying Serial control; FRESH camera plan loaded for this run']

    def abort(self,why):
        if not self.active:return [],['C21 not running: '+why]
        self.last_error=why
        self.phase='ABORTED'
        self.stage=None
        return ['X'],['C21 ABORT: '+why+'; X sent for axes (X does not stop servo). No automatic resume.']

    def on_info(self,now,line,state,q,last_j):
        if not self.active:return [],[]
        if line.startswith('F '):return self.abort('ESP32 fault: '+line.strip())
        if line.startswith('I control '):
            src=line[len('I control '):].split(';',1)[0].strip()
            if src!='Serial':return self.abort('control switched to '+src)
            if self.phase=='WAIT_SOURCE':
                if self._valid(now,state,q,last_j):return self.abort('feedback changed at start')
                self.phase='WAIT_SPEED';self.speed_start=now
                return ['V 1.00'],['Serial confirmed. Setting speed scale 1.00.']
        if self.phase=='WAIT_SPEED' and line.startswith('I speed scale '):
            try:speed=float(line[len('I speed scale '):].split()[0])
            except (ValueError,IndexError):return self.abort('invalid speed response')
            if abs(speed-1)>.001:return self.abort('speed not 1.00')
            self.phase='MOVING';return self._begin_group(now,q,'APPROACH')
        return [],[]

    def _begin_group(self,now,q,name):
        # Freeze the physically reported, freshly approved grasp posture.
        # The validated C21G alignment gate checks goal error <=0.015rad.
        if name=='CLOSE':
            self.close_anchor=tuple(float(q[k]) for k in range(5))
        if name=='RELEASE':
            self.release_hold=tuple(float(q[k]) for k in range(5))
        self.group=name;self.index=0;self.stage=None;self.phase='MOVING'
        return self._next(now,q)

    def _close_pose_guard(self,q):
        if self.close_anchor is None:
            return 'CLOSE grasp anchor unavailable; no gripper command issued'
        drift=max(abs(q[k]-self.close_anchor[k]) for k in range(5))
        plan_error=max(abs(q[k]-self.plan['goal'][k]) for k in range(1,5))
        if abs(q[0]-self.plan['goal'][0])>A0_TOL:plan_error=max(plan_error,CLOSE_MAX_PLAN_ERROR+abs(q[0]-self.plan['goal'][0]))
        if drift>CLOSE_MAX_ANCHOR_DRIFT or plan_error>CLOSE_MAX_PLAN_ERROR:
            return ('CLOSE unexpected LARGE arm pose drift: '
                    'anchor=%.4frad (max %.3f), plan=%.4frad (max %.3f); '
                    'arm did not remain near approved grasp pose' % (
                        drift,CLOSE_MAX_ANCHOR_DRIFT,plan_error,CLOSE_MAX_PLAN_ERROR))
        return None

    def _next(self,now,q):
        cmds=[];notes=[]
        steps=self.seq[self.group]
        while self.index<len(steps):
            kind,j,target=steps[self.index]
            current=q[j] if kind=='A' else q[5]
            if abs(current-target)<=(.0035 if kind=='P' else RETURN_ARRIVAL_TOL):
                notes.append(f'{self.group} step {self.index+1} already reached, skipped')
                self.index+=1
                continue
            if kind=='P':
                if abs(target-current)>.0105:
                    return self.abort('gripper step >10.5mm')
                if self.group=='CLOSE':
                    reason=self._close_pose_guard(q)
                    if reason:return self.abort(reason)
                # P commands always re-target all five motor axes in the ESP32.
                # During CLOSE, reuse the EXACT same approved pose at every step.
                # Feedback-derived q would change arm targets at every servo step.
                held_axes=(self.plan['goal'] if self.group=='CLOSE' else
                           self.release_hold if self.group=='RELEASE' else q[:5])
                cmd='P '+' '.join(f'{x:.5f}' for x in held_axes)+f' {target:.5f}'
            else:cmd=f'A {j} {target:.6f}'
            self.stage=(kind,j,target)
            self.initial=list(q)
            self.command_sent=now
            self.best=abs(current-target)
            self.last_progress=now
            self.settled=None
            self.close_seen_at=None
            self.close_seen_count=0
            self.close_last_report=None
            notes.append(f'{self.group} {self.index+1}/{len(steps)}: '+cmd)
            self.history.append((self.group,cmd))
            return [cmd],notes
        # Transition between macro groups. Checkpoints intentionally require operator observation.
        if self.group=='APPROACH':return self._begin_group(now,q,'CLOSE')
        if self.group=='CLOSE':return self._begin_group(now,q,'TEST_LIFT')
        if self.group=='TEST_LIFT':
            self.stage=None;self.phase='AWAIT_GRIP'
            return ['X'],['TEST LIFT DONE: handle must be visibly gripped. Type C21GRIP OK to continue full lift + reverse lower; or X to stop.']
        if self.group=='LIFT_AND_LOWER':
            self.stage=None;self.phase='AWAIT_SUPPORT'
            return ['X'],['LOWERING DONE at original pickup floor pose. Ensure bag weight rests on floor, then type C21SUPPORTED.']
        if self.group=='RELEASE':return self._begin_group(now,q,'RETURN')
        if self.group=='RETURN':
            self.stage=None;self.phase='DONE'
            return ['X'],['C21 COMPLETE: bag released; gripper OPEN; arm at READY. X sent.']
        return self.abort('unknown group')

    def confirm_grip(self,now,state,q,last_j,stationary):
        if self.phase!='AWAIT_GRIP':return [],['BLOCKED: not waiting for grip verification']
        why=self._valid(now,state,q,last_j)
        if why:return self.abort(why)
        if not stationary:return [],['BLOCKED: arm must settle before proceeding']
        if abs(q[1]-(GRASP_A1+.030))>.014 or not joints_within(q,self.plan['goal'],(0,2,3,4),.025):
            return [],['BLOCKED: unexpected test-lift pose']
        if abs(q[5]-GRASP_GRIP)>.003:
            return [],['BLOCKED: gripper not at calibrated 0.005m closed target']
        return self._begin_group(now,q,'LIFT_AND_LOWER')

    def confirm_supported(self,now,state,q,last_j,stationary):
        if self.phase!='AWAIT_SUPPORT':return [],['BLOCKED: not awaiting floor-support confirmation']
        why=self._valid(now,state,q,last_j)
        if why:return self.abort(why)
        if not stationary:return [],['BLOCKED: robot not stationary yet']
        if not joints_within(q,self.plan['goal'],range(5),.022):
            return [],['BLOCKED: not at original floor-level pickup position']
        if abs(q[5]-GRASP_GRIP)>.003:
            return [],['BLOCKED: gripper is not at nominal closed target 0.005m']
        return self._begin_group(now,q,'RELEASE')

    def tick(self,now,state,q,last_j,source,source_at):
        if not self.active:return [],[]
        why=self._valid(now,state,q,last_j)
        if why:return self.abort(why)
        if self.phase=='WAIT_SOURCE' and now-self.started>2.0:return self.abort('source query timeout')
        if self.phase=='WAIT_SPEED' and now-self.speed_start>2.0:return self.abort('speed acknowledgement timeout')
        if self.phase in ('MOVING','AWAIT_GRIP','AWAIT_SUPPORT'):
            if source!='Serial' or source_at is None or now-source_at>1.7:
                return self.abort('Serial control status stale or changed')
        if self.phase=='MOVING':
            kind,j,target=self.stage
            # No other axis may move while an individual joint is traveling or servo operates.
            for k in range(5):
                if k!=j and abs(q[k]-self.initial[k])>(A0_TOL if k==0 else .028):   # 28 Nov: A0 slips on release
                    return self.abort(f'unexpected A{k} movement during {self.group} command')
            if kind=='A':
                if abs(q[5]-self.initial[5])>.0035:
                    return self.abort('gripper changed during joint movement')
                current=q[j]
            else:
                current=q[5]
                if self.group=='CLOSE':
                    reason=self._close_pose_guard(q)
                    if reason:return self.abort(reason)
            dist=abs(current-target)
            if dist<self.best-.0015:
                self.best=dist;self.last_progress=now
            if kind=='A':
                if dist>abs(self.initial[j]-target)+(.045+A0_TOL if j==0 else .045) and abs(q[j]-self.initial[j])>.025:
                    return self.abort(f'A{j} moving away from goal')
                timeout=max(10.,min(40.,abs(target-self.initial[j])/.3*4+7))
                if now-self.command_sent>timeout:return self.abort(f'A{j} exceeded stage deadline')
                if dist>(A0_TOL if j==0 else .025) and now-self.last_progress>5.0:
                    return self.abort(f'A{j} encoder not progressing')
                tol=A0_ARRIVAL_TOL if j==0 else RETURN_ARRIVAL_TOL; settle=.5
            else:
                if now-self.command_sent>5.0:
                    return self.abort('gripper step timeout %s %d/%d target %.4f reported %.4f; no automatic retry' % (
                        self.group,self.index+1,len(self.seq[self.group]),target,current))
                tol=.0025;settle=1.4 # firmware J reports commanded servo position, NOT measured contact

            # C21N automatic close: proceed from each *confirmed* 10mm stage.
            # Require fresh feedback, Serial authority (checked above), 1.8s since P was sent,
            # >=0.4s of in-range feedback and >=3 samples. A single jitter sample does not
            # endlessly reset the timer; a >4mm deviation resets it. No blind retries.
            if kind=='P' and self.group=='CLOSE':
                if dist<=tol:
                    if self.close_seen_at is None:self.close_seen_at=now
                    self.close_seen_count+=1
                elif dist>.004:
                    self.close_seen_at=None
                    self.close_seen_count=0
                if self.close_last_report is None or now-self.close_last_report>=1.0:
                    self.close_last_report=now
                    notes=['AUTO CLOSE %d/4: target %.4f, J2 %.4f, elapsed %.1fs, in-range samples %d' % (
                           self.index+1,target,current,now-self.command_sent,self.close_seen_count)]
                else:notes=[]
                if (dist<=tol and self.close_seen_at is not None and self.close_seen_count>=3
                        and now-self.close_seen_at>=.4 and now-self.command_sent>=1.8):
                    n=self.index+1
                    self.index+=1
                    commands,following=self._next(now,q)
                    return commands,['AUTO CLOSE %d/4 VERIFIED -> next step dispatched' % n]+following
                if notes:return [],notes
                # Maintain existing source/status polling and timeout behavior.
            else:
                if dist<=tol:
                    if self.settled is None:self.settled=now
                    if now-self.settled>=settle:
                        self.index+=1
                        return self._next(now,q)
                else:self.settled=None
        if self.poll is None or now-self.poll>=.55:
            self.poll=now
            return ['?'],[]
        return [],[]


def test(plan):
    cyc=Cycle(plan)
    q=list(READY)+[.04]  # independent mutable sample
    now=1.
    cs,notes=cyc.request(now,2,q,now,True)
    assert cs==['?'],(cs,notes)
    cs,_=cyc.on_info(now+.01,'I control Serial; CAN online',2,q,now+.01)
    assert cs==['V 1.00']
    cs,_=cyc.on_info(now+.02,'I speed scale 1.00',2,q,now+.02)
    history=list(cs)
    now+=.02
    confirmations=[]
    for _ in range(18000):
        now+=.05
        if cyc.phase=='DONE':break
        if cyc.phase=='ABORTED':raise AssertionError(cyc.last_error)
        if cyc.phase=='AWAIT_GRIP':
            cs,ns=cyc.confirm_grip(now,2,q,now,True)
            history.extend(cs);confirmations.append('GRIP');continue
        if cyc.phase=='AWAIT_SUPPORT':
            cs,ns=cyc.confirm_supported(now,2,q,now,True)
            history.extend(cs);confirmations.append('SUPPORTED');continue
        if cyc.phase=='MOVING':
            kind,j,target=cyc.stage
            k=j if kind=='A' else 5
            q[k]+=(target-q[k])*.22
            if abs(target-q[k])<.0003:q[k]=target
        cs,ns=cyc.tick(now,2,q,now,'Serial',now)
        history.extend(cs)
    assert cyc.phase=='DONE',cyc.phase
    assert confirmations==['GRIP','SUPPORTED'],confirmations
    assert max(abs(q[k]-READY[k]) for k in range(5))<.009
    assert abs(q[5]-.04)<.003
    arms=[(g,c) for g,c in cyc.history if c.startswith('A ')]
    assert [int(c.split()[1]) for g,c in arms if g=='APPROACH']==[0,2,4,3,1],arms
    assert len([c for g,c in cyc.history if c.startswith('P ')])==8
    assert len(arms)==18,arms
    assert history.count('X')==3,history.count('X')
    c=Cycle(plan);q=list(READY)+[.04]
    cs,_=c.request(1,2,q,1,True);assert cs==['?']
    c.on_info(1.01,'I control Serial',2,q,1.01)
    c.on_info(1.02,'I speed scale 1.00',2,q,1.02)
    cs,_=c.tick(1.60,2,q,1.02,'Serial',1.02)
    assert cs==['X'] and c.phase=='ABORTED'
    c=Cycle(plan);q=list(READY)+[.04]
    assert c.request(1,2,q,1,True)[0]==['?']
    cs,_=c.on_info(1.01,'I control RC',2,q,1.01)
    assert cs==['X'] and c.phase=='ABORTED'
    print('PASS: C21 cycle, eight gripper steps, incident guards, two confirmation gates, serial watchdog, X-on-fault')


if __name__=='__main__':
    from pathlib import Path
    from sequential_gate_c20k import load_plan
    test(load_plan(Path(__file__).with_name('c20j_offline_results.json')))
