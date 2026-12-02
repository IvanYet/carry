#!/usr/bin/env python3
"""C20K supervised autonomous sequential controller. No serial ownership.

Only the existing bridge may transmit commands returned by this state machine.
Physical E-stop remains essential. Not a substitute for physical clearance.
"""
import json
import math
import time
from pathlib import Path

ORDER = (0, 2, 4, 3, 1)  # C21L: rotate wrist before A3/A1 descent, from READY
LIMITS = ((.02, 2.65), (-1.60, .30), (-1.23, 1.60), (-1.54, 1.26), (-1.55, 3.14))
# C21F: A3 positive-side boundary expanded from -.30 to -.15 for alternate elbow IK; all other original C20J incident guards retained.
# This extension is NOT physically validated. Requires new pose physical clearance before execution.
SAFETY_LIMITS = ((.94, 1.17), (-1.205, -.28), (.69, 1.25), (-1.56, -.15), (-.26, 1.70))
FORBIDDEN_A1 = -1.10
FORBIDDEN_A3 = -1.15
OPEN = .04
NAMES = ('base_joint','joint_1','joint_2','joint_3','joint_4')
SPEEDS = (1.0, .6, .6, 1.0, 1.0)


def guard(q, slack=0):
    if q is None or len(q) < 5 or not all(math.isfinite(float(v)) for v in q[:5]):
        return 'invalid or missing feedback'
    for j in range(5):
        # 26 Nov (user decision): firmware limits replace the conservative C20J
        # SAFETY_LIMITS, and the C20C2 A1/A3 incident combination check is REMOVED.
        # Originals: FIRMWARE_LIMITS_ORIGINAL_BACKUP_20261126/.
        lo, hi = LIMITS[j]
        if not (lo - slack <= q[j] <= hi + slack):
            return f'A{j} outside firmware limits'
    return None


def load_plan(path):
    doc=json.loads(Path(path).read_text())
    if doc.get('status')!='OFFLINE_CANDIDATES_ONLY_NO_PHYSICAL_EXECUTION':
        raise ValueError('C20J source status differs')
    if len(doc.get('candidates',[]))!=1 or doc['candidates'][0].get('model_valid') is not True:
        raise ValueError('C20J model result missing or invalid')
    if doc['candidates'][0].get('model_checks',0)<900:
        raise ValueError('C20J sequence checks missing')
    start=[float(x) for x in doc['live_ready']['q']]
    end=[float(x) for x in doc['candidates'][0]['goal_q']]
    if len(start)!=6 or len(end)!=5 or abs(start[5]-OPEN)>.001:
        raise ValueError('C20J READY/gripper shape changed')
    step_lines=doc['candidates'][0].get('model_only_joint_steps',[])
    if len(step_lines)!=5:
        raise ValueError('C20J sampled joint sequence missing')
    for j,line in zip(ORDER,step_lines):
        parts=line.split()
        if len(parts)!=3 or parts[0]!='A' or int(parts[1])!=j or abs(float(parts[2])-end[j])>.00005:
            raise ValueError('C20J tested order or target mismatch')
    if guard(start) or guard(end):
        raise ValueError('C20J start or endpoint violates incident guards')
    for j in ORDER:
        lo,hi=LIMITS[j]
        if not (lo+.025<end[j]<hi-.025):raise ValueError('goal too near firmware joint limit')
    q=list(start[:5])
    for j in ORDER:
        for k in range(251):
            trial=list(q);trial[j]=q[j]+(end[j]-q[j])*k/250
            if guard(trial):raise ValueError(f'Incident guard violated on A{j}: {guard(trial)}')
        q[j]=end[j]
    return {'start':start[:5], 'goal':end, 'order':ORDER,'checks':doc['candidates'][0]['model_checks']}


class SequentialGate:
    def __init__(self, plan):
        self.plan=plan
        self.phase='IDLE'
        self.start_requested=None
        self.started=None
        self.speed_requested=None
        self.source_poll=None
        self.current_pos=0
        self.stage_start=None
        self.stage_initial=None
        self.stage_command=None
        self.last_improved=None
        self.best_distance=None
        self.settled_since=None
        self.last_ack=None
        self.total=0

    @property
    def active(self):
        return self.phase in ('WAIT_SOURCE','WAIT_SPEED','MOVING')

    def _feedback_reason(self,now,state,q,last_j,require_start=False):
        if state!=2 or q is None or last_j is None or now-last_j>.25:
            return 'J2 feedback missing, stale or FAULT'
        if len(q)!=6 or abs(q[5]-OPEN)>.004:
            return 'gripper not open or feedback malformed'
        reason=guard(q[:5],slack=.008)
        if reason:return reason
        if require_start:
            diff=[abs(q[j]-self.plan['start'][j]) for j in range(5)]
            if max(diff)>.025:
                return 'READY pose changed; max difference %.4f rad'%max(diff)
        return None

    def request_start(self,now,state,q,last_j,stationary):
        if self.active:
            return [],['BLOCKED: C20K sequence already active']
        if self.phase in ('DONE','STOPPED'):
            return [],['BLOCKED: prior run finished or aborted; restart controller only after inspecting the arm and returning to READY safely']
        why=self._feedback_reason(now,state,q,last_j,True)
        if why:return [],['BLOCKED: '+why]
        if not stationary:return [],['BLOCKED: need 0.8s stable READY feedback']
        self.phase='WAIT_SOURCE';self.start_requested=now;self.started=now
        self.source_poll=now
        return ['?'],['START REQUEST ACCEPTED: checking firmware Serial authority automatically']

    def on_info(self,now,line,state,q,last_j,source_at=None):
        # Must only be called for lines from this bridge's serial owner.
        if not self.active:return [],[]
        if line.startswith('F '):return self.abort('ESP32 fault: '+line)
        if line.startswith('I control '):
            source=line[len('I control '):].split(';',1)[0].strip()
            if source!='Serial':return self.abort('authority changed to '+source)
            if self.phase=='WAIT_SOURCE' and self.start_requested is not None and now>=self.start_requested:
                why=self._feedback_reason(now,state,q,last_j,True)
                if why:return self.abort('preflight changed: '+why)
                self.phase='WAIT_SPEED';self.speed_requested=now
                return ['V 1.00'],['Serial control confirmed; setting firmware speed scale 1.00']
        if self.phase=='WAIT_SPEED' and line.startswith('I speed scale '):
            try:scale=float(line[len('I speed scale '):].split()[0])
            except (ValueError,IndexError):return self.abort('speed acknowledgment malformed')
            if abs(scale-1.0)>.001:return self.abort('speed scale does not equal 1.00')
            why=self._feedback_reason(now,state,q,last_j,True)
            if why:return self.abort('preflight changed: '+why)
            self.phase='MOVING';self.started=now
            return self._next_stage(now,q,first=True)
        if self.phase=='MOVING' and ' -> ' in line and line.startswith('I '):
            # Used only as informational confirmation; actual completion relies on J2 feedback.
            self.last_ack=now
        return [],[]

    def _next_stage(self,now,q,first=False):
        cmds=[];notes=[]
        while self.current_pos<len(ORDER):
            j=ORDER[self.current_pos];target=self.plan['goal'][j]
            if abs(q[j]-target)<=.008:
                notes.append(f'A{j}: already within 0.008 rad, skipped')
                self.current_pos+=1
                continue
            self.stage_start=now;self.stage_initial=list(q[:5]);self.stage_command=(j,target)
            self.last_improved=now
            self.best_distance=abs(q[j]-target)
            self.settled_since=None
            self.last_ack=None
            cmds.append('A %d %.6f'%(j,target))
            notes.append('STEP %d/5: commanding A%d -> %.6f (one axis only)'%(self.current_pos+1,j,target))
            return cmds,notes
        self.phase='DONE'
        cmds.append('X') # target reached; stop residual setpoints
        notes.append('C20K COMPLETE: all five joints reached targets; X sent; gripper remains OPEN')
        return cmds,notes

    def abort(self,why):
        if not self.active:return [],['STOPPED: '+why]
        self.phase='STOPPED'
        return ['X'],['C20K ABORT: '+why+'; X sent; no automatic restart']

    def tick(self,now,state,q,last_j,source,source_at):
        if not self.active:return [],[]
        why=self._feedback_reason(now,state,q,last_j)
        if why:return self.abort(why)
        # Repeat ? frequently so RC/ROS priority changes are detected.
        if self.phase=='WAIT_SOURCE' and now-self.start_requested>1.8:
            return self.abort('no fresh firmware control confirmation')
        if self.phase=='WAIT_SPEED' and now-self.speed_requested>1.8:
            return self.abort('firmware speed not acknowledged')
        if self.phase=='MOVING' and (source!='Serial' or source_at is None or now-source_at>1.6):
            return self.abort('firmware authority feedback stale or changed')
        if self.phase=='MOVING':
            j,target=self.stage_command
            # Other axes should remain fixed during this stage. Unexpected motion = stop.
            for k in range(5):
                if k!=j and abs(q[k]-self.stage_initial[k])>.028:
                    return self.abort('unexpected A%d motion while moving A%d'%(k,j))
            # Never go into the known forbidden A1 / A3 state.
            if guard(q[:5],slack=.008):return self.abort(guard(q[:5],slack=.008))
            dist=abs(q[j]-target)
            if dist < self.best_distance-.002:
                self.best_distance=dist;self.last_improved=now
            if abs(q[j]-self.stage_initial[j])>.035 and dist>abs(target-self.stage_initial[j])+.045:
                return self.abort('A%d moving away from goal'%j)
            timeout=max(10.,min(35.,abs(target-self.stage_initial[j])/SPEEDS[j]*4+7))
            if now-self.stage_start>timeout:
                return self.abort('A%d timeout after %.1f seconds'%(j,timeout))
            if dist>.025 and now-self.last_improved>4.5:
                return self.abort('A%d encoder not progressing'%j)
            if dist<=.008:
                if self.settled_since is None:self.settled_since=now
                if now-self.settled_since>=.45:
                    self.current_pos+=1
                    return self._next_stage(now,q)
            else:self.settled_since=None
        if self.source_poll is None or now-self.source_poll>=.55:
            self.source_poll=now
            return ['?'],[]
        return [],[]


def mock_tests(plan):
    # Pure Python simulation; zero serial or ROS access.
    g=SequentialGate(plan);start=plan['start']+[.04]
    cmds,notes=g.request_start(1.,2,start,1.,True)
    assert cmds==['?'] and g.phase=='WAIT_SOURCE'
    cmds,_=g.on_info(1.01,'I control Serial; CAN online',2,start,1.01)
    assert cmds==['V 1.00']
    cmds,_=g.on_info(1.02,'I speed scale 1.00',2,start,1.02)
    assert g.phase=='MOVING' and cmds[0].startswith('A 2 '),(g.phase,cmds)
    sent=list(cmds)
    now=1.02
    q=list(start)
    for j in ORDER:
        for step in range(1,45):
            now+=.07
            x=plan['start'][j]+(plan['goal'][j]-plan['start'][j])*min(1,step/35)
            q[j]=x
            cmds,notes=g.tick(now,2,q,now,'Serial',now)
            sent+=cmds
            if g.phase=='STOPPED':raise AssertionError('unexpected abort: '+str(notes))
        q[j]=plan['goal'][j]
    for step in range(15):
        now+=.07
        cmds,_=g.tick(now,2,q,now,'Serial',now)
        sent+=cmds
        if g.phase=='DONE':break
    assert g.phase=='DONE',(g.phase,sent)
    assert [int(c.split()[1]) for c in sent if c.startswith('A ')]==[2,4,3,1]
    assert sent.count('X')==1
    g=SequentialGate(plan);q=plan['start']+[.04]
    g.request_start(1,2,q,1,True);g.on_info(1.01,'I control Serial',2,q,1.01)
    g.on_info(1.02,'I speed scale 1.00',2,q,1.02)
    cmds,_=g.tick(1.40,2,q,1.02,'Serial',1.02)
    assert cmds==['X'] and g.phase=='STOPPED',cmds
    g=SequentialGate(plan);q=plan['start']+[.04]
    g.request_start(1,2,q,1,True);g.on_info(1.01,'I control RC',2,q,1.01)
    assert g.phase=='STOPPED'
    print('PASS: C20J order',list(ORDER),'| automatic start | target progression | X-on-completion | stale abort | RC abort')

if __name__=='__main__':
    p=load_plan(Path(__file__).with_name('c20j_offline_results.json'))
    print('MODEL-SAMPLED SEQUENTIAL ORDER:',p['order'])
    mock_tests(p)
    print('SIMULATION ONLY: no motors moved')
