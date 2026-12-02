#!/usr/bin/env python3
"""Pure C21C checks. This module never accesses motors, ROS, or serial."""
from pathlib import Path
from datetime import datetime, timezone
import math, json, time

EXPECTED_REVISION = 'C21N_FORWARD13_WRIST_FIRST_FULL_CYCLE_V1'
READY = (1.06, -.35, .9, -1.5, -.2)
LIMITS = ((.02,2.65),(-1.60,.30),(-1.23,1.60),(-1.54,1.26),(-1.55,3.14))


def recent_feedback(now, state, q, last_j, required_state=2, max_age=.5):
    return state == required_state and last_j is not None and 0 <= now-last_j < max_age and (q is None or len(q)==6)


def permit_h(now, state, q, last_j, stationary, cycle_active):
    if cycle_active:
        return 'Cycle is active; use X / C21STOP to abort. Never home with a bag attached.'
    if state not in (0,2):
        return 'H only in J0 UNHOMED or J2 READY. J3 fault requires inspection and R first.'
    if not recent_feedback(now,state,q,last_j,state,.5):
        return 'Need fresh J0/J2 feedback to home.'
    if state == 2:
        if q is None or abs(q[5]-.04)>.003:
            return 'Open/release the gripper and remove the bag before homing.'
        if not stationary:
            return 'Arm must be stationary for at least 0.8s before homing.'
    return None


def permit_manual_axis(now, state, q, last_j, stationary, cycle_active, index, target):
    if cycle_active:
        return 'Manual A commands blocked while a cycle is active.'
    if not recent_feedback(now,state,q,last_j,2,.3) or q is None:
        return 'Need fresh J2 feedback for manual READY adjustment.'
    if not stationary:
        return 'Wait for the previous joint to become stationary.'
    if abs(q[5]-.04)>.003:
        return 'Release the bag and open the gripper before manual READY adjustment.'
    if index not in range(5) or not math.isfinite(target):
        return 'Invalid axis/target.'
    lo,hi=LIMITS[index]
    if not lo<=target<=hi:
        return 'Target outside firmware joint limits.'
    # This is the *known* hardware collision combination from the C20C2 incident.
    for k in range(101):
        sample=list(q[:5]);sample[index]=q[index]+(target-q[index])*k/100
        if sample[1]<-1.10 and sample[3]<-1.15:
            return 'Rejected known dangerous A1/A3 collision combination.'
    return None


def load_recent_plan(path, min_generated_epoch=0, now_epoch=None):
    path=Path(path)
    if not path.is_file():
        raise ValueError('Fresh plan missing. From a second terminal run ./PLAN_FRESH.sh first.')
    doc=json.loads(path.read_text())
    if doc.get('planning_revision')!=EXPECTED_REVISION or doc.get('full_cycle_model_valid') is not True:
        raise ValueError('File is not a freshly full-cycle checked C21B/C21C plan.')
    if (abs(float(doc.get('c21n_forward_offset_m',-1))-.013)>1e-8 or
        abs(float(doc.get('c21n_retreat_from_legacy_m',-1))-.035)>1e-8):
        raise ValueError('Plan lacks C21N +13mm forward calibration; replan with C21N.')
    if (doc.get('approach_order')!=[0,2,4,3,1] or doc.get('return_order')!=[1,3,4,2,0] or
        doc.get('wrist_first_before_descent') is not True):
        raise ValueError('Plan was not checked against C21L wrist-first movement order.')
    audit=doc.get('stages_audited',[])
    actual_approach=[x.get('axis') for x in audit if x.get('group')=='APPROACH']
    actual_return=[x.get('axis') for x in audit if x.get('group')=='RETURN']
    if actual_approach!=[0,2,4,3,1] or actual_return!=[1,3,4,2,0]:
        raise ValueError('MoveIt audit stages do not match physical C21L command order.')
    if doc.get('status')!='OFFLINE_CANDIDATES_ONLY_NO_PHYSICAL_EXECUTION':
        raise ValueError('Unexpected plan status.')
    planned_at=datetime.fromisoformat(doc['planned_utc'])
    if planned_at.tzinfo is None:raise ValueError('Plan timestamp is not timezone-aware.')
    plan_epoch=planned_at.timestamp()
    if now_epoch is None:now_epoch=time.time()
    age=now_epoch-plan_epoch
    if not 0<=age<=300:
        raise ValueError('Plan is older than five minutes. Rerun ./PLAN_FRESH.sh.')
    if plan_epoch<=min_generated_epoch:
        raise ValueError('Plan predates homing/manual move or a prior cycle. Run ./PLAN_FRESH.sh again.')
    if doc.get('cycle_state_checks',0)<900 or doc.get('approach_state_checks',0)<250:
        raise ValueError('Sampled MoveIt checks missing.')
    if len(doc.get('candidates',[]))!=1 or doc['candidates'][0].get('model_valid') is not True:
        raise ValueError('No valid model target.')
    return doc
