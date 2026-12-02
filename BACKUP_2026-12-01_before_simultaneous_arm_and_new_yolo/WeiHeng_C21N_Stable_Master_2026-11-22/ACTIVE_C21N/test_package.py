#!/usr/bin/env python3
"""C21C static/logic tests; NEVER opens serial/ROS, NEVER moves hardware."""
import ast, math, json, tempfile, time
from pathlib import Path
from datetime import datetime,timezone,timedelta
root=Path(__file__).resolve().parent
for f in root.glob('*.py'):
    ast.parse(f.read_text(),filename=str(f))
from cycle_preflight_c21c import permit_h,permit_manual_axis,load_recent_plan
now=400.0
q=[1.06,-.35,.9,-1.5,-.2,.04]
assert permit_h(now,2,q,now,True,False) is None
assert permit_h(now,0,None,now,False,False) is None
assert permit_h(now,2,q,now,True,True) is not None
assert permit_h(now,2,q[:5]+[.005],now,True,False) is not None
assert permit_h(now,3,q,now,True,False) is not None
assert permit_manual_axis(now,2,q,now,True,False,0,1.06) is None
assert permit_manual_axis(now,2,q,now,True,True,0,1.06) is not None
assert permit_manual_axis(now,2,q,now,True,False,0,9.) is not None
assert permit_manual_axis(now,2,q,now,False,False,0,1.06) is not None
# 26 Nov (user decision): C20C2 A1/A3 crash guard removed, so this pose is now permitted.
assert permit_manual_axis(now,2,[1.06,-1.2,.9,-1.5,-.2,.04],now,True,False,0,1.06) is None
with tempfile.TemporaryDirectory() as td:
    p=Path(td)/'plan.json';stamp=datetime.now(timezone.utc)
    doc={'planning_revision':'C21N_FORWARD13_WRIST_FIRST_FULL_CYCLE_V1',
         'c21n_forward_offset_m':.013,'c21n_retreat_from_legacy_m':.035,
         'approach_order':[0,2,4,3,1],'return_order':[1,3,4,2,0],
         'wrist_first_before_descent':True,
         'stages_audited':[{'group':'APPROACH','axis':j} for j in (0,2,4,3,1)]
                         +[{'group':'RETURN','axis':j} for j in (1,3,4,2,0)],
         'full_cycle_model_valid':True,'status':'OFFLINE_CANDIDATES_ONLY_NO_PHYSICAL_EXECUTION',
         'planned_utc':stamp.isoformat(),'cycle_state_checks':2100,'approach_state_checks':910,
         'candidates':[{'model_valid':True}]}
    p.write_text(json.dumps(doc))
    assert load_recent_plan(p,min_generated_epoch=stamp.timestamp()-1)['cycle_state_checks']==2100
    for change in ({'full_cycle_model_valid':False},{'planned_utc':(stamp-timedelta(seconds=400)).isoformat()},
                   {'cycle_state_checks':10}):
        bad={**doc,**change};p.write_text(json.dumps(bad))
        try:load_recent_plan(p)
        except ValueError:pass
        else:raise AssertionError('Must refuse invalid/old plan: '+str(change))
    # Reject legacy path or forged stage-order declarations even with a fresh timestamp.
    for wrong in (
        {'planning_revision':'C21B_FRESH_MOVEIT_FULL_CYCLE_V1'},
        {'approach_order':[0,2,3,1,4]},
        {'stages_audited':[{'group':'APPROACH','axis':j} for j in (0,2,3,1,4)]
                          +[{'group':'RETURN','axis':j} for j in (1,3,4,2,0)]},
    ):
        p.write_text(json.dumps({**doc,**wrong}))
        try:load_recent_plan(p)
        except ValueError:pass
        else:raise AssertionError('Legacy/wrong path should be rejected: '+str(wrong))
    p.write_text(json.dumps(doc))
    try:load_recent_plan(p,min_generated_epoch=stamp.timestamp()+1)
    except ValueError:pass
    else:raise AssertionError('Must refuse plan older than last H/manual A')
from cycle_gate_c21 import test
# Synthetic C21B-shaped, model-checked target for pure state-machine test.
plan={'start':[1.06,-.35,.90,-1.5,-.2],
      'goal':[1.047068,__import__('cycle_gate_c21').GRASP_A1,.978929,-.630214,1.6013]}  # 29 Nov: grasp A1 setting
test(plan)
print('C21C TEST PASS: H idle J0/J2; J3/active/regrip guards; manual READY; fresh-only planning; C21 cycle simulation')
print('NO SERIAL OR MOTOR MOVEMENT')

# C21D extra state machine regression tests (pure Python only).
import subprocess, sys
subprocess.run([sys.executable, str(root/'test_auto_gsync.py')], check=True)
bridge = (root/'arm_serial_ros_c20k.py').read_text()
assert 'c21_posthome.tick(' in bridge and "uc=='C21SYNCOPEN'" in bridge
assert 'c21_posthome.begin(now21)' in bridge and 'c21_posthome.acknowledge()' in bridge

import subprocess,sys
subprocess.run([sys.executable,str(root/'test_dynamic_target.py')],check=True)

import subprocess,sys
subprocess.run([sys.executable,str(root/"test_fresh_ik_c21f.py")],check=True)

subprocess.run([sys.executable,str(root/'test_left_15mm_c21k.py')],check=True)

subprocess.run([sys.executable,str(root/'test_c21l_wrist_first.py')],check=True)

subprocess.run([sys.executable,str(root/"test_c21n_forward13.py")],check=True)
