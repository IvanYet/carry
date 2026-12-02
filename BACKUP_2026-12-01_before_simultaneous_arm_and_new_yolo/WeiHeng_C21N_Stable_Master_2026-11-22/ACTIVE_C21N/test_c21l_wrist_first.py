#!/usr/bin/env python3
"""Pure-Python checks of exactly matching new wrist-first order and plan revision."""
from pathlib import Path
import ast, json, time, tempfile
from datetime import datetime,timezone
from cycle_gate_c21 import Cycle,APPROACH,RETURN,READY
from cycle_gate_c21g import MoveGripCycle
from sequential_gate_c20k import ORDER,guard
from cycle_preflight_c21c import load_recent_plan,EXPECTED_REVISION
assert APPROACH==ORDER==(0,2,4,3,1)
assert RETURN==(1,3,4,2,0)
assert EXPECTED_REVISION=='C21N_FORWARD13_WRIST_FIRST_FULL_CYCLE_V1'
from cycle_gate_c21 import GRASP_A1  # 29 Nov: grasp A1 is a setting (was fixed -1.2)
test_goal=[1.047068,GRASP_A1,.978929,-.630214,1.6013]
model={'start':list(READY),'goal':test_goal}
c=MoveGripCycle(model)
assert [a[1] for a in c.seq['APPROACH']]==[0,2,4,3,1]
assert [a[1] for a in c.seq['RETURN']]==[1,3,4,2,0]
q=list(READY)
# A4 must complete its entire rotation before A3 or A1 moves at all.
for axis in APPROACH:
    assert guard(q) is None,(axis,guard(q))
    initial=q[axis]
    for step in range(501):
        qs=q.copy();qs[axis]=initial+(test_goal[axis]-initial)*step/500
        assert guard(qs) is None,(axis,step,guard(qs))
        if axis==4:
            assert abs(qs[1]-READY[1])<1e-10
            assert abs(qs[3]-READY[3])<1e-10
    q[axis]=test_goal[axis]
# After release, A1 is retracted *before* wrist re-rotation.
for axis in RETURN:
    if axis==4:
        assert abs(q[1]-READY[1])<1e-10
        assert abs(q[3]-READY[3])<1e-10
    initial=q[axis]
    for step in range(501):
        qs=q.copy();qs[axis]=initial+(READY[axis]-initial)*step/500
        assert guard(qs) is None,(axis,step,guard(qs))
    q[axis]=READY[axis]
assert max(abs(q[i]-READY[i]) for i in range(5))<1e-10
print('C21L WRIST-FIRST TEST PASS: rotated A4 before descending A3/A1; retracted A1/A3 before return wrist rotation')
print('NO ROS, SERIAL OR MOTOR ACCESS')
