#!/usr/bin/env python3
"""C21N V6: one-command approach -> four-stage auto-close -> lift to A1=-0.700.

Only changes WHEN existing, validated steps start, not individual step targets.
The arm automatically waits for a *fresh, stationary* approved pickup pose
before gripping. It stops at the original audited high-lift A1=-0.700, awaiting
operator inspection/confirmation before lowering. No auto-release/return.
No serial or ROS owned by this module.
"""
from cycle_gate_c21 import Cycle, OPEN_GRIP, GRASP_GRIP, arm, LIFT, LOWER, joints_within  # 28 Nov: A0_TOL

AUTO_ALIGN_SECONDS = .8
AUTO_ALIGN_TIMEOUT = 7.0
AUTO_ALIGN_VARIANCE = .006
AUTO_PLAN_ERROR = .015   # unchanged from old C21GRIP guard
AUTO_LIFT_HOLD_A1 = -.700  # original C21N full-lift waypoint, no new angle


class MoveGripCycle(Cycle):
    def __init__(self, plan):
        super().__init__(plan)
        # C21N's original full-cycle model audits exactly these same A1 steps.
        # Repartition its LIFT_AND_LOWER sequence into AUTO_LIFT then operator-
        # confirmed LOWER; this changes no targets, order, guards, or path.
        original = [x[2] for x in self.seq['LIFT_AND_LOWER']]
        assert original == list(LIFT[2:]) + list(LOWER), original
        assert LIFT[-1] == AUTO_LIFT_HOLD_A1
        self.seq['AUTO_LIFT'] = [arm(1, x) for x in LIFT[2:]]
        self.seq['LIFT_AND_LOWER'] = [arm(1, x) for x in LOWER]
        self.auto_align_started = None
        self.auto_align_first = None
        self.auto_align_seen_j = None
        self.auto_align_samples = 0

    def _next(self, now, q):
        if self.group == 'APPROACH' and self.index >= len(self.seq['APPROACH']):
            self.stage = None
            self.phase = 'AUTO_ALIGNMENT_SETTLE'
            self.auto_align_started = now
            self.auto_align_first = list(q[:5])
            self.auto_align_seen_j = None
            self.auto_align_samples = 0
            return ['X'], ['V6 APPROACH COMPLETE: stopping axes; checking fresh, stationary, approved grasp pose before AUTO CLOSE.']
        if self.group == 'TEST_LIFT' and self.index >= len(self.seq['TEST_LIFT']):
            return self._begin_group(now, q, 'AUTO_LIFT')
        if self.group == 'AUTO_LIFT' and self.index >= len(self.seq['AUTO_LIFT']):
            self.stage = None
            self.phase = 'AWAIT_GRIP'
            return ['X'], [
                'V6 AUTO LIFT HOLD: A1 target -0.700rad. Grip is NOT force-sensed. ',
                'Visually verify bag is held and path is safe. C21GRIP OK = lower toward floor; C21STOP = abort axes.'
            ]
        return super()._next(now, q)

    def confirm_alignment(self, now, state, q, last_j, stationary):
        # Preserve identical pre-close validation formerly checked when the
        # operator entered C21GRIP; now called automatically after settling.
        if self.phase != 'AWAIT_ALIGNMENT':
            return [], ['BLOCKED: AUTO alignment gate controls gripping; no manual C21GRIP needed']
        why = self._valid(now, state, q, last_j)
        if why: return self.abort(why)
        if not stationary: return [], ['BLOCKED: arm not stationary']
        if not joints_within(q, self.plan['goal'], range(5), AUTO_PLAN_ERROR):
            return self.abort('arm departed from fresh planned grasp pose before AUTO CLOSE')
        if abs(q[5] - OPEN_GRIP) > .003:
            return self.abort('gripper not OPEN 0.040 before AUTO CLOSE')
        return self._begin_group(now, q, 'CLOSE')

    def confirm_grip(self, now, state, q, last_j, stationary):
        # At -0.700 HIGH HOLD, operator confirms the grip before descent.
        if self.phase != 'AWAIT_GRIP':
            return [], ['BLOCKED: only after V6 AUTO LIFT HOLD']
        why = self._valid(now, state, q, last_j)
        if why: return self.abort(why)
        if not stationary: return [], ['BLOCKED: arm must settle before lowering']
        # 30 Nov (user: loosen the tolerance): the BASE joint (A0) slips ~0.1 rad while the robot drives with
        # the bag, so A0 only needs to be within A0_LOWER_TOL of the plan before lowering; A1..A4 unchanged.
        A0_LOWER_TOL = .30
        if (abs(q[1] - AUTO_LIFT_HOLD_A1) > .014 or not joints_within(q, self.plan['goal'], (2, 3, 4), .025)
                or abs(q[0] - self.plan['goal'][0]) > A0_LOWER_TOL):
            return [], ['BLOCKED: unexpected V6 high-lift pose']
        if abs(q[5] - GRASP_GRIP) > .003:
            return [], ['BLOCKED: gripper not at nominal closed target 0.005m']
        return self._begin_group(now, q, 'LIFT_AND_LOWER')

    def tick(self, now, state, q, last_j, source, source_at):
        if self.phase == 'AUTO_ALIGNMENT_SETTLE':
            why = self._valid(now, state, q, last_j)
            if why: return self.abort(why)
            if source != 'Serial' or source_at is None or now - source_at > 1.7:
                return self.abort('Serial authority lost during V6 auto alignment')
            if now - self.auto_align_started > AUTO_ALIGN_TIMEOUT:
                return self.abort('V6 automatic pre-grip alignment deadline exceeded')
            if not joints_within(q, self.plan['goal'], range(5), AUTO_PLAN_ERROR):
                return self.abort('V6 alignment outside approved fresh IK pose')
            if abs(q[5] - OPEN_GRIP) > .003:
                return self.abort('gripper changed before V6 auto close')
            if max(abs(q[k] - self.auto_align_first[k]) for k in range(5)) > AUTO_ALIGN_VARIANCE:
                self.auto_align_started = now
                self.auto_align_first = list(q[:5])
                self.auto_align_samples = 0
            if last_j is not None and last_j != self.auto_align_seen_j:
                self.auto_align_seen_j = last_j
                self.auto_align_samples += 1
            if now - self.auto_align_started >= AUTO_ALIGN_SECONDS and self.auto_align_samples >= 3:
                self.phase = 'AWAIT_ALIGNMENT'
                commands, notes = self.confirm_alignment(now, state, q, last_j, True)
                return commands, ['V6 AUTO ALIGNMENT PASS: issuing CLOSE 1/4 without extra operator command'] + notes
            if self.poll is None or now - self.poll >= .55:
                self.poll = now
                return ['?'], []
            return [], []
        return super().tick(now, state, q, last_j, source, source_at)
