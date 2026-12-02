#!/usr/bin/env python3
"""C21D after-H gripper state reconciliation. Pure state machine: no IO here.

The bridge is the only serial owner. A successful complete H is recognized by
firmware I HOMED, then stationary J2. We send a read-only '?' probe and, only
under fresh Serial authority and stationary encoder feedback, one P command
holding all live axis coordinates and asking the gripper servo to open to 0.04m.

This is an ACTIVE servo movement. Use only with an EMPTY gripper and clear jaws.
The 0.04 reported J position is a firmware position estimate, not a sensor.
"""
import math

OPEN = 0.04


def stable(window):
    return (len(window) >= 3 and window[-1][0]-window[0][0] >= 0.8
            and all(max(p[1][i] for p in window)-min(p[1][i] for p in window) <= 0.006
                    for i in range(5)))


class AutoPostHomeOpen:
    def __init__(self):
        self.phase = 'idle'
        self.home_ack = False
        self.started = 0.0
        self.probe_at = 0.0
        self.probe_first_at = 0.0
        self.probe_attempts = 0
        self.preview_at = 0.0
        self.sent_at = 0.0
        self.reference = None
        self.failure = None

    @property
    def active(self):
        return self.phase not in ('idle', 'done', 'failed')

    def begin(self, now):
        self.phase = 'homing'
        self.home_ack = False
        self.started = now
        self.probe_at = self.probe_first_at = self.preview_at = self.sent_at = 0.0
        self.probe_attempts = 0
        self.reference = None
        self.failure = None

    def acknowledge(self):
        if self.phase == 'homing':
            self.home_ack = True

    def cancel(self):
        self.phase = 'idle'
        self.home_ack = False
        self.reference = None

    def _fail(self, reason, need_stop=False):
        self.phase = 'failed'
        self.failure = reason
        return (['X'] if need_stop else []), ['AUTO GSYNC FAILED: '+reason+'; READY movement locked; inspect gripper/serial.']

    def tick(self, now, state, q, last_j, window, source, source_at):
        if not self.active:
            return [], []
        if self.phase == 'homing':
            if state == 3:
                return self._fail('firmware fault during H')
            if now-self.started > 300:
                return self._fail('no complete homing acknowledgment within five minutes')
            if not self.home_ack:
                return [], []
            if not self._j2(now,state,q,last_j) or not stable(window):
                return [], []
            if abs(q[5]-OPEN) <= .003:
                self.phase = 'done'
                return [], ['HOMING + GSYNC COMPLETE: gripper already reports OPEN 0.0400m; READY unlocked.']
            if not -.001 <= q[5] <= .041:
                return self._fail('unexpected gripper reading after homing')
            self.reference = tuple(q[:5])
            self.phase = 'source_probe'
            self.probe_at = self.probe_first_at = now
            self.probe_attempts = 1
            return ['?'], ['HOMING COMPLETE: J2 stable; AUTO GSYNCOPEN CHECK: requesting fresh Serial authority (attempt 1/5).']
        if not self._j2(now,state,q,last_j):
            return self._fail('stale or invalid J2 during gripper sync', need_stop=self.phase=='verify')
        if not stable(window):
            return self._fail('arm moved during post-home gripper sync', need_stop=self.phase=='verify')
        if any(abs(q[i]-self.reference[i]) > .005 for i in range(5)):
            return self._fail('joint position changed >0.005rad since homing check', need_stop=self.phase=='verify')
        if self.phase == 'source_probe':
            # Firmware prints I control ... as the FIRST line of a '?' reply.
            # A dropped/missed line should trigger another read-only probe,
            # NEVER a motion command or an assumption of Serial authority.
            if source_at is not None and source_at >= self.probe_first_at:
                if source != 'Serial':
                    return self._fail('firmware authority is '+str(source)+' not Serial')
                if now-source_at <= 2.0:
                    self.phase = 'preview'
                    self.preview_at = now
                    preview = self._payload(q)
                    return [], ['AUTO GSYNCOPEN CHECK PASS: '+preview+' (holds live axes, opens EMPTY gripper).']
            if now-self.probe_first_at > 6.0:
                return self._fail('no fresh firmware ? authority reply after 5 probes')
            if self.probe_attempts < 5 and now-self.probe_at >= 1.0:
                self.probe_at = now
                self.probe_attempts += 1
                return ['?'], [f'AUTO GSYNC: retrying missing authority line (probe {self.probe_attempts}/5); NO motor command']
            return [], []
        if self.phase == 'preview':
            if source != 'Serial' or source_at is None or now-source_at > 2:
                return self._fail('lost Serial control before auto confirm')
            if now-self.preview_at < 0.15:
                return [], []
            self.phase = 'verify'
            self.sent_at = now
            return [self._payload(q)], ['AUTO GSYNCOPEN CONFIRM: opening EMPTY gripper to 0.0400m; verifying J feedback.']
        if self.phase == 'verify':
            if now-self.sent_at > 5.0:
                return self._fail('gripper OPEN position did not converge within 5s', need_stop=True)
            if now-self.sent_at >= 0.35 and abs(q[5]-OPEN) <= .003:
                self.phase = 'done'
                return [], ['HOMING + AUTO GSYNC COMPLETE: J reports gripper 0.0400m OPEN; READY unlocked.']
        return [], []

    @staticmethod
    def _payload(q):
        assert len(q)>=6 and all(math.isfinite(x) for x in q)
        return 'P ' + ' '.join('%.5f'%x for x in q[:5]) + ' 0.04000'

    @staticmethod
    def _j2(now,state,q,last_j):
        return (state == 2 and q is not None and len(q)==6
                and last_j is not None and 0 <= now-last_j < .30)
