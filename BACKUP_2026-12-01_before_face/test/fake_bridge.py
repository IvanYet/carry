#!/usr/bin/env python3
"""Stand-in for arm_serial_ros_c20k.py --c21-cycle (NO serial, NO motors).

Prints the same lines the real bridge/cycle gates print, and streams J feedback
lines so tests can follow joint values. Like the real bridge it ignores stdin
unless stdin is a TTY. Behaviour knobs via env:
  FAKE_STATE   UNHOMED | READY | FAULT          (firmware state at start)
  FAKE_POSE    READY | HOME                     (joint pose at start)
  FAKE_GRIP    gripper opening at start (default 0.040)
  FAKE_ABORT   phase name where 'C21 ABORT' is printed instead of progressing
  FAKE_CMDLOG  file to append every received command to
"""
import os
import select
import sys
import time

READY = [1.060, -0.350, 0.900, -1.500, -0.200]
HOME = [0.0491, 0.3000, -1.2000, 1.2595, -1.5160]
GOAL = [1.0736, -1.2, 0.9305, -0.6044, 1.6013]

if os.environ.get('C21_POSTLIFT_MODE') != 'V6' or os.environ.get('C21_V7_OPERATOR_TRIAL'):
    print('FAKE: refusing, expected C21_POSTLIFT_MODE=V6 without operator trial', flush=True)
    sys.exit(3)
if os.environ.get('ROS_DOMAIN_ID') != '0':
    print('FAKE: refusing, expected ROS_DOMAIN_ID=0', flush=True)
    sys.exit(4)

state = os.environ.get('FAKE_STATE', 'READY')
q = list({'READY': READY, 'HOME': HOME, 'HOLD': [0.995, -0.700, 1.105, -0.707, 1.601]}[os.environ.get('FAKE_POSE', 'READY')])
q.append(float(os.environ.get('FAKE_GRIP', '0.040')))
abort_at = os.environ.get('FAKE_ABORT', '')
cmdlog = os.environ.get('FAKE_CMDLOG')
code = {'UNHOMED': 0, 'HOMING': 1, 'READY': 2, 'FAULT': 3}

print('[CONNECTED] /dev/fake @ 115200; DTR=ON RTS=OFF', flush=True)
print('[C21C] LIVE bridge mode: H/manual READY available BEFORE planning', flush=True)
print('[ESP32 STATE] UNKNOWN -> %s' % state, flush=True)

script = []   # (time, kind, payload)


def say(text):
    print('[C21C] ' + text, flush=True)


def later(dt, kind, payload=None):
    script.append((time.monotonic() + dt, kind, payload))


def phase(name, dt, text, pose=None):
    if abort_at == name:
        later(dt, 'say', 'C21 ABORT: fake failure in %s; X sent for axes (X does not stop servo). No automatic resume.' % name)
        return False
    later(dt, 'pose', pose)
    later(dt, 'say', text)
    return True


last_j = 0.0
while True:
    now = time.monotonic()
    for item in sorted([s for s in script if s[0] <= now]):
        script.remove(item)
        _, kind, payload = item
        if kind == 'say':
            say(payload)
        elif kind == 'pose' and payload is not None:
            q[:] = payload
        elif kind == 'state':
            print('[ESP32 STATE] %s -> %s' % (state, payload), flush=True)
            state = payload
    if now - last_j > 0.05:
        last_j = now
        print('J %d %s' % (code[state], ' '.join('%.4f' % v for v in q)), flush=True)
    if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0.02)[0]:
        cmd = sys.stdin.readline().strip().upper()
        if not cmd:
            continue
        if cmdlog:
            with open(cmdlog, 'a') as f:
                f.write(cmd + '\n')
        print('[C21C -> ESP32] ' + cmd, flush=True)
        if cmd == 'R':
            if state != 'FAULT':
                say('R BLOCKED: only permitted in J3 FAULT after investigating the fault')
            elif os.environ.get('FAKE_R_FAILS') != '1':
                later(0.2, 'state', 'UNHOMED')
            continue
        if cmd == 'H':
            later(0.1, 'state', 'HOMING')
            later(0.3, 'state', 'READY')
            later(0.3, 'pose', HOME + [0.040])
            later(0.4, 'say', 'HOMING + AUTO GSYNC COMPLETE: J reports gripper 0.0400m OPEN; READY unlocked.')
        elif cmd == 'C21READY':
            later(0.3, 'pose', READY + [q[5]])
            later(0.35, 'say', 'RETURN READY COMPLETE: A0 1.060 A1 -0.350 A2 0.900 A3 -1.500 A4 -0.200; X sent; gripper OPEN')
        elif cmd in ('C21MOVE', 'C21START'):
            if abort_at == 'BLOCKED':
                say('C21START BLOCKED: Fresh plan missing.')
                continue
            say('[C21N] ACTIVE +13mm FORWARD / LEFT 15mm; plan revision C21N_FORWARD13_WRIST_FIRST_FULL_CYCLE_V1')
            (phase('APPROACH', 0.3, 'V6 APPROACH COMPLETE: stopping axes; checking fresh, stationary, approved grasp pose before AUTO CLOSE.', GOAL + [0.040])
             and phase('CLOSE', 0.6, 'V6 AUTO ALIGNMENT PASS: issuing CLOSE 1/4 without extra operator command', GOAL + [0.005])
             and phase('LIFT', 0.9, 'V6 AUTO LIFT HOLD: A1 target -0.700rad. Grip is NOT force-sensed. ',
                       [GOAL[0], -0.700, GOAL[2], GOAL[3], GOAL[4], 0.005]))
        elif cmd == 'C21SYNCOPEN':
            later(0.3, 'pose', q[:5] + [0.040])
            later(0.4, 'say', 'HOMING + AUTO GSYNC COMPLETE: J reports gripper 0.0400m OPEN; READY unlocked.')
        elif cmd.startswith('A '):
            _, j, t = cmd.split()
            nq = list(q); nq[int(j)] = float(t)
            later(0.3, 'pose', nq)
            later(0.5, 'say', 'A%s reached %.6f, stationary confirmation complete' % (j, float(t)))
        elif cmd in ('X', 'C21STOP'):
            script.clear()
        elif cmd == 'C21GRIP OK':
            later(0.3, 'say', 'LOWERING DONE at original pickup floor pose.')
        elif cmd == 'C21SUPPORTED':
            later(0.3, 'pose', READY + [0.040])
            later(0.4, 'say', 'C21 COMPLETE: bag released; gripper OPEN; arm at READY. X sent.')
