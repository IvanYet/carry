"""30 Nov: READ-ONLY forward kinematics of the friend's arm (reference_arm_model.urdf) to compare the
carry poses. Touches no robot, no mission code. Output: wrist (link_5 origin) and the point 0.12 m
beyond it along the gripper axis, in the ARM base frame and in the ROBOT base frame (mount from
~/.ros/help_me_carry/arm_mount.json), plus the horizontal distance from the robot centre
(Nav2 robot_radius = 0.25 m)."""
import json, math
from pathlib import Path
import numpy as np

def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rx = np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]]); Ry = np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])
    Rz = np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]])
    return Rz @ Ry @ Rx

def axis_rot(a, q):
    a = np.array(a, float); a /= np.linalg.norm(a)
    K = np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]])
    return np.eye(3) + math.sin(q)*K + (1-math.cos(q))*K@K

# (xyz, rpy, axis) per joint, base_link -> link_5 (from reference_arm_model.urdf)
CHAIN = [((0,0,0.0615),(0,0,0),(0,0,1)),
         ((0,0.0114,0.075),(0,0,-math.pi/2),(1,0,0)),
         ((0.03,0,0.24),(0,math.pi/2,0),(0,0,1)),
         ((0,0.24,-0.015),(-math.pi/2,math.pi,0),(0,1,0)),
         ((0,0,0.13),(0,0,0),(0,0,1))]

def fk(q):
    R, p = np.eye(3), np.zeros(3)
    for (xyz, rp, ax), qi in zip(CHAIN, q):
        p = p + R @ np.array(xyz)
        R = R @ rpy(*rp) @ axis_rot(ax, qi)
    return p, R                      # link_5 origin and orientation in the arm base frame

M = json.loads((Path.home()/'.ros/help_me_carry/arm_mount.json').read_text())
def to_robot(p):
    c, s = math.cos(M['yaw']), math.sin(M['yaw'])
    return np.array([M['x'] + c*p[0] - s*p[1], M['y'] + s*p[0] + c*p[1], p[2]])

POSES = {
 'GRASP (last plan)': [1.1099, -1.28, 1.0257, -0.8797, 1.6153],
 'HOLD  (after lift)': [1.1574, -0.7008, 1.2848, -1.2367, 1.8171],
 'READY': [1.0699, -0.3508, 0.9, -1.4997, -0.1977],
 'HOME (folded)': [0.0521, 0.3, -1.2001, 1.2608, -1.5157],
}
# candidate tucks: HOLD -> HOME blend on A1/A2/A3 only (A0 and A4 as in HOLD, so the bag stays level)
H, HM = np.array(POSES['HOLD  (after lift)']), np.array(POSES['HOME (folded)'])
for t in (0.25, 0.5, 0.75):
    q = H.copy(); q[1:4] = H[1:4] + t*(HM[1:4]-H[1:4])
    POSES['tuck t=%.2f (A1,A2,A3 toward HOME)' % t] = list(q)

print('%-38s %-26s %-26s %s' % ('pose', 'wrist, arm frame (m)', 'wrist, robot frame (m)', 'reach from robot centre / z'))
for name, q in POSES.items():
    p, R = fk(q)
    tip = p + R @ np.array([0, 0, 0.12])          # 0.12 m along the wrist z axis (finger direction is an ASSUMPTION)
    for lab, pt in (('wrist', p), ('tip~', tip)):
        r = to_robot(pt)
        print('%-38s %-26s %-26s %.2f m  z=%+.2f' % (name if lab == 'wrist' else '', 
              '(%+.2f %+.2f %+.2f)' % tuple(pt), '(%+.2f %+.2f %+.2f)' % tuple(r), math.hypot(r[0], r[1]), r[2]))
print('\nrobot_radius 0.25 m: anything with reach > 0.25 m sticks out of the Nav2 footprint.')
print('q order: base_joint, joint_1, joint_2, joint_3, joint_4  (limits -> A0 .02..2.65, A1 -1.60..0.30, A2 -1.23..1.60, A3 -1.54..1.26, A4 -1.55..3.14)')
