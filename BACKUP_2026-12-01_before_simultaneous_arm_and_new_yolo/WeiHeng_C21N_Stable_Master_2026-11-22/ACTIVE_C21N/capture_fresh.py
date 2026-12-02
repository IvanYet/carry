#!/usr/bin/env python3
"""Read live Orbbec base contacts plus stable READY J2 from domain0; never send movement."""
import json,os,time,statistics,sys,datetime
from pathlib import Path

def main():
 if os.getenv('ROS_DOMAIN_ID')!='0':raise RuntimeError('capture requires domain0')
 import rclpy
 from std_msgs.msg import String
 from sensor_msgs.msg import JointState
 from rclpy.qos import qos_profile_sensor_data
 rclpy.init()
 node=rclpy.create_node('c21b_capture_fresh_readonly')
 base=[];camera=[];qs=[];sub=[]
 # 28 Nov (user): "once BOTH_CONTACTS_MEASURED is confirmed, plan the pickup from that reading".
 # The search saves the confirmed reading (base_link contacts = fixed arm base frame, so it stays
 # valid after the arm moves) and passes it here. Live joint feedback is still required below.
 # Backup: SAVED_READING_ORIGINAL_BACKUP_20261128
 saved_path=os.getenv('C21_SAVED_DETECTION')
 saved=json.loads(Path(saved_path).read_text()) if saved_path else None
 if saved is not None:
  saved_age=time.time()-float(saved['saved_unix'])
  if not 0<=saved_age<=120:raise RuntimeError('saved search reading too old (%.0fs)'%saved_age)
  base.append((time.monotonic(),saved['base']));camera.append((time.monotonic(),saved['camera']))
 def handle(d,t):
  try:
   x=json.loads(d.data)
   if x.get('status')=='BOTH_CONTACTS_MEASURED':t.append((time.monotonic(),x))
  except Exception:pass
 def joint(msg):
  d=dict(zip(msg.name,msg.position))
  names=('base_joint','joint_1','joint_2','joint_3','joint_4','left_finger_joint')
  if all(n in d for n in names):qs.append((time.monotonic(),[float(d[n]) for n in names]))
 if saved is None:
  sub.append(node.create_subscription(String,'/arm_orbbec/contacts_base_readonly',lambda x:handle(x,base),qos_profile_sensor_data))
  sub.append(node.create_subscription(String,'/task1/arm_camera/bag_grasp_candidates',lambda x:handle(x,camera),qos_profile_sensor_data))
 sub.append(node.create_subscription(JointState,'/arm_pose_preview/joint_states',joint,10))
 try:
  deadline=time.monotonic()+25
  while time.monotonic()<deadline:
   rclpy.spin_once(node,timeout_sec=.2)
   if base and camera and len(qs)>=12 and qs[-1][0]-qs[0][0]>=1.0:break
  if not base or not camera or len(qs)<12:raise RuntimeError('ROS camera/base conversion or bridge feedback missing; no plan generated')
  a=base[-1][1];b=camera[-1][1]
  if saved is None and (time.monotonic()-base[-1][0]>3 or time.monotonic()-camera[-1][0]>3):raise RuntimeError('stale camera data')
  if a.get('frame')!='base_link' or b.get('coordinate_frame')!='arm_camera_color_optical_frame':raise RuntimeError('unexpected detector frames')
  if a.get('status')!='BOTH_CONTACTS_MEASURED' or b.get('status')!='BOTH_CONTACTS_MEASURED':raise RuntimeError('contact measurements not both available')
  q=[statistics.median(x[i] for _,x in qs[-12:]) for i in range(6)]
  drift=max(abs(x[i]-q[i]) for _,x in qs[-12:] for i in range(5))
  if drift>.006:raise RuntimeError('arm not stationary; cannot capture live READY')
  target=(1.06,-.35,.9,-1.5,-.2)
  # 26 Nov: READY may be turned on the base (A0) to face a bag found by the A0 scan; A1..A4 must still be READY.
  if max(abs(q[i]-target[i]) for i in range(1,5))>.030 or not .045<=q[0]<=2.625:raise RuntimeError('arm not READY: '+str(q))
  if abs(q[5]-.04)>.003:raise RuntimeError('gripper not OPEN at READY')
  age=time.time()-float(b['timestamp_unix'])
  if not 0<=age<=(130 if saved is not None else 10):raise RuntimeError('camera timestamp age invalid %.1fs'%age)
  sep=float(a.get('separation_m',0))
  # 26 Nov: fixed 0.060-0.095 m bag-size limit removed (user: adapt to any competition bag size).
  if not sep>0:raise RuntimeError('invalid handle separation %.3fm'%sep)
  # 26 Nov: lowered 0.88 -> 0.65 at user request (bigger competition bag scored 0.69-0.76).
  if float(a.get('rim_confidence',0))<.65:raise RuntimeError('confidence below 0.65')
  if float(a.get('rgb_cloud_delta_ms',1000))>100:raise RuntimeError('RGB/depth desync')
  if a.get('left_method')!='DIRECT_MEASUREMENT' or a.get('right_method')!='DIRECT_MEASUREMENT':raise RuntimeError('contacts not directly measured')
  payload={'/arm_orbbec/contacts_base_readonly':{'payload':a},'/task1/arm_camera/bag_grasp_candidates':{'payload':b}}
  Path('c21_live_detection.json').write_text(json.dumps(payload,indent=2)+'\n')
  from datetime import datetime,timezone
  ready={'q':q,'capture_utc':datetime.now(timezone.utc).isoformat(),'sample_count':len(qs[-12:]),'max_variability_rad':drift,'source':'domain0 actual J2 bridge, stationary READY'}
  Path('c21_live_ready.json').write_text(json.dumps(ready,indent=2)+'\n')
  print('CAPTURE PASS: current base midpoint',[(a['left_base_xyz_m'][i]+a['right_base_xyz_m'][i])/2 for i in range(3)])
  print('READY',q,'gripper OPEN')
  if saved is not None:print('CAPTURE SOURCE: saved search reading %.0fs old, %s converter samples'%(saved_age,saved.get('samples','?')))
  if not a.get('camera_mount_calibrated') or not a.get('arm_position_live'):
   print('WARNING: converter camera_mount_calibrated / arm_position_live flags FALSE; model may not match physical pose')
  print('NO MOTOR MOVEMENT')
 finally:
  node.destroy_node();rclpy.shutdown()
if __name__=='__main__':
 try:main()
 except Exception as e:print('CAPTURE BLOCKED:',e,file=sys.stderr);sys.exit(2)
