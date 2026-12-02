#!/usr/bin/env python3
"""Offline C21B: fresh dual-handle conversion -> empirical proxy IK -> sampled MoveIt full cycle.
NO physical motor commands. Requires MoveIt domain37 offline only.
"""
import os,sys,json,math,datetime,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from fk_core import Chain,JOINTS
from sequential_gate_c20k import guard, LIMITS as LIMITS_FW
from dynamic_target_c21e import fresh_empirical_target, RETREAT_FROM_LEGACY_M, EFFECTIVE_FORWARD_M, FORWARD_UNIT_BASE
from fresh_ik_c21f import fit_fresh_proxy
from lateral_c21k import corrected_target, LEFT_M, adaptive_left_m, adaptive_forward_pullback_m, align_wrist_to_handle
ROOT=Path(__file__).resolve().parent
REFERENCE_MID=np.array([.2613,.4856,-.1382]);REFERENCE_PROXY=np.array([.3020887286089328,.5491227387317361,-.04555420044336177])
REFERENCE_GOAL=np.array([1.0736048885981044,-1.2,.9305379603766826,-.6044361506238767,1.6013])
E=np.array([1.06651,-1.2,.92,-.69025,1.60130]);OLD_E_PROXY=np.array([.29572531124358203,.5283900107542265,-.06355420044336178])
REF_YAW=math.degrees(math.atan2(.4658-.5054,.2932-.2294))
BAG_ID='step37b9_current_measured_bag_envelope';FLOOR_ID='step37b_ground_floor'
READY=np.array([1.060,-.350,.900,-1.500,-.200]);ORDER=(0,2,4,3,1);RETURN_ORDER=(1,3,4,2,0)

def main():
 if os.getenv('ROS_DOMAIN_ID')!='37':raise RuntimeError('ROS_DOMAIN_ID=37 required')
 import rclpy
 from moveit_msgs.srv import GetPlanningScene,ApplyPlanningScene,GetStateValidity,GetPositionFK
 from moveit_msgs.msg import PlanningSceneComponents,CollisionObject
 from rcl_interfaces.srv import GetParameters
 from rcl_interfaces.msg import ParameterType
 from sensor_msgs.msg import JointState
 from shape_msgs.msg import SolidPrimitive
 from geometry_msgs.msg import Pose
 from datetime import datetime,timezone
 data=json.loads((ROOT/'c21_live_detection.json').read_text())
 base=data['/arm_orbbec/contacts_base_readonly']['payload'];cam=data['/task1/arm_camera/bag_grasp_candidates']['payload']
 ready=json.loads((ROOT/'c21_live_ready.json').read_text());q0=np.array(ready['q'][:5]);grip=float(ready['q'][5])
 now=datetime.now(timezone.utc)
 age=(now-datetime.fromisoformat(ready['capture_utc'])).total_seconds()
 if age<0 or age>180:raise RuntimeError('READY/detection capture older than 3min; rerun ./PLAN_FRESH.sh')
 # 26 Nov: READY may be turned on the base (A0) to face a bag found by the A0 scan; A1..A4 must still be READY.
 if abs(grip-.04)>.003 or np.max(np.abs(q0[1:]-READY[1:]))>.03:raise RuntimeError('not at READY with gripper OPEN')
 # Base-face rotation: turn the measurement back by the base angle, run the UNCHANGED planner
 # in that straight-ahead frame (base_joint axis = base_link z through the origin, so this is
 # exact), and add the angle back onto A0 at the end.
 rot=float(q0[0]-READY[0])
 Rz_back=Rotation.from_euler('z',-rot).as_matrix()
 q0v=q0.copy();q0v[0]=READY[0]
 if guard(q0):raise RuntimeError('current joint state outside incident guards')
 if base['status']!='BOTH_CONTACTS_MEASURED' or cam['status']!='BOTH_CONTACTS_MEASURED':raise RuntimeError('measurement status changed')
 L_real=np.array(base['left_base_xyz_m'],float);R_real=np.array(base['right_base_xyz_m'],float)
 L=Rz_back@L_real;R=Rz_back@R_real;mid=(L+R)/2
 if abs(rot)>1e-6:print('BASE FACE ROTATION: A0 %.4f = READY %+.1f deg; planning in the straight-ahead frame'%(q0[0],math.degrees(rot)))
 yaw=math.degrees(math.atan2(R[1]-L[1],R[0]-L[0]))
 # 26 Nov: was a hard 8 deg limit; wrist A4 now follows the handle yaw (see align_wrist_to_handle).
 if abs(yaw-REF_YAW)>60:raise RuntimeError('handle yaw changed >60deg; outside wrist-follow range')
 # 26 Nov: fixed 0.060-0.095 m bag-size limit removed (user: adapt to any competition bag size).
 if not float(base['separation_m'])>0:raise RuntimeError('invalid handle separation')
 # Start with C20J +48mm measured-reference correction, retract 35mm in original forward direction.
 # Effective forward addition is +13mm, while the independent camera-left offset stays +15mm.
 # Do not reject merely because the bag's new position exceeds 45mm shift.
 # Reachability, conservative joint guards and complete MoveIt path validation still apply.
 target,delta,shift_m=fresh_empirical_target(mid,REFERENCE_MID,REFERENCE_PROXY)
 uncorrected_target=target.copy()
 left_m=adaptive_left_m(L,R)  # 26 Nov: 15 mm for the friend's bag, wider handles -> more
 target,lateral_offset=corrected_target(target,L,R,left_m)
 pullback_m=adaptive_forward_pullback_m(L,R)  # 26 Nov: 0 for the friend's bag; wider handles -> pull back
 target=target-pullback_m*FORWARD_UNIT_BASE
 print('ADAPTIVE FORWARD PULL-BACK: %.1fmm (after the unchanged C21N +13mm target; 0 for the reference handle gap)'%(pullback_m*1000))
 print('C21N FORWARD CORRECTION: +13.0mm, reduced by 35.0mm from C20J +48.0mm (20.0mm back from C21M)')
 print('C21K CAMERA-LEFT LATERAL CORRECTION: %.1fmm (toward the fresh left contact; horizontal base XY; 15.0mm for the reference handle gap)'%(left_m*1000))
 print('C21K TARGET BEFORE',np.round(uncorrected_target,6).tolist(),
       'BASE XY SHIFT',np.round(lateral_offset,6).tolist(),
       'CORRECTED TARGET',np.round(target,6).tolist())
 print('DETECTED midpoint',mid.tolist(),'delta_mm',(delta*1e3).round(2).tolist(),'yaw_deg',round(yaw,2))
 print('C21E DYNAMIC RETARGET shift_mm',round(shift_m*1000,2),
       '(45mm legacy cap removed; displacement is not a calibration guarantee)')
 print('C21N +13mm empirical forward correction PLUS camera-left 15mm: base-frame proxy target',target.tolist(),
       'mount_calibrated',base.get('camera_mount_calibrated'),'arm_position_live',base.get('arm_position_live'))
 rclpy.init();node=rclpy.create_node('c21b_fresh_offline_moveit_planner')
 def call(typ,name,req,timeout=15):
  client=node.create_client(typ,name)
  try:
   if not client.wait_for_service(timeout_sec=timeout):raise RuntimeError('service unavailable '+name)
   f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=timeout)
   if not f.done() or f.exception():raise RuntimeError('service call failed '+name)
   return f.result()
  finally:node.destroy_client(client)
 def js(q,grip_val=.04):
  j=JointState();j.name=list(JOINTS)+['left_finger_joint'];j.position=[float(x) for x in q]+[float(grip_val)];return j
 try:
  params=call(GetParameters,'/move_group/get_parameters',GetParameters.Request(names=['allow_trajectory_execution','moveit_manage_controllers','robot_description','robot_description_semantic']))
  if len(params.values)!=4:raise RuntimeError('missing MoveIt parameters')
  a,c,desc,sem=params.values
  if a.type!=ParameterType.PARAMETER_BOOL or a.bool_value or c.type!=ParameterType.PARAMETER_BOOL or c.bool_value:raise RuntimeError('offline execution must be disabled')
  chain=Chain(desc.string_value)
  if np.linalg.norm(chain.proxy(E)-OLD_E_PROXY)>.002:raise RuntimeError('URDF differs from physically used C20J reference')
  group=ET.fromstring(sem.string_value).find("group[@name='arm']")
  if group is None or group.find('chain') is None or group.find('chain').get('tip_link')!='gripper_base':raise RuntimeError('unexpected MoveIt group')
  scene_req=GetPlanningScene.Request();scene_req.components.components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
  scene=call(GetPlanningScene,'/get_planning_scene',scene_req).scene
  objs={o.id:o for o in scene.world.collision_objects}
  if not BAG_ID in objs or not FLOOR_ID in objs:raise RuntimeError('bag/floor collision objects missing')
  old=objs[BAG_ID]
  if len(old.primitives)!=1 or not old.primitive_poses:raise RuntimeError('bag collision shape mismatch')
  dims=np.array(old.primitives[0].dimensions)
  if np.max(np.abs(dims-[.15,.10,.20]))>.003:raise RuntimeError('bag envelope changed')
  bag=CollisionObject();bag.id=BAG_ID;bag.header.frame_id='base_link';bag.operation=CollisionObject.ADD
  solid=SolidPrimitive();solid.type=SolidPrimitive.BOX;solid.dimensions=[float(x) for x in dims]
  pose=Pose();pose.position.x=float(mid[0]);pose.position.y=float(mid[1]);pose.position.z=-.26
  quat=Rotation.from_euler('z',math.radians(yaw)).as_quat()
  pose.orientation.x=float(quat[0]);pose.orientation.y=float(quat[1]);pose.orientation.z=float(quat[2]);pose.orientation.w=float(quat[3])
  bag.primitives=[solid];bag.primitive_poses=[pose]
  patch=type(scene)();patch.is_diff=True;patch.robot_state.is_diff=True;patch.world.collision_objects=[bag]
  req=ApplyPlanningScene.Request();req.scene=patch
  if not call(ApplyPlanningScene,'/apply_planning_scene',req).success:raise RuntimeError('planning scene update refused')
  print('OFFLINE SCENE updated new bag and yaw; floor unchanged')
  # Search the original safe model envelope FIRST; then a specifically bounded
  # alternate elbow posture if the fresh target falls outside the old A3<=-.30 bound.
  # Use +13mm empirical forward target; retain A1=-1.20, A4=1.60130 and <=6mm accuracy.
  ik=fit_fresh_proxy(chain,target,REFERENCE_GOAL)
  goal=np.array(ik['goal_q'],float);err=ik['error_m']
  tip_before=chain.proxy(goal)
  a4,a4_res=align_wrist_to_handle(chain,goal,yaw,REF_YAW)
  goal[4]=a4
  if np.linalg.norm(chain.proxy(goal)-tip_before)>.002:raise RuntimeError('wrist A4 change moved the fingertip')
  print('WRIST FOLLOWS HANDLE: yaw %.1f deg vs reference %.1f deg -> A4 %.4f (C21N 1.6013), jaw residual %.2f deg'%(yaw,REF_YAW,a4,a4_res))
  # 29 Nov (user): go further down at the grasp than the fixed IK A1=-1.20 (gripper stopped right
  # above the handles). A2/A3/A4 stay as solved; only the final A1 descent goes deeper.
  from cycle_gate_c21 import GRASP_A1
  tip_ik=chain.proxy(goal);goal[1]=GRASP_A1;tip_deep=chain.proxy(goal)
  print('GRASP A1 %.3f (IK -1.200): fingertip moves dz %+.1f mm, horizontal %.1f mm'%(GRASP_A1,(tip_deep[2]-tip_ik[2])*1000,
        float(np.linalg.norm(tip_deep[:2]-tip_ik[:2]))*1000))
  for alt in ik['search_results']:
   print('IK SEARCH',alt['mode'],'minimum geometric error mm',round(alt['error_m']*1000,3),
         'candidate',np.round(alt['goal_q'],5).tolist())
  if ik['mode']=='C21F_EXTENDED_A3_ENVELOPE':
   print('C21F NEW JOINT POSTURE: A3 extension beyond -.30rad; actual base shield still not fully modeled')
  if guard(goal):raise RuntimeError('fresh IK violates incident guard: '+guard(goal))
  print('FRESH IK',goal.round(6).tolist(),'proxy_error_mm',round(err*1000,3),'mode',ik['mode'])
  valid_client=node.create_client(GetStateValidity,'/check_state_validity')
  if not valid_client.wait_for_service(timeout_sec=12):raise RuntimeError('MoveIt validity service unavailable')
  checks=0;bad=[]
  def is_valid(q,grip_val,tag):
   nonlocal checks
   if guard(q):raise RuntimeError(tag+' hit conservative joint guard: '+guard(q))
   req=GetStateValidity.Request();req.group_name='arm';req.robot_state.joint_state=js(q,grip_val)
   f=valid_client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=8)
   if not f.done() or f.exception():raise RuntimeError('state validity service failed at '+tag)
   checks+=1;ret=f.result()
   if not ret.valid:
    contacts=','.join(sorted({c.contact_body_1+'/'+c.contact_body_2 for c in ret.contacts})[:5])
    raise RuntimeError('MoveIt collision at '+tag+' contacts='+contacts)
  q=q0v.copy();g=.04
  # Validate entire control cycle (same order as C21 runtime), not just target endpoint.
  stages=[]
  def joint(j,v,tag):
   nonlocal q,checks
   prev=q.copy();new=q.copy();new[j]=v
   n=max(2,math.ceil(abs(float(v-q[j]))/.004))
   for k in range(n+1):
    sample=prev.copy();sample[j]=prev[j]+(v-prev[j])*k/n
    is_valid(sample,g,f'{tag} A{j} {k}/{n}')
   q=new;stages.append({'group':tag,'axis':j,'goal_rad':float(v),'samples':n+1})
  is_valid(q,g,'READY')
  for j in ORDER:joint(j,float(goal[j]),'APPROACH')
  approach_checks=checks
  # Gripper contact collision with approximate bag envelope may be intentional; the original model
  # is too crude to certify finger contact. Do NOT fake a pass by disabling collisions.
  # Keep gripper at open in geometry collision checks, while conservative arm joint sweep is checked.
  from cycle_gate_c21 import LIFT,LOWER   # 29 Nov: follow GRASP_A1 (was the fixed -1.185 ... -1.2 list)
  for j,v in [(1,x) for x in tuple(LIFT)+tuple(LOWER)]:joint(j,v,'LIFT_AND_LOWER')
  # Real return goes to READY (A0 1.06); in the straight-ahead frame that is A0 = 1.06 - rot.
  for j in RETURN_ORDER:joint(j,float(READY[j]-rot if j==0 else READY[j]),'RETURN')
  print('MOVEIT FULL-CYCLE PASS',checks,'checked states; approach',approach_checks)
  print('C21N WRIST-FIRST MODEL ORDER: A0 -> A2 -> A4 -> A3 -> A1; RETRACT RETURN: A1 -> A3 -> A4 -> A2 -> A0')
  goal_v=goal.copy();goal=goal_v.copy();goal[0]=goal_v[0]+rot
  if guard(goal):raise RuntimeError('base-faced goal violates joint limits: '+guard(goal))
  if not (LIMITS_FW[0][0]+.025<goal[0]<LIMITS_FW[0][1]-.025):raise RuntimeError('base-faced A0 too near firmware limit')
  if abs(rot)>1e-6:print('BASE FACE: real goal A0 %.4f (straight-ahead %.4f %+.4f)'%(goal[0],goal_v[0],rot))
  steps=[f'A {j} {goal[j]:.5f}' for j in ORDER]
  result={
   'planning_revision':'C21N_FORWARD13_WRIST_FIRST_FULL_CYCLE_V1','full_cycle_model_valid':True,'planned_utc':datetime.now(timezone.utc).isoformat(),
   'status':'OFFLINE_CANDIDATES_ONLY_NO_PHYSICAL_EXECUTION','live_ready':ready,'c21f_ik_mode':ik['mode'],'c21f_ik_search':ik['search_results'],
   'fresh_left_base_m':L_real.tolist(),'fresh_right_base_m':R_real.tolist(),'fresh_midpoint_m':((L_real+R_real)/2).tolist(),'base_face_rotation_rad':rot,'straight_ahead_midpoint_m':mid.tolist(),'rim_yaw_deg':yaw,'delta_from_last_success_m':delta.tolist(),
   'approach_order':list(ORDER),'return_order':list(RETURN_ORDER),'wrist_first_before_descent':True,
   'c21n_forward_offset_m':float(EFFECTIVE_FORWARD_M),
   'c21n_retreat_from_legacy_m':float(RETREAT_FROM_LEGACY_M),
   'c21n_forward_unit_base':FORWARD_UNIT_BASE.tolist(),
   'c21k_correction_direction':'toward fresh camera-labeled LEFT contact (XY projection)',
   'c21k_left_offset_m':lateral_offset.tolist(),'adaptive_forward_pullback_m':pullback_m,'adaptive_left_m':left_m,'c21k_nominal_target_m':uncorrected_target.tolist(),
   'camera_mount_calibrated':base.get('camera_mount_calibrated'),'arm_position_live':base.get('arm_position_live'),
   'candidates':[{'goal_q':goal.tolist(),'proxy_target_m':(Rotation.from_euler('z',rot).as_matrix()@target).tolist(),'proxy_actual_m':chain.proxy(goal).tolist(),'proxy_error_m':err,'model_valid':True,'model_checks':checks,'model_only_joint_steps':steps}],
   'cycle_state_checks':checks,'approach_state_checks':approach_checks,'stages_audited':stages,
   'limitations':['C21N +13mm shortened forward target is empirical and not physically tested; inspect jaw-handle alignment before closing',
                  'C21K 15mm camera-left offset has not been tested physically; photo left may not equal camera left',
                  'physical base plate/front shield not fully modeled; C21F extended A3 pose has not been physically tested','camera/arm calibration flags false unless otherwise verified','gripper has no force sensing','bag envelope is approximate and does not prove handle capture','human confirms grip and floor support']}
  # Threshold to match legacy C20J loader, but FULL-CYCLE checks are used instead of unverifiable reuse.
  if checks<900:raise RuntimeError('insufficient sampled checks for C21B compatibility')
  (ROOT/'c21_fresh_plan.json').write_text(json.dumps(result,indent=2)+'\n')
  print('FRESH PLAN SAVED',ROOT/'c21_fresh_plan.json')
  print('NO MOTOR MOVEMENT — requires review and C21MOVE in bridge; C21GRIP separately after visual alignment')
 finally:
  node.destroy_node();rclpy.shutdown()
if __name__=='__main__':
 try:main()
 except Exception as e:print('[C21B MODEL BLOCKED]',str(e),file=sys.stderr);sys.exit(2)
