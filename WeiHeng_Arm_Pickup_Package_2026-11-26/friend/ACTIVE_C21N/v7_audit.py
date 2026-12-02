#!/usr/bin/env python3
"""V7 offline MoveIt joint-corridor + attached bag + measured shield audit.

Strictly ROS_DOMAIN_ID=37. Changes offline scene temporarily and restores it.
No serial, motor or hardware execution; refuses default/unmeasured shield geometry.
"""
import os,sys,hashlib,json,math
from pathlib import Path
from datetime import datetime,timezone

ROOT=Path(__file__).resolve().parent
from v7_path import GRIP,pose_path,path_key,firmware_guard


def read_shield(path):
    s=json.loads(Path(path).read_text())
    if s.get('measured_on_physical_robot') is not True or s.get('all_base_plate_and_front_shield_surfaces_included') is not True:
        raise ValueError('Measured physical front-shield/base-plate geometry required')
    if not isinstance(s.get('measurement_notes'),str) or len(s['measurement_notes'].strip())<12:
        raise ValueError('Provide physical measurement notes')
    boxes=s.get('boxes')
    if not isinstance(boxes,list) or not 1<=len(boxes)<=12:
        raise ValueError('Provide 1-12 measured shield/base-plate bounding boxes')
    for i,b in enumerate(boxes):
        if (len(b.get('center_base_m',[]))!=3 or len(b.get('dimensions_m',[]))!=3
                or 'yaw_rad' not in b):raise ValueError('shield box %d lacks centre/dimensions/yaw'%i)
        xyz=[float(v) for v in b['center_base_m']]
        dims=[float(v) for v in b['dimensions_m']]
        yaw=float(b['yaw_rad'])
        if not all(math.isfinite(v) for v in xyz+dims+[yaw]):raise ValueError('nonfinite shield geometry')
        if any(not .005<=x<=1.5 for x in dims):raise ValueError('invalid shield box dimensions')
        if any(abs(x)>1 for x in xyz):raise ValueError('shield box centre outside base-frame metre envelope')
    return s


def main():
    if os.getenv('ROS_DOMAIN_ID')!='37':raise RuntimeError('V7 audit only permits ROS_DOMAIN_ID=37 (offline MoveIt)')
    import argparse
    ap=argparse.ArgumentParser()
    ap.add_argument('--geometry',type=Path,required=True)
    ap.add_argument('--plan',type=Path,default=ROOT/'c21_fresh_plan.json')
    ap.add_argument('--output',type=Path,default=ROOT/'c21_v7_attached_audit.json')
    args=ap.parse_args()
    s=read_shield(args.geometry)
    plan_data=args.plan.read_bytes();doc=json.loads(plan_data)
    if doc.get('status')!='OFFLINE_CANDIDATES_ONLY_NO_PHYSICAL_EXECUTION' or not doc.get('full_cycle_model_valid'):
        raise ValueError('Need valid freshly generated C21N plan')
    cand=doc['candidates'][0]
    goal=[float(x) for x in cand['goal_q']]
    if not cand['model_valid']:raise ValueError('grasp goal not valid')
    waypoints=pose_path(goal)
    planhash=hashlib.sha256(plan_data).hexdigest()
    import numpy as np
    from scipy.spatial.transform import Rotation
    from fk_core import Chain,JOINTS
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rcl_interfaces.msg import ParameterType
    from moveit_msgs.srv import GetPlanningScene,ApplyPlanningScene,GetStateValidity
    from moveit_msgs.msg import PlanningScene,PlanningSceneComponents,CollisionObject,AttachedCollisionObject
    from sensor_msgs.msg import JointState
    from shape_msgs.msg import SolidPrimitive
    from geometry_msgs.msg import Pose

    def make_box(name,xyz,dims,yaw,op):
        obj=CollisionObject();obj.id=name;obj.header.frame_id='base_link';obj.operation=op
        obj.pose.orientation.w=1.
        if op==CollisionObject.ADD:
            shape=SolidPrimitive();shape.type=SolidPrimitive.BOX;shape.dimensions=[float(v) for v in dims]
            pose=Pose();pose.position.x,pose.position.y,pose.position.z=[float(v) for v in xyz]
            quat=Rotation.from_euler('z',float(yaw)).as_quat()
            pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=[float(v) for v in quat]
            obj.primitives=[shape];obj.primitive_poses=[pose]
        return obj

    rclpy.init();node=rclpy.create_node('c21_v7_load_path_audit_offline')
    def call(typ,name,req,timeout=12):
        client=node.create_client(typ,name)
        try:
            if not client.wait_for_service(timeout_sec=timeout):raise RuntimeError('missing '+name)
            f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=timeout)
            if not f.done() or f.exception():raise RuntimeError('ROS service '+name+' failed')
            return f.result()
        finally:node.destroy_client(client)
    # Never leave a stale PASSED receipt behind when the audit fails.
    args.output.unlink(missing_ok=True)
    modified=False;world_bag=None;shield_ids=[];checked=0;receipt=None
    try:
        params=call(GetParameters,'/move_group/get_parameters',GetParameters.Request(names=['allow_trajectory_execution','moveit_manage_controllers','robot_description']))
        if (len(params.values)!=3 or params.values[0].type!=ParameterType.PARAMETER_BOOL
             or params.values[1].type!=ParameterType.PARAMETER_BOOL
             or params.values[0].bool_value or params.values[1].bool_value):
            raise RuntimeError('MoveIt OFFLINE hardware execution-disablement NOT verified')
        chain=Chain(params.values[2].string_value)
        scene_req=GetPlanningScene.Request();scene_req.components.components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        objs={o.id:o for o in call(GetPlanningScene,'/get_planning_scene',scene_req).scene.world.collision_objects}
        world_bag=objs.get('step37b9_current_measured_bag_envelope')
        if world_bag is None or 'step37b_ground_floor' not in objs:
            raise ValueError('fresh bag and floor must exist in MoveIt offline scene')
        if len(world_bag.primitives)!=1 or len(world_bag.primitive_poses)!=1:
            raise ValueError('unexpected bag bounding box')
        bag_dim=list(world_bag.primitives[0].dimensions)
        # Rigidly attach *current* bag's world envelope to gripper frame at grasp.
        p=world_bag.primitive_poses[0]
        Tw=np.eye(4);Tw[:3,3]=[p.position.x,p.position.y,p.position.z]
        Tw[:3,:3]=Rotation.from_quat([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]).as_matrix()
        local=np.linalg.inv(chain.fk(goal))@Tw
        attach=AttachedCollisionObject();attach.link_name='gripper_base'
        attach.touch_links=['gripper_base','left_finger','right_finger']
        obj=CollisionObject();obj.id='c21_v7_attached_paper_bag';obj.header.frame_id='gripper_base';obj.operation=CollisionObject.ADD
        obj.pose.orientation.w=1.
        solid=SolidPrimitive();solid.type=SolidPrimitive.BOX;solid.dimensions=bag_dim
        pose=Pose();pose.position.x,pose.position.y,pose.position.z=[float(v) for v in local[:3,3]]
        pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=[float(v) for v in Rotation.from_matrix(local[:3,:3]).as_quat()]
        obj.primitives=[solid];obj.primitive_poses=[pose];attach.object=obj
        # The fixed world bag must be REMOVED for this offline carry audit, as
        # otherwise the attached bag collides with its abandoned world copy.
        remove=CollisionObject();remove.id=world_bag.id;remove.header.frame_id='base_link';remove.operation=CollisionObject.REMOVE
        shield=[]
        for i,b in enumerate(s['boxes']):
            ident='c21_v7_measured_shield_%02d'%i;shield_ids.append(ident)
            if ident in objs:raise ValueError('existing shield object name collision; refuse to overwrite scene')
            shield.append(make_box(ident,b['center_base_m'],b['dimensions_m'],b['yaw_rad'],CollisionObject.ADD))
        scene=PlanningScene();scene.is_diff=True;scene.robot_state.is_diff=True;scene.world.collision_objects=[remove]+shield
        req=ApplyPlanningScene.Request();req.scene=scene
        if not call(ApplyPlanningScene,'/apply_planning_scene',req).success:raise RuntimeError('could not stage shield/bag carry scene')
        modified=True
        validity=node.create_client(GetStateValidity,'/check_state_validity')
        if not validity.wait_for_service(timeout_sec=15):raise RuntimeError('MoveIt state validity service unavailable')
        def valid(q,tag):
            nonlocal checked
            reason=firmware_guard(q)
            if reason:raise RuntimeError('%s: %s'%(tag,reason))
            req=GetStateValidity.Request();req.group_name='arm'
            js=JointState();js.name=list(JOINTS)+['left_finger_joint'];js.position=[float(v) for v in q]+[GRIP]
            req.robot_state.joint_state=js
            req.robot_state.attached_collision_objects=[attach]
            future=validity.call_async(req)
            rclpy.spin_until_future_complete(node,future,timeout_sec=8)
            if not future.done() or future.exception():raise RuntimeError('MoveIt validity service unavailable at '+tag)
            checked+=1
            answer=future.result()
            if not answer.valid:
                pairs=','.join(sorted({x.contact_body_1+'/'+x.contact_body_2 for x in answer.contacts})[:4])
                raise RuntimeError('V7 COLLISION '+tag+' '+pairs)
        try:
            for k,q in enumerate(waypoints):
                valid(q,'path %d'%k)
                # Check all 32 corners of the +/-26mrad per-axis encoder
                # corridor; asynchronous firmware multi-axis step timing can
                # deviate from a perfectly synchronized mathematical line.
                from itertools import product
                for signs in product((-1,1), repeat=5):
                    variant=[q[a]+.026*signs[a] for a in range(5)]
                    valid(variant,'path %d drift-corner %s'%(k,signs))
            output={
                'status':'PASSED','revision':'V7_SIMULTANEOUS_A2_040_V1',
                'path_key':path_key(goal),'plan_sha256':planhash,
                'attached_bag_checked':True,'measured_shield_checked':True,
                'shield_geometry_sha256':hashlib.sha256(args.geometry.read_bytes()).hexdigest(),
                'checked_states':checked,'motion_execution_enabled':False,
                'created_utc':datetime.now(timezone.utc).isoformat(),
                'target_rad':list(waypoints[-1]),'gripper_m':GRIP,
                'note':'Offline MoveIt geometry pass; external physical clearance validation is still required.'}
            receipt=output
            print('V7 geometric checks passed:',checked,'states; restoring offline scene before certification')
        finally:
            node.destroy_client(validity)
    finally:
        if modified:
            restoration=PlanningScene();restoration.is_diff=True;restoration.robot_state.is_diff=True
            restored=world_bag
            restored.operation=CollisionObject.ADD
            extras=[]
            for ident in shield_ids:
                rm=CollisionObject();rm.id=ident;rm.header.frame_id='base_link';rm.operation=CollisionObject.REMOVE
                extras.append(rm)
            restoration.world.collision_objects=[restored]+extras
            req=ApplyPlanningScene.Request();req.scene=restoration
            resp=call(ApplyPlanningScene,'/apply_planning_scene',req)
            if not resp.success:raise RuntimeError('FATAL: offline scene restore failed; restart MoveIt before planning')
        node.destroy_node();rclpy.shutdown()
    # Only issue the current-plan certificate after complete scene restoration.
    if receipt is not None:
        args.output.write_text(json.dumps(receipt,indent=2)+'\n')
        print('V7 OFFLINE ATTACHED BAG + SHIELD AUDIT PASS:',checked,'states')
        print('CERTIFICATE:',args.output)

if __name__=='__main__':
    try:main()
    except Exception as ex:print('V7 AUDIT BLOCKED:',ex,file=sys.stderr);sys.exit(2)
