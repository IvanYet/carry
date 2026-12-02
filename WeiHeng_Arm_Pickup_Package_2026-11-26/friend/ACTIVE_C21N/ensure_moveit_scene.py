#!/usr/bin/env python3
"""Seed C21N's required MoveIt collision objects after MoveIt starts empty.

Runs only in ROS_DOMAIN_ID=37 after capture_fresh.py has written detection.
It NEVER opens hardware serial and NEVER sends motor commands.
Does not delete or overwrite any existing collision object; the existing
plan_fresh_moveit.py continues to update bag to latest measured position.
"""
import json
import math
import os
import sys
from pathlib import Path
from datetime import datetime, timezone

BAG_ID = 'step37b9_current_measured_bag_envelope'
FLOOR_ID = 'step37b_ground_floor'
BAG_DIMS = (0.15, 0.10, 0.20)
FLOOR_DIMS = (2.0, 2.0, 0.02)
FLOOR_Z = -0.37
BAG_Z = -0.26


def latest_bag_geometry(root):
    data = json.loads((root / 'c21_live_detection.json').read_text())
    base = data['/arm_orbbec/contacts_base_readonly']['payload']
    cam = data['/task1/arm_camera/bag_grasp_candidates']['payload']
    if base.get('status') != 'BOTH_CONTACTS_MEASURED' or cam.get('status') != 'BOTH_CONTACTS_MEASURED':
        raise RuntimeError('No directly measured dual-handle detection')
    if base.get('left_method') != 'DIRECT_MEASUREMENT' or base.get('right_method') != 'DIRECT_MEASUREMENT':
        raise RuntimeError('Contact measurement is estimated')
    if base.get('frame') != 'base_link':
        raise RuntimeError('Unexpected input coordinate frame')
    # 26 Nov: lowered 0.88 -> 0.65 at user request (bigger competition bag).
    if float(base.get('rim_confidence', 0)) < 0.65:
        raise RuntimeError('C21N confidence below 0.65')
    ready = json.loads((root / 'c21_live_ready.json').read_text())
    seconds = (datetime.now(timezone.utc) - datetime.fromisoformat(ready['capture_utc'])).total_seconds()
    if not 0 <= seconds <= 180:
        raise RuntimeError('Fresh detection and READY timestamp older than 180s; rerun PLAN_FRESH.sh')
    left = [float(v) for v in base['left_base_xyz_m']]
    right = [float(v) for v in base['right_base_xyz_m']]
    if any(not math.isfinite(v) for v in left + right):
        raise RuntimeError('Non-finite bag handle coordinates')
    midpoint = tuple((a+b)/2 for a,b in zip(left,right))
    yaw = math.atan2(right[1]-left[1], right[0]-left[0])
    return midpoint, yaw


def main():
    if os.getenv('ROS_DOMAIN_ID') != '37':
        raise RuntimeError('Must run in the offline MoveIt domain ROS_DOMAIN_ID=37')
    import rclpy
    from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene
    from moveit_msgs.msg import PlanningScene, PlanningSceneComponents, CollisionObject
    from shape_msgs.msg import SolidPrimitive
    from geometry_msgs.msg import Pose

    midpoint, yaw = latest_bag_geometry(Path(__file__).resolve().parent)
    rclpy.init()
    node = rclpy.create_node('c21n_restore_missing_collision_scene')

    def call(srv, name, request, timeout=15.0):
        client = node.create_client(srv, name)
        try:
            if not client.wait_for_service(timeout_sec=timeout):
                raise RuntimeError('MoveIt service unavailable: ' + name)
            f = client.call_async(request)
            rclpy.spin_until_future_complete(node, f, timeout_sec=timeout)
            if not f.done() or f.exception():
                raise RuntimeError('MoveIt service call failed: ' + name)
            return f.result()
        finally:
            node.destroy_client(client)

    def get_objects():
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
        scene = call(GetPlanningScene, '/get_planning_scene', req).scene
        return {obj.id: obj for obj in scene.world.collision_objects}

    def mk_box(object_id, dims, x, y, z, yaw_rad=0.0):
        obj = CollisionObject()
        obj.id = object_id
        # Original Step37B9 world was in 'world'; use the same frame.
        obj.header.frame_id = 'world'
        obj.operation = CollisionObject.ADD
        shape = SolidPrimitive()
        shape.type = SolidPrimitive.BOX
        shape.dimensions = list(dims)
        pose = Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(z)
        pose.orientation.z = math.sin(yaw_rad / 2)
        pose.orientation.w = math.cos(yaw_rad / 2)
        obj.primitives = [shape]
        obj.primitive_poses = [pose]
        return obj

    try:
        # Do not permit restoring objects on a MoveIt server configured for motor execution.
        from rcl_interfaces.srv import GetParameters
        from rcl_interfaces.msg import ParameterType
        param_req = GetParameters.Request()
        param_req.names = ['allow_trajectory_execution', 'moveit_manage_controllers']
        p = call(GetParameters, '/move_group/get_parameters', param_req)
        if len(p.values) != 2 or any(v.type != ParameterType.PARAMETER_BOOL or v.bool_value for v in p.values):
            raise RuntimeError('Not an offline MoveIt instance; refusing scene change')

        old = get_objects()
        print('MOVEIT SCENE before:', sorted(old))
        for object_id, expect_dims in ((BAG_ID, BAG_DIMS), (FLOOR_ID, FLOOR_DIMS)):
            if object_id in old:
                obj = old[object_id]
                if len(obj.primitives) != 1 or len(obj.primitives[0].dimensions) != 3:
                    raise RuntimeError(object_id + ': unexpected collision geometry')
                actual = obj.primitives[0].dimensions
                if any(abs(a-b) > 0.003 for a,b in zip(actual, expect_dims)):
                    raise RuntimeError(object_id + ': unexpected dimensions; refusing overwrite')

        missing = []
        if BAG_ID not in old:
            missing.append(mk_box(BAG_ID, BAG_DIMS, midpoint[0], midpoint[1], BAG_Z, yaw))
        if FLOOR_ID not in old:
            missing.append(mk_box(FLOOR_ID, FLOOR_DIMS, 0, 0, FLOOR_Z))
        if missing:
            patch = PlanningScene()
            patch.is_diff = True
            patch.robot_state.is_diff = True
            patch.world.collision_objects = missing
            request = ApplyPlanningScene.Request()
            request.scene = patch
            if not call(ApplyPlanningScene, '/apply_planning_scene', request).success:
                raise RuntimeError('MoveIt rejected scene restoration')
            print('RESTORED missing objects:', [o.id for o in missing])
        else:
            print('SCENE ALREADY PRESENT — no scene changes')
        new = get_objects()
        if BAG_ID not in new or FLOOR_ID not in new:
            raise RuntimeError('Required objects not visible after restoring; no plan allowed')
        print('C21N SCENE PASS: bag and floor both present; other objects preserved')
        print('NO SERIAL OR MOTOR ACCESS')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print('C21N SCENE BLOCKED:', exc, file=sys.stderr)
        sys.exit(2)
