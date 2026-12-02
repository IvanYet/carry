"""Step 37: ISOLATED MoveIt planning-only startup.

IMPORTANT: Does NOT spawn ros2_control_node, arm_hardware, or a controller.
Does NOT open USB serial or connect to the camera. Trajectory execution = false.
Launch only with ROS_DOMAIN_ID=37; physical robot remains in its own domain.
"""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    domain=os.getenv('ROS_DOMAIN_ID','0')
    if domain!='37':
        raise RuntimeError('SAFETY: Step37 OFFLINE requires export ROS_DOMAIN_ID=37 first (got '+domain+')')
    moveit_config=(
        MoveItConfigsBuilder('my_arm',package_name='wei_heng_arm_moveit_config')
          .robot_description(file_path=os.path.join(get_package_share_directory('robot_arm'), 'urdf', 'my_arm.urdf'))
          .robot_description_semantic(file_path='config/my_arm.srdf')
          .robot_description_kinematics(file_path='config/kinematics.yaml')
          .joint_limits(file_path='config/joint_limits.yaml')
          .planning_pipelines(default_planning_pipeline='ompl',pipelines=['ompl'])
          .trajectory_execution(file_path='config/moveit_controllers.yaml',moveit_manage_controllers=False)
          .planning_scene_monitor(publish_robot_description=True,publish_robot_description_semantic=True)
          .to_moveit_configs()
    )
    pkg=get_package_share_directory('wei_heng_arm_moveit_config')
    params=moveit_config.to_dict()
    params.pop('moveit_simple_controller_manager', None)
    params.pop('moveit_controller_manager', None)
    params.update({
        'allow_trajectory_execution':False,
        'moveit_manage_controllers':False,
        'publish_robot_description':True,
        'publish_robot_description_semantic':True,
        'publish_planning_scene':True,
        'publish_geometry_updates':True,
        'publish_state_updates':True,
        'publish_transforms_updates':True,
        'monitor_dynamics':False,
    })
    return LaunchDescription([
        Node(package='robot_state_publisher',executable='robot_state_publisher',name='step37_robot_state_publisher',output='screen',
             parameters=[moveit_config.robot_description]),
        Node(package='wei_heng_arm_moveit_config',executable='offline_joint_states.py',output='screen'),
        Node(package='wei_heng_arm_moveit_config',executable='bag_markers.py',output='screen'),
        Node(package='moveit_ros_move_group',executable='move_group',output='screen',parameters=[params]),
        Node(package='rviz2',executable='rviz2',name='step37_rviz',output='screen',
             arguments=['-d',os.path.join(pkg,'config','moveit.rviz')],
             parameters=[moveit_config.robot_description,moveit_config.robot_description_semantic,
                         moveit_config.robot_description_kinematics,moveit_config.planning_pipelines,
                         moveit_config.joint_limits]),
    ])
