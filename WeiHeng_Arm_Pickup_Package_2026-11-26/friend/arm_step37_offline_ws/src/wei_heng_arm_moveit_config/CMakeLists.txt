cmake_minimum_required(VERSION 3.8)
project(wei_heng_arm_moveit_config)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/offline_joint_states.py scripts/bag_markers.py
        DESTINATION lib/${PROJECT_NAME})
ament_package()
