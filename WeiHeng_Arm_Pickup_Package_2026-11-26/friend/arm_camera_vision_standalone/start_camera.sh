#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source ~/orbbec_ws/install/setup.bash

ros2 run astra_camera astra_camera_node --ros-args \
  -r __ns:=/arm_camera \
  -r __node:=camera \
  -p camera_name:=arm_camera \
  -p enable_depth:=true \
  -p depth_width:=640 \
  -p depth_height:=400 \
  -p depth_fps:=30 \
  -p enable_ir:=false \
  -p enable_color:=false \
  -p use_uvc_camera:=true \
  -p uvc_vendor_id:=11205 \
  -p uvc_product_id:=1291 \
  -p uvc_camera_format:=mjpeg \
  -p uvc_retry_count:=100 \
  -p color_width:=640 \
  -p color_height:=480 \
  -p color_fps:=30 \
  -p color_roi_x:=0 \
  -p color_roi_y:=0 \
  -p color_roi_width:=640 \
  -p color_roi_height:=400 \
  -p color_depth_synchronization:=true \
  -p enable_point_cloud:=true \
  -p enable_colored_point_cloud:=true \
  -p depth_registration:=true \
  -p enable_d2c_viewer:=true \
  -p enable_publish_extrinsic:=true
