# Help Me Carry

Standalone ROS 2 project copied from `/home/hao/SERVICE-BOT-AI` into the
Desktop. It combines the existing mobile base, LiDAR, Nav2, RealSense and
ESP32 bridge code with a front/back guest identity follower based on the
provided `test_guest.zip` face and OSNet logic.

The new package is `help_me_carry` under `navigation_ws/src`. It stores a
single logical guest record with separate front and back profiles. Front
registration uses SFace face embeddings plus OSNet body embeddings. Back
registration saves body embeddings after the face is no longer visible. A
same-track lock keeps the registration views associated. During following,
BoT-SORT track continuity is used while visible; OSNet re-identification and
rough RGB-D height/upper-body-width checks are used after a track loss. This
version does not compare gait signatures. An uncertain or missing target cancels
the Nav2 goal. Reacquisition is allowed
only after three consistent matches and when exactly one person is visible.

The gallery stores embeddings and measurements only, not camera frames. It is
written to `~/.local/share/help-me-carry/guest_gallery.json`. It contains
biometric-derived data: enroll people with their knowledge and delete the file
to remove the local gallery.

## Build

Use ROS 2 Humble on the robot computer. Install the workspace's ROS packages
and the Python packages `ultralytics`, `onnxruntime`, and an OpenCV build that
provides `FaceDetectorYN_create` and `FaceRecognizerSF_create` in the same
Python environment that runs ROS nodes.

```bash
cd "/home/hao/Desktop/help me carry/navigation_ws"
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Hardware launch

```bash
cd "/home/hao/Desktop/help me carry/navigation_ws"
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch help_me_carry carry_hardware.launch.py \
  lidar_port:=/dev/ttyUSB0 \
  esp_port:=/dev/esp_wheels \
  guest_id:=guest_1 \
  guest_label:=Alice \
  follow_distance:=1.4
```

This starts the existing robot description, SLLIDAR C1 and filter, EKF,
RealSense color and aligned depth, ESP32 wheel bridge, Nav2, RViz and the new
follower. The RealSense driver and vision/follow process run as separate ROS
nodes and can be launched independently. Navigation uses rolling LiDAR
costmaps centered on the robot in the `odom` frame. It does not load a saved
map, run AMCL, or start SLAM. This suits
short-range person following; odometry drift can accumulate over longer runs.
The camera runs at 640x480 and 30 FPS. Person detection is capped at about
6.7 FPS at a 416-pixel inference size, with CPU thread counts limited to reduce
resource spikes. Nav2's angular speed and acceleration limits are set to
0.45 rad/s and 0.5 rad/s² as conservative starting values; tune them on the
robot if turns remain rough or become too slow.
The launch uses the camera topics already used by SERVICE-BOT-AI:
`/camera/camera/color/image_raw`,
`/camera/camera/aligned_depth_to_color/image_raw`, and
`/camera/camera/color/camera_info`.

To launch the camera or vision process separately, use these launch files:

```bash
ros2 launch help_me_carry camera.launch.py
ros2 launch help_me_carry vision.launch.py
```

The standalone vision launch expects the camera topics above, robot TF and
odometry, and an active Nav2 `NavigateToPose` server. The combined hardware
launch starts those dependencies for you.

Before enabling following, confirm the robot publishes valid odometry and the
LiDAR costmaps show nearby obstacles in RViz. There is no map pose to initialize.

## Register and follow

The live window controls are:

- **E**: enroll the configured guest. The node chooses the closest person
with a clear face and usable depth, then saves five varied front samples.
- Turn around while staying in view, then press **B**. It saves eight body
samples with no face visible as the back profile. Both profiles belong to the
same `guest_id`.
- **F**: enable following of the enrolled guest. The robot maintains the
configured distance using moving Nav2 goals and the LiDAR costmap.
- **S**: stop and cancel the active goal. **Q**: stop and quit.

If the guest leaves the frame, the robot stops. It will reacquire only after
three consistent appearance matches and only when one person is visible. It
will not choose between multiple lookalike candidates.

The default identity thresholds are starting values. Test them with the actual
camera and clothing conditions before relying on them. Face/body recognition
and body measurements cannot guarantee real-world identity. If the match is
uncertain, the follower should remain stopped.

## Scope

This integration implements guest enrollment, guest re-identification, and
person following. The copied navigation workspace also contains the existing
`bag_picking` package, but the combined launch does not run the arm pickup
sequence. Its detector needs a trained paper-bag `best.pt` model and its grasp
parameters need hardware calibration before pickup can be integrated safely.
