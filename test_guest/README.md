# Guest-registration ZIP source snapshot

This directory preserves the registration script and YuNet/SFace models from
`test_guest.zip`. The original script expects to run inside the original
SERVICE-BOT-AI repository and is not the launcher for this standalone copy.

Use the integrated ROS node from the workspace instead:

```bash
cd "/home/hao/Desktop/help me carry/navigation_ws"
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch help_me_carry carry_hardware.launch.py
```

The integrated node adapts the ZIP's face/body enrollment logic to synchronized
RealSense frames, stores separate front and back profiles under one guest ID,
and controls following through Nav2. The ZIP's saved `guest_gallery.json` was
not copied.
