# 2026 AMR Basic Stack Layout

This workspace merges the deployed robot stack and perception workspace into one
colcon source tree.

```text
2026amr_ws/
  src/
    amr_basic_stack/
      sensors/       # robot base, drivers, joystick, URDF, sensor bringup
      perception/    # localization, mapping, fusion, tracking, risk modules
      planner/       # reserved for future planning packages
      controller/    # reserved for future control packages
      stack_master/  # top-level launch/config package
```

Build from the workspace root:

```bash
cd ~/2026amr_ws
colcon build --symlink-install
```

Top-level launch entry:

```bash
ros2 launch stack_master amr_system.launch.py
```

The default YOLO model is stored under `perception/models`:

```text
perception/models/yolo11n_openvino_model
```

The default launch starts the robot stack and sensors, matching the previous
`amr_perception_bringup full_system.launch.py` behavior. It uses real RoboClaw
output and starts joystick teleop by default:

```bash
ros2 launch stack_master amr_system.launch.py
```

For ROS-only checks without LiDAR or camera hardware, disable the sensor layer:

```bash
ros2 launch stack_master amr_system.launch.py mock_mode:=true use_sensors:=false use_joystick:=false
```
