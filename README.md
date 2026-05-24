# SEAME ROS

This is the BFMC 2026 autonomous driving ROS 2 workspace. The primary launch file is `launch/main.launch.py`. Its default runtime configuration matches the former `main_path_sign_cpp.launch.py` setup: path-sign ROI parameters, the C++ ROI filter, and GPS enabled by default.

## Requirements

- ROS 2 Humble
- Python 3.10
- C++17
- OpenCV 4.5+
- TensorRT / CUDA
- `numpy < 2`
- RealSense ROS 2 driver

## Workspace Layout

```text
seame_ros/
├── launch/
│   ├── main.launch.py
│   ├── total_system.launch.py
│   ├── sim.launch.py
│   └── ...
├── rviz/
├── src/
│   ├── bfmc_parking_system/
│   ├── control/
│   ├── msg/
│   ├── perception/
│   ├── perception_2/
│   ├── planning/
│   ├── robot_localization/
│   └── Params/
└── README.md
```

## Main Launch

The default launch file is `launch/main.launch.py`.

It starts the full runtime stack:

- `perception/bisenet_trt_projector`
- `perception/lane_pf_localizer`
- `planning/global_planning`
- `control/global_control_node`
- `perception_2/new_obj_detect_lane_node`
- `perception_2/obstacle_roi_filter_cpp_node`
- `robot_localization/ekf.launch.py`
- `bfmc_parking_system/bfmc_parking.launch.py`

Key defaults:

- ROI filter params: `perception_2/params/obstacle_roi_filter_path_sign.yaml`
- ROI filter executable: `obstacle_roi_filter_cpp_node`
- GPS: `use_gps:=true`
- RViz: `use_rviz:=false`
- traffic light selector: disabled. Traffic light color is handled directly by the ROI filter from YOLO class IDs.

## Build

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

If your shell is `zsh`, sourcing `setup.zsh` instead of `setup.bash` is also fine.

## Run

Run from the workspace root:

```bash
ros2 launch launch/main.launch.py
```

To override the TensorRT engine path:

```bash
ros2 launch launch/main.launch.py engine_path:=/path/to/bisenet.trt
```

To start RViz:

```bash
ros2 launch launch/main.launch.py use_rviz:=true
```

To run without GPS and provide the start node manually:

```bash
ros2 launch launch/main.launch.py use_gps:=false planning_manual_start_node_id:=<node_id>
```

## Useful Launch Files

- `launch/main.launch.py`: default real-car runtime. Uses path-sign ROI parameters, the C++ ROI filter, and GPS by default.
- `launch/total_system.launch.py`: similar integrated runtime, but `use_gps:=false` by default.
- `launch/sim.launch.py`: Gazebo simulation runtime.
- `launch/sim_cpp.launch.py`: simulation runtime with the C++ ROI filter explicitly selected.
- `launch/no_gps_sim.launch.py`: simulation/debug runtime without GPS.
- `launch/no_gps_sim_cpp.launch.py`: C++ ROI filter variant of `no_gps_sim.launch.py`.

## Notes

- The default BiSeNet engine path is hard-coded in `main.launch.py`. Pass `engine_path:=...` when running on a different machine.
- If `use_gps:=false` and `planning_mode:=default`, `planning_manual_start_node_id` must be provided or the launch will prompt for the start node.
- `obj_detect` starts after a 10 second delay by default to reduce GPU memory contention during TensorRT engine loading.
