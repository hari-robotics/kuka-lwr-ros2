# NearLab KUKA LWR 4+ ROS 2

ROS 2 Humble port of [kuka-lwr](https://github.com/CentroEPiaggio/kuka-lwr) and the lab packages. Each
package follows the ROS 1 lab version line by line (only the ROS interface changed); porting details are in
its `MIGRATION_NOTES.md`.

## Status

| Area | Status |
|---|---|
| Build, launch equivalence with ROS 1 | ✅ |
| Simulation (Gazebo Fortress): joint trajectory, `cartesian_position_node`, `one_task_inverse_kinematics`, `pose_init`, `ee_incremental_motion`, tutorial packages | ✅ |
| Real robot (FRI, 2026-10-21, Tool 8): connection, `/lwr/joint_states`, `cartesian_position_node`, `/est_ext_torque`, `one_task_inverse_kinematics`, `ee_incremental_motion`, `cartesian_impedance_controller` | ✅ |
| SRI force sensor, frame grabber | ✅ on the real hardware |
| Force control (`ultrasound_probe_impedance` + `tool_comp_ros.py`) | ⏳ checked in simulation only |
| `joint_impedance_controller`, torque controllers | ⚠️ not validated (Gazebo does not simulate KUKA impedance) |

Migration tests are in `migration_tests/` next to `src/` (not in this repository), see [TESTING.md](TESTING.md).

## Packages
```bash
├── cartesian_position_node        # flange and tooltip pose/velocity from the joint states
├── frame_grabber                  # ultrasound image publisher
├── kuka-lwr
│   ├── kuka_controllers           # hierarchical (RCM) controller
│   ├── kuka_launch                # single_lwr launch with the kuka_controllers config
│   ├── kuka_lwr                   # meta package
│   ├── kuka_teleop                # Sigma7 teleoperation
│   ├── lwr_controllers            # controllers and messages (PoseRPYStamped, CartesianImpedancePoint, ...)
│   ├── lwr_description            # LWR 4+ URDF and meshes
│   ├── lwr_hw                     # FRI hardware interface and Gazebo plugin (ros2_control)
│   ├── lwr_robot_tool             # LWR + tool URDF
│   └── single_lwr_example         # robot config, launch files, RViz config, MoveIt config
├── sriforcesensor                 # SRI force sensor driver and tool gravity compensation
├── ultrasound_calibration         # probe (image frame) calibration and probe_interface (probe-frame topics)
├── ultrasound_probe_impedance     # probe-frame motion and force control (Cartesian impedance controller)
├── ultrasound_probe_motion        # probe-frame motion (one_task_inverse_kinematics)
└── ultrasound_trajectory          # trajectory nodes, drag / teleop demonstration, trajectory_interpolation_node
```

## Installation
Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress. Install ROS 2 with the
[official instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html), then from the
workspace root:
```bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build
source install/setup.bash    # or setup.zsh
```
If rosdep cannot resolve a dependency, install it directly:
```bash
sudo apt install -y liborocos-kdl-dev libeigen3-dev libboost-all-dev libignition-gazebo6-dev \
  ros-humble-gz-ros2-control ros-humble-ros-gz-sim ros-humble-ros-gz-bridge ros-humble-rqt-controller-manager \
  ros-humble-rosbag2-storage-mcap
```
Always build from the workspace root: `colcon.meta` there exports `compile_commands.json` for clangd. A new
package must be added to both `colcon.meta` and `.clangd`.

## Configuration
Main launch file: `single_lwr_launch/launch/single_lwr_tool.launch.py`. Defaults (as in ROS 1):
`use_lwr_sim:=true lwr_powered:=false port:=49938 ip:=192.168.10.2 controllers:=one_task_inverse_kinematics
use_rviz:=false load_moveit:=false update_rate:=100`. It always starts `cartesian_position_node`.

- Controller gains: `single_lwr_robot/config/controllers.yaml`; chain frames: `config/hw_interface.yaml`.
- `update_rate` (real robot) must match the KRL `friOpen()` period (10 ms → 100). Simulation runs at 1000 Hz.
- RViz config: `single_lwr_launch/config/rviz_config.rviz`.
- Pose topics and pose commands (`/cartesian_position/pose/*`, `<controller>/command` of
  `one_task_inverse_kinematics`, `hierarchical_controller`) use `lwr_controllers/PoseRPYStamped`.

### Tooltip
`/cartesian_position/pose/tooltip` uses the tooltip offset from
`cartesian_position_node/config/tool_configuration.yaml` (`lwr_7_link` frame, mm). Select the entry with
`tooltip:=<entry>` (default `pin_cali_tooltip`) and rebuild `cartesian_position_node` after editing the file.
`/cartesian_position/pose/end_effector` is the flange and does not depend on it.

### TF frames
| Frames | Published by |
|---|---|
| `lwr_*_link`, `tool`, `tool_ee`, `tcp` | `robot_state_publisher`, from `lwr_robot_tool/urdf/lwr_with_tool.urdf` (`tcp` fixed at 198.5 mm along the flange z) |
| `probe` (`lwr_7_link` → `probe`) | `probe_interface` (calibration file) or `us_image_frame_calibration` (live result) |
| `landmark` | `us_image_frame_calibration` |

URDF frames do not follow the tooltip or probe calibration. Joint TF is only ~10 Hz: use the
`/cartesian_position` or `/probe/pose` topics for time-aligned poses.

## Simulation
```bash
ros2 launch single_lwr_launch single_lwr_tool.launch.py controllers:=joint_trajectory_controller use_rviz:=true
ros2 run rqt_controller_manager rqt_controller_manager         # manage controllers
ros2 run ultrasound_trajectory pose_init --ros-args -p use_sim_time:=true
```
Then switch from `joint_trajectory_controller` to `one_task_inverse_kinematics` and start the relative motion
node. Each message on `/ee_action` is one relative step:
```bash
ros2 run ultrasound_trajectory ee_incremental_motion --ros-args -p use_sim_time:=true
ros2 topic pub --once /ee_action geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
```

## Real robot
PC setup:
- robot NIC `192.168.10.1/24`, `ping 192.168.10.2` reaches the KRC;
- `/etc/security/limits.conf` (user name from `whoami`): `<user> hard rtprio 95`, `<user> soft memlock unlimited`;
  with `session required pam_limits.so` in `/etc/pam.d/common-session`, `ulimit -r -l` prints `95 unlimited`.

Check the FRI link passively (KRL program running, monitor mode), then launch:
```bash
ros2 run lwr_hw fri_monitor.py     # ~100 Hz from 192.168.10.2, state=MONITOR (quality=UNACCEPTABLE is normal here)
ros2 launch single_lwr_launch single_lwr_tool.launch.py use_lwr_sim:=false lwr_powered:=true [use_rviz:=true]
```
`Load data incorrect` on the teach pendant means the selected tool (`BAS(#TOOL, n)`) does not match the mounted
one. Skip `pose_init` on the real robot; set the initial pose with the teach pendant.

### Cartesian impedance control
`x_fri` of `CartesianImpedancePoint` is the absolute pose of the KRC `#TOOL` frame in the base, so commands must
start from the current pose (`/lwr/cartesian_impedance_controller/cartesian_pose`).
```bash
ros2 service call /lwr/controller_manager/load_controller controller_manager_msgs/srv/LoadController "{name: cartesian_impedance_controller}"
ros2 service call /lwr/controller_manager/configure_controller controller_manager_msgs/srv/ConfigureController "{name: cartesian_impedance_controller}"
ros2 service call /lwr/controller_manager/switch_controller controller_manager_msgs/srv/SwitchController \
  "{activate_controllers: [cartesian_impedance_controller], deactivate_controllers: [one_task_inverse_kinematics], strictness: 2}"
ros2 run lwr_controllers stiffness_demo.py   # steps the stiffness and returns to the default
```
The switch restarts FRI with `$stiffness.strategy = 20`. `ros2 control ...` commands need `ros-humble-ros2controlcli`.

### Drag demonstration and recording
With `cartesian_impedance_controller` active, `drag_demonstration.py` holds the current pose with a low stiffness
so the arm can be moved by hand. Each tool-frame axis has a switch `drag_<x|y|z|rx|ry|rz>` (default `true`); a
locked axis keeps its reference at `locked_stiffness_ratio` (default 0.9) of the maximum stiffness (5000 N/m,
300 Nm/rad), and the switches can be changed while running (`ros2 param set /Cartesian_trajectory drag_z false`):
```bash
ros2 run ultrasound_trajectory drag_demonstration.py   # e.g. --ros-args -p drag_rx:=false -p drag_ry:=false
ros2 run frame_grabber cameratoROS_cropped.py --ros-args -r /frame_grabber/image_cropped_topic:=/us_image
ros2 run ultrasound_calibration probe_interface      # /probe/pose
../rbag_st1/rbag_record.sh                           # MCAP bag of /us_image, end-effector and probe poses
```
`cameratoROS_cropped.py` crops to `frame[95:545, 410:860]`, resizes to 480x480, 10 Hz. To pick the crop window,
run `cameratoROS.py` and click in the `frame` window. Probe calibration: see
[ultrasound_calibration/README.md](ultrasound_calibration/README.md).

### Force control
```bash
ros2 run sriforcesensor forcesensor
cd src/sriforcesensor/src/ANN && ros2 run sriforcesensor tool_comp_ros.py      # /Force_calibrated
ros2 launch ultrasound_probe_impedance probe_incremental_force.launch.py        # or probe_incremental_impedance.launch.py
ros2 service call /probe_incremental_force_node/enable_force_control std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /probe_action_force geometry_msgs/msg/Twist "{linear: {x: 0.01}}"
```
`cartesian_impedance_controller` must be active (see above).

### Teleoperation (hierarchical controller)
```bash
ros2 launch single_lwr_launch single_lwr_tool.launch.py controllers:=hierarchical_controller
ros2 run kuka_teleop kuka_teleop.py      # needs a ROS 2 Sigma7 driver (/sigma/sigma0/pose, /sigma/sigma0/buttons)
```

Offline MoveIt demo: `ros2 launch single_lwr_moveit demo.launch.py`.
