# ultrasound_calibration

Calibration of the ultrasound image frame P (origin at the top-left pixel, x along the width, y along the depth) with
respect to the end-effector frame E (`lwr_7_link`): `T_base_P = T_base_E @ T_P_to_E`.

Python sources in `scripts/`, installed as the module `ultrasound_calibration`.

## Config (`config/`, the single copy, not installed)

| File | Content | Written by |
| --- | --- | --- |
| `calib_manual.yaml` | `landmark_position` in the base frame [mm] | `record_landmark` (or by hand) |
| `calibrated_transformation.yaml` | `probe_frame_to_ee_frame` = T_P_to_E [mm], `pixel_spacing` = [sx, sy] [mm/pixel], `landmark_estimated` [mm] | `us_image_frame_calibration` |

The nodes find this folder from the source or the install space (`probe_calibration.CONFIG_DIR`: the first ancestor
with `src/ultrasound_calibration/config`), so the results stay in the source package without `--symlink-install`.

## Steps (ROS and `kuka_ws/install` sourced, `cartesian_position_node` running)

```bash
ros2 run ultrasound_calibration record_landmark [--samples 20]   # pointer tooltip on the landmark
ros2 run ultrasound_calibration us_image_frame_calibration        # click the landmark in /us_image, >= 4 poses
ros2 run ultrasound_calibration us_image_frame_validation         # click: position and error to the landmark
```

`us_image_frame_calibration` estimates T_P_to_E, the pixel spacing (sx, sy) and the landmark position L together
(least squares on T_E (R (sx u, sy v, 0) + t) = L, from 4 clicks on; the recorded landmark is a weak prior, parameter
`landmark_prior_std`, 50 mm). L is only determined if the probe orientation varies (> 20 deg, printed): rotate the
probe about several axes and spread the clicks over the image. It prints the residual RMS with the landmark fixed
and estimated (a large drop means the recorded landmark is off) and writes `landmark_estimated` to the calibration
file; `us_image_frame_validation` reports the error to both landmarks. Recalibrate after changing the image depth or the frame grabber crop. It broadcasts every
new calibration on `/tf_static` as `lwr_7_link` ->
`probe`, and the landmark as `lwr_base_link` -> `landmark` (recorded) and `landmark_estimated`: in RViz (TF display) the landmark seen in the image plane
(x-y plane of `probe`) should lie at `landmark`. Do not run `probe_interface` at the same time: it broadcasts `probe`
from the calibration file.

## Probe frame interface: `probe_interface`

The only node that applies the calibration online; the other nodes work in the probe frame through its topics.
It also broadcasts the calibration on `/tf_static` as `lwr_7_link` -> `probe` (parameters `ee_frame`, `probe_frame`),
so the probe frame is in the TF tree (RViz, tf2 listeners). Its transformations use tf2 (`tf2_geometry_msgs`,
`tf2_ros.Buffer`) and `tf_transformations`.

```bash
ros2 run ultrasound_calibration probe_interface [--ros-args -p probe_calibration:=<file>]
```

| Direction | Topic | Type | Content |
| --- | --- | --- | --- |
| in | `/cartesian_position/pose/end_effector` | `lwr_controllers/PoseRPYStamped` | T_base_E |
| out | `/probe/pose` | `geometry_msgs/PoseStamped` | T_base_P = T_base_E @ T_P_to_E, the stamp of the EE pose |
| in | `/probe_impedance_controller/impedance/command` | `lwr_controllers/CartesianImpedancePoint` | k_fri, d_fri, f_fri (EE frame); x_fri ignored |
| in | `/probe_impedance_controller/pose/command` | `geometry_msgs/PoseStamped` | commanded T_base_P |
| out | `/lwr/cartesian_impedance_controller/command` | `lwr_controllers/CartesianImpedancePoint` | at each pose command: x_fri = T_base_P @ T_P_to_E^-1, k/d/f of the current impedance |

The two inputs are updated separately. The impedance is only stored; each pose command sends one command to the
controller with the current impedance (unchanged: end-effector frame), so an impedance update takes effect with the
next pose command. Publish the impedance first, then the pose; a pose command before any impedance is dropped. The two
topics are not ordered with each other: on the last command (a hold), send the pair again shortly after so that the
last pose surely carries the last impedance.

With `f_fri.force.z != 0` in the current impedance, z of the end effector is force controlled: the commanded position
along z of the measured end-effector frame is set to the measured one (the pose command is dropped if there is no
end-effector pose within `pose_timeout`, 0.5 s).

Users: `ultrasound_trajectory` (`teleop_demonstration.py`, `trajectory_interpolation_node`) and `nearlab/controller`
(`act.entry.infer`, `act.entry.experiment_analysis`). If `probe_interface` stops, their commands no longer reach the
controller (nor their hold command): the robot keeps the last command it received.

## Offline users of the calibration file

`ultrasound_calibration.probe_calibration.load_probe_calibration` (translation in m, rotation made orthonormal):
`probe_interface`, and `nearlab/controller` `utils.dataset.db3tolerobot` (recorded bags, saved with the dataset).
