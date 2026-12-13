# ROS 2 packages and Gazebo

The ROS 2 side is two packages under `ros2/`:

| Package | Contents |
|---|---|
| `ble_localization_msgs` | `BleRssi` (one advertisement: header, `beacon_id`, `rssi_dbm`) and `FilterStatus` (update counts, late and rolled-back packets, slip flag, pose search, beacon offsets) |
| `ble_imu_localization` | Fusion node, real BLE scanner node, Gazebo-only sensor and truth nodes, launch files, parameters, Gazebo world and RViz layout |

The fusion node uses the same filter code as the Python experiments: the package's `localization` module is a link to `src/localization`.

Tested with **Ubuntu 22.04, ROS 2 Humble, Ignition Gazebo Fortress 6.18 and `ros_gz` 0.244**. Fortress is the Gazebo release paired with Humble. Gazebo Classic is no longer used.

## Build and run

```bash
distrobox enter devbox            # or any Ubuntu 22.04 with ROS 2 Humble and ros-humble-ros-gz
cd /path/to/ble-imu-ekf-localization
ros2/run_gazebo.sh headless 80                       # build, run, score and validate
ros2/run_gazebo.sh gui 120 beacon_outage             # Gazebo window and RViz
ros2/run_gazebo.sh headless 120 nominal 7 4,3,3.14159  # wrong start: 4 m, 3 m and 180° off
```

Arguments: mode (`gui` or `headless`), duration in simulation seconds, scenario, seed, and an initial pose error `x,y,yaw` added to the configured start. The script builds the packages with `colcon` into `build/` and `install/`, launches everything, then scores and validates the recording. Results go to `results/localization/gazebo_<timestamp>/`, or to `LOCALIZATION_OUTPUT_DIR`.

To build and launch by hand:

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2
source install/setup.bash
ros2 launch ble_imu_localization gazebo.launch.py gui:=true duration:=0
```

Scenarios change only the simulated sensor streams:

| Scenario | Change |
|---|---|
| `nominal` | None |
| `beacon_outage` | No BLE from 25 to 45 s |
| `miscalibration` | Every RSSI 4 dB lower than the calibrated model |
| `wheel_slip` | Encoder speed ×1.7 and encoder yaw rate +0.04 rad/s from 25 to 40 s |

## Nodes and topics

All topics are in the `/localization` namespace.

| Node | Subscribes | Publishes |
|---|---|---|
| `fusion_node` | `imu` (`sensor_msgs/Imu`), `wheel_twist` (`geometry_msgs/TwistStamped`), `ble_rssi` (`BleRssi`) | `odom` (`nav_msgs/Odometry`, pose covariance), `path`, `status` (`FilterStatus`), `markers` |
| `gazebo_sensors` (simulation only) | `gz_imu`, `gz_wheel_odometry`, `ground_truth` | `imu` with gyro bias added, `wheel_twist` with encoder scale, bias and noise, synthetic `ble_rssi`, scripted `cmd_vel` |
| `truth_recorder` (simulation only) | `ground_truth` | `truth_path`; writes `truth_absolute.csv` |
| `ble_scanner` (robot only) | BlueZ advertisements | `ble_rssi` |
| `parameter_bridge` | Gazebo IMU, diff-drive odometry, ground-truth odometry, clock | `cmd_vel` to Gazebo |

Ground truth comes from Gazebo's odometry publisher system and reaches only the sensor simulator, the scripted controller and the truth recorder. The fusion node gets typed sensor messages, the beacon map and its configured start pose.

Fusion parameters are in `config/fusion.yaml`: `reorder_hold_s`, `stationary_calibration_s`, `initial_pose` with `override_initial_pose`, frames, plus `config_file`, `calibration_file`, `record_dir` and `duration_s`. Filter settings, including the rollback window `max_delay_s`, are in `config/localization.json`.

The robot must be still for `stationary_calibration_s` after the first message; the mean gyro rate over that time is the initial bias. The scripted controller waits 3 s, then drives a circle of radius 4 m around `(0, 4)`.

## World

`scripts/build_localization_world.py` writes `ros2/ble_imu_localization/worlds/localization_lab.sdf` from `config/localization.json`: a differential-drive robot with a native IMU (50 Hz, configured white noise), diff-drive wheel odometry (10 Hz), a ground-truth odometry publisher (20 Hz) and the beacon positions as spheres. There are no model downloads. Rebuild the world after changing the beacon layout or IMU noise.

## Outputs and checks

Each run folder holds `events.jsonl` (every sensor event with acquisition and receipt time), `recording.npz` (estimates, covariance and aligned truth), `engine_summary.json`, `metrics.json`, `manifest.json`, `fusion_manifest.json`, `truth_absolute.csv`, the calibration and estimator configuration, and ROS logs. `scripts/score_gazebo_run.py` aligns truth to the fusion clock and computes metrics. `scripts/validate_localization_run.py RUN` fails a run that is incomplete, lacks IMU, encoder or BLE data, has fewer than three beacons with accepted updates, has a non-PSD covariance, or in which the robot did not move.

Parallel runs need their own `ROS_DOMAIN_ID` and `IGN_PARTITION`; `scripts/gazebo_trials.py` sets both:

```bash
python3 scripts/gazebo_trials.py --trials 5 --duration 300 --long-trials 3 --long-duration 1200 --parallel 8
```

It runs the four scenarios and a wrong-start condition, retries a failed run once, and writes `results/localization/gazebo_trials/summary.json`.

## Troubleshooting

- One early run in development drove nowhere: the robot received commands but never moved. A rerun worked and the cause is unknown. Validation now fails such a run, and `gazebo_trials.py` retries it.
- `ros2/run_gazebo.sh` stops a run that takes more than four times its duration plus two minutes of wall time.
- GUI mode needs display access from the container. Validate headless mode first.
