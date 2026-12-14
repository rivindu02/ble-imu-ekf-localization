<div align="center">

# BLE + IMU EKF Localization

**Simulated indoor positioning with BLE RSSI, inertial sensing, and wheel odometry.**

![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Fortress-F58113)
![Scope](https://img.shields.io/badge/Results-Simulation_only-0F766E)

[Quick start](#quick-start) · [ROS 2 and Gazebo](#ros-2-and-gazebo) · [Results](#results) · [Real BLE](docs/REAL_BLE.md) · [How it works](docs/LOCALIZATION_MODEL.md)

![Animated localization: truth, wheel odometry and EKF estimate](docs/assets/localization.gif)

*Recorded synthetic trajectory, seed 7. Blue follows the fused estimate; wheel-only odometry accumulates drift.*

</div>

An explicit Extended Kalman Filter estimates a differential-drive robot's position, heading, and gyro bias in a surveyed BLE beacon map. Run lightweight Python experiments, replay the same sensor log, run the ROS 2 nodes in Gazebo, or record real BLE data on a Raspberry Pi.

All results here are **simulated**: BLE observations are generated RSSI values, not transmitted Bluetooth packets. Tools to record and calibrate real BLE data are included. A first laptop-to-Pi link check found far more RSSI spread than the simulation assumes ([details](docs/REAL_BLE.md#preliminary-check-laptop-and-pi)), but no distance survey has been recorded yet. Beacon coordinates are known; the estimator performs localization rather than map discovery.

## Features

- EKF state: `[x, y, yaw, gyro_bias]` plus one RSSI offset per beacon.
- Outlier down-weighting, wheel-slip detection, and particle-filter recovery from a wrong start pose.
- Late packets up to 1 s old are merged by rolling the filter back and re-running buffered events.
- Wheel-speed and gyroscope prediction with analytic Jacobians.
- Direct RSSI correction, per-beacon calibration, NIS gating, and Joseph covariance updates.
- Six baselines, ten sensor scenarios, and four routes.
- Deterministic sensor logs, causal replay, and position/covariance diagnostics.
- ROS 2 packages with typed messages (`BleRssi`, `FilterStatus`), launch files and parameters; Gazebo Fortress world with native IMU and wheel odometry.
- Raspberry Pi BLE survey, path-loss calibration with held-out testing, and a live scanner node.

## Quick start

Python 3.10+ is sufficient for the standalone simulator. ROS and Gazebo are optional.

### 1. Clone and install

```bash
git clone https://github.com/rivindu02/ble-imu-ekf-localization.git
cd ble-imu-ekf-localization
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

### 2. Run the tests

```bash
python -m unittest discover -s tests -v
```

Eighteen focused tests cover numerical Jacobians, calibration, beacon offsets, slip detection, wrong-start recovery, late-packet rollback, covariance, rejection, clocks, reproducibility, replay, sensor outages and real-survey calibration. The ROS 2 package has its own node test (`colcon test`).

### 3. Run a trajectory

```bash
python scripts/localization.py run
```

This fits the radio calibration from independent simulated stationary samples, then runs the rectangular route with seed 7. Outputs appear in `results/localization/nominal_rectangle_7/`:

| File | Contents |
|---|---|
| `trajectory.png` | Estimated paths and position errors |
| `metrics.json` | Error, availability, uncertainty and sensor diagnostics |
| `events.jsonl` | Timestamped encoder, IMU and BLE events |
| `recording.npz` | Ground truth, estimates and covariance |
| `manifest.json` | Scenario, seed, configuration and provenance |
| `innovations.json` | Accepted/rejected RSSI corrections and NIS |

### 4. Replay the same measurements

```bash
python scripts/localization.py replay \
  --run-dir results/localization/nominal_rectangle_7
```

Replay verifies that all six estimates and the covariance match the saved recording. It uses recorded measurements, not a fresh noise realization.

### 5. Try a sensor outage or another route

```bash
python scripts/localization.py run --scenario beacon_outage
python scripts/localization.py run --route figure_eight --seed 12
python scripts/localization.py --help
```

Routes: `stationary`, `straight`, `rectangle`, `figure_eight`.

Scenarios: `nominal`, `noisy_rssi`, `nlos`, `beacon_outage`, `weak_geometry`, `gyro_bias`, `wheel_slip`, `miscalibration`, `delayed_packets`, `overconfident`.

### 6. Reproduce the benchmark and README media

```bash
python scripts/localization.py batch --trials 20 --all-routes
python scripts/localization.py recovery --trials 20
python scripts/localization.py endurance --trials 10 --duration 1800
python scripts/validate_experiments.py
python scripts/render_media.py
```

The benchmark runs **260 trials**: 20 paired seeds for ten rectangular-route scenarios, plus nominal runs on the other three routes. It takes several minutes. The endurance command runs 80 trials of 30 minutes in parallel. README images and GIFs are rebuilt from saved recordings; the Gazebo animation uses the included `gazebo_outage` recording.

## ROS 2 and Gazebo

Tested with **Ubuntu 22.04, ROS 2 Humble, Ignition Gazebo Fortress 6.18 and `ros_gz`**. On this machine that is the Distrobox named `devbox`.

```bash
distrobox enter devbox
cd /path/to/ble-imu-ekf-localization
ros2/run_gazebo.sh headless 80                 # build, run, score and validate
ros2/run_gazebo.sh gui 120 beacon_outage       # Gazebo window and RViz
```

The script builds two packages with `colcon`: `ble_localization_msgs` and `ble_imu_localization`. The fusion node subscribes to `sensor_msgs/Imu`, `geometry_msgs/TwistStamped` wheel speed and `BleRssi`, and publishes `nav_msgs/Odometry` with covariance, a path and `FilterStatus`. In Gazebo, a separate node adds gyro bias and encoder errors, synthesizes RSSI from ground truth, and drives a scripted circle. Ground truth never reaches the fusion node. Scenarios: `nominal`, `beacon_outage`, `miscalibration`, `wheel_slip`; a fifth argument sets a wrong start pose.

- **Black:** ground-truth path.
- **Blue:** fused estimate and 95% position-uncertainty ellipse.
- **Green markers:** surveyed beacon positions.

On a real robot, `robot.launch.py` starts the fusion node with the BLE scanner; see [Real BLE data](docs/REAL_BLE.md).

![Animated replay of the recorded Gazebo outage run](docs/assets/gazebo-outage.gif)

*Animation reconstructed from a validated Gazebo recording, not a screen capture. The shaded interval is the radio outage.*

[Packages, topics, parameters and troubleshooting →](docs/LOCALIZATION_GAZEBO.md)

## Results

### Paired Python simulations

Mean position RMSE across 20 nominal rectangular-route seeds; ± is the sample standard deviation.

| Method | Position RMSE |
|---|---:|
| Wheel-only dead reckoning | 0.771 ± 0.088 m |
| Wheel + IMU dead reckoning | 0.345 ± 0.171 m |
| BLE-only fixes | 2.020 ± 0.096 m |
| BLE + wheel EKF | 0.319 ± 0.070 m |
| **BLE + wheel + IMU EKF** | **0.286 ± 0.056 m** |
| IMU-only integration diagnostic | 2.004 ± 0.836 m |

![Nominal trajectory comparison](docs/assets/trajectory.png)

### Does BLE help? Long runs

Over 80 s, wheel + IMU dead reckoning barely drifts, so it looks almost as good as fusion. Over 30 minutes it does not. Mean RMSE over 10 seeds; in brackets, mean error in the minute ending at 30 min:

| 30-minute runs | Wheel + IMU | BLE + wheel | **Full fusion** |
|---|---:|---:|---:|
| Nominal, rectangle | 4.01 m (5.01) | 0.38 m (0.34) | **0.32 m (0.29)** |
| Nominal, figure eight | 7.26 m (11.95) | 0.53 m (0.84) | **0.42 m (0.58)** |
| RSSI 4 dB off, rectangle | 4.01 m | 0.38 m | **0.32 m** |
| Noisy RSSI, rectangle | 4.01 m | 1.15 m | **1.13 m** |
| Blocked signal, rectangle | 4.01 m | **0.67 m** | 0.73 m |
| Blocked signal, figure eight | 7.26 m | **0.92 m** | 1.08 m |

Fusion beat wheel + IMU in all 80 long runs. Under blocked signal, BLE + wheel without the gyro is slightly better than full fusion.

![Median error over 30 minutes](docs/assets/endurance.png)

### Gazebo trials

28 headless runs in Gazebo Fortress with the ROS 2 nodes, 5 seeds per condition. Mean position RMSE:

| Condition | Wheel + IMU | BLE + wheel | **Full fusion** | Fusion better than wheel + IMU |
|---|---:|---:|---:|---:|
| Nominal, 300 s | 0.65 m | 0.39 m | **0.34 m** | 5 of 5 |
| Nominal, 20 min (3 seeds) | 2.73 m | 0.36 m | **0.33 m** | 3 of 3 |
| BLE outage 25–45 s, 300 s | 0.88 m | 0.42 m | **0.37 m** | 3 of 5 |
| RSSI 4 dB off, 300 s | 0.67 m | 0.39 m | **0.34 m** | 5 of 5 |
| Wheel slip 25–40 s, 300 s | 3.95 m | 0.91 m | **0.38 m** | 5 of 5 |
| Start 5 m and 180° off, 300 s | 10.45 m | 18.16 m | **2.48 m** | 5 of 5 |

In the saved outage run (below), fusion drifted to 1.3 m during the 20 s outage while wheel + IMU stayed near 0.3 m: just before the outage, noisy RSSI corrections had pulled the fused heading 6.5° off and its gyro-bias estimate from 0.017 to 0.011 rad/s. With the wrong start, the pose search handed over to the EKF after 29–40 s in all five runs; the final error was 0.11–0.71 m. The slip detector was active for 12.7–15.2 s of the 15 s slip and at most 0.5 s in runs without slip. No packet was dropped as late.

![Gazebo trajectory and error during the outage](docs/assets/gazebo-outage.png)

### Failure cases matter

| Scenario (rectangular route, 20 seeds) | Wheel + IMU only | Previous EKF | Current EKF |
|---|---:|---:|---:|
| RSSI 4 dB off (`miscalibration`) | 0.345 m | 9.987 m | **0.286 m** |
| Blocked signal (`nlos`) | 0.345 m | 6.924 m | 0.618 m |
| `wheel_slip` | 1.841 m | 0.571 m | **0.384 m** |
| `beacon_outage` | 0.345 m | 0.342 m | **0.321 m** |
| `nominal` | 0.345 m | **0.257 m** | 0.286 m |
| `delayed_packets` | 0.345 m | 0.289 m | **0.287 m** |
| `weak_geometry` | 0.345 m | **0.258 m** | 0.369 m |
| `noisy_rssi` | **0.345 m** | 0.687 m | 0.858 m |
| `overconfident` | **0.345 m** | 0.763 m | 0.912 m |

Runs recovered from a wrong configured start (mean error below 1.5 m in the last 10 s):

| Start error | Nominal: without / with search | 4 dB offset: without / with | Blocked signal: without / with |
|---|---:|---:|---:|
| 5 m | 8 / 16 of 20 | 8 / 16 of 20 | 1 / 4 of 20 |
| 180° heading | 0 / 20 of 20 | 0 / 19 of 20 | 0 / 8 of 20 |
| Both | 5 / 20 of 20 | 7 / 19 of 20 | 6 / 11 of 20 |

Estimating offsets costs some accuracy when calibration is already correct. Over these 80 s runs, wheel + IMU dead reckoning still wins when the signal is blocked or much noisier than calibrated; over 30 minutes it does not (see above). Slip is detected only when it changes yaw rate. All accuracy values are synthetic and do not predict physical BLE accuracy.

![All paired scenario comparisons with standard-deviation bars](docs/assets/scenarios.png)

[Benchmark summary](results/localization/summary.json) · [Per-trial metrics](results/localization/metrics.csv) · [Model and assumptions](docs/LOCALIZATION_MODEL.md) · [Experiment details](docs/EXPERIMENTS.md)

## How it works

```mermaid
flowchart LR
    W[Wheel speed] --> P[EKF prediction]
    I[IMU yaw rate] --> P
    B[Simulated BLE RSSI] --> C[Per-beacon calibration]
    C --> U[RSSI correction]
    P --> U
    U --> X[Pose and covariance]
    X --> V[Plots and RViz]
    T[Separate ground truth] --> E[Evaluation]
    X --> E
```

The motion model integrates encoder speed and bias-corrected gyro rate. The observation model predicts RSSI from 3D beacon-to-receiver distance. Measurements update the filter in timestamp order; data up to 1 s late is merged by rollback, older data is rejected and counted, stale motion inputs expire, and uncertainty is propagated explicitly.

[State equations, Jacobians, noise units and covariance updates →](docs/LOCALIZATION_MODEL.md)

## Project layout

```text
config/                 Robot, beacons, sensors and filter settings
src/localization/       Models, EKF, simulation, calibration and replay
tests/                  Focused numerical and replay tests
ros2/                   ROS 2 packages: messages, nodes, launch, parameters, Gazebo world, RViz
scripts/                Experiment, Gazebo trial, BLE survey/calibration, validation and media commands
docs/                   Technical guides and README media
results/localization/   Benchmark metrics and selected recordings
```

Edit `config/localization.json` to change the beacon layout or sensor/filter parameters. After changing beacon or IMU settings, rebuild the Gazebo world:

```bash
python scripts/build_localization_world.py
```

Generated local logs, virtual environments, and transient Gazebo runs are ignored by Git. The original EKF-SLAM project is maintained separately at [rivindu02/ekf-slam-simulation](https://github.com/rivindu02/ekf-slam-simulation).

## License

[MIT](LICENSE)
