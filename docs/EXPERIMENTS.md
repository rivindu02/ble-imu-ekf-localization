# Experiments and reproducibility

## Benchmark

The included benchmark has 260 completed trials with seeds 7–26. Ten scenarios use the rectangular route; stationary, straight, and figure-eight routes add three nominal conditions. Each condition has 20 paired seeds. Independent streams generate encoder, IMU, radio-noise, packet-loss, latency, and shadowing disturbances.

Calibration uses a separate generated stationary dataset (seed 90210). Per-beacon path-loss parameters are fitted on training samples; validation residuals set observation variance. The initial seed-7 smoke run was inspected before the benchmark, with no parameters tuned from final batch results.

```bash
python scripts/localization.py batch --trials 20 --all-routes
python scripts/validate_experiments.py
```

`summary.json` stores means and sample standard deviations. `metrics.csv` stores each method's per-trial RMSE, median, p90 and availability. `trials.json` includes additional diagnostics. Representative seed-7 recordings preserve truth, all six estimates, covariance, manifests and innovations. Only the nominal seed-7 event stream is tracked; regenerate other raw event logs using the matching scenario, route and seed.

Source hashes identify the implementation used when each recording was collected. Later documentation or tooling changes do not alter the saved numerical evidence.

## Comparison methods

| Method | Inputs |
|---|---|
| `wheel_only` | Encoder speed and encoder yaw rate |
| `wheel_imu` | Encoder speed and gyro yaw rate with initial stationary bias calibration |
| `ble_only` | Fresh RSSI windows and calibrated beacon map |
| `ble_wheel` | Encoder prediction and direct RSSI corrections |
| `fused` | Encoder speed, bias-state gyro prediction and direct RSSI corrections |
| `imu_only` | Planar acceleration double integration and calibrated gyro heading; drift diagnostic |

All methods use the same recorded events. Errors are computed in the configured map frame without trajectory alignment. Missing BLE fixes remain missing; availability and common-grid RMSE are reported separately. Position NEES uses the 2D position covariance, while NIS is saved before innovation gating.

## Sensor stresses

- `noisy_rssi`: increased radio noise.
- `nlos`: time-window attenuation and correlated shadowing, not electromagnetic ray tracing.
- `beacon_outage`: no radio observations from t=25–45 s.
- `weak_geometry`: beacons placed along one side of the scene.
- `gyro_bias`: increased initial bias, handled by stationary calibration.
- `wheel_slip`: encoder/ground-motion mismatch over a defined interval.
- `miscalibration`: systematic RSSI offset after calibration.
- `delayed_packets`: 30% of radio packets arrive 0.6 s late; the engine merges them by rollback.
- `overconfident`: underestimated process/measurement uncertainty.

Filter and recovery parameters were tuned on development seeds 1000–1019, then frozen before running benchmark seeds 7–26. Synthetic results do not establish physical BLE accuracy.

## Wrong start poses

```bash
python scripts/localization.py recovery --trials 20
```

`recovery.json` compares the filter with and without particle-filter recovery when its configured start is wrong by 5 m, 180°, or both. Recovered means mean position error below 1.5 m in the last 10 s.

## Long runs

```bash
python scripts/localization.py endurance --trials 10 --duration 1800
```

`endurance.json` holds 80 runs of 30 minutes: nominal, miscalibration, noisy RSSI and blocked signal, each on the rectangle and figure-eight routes with seeds 7–16. It stores RMSE, maximum error, the mean error in the minute ending at 1, 5, 10, 20 and 30 minutes, and an error curve sampled every 10 s. `endurance.png` plots the median curves for the rectangle. The blocked-signal attenuation still covers only 20–50 s; correlated shadowing lasts the whole run.

These runs exposed wrong pose-search hand-overs under blocked signal. Raising `evidence_margin` from 8 to 12, chosen on 10-minute runs with development seeds 1000–1009, cut blocked-signal RMSE on those runs from 0.90 to 0.76 m. Wrong-start recovery on development seeds went from 30 to 29 of 30 runs (nominal). The slip detector's baseline window and threshold were chosen on the same development seeds and on the earlier Gazebo Classic recordings.

## Gazebo evidence


The Gazebo trials ran the ROS 2 packages in Ubuntu 22.04, ROS 2 Humble and Ignition Gazebo Fortress 6.18, with the native IMU and diff-drive wheel odometry; a separate node synthesized RSSI from ground truth.

```bash
python3 scripts/gazebo_trials.py --trials 5 --duration 300 --long-trials 3 --long-duration 1200 --parallel 8
python scripts/validate_localization_run.py results/localization/gazebo_outage
```

`gazebo_trials/summary.json` holds 28 runs: five seeds each of nominal, BLE outage, 4 dB RSSI offset, wheel slip and a start 5 m and 180° off, all 300 s, plus three nominal runs of 20 minutes. All 28 completed on the first attempt. Only the summary is tracked; `gazebo_outage` is the seed-7 outage run (300 s, fused RMSE 0.393 m).

Sensor callbacks still overtake each other by milliseconds; the 0.1 s hold sorted all of them, so no run needed a rollback or dropped a late event. Earlier, with Gazebo Classic and without the hold, 35–50% of encoder messages were lost this way.

Gazebo's wheel odometry has a constant yaw-rate difference of about 0.017 rad/s from the gyro. With the old slip detector, which had no baseline, this triggered slip for 7–12 s of every 80 s run. With the baseline it was active for at most 0.5 s in runs without slip, and 12.7–15.2 s of the 15 s injected slip.

Ground truth is used only for sensor generation, evaluation and a separate scripted route controller. Fusion receives known beacon coordinates and a configured initial pose, but no ongoing ground-truth corrections.

## Media

```bash
python scripts/render_media.py
```

Figures and GIFs use saved data. `--skip-animation` rebuilds only static figures. NumPy, Matplotlib and Pillow are sufficient; document-generation packages are not required.
