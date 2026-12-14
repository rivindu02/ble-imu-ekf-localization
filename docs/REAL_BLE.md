# Real BLE data

All results in this repository use simulated RSSI. This guide records real RSSI with the Raspberry Pi 4B's built-in Bluetooth, fits the path-loss model to it, and runs the filter on the robot. No real survey has been recorded yet; one short check with a laptop as the beacon is described at the end.

## 1. Hardware and software

- Raspberry Pi 4B on the robot, antenna at a fixed height (set `receiver_z_m` in `config/localization.json`).
- At least three BLE beacons that advertise several times per second, mounted where they will stay. Measure their positions in the map frame and put them in `config/localization.json`.
- `pip install bleak` on the Pi. BlueZ is part of Raspberry Pi OS and Ubuntu.

Map each beacon to an ID with its address or advertised name, as in `config/ble_beacons.example.json`. Run `bluetoothctl scan on` to find addresses. Beacons that change their address need the name entry.

Phones, laptops and earbuds nearby do not work as beacons by themselves: they advertise from random addresses that change about every 15 minutes, without a name. Use dedicated beacons, ESP32 boards advertising a fixed name, or one of these:

- **A Linux laptop:** `scripts/advertise_ble_beacon.sh beacon-01` advertises every 100 ms from the adapter's public address until Ctrl+C. Map it by that address.
- **An iPhone:** an app such as LightBlue (virtual device) advertises a fixed name while the app is open and the screen is on; iOS stops in the background. The address is random, so map it by name. Keep the phone flat in the same place, because grip and case change RSSI.

Two such beacons are enough to fit and test the path-loss model, but a localization run needs at least three fixed beacons.

On the Pi, check that Bluetooth is on before scanning: `bluetoothctl show` must say `Powered: yes`. If it says `off-blocked`, run `sudo rfkill unblock bluetooth` and `bluetoothctl power on`. Install bleak in its own environment: `python3 -m venv ~/ble-survey/venv && ~/ble-survey/venv/bin/pip install bleak`.

## 2. Survey

```bash
python3 scripts/ble_survey.py --beacons config/ble_beacons.json --output data/real/survey.jsonl --seconds 60
```

Type a beacon ID and a tape-measured straight-line distance, for example `B01 2.0`. The script records that beacon for 60 s. Cover every beacon at about seven distances over the range the robot will see, for example 0.5, 1, 2, 3, 5, 8 and 12 m. Keep line of sight unless you are measuring blockage on purpose, and say so in the note.

Repeat the survey on another day with the same command; each run gets its own session name. The shift between sessions shows how much the filter's beacon offset states have to absorb.

## 3. Fit and test the model

```bash
python3 scripts/calibrate_ble.py data/real/survey.jsonl --output data/real/calibration.json
```

For each session, beacon and distance, the last 20% of samples in time are held out. The script prints `p0` and `n` per beacon, the held-out RMSE, and, with two or more sessions, the mean shift of each later session against a model fitted on the first. It writes the calibration and a report next to it.

Questions this answers:

- Is the held-out RMSE near the 2 dB that the simulation assumes? If it is much larger, the `noisy_rssi` results are the relevant ones.
- Is the shift between sessions within about 4 dB, the `miscalibration` case that the offset states handle?
- Does `n` stay positive and plausible (about 1.5 to 4 indoors)? The fit refuses a non-physical value.

## 4. Run on the robot

```bash
colcon build --base-paths ros2 && source install/setup.bash
ros2 launch ble_imu_localization robot.launch.py \
    beacons_file:=config/ble_beacons.json calibration_file:=data/real/calibration.json \
    imu_topic:=/imu/data wheel_topic:=/wheel/twist record_dir:=data/real/run1
```

The fusion node needs your IMU driver's `sensor_msgs/Imu` and your wheel driver's `geometry_msgs/TwistStamped`, with speed in `linear.x` and yaw rate in `angular.z`. Header stamps must be acquisition times on one clock. Keep the robot still for 2 s after starting. The beacon IDs in the calibration and in `config/localization.json` must match.

With `record_dir` set, the node saves every event, so the run can be replayed offline with the same filter. Scoring needs ground truth from an independent source, such as floor marks at known points or a motion-capture system.

## Preliminary check: laptop and Pi

On 14 December 2026 a Raspberry Pi 4B (Debian 13, BlueZ, bleak 3.1.0) received a Linux laptop advertising with the same `bluetoothctl` commands as `scripts/advertise_ble_beacon.sh`, at about 1 m by eye. This was a link test, not a survey: the distance was not measured and the raw packets were not kept.

| Scan | Packets | Rate | Median RSSI | 10th–90th percentile | Range |
|---|---:|---:|---:|---:|---:|
| 20 s | 134 | 6.7 /s | −52 dBm | — | −99 to −43 dBm (sd 11.1 dB) |
| 20 s | 117 | 5.8 /s | −52 dBm | −68 to −44 dBm | lowest bin −100 to −96 dBm |

The address stayed fixed; the local name appeared in only some packets, so beacons are identified by address. RSSI fell into two clusters, around −45 and −60 to −70 dBm, probably because the three advertising channels see different reflections. The spread is far larger than the 2 dB that the simulated `nominal` scenario assumes, closer to `noisy_rssi`. A survey at measured distances is needed before drawing conclusions; the steps above are ready for it.
