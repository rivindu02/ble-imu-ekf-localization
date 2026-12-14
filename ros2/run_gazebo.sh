#!/usr/bin/env bash
# Build the ROS 2 packages, run one Gazebo trial, then score and validate it.
# Run inside an Ubuntu 22.04 environment with ROS 2 Humble, Ignition Fortress and ros_gz.
#   ros2/run_gazebo.sh [gui|headless] [duration_s] [scenario] [seed] [initial_pose_error x,y,yaw]
# Set LOCALIZATION_OUTPUT_DIR to choose the result folder. Several runs can share a
# machine if each has its own ROS_DOMAIN_ID and IGN_PARTITION.
set -euo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
MODE="${1:-gui}"; DURATION="${2:-80}"; SCENARIO="${3:-nominal}"; SEED="${4:-7}"; POSE_ERROR="${5:-0,0,0}"
case "$MODE" in gui) GUI=true ;; headless) GUI=false ;; *) echo 'Mode must be gui or headless' >&2; exit 2 ;; esac
case "$SCENARIO" in nominal|beacon_outage|miscalibration|wheel_slip) ;; *) echo "Unknown scenario $SCENARIO" >&2; exit 2 ;; esac
[[ -r /opt/ros/humble/setup.bash ]] || { echo 'ROS 2 Humble not found.' >&2; exit 2; }
set +u; source /opt/ros/humble/setup.bash; set -u
for program in ign colcon python3; do command -v "$program" >/dev/null || { echo "Missing $program" >&2; exit 2; }; done
[[ -f "$PROJECT_DIR/data/simulated/calibration/fit.json" ]] || python3 "$PROJECT_DIR/scripts/localization.py" calibrate >/dev/null
# Builds are shared between parallel runs; the lock makes later runs wait for the first build.
(
  flock 9
  cd "$PROJECT_DIR"
  colcon --log-base build/log build --base-paths ros2 --build-base build/ros2 --install-base install --event-handlers console_cohesion- >/dev/null
) 9>"$PROJECT_DIR/build.lock"
set +u; source "$PROJECT_DIR/install/setup.bash"; set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-75}" IGN_PARTITION="${IGN_PARTITION:-localization_$ROS_DOMAIN_ID}"
OUTPUT_DIR="${LOCALIZATION_OUTPUT_DIR:-$PROJECT_DIR/results/localization/gazebo_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$OUTPUT_DIR"; export ROS_LOG_DIR="$OUTPUT_DIR/ros_logs"
python3 "$PROJECT_DIR/scripts/check_environment.py" --output "$OUTPUT_DIR/environment.json" >/dev/null
echo "Gazebo $MODE run: $DURATION simulation seconds, $SCENARIO, seed $SEED, start error $POSE_ERROR. Results: $OUTPUT_DIR"
# Wall-clock limit: physics can run slower than real time.
timeout --signal=INT --kill-after=20 "$(( ${DURATION%.*} * 4 + 120 ))" \
  ros2 launch ble_imu_localization gazebo.launch.py gui:=$GUI duration:="$DURATION" scenario:="$SCENARIO" \
  seed:="$SEED" initial_pose_error:="$POSE_ERROR" record_dir:="$OUTPUT_DIR" > "$OUTPUT_DIR/launch.log" 2>&1 || true
python3 "$PROJECT_DIR/scripts/score_gazebo_run.py" "$OUTPUT_DIR" --scenario "$SCENARIO" --seed "$SEED" --initial-pose-error "$POSE_ERROR"
python3 "$PROJECT_DIR/scripts/validate_localization_run.py" "$OUTPUT_DIR"
