#!/usr/bin/env bash
# One-command real system launcher. Runs the existing driver launcher and CV app.
# No trajectory is sent by this wrapper; CV_TO_ROBOT_5.py defaults to execute_plan=true.
set -Eeuo pipefail

PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CONFIG_FILE="${MTRN4231_CONFIG:-$PROJECT_ROOT/config/site.env}"
if [[ ! -r "$CONFIG_FILE" ]]; then
  printf 'Missing site config: %s. Copy config/site.env.example to config/site.env and edit it.\n' "$CONFIG_FILE" >&2
  exit 1
fi
# site.env is a trusted local shell file, not committed to the repository.
set -a
source "$CONFIG_FILE"
set +a
: "${ROS_SETUP:?Set ROS_SETUP in site.env}"
: "${ROS_WORKSPACE_SETUP:?Set ROS_WORKSPACE_SETUP in site.env}"
: "${VISION_PYTHON:?Set VISION_PYTHON in site.env}"
: "${ROBOT_IP:?Set ROBOT_IP in site.env}"
: "${ROBOT_KINEMATICS_FILE:?Set ROBOT_KINEMATICS_FILE in site.env}"
: "${CAMERA_TF_FILE:?Set CAMERA_TF_FILE in site.env}"
BACKEND="$PROJECT_ROOT/scripts/robot_camera.sh"
WORKSPACE_SETUP="$ROS_WORKSPACE_SETUP"
PYTHON="$VISION_PYTHON"
APPLICATION="$PROJECT_ROOT/app/CV_TO_ROBOT_5.py"
MODEL="${ORANGE_MODEL:-$PROJECT_ROOT/models/yolov8n.pt}"
export PROJECT_ROOT ROS_SETUP ROS_WORKSPACE_SETUP VISION_PYTHON ROBOT_IP ROBOT_KINEMATICS_FILE CAMERA_TF_FILE
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-87}"
backend_pid=''
vision_pid=''
log_dir=''

cleanup() {
  local pid deadline
  trap - EXIT INT TERM
  # Signal only processes started by this wrapper. The existing backend owns and
  # cleans up the driver, MoveIt and TF it started.
  if [[ -n "$vision_pid" ]] && kill -0 "$vision_pid" 2>/dev/null; then
    kill -TERM -- "-$vision_pid" 2>/dev/null || true
  fi
  if [[ -n "$backend_pid" ]] && kill -0 "$backend_pid" 2>/dev/null; then
    kill -TERM "$backend_pid" 2>/dev/null || true
  fi
  deadline=$((SECONDS + 12))
  for pid in "$vision_pid" "$backend_pid"; do
    [[ -n "$pid" ]] || continue
    while kill -0 "$pid" 2>/dev/null && (( SECONDS < deadline )); do sleep 0.2; done
    if kill -0 "$pid" 2>/dev/null; then
      printf 'Process %s did not exit within the shutdown wait; inspect it manually.\n' "$pid" >&2
    else
      wait "$pid" 2>/dev/null || true
    fi
  done
  [[ -z "$log_dir" ]] || printf 'Startup log: %s/backend.log\n' "$log_dir"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if (( $# != 0 )); then
  printf 'Usage: bash %s\n' "$0" >&2
  exit 2
fi
for file in "$BACKEND" "$ROS_SETUP" "$WORKSPACE_SETUP" "$PYTHON" "$APPLICATION" "$MODEL" "$ROBOT_KINEMATICS_FILE" "$CAMERA_TF_FILE"; do
  if [[ ! -r "$file" ]]; then printf 'Missing or unreadable file: %s\n' "$file" >&2; exit 1; fi
done
[[ -x "$PYTHON" ]] || { printf 'Python interpreter is not executable: %s\n' "$PYTHON" >&2; exit 1; }
[[ "$ROS_DOMAIN_ID" =~ ^[0-9]+$ ]] && (( 10#$ROS_DOMAIN_ID <= 232 )) || {
  echo 'Invalid ROS_DOMAIN_ID; expected an integer from 0 to 232.' >&2; exit 1;
}
if [[ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
  echo 'No graphical desktop detected; RViz and camera windows cannot be displayed.' >&2
  exit 1
fi
# The requested setup uses a wired route to the robot. Check the route and
# carrier without changing network settings or contacting the controller.
if ! route_info="$(ip route get "$ROBOT_IP" 2>&1)"; then
  printf 'No route to robot %s: %s\n' "$ROBOT_IP" "$route_info" >&2; exit 1
fi
route_iface="$(awk '{for(i=1;i<NF;i++) if($i=="dev") {print $(i+1); exit}}' <<<"$route_info")"
iface_dir="/sys/class/net/$route_iface"
if [[ -z "$route_iface" || ! -e "$iface_dir/device" || -d "$iface_dir/wireless" || ! -r "$iface_dir/carrier" ]]; then
  printf 'Route to %s is not through a detected physical wired interface: %s\n' "$ROBOT_IP" "$route_info" >&2
  exit 1
fi
if [[ "$(<"$iface_dir/carrier")" != 1 ]]; then
  printf 'No Ethernet carrier on %s; check the robot network cable.\n' "$route_iface" >&2; exit 1
fi
# The original launcher performs a D435 check, RTDE connection check and rejects
# some duplicates. Also detect the usual ros2_control process name it may miss.
existing="$(pgrep -af '/ros2_control_node|/ur_ros2_control_node|/move_group|/realsense2_camera_node' || true)"
if [[ -n "$existing" ]]; then
  printf 'Existing camera, robot controller or MoveIt process found; cannot start a second stack:\n%s\n' "$existing" >&2
  exit 1
fi

set +u
source "$ROS_SETUP"
source "$WORKSPACE_SETUP"
set -u
log_base="${HOME}/.local/state/mtrn4231/full_system"
mkdir -p "$log_base"
log_dir="$(mktemp -d "$log_base/run-$(date +%Y%m%d-%H%M%S)-XXXXXX")"
printf 'Robot IP: %s | ROS_DOMAIN_ID: %s\n' "$ROBOT_IP" "$ROS_DOMAIN_ID"
printf 'Starting existing robot/camera launcher. Log: %s/backend.log\n' "$log_dir"
printf 'On the teach pendant, start ros.urp / External Control.\n'
setsid bash "$BACKEND" >"$log_dir/backend.log" 2>&1 &
backend_pid=$!

# The underlying launcher can take several minutes because its individual
# controller and service probes each have their own timeout.
deadline=$((SECONDS + 720))
last_notice=-15
backend_ready=false
while (( SECONDS < deadline )); do
  if ! kill -0 "$backend_pid" 2>/dev/null; then
    echo 'Robot launcher exited before readiness. Recent output:' >&2
    tail -50 "$log_dir/backend.log" >&2 || true
    exit 1
  fi
  if grep -Fq 'UR driver, trajectory controller and MoveIt are running.' "$log_dir/backend.log"; then
    backend_ready=true
    break
  fi
  if (( SECONDS - last_notice >= 15 )); then
    last_notice=$SECONDS
    printf 'Waiting for robot, camera and MoveIt. Latest launcher output:\n'
    tail -4 "$log_dir/backend.log" || true
  fi
  sleep 1
done
if [[ "$backend_ready" != true ]]; then
  echo 'Timed out waiting for the original robot launcher; camera, network, controller or MoveIt may not be ready.' >&2
  tail -50 "$log_dir/backend.log" >&2 || true
  exit 1
fi

# Independently re-check the ROS graph after the existing launcher's readiness.
# A missing graph entry is reported as unconfirmed, never as a successful start.
if ! timeout 10 ros2 control list_controllers >"$log_dir/controllers.log" 2>&1; then
  echo 'Cannot query ROS controllers; inspect controllers.log and ROS_DOMAIN_ID.' >&2; exit 1
fi
controllers="$(sed -r 's/\x1B\[[0-9;]*[mK]//g' "$log_dir/controllers.log")"
if ! [[ "$controllers" =~ scaled_joint_trajectory_controller[[:space:]]+[^[:space:]]+[[:space:]]+active || "$controllers" =~ scaled_joint_trajectory_controller[[:space:]]+active ]]; then
  echo 'scaled_joint_trajectory_controller is not reported active; see controllers.log.' >&2; exit 1
fi
graph_deadline=$((SECONDS + 45))
service_ready=false
action_ready=false
while (( SECONDS < graph_deadline )); do
  kill -0 "$backend_pid" 2>/dev/null || { echo 'Robot launcher exited during ROS discovery.' >&2; exit 1; }
  if timeout 8 ros2 service list >"$log_dir/services.log" 2>&1 && grep -Fxq '/compute_cartesian_path' "$log_dir/services.log"; then
    service_ready=true
  else
    service_ready=false
  fi
  if timeout 8 ros2 action list >"$log_dir/actions.log" 2>&1 && grep -Fxq '/execute_trajectory' "$log_dir/actions.log"; then
    action_ready=true
  else
    action_ready=false
  fi
  [[ "$service_ready" == true && "$action_ready" == true ]] && break
  sleep 1
done
if [[ "$service_ready" != true || "$action_ready" != true ]]; then
  printf 'MoveIt readiness could not be confirmed: Cartesian service=%s, execution action=%s. See services.log and actions.log.\n' "$service_ready" "$action_ready" >&2
  exit 1
fi

# Dashboard query is read-only: it does not start, stop, load or move the robot.
if ! "$PYTHON" - "$ROBOT_IP" >"$log_dir/dashboard.log" 2>&1 <<'PY'
import socket
import sys
try:
    with socket.create_connection((sys.argv[1], 29999), timeout=3) as sock:
        sock.settimeout(3)
        stream = sock.makefile('rwb', buffering=0)
        greeting = stream.readline().decode(errors='replace').strip()
        stream.write(b'programState\n')
        state = stream.readline().decode(errors='replace').strip()
        print(greeting)
        print('programState:', state)
        if not state.upper().startswith('PLAYING'):
            print('Robot program is not reported PLAYING.', file=sys.stderr)
            raise SystemExit(1)
except (OSError, TimeoutError) as exc:
    print(f'Could not read robot dashboard programState: {exc}', file=sys.stderr)
    raise SystemExit(1)
PY
then
  echo 'Cannot confirm the robot program is PLAYING; check External Control and dashboard.log.' >&2
  cat "$log_dir/dashboard.log" >&2
  exit 1
fi

# A startup message is not enough if the driver later reports a dropped reverse
# connection. Require its latest connection event to report a live connection.
driver_log="$(sed -n 's/^Driver log: //p' "$log_dir/backend.log" | tail -n 1)"
if [[ -z "$driver_log" || ! -r "$driver_log" ]]; then
  echo 'Cannot find the driver log to confirm its reverse connection.' >&2; exit 1
fi
reverse_ready=false
reverse_deadline=$((SECONDS + 40))
while (( SECONDS < reverse_deadline )); do
  kill -0 "$backend_pid" 2>/dev/null || { echo 'Robot launcher exited before reverse connection.' >&2; exit 1; }
  reverse_event="$(grep -E 'Robot connected to reverse interface|Connection to reverse interface dropped' "$driver_log" | tail -n 1 || true)"
  if [[ "$reverse_event" == *'Robot connected to reverse interface'* ]]; then reverse_ready=true; break; fi
  sleep 1
done
if [[ "$reverse_ready" != true ]]; then
  echo 'Robot reverse connection not confirmed or was dropped; check ros.urp and the driver log.' >&2
  printf 'Driver log: %s\n' "$driver_log" >&2
  exit 1
fi
# tf2_echo normally remains running after printing a transform; timeout is
# expected. Require actual transform output instead of treating timeout as OK.
timeout 8 ros2 run tf2_ros tf2_echo base_link camera_color_optical_frame >"$log_dir/tf.log" 2>&1 || true
if ! grep -Fq 'Translation:' "$log_dir/tf.log"; then
  echo 'Camera-to-base TF was not observed; inspect tf.log and the existing TF publisher.' >&2; exit 1
fi
if ! kill -0 "$backend_pid" 2>/dev/null; then
  echo 'Robot launcher stopped during the final checks; inspect backend.log.' >&2; exit 1
fi

printf '\nRobot controller, MoveIt, robot program, reverse connection and camera TF were observed.\n'
printf 'Starting CV_TO_ROBOT_5.py. Press Q in the orange window, then Q in the juicer window.\n'
printf 'The application defaults to execute_plan=true; after Q it may command the real robot.\n'
printf 'Press Ctrl+C here to stop this application and the components started by this launcher.\n'
setsid "$PYTHON" "$APPLICATION" --ros-args -p model_path:="$MODEL" &
vision_pid=$!
while kill -0 "$vision_pid" 2>/dev/null; do
  if ! kill -0 "$backend_pid" 2>/dev/null; then
    echo 'Robot launcher exited while the vision application was running; stopping this application.' >&2
    exit 1
  fi
  sleep 1
done
vision_status=0
wait "$vision_pid" || vision_status=$?
vision_pid=''
if (( vision_status != 0 )); then
  printf 'Vision application exited with status %s.\n' "$vision_status" >&2
  exit "$vision_status"
fi
printf 'Vision application finished; shutting down the components started here.\n'
