#!/usr/bin/env bash
# Start the existing real UR5e driver and MoveIt; no trajectory commands.
set -Eeuo pipefail
PROJECT_ROOT="${PROJECT_ROOT:?Set PROJECT_ROOT via start.sh}"
PYTHON_BIN="${VISION_PYTHON:?Set VISION_PYTHON}"
CALIBRATION_FILE="${ROBOT_KINEMATICS_FILE:?Set ROBOT_KINEMATICS_FILE}"
ROBOT_ADDRESS="${ROBOT_IP:-192.168.0.100}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-87}"
mode="${1:-}"
if [[ "$mode" != '' && "$mode" != '--check' ]]; then
  echo 'Usage: bash start_robot_camera.sh [--check]' >&2; exit 2
fi
[[ -f "$ROS_SETUP" && -f "$ROS_WORKSPACE_SETUP" ]] || { echo 'ROS or project workspace missing.' >&2; exit 1; }
[[ -x "$PYTHON_BIN" && -f "$CALIBRATION_FILE" ]] || { echo 'Python environment or robot calibration file missing.' >&2; exit 1; }
[[ -x "$PROJECT_ROOT/scripts/camera_tf.sh" && -r "$CAMERA_TF_FILE" ]] || { echo 'Camera TF publisher or calibration file missing.' >&2; exit 1; }
[[ -r "$PROJECT_ROOT/launch/ur_moveit_real.launch.py" ]] || { echo 'Real-robot MoveIt launch file missing.' >&2; exit 1; }
set +u
source "$ROS_SETUP"
source "$ROS_WORKSPACE_SETUP"
set -u
for package in ur_robot_driver ur_moveit_config controller_manager; do
  ros2 pkg prefix "$package" >/dev/null || { echo "Missing ROS package: $package" >&2; exit 1; }
done
"$PYTHON_BIN" - "$ROBOT_ADDRESS" <<'PY'
import importlib,ipaddress,sys
ipaddress.IPv4Address(sys.argv[1])
for package in ('pyrealsense2','ultralytics','onnxruntime','rclpy','tf2_geometry_msgs','moveit_msgs'):
    importlib.import_module(package)
print('Python and ROS dependencies: OK')
PY
printf 'Robot IP: %s | ROS_DOMAIN_ID: %s\n' "$ROBOT_ADDRESS" "$ROS_DOMAIN_ID"
printf 'Robot calibration file: %s\n' "$CALIBRATION_FILE"
if [[ "$mode" == '--check' ]]; then
  echo 'Static checks passed. Hardware, controllers and calibration were not checked.'; exit 0
fi
# Do not start duplicates or steal a camera already owned by a ROS driver.
if pgrep -f '/realsense2_camera_node|/ur_ros2_control_node|/move_group' >/dev/null; then
  echo 'Existing camera, UR driver, or MoveIt process found. Stop it before starting this launcher.' >&2; exit 1
fi
"$PYTHON_BIN" - "$ROBOT_ADDRESS" <<'PY'
import socket,subprocess,sys
try:
    with socket.create_connection((sys.argv[1],30004),timeout=3):
        print('UR RTDE port reachable')
except OSError as exc:
    route = subprocess.run(['ip','route','get',sys.argv[1]], capture_output=True, text=True)
    print(f'Cannot connect to robot RTDE at {sys.argv[1]}:30004: {exc}', file=sys.stderr)
    print(f'Network route: {(route.stdout or route.stderr).strip()}', file=sys.stderr)
    print('Check the controller IP, robot power, cable or USB Ethernet adapter, and subnet.', file=sys.stderr)
    raise SystemExit(1)
PY
"$PYTHON_BIN" - <<'PY'
import pyrealsense2 as rs
ctx=rs.context()
devices=ctx.query_devices()
if len(devices)!=1:
    raise SystemExit(f'Expected one RealSense camera, found {len(devices)}. Check the USB connection.')
print('RealSense:',devices[0].get_info(rs.camera_info.name),devices[0].get_info(rs.camera_info.serial_number),flush=True)
pipe=rs.pipeline(ctx)
cfg=rs.config()
cfg.enable_device(devices[0].get_info(rs.camera_info.serial_number))
cfg.enable_stream(rs.stream.depth,640,480,rs.format.z16,30)
cfg.enable_stream(rs.stream.color,640,480,rs.format.bgr8,30)
started=False
try:
    pipe.start(cfg);started=True
    for _ in range(10):
        frames=pipe.wait_for_frames(5000)
        if frames.get_depth_frame() and frames.get_color_frame():
            print('Camera color and depth streams: OK',flush=True)
            break
    else: raise RuntimeError('No color and depth frames received')
finally:
    if started: pipe.stop()
PY
log_dir="$(mktemp -d "${TMPDIR:-/tmp}/ur5e_launch.XXXXXX")"
driver_pid=''
moveit_pid=''
camera_tf_pid=''
cleanup() {
  trap - EXIT INT TERM
  for pid in "$camera_tf_pid" "$moveit_pid" "$driver_pid"; do
    [[ -z "$pid" ]] || kill -TERM -- "-$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM
printf 'Starting driver. On the teach pendant, run ros.urp / External Control.\n'
printf 'Use robot-specific calibration only after confirming it belongs to this controller.\n'
setsid ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur5e robot_ip:="$ROBOT_ADDRESS" use_fake_hardware:=false \
  headless_mode:=false launch_rviz:=false \
  initial_joint_controller:=scaled_joint_trajectory_controller \
  activate_joint_controller:=true kinematics_params_file:="$CALIBRATION_FILE" \
  >"$log_dir/driver.log" 2>&1 &
driver_pid=$!
printf 'Driver log: %s/driver.log\n' "$log_dir"
controller_ready=false
for ((i=0; i<60; i++)); do
  if ! kill -0 "$driver_pid" 2>/dev/null; then
    echo 'UR driver stopped. See log:' >&2; tail -40 "$log_dir/driver.log" >&2; exit 1
  fi
  # ros2 control can emit ANSI colors even when captured; strip them before
  # checking the controller name and state.
  controllers="$(timeout 8 ros2 control list_controllers 2>/dev/null | sed -r 's/\x1B\[[0-9;]*[mK]//g' || true)"
  if [[ "$controllers" =~ scaled_joint_trajectory_controller[[:space:]]+[^[:space:]]+[[:space:]]+active ]] || \
     [[ "$controllers" =~ scaled_joint_trajectory_controller[[:space:]]+active ]]; then
    controller_ready=true; break
  fi
  sleep 1
done
if [[ "$controller_ready" != true ]]; then
  echo 'Trajectory controller did not become active; check robot mode and driver log.' >&2
  echo "$controllers" >&2
  exit 1
fi
printf 'scaled_joint_trajectory_controller is active.\n'
printf '%s\n' "$controllers"
program_status="$(timeout 6 ros2 topic echo --once --qos-durability transient_local /io_and_status_controller/robot_program_running std_msgs/msg/Bool 2>/dev/null || true)"
if [[ "$program_status" =~ data:[[:space:]]*true ]]; then
  printf 'Robot program reports running.\n'
else
  printf 'Robot program is not confirmed running; check ros.urp on the teach pendant.\n' >&2
fi
setsid ros2 launch "$PROJECT_ROOT/launch/ur_moveit_real.launch.py" \
  ur_type:=ur5e use_fake_hardware:=false launch_rviz:=true launch_servo:=false \
  >"$log_dir/moveit.log" 2>&1 &
moveit_pid=$!
printf 'MoveIt log: %s/moveit.log\n' "$log_dir"
planning_ready=false
for ((i=0; i<40; i++)); do
  if ! kill -0 "$moveit_pid" 2>/dev/null; then
    echo 'MoveIt stopped. See log:' >&2; tail -40 "$log_dir/moveit.log" >&2; exit 1
  fi
  services="$(timeout 3 ros2 service list 2>/dev/null || true)"
  if grep -Fxq /compute_cartesian_path <<<"$services"; then
    planning_ready=true; break
  fi
  sleep 1
done
if [[ "$planning_ready" != true ]]; then
  echo 'MoveIt planning service not detected; check MoveIt log.' >&2; exit 1
fi
existing_nodes="$(timeout 6 ros2 node list 2>/dev/null || true)"
if grep -Fxq '/camera_tool_tf_provisional' <<<"$existing_nodes"; then
  echo 'Reusing existing provisional camera TF publisher.'
else
  echo 'Starting provisional tool0 to camera optical TF; physical calibration has not been verified.'
  setsid "$PROJECT_ROOT/scripts/camera_tf.sh" >"$log_dir/camera_tf.log" 2>&1 &
  camera_tf_pid=$!
  sleep 1
  if ! kill -0 "$camera_tf_pid" 2>/dev/null; then
    echo 'Camera TF publisher stopped:' >&2; cat "$log_dir/camera_tf.log" >&2; exit 1
  fi
fi
printf '\nUR driver, trajectory controller and MoveIt are running.\n'
printf 'Camera was checked and released; the vision script will open it directly.\n'
printf 'Camera TF is a prior provisional estimate; its physical accuracy is NOT verified.\n'
printf 'No trajectory has been sent by this launcher.\n'
printf 'Keep this terminal open. Ctrl+C stops the processes started here.\n'
while kill -0 "$driver_pid" 2>/dev/null && kill -0 "$moveit_pid" 2>/dev/null && \
      { [[ -z "$camera_tf_pid" ]] || kill -0 "$camera_tf_pid" 2>/dev/null; }; do sleep 2; done
echo 'A launched process exited; shutting down the other.' >&2
exit 1
