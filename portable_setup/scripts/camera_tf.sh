#!/usr/bin/env bash
# Publishes a previously measured provisional transform; does not control motion.
set -Eeuo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
set +u
source "${ROS_SETUP:?Set ROS_SETUP}"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-87}"
mapfile -t values < <(python3 - "${CAMERA_TF_FILE:?Set CAMERA_TF_FILE}" <<'PY'
import json,math,sys
with open(sys.argv[1]) as f: data=json.load(f)
xyz=data['translation_m'];q=data['quaternion_xyzw']
if len(xyz)!=3 or len(q)!=4 or not all(math.isfinite(float(v)) for v in xyz+q) or abs(sum(float(v)**2 for v in q)-1)>0.01:
    raise SystemExit('Invalid transform')
if (data['parent_frame'],data['child_frame'])!=('tool0','camera_color_optical_frame'):
    raise SystemExit('Unexpected transform frames')
for value in xyz+q: print(value)
PY
)
[[ "${#values[@]}" -eq 7 ]] || { echo 'Could not load transform.' >&2; exit 1; }
echo 'Publishing PRELIMINARY tool0 -> camera_color_optical_frame; physical accuracy is not verified.' >&2
exec ros2 run tf2_ros static_transform_publisher \
  --x "${values[0]}" --y "${values[1]}" --z "${values[2]}" \
  --qx "${values[3]}" --qy "${values[4]}" --qz "${values[5]}" --qw "${values[6]}" \
  --frame-id tool0 --child-frame-id camera_color_optical_frame \
  --ros-args -r __node:=camera_tool_tf_provisional
