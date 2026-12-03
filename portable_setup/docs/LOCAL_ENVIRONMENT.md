# Observed local installation — 2026-11-28

These are observations of the source computer, not requirements proven to reproduce the installation on another machine.

- Ubuntu 22.04.5 LTS, ROS 2 Humble, Python 3.10.12.
- Debian packages: MoveIt core and move_group `2.5.10` (Humble packaging), UR robot driver `2.15.0`, RealSense ROS camera `4.58.4`. The main application accesses D435 directly through pyrealsense2; the ROS camera package is used by the separate live RViz viewer.
- Local venv `~/下载/CV_Robot_Juicer_Single/.venv/bin/python`: `numpy 1.26.4`, `opencv-python 4.11.0.86`, `pyrealsense2 2.59.2.11152`, `ultralytics 8.3.225`, `onnxruntime 1.23.2`, `torch 2.10.0+cu128`, `torchvision 0.25.0+cu128`. `pyvenv.cfg` says `include-system-site-packages = false`; sourcing ROS and workspace setup supplies ROS Python paths. Exact PyTorch/CUDA compatibility is machine-specific.
- The previously used workspace setup: `~/文档/4231SuppliedCode-main/install_4231/local_setup.bash`, sourced after `/opt/ros/humble/setup.bash`.
- Previous app `~/下载/CV_TO_ROBOT_5.py`; orange weights `~/下载/CV_Robot_Juicer_Single/yolov8n.pt`; existing launcher `~/下载/last/start_full_system.sh`; backend `~/下载/last/start_robot_camera.sh`.
- Existing backend uses `~/文档/orange_follow/lab/calibration/ur5e.yaml`, `~/下载/last/camera_tf_provisional.json`, and `~/下载/last/ur_moveit_real.launch.py`. Original real MoveIt launch builds its robot description using `default_kinematics.yaml`; driver uses the robot YAML. Historical driver log reported a robot calibration checksum mismatch. This is robot kinematics, separate from hand-eye calibration. Leo says the camera calibration was field-tested and passed; the exact field report and correspondence to the copied JSON remain to be documented.
- `config/ur5e.site-example.yaml` is a byte-for-byte copy of the local robot-specific YAML. `config/camera_tf.site-example.json` preserves the local numeric TF, but replaces its local source path with a generic source description. Both are for reference only, are ignored by Git, and are not universally usable. `site.env.example` records prior IP and ROS domain as examples, not network credentials. The original TF metadata still says preliminary; field test details are pending.
- These environment details are historical observations. The team later reported that startup was checked on the project laboratory setup; configurations for other equipment still need to be matched to that site.

