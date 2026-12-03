# MTRN4231 UR5e Vision — Installation and Setup

This repository contains the orange/juicer vision application and a configurable launcher for the UR5e project. The team reports that the system and portable startup method were checked on the project laboratory setup. The example installation for a new computer still requires the course workspace and site-specific configuration.

`CV_TO_ROBOT_5.py` defaults to `execute_plan:=true`. The launcher starts a real robot driver, and the application can request real movement after operator confirmation. Follow the lab's operating procedures and verify the target installation before use.

## Repository contents and external sources

```text
project-root/
├── README.md
├── start.sh
├── app/CV_TO_ROBOT_5.py          # orange/juicer/MoveIt application
├── models/yolov8n.pt             # separate orange detector weights
├── scripts/robot_camera.sh       # configurable UR/MoveIt backend
├── scripts/camera_tf.sh          # static camera TF publisher
├── launch/ur_moveit_real.launch.py
├── config/
│   ├── site.env.example          # copy and configure locally
│   ├── ur5e.site-example.yaml    # historical site data; not universal
│   └── camera_tf.site-example.json # historical site data; not universal
└── docs/                         # environment, provenance and licences
```

The juicer ONNX model is embedded in `CV_TO_ROBOT_5.py`; the orange `yolov8n.pt` file is separate. Training history, provenance and redistribution rights of the weights must be confirmed before publishing. See `docs/MODEL_AND_SOURCE_PROVENANCE.md` and retain third-party licence notices.

This lightweight template **does not include** the full course ROS source workspace, installed ROS/MoveIt packages, a Python environment, or per-robot configuration. Obtain the team's `4231SuppliedCode-main` source, including `4231_demo_packages/src/demo_moveit_ur`, `ros_ur_driver/src/Universal_Robots_ROS2_Driver`, any required `ws_moveit2/src` course modifications, and the source package manifests/configurations. The course README says the supplied UR driver and MoveIt sources have course-specific changes. The earlier team handoff/source snapshot must be supplied separately; copying only this README is insufficient. Recreate build/install directories locally rather than committing them. Confirm rights before redistributing third-party/course sources or model files.

## 1. Software and dependencies

The source computer has Ubuntu 22.04.5 LTS, ROS 2 Humble and Python 3.10.12. Its installed packages include MoveIt core and move_group 2.5.10, UR ROS driver 2.15.0, and RealSense ROS camera 4.58.4. Its Python environment reports:

| Component | Observed version |
|---|---:|
| NumPy | 1.26.4 |
| OpenCV (`opencv-python`) | 4.11.0.86 |
| `pyrealsense2` | 2.59.2.11152 |
| Ultralytics | 8.3.225 |
| ONNX Runtime | 1.23.2 |
| PyTorch / torchvision | 2.10.0+cu128 / 0.25.0+cu128 |

The application also requires `rclpy`, `tf2_ros`, `tf2_geometry_msgs`, ROS geometry/visualization messages, MoveIt messages, RViz, `ros2_control`, the UR driver, the RealSense SDK and their dependencies. The final application opens the D435 directly via `pyrealsense2`; the separate ROS RealSense driver is used for the optional live RViz camera viewer and must not simultaneously own the same camera.

**Fresh installation is not yet verified.** The original complete package installation commands and underlay build order were not found in the available records. In particular, a matching Python environment must be able to import both the vision libraries and ROS Python modules after sourcing ROS/workspace setup. The local venv has `include-system-site-packages = false`; merely copying `.venv` to another machine is not supported. Ask the team for the exact installation/lockfile and compatible PyTorch/CUDA choice. Do not infer that the versions above alone are a complete reproducible installer.

## 2. Build and source the course workspace

The following command was recorded in the source computer's colcon logs. It is a **partial historical build invocation**, not a verified clean-machine build recipe: its system dependencies, ROS/MoveIt/UR underlays and any course-specific patches must already be available. Obtain and follow the team's environment and build instructions first.

```bash
source /opt/ros/humble/setup.bash
cd /path/to/4231SuppliedCode-main
colcon build \
  --base-paths 4231_demo_packages/src ros_ur_driver/src/Universal_Robots_ROS2_Driver \
  --packages-select demo_moveit_ur ur_moveit_config \
  --build-base build_4231 --install-base install_4231 \
  --allow-overriding ur_moveit_config
source install_4231/local_setup.bash
```

On the source computer the workspace was sourced after `/opt/ros/humble/setup.bash`. The full ROS, MoveIt and Python dependency installation, overlay ordering and a clean rebuild still need confirmation by the team.

## 3. Configure this computer and robot

1. Copy the example once:

   ```bash
   cp config/site.env.example config/site.env
   ```

2. Edit `config/site.env` and set the actual ROS setup, workspace setup and vision Python executable, robot IP and ROS domain. The file is sourced as shell code, so use only trusted content. Values are local and are ignored by Git.
3. Supply the **specific robot's** kinematic calibration YAML and the **current camera mounting's** `tool0 → camera_color_optical_frame` TF JSON. Set `ROBOT_KINEMATICS_FILE` and `CAMERA_TF_FILE` to their paths. Do not assume the included historical site examples are suitable for another robot. Confirm their data, calibration status and TF frame names with the team.
4. Verify the model and environment. After sourcing the ROS and workspace files from your own `site.env`, use your configured Python executable to check imports:

   ```bash
   /path/to/vision-python -c 'import cv2, numpy, pyrealsense2, ultralytics, onnxruntime, rclpy, tf2_ros, tf2_geometry_msgs, moveit_msgs; print("Imports OK")'
   ```

   Replace the path with `VISION_PYTHON`. This checks imports only; it does not test the camera, robot, TF, planning or GPU.

The portable MoveIt launch copy is configured to use `ROBOT_KINEMATICS_FILE` for its robot description, as is the UR driver. The previous local MoveIt launch used default UR kinematics while the driver used a separate site YAML; a historical driver log also reported a robot calibration mismatch. The team reports that the setup was checked in the laboratory; this configuration does not itself prove that a YAML for another robot is correct. Do not modify or overwrite the original robot configuration.

## 4. Hardware preparation and one-command startup

Power on the UR5e, connect the robot Ethernet and D435 USB, and configure the computer and controller for the actual network. On the teach pendant load and run the site's `ros.urp` / External Control program. Confirm the intended camera, robot calibration, tool/TCP and planning scene. Close other programs using the D435 or already running a separate UR/MoveIt stack. Follow local robot operating procedures.

After the software and `config/site.env` have been configured:

```bash
bash ./start.sh
```

The launcher checks that the route to the configured robot uses a physical wired interface with carrier; its preflight does not support routes through VLANs, bridges or other virtual interfaces. It invokes the configurable backend, which starts the UR driver, scaled trajectory controller, MoveIt/RViz and static camera TF. It then checks the controller, MoveIt service/action, dashboard program state, reverse-connection log and TF before starting the existing application. It reports failure if readiness is unconfirmed. These are point-in-time checks, not verification of motion accuracy or continued connection.

In the orange window press **Q** to lock the target. In the juicer window press **Q** for the first alignment; the app then automatically acquires an overhead observation. **The app can command the physical robot.** Press **Ctrl+C** in the terminal to request shutdown of processes started by the launcher; this is not an emergency stop. Logs are stored under `~/.local/state/mtrn4231/full_system/`; the backend log points to its own `/tmp/ur5e_launch.*` files.

## Common startup problems

- **Missing file or import:** fix paths in `config/site.env`, install the required environment, and check the actual interpreter after sourcing ROS.
- **No wired route or RTDE connection:** verify cable, power, controller IP, subnet and selected route. Port reachability alone does not prove External Control is running.
- **Controller, MoveIt, robot program or reverse connection unconfirmed:** inspect the printed logs and ROS domain, and check the teach pendant. Dashboard access is required by this wrapper's read-only readiness check.
- **Camera unavailable:** verify that exactly one intended D435 is connected and no other program owns it.
- **Camera TF missing:** verify the configured TF JSON, frame tree and publisher; the launcher does not perform calibration.

For site-specific configuration and model provenance, see `docs/LOCAL_ENVIRONMENT.md` and `docs/MODEL_AND_SOURCE_PROVENANCE.md`.


