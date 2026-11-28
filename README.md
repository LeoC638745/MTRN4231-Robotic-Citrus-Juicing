# Vision-Guided Robotic Citrus Juicing

> **Draft for team review.** This document describes the citrus juicing system, its operation and setup. Items marked remain open.

## Contents

1. [Project overview](#project-overview)
2. [System architecture](#system-architecture)
3. [Technical components](#technical-components)
4. [Installation and setup](#installation-and-setup)
5. [Running the system](#running-the-system)
6. [Results and demonstration](#results-and-demonstration)
7. [Discussion and future work](#discussion-and-future-work)
8. [Contributors](#contributors)
9. [Repository structure](#repository-structure)
10. [References and acknowledgements](#references-and-acknowledgements)

## Project overview

Small cafés preparing fresh juice during busy periods repeatedly pick up, position and press orange halves by hand. The customer need is a repeatable way to prepare small batches with less manual handling.

Our solution uses a wrist-mounted Intel RealSense D435 camera to locate the orange and juicer. A UR5e robot uses a custom fork to handle the fruit and position it for pressing, helping reduce repetitive work during service. The task application is `CV_TO_ROBOT_5.py`.

**Success criterion:** A successful run picks up the orange, places it onto the juicer and presses it. This criterion describes the intended outcome; it is not, by itself, evidence that a particular run completed successfully.

The integration script combines orange detection, 3D point estimation, coordinate transforms and Cartesian motion planning. It detects the juicer and uses a second visual observation before a final approach.

**Full-cycle video:** [Team to add an accessible video link showing the operation, visual feedback and real-time visualisation. The course suggests approximately 10–30 seconds.]

## System architecture

The diagrams below were prepared from the supplied source and launch configuration. Leo confirmed that they match the system used by the team. They are explanatory diagrams rather than an automatically captured ROS graph.

### ROS interfaces and data flow

```mermaid
flowchart LR
  D435[RealSense D435] -->|Direct colour and depth SDK| APP[cartesian_orange_squeezer_demo]
  TF[TF tree: robot state and camera transform] -->|TF lookup| APP
  APP -->|GetCartesianPath service| MG[MoveIt move_group]
  APP -->|ExecuteTrajectory action| MG
  MG -->|Configured trajectory execution| CTRL[UR controller and robot driver]
  CTRL --> UR[UR5e]
  UR -->|Joint and robot state| TF
  APP -->|DisplayTrajectory and Marker| RVIZ[RViz]
  APP -->|CollisionObject and AttachedCollisionObject| SCENE[MoveIt planning scene]
```

The application accesses the camera with `pyrealsense2`; the final script does not publish the older detector's `/orange_follow/detections` topic.

| Interface | Type | Role |
|---|---|---|
| `/compute_cartesian_path` | `moveit_msgs/srv/GetCartesianPath` | Request a Cartesian path |
| `/execute_trajectory` | `moveit_msgs/action/ExecuteTrajectory` | Submit a planned trajectory to MoveIt |
| `/display_planned_path` | `moveit_msgs/msg/DisplayTrajectory` | Publish trajectory previews |
| `/visualization_marker` | `visualization_msgs/msg/Marker` | Show target markers |
| `/collision_object` and `/attached_collision_object` | MoveIt collision messages | Modify the planning scene |

### Package and module structure

```mermaid
flowchart TB
  subgraph Project[Project-specific application and configuration]
    APP[CV_TO_ROBOT_5.py]
    WEIGHTS[Orange YOLO weights]
    EMBED[Embedded juicer ONNX model]
    TF_CFG[Camera-to-tool TF configuration]
    LAUNCH[Archived UR / MoveIt launcher]
    APP --- WEIGHTS
    APP --- EMBED
    LAUNCH --- TF_CFG
  end
  subgraph Dependencies[ROS and robot dependencies]
    DRIVER[UR ROS 2 driver and ros2_control]
    MOVEIT[MoveIt configuration and move_group]
    ROS[ROS 2 Humble and tf2]
    RVIZ[RViz 2]
  end
  LAUNCH --> DRIVER
  LAUNCH --> MOVEIT
  APP --> ROS
  APP --> MOVEIT
  MOVEIT --> DRIVER
  APP --> RVIZ
```

`CV_TO_ROBOT_5.py` is a standalone integration script in the supplied snapshot. Archived course and third-party workspaces contain additional packages. The submitted repository tree is documented separately below.

### Operation and staged visual feedback

```mermaid
stateDiagram-v2
  [*] --> ObserveOrange
  ObserveOrange --> LockOrange: User confirms target
  LockOrange --> ApproachOrange: Transform and plan
  ApproachOrange --> LowerTool: Approach succeeds
  LowerTool --> Intermediate: Lower tool by 0.065 m
  Intermediate --> ObserveJuicer: Move succeeds
  ObserveJuicer --> AlignHorizontally: User confirms valid target
  AlignHorizontally --> RescanAbove: Execution succeeds
  RescanAbove --> FinalApproach: Fresh valid tip and depth
  ObserveOrange --> Stop: No usable target / error
  ObserveJuicer --> Stop: Timeout / invalid observation
  RescanAbove --> Stop: Timeout / invalid observation
  FinalApproach --> [*]
  Stop --> [*]
```

This state representation shows the scripted sequence. The second juicer observation updates the subsequent target; feedback is applied between motion stages.

## Technical components

### Computer vision

The D435 supplies colour and depth frames. For the orange, the integration script loads a YOLO model (`yolov8n.pt` by default), detects class 49 and estimates depth near the centre of the detection box. It deprojects the pixel and depth into an approximate camera-frame 3D surface point; this is not necessarily the fruit's geometric centre. TF is then queried to express the point in `base_link`.

For the juicer, the script uses a compressed ONNX model embedded in the Python file and runs it with ONNX Runtime. Leo reports training the juicer model. The initial observation can fall back to a bounding-box centre when a tip is unavailable. After the horizontal move, the script attempts a fresh overhead detection with a valid tip and depth before planning a further approach. The HSV helper remains in the file, but the current juicer sequence uses the embedded model.

#### Juicer model training

Leo trained the juicer model using 79 photographs he took himself. Each image was annotated with a bounding box around the juicer and a keypoint for the reamer tip. Training used Ultralytics YOLO11n Pose, initialized from COCO-pretrained YOLO11n detection weights (`yolo11n.pt`), to predict the box and tip keypoint. The juicer-specific model was trained by the team. See the [Ultralytics YOLO11 documentation](https://docs.ultralytics.com/models/yolo11/) for the model family.

The training photographs were taken by Leo. The project uses the Ultralytics YOLO model family; applicable terms for software and weights should accompany any public distribution.

### Custom end effector

The sequence includes a 0.065 m lower movement labelled as moving forks into the orange. The supplied integration script does not contain an explicit gripper open/close command. **[Param to provide the final CAD files, engineering drawings, manufacturing and assembly details, photos, tool dimensions, and whether the end effector is passive or independently actuated. Confirm how it integrates with ROS and whether it was tested.]**

### Juicer assembly CAD

Param and Krishna designed the CAD. The supplied juicer collection contains a [SolidWorks assembly](<cad/juicer/assembled_base%20file.SLDASM>), top and bottom SolidWorks parts, a servo horn part and two STEP files. The assembly and the parts are kept together in [`cad/juicer/`](cad/juicer/). These files document the juicer assembly; they do not establish the design or control of the robot-mounted end effector. **[Team to confirm the CAD revision, part relationships, actuation method and drawing details. Open the assembly with all referenced parts to verify that the references resolve.]**

### System visualisation

The application publishes `DisplayTrajectory` and `Marker` messages that can be displayed in RViz. The archived launcher can start RViz with the UR and MoveIt setup. **[Team to confirm that the final live RViz view displays the robot, end effector and object interaction during the real operation; provide a screenshot or video.]**

### Closed-loop operation

The system uses visual feedback to adapt to changes in the juicer position. It first detects the juicer and moves towards it, then takes a fresh overhead observation and updates the target before the final approach. If the juicer position changes, the system can detect it again and adjust the subsequent motion. The feedback is applied between motion stages rather than through continuous visual servoing.

## Installation and setup

The project computer uses Ubuntu 22.04.5 LTS, ROS 2 Humble and Python 3.10.12. Its installed packages include MoveIt 2.5.10 and UR driver 2.15.0; the vision environment includes NumPy 1.26.4, OpenCV 4.11.0.86, Ultralytics 8.3.225, pyrealsense2 2.59.2.11152 and ONNX Runtime 1.23.2. The juicer ONNX inference is configured for CPU. PyTorch and torchvision must also be compatible with the computer's Python and GPU setup.

1. Install ROS 2 Humble and the required UR, ros2_control and MoveIt packages appropriate to the workstation.
2. Install the RealSense SDK, connect the D435 and install the required Python dependencies in an environment compatible with ROS 2.
3. Obtain the project and course workspaces. Configure the robot calibration, network address, tool geometry and camera-to-tool transform for the equipment in use.
4. Build and source the ROS workspaces. The build command below requires the course source, ROS dependencies and MoveIt/UR underlays to be present.
5. Place the orange weights at the configured `model_path`. The juicer ONNX is embedded in the integration script.

The course workspace can be built with the following command after installing the ROS dependencies and sourcing the appropriate underlays. Replace the path with the actual source directory:

```bash
source /opt/ros/humble/setup.bash
cd /path/to/4231SuppliedCode-main
colcon build --base-paths 4231_demo_packages/src ros_ur_driver/src/Universal_Robots_ROS2_Driver \
  --packages-select demo_moveit_ur ur_moveit_config --build-base build_4231 \
  --install-base install_4231 --allow-overriding ur_moveit_config
source install_4231/local_setup.bash
```

Configure the vision Python environment with the libraries listed above, plus `rclpy`, `tf2_ros`, `tf2_geometry_msgs` and `moveit_msgs` accessible after sourcing ROS and the workspace. The course workspace, ROS packages, virtual environment and per-robot configuration are required in addition to the portable setup folder. The project workstation used PC Ethernet address `192.168.0.77/24`, robot address `192.168.0.100` and `ROS_DOMAIN_ID=87`; configure these for the actual network.

### Configure portable paths

From the `portable_setup` directory, copy the example configuration:

```bash
cd portable_setup
cp config/site.env.example config/site.env
```

Edit `config/site.env` to set `ROS_SETUP`, `ROS_WORKSPACE_SETUP`, `VISION_PYTHON`, `ROBOT_IP`, `ROS_DOMAIN_ID`, `ROBOT_KINEMATICS_FILE` and `CAMERA_TF_FILE`. `ORANGE_MODEL` can optionally override the bundled `models/yolov8n.pt`. The configuration is sourced as shell code: use a trusted file. Provide the robot-specific kinematics YAML and the current camera-to-tool TF; the included site examples are not universal. The portable MoveIt launch passes the configured robot kinematics file to both MoveIt and the driver, so the selected file must correspond to the physical robot.

## Running the system

Before starting, connect the robot Ethernet and D435, power on the UR5e, and select and run the program shown as **ROS** on the teach pendant. Confirm the appropriate network, tool/payload, camera-to-robot transform and planning scene, and follow the laboratory procedure. After installing dependencies and configuring `portable_setup/config/site.env`, start from the portable setup directory:

```bash
bash ./start.sh
```

This portable wrapper starts the UR driver, controller, MoveIt, RViz and camera TF, checks readiness, then starts `CV_TO_ROBOT_5.py` with the orange weights. The separately supplied `launch/start_full_system.sh` is the earlier workstation-specific launcher; its internal absolute paths must be adapted before using it elsewhere.

The script defaults to `execute_plan=true`; it can send trajectories to a connected robot. Planning-only mode can be requested using `execute_plan:=false`, but the code also publishes removal operations to the planning scene. In that mode, the overhead rescan is not performed, so a preview is not evidence of a full route or successful operation.

The operator confirms the orange in its camera window using **Q**. In the juicer window, **Q** requests an initial fresh detection; after the horizontal move the script attempts an automatic overhead rescan. Press **Ctrl+C** in the launcher terminal to request shutdown of the processes it started; this is not an emergency stop.

**Troubleshooting:** if the UR connection, MoveIt service or TF lookup is unavailable, check the configured network, controller state, workspace overlays and TF chain. The archived D435 viewer and the integration script can compete for camera access; verify which process owns the device.

## Results and demonstration

The following are photographs of test interfaces supplied by the team. They illustrate an orange localisation display and a juicer target display.

| Orange observation | Juicer observation |
|---|---|
| ![Orange localisation display](assets/orange-observation.jpg) | ![Juicer localisation display](assets/juicer-observation.jpg) |

Leo reported approximately eight successful attempts out of approximately ten (approximately 80%). Success means picking up the orange, placing it on the juicer and pressing it. This approximate success rate is not a measurement of localisation accuracy or repeatability.

### Juicer detection on offline images

The version-5 model was evaluated on 31 offline images processed to 640 × 480 pixels. In the reported evaluation, all 31 detection boxes achieved an intersection-over-union (IoU) of at least 0.75 against the annotated boxes, and the median tip error was 4.1 pixels. These are results on this image set; they are not a physical positioning accuracy, a robot task success rate, or a guarantee of performance under other conditions. The relationship of this set to the training images should be described alongside the evaluation protocol.

![Example juicer detection with green bounding box and red predicted tip](assets/juicer-v5-detection.png)

*Example result: the green box shows the detected juicer and the red cross shows the predicted tip.*

Review photographs for private or background information before making the repository public.

## Discussion and future work

- Colour and depth quality, occlusion, lighting and target selection can affect localisation. Evaluate different viewpoints and lighting systematically.
- The orange stage can retain a previously detected point when a later frame has no detection. Add and validate an explicit freshness condition before accepting a target.
- Camera-to-tool calibration and tool geometry directly affect positioning. Leo reports a successful on-site camera calibration, while the archived launcher references a TF file marked provisional. Link the on-site measurement record to the active TF and verify the relevant offsets.
- The script removes attached/world collision objects at startup. Validate an appropriate robot, tool, table and obstacle planning scene before physical motion. Collision avoidance is only as complete as that scene.
- Integrate and verify end-effector actuation if the final design needs it; demonstrate fruit retention and a complete task cycle.
- Improve setup documentation and assess partial-juicer detection using labelled real test images.

## Contributors

| Member | Main area |
|---|---|
| Leo | Vision model development |
| Krishna | CAD design, robot motion planning and integration of the CAD design and vision model into the motion-control code |
| Param | CAD design |

## Repository structure

**[Team to replace with the actual submitted repository tree.]** This documentation draft contains `assets/` for observation photos, `cad/juicer/` for the supplied juicer CAD, `launch/` for the workstation-specific wrapper, and `portable_setup/` for the configurable application, weights and startup files. The separate handoff snapshot contains `current_system/`, `models/`, course `workspace/`, `evidence/` and historical `legacy/` components. The archived historical detectors and lid controller are separate components.

## References and acknowledgements

- Course-supplied project code and teaching materials: UNSW MTRN4231 Moodle course page.
- [ROS 2 documentation](https://docs.ros.org/en/humble/)
- [MoveIt documentation](https://moveit.picknik.ai/)
- [Universal Robots ROS 2 driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver)
- [Intel RealSense SDK](https://github.com/realsenseai/librealsense)
- [Ultralytics YOLO11 documentation](https://docs.ultralytics.com/models/yolo11/)
- [ONNX Runtime documentation](https://onnxruntime.ai/docs/)

### Acknowledgements

We thank Ryan for his guidance throughout the project. We are grateful to Param and Krishna for their sustained work throughout the final week to modify and improve the end effector. We thank the course for providing the robotic arm platform, Leo for training the computer vision model, and Codex for its extensive support throughout the project.

Leo photographed the juicer training images and trained the juicer-specific model. Param and Krishna designed the CAD. Software and model weights are subject to their applicable licences; the supplied setup includes the Ultralytics licence notice.


### Script permissions after download

From the repository root, run `chmod +x portable_setup/scripts/camera_tf.sh` before starting the system.
