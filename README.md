# Vision-Guided Robotic Citrus Juicing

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

**Success criterion:** A successful run detects and picks up an orange, detects the juicer, and lowers the robot to the planned approach position above the juicer. Powered juicing and automatic fruit ejection are not part of this criterion.

The integration script combines orange detection, 3D point estimation, coordinate transforms and Cartesian motion planning. It detects the juicer and uses a second visual observation before a final approach.

**Full-cycle video:** [Watch the robot demonstration](https://youtu.be/i8a6A-0frZ4?si=fJ6Wxd2YIolEgO0O)

## System architecture

The diagrams below were prepared from the supplied source and launch configuration. The team confirmed that they match the system used. They are explanatory diagrams rather than an automatically captured ROS graph.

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

The application accesses the camera directly with `pyrealsense2`; the D435 is therefore a hardware input in this diagram, not a separate ROS camera node for this workflow.

#### Main nodes and components

| Node or component | Function in this system |
|---|---|
| `/cartesian_orange_squeezer_demo` | The project application reads colour and depth, detects the orange and juicer, transforms target points to `base_link`, requests Cartesian paths and submits trajectories. It also publishes visualisation markers and planning-scene updates. |
| `/move_group` | MoveIt provides the Cartesian path service and trajectory execution action used by the application. It uses the configured robot model and planning scene. |
| UR driver and `/controller_manager` | Connect ROS 2 control to the UR5e and manage the robot controllers. On the configured real-robot launch, `scaled_joint_trajectory_controller` is selected for trajectory execution. |
| Joint-state broadcaster and robot-state publisher | Joint states and the robot model provide the moving robot-frame transforms used by MoveIt, RViz and TF lookups. |
| `/camera_tool_tf_provisional` | The configured static transform publisher supplies the measured `tool0 → camera_color_optical_frame` relationship. It reads the site-specific transform file; it does not perform calibration. |
| `/rviz2_moveit` | RViz displays the robot model, planning scene, target markers and published trajectory previews. |

The portable launcher starts these components and the application after its readiness checks. Node availability and names can vary with launch configuration; this table describes the supplied configuration, not a live node capture. MoveIt Servo is disabled by the supplied robot launcher. The application uses standard ROS 2 and MoveIt interface types rather than project-defined message types.

**Task data flow:** D435 colour and depth → orange or juicer detection → camera-frame 3D point → TF transform to `base_link` → Cartesian path request → trajectory execution. For the juicer, a second overhead observation updates the target between movement stages.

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
    LAUNCH[UR / MoveIt launcher]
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

`CV_TO_ROBOT_5.py` is the project integration script. The repository structure is documented below.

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

For the juicer, the script uses a compressed ONNX model embedded in the Python file and runs it with ONNX Runtime. The juicer model was trained using project photographs. The initial observation can fall back to a bounding-box centre when a tip is unavailable. After the horizontal move, the script attempts a fresh overhead detection with a valid tip and depth before planning a further approach. The HSV helper remains in the file, but the current juicer sequence uses the embedded model.

#### Juicer model training

The juicer model was trained using 79 photographs taken by the team. Each image was annotated with a bounding box around the juicer and a keypoint for the reamer tip. Training used Ultralytics YOLO11n Pose, initialized from COCO-pretrained YOLO11n detection weights (`yolo11n.pt`), to predict the box and tip keypoint. The juicer-specific model was trained by the team. See the [Ultralytics YOLO11 documentation](https://docs.ultralytics.com/models/yolo11/) for the model family.

The training photographs were taken by the team. The project uses the Ultralytics YOLO model family; applicable terms for software and weights should accompany any public distribution.

### Custom end effector

The custom end effector holds three inserted forks, secured to the 3D-printed CAD structure with super glue, as shown in the photograph below. The UR5e lowers the fork tips into an orange half so that the fruit can be picked up, transported and positioned over the juicer. The robot-mounted structure is available as the [final STL mesh](cad/end_effector/Final_end_effector.STL). The `CV_TO_ROBOT_5.py` script lowers the tool by 0.065 m during the pickup movement.

The design also includes a servo linked to a rod. The intended action is for the servo to move the central rod and push the orange off the forks into a bin after juicing. The servo-driven release did not operate by the end of the project; the demonstrated fruit pickup relied on the forks. The rod and servo mechanism were built, but automatic ejection remains future work.

**End-effector components**

| Component | Role and status |
|---|---|
| Three forks | Insert into the orange half so the robot can pick it up; the forks are secured to the printed structure with super glue. |
| 3D-printed structure | Supports the forks and the servo mechanism and connects the assembly to the robot. |
| Servo and central rod | Intended to push the orange off the forks after use. The release mechanism did not operate by the end of the project. |

![Photograph of the custom three-fork end effector](assets/end-effector-photo.jpg)

*The assembled end effector with the inserted forks and servo mechanism.*

The reference drawing below shows three orthographic views of the 3D-printed structure and overall dimensions derived from the supplied STL. The drawing assumes millimetres; the forks, servo and rod are shown in the assembly photograph above.

![End-effector engineering reference drawing](cad/end_effector/end_effector_engineering_reference.png)

[Download the end-effector engineering drawing (PDF)](cad/end_effector/end_effector_engineering_reference.pdf)

### Juicer assembly CAD

The team designed the CAD. The supplied juicer collection contains a [SolidWorks assembly](<cad/juicer/assembled_base%20file.SLDASM>), top and bottom SolidWorks parts, a servo horn part and two STEP files. The assembly and the parts are kept together in [`cad/juicer/`](cad/juicer/). These files document the juicer assembly; they do not establish the design or control of the robot-mounted end effector.

### System visualisation

The application publishes `DisplayTrajectory` and `Marker` messages for display in RViz. The launcher can start RViz with the UR and MoveIt setup. The image below shows the robot model and juicer in RViz.

![RViz view of the robot and juicer](assets/system-visualisation.png)

*RViz view showing the robot model, juicer and interactive markers.*

### Closed-loop operation

The system uses visual feedback to adapt to changes in the juicer position. It first detects the juicer and moves towards it, then takes a fresh overhead observation and updates the target before the final approach. If the juicer position changes, the system can detect it again and adjust the subsequent motion. The feedback is applied between motion stages rather than through continuous visual servoing.

## Installation and setup

The project computer uses Ubuntu 22.04.5 LTS, ROS 2 Humble and Python 3.10.12. Its installed packages include MoveIt 2.5.10 and UR driver 2.15.0; the vision environment includes NumPy 1.26.4, OpenCV 4.11.0.86, Ultralytics 8.3.225, pyrealsense2 2.59.2.11152 and ONNX Runtime 1.23.2. The juicer ONNX inference is configured for CPU. PyTorch and torchvision must also be compatible with the computer's Python and GPU setup.

1. Install ROS 2 Humble and the required UR, ros2_control and MoveIt packages appropriate to the workstation.
2. Install the RealSense SDK, connect the D435 and install the required Python dependencies in an environment compatible with ROS 2.
3. Obtain the project and course workspaces. Configure the robot calibration, network address, tool geometry and camera-to-tool transform for the equipment in use.
4. Build and source the ROS workspaces. The build command below requires the course source, ROS dependencies and MoveIt/UR underlays to be present.
5. Place the orange weights at the configured `model_path`. The juicer ONNX is embedded in the integration script.

### Example installation on Ubuntu 22.04

The commands below provide a starting point for a new Ubuntu workstation. The team ran the system on its laboratory workstation; this example has not been verified as a complete clean-machine installation. Course-specific source packages, calibration and the local ROS overlays are still required.

1. Install [ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html) using the official instructions. Once its apt repository is configured, install common build and robot packages:

```bash
sudo apt update
sudo apt install -y git python3-pip python3-venv python3-colcon-common-extensions \
  ros-humble-ur ros-humble-moveit ros-humble-ros2-control ros-humble-ros2-controllers
```

2. Clone this repository, create a Python environment that can access ROS system packages, and install the vision libraries:

```bash
git clone https://github.com/LeoC638745/MTRN4231-Robotic-Citrus-Juicing.git
cd MTRN4231-Robotic-Citrus-Juicing
python3 -m venv --system-site-packages portable_setup/.venv
portable_setup/.venv/bin/python -m pip install --upgrade pip
portable_setup/.venv/bin/python -m pip install 'numpy==1.26.4' 'opencv-python==4.11.0.86' \
  'ultralytics==8.3.225' 'pyrealsense2==2.59.2.11152' 'onnxruntime==1.23.2'
```

Follow the [PyTorch installation guide](https://pytorch.org/get-started/locally/) to select a PyTorch build appropriate for the workstation and GPU; pip may otherwise select a different build from the lab computer. Follow the [RealSense Linux installation instructions](https://github.com/realsenseai/librealsense/blob/master/doc/distribution_linux.md) for the camera's system setup and USB permissions. The application needs a graphical desktop for its OpenCV windows.

3. Obtain the course workspace and build/source it as described below. Copy `config/site.env.example` to `config/site.env`, set `VISION_PYTHON` to the environment above and provide the site's robot calibration and camera TF. The example configuration is not a universal calibration. Then source ROS and the course workspace and check the environment:

```bash
source /opt/ros/humble/setup.bash
# Source the actual course workspace setup before running this check.
portable_setup/.venv/bin/python -c 'import cv2, numpy, pyrealsense2, ultralytics, onnxruntime, rclpy, tf2_ros, tf2_geometry_msgs, moveit_msgs; print("Imports OK")'
```

An import check does not verify camera access, robot motion or calibration. See [portable setup instructions](portable_setup/README.md) for the recorded environment, configuration and troubleshooting.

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

This portable wrapper starts the UR driver, controller, MoveIt, RViz and camera TF, checks readiness, then starts `CV_TO_ROBOT_5.py` with the orange weights. The team reports that the system and this portable startup method were checked on the project laboratory setup. The supplied `launch/start_full_system.sh` is a workstation-specific launcher; its internal absolute paths must be adapted before using it elsewhere.

The script defaults to `execute_plan=true`; it can send trajectories to a connected robot. Planning-only mode can be requested using `execute_plan:=false`, but the code also publishes removal operations to the planning scene. In that mode, the overhead rescan is not performed, so a preview is not evidence of a full route or successful operation.

The operator confirms the orange in its camera window using **Q**. In the juicer window, **Q** requests an initial fresh detection; after the horizontal move the script attempts an automatic overhead rescan. Press **Ctrl+C** in the launcher terminal to request shutdown of the processes it started; this is not an emergency stop.

**Troubleshooting:** if the UR connection, MoveIt service or TF lookup is unavailable, check the configured network, controller state, workspace overlays and TF chain. A separate D435 viewer and the integration script can compete for camera access; check which process owns the device.

## Results and demonstration

The following are photographs of test interfaces supplied by the team. They illustrate an orange localisation display and a juicer target display.

| Orange observation | Juicer observation |
|---|---|
| ![Orange localisation display](assets/orange-observation.jpg) | ![Juicer localisation display](assets/juicer-observation.jpg) |

Using `CV_TO_ROBOT_5.py`, eight out of ten attempts (80%) succeeded. Success meant detecting and picking up the orange, detecting the juicer, and lowering the robot to the planned approach position above the juicer. The default target is 100 mm above the detected tip. In the two unsuccessful attempts, the team observed a pixel-level error when locating the juicer tip after the juicer had been moved. The error was not quantified for those two attempts. These trials did not include powered juicer rotation or servo-driven ejection. This task success rate is not a measurement of localisation accuracy or repeatability.

### Juicer detection on offline images

The juicer model was evaluated on 31 offline images processed to 640 × 480 pixels. In the reported evaluation, all 31 detection boxes achieved an intersection-over-union (IoU) of at least 0.75 against the annotated boxes, and the median tip error was 4.1 pixels. The test images were different from the training images. These are results on this image set; they are not a physical positioning accuracy, a robot task success rate, or a guarantee of performance under other conditions.

![Example juicer detection with green bounding box and red predicted tip](assets/juicer-v5-detection.png)

*Example result: the green box shows the detected juicer and the red cross shows the predicted tip.*


## Discussion and future work

### Engineering challenges and decisions

The initial approach used colour thresholds to locate the juicer. Changes in lighting altered its appearance and made colour-based detection unreliable, so the team trained a juicer detection and tip model using project photographs. In the team's observations, the model could still return a target when only part of the juicer was visible, provided a usable detection and depth measurement were available. The initial horizontal alignment can use an approximate box centre if the tip is unavailable; the later overhead scan requires a valid tip and rejects partial detections. This staged approach allows the system to update its planned movement when the juicer is moved, rather than relying on a fixed juicer location.

A project-management lesson was to establish and demonstrate a minimum viable system earlier. Limited lab access, time and experience made it difficult to integrate and demonstrate every intended function. The team had video evidence, but did not establish a minimum viable live demonstration early enough during lab sessions. An earlier end-to-end baseline, followed by incremental additions and testing, would have given the team more time to resolve integration problems.

### Future work

- Add a second camera to locate the orange and juicer before the task begins. Alternatively, use the existing wrist-mounted camera to scan the table in sections, so targets can be found over a wider area. Both approaches require calibration, coverage planning and validation.
- Complete and test the servo-driven rod so that the end effector can push the orange off the forks into a bin. Complete the juicer drive so it rotates after the orange is positioned above it. The mechanisms were built, but these functions were not operating by the end of the project.
- Improve the freshness check for orange detections and evaluate the effect of lighting, occlusion and depth quality on localisation.
- Verify the camera-to-tool calibration, tool geometry and collision scene for the active setup. More laboratory access would allow repeated integration tests and improvements to both the end effector and juicer.

## Contributors

| Member | Main area |
|---|---|
| Leo | Vision model development |
| Krishna | robot motion planning, some part of CAD design |
| Param | CAD design, electronics |

## Repository structure

```text
.
├── README.md                         Project documentation
├── assets/                           Photographs and visualisation images
├── cad/
│   ├── end_effector/                 Final end-effector STL
│   └── juicer/                       Juicer assembly, part and STEP files
├── launch/                           Workstation-specific launcher
└── portable_setup/
    ├── app/                          CV_TO_ROBOT_5.py application
    ├── config/                       Example site, robot and camera settings
    ├── docs/                         Environment, model and licence information
    ├── launch/                       UR and MoveIt launch configuration
    ├── models/                       Orange detection weights
    ├── scripts/                      Robot and camera startup scripts
    └── start.sh                      Portable startup wrapper
```

The `portable_setup` folder contains the project application and startup configuration. Update the example configuration for the robot, camera and workstation before use.

## References and acknowledgements

- Course-supplied project code and teaching materials: UNSW MTRN4231 Moodle course page.
- [ROS 2 documentation](https://docs.ros.org/en/humble/)
- [MoveIt documentation](https://moveit.picknik.ai/)
- [Universal Robots ROS 2 driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver)
- [Intel RealSense SDK](https://github.com/realsenseai/librealsense)
- [Ultralytics YOLO11 documentation](https://docs.ultralytics.com/models/yolo11/)
- [ONNX Runtime documentation](https://onnxruntime.ai/docs/)

### Acknowledgements

We thank Ryan for his guidance throughout the project. We thank the course for providing the robotic arm platform and Codex for its support throughout the project.

Software and model weights are subject to their applicable licences; the supplied setup includes the Ultralytics licence notice.


### Script permissions after download

From the repository root, run `chmod +x portable_setup/scripts/camera_tf.sh` before starting the system.







