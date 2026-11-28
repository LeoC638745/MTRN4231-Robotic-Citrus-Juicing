# Items to confirm before use or publication

1. Krishna/team: exact clean-machine ROS Humble, UR driver, MoveIt, ros2_control and course underlay/overlay installation/build order, system dependency and patch versions; a tested reproducible Python installation/lockfile including PyTorch/CUDA and ROS imports.
2. Leo/team: provenance, training dataset and licences of the orange and embedded juicer models; publication and course-source permissions.
3. Operator: actual robot IP, network/External Control settings, robot-specific UR calibration checksum/YAML, current camera-to-tool TF and its correspondence to the field-tested mounting. Leo reports that camera calibration passed field testing; the exact measured records and which file was used still need documenting. The historical robot driver checksum mismatch must be resolved for the actual controller.
4. Team: physical tool/TCP, payload, workcell/obstacle collision model and correct MoveIt kinematics. Portable launch now passes the configured robot YAML to MoveIt as well as the driver; this source-level change needs laboratory verification.
5. Team: readiness and cleanup behavior of `start.sh`, dashboard availability, direct physical Ethernet routing, TF connectivity, real camera ownership, Q interactions, and full startup on the actual equipment. Static checks are not integration or motion tests.
6. Team: end-effector/Arduino/lid implementation and whether it is part of the actual workflow. The provided launcher starts the vision/robot stack; it does not add an independent lid/gripper controller.
