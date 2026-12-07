Camera and ArUco handoff
Prepared: 2026-12-07

FILES
camera_intrinsics.yaml: exact copy of the existing local camera calibration.
aruco_config.yaml: portable dictionary and real printed marker size from the course.
This is a plain YAML settings file, not a ROS 2 node-parameter wrapper.

CAMERA
Calibration source: Assignment03/FOR26/ros_ws/src/aruco_localization/config/camera_intrinsics.yaml
Calibrated image size: 640 x 480.
Reuse for the calibrated physical camera with matching resolution and lens/focus settings.
The file alone does not establish which physical camera was calibrated.
ROBOT_SETUP.md separately records the wrist camera as /dev/video0 at 640 x 480, 30 FPS.
The device path can change between computers. Camera mounting transforms are not included.
square_size_m: 0.025 in the calibration file is the checkerboard square size, NOT the ArUco size.

ARUCO
Dictionary: DICT_4X4_50 (4 x 4 internal cells, IDs 0 through 49).
Real course marker black-square side length: 0.2065 m (206.5 mm).
Measure the black square, excluding the surrounding white paper margin.
The classroom map lists IDs 1, 2, 4, 7, 8. The individual reused tag ID has not been confirmed.
No classroom marker positions are included: they depend on the new experiment layout.
The course detector defaults to 0.15 m; explicitly supply 0.2065 m for the real course tags.

COURSE SOURCES
Repository branch: assignment4
Verified commit: f786020a06ef35cf8835b8b7a5a97b3743064612
Description:
https://github.com/lair-research-nyu/FOR26/blob/f786020a06ef35cf8835b8b7a5a97b3743064612/Assignment4/Detection/02_aruco_detector.md
Configuration:
https://github.com/lair-research-nyu/FOR26/blob/f786020a06ef35cf8835b8b7a5a97b3743064612/ros_ws/src/aruco_localization/config/classroom_map.yaml

Original project files were left unchanged.
