# What each file is for

**In use**: part of the current launch. **Tool**: run by hand for setup or tests. **Old**: not part of the current launch.

## `src/kuka_ros2_demo/kuka_ros2_demo/`: main code

| File | Status | Purpose |
|---|---|---|
| `pick_place_coordinator.py` | In use | Takes a command, asks the camera, sends the task to the robot. Runs the tray layout |
| `control_server.py` | In use | Motion: park, pick, lift, hand-over, tray |
| `vision_detect_node.py` | In use | YOLO: what the part is, where it lies, where and at what angle to grip it |
| `vision_node.py` | In use | Finds coloured cubes (640x480) |
| `camera_geometry.py` | In use | Camera parameters, markers, pixels to robot coordinates |
| `pick_place_constants.py` | In use | All poses, heights, speeds and modes |
| `tray_layout.py` | In use | Tray size, instrument order, slot planning |
| `hardware_database.py` | In use | The parts and colours the system knows |
| `voice_command_node.py` | In use | Offline speech recognition (Vosk) |
| `voice_terminal_mock.py` | In use | Terminal menu instead of voice |
| `vosk-model-small-en-us/` | In use | Ready-made English speech model |
| `recorder.py` | Tool | Records runs as training episodes |
| `benchmark_logger.py` | Tool | Logs times and results for a series of runs |
| `axis_sweep.py` | Tool | Checks which table points the arm can reach |
| `voice_ai_node.py` | Old | First voice node, replaced by `voice_command_node.py` |
| `voice_whisper.py` | Old | Voice through Whisper, replaced by `voice_command_node.py` |
| `voice_bridge.py` | Old | Voice control over a 9-point grid |
| `vision_logic_mock.py` | Old | Predecessor of `pick_place_coordinator.py` |
| `vision.py` | Old | Finds black objects with depth estimation |
| `grid_coordinator.py` | Old | Pick and place over a grid |
| `surgical_pick_place.py` | Old | First demo, one instrument |
| `multi_instrument_pick_place.py` | Old | First demo, several instruments |
| `bridge_node.py` | Old | Early MoveIt to EKI bridge |

## `src/kuka_ros2_demo/data/`: models, calibration, tests

| File | Status | Purpose |
|---|---|---|
| `*.pt` | | YOLO weights, see the [main README](../README.md#models) |
| `aruco_homography_1280x960.npy` | In use | Pixel to table calibration for YOLO, 1280x960 |
| `aruco_homography.npy` | In use | The same for 640x480 (`vision_node`) |
| `solve_homography_hd.py` | Tool | Recomputes the 1280x960 calibration |
| `updated_aruco.py` | Tool | Recomputes the 640x480 calibration |
| `updated_aruco_compat.py` | Tool | `updated_aruco.py` for another OpenCV version |
| `calibrate_camera.py` | Tool | Lens calibration with a chessboard |
| `chessboard_9x6_25mm_A4.pdf` | Tool | The chessboard to print |
| `calib_views_2026-12-02/` | | 30 chessboard photos used to calibrate the C270 |
| `c270_calibration_2026-12-02_133855.yaml` | | Result of that calibration |
| `marker_touch_test.py` | Tool | Accuracy test: the arm brings its fingertips to a marker or part |
| `marker_test_results_*`, `marker_turns_results_*`, `object_test_results_*` | | Accuracy test results, 26 Nov |
| `park_camera_preview.py` | Tool | Live camera view for choosing the park pose |
| `park_frame_*.png` | | Frames from the park pose, used for calibration |
| `frame*.png`, `aruco_debug.png`, `calib_log.txt` | Old | Frames and log of earlier calibrations |
| `vision_debug_frame_*`, `vision_debug_mask_*` | Old | Debug images from cube detection |
| `vision.py` | Old | Stand-alone cube detection without ROS |
| `test.py` | Old | YOLO camera test; the weights path is from the previous intern's PC |

## `src/kuka_ros2_demo/training/`: capture and training

| File | Status | Purpose |
|---|---|---|
| `capture_autolabel.py` | Tool | Captures photos and labels them by comparing with the empty table |
| `capture_tools7_hd.sh` | Tool | Captures all 7 classes in a row |
| `train.py` | Tool | Merges datasets and trains the model |
| `capture.py` | Old | Capture without labels |
| `autolabel.py` | Old | Draft labels from an older model |
| `README.md` | | Guide in Russian, written on 27 Oct for the first two classes |

The rest of the package: `launch/` starts the nodes, `config/` sets up the Pilz planner, `test/` holds the tests.

## `src/kuka_eki_bridge/`: link to the robot

| File | Status | Purpose |
|---|---|---|
| `gripper_bridge.py` | In use | Sends MoveIt motions and gripper commands to the controller |
| `kuka_eki_controller_node.py` | Old | The previous intern's bridge, with feedback from the robot |
| `launch/eki_moveit_planning.launch.py` | Old | MoveIt launch for that bridge |
| `bridge_node.py` | Old | First simple bridge |

## Other packages in `src/`

| Folder | Purpose |
|---|---|
| `surgical_msgs/` | Services between nodes: `DetectObject` (cubes), `DetectObjectYolo` (one part), `DetectAllYolo` (all parts, for the tray), `TaskPickPlace` (robot task) |
| `kuka_eki/` | Third-party library for the KR C4 link, with the controller files in `krl/` |
| `kuka_robot_descriptions/` | Third-party KUKA models and MoveIt setup. Our changes: `kr6_r900_2` by default, kinematics settings, A1 limit ±110° |
| `kuka_vacuum_gripper/` | 3D model of the old suction gripper |
