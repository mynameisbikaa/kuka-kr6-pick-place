[1. Quick start](01-quick-start.md) · [2. Control & calibration](02-control-and-calibration.md) · **3. Technical reference** · [4. Troubleshooting & history](04-troubleshooting-and-history.md)

# Technical reference

> **Changed since this page was written (10 Dec 2026):** the lift-test hold is now 1 s instead of 2 s, and `archive/` has 24 dated folders instead of 22. In this repository the old `.bak` files are in [`archive/in_tree_backups/`](../../archive/in_tree_backups).

Dec 8, 2026 · Bika

## 1. Project overview

The project is a robot assistant: on a voice command, a KUKA KR 6 R900-2 arm finds a tool on the table with its camera, picks it with a two-finger pneumatic gripper and moves it (hands it over or lays it out on a Mayo tray). Everything is controlled from one PC running Ubuntu with ROS 2 Jazzy; the workspace is `~/kuka_ws`.

![KUKA KR6 R900 with gripper and camera above the table with ArUco markers](images/robot-cell.jpg)

*Work cell: KR6 R900, pneumatic gripper with a camera on the flange, table with ArUco markers.*

| Part | What it is | Where it lives |
| --- | --- | --- |
| Robot | KUKA KR 6 R900-2 (AGILUS-2), KR C4 compact controller, SmartPAD pendant | IP `192.168.1.147` |
| PC | Ubuntu, ROS 2 Jazzy, GTX 1070 graphics card | IP `192.168.1.10` (USB-Ethernet adapter) |
| PC–robot link | EKI (Ethernet KRL Interface): port `54600` for commands, port `54601` for state | `ros_eki` program on the controller |
| Camera | Logitech C270 on the wrist, looks down from the park pose, 1280x960 mode | `/dev/v4l/by-id/usb-046d_0825_22A4D010-video-index0` |
| Gripper | Two-finger pneumatic, flange tilted 45°, max part size 15 mm | robot outputs `$OUT[1]` (port 2B, close) and `$OUT[2]` (port 2A, open) |
| Table | 12 ArUco markers with known coordinates; they convert pixels to millimetres | table in `camera_geometry.py` |
| Air | Puma WE225 compressor, 7 bar max | hose to the robot base |

How one command travels, from voice to motion:

1. **Voice.** `voice_command_node` (Vosk) or `voice_terminal_mock` (keyboard input) publishes the command to the `/voice_command` topic.
2. **Coordinator.** `pick_place_coordinator` parses the command and decides what to do: pick one part, lay out the tray, reset the tray.
3. **Vision.** `detect_node` (YOLO, tools) or `vision_node` (coloured cubes) returns the part's coordinates in millimetres in the robot base frame, its angle and the grip width.
4. **Motion.** `control_server` computes poses and inverse kinematics and asks MoveIt to plan a path.
5. **MoveIt.** Runs on fake hardware: plans and shows the path in RViz, but does not move the robot itself.
6. **Bridge.** `gripper_bridge` takes the last point of each plan and sends it to the robot over EKI as a PTP move, plus the gripper command.
7. **Robot.** The `ros_eki` program on the controller receives the packets, moves the arm and switches the valve.

An important consequence of step 6: the real arm receives only the **last point** of each plan and travels there its own way (PTP) at the bridge speed. The RViz view and the real robot are not synchronised.

## 2. Folder map

The working code lives only in `~/kuka_ws`. Other folders with similar names are old copies or data; editing code in them has no effect.

### Top level (`/home/bika`)

| Folder or file | What it is | Touch it? |
| --- | --- | --- |
| `~/kuka_ws` | **The working ROS 2 workspace.** All current code | yes, work here |
| `~/kuka_venv` | Python environment with Ultralytics (YOLO) for `detect_node` and the scripts in `data/` | do not delete |
| `~/yolo-env` | Python environment for training YOLO on the GPU (torch cu126) | do not delete |
| `~/kuka_dataset` | Datasets, logs and model training results | data |
| `~/kuka_backups` | Full archive of `src` from 27.10.2026 | backup |
| `~/kuka_ros2` | Clone of the previous intern's repository (git, from 08.10.2026). Contains `Operator's_Manual.md` | read only |
| `~/Desktop/Kuka Robotic` | Emil's original code copy (August–September 2026) and the video `Robotic Arm by Emil.mp4` | read only |
| `~/Desktop/Kuka Robotic (Copy)` | Duplicate of the previous folder | read only |
| `~/Desktop/kuka duplicate` | Another duplicate (05.11.2026) | read only |
| `~/Desktop/Команды каждая в своём.txt` | Launch command cheat sheet (cubes and suction cup era) | partly outdated |
| `~/Documents/Каждую команду запускайте.txt` | Launch command cheat sheet (more current) | replaced by tab 1, Quick start |
| `~/Downloads/*.pptx`, `*.pdf` | Weekly project presentations | reports |
| `~/log_*.txt`, `~/terminal 1.txt`, `~/pick_place_coordinator.py.current`, `~/mic_test.wav` | One-off logs and drafts from 21–22.10.2026 | not needed |

The three copies on the desktop take 3.4 GB each (each holds the same 3 GB video). The disk has 7.3 GB free out of 95 GB.

### Inside `~/kuka_ws`

| Folder | Contents |
| --- | --- |
| `src/` | Source code, 6 packages (below) |
| `build/`, `install/`, `log/` | Created by `colcon build`. Code runs from `install/`, not from `src/` |
| `archive/` | 22 folders `before_<what>_<date>`: copies of files before each change (tab 4, Backups) |
| `voice_venv/` | Python environment with Vosk and sounddevice for the voice node |
| `tray_scans/` | Frames from every tray layout: `<date_time>_raw.jpg` and `_yolo.jpg`. Look here first if the tray was laid out wrong |
| `tray_state.json` | What is already on the tray. Cleared by the `tray_reset` command |
| `runs/` | Stray YOLO run results from 05.11.2026 |
| empty files `0`, `0]`, `0.6`, `46.5` | Junk from terminal typos, safe to delete |

### Packages in `~/kuka_ws/src`

| Package | Purpose |
| --- | --- |
| `kuka_ros2_demo` | **Main package**: vision, voice, coordinator, motion server, constants, tray layout |
| `kuka_eki_bridge` | Bridge between MoveIt and the robot: `gripper_bridge.py` (in use) and `kuka_eki_controller_node.py` (old approach) |
| `kuka_eki` | EKI client library and the robot program sources in `kuka_eki/krl/` |
| `kuka_robot_descriptions` | KUKA robot models and the MoveIt configuration (`kuka_kr_moveit_config`) |
| `surgical_msgs` | Service definitions: `DetectObject`, `DetectObjectYolo`, `DetectAllYolo`, `TaskPickPlace` |
| `kuka_vacuum_gripper` | URDF of the old suction gripper. Not used now |

### Inside `~/kuka_ws/src/kuka_ros2_demo`

| Folder | Contents |
| --- | --- |
| `kuka_ros2_demo/` | Node code (section 3) and the Vosk model `vosk-model-small-en-us/` |
| `data/` | YOLO weights (`*.pt`), calibrations (`aruco_homography*.npy`, `c270_calibration_*.yaml`), utility scripts, test results |
| `training/` | Frame capture and auto-labelling, training (`capture_autolabel.py`, `capture_tools7_hd.sh`, `train.py`, `README.md`) |
| `launch/` | `interactive_demo.launch.py` (voice), `demo.launch.py` (old combined launch) |
| `config/` | `pilz_industrial_motion_planner_planning.yaml` |
| `test/` | Tests; `test_surgical_control_server_bounds.py` is broken (the file it checks is missing) |
| `setup.py` | List of executable nodes. A new node must be added here |

## 3. Names: nodes, files, topics, models

The launch command name and the file name do not always match: for example, `detect_node` is the file `vision_detect_node.py`. The mapping is set in each package's `setup.py`.

### Nodes in use now

| Command (executable) | File | Package | What it does |
| --- | --- | --- | --- |
| `gripper_bridge` | `gripper_bridge.py` | `kuka_eki_bridge` | Connects to the robot over EKI, sends the plan's end point and gripper commands. Keys in its window: `1`/`o` on, `0`/`c` off, space toggles |
| `detect_node` | `vision_detect_node.py` | `kuka_ros2_demo` | Camera + YOLO: tools and hardware parts, grasp point and angle |
| `vision_node` | `vision_node.py` | `kuka_ros2_demo` | Camera + colour (HSV): red, blue, green, yellow cubes. Runs at 640x480 |
| `control_server` | `control_server.py` | `kuka_ros2_demo` | Motion server: poses, IK, the pick, lift, hand-over and to-tray sequences |
| `pick_place_coordinator` | `pick_place_coordinator.py` | `kuka_ros2_demo` | Receives commands, calls vision and the motion server, keeps the queue |
| `voice_command_node` | `voice_command_node.py` | `kuka_ros2_demo` | Voice via Vosk; the vocabulary comes from `hardware_database.py` |
| `voice_terminal_mock` | `voice_terminal_mock.py` | `kuka_ros2_demo` | Terminal menu instead of voice |

### Library files (not run on their own)

| File | What to change in it |
| --- | --- |
| `pick_place_constants.py` | All poses and mode switches: `PARK_*`, `PICK_Z_M`, `HANDOFF_*`, `POINT_ONLY_MODE`, `LIFT_TEST_MODE`, `TRAY_DRY_RUN`, speeds, gripper sizes |
| `tray_layout.py` | Mayo tray: tray corners, `MAYO_ORDER`, gaps, margins, drop height |
| `camera_geometry.py` | Camera parameters, the marker table `MARKER_POINTS_MM`, the offset `MARKER_SHIFT_MM` |
| `hardware_database.py` | List of colours and part classes. A new class added here appears at once in the menu and in the voice vocabulary |

### Old nodes from the previous intern (not part of the current launch)

| Command | File | What it was |
| --- | --- | --- |
| `kuka_eki_controller` | `kuka_eki_controller_node.py` | Previous bridge to the robot (together with `eki_moveit_planning.launch.py`) |
| `voice_ai_node` | `voice_ai_node.py` | Old voice (free dictation). Replaced by `voice_command_node` |
| — | `voice_whisper.py` | Voice trial with Whisper |
| `voice_bridge_node` | `voice_bridge.py` | Voice control of a 3x3 grid of points |
| `bridge_node` | `bridge_node.py` | Early MoveIt → EKI bridge without gripper |
| `surgical_pick_place` | `surgical_pick_place.py` | Suction cup demo, one part, simulation only |
| `multi_instrument_pick_place` | `multi_instrument_pick_place.py` | Suction cup demo, several tools, simulation only |
| `grid_node` | `grid_coordinator.py` | Grid pick-and-place without a camera |
| `axis_node` | `axis_sweep.py` | Visits the 12 markers in MoveIt to check reachability |
| `recorder` | `recorder.py` | Records episodes for Octo/RLDS training |
| `benchmark_logger` | `benchmark_logger.py` | Auto-log of 50 runs: time, tracking error |
| — | `vision_logic_mock.py`, `vision.py` | Vision stub and an early version of detection |

### Topics and services

| Name | Type | Writer → reader |
| --- | --- | --- |
| `/voice_command` | topic `std_msgs/String` | voice or menu → coordinator |
| `/detect_object` | service `DetectObject` | coordinator → `vision_node` (cubes) |
| `/detect_object_yolo` | service `DetectObjectYolo` | coordinator → `detect_node` (one part) |
| `/detect_all_yolo` | service `DetectAllYolo` | coordinator → `detect_node` (everything on the table, for the tray) |
| `/execute_task` | service `TaskPickPlace` | coordinator → `control_server` |
| `/compute_ik`, `/move_action` | MoveIt service and action | `control_server` → MoveIt |
| `/display_planned_path` | MoveIt topic | MoveIt → `gripper_bridge` |
| `/gripper_cmd` | topic `std_msgs/Int8` (1 = on, 0 = off) | `control_server` → `gripper_bridge` |
| `/camera/image_raw` | topic `sensor_msgs/Image` | `vision_node` → any viewer |

### YOLO models in `data/`

| File | Classes | When used |
| --- | --- | --- |
| `tools7_hd_v1.pt` | scissors, pen, needle\_file, modeling\_tool, hex\_key, tweezers, spatula | main model, 1280x960 mode (default) |
| `tools7_v1.pt` | the same 7 | 640x480 mode and fallback |
| `best_v2.pt` | black\_screw, golden\_screw, hinge, washer (+ clamp, marker) | hardware parts; always loaded |
| `scissors_pen.pt` | scissors, pen | fallback if `tools7_v1.pt` is removed |
| `yoloe_scissors.pt` | scissors (zero-shot) | oldest fallback |

All tool models are **YOLO11s-seg** (Ultralytics 8.4). The name breaks down like this:

- **11**: the YOLO11 generation.
- **s**: the small size, second of five (n, s, m, l, x). The nano size was too weak on small, shiny parts.
- **seg**: segmentation. The model returns the exact outline of each part, not only a box. `detect_node` picks the grasp point and angle from that outline, so the seg version is required.

The base weights `~/kuka_dataset/yolo11s-seg.pt` were pre-trained on COCO (they already know edges and shapes) and fine-tuned on our parts. `tools7_v1.pt` was trained from that base at 640 px. `tools7_hd_v1.pt` was then fine-tuned from `tools7_v1` at 1280 px, 80 epochs (`~/kuka_dataset/train_tools7_hd.sh`).

### Naming rule for copies

- `~/kuka_ws/archive/before_<what changed>_<year-month-day>/` holds the files as they were **before** the change.
- A file with a suffix inside the folder, e.g. `tray_layout_gap20.py`, is an intermediate version with that value.
- `*.bak`, `*.backup`, `*.bak_before_*` next to the code are old October–November copies made before the `archive` folder existed.

## 4. Environment and build

The machine has four different Pythons, and each node works only in its own. Running with the wrong Python gives `No module named ...`.

| Python | Path | What it has | What to run with it |
| --- | --- | --- | --- |
| System + ROS 2 Jazzy | `/usr/bin/python3` | rclpy, MoveIt, OpenCV | `gripper_bridge`, `control_server`, `pick_place_coordinator`, `vision_node`, `voice_terminal_mock`, `data/updated_aruco.py`, `data/marker_touch_test.py` |
| kuka\_venv | `~/kuka_venv/bin/python` | Ultralytics 8.4, torch (CPU only) | `detect_node`, `data/calibrate_camera.py`, `data/park_camera_preview.py` |
| voice\_venv | `~/kuka_ws/voice_venv/bin/python` | Vosk, sounddevice | `voice_command_node` (the launch file selects it) |
| yolo-env | `~/yolo-env/bin/python` | torch 2.14.1+cu126, works with the GTX 1070 | training and dataset capture in `training/` |

### In every new terminal

```bash
source ~/kuka_ws/install/setup.bash
```

The line `source /opt/ros/jazzy/setup.bash` is already in `~/.bashrc`; no need to type it.

### Build after any code change

The `kuka_ros2_demo` package is installed by copying, not by symlinks. An edit in `src/` has no effect until you build.

```bash
cd ~/kuka_ws
colcon build --packages-select kuka_ros2_demo
```

After the build, restart the nodes whose code changed. To build everything (rarely needed, e.g. after changing `surgical_msgs`):

```bash
cd ~/kuka_ws
colcon build
```

| What changed | What to rebuild | What to restart |
| --- | --- | --- |
| `pick_place_constants.py` | `kuka_ros2_demo` | `control_server`, `pick_place_coordinator` |
| `tray_layout.py` | `kuka_ros2_demo` | `pick_place_coordinator`, `control_server` |
| `vision_detect_node.py`, `camera_geometry.py`, files in `data/` | `kuka_ros2_demo` | `detect_node` |
| `voice_command_node.py`, `hardware_database.py` | `kuka_ros2_demo` | the voice node, the coordinator |
| `gripper_bridge.py` | `kuka_eki_bridge` | `gripper_bridge` |
| `surgical_msgs/srv/*.srv` | everything (`colcon build`) | all nodes |
| `kr6_r900_2_joint_limits.yaml` (MoveIt) | not needed, the file is symlinked | MoveIt and `control_server` |

Do not leave a copy of `package.xml` in `archive/` without a `COLCON_IGNORE` file next to it: otherwise `colcon` finds a second package with the same name and the build breaks.

## 5. Demos and modes

The project has eight working demos and six outdated ones. The working demos all use the same set of terminals from tab 1, Quick start; they differ in three switches in `pick_place_constants.py` and in the command you send.

![Tools laid out on the table between ArUco markers](images/tools-on-table.jpg)

*Tools on the work table between the markers: scissors, tweezers, needle files, hex keys, modelling tools, spatula.*

![Tools in a row on a green cutting mat](images/tools-on-mat.jpg)

*The tool set on the mat next to the table.*

### Mode switches (as of 08.12.2026)

| Switch | Now | What it does when `True` |
| --- | --- | --- |
| `POINT_ONLY_MODE` | `False` | The arm only hovers above the part and returns, it picks nothing |
| `LIFT_TEST_MODE` | `True` | The arm picks the part, lifts it, holds 2 s and puts it back in the same place. With `False` it carries it to the hand-over point |
| `TRAY_DRY_RUN` | `False` | Tray layout without gripping: the arm runs the route but does not pick parts |

After changing a switch: build `kuka_ros2_demo` and restart `control_server` and `pick_place_coordinator`.

### Working demos

| # | Demo | What happens | Conditions | How to run | Status |
| --- | --- | --- | --- | --- | --- |
| 1 | Point at a part (point-only) | park → above the part at 25 cm → park. The gripper turns along the part | `POINT_ONLY_MODE = True` | part name in the menu or by voice | tested on the robot 02.12 |
| 2 | Lift test | pick → lift 25 cm → 2 s → put back → park | `POINT_ONLY_MODE = False`, `LIFT_TEST_MODE = True` (current) | part name | works, current mode |
| 3 | Hand-over (handoff) | pick → carry to the next table at X 127.66, Y −570.58 → release → park | `LIFT_TEST_MODE = False` | part name | worked with scissors 02.12 |
| 4 | Mayo tray | The camera finds all tools, the arm lays them on the tray left to right: modeling\_tool, tweezers, scissors, needle\_file, hex\_key, spatula. The pen is skipped. Gap 13 mm | `TRAY_DRY_RUN = False`; tray empty | `tray` command (below) | 4 real runs 08.12, up to 9 parts; latest changes not tested on the robot |
| 5 | Tray dry run | The same, without gripping | `TRAY_DRY_RUN = True` | `tray` command | tested 04.12 |
| 6 | Coloured cubes | Pick a cube by colour | `vision_node` instead of `detect_node` in terminal 3 | `red`, `blue`, `green`, `yellow` | worked with the suction cup (October); not tested with the new gripper |
| 7 | Manual gripper | Open and close the gripper from the keyboard | terminal 2 only | keys `1`, `0`, space | works |
| 8 | Marker test | The arm hovers with its fingers 10 mm above a marker and waits for Enter; the miss is measured with a ruler | terminals 1 and 2; `control_server` does not run the task | commands below | works |

### Demo videos

Three recordings with the real arm: picking tools from the table and laying them out on the mat.

[▶ Video: The arm picks tools from the table with markers, 42 s](../videos/pick-from-table.mp4)

*Picking tools from the table, 42 s (7 December).*

[▶ Video: The arm carries tools from the table to the mat, 53 s](../videos/table-to-mat.mp4)

*Carrying tools from the table to the mat, 53 s (7 December).*

[▶ Video: Laying tools out on the mat, 1 min 43 s](../videos/tray-layout.mp4)

*Laying several tools out on the mat, 1 min 43 s (10 December).*

### Mayo tray rules

Tray rules built into `tray_layout.py`:

- handles towards the person (−Y side), working ends towards the robot;
- if everything does not fit: 2 parts of each class first, then the rest while space remains;
- left margin 10 mm, right margin 40 mm;
- the flange stays at least 49 mm above the tray, carrying height 284 mm;
- the coordinator refuses parts wider than 15 mm.

### Model training (`training/` folder)

1. Capture auto-labelled frames with the arm in park and the vision nodes stopped: `./capture_tools7_hd.sh 25` (all 7 classes) or `./capture_tools7_hd.sh 25 hex_key` (one class). Space takes a frame, `q` moves to the next class. Frames go to `~/kuka_dataset/tools7_hd`.
2. Train on the GPU: `~/kuka_dataset/train_tools7_hd.sh`; follow progress with `tail -f ~/kuka_dataset/train_tools7_hd.log`. The last run took about 4.5 h.
3. Result: `~/kuka_dataset/runs/<name>/weights/best.pt`. Copy the model into `data/` by hand, and only after testing it.

Details are in `training/README.md`.

### Outdated demos from the previous intern

The code is in the package and the commands exist, but they have not been tested with the current gripper and poses. Do not run them on the real robot without checking the coordinates in the code: they contain the old suction cup heights.

| Command | What it did |
| --- | --- |
| `ros2 run kuka_ros2_demo surgical_pick_place` | One part, suction cup, MoveIt simulation |
| `ros2 run kuka_ros2_demo multi_instrument_pick_place` | Several tools, suction cup, simulation |
| `ros2 run kuka_ros2_demo grid_node` | Grid pick-and-place without a camera |
| `ros2 run kuka_ros2_demo voice_bridge_node` | Voice 3x3 point grid |
| `ros2 run kuka_ros2_demo axis_node` | Visit the markers in MoveIt |
| `ros2 launch kuka_ros2_demo demo.launch.py` | Old one-command launch of everything (with `vision_node`) |

## 6. Robot programs, pneumatics and gripper

The project needs one program on the controller: `ros_eki`. It listens on the network, receives points and the gripper command from the PC and executes them. Until it is running, the PC cannot connect.

### Programs on the pendant

| Name on the pendant | What it is | When it is needed |
| --- | --- | --- |
| `ros_eki` | The working program: receives commands over EKI, moves the arm, switches the gripper valve | always, before starting the PC side |
| `ros_eki_orig` | Copy of `ros_eki` from before the gripper block edit (17.11.2026) | rollback only |
| `trialrun1` | The previous intern's program; its first part returns the arm to the home pose | in T1, if the arm is stuck in an awkward pose |

Sources in `~/kuka_ws/src/kuka_eki/kuka_eki/krl/`: `ros_eki.src`, `ros_eki_motion.xml` (port 54600), `ros_eki_state.xml` (port 54601). The PC version of `ros_eki.src` has no gripper lines; the current version exists only on the controller and cannot be read from the PC.

### Gripper block in `ros_eki.src` (on the controller)

Inside the main loop, before `ENDLOOP`:

```
IF gripper_cmd_tgt == 1 THEN
   $OUT[2] = FALSE
   $OUT[1] = TRUE
ELSE
   $OUT[1] = FALSE
   $OUT[2] = TRUE
ENDIF
```

This is the block agreed on 17.11.2026; what is actually stored in the controller now needs to be confirmed with a photo of the pendant screen (tab 4, Photos still worth taking).

### Pneumatics

| Command from the PC | Robot output | Port on the arm | Action |
| --- | --- | --- | --- |
| gripper = 1 (key `1`) | `$OUT[1]` on, `$OUT[2]` off | 2B | close |
| gripper = 0 (key `0`) | `$OUT[2]` on, `$OUT[1]` off | 2A | open |

- The valves are built into the arm: the wrist has three bistable valves (1A/1B, 2A/2B, 3A/3B). No external valve block is needed.
- The common exhaust port **R** comes from the factory closed with a hex plug. While it is closed, air from the inactive side cannot escape and the gripper sticks. Port R must have a silencer or an open fitting.
- Inlet pressure no higher than 7 bar.
- Output `$OUT[1]` cannot be switched from the pendant while `ros_eki` is running: the program overwrites it every cycle.

![Pneumatic panel on the arm: labels X41, AIR2, 1A, 1B, R, X94 and two hoses](images/arm-pneumatic-panel.jpg)

*Pneumatic panel on the arm: labels X41, AIR2, 1A, 1B, R, X94; two clear hoses go to the gripper.*

![Robot base: orange hose in the AIR 1 port](images/robot-base-air.jpg)

*Robot base: air is connected to port AIR 1 (0.7 MPa max). Next to it: AIR 2, PURGE, X30–X32, XP7.1, XP8.1.*

### Gripper dimensions built into the code

| Parameter | Value | Constant |
| --- | --- | --- |
| Finger opening | 15 mm | `GRIPPER_OPEN_MM`, `GRIPPER_MAX_OPEN_MM` |
| Finger width | 10 mm | `GRIPPER_FINGER_WIDTH_MM` |
| Fingertip offset from the flange axis | 13.19 mm in X, 4.01 mm in Y | `GRIPPER_TIP_OFFSET_XY_M` |
| Flange height at the moment of gripping | 145.22 mm | `PICK_Z_M` |
| Finger closing axis | `y` | `GRIPPER_JAW_AXIS` |

After any rework of the gripper, re-measure these numbers by touching the markers and check them with the marker test (tab 2, Camera calibration, part D).

### Reference poses

| Pose | X, Y, Z (mm) | A, B, C (°) | Where it is stored |
| --- | --- | --- | --- |
| Park (camera looks at the table) | 255.79, −37.32, 1043.96 | −179.64, 43.74, 179.46 | `PARK_*`, `PARK_JOINTS_DEG` |
| Park in axes A1…A6 | 11.26, −108.45, 70.61, −8.58, 84.83, 9.25 | — | `PARK_JOINTS_DEG` |
| Hand-over point | 127.66, −570.58, 58.14 | −179.61, 43.73, 179.49 | `HANDOFF_X/Y/Z_M` |
| Tray corners (flange) | 1: −86.96, −438.13 · 2: −86.96, −687.66 · 3: 314.07, −687.69 · 4: 314.07, −425.84; Z ≈ 64 | A = 88.7 | `TRAY_FLANGE_CORNERS_MM` |

All poses are taken in the Tool0 / Base0 frame. Park can be read directly from the controller via state port 54601.

### Network

| Device | Address |
| --- | --- |
| Robot controller | `192.168.1.147` |
| PC (USB-Ethernet adapter) | `192.168.1.10` |
| Command port | `54600` |
| State port | `54601` |

![USB-Ethernet adapter with the orange network cable to the robot](images/usb-ethernet-adapter.jpg)

*USB-Ethernet adapter on the PC: the orange cable goes to the robot cabinet (192.168.1.147).*

![Rear panel of the KR C4 controller with labelled connectors](images/controller-rear-panel.jpg)

*Controller rear panel: X11, X19 (pendant cable), X65, X69, X55, X21, X20 and Q1. The orange network cable on the right, by Q1, goes to the PC.*

![X19 connector close up, pendant plug disconnected](images/controller-x19-pendant-plug.jpg)

*SmartPAD pendant cable plug, pulled out of connector X19.*

Connection check: `ping 192.168.1.147`. Do not connect to port 54600 "just to test" (e.g. with `nc` or `telnet`): after an empty connection `ros_eki` stops listening and has to be restarted.
