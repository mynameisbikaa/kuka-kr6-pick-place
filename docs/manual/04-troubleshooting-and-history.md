[1. Quick start](01-quick-start.md) · [2. Control & calibration](02-control-and-calibration.md) · [3. Technical reference](03-technical-reference.md) · **4. Troubleshooting & history**

# Troubleshooting and history

> In this repository the copies from `~/kuka_ws/archive/` are in [`archive/`](../../archive). Two newer folders, from 10 Dec 2026, are described there.

Most failures are the wrong Python, an unbuilt package or a stopped `ros_eki`. This page lists every case seen so far, what is still open, the backups, and the project's history.

## 1. Common problems

| Symptom | Cause | What to do |
| --- | --- | --- |
| The bridge does not print `EKI BRIDGE CONNECTED` | `ros_eki` is not running or there is no network | start `ros_eki` on the pendant; `ping 192.168.1.147`; check the USB-Ethernet adapter |
| The bridge prints `Broken pipe` | `ros_eki` stopped (enabling switch released, Stop, an error) | restart `ros_eki`, then restart terminal 2 |
| The arm moves in RViz but the real one stands still | the bridge was started without `dry_run:=false` | restart terminal 2 with the full command |
| The arm misses every part at once | MoveIt loaded a different robot model | find `Loading robot model` in the terminal 1 log; it must be `kr6_r900_2` |
| A miss of a few mm in one direction | the camera shifted on its mount or fewer than 6 markers are visible | uncover the markers, remove glare; check `Marker check` in the `detect_node` log; then tab 2, Camera calibration |
| `vision_node` prints `CAMERA HAS MOVED` in red | the camera moved | tab 2, Camera calibration, part B |
| `No module named ultralytics` | `detect_node` was started with the system Python | run it with `~/kuka_venv/bin/python` |
| `No module named vosk` | voice was started with the system Python | run it via `interactive_demo.launch.py` |
| A code edit has no effect | no build, or the node was not restarted | `colcon build --packages-select kuka_ros2_demo`, restart the node |
| `colcon` complains about two packages with the same name | `archive/` contains a copy of `package.xml` | put an empty `COLCON_IGNORE` file next to it |
| The gripper worked once and no longer responds, although the outputs switch on the pendant | the exhaust port R on the wrist is closed | remove the plug from R, fit a silencer |
| The gripper does not respond at all | no air, or the hoses are not on ports 2A / 2B | check the compressor and hoses; keys `1` / `0` in terminal 2 |
| The arm only hovers above the part and does not pick | `POINT_ONLY_MODE = True` or the part is wider than 15 mm | check the switch; read the coordinator log |
| Tray: `no room` or empty space between parts | the model measured a part's width or class wrong | open the latest `~/kuka_ws/tray_scans/*_yolo.jpg` |
| Tray: `No IK ABOVE SLOT` | unreachable left edge or a bad IK branch | retry; if it repeats, increase `TRAY_LEFT_MARGIN_MM` |
| The red hex key handle is detected as `modeling_tool` | there was no such key in training | capture \~25 frames of the red key and fine-tune (not done) |
| False `golden_screw` on top of a tool | the `best_v2.pt` model on 1280x960 frames | the tray ignores it; no filter yet |
| Voice does not hear words, log says `very quiet` | the camera microphone is quiet | `mic_gain:=2.5` or `3.0` |
| Training does not see the GPU: `Driver/library version mismatch` | the NVIDIA driver was updated | reboot the PC |
| The camera does not open | it is held by another node or script | keep only one program using the camera |
| `Battery or battery fuse defective` on the pendant | the cabinet battery | does not affect operation; tell the person responsible for the robot |
| Low disk space (7.3 GB free) | three 3.4 GB copies on the desktop, datasets | decide which duplicates to move to an external drive |
| Text on the PC screen is too big or too small | GNOME text scaling was changed | `gsettings set org.gnome.desktop.interface text-scaling-factor 1.0` |

## 2. Not yet done or not yet tested

- [ ] Tray run on the robot after the 08.12 edits (10 mm left margin, mask cleaning, new IK seed)
- [ ] Voice tray reset with the word `reset` through the microphone
- [ ] Fine-tuning on the red hex key
- [ ] Full backup of the current `~/kuka_ws/src`
- [ ] Copy of the current `ros_eki.src` from the controller (at least as screen photos)
- [ ] Matte background and diffuse side light over the table (the camera runs at high gain)
- [ ] Cube demo with the new gripper
- [ ] Confirm the wrist port labels: the photo shows 1A/1B, the code and notes say the gripper is on 2A/2B

## 3. Backups

There are three kinds of copies: one full archive of all the code, 22 "point" folders with files from before each change, and old copies of the whole project. Delete none of them.

### Full archive

| File | Date | Contents |
| --- | --- | --- |
| `~/kuka_backups/kuka_ws_src_20261027_1437.tar.gz` (208 MB) | 27.10.2026 | the whole `~/kuka_ws/src` folder: code, calibrations, YOLO models, MoveIt settings. Without `build/` and `install/` |
| `~/kuka_backups/kuka-project-setup.md` | 27.10.2026 | notes and launch commands as of that date |

This archive was taken before the gripper and camera were changed and before the Mayo tray. There is no full copy of the current state. To make a new one:

```bash
cd ~/kuka_ws
tar -czf ~/kuka_backups/kuka_ws_src_$(date +%Y%m%d_%H%M).tar.gz src
```

To restore the full archive (overwrites the current files in `src`):

```bash
cd ~/kuka_ws
tar -xzf ~/kuka_backups/kuka_ws_src_20261027_1437.tar.gz
colcon build
```

### Point copies in `~/kuka_ws/archive/` (newest first)

| Date | Folder | State it preserves (what it was before the change) | Files |
| --- | --- | --- | --- |
| 08.12 | `before_voice_tray_reset_2026-12-08` | voice without the `reset` command | `pick_place_coordinator.py`, `voice_command_node.py` |
| 08.12 | `before_tray_fill_ikseed_2026-12-08` | tray before the IK fix for the left edge, before filling free space and before mask cleaning | `control_server.py`, `tray_layout.py`, `vision_detect_node_before_maskclean.py` |
| 08.12 | `before_gap13_cap2_2026-12-08` | 10 mm gap only between "sticks", no limit of 2 per class | `pick_place_coordinator.py`, `tray_layout.py` |
| 08.12 | `before_stick_gap_2026-12-08` | 20 mm gap between all parts | `pick_place_coordinator.py`, `tray_layout.py`, `tray_layout_gap10.py` |
| 08.12 | `before_hd_install_2026-12-08` | `detect_node` at 640x480 with the `tools7_v1` model | `vision_detect_node.py` |
| 07.12 | `before_hd_1280_2026-12-07` | all vision and dataset capture at 640x480 | `camera_geometry.py`, `vision_detect_node.py`, `capture_autolabel.py`, `train.py`, `updated_aruco.py`, `aruco_homography.npy`, park frame |
| 04.12 | `before_mayo_tray_2026-12-04` | code without tray mode; plus intermediate tray tuning versions and the A1 ±90° limit | `control_server*.py`, `pick_place_constants*.py`, `pick_place_coordinator*.py`, `tray_layout_*.py`, `vision_detect_node*.py`, `hardware_database.py`, `kr6_r900_2_joint_limits.yaml`, `surgical_msgs/` |
| 02.12 | `before_tools7_install_2026-12-02` | detection and voice without the 5 new tools | `hardware_database.py`, `vision_detect_node.py`, `voice_command_node.py` |
| 02.12 | `before_handoff_2026-12-02` | hand-over point from the old suction cup | `control_server.py`, `pick_place_constants.py`, `pick_place_coordinator.py` |
| 02.12 | `before_tools7_2026-12-02` | dataset capture for 2 classes (scissors, pen) | `capture_autolabel*.py` |
| 02.12 | `before_tilted_gripper_2026-12-02` | poses for a vertical gripper (before the 45° tilt) | `control_server.py`, `pick_place_constants*.py`, `marker_touch_test.py` |
| 02.12 | `before_c270_intrinsics_2026-12-02` | C270 camera with another camera's lens parameters (from the C310) | `camera_geometry.py`, `updated_aruco*.py`, `vision.py`, `aruco_homography.npy` |
| 02.12 | `before_new_park_c270_2026-12-02` | old park pose and the C310 camera | `pick_place_constants.py`, `camera_geometry.py`, `vision_detect_node.py`, `vision_node.py`, `capture_autolabel.py`, `park_camera_preview.py`, `aruco_homography.npy` |
| 27.11 | `before_marker_y1_2026-11-27` | marker offset (25, −3) mm | `camera_geometry.py`, `updated_aruco*.py` |
| 26.11 | `before_lift_test_2026-11-26` | point-only mode, no lift test | `control_server.py`, `pick_place_constants.py`, `pick_place_coordinator.py` |
| 26.11 | `before_marker_shift_2026-11-26` | marker table without offset (miss of \~25 mm towards the base) | `camera_geometry*.py`, `updated_aruco*.py`, `aruco_homography*.npy`, `vision_detect_node_before_*.py`, `marker_touch_test_single.py` |
| 26.11 | `before_vertical_c270_2026-11-26` | gripper tilted 3°, one camera, path through the READY pose | `control_server*.py`, `pick_place_constants.py`, `pick_place_coordinator.py`, `vision_detect_node.py` |
| 26.11 | `before_new_park_2026-11-26` | first park pose | `pick_place_constants*.py`, `vision_detect_node_before_grasp_fix.py`, `aruco_homography.npy` |
| 26.11 | `before_grasp_yaw_2026-11-26` | gripping without choosing a point and angle (whole package) | folders `kuka_ros2_demo/`, `surgical_msgs/` |
| 25.11 | `before_flat_pick_z_2026-11-25` | pick heights per class, before measuring the table at 10 points | `control_server.py`, `pick_place_constants.py`, `pick_place_coordinator.py` |
| 24.11 | `before_gripper_keys_2026-11-24` | bridge with space only, no `1` / `0` keys | `gripper_bridge.py` |
| 10.11 | `before_point_only_2026-11-10` | full suction cup pick-and-place, before point-only mode | `control_server.py`, `pick_place_constants.py`, `pick_place_coordinator.py` |

To restore one file (example: the tray layout before the last edit), first save the current file, then copy the old one and build:

```bash
mkdir -p ~/kuka_ws/archive/before_restore_$(date +%F)
cp ~/kuka_ws/src/kuka_ros2_demo/kuka_ros2_demo/tray_layout.py ~/kuka_ws/archive/before_restore_$(date +%F)/
cp ~/kuka_ws/archive/before_tray_fill_ikseed_2026-12-08/tray_layout.py ~/kuka_ws/src/kuka_ros2_demo/kuka_ros2_demo/tray_layout.py
cd ~/kuka_ws && colcon build --packages-select kuka_ros2_demo
```

The files in one archive folder were changed together and depend on each other. It is better to restore the whole folder; one old file mixed with newer files may not run.

### Copies next to the code (October–November)

| File | Date | Where |
| --- | --- | --- |
| `control_server.py.backup`, `pick_place_coordinator.py.backup`, `vision_detect_node.py.backup` | 05.11 | `kuka_ros2_demo/` |
| `vision_node.py.bak_before_base_exclusion` | 27.10 | `kuka_ros2_demo/` |
| `pick_place_coordinator.py.bak` | 22.10 | `kuka_ros2_demo/` |
| `vision_detect_node.py.bak` | 21.10 | `kuka_ros2_demo/` |
| `pick_place_constants.py.bak_before_park_update_20261021_161730` | 21.10 | `kuka_ros2_demo/` |
| `pick_place_constants.py.bak_before_new_park` | 08.10 (Emil's original) | `kuka_ros2_demo/` |
| `gripper_bridge.py.backup` | 20.10 | `kuka_eki_bridge/kuka_eki_bridge/` |
| `updated_aruco.py.bak`, `updated_aruco.py.bak_before_params_fix` | 21.10 | `data/` |
| `aruco_homography_before_*.npy` (7 files) | 20–27.10 | `data/`, old C310 camera calibrations |

### Old copies of the whole project

| Folder | Code date | What it is |
| --- | --- | --- |
| `~/Desktop/Kuka Robotic` | August–September 2026 | Emil's sources as handed over |
| `~/Desktop/Kuka Robotic (Copy)` | same | duplicate |
| `~/Desktop/kuka duplicate` | same, copied 05.11 | duplicate |
| `~/kuka_ros2` | 08.10.2026 | clone of the previous intern's GitHub repository |

### Not on the PC

- The `ros_eki.src` program from the controller (with the gripper commands) exists only in the robot. The copy in `kuka_eki/krl/` lacks the gripper lines. The pendant has a copy, `ros_eki_orig` (before the edit).
- The original dataset for the `best_v2.pt` model stayed on Emil's machine.

## 4. Previous intern's work

The repository [Harbinger-Bong/kuka\_ros2](https://github.com/Harbinger-Bong/kuka_ros2) is the project's starting point: suction cup and coloured cubes. Its clone is in `~/kuka_ros2`. The launch commands from its manual do not work with the current code in `~/kuka_ws`.

The previous intern's video is on the PC: `~/Desktop/Kuka Robotic/Robotic Arm by Emil.mp4` (26 min, 1920×1080, about 3 GB, in English with subtitles). It shows the pendant and starting the program with the Start (play) key, RViz next to the real arm, and a talk about the project. Two copies of the same file are in `~/Desktop/Kuka Robotic (Copy)/` and `~/Desktop/kuka duplicate/`.

What the repository contains:

- [`Operator's_Manual.md`](https://github.com/Harbinger-Bong/kuka_ros2/blob/main/Operator's_Manual.md): a manual with pendant photos in the `images/` folder; the repository has no README;
- [`src/kuka_ros2_demo`](https://github.com/Harbinger-Bong/kuka_ros2/tree/main/src/kuka_ros2_demo): the same package in its original form;
- `keyboard_control.py`, `keyboard_nudge.py`, the `benchmark_data/` folder: keyboard control and measurement data.

| Topic | Predecessor | Now |
| --- | --- | --- |
| Workspace | `~/kuka_ros2` | `~/kuka_ws` |
| Robot link | `ros2 run kuka_eki_bridge kuka_eki_controller` | `ros2 run kuka_eki_bridge gripper_bridge --ros-args -p dry_run:=false -p velocity:=0.15` |
| MoveIt | `ros2 launch kuka_eki_bridge eki_moveit_planning.launch.py` | `ros2 launch kuka_kr_moveit_config moveit_planning_fake_hardware.launch.py` |
| Vision | `vision_node`, HSV colour | `detect_node`, YOLO segmentation, 7 tools + hardware parts |
| Voice | `voice_ai_node`, free dictation | `voice_command_node`, fixed vocabulary |
| Gripper | vacuum suction cup | two-finger pneumatic gripper, turns to the part's angle |
| Camera | Logitech C310, `VideoCapture(2)`, 640x480 | Logitech C270 via `/dev/v4l/by-id/...`, 1280x960 |
| Calibration | frame → `updated_aruco.py` by hand | automatic from the markers in every frame; manual as a fallback |
| Observation pose | X 338.56, Y 10.12, Z 1091.51; A −173.42, B 28.68, C 179.71 | X 255.79, Y −37.32, Z 1043.96; A −179.64, B 43.74, C 179.46 |
| Modes | pick and place a cube | point, lift test, hand-over, Mayo tray |

Still valid in his manual: the pendant steps (key, T1 / AUT, selecting `ros_eki`, enabling switches, green Start); the robot address `192.168.1.147` and port `54600`; calibration with 12 ArUco markers; returning the arm home on IK errors with the first part of `trialrun1` in T1. Do not use the marker coordinates from his table: they were taken at the flange with the old tool and gave a miss of about 25 mm; the current code applies `MARKER_SHIFT_MM = (25, -1)` in `camera_geometry.py`.

## 5. Photos still worth taking

Most photos are already in the manual. These would still confirm details written from notes:

| What to shoot | Confirms |
| --- | --- |
| Cabinet front with the main switch, and the message window after power-up | where the switch is, what power-up looks like |
| Pendant front and back (key, Start / Stop, enabling switches, 6D mouse) | exact key names |
| `ros_eki` text: the block with `$OUT[1]` and `$OUT[2]` | the real gripper block on the controller |
| Actual position window in park, Cartesian and axis-specific | that A1…A6 match the code |
| Digital outputs window, gripper open and closed | outputs 1 and 2 |
| Wrist ports close-up with both hoses, and port R | which hoses are on which ports, what is on R |
| Fingers open and closed with a ruler | the real finger opening in mm |
| Empty table from above with all 12 markers, and the empty / filled Mayo tray | layouts for the technical tab |

Rules: pendant screen straight on, no flash; terminals and RViz as screenshots, not phone photos; close-ups of the wrist only in T1 with the program stopped; no faces, no screens with passwords. Robot camera frames are already in `~/kuka_ws/tray_scans/` and `data/park_frame_c270_*.png`.

## Sources

- Code and files on this PC: `~/kuka_ws`, `~/kuka_dataset`, `~/kuka_backups`, `~/kuka_ros2`, cheat sheets in `~/Desktop` and `~/Documents` (read 08.12.2026 and 10.12.2026).
- [Harbinger-Bong/kuka\_ros2](https://github.com/Harbinger-Bong/kuka_ros2) and [Operator's\_Manual.md](https://github.com/Harbinger-Bong/kuka_ros2/blob/main/Operator's_Manual.md): the previous intern's repository.
- Working notes from earlier project sessions (pose measurements, pneumatics, edit history).

## Edit history


| Date | What changed |
| --- | --- |
| 2026-12-10 | Manual split into four tabs: Quick start, Control & calibration (new: manual jogging, manual gripper, camera calibration guide), Technical reference, Troubleshooting & history |
| 2026-12-10 | Whole manual translated into English; the Russian version is in Version history |
| 2026-12-10 | Demo videos with three recordings; reference to Emil's video |
| 2026-12-10 | Photos of the robot, cabinet, pendant and pneumatics; screenshots of terminals 1–6 and RViz |
| 2026-12-10 | Robot start: selecting `ros_eki`, two presses of Start, checking the green S/I/R/Aut indicators |
| 2026-12-08 | First version of the manual |
