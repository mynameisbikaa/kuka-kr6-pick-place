# Robot-Assisted Surgical Instrument Manipulation

**A KUKA KR6 robot arm that finds instruments with its wrist camera, picks them up and lays them out on a tray, on a voice command.**

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-669BBC)
![MoveIt](https://img.shields.io/badge/MoveIt-2-C1121F)
![YOLO](https://img.shields.io/badge/YOLO11s-segmentation-780000)
![Vosk](https://img.shields.io/badge/Speech-Vosk_offline-AE1F23)
![KUKA](https://img.shields.io/badge/KUKA-KR6_R900--2-003049)

International Internship Pilot Program (IIPP) · BioDesign Lab, Asia University, Taiwan · Oct – Dec 2026

<p align="center">
  <img src="docs/photos/demo.gif" height="380" alt="The arm carries tools from the table to the mat">
  <img src="docs/manual/images/robot-cell.jpg" height="380" alt="KUKA KR6 with the gripper and camera above the marker table">
</p>

Videos: [picking from the table](docs/videos/pick-from-table.mp4) · [table to mat](docs/videos/table-to-mat.mp4) · [tray layout](docs/videos/tray-layout.mp4)

## What it does

- **Listens.** Offline speech recognition turns a spoken tool name into a robot task. A terminal menu does the same without a microphone.
- **Sees.** A YOLO segmentation model finds 7 instruments: scissors, pen, needle file, modeling tool, hex key, tweezers and spatula. A second model finds screws, washers and hinges.
- **Locates.** ArUco markers on the table convert camera pixels into robot coordinates. The mean calibration error is about 1 mm.
- **Picks.** The outline of each tool gives the grasp point and angle for a two-finger pneumatic gripper.
- **Lays out.** Tools go on a Mayo tray in a fixed order, handles towards the person.

## Manual

**[Start here: Quick start](docs/manual/01-quick-start.md)**, about 10 minutes from switching on the robot to the first pick.

| Page | What is in it |
|---|---|
| [1. Quick start](docs/manual/01-quick-start.md) | Starting the robot and the PC, giving a command, shutting down |
| [2. Control & calibration](docs/manual/02-control-and-calibration.md) | Voice, tray, moving the arm and gripper by hand, camera calibration |
| [3. Technical reference](docs/manual/03-technical-reference.md) | Nodes, topics, models, build, poses, pneumatics, network |
| [4. Troubleshooting & history](docs/manual/04-troubleshooting-and-history.md) | Known problems, open tasks, backups, the previous intern's work |

## How it works

```mermaid
flowchart LR
    A[Voice or menu] --> B[pick_place_coordinator]
    B <--> C[detect_node<br>camera + YOLO]
    B --> D[control_server]
    D --> E[MoveIt]
    E --> F[gripper_bridge]
    F -->|EKI| G[KR C4 controller<br>arm + gripper]
```

## Repository

| Folder | What it is |
|---|---|
| [`src/`](src) | **Current working version**: the ROS 2 packages. Run this one |
| [`docs/`](docs) | [Manual](docs/manual/01-quick-start.md), [description of every file](docs/FILES.md), [history](docs/HISTORY.md), photos and videos |
| [`datasets/`](datasets) | Labelled training photos. The latest set is `tools7_hd` |
| [`training_results/`](training_results) | Metrics and plots of the three trained models |
| [`archive/`](archive) | **Previous versions** by date, with what changed after each |
| [`logs/`](logs) | Training logs and camera frames from tray runs |

## Models

The weights are in `src/kuka_ros2_demo/data/`.

| File | Finds | Status |
|---|---|---|
| `tools7_hd_v1.pt` | 7 instruments, 1280x960 frames | **Current** |
| `best_v2.pt` | screws, washer, hinge (also clamp, marker) | **Current**, runs next to the first |
| `tools7_v1.pt` | the same 7 instruments, 640x480 frames | Previous, kept as fallback |
| `scissors_pen.pt` | scissors, pen | Old, trained on internet photos |
| `yoloe_scissors.pt` | scissors | Oldest, zero-shot, not trained by us |

## Hardware

| | | |
|---|---|---|
| ![Gripper with camera](docs/photos/gripper-with-camera.jpg) | ![Gripper in SolidWorks](docs/photos/gripper-solidworks.jpg) | ![Gripper in hand](docs/photos/gripper-in-hand.jpg) |
| Pneumatic gripper with the camera above the fingers | Housing, camera adapter and fingers in SolidWorks | 3D-printed and assembled |
| ![Servo prototype](docs/photos/servo-gripper-prototype.jpg) | ![Air lines](docs/photos/arm-air-lines.jpg) | ![Marker detection](docs/photos/marker-detection.jpg) |
| Servo gripper prototype | Air lines on the arm | ArUco marker detection |

## Safety

- Keep the real arm at **15 % speed or lower** (`velocity:=0.15`).
- Poses in `pick_place_constants.py` and `tray_layout.py` were measured for **this** table, gripper and camera mount. Measure them again on any other setup.
- **Do not load `ros_eki.src` from this repository over the one on the controller.** The controller version also switches the gripper valves; the copy here does not.

## Known issues

- A hex key with a red handle is detected as a modeling tool: the dataset has no photos of one.
- `best_v2.pt` sometimes reports a false golden screw on top of a tool.

## Not included

- **The dataset of `best_v2.pt`**: it is not on the lab PC.
- **Internet photos and merged datasets**: see [`datasets/README.md`](datasets/README.md).
- **The previous intern's 3 GB video**: GitHub's limit is 100 MB per file.

## Credits

- **Author:** Aibike Moldobaeva · [portfolio](https://mynameisbikaa.github.io/portfolio/)
- **Starting point:** the previous intern's project, [Harbinger-Bong/kuka_ros2](https://github.com/Harbinger-Bong/kuka_ros2)
- **Third-party code:** `src/kuka_robot_descriptions` and `src/kuka_eki` (licences in their folders), the Vosk speech model, Ultralytics YOLO (AGPL-3.0)
