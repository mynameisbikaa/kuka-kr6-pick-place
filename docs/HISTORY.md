# Project history

| Date (2026) | What changed |
|---|---|
| until 11 Aug | The previous intern's version: suction cup, coloured cubes, voice, EKI link |
| 21 Oct | New camera calibration and park pose |
| 27 Oct | Shared camera geometry (`camera_geometry.py`), new voice node, scissors through YOLOE, full backup |
| 28 Oct | `scissors_pen` model trained on internet photos |
| 10 Nov | Point-only mode while the new gripper was being built |
| 17 Nov | Pneumatics: `$OUT[1]` closes the gripper, `$OUT[2]` opens it |
| 24 Nov | Open and close keys in `gripper_bridge` |
| 25 Nov | Two-finger gripper, new pick height |
| 26 Nov | Grasp point and angle from the outline. New park pose. Cause of the 2.5 cm miss found: the marker table (`MARKER_SHIFT_MM`) |
| 27 Nov | Marker shift in Y: -3 → -1 mm |
| 2 Dec | C270 camera instead of the C310, lens calibration. Tilted gripper. Hand-over tested on the robot. `tools7` dataset and `tools7_v1` model |
| 4 Dec | Mayo tray layout |
| 7 Dec | 1280x960 frames, `tools7_hd` dataset, `tools7_hd_v1` training |
| 8 Dec | `tools7_hd_v1` installed. Real tray runs, 13 mm gap, at most 2 parts per class when space is short. Voice `reset` |
| 10 Dec | Shorter pauses. Detection starts once the camera is still |

The files from before each change are in [`archive/`](../archive).
