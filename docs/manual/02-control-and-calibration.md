[1. Quick start](01-quick-start.md) · **2. Control & calibration** · [3. Technical reference](03-technical-reference.md) · [4. Troubleshooting & history](04-troubleshooting-and-history.md)

# Control and calibration

This page is for running the robot beyond the quick start: other ways to give commands, moving the arm and gripper by hand, and recalibrating the camera. Everything assumes the launch from tab [**1. Quick start**](01-quick-start.md).

## 1. Ways to give commands

| Way | How | Note |
| --- | --- | --- |
| Keyboard menu | terminal 6: `ros2 run kuka_ros2_demo voice_terminal_mock`; `s` + number, `m` + `1,3,4`, `q` quits | simplest |
| Voice | terminal 6: `ros2 launch kuka_ros2_demo interactive_demo.launch.py mic_gain:=2.0` | say the English name; several with `and`; if the log says `very quiet`, use `mic_gain:=2.5`–`3` |
| Topic | `ros2 topic pub --once /voice_command std_msgs/msg/String "{data: scissors}"` | any terminal; handy for scripts and the tray |

Voice words: `scissors`, `pen`, `tweezers`, `spatula`, `hex key` (or `allen`), `needle file`, `modeling tool`, `washer`, `hinge`, `golden screw`, `black screw`, colours `red`, `blue`, `green`, `yellow`.

![Voice mode: interactive_demo.launch.py with mic_gain:=2.0 listening to the microphone](images/terminal-6-voice.png)

### Mayo tray

Clear the tray by hand, then reset and start:

```bash
ros2 topic pub --once /voice_command std_msgs/msg/String "{data: tray_reset}"
ros2 topic pub --once /voice_command std_msgs/msg/String "{data: tray}"
```

By voice: `tray` starts, `reset` resets. Never reset during a layout. `tray` again without a reset continues the row.

### Changing the mode (point / lift test / hand-over / tray dry run)

The mode is set by switches in `pick_place_constants.py` (table in tab 3, Demos and modes). After editing: `colcon build --packages-select kuka_ros2_demo`, then restart terminals 4 and 5.

### Launch variants

| Goal | Change |
| --- | --- |
| Simulation only, the real arm does not move | terminal 2 without `-p dry_run:=false` |
| Slower or faster arm | terminal 2: `velocity:=0.10`…`0.15`. Never above 0.15 |
| Coloured cubes instead of tools | terminal 3: `ros2 run kuka_ros2_demo vision_node` (not both camera nodes at once) |
| Save every camera frame | terminal 3: add `--ros-args -p save_dir:=$HOME/kuka_frames` |
| Old 640x480 camera mode | terminal 3: add `--ros-args -p frame_width:=640 -p frame_height:=480` |
| Test only gripper and air | terminal 2 alone, keys `1` / `0` |
| Test only the camera | terminal 3 alone; the log shows the marker count and calibration error |
| Use a different stored homography file | terminal 3: add `--ros-args -p homography_path:=<file.npy>`. Default: the 1280x960 file in 1280 mode, aruco\_homography.npy in 640 mode. Do not pass aruco\_homography.npy in 1280 mode (an old cheat sheet does): it is the 640x480 calibration |

Check that everything runs: `ros2 node list` and `ros2 service list | grep -E "detect|execute_task"`.

## 2. Moving the arm by hand

### From the pendant (jogging)

Use this to free a stuck arm, to measure a pose or to move the gripper out of the way.

1. Press **Stop** on the pendant (`ros_eki` pauses). If the PC is still running, the bridge will lose the link; that is fine.
2. Turn the key, choose **T1** (max 250 mm/s), turn the key back.
3. Choose what the jog keys move (jog options, hand icon in the status bar): **Axes** (A1…A6 one by one) or **World** (straight lines in X, Y, Z and rotations A, B, C).
4. Set the jog speed low first (jog override, e.g. 10%).
5. Hold an **enabling switch** on the back of the pendant in the middle position, and press the **+ / −** keys next to the axis names on the right of the screen, or push the 6D mouse.
6. Release the enabling switch to stop at once.

Back to work: key → **AUT**, then Start twice as in Quick start, Step 1, items 7–9. Restart terminal 2 if it printed `Broken pipe`.

**Back to park after an IK error or a stuck pose:** in T1 run the first part of the program `trialrun1` (it drives the arm home), or jog to the park numbers in the table below.

### From the PC (RViz)

With terminal 2 running with `dry_run:=false`, every plan that MoveIt publishes is sent to the real arm: the bridge takes the **last point** of the plan and drives there by its own PTP path, not the line shown in RViz. So pressing **Plan** in the RViz MotionPlanning panel moves the real robot. Drag the target only a few centimetres at a time, and keep a hand on Stop. To play safely, restart terminal 2 without `-p dry_run:=false`.

![RViz window with the MotionPlanning panel and the KR6 model](images/rviz-motion-planning.png)

### Recording a new pose

1. T1, `ros_eki` stopped or paused.
2. Jog to the pose in **World**.
3. Menu → Display → **Actual position**.
4. Write down X, Y, Z, A, B, C; for park also A1…A6 (**Axis-specific** button in the same window).
5. Put the numbers into `pick_place_constants.py`, build, restart terminals 4 and 5.

| Reference pose | X, Y, Z (mm) | A, B, C (°) |
| --- | --- | --- |
| Park (camera looks at the table) | 255.79, −37.32, 1043.96 | −179.64, 43.74, 179.46 |
| Park in axes A1…A6 | 11.26, −108.45, 70.61, −8.58, 84.83, 9.25 | — |
| Hand-over point | 127.66, −570.58, 58.14 | −179.61, 43.73, 179.49 |

## 3. Gripper by hand

The gripper is double-acting: output `$OUT[1]` blows into port 2B and closes it, `$OUT[2]` blows into port 2A and opens it. The valves are inside the arm.

| Way | Close | Open | Needs |
| --- | --- | --- | --- |
| Terminal 2 keys (easiest) | `1` (or `o`) | `0` (or `c`) | `ros_eki` running + terminal 2; MoveIt not needed. Space toggles |
| Topic, from any terminal | `ros2 topic pub --once /gripper_cmd std_msgs/msg/Int8 "{data: 1}"` | the same with `{data: 0}` | `ros_eki` + terminal 2 |
| Pendant outputs | `$OUT[1]` on, `$OUT[2]` off | `$OUT[2]` on, `$OUT[1]` off | `ros_eki` **stopped** (it rewrites the outputs every cycle), T1 |

On the pendant: Display → Inputs/outputs → **Digital outputs**, highlight output 1 or 2, hold the enabling switch and press **Value**. Switch one output off before the other on; never leave both on.

![Pneumatic panel on the arm: labels X41, AIR2, 1A, 1B, R, X94 and two hoses](images/arm-pneumatic-panel.jpg)

**If the gripper closes once and then sticks:** the exhaust port **R** on the wrist is plugged. It ships with a hex plug; it needs a silencer or an open fitting. Inlet pressure max 7 bar.

## 4. Camera calibration (homography)

The camera sees pixels; the robot needs millimetres. Two calibrations connect them:

- **Homography**: a pixel → table (X, Y in mm, robot base frame) map, solved from the 12 ArUco markers (DICT\_5X5\_50) whose positions are in `MARKER_POINTS_MM` in `camera_geometry.py`.
- **Lens calibration** (intrinsics): removes lens distortion before the homography. Done once per camera.

`detect_node` (tools, 1280x960) solves the homography again **in every frame** when at least 6 markers are visible and the mean error is under 3 mm. Its stored file `data/aruco_homography_1280x960.npy` is only a fallback for frames with fewer markers. `vision_node` (cubes, 640x480) always uses the stored `data/aruco_homography.npy` and warns when the markers drift by more than 5 mm.

### When to recalibrate

| Situation | What to redo |
| --- | --- |
| Normal work, nothing moved | nothing: `detect_node` calibrates itself |
| `detect_node` log often says `Marker check: only N known markers visible` | first uncover the markers and remove glare; then refresh the 1280x960 file (A) |
| Camera knocked, remounted or turned; the park pose changed | 1280x960 file (A); 640x480 file (B) if you use cubes; then check (D) |
| `vision_node` prints `CAMERA HAS MOVED since calibration` in red | 640x480 file (B) |
| Markers or the table were moved | measure the marker positions again with the arm, update `MARKER_POINTS_MM`, then A, B and D |
| New camera, focus or zoom changed | lens calibration (C) first, then A, B and D |
| All picks miss by the same few mm in one direction | run the marker test (D); a constant offset goes into `MARKER_SHIFT_MM` in `camera_geometry.py` (now 25, −1) |

### A. Homography for 1280x960 (`detect_node`)

1. Arm in **park**. Stop terminal 3 (one program per camera).
2. Run:

   ```bash
   cd ~/kuka_ws/src/kuka_ros2_demo/data
   python3 solve_homography_hd.py
   ```

   It grabs a frame, prints the error of every marker and the mean, and saves `aruco_homography_1280x960.npy`. A saved park frame also works: `python3 solve_homography_hd.py frame.png`.
3. Good result: 10–12 markers, mean error below 3 mm. Otherwise fix the lighting or uncovered markers and run again.
4. `cd ~/kuka_ws && colcon build --packages-select kuka_ros2_demo`, then start terminal 3 again.

### B. Homography for 640x480 (`vision_node`, cubes)

1. Arm in **park**, camera nodes stopped.
2. Save a 640x480 frame: `~/kuka_venv/bin/python park_camera_preview.py` in the `data` folder, press `s`, then `q`. The live view also shows which marker IDs are seen.
3. Solve, from the `data` folder (the result is written to the current folder):

   ```bash
   cd ~/kuka_ws/src/kuka_ros2_demo/data
   python3 updated_aruco.py <saved_frame>.png
   ```

   It needs at least 4 markers, warns about missing ones and about markers on one line, and prints the mean and max error. It also writes `aruco_debug.png` with the found markers.
4. Build `kuka_ros2_demo` and restart `vision_node`.

### C. Lens calibration (only for a new camera or changed focus)

1. Print `data/chessboard_9x6_25mm_A4.pdf` and glue it on flat cardboard.
2. `~/kuka_venv/bin/python calibrate_camera.py` in the `data` folder.
3. Hold the board under the camera and save 15–25 views with `SPACE` (or `a` for auto): whole board visible, covering the centre, all corners and edges, some tilted 20–40°, no motion blur.
4. Press `c` to calibrate. The result is `data/c270_calibration_<date>.yaml`.
5. Copy the numbers into `CAMERA_MATRIX` and `DIST_COEFFS` in `camera_geometry.py` (and the intrinsics at the top of `updated_aruco.py`), build, then redo A and B.

### D. Check: marker test

Needs terminals 1 and 2. The arm hovers with its fingertips 10 mm above each marker and waits for Enter; measure the miss with a ruler and type it as `dX dY` in mm.

```bash
python3 ~/kuka_ws/src/kuka_ros2_demo/data/marker_touch_test.py all
```

Other forms: `marker_touch_test.py 8` (one marker), `all --dry` (no motion), `8 --turns` (wrist turned 0/90/−90/180°), `--object pen` (find a part with the camera; needs terminal 3). Results go to `data/marker_test_results_*.txt`. Direction of the miss: +X is away from the robot base, +Y is to the left as seen from the robot.
