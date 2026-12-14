**1. Quick start** · [2. Control & calibration](02-control-and-calibration.md) · [3. Technical reference](03-technical-reference.md) · [4. Troubleshooting & history](04-troubleshooting-and-history.md)

# KUKA ROS 2: Quick start

cA KUKA KR6 R900 arm finds a tool on the table with its wrist camera and picks it with a pneumatic gripper, on a command typed on the PC or spoken. This page gets it running in about 10 minutes: robot first, then six terminals on the PC.

![KUKA KR6 R900 with gripper and camera above the table with ArUco markers](images/robot-cell.jpg)

**Before you start**

- Nobody inside the arm's reach; table and tools in place; camera cable free.
- Keep a hand near the red Stop key on the pendant the first time.
- The other tabs: [**2. Control & calibration**](02-control-and-calibration.md) (moving the arm and gripper by hand, camera calibration), [**3. Technical reference**](03-technical-reference.md) (how the code works), [**4. Troubleshooting & history**](04-troubleshooting-and-history.md).

## Step 1. Start the robot

1. **Air.** Switch on the compressor and wait until it stops filling. Max 7 bar.

   ![Compressor with regulator and orange hose](images/compressor.jpg)
2. **Controller.** Turn the main switch on the KR C4 cabinet to ON. Wait until the controller has fully booted.

   ![Rear panel of the KR C4 controller with labelled connectors](images/controller-rear-panel.jpg)
3. **Messages.** Press **Confirm all** on the control pad. `Battery or battery fuse defective` is known and harmless.
4. **Emergency stops** released: on the pendant and the external one.
5. **Mode.** Turn the key right, choose **AUT**, turn the key back. (T2 is greyed out: no rights, that is normal.)

   ![Mode selection window on the pendant: T1, T2, AUT, EXT](images/pendant-mode-selection.jpg)
6. **Program.** Open the navigator `KRC:\R1\Program`, highlight **ros\_eki**, press **Select**. The `R` indicator turns yellow.

   ![Pendant navigator with the program list in R1/Program](images/pendant-program-list.jpg)
7. **Drives.** Press `I` in the status bar to switch the drives on.
8. **Start.** Press the green **Start** key (▶, left column of the smart pad) **two times**. After one press the screen still says `Start key required`.

   ![ros_eki selected, R indicator yellow, message Start key required](images/pendant-ros-eki-selected.jpg)
9. **Check.** All indicators green: `S`, `I`, `R`, `Aut`. Yellow `R` = press Start again. Grey `I` = drives off, go back to step 7.

## Step 2. Start the PC

Open six terminals (`Ctrl+Alt+T`), one per step, in this order. In **each** new terminal type this line first:

```bash
source ~/kuka_ws/install/setup.bash
```

Then wait for the line shown before opening the next terminal.

**Terminal 1 — MoveIt.** Wait for `You can start planning now!` (RViz opens).

```bash
ros2 launch kuka_kr_moveit_config moveit_planning_fake_hardware.launch.py
```

![Terminal 1: MoveIt loaded, line You can start planning now!](images/terminal-1-moveit.png)

**Terminal 2 — link to the robot.** Wait for `--- EKI BRIDGE CONNECTED ---`.

```bash
ros2 run kuka_eki_bridge gripper_bridge --ros-args -p dry_run:=false -p velocity:=0.15
```

![Terminal 2: bridge connected to 192.168.1.147, gripper ready](images/terminal-2-bridge.png)

**Terminal 3 — camera.** Wait for `vision_detect_node ready`.

```bash
~/kuka_venv/bin/python ~/kuka_ws/install/kuka_ros2_demo/lib/kuka_ros2_demo/detect_node
```

![Terminal 3: vision_detect_node loaded two YOLO models and the 1280x960 camera](images/terminal-3-detect-node.png)

**Terminal 4 — motion server.** Wait for `=== Scene ready ===`.

```bash
ros2 run kuka_ros2_demo control_server
```

**Terminal 5 — coordinator.** Wait for `Pick-Place Coordinator online`.

```bash
ros2 run kuka_ros2_demo pick_place_coordinator
```

**Terminal 6, option A — voice commands.** The microphone is the one in the wrist camera. Wait for `Listening on ...`.

```bash
ros2 launch kuka_ros2_demo interactive_demo.launch.py mic_gain:=2.0
```

![Terminal 6, voice mode: the node is listening to the USB microphone and lists the words it knows](images/terminal-6-voice.png)

**Terminal 6, option B — command menu (typed).**

```bash
ros2 run kuka_ros2_demo voice_terminal_mock
```

![voice_terminal_mock menu: 15 targets and the s/m/q prompt](images/terminal-6-menu.png)

## Step 3. Give a command

**By voice (option A):** say the English name of a tool, e.g. `scissors`; several tools with `and`, e.g. `pen and scissors`. The terminal prints `Heard: ...` and then `Published: ...` when the command is accepted. If it says `very quiet` while you are speaking (in silence this is normal), restart with `mic_gain:=2.5` or `3`.

By menu (option B): in terminal 6 type `s`, Enter, then the number of a tool from the list, Enter. In the current mode the arm picks the tool, lifts it, holds it 1 s, puts it back and returns to park.

- Several tools in turn: `m`, then numbers with commas, e.g. `1,3,4`.
- Quit the menu: `q`.
- All voice words, the tray and other modes: tab [**2. Control & calibration**](02-control-and-calibration.md).

## Stop and shut down

- **Emergency:** red Stop key on the pendant (pauses), or the emergency stop button.
- **Shut down:**
  1. Wait until the arm is back in park.
  2. Close the terminals with `Ctrl+C`, from 6 back to 1.
  3. Pendant: Stop, then Edit → Cancel program.
  4. Key to T1.
  5. Cabinet main switch OFF, then the compressor.

## If something goes wrong

| What you see | What to do |
| --- | --- |
| Terminal 2 never prints `EKI BRIDGE CONNECTED` | `ros_eki` is not running: repeat Step 1, items 6–9. Then `ping 192.168.1.147` |
| Terminal 2 prints `Broken pipe` | `ros_eki` stopped. Restart it (Step 1, items 6–9), then restart terminal 2 only |
| The arm moves in RViz but the real one does not | Terminal 2 was started without `-p dry_run:=false`: restart it with the full command |
| `No module named ...` | Wrong Python: copy the terminal's command exactly as written above |
| The gripper does not open or close | Is the compressor on? Test with keys `1` / `0` in terminal 2 |
| The arm misses the tools | See tab 2, Camera calibration |

More cases: tab [**4. Troubleshooting & history**](04-troubleshooting-and-history.md).
