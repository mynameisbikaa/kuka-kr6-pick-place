# Previous versions

Not needed to run the project; the current version is in [`src/`](../src). A folder named `before_<what>_<date>` holds the files as they were **before** that change.

To go back, copy the files over the ones in `src/` and run `colcon build`. Restore a whole folder rather than one file: the files depend on each other.

## Major versions

| Folder | What it is |
|---|---|
| `2026-08-11_original/` | The previous intern's version: code, `Operator's_Manual.md` with pendant photos, benchmark results, keyboard control |
| `2026-10-27_snapshot/` | Code from the full backup of 27 Oct: suction cup, C310 camera |

Neither includes the `.pt` weights or the Vosk model. The October snapshot also has no images.

## Changes by date

| Folder | What changed after this copy |
|---|---|
| `before_point_only_2026-11-10` | Point-only mode |
| `before_gripper_keys_2026-11-24` | `1` and `0` keys for the gripper |
| `before_flat_pick_z_2026-11-25` | New pick height for the two-finger gripper |
| `before_grasp_yaw_2026-11-26` | Gripper turns to match the part |
| `before_new_park_2026-11-26` | New park pose, camera looking down |
| `before_vertical_c270_2026-11-26` | Vertical gripper, C270 as a second camera |
| `before_marker_shift_2026-11-26` | Fix for the 2.5 cm miss: marker table shifted |
| `before_lift_test_2026-11-26` | "Lift and put back" mode |
| `before_marker_y1_2026-11-27` | Marker shift in Y: -3 → -1 mm |
| `before_new_park_c270_2026-12-02` | C270 on the wrist instead of the C310, new park pose |
| `before_c270_intrinsics_2026-12-02` | C270 lens calibration |
| `before_tilted_gripper_2026-12-02` | Gripper tilted by 45° |
| `before_tools7_2026-12-02` | Capture for 7 instrument classes |
| `before_handoff_2026-12-02` | Hand-over to the second table |
| `before_tools7_install_2026-12-02` | `tools7_v1` model installed |
| `before_mayo_tray_2026-12-04` | Mayo tray layout |
| `before_hd_1280_2026-12-07` | Support for 1280x960 frames |
| `before_hd_install_2026-12-08` | `tools7_hd_v1` model installed |
| `before_stick_gap_2026-12-08` | Smaller gap between thin tools |
| `before_gap13_cap2_2026-12-08` | 13 mm gap everywhere, at most 2 parts per class when space is short |
| `before_tray_fill_ikseed_2026-12-08` | Fix for the A1 refusal, tray filled from the left edge |
| `before_voice_tray_reset_2026-12-08` | Voice command `reset` |
| `before_speedup_2026-12-10` | Pauses cut from 2 s to 1 s |
| `before_park_still_2026-12-10` | Detection waits until the camera is still |

Some folders hold several variants of one file, and the end of the name says which. In `before_mayo_tray_2026-12-04`:

| File | Variant |
|---|---|
| `tray_layout_x40.py`, `tray_layout_margin10_gap45.py` | Gap 20–45 mm |
| `tray_layout_drop64_gap20-30.py` | Gap 20–30 mm, side margin 40 mm |
| `tray_layout_gap15.py`, `tray_layout_drop44.py` | Gap 15 mm |
| `pick_place_constants_dry_run.py` | Layout without gripping |

## `in_tree_backups/`

The `.bak` and `.backup` copies that used to sit next to the working code.

- `code/`: node versions from October and early November. `pick_place_coordinator.py.current` is from 22 Oct and, despite its name, is **not** the current one.
- `calibration/`: October calibrations of the C310 camera. They do not fit the camera used now.
