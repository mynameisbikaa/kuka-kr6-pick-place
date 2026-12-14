"""
tray_layout.py -- Mayo-style layout of the tools on the tray (2026-12-04).

Pure Python (no ROS, no cv2): geometry of the tray on the second table, the
order of the instruments, and the slot planner. Used by
pick_place_coordinator (planning) and tested offline.

TRAY (user, 2026-12-04): the four EXTREME corners where the fingertips may
still go, jogged on the SmartPad, Tool 0 / Base 0 (FLANGE coordinates, mm):
  1  -86.96  -438.13  63.97   A 88.73 B 43.71 C 177.36   top-left
  2  -86.96  -687.66  63.97   A 88.73 B 43.71 C 177.39   bottom-left
  3  314.07  -687.69  63.92   A 88.77 B 43.71 C 177.39   bottom-right
  4  314.07  -425.84  63.92   A 88.77 B 43.71 C 177.39   top-right
1 -> 2 is "top to bottom" (base -Y, away from the robot), 2 -> 3 is "left
to right" (base +X). So the person at the tray stands on the far (-Y) side
looking toward the robot: their left = -X, right = +X.

Z: the flange may go DOWN TO ~64 mm there and no lower (user) -> drop height
= the HIGHEST of the four (63.97 mm). Over the tray the arm travels 20-25 cm
above it (TRAY_TRANSIT_Z_M).

The A angle there (88.7) is the PICK_ORI A (-179.59) turned by -91.7 deg
about the vertical, so the fingertip offset is turned by the same angle to
get the fingertip corners.

LAYOUT (Mayo stand, as close as this tray allows):
  * all instruments parallel, along the tray's top-bottom direction;
  * left to right in the order of use (MAYO_ORDER), same class next to each
    other, missing classes leave no gap (dynamic slots);
  * handles toward the person (bottom edge, one common line, like the ring
    handles resting on a rolled towel), working ends toward the robot (top);
  * only the parts found on the table are planned; missing ones and the
    ones that do not fit are reported (like the instrument count).
"""

import math

# ── Tray corners: flange, Tool 0 / Base 0, mm (user, 2026-12-04) ──────────
TRAY_FLANGE_CORNERS_MM = {
    1: (-86.96, -438.13, 63.97),
    2: (-86.96, -687.66, 63.97),
    3: (314.07, -687.69, 63.92),
    4: (314.07, -425.84, 63.92),
}
TRAY_TOUCH_A_DEG = 88.75          # A at the touch-off (88.73 / 88.77)
PICK_ORI_A_DEG = -179.59          # A of PICK_ORI (pick_place_constants)

# Drop: flange Z of the release, the user's lowest safe height (highest of
# the four values -> never below any of them).
TRAY_TOUCH_Z_M = max(c[2] for c in TRAY_FLANGE_CORNERS_MM.values()) / 1000.0
# 2026-12-04 user: the parts bounced when let go -> release 2 cm LOWER than
# the touched-off height (user's own request, overriding the earlier
# "no lower than the corners").
TRAY_DROP_LOWER_M = 0.015   # user: 2 cm, then "half a cm higher" -> 1.5 cm
TRAY_DROP_Z_M = TRAY_TOUCH_Z_M - TRAY_DROP_LOWER_M
# Travel height over the tray: ~22 cm above the touched-off height (user: 20-25 cm).
TRAY_TRANSIT_Z_M = TRAY_TOUCH_Z_M + 0.220
TRAY_MID_M = 0.100                # slow-down point above the drop, as HANDOFF_MID_M

# ── Layout parameters (mm) ─────────────────────────────────────────────────
# Instruments must stay this far inside the corner rectangle (the corners are
# where the FINGERTIPS may go; the part sticks out around the grasp point).
TRAY_EDGE_MARGIN_MM = 10.0       # top / bottom (along the parts' length)
# Left / right: the corners 1-2 / 3-4 are the reach limit; with 10 mm the
# first part (x=-67) ended half off the mat (real run 2026-12-04) -> 40 mm.
TRAY_SIDE_MARGIN_MM = 40.0
# 2026-12-08 user: the row must START at the left edge of the tray (a part
# released at x=-49 still had > 5 cm of tray left of it) -> own, smaller
# margin on the left (corners 1-2), and no centring of the row any more.
TRAY_LEFT_MARGIN_MM = 10.0
CENTRE_ROW = False
# Reach: the MoveIt joint_1 limit was +-90 deg, which cut off the left
# ~120 mm of the tray (TRAY_REACH_X_MIN_MM = 40). 2026-12-04 the user
# confirmed the robot reaches all four corners -> limit raised to +-110 in
# kr6_r900_2_joint_limits.yaml (offline IK: the whole tray needs A1 <= 103).
# None = no extra cut, the corners decide.
TRAY_REACH_X_MIN_MM = None
# Free space between neighbours (fingers open beside the part).
# 2026-12-08 user: 13 mm between ALL parts (was 20; 2026-12-04: 2 cm).
SLOT_GAP_MIN_MM = 13.0
SLOT_GAP_MAX_MM = 13.0            # = min: fixed gap, the row is centred
# 2026-12-08 user: only 1 cm between two straight stick-like parts lying
# side by side; every other pair (tweezers, scissors on one side) keeps 2 cm.
STICK_CLASSES = {'modeling_tool', 'needle_file', 'hex_key', 'spatula'}
STICK_GAP_MM = 13.0   # 2026-12-08 user: 13 mm (first 10)


# 2026-12-08 user: when the table holds more parts than the tray has room
# for, take at most this many of each class (parts already on the tray
# count); when everything fits, take everything.
MAX_PER_CLASS_WHEN_FULL = 2
REASON_NO_ROOM = 'no room on the tray'
REASON_CAPPED = f'tray too small for all (first {MAX_PER_CLASS_WHEN_FULL} of each class, then what still fits)'


def gap_between_mm(left_cls, right_cls):
    """Free space between two neighbours on the tray."""
    if left_cls in STICK_CLASSES and right_cls in STICK_CLASSES:
        return STICK_GAP_MM
    return SLOT_GAP_MIN_MM
# 'top' = working ends toward the robot, handles toward the person.
TIPS_TOWARD = 'top'

# Order of use, left to right (Mayo: scalpel, forceps, scissors, clamps /
# needle holders, hooks, retractors at the edge). Surgical analogue:
MAYO_ORDER = [
    'modeling_tool',   # scalpel (pointed, pen-like)
    'tweezers',        # forceps
    'scissors',        # scissors (must lie CLOSED, as on a real Mayo)
    'needle_file',     # rasp / dissector
    'hex_key',         # hook
    'spatula',         # retractor -- big, at the edge
]
# Fallback footprint (mm) when vision gives none: (length, width across).
DEFAULT_SIZE_MM = {
    'modeling_tool': (170, 12), 'tweezers': (120, 15), 'scissors': (130, 60),
    'needle_file': (140, 10), 'hex_key': (120, 30), 'spatula': (180, 12),
}

# Vision sometimes measures a part wider than it is (open / diagonal
# scissors: 102 mm). Slot width is capped here (mm); closed scissors ~65.
# 2026-12-08: straight sticks are never wider than ~15 mm; a wider reading
# (needle_file 46 mm, real run) is a bad outline and only wastes tray room.
MAX_WIDTH_MM = {'scissors': 65.0, 'modeling_tool': 20.0, 'needle_file': 20.0, 'spatula': 20.0}

# Which end of the part is its WORKING end ("tip"), judged from the mask
# width at the two ends: 'narrow', 'wide' or None (symmetric: no tip, the
# robot then turns the wrist as little as possible).
#   scissors: rings are the wide end -> tip = narrow end
#   tweezers: the arms spread at the tips -> tip = wide end
#   modeling_tool / needle_file: handle thicker -> tip = narrow end
#   hex_key: the short leg of the L makes its end wide -> "tip" = wide end
#   spatula: double ended -> None
TIP_END = {
    'scissors': 'narrow', 'tweezers': 'wide', 'modeling_tool': 'narrow',
    'needle_file': 'narrow', 'hex_key': 'wide', 'spatula': None,
}
# Ends must differ by this ratio to trust the tip direction.
TIP_MIN_RATIO = 1.25


def _rot(x, y, deg):
    t = math.radians(deg)
    return (x * math.cos(t) - y * math.sin(t), x * math.sin(t) + y * math.cos(t))


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def tray_tip_corners_mm(tip_offset_xy_m):
    """Fingertip corners (mm) from the flange corners: offset (at PICK_ORI)
    turned by the touch-off wrist turn."""
    turn = wrap180(TRAY_TOUCH_A_DEG - PICK_ORI_A_DEG)
    ox, oy = _rot(tip_offset_xy_m[0] * 1000.0, tip_offset_xy_m[1] * 1000.0, turn)
    return {k: (x + ox, y + oy) for k, (x, y, _) in TRAY_FLANGE_CORNERS_MM.items()}


def tray_inner_rect_mm(tip_offset_xy_m, margin=None, side_margin=None):
    """Axis-aligned rectangle inside all four corners, minus the margins
    (None = TRAY_EDGE_MARGIN_MM top/bottom, TRAY_SIDE_MARGIN_MM left/right;
    margin=0 alone = the bare corner rectangle):
    (x_left, x_right, y_top, y_bottom) in base mm; y_top > y_bottom."""
    if margin is None:
        margin = TRAY_EDGE_MARGIN_MM
        if side_margin is None:
            side_margin = TRAY_SIDE_MARGIN_MM
    if side_margin is None:
        side_margin = margin
    c = tray_tip_corners_mm(tip_offset_xy_m)
    x_left = max(c[1][0], c[2][0]) + (min(side_margin, TRAY_LEFT_MARGIN_MM) if margin > 0 else side_margin)
    if margin > 0 and TRAY_REACH_X_MIN_MM is not None:
        x_left = max(x_left, TRAY_REACH_X_MIN_MM)
    x_right = min(c[3][0], c[4][0]) - side_margin
    y_top = min(c[1][1], c[4][1]) - margin
    y_bottom = max(c[2][1], c[3][1]) + margin
    return x_left, x_right, y_top, y_bottom


def plan_layout(items, tip_offset_xy_m, order=MAYO_ORDER, x_start_mm=None, first_index=1,
                prev_cls=None, placed_counts=None):
    """_plan_once, plus the 'too many parts' rule: if not everything fits,
    plan again with at most MAX_PER_CLASS_WHEN_FULL parts per class
    (placed_counts: {class: already on the tray}); the left-most ones of a
    class (as the person sees them) are kept. Every not_fitting item gets
    'skip_reason'."""
    plan, missing, not_fitting, ignored = _plan_once(
        items, tip_offset_xy_m, order, x_start_mm, first_index, prev_cls)
    for d in not_fitting:
        d['skip_reason'] = REASON_NO_ROOM
    if not not_fitting:
        return plan, missing, not_fitting, ignored
    counts = dict(placed_counts or {})
    kept, extra = [], []
    for d in sorted(items, key=lambda d: d['x_mm']):
        if d['cls'] in order and counts.get(d['cls'], 0) >= MAX_PER_CLASS_WHEN_FULL:
            extra.append(d)
            continue
        counts[d['cls']] = counts.get(d['cls'], 0) + 1
        kept.append(d)
    if not extra:
        return plan, missing, not_fitting, ignored
    plan, missing, not_fitting, ignored = _plan_once(
        kept, tip_offset_xy_m, order, x_start_mm, first_index, prev_cls)
    # 2026-12-08 user: room left on the tray after that must be used ->
    # add the extra parts back one at a time (Mayo order) while the WHOLE
    # set still fits.
    if not not_fitting:
        for d in sorted(extra, key=lambda d: (order.index(d['cls']), d['x_mm'])):
            trial = _plan_once(kept + [d], tip_offset_xy_m, order, x_start_mm, first_index, prev_cls)
            if not trial[2]:
                kept.append(d)
                plan, missing, not_fitting, ignored = trial
        extra = [d for d in extra if not any(d is k for k in kept)]
    for d in not_fitting:
        d['skip_reason'] = REASON_NO_ROOM
    for d in extra:
        d['skip_reason'] = REASON_CAPPED
    found = {d['cls'] for d in items}
    missing = [c for c in order if c not in found]
    return plan, missing, not_fitting + extra, ignored


def _plan_once(items, tip_offset_xy_m, order=MAYO_ORDER, x_start_mm=None, first_index=1,
               prev_cls=None):
    """Dynamic Mayo slots.

    items: list of dicts with at least cls, x_mm, y_mm (position on the pick
    table, used to order parts of one class left to right as the person sees
    them), length_mm, width_mm (footprint; 0 -> DEFAULT_SIZE_MM).
    Returns (plan, missing, not_fitting, ignored):
      plan: list of dicts = item + slot_x_mm, slot_y_mm (CENTRE of the part
            on the tray), slot_dir_deg (direction its tip must point), index
      missing: classes of `order` not found
      not_fitting: items that found no room (tray full / part too long)
      ignored: items whose class is not in `order`
    x_start_mm: RIGHT EDGE of the last part already on the tray (continuing
    an interrupted run), prev_cls its class: the gap to the first new part
    is added here (gap_between_mm).
    """
    x_left, x_right, y_top, y_bottom = tray_inner_rect_mm(tip_offset_xy_m)
    if x_start_mm is not None:
        x_left = max(x_left, x_start_mm)
    usable_w = x_right - x_left
    usable_h = y_top - y_bottom
    tip_dir = 90.0 if TIPS_TOWARD == 'top' else -90.0

    known = [d for d in items if d['cls'] in order]
    ignored = [d for d in items if d['cls'] not in order]
    # Mayo order; inside a class: left to right for the person (= +X).
    known.sort(key=lambda d: (order.index(d['cls']), d['x_mm']))

    def size(d):
        L0, W0 = DEFAULT_SIZE_MM.get(d['cls'], (150, 20))
        L = d.get('length_mm') or L0
        W = d.get('width_mm') or W0
        W = min(W, MAX_WIDTH_MM.get(d['cls'], W))
        return float(L), float(W)

    # (item, length, width, gap to the neighbour on its LEFT)
    fitting, not_fitting, used = [], [], 0.0
    left_cls = prev_cls if x_start_mm is not None else None
    have_left = x_start_mm is not None
    for d in known:
        L, W = size(d)
        g = gap_between_mm(left_cls, d['cls']) if have_left else 0.0
        if L > usable_h or used + g + W > usable_w:
            not_fitting.append(d)
            continue
        fitting.append((d, L, W, g))
        used += g + W
        left_cls, have_left = d['cls'], True

    plan, x = [], x_left
    if CENTRE_ROW and x_start_mm is None and fitting:
        # Fresh tray: centre the row between the side margins (spare room
        # split left / right instead of all of it on the right).
        x += max(0.0, (usable_w - used) / 2.0)
    for i, (d, L, W, g) in enumerate(fitting):
        x += g
        # Handles on one common line at the person's edge, tips toward top.
        if TIPS_TOWARD == 'top':
            cy = y_bottom + L / 2.0
        else:
            cy = y_top - L / 2.0
        p = dict(d)
        p.update(slot_x_mm=x + W / 2.0, slot_y_mm=cy, slot_dir_deg=tip_dir,
                 slot_len_mm=L, slot_w_mm=W, index=first_index + i,
                 right_edge_mm=x + W)
        plan.append(p)
        x += W
    found = {d['cls'] for d in known}
    missing = [c for c in order if c not in found]
    return plan, missing, not_fitting, ignored


def place_target(mid_mm, tip_dir_deg, grasp_mm, slot_mm, slot_dir_deg,
                 pick_turn_deg, has_tip):
    """Where the fingertips must release the part, and the wrist turn there.

    mid_mm: centre of the part (middle of its length) on the pick table
    tip_dir_deg: direction of its long axis toward the tip (base frame)
    grasp_mm: grasp point (fingertip centre) on the pick table
    slot_mm / slot_dir_deg: centre of the part on the tray / tip direction
    pick_turn_deg: wrist turn used at the pick (pick_pose_for_yaw)
    has_tip: False -> the part may go either way round: the direction with
             the smaller wrist turn is used.
    The held part turns with the wrist about the vertical, so the grasp
    point keeps its place on the part.
    Returns (tip_x_mm, tip_y_mm, place_turn_deg, flipped)."""
    def solve(slot_dir):
        delta = wrap180(slot_dir - tip_dir_deg)
        gx, gy = grasp_mm[0] - mid_mm[0], grasp_mm[1] - mid_mm[1]
        rx, ry = _rot(gx, gy, delta)
        return (slot_mm[0] + rx, slot_mm[1] + ry, wrap180(pick_turn_deg + delta))

    a = solve(slot_dir_deg)
    if has_tip:
        return a + (False,)
    b = solve(slot_dir_deg + 180.0)
    return (a + (False,)) if abs(a[2]) <= abs(b[2]) else (b + (True,))


def tip_direction(widths_at_ends, cls):
    """Pick which way along the axis the tip lies.
    widths_at_ends: (width at the -s end, width at the +s end).
    Returns +1 / -1 (tip toward +s / -s), or 0 when unknown/symmetric."""
    rule = TIP_END.get(cls)
    w_neg, w_pos = widths_at_ends
    if rule is None or min(w_neg, w_pos) <= 0:
        return 0
    if max(w_neg, w_pos) / min(w_neg, w_pos) < TIP_MIN_RATIO:
        return 0
    pos_is_wide = w_pos > w_neg
    if rule == 'wide':
        return 1 if pos_is_wide else -1
    return -1 if pos_is_wide else 1
