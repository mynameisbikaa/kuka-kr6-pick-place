#!/usr/bin/env python3
"""
Capture + label training images for NEW classes with zero manual drawing.

The plate is a uniform, static background and the camera never moves at the
park pose, so anything that differs from an EMPTY-table reference frame is
the object you put there. Its outline becomes the segmentation polygon.

Workflow (vision nodes stopped, arm at park):
  1. Clear the plate (markers stay), start the script -> it grabs the
     reference.
  2. Put ONLY objects of one class on the plate (1-2 pens, say), and either
     press SPACE for each shot, or use --interval to shoot automatically
     while you move/rotate them between shots. Keep your hand out of frame
     at the shot moment (the countdown is printed).
  3. Repeat with --label scissors, and once with --label none and the OTHER
     parts (screws, washer, hinge) on the plate: those frames get empty
     labels and teach the model "a golden screw is not a pen".

  ~/yolo-env/bin/python capture_autolabel.py --label pen --count 60 --interval 3
  ~/yolo-env/bin/python capture_autolabel.py --label scissors --count 60 --interval 3
  ~/yolo-env/bin/python capture_autolabel.py --label none --count 25 --interval 3

2026-12-07: shoots at 1280x960 (the C270's full sensor view; 640x480 is a
1.74x smaller crop of it, parts were only 6-12 px wide) into
~/kuka_dataset/tools7_hd. --width 640 --height 480 --out ~/kuka_dataset/tools7
gives the old behaviour. Pixel defaults (--min-area, --close, --shift-px)
are for 1280x960.

Output: <out>/{images,labels,preview}/ + data.yaml -- directly
usable by train.py. CHECK preview/: a frame whose outline is wrong (shadow,
glare blob) should just be deleted (image + label).
"""

import argparse
import os
import time

import cv2
import numpy as np

# scissors/pen first: same ids as the older datasets (new/, merged_internet/)
CLASSES = ['scissors', 'pen', 'needle_file', 'modeling_tool', 'hex_key', 'tweezers', 'spatula']
DEFAULT_CAMERA = '/dev/v4l/by-id/usb-046d_0825_22A4D010-video-index0'  # 2026-12-02: C270 on the wrist (was C310)


def grab(cap, n=1):
    frames = []
    for _ in range(n):
        for _ in range(3):
            cap.grab()
        ok, f = cap.read()
        if ok:
            frames.append(f)
    return frames


def object_polygons(frame, reference, diff_thresh, min_area, close_px=7, frag_ratio=0.25,
                    shift_px=2):
    """Contours of everything that differs from the empty-table reference.

    Shift-tolerant: a pixel only counts as changed if its colour is outside
    the range of the reference within +-shift_px. So marker edges and the
    gripper edge stay quiet when the camera/gripper moves a pixel or two,
    while a thin part on the plain plate still stands out."""
    a = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2LAB), (5, 5), 0).astype(np.int16)
    b = cv2.GaussianBlur(cv2.cvtColor(reference, cv2.COLOR_BGR2LAB), (5, 5), 0)
    k = np.ones((2 * shift_px + 1, 2 * shift_px + 1), np.uint8)
    b_hi = cv2.dilate(b, k).astype(np.int16)
    b_lo = cv2.erode(b, k).astype(np.int16)
    diff = np.maximum(a - b_hi, b_lo - a).clip(0, 255).max(axis=2).astype(np.uint8)
    mask = (diff > diff_thresh).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    # big close joins a thin shaft/tip to its handle (needle file, hex key, tweezers)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((close_px, close_px), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = [c for c in contours if cv2.contourArea(c) >= min_area]
    if not contours:
        return []
    biggest = max(cv2.contourArea(c) for c in contours)
    # Drop small glare/noise blobs next to a real object
    contours = [c for c in contours if cv2.contourArea(c) >= frag_ratio * biggest]
    return [cv2.approxPolyDP(c, 1.0, True).reshape(-1, 2) for c in contours]


def take_reference(cap, out):
    """Median of 15 frames of the empty plate; also saved under reference/."""
    reference = np.median(np.stack(grab(cap, 15)), axis=0).astype(np.uint8)
    cv2.imwrite(os.path.join(out, 'reference', time.strftime('%Y%m%d_%H%M%S.jpg')), reference)
    print('  empty-table reference taken')
    return reference


def adjust_thresh(key, args):
    """'+' = more sensitive (lower threshold), '-' = less. True if handled."""
    if key in (ord('+'), ord('=')):
        args.diff_thresh = max(5, args.diff_thresh - 2)
    elif key in (ord('-'), ord('_')):
        args.diff_thresh = min(100, args.diff_thresh + 2)
    elif key == ord(']'):      # join pieces further apart (shiny part split in two)
        args.close = min(81, args.close + 4)
    elif key == ord('['):
        args.close = max(3, args.close - 4)
    else:
        return False
    print(f'  diff-thresh = {args.diff_thresh}  close = {args.close}')
    return True


def live_wait(cap, text, reference=None, polys_of=None, args=None):
    """Show the camera until Enter/SPACE is pressed in the window (q = quit).
    With a reference, outline what currently differs from the empty table."""
    print(text + '  (press Enter in the camera window)')
    while True:
        frame = grab(cap)[0]
        view = frame.copy()
        if reference is not None:
            polys = polys_of(frame)
            cv2.polylines(view, [p.astype(np.int32) for p in polys], True, (0, 255, 0), 2)
            cv2.putText(view, f'+/- sens. {args.diff_thresh}  [ ] join pieces {args.close}', (15, 130),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
        cv2.putText(view, text, (15, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
        cv2.putText(view, 'Enter = continue   q = quit', (15, 85),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
        cv2.imshow('capture', view)
        key = cv2.waitKey(30) & 0xFF
        if key in (13, 10, ord(' ')):
            return
        if args is not None and adjust_thresh(key, args):
            continue
        if key == ord('q'):
            cap.release()
            cv2.destroyAllWindows()
            raise SystemExit('quit')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', required=True, choices=CLASSES + ['none'])
    ap.add_argument('--out', default=os.path.expanduser('~/kuka_dataset/tools7_hd'))
    ap.add_argument('--width', type=int, default=1280)
    ap.add_argument('--height', type=int, default=960)
    ap.add_argument('--camera', default=DEFAULT_CAMERA)
    ap.add_argument('--count', type=int, default=50)
    ap.add_argument('--interval', type=float, default=0.0,
                    help='seconds between automatic shots; 0 = press SPACE (needs a display)')
    ap.add_argument('--diff-thresh', type=int, default=30)
    ap.add_argument('--min-area', type=int, default=360, help='pixels (120 at 640x480)')
    ap.add_argument('--close', type=int, default=13, help='px; larger (25) joins thin parts (7 / 15 at 640x480)')
    ap.add_argument('--frag-ratio', type=float, default=0.25,
                    help='drop pieces smaller than this x the biggest; 0 keeps all')
    ap.add_argument('--max-objects', type=int, default=0,
                    help='refuse to save a frame with more outlines than this (0 = no limit)')
    ap.add_argument('--min-gap', type=float, default=1.0,
                    help='seconds between saves (holding SPACE does not flood)')
    ap.add_argument('--shift-px', type=int, default=3,
                    help='ignore camera/gripper shifts up to this many pixels (marker edges)')
    args = ap.parse_args()

    def polys_of(frame):
        return object_polygons(frame, reference, args.diff_thresh, args.min_area,
                               args.close, args.frag_ratio, args.shift_px)

    cam = args.camera
    if not cam.isdigit():
        # OpenCV 5 V4L2 cannot open by path: /dev/v4l/by-id/... -> /dev/videoN -> N
        real = os.path.realpath(cam)
        if real.startswith('/dev/video') and real[10:].isdigit():
            cam = real[10:]
    cam = int(cam) if cam.isdigit() else cam
    cap = cv2.VideoCapture(cam, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise SystemExit(f'Cannot open camera {args.camera} -- is a vision node still running?')
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))   # YUYV is 7.5 fps at 1280x960
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    first = grab(cap, 5)
    if not first or first[-1].shape[:2] != (args.height, args.width):
        got = first[-1].shape[:2] if first else None
        raise SystemExit(f'Camera did not give {args.width}x{args.height} (got {got})')
    print(f'Camera at {args.width}x{args.height}')
    cv2.namedWindow('capture', cv2.WINDOW_NORMAL)
    cv2.resizeWindow('capture', 1120, 840)

    for sub in ('images', 'labels', 'preview', 'reference'):
        os.makedirs(os.path.join(args.out, sub), exist_ok=True)
    with open(os.path.join(args.out, 'data.yaml'), 'w') as fh:
        fh.write(f'path: {args.out}\ntrain: images\nval: images\nnames:\n')
        fh.write(''.join(f'  {i}: {n}\n' for i, n in enumerate(CLASSES)))

    gui = args.interval <= 0
    if gui:
        live_wait(cap, 'Clear the plate (markers stay), hands out of view')
    else:
        input('Clear the plate (markers stay), keep hands out of view, press Enter...')
    reference = take_reference(cap, args.out)
    noise = polys_of(grab(cap)[0])
    if noise:
        print(f'WARNING: empty table already shows {len(noise)} changed region(s) -- '
              f'flickering light? Raise --diff-thresh.')

    what = args.label if args.label != 'none' else 'the OTHER parts'
    if gui:
        live_wait(cap, f'Put {what} on the plate', reference, polys_of, args)
    else:
        input(f'Put {what} on the plate, press Enter...')
    saved = 0
    last_save = 0.0
    while saved < args.count:
        if gui:
            frame = grab(cap)[0]
            polys = polys_of(frame)
            view = frame.copy()
            cv2.polylines(view, [p.astype(np.int32) for p in polys], True, (0, 255, 0), 2)
            cv2.putText(view, f'{args.label}: {saved}/{args.count}  SPACE=save q=quit', (15, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 255, 0), 2)
            cv2.putText(view, f'+/- sens. {args.diff_thresh}  [ ] join pieces {args.close}  r = new empty table',
                        (15, 85), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
            too_many = args.max_objects and len(polys) > args.max_objects
            if too_many:
                cv2.putText(view, f'{len(polys)} objects > {args.max_objects}: will NOT save', (15, 130),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 0, 255), 2)
            cv2.imshow('capture', view)
            key = cv2.waitKey(30) & 0xFF
            if key == ord('q'):
                break
            adjust_thresh(key, args)
            if key == ord('r'):
                live_wait(cap, 'NEW EMPTY TABLE: clear the plate, hands out')
                reference = take_reference(cap, args.out)
                live_wait(cap, f'Put {what} on the plate', reference, polys_of, args)
                continue
            if key != ord(' '):
                continue
            if time.time() - last_save < args.min_gap:
                continue  # SPACE held down / auto-repeat
            if too_many:
                print(f'\n  {len(polys)} objects > --max-objects {args.max_objects} -- not saved')
                continue
        else:
            for t in range(int(args.interval), 0, -1):
                print(f'  move the object... shot in {t}', end='\r', flush=True)
                time.sleep(1)
            frame = grab(cap)[0]
            polys = polys_of(frame)

        if args.label != 'none' and not polys:
            print('\n  nothing found vs. reference -- not saved')
            continue

        h, w = frame.shape[:2]
        stem = f'{args.label}_{time.strftime("%Y%m%d_%H%M%S")}_{saved:03d}'
        cv2.imwrite(os.path.join(args.out, 'images', stem + '.jpg'), frame)
        with open(os.path.join(args.out, 'labels', stem + '.txt'), 'w') as fh:
            if args.label != 'none':
                cls = CLASSES.index(args.label)
                for p in polys:
                    fh.write(f'{cls} ' + ' '.join(f'{x / w:.6f} {y / h:.6f}' for x, y in p) + '\n')
        preview = frame.copy()
        if args.label != 'none':
            cv2.polylines(preview, [p.astype(np.int32) for p in polys], True, (0, 255, 0), 2)
        cv2.imwrite(os.path.join(args.out, 'preview', stem + '.jpg'), preview)
        saved += 1
        last_save = time.time()
        print(f'\n  saved {stem}: {len(polys) if args.label != "none" else 0} object(s)')

    cap.release()
    cv2.destroyAllWindows()
    print(f'{saved} images -> {args.out}. Check preview/ before training.')


if __name__ == '__main__':
    main()
