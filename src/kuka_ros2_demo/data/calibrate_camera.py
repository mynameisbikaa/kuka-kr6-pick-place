#!/usr/bin/env python3
"""Lens calibration (intrinsics) of the wrist camera with a printed
chessboard -- replaces the borrowed C310 numbers for the C270 (2026-12-02).

The camera stays on the robot; hold the board UNDER it (or put it on the
table and tilt it) and take 15-25 views:
  * whole board visible, flat (glued on cardboard),
  * cover the WHOLE frame -- centre, all four corners, all edges,
  * tilt the board 20-40 deg in different directions in some views,
  * hold still when saving (no motion blur).

Keys:  SPACE = save this view (only if the board is found)
       a     = auto: save whenever the board is found and has moved
       c     = calibrate with the saved views, write the result
       q/Esc = quit
Saved views go to data/calib_views_<date>/ so the calibration can be
re-run without the camera:  calibrate_camera.py --from-dir <dir>

Only the inner-corner count matters for intrinsics; the square size only
scales the (unused) board poses, so a print that is not exactly 100 %
is fine. The board must be FLAT.

Usage: ~/kuka_venv/bin/python calibrate_camera.py [--device DEV]
          [--cols 9 --rows 6] [--square-mm 25] [--from-dir DIR]
"""
import argparse
import datetime
import glob
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_DEVICE = '/dev/v4l/by-id/usb-046d_0825_22A4D010-video-index0'  # C270
W, H = 640, 480   # MUST match what detect_node / vision_node use
SUBPIX = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-3)


def find_board(gray, size, fast=False):
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    if fast:
        flags |= cv2.CALIB_CB_FAST_CHECK
    ok, corners = cv2.findChessboardCorners(gray, size, flags)
    if not ok:
        return None
    return cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), SUBPIX)


def board_points(size, square_mm):
    obj = np.zeros((size[0] * size[1], 3), np.float32)
    obj[:, :2] = np.mgrid[0:size[0], 0:size[1]].T.reshape(-1, 2) * square_mm
    return obj


def calibrate(views, size, square_mm, image_size):
    """views: list of (name, corners). Returns dict or None."""
    obj = board_points(size, square_mm)
    names = [v[0] for v in views]
    img_pts = [v[1] for v in views]
    if len(img_pts) < 8:
        print(f'Only {len(img_pts)} views -- need at least 8 (15-25 is better).')
        return None

    def run(pts):
        rms, k, d, rv, tv = cv2.calibrateCamera(
            [obj] * len(pts), pts, image_size, None, None)
        errs = []
        for p, r, t in zip(pts, rv, tv):
            proj, _ = cv2.projectPoints(obj, r, t, k, d)
            # OpenCV 5 returns corners as (N, 2), projectPoints as (N, 1, 2).
            diff = proj.reshape(-1, 2) - p.reshape(-1, 2)
            errs.append(float(np.sqrt(np.mean(np.sum(diff ** 2, axis=1)))))
        return rms, k, d, errs

    rms, k, d, errs = run(img_pts)
    # Drop clear outliers (blurred / bent views) once and redo.
    med = float(np.median(errs))
    keep = [i for i, e in enumerate(errs) if e <= max(3 * med, 0.5)]
    dropped = [names[i] for i in range(len(names)) if i not in keep]
    if dropped and len(keep) >= 8:
        print(f'Dropping {len(dropped)} outlier view(s): {", ".join(dropped)}')
        img_pts = [img_pts[i] for i in keep]
        names = [names[i] for i in keep]
        rms, k, d, errs = run(img_pts)

    # Coverage: how much of the frame the corners reached.
    allp = np.concatenate(img_pts).reshape(-1, 2)
    cov = np.zeros((4, 4), bool)
    for x, y in allp:
        cov[min(3, int(y / image_size[1] * 4)), min(3, int(x / image_size[0] * 4))] = True
    return dict(rms=rms, K=k, D=d.ravel(), errs=errs, names=names,
                coverage=int(cov.sum()), n=len(img_pts))


def report_and_save(res, image_size, out_dir):
    k, d = res['K'], res['D']
    print('\n=== Calibration result ===')
    print(f'views used: {res["n"]}   RMS reprojection error: {res["rms"]:.3f} px '
          '(good < 0.5, ok < 1.0)')
    print(f'frame coverage: {res["coverage"]}/16 cells of a 4x4 grid '
          '(want 16 -- corners of the frame matter most)')
    worst = sorted(zip(res['errs'], res['names']), reverse=True)[:3]
    print('worst views: ' + ', '.join(f'{n} {e:.2f}px' for e, n in worst))
    print(f'fx={k[0,0]:.2f} fy={k[1,1]:.2f} cx={k[0,2]:.2f} cy={k[1,2]:.2f}')
    print('dist (k1 k2 p1 p2 k3) = ' + ' '.join(f'{v:.5f}' for v in d[:5]))
    print('\nFor camera_geometry.py:')
    print('CAMERA_MATRIX = np.array([')
    for row in k:
        print('    [' + ', '.join(repr(float(v)) for v in row) + '],')
    print('])')
    print('DIST_COEFFS = np.array([' + ', '.join(repr(float(v)) for v in d[:5]) + '])')

    stamp = datetime.datetime.now().strftime('%Y-%m-%d_%H%M%S')
    path = os.path.join(out_dir, f'c270_calibration_{stamp}.yaml')
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_WRITE)
    fs.write('camera', 'Logitech C270 (wrist)')
    fs.write('image_width', image_size[0])
    fs.write('image_height', image_size[1])
    fs.write('camera_matrix', k)
    fs.write('distortion_coefficients', np.asarray(d[:5]).reshape(1, -1))
    fs.write('rms_px', float(res['rms']))
    fs.write('views', int(res['n']))
    fs.release()
    print(f'\nSaved {path}')
    print('NOT applied automatically -- camera_geometry.py still has the old numbers.')


def load_dir(view_dir, size):
    views, image_size = [], None
    for p in sorted(glob.glob(os.path.join(view_dir, '*.png'))):
        img = cv2.imread(p)
        if img is None:
            continue
        image_size = (img.shape[1], img.shape[0])
        c = find_board(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), size)
        print(f'{os.path.basename(p)}: {"board found" if c is not None else "NO board"}')
        if c is not None:
            views.append((os.path.basename(p), c))
    return views, image_size


def live(args, size):
    cap = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, W)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, H)
    if not cap.isOpened():
        sys.exit(f'Could not open {args.device} (is detect_node / vision_node running?)')
    view_dir = os.path.join(HERE, 'calib_views_' + datetime.date.today().isoformat())
    os.makedirs(view_dir, exist_ok=True)
    views = load_dir(view_dir, size)[0]
    if views:
        print(f'Continuing with {len(views)} views already in {view_dir}')
    auto, last_centre = False, None
    win = 'calibrate (SPACE save, a auto, c calibrate, q quit)'
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        if (frame.shape[1], frame.shape[0]) != (W, H):
            sys.exit(f'Camera gives {frame.shape[1]}x{frame.shape[0]}, expected {W}x{H}')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners = find_board(gray, size, fast=True)
        show = frame.copy()
        # Where earlier views put the board -- fill the whole frame.
        for _, c in views:
            for x, y in c.reshape(-1, 2)[::4]:
                cv2.circle(show, (int(x), int(y)), 2, (0, 200, 255), -1)
        if corners is not None:
            cv2.drawChessboardCorners(show, size, corners, True)
        sharp = cv2.Laplacian(gray, cv2.CV_64F).var()
        txt = (f'views {len(views)}  board {"YES" if corners is not None else "no"}'
               f'  sharp {sharp:.0f}  {"AUTO" if auto else ""}')
        cv2.putText(show, txt, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(show, txt, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
        cv2.imshow(win, show)
        key = cv2.waitKey(1) & 0xFF

        save = False
        if corners is not None:
            centre = corners.reshape(-1, 2).mean(axis=0)
            if key == ord(' '):
                save = True
            elif auto and (last_centre is None or np.linalg.norm(centre - last_centre) > 60):
                save = True
        if save:
            name = f'view_{len(views) + 1:02d}.png'
            cv2.imwrite(os.path.join(view_dir, name), frame)   # raw frame
            views.append((name, find_board(gray, size)))
            last_centre = centre
            print(f'saved {name} ({len(views)} views)')
        if key == ord('a'):
            auto = not auto
            print('auto', 'ON' if auto else 'OFF')
        elif key == ord('c'):
            res = calibrate(views, size, args.square_mm, (W, H))
            if res:
                report_and_save(res, (W, H), HERE)
        elif key in (ord('q'), 27):
            break
    cap.release()
    cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--device', default=DEFAULT_DEVICE)
    ap.add_argument('--cols', type=int, default=9, help='inner corners across')
    ap.add_argument('--rows', type=int, default=6, help='inner corners down')
    ap.add_argument('--square-mm', type=float, default=25.0)
    ap.add_argument('--from-dir', help='calibrate from saved views, no camera')
    args = ap.parse_args()
    size = (args.cols, args.rows)
    if args.from_dir:
        views, image_size = load_dir(args.from_dir, size)
        res = calibrate(views, size, args.square_mm, image_size)
        if res:
            report_and_save(res, image_size, HERE)
    else:
        live(args, size)


if __name__ == '__main__':
    main()
