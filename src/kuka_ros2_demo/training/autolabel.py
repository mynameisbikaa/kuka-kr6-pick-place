#!/usr/bin/env python3
"""
Draft segmentation labels for new images, so you only CORRECT polygons
instead of drawing every one:

  - the existing classes (black_screw, clamp, golden_screw, hinge, marker,
    washer) are labelled by the current model, best_v2.pt
  - the new classes (scissors, pen by default) are labelled by YOLOE, an
    open-vocabulary segmenter prompted with the class names as text

Output is a YOLO-seg dataset (images/ + labels/ + data.yaml) plus a
preview/ folder with every draft drawn on the image. The drafts WILL contain
mistakes (pen vs. golden_screw especially) -- open the dataset in CVAT /
Label Studio / Roboflow (all import "YOLO segmentation" format) and fix
them before training. Images with no detections are kept with an empty
label file: they become background images.

  ~/yolo-env/bin/python autolabel.py --images ~/kuka_dataset/raw \
      --out ~/kuka_dataset/draft --new-classes scissors pen
"""

import argparse
import os
import shutil

import cv2
import numpy as np
from ultralytics import YOLO, YOLOE

DEFAULT_WEIGHTS = os.path.expanduser('~/kuka_ws/src/kuka_ros2_demo/data/best_v2.pt')


def polygons(result, conf):
    """(class_idx_in_model, normalized polygon) pairs above conf."""
    if result.masks is None:
        return []
    out = []
    for cls, c, poly in zip(result.boxes.cls, result.boxes.conf, result.masks.xyn):
        if float(c) >= conf and len(poly) >= 3:
            out.append((int(cls), poly))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--images', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--weights', default=DEFAULT_WEIGHTS)
    ap.add_argument('--new-classes', nargs='*', default=['scissors', 'pen'])
    ap.add_argument('--conf-old', type=float, default=0.5)
    ap.add_argument('--conf-new', type=float, default=0.3)
    ap.add_argument('--yoloe', default='yoloe-11s-seg.pt')
    args = ap.parse_args()

    old = YOLO(args.weights)
    old_names = [old.names[i] for i in range(len(old.names))]
    names = old_names + [n for n in args.new_classes if n not in old_names]

    new = None
    if args.new_classes:
        new = YOLOE(args.yoloe)
        new.set_classes(args.new_classes, new.get_text_pe(args.new_classes))

    for sub in ('images', 'labels', 'preview'):
        os.makedirs(os.path.join(args.out, sub), exist_ok=True)

    files = sorted(f for f in os.listdir(args.images) if f.lower().endswith(('.jpg', '.jpeg', '.png')))
    counts = {n: 0 for n in names}
    for f in files:
        src = os.path.join(args.images, f)
        img = cv2.imread(src)
        h, w = img.shape[:2]
        labels = [(names.index(old_names[c]), p) for c, p in
                  polygons(old(img, verbose=False, device='cpu')[0], args.conf_old)]
        if new is not None:
            labels += [(names.index(args.new_classes[c]), p) for c, p in
                       polygons(new(img, verbose=False, device='cpu')[0], args.conf_new)]

        shutil.copy(src, os.path.join(args.out, 'images', f))
        stem = os.path.splitext(f)[0]
        with open(os.path.join(args.out, 'labels', stem + '.txt'), 'w') as fh:
            for c, poly in labels:
                fh.write(f'{c} ' + ' '.join(f'{v:.6f}' for v in poly.flatten()) + '\n')
                counts[names[c]] += 1

        preview = img.copy()
        for c, poly in labels:
            pts = (poly * [w, h]).astype(np.int32)
            cv2.polylines(preview, [pts], True, (0, 255, 0), 2)
            cv2.putText(preview, names[c], tuple(pts[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        cv2.imwrite(os.path.join(args.out, 'preview', f), preview)

    with open(os.path.join(args.out, 'data.yaml'), 'w') as fh:
        fh.write(f'path: {os.path.abspath(args.out)}\ntrain: images\nval: images\n')
        fh.write('names:\n' + ''.join(f'  {i}: {n}\n' for i, n in enumerate(names)))

    print(f'{len(files)} images -> {args.out}')
    print('draft instances per class:', counts)
    print('REVIEW AND FIX THE LABELS before training (see preview/).')


if __name__ == '__main__':
    main()
