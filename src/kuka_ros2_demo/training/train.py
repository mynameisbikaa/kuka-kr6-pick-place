#!/usr/bin/env python3
"""
Fine-tune the hardware segmenter with new classes (scissors, pen) WITHOUT
forgetting the old ones.

Merges one or more reviewed YOLO-seg datasets (the ORIGINAL v2 dataset +
your new, corrected images) into one, splits 85/15 train/val, and trains.
Class lists are unified by NAME, so datasets with different class orders
merge correctly.

  ~/yolo-env/bin/python train.py \
      --datasets ~/kuka_dataset/original_v2 ~/kuka_dataset/draft \
      --out ~/kuka_dataset/merged --name hardware_v3

Each dataset dir needs data.yaml (with names) and images/ + labels/ (or
train/ and valid/ subsets with their own images/ + labels/).

What changed vs. the v2 run (see the checkpoint's train_args):
  - degrees=180, flipud=0.5: the camera looks straight down, parts lie at
    ANY rotation. v2 trained with degrees=0 / flipud=0 and only ever saw the
    orientations in the photos.
  - epochs=150, patience=40: v2 stopped at epoch 45 of 200 with metrics
    still rising (best epoch == last epoch) -- it was cut short, not
    converged.
  - yolo11s-seg base by default: nano is weak on small, shiny parts at
    640x480. Pass --model best_v2.pt to start from the current weights
    instead (head is re-initialised for the new class count either way).
"""

import argparse
import os
import random
import shutil

import yaml
from ultralytics import YOLO

IMG_EXT = ('.jpg', '.jpeg', '.png', '.bmp')


def subsets(root):
    """(images_dir, labels_dir) pairs inside one dataset dir."""
    pairs = []
    for sub in ('', 'train', 'valid', 'val', 'test'):
        img = os.path.join(root, sub, 'images')
        lab = os.path.join(root, sub, 'labels')
        if os.path.isdir(img):
            pairs.append((img, lab))
    return pairs


def load_names(root):
    with open(os.path.join(root, 'data.yaml')) as fh:
        names = yaml.safe_load(fh)['names']
    return [names[i] for i in sorted(names)] if isinstance(names, dict) else list(names)


def merge(datasets, out, val_frac, seed):
    names = []
    for d in datasets:
        names += [n for n in load_names(d) if n not in names]

    items = []  # (image_path, remapped label lines)
    for d in datasets:
        remap = {i: names.index(n) for i, n in enumerate(load_names(d))}
        for img_dir, lab_dir in subsets(d):
            for f in sorted(os.listdir(img_dir)):
                if not f.lower().endswith(IMG_EXT):
                    continue
                lab = os.path.join(lab_dir, os.path.splitext(f)[0] + '.txt')
                lines = []
                if os.path.exists(lab):
                    for line in open(lab):
                        parts = line.split()
                        if parts:
                            lines.append(' '.join([str(remap[int(parts[0])])] + parts[1:]))
                items.append((os.path.join(img_dir, f), lines))

    random.Random(seed).shuffle(items)
    n_val = max(1, int(len(items) * val_frac))
    if os.path.exists(out):
        shutil.rmtree(out)
    counts = {n: 0 for n in names}
    background = 0
    for i, (img, lines) in enumerate(items):
        split = 'val' if i < n_val else 'train'
        os.makedirs(os.path.join(out, split, 'images'), exist_ok=True)
        os.makedirs(os.path.join(out, split, 'labels'), exist_ok=True)
        dst = f'{i:05d}_{os.path.basename(img)}'
        shutil.copy(img, os.path.join(out, split, 'images', dst))
        with open(os.path.join(out, split, 'labels', os.path.splitext(dst)[0] + '.txt'), 'w') as fh:
            fh.write('\n'.join(lines) + ('\n' if lines else ''))
        background += not lines
        for line in lines:
            counts[names[int(line.split()[0])]] += 1

    data_yaml = os.path.join(out, 'data.yaml')
    with open(data_yaml, 'w') as fh:
        yaml.safe_dump({'path': os.path.abspath(out), 'train': 'train/images', 'val': 'val/images',
                        'names': dict(enumerate(names))}, fh, sort_keys=False)

    print(f'{len(items)} images ({n_val} val, {background} background) -> {out}')
    print('instances per class:', counts)
    thin = [n for n, c in counts.items() if c < 150]
    if thin:
        print(f'WARNING: fewer than ~150 instances for {thin} -- expect weak results there.')
    if background < 0.05 * len(items):
        print('WARNING: <5% background images -- false positives on glare/robot base likely.')
    return data_yaml


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--datasets', nargs='+', required=True)
    ap.add_argument('--out', default=os.path.expanduser('~/kuka_dataset/merged'))
    ap.add_argument('--model', default='yolo11s-seg.pt')
    ap.add_argument('--name', default='hardware_v3')
    ap.add_argument('--epochs', type=int, default=150)
    ap.add_argument('--batch', type=int, default=16)
    ap.add_argument('--imgsz', type=int, default=640,
                    help='1280 for the 1280x960 camera frames (2026-12-07)')
    ap.add_argument('--device', default='0')
    ap.add_argument('--val-frac', type=float, default=0.15)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--install-as', default='',
                    help='copy best.pt into the package data/ dir under this name, '
                         'e.g. scissors_pen.pt (then colcon build)')
    args = ap.parse_args()

    data_yaml = merge(args.datasets, args.out, args.val_frac, args.seed)

    model = YOLO(args.model)
    model.train(
        data=data_yaml, epochs=args.epochs, patience=40, imgsz=args.imgsz, batch=args.batch,
        device=args.device, project=os.path.expanduser('~/kuka_dataset/runs'), name=args.name,
        degrees=180, flipud=0.5, fliplr=0.5, scale=0.3, hsv_v=0.5,
        mosaic=1.0, close_mosaic=15, copy_paste=0.3, seed=args.seed,
    )
    metrics = model.val(data=data_yaml, split='val', device=args.device, imgsz=args.imgsz)
    print('\nPer-class mask mAP50-95:')
    for i, n in metrics.names.items():
        if i < len(metrics.seg.maps):
            print(f'  {n:14s} {metrics.seg.maps[i]:.3f}')

    if args.install_as:
        best = os.path.join(model.trainer.save_dir, 'weights', 'best.pt')
        dst = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data', args.install_as)
        shutil.copy(best, dst)
        print(f'Installed {best} -> {os.path.normpath(dst)}  (now: colcon build --packages-select kuka_ros2_demo)')


if __name__ == '__main__':
    main()
