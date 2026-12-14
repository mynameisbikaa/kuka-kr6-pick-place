#!/usr/bin/env python3
"""Box-level precision/recall of scissors/pen models on a YOLO-seg val split,
plus false positives on empty table frames.
  compare.py --val DIR/val --table DIR --models a.pt b.pt
"""
import argparse, glob, os
import numpy as np
from ultralytics import YOLO

NAMES = ['scissors', 'pen']


def gt_boxes(lab, w, h):
    out = []
    for l in open(lab):
        p = l.split()
        if not p: continue
        xy = np.array(p[1:], float).reshape(-1, 2) * [w, h]
        out.append((NAMES[int(p[0])], *xy.min(0), *xy.max(0)))
    return out


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    u = (a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - ix*iy
    return ix*iy / u if u else 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--val'); ap.add_argument('--table'); ap.add_argument('--models', nargs='+')
    ap.add_argument('--conf', type=float, default=0.35)
    a = ap.parse_args()
    imgs = sorted(glob.glob(os.path.join(a.val, 'images', '*')))
    for mp in a.models:
        m = YOLO(mp); known = set(m.names.values()) & set(NAMES)
        st = {n: [0, 0, 0] for n in known}  # tp, fp, fn
        for f in imgs:
            r = m(f, conf=a.conf, verbose=False)[0]
            h, w = r.orig_shape
            gts = [g for g in gt_boxes(f.replace('/images/', '/labels/').rsplit('.', 1)[0] + '.txt', w, h) if g[0] in known]
            dets = [(m.names[int(c)], b) for c, b in zip(r.boxes.cls.tolist(), r.boxes.xyxy.tolist()) if m.names[int(c)] in known]
            used = set()
            for n, b in dets:
                best = max(((iou(b, g[1:]), i) for i, g in enumerate(gts) if g[0] == n and i not in used), default=(0, -1))
                if best[0] >= 0.5: used.add(best[1]); st[n][0] += 1
                else: st[n][1] += 1
            for i, g in enumerate(gts):
                if i not in used: st[g[0]][2] += 1
        print(f'\n{os.path.basename(mp)}  (conf>={a.conf}, {len(imgs)} val images)')
        for n, (tp, fp, fn) in st.items():
            print(f'  {n:9s} precision {tp/max(tp+fp,1):.2f}  recall {tp/max(tp+fn,1):.2f}  (tp {tp}, fp {fp}, missed {fn})')
        if a.table:
            fps = []
            for f in sorted(glob.glob(os.path.join(a.table, '*.png'))):
                r = m(f, conf=a.conf, verbose=False)[0]
                fps += [f'{os.path.basename(f)}:{m.names[int(c)]}:{s:.2f}' for c, s in zip(r.boxes.cls.tolist(), r.boxes.conf.tolist())]
            print(f'  false positives on empty table frames: {fps or "none"}')


if __name__ == '__main__':
    main()
