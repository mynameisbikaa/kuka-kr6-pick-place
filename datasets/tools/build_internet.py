#!/usr/bin/env python3
"""Build a YOLO-seg dataset (scissors=0, pen=1) from Open Images v5 masks + COCO 2017.

  ~/yolo-env/bin/python build_internet.py --raw ~/kuka_dataset/internet/raw --out ~/kuka_dataset/internet/ds
"""
import argparse, csv, io, json, os, zipfile, concurrent.futures as cf
import cv2, numpy as np, requests

NAMES = ['scissors', 'pen']
OI_CLS = {'/m/01lsmm': 0, '/m/0k1tl': 1}
COCO_SCISSORS = 87
MAX_SIDE = 640


class HttpRangeFile(io.RawIOBase):
    """Seekable read-only view of a remote file via HTTP Range (for zipfile)."""
    def __init__(self, url):
        self.url, self.pos, self.s = url, 0, requests.Session()
        self.size = int(self.s.head(url).headers['content-length'])
    def seekable(self): return True
    def readable(self): return True
    def tell(self): return self.pos
    def seek(self, off, whence=0):
        self.pos = {0: off, 1: self.pos + off, 2: self.size + off}[whence]
        return self.pos
    def readinto(self, b):
        if self.pos >= self.size: return 0
        end = min(self.pos + len(b), self.size) - 1
        data = self.s.get(self.url, headers={'Range': f'bytes={self.pos}-{end}'}).content
        b[:len(data)] = data
        self.pos += len(data)
        return len(data)


def mask_to_polys(mask):
    """Binary mask -> list of normalised polygons (largest pieces only)."""
    h, w = mask.shape
    cs, _ = cv2.findContours((mask > 0).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cs = [c for c in cs if cv2.contourArea(c) > 0.0005 * h * w]
    polys = []
    for c in sorted(cs, key=cv2.contourArea, reverse=True)[:3]:
        c = cv2.approxPolyDP(c, 0.002 * cv2.arcLength(c, True), True).reshape(-1, 2)
        if len(c) >= 3:
            polys.append([(x / w, y / h) for x, y in c])
    return polys


def fetch_image(url, dst):
    if os.path.exists(dst): return True
    for _ in range(4):
        try:
            r = requests.get(url, timeout=30)
            break
        except requests.RequestException:
            r = None
    if r is None or r.status_code != 200: return False
    img = cv2.imdecode(np.frombuffer(r.content, np.uint8), cv2.IMREAD_COLOR)
    if img is None: return False
    s = MAX_SIDE / max(img.shape[:2])
    if s < 1: img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    cv2.imwrite(dst, img, [cv2.IMWRITE_JPEG_QUALITY, 92])
    return True


def open_images(raw, labels):
    rows = list(csv.reader(open(os.path.join(raw, 'train-seg-filtered.csv'))))
    by_zip = {}
    for r in rows:
        by_zip.setdefault(r[0][0], []).append(r)
    for ch, rs in sorted(by_zip.items()):
        zf = zipfile.ZipFile(io.BufferedReader(HttpRangeFile(
            f'https://storage.googleapis.com/openimages/v5/train-masks/train-masks-{ch}.zip'), 1 << 16))
        for r in rs:
            m = cv2.imdecode(np.frombuffer(zf.read(r[0]), np.uint8), cv2.IMREAD_GRAYSCALE)
            for p in mask_to_polys(m):
                labels.setdefault(('oi', r[1]), []).append((OI_CLS[r[2]], p))
        print(f'OI masks zip {ch}: {len(rs)}', flush=True)


def coco(raw, labels, sizes):
    zf = zipfile.ZipFile(os.path.join(raw, 'coco_ann.zip'))
    for split in ('train2017', 'val2017'):
        d = json.load(zf.open(f'annotations/instances_{split}.json'))
        imgs = {i['id']: i for i in d['images']}
        for a in d['annotations']:
            if a['category_id'] != COCO_SCISSORS or a['iscrowd']: continue
            im = imgs[a['image_id']]
            key = ('coco', f"{split}/{im['file_name']}")
            for seg in a['segmentation']:
                pts = np.array(seg).reshape(-1, 2) / [im['width'], im['height']]
                if len(pts) >= 3:
                    labels.setdefault(key, []).append((0, [tuple(p) for p in pts]))
        print(f'COCO {split}: {sum(1 for k in labels if k[0]=="coco")} images so far', flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--raw', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--only', choices=['coco', 'oi'], default='')
    args = ap.parse_args()
    labels = {}
    if args.only != 'oi': coco(args.raw, labels, None)
    if args.only != 'coco': open_images(args.raw, labels)
    os.makedirs(f'{args.out}/images', exist_ok=True)
    os.makedirs(f'{args.out}/labels', exist_ok=True)

    def job(item):
        (src, ref), objs = item
        stem = f"{src}_{os.path.basename(ref).split('.')[0]}"
        url = (f'http://images.cocodataset.org/{ref}' if src == 'coco'
               else f'https://open-images-dataset.s3.amazonaws.com/train/{ref}.jpg')
        if not fetch_image(url, f'{args.out}/images/{stem}.jpg'): return 0
        with open(f'{args.out}/labels/{stem}.txt', 'w') as fh:
            for c, p in objs:
                fh.write(f'{c} ' + ' '.join(f'{min(max(x,0),1):.5f} {min(max(y,0),1):.5f}' for x, y in p) + '\n')
        return 1
    with cf.ThreadPoolExecutor(16) as ex:
        ok = sum(ex.map(job, labels.items()))
    with open(f'{args.out}/data.yaml', 'w') as fh:
        fh.write('names:\n' + ''.join(f'  {i}: {n}\n' for i, n in enumerate(NAMES)))
    print(f'{ok}/{len(labels)} images written to {args.out}')


if __name__ == '__main__':
    main()
