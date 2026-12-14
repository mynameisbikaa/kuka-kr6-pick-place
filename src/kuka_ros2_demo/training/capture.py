#!/usr/bin/env python3
"""
Capture training images from the SAME camera, at the SAME park pose, that
vision_detect_node uses -- images from a phone or another angle teach the
model a different scene and barely help.

Stop vision_node / vision_detect_node first (only one process can hold the
camera), move the arm to park, then:

  ~/yolo-env/bin/python capture.py --camera 2 --out ~/kuka_dataset/raw

  SPACE  save frame         q  quit
  Between shots: move / rotate / flip the parts, mix classes, add
  distractors, change the lighting. Also save ~10% frames with NOTHING
  pickable on the plate -- these background images are what stops the model
  inventing hinges and washers in glare.
"""

import argparse
import os
import time

import cv2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--camera', type=int, default=2)
    ap.add_argument('--out', default=os.path.expanduser('~/kuka_dataset/raw'))
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        raise SystemExit(f'Cannot open camera {args.camera} -- is a vision node still running?')

    saved = len(os.listdir(args.out))
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        view = frame.copy()
        cv2.putText(view, f'saved: {saved}   SPACE=save  q=quit', (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.imshow('capture', view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord(' '):
            path = os.path.join(args.out, time.strftime('%Y%m%d_%H%M%S_') + f'{saved:04d}.jpg')
            cv2.imwrite(path, frame)
            saved += 1
            print('saved', path)
        elif key == ord('q'):
            break
    cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
