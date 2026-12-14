# Training results

All three models are YOLO11s-seg. The numbers are the last row of each `results.csv`.

| Model | Date (2026) | Image size | Epochs | Box mAP50 | Box mAP50-95 | Mask mAP50 | Mask mAP50-95 |
|---|---|---|---|---|---|---|---|
| **`tools7_hd_v1`** (current) | 7 Dec | 1280 | 80 | 0.900 | 0.752 | 0.882 | 0.570 |
| `tools7_v1` | 2 Dec | 640 | 150 | 0.843 | 0.672 | 0.817 | 0.484 |
| `scissors_pen_internet` | 28 Oct | 640 | 60 | 0.672 | 0.520 | 0.619 | 0.392 |

The models were validated on **different** photo sets that include internet photos, so compare the numbers only roughly.

On 45 of our own photos, `tools7_v1` found 64 of 65 instruments and mixed up no classes.

The weights are in `src/kuka_ros2_demo/data/`; `scissors_pen_internet` is called `scissors_pen.pt` there.

Each folder holds `args.yaml` (training settings), `results.csv` and `results.png` (metrics per epoch), `*_curve.png` (precision and recall curves) and `confusion_matrix*.png` (which classes get mixed up).
