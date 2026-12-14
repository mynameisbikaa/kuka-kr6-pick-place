# Datasets

YOLO segmentation format: `images/` photos, `labels/` outlines, `preview/` photos with the outline drawn for checking, `reference/` empty-table frames used for automatic labelling.

Classes: 0 scissors, 1 pen, 2 needle_file, 3 modeling_tool, 4 hex_key, 5 tweezers, 6 spatula.

| Folder | Photos | Date | What it is |
|---|---|---|---|
| **`tools7_hd/`** | 176 | 7 Dec 2026 | **Latest dataset.** C270 camera, 1280x960, includes 10 photos without instruments |
| `tools7/` | 307 | 2 Dec 2026 | Previous dataset, same classes, 640x480 |
| `own_val/` | 45 | 2 Dec 2026 | Validation part of `tools7`. These are **copies** of `tools7` photos: do not add them to training |
| `table_bg/` | 9 | 28 Oct 2026 | Table without instruments, to reduce false detections |
| `table_test/` | 4 | 28 Oct 2026 | Table frames for testing false detections |
| `tools/` | | | Scripts: collecting internet photos, comparing models, starting training |

`tools7_hd` and `tools7` have no separate validation part: `train` and `val` point to the same photos. `train.py` makes its own 85/15 split.

The `path` line with the lab PC's folder was removed from each `data.yaml`.

## Not included

- **Internet photos** (2171, from COCO 2017 and Open Images): other people's photos under their own licences. `tools/build_internet.py` collects them.
- **Merged datasets** (`merged_*`): `train.py` builds them from the folders above and the internet photos.
- **The `best_v2.pt` dataset** (screws, washer, hinge): it is not on the lab PC.
