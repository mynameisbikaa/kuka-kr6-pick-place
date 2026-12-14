#!/bin/bash
# 2026-12-07: retrain the 7-instrument model for 1280x960 frames.
# New HD frames (tools7_hd) + old 640x480 frames (tools7) + internet + table bg,
# fine-tuned from tools7_v1, imgsz 1280. Needs the GPU (reboot after the
# nvidia driver update of 2026-12-07). Runs in the background; progress:
#   tail -f ~/kuka_dataset/train_tools7_hd.log
~/yolo-env/bin/python -c "import torch,sys; sys.exit(0 if torch.cuda.is_available() else 1)" 2>/dev/null \
  || { echo "GPU not available (reboot needed?) -- not started"; exit 1; }
cd ~/kuka_ws/src/kuka_ros2_demo/training
nohup ~/yolo-env/bin/python train.py \
  --datasets ~/kuka_dataset/tools7_hd ~/kuka_dataset/tools7 ~/kuka_dataset/internet_sub ~/kuka_dataset/table_bg \
  --out ~/kuka_dataset/merged_tools7_hd \
  --model ~/kuka_dataset/runs/tools7_v1/weights/best.pt \
  --name tools7_hd_v1 --imgsz 1280 --batch 4 --epochs 80 \
  > ~/kuka_dataset/train_tools7_hd.log 2>&1 &
echo "training started (pid $!), log: ~/kuka_dataset/train_tools7_hd.log"
