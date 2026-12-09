#!/usr/bin/env bash
# Export a YOLO model to an INT8 RKNN model for the Orange Pi's NPU (RK3588). Run on x86 Linux
# (a laptop, WSL or Google Colab): Rockchip's converter does not run on the Pi.
#
#   ./export_yolo_rknn.sh                      # yolo26n, calibrated on COCO128 (downloaded)
#   ./export_yolo_rknn.sh ~/truck_frames       # calibrated on the truck's own camera frames (better)
#   MODEL=yolo26s.pt ./export_yolo_rknn.sh     # another model
#
# Output: yolo26n_rknn_model/ (the .rknn file + metadata.yaml). Copy the folder to ~/models on the Pi
# (scp -r yolo26n_rknn_model uwmtr@<pi-ip>:models/). tail.onnx in it is not used on the Pi: yolo_node
# decodes the head in numpy (truck_hw/detections.py, decode_head).
#
# Input size 384x640: a 1280x720 frame scaled to 640x360 fits with 12 px borders. A square 640x640
# input would spend 40 % of the NPU's work on grey padding.
#
# Calibration frames: 100-300 JPEGs from the truck's camera, in the places it drives, people in
# some of them. Grab them while the camera runs:
#   for i in $(seq 200); do curl -s http://<pi-ip>:8081/snapshot.jpg -o ~/truck_frames/$i.jpg; sleep 1; done
set -euo pipefail
MODEL=${MODEL:-yolo26n.pt}
FRAMES=${1:-}
ENV=${ENV:-$HOME/.rknn-export-venv}

if [ ! -x "$ENV/bin/python" ]; then
  python3.10 -m venv "$ENV" 2>/dev/null || python3 -m venv "$ENV"     # rknn-toolkit2 wants 3.8-3.12
  # Pinned: rknn-toolkit2 2.5.0 fails on YOLO26; it needs setuptools' pkg_resources; tested together
  # 2026-12-09 (ultralytics 8.4.231)
  "$ENV/bin/pip" install -q "ultralytics==8.4.*" onnx onnxslim "setuptools<70"
  "$ENV/bin/pip" install -q --no-deps "rknn-toolkit2==2.3.2"
fi

DATA=coco128.yaml
if [ -n "$FRAMES" ]; then
  FRAMES=$(realpath "$FRAMES")
  DATA=$(mktemp --suffix=.yaml)
  printf 'path: %s\ntrain: .\nval: .\nnames:\n  0: person\n' "$FRAMES" > "$DATA"
fi

"$ENV/bin/yolo" export model="$MODEL" format=rknn name=rk3588 quantize=8 imgsz=384,640 data="$DATA"
echo "Done: $(basename "$MODEL" .pt)_rknn_model/. Copy it to ~/models on the Pi."
