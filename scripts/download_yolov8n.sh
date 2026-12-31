#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
OUT_DIR="${SCRIPT_DIR}/../models"
OUT_FILE="${OUT_DIR}/yolov8n_rk3576_i8.rknn"
URL="https://huggingface.co/HanzoHuang/YOLOv8-RKNN2/resolve/main/models/v2.3.2/detect/yolov8n/rk3576/int8/model.rknn"
EXPECTED_SHA256="0976df062fbf15d8cec0214b0d817ac46164a2048f268cdf7cabe81173e785bd"

mkdir -p "$OUT_DIR"
if [[ -f "$OUT_FILE" ]]; then
    CUR=$(sha256sum "$OUT_FILE" | awk "{print \$1}")
    if [[ "$CUR" == "$EXPECTED_SHA256" ]]; then
        echo "[DL] Already verified: $OUT_FILE"
        exit 0
    fi
fi

echo "[DL] Downloading RK3576 YOLOv8n INT8 model..."
curl -fL --connect-timeout 15 --max-time 180 -o "${OUT_FILE}.tmp" "$URL"
GOT=$(sha256sum "${OUT_FILE}.tmp" | awk "{print \$1}")
if [[ "$GOT" != "$EXPECTED_SHA256" ]]; then
    echo "[DL] SHA256 mismatch! expected=${EXPECTED_SHA256} got=${GOT}" >&2
    rm -f "${OUT_FILE}.tmp"
    exit 1
fi
mv "${OUT_FILE}.tmp" "$OUT_FILE"
echo "[DL] Verified OK: $OUT_FILE ($(stat -c %s "$OUT_FILE") bytes, sha256=$GOT)"
