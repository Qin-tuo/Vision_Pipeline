#!/usr/bin/env bash
# Unattended soak test for vision_pipeline (default 7200s = 2h).
# Usage: sudo ./scripts/soak_test.sh [duration_sec]
set -euo pipefail

DURATION="${1:-7200}"
LOG_FILE="${2:-/tmp/vision_soak.log}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
APP="${SCRIPT_DIR}/../build/vision_app"

if [[ ! -x "$APP" ]]; then
    echo "Binary not found: $APP" >&2
    exit 1
fi

INIT_DMA=$(grep -c "videobuf2" /sys/kernel/debug/dma_buf/bufinfo || true)
echo "[SOAK] start duration=${DURATION}s init_videobuf2=${INIT_DMA}"

"$APP" --mode zerocopy --osd \
    --rknn-model /usr/share/RK3576/mobilenet_v1.rknn --npu-core 01 \
    --encode h264 --bitrate-kbps 4000 \
    --duration "$DURATION" > "$LOG_FILE" 2>&1 &
PID=$!

SAMPLE_IDX=0
while kill -0 "$PID" 2>/dev/null; do
    RSS_KB=$(awk "/VmRSS:/{print \$2}" "/proc/${PID}/status" 2>/dev/null || echo "0")
    FDS=$(ls "/proc/${PID}/fd" 2>/dev/null | wc -l || echo "0")
    DMA=$(grep -c "videobuf2" /sys/kernel/debug/dma_buf/bufinfo || true)
    echo "[SOAK] t=$((SAMPLE_IDX * 10))s pid=${PID} rss_kb=${RSS_KB} fds=${FDS} videobuf2=${DMA}"
    SAMPLE_IDX=$((SAMPLE_IDX + 1))
    sleep 10
done

wait "$PID"
RC=$?
FINAL_DMA=$(grep -c "videobuf2" /sys/kernel/debug/dma_buf/bufinfo || true)
echo "[SOAK] finished rc=${RC} init_videobuf2=${INIT_DMA} final_videobuf2=${FINAL_DMA}"
tail -n 3 "$LOG_FILE"
exit "$RC"
