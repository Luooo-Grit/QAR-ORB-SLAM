#!/usr/bin/env bash
# Run the five window spans reported in the retention study in one go.
# EuRoC is natively 20 fps, so 0.1 / 0.2 / 0.4 / 0.7 / 1.0 s correspond to
# gap = 2 / 4 / 8 / 14 / 20 frames.
# Usage: ./script/run_retention_spans.sh [EuRoC root] [output directory]
set -e
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1   # repository root, relative paths below
source "./script/env.sh"

DATA=${1:-$EUROC_DIR}
OUT=${2:-$QAR_OUTPUT_DIR/retention_spans}

for g in 2 4 8 14 20; do
    echo "=== gap $g, $g-frame span ==="
    GAP=$g STEP=${STEP:-40} ./script/run_retention_all.sh "$DATA" "$OUT/gap$g"
done

echo "All spans finished: $OUT/gap{2,4,8,14,20}/{g0,g1}"
