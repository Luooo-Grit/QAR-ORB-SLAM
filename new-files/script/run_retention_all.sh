#!/usr/bin/env bash
# Run the 11 EuRoC sequences for both configurations, one CSV per sequence.
# Usage: ./script/run_retention_all.sh [EuRoC root] [output directory]
#   default data root ./datasets/EuRoC, default output ./output/retention
set -e
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1   # repository root, relative paths below
source "./script/env.sh"

DATA=${1:-$EUROC_DIR}
OUT=${2:-$QAR_OUTPUT_DIR/retention}
BIN="./Examples/Retention"

[ -x "$BIN/eval_retention_g0" ] || { echo "run ./script/build_retention.sh first"; exit 1; }
[ -x "$BIN/eval_retention_g1" ] || { echo "run ./script/build_retention.sh first"; exit 1; }

mkdir -p "$OUT/g0" "$OUT/g1"

SEQS="MH_01_easy MH_02_easy MH_03_medium MH_04_difficult MH_05_difficult \
V1_01_easy V1_02_medium V1_03_difficult V2_01_easy V2_02_medium V2_03_difficult"

GAP=${GAP:-14}
STEP=${STEP:-40}

for s in $SEQS; do
    d="$DATA/$s/mav0/cam0/data"
    if [ ! -d "$d" ]; then
        echo "[skipped] missing directory: $d"
        continue
    fi
    "$BIN/eval_retention_g0" "$d" "$OUT/g0/$s.csv" --gap "$GAP" --step "$STEP" --name "$s"
    "$BIN/eval_retention_g1" "$d" "$OUT/g1/$s.csv" --gap "$GAP" --step "$STEP" --name "$s"
done

echo "Finished, results in $OUT/g0 and $OUT/g1"
