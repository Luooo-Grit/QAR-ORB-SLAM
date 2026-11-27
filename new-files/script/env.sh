#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# Shared environment. After sourcing, the working directory is the repository
# root, so every script can use relative paths only.
#
# Optional overrides:
#   QAR_DATA_ROOT   dataset root, default ./datasets
#   QAR_OUTPUT_DIR  output root, default ./output (read by the C++ side)
#   EUROC_DIR       EuRoC root, default $QAR_DATA_ROOT/EuRoC
#   TUMVI_DIR       TUM-VI root, default $QAR_DATA_ROOT/TUM_VI
#   JOBS            make parallelism, default 2
# ---------------------------------------------------------------------------

QAR_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)"
QAR_ROOT="$(cd "$QAR_SCRIPT_DIR/.." && pwd)"
cd "$QAR_ROOT" || { echo "cannot enter repository root: $QAR_ROOT"; return 1 2>/dev/null || exit 1; }

QAR_DATA_ROOT="${QAR_DATA_ROOT:-datasets}"
QAR_OUTPUT_DIR="${QAR_OUTPUT_DIR:-output}"
EUROC_DIR="${EUROC_DIR:-$QAR_DATA_ROOT/EuRoC}"
TUMVI_DIR="${TUMVI_DIR:-$QAR_DATA_ROOT/TUM_VI}"
JOBS="${JOBS:-2}"

export QAR_OUTPUT_DIR QAR_DATA_ROOT EUROC_DIR TUMVI_DIR JOBS
