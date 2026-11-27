#!/usr/bin/env bash
# Build the two standalone executables used for the corner-retention table:
#   eval_retention_g0   baseline, neither contribution compiled in
#   eval_retention_g1   ETA-FAST only
#
# The two configurations are selected with the preset flags defined in
# include/ORBInnovationConfig.h, so no file has to be edited and the released
# configuration of the tree is left untouched.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1   # repository root, relative paths below
source "./script/env.sh"

CXX=${CXX:-g++}
if pkg-config --exists opencv 2>/dev/null; then
    OCV=$(pkg-config --cflags --libs opencv)
elif pkg-config --exists opencv4 2>/dev/null; then
    OCV=$(pkg-config --cflags --libs opencv4)
    echo "[warning] OpenCV 4 was detected. ORBextractor.h includes <opencv/cv.h>,"
    echo "          which is the OpenCV 3 style; with OpenCV 4 change it to"
    echo "          <opencv2/opencv.hpp>, otherwise the build fails."
else
    echo "OpenCV was not found through pkg-config (opencv or opencv4)."
    echo "Install libopencv-dev first."
    exit 1
fi

SRC="./Examples/Retention/eval_retention.cpp"
OUT="./Examples/Retention"

echo "Building G0, baseline, neither contribution compiled in ..."
$CXX -O2 -std=c++11 -DORB_QAR_PRESET_G0 "$SRC" ./src/ORBextractor.cc \
     -I./include $OCV -o "$OUT/eval_retention_g0"

echo "Building G1, ETA-FAST only ..."
$CXX -O2 -std=c++11 -DORB_QAR_PRESET_G1 "$SRC" ./src/ORBextractor.cc \
     -I./include $OCV -o "$OUT/eval_retention_g1"

echo "Done: $OUT/eval_retention_g0  $OUT/eval_retention_g1"
