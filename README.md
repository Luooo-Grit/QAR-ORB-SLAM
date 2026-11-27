# QAR-ORB-SLAM — front-end patch for ORB-SLAM3

This repository contains the **authors' contribution only** to the paper
*QAR-ORB-SLAM: Quality-Aware Feature Rebalancing for Visual SLAM in Weakly Textured
Metal Cavities with Specular Over-Exposure* (Sensors, second revision). It is a
set of modifications relative to **upstream ORB-SLAM3**, not a fork of it.

The complete upstream framework — mapping, loop closing, pose-graph optimization,
DBoW2 and g2o third-party code — is **not** redistributed here. It is available
from the original authors at <https://github.com/UZ-SLAMLab/ORB_SLAM3> (GPLv3).
Only the files we changed or added are provided below, so that the contribution
can be inspected directly and distinguished from the upstream framework.

## 1. What we changed

| File | Status | Change |
|---|---|---|
| `src/ORBextractor.cc` | modified | **ETA-FAST** (detection side): exposure–texture-aware adaptive FAST threshold; raise the threshold on over-exposed blocks, lower it on weak-texture blocks, keep the native threshold elsewhere with the original `minThFAST` fallback retained. |
| `src/Tracking.cc` | modified | **SBA-FR** (allocation side): specular-boundary-aware feature resampling; each retained keypoint is tagged with one of four states in `cv::KeyPoint::class_id` and the per-frame budget is redistributed accordingly under the original total. |
| `src/Frame.cc`, `src/LocalMapping.cc`, `src/LoopClosing.cc` | modified | Timing instrumentation only (front-end / per-iteration back-end timers); no algorithmic change to mapping, loop closing or optimization. |
| `src/System.cc` | modified | Trajectory output to `output/path.csv` (TUM format) for evaluation; no change to state estimation. |
| `include/ORBInnovationConfig.h` | new | Compile-time switches, calibrated parameters and the two contribution presets (G0–G3). |
| `Examples/Retention/eval_retention.cpp` | new | Standalone corner-retention evaluation tool used for Table 2. |
| `script/` | new | Build and run scripts for the retention study; all paths relative. |
| `euroc_examples.sh`, `tum_vi_examples.sh` | modified | One line each: the hard-coded dataset root now comes from an environment variable. |

Upstream components that we did **not** modify: mapping, loop closing, pose-graph
optimization, the place-recognition database and all third-party libraries.

## 2. Layout

```
.
├── README.md                 this file
├── patches/                  unified diffs against upstream ORB-SLAM3 (one per changed file)
│   ├── src_ORBextractor.cc.patch        ETA-FAST
│   ├── src_Tracking.cc.patch            SBA-FR
│   ├── src_Frame.cc.patch
│   ├── src_LocalMapping.cc.patch
│   ├── src_LoopClosing.cc.patch
│   ├── src_System.cc.patch
│   ├── euroc_examples.sh.patch
│   └── tum_vi_examples.sh.patch
└── new-files/                files added by us; copy into an upstream checkout
    ├── include/ORBInnovationConfig.h
    ├── Examples/Retention/              eval tool + its notes
    └── script/                          build / run scripts
```

The patches are standard unified diffs. Apply them to a clean checkout of
ORB-SLAM3, e.g.

```bash
cd ORB_SLAM3
patch -p1 < /path/to/patches/src_ORBextractor.cc.patch
```

and copy the contents of `new-files/` to the corresponding locations. The default
build (`./build.sh`) then produces the full method (G3, both contributions on);
the four ablation groups are selected at compile time with
`-DORB_QAR_PRESET_G0` … `-DORB_QAR_PRESET_G3`, without editing any header.

No absolute path is hard-coded in any file. All outputs are controlled by
`QAR_OUTPUT_DIR`, which defaults to `./output`.

## 3. Data availability

The EuRoC sequences used for localization experiments are publicly available
from <https://projects.asl.ethz.ch/datasets/euroc-mav/>. The self-collected
metal-cavity sequences (MC1–MC4) are subject to confidentiality agreements with
the cooperating institution and **cannot** be distributed; the paper reports the
endpoint errors obtained on them. No cavity sequence or calibration file is
included in this repository.
