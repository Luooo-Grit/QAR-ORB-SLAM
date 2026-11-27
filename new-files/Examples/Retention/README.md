# 15-frame corner retention

This directory holds the standalone tool used for the corner-retention table of Section 4.2.

## What it measures

For each sampling window, take frame `t` and frame `t + 14`, that is a window of 15 frames:

```
denominator n_kp_first = final number of features returned by ORBextractor on the first frame,
                         after octree allocation, that is the points SLAM actually uses
numerator   n_inlier   = how many of those points have a geometrically consistent match in
                         frame t + 14
retention              = n_inlier / n_kp_first
```

The matching chain is a bidirectional `knnMatch` on Hamming distance, a Lowe ratio of 0.75 and a mutual nearest neighbour test, after which the fundamental-matrix RANSAC inliers and the homography RANSAC inliers are both computed and the larger of the two counts is taken.

Why bidirectional matching with a mutual nearest neighbour test and RANSAC: with a one-sided ratio test alone, repetitive texture such as tiles, shelves and grids produces a large number of wrong correspondences and inflates the retention ratio. In the paper, retention has to mean that a point can actually be used for pose estimation, so only the geometrically consistent part is counted in the numerator.

Why the maximum of F and H: indoor EuRoC scenes contain many planes, floors, walls and table tops, and over a 15-frame displacement a homography is often more stable than a fundamental matrix, whereas the reverse holds under fast rotation. Fixing either model alone would depress the numerator on some sequences. Both counts are kept in the CSV as `n_inlier_fund` and `n_inlier_homo`, so it can be checked afterwards which model was doing the work.

## How it differs from other validation tools

The program links `src/ORBextractor.cc` directly, so feature extraction is identical to the one inside SLAM: same pyramid, same octree allocation, same BRIEF descriptor and the same `nfeatures = 1000, scaleFactor = 1.2, nlevels = 8, iniThFAST = 20, minThFAST = 7` as `Examples/Monocular/EuRoC.yaml`.

**Two corner budgets must not be mixed.** The retention study uses **N = 1000 points per frame**, the `ORB_NFEATURES` constant of `eval_retention.cpp` and the default of `Monocular/EuRoC.yaml`. The full-system localization experiments of Sections 4.3 and 4.4 run Stereo-Inertial with **1200 points per frame** from `Examples/Stereo-Inertial/EuRoC.yaml`. Both are stated in the paper, and one must not be used to check the table produced with the other.

**The sub-block size follows the code.** The statistics sub-block of ETA-FAST is not a fixed 35×35 block. It is one FAST grid cell of the extractor itself, `W = 30` px, plus the 6 px overlap margin of the detection loop, which at the 752×480 EuRoC resolution gives 36×38 px and 24×14 = 336 cells, scaled with the pyramid level. The value 35 appears only in the over-exposure mask block of SBA-FR, `ORB_F_OVER_BW/BH`, and is unrelated to the detection side.

## Build

```bash
# from the repository root, all paths inside the script are relative
./script/build_retention.sh
```

This produces two executables in this directory:

- `eval_retention_g0`, the baseline with neither contribution compiled in
- `eval_retention_g1`, ETA-FAST only

Both are selected by the preset flags of `include/ORBInnovationConfig.h`, `-DORB_QAR_PRESET_G0` and `-DORB_QAR_PRESET_G1`. Nothing is edited by hand, and the released configuration of the tree, which is the full method G3, stays as it is.

## Run

```bash
./script/run_retention_all.sh datasets/EuRoC output/retention
# or a single sequence:
./Examples/Retention/eval_retention_g0 datasets/EuRoC/MH_01_easy/mav0/cam0/data \
    output/retention/g0/MH_01_easy.csv --gap 14 --step 40 --name MH_01_easy
```

Options:

| Option | Default | Meaning |
|---|---|---|
| `--gap` | 14 | last frame is the first frame plus gap, so gap = 14 is a 15-frame window |
| `--step` | 40 | sampling stride of the window start, 40 means adjacent windows do not overlap |
| `--name` | inferred from the path | sequence name written into the header of the CSV |

The CSV has one row per window, with the columns `window,t_first,t_last,n_kp_first,n_kp_end,n_matched,n_inlier,n_inlier_fund,n_inlier_homo,retention`, followed by a `# SUMMARY` row holding the number of windows, the mean, the standard deviation, the pooled ratio and the mean number of first-frame points.
