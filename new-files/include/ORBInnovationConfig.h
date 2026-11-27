/**
 * ORBInnovationConfig.h
 * Compile-time switches, calibrated parameters and system-level timing of the two
 * front-end contributions (QAR-ORB-SLAM, built on ORB-SLAM3).
 *
 * Usage: uncomment the corresponding #define to enable a contribution, then re-run cmake
 * and rebuild. With every switch commented out the extractor is line-by-line equivalent to
 * the native ORB-SLAM3 ComputeKeyPointsOctTree().
 *
 * Contribution 1 (detection side): Exposure-Texture-Aware Adaptive FAST (ETA-FAST)
 *     -- raise the threshold on over-exposed blocks, lower it on weak-texture blocks.
 * Contribution 2 (allocation side): Specular-Boundary-Aware Feature Resampling (SBA-FR)
 *     -- harvest the boundary band, keep a floor for weak texture, soft-cap the over-exposed
 *     interior of each quality-grid cell.
 */

#ifndef ORB_INNOVATION_CONFIG_H
#define ORB_INNOVATION_CONFIG_H

// ---------------------------------------------------------------------------
// Output directory for all CSV dumps produced by this build.
//    Environment variable QAR_OUTPUT_DIR overrides the default "output" (relative to the
//    working directory). The directory must already exist; only the last level is created
//    by the timing singleton below.
// ---------------------------------------------------------------------------
#include <cstdlib>
#include <string>

#ifndef QAR_OUTPUT_DIR_DEFAULT
#define QAR_OUTPUT_DIR_DEFAULT "output"
#endif

static inline std::string qarOutputDir()
{
    const char* env = ::getenv("QAR_OUTPUT_DIR");
    return (env && *env) ? std::string(env) : std::string(QAR_OUTPUT_DIR_DEFAULT);
}

static inline std::string qarOutputFile(const char* name)
{
    return qarOutputDir() + "/" + name;
}

// ===================== Contribution switches (compile time) =====================
// The released build is the full method of Section 4.3, group G3, with both
// contributions enabled. The ablation groups are selected on the compiler command
// line instead of by editing this file, so one tree builds all four configurations:
//
//     (nothing)               G3   full method, default
//     -DORB_QAR_PRESET_G2     G2   SBA-FR only
//     -DORB_QAR_PRESET_G1     G1   ETA-FAST only
//     -DORB_QAR_PRESET_G0     G0   baseline, neither contribution
//
// For a full-system ablation, pass the flag through CMAKE_CXX_FLAGS at configure
// time, for example
//     cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS=-DORB_QAR_PRESET_G1
// Changing the flag changes the cache entry, so make rebuilds every affected object.
#if !defined(ORB_QAR_PRESET_G0) && !defined(ORB_QAR_PRESET_G1)
#define ORB_USE_SPECULAR_RESAMPLE   // Contribution 2: SBA-FR (allocation side)
#endif
#if !defined(ORB_QAR_PRESET_G0) && !defined(ORB_QAR_PRESET_G2)
#define ORB_USE_ADAPTIVE_FAST       // Contribution 1: ETA-FAST (detection side)
#endif

// Both switches below are ON in the released configuration, because Sections 4.3-4.4 report
// the tracking-time breakdown and the per-class inlier rates they produce.
#define ORB_INNOVATION_TIMING      // system-level front/back-end timing (std::chrono, VINS style)
#define ORB_INNOVATION_QUALITY     // sequence-level per-class inlier statistics (Section 4.2)
                                        // (i) tags every retained keypoint with one of the four states and
                                        //     passes it to Frame through cv::KeyPoint::class_id;
                                        // (ii) accumulates n_matched/n_inlier per class after the RANSAC
                                        //      inlier test and writes quality_full.csv;
                                        // (iii) requires ORB_INNOVATION_TIMING (shared singleton); keep it
                                        //       enabled for all four compared groups so the cost is equal.

// ===================== Contribution 1 parameters (identical to the validated build) =====================
#ifdef ORB_USE_ADAPTIVE_FAST
#define ORB_AFAST_T_BASE      20      // FAST threshold of a normal block (= ORB iniThFAST)
#define ORB_AFAST_T_LOW_MIN   7       // lower bound of the weak-texture threshold (= ORB minThFAST)
#define ORB_AFAST_T_HIGH_MAX  40      // upper bound of the over-exposed threshold
#define ORB_AFAST_K_OVER      20.0    // over-exposed raising coefficient
#define ORB_AFAST_K_WEAK      15.0    // weak-texture lowering coefficient
#define ORB_AFAST_SIGMA_MIN   2.0     // lower bound of the sigma normalization
#define ORB_AFAST_SIGMA_MAX   25.0    // upper bound of the sigma normalization
#define ORB_AFAST_SIGMA_WEAK  5.0     // weak-texture decision threshold (sigma below this value)
#define ORB_AFAST_OE_THR      0.10    // over-exposure decision threshold (saturated ratio above this value)
#define ORB_AFAST_SAT_THRESH  240     // saturated grey level (8 bit, = 255 x 0.94, matches Equation (1))
// NOTE: the sub-block geometry of ETA-FAST is NOT a free parameter and has no macro here.
//   A sub-block is one FAST grid cell of the extractor -- the same W = 30 px cell that the
//   native octree path uses -- extended by the same 6 px overlap margin as the detection loop,
//   i.e. 36 x 38 px and 24 x 14 = 336 sub-blocks at the 752 x 480 EuRoC resolution. Both the
//   cell and the margin scale with the pyramid level. (Earlier builds carried unused
//   ORB_AFAST_BLOCK_W/H = 35 macros; they were never referenced and have been removed, because
//   35 px is the block size of the SBA-FR over-exposure mask, not of the detector.)
#endif

// ===================== Contribution 2 (F) parameters (identical to the validated build) =====================
// ORB_F_* is also reused by ORBQualityField, hence the guard includes ORB_INNOVATION_QUALITY:
// the G0 baseline group must build the same quality field to report its per-class inlier rate.
#if defined(ORB_USE_SPECULAR_RESAMPLE) || defined(ORB_INNOVATION_QUALITY)
#define ORB_F_CELL_W    80      // width of a quality-protection grid cell
#define ORB_F_CELL_H    80      // height of a quality-protection grid cell
#define ORB_F_OVER_BW   35      // width of an over-exposure mask block (scaled per pyramid level)
#define ORB_F_OVER_BH   35      // height of an over-exposure mask block
#define ORB_F_SAT_THRESH 240    // saturated grey level (8 bit, = 255 x 0.94, matches Equation (1))
#define ORB_F_SIGMA_MIN 2.0     // lower bound of the sigma normalization
#define ORB_F_SIGMA_MAX 25.0    // upper bound of the sigma normalization
#define ORB_F_OE_THR    0.10    // over-exposure decision threshold
#define ORB_F_SIGMA_WEAK 5.0    // weak-texture decision threshold
#define ORB_F_W_B       4       // boundary-band half width (scaled per pyramid level)
#define ORB_F_H_CAP     20      // hard cap of over-exposed interior points per cell (the only cap;
                                // boundary band and weak texture are kept in full)
#endif

// ===================== System-level front/back-end timing (VINS style, single file) =====================
// Purpose: show that the two contributions do not compromise real-time operation, and expose the
// cost of every stage. Front end (per image): grey conversion + detection/description (both
// contributions) + tracking -> pose. Back end (asynchronous, per keyframe): one LocalMapping::Run
// iteration / one LoopClosing::Run detection-and-optimization pass.
// Output directory: qarOutputDir() above ($QAR_OUTPUT_DIR, default "output"); the directory must
// exist. Files:
//   timing_full.csv -- single merged file:
//     [front-end] seq,frontend_total_ms,feature_ms,eta_fast_ms,sba_fhr_ms,baseline_feature_ms,tracking_other_ms
//                 (one row per frame, flushed immediately)
//                 All columns are wall-clock milliseconds. Stereo extraction runs the left and right
//                 images in two std::threads (Frame.cc:109-112); concurrent work can only be summed
//                 over the slower eye, so timers are slotted per eye (0=left, 1=right) and each
//                 frame is represented by the eye with the larger feature_ms. eta/sba are taken from
//                 the same eye, so eta+sba<=feature holds by construction. Monocular/RGBD use slot 0
//                 only and reproduce the original wall-clock behaviour.
//     [back-end]  #BACKEND,event_index,stage,backend_ms (one row per keyframe event, interleaved)
//     [summary]   end of file: mean/std/min/max of each front-end metric and of the back-end
//                 localmapping/loopclosing stages.
//     quality_full.csv -- only when ORB_INNOVATION_QUALITY is defined (same directory):
//       row,frame,stage,class,n_matched,n_inlier,n_frame_keypoints (per frame x stage x class)
//       stage in {motion_model, local_map}; class in {0=NORMAL,1=OVER_INTERIOR,2=WEAK,3=BOUNDARY,4=UNLABELED}
//   Note: the VINS back end is synchronous with the front end, so one row can hold many columns;
//   the ORB-SLAM3 back end is asynchronous and therefore written as a separate column block.
// Thread safety: magic-static singleton guarded by std::mutex; per-frame measurement is stack-local.
// Frame rows are flushed immediately so that kill/Ctrl+C does not lose the detail block.
#ifdef ORB_INNOVATION_TIMING
#include <chrono>
#include <fstream>
#include <mutex>
#include <vector>
#include <string>
#include <cmath>
#ifdef __linux__
#include <sys/stat.h>
#include <sys/types.h>
#endif

namespace ORB_SLAM3 {

struct InnovationTiming
{
    std::mutex mtx;
    std::ofstream ofs;
    bool opened = false;

#ifdef ORB_INNOVATION_QUALITY
    std::ofstream qofs;                 // quality_full.csv (per-class inlier rates, same directory)
    bool qopened = false;
    std::vector<double> qualMatchedF[5], qualInlierF[5];   // summary: accumulated over frames, all stages
    long long qualFrames = 0;
#endif

    long long seqFront = 0;          // front-end frame index (1-based)
    long long lmIdx = 0, lcIdx = 0;  // back-end per-event indices

    // ===== Probe: four-class counts of the final feature set (numerator of the share beta_c) =====
    // The effect of SBA-FR shows up in the class composition of the final feature set, whereas timing
    // records only cost and quality only the post-matching inlier rate; neither reports how many
    // points of each class were finally selected. This probe fills that gap. Class order matches
    //   0=NORMAL 1=OVER_INTERIOR 2=WEAK 3=BOUNDARY
    // Same per-eye slot semantics as curFeatMs: with stereo the eye that governs feature_ms writes the
    // row, and nothing is summed across eyes.
    std::ofstream quotaOut;                 // quota_count.csv
    bool      quotaOpened = false;
    long long quotaIdx = 0;
    std::vector<double> qN, qO, qW, qB;     // summary
    long long curClsN[2]={0,0}, curClsO[2]={0,0}, curClsW[2]={0,0}, curClsB[2]={0,0};
    bool      curClsValid[2]={false,false}; // whether this frame was actually counted (-1 if not, so that
                                            // "not counted" is never confused with "zero"
    // Summary vectors
    std::vector<double> frontF, featF, etaF, sbaF, baselineFeatF, trackOtherF;
    std::vector<double> lmF, lcF;
    // Current-frame scratch (written inside ORBextractor, read by Tracking)
    // Stereo runs two threads, so values are stored per eye (0=left, 1=right) and never summed: adding
    // concurrent durations gives CPU time, not wall-clock time.
    double curFeatMs[2]={0,0}, curEtaMs[2]={0,0}, curSbaMs[2]={0,0};

#ifdef ORB_INNOVATION_QUALITY
    // ===== Per-class inlier rates (sequence level): current-frame scratch =====
    // Four-state quality tags (identical to SpecularResample::orbClassifyKp):
    //   0 = NORMAL / 1 = OVER_INTERIOR / 2 = WEAK / 3 = BOUNDARY
    // cls < 0 (unlabelled, should not occur) falls into bucket 4 (UNLABELED), which exposes any break
    // in the tag propagation.
    double curQualMatched[5]={0,0,0,0,0}, curQualInlier[5]={0,0,0,0,0};
    int    curFrameNkp = 0;          // number of final features of this frame (N)
    long long qualIdx = 0;           // row index of quality_full.csv
#endif

    // Thread-local eye slot, set inside each thread by Frame::ExtractORB(flag,...)
    static int& EyeSlot() { static thread_local int s = 0; return s; }
    void setEyeSlot(int slot) { EyeSlot() = (slot >= 0 && slot <= 1) ? slot : 0; }

    InnovationTiming()
    {
        const std::string dir = qarOutputDir();
        #ifdef __linux__
        mkdir(dir.c_str(), 0755);  // creates the last level only; the parent must already exist
        #endif
        ofs.open(dir + "/timing_full.csv");
        if (ofs.is_open())
        {
            // Front-end header, written per frame (one row, many columns, as in VINS timing-full.csv)
            ofs << "seq,frontend_total_ms,feature_ms,eta_fast_ms,sba_fhr_ms,baseline_feature_ms,tracking_other_ms\n";
            opened = true;
        }
        // Probe: per-class shares in a separate file, so the column count of timing_full.csv is unchanged
        // and existing parsers (len(p) == 7) keep working
        quotaOut.open(dir + "/quota_count.csv");
        if (quotaOut.is_open())
        {
            quotaOut << "row,seq,n_normal,n_over,n_weak,n_bound,n_total\n";
            quotaOut << "# n_total = final features summed over all pyramid levels of this frame and eye; -1 means not counted\n";
            quotaOut.flush();
            quotaOpened = true;
        }
#ifdef ORB_INNOVATION_QUALITY
        // Per-class inlier detail: one row per frame, stage and class (classes without matches are skipped)
        qofs.open(dir + "/quality_full.csv");
        if (qofs.is_open())
        {
            qofs << "row,frame,stage,class,n_matched,n_inlier,n_frame_keypoints\n";
            qofs << "# class: 0=NORMAL 1=OVER_INTERIOR 2=WEAK 3=BOUNDARY 4=UNLABELED\n";
            qofs.flush();
            qopened = true;
        }
#endif
    }

    // ---- Called by ORBextractor (per frame and eye, writing into that eye slot) ----
    void addFeatureMs(double ms) { int s = EyeSlot(); std::lock_guard<std::mutex> lk(mtx); curFeatMs[s] += ms; }
    void addEtaMs(double ms)     { int s = EyeSlot(); std::lock_guard<std::mutex> lk(mtx); curEtaMs[s] += ms; }
    void addSbaMs(double ms)     { int s = EyeSlot(); std::lock_guard<std::mutex> lk(mtx); curSbaMs[s] += ms; }

    // ---- Probe: add the four class counts of this level (called per level, accumulated per eye) ----
    // Call site: end of each level in ORBextractor::operator() (fin_* when SBA-FR is on, class_id otherwise)
    void addClassCounts(int nNormal, int nOver, int nWeak, int nBound)
    {
        int s = EyeSlot();
        std::lock_guard<std::mutex> lk(mtx);
        curClsN[s] += nNormal; curClsO[s] += nOver;
        curClsW[s] += nWeak;   curClsB[s] += nBound;
        curClsValid[s] = true;
    }

    // ---- Wrapper called at the end of a frame in Tracking::GrabImageXxx (row flushed immediately) ----
    void recordFrontend(double frontendTotalMs)
    {
        if (!opened && !quotaOpened) return;
        std::lock_guard<std::mutex> lk(mtx);
        // The slower eye represents the frame: it determines the wall clock of feature extraction (max, not sum)
        int k = (curFeatMs[1] > curFeatMs[0]) ? 1 : 0;
        double feat = curFeatMs[k], eta = curEtaMs[k], sba = curSbaMs[k];
        long long cn = curClsN[k], co = curClsO[k], cw = curClsW[k], cb = curClsB[k];
        bool clsValid = curClsValid[k];
        for (int i = 0; i < 2; ++i)
        {
            curFeatMs[i] = 0; curEtaMs[i] = 0; curSbaMs[i] = 0;
            curClsN[i] = 0; curClsO[i] = 0; curClsW[i] = 0; curClsB[i] = 0;
            curClsValid[i] = false;
        }
        seqFront++;
        // ---- Probe: per-class shares (separate file, not coupled to the timing columns) ----
        if (quotaOpened)
        {
            quotaIdx++;
            if (clsValid)
            {
                long long tot = cn + co + cw + cb;
                quotaOut << quotaIdx << "," << seqFront << "," << cn << "," << co << ","
                         << cw << "," << cb << "," << tot << "\n";
                qN.push_back((double)cn); qO.push_back((double)co);
                qW.push_back((double)cw); qB.push_back((double)cb);
            }
            else
                quotaOut << quotaIdx << "," << seqFront << ",-1,-1,-1,-1,-1\n";
            quotaOut.flush();
        }
        if (!opened) return;
        double baselineFeat = std::max(0.0, feat - eta - sba);
        double trackOther    = std::max(0.0, frontendTotalMs - feat);
        ofs << seqFront << "," << frontendTotalMs << "," << feat << ","
            << eta << "," << sba << "," << baselineFeat << "," << trackOther << "\n";
        ofs.flush();
        frontF.push_back(frontendTotalMs); featF.push_back(feat); etaF.push_back(eta);
        sbaF.push_back(sba); baselineFeatF.push_back(baselineFeat); trackOtherF.push_back(trackOther);
    }

#ifdef ORB_INNOVATION_QUALITY
    // ---- Per-class inlier rates (sequence level): called after RANSAC in both tracking stages ----
    // Tags 0=NORMAL / 1=OVER_INTERIOR / 2=WEAK / 3=BOUNDARY / 4=UNLABELED (cls<0)
    void addQualitySample(int cls, bool inlier)
    {
        int c = (cls >= 0 && cls <= 3) ? cls : 4;
        std::lock_guard<std::mutex> lk(mtx);
        curQualMatched[c] += 1.0;
        if (inlier) curQualInlier[c] += 1.0;
    }

    void setFrameKeypointCount(int n)
    {
        std::lock_guard<std::mutex> lk(mtx);
        curFrameNkp = n;
    }

    // End of one tracking stage: write the five accumulated class counts as five rows and reset.
    // stage distinguishes the motion-model and local-map matches, so a frame is never counted twice.
    void recordQuality(const char* stage)
    {
        std::lock_guard<std::mutex> lk(mtx);
        for (int c = 0; c < 5; ++c)
        {
            if (curQualMatched[c] <= 0.0) continue;   // no match of this class in this stage: no empty row
            if (qopened)
            {
                qualIdx++;
                qofs << qualIdx << "," << (seqFront + 1) << "," << (stage ? stage : "na") << "," << c << ","
                     << curQualMatched[c] << "," << curQualInlier[c] << "," << curFrameNkp << "\n";
            }
            qualMatchedF[c].push_back(curQualMatched[c]);
            qualInlierF[c].push_back(curQualInlier[c]);
        }
        for (int c = 0; c < 5; ++c) { curQualMatched[c] = 0.0; curQualInlier[c] = 0.0; }
        if (qopened) { qofs.flush(); qualFrames++; }
    }
#endif

    // ---- Called by the back-end threads (one keyframe or one loop-closure pass, row flushed) ----
    void recordBackend(const char* stage, double ms)
    {
        std::lock_guard<std::mutex> lk(mtx);
        if (stage && std::string(stage) == "localmapping")
        {
            lmF.push_back(ms); lmIdx++;
            if (ofs.is_open()) ofs << "#BACKEND," << lmIdx << ",localmapping," << ms << "\n";
        }
        else
        {
            lcF.push_back(ms); lcIdx++;
            if (ofs.is_open()) ofs << "#BACKEND," << lcIdx << ",loopclosing," << ms << "\n";
        }
        if (ofs.is_open()) ofs.flush();
    }

    static double vmean(const std::vector<double>& v) { if (v.empty()) return 0.0; double s=0; for(double x:v) s+=x; return s/v.size(); }
    static double vstd(const std::vector<double>& v)  { if (v.size()<2) return 0.0; double m=vmean(v),s=0; for(double x:v) s+=(x-m)*(x-m); return std::sqrt(s/(v.size()-1)); }
    static double vmin(const std::vector<double>& v)  { if (v.empty()) return 0.0; double m=v[0]; for(double x:v) if(x<m) m=x; return m; }
    static double vmax(const std::vector<double>& v)  { if (v.empty()) return 0.0; double m=v[0]; for(double x:v) if(x>m) m=x; return m; }

    ~InnovationTiming()
    {
        // ---- Probe summary: must come first, otherwise the later if(!opened) return skips it ----
        if (quotaOpened)
        {
            auto qsum = [](const std::vector<double>& v){ double s = 0; for (double x : v) s += x; return s; };
            const double tN = qsum(qN), tO = qsum(qO), tW = qsum(qW), tB = qsum(qB);
            const double tot = tN + tO + tW + tB;
            const char*   nm[4] = {"NORMAL", "OVER_INTERIOR", "WEAK", "BOUNDARY"};
            const double  cc[4] = {tN, tO, tW, tB};
            quotaOut << "\n# === QUOTA SUMMARY (frame-mean keypoint counts, n=" << qN.size() << ") ===\n";
            quotaOut << "# class,count_sum,share\n";
            for (int i = 0; i < 4; ++i)
                quotaOut << nm[i] << "," << cc[i] << "," << (tot > 0 ? cc[i] / tot : 0.0) << "\n";
            quotaOut << "# total," << tot << "," << (tot > 0 ? 1.0 : 0.0) << "\n";
            quotaOut.close();
        }
#ifdef ORB_INNOVATION_QUALITY
        if (qopened)
        {
            qofs << "\n# === QUALITY SUMMARY (per-frame per-stage rows, n=" << qualFrames << ") ===\n";
            qofs << "# class,n_rows,matched_total,inlier_total,inlier_rate\n";
            const char* cn[5] = {"NORMAL", "OVER_INTERIOR", "WEAK", "BOUNDARY", "UNLABELED"};
            for (int c = 0; c < 5; ++c)
            {
                double mt = 0, it = 0;
                for (double x : qualMatchedF[c]) mt += x;
                for (double x : qualInlierF[c])  it += x;
                qofs << cn[c] << "," << qualMatchedF[c].size() << "," << mt << "," << it
                     << "," << (mt > 0 ? it / mt : 0.0) << "\n";
            }
            qofs.close();
        }
#endif
        if (!opened) { if(ofs.is_open()) ofs.close(); return; }
        // Summary block (destructor fallback; per-row data were already flushed at run time)
        ofs << "\n# === FRONTEND SUMMARY (per-frame, n=" << frontF.size() << ") ===\n";
        ofs << "# metric,mean_ms,std_ms,min_ms,max_ms\n";
        ofs << "frontend_total,"   << vmean(frontF) << "," << vstd(frontF) << "," << vmin(frontF) << "," << vmax(frontF) << "\n";
        ofs << "feature,"          << vmean(featF) << "," << vstd(featF) << "," << vmin(featF) << "," << vmax(featF) << "\n";
        ofs << "eta_fast,"         << vmean(etaF)  << "," << vstd(etaF)  << "," << vmin(etaF)  << "," << vmax(etaF)  << "\n";
        ofs << "sba_fhr,"          << vmean(sbaF)  << "," << vstd(sbaF)  << "," << vmin(sbaF)  << "," << vmax(sbaF)  << "\n";
        ofs << "baseline_feature," << vmean(baselineFeatF) << "," << vstd(baselineFeatF) << "," << vmin(baselineFeatF) << "," << vmax(baselineFeatF) << "\n";
        ofs << "tracking_other,"   << vmean(trackOtherF) << "," << vstd(trackOtherF) << "," << vmin(trackOtherF) << "," << vmax(trackOtherF) << "\n";
        ofs << "\n# === BACKEND SUMMARY (async per-event) ===\n";
        ofs << "# stage,mean_ms,std_ms,min_ms,max_ms\n";
        ofs << "localmapping," << vmean(lmF) << "," << vstd(lmF) << "," << vmin(lmF) << "," << vmax(lmF) << "\n";
        ofs << "loopclosing,"  << vmean(lcF) << "," << vstd(lcF) << "," << vmin(lcF) << "," << vmax(lcF) << "\n";
        ofs << "# total_localmapping_events," << lmF.size() << "\n";
        ofs << "# total_loopclosing_events,"  << lcF.size() << "\n";
        ofs.close();
    }
};

inline InnovationTiming& g_timing() { static InnovationTiming t; return t; }

}
#endif // ORB_INNOVATION_TIMING


// ===================== Ablation overrides at run time + H_cap trigger probe =====================
// The opposite-direction control and the H_cap sensitivity scan originally required editing a macro
// and rebuilding for every setting. They are now compile-time defaults overridable by environment
//
// variables, so one binary covers every ablation group. With no variable set the behaviour is
// identical to the previous implementation (+1 raising / H_cap = 20 / no probe file), so the earlier
// G0-G3 results stand. Parsing happens once in the parameter struct; the hot path only reads members.
//
// Environment variables:
//   ORB_AFAST_OVER_DIR   -1 = lower the threshold on over-exposed blocks (opposite-direction control);
//                        any other value or unset = raise (default)
//   ORB_F_H_CAP          override the per-cell cap of the over-exposed interior (default 20; scan 10 / 40)
//   ORB_SBA_HCAP_PROBE   non-zero = write the per-level cap-trigger counters
//   ORB_SBA_HCAP_CSV     full path of the probe CSV (default: $QAR_OUTPUT_DIR/hcap_probe.csv)
//
// Example usage (one binary, environment variables switched per group):
//   ORB_F_H_CAP=10 ./Examples/Stereo-Inertial ...
//   ORB_AFAST_OVER_DIR=-1 ./Examples/Stereo-Inertial ...
//   ORB_SBA_HCAP_PROBE=1 ./Examples/Stereo-Inertial ...
//   ORB_AFAST_MODE=1 ./Examples/Stereo-Inertial ...   (R1-1 control group, see below)
#if defined(ORB_USE_ADAPTIVE_FAST) || defined(ORB_USE_SPECULAR_RESAMPLE)
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <mutex>
#include <string>

namespace orbAblation {

struct RuntimeParams
{
    int  overDir;      // +1 = raise on over-exposure (default); -1 = lower (opposite-direction control)
    int  hCap;         // per-cell cap of the over-exposed interior
    bool hcapProbe;    // whether to write hcap_probe.csv
    // ------------------------------------------------------------------
    // REV 2026-11-10 (reviewer R1-1): simple block-wise threshold baseline.
    //   0 (default) = full ETA-FAST, bit-for-bit identical to the published
    //                 implementation.  The branch in ORBextractor.cc is NOT
    //                 taken, so this revision cannot change any existing
    //                 result unless the variable below is explicitly set.
    //   1           = "binary block-wise" control requested by the reviewer:
    //                 weak-texture block -> T_LOW (=7), all other blocks ->
    //                 iniThFAST (=20).  No continuous sigma modulation, no
    //                 over-exposure branch, no specular handling.
    //   Set with:  ORB_AFAST_MODE=1 ./stereo_inertial_euroc ...
    //   No recompilation needed to switch modes (runtime getenv).
    // ------------------------------------------------------------------
    int  afastMode;

    RuntimeParams()
    {
#ifdef ORB_F_H_CAP
        hCap = ORB_F_H_CAP;
#else
        hCap = 20;     // legal default even without SBA-FR, so no undefined macro is referenced
#endif
        overDir   = 1;
        hcapProbe = false;
        afastMode = 0;

        if (const char* s = ::getenv("ORB_F_H_CAP"))
        {
            const int v = ::atoi(s);
            if (v > 0) hCap = v;         // non-positive values are ignored
        }
        if (const char* s = ::getenv("ORB_AFAST_OVER_DIR"))
        {
            if (::atoi(s) < 0) overDir = -1;
        }
        if (const char* s = ::getenv("ORB_SBA_HCAP_PROBE"))
        {
            hcapProbe = (::atoi(s) != 0);
        }
        if (const char* s = ::getenv("ORB_AFAST_MODE"))
        {
            const int v = ::atoi(s);
            if (v == 1) afastMode = 1;   // only 1 is accepted; anything else keeps the default 0
        }
    }
};

// Magic static: thread-safe since C++11; both stereo extraction threads share one parameter set
inline RuntimeParams& params()
{
    static RuntimeParams p;
    return p;
}

// H_cap probe: shows whether the cap actually binds.
// One row per level (row,level,n_cells_over,n_cells_cap_hit,n_over_cand,n_over_kept,n_dropped);
// the destructor appends the run totals as a SUMMARY block. Used only with ORB_USE_SPECULAR_RESAMPLE.
class HcapProbe
{
public:
    static HcapProbe& inst()
    {
        static HcapProbe s;
        return s;
    }

    // The destructor is public: for a function-local static the compiler registers it in the context of
    // inst(), so keeping it accessible avoids errors on compilers that reject a private destructor.
    ~HcapProbe() { closeLocked(); }

    void addLevel(int level, int nCellsOver, int nCellsHit,
                  long nOverCand, long nOverKept, long nDropped)
    {
        if (!params().hcapProbe) return;          // zero-cost return when disabled
        std::lock_guard<std::mutex> lk(mtx_);
        if (!triedOpen_ && !openLocked()) return;
        if (ofs_.is_open())
        {
            ofs_ << (++row_) << ',' << level << ',' << nCellsOver << ',' << nCellsHit
                 << ',' << nOverCand << ',' << nOverKept << ',' << nDropped << '\n';
            ofs_.flush();
        }
        tCellsOver_ += nCellsOver;  tCellsHit_ += nCellsHit;
        tOverCand_  += nOverCand;   tOverKept_ += nOverKept;
        tDropped_   += nDropped;
    }

private:
    HcapProbe() : row_(0), triedOpen_(false),
                  tCellsOver_(0), tCellsHit_(0), tOverCand_(0), tOverKept_(0), tDropped_(0) {}

    bool openLocked()
    {
        triedOpen_ = true;
        std::string p;
        if (const char* s = ::getenv("ORB_SBA_HCAP_CSV")) p = s;
        else p = qarOutputFile("hcap_probe.csv");

        ofs_.open(p);
        if (!ofs_.is_open())
        {
            std::fprintf(stderr, "[HcapProbe] cannot write %s (the parent directory must exist)\n", p.c_str());
            return false;
        }
        ofs_ << "row,level,n_cells_over,n_cells_cap_hit,n_over_cand,n_over_kept,n_dropped\n";
        ofs_ << "# n_cells_over     = cells with at least one over-exposed candidate (the scope of H_cap)\n";
        ofs_ << "# n_cells_cap_hit  = cells whose over-exposed candidates exceed H_cap (the cap binds)\n";
        ofs_ << "# n_dropped        = over-exposed candidates discarded by the cap\n";
        ofs_ << "# h_cap,"   << params().hCap << "\n";
        ofs_ << "# over_dir," << params().overDir << "\n";
        ofs_.flush();
        return true;
    }

    void closeLocked()
    {
        if (!ofs_.is_open()) return;
        ofs_ << "\n# === HCAP SUMMARY (all levels accumulated) ===\n";
        ofs_ << "# h_cap,"            << params().hCap << "\n";
        ofs_ << "# over_dir,"         << params().overDir << "\n";
        ofs_ << "# n_cells_over,"     << tCellsOver_ << "\n";
        ofs_ << "# n_cells_cap_hit,"  << tCellsHit_ << "\n";
        ofs_ << "# cap_hit_rate,"     << (tCellsOver_ > 0 ? (double)tCellsHit_ / tCellsOver_ : 0.0) << "\n";
        ofs_ << "# n_over_cand,"      << tOverCand_ << "\n";
        ofs_ << "# n_over_kept,"      << tOverKept_ << "\n";
        ofs_ << "# n_dropped_by_cap," << tDropped_ << "\n";
        ofs_ << "# drop_ratio,"       << (tOverCand_ > 0 ? (double)tDropped_ / tOverCand_ : 0.0) << "\n";
        ofs_.flush();
        ofs_.close();
    }

    std::ofstream ofs_;
    std::mutex    mtx_;
    long row_;
    bool triedOpen_;
    long tCellsOver_, tCellsHit_, tOverCand_, tOverKept_, tDropped_;
};

} // namespace orbAblation
#endif // ORB_USE_ADAPTIVE_FAST || ORB_USE_SPECULAR_RESAMPLE

#endif // ORB_INNOVATION_CONFIG_H
