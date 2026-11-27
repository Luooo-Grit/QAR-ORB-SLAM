/**
 * eval_retention.cpp -- 15-frame corner retention, Section 4.2 of the paper
 *
 * Purpose: on a EuRoC image sequence, measure the fraction of the corners detected
 * in the first frame of a window that can still be matched after 15 frames.
 * The program is fully decoupled from the ORB-SLAM3 pipeline but links
 * ORBextractor.cc directly, so feature extraction is identical to the one used
 * inside SLAM, with the same pyramid, the same octree and the same descriptor.
 *
 * Build from the repository root, or simply run ./script/build_retention.sh:
 *   G0, baseline:
 *     g++ -O2 -std=c++11 -DORB_QAR_PRESET_G0 eval_retention.cpp ../../src/ORBextractor.cc \
 *         -I../../include $(pkg-config --cflags --libs opencv) -o eval_retention_g0
 *   G1, ETA-FAST only: the same source, one preset flag, no file edited
 *     g++ -O2 -std=c++11 -DORB_QAR_PRESET_G1 eval_retention.cpp ../../src/ORBextractor.cc \
 *         -I../../include $(pkg-config --cflags --libs opencv) -o eval_retention_g1
 *
 * Usage:
 *   ./eval_retention_g0 <cam0/data directory> <output csv> [--gap 14] [--step 40] [--name MH_01_easy]
 *
 * Metric:
 *   denominator n_kp_first = final number of features returned by ORBextractor on the
 *                            first frame, after octree allocation, that is the points
 *                            SLAM actually uses
 *   numerator   n_inlier   = how many of those points have a geometrically consistent
 *                            match in the last frame
 *   match = bidirectional knnMatch on Hamming distance, Lowe ratio 0.75, mutual nearest
 *           neighbour
 *   geometrically consistent = larger of the fundamental-matrix RANSAC inliers and the
 *           homography RANSAC inliers; both models are tried and the larger count is
 *           taken, because in the multi-planar indoor scenes of EuRoC a homography is
 *           often more stable than a fundamental matrix, and taking the maximum avoids
 *           a model degeneracy pulling the numerator down
 *   retention = n_inlier / n_kp_first
 */
#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <opencv2/opencv.hpp>
#include "ORBextractor.h"

using std::vector;
using std::string;
using std::cout;
using std::cerr;
using std::endl;

// ---- extraction parameters identical to EuRoC.yaml: nFeatures/scaleFactor/nLevels/iniThFAST/minThFAST
static const int    ORB_NFEATURES   = 1000;
static const float  ORB_SCALEFACTOR = 1.2f;
static const int    ORB_NLEVELS     = 8;
static const int    ORB_INI_THFAST  = 20;
static const int    ORB_MIN_THFAST  = 7;

static const float  RATIO_TEST      = 0.75f;
static const double RANSAC_THRESH   = 3.0;
static const double RANSAC_CONF     = 0.99;

static double vmean(const vector<double>& v)
{
    if (v.empty()) return 0.0;
    double s = 0.0;
    for (double x : v) s += x;
    return s / (double)v.size();
}

static double vstd(const vector<double>& v)
{
    if (v.size() < 2) return 0.0;
    double m = vmean(v), s = 0.0;
    for (double x : v) s += (x - m) * (x - m);
    return std::sqrt(s / (double)(v.size() - 1));
}

// Infer the sequence name from .../<seq>/mav0/cam0/data, four levels above "data"
static string inferSeqName(const string& dir)
{
    vector<string> parts;
    string cur;
    for (char c : dir)
    {
        if (c == '/') { if (!cur.empty()) parts.push_back(cur); cur.clear(); }
        else cur.push_back(c);
    }
    if (!cur.empty()) parts.push_back(cur);
    // drop a possible empty trailing segment
    while (!parts.empty() && parts.back().empty()) parts.pop_back();
    if (parts.size() >= 4) return parts[parts.size() - 4];
    return "seq";
}

int main(int argc, char** argv)
{
    if (argc < 3)
    {
        cout << "usage: " << argv[0]
             << " <cam0/data directory> <output csv> [--gap 14] [--step 40] [--name SEQ]\n";
        return 1;
    }

    string dir = argv[1];
    string outCsv = argv[2];
    int gap = 14;          // frame gap: a 15-frame window is the first frame plus gap
    int step = 40;         // sampling stride of the window start, no overlap at 40
    string seqName = inferSeqName(dir);

    for (int i = 3; i + 1 < argc; i += 2)
    {
        string k = argv[i];
        if (k == "--gap")       gap  = std::max(1, atoi(argv[i + 1]));
        else if (k == "--step") step = std::max(1, atoi(argv[i + 1]));
        else if (k == "--name") seqName = argv[i + 1];
        else { cerr << "unknown option: " << k << endl; return 1; }
    }

    vector<cv::String> files;
    cv::glob(dir + "/*.png", files, false);
    if (files.empty())
    {
        cerr << "no png found: " << dir << "/*.png" << endl;
        return 1;
    }
    std::sort(files.begin(), files.end());   // fixed-width nanosecond names, so lexicographic order is time order
    const int N = (int)files.size();
    if (N <= gap)
    {
        cerr << "not enough frames: N=" << N << " gap=" << gap << endl;
        return 1;
    }

    // One instance is reused, so both extractions share the same pyramid and parameters
    // and no difference can come from initialization
    ORB_SLAM3::ORBextractor extractor(ORB_NFEATURES, ORB_SCALEFACTOR, ORB_NLEVELS,
                                      ORB_INI_THFAST, ORB_MIN_THFAST);
    // vLappingArea is indexed directly inside operator(), so two elements must be preset.
    // With {-1,-1} every point takes the mono branch and the output order follows the
    // pyramid level order.
    vector<int> vLapping(2, -1);

    cv::BFMatcher bf(cv::NORM_HAMMING, false);   // crossCheck is incompatible with knnMatch, so the mutual nearest neighbour test is done explicitly

    std::ofstream ofs(outCsv.c_str());
    if (!ofs)
    {
        cerr << "cannot write: " << outCsv << endl;
        return 1;
    }
#ifdef ORB_USE_ADAPTIVE_FAST
    const char* macro = "ETA_FAST_ON";
#else
    const char* macro = "BASELINE";
#endif
    ofs << "# seq=" << seqName << " gap=" << gap << " step=" << step
        << " nfeatures=" << ORB_NFEATURES << " levels=" << ORB_NLEVELS
        << " iniThFAST=" << ORB_INI_THFAST << " minThFAST=" << ORB_MIN_THFAST
        << " macro=" << macro << " total_frames=" << N << "\n";
    ofs << "window,t_first,t_last,n_kp_first,n_kp_end,n_matched,n_inlier,n_inlier_fund,n_inlier_homo,retention\n";

    vector<double> retVec, n0Vec;
    long long sumN0 = 0, sumNi = 0;
    int nWin = 0;

    for (int t = 0; t + gap < N; t += step)
    {
        cv::Mat im0 = cv::imread(files[t], cv::IMREAD_GRAYSCALE);
        cv::Mat im1 = cv::imread(files[t + gap], cv::IMREAD_GRAYSCALE);
        if (im0.empty() || im1.empty()) continue;

        vector<cv::KeyPoint> k0, k1;
        cv::Mat d0, d1;
        extractor(im0, cv::Mat(), k0, d0, vLapping);
        extractor(im1, cv::Mat(), k1, d1, vLapping);
        if (k0.empty() || k1.empty() || d0.empty() || d1.empty()) continue;

        // Bidirectional knn, ratio test and mutual nearest neighbour; a correspondence that
        // fails in either direction is treated as unreliable
        vector<vector<cv::DMatch> > m12, m21;
        bf.knnMatch(d0, d1, m12, 2);
        bf.knnMatch(d1, d0, m21, 2);

        vector<int> rev(k1.size(), -1);
        for (size_t i = 0; i < m21.size(); ++i)
        {
            if (m21[i].size() < 2) continue;
            if (m21[i][0].distance < RATIO_TEST * m21[i][1].distance)
                rev[m21[i][0].queryIdx] = m21[i][0].trainIdx;
        }

        vector<cv::Point2f> p0, p1;
        for (size_t i = 0; i < m12.size(); ++i)
        {
            if (m12[i].size() < 2) continue;
            if (!(m12[i][0].distance < RATIO_TEST * m12[i][1].distance)) continue;
            const int q = m12[i][0].queryIdx, tr = m12[i][0].trainIdx;
            if (rev[tr] != q) continue;
            p0.push_back(k0[q].pt);
            p1.push_back(k1[tr].pt);
        }

        int niFund = 0, niHomo = 0;
        if ((int)p0.size() >= 8)
        {
            cv::Mat maskF;
            cv::Mat F = cv::findFundamentalMat(p0, p1, cv::FM_RANSAC, RANSAC_THRESH, RANSAC_CONF, maskF);
            if (!F.empty() && !maskF.empty()) niFund = cv::countNonZero(maskF);

            cv::Mat maskH;
            cv::Mat H = cv::findHomography(p0, p1, cv::RANSAC, RANSAC_THRESH, maskH);
            if (!H.empty() && !maskH.empty()) niHomo = cv::countNonZero(maskH);
        }
        const int ni = std::max(niFund, niHomo);
        const double ret = (double)ni / (double)k0.size();

        ofs << nWin << "," << t << "," << (t + gap) << ","
            << k0.size() << "," << k1.size() << "," << p0.size() << ","
            << ni << "," << niFund << "," << niHomo << ","
            << std::fixed << std::setprecision(6) << ret << "\n";

        retVec.push_back(ret);
        n0Vec.push_back((double)k0.size());
        sumN0 += (long long)k0.size();
        sumNi += ni;
        ++nWin;
    }
    ofs.flush();

    if (nWin == 0)
    {
        cerr << "no valid window, check image reading and feature extraction" << endl;
        return 1;
    }

    const double pooled = (double)sumNi / (double)sumN0;
    ofs << "# SUMMARY,seq=" << seqName << ",windows=" << nWin
        << ",ret_mean=" << std::fixed << std::setprecision(6) << vmean(retVec)
        << ",ret_std=" << vstd(retVec)
        << ",n_kp_first_mean=" << vmean(n0Vec)
        << ",ret_pooled=" << pooled << "\n";
    ofs.close();

    cout << seqName << "  macro=" << macro << "  windows=" << nWin
         << "  retention mean=" << std::fixed << std::setprecision(4) << vmean(retVec)
         << " std=" << vstd(retVec)
         << " pooled=" << pooled
         << " n_kp_first=" << vmean(n0Vec) << endl;
    return 0;
}
