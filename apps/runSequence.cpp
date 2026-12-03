// runSequence <sequence_folder> [options]
//
// Runs BEPnP stereo visual odometry over one OV2SLAM-exported KITTI sequence
// and monitors its accuracy frame by frame. Port of the main loop of
// run_kitti_currentfeature.m:
//
//   for each current frame k:
//     pair it with its active keyframe, triangulate the shared landmarks with
//     uncertainty, solve the bias-eliminated PnP for the KF-L -> CF-L pose,
//     refine it with the covariance-whitened LM iteration (step 8h of
//     weighted_pose_est_three_views_add_3D_uncertainty11.m), chain it into
//     the trajectory, and update ATE (non-aligned and aligned)
//     and RPE against ground truth;
//     when k is the next keyframe, refine the finished keyframe segment with
//     the epipolar-line bundle adjustment and overwrite it.
//   At the end, print the RMSE table in the layout of print_metrics.
//
// The folder holds everything for one sequence (see resolve_sequence_folder):
//   kitti_data/ov2_bundles/04_gray/
//     04_gray_pnp_stream.txt, 04_gray_stereo_data.txt,
//     04_gt_pose.txt, 04_ov2_frontend_pose.txt
// The sequence number and rig come from the folder name.
//
// Options:
//   --headless          no window, console only
//   --save-figure <png> save the plot window when the run finishes
//   --close-when-done   close the window when the run finishes
//   --dark              start the plot window with the dark palette
//   --csv <file>        write the final per-frame errors as CSV
//   --no-ba             skip bundle adjustment
//   --ba-max-step <m>   reject a BA segment if any pose moves more than this
//                       (default 2 m; 0 accepts every refinement, as MATLAB)
//   --no-refine         chain the BEPnP pose without the whitened LM refinement
//   --refine-max-step <m> keep the BEPnP pose if the LM refinement moves it more
//                       than this (default 1 m; 0 accepts every refinement,
//                       as MATLAB)
//   --quiet             one console line per keyframe instead of per frame

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "bepnp/ba/EpipolarBundleAdjustment.hpp"
#include "bepnp/core/bearings.hpp"
#include "bepnp/core/frame.hpp"
#include "bepnp/core/stereo_frame.hpp"
#include "bepnp/eval/trajectory_metrics.hpp"
#include "bepnp/io/calibration.hpp"
#include "bepnp/io/pnp_stream_reader.hpp"
#include "bepnp/io/sequence_folder.hpp"
#include "bepnp/io/stereo_matches_reader.hpp"
#include "bepnp/pipeline/keyframe_tracker.hpp"
#include "bepnp/pipeline/odometry_trajectory.hpp"
#include "bepnp/uncertainty_gv/BiasElimAbsolutePoseProblem.hpp"
#include "bepnp/uncertainty_gv/NoisyStereoTriangulation.hpp"
#include "bepnp/uncertainty_gv/WhitenedPoseRefinement.hpp"
#include "bepnp/uncertainty_gv/adapters/BiasElimAbsoluteAdapter.hpp"
#include "bepnp/uncertainty_gv/adapters/NoisyStereoCentralRelativeAdapter.hpp"

#ifdef BEPNP_HAVE_VIEWER
#include "bepnp/viewer/live_viewer.hpp"
#endif

namespace {

using bepnp::Mat4;
using bepnp::PoseList;
namespace ev = bepnp::eval;

// ---------------------------------------------------------------------------
// Command line
// ---------------------------------------------------------------------------
struct Args {
  std::string folder;
  bool headless = false;
  std::string saveFigure;
  bool closeWhenDone = false;
  bool dark = false;
  std::string csv;
  bool runBa = true;
  double baMaxStep = 2.0;  // m; <= 0 accepts every refinement
  bool refine = true;         // whitened LM after BEPnP (MATLAB step 8h)
  double refineMaxStep = 1.0; // m; <= 0 accepts every refinement
  bool quiet = false;
};

void printUsage(const char* prog) {
  std::cerr
      << "usage: " << prog << " <sequence_folder> [options]\n"
      << "  e.g. " << prog << " kitti_data/ov2_bundles/04_gray\n"
      << "options:\n"
      << "  --headless          no plot window\n"
      << "  --save-figure <png> save the plot window when the run finishes\n"
      << "  --close-when-done   close the plot window when the run finishes\n"
      << "  --dark              start the plot window with the dark palette\n"
      << "  --csv <file>        write per-frame errors as CSV\n"
      << "  --no-ba             skip the epipolar-line bundle adjustment\n"
      << "  --ba-max-step <m>   reject a BA segment if any pose moves more than\n"
      << "                      this (default 2 m; 0 = accept all, as MATLAB)\n"
      << "  --no-refine         chain the BEPnP pose without the whitened LM\n"
      << "                      refinement\n"
      << "  --refine-max-step <m> keep the BEPnP pose if the LM refinement moves\n"
      << "                      it more than this (default 1 m; 0 = accept\n"
      << "                      all, as MATLAB)\n"
      << "  --quiet             print one line per keyframe, not per frame\n";
}

Args parseArgs(int argc, char** argv) {
  Args a;
  for (int i = 1; i < argc; ++i) {
    const std::string s = argv[i];
    auto value = [&]() -> std::string {
      if (i + 1 >= argc) {
        throw std::invalid_argument(s + " needs a value");
      }
      return argv[++i];
    };
    if (s == "--headless") {
      a.headless = true;
    } else if (s == "--save-figure") {
      a.saveFigure = value();
    } else if (s == "--close-when-done") {
      a.closeWhenDone = true;
    } else if (s == "--dark") {
      a.dark = true;
    } else if (s == "--csv") {
      a.csv = value();
    } else if (s == "--ba-max-step") {
      a.baMaxStep = std::stod(value());
    } else if (s == "--no-refine") {
      a.refine = false;
    } else if (s == "--refine-max-step") {
      a.refineMaxStep = std::stod(value());
    } else if (s == "--no-ba") {
      a.runBa = false;
    } else if (s == "--quiet") {
      a.quiet = true;
    } else if (s == "-h" || s == "--help") {
      throw std::invalid_argument("");
    } else if (!s.empty() && s[0] == '-') {
      throw std::invalid_argument("unknown option " + s);
    } else if (a.folder.empty()) {
      a.folder = s;
    } else {
      throw std::invalid_argument("only one sequence folder may be given");
    }
  }
  if (a.folder.empty()) {
    throw std::invalid_argument("missing <sequence_folder>");
  }
  return a;
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// 4x4 pose of CF-L in KF-L (MATLAB: est_T = [R21', -R21' * t21; 0 0 0 1]).
/// Works for BiasElimPoseResult and WhitenedLMResult.
template <typename PoseResult>
Mat4 toHomogeneous(const PoseResult& r) {
  Mat4 T = Mat4::Identity();
  T.topLeftCorner<3, 3>() = r.R_wc;
  T.topRightCorner<3, 1>() = r.t_wc;
  return T;
}

Mat4 rigidInverse(const Mat4& T) {
  Mat4 inv = Mat4::Identity();
  inv.topLeftCorner<3, 3>() = T.topLeftCorner<3, 3>().transpose();
  inv.topRightCorner<3, 1>() =
      -inv.topLeftCorner<3, 3>() * T.topRightCorner<3, 1>();
  return inv;
}

/// Poses relative to frame 0: out[k] = inv(P_0) * P_k, optionally after
/// bringing them into this rig with T_20 * P * T_20^-1 (ground truth).
PoseList relativeToFirst(const PoseList& poses, std::size_t count,
                         const Mat4& T20) {
  const Mat4 T20inv = rigidInverse(T20);
  PoseList out;
  out.reserve(count);
  const Mat4 P0inv = rigidInverse(T20 * poses[0] * T20inv);
  for (std::size_t k = 0; k < count; ++k) {
    out.push_back(P0inv * (T20 * poses[k] * T20inv));
  }
  return out;
}

void printTable(const char* title, const ev::ErrorStats ev::TrajectoryMetrics::*m,
                const ev::TrajectoryMetrics& init, const ev::TrajectoryMetrics& ba,
                const ev::TrajectoryMetrics* ov2) {
  std::cout << "\n========== " << title << " ==========\n"
            << "Method        Translation(m)    Rotation(deg)\n";
  auto row = [&](const char* name, const ev::TrajectoryMetrics& t) {
    std::cout << std::left << std::setw(12) << name << std::right
              << std::setw(14) << (t.*m).rmseTrans << "    " << std::setw(12)
              << (t.*m).rmseRotDeg << "\n";
  };
  row("EIV-Initial", init);
  row("EIV-BA", ba);
  if (ov2 != nullptr) {
    row("OV2SLAM", *ov2);
  }
}

bepnp::EpipolarBAOptions baOptions(const Args& args) {
  bepnp::EpipolarBAOptions o;
  o.maxTranslationChange = args.baMaxStep;
  return o;
}

bepnp::WhitenedLMOptions refineOptions(const Args& args) {
  bepnp::WhitenedLMOptions o;  // MATLAB defaults (pnpTlsDelta 1e3, fixed whitening)
  o.maxTranslationChange = args.refineMaxStep;
  return o;
}

/// "> 2 m" for a positive limit, "check off" otherwise.
std::string limitText(double limit) {
  if (limit <= 0.0) return "check off";
  std::ostringstream os;
  os << "> " << limit << " m";
  return os.str();
}

// ---------------------------------------------------------------------------
// The run
// ---------------------------------------------------------------------------
class SequenceRun {
 public:
  SequenceRun(const Args& args, const bepnp::SequenceFolder& seq)
      : args_(args),
        seq_(seq),
        calib_(bepnp::kitti_calibration(seq.sequence)),
        keyframes_(bepnp::read_stereo_matches(seq.stereoDataPath)),
        frames_(bepnp::read_pnp_stream(seq.pnpStreamPath)),
        ba_(calib_, baOptions(args)),
        refineOpts_(refineOptions(args)) {
    for (const bepnp::Frame& f : frames_) {
      byId_.emplace(f.frameId, &f);
      numFrames_ = std::max(numFrames_, static_cast<std::size_t>(f.frameId));
    }

    if (seq.gtPosePath) {
      const PoseList gt = bepnp::read_kitti_poses(*seq.gtPosePath);
      numFrames_ = std::min(numFrames_, gt.size() - 1);
      gtRaw_ = gt;
    } else {
      std::cerr << "warning: no *_gt_pose.txt in " << seq.folder
                << " -- errors will not be computed.\n";
    }
    if (seq.ov2PosePath) {
      const PoseList ov2 = bepnp::read_kitti_poses(*seq.ov2PosePath);
      if (ov2.size() - 1 < numFrames_) {
        std::cerr << "warning: OV2 pose file has " << ov2.size()
                  << " rows; stopping at frame " << ov2.size() - 1 << "\n";
        numFrames_ = ov2.size() - 1;
      }
      ov2Raw_ = ov2;
    } else {
      std::cerr << "warning: no *_ov2_frontend_pose.txt in " << seq.folder
                << " -- the OV2 comparison is skipped.\n";
    }

    // Ground truth in this rig (T_20 conjugation), OV2 as is -- both relative
    // to frame 0, which is what chaining the KF-relative poses gives in
    // run_kitti_currentfeature.m.
    if (hasGt()) gt_ = relativeToFirst(gtRaw_, numFrames_ + 1, calib_.T_20);
    if (hasOv2()) ov2_ = relativeToFirst(ov2Raw_, numFrames_ + 1, Mat4::Identity());

    std::cout << "KITTI " << bepnp::to_string(seq.sequence) << ": " << calib_
              << "\n"
              << "Read " << keyframes_.size() << " keyframes, "
              << frames_.size() << " current frames; running frames 1.."
              << numFrames_ << (hasGt() ? " with ground truth" : "")
              << (hasOv2() ? " and OV2 poses" : "") << ".\n";
  }

  bool hasGt() const { return !gtRaw_.empty(); }
  bool hasOv2() const { return !ov2Raw_.empty(); }

  using Publisher = std::function<void(bool baChanged, bool finished)>;

  /// Process the sequence. `publish` is called after every frame; `stop` is
  /// polled so a closed window can end the run early.
  void run(const Publisher& publish, const std::atomic<bool>& stop) {
    bepnp::KeyframeTracker tracker(keyframes_);
    relInit_.assign(1, Mat4::Identity());
    solved_.assign(1, true);
    numTracked_.assign(1, 0);
    numUsed_.assign(1, 0);

    if (hasGt()) {
      evalInit_.push(gt_[0], Mat4::Identity());
      evalBa_.push(gt_[0], Mat4::Identity());
      if (hasOv2()) evalOv2_.push(gt_[0], ov2_[0]);
    }

    std::cout << std::fixed << std::setprecision(4);
    for (std::size_t k = 1; k <= numFrames_ && !stop.load(); ++k) {
      const int frameId = static_cast<int>(k);
      const bool isKeyframe = tracker.isKeyframe(frameId);
      const bepnp::StereoFrame& kf = tracker.activeKeyframe();

      std::string solveInfo;
      Mat4 rel = Mat4::Identity();
      bool ok = false;
      std::size_t tracked = 0, used = 0;
      const auto it = byId_.find(frameId);
      if (it == byId_.end()) {
        solveInfo = "no tracks in the stream";
      } else {
        ok = solveFrame(frameId, kf, *it->second, rel, solveInfo, tracked, used);
      }
      numTracked_.push_back(tracked);
      numUsed_.push_back(used);
      relInit_.push_back(rel);
      solved_.push_back(ok);

      trajInit_.add(rel, isKeyframe);
      trajBa_.add(rel, isKeyframe);
      if (hasGt()) {
        evalInit_.push(gt_[k], trajInit_.pose(k));
        evalBa_.push(gt_[k], trajBa_.pose(k));
        if (hasOv2()) evalOv2_.push(gt_[k], ov2_[k]);
      }

      if (!args_.quiet || isKeyframe) {
        std::cout << "frame " << std::setw(4) << k << " -> KF#"
                  << tracker.activeIndex() << " (anchor " << kf.frameId
                  << "): " << solveInfo;
        if (hasGt()) {
          const ev::PoseError raw = evalBa_.ateRaw().back();
          const ev::PoseError al = evalBa_.latestAlignedError();
          std::cout << " | ATE " << raw.trans << " m, ATE-al " << al.trans
                    << " m, RPE " << evalBa_.rpe().back().trans << " m";
        }
        std::cout << (isKeyframe ? "  [keyframe]" : "") << "\n";
      }

      bool baChanged = false;
      const std::size_t kfBefore = tracker.activeIndex();
      if (tracker.advanceIfKeyframe(frameId) && args_.runBa) {
        baChanged = refineSegment(keyframes_[kfBefore],
                                  keyframes_[tracker.activeIndex()]);
      }
      processed_ = k;
      publish(baChanged, false);
    }
    publish(true, true);
  }

  /// Final report, laid out like print_metrics in run_kitti_currentfeature.m.
  void printSummary() const {
    std::cout << "\nframes processed " << processed_ << " / " << numFrames_
              << ", solved " << numSolved_ << ", skipped " << numFailed_;
    if (args_.refine) {
      std::cout << "; LM refined " << numRefined_ << ", rejected ("
                << limitText(refineOpts_.maxTranslationChange) << ") "
                << numRefineRejected_;
    } else {
      std::cout << "; LM refinement off";
    }
    std::cout << "; BA segments refined " << numBa_ << ", rejected ("
              << limitText(ba_.options().maxTranslationChange) << ") "
              << numBaRejected_ << ", skipped " << numBaSkipped_ << "\n";
    if (!hasGt()) {
      return;
    }
    const std::size_t n = processed_ + 1;
    const PoseList gt(gt_.begin(), gt_.begin() + static_cast<long>(n));
    const ev::TrajectoryMetrics init = ev::evaluate_trajectory(gt, trajInit_.poses());
    const ev::TrajectoryMetrics ba = ev::evaluate_trajectory(gt, trajBa_.poses());
    ev::TrajectoryMetrics ov2;
    if (hasOv2()) {
      ov2 = ev::evaluate_trajectory(
          gt, PoseList(ov2_.begin(), ov2_.begin() + static_cast<long>(n)));
    }
    const ev::TrajectoryMetrics* ov2p = hasOv2() ? &ov2 : nullptr;

    std::cout << "\nKITTI sequence " << bepnp::to_string(seq_.sequence) << "\n";
    printTable("ATE without alignment", &ev::TrajectoryMetrics::ateRaw, init, ba, ov2p);
    printTable("ATE with alignment", &ev::TrajectoryMetrics::ateAligned, init, ba, ov2p);
    printTable("RPE", &ev::TrajectoryMetrics::rpe, init, ba, ov2p);
  }

  /// Per-frame errors of the final trajectories.
  void writeCsv(const std::string& path) const {
    if (!hasGt()) {
      std::cerr << "--csv: no ground truth, nothing to write\n";
      return;
    }
    std::ofstream out(path);
    if (!out) {
      throw std::runtime_error("cannot write " + path);
    }
    const std::size_t n = processed_ + 1;
    const PoseList gt(gt_.begin(), gt_.begin() + static_cast<long>(n));
    struct M {
      const char* name;
      std::vector<ev::PoseError> raw, al, rpe;
    };
    std::vector<M> methods;
    auto add = [&](const char* name, const PoseList& est) {
      methods.push_back({name, ev::ate_series(gt, est, false),
                         ev::ate_series(gt, est, true), ev::rpe_series(gt, est)});
    };
    add("init", trajInit_.poses());
    add("ba", trajBa_.poses());
    if (hasOv2()) add("ov2", PoseList(ov2_.begin(), ov2_.begin() + static_cast<long>(n)));

    out << "frame";
    for (const M& m : methods) {
      for (const char* c : {"ate_t", "ate_r", "ate_al_t", "ate_al_r", "rpe_t", "rpe_r"}) {
        out << "," << m.name << "_" << c;
      }
    }
    out << "\n" << std::setprecision(9);
    for (std::size_t k = 0; k < n; ++k) {
      out << k;
      for (const M& m : methods) {
        out << "," << m.raw[k].trans << "," << m.raw[k].rotDeg << ","
            << m.al[k].trans << "," << m.al[k].rotDeg;
        if (k >= 1) {
          out << "," << m.rpe[k - 1].trans << "," << m.rpe[k - 1].rotDeg;
        } else {
          out << ",,";
        }
      }
      out << "\n";
    }
    std::cout << "Wrote per-frame errors to " << path << "\n";
  }

#ifdef BEPNP_HAVE_VIEWER
  bepnp::viewer::LivePlotData snapshot(bool finished) const {
    namespace vw = bepnp::viewer;
    vw::LivePlotData d;
    d.sequenceName = bepnp::to_string(seq_.sequence);
    d.currentFrame = processed_;
    d.totalFrames = numFrames_;
    d.baSegments = numBa_;
    d.finished = finished;
    d.hasGroundTruth = hasGt();
    d.hasOv2 = hasOv2();

    auto path = [](const PoseList& poses, std::size_t n) {
      vw::Path p;
      for (std::size_t k = 0; k < n; ++k) {
        p.x.push_back(poses[k](0, 3));
        p.z.push_back(poses[k](2, 3));
      }
      return p;
    };
    const std::size_t n = trajBa_.size();
    d.estimatePath = path(trajBa_.poses(), n);
    if (hasGt()) d.gt = path(gt_, n);
    if (hasOv2()) d.ov2Path = path(ov2_, n);

    auto series = [](const ev::TrajectoryEvaluator& e) {
      vw::ErrorSeries s;
      const std::vector<ev::PoseError> al = e.ateAligned();
      for (std::size_t k = 0; k < e.size(); ++k) {
        s.frame.push_back(static_cast<double>(k));
        s.ateRawTrans.push_back(e.ateRaw()[k].trans);
        s.ateRawRotDeg.push_back(e.ateRaw()[k].rotDeg);
        s.ateAlignedTrans.push_back(al[k].trans);
        s.ateAlignedRotDeg.push_back(al[k].rotDeg);
        if (e.hasRpe(k)) {
          s.rpeFrame.push_back(static_cast<double>(k));
          s.rpeTrans.push_back(e.rpe()[k].trans);
          s.rpeRotDeg.push_back(e.rpe()[k].rotDeg);
        }
      }
      const ev::TrajectoryMetrics m = e.summary();
      s.rmseAteRaw = m.ateRaw.rmseTrans;
      s.rmseAteAligned = m.ateAligned.rmseTrans;
      s.rmseRpe = m.rpe.rmseTrans;
      return s;
    };
    for (std::size_t k = 1; k < numUsed_.size(); ++k) {
      d.correspondences.frame.push_back(static_cast<double>(k));
      d.correspondences.tracked.push_back(static_cast<double>(numTracked_[k]));
      d.correspondences.used.push_back(static_cast<double>(numUsed_[k]));
    }
    if (hasGt()) {
      d.estimate = series(evalBa_);
      if (hasOv2()) d.ov2 = series(evalOv2_);
    }
    return d;
  }
#endif

 private:
  /// BEPnP for one current frame against its keyframe, then the whitened LM
  /// refinement (MATLAB step 8h). Returns false (and leaves `rel` at identity,
  /// as MATLAB fills missing frames) on failure.
  bool solveFrame(int frameId, const bepnp::StereoFrame& kf,
                  const bepnp::Frame& frame, Mat4& rel, std::string& info,
                  std::size_t& numTracked, std::size_t& numUsed) {
    // Id-aligned bearings for the three views, OV2 inliers only. `tb` owns
    // the vectors the adapters reference, so it must outlive them.
    const bepnp::StereoTrackBearings tb =
        bepnp::associateBearings(kf, frame, calib_);
    info = std::to_string(tb.size()) + " pts";
    numTracked = tb.size();
    numUsed = 0;
    try {
      const bepnp::NoisyStereoCentralRelativeAdapter noisyStereoAdapter(
          tb.kfLeft, tb.kfRight, tb.cfLeft, calib_.t_l1_r1, calib_.R_l1_r1);
      // pts[i] is landmark tb.pointIds[i], expressed in KF-left.
      const auto pts =
          bepnp::triangulation::triangulateAllWithCovariance(noisyStereoAdapter);
      const bepnp::triangulation::PointsWithCovariances split =
          bepnp::triangulation::splitPointsAndCovariances(pts);
      bepnp::BiasElimAbsoluteAdapter adapter(tb.cfLeft, split.points,
                                                   split.covariances);
      adapter.runDepthFilter();
      const bepnp::BiasElimPoseResult r =
          bepnp::BiasElimAbsolutePoseProblem(adapter).solve();
      rel = toHomogeneous(r);
      numUsed = r.numCorrespondences;
      ++numSolved_;
      std::ostringstream os;
      os << std::fixed << std::setprecision(2) << ", bias "
         << r.biasRatioPercent << "%";

      if (args_.refine) {
        // OpenGV style: the refinement starts from the pose held by the adapter.
        // NOTE: uses the same correspondences as the solve; pass the solve's
        //       indices here once L1 trimming is ported.
        adapter.setR(r.R_wc);
        adapter.sett(r.t_wc);
        const bepnp::WhitenedLMResult lm =
            bepnp::absolute_pose::optimize_nonlinear_whitened(adapter, refineOpts_);
        if (lm.accepted) {
          rel = toHomogeneous(lm);
          ++numRefined_;
          os << ", LM " << std::setprecision(3) << lm.translationChange
             << " m / " << lm.rotationChangeDeg << " deg";
        } else {
          // The frame keeps its BEPnP pose. Always reported, even --quiet.
          ++numRefineRejected_;
          os << ", LM rejected";
          std::cout << "  LM frame " << frameId << " rejected: "
                    << lm.rejectReason << "; keeping the BEPnP pose\n";
        }
      }
      info += os.str();
      return true;
    } catch (const std::exception& e) {
      ++numFailed_;
      info += ", solve skipped (" + std::string(e.what()) + ")";
      return false;
    }
  }

  /// Epipolar-line BA over the segment kf1 -> kf2 (Epipolar_BA_Multi), then
  /// overwrite those frames in the BA trajectory and its errors.
  bool refineSegment(const bepnp::StereoFrame& kf1,
                     const bepnp::StereoFrame& kf2) {
    const std::size_t first = static_cast<std::size_t>(kf1.frameId) + 1;
    const std::size_t last = static_cast<std::size_t>(kf2.frameId);
    if (first > last || last >= relInit_.size()) {
      return false;
    }

    std::vector<const bepnp::Frame*> frames;
    PoseList init;
    for (std::size_t k = first; k <= last; ++k) {
      const auto it = byId_.find(static_cast<int>(k));
      if (!solved_[k] || it == byId_.end()) {
        ++numBaSkipped_;
        std::cout << "  BA " << first << ".." << last
                  << " skipped: frame " << k << " has no initial pose\n";
        return false;
      }
      if (k < last) frames.push_back(it->second);
      init.push_back(relInit_[k]);
    }

    try {
      const bepnp::EpipolarBAResult r = ba_.refine(kf1, kf2, frames, init);
      if (!r.accepted) {
        // The segment keeps its BEPnP poses. Always reported, even --quiet.
        ++numBaRejected_;
        std::cout << "  BA " << first << ".." << last << " rejected: a pose moved "
                  << std::setprecision(2) << r.maxTranslationChange << " m (limit "
                  << ba_.options().maxTranslationChange << " m), in-band "
                  << r.initialInBand << " -> " << r.finalInBand
                  << std::setprecision(4) << "\n";
        return false;
      }
      trajBa_.replaceRelative(first, r.poses);
      if (hasGt()) {
        for (std::size_t k = first; k < trajBa_.size(); ++k) {
          evalBa_.update(k, trajBa_.pose(k));
        }
      }
      ++numBa_;
      if (!args_.quiet) {
        std::cout << "  BA " << first << ".." << last << ": " << r.poses.size()
                  << " poses, " << r.numResiduals << " residuals, cost "
                  << std::setprecision(1) << r.initialCost << " -> "
                  << r.finalCost << std::setprecision(4) << ", in-band "
                  << r.initialInBand << " -> " << r.finalInBand << ", max move "
                  << std::setprecision(3) << r.maxTranslationChange << " m, "
                  << r.iterations << " it" << std::setprecision(4) << "\n";
      }
      return true;
    } catch (const std::exception& e) {
      ++numBaSkipped_;
      std::cout << "  BA " << first << ".." << last << " skipped: " << e.what()
                << "\n";
      return false;
    }
  }

  const Args& args_;
  const bepnp::SequenceFolder& seq_;
  bepnp::Calibration calib_;
  std::vector<bepnp::StereoFrame> keyframes_;
  std::vector<bepnp::Frame> frames_;
  std::unordered_map<int, const bepnp::Frame*> byId_;
  bepnp::EpipolarBundleAdjustment ba_;
  bepnp::WhitenedLMOptions refineOpts_;

  std::size_t numFrames_ = 0;
  std::size_t processed_ = 0;
  PoseList gtRaw_, ov2Raw_;  // as read
  PoseList gt_, ov2_;        // relative to frame 0, frames 0..numFrames_

  PoseList relInit_;          // BEPnP relative poses (KF-relative), by frame
  std::vector<bool> solved_;  // BEPnP succeeded, by frame
  std::vector<std::size_t> numTracked_;  // associated tracks, by frame
  std::vector<std::size_t> numUsed_;     // correspondences in the solve, by frame
  bepnp::OdometryTrajectory trajInit_;  // BEPnP only
  bepnp::OdometryTrajectory trajBa_;    // BEPnP + epipolar BA
  ev::TrajectoryEvaluator evalInit_, evalBa_, evalOv2_;

  std::size_t numSolved_ = 0, numFailed_ = 0, numBa_ = 0, numBaSkipped_ = 0,
              numBaRejected_ = 0, numRefined_ = 0, numRefineRejected_ = 0;
};

}  // namespace

int main(int argc, char** argv) {
  Args args;
  try {
    args = parseArgs(argc, argv);
  } catch (const std::exception& e) {
    if (e.what()[0] != '\0') std::cerr << "error: " << e.what() << "\n";
    printUsage(argv[0]);
    return EXIT_FAILURE;
  }

  try {
    const bepnp::SequenceFolder seq = bepnp::resolve_sequence_folder(args.folder);
    SequenceRun runner(args, seq);
    std::atomic<bool> stop{false};

#ifdef BEPNP_HAVE_VIEWER
    if (!args.headless) {
      // The solver starts on a worker thread straight away; the window is
      // then opened on the main thread (GLFW rule). If opening the window
      // fails, or stalls, the run carries on and prints its results anyway.
      //
      // `viewerMutex` guards the viewer pointer and the worker's `done` flag,
      // so a window that opens after the run has finished still gets the
      // final snapshot. Snapshots are throttled to ~30 Hz; BA updates and the
      // end always go.
      std::mutex viewerMutex;
      bepnp::viewer::LiveViewer* liveViewer = nullptr;
      bool workerDone = false;
      auto last = std::chrono::steady_clock::now() - std::chrono::seconds(1);
      const auto publish = [&](bool baChanged, bool finished) {
        const std::lock_guard<std::mutex> lock(viewerMutex);
        if (liveViewer == nullptr) return;
        const auto now = std::chrono::steady_clock::now();
        if (finished || baChanged || now - last > std::chrono::milliseconds(33)) {
          liveViewer->publish(runner.snapshot(finished));
          last = now;
        }
      };

      std::exception_ptr workerError;
      std::thread worker([&] {
        try {
          runner.run(publish, stop);
        } catch (...) {
          workerError = std::current_exception();
        }
        const std::lock_guard<std::mutex> lock(viewerMutex);
        workerDone = true;
      });

      std::unique_ptr<bepnp::viewer::LiveViewer> viewer;
      try {
        bepnp::viewer::LiveViewer::Options vo;
        vo.saveFigurePath = args.saveFigure;
        vo.closeWhenFinished = args.closeWhenDone;
        vo.darkPalette = args.dark;
        viewer = std::make_unique<bepnp::viewer::LiveViewer>(
            "BEPnP - KITTI " + bepnp::to_string(seq.sequence), vo);
      } catch (const std::exception& e) {
        std::cerr << "warning: no plot window (" << e.what()
                  << "); continuing without it.\n";
      }

      if (viewer) {
        {
          const std::lock_guard<std::mutex> lock(viewerMutex);
          liveViewer = viewer.get();
          if (workerDone) {
            liveViewer->publish(runner.snapshot(true));
          }
        }
        viewer->run();  // until the window is closed
        stop.store(true);
      }
      worker.join();
      {
        const std::lock_guard<std::mutex> lock(viewerMutex);
        liveViewer = nullptr;
      }
      if (workerError) std::rethrow_exception(workerError);
    } else
#endif
    {
      if (!args.headless) {
#ifndef BEPNP_HAVE_VIEWER
        std::cerr << "note: built without the viewer (BEPNP_BUILD_VIEWER=OFF "
                     "or GLFW missing); running headless.\n";
#endif
      }
      runner.run([](bool, bool) {}, stop);
    }

    runner.printSummary();
    if (!args.csv.empty()) {
      runner.writeCsv(args.csv);
    }
    return EXIT_SUCCESS;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return EXIT_FAILURE;
  }
}