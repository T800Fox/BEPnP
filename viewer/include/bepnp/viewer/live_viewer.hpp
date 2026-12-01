#pragma once

#include <atomic>
#include <cstddef>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace bepnp {
namespace viewer {

/// Per-frame error series of one method. Index i of every vector belongs to
/// KITTI frame `frame[i]`; the RPE series has its own frame axis (the frame
/// each motion ends at).
struct ErrorSeries {
  std::vector<double> frame;
  std::vector<double> ateRawTrans, ateRawRotDeg;
  std::vector<double> ateAlignedTrans, ateAlignedRotDeg;
  std::vector<double> rpeFrame;
  std::vector<double> rpeTrans, rpeRotDeg;

  /// RMSE of the series as it stands (for the status line).
  double rmseAteRaw = 0.0, rmseAteAligned = 0.0, rmseRpe = 0.0;
};

/// Top-down path, KITTI camera x (right) against z (forward).
struct Path {
  std::vector<double> x;
  std::vector<double> z;
};

/// Snapshot of everything drawn in the window. The producer builds one and
/// hands it over with LiveViewer::publish(); the viewer draws the latest.
struct LivePlotData {
  std::string sequenceName;  ///< e.g. "04_gray"
  std::size_t currentFrame = 0;
  std::size_t totalFrames = 0;
  std::size_t baSegments = 0;  ///< keyframe segments refined so far
  bool finished = false;

  bool hasGroundTruth = false;
  bool hasOv2 = false;

  ErrorSeries estimate;  ///< BEPnP with epipolar-line BA
  ErrorSeries ov2;

  /// BEPnP correspondences per frame (independent of ground truth).
  /// `tracked`: KF/CF tracks associated for the frame; `used`: those left
  /// after the depth filter and fed to the solver (0 if the solve failed).
  struct Correspondences {
    std::vector<double> frame;
    std::vector<double> tracked;
    std::vector<double> used;
  } correspondences;

  Path gt;
  Path estimatePath;
  Path ov2Path;
};

/// Live 5-panel performance window (ImPlot on GLFW / OpenGL 3):
///   left column  ATE non-aligned, ATE aligned, RPE  (error vs frame),
///                correspondences per frame (tracked / used by BEPnP)
///   right        top-down trajectories
///                GT black dashed, OV2 orange solid, BEPnP+BA blue solid.
/// A checkbox switches between a light and a dark palette; in the dark one
/// GT is drawn light grey (still dashed) and the blue is brightened.
///
/// Threading: construct and run() on the main thread (GLFW requires it);
/// publish() may be called from any thread. run() returns when the window is
/// closed, or once the final snapshot has been drawn if closeWhenFinished.
class LiveViewer {
 public:
  struct Options {
    int width = 1600;
    int height = 1000;
    /// Save the window as PNG once the finished snapshot has been drawn.
    std::string saveFigurePath;
    /// Return from run() right after the finished snapshot is drawn/saved.
    bool closeWhenFinished = false;
    /// Start with the dark palette (can be toggled in the window).
    bool darkPalette = false;
  };

  /// Opens the window. Throws std::runtime_error if no display / OpenGL
  /// context is available (e.g. a headless machine).
  explicit LiveViewer(const std::string& title, Options options);
  ~LiveViewer();

  LiveViewer(const LiveViewer&) = delete;
  LiveViewer& operator=(const LiveViewer&) = delete;

  /// Hand over a new snapshot (thread-safe; the newest one wins).
  void publish(LivePlotData data);

  /// Event / draw loop. Blocks until the window is closed.
  void run();

  /// True once the user has closed the window (thread-safe). A producer can
  /// poll this to stop early.
  bool closed() const { return closed_.load(); }

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  std::atomic<bool> closed_{false};
};

}  // namespace viewer
}  // namespace bepnp
