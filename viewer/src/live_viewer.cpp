#include "bepnp/viewer/live_viewer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <utility>

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <implot.h>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

namespace bepnp {
namespace viewer {
namespace {

// Line styles (see the window sketch): GT dashed, OV2 / estimate solid.
// Each colour has a light-palette and a dark-palette variant: GT is black on
// the light background and light grey on the dark one, and the blue is
// brightened so it stays readable on dark.
struct LineColors {
  ImVec4 gt;
  ImVec4 ov2;
  ImVec4 est;
};
const LineColors kLightColors{ImVec4(0.00f, 0.00f, 0.00f, 1.0f),   // black
                              ImVec4(1.00f, 0.50f, 0.05f, 1.0f),   // orange
                              ImVec4(0.12f, 0.40f, 0.80f, 1.0f)};  // blue
const LineColors kDarkColors{ImVec4(0.90f, 0.90f, 0.90f, 1.0f),    // light grey
                             ImVec4(1.00f, 0.60f, 0.15f, 1.0f),    // orange
                             ImVec4(0.38f, 0.65f, 1.00f, 1.0f)};   // bright blue
constexpr float kLineWeight = 1.8f;
constexpr const char* kEstLabel = "BEPnP w/ Epipolar Line BA";
constexpr const char* kOv2Label = "OV2";
constexpr const char* kGtLabel = "GT";

/// ImPlot (v0.16) has no dash pattern, so cut the polyline into on/off
/// pieces of fixed *pixel* length and draw the "on" pieces as segments.
/// Must be called inside BeginPlot after SetupFinish().
void plotDashedLine(const char* label, const std::vector<double>& x,
                    const std::vector<double>& y, const ImVec4& color,
                    float dashPx = 9.0f, float gapPx = 6.0f) {
  const std::size_t n = std::min(x.size(), y.size());
  std::vector<double> sx;
  std::vector<double> sy;
  sx.reserve(2 * n);
  sy.reserve(2 * n);

  bool on = true;
  float remaining = dashPx;
  for (std::size_t i = 1; i < n; ++i) {
    const ImVec2 p0 = ImPlot::PlotToPixels(x[i - 1], y[i - 1]);
    const ImVec2 p1 = ImPlot::PlotToPixels(x[i], y[i]);
    const float len = std::hypot(p1.x - p0.x, p1.y - p0.y);
    if (!(len > 0.0f)) {
      continue;
    }
    auto at = [&](float s, double& ox, double& oy) {
      const double f = static_cast<double>(s / len);
      ox = x[i - 1] + f * (x[i] - x[i - 1]);
      oy = y[i - 1] + f * (y[i] - y[i - 1]);
    };
    float s = 0.0f;
    while (len - s > remaining) {
      const float e = s + remaining;
      if (on) {
        double ax, ay, bx, by;
        at(s, ax, ay);
        at(e, bx, by);
        sx.insert(sx.end(), {ax, bx});
        sy.insert(sy.end(), {ay, by});
      }
      s = e;
      on = !on;
      remaining = on ? dashPx : gapPx;
    }
    if (on) {
      double ax, ay;
      at(s, ax, ay);
      sx.insert(sx.end(), {ax, x[i]});
      sy.insert(sy.end(), {ay, y[i]});
    }
    remaining -= len - s;
  }

  ImPlot::SetNextLineStyle(color, kLineWeight);
  ImPlot::PlotLine(label, sx.data(), sy.data(), static_cast<int>(sx.size()),
                   ImPlotLineFlags_Segments);
}

void plotSolid(const char* label, const std::vector<double>& x,
               const std::vector<double>& y, const ImVec4& color) {
  const int n = static_cast<int>(std::min(x.size(), y.size()));
  ImPlot::SetNextLineStyle(color, kLineWeight);
  ImPlot::PlotLine(label, x.data(), y.data(), n);
}

bool writePng(const std::string& path, int w, int h) {
  std::vector<unsigned char> px(static_cast<std::size_t>(w) *
                                static_cast<std::size_t>(h) * 4u);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glReadBuffer(GL_BACK);
  glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
  // OpenGL rows run bottom-up.
  const std::size_t stride = static_cast<std::size_t>(w) * 4u;
  std::vector<unsigned char> flipped(px.size());
  for (int r = 0; r < h; ++r) {
    std::copy_n(px.begin() + static_cast<std::ptrdiff_t>(
                                 static_cast<std::size_t>(h - 1 - r) * stride),
                stride,
                flipped.begin() + static_cast<std::ptrdiff_t>(
                                      static_cast<std::size_t>(r) * stride));
  }
  return stbi_write_png(path.c_str(), w, h, 4, flipped.data(),
                        static_cast<int>(stride)) != 0;
}

}  // namespace

struct LiveViewer::Impl {
  GLFWwindow* window = nullptr;
  Options options;

  std::mutex mutex;
  LivePlotData pending;
  bool hasPending = false;

  LivePlotData data;
  bool showRotation = false;
  bool autoFit = true;
  bool dark = false;          // palette in use
  bool darkRequested = false; // checkbox state; applied at the next frame

  const LineColors& colors() const { return dark ? kDarkColors : kLightColors; }

  void applyPalette(bool useDark) {
    dark = useDark;
    darkRequested = useDark;
    if (useDark) {
      ImGui::StyleColorsDark();
      ImPlot::StyleColorsDark();
    } else {
      ImGui::StyleColorsLight();
      ImPlot::StyleColorsLight();
    }
    ImPlot::GetStyle().LineWeight = kLineWeight;
  }
  int framesSinceFinished = -1;
  bool figureSaved = false;

  void drawErrorPlot(const char* title, float height,
                     const std::vector<double>& estX,
                     const std::vector<double>& estT,
                     const std::vector<double>& estR,
                     const std::vector<double>& ov2X,
                     const std::vector<double>& ov2T,
                     const std::vector<double>& ov2R) {
    const ImPlotAxisFlags fit = autoFit ? ImPlotAxisFlags_AutoFit : 0;
    if (ImPlot::BeginPlot(title, ImVec2(-1.0f, height))) {
      ImPlot::SetupAxes("Frame", showRotation ? "Error [deg]" : "Error [m]",
                        fit, fit);
      ImPlot::SetupLegend(ImPlotLocation_NorthWest);
      if (data.hasOv2) {
        plotSolid(kOv2Label, ov2X, showRotation ? ov2R : ov2T, colors().ov2);
      }
      plotSolid(kEstLabel, estX, showRotation ? estR : estT, colors().est);
      ImPlot::EndPlot();
    }
  }

  void drawCorrespondences(float height) {
    const ImPlotAxisFlags fit = autoFit ? ImPlotAxisFlags_AutoFit : 0;
    const LivePlotData::Correspondences& c = data.correspondences;
    if (ImPlot::BeginPlot("Correspondences", ImVec2(-1.0f, height))) {
      ImPlot::SetupAxes("Frame", "Count", fit, fit);
      ImPlot::SetupLegend(ImPlotLocation_NorthWest);
      ImVec4 trackedColor = colors().gt;
      trackedColor.w = 0.45f;
      plotSolid("Tracked", c.frame, c.tracked, trackedColor);
      plotSolid("Used (after depth filter)", c.frame, c.used, colors().est);
      ImPlot::EndPlot();
    }
  }

  void drawTrajectories() {
    const ImPlotAxisFlags fit = autoFit ? ImPlotAxisFlags_AutoFit : 0;
    if (ImPlot::BeginPlot("Top Down Trajectories", ImVec2(-1.0f, -1.0f),
                          ImPlotFlags_Equal)) {
      ImPlot::SetupAxes("x [m]", "z [m]", fit, fit);
      ImPlot::SetupLegend(ImPlotLocation_NorthWest);
      ImPlot::SetupFinish();  // locks the axes so PlotToPixels works
      if (data.hasGroundTruth) {
        plotDashedLine(kGtLabel, data.gt.x, data.gt.z, colors().gt);
      }
      if (data.hasOv2) {
        plotSolid(kOv2Label, data.ov2Path.x, data.ov2Path.z, colors().ov2);
      }
      plotSolid(kEstLabel, data.estimatePath.x, data.estimatePath.z,
                colors().est);

      // Current position.
      if (!data.estimatePath.x.empty()) {
        const double cx = data.estimatePath.x.back();
        const double cz = data.estimatePath.z.back();
        ImPlot::SetNextMarkerStyle(ImPlotMarker_Circle, 4.0f, colors().est,
                                   IMPLOT_AUTO, colors().est);
        ImPlot::PlotScatter("##current", &cx, &cz, 1);
      }
      ImPlot::EndPlot();
    }
  }

  void drawStatus(const ErrorSeries& s, const char* name, const char* unit) {
    if (s.frame.empty()) {
      return;
    }
    ImGui::Text("%-26s RMSE  ATE %8.3f %s   ATE aligned %8.3f %s   RPE %7.4f %s",
                name, s.rmseAteRaw, unit, s.rmseAteAligned, unit, s.rmseRpe,
                unit);
  }

  void drawFrame() {
    const ImGuiIO& io = ImGui::GetIO();
    ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
    ImGui::SetNextWindowSize(io.DisplaySize);
    ImGui::Begin("##bepnp", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoSavedSettings |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);

    // ---- Header -----------------------------------------------------------
    ImGui::Text("KITTI %s   frame %zu / %zu   BA segments %zu   %s",
                data.sequenceName.c_str(), data.currentFrame, data.totalFrames,
                data.baSegments, data.finished ? "[finished]" : "[running]");
    ImGui::SameLine(0.0f, 30.0f);
    if (ImGui::RadioButton("Translation [m]", !showRotation)) {
      showRotation = false;
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("Rotation [deg]", showRotation)) {
      showRotation = true;
    }
    ImGui::SameLine(0.0f, 30.0f);
    ImGui::Checkbox("Auto-fit axes", &autoFit);
    ImGui::SameLine(0.0f, 30.0f);
    // Restyling mid-frame would mix palettes; applied at the next frame.
    ImGui::Checkbox("Dark Mode", &darkRequested);
    if (!data.hasGroundTruth) {
      ImGui::TextColored(ImVec4(0.8f, 0.2f, 0.1f, 1.0f),
                         "No ground truth in the sequence folder: errors are "
                         "not available.");
    } else if (!showRotation) {
      drawStatus(data.estimate, kEstLabel, "m");
      if (data.hasOv2) drawStatus(data.ov2, kOv2Label, "m");
    } else {
      ImGui::TextDisabled("(RMSE figures are shown for translation)");
    }

    // ---- Panels -----------------------------------------------------------
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float spacing = ImGui::GetStyle().ItemSpacing.y;
    const float leftW = avail.x * 0.47f;

    ImGui::BeginChild("##left", ImVec2(leftW, avail.y));
    {
      const float h = (ImGui::GetContentRegionAvail().y - 3.0f * spacing) / 4.0f;
      const ErrorSeries& e = data.estimate;
      const ErrorSeries& o = data.ov2;
      drawErrorPlot("ATE - Non-Aligned", h, e.frame, e.ateRawTrans,
                    e.ateRawRotDeg, o.frame, o.ateRawTrans, o.ateRawRotDeg);
      drawErrorPlot("ATE - Aligned", h, e.frame, e.ateAlignedTrans,
                    e.ateAlignedRotDeg, o.frame, o.ateAlignedTrans,
                    o.ateAlignedRotDeg);
      drawErrorPlot("RPE", h, e.rpeFrame, e.rpeTrans, e.rpeRotDeg, o.rpeFrame,
                    o.rpeTrans, o.rpeRotDeg);
      drawCorrespondences(h);
    }
    ImGui::EndChild();
    ImGui::SameLine();
    ImGui::BeginChild("##right", ImVec2(0.0f, avail.y));
    drawTrajectories();
    ImGui::EndChild();

    ImGui::End();
  }
};

LiveViewer::LiveViewer(const std::string& title, Options options)
    : impl_(std::make_unique<Impl>()) {
  impl_->options = std::move(options);

  std::cout << "Opening plot window..." << std::endl;
  glfwSetErrorCallback([](int code, const char* description) {
    std::cerr << "GLFW error " << code << ": " << description << std::endl;
  });
  if (glfwInit() == GLFW_FALSE) {
    throw std::runtime_error("cannot initialise GLFW (no display?)");
  }
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
  impl_->window = glfwCreateWindow(impl_->options.width, impl_->options.height,
                                   title.c_str(), nullptr, nullptr);
  if (impl_->window == nullptr) {
    glfwTerminate();
    throw std::runtime_error("cannot create an OpenGL 3.3 window");
  }
  glfwMakeContextCurrent(impl_->window);
  glfwSwapInterval(1);
  {
    const auto* version = glGetString(GL_VERSION);
    const auto* renderer = glGetString(GL_RENDERER);
    std::cout << "Plot window open: OpenGL "
              << (version != nullptr ? reinterpret_cast<const char*>(version) : "?")
              << ", "
              << (renderer != nullptr ? reinterpret_cast<const char*>(renderer) : "?")
              << std::endl;
  }

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImPlot::CreateContext();
  ImGui::GetIO().IniFilename = nullptr;
  // Light palette by default so the black GT line reads like a paper figure.
  impl_->applyPalette(impl_->options.darkPalette);

  ImGui_ImplGlfw_InitForOpenGL(impl_->window, true);
  ImGui_ImplOpenGL3_Init("#version 330");
}

LiveViewer::~LiveViewer() {
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImPlot::DestroyContext();
  ImGui::DestroyContext();
  glfwDestroyWindow(impl_->window);
  glfwTerminate();
}

void LiveViewer::publish(LivePlotData data) {
  const std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->pending = std::move(data);
  impl_->hasPending = true;
}

void LiveViewer::run() {
  Impl& im = *impl_;
  while (glfwWindowShouldClose(im.window) == GLFW_FALSE) {
    glfwWaitEventsTimeout(1.0 / 60.0);
    {
      const std::lock_guard<std::mutex> lock(im.mutex);
      if (im.hasPending) {
        std::swap(im.data, im.pending);
        im.hasPending = false;
      }
    }

    if (im.darkRequested != im.dark) {
      im.applyPalette(im.darkRequested);
    }

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
    im.drawFrame();
    ImGui::Render();

    int fbw = 0, fbh = 0;
    glfwGetFramebufferSize(im.window, &fbw, &fbh);
    glViewport(0, 0, fbw, fbh);
    const float bg = im.dark ? 0.06f : 1.0f;
    glClearColor(bg, bg, bg, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

    // Auto-fit settles a frame or two after the last data arrives; save then.
    if (im.data.finished && im.framesSinceFinished < 1000) {
      ++im.framesSinceFinished;
    }
    const bool settled = im.framesSinceFinished >= 3;
    if (settled && !im.figureSaved) {
      im.figureSaved = true;
      if (!im.options.saveFigurePath.empty()) {
        if (writePng(im.options.saveFigurePath, fbw, fbh)) {
          std::cout << "Saved figure to " << im.options.saveFigurePath << "\n";
        } else {
          std::cerr << "Could not write " << im.options.saveFigurePath << "\n";
        }
      }
    }
    glfwSwapBuffers(im.window);

    if (settled && im.options.closeWhenFinished) {
      break;
    }
  }
  closed_.store(true);
}

}  // namespace viewer
}  // namespace bepnp
