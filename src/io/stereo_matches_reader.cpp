#include "bepnp/io/stereo_matches_reader.hpp"

#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace bepnp {
namespace {

/// Read the next non-empty line. Returns false at end of file.
bool next_nonempty_line(std::istream& in, std::string& line) {
  while (std::getline(in, line)) {
    // Treat a line of only whitespace as blank.
    if (line.find_first_not_of(" \t\r\n") != std::string::npos) {
      return true;
    }
  }
  return false;
}

std::vector<double> parse_doubles(const std::string& line) {
  std::vector<double> out;
  std::istringstream ss(line);
  double v = 0.0;
  while (ss >> v) {
    out.push_back(v);
  }
  return out;
}

std::vector<LandmarkId> parse_ids(const std::string& line) {
  std::vector<LandmarkId> out;
  std::istringstream ss(line);
  long long v = 0;
  while (ss >> v) {
    out.push_back(static_cast<LandmarkId>(v));
  }
  return out;
}

StereoFrame make_frame(int frame_id, const std::vector<double>& lu,
                       const std::vector<double>& lv,
                       const std::vector<double>& ru,
                       const std::vector<double>& rv,
                       const std::vector<LandmarkId>& ids) {
  const auto n = static_cast<Eigen::Index>(ids.size());
  StereoFrame f;
  f.frame_id = frame_id;
  f.point_ids = ids;
  f.left_pts.resize(2, n);
  f.right_pts.resize(2, n);
  for (Eigen::Index i = 0; i < n; ++i) {
    f.left_pts(0, i) = lu[static_cast<std::size_t>(i)];
    f.left_pts(1, i) = lv[static_cast<std::size_t>(i)];
    f.right_pts(0, i) = ru[static_cast<std::size_t>(i)];
    f.right_pts(1, i) = rv[static_cast<std::size_t>(i)];
  }
  return f;
}

}  // namespace

std::vector<StereoFrame> read_stereo_matches(const std::string& path) {
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("Cannot open stereo-matches file: " + path);
  }

  std::vector<StereoFrame> frames;
  std::string l_id, l_lu, l_lv, l_ru, l_rv, l_ids;

  while (next_nonempty_line(in, l_id)) {
    // The frame-id line starts a block; the remaining five rows must follow.
    if (!(std::getline(in, l_lu) && std::getline(in, l_lv) &&
          std::getline(in, l_ru) && std::getline(in, l_rv) &&
          std::getline(in, l_ids))) {
      std::cerr << "[read_stereo_matches] Truncated block after frame-id '"
                << l_id << "'; stopping.\n";
      break;
    }

    int frame_id = 0;
    {
      std::istringstream ss(l_id);
      if (!(ss >> frame_id)) {
        std::cerr << "[read_stereo_matches] Bad frame-id line: '" << l_id
                  << "'; skipping block.\n";
        continue;
      }
    }

    const std::vector<double> lu = parse_doubles(l_lu);
    const std::vector<double> lv = parse_doubles(l_lv);
    const std::vector<double> ru = parse_doubles(l_ru);
    const std::vector<double> rv = parse_doubles(l_rv);
    const std::vector<LandmarkId> ids = parse_ids(l_ids);

    const std::size_t n = ids.size();
    if (n == 0 || lu.size() != n || lv.size() != n || ru.size() != n ||
        rv.size() != n) {
      std::cerr << "[read_stereo_matches] Inconsistent lengths in frame "
                << frame_id << " (lu=" << lu.size() << " lv=" << lv.size()
                << " ru=" << ru.size() << " rv=" << rv.size() << " ids=" << n
                << "); skipping block.\n";
      continue;
    }

    frames.push_back(make_frame(frame_id, lu, lv, ru, rv, ids));
  }

  if (frames.empty()) {
    throw std::runtime_error("No valid stereo frames read from: " + path);
  }
  return frames;
}

}  // namespace bepnp
