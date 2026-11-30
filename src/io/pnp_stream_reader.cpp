#include "bepnp/io/pnp_stream_reader.hpp"

#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace bepnp {     
namespace {

// Read the next non-empty line. Returns false at end of file.
bool next_nonempty_line(std::istream& in, std::string& line) {
  while (std::getline(in, line)) {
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

}  // namespace

std::vector<Frame> read_pnp_stream(const std::string& path) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("Cannot open pnp stream file: " + path);
    }

    std::vector<Frame> frames;
    std::string l_u, l_v, l_X, l_Y, l_Z, l_s, l_ids, l_out;
    int block = 0;

    while (next_nonempty_line(in, l_u)) {
      if (!(std::getline(in, l_v) && std::getline(in, l_X) &&
          std::getline(in, l_Y) && std::getline(in, l_Z) &&
          std::getline(in, l_s) && std::getline(in, l_ids) &&
          std::getline(in, l_out))) 
      {
          std::cerr << "[read_pnp_stream] Truncated block at index " << block
              << "; stopping.\n";
          break;
      }

      const std::vector<double> u = parse_doubles(l_u);
      const std::vector<double> v = parse_doubles(l_v);
      const std::vector<double> wx = parse_doubles(l_X);
      const std::vector<double> wy = parse_doubles(l_Y);
      const std::vector<double> wz = parse_doubles(l_Z);
      const std::vector<double> s = parse_doubles(l_s);
      const std::vector<LandmarkId> ids = parse_ids(l_ids);
      const std::vector<LandmarkId> out = parse_ids(l_out);

      const std::size_t n = ids.size();
      if (n == 0 || u.size() != n || v.size() != n || wx.size() != n ||
        wy.size() != n || wz.size() != n || s.size() != n || out.size() != n) {
        std::cerr << "[read_pnp_stream] Inconsistent lengths in block " << block
                << " (u=" << u.size() << " v=" << v.size() << " X=" << wx.size()
                << " Y=" << wy.size() << " Z=" << wz.size() << " s=" << s.size()
                << " ids=" << n << " out=" << out.size() << "); skipping.\n";
        ++block;
        continue;
      }

      const auto cols = static_cast<Eigen::Index>(n);
      Frame f;
      // Block i is KITTI frame i + 1 (see pnp_stream_reader.hpp).
      f.frameId = block + 1;
      f.imagePts.resize(2, cols);
      f.worldPts.resize(3, cols);
      f.scales.resize(n);
      f.pointIds = ids;
      f.outliers.resize(n);

      for (Eigen::Index i = 0; i < cols; ++i) {
        const auto k = static_cast<std::size_t>(i);
        f.imagePts(0, i) = u[k];
        f.imagePts(1, i) = v[k];
        f.worldPts(0, i) = wx[k];
        f.worldPts(1, i) = wy[k];
        f.worldPts(2, i) = wz[k];
        f.scales[k] = s[k];
        f.outliers[k] = static_cast<std::uint8_t>(out[k] != 0 ? 1 : 0);
      }
      frames.push_back(std::move(f));
      ++block;
    }

    if (frames.empty()) {
      throw std::runtime_error("No valid frames read from: " + path);
    }
    return frames;
};

}  // namespace bepnp