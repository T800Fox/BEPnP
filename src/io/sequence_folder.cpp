#include "bepnp/io/sequence_folder.hpp"

#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace bepnp {
namespace {

namespace fs = std::filesystem;

bool ends_with(const std::string& s, const std::string& suffix) {
  return s.size() >= suffix.size() &&
         s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

/// Exact name if present, else the unique file ending in `suffix`.
/// Returns nullopt if there is none; throws if there are several.
std::optional<std::string> find_file(const fs::path& dir,
                                     const std::string& exactName,
                                     const std::string& suffix) {
  const fs::path exact = dir / exactName;
  if (fs::is_regular_file(exact)) {
    return exact.string();
  }

  std::vector<fs::path> matches;
  for (const fs::directory_entry& e : fs::directory_iterator(dir)) {
    if (e.is_regular_file() && ends_with(e.path().filename().string(), suffix)) {
      matches.push_back(e.path());
    }
  }
  if (matches.empty()) {
    return std::nullopt;
  }
  if (matches.size() > 1) {
    std::string list;
    for (const fs::path& p : matches) {
      list += "\n  " + p.filename().string();
    }
    throw std::invalid_argument("several files in " + dir.string() +
                                " end in '" + suffix + "':" + list +
                                "\nexpected " + exactName);
  }
  return matches.front().string();
}

}  // namespace

SequenceFolder resolve_sequence_folder(const std::string& folder) {
  fs::path dir(folder);
  // "…/04_gray/" has an empty filename; drop the trailing separator.
  if (dir.filename().empty()) {
    dir = dir.parent_path();
  }
  if (!fs::is_directory(dir)) {
    throw std::invalid_argument("sequence folder not found: " + folder);
  }

  const std::string name = dir.filename().string();
  const std::optional<KittiSequence> seq = kitti_sequence_from_path(name);
  if (!seq) {
    throw std::invalid_argument(
        "cannot tell the KITTI sequence from the folder name '" + name +
        "'; expected e.g. 04_gray or 03_color");
  }

  SequenceFolder out;
  out.folder = dir.string();
  out.sequence = *seq;

  const std::string tag = to_string(*seq);  // "04_gray"
  const std::string nn = tag.substr(0, 2);  // "04"

  const auto pnp = find_file(dir, tag + "_pnp_stream.txt", "_pnp_stream.txt");
  const auto stereo =
      find_file(dir, tag + "_stereo_data.txt", "_stereo_data.txt");
  if (!pnp) {
    throw std::invalid_argument("missing " + tag + "_pnp_stream.txt in " +
                                out.folder);
  }
  if (!stereo) {
    throw std::invalid_argument("missing " + tag + "_stereo_data.txt in " +
                                out.folder);
  }
  out.pnpStreamPath = *pnp;
  out.stereoDataPath = *stereo;
  out.gtPosePath = find_file(dir, nn + "_gt_pose.txt", "_gt_pose.txt");
  out.ov2PosePath =
      find_file(dir, nn + "_ov2_frontend_pose.txt", "_ov2_frontend_pose.txt");
  return out;
}

PoseList read_kitti_poses(const std::string& path) {
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot open pose file: " + path);
  }

  PoseList poses;
  std::string line;
  std::size_t lineNo = 0;
  while (std::getline(in, line)) {
    ++lineNo;
    if (line.find_first_not_of(" \t\r\n") == std::string::npos) {
      continue;
    }
    std::istringstream ss(line);
    Mat4 T = Mat4::Identity();
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 4; ++c) {
        if (!(ss >> T(r, c))) {
          throw std::runtime_error(path + ":" + std::to_string(lineNo) +
                                   ": expected 12 numbers per row");
        }
      }
    }
    poses.push_back(T);
  }
  if (poses.empty()) {
    throw std::runtime_error("no poses in " + path);
  }
  return poses;
}

}  // namespace bepnp