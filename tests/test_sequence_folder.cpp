#include <filesystem>
#include <fstream>

#include <gtest/gtest.h>

#include "bepnp/io/sequence_folder.hpp"

namespace {

namespace fs = std::filesystem;

struct TempDir {
  fs::path root;
  TempDir() {
    root = fs::temp_directory_path() /
           ("bepnp_seq_test_" + std::to_string(::testing::UnitTest::GetInstance()
                                                     ->random_seed()) +
            "_" + ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::remove_all(root);
    fs::create_directories(root);
  }
  ~TempDir() { fs::remove_all(root); }
  void touch(const fs::path& p, const std::string& content = "") const {
    std::ofstream(p) << content;
  }
};

TEST(SequenceFolder, FindsAllFourFiles) {
  TempDir t;
  const fs::path d = t.root / "04_gray";
  fs::create_directories(d);
  t.touch(d / "04_gray_pnp_stream.txt");
  t.touch(d / "04_gray_stereo_data.txt");
  t.touch(d / "04_gt_pose.txt");
  t.touch(d / "04_ov2_frontend_pose.txt");

  const bepnp::SequenceFolder s =
      bepnp::resolve_sequence_folder(d.string() + "/");  // trailing slash ok
  EXPECT_EQ(s.sequence.seq, 4);
  EXPECT_EQ(s.sequence.camera, bepnp::KittiCamera::Gray);
  EXPECT_EQ(fs::path(s.pnpStreamPath).filename(), "04_gray_pnp_stream.txt");
  EXPECT_EQ(fs::path(s.stereoDataPath).filename(), "04_gray_stereo_data.txt");
  ASSERT_TRUE(s.gtPosePath);
  ASSERT_TRUE(s.ov2PosePath);
  EXPECT_EQ(fs::path(*s.ov2PosePath).filename(), "04_ov2_frontend_pose.txt");
}

TEST(SequenceFolder, PoseFilesAreOptional) {
  TempDir t;
  const fs::path d = t.root / "03_color";
  fs::create_directories(d);
  t.touch(d / "03_color_pnp_stream.txt");
  t.touch(d / "03_color_stereo_data.txt");

  const bepnp::SequenceFolder s = bepnp::resolve_sequence_folder(d.string());
  EXPECT_EQ(s.sequence.camera, bepnp::KittiCamera::Color);
  EXPECT_FALSE(s.gtPosePath);
  EXPECT_FALSE(s.ov2PosePath);
}

TEST(SequenceFolder, MissingStreamOrBadNameThrows) {
  TempDir t;
  const fs::path d = t.root / "04_gray";
  fs::create_directories(d);
  t.touch(d / "04_gray_stereo_data.txt");
  EXPECT_THROW(bepnp::resolve_sequence_folder(d.string()), std::invalid_argument);

  const fs::path bad = t.root / "kitti_four";
  fs::create_directories(bad);
  EXPECT_THROW(bepnp::resolve_sequence_folder(bad.string()), std::invalid_argument);
}

TEST(SequenceFolder, ReadsKittiPoses) {
  TempDir t;
  const fs::path p = t.root / "04_gt_pose.txt";
  t.touch(p,
          "1 0 0 0 0 1 0 0 0 0 1 0\n"
          "1 0 0 0.5 0 1 0 -0.1 0 0 1 2.0\n");
  const bepnp::PoseList poses = bepnp::read_kitti_poses(p.string());
  ASSERT_EQ(poses.size(), 2u);
  EXPECT_DOUBLE_EQ(poses[1](0, 3), 0.5);
  EXPECT_DOUBLE_EQ(poses[1](2, 3), 2.0);
  EXPECT_DOUBLE_EQ(poses[1](3, 3), 1.0);
}

}  // namespace