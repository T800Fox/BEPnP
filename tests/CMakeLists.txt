include(FetchContent)
FetchContent_Declare(
  googletest
  GIT_REPOSITORY https://github.com/google/googletest.git
  GIT_TAG v1.15.2)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)
 
add_executable(bepnp_tests
  test_stereo_matches_reader.cpp
  test_keyframe_tracker.cpp
  test_bearing_vectors.cpp
  test_calibration.cpp
  test_bias_elim_pnp.cpp
  test_trajectory_metrics.cpp
  test_odometry_trajectory.cpp
  test_epipolar_ba.cpp
  test_sequence_folder.cpp
  test_whitened_refinement.cpp
  test_l1_absolute_pose.cpp)
 
target_link_libraries(bepnp_tests
  PRIVATE bepnp GTest::gtest_main bepnp_warnings)
 
# Make the test-data directory visible to the tests.
target_compile_definitions(bepnp_tests
  PRIVATE BEPNP_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")
 
include(GoogleTest)
gtest_discover_tests(bepnp_tests)