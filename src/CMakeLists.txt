add_library(bepnp
  core/frame.cpp
  core/stereo_frame.cpp
  io/calibration.cpp
  io/stereo_matches_reader.cpp
  io/pnp_stream_reader.cpp
  io/sequence_folder.cpp
  eval/trajectory_metrics.cpp
  ba/EpipolarBundleAdjustment.cpp
  pipeline/odometry_trajectory.cpp
  pipeline/keyframe_tracker.cpp
  uncertainty_gv/adapters/BiasElimAbsoluteAdapter.cpp
  uncertainty_gv/adapters/NoisyStereoCentralRelativeAdapter.cpp
  uncertainty_gv/BiasElimAbsolutePoseProblem.cpp
  uncertainty_gv/NoisyStereoTriangulation.cpp
  uncertainty_gv/WhitenedPoseRefinement.cpp
  uncertainty_gv/L1AbsolutePose.cpp)

target_include_directories(bepnp
  PUBLIC ${CMAKE_SOURCE_DIR}/include)

target_link_libraries(bepnp
  PUBLIC Eigen3::Eigen
  PUBLIC opengv
  PRIVATE bepnp_warnings)

add_library(bepnp::bepnp ALIAS bepnp)