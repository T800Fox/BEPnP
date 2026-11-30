#!/usr/bin/env bash
# check_layout.sh — run from the BePnP repo root.
# Reports every file of the metrics / BA / viewer update that is missing or
# differs from the delivered version, with the folder it belongs in.
# (A file you edited on purpose, e.g. runSequence.cpp, will show as DIFFERENT.)
set -u
missing=0; different=0
check() {  # <sha256> <path>
  if [ ! -f "$2" ]; then
    echo "MISSING    $2"; missing=$((missing + 1))
  elif [ "$(sha256sum "$2" | cut -d' ' -f1)" != "$1" ]; then
    echo "DIFFERENT  $2"; different=$((different + 1))
  fi
}
check 8d02c55642d709f870b2eb8c89dc3ade57a9a1b7efa3698d4fb9571f30f8fbd7 CMakeLists.txt
check 41c40f9527359885351ba8e9b8c9dee14e443b3caf1f442dc20e188359ba5ff5 README.md
check 96331933761be60193b998c13a79506cd952eda4b2f20a472127504433e83ddc apps/CMakeLists.txt
check 1dc42210154fd60673009c09d79bda8f168ca143d19221e9640c052a58d0ab61 apps/runSequence.cpp
check b5d58d8c67333f31902c55465ea5a1eb3a6282cfe192fd1e3c947dca47f6e42f include/bepnp/ba/EpipolarBundleAdjustment.hpp
check 6405659aa313088aa636f8910aa8df371aa801228f186a0bf696688be4bdbba9 include/bepnp/eval/trajectory_metrics.hpp
check b3bc968cecaee41994ad60216110965bbde39c1a085450aaba4c289e1872877a include/bepnp/io/sequence_folder.hpp
check bb4208470d7baeb40e8d898825c18c8976cb72cb4804d3b8fb9898f086ad05d6 include/bepnp/pipeline/odometry_trajectory.hpp
check 8080093d4bcf55706f70bef027df9e770f791b3272a60bbee078166110508415 src/CMakeLists.txt
check 9197910780333526a387705ac4beebd4866c18b547dfde61ffe92e2eca2388e0 src/ba/EpipolarBundleAdjustment.cpp
check 0aa5b270425bb533a09fd0709200eeea820f81d0ef456089fbdcf3327f907599 src/eval/trajectory_metrics.cpp
check d2729a1850f804c117b8b3980a3a3d5b780dadf1b658332e872876d176515579 src/io/sequence_folder.cpp
check bcd7dfa99e9fee037d6e9926942712bc9b69aa0a11bced58ee6022653eccf5c4 src/pipeline/odometry_trajectory.cpp
check 9f98ba1f4a9cffba5082744e24856a294cb0989c37365c63b080743c269380f9 src/uncertainty_gv/BiasElimAbsolutePoseProblem.cpp
check 22696d6bee6f732e6ee106dfd0a7ed870a35345a9054294143202fd5400783c8 tests/CMakeLists.txt
check d606f089a68d2ba2bae646ce06550efa763c0f12b34c8409b3f9c0796a2ace2a tests/test_epipolar_ba.cpp
check 3efadffec03b2764658074a297dc42086bc8cec5df86dd06fea6189a6f968af5 tests/test_odometry_trajectory.cpp
check d289c590140304d3d4bb38305d6d87dc3cd0f37b6c56980576321e64204eb521 tests/test_sequence_folder.cpp
check 472f9c3da814d501e68708ff3a2a9a607ab05b0aec44d0d5d02923292cf68804 tests/test_trajectory_metrics.cpp
check 4634ce796c923164663a5979d0b06cd066f7c9ce4b641aae31325305bedcf403 viewer/CMakeLists.txt
check 5c16eae5407567a58a7c7d68cf4430d86d9ebfb21c3f43ed9c889d2bfb384ffe viewer/include/bepnp/viewer/live_viewer.hpp
check f4e7cdfa28810a9d71401f5030e37fcd18979b92abaa3002aa75b48da263dc4d viewer/src/live_viewer.cpp
check 5d89edc8bffd848f3e138b2a1dbec67aadbed591894bde16ade7c83dc233af9b viewer/third_party/stb/stb_image_write.h
total=$(( missing + different ))
echo "----"
echo "$missing missing, $different different"
if [ -f apps/demo_read_stereo.cpp ]; then
  echo "note: apps/demo_read_stereo.cpp is no longer used (replaced by apps/runSequence.cpp); it can be deleted."
fi
if [ "$total" -eq 0 ]; then
  echo "Layout OK. Reconfigure: rm -rf build && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j"
fi