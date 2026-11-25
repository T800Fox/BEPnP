# BEPnP — Bias-Eliminated PnP for Stereo Visual Odometry

An OpenGV-style wrapper around the Bias-Eliminated Weighted PnP Estimator, as proposed by Zeng et. al in 'Bias-Eliminated PnP for Stereo Visual Odometry:
Provably Consistent and Large-Scale Localization'. Converted from MATLAB to C++ and still driven offline from OV2SLAM data dumps.


## First Build
```sh
git submodule update --init --recursive
sudo apt install libeigen3-dev

rm -rf build
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/apps/demo_read_stereo kitti_data/ov2slam_stereo_data/04_gray.txt
```