#!/usr/bin/env bash
# A host build of OpenCV for the engine's e2e tests and the user journey,
# where the system has none recent enough (4.7+ for the ChArUco detector;
# Ubuntu 24.04 ships 4.6, Arch's `opencv` package is fine and needs none of
# this): the modules the core links (core, imgproc, calib3d, features2d,
# flann, objdetect), at the version CI uses.
#
#   android/tools/build-host-opencv.sh <prefix>
#
# Needs git, cmake, ninja and a C++ compiler; ~10 minutes on 4 cores.
# Then: OPENCV_PREFIX=<prefix> android/tools/user-journey.sh
set -euo pipefail

version=4.12.0
prefix="${1:?give the install prefix, e.g. /opt/opencv-$version}"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

git clone -q --depth 1 --branch "$version" https://github.com/opencv/opencv "$work/src"
cmake -S "$work/src" -B "$work/build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$prefix" \
  -DBUILD_LIST=core,imgproc,calib3d,features2d,flann,objdetect \
  -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF \
  -DWITH_IPP=OFF -DWITH_ITT=OFF -DWITH_OPENCL=OFF -DWITH_ADE=OFF -DWITH_PROTOBUF=OFF \
  -DWITH_FFMPEG=OFF -DWITH_GTK=OFF -DBUILD_JAVA=OFF -DBUILD_opencv_python3=OFF > /dev/null
cmake --build "$work/build" --target install > /dev/null
echo "OpenCV $version installed in $prefix: OPENCV_PREFIX=$prefix android/tools/user-journey.sh"
