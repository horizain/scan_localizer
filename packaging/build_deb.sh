#!/usr/bin/env sh
set -eu

VERSION="${1:-1.0.0}"
ARCH="$(dpkg --print-architecture)"
ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
BUILD_DIR="${ROOT_DIR}/_build_deb"
STAGE_DIR="${BUILD_DIR}/pkg_root"
OUT_DEB="${ROOT_DIR}/scan-localizer-core_${VERSION}_${ARCH}.deb"

rm -rf "${BUILD_DIR}"
cmake -S "${ROOT_DIR}" -B "${BUILD_DIR}/cmake" \
  -DSLOC_BUILD_ROS=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/usr/local
cmake --build "${BUILD_DIR}/cmake" -j"$(nproc)"
ctest --test-dir "${BUILD_DIR}/cmake" --output-on-failure
DESTDIR="${STAGE_DIR}" cmake --install "${BUILD_DIR}/cmake"

install -Dm755 "${BUILD_DIR}/cmake/scan_localizer_benchmark" \
  "${STAGE_DIR}/usr/local/bin/scan_localizer_benchmark"
install -Dm644 "${ROOT_DIR}/config/localizer.yaml" \
  "${STAGE_DIR}/etc/scan_localizer/localizer.yaml"
install -Dm644 "${ROOT_DIR}/config/localizer_prod.yaml" \
  "${STAGE_DIR}/etc/scan_localizer/localizer_prod.yaml"

mkdir -p "${STAGE_DIR}/DEBIAN"
cat << CTRL > "${STAGE_DIR}/DEBIAN/control"
Package: scan-localizer-core
Version: ${VERSION}
Section: libs
Priority: optional
Architecture: ${ARCH}
Maintainer: ruijianding <dingruijian2021@163.com>
Description: Production 2D LiDAR known-map localizer (ROS-free C++20 core + tools)
 Includes libscan_localizer_core.a, CMake find_package config, headers, benchmark and offline tools.
CTRL

dpkg-deb --build "${STAGE_DIR}" "${OUT_DEB}"
rm -rf "${BUILD_DIR}"
echo "Built package: ${OUT_DEB}"
