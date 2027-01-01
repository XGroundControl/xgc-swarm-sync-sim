#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
# Build ros-noetic-xgc-swarm-sync-sim_<version>~<distro>_amd64.deb (5/5 open packages, 0 closed binaries)
# Uses real fail-closed dpkg-shlibdeps across all 17 ELFs + ONLY AST-verified Python/pluginlib deps.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SHLIB_HELPER="$SCRIPT_DIR/.xgc2/scripts/compute-shlibdeps.sh"
DISTRO=""
OUT_DIR=""
VERSION="${PACKAGE_VERSION:-1.0.0-4}"
JOBS="${JOBS:-2}"
ARCH="${ARCH:-$(dpkg --print-architecture)}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --distro)  DISTRO="$2"; shift 2 ;;
    --out-dir) OUT_DIR="$2"; shift 2 ;;
    --version) VERSION="$2"; shift 2 ;;
    --jobs)    JOBS="$2"; shift 2 ;;
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
done

if [[ "$DISTRO" != "focal" && "$DISTRO" != "noble" ]] || [[ -z "$OUT_DIR" ]]; then
  echo "Usage: $0 --distro focal|noble --out-dir DIR [--version 1.0.0-4] [--jobs 2]" >&2
  exit 2
fi

[[ "$(dpkg --print-architecture)" == amd64 && "$ARCH" == amd64 ]] || exit 2
mkdir -p "$OUT_DIR"
OUT_DIR="$(cd "$OUT_DIR" && pwd)"
FULL_VER="${VERSION}~${DISTRO}"
PKG_NAME="ros-noetic-xgc-swarm-sync-sim"
WORK="$(mktemp -d "${TMPDIR:-/tmp}/build-xgc-sss.XXXXXXXX")"
trap 'rm -rf -- "$WORK"' EXIT

mkdir -p "$WORK/ws/src" "$WORK/stage"
cp -a "$SCRIPT_DIR/src/." "$WORK/ws/src/"

if [[ -n "$(find "$WORK/ws/src" -type f \( -name "*.so" -o -name "*.so.*" -o -name "*.a" \) -print -quit)" ]]; then
  echo "ERROR: prebuilt binary found in source tree!" >&2
  exit 1
fi

set +u
source /opt/ros/noetic/setup.bash
set -u

python3 -IB "$SCRIPT_DIR/src/tello_sim/test/test_visual.py"
cd "$WORK/ws"
catkin_make \
  -j"$JOBS" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCATKIN_BUILD_BINARY_PACKAGE=ON \
  -DSETUPTOOLS_DEB_LAYOUT=ON \
  -DCMAKE_INSTALL_PREFIX=/opt/ros/noetic \
  -DCMAKE_POLICY_DEFAULT_CMP0063=NEW
DESTDIR="$WORK/stage" cmake --build "$WORK/ws/build" --target install -j"$JOBS"

rm -f "$WORK/stage/opt/ros/noetic"/{.catkin,.rosinstall,_setup_util.py,env.sh,local_setup.*,setup.*}

if find "$WORK/stage" \( -name "libpx4_sitl.so*" -o -name "libBHDynamic.so*" \) | grep -q .; then
  echo "ERROR: forbidden libpx4_sitl.so or libBHDynamic.so staged!" >&2
  exit 1
fi

while IFS= read -r -d "" elf; do
  if readelf -d "$elf" 2>/dev/null | grep -qE "/tmp/|/home/|/dev/shm/"; then
    patchelf --set-rpath "\$ORIGIN:/opt/ros/noetic/lib" "$elf"
  fi
done < <(find "$WORK/stage" -type f \( -name "*.so" -o -name "*.so.*" -o -executable \) -print0)

# Real fail-closed dpkg-shlibdeps + ONLY proven Python AST imports & pluginlib
if [[ "$DISTRO" == "focal" ]]; then
  EXTRA_DEPS="python3, python3-pyqt5, ros-noetic-rospy, ros-noetic-rosgraph-msgs, ros-noetic-message-runtime, ros-noetic-pluginlib"
  SUGGESTS="ros-noetic-rviz, ros-noetic-robot-state-publisher, ros-noetic-xacro"
else
  EXTRA_DEPS="python3, python3-pyqt5, xgc-ros-noetic (>= 1.0.1-3~noble)"
  SUGGESTS=""
fi

DEPENDS="$("$SHLIB_HELPER" --stage "$WORK/stage" --pkg "$PKG_NAME" --extra "$EXTRA_DEPS")"
echo "[xgc-swarm-sync-sim] Computed Depends: $DEPENDS"

DOC_DIR="$WORK/stage/usr/share/doc/${PKG_NAME}"
install -d -m 0755 "$DOC_DIR" "$DOC_DIR/LICENSES" "$WORK/stage/DEBIAN"
install -m 0644 "$SCRIPT_DIR/NOTICE" "$SCRIPT_DIR/THIRD_PARTY_NOTICES.md" "$DOC_DIR/"
install -m 0644 "$SCRIPT_DIR/LICENSES/LicenseRef-XGC-NonCommercial-1.0.txt" "$DOC_DIR/LICENSES/"
install -m 0644 "$SCRIPT_DIR/THIRD_PARTY_LICENSES.txt" "$DOC_DIR/"
# Minimal Ubuntu images can filter out all documentation except copyright.
# Keep the complete notices in that file and fail if any input is missing.
for entry in LICENSE NOTICE THIRD_PARTY_NOTICES.md LICENSES/LicenseRef-XGC-NonCommercial-1.0.txt THIRD_PARTY_LICENSES.txt; do
  [[ -s "$SCRIPT_DIR/$entry" ]] || { echo "Missing attribution file $entry" >&2; exit 1; }
done
{
  cat "$SCRIPT_DIR/LICENSE"
  printf '\n'
  cat "$DOC_DIR/NOTICE" "$DOC_DIR/THIRD_PARTY_NOTICES.md"
  printf '\nLicense for the optional Tello visual selector and its tests\n'
  cat "$DOC_DIR/LICENSES/LicenseRef-XGC-NonCommercial-1.0.txt"
  printf '\n'
  cat "$DOC_DIR/THIRD_PARTY_LICENSES.txt"
} > "$DOC_DIR/copyright"
chmod 0644 "$DOC_DIR/copyright"

INST_KB="$(du -ks "$WORK/stage" | awk '{print $1}')"
{
  cat <<CTRL
Package: ${PKG_NAME}
Version: ${FULL_VER}
Section: misc
Priority: optional
Architecture: ${ARCH}
Installed-Size: ${INST_KB}
Maintainer: XGroundControl Maintainers <apt@xgroundcontrol.com>
Depends: ${DEPENDS}
CTRL
  if [[ -n "$SUGGESTS" ]]; then
    echo "Suggests: ${SUGGESTS}"
  fi
  cat <<CTRL
Conflicts: ros-noetic-swarm-sync-sim, ros-noetic-sss-sim-env, ros-noetic-sss-px4-rotor-sim, ros-noetic-sss-tello-sim, ros-noetic-sss-ugv-sim, ros-noetic-sss-fw-plane-sim
Replaces: ros-noetic-swarm-sync-sim, ros-noetic-sss-sim-env, ros-noetic-sss-px4-rotor-sim, ros-noetic-sss-tello-sim, ros-noetic-sss-ugv-sim, ros-noetic-sss-fw-plane-sim
Description: Synchronized multi-robot simulation for ROS Noetic
 Multi-vehicle synchronized simulation packages (sss_sim_env, px4_rotor_sim,
 tello_sim, ugv_sim, and clean-room BSD-3 fw_plane_sim) with zero proprietary
 binaries and per-instance fixed-wing 6-DoF dynamics.
CTRL
} > "$WORK/stage/DEBIAN/control"

DEB_PATH="${OUT_DIR}/${PKG_NAME}_${FULL_VER}_${ARCH}.deb"
dpkg-deb --root-owner-group -Zxz --build "$WORK/stage" "$DEB_PATH"
echo "BUILT: $DEB_PATH ($(stat -c%s "$DEB_PATH") bytes)"
