#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
PRODUCT=''
DISTRIBUTION=''
DOCKER_IMAGE=''
OUTPUT_DIR="$REPO_ROOT/debs"
ARCH=''
while (( $# )); do
  case "$1" in
    --product) PRODUCT="$2"; shift 2 ;;
    --distribution) DISTRIBUTION="$2"; shift 2 ;;
    --architecture) ARCH="$2"; shift 2 ;;
    --image) DOCKER_IMAGE="$2"; shift 2 ;;
    --output-dir) OUTPUT_DIR="$2"; shift 2 ;;
    *) echo 'Unknown build argument.' >&2; exit 2 ;;
  esac
done
[[ "$ARCH" == "$(dpkg --print-architecture)" ]] || { echo 'A native builder is required.' >&2; exit 2; }
case "$PRODUCT:$DISTRIBUTION:$ARCH" in
  xgc-swarm-sync-sim:focal:amd64|xgc-swarm-sync-sim:noble:amd64)
    PACKAGE=ros-noetic-xgc-swarm-sync-sim; VERSION=1.0.0-3; DEB_ARCH=amd64 ;;
  *) echo 'This product, suite or architecture has no approved target.' >&2; exit 2 ;;
esac

case "$DISTRIBUTION" in
  focal) approved='ghcr.io/xgroundcontrol/xgc-images/xgc2-build-focal-full-noetic:1.0.13@sha256:67be7083927eca7a77cfbe63c9508d44b31b189f4f9782857a66254e885dd7ef' ;;
  noble) approved='ghcr.io/xgroundcontrol/xgc-images/xgc-build-noble-simulation:1.0.0@sha256:21bc0954b0179d992d7a147158ed6fc74b8fe141975b21c8852309e78cc32a0e' ;;
  *) echo 'Unsupported suite.' >&2; exit 2 ;;
esac
[[ -n "$approved" && "$approved" =~ @sha256:[0-9a-f]{64}$ ]] || {
  echo 'This suite has no approved compiler image digest.' >&2; exit 2
}
[[ -z "$DOCKER_IMAGE" || "$DOCKER_IMAGE" == "$approved" ]] || {
  echo 'The requested compiler does not match the approved image.' >&2; exit 2
}
DOCKER_IMAGE="$approved"
[[ -n "$OUTPUT_DIR" && ! -L "$OUTPUT_DIR" ]] || exit 2
mkdir -p -- "$OUTPUT_DIR"
OUTPUT_DIR="$(cd "$OUTPUT_DIR" && pwd -P)"
[[ -z "$(find "$OUTPUT_DIR" -mindepth 1 -maxdepth 1 -print -quit)" ]] || {
  echo 'A dedicated empty output directory is required.' >&2; exit 2
}
docker pull "$DOCKER_IMAGE"
# Only this phase reads the signed SDK repository. It sees no project sources.
SDK_MOUNTS=()
SDK_VOLUME=
if [[ "$DISTRIBUTION" == noble ]]; then
  for origin in "${XGC2_APT_SOURCE_URL:-}" "${XGC2_APT_BASE_URL:-}" "${XGC2_APT_OVERLAY_URL:-}"; do
    case "$origin" in
      ''|https://apt.xgroundcontrol.com|https://apt.xgroundcontrol.com/) ;;
      *) echo "Expected the signed public SDK repository." >&2; exit 2 ;;
    esac
  done
  reader="$SCRIPT_DIR/product-apt.sh"
  [[ -x "$reader" && ! -L "$reader" ]]
  SDK_VOLUME="$(docker volume create)"
  [[ "$SDK_VOLUME" =~ ^[0-9a-f]{64}$ ]]
  cleanup_sdk() {
    local status=$?
    docker volume rm "$SDK_VOLUME" >/dev/null || status=1
    exit "$status"
  }
  trap cleanup_sdk EXIT
  docker run --rm --pull=never -i \
    -e DEBIAN_FRONTEND=noninteractive \
    --mount "type=bind,source=$reader,destination=/helper.sh,readonly" \
    --mount "type=volume,source=$SDK_VOLUME,destination=/cache" \
    "$DOCKER_IMAGE" bash -s <<'FETCH_SDK'
set -euo pipefail
. /etc/os-release
[[ "$VERSION_CODENAME" == noble && ! -e /opt/ros ]]
arch="$(dpkg --print-architecture)"
case "$arch" in
  amd64) digest=1b71ca1952066926f90c06360b4960948056a7789f1f31b64e83a3262e08eacb ;;
  arm64) digest=f7c4bd2b47e6f32843c3225e6806b0408b7b21e478b8d1f14313934aa550ab34 ;;
  *) echo "Unsupported SDK architecture" >&2; exit 2 ;;
esac
bash /helper.sh noble main "$arch"
apt-get -o APT::Update::Error-Mode=any update
apt-get -o Dir::Cache::archives=/cache --download-only --no-remove --no-install-recommends install -y xgc-ros-noetic=1.0.1-3~noble
cd /cache
printf '%s  %s\n' "$digest" "xgc-ros-noetic_1.0.1-3~noble_${arch}.deb" | sha256sum --check --strict -
sha256sum -- *.deb >SHA256SUMS
FETCH_SDK
  SDK_MOUNTS=(--mount "type=volume,source=$SDK_VOLUME,destination=/cache,readonly")
fi
docker run --rm -i --pull=never --network none "${SDK_MOUNTS[@]}" \
  -e DEBIAN_FRONTEND=noninteractive -e SOURCE_DATE_EPOCH \
  -e PRODUCT="$PRODUCT" -e DISTRIBUTION="$DISTRIBUTION" -e ARCH="$ARCH" \
  -e OUTPUT_UID="$(id -u)" -e OUTPUT_GID="$(id -g)" \
  --mount "type=bind,source=$REPO_ROOT,destination=/src,readonly" \
  --mount "type=bind,source=$OUTPUT_DIR,destination=/out" \
  "$DOCKER_IMAGE" bash -s <<'BUILD'
set -euo pipefail
. /etc/os-release
[[ "$DISTRIBUTION" == "$VERSION_CODENAME" && "$ARCH" == "$(dpkg --print-architecture)" ]]
trap 'chown -R "$OUTPUT_UID:$OUTPUT_GID" /out' EXIT
# The rest of the build, including package installation and tests, is offline.
if [[ "$DISTRIBUTION" == noble ]]; then
  [[ ! -e /opt/ros ]]
  (cd /cache && sha256sum --check --strict --quiet SHA256SUMS)
  apt-get --no-remove --no-install-recommends install -y /cache/*.deb
  [[ "$(dpkg-query -W -f='${db:Status-Status} ${Version} ${Architecture}' xgc-ros-noetic)" == "installed 1.0.1-3~noble $(dpkg --print-architecture)" ]]
  [[ -s /opt/ros/noetic/setup.bash ]]
fi
cd /tmp
/src/build-debs.sh --distro "$DISTRIBUTION" --out-dir /out --jobs 2
BUILD
shopt -s nullglob dotglob
outputs=("$OUTPUT_DIR"/*.deb)
deb="$OUTPUT_DIR/${PACKAGE}_${VERSION}~${DISTRIBUTION}_${DEB_ARCH}.deb"
[[ "${#outputs[@]}" -eq 1 && "${outputs[0]}" == "$deb" && -f "$deb" && ! -L "$deb" ]]
[[ "$(dpkg-deb -f "$deb" Package)" == "$PACKAGE" ]]
[[ "$(dpkg-deb -f "$deb" Version)" == "$VERSION~$DISTRIBUTION" ]]
[[ "$(dpkg-deb -f "$deb" Architecture)" == "$DEB_ARCH" ]]
[[ "$(dpkg-deb -f "$deb" Maintainer)" == 'XGroundControl Maintainers <apt@xgroundcontrol.com>' ]]
