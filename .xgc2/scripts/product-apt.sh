#!/usr/bin/env bash
# Read the signed public package index from the approved HTTPS origin.
set -euo pipefail

source_url="https://apt.xgroundcontrol.com"
for origin in "${XGC2_APT_SOURCE_URL:-}" "${XGC2_APT_BASE_URL:-}" "${XGC2_APT_OVERLAY_URL:-}"; do
  [[ -z "$origin" || "$origin" == "$source_url" || "$origin" == "$source_url/" ]] || {
    echo "Only the published package index is supported." >&2
    exit 2
  }
done
if [[ "${1:-}" == --print-source ]]; then
  printf '%s\n' "$source_url"
  exit 0
fi

suite="${1:?expected Ubuntu codename}"
component="${2:-main}"
arch="${3:-$(dpkg --print-architecture)}"
for value in "$suite" "$component" "$arch"; do
  [[ "$value" =~ ^[[:alnum:]][[:alnum:]._-]*$ ]] || exit 2
done
keyring="${XGC2_APT_KEYRING:-/etc/apt/keyrings/xgc2-archive-keyring.gpg}"
list="${XGC2_APT_LIST_FILE:-/etc/apt/sources.list.d/xgc2.list}"
[[ "$keyring" =~ ^/[[:alnum:]._+/-]+\.gpg$ && "$list" == /* && "$list" != "$keyring" ]] || exit 2

# Pin the entire exported keyring, including on Bionic where --show-keys is absent.
# Primary fingerprint 2A8E11B36F56D307ADF626D85E5FDC30979EA43F
expected_sha256=8dfe063f8ac11b6d2b224a86abb4f7fa3da2e3ccc95a27d57279313f532c8510
mkdir -p "$(dirname "$keyring")" "$(dirname "$list")"
key_tmp=$(mktemp "$keyring.XXXXXXXX")
list_tmp=
trap 'rm -f -- "$key_tmp" "${list_tmp:-}"' EXIT
curl -q --proto '=https' --max-redirs 0 -fsSL --retry 5 --connect-timeout 15 \
  "$source_url/xgc2-archive-keyring.gpg" -o "$key_tmp"
printf '%s  %s\n' "$expected_sha256" "$key_tmp" | sha256sum --check --status || {
  echo 'Unexpected XGC2 archive keyring' >&2
  exit 1
}

list_tmp=$(mktemp "$list.XXXXXXXX")
printf 'deb [arch=%s signed-by=%s] %s %s %s\n' "$arch" "$keyring" "$source_url" "$suite" "$component" > "$list_tmp"
chmod 0644 "$key_tmp" "$list_tmp"
mv -f -- "$key_tmp" "$keyring"
mv -f -- "$list_tmp" "$list"
