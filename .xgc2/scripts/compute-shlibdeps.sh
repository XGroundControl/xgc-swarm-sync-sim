#!/usr/bin/env bash
# SPDX-License-Identifier: BSD-3-Clause
# Fail-closed real dpkg-shlibdeps wrapper for staged Debian packages under /opt/ros/noetic.
# - Versioned ELF DT_NEEDED SONAMEs: resolved via real fail-closed dpkg-shlibdeps -O
#   (system .symbols/.shlibs + auto-generated shlibs.local for /opt/ros/noetic/opt/gazebo).
# - Unversioned ELF DT_NEEDED SONAMEs (e.g. ROS 1 libroscpp.so built without SOVERSION,
#   which dpkg-shlibdeps cannot parse): fail-closed resolved via real on-disk lookup + dpkg -S.
set -euo pipefail

STAGE_DIR=""
PKG_NAME=""
EXTRA_DEPENDS=""
EXTRA_LIBDIRS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --stage)   STAGE_DIR="$2"; shift 2 ;;
    --pkg)     PKG_NAME="$2"; shift 2 ;;
    --extra)   EXTRA_DEPENDS="$2"; shift 2 ;;
    --libdir)  EXTRA_LIBDIRS+=("$2"); shift 2 ;;
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
done

if [[ -z "$STAGE_DIR" || -z "$PKG_NAME" ]]; then
  echo "Usage: $0 --stage DIR --pkg PKG_NAME [--extra 'pkg1, pkg2'] [--libdir DIR]..." >&2
  exit 2
fi

CTX="$(mktemp -d "${TMPDIR:-/tmp}/shlibdeps-ctx.XXXXXXXX")"
trap 'rm -rf -- "$CTX"' EXIT
mkdir -p "$CTX/debian"

cat > "$CTX/debian/control" <<CTRL
Source: ${PKG_NAME}
Maintainer: XGroundControl Maintainers <apt@xgroundcontrol.com>

Package: ${PKG_NAME}
Architecture: any
CTRL

python3 - "$STAGE_DIR" "$PKG_NAME" "$CTX/debian/shlibs.local" "$CTX/unversioned.deps" "$CTX/elfs.list" "${EXTRA_LIBDIRS[@]}" <<'PY_SHLIB'
import glob, os, re, subprocess, sys

stage, pkg_name, shlibs_out, unv_out, elfs_out = sys.argv[1:6]
extra_libdirs = sys.argv[6:]

def split_soname(soname):
    # Parse libfoo.so.1.2.3 -> ("libfoo", "1.2.3"); unversioned libfoo.so -> ("libfoo", "")
    m = re.match(r"^(.+)\.so\.(.+)$", soname)
    if m:
        return m.group(1), m.group(2)
    m = re.match(r"^(.+)\.so$", soname)
    if m:
        return m.group(1), ""
    return None, None

def get_soname_and_needed(path):
    out = subprocess.check_output(["readelf", "-d", path], text=True, errors="replace")
    soname = None
    needed = []
    for line in out.splitlines():
        ms = re.search(r"\(SONAME\)\s+Library soname: \[([^\]]+)\]", line)
        if ms:
            soname = ms.group(1)
        mn = re.search(r"\(NEEDED\)\s+Shared library: \[([^\]]+)\]", line)
        if mn:
            needed.append(mn.group(1))
    return soname, needed

def dpkg_owner(path):
    cands = [path]
    rp = os.path.realpath(path)
    if rp not in cands:
        cands.append(rp)
    # Handle Debian/Ubuntu usr-merge (/lib <-> /usr/lib)
    for c in list(cands):
        if c.startswith("/usr/lib/"):
            alt = c[4:]
            if alt not in cands:
                cands.append(alt)
        elif c.startswith("/lib/"):
            alt = "/usr" + c
            if alt not in cands:
                cands.append(alt)
    for c in cands:
        res = subprocess.run(["dpkg", "-S", c], capture_output=True, text=True)
        if res.returncode == 0 and res.stdout.strip():
            # Handle diversions or multi-line matches; pick owning package
            for line in res.stdout.splitlines():
                if ":" in line and not line.startswith("diversion "):
                    return line.split(":", 1)[0].strip()
    return None

def format_dep(owner):
    if owner == "xgc-ros-noetic":
        return "xgc-ros-noetic (>= 1.0.1-3~noble)"
    return owner

# 1. Discover all staged ELFs and staged SONAMEs
elfs = []
staged_sonames = set()
for root, _, files in os.walk(stage):
    for fn in sorted(files):
        p = os.path.join(root, fn)
        if os.path.islink(p):
            continue
        with open(p, "rb") as f:
            if f.read(4) != b"\x7fELF":
                continue
        elfs.append(p)
        sn, _ = get_soname_and_needed(p)
        if sn:
            staged_sonames.add(sn)
        elif fn.endswith(".so") or ".so." in fn:
            staged_sonames.add(fn)

with open(elfs_out, "w") as f:
    for e in elfs:
        f.write(e + "\n")

# 2. Collect all DT_NEEDED across staged ELFs
all_needed = set()
for e in elfs:
    _, nd = get_soname_and_needed(e)
    all_needed.update(nd)

# 3. Search paths
ros_search_dirs = []
for d in extra_libdirs + [
    "/opt/ros/noetic/lib",
    "/opt/ros/noetic/opt/gazebo/lib/x86_64-linux-gnu",
    "/opt/ros/noetic/opt/gazebo/lib/aarch64-linux-gnu",
    "/opt/ros/noetic/opt/gazebo/lib",
] + sorted(glob.glob("/opt/ros/noetic/opt/gazebo/lib/*/gazebo-*/plugins")) + sorted(glob.glob("/opt/ros/noetic/opt/gazebo/lib/gazebo-*/plugins")):
    if os.path.isdir(d) and d not in ros_search_dirs:
        ros_search_dirs.append(d)

all_search_dirs = list(ros_search_dirs)
for d in ["/usr/lib/x86_64-linux-gnu", "/lib/x86_64-linux-gnu", "/usr/lib", "/lib"]:
    if os.path.isdir(d) and d not in all_search_dirs:
        all_search_dirs.append(d)

shlibs_entries = []
seen_shlibs = set()
unversioned_deps = []

# Map versioned self-provided libraries so dpkg-shlibdeps succeeds cleanly (self-dep stripped later)
for sn in sorted(staged_sonames):
    lib, ver = split_soname(sn)
    if lib and ver:
        key = (lib, ver)
        if key not in seen_shlibs:
            seen_shlibs.add(key)
            shlibs_entries.append(f"{lib} {ver} {pkg_name}")

# Resolve external DT_NEEDED libraries
for sn in sorted(all_needed):
    if sn in staged_sonames:
        continue
    lib, ver = split_soname(sn)
    if not lib:
        sys.exit(f"ERROR: unrecognized DT_NEEDED SONAME format: {sn}")

    if ver:
        # Versioned SONAME: map ROS/Gazebo prefix libs lacking .shlibs into shlibs.local;
        # standard system libs are resolved natively by dpkg-shlibdeps.
        found_path = None
        for d in ros_search_dirs:
            cand = os.path.join(d, sn)
            if os.path.exists(cand):
                found_path = cand
                break
        if found_path:
            owner = dpkg_owner(found_path)
            if not owner:
                sys.exit(f"ERROR: could not resolve dpkg owner for versioned ROS/Gazebo lib {found_path}")
            key = (lib, ver)
            if key not in seen_shlibs:
                seen_shlibs.add(key)
                shlibs_entries.append(f"{lib} {ver} {format_dep(owner)}")
    else:
        # Unversioned SONAME (e.g. ROS 1 libroscpp.so): dpkg-shlibdeps skips these with a warning;
        # fail-closed resolve via on-disk lookup + real dpkg -S.
        found_path = None
        for d in all_search_dirs:
            cand = os.path.join(d, sn)
            if os.path.exists(cand):
                found_path = cand
                break
        if not found_path:
            sys.exit(f"ERROR: unversioned DT_NEEDED {sn} not found in {all_search_dirs}")
        owner = dpkg_owner(found_path)
        if not owner:
            sys.exit(f"ERROR: unversioned DT_NEEDED {sn} ({found_path}) has no dpkg owner")
        unversioned_deps.append(format_dep(owner))

with open(shlibs_out, "w") as f:
    for line in shlibs_entries:
        f.write(line + "\n")

with open(unv_out, "w") as f:
    f.write(", ".join(sorted(set(unversioned_deps))))
PY_SHLIB

mapfile -t ELF_LIST < "$CTX/elfs.list"
if [[ "${#ELF_LIST[@]}" -eq 0 ]]; then
  echo "$EXTRA_DEPENDS"
  exit 0
fi

L_ARGS=()
for d in "$STAGE_DIR/opt/ros/noetic/lib" "$STAGE_DIR/opt/ros/noetic/lib/gazebo_sim_px4_1_14" "${EXTRA_LIBDIRS[@]}" /opt/ros/noetic/lib /opt/ros/noetic/opt/gazebo/lib/x86_64-linux-gnu /opt/ros/noetic/opt/gazebo/lib/x86_64-linux-gnu/gazebo-11/plugins /opt/ros/noetic/opt/gazebo/lib; do
  if [[ -d "$d" ]]; then
    L_ARGS+=("-l$d")
  fi
done

# Run real fail-closed dpkg-shlibdeps from $CTX (NO --ignore-missing-info!)
SHLIB_RAW="$(cd "$CTX" && dpkg-shlibdeps -O "${L_ARGS[@]}" "${ELF_LIST[@]}")"
SHLIB_VAL="${SHLIB_RAW#shlibs:Depends=}"
UNV_VAL="$(cat "$CTX/unversioned.deps")"

# Deduplicate, strip self-dependency, prefer versioned over unversioned
python3 - "$PKG_NAME" "$SHLIB_VAL" "$UNV_VAL" "$EXTRA_DEPENDS" <<'PY_MERGE'
import re, sys

self_pkg, shlib_val, unv_val, extra_val = sys.argv[1:5]
ordered = {}

def add_dep(item):
    item = item.strip()
    if not item:
        return
    m = re.match(r"^([a-z0-9][a-z0-9+.-]*)", item)
    if not m:
        return
    name = m.group(1)
    if name == self_pkg:
        return
    if name not in ordered:
        ordered[name] = item
    else:
        if "(" in item and "(" not in ordered[name]:
            ordered[name] = item

for raw in (shlib_val, unv_val, extra_val):
    for tok in raw.split(","):
        add_dep(tok)

print(", ".join(ordered[k] for k in sorted(ordered.keys())))
PY_MERGE
