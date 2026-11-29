#!/usr/bin/env bash
# Build the exact selected graph in its permanent target-machine prefixes.
set -euo pipefail
fail() { echo "NUC navigation build: $*" >&2; exit 1; }
[[ $# == 4 ]] || fail 'expected PROJECT KIT BUILD JOBS (called by NUC installer)'
project=$(realpath -e -- "$1")
kit=$(realpath -e -- "$2")
work=$(realpath -e -- "$3")
jobs=$4
owner=$(dirname -- "$project")
identity=$(basename -- "$owner")
[[ $jobs =~ ^[1-9][0-9]*$ && $identity =~ ^[0-9a-f]{64}$ ]] || fail 'invalid install parameters'
[[ $project == */releases/"$identity"/d1max && $kit == "$owner/kit" && $work == "$owner/build" &&
   -f "$owner/.installing" && ! -L "$owner/.installing" && $(<"$owner/.installing") == "$identity" &&
   ! -e "$owner/.complete" ]] || fail 'installer-owned unpublished release required'
[[ $(uname -m) == x86_64 && $(/usr/bin/python3 -Ic 'import sys;print(sys.version_info[:2])') == '(3, 10)' ]] ||
  fail 'requires x86_64 Ubuntu 22.04 and system Python 3.10'

source "$project/nuc-env.sh"
export D1MAX_NAV_ROOT="$project/nav_ws" D1MAX_APP_ROOT="$project/platform/d1max_ros2"
export D1MAX_VENDOR_ROOT="$project/platform" D1MAX_REMOTE_ROOT="$project/sdk_remote"
nav=$D1MAX_NAV_ROOT
app=$D1MAX_APP_ROOT
release="$nav/experiments/navigation_runtime"
export D1MAX_RELEASE="$release" PCT_PLANNER_ROOT="$release/pct_vendor"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 CMAKE_BUILD_PARALLEL_LEVEL="$jobs" MAKEFLAGS="-j$jobs"
frozen="$release/source_snapshot"
scripts="$kit/deploy/nuc"
build="$work/navigation"
[[ ! -e "$build" && ! -e "$nav/install" && ! -e "$release/release_manifest.json" ]] ||
  fail 'requires clean target build and unsealed template (rerun top-level installer)'
[[ -e "$frozen/nav_ws/src/d1max_pct_scan/package.xml" && -e "$frozen/sdk_bridge_ws/src/d1max_sdk_bridge/package.xml" ]] ||
  fail 'selected release sources missing'
mkdir -- "$build"
cd -- "$build"

export LIVOX_SDK2_PREFIX="${LIVOX_SDK2_PREFIX:-$project/vendor/livox-sdk2}"
sdk="${D1MAX_SDK_VENDOR_ROOT:-$app/sdk_bridge_ws/src/d1max_sdk_bridge/vendor/robot_sdk}"
[[ -e "$sdk/lib/x86_64/librobot_sdk.so" && -e "$sdk/include/robot_sdk/sdk_client.hpp" ]] || fail "missing manufacturer SDK: $sdk"
[[ -e "$LIVOX_SDK2_PREFIX/lib/liblivox_lidar_sdk_shared.so" ]] || fail "missing Livox SDK2: $LIVOX_SDK2_PREFIX"
export D1MAX_SDK_ROOT="$sdk"

# Choose final PCT library and CMake-cache paths now; the native loader checks
# that GTSAM headers, actual linker operands and built artifacts agree.
pct="$PCT_PLANNER_ROOT/planner/lib"
mkdir -p -- "$PCT_PLANNER_ROOT"
rsync -a --safe-links --exclude=.git --exclude=build --exclude=install --exclude=__pycache__ \
  --exclude='*.so' --exclude='*.so.*' --exclude='*.a' "$nav/src/pct_planner_vendor/" "$PCT_PLANNER_ROOT/"
gtsam="$pct/3rdparty/gtsam-4.1.1"
osqp="$pct/3rdparty/osqp"
cmake -S "$gtsam" -B "$gtsam/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$gtsam/install" \
  -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
  -DGTSAM_BUILD_UNSTABLE=OFF -DGTSAM_BUILD_PYTHON=OFF
cmake --build "$gtsam/build" --parallel "$jobs"
cmake --install "$gtsam/build"
cmake -S "$osqp" -B "$osqp/build" -DCMAKE_BUILD_TYPE=Release -DUNITTESTS=OFF -DCMAKE_INSTALL_PREFIX="$osqp/install"
cmake --build "$osqp/build" --parallel "$jobs"
cmake --install "$osqp/build"
cmake -G 'Unix Makefiles' -S "$pct" -B "$pct/build" -DCMAKE_BUILD_TYPE=Release \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build "$pct/build" --parallel "$jobs"
find "$pct/build/src" -type f -name '*.so' -exec cp -t "$pct" -- '{}' +

/usr/bin/python3 "$scripts/rebase_map.py" "$project"
/usr/bin/python3 "$scripts/rebase_geometry.py" "$project"

# Setuptools/colcon may create files next to setup.py. Build working copies
# so the release snapshot remains a record of the selected input sources.
mkdir -p "$build/source/nav_ws" "$build/source/sdk"
rsync -a "$frozen/nav_ws/src" "$frozen/nav_ws/tools" "$build/source/nav_ws/"
rsync -a --exclude='/vendor/' "$frozen/sdk_bridge_ws/src/d1max_sdk_bridge/" "$build/source/sdk/"
mkdir -p "$build/source/sdk/vendor"
ln -s -- "$sdk" "$build/source/sdk/vendor/robot_sdk"
src="$build/source/nav_ws/src"

# No inherited developer workspace or user pip/conda can select built types.
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_PRELOAD
# Official ROS and colcon setup hooks assume nounset is disabled.
set +u
source /opt/ros/humble/setup.bash
if [[ -n "${D1MAX_FAST_GICP_PREFIX:-}" && "$D1MAX_FAST_GICP_PREFIX" != /opt/ros/humble ]]; then
  if [[ -f "$D1MAX_FAST_GICP_PREFIX/local_setup.bash" ]]; then
    source "$D1MAX_FAST_GICP_PREFIX/local_setup.bash"
  else
    export CMAKE_PREFIX_PATH="$D1MAX_FAST_GICP_PREFIX:$CMAKE_PREFIX_PATH" LD_LIBRARY_PATH="$D1MAX_FAST_GICP_PREFIX/lib:$LD_LIBRARY_PATH"
  fi
fi
rmw="${D1MAX_RMW_PREFIX:-$app/local/opt/ros/humble}"
[[ -e "$rmw/lib/librmw_zenoh_cpp.so" ]] || fail "missing Humble Zenoh RMW: $rmw"
export D1MAX_RMW_PREFIX="$rmw" RMW_IMPLEMENTATION=rmw_zenoh_cpp
export AMENT_PREFIX_PATH="$rmw:$AMENT_PREFIX_PATH" CMAKE_PREFIX_PATH="$rmw:$CMAKE_PREFIX_PATH"
export LD_LIBRARY_PATH="$rmw/lib:$rmw/opt/zenoh_cpp_vendor/lib:$LIVOX_SDK2_PREFIX/lib:$LD_LIBRARY_PATH"
export PYTHONPATH="$rmw/lib/python3.10/site-packages:$PYTHONPATH"

colcon_build() {
  local name=$1 source_root=$2 prefix=$3
  shift 3
  /usr/bin/colcon --log-base "$build/log/$name" build --executor sequential --base-paths "$source_root" \
    --build-base "$build/colcon/$name" --install-base "$prefix" --packages-select "$@" \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3 \
      -DPYTHON_EXECUTABLE=/usr/bin/python3 -DLIVOX_SDK2_PREFIX="$LIVOX_SDK2_PREFIX"
  # colcon can skip a misspelled package with only a warning.
  for pkg in "$@"; do
    [[ -f "$prefix/$pkg/share/ament_index/resource_index/packages/$pkg" ]] || fail "missing $name build result: $pkg"
  done
  source "$prefix/local_setup.bash"
}
# The Web's map acquisition/pose-graph paths launch these through nav/install.
# ROS GTSAM 4.2 stays in this environment, while PCT's 4.1 is child-local.
colcon_build base "$src" "$nav/install" livox_ros_driver2 faster_lio fastlio2 sc_pgo d1max_slam
for program in fastlio2/lio_node sc_pgo/alaserPGO d1max_slam/dual_lidar_adapter d1max_slam/map_capture_node; do
  exe="$nav/install/${program%%/*}/lib/$program"
  [[ -x "$exe" ]] || fail "missing Web mapping executable: $exe"
  resolved=$(ldd -- "$exe") || fail "cannot inspect $exe"
  [[ "$resolved" != *"not found"* ]] || fail "unresolved mapping libraries: $exe"
done
/usr/bin/python3 "$frozen/nav_ws/tools/release/freeze_localization_runtime.py" --nav-root "$nav" --release "$release"
# Record that this copied runtime is backed by the target's new local LIO
# build. The existing verifier compares the copied installation byte by byte.
/usr/bin/python3 "$frozen/nav_ws/tools/release/freeze_localization_runtime.py" --nav-root "$nav" \
  --release "$release" --rebuilt-prefix "$nav/install/faster_lio"
source "$release/localization_dependencies/install/local_setup.bash"
colcon_build interfaces "$src" "$release/interfaces/install" scan_planner_msgs d1max_planning_interfaces d1max_navigation_bt_interfaces
colcon_build native "$src" "$release/native/install" plan_env path_searching traj_utils bspline_opt scan_planner
colcon_build tracker "$src" "$release/tracker/install" d1max_trajectory_tracker
colcon_build bt "$src" "$release/bt/install" d1max_navigation_bt
colcon_build sdk "$build/source/sdk" "$release/sdk/install" d1max_sdk_bridge
colcon_build rviz "$src" "$release/rviz/install" d1max_pct_rviz_tools
colcon_build application "$src" "$release/application/install" d1max_localization d1max_motion_safety d1max_navigation \
  d1max_pct_planner d1max_scan_planner d1max_pct_scan
ln -s -- "$release/sdk/install" "$app/sdk_bridge_ws/install"

bash "$project/sdk_remote/remote.sh" --build-only
bash "$project/sdk_remote/gui.sh" --build-only
install -D -m 0755 "$project/sdk_remote/build/d1max_remote_gui" "$release/remote/bin/d1max_remote_gui"

# This is the production seal: it hashes selected ELF/Python, real maps, ABI,
# startup hooks, SDK dispatcher and exact scientific loader closure on the NUC.
/usr/bin/python3 "$frozen/nav_ws/tools/release/seal_single_floor_release.py"
# Bind the additional Web mapping executables, their parameters and both Qt
# remote launch paths. The native navigation sealer covers its own graph.
# The release is still unpublished, so a partial write can never be selected.
/usr/bin/python3 - "$project" "$release" <<'PYREMOTE'
import json
from pathlib import Path
import subprocess
import sys

project, release = map(Path, sys.argv[1:])
sys.path.insert(0, str(release / "source_snapshot/nav_ws/tools/release"))
from single_floor_entry_preflight import elf_dependency_paths, sha

manifest = release / "release_manifest.json"
state = json.loads(manifest.read_text())
def bind(path):
    path = path.resolve(strict=True)
    digest = sha(path)
    old = state["files"].setdefault(str(path), digest)
    if old != digest:
        raise SystemExit(f"Changed during NUC build: {path}")

executables = [release / "remote/bin/d1max_remote_gui",
               project / "sdk_remote/build/d1max_remote_gui", project / "sdk_remote/build/d1max_remote"]
base = project / "nav_ws/install"
for package, programs in {"d1max_slam": ("dual_lidar_adapter", "map_capture_node"),
                          "faster_lio": ("run_mapping_online",), "fastlio2": ("lio_node",),
                          "sc_pgo": ("alaserPGO",)}.items():
    prefix = base / package
    executables.extend(prefix / "lib" / package / name for name in programs)
    for assets in ("config", "launch"):
        for path in (prefix / "share" / package / assets).rglob("*"):
            if path.is_file() and "__pycache__" not in path.parts:
                bind(path)
for executable in executables:
    result = subprocess.run(["ldd", str(executable)], capture_output=True, text=True, check=True)
    if "not found" in result.stdout:
        raise SystemExit(f"Unresolved runtime dependency: {executable}")
    bind(executable)
    for dependency in elf_dependency_paths(result.stdout):
        bind(Path(dependency))
temporary = manifest.with_suffix(".nuc-new")
with temporary.open("x") as stream:
    json.dump(state, stream, ensure_ascii=False, indent=2)
    stream.write("\n")
temporary.replace(manifest)
PYREMOTE
# Verify the candidate before binding the default. This action never opens ROS.
bash "$nav/tools/navigation_entry.sh" --check-release
/usr/bin/python3 - "$nav" "$release" <<'PY'
import hashlib
import json
from pathlib import Path
import sys
nav, release = map(Path, sys.argv[1:])
path = nav / "deploy/single_floor_release.json"
value = json.loads(path.read_text())
if (nav / value["release_directory"]).resolve() != release:
    raise SystemExit("Packaged selector and built release disagree")
digest = hashlib.sha256((release / "release_manifest.json").read_bytes()).hexdigest()
value["release_manifest_sha256"] = digest
temporary = path.with_suffix(".nuc-new")
with temporary.open("x") as stream:
    json.dump(value, stream, indent=2, ensure_ascii=False)
    stream.write("\n")
temporary.replace(path)
print("NUC release manifest", digest)
PY
unset D1MAX_RELEASE
bash "$nav/tools/navigation_entry.sh" --check-release

# The Foxglove launcher's resolve-only path verifies the sealed SDK binary and
# monitor configuration using the exact selector. It never opens a connection.
monitor_tool="$app/foxglove_d1max/scripts/sdk_motion_startup.py"
monitor_release=$(env -u D1MAX_MONITOR_RELEASE /usr/bin/python3 "$monitor_tool" resolve-release)
[[ "$monitor_release" == "$release" ]] || fail "Foxglove and navigation selected different releases"
