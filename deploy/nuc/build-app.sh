#!/usr/bin/env bash
# Build in a private, permanent NUC release directory. No startup side effects.
set -euo pipefail
[[ $# == 4 ]] || { echo 'Usage: build-app.sh ROOT CHECKOUT BUILD JOBS' >&2; exit 2; }
root=$(realpath -e -- "$1")
src=$(realpath -e -- "$2")/deploy/nuc
build=$(realpath -m -- "$3")/web
jobs=$4
[[ $jobs =~ ^[1-9][0-9]*$ ]] || exit 2
app=$root/platform/d1max_ros2
web=$app/map_manager
[[ -f $web/backend/app.py && -f $web/frontend/package-lock.json && -f $app/foxglove_d1max/config/manager.json ]]
[[ -f $root/platform/start_d1max_map_manager.sh && -f $root/sdk_remote/gui.sh ]]
mkdir -p -- "$build" "$root/.nuc"
install -m 0700 "$src/nuc-env.sh" "$root/nuc-env.sh"
install -m 0700 "$src/managed-web.py" "$root/.nuc/managed-web.py"
install -m 0700 "$src/start-web" "$root/start-web"
source "$root/nuc-env.sh"
# Two upstream GUI launchers source the developer's colcon overlay literally.
# Rebind just those NUC copies. The navigation/SDK dispatchers are left intact.
python3 - "$app" <<'PY_REBASE'
from pathlib import Path
import sys
app = Path(sys.argv[1])
old = "source /home/dndx/d1max/nav_ws/install/setup.bash"
base = 'source "${D1MAX_NAV_ROOT:?}/install/local_setup.bash"'
paths = {
    "foxglove_d1max/scripts/start_monitor_bridge.sh": (),
    "map_manager/scripts/start_localization.sh": ("localization_dependencies", "interfaces", "application"),
}
for relative, overlays in paths.items():
    script = app / relative
    text = script.read_text()
    new = "\n".join([base] + [
        f'source "$D1MAX_NAV_ROOT/experiments/navigation_runtime/{name}/install/local_setup.bash"'
        for name in overlays])
    if new in text:
        continue
    if text.count(old) != 1:
        raise SystemExit(f"Unexpected NUC launcher source in {relative}")
    script.write_text(text.replace(old, new))
PY_REBASE
[[ -r $D1MAX_RMW_PREFIX/lib/librmw_zenoh_cpp.so && -x $D1MAX_RMW_PREFIX/lib/rmw_zenoh_cpp/rmw_zenohd ]]
[[ -r $D1MAX_SDK_ROOT/include/robot_sdk/sdk_client.hpp && -r $D1MAX_SDK_ROOT/lib/x86_64/librobot_sdk.so ]]
/usr/bin/python3 -m venv --system-site-packages "$web/.venv"
"$D1MAX_MAP_MANAGER_PYTHON" -m pip --disable-pip-version-check install -r "$web/requirements.txt"
"$D1MAX_MAP_MANAGER_PYTHON" -c 'import fastapi, uvicorn, yaml, open3d, PIL, numpy, scipy'

# Jammy's apt Node 12 cannot build the locked Vite toolchain. Install a local,
# pinned build tool when PATH doesn't already contain a supported node + npm.
if ! command -v npm >/dev/null || ! node -e \
    'const [a,b]=process.versions.node.split(".").map(Number); process.exit((a===20&&b>=19)||(a===22&&b>=12)||a>22 ? 0 : 1)' 2>/dev/null; then
    node_ver=v22.16.0
    archive=node-$node_ver-linux-x64.tar.xz
    curl -fLSs --retry 3 "https://nodejs.org/dist/$node_ver/$archive" -o "$build/$archive"
    (cd "$build" && printf '%s  %s\n' 'f4cb75bb036f0d0eddf6b79d9596df1aaab9ddccd6a20bf489be5abe9467e84e' "$archive" | sha256sum -c -)
    tar -xJf "$build/$archive" -C "$build"
    export PATH="$build/node-$node_ver-linux-x64/bin:$PATH"
fi
mkdir -p "$build/frontend"
rsync -rt --delete --exclude=node_modules --exclude=dist --exclude=.git --exclude=artifacts \
    "$web/frontend/" "$build/frontend/"
(cd "$build/frontend" && npm ci --ignore-scripts --no-audit --no-fund && npm run build)
[[ -s $build/frontend/dist/index.html ]]
mkdir -p "$web/frontend/dist"
rsync -rt --delete "$build/frontend/dist/" "$web/frontend/dist/"
/usr/bin/python3 "$root/.nuc/managed-web.py" prepare "$root"
# Load the actual Web entry without running its lifespan or opening a socket.
(cd "$web" && "$D1MAX_MAP_MANAGER_PYTHON" -c 'from backend.app import app; assert any(r.path == "/api/health" for r in app.routes)')
# The local Foxglove extension embeds this installation's manager credential.
# Keep the package in the owner's private installation directory.
fox=$app/foxglove_d1max
mkdir -p "$build/foxglove"
rsync -rt --delete --exclude=node_modules --exclude=dist --exclude=.git --exclude=artifacts --exclude='*.foxe' \
    "$fox/" "$build/foxglove/"
(cd "$build/foxglove" && mkdir -p artifacts && npm ci --ignore-scripts --no-audit --no-fund \
    && npm run build && npm run package -- --out "$fox/d1max-console.foxe")
[[ -s $fox/d1max-console.foxe && -s $build/foxglove/dist/extension.js ]]
chmod 0600 "$fox/d1max-console.foxe"
mkdir -p "$fox/dist"
rsync -rt --delete "$build/foxglove/dist/" "$fox/dist/"
rsync -rt "$build/foxglove/layouts/" "$fox/layouts/"
echo 'Web frontend, backend, Foxglove extension and manager units prepared.'
