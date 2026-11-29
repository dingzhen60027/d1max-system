#!/usr/bin/env python3
"""Export the selected runtime's rebuild inputs into a new, private staging tree."""
import argparse
import fnmatch
import hashlib
import json
import os
import re
from pathlib import Path
import shutil
import tempfile

SOURCE_SKIP_DIRS = {
    "build", "install", "log", "Log", "PCD", "rsc/pcd", "dist", "artifacts",
    "node_modules", "venv", "data", "__pycache__", "bags-old", "runs",
}
PRIVATE_NAMES = ("*.local.json", "*.pem", "*.key", "*.p12", "*.log", "*.pid",
                 "*.bag", "*.db3*", "*.mcap", "*.sqlite*", "*.pyc", "*~",
                 "single_floor_activation.json", "credentials*", "id_rsa*", "id_ed25519*")
BINARY_NAMES = ("*.o", "*.a", "*.so", "*.so.*", "*.pcd", "*.foxe", "*.deb")


def digest(path):
    with open(path, "rb") as stream:
        h = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


class Export:
    def __init__(self, source, stage, seal):
        self.source = source
        self.stage = stage
        self.seal = seal
        self.captured = {}

    def file(self, source, destination, *, sealed=False):
        real = source.resolve(strict=True)
        if not real.is_file() or destination.is_absolute() or ".." in destination.parts:
            raise ValueError(f"Unexpected export item: {source} -> {destination}")
        expected = self.seal.get(str(real))
        if sealed and not expected:
            raise ValueError(f"Input outside the selected seal: {real}")
        target = self.stage / destination
        before = real.stat()
        target.parent.mkdir(parents=True, exist_ok=True)
        if not target.exists():
            shutil.copy2(real, target)
        actual = digest(target)
        after = real.stat()
        if expected and expected != actual:
            raise ValueError(f"Selected source hash differs: {real}")
        if (before.st_size, before.st_mtime_ns, before.st_ino) != (after.st_size, after.st_mtime_ns, after.st_ino):
            raise ValueError(f"Source modified during export: {real}")
        if self.captured.get(real, actual) != actual or digest(real) != actual:
            raise ValueError(f"Input collision or inconsistent snapshot: {real}")
        self.captured[real] = actual

    def tree(self, source, destination, *, binary=False, sealed=False):
        if not source.is_dir():
            raise ValueError(f"Missing input directory: {source}")
        for base, dirs, files in os.walk(source):
            base = Path(base)
            rel = base.relative_to(source)
            def allowed(name):
                return (not name.startswith(".") and name not in SOURCE_SKIP_DIRS
                        and str(rel/name) not in SOURCE_SKIP_DIRS
                        and not any(fnmatch.fnmatch(name, pattern) for pattern in PRIVATE_NAMES))
            dirs[:] = sorted(name for name in dirs if allowed(name) and not (base/name).is_symlink())
            for name in sorted(files):
                if not allowed(name) or (not binary and any(fnmatch.fnmatch(name, p) for p in BINARY_NAMES)):
                    continue
                path = base / name
                # Known SONAME links are materialized to keep all vendor bytes portable.
                if path.is_symlink() and not path.resolve(strict=True).is_relative_to(source.resolve()):
                    raise ValueError(f"File symlink leaves selected inputs: {path}")
                self.file(path, destination/rel/name, sealed=sealed)


def export_grid_maps(bundle, app):
    """Export selected and rollback maps with their available static parent lineage."""
    grid = app/"map_manager/data/navigation2d"
    selection = grid/"state.json"
    if not selection.exists():
        return {}
    state = read_json(selection)
    if not isinstance(state, dict):
        raise ValueError("Unexpected 2D map selection")
    initial_hash = digest(selection)
    selection_keys = ("selected_id", "previous_id")
    raw_ids = [state.get(k) for k in selection_keys]
    ids = [value for value in raw_ids if value is not None]
    versions = {}
    while ids:
        code = ids.pop()
        if not isinstance(code, str) or not re.fullmatch(r"grid-[a-zA-Z0-9_-]{1,72}", code):
            raise ValueError("Invalid 2D map version identity")
        if code in versions:
            continue
        directory = grid/"versions"/code
        if directory.is_symlink() or not directory.is_dir():
            if code in raw_ids:
                raise ValueError(f"Selected 2D version is missing: {code}")
            # Old, deleted ancestors remain named as historical lineage only.
            continue
        for name in ("map.pgm", "map.yaml", "localization.pcd", "manifest.json", "pipeline.yaml"):
            path = directory/name
            if path.is_symlink():
                raise ValueError(f"Unexpected symlink in 2D map: {path}")
            bundle.file(path, path.relative_to(bundle.source))
        manifest = read_json(directory/"manifest.json")
        original = Path(manifest["source_path"]).resolve()
        if not (original.is_relative_to(bundle.source/"nav_ws/maps") or
                original.is_relative_to(app/"map_manager/data/processed")) or original.suffix != ".pcd":
            raise ValueError(f"Invalid 2D source cloud: {original}")
        if original.is_file():
            bundle.file(original, original.relative_to(bundle.source))
        # A prior edited map can remain usable with its localized PCD and grid
        # after its old raw scan has been deleted. Preserve that provenance.
        versions[code] = str(original.relative_to(bundle.source))
        if manifest.get("parent_version"):
            ids.append(manifest["parent_version"])
    clean = {k: state.get(k) for k in selection_keys}
    clean["archived"] = [code for code in state.get("archived", []) if code in versions]
    saved = bundle.stage/selection.relative_to(bundle.source)
    saved.parent.mkdir(parents=True, exist_ok=True)
    saved.write_text(json.dumps(clean, indent=2)+"\n")
    bundle.captured[selection] = initial_hash
    return versions


def run(source, stage):
    source = source.resolve(strict=True)
    stage = stage.absolute()
    if stage.exists() or stage.is_symlink() or stage.resolve().is_relative_to(source):
        raise ValueError("Staging requires a new directory outside the source installation")
    nav = source / "nav_ws"
    selector_path = nav / "deploy/single_floor_release.json"
    selector = read_json(selector_path)
    release = (nav / selector["release_directory"]).resolve(strict=True)
    if release != nav / "experiments/navigation_runtime":
        raise ValueError(f"Unsupported active release directory: {release}")
    desc = read_json(release/"release.json")
    seal = (release/desc["sealed_manifest"]).resolve(strict=True)
    if not seal.is_relative_to(release) or digest(seal) != selector["release_manifest_sha256"]:
        raise ValueError("Default selector does not match its integrity seal")
    manifest = read_json(seal)
    session = read_json(release/desc["preflight_session"]/"session.json")
    md = (release / desc["default_map_directory"]).resolve(strict=True)
    if not md.is_relative_to(release/"map"):
        raise ValueError("Default map outside release")
    rel = release.relative_to(source)
    app = source / "platform/d1max_ros2"
    snap = release / "source_snapshot"
    initial_selector_hash = digest(selector_path)
    stage.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".d1max-nuc-export-", dir=stage.parent) as temp:
        out = Path(temp)/"tree"
        out.mkdir(mode=0o700)
        bundle = Export(source, out, manifest["files"])
        def copy(path, **options):
            bundle.file(path, path.relative_to(source), **options)
        def tree(path, **options):
            bundle.tree(path, path.relative_to(source), **options)
        copy(release/"release.json", sealed=True)
        tree(snap, sealed=True)
        # The package's internal Python package directory is a relative source link.
        helper_link = Path("src/d1max_pct_scan/d1max_pct_scan/pointcloud_helpers")
        if not (snap/"nav_ws"/helper_link).is_symlink():
            raise ValueError("Missing frozen pointcloud_helpers package")
        helpers = (snap/"nav_ws"/helper_link).resolve(strict=True)
        if helpers != snap/"nav_ws/tools/pointcloud_preprocessing":
            raise ValueError("Unexpected pointcloud_helpers source")
        bundle.tree(snap/"nav_ws", Path("nav_ws"), sealed=True)
        for root in (out/"nav_ws", out/rel/"source_snapshot/nav_ws"):
            (root/helper_link).symlink_to(os.path.relpath(root/"tools/pointcloud_preprocessing", (root/helper_link).parent))
        # A frozen internal selector is archival. The top-level one is selected by the operator.
        shutil.copy2(selector_path, out/"nav_ws/deploy/single_floor_release.json")
        bundle.tree(nav/"src/pct_planner_vendor", Path("nav_ws/src/pct_planner_vendor"))
        tree(nav/"scripts")
        for name in ("start_d1max_map_manager.sh", "start_d1max_communication.sh"):
            copy(source/"platform"/name)
        tree(app/"config")
        for path in app.glob("*.sh"):
            copy(path)
        for name in ("backend", "frontend", "config", "native_live", "tools", "scripts"):
            tree(app/"map_manager"/name)
        copy(app/"map_manager/requirements.txt")
        grid_versions = export_grid_maps(bundle, app)
        for settings in ("processing_configs", "navigation2d/profiles"):
            directory = app/"map_manager/data"/settings
            if directory.is_dir():
                for path in directory.iterdir():
                    if path.is_file() and not path.is_symlink() and path.suffix in (".yml", ".yaml") and not path.name.startswith("."):
                        copy(path)
        for name in ("manager", "gateway", "config", "scripts", "layouts", "src"):
            tree(app/"foxglove_d1max"/name)
        for name in ("package.json", "package-lock.json", "tsconfig.json", "preview.html",
                     "SINGLE_FLOOR_MAPS.md", "README.md", "CHANGELOG.md"):
            copy(app/"foxglove_d1max"/name)
        tree(app/"urdf_ws/src/max_description")
        # SDK bridge and remote use the same frozen sources as the selected nav release.
        bridge_rel = Path("sdk_bridge_ws/src")
        bundle.tree(snap/bridge_rel, app.relative_to(source)/bridge_rel, sealed=True)
        bundle.tree(snap/"sdk_remote", Path("sdk_remote"), sealed=True)
        libs = [Path(p) for p in manifest["files"] if Path(p).is_relative_to(source/"platform/sdk")
                and Path(p).name.startswith("librobot_sdk.so")]
        if len(libs) != 1 or libs[0].parent.name != "x86_64":
            raise ValueError("Missing unique sealed x86_64 RobotSDK")
        sdk = libs[0].parents[2]
        bridge_vendor = Path("platform/d1max_ros2/sdk_bridge_ws/src/d1max_sdk_bridge/vendor/robot_sdk")
        for prefix in (Path("include"), Path("lib/x86_64")):
            tree(sdk/prefix, binary=True)
            bundle.tree(sdk/prefix, bridge_vendor/prefix, binary=True)
        tree(app/"local/opt/ros/humble", binary=True)
        livox = [Path(p) for p in manifest["files"] if Path(p).name == "liblivox_lidar_sdk_shared.so"]
        if len(livox) != 1:
            raise ValueError("Missing unique sealed Livox SDK2")
        bundle.file(livox[0], Path("vendor/livox-sdk2/lib")/livox[0].name, sealed=True)
        bundle.tree(livox[0].parents[1]/"include", Path("vendor/livox-sdk2/include"))
        # Export only map/robot build inputs actually consumed by this session.
        allowed = (md, app/"urdf_ws/src/max_description", nav/"maps/runs",
                   app/"map_manager/data/processed")
        for p, expected in (session["input_hashes"] | session["map_runtime_dependencies"]).items():
            path = Path(p).resolve(strict=True)
            if path.is_relative_to(snap) or path.is_relative_to(release/desc["preflight_session"]):
                continue
            if not any(path.is_relative_to(base) for base in allowed):
                raise ValueError(f"Unclassified session input: {path}")
            if manifest["files"].get(str(path)) != expected:
                raise ValueError(f"Unexpected runtime input identity: {path}")
            copy(path, sealed=True)
        # These are display artefacts only; they are not substitutes for the PCT input.
        for path in (md/"pct/traversable.pcd", md/"pct/manifest.json"):
            if path.is_file():
                copy(path)
        for info in manifest["launch_bindings"]["files"].values():
            copy(Path(info["path"]), sealed=True)
        original = Path(read_json(md/"manifest.json")["source_path"]).resolve(strict=True)
        processed = read_json(original.parent/"manifest.json")
        raw = Path(processed["source_path"]).resolve(strict=True)
        if not raw.is_relative_to(nav/"maps") or raw.suffix != ".pcd" or digest(raw) != processed["source_sha256"]:
            raise ValueError("Original localization map processing input differs from the recorded PCD")
        copy(raw)
        for field in ("pipeline_file", "removed_points_file", "selection_indices_file"):
            sidecar = (original.parent/processed[field]).resolve(strict=True)
            if not sidecar.is_relative_to(original.parent):
                raise ValueError(f"Localization map sidecar leaves its version: {sidecar}")
            copy(sidecar)
        if digest(selector_path) != initial_selector_hash or digest(seal) != selector["release_manifest_sha256"]:
            raise ValueError("Active release changed during export")
        for path, expected in bundle.captured.items():
            if digest(path) != expected:
                raise ValueError(f"Source changed before the export completed: {path}")
        record = dict(schema=1, source_root=str(source), release_directory=str(rel),
                      source_seal_sha256=digest(seal), map_directory=str(md.relative_to(source)),
                      original_pcd=str(original.relative_to(source)), raw_pcd=str(raw.relative_to(source)),
                      sdk_root=str(sdk.relative_to(source)), grid_versions=grid_versions, source_files=len(bundle.captured))
        (out/"nuc-inputs.json").write_text(json.dumps(record, ensure_ascii=False, indent=2)+"\n")
        out.rename(stage)
        print(f"Frozen {len(bundle.captured)} source files; source seal {record['source_seal_sha256']}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source_root", type=Path)
    parser.add_argument("stage_root", type=Path)
    args = parser.parse_args()
    run(args.source_root, args.stage_root)
