#!/usr/bin/env python3
"""Bind only runtime path metadata in the active crossfloor map to its final NUC root."""
import argparse
import hashlib
from io import BytesIO
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
from zipfile import ZipFile

import numpy as np
import yaml


def sha(path):
    with path.open("rb") as stream:
        h = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def encode(obj):
    return (json.dumps(obj, indent=2, ensure_ascii=False)+"\n").encode()


def rewrite_npz(source, target, values):
    # All numeric tensors and unrelated metadata retain their exact NPY byte streams.
    with ZipFile(source) as before, ZipFile(target, "w", allowZip64=True) as after:
        if not {key+".npy" for key in values} <= set(before.namelist()):
            raise ValueError("PCT source provenance fields missing")
        for member in before.infolist():
            key = member.filename.removesuffix(".npy")
            if member.filename == key+".npy" and key in values:
                data = BytesIO()
                np.save(data, np.asarray(values[key]), allow_pickle=False)
                after.writestr(member, data.getvalue())
            else:
                with before.open(member) as origin, after.open(member, "w") as dest:
                    shutil.copyfileobj(origin, dest, length=1024*1024)


def relocate_web_maps(root, inputs):
    if "raw_pcd" in inputs:
        directory = (root/inputs["original_pcd"]).resolve(strict=True).parent
        raw = (root/inputs["raw_pcd"]).resolve(strict=True)
        if not raw.is_relative_to(root/"nav_ws/maps") or not directory.is_relative_to(root/"platform/d1max_ros2/map_manager/data/processed"):
            raise ValueError("Invalid 3D localization source")
        manifest_file = directory/"manifest.json"
        manifest = json.loads(manifest_file.read_text())
        if sha(raw) != manifest["source_sha256"]:
            raise ValueError("Original 3D map does not match its processing recipe")
        recipe = yaml.safe_load((directory/"pipeline.yaml").read_text())
        # The localization gravity contract pins the byte-exact original
        # processed manifest. This portable recipe is for the Web rebuild.
        recipe["input"]["path"] = str(raw)
        recipe["output"]["root"] = str(directory.parent)
        recipe["resolved_output_directory"] = str(directory)
        tmp = directory/"pipeline.nuc.tmp"
        tmp.write_text(yaml.safe_dump(recipe, sort_keys=False, allow_unicode=True))
        tmp.replace(directory/"pipeline.yaml")
    versions = root/"platform/d1max_ros2/map_manager/data/navigation2d/versions"
    for code, origin in inputs.get("grid_versions", {}).items():
        directory = (versions/code).resolve(strict=True)
        source = (root/origin).resolve()
        if directory.parent != versions or not source.is_relative_to(root):
            raise ValueError(f"Invalid 2D map path for {code}")
        manifest_path, recipe_path = directory/"manifest.json", directory/"pipeline.yaml"
        record = json.loads(manifest_path.read_text())
        recipe = yaml.safe_load(recipe_path.read_text())
        record["source_path"] = str(source)
        recipe["pointcloud"]["input"]["path"] = str(source)
        recipe["pointcloud"]["output"]["path"] = str(directory/"localization.pcd")
        recipe["outputs"] = {name: str(directory/name) for name in ("map.yaml", "map.pgm", "localization.pcd")}
        # Edits and grid data remain byte-exact. Only generation paths are rebound.
        for p, payload in ((manifest_path, encode(record)),
                           (recipe_path, yaml.safe_dump(recipe, sort_keys=False, allow_unicode=True).encode())):
            tmp = p.with_suffix(".nuc.tmp")
            tmp.write_bytes(payload)
            tmp.replace(p)


def relocate_gravity(root, release, inputs, source):
    frozen = release/"source_snapshot/nav_ws"
    sys.path.insert(0, str(frozen/"src/d1max_localization"))
    from d1max_localization.registration_gravity import load_map_gravity_contract
    member = Path("src/d1max_localization/config/global_relocalization.yaml")
    key = "global_relocalization.gravity.map_contract_json"
    for workspace in (frozen, root/"nav_ws"):
        config = workspace/member
        doc = yaml.safe_load(config.read_text())
        params = doc["lio_localizer"]["ros__parameters"]
        gravity = json.loads(params[key])
        for item in gravity["evidence"].values():
            old = Path(item["path"])
            rel = old.relative_to(root if old.is_relative_to(root) else inputs["source_root"])
            target = (root/rel).resolve(strict=True)
            if not target.is_relative_to(root) or sha(target) != item["sha256"]:
                raise ValueError(f"Gravity reference changed during relocation: {target}")
            item["path"] = str(target)
        params[key] = json.dumps(gravity)
        load_map_gravity_contract(params[key], sha(source), gravity["frame_id"])
        tmp = config.with_suffix(".nuc.tmp")
        tmp.write_text(yaml.safe_dump(doc, sort_keys=False))
        tmp.replace(config)


def rebase(root):
    root = root.resolve(strict=True)
    inputs = json.loads((root/"nuc-inputs.json").read_text())
    release = (root/inputs["release_directory"]).resolve(strict=True)
    md = (root/inputs["map_directory"]).resolve(strict=True)
    source = (root/inputs["original_pcd"]).resolve(strict=True)
    if (not release.is_relative_to(root/"nav_ws/experiments") or not md.is_relative_to(release/"map")
            or not source.is_relative_to(root/"platform/d1max_ros2/map_manager/data")
            or (release/"release_manifest.json").exists()):
        raise ValueError("Rebase requires a private, unsealed target map and its original localization PCD")
    nav = release/"source_snapshot/nav_ws/src"
    sys.path[:0] = [str(nav/"d1max_pct_planner"), str(nav/"d1max_pct_scan")]
    from d1max_pct_planner.compiled_stair_connector import map_settings_sha256
    from d1max_pct_planner.crossfloor_route import validate_config
    from d1max_pct_scan.navigation_map_package import validate_package

    relocate_gravity(root, release, inputs, source)
    route_file = md/"route.yaml"
    route = yaml.safe_load(route_file.read_text())
    man = json.loads((md/"manifest.json").read_text())
    floor = json.loads((md/"floor_stage/manifest.json").read_text())
    connector = json.loads((md/"compiled_stair_connector.json").read_text())
    if (man.get("processing_schema") != "d1max.crossfloor_planning/v1"
            or source.name != "processed_map.pcd" or sha(source) != man["source_sha256"]):
        raise ValueError("Unsupported map geometry or mismatched original PCD")
    if not route.get("compiled_stair_connector"):
        raise ValueError("Missing selected crossfloor stair connector")
    stair_ref = route["compiled_stair_connector"]
    if (sha(md/"compiled_stair_connector.json") != stair_ref["sha256"]
            or connector["tomogram_sha256"] != sha(md/"pct/tomogram.npz")):
        raise ValueError("Invalid original crossfloor connector identity")

    def verify():
        package = validate_package(md, purpose="execution")
        foreign = [p for p in package["dependency_files"] if not Path(p).is_relative_to(root)]
        if foreign or not package["capabilities"].get("stairs_planning_enabled"):
            raise ValueError(f"Relocated map still has invalid dependencies: {foreign}")
        return package

    # Repeated calls validate the current graph without regenerating any files.
    if man["source_path"] == str(source) and Path(route["tomogram_path"]) == md/"pct/tomogram.npz":
        verify()
        relocate_web_maps(root, inputs)
        return

    floor_path = md/"floor_stage/manifest.json"
    floor["source_path"] = floor["configuration"]["source_pcd"] = str(source)
    floor["trajectory_path"] = floor["configuration"]["trajectory_path"] = str(floor_path.parent/"optimized_poses.txt")
    floor_bytes = encode(floor)
    man.update(source_path=str(source), floor_processing_manifest=str(floor_path),
               floor_processing_manifest_sha256=hashlib.sha256(floor_bytes).hexdigest())
    cfg = man["configuration"]
    cfg["source"]["path"] = str(source)
    for section, keys in (("visibility", ["evidence"]), ("measured_restore", ["evidence", "sources"]),
                          ("conditioned_measured_restore", ["evidence", "sources"])):
        for key in keys:
            obj = cfg[section][key]
            file = md/"stage_evidence"/Path(obj["path"]).name
            if sha(file) != obj["sha256"]:
                raise ValueError(f"Missing or stale source evidence: {file.name}")
            obj["path"] = str(file)
    man_bytes = encode(man)
    route.update(tomogram_path=str(md/"pct/tomogram.npz"), source_pcd=str(md/"processed_map.pcd"),
                 output_directory=str(md/"route"), vendor_root=str(release/"pct_vendor"))
    stair_ref["file"] = str(md/"compiled_stair_connector.json")
    with tempfile.TemporaryDirectory(prefix=".map-rebase-", dir=release) as temp:
        work = Path(temp)
        files = ("floor_stage/manifest.json", "manifest.json", "pct/tomogram.npz",
                 "compiled_stair_connector.json", "route.yaml")
        for file in files:
            dest = work/"before"/file
            dest.parent.mkdir(parents=True, exist_ok=True)
            os.link(md/file, dest)
        for name in ("floor_stage", "pct"):
            (work/name).mkdir()
        (work/"floor_stage/manifest.json").write_bytes(floor_bytes)
        (work/"manifest.json").write_bytes(man_bytes)
        rewrite_npz(md/"pct/tomogram.npz", work/"pct/tomogram.npz", dict(
            source_pcd=route["source_pcd"], source_processing_manifest=str(md/"manifest.json"),
            source_processing_manifest_sha256=sha(work/"manifest.json"), original_source_pcd=str(source)))
        connector["tomogram_sha256"] = sha(work/"pct/tomogram.npz")
        connector["map_settings_sha256"] = map_settings_sha256(validate_config(route))
        (work/"compiled_stair_connector.json").write_bytes(encode(connector))
        stair_ref["sha256"] = sha(work/"compiled_stair_connector.json")
        (work/"route.yaml").write_text(yaml.safe_dump(route, sort_keys=False))
        try:
            for f in files:
                (work/f).replace(md/f)
            result = verify()
        except BaseException:
            for f in files:
                (work/"before"/f).replace(md/f)
            raise
        relocate_web_maps(root, inputs)
        print(f"Native crossfloor validation passed: {len(result['dependency_files'])} NUC map inputs")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    rebase(parser.parse_args().root)
