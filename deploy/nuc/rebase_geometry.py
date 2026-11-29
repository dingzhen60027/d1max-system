"""Rebind only CAD asset locations. Reconstruct every collision from the shipped URDF."""
import json
from pathlib import Path
import sys


def rebase(project):
    nav = project / "nav_ws"
    release = nav / "experiments/navigation_runtime"
    if (release / "release_manifest.json").exists():
        raise ValueError("Cannot rebind an already sealed release")
    frozen = release / "source_snapshot/nav_ws"
    asset_root = (project / "platform/d1max_ros2/urdf_ws/src/max_description").resolve(strict=True)
    relative = Path("src/d1max_pct_scan/config/d1max_entity_model.json")
    sys.path.insert(0, str(frozen / "src/d1max_pct_scan"))
    from d1max_pct_scan.robot_self_geometry import RobotSelfModel

    def local_asset(name):
        original = Path(name)
        if not original.is_absolute() or original.parts.count("max_description") != 1:
            raise ValueError(f"Unsupported CAD path {name}")
        tail = original.parts[original.parts.index("max_description") + 1:]
        asset = asset_root.joinpath(*tail).resolve(strict=True)
        if not asset.is_relative_to(asset_root):
            raise ValueError(f"CAD asset outside package: {asset}")
        return str(asset)

    for ws in (frozen, nav):
        manifest = ws / relative
        value = json.loads(manifest.read_text())
        value["urdf_path"] = local_asset(value["urdf_path"])
        for collision in value["collisions"]:
            if collision.get("mesh_path"):
                collision["mesh_path"] = local_asset(collision["mesh_path"])
        # Compares every field, including link/joint geometry, triangles' source
        # hashes, bounds, posture and calibration flags, with the native model.
        RobotSelfModel.from_dict(value)
        manifest.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n")


if __name__ == "__main__":
    rebase(Path(sys.argv[1]).resolve(strict=True))
