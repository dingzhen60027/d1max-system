#!/usr/bin/python3
"""Pack the selected D1 Max runtime inputs or install the resulting private zipapp."""
import argparse
import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import platform
import posixpath
import shutil
import stat
import subprocess
import sys
import tempfile
import zipfile

FORMAT = 1
PREFIX = Path.home() / ".local/share/d1max-nuc"
BUFFER = 1024 * 1024
BOOT = "#!/usr/bin/python3\n"
OWNER = "D1 Max Intel NUC installer v1\n"


def canonical(obj):
    return json.dumps(obj, ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode()


def sha(data):
    return hashlib.sha256(data).hexdigest()


def transfer(src, dst):
    digest = hashlib.sha256()
    while block := src.read(BUFFER):
        digest.update(block)
        dst.write(block)
    return digest.hexdigest()


def run(*args, env=None, install_lock=None):
    inherited = () if install_lock is None else (install_lock,)
    subprocess.run(list(map(str, args)), env=env, pass_fds=inherited, check=True)


def local_name(name):
    path = PurePosixPath(name)
    if (not name or path.is_absolute() or ".." in path.parts or str(path) != name
            or path.parts[:1] not in {("d1max",), ("kit",)} or "\x00" in name):
        raise ValueError(f"Invalid package member {name!r}")


def check_link(name, target):
    if not target or posixpath.isabs(target):
        raise ValueError(f"Nonportable link {name} -> {target}")
    resolved = posixpath.normpath(posixpath.join(posixpath.dirname(name), target))
    if resolved.split("/")[0] != name.split("/")[0]:
        raise ValueError(f"Link outside its tree {name} -> {target}")


def write_package(output, stage, bootstrap):
    # Do not follow directory symlinks, restore them only after all regular files.
    inventory = {}
    with output.open("wb") as raw:
        raw.write(BOOT.encode())
        with zipfile.ZipFile(raw, "w", zipfile.ZIP_DEFLATED, compresslevel=2) as bundle:
            bundle.writestr("__main__.py", bootstrap)
            for path in sorted(stage.rglob("*")):
                name = path.relative_to(stage).as_posix()
                local_name(name)
                mode = path.lstat().st_mode
                if stat.S_ISLNK(mode):
                    target = os.readlink(path)
                    check_link(name, target)
                    inventory[name] = {"link": target}
                elif stat.S_ISDIR(mode):
                    inventory[name] = {"dir": True}
                elif stat.S_ISREG(mode):
                    with path.open("rb") as src, bundle.open("files/" + name, "w", force_zip64=True) as dst:
                        digest = transfer(src, dst)
                    inventory[name] = {"sha256": digest, "x": bool(mode & 0o111)}
                else:
                    raise ValueError(f"Unsupported file type: {name}")
            info = {"format": FORMAT, "bootstrap": sha(bootstrap), "members": inventory}
            bundle.writestr("inventory.json", canonical(info))
        raw.flush()
        os.fsync(raw.fileno())
    output.chmod(0o700)


def pack(args):
    here = Path(__file__).resolve().parent
    repo = here.parent.parent
    output = args.output.expanduser().absolute()
    source = args.source.expanduser().resolve(strict=True)
    if output.parent.resolve().is_relative_to(source) or output.parent.resolve().is_relative_to(repo):
        raise ValueError("Choose a private output directory outside the project and checkout")
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists() or output.is_symlink():
        raise ValueError(f"Output exists: {output}")
    with tempfile.TemporaryDirectory(prefix=".d1max-pack-", dir=output.parent) as tmp:
        stage = Path(tmp) / "stage"
        stage.mkdir()
        run(sys.executable, here / "export.py", source, stage / "d1max")
        kit = stage / "kit/deploy/nuc"
        kit.mkdir(parents=True)
        for path in sorted(here.iterdir()):
            if path.is_file() and (path.suffix in {".py", ".sh"} or path.name == "start-web") and not path.name.startswith("test_"):
                shutil.copy2(path, kit)
        built = Path(tmp) / "installer.run"
        write_package(built, stage, Path(__file__).read_bytes())
        # Publishing via link is atomic and cannot overwrite another export.
        os.link(built, output)
    print(f"NUC installer: {output} ({output.stat().st_size:,} bytes)")


def read_inventory(bundle):
    raw = bundle.read("inventory.json")
    info = json.loads(raw)
    if info["format"] != FORMAT or info["bootstrap"] != sha(bundle.read("__main__.py")):
        raise ValueError("Installer version or bootstrap mismatch")
    return info["members"], sha(raw)


def unpack(bundle, members, release):
    for name, attr in members.items():
        local_name(name)
        parent = posixpath.dirname(name)
        if parent and members.get(parent) != {"dir": True}:
            raise ValueError(f"Invalid directory: {parent}")
        if "link" in attr:
            check_link(name, attr["link"])
    for name, attr in members.items():
        path = release / name
        if "dir" in attr:
            path.mkdir(parents=True, exist_ok=True)
        elif "sha256" in attr:
            path.parent.mkdir(parents=True, exist_ok=True)
            with bundle.open("files/" + name) as src, path.open("xb") as dst:
                digest = transfer(src, dst)
            if digest != attr["sha256"]:
                raise ValueError(f"Corrupt member: {name}")
            path.chmod(0o700 if attr["x"] else 0o600)
    for name, attr in members.items():
        if "link" in attr:
            (release / name).symlink_to(attr["link"])


def build_env(project):
    # Strip developer overlay/session overrides, preserve caller's network and locale.
    prefixes = ("D1MAX_", "ROS_", "ZENOH_", "AMENT_", "COLCON_", "CONDA_", "PYTHON")
    skip = {"RMW_IMPLEMENTATION", "LD_LIBRARY_PATH", "LD_PRELOAD", "CMAKE_PREFIX_PATH",
            "LIVOX_SDK2_PREFIX", "PCT_PLANNER_ROOT", "VIRTUAL_ENV", "BASH_ENV", "ENV"}
    env = {k: v for k, v in os.environ.items() if not k.startswith(prefixes) and k not in skip}
    app = project / "platform/d1max_ros2"
    env.update(D1MAX_NAV_ROOT=str(project / "nav_ws"), D1MAX_VENDOR_ROOT=str(project / "platform"),
               D1MAX_APP_ROOT=str(app), D1MAX_REMOTE_ROOT=str(project / "sdk_remote"),
               D1MAX_PROJECT_ROOT=str(project / "platform"), PYTHONNOUSERSITE="1",
               PYTHONDONTWRITEBYTECODE="1")
    return env


def verify(project):
    if not os.access(project / "start-web", os.X_OK):
        raise ValueError("Missing deployed Web launcher")
    run("/usr/bin/python3", project.parent / "kit/deploy/nuc/web-binding.py", project, "--check",
        env=build_env(project))
    run("bash", "-ec", 'source "$1/nuc-env.sh"; unset D1MAX_RELEASE; '
        'exec bash "$1/nav_ws/tools/navigation_entry.sh" --check-release',
        "nuc-verify", project, env=build_env(project))


@contextlib.contextmanager
def locked(prefix):
    if prefix.is_symlink():
        raise ValueError(f"Use a dedicated directory, not a symlink: {prefix}")
    prefix.mkdir(parents=True, exist_ok=True)
    lock = prefix / ".nuc-install.lock"
    if any(p != lock for p in prefix.iterdir()) and not lock.exists():
        raise ValueError(f"Directory is already in use: {prefix}")
    with lock.open("a+") as fp:
        fcntl.flock(fp, fcntl.LOCK_EX)
        fp.seek(0)
        ident = fp.read()
        if not ident and list(prefix.iterdir()) == [lock]:
            fp.write(OWNER)
            fp.flush()
        elif ident != OWNER:
            raise ValueError(f"Unmanaged prefix: {prefix}")
        yield fp.fileno()


def select_release(prefix, project):
    # Never rename a built install tree: colcon, RPATH and the seal use absolute paths.
    with tempfile.TemporaryDirectory(prefix=".select-", dir=prefix) as tmp:
        pointer = Path(tmp) / "current"
        pointer.symlink_to(project.relative_to(prefix))
        pointer.replace(prefix / "current")


def install(bundle, members, digest, prefix, jobs, system_ready):
    if os.geteuid() == 0:
        raise ValueError("Install as your desktop user. Only the dependency installer uses sudo.")
    if platform.machine() != "x86_64":
        raise ValueError("This package targets Ubuntu 22.04 x86_64")
    if jobs < 1:
        raise ValueError("--jobs must be positive")
    with locked(prefix) as install_lock:
        releases = prefix / "releases"
        releases.mkdir(exist_ok=True)
        destination = releases / digest
        project = destination / "d1max"
        ready = destination / ".complete"
        if ready.exists():
            if ready.read_text().strip() != digest:
                raise ValueError("Unexpected completion record")
            verify(project)
        else:
            if destination.exists():
                # Only clean an unpublished install interrupted after its ownership record.
                if ((destination / ".installing").read_text().strip() != digest or
                        (prefix / "current").resolve() == project):
                    raise ValueError(f"Cannot replace published or unmanaged release: {destination}")
                shutil.rmtree(destination)
            with tempfile.TemporaryDirectory(prefix=".extract-", dir=releases) as tmp:
                candidate = Path(tmp) / "release"
                candidate.mkdir()
                unpack(bundle, members, candidate)
                (candidate / ".installing").write_text(digest + "\n")
                candidate.rename(destination)
            kit = destination / "kit"
            tools = kit / "deploy/nuc"
            env = build_env(project)
            run("bash", tools / "prerequisites.sh", "--check" if system_ready else "--install", env=env, install_lock=install_lock)
            build = destination / "build"
            build.mkdir()
            for script in ("build-app.sh", "build-nav.sh"):
                run("bash", tools / script, project, kit, build, str(jobs), env=env, install_lock=install_lock)
            run("/usr/bin/python3", tools / "web-binding.py", project, env=env)
            verify(project)
            ready.write_text(digest + "\n")
        select_release(prefix, project)
    print(f"Verified and selected: {project}\nStart Web explicitly with: {prefix / 'current/start-web'}")


def main():
    os.umask(0o077)
    executable = Path(sys.argv[0]).resolve()
    parser = argparse.ArgumentParser(description=__doc__)
    if not zipfile.is_zipfile(executable):
        sub = parser.add_subparsers(dest="cmd", required=True)
        make = sub.add_parser("pack", help="export the selected developer runtime as one private NUC installer")
        make.add_argument("--source", type=Path, default=Path.home() / "d1max")
        make.add_argument("--output", type=Path, required=True)
        pack(parser.parse_args())
        return
    parser.add_argument("action", choices=["install", "inspect", "verify"], nargs="?", default="install")
    parser.add_argument("--prefix", type=Path, default=PREFIX)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--system-ready", action="store_true", help="check existing system dependencies without installing them")
    args = parser.parse_args()
    prefix = args.prefix.expanduser().absolute()
    with zipfile.ZipFile(executable) as bundle:
        members, digest = read_inventory(bundle)
        if args.action == "inspect":
            # Check every archived byte without writing to the workstation.
            with open(os.devnull, "wb") as sink:
                for name, attr in members.items():
                    if "sha256" in attr:
                        with bundle.open("files/" + name) as src:
                            if transfer(src, sink) != attr["sha256"]:
                                raise ValueError(f"Corrupt member: {name}")
            print(f"Verified {len(members):,} package entries\nPackage ID: {digest}")
        elif args.action == "verify":
            project = prefix / "releases" / digest / "d1max"
            if (prefix / "current").resolve(strict=True) != project.resolve(strict=True):
                raise ValueError("This installer is not the selected NUC package")
            verify(project)
            print(f"Verified current package: {digest}")
        else:
            install(bundle, members, digest, prefix, args.jobs, args.system_ready)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, RuntimeError, zipfile.BadZipFile, subprocess.CalledProcessError) as error:
        sys.exit(f"d1max-nuc: {error}")
