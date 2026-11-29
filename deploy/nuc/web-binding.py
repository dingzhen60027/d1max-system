#!/usr/bin/env python3
"""Bind a new NUC Web workspace to its freshly sealed local CLI default."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import stat
import tempfile


def digest(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError(f'Expected regular file: {path}')
    return hashlib.sha256(path.read_bytes()).hexdigest()


def bind(root, check=False):
    nav = root.resolve(strict=True) / 'nav_ws'
    selector = json.loads((nav / 'deploy/single_floor_release.json').read_text())
    release = (nav / selector['release_directory']).resolve(strict=True)
    if not release.is_relative_to(nav / 'experiments'):
        raise ValueError('Release is outside the target navigation tree')
    sealed = release / 'release_manifest.json'
    seal_hash = digest(sealed)
    if selector['release_manifest_sha256'] != seal_hash:
        raise ValueError('CLI default points to a different release manifest')
    manifest = json.loads(sealed.read_text())
    members = manifest['files']
    desc = json.loads((release / 'release.json').read_text())
    src = (release / desc['template_source_root']).resolve(strict=True)
    if not src.is_relative_to(release):
        raise ValueError('Frozen source outside the target release')
    entry = nav / 'tools/navigation_entry.sh'
    if selector['entrypoint'] != 'tools/navigation_entry.sh':
        raise ValueError('Unknown CLI dispatcher')
    legacy = nav / 'tools/single_floor_entry.sh'
    for launcher in (entry, legacy):
        frozen = src / launcher.relative_to(nav)
        if (not os.access(launcher, os.X_OK) or
                not digest(launcher) == members.get(str(frozen)) == digest(frozen)):
            raise ValueError(f'Root dispatcher differs from sealed source: {launcher}')
    record = src / 'src/d1max_pct_scan/config/runtime_motion_profile.json'
    profile_hash = digest(record)
    profile = json.loads(record.read_text())
    if (members.get(str(record)) != profile_hash or profile.get('record_kind') != 'runtime_motion_profile'
            or profile.get('physical_acceptance_verified') is not False):
        raise ValueError('Missing sealed runtime profile')
    binding = dict(schema_version=3, profile='single_floor_live', launch_policy='navigation',
                   runtime_motion_profile=str(record), runtime_motion_profile_sha256=profile_hash,
                   release_root=str(release), entrypoint=str(entry), entrypoint_sha256=digest(entry),
                   compatibility_entrypoint_sha256=digest(legacy), release_manifest=str(sealed),
                   release_manifest_sha256=seal_hash)
    target = root / 'platform/d1max_ros2/map_manager/data/single_floor/activation.json'
    if not check and not target.exists():
        target.parent.mkdir(mode=0o700, exist_ok=True, parents=True)
        with tempfile.NamedTemporaryFile('w', dir=target.parent) as tmp:
            json.dump(binding, tmp, indent=2)
            tmp.write('\n')
            tmp.flush()
            os.fsync(tmp.fileno())
            os.link(tmp.name, target)
    if (target.is_symlink() or stat.S_IMODE(target.stat().st_mode) != 0o600
            or target.stat().st_uid != os.getuid() or json.loads(target.read_text()) != binding):
        raise ValueError('Existing Web binding differs from the sealed NUC release')
    print('Web and CLI default verified:', seal_hash)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    bind(args.root, args.check)
