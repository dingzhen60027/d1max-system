"""Target-specific Web lifecycle and binding regressions (no service started)."""
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch


def load(name):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name(name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


web = load('managed-web')
binding = load('web-binding')


class TargetWebTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        self.target = self.base / 'release with spaces'
        self.fox = self.target / 'platform/d1max_ros2/foxglove_d1max'
        self.conf = self.fox / 'config'
        self.conf.mkdir(parents=True)
        (self.conf / 'manager.json').write_text(json.dumps({'robot_interface': 'old-usb', 'robot_endpoints': []}))

    def test_prepare_is_offline_and_idempotent(self):
        with patch.object(web.subprocess, 'run', side_effect=AssertionError):
            web.prepare(self.target)
            secret = self.conf / 'manager.local.json'
            before = secret.read_bytes()
            self.assertEqual(secret.stat().st_mode & 0o777, 0o600)
            web.prepare(self.target)
            self.assertEqual(before, secret.read_bytes())
        self.assertEqual(set(p.name for p in (self.target / '.nuc/units').iterdir()), set(web.UNITS))
        with patch.object(web, 'discover_interface', return_value=''):
            web.config_for_start(self.target, '', False)
        self.assertEqual(json.loads((self.target / '.nuc/manager.json').read_text())['robot_interface'], '')
        self.assertEqual(json.loads((self.conf / 'manager.json').read_text())['robot_interface'], 'old-usb')

    def test_unrelated_service_is_not_replaced(self):
        web.prepare(self.target)
        user = self.base / 'config/systemd/user'
        user.mkdir(parents=True)
        name = user / web.MANAGER
        name.write_text('[Unit]\nDescription=Existing deployment\n')
        response = subprocess.CompletedProcess([], 0, f'FragmentPath={name}\nActiveState=inactive\n', '')
        with patch.dict(os.environ, XDG_CONFIG_HOME=str(self.base / 'config')), patch.object(
                web.subprocess, 'run', return_value=response) as run:
            with self.assertRaisesRegex(ValueError, 'existing user service'):
                web.start(self.target, '')
            self.assertEqual(run.call_count, 1)
        self.assertFalse(name.is_symlink())

    def test_cli_and_web_agree_under_new_prefix(self):
        nav = self.target / 'nav_ws'
        release = nav / 'experiments/navigation_runtime'
        src = release / 'source_snapshot/nav_ws'
        def write(p, value, executable=False):
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(value)
            if executable:
                p.chmod(0o700)
        members = {}
        for n in ['navigation_entry.sh', 'single_floor_entry.sh']:
            for root in (src, nav):
                write(root / 'tools' / n, n, True)
            ref = src / 'tools' / n
            members[str(ref)] = binding.digest(ref)
        record = src / 'src/d1max_pct_scan/config/runtime_motion_profile.json'
        write(record, '{"record_kind":"runtime_motion_profile","physical_acceptance_verified":false}')
        members[str(record)] = binding.digest(record)
        write(release / 'release.json', '{"template_source_root":"source_snapshot/nav_ws"}')
        manifest = release / 'release_manifest.json'
        write(manifest, json.dumps({'files': members}))
        write(nav / 'deploy/single_floor_release.json', json.dumps({
            'entrypoint': 'tools/navigation_entry.sh', 'release_directory': str(release.relative_to(nav)),
            'release_manifest_sha256': binding.digest(manifest)}))
        binding.bind(self.target)
        binding.bind(self.target, check=True)
        write(nav / 'tools/navigation_entry.sh', 'changed', True)
        with self.assertRaisesRegex(ValueError, 'differs from sealed source'):
            binding.bind(self.target, check=True)


if __name__ == '__main__':
    unittest.main()
