"""Regression checks for activation, reruns and incomplete builds. No ROS or network."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import zipfile

import nuc


class InstallTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.space = Path(temp.name)
        self.prefix = self.space / "install with spaces"
        self.stage = self.space / "stage"
        self.tools = self.stage / "kit/deploy/nuc"
        self.tools.mkdir(parents=True)
        app = self.stage / "d1max"
        (app / "nav_ws/tools").mkdir(parents=True)
        (app / "nuc-env.sh").write_text("export D1MAX_RMW_PREFIX=package\n")
        (app / "nav_ws/tools/navigation_entry.sh").write_text(
            '[[ "$1" == --check-release && -z ${D1MAX_RELEASE:-} && "$D1MAX_RMW_PREFIX" == package ]]\n')
        (app / "start-web").touch(mode=0o700)
        (self.tools / "prerequisites.sh").write_text('[[ "$1" == --check ]]\n')
        (self.tools / "build-app.sh").write_text('touch "$1/.app-built"\n')
        (self.tools / "build-nav.sh").write_text('test -f "$1/.app-built" && touch "$1/.nav-built"\n')
        (self.tools / "web-binding.py").write_text(
            'import sys\nfrom pathlib import Path\nassert (Path(sys.argv[1]) / ".nav-built").exists()\n')
        self.boot = Path(nuc.__file__).read_bytes()

    def bundle(self, name):
        output = self.space / name
        nuc.write_package(output, self.stage, self.boot)
        return output

    def call(self, pkg, *args, success=True):
        ret = subprocess.run([sys.executable, pkg, *args, "--prefix", self.prefix, "--system-ready"],
                             text=True, capture_output=True, env={**os.environ, "D1MAX_RELEASE": "/old/default"})
        self.assertEqual(ret.returncode == 0, success, ret.stdout + ret.stderr)

    @unittest.skipIf(os.geteuid() == 0, "installer intentionally requires a non-root owner")
    def test_failure_retry_and_selection(self):
        good = self.bundle("good.run")
        self.call(good, "inspect")
        self.assertFalse(self.prefix.exists())
        self.call(good)
        current = self.prefix / "current"
        old = current.resolve(strict=True)
        self.call(good, "verify")
        self.call(good)
        self.assertEqual(current.resolve(strict=True), old)
        script = self.tools / "build-nav.sh"
        script.write_text('if [[ ! -f "$HOME/unused-nuc-test-fixture" ]]; then exit 9; fi\n')
        failed = self.bundle("failed.run")
        self.call(failed, success=False)
        self.call(failed, success=False)
        self.assertEqual(current.resolve(strict=True), old)
        script.write_text('touch "$1/.nav-built" "$1/.second"\n')
        new = self.bundle("new.run")
        self.call(new)
        self.assertTrue((current / ".second").is_file())
        self.assertTrue(old.is_dir())
        self.call(good, "verify", success=False)
        self.call(new, "verify")

    def test_foreign_directory_is_preserved(self):
        self.prefix.mkdir()
        foreign = self.prefix / "existing-workspace"
        foreign.touch()
        with self.assertRaisesRegex(ValueError, "already in use"):
            with nuc.locked(self.prefix):
                self.fail()
        self.assertEqual(list(self.prefix.iterdir()), [foreign])

    def test_package_rejects_invalid_links_and_damaged_payload(self):
        path = self.stage / "d1max/external"
        path.symlink_to("../../host")
        with self.assertRaisesRegex(ValueError, "outside"):
            self.bundle("unsafe.run")
        path.unlink()
        pkg = self.bundle("valid.run")
        with zipfile.ZipFile(pkg) as zf:
            records, _digest = nuc.read_inventory(zf)
            records["d1max/start-web"]["sha256"] = "0" * 64
            with self.assertRaisesRegex(ValueError, "Corrupt"):
                nuc.unpack(zf, records, self.space / "target")
        self.assertFalse((self.prefix / "current").exists())


if __name__ == "__main__":
    unittest.main()
