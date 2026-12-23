"""Offline checks for Dex5 USB autostart helpers. Never open real hands."""
from pathlib import Path
import os
import stat
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
START = ROOT / "scripts/pc4_start_dex5_anemone.sh"
INSTALL = ROOT / "scripts/pc4_install_dex5_service.sh"


def write_usb(sysfs, name, pid, bus, devnum):
    path = sysfs / name
    path.mkdir(parents=True)
    (path / "idVendor").write_text("27db\n", encoding="utf-8")
    (path / "idProduct").write_text(f"{pid}\n", encoding="utf-8")
    (path / "busnum").write_text(f"{bus}\n", encoding="utf-8")
    (path / "devnum").write_text(f"{devnum}\n", encoding="utf-8")
    return path


class TestDex5Autostart(unittest.TestCase):
    def read(self, relative_path):
        return (ROOT / relative_path).read_text(encoding="utf-8")

    def test_udev_rule_only_matches_dex5_hands(self):
        rule = self.read("config/udev/70-h1-2-dex5.rules.in")
        self.assertIn('ATTR{idVendor}=="27db"', rule)
        self.assertIn('ATTR{idProduct}=="1010"', rule)
        self.assertIn('ATTR{idProduct}=="1011"', rule)
        self.assertIn('OWNER="@USER@"', rule)
        self.assertNotIn("dialout", rule)
        self.assertNotIn("MODE=\"0666\"", rule)

    def test_service_is_independent_of_web_and_navigation(self):
        service = self.read("config/systemd/h1-2-dex5.service.in")
        self.assertIn("ExecStart=/bin/bash @WORKSPACE@/scripts/pc4_start_dex5_anemone.sh", service)
        self.assertIn("Restart=always", service)
        self.assertIn("WantedBy=default.target", service)
        self.assertNotIn("h1-2-web.service", service)
        self.assertNotIn("run_ai_slam_nav.sh", service)
        self.assertNotIn(" -C", service)
        self.assertNotIn("--clear-error", service)

    def test_start_script_uses_verified_driver_arguments(self):
        script = self.read("scripts/pc4_start_dex5_anemone.sh")
        self.assertIn('exec ./dex5_anemone -i "${INTERFACE}" --urdf', script)
        self.assertIn("H1_2_NETWORK_INTERFACE:-eth0", script)
        self.assertNotIn(" -D", script)
        self.assertNotIn("--debug", script)
        self.assertNotIn(" -C", script)

    def test_deploy_archive_includes_autostart_scripts(self):
        deploy = self.read("scripts/pc4_deploy.sh")
        self.assertIn("scripts", deploy)
        self.assertIn("config", deploy)
        self.assertIn("chmod +x '${REMOTE_WORKSPACE}'/scripts/pc4_*.sh", deploy)

    def _run_check(self, sysfs, dev_root, package):
        env = os.environ.copy()
        env.update({
            "H1_2_DEX5_SYSFS_ROOT": str(sysfs),
            "H1_2_DEX5_DEV_ROOT": str(dev_root),
            "H1_2_DEX5_PACKAGE": str(package),
            "H1_2_NETWORK_INTERFACE": "eth0",
        })
        return subprocess.run(
            ["bash", str(START), "--check"],
            env=env,
            capture_output=True,
            text=True,
            check=False,
        )

    def test_check_requires_both_writable_hands(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            sysfs = root / "sys"
            dev_root = root / "dev"
            package = root / "pkg"
            (package / "bin").mkdir(parents=True)
            binary = package / "bin" / "dex5_anemone"
            binary.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            binary.chmod(binary.stat().st_mode | stat.S_IEXEC)
            sysfs.mkdir()
            write_usb(sysfs, "left", "1010", 1, 16)
            left = dev_root / "001"
            left.mkdir(parents=True)
            node = left / "016"
            node.write_text("", encoding="utf-8")
            node.chmod(0o660)

            missing_right = self._run_check(sysfs, dev_root, package)
            self.assertNotEqual(missing_right.returncode, 0)
            self.assertIn("right=missing", missing_right.stderr)

            write_usb(sysfs, "right", "1011", 1, 22)
            right = left / "022"
            right.write_text("", encoding="utf-8")
            right.chmod(0o440)
            readonly = self._run_check(sysfs, dev_root, package)
            self.assertNotEqual(readonly.returncode, 0)
            self.assertIn("not writable", readonly.stderr)

            right.chmod(0o660)
            ready = self._run_check(sysfs, dev_root, package)
            self.assertEqual(ready.returncode, 0, ready.stderr)
            self.assertIn("Dex5 USB ready", ready.stderr)

    def test_install_script_does_not_start_by_default(self):
        script = self.read("scripts/pc4_install_dex5_service.sh")
        self.assertIn("START_SERVICE=0", script)
        self.assertIn("udevadm trigger --subsystem-match=usb --attr-match=idVendor=27db", script)
        self.assertNotIn("systemctl --user restart h1-2-web.service", script)
        self.assertTrue(INSTALL.is_file())


if __name__ == "__main__":
    unittest.main()
