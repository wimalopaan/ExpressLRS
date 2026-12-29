import contextlib
import io
import os
from pathlib import Path
import runpy
import sys
import types
import unittest
from unittest.mock import patch


SRC = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SRC / "python"))
import binary_configurator
import elrs_helpers
import firmware


class BuildEnvironment(dict):
    def Append(self, **values):
        self.update(values)

    def GetOption(self, _):
        return False


class WmDeviceNameTest(unittest.TestCase):
    def build_flags(self, target, flags, name):
        env = BuildEnvironment(PIOENV=target, BUILD_FLAGS=flags)
        with patch.dict(os.environ, {"ELRS_DEVICE_NAME": name}), \
             patch.object(elrs_helpers, "get_git_version", return_value={"sha": "abc123", "version": "test"}), \
             patch("os.path.isfile", return_value=False), \
             contextlib.redirect_stdout(io.StringIO()):
            runpy.run_path(str(SRC / "python" / "build_flags.py"),
                           init_globals={"env": env, "Import": lambda _: None})
        return env

    def test_build_override_for_rx_master_slave_and_tx(self):
        targets = [
            ("Unified_ESP32S3_2400_RX_via_WIFI", ["-DTARGET_RX=1", "-DWMESPNOW"]),
            ("Unified_ESP32C3_2400_RX_via_UART", ["-DTARGET_RX=1", "-DWMESPNOW_SLAVE"]),
            ("Unified_ESP32_2400_RX_via_UART", ["-DTARGET_RX=1"]),
            ("Unified_ESP32_2400_TX_via_UART", ["-DTARGET_TX=1"]),
        ]
        for target, flags in targets:
            with self.subTest(target=target):
                self.assertEqual("RM ER10C", self.build_flags(target, flags, "RM ER10C")["DEVICE_NAME"])

    def test_build_ignores_override_for_other_targets(self):
        self.assertNotIn("DEVICE_NAME", self.build_flags("native", [], "RM ER10C"))

    def test_invalid_names_are_rejected(self):
        for name in ("", "é" * 9):
            with self.subTest(name=name), patch("time.sleep"):
                with self.assertRaisesRegex(Exception, "ELRS_DEVICE_NAME must be nonblank"):
                    self.build_flags("Unified_ESP32S3_2400_RX_via_WIFI", ["-DTARGET_RX=1"], name)

    def test_binary_configurator_keeps_default_or_applies_override(self):
        args = types.SimpleNamespace(
            phrase=None, ssid=None, password=None, auto_wifi=None, tlm_report=None,
            fan_min_runtime=None, airport_baud=None, rx_baud=None,
            lock_on_first_connection=None, domain=None, file=object(),
            target="test", rx_as_tx=None,
        )
        options = types.SimpleNamespace(luaName="Default RX", deviceType=firmware.DeviceType.RX)
        for name, expected in ((None, "Default RX"), ("RM ER10C", "RM ER10C")):
            with self.subTest(name=name), patch.dict(os.environ, {}, clear=True), \
                 patch.object(binary_configurator.UnifiedConfiguration, "doConfiguration") as configure:
                if name is not None:
                    os.environ["ELRS_DEVICE_NAME"] = name
                binary_configurator.patch_unified(args, options)
                self.assertEqual(expected, configure.call_args.args[4])


if __name__ == "__main__":
    unittest.main()
