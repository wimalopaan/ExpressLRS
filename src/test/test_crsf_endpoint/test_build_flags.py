import contextlib
import io
import os
from pathlib import Path
import runpy
import sys
import unittest
from unittest.mock import patch


SRC = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SRC / "python"))
import elrs_helpers


class BuildEnvironment(dict):
    def Append(self, **values):
        self.update(values)

    def GetOption(self, _):
        return False


class NativeBuildFlagsTest(unittest.TestCase):
    def build_flags(self, target):
        env = BuildEnvironment(
            PIOENV=target,
            BUILD_FLAGS=[
                "-DWMEXTENSION",
                "-DWMCRSF_CHAN_EXT",
                "-DRegulatory_Domain_ISM_2400",
                "-DOTHER=1",
            ],
        )
        with patch.dict(os.environ, {}, clear=True), \
             patch.object(elrs_helpers, "get_git_version", return_value={"sha": "abc123", "version": "test"}), \
             patch("os.path.isfile", return_value=False), \
             contextlib.redirect_stdout(io.StringIO()):
            runpy.run_path(str(SRC / "python" / "build_flags.py"),
                           init_globals={"env": env, "Import": lambda _: None})
        return env["BUILD_FLAGS"]

    def test_native_variants_filter_wm_flags_and_keep_test_domain(self):
        for target in ("native", "native-asan"):
            with self.subTest(target=target):
                flags = self.build_flags(target)
                self.assertNotIn("-DWMEXTENSION", flags)
                self.assertNotIn("-DWMCRSF_CHAN_EXT", flags)
                self.assertIn("-DRegulatory_Domain_ISM_2400", flags)
                self.assertIn("-DOTHER=1", flags)

    def test_firmware_build_preserves_wm_flags(self):
        flags = self.build_flags("Unified_ESP32_2400_TX_via_WIFI")
        self.assertIn("-DWMEXTENSION", flags)
        self.assertIn("-DWMCRSF_CHAN_EXT", flags)
        self.assertNotIn("-DRegulatory_Domain_ISM_2400", flags)


if __name__ == "__main__":
    unittest.main()
