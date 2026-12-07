"""Import smoke tests verifying FROGlib compatibility with Phoenix 6 >= 26.0.0 and RobotPy."""

import importlib
import importlib.metadata
import importlib.util
import re
import sys
import unittest
from unittest.mock import MagicMock


def _has_real_module(module_name: str) -> bool:
    """Returns True when a real (non-stub) module is loaded or importable."""
    mod = sys.modules.get(module_name)
    if mod is not None:
        return getattr(mod, "__file__", None) is not None
    return importlib.util.find_spec(module_name) is not None


def _parse_version_tuple(version_str: str) -> tuple[int, ...]:
    """Extracts leading numeric version components from a PEP 440 version string."""
    parts = []
    for token in version_str.split("."):
        match = re.match(r"^(\d+)", token)
        if not match:
            break
        parts.append(int(match.group(1)))
    return tuple(parts)


_REQUIRED_VENDOR_PACKAGES = (
    "phoenix6",
    "wpilib",
    "commands2",
    "ntcore",
    "wpimath",
    "photonlibpy",
    "robotpy_apriltag",
)

_PUBLIC_SUBMODULES = (
    "froglib",
    "froglib.config",
    "froglib.ctre",
    "froglib.factories",
    "froglib.field",
    "froglib.sds",
    "froglib.subsystem",
    "froglib.swerve",
    "froglib.swerve_specs",
    "froglib.utils",
    "froglib.vision",
    "froglib.xbox",
)


class TestVendorCompatibilityAndImports(unittest.TestCase):
    """Smoke tests for importing FROGlib and verifying Phoenix 6 26.x / RobotPy APIs."""

    @classmethod
    def setUpClass(cls) -> None:
        missing = [pkg for pkg in _REQUIRED_VENDOR_PACKAGES if not _has_real_module(pkg)]
        if missing:
            raise unittest.SkipTest(
                f"Real FRC vendor packages not installed in this environment: {', '.join(missing)}"
            )

    def test_phoenix6_version_and_api(self) -> None:
        """Verifies Phoenix 6 >= 26.0.0 is installed and legacy AbsoluteSensorRange is absent."""
        version_str = importlib.metadata.version("phoenix6")
        self.assertGreaterEqual(_parse_version_tuple(version_str), (26, 0, 0))

        from phoenix6.configs.cancoder_configs import MagnetSensorConfigs

        self.assertFalse(hasattr(MagnetSensorConfigs, "with_absolute_sensor_range"))
        self.assertTrue(
            hasattr(MagnetSensorConfigs, "with_absolute_sensor_discontinuity_point")
        )

    def test_import_froglib_and_public_submodules(self) -> None:
        """Verifies froglib and all public submodules import cleanly without stubs."""
        for module_name in _PUBLIC_SUBMODULES:
            with self.subTest(module=module_name):
                module = importlib.import_module(module_name)
                self.assertIsNotNone(module)

    def test_import_optional_navx_module(self) -> None:
        """Verifies froglib.navx imports cleanly when optional navx package is installed."""
        if not _has_real_module("navx"):
            self.skipTest("Optional 'navx' package is not installed")
        module = importlib.import_module("froglib.navx")
        self.assertIsNotNone(module)

    def test_ctre_phoenix6_26_defaults_and_sysid_helper(self) -> None:
        """Verifies Phoenix 6 26.x config defaults and FROGSysIdHelper instantiation."""
        from froglib.ctre import (
            FROGCANCoderConfig,
            FROGSysIdHelper,
            MAGNET_CONFIG_CONTWRAP_CCWP,
            MAGNET_SENSOR_CCWP,
            get_frog_cancoder_config,
            get_frog_talon_config,
        )

        self.assertEqual(
            MAGNET_CONFIG_CONTWRAP_CCWP.absolute_sensor_discontinuity_point, 0.5
        )
        self.assertIs(MAGNET_SENSOR_CCWP, MAGNET_CONFIG_CONTWRAP_CCWP)

        cancoder_cfg = get_frog_cancoder_config(0.25)
        self.assertEqual(
            cancoder_cfg.magnet_sensor.absolute_sensor_discontinuity_point, 0.5
        )
        self.assertEqual(cancoder_cfg.magnet_sensor.magnet_offset, 0.25)

        frog_cancoder_cfg = FROGCANCoderConfig(0.1)
        self.assertEqual(
            frog_cancoder_cfg.magnet_sensor.absolute_sensor_discontinuity_point, 0.5
        )
        self.assertEqual(frog_cancoder_cfg.magnet_sensor.magnet_offset, 0.1)

        talon_cfg = get_frog_talon_config()
        self.assertTrue(talon_cfg.current_limits.supply_current_limit_enable)
        self.assertEqual(talon_cfg.current_limits.supply_current_limit, 40)
        self.assertTrue(talon_cfg.current_limits.stator_current_limit_enable)
        self.assertEqual(talon_cfg.current_limits.stator_current_limit, 60)

        mock_motor = MagicMock()
        helper = FROGSysIdHelper(motor=mock_motor, mechanism_name="ImportSmokeTest")
        self.assertIsNotNone(helper.quasistatic_forward())
        self.assertIsNotNone(helper.dynamic_reverse())


if __name__ == "__main__":
    unittest.main()
