"""Unit tests for froglib.config YAML loader and Swerve factory specs."""

import importlib.util
import math
from pathlib import Path
import sys
import tempfile
import types
import unittest

# Reuse headless stubs from test_factories when vendor packages aren't installed.
try:
    import test_factories  # noqa: F401
except ImportError:
    import tests.test_factories  # noqa: F401


def _ensure_swerve_stubs() -> None:
    """Installs minimal wpimath/froglib.swerve stubs when running headless."""
    wpimath_mod = sys.modules.get("wpimath")
    is_headless = getattr(wpimath_mod, "__file__", None) is None
    wpimath_geom = sys.modules.get("wpimath.geometry")
    if is_headless and wpimath_geom is not None:
        class Translation2d:
            def __init__(self, x: float = 0.0, y: float = 0.0):
                self._x = float(x)
                self._y = float(y)

            @property
            def x(self) -> float:
                return self._x

            @property
            def y(self) -> float:
                return self._y

            def X(self) -> float:
                return self._x

            def Y(self) -> float:
                return self._y

        wpimath_geom.Translation2d = Translation2d
        for mod_name in ("froglib.factories", "froglib.swerve_specs"):
            if mod_name in sys.modules:
                sys.modules[mod_name].Translation2d = Translation2d

    if "froglib.swerve" not in sys.modules and is_headless:
        swerve_stub = types.ModuleType("froglib.swerve")

        class SwerveModuleConfig:
            def __init__(
                self,
                name="undefined",
                location=None,
                drive_motor_id=0,
                steer_motor_id=0,
                cancoder_id=0,
                drive_motor_config=None,
                steer_motor_config=None,
                cancoder_config=None,
                wheel_diameter=0.0,
            ):
                self.name = name
                self.location = location
                self.drive_motor_id = drive_motor_id
                self.steer_motor_id = steer_motor_id
                self.cancoder_id = cancoder_id
                self.drive_motor_config = drive_motor_config
                self.steer_motor_config = steer_motor_config
                self.cancoder_config = cancoder_config
                self.wheel_diameter = wheel_diameter

        class RotationControllerConfig:
            def __init__(
                self,
                kProfiledRotationP=0.0,
                kProfiledRotationI=0.0,
                kProfiledRotationD=0.0,
                kProfiledRotationMaxVelocity=0.0,
                kProfiledRotationMaxAccel=0.0,
            ):
                self.kProfiledRotationP = kProfiledRotationP
                self.kProfiledRotationI = kProfiledRotationI
                self.kProfiledRotationD = kProfiledRotationD
                self.kProfiledRotationMaxVelocity = kProfiledRotationMaxVelocity
                self.kProfiledRotationMaxAccel = kProfiledRotationMaxAccel

        swerve_stub.SwerveModuleConfig = SwerveModuleConfig
        swerve_stub.RotationControllerConfig = RotationControllerConfig
        sys.modules["froglib.swerve"] = swerve_stub


_ensure_swerve_stubs()

from froglib.config import ConfigError, RobotConfig, deep_merge
from froglib.factories import (
    RotationControllerSpec,
    SwerveChassisSpec,
    SwerveModuleSpec,
    TalonFXSpec,
)

_HAS_YAML = importlib.util.find_spec("yaml") is not None


_SAMPLE_2026_YAML = """\
canbus: rio

controller:
  driver:
    port: 0
    deadband: 0.15
    debounce_period: 0.5
    translation_slew: 2.0
    rot_slew: 2.0

camera:
  - name: OV9281-AprilTag1
    translation_in: [-7.875, 11.9375, 17.1875]
    rotation_deg: [0.0, -20.0, 92.0]
  - name: OV9281-AprilTag2
    translation_in: [-6.5, -13.9375, 19.5]
    rotation_deg: [0.0, -20.0, -89.86]

swerve:
  wheel_base_in: 19.75
  track_width_in: 24.25
  max_speed_mps: 4.8768
  max_rotation_rps: 2.0
  parent_nt: Drive
  gyro:
    id: 39
  rotation_controller:
    k_p: 0.6
    k_i: 0.0
    k_d: 0.0
    max_velocity_rps: 4.0
    max_accel_rps2: 8.0
  drive_motor:
    output: cwp_brake
    gearing: MK5I_R2
    wheel_diameter_in: 4.0
    slot0: { k_s: 0.14, k_v: 2.2, k_a: 0.23, k_p: 2.5 }
  steer_motor:
    output: ccwp_brake
    continuous_wrap: true
    slot0: { k_s: 0.215, k_v: 0.10583, k_p: 39.236, k_i: 0.0 }
  module:
    FrontLeft:  { drive_id: 11, steer_id: 21, cancoder_id: 31, magnet_offset:  0.042480 }
    FrontRight: { drive_id: 12, steer_id: 22, cancoder_id: 32, magnet_offset:  0.250244 }
    BackLeft:   { drive_id: 13, steer_id: 23, cancoder_id: 33, magnet_offset: -0.236572 }
    BackRight:  { drive_id: 14, steer_id: 24, cancoder_id: 34, magnet_offset: -0.448486 }

subsystem:
  feeder:
    motor:
      id: 42
      name: Feed Motor
      output: cwp_coast
      sensor_to_mechanism_ratio: 11.5425
      slot0: { k_s: 0.24257, k_v: 1.2853, k_a: 0.1092 }
      slot1: { k_p: 9.9692, k_d: 0.62293 }
    params:
      feed_velocity: 7.0
      back_off_rotations: 0.15

  shooter:
    motor:
      left_flywheel:
        id: 43
        name: LeftFlywheel
        output: ccwp_coast
        signal_profile: FLYWHEEL
        wheel_diameter_in: 4.0
        slot0: { k_s: 0.095535, k_v: 0.34733, k_a: 0.018088, k_p: 0.50197 }
      right_flywheel:
        id: 44
        name: RightFlywheel
        follow: left_flywheel
        alignment: opposed
      hood:
        id: 45
        name: Hood Motor
        output: cwp_brake
        signal_profile: POSITION_MM
        sensor_to_mechanism_ratio: 1.0
        slot0: { k_s: 0.425, k_v: 0.12, k_g: 0.025, k_p: 3.0 }
        motion_magic: { cruise_velocity: 8.0, acceleration: 16.0 }
        soft_limits: { forward: 1.3, reverse: 0.0 }
    params:
      hub_distances: [2.06, 2.20, 2.89, 3.57, 5.05]
      hub_speeds: [17.12, 17.61, 19.25, 20.76, 23.05]
      flywheel_tolerance: 1.0

  hopper:
    motor:
      left: &hopper_motor
        id: 46
        name: Hopper_Left
        output: ccwp_coast
        sensor_to_mechanism_ratio: 15.665
        slot0: { k_s: 0.25, k_v: 1.45 }
        motion_magic: { cruise_velocity: 6.38, acceleration: 12.77 }
      right:
        <<: *hopper_motor
        id: 47
        name: Hopper_Right
        output: cwp_coast
    canrange:
      left:  { id: 48, proximity_threshold_m: 0.12, proximity_hysteresis_m: 0.005 }
      right: { id: 49, proximity_threshold_m: 0.12, proximity_hysteresis_m: 0.005 }
"""


class TestDeepMerge(unittest.TestCase):
    def test_recursive_merge_and_immutability(self) -> None:
        base = {"a": {"x": 1, "y": 2}, "list": [1, 2], "keep": "ok"}
        overlay = {"a": {"y": 99, "z": 3}, "list": [9]}
        merged = deep_merge(base, overlay)
        self.assertEqual(merged["a"], {"x": 1, "y": 99, "z": 3})
        self.assertEqual(merged["list"], [9])
        self.assertEqual(merged["keep"], "ok")
        # Inputs must not be mutated.
        self.assertEqual(base["a"]["y"], 2)


class TestSwerveSpecs(unittest.TestCase):
    def test_swerve_chassis_spec_builds_configs_and_kwargs(self) -> None:
        chassis = SwerveChassisSpec(
            wheel_base_in=20.0,
            track_width_in=24.0,
            max_speed_mps=4.8,
            max_rotation_rad_s=2.0 * math.tau,
            drive_motor=TalonFXSpec(
                id=0,
                output="cwp_brake",
                gearing="MK5I_R2",
                wheel_diameter_in=4.0,
            ),
            steer_motor=TalonFXSpec(
                id=0,
                output="ccwp_brake",
                continuous_wrap=True,
            ),
            modules=(
                SwerveModuleSpec("FrontLeft", 11, 21, 31, magnet_offset=0.1),
                SwerveModuleSpec("FrontRight", 12, 22, 32, magnet_offset=-0.2),
                SwerveModuleSpec("BackLeft", 13, 23, 33, magnet_offset=0.3),
                SwerveModuleSpec("BackRight", 14, 24, 34, magnet_offset=-0.4),
            ),
            rotation_controller=RotationControllerSpec(
                k_p=0.6, max_velocity=4.0 * math.tau, max_accel=8.0 * math.tau
            ),
        )

        mod_cfgs = chassis.build_module_configs()
        self.assertEqual(len(mod_cfgs), 4)
        fl, fr, bl, br = mod_cfgs
        self.assertEqual(fl.drive_motor_id, 11)
        self.assertEqual(fl.steer_motor_id, 21)
        self.assertEqual(fl.cancoder_id, 31)
        self.assertAlmostEqual(fl.location.X(), 0.254, places=4)
        self.assertAlmostEqual(fl.location.Y(), 0.3048, places=4)
        self.assertAlmostEqual(br.location.X(), -0.254, places=4)
        self.assertAlmostEqual(br.location.Y(), -0.3048, places=4)
        self.assertAlmostEqual(fl.wheel_diameter, 0.1016, places=4)
        # Fresh config objects per module
        self.assertIsNot(fl.drive_motor_config, fr.drive_motor_config)
        self.assertIsNot(fl.cancoder_config, fr.cancoder_config)

        rot_cfg = chassis.build_rotation_controller()
        self.assertAlmostEqual(rot_cfg.kProfiledRotationP, 0.6)
        self.assertAlmostEqual(rot_cfg.kProfiledRotationMaxVelocity, 4.0 * math.tau)


class TestRobotConfigFromDict(unittest.TestCase):
    def test_single_inline_and_multi_named_devices(self) -> None:
        cfg = RobotConfig.from_dict(
            {
                "canbus": "canivore",
                "subsystem": {
                    "feeder": {
                        "motor": {
                            "id": 42,
                            "output": "cwp_coast",
                            "sensor_to_mechanism_ratio": 11.5,
                        },
                        "params": {"velocity": 7.0},
                    },
                    "shooter": {
                        "motor": {
                            "left": {"id": 43, "wheel_diameter_in": 4.0},
                            "right": {
                                "id": 44,
                                "follow": "left",
                                "alignment": "opposed",
                            },
                        },
                    },
                },
            }
        )

        feeder = cfg.subsystem("feeder")
        # Zero-arg accessor works for single-motor subsystem
        self.assertEqual(feeder.motor().id, 42)
        self.assertEqual(feeder.motor().canbus, "canivore")
        self.assertEqual(feeder.param("velocity"), 7.0)
        self.assertEqual(feeder.param("missing", 123), 123)

        shooter = cfg.subsystem("shooter")
        self.assertEqual(shooter.motor("left").id, 43)
        right = shooter.motor("right")
        self.assertEqual(right.id, 44)
        self.assertEqual(right.follower_of, 43)
        self.assertEqual(right.follower_alignment, "opposed")
        self.assertEqual(right.signal_profile, "FOLLOWER")

        # Zero-arg accessor raises clearly when multiple motors exist
        with self.assertRaisesRegex(ConfigError, "multiple motors"):
            shooter.motor()

    def test_validation_errors_report_yaml_path(self) -> None:
        with self.assertRaisesRegex(ConfigError, r"subsystem\.intake\.motor\.roller\.slot0.*k_x"):
            RobotConfig.from_dict(
                {
                    "subsystem": {
                        "intake": {
                            "motor": {
                                "roller": {
                                    "id": 40,
                                    "slot0": {"k_x": 1.0},
                                }
                            }
                        }
                    }
                }
            )

        with self.assertRaisesRegex(ConfigError, r"unknown leader motor 'ghost'"):
            RobotConfig.from_dict(
                {
                    "subsystem": {
                        "shooter": {
                            "motor": {
                                "right": {"id": 44, "follow": "ghost"}
                            }
                        }
                    }
                }
            )

        with self.assertRaisesRegex(ConfigError, r"unknown key\(s\): bogus"):
            RobotConfig.from_dict({"bogus": 1})

    def test_gearing_stages_list_supported(self) -> None:
        cfg = RobotConfig.from_dict(
            {
                "subsystem": {
                    "arm": {
                        "motor": {
                            "id": 50,
                            "gearing": [[12, 60], {"driving": 18, "driven": 36}],
                        }
                    }
                }
            }
        )
        self.assertAlmostEqual(
            cfg.subsystem("arm").motor().compute_sensor_to_mechanism_ratio(),
            10.0,
        )


@unittest.skipUnless(_HAS_YAML, "PyYAML not installed in this environment")
class TestRobotConfigYAML(unittest.TestCase):
    def test_full_2026_rebuilt_yaml_and_practice_overlay(self) -> None:
        overlay_yaml = """\
swerve:
  module:
    FrontLeft:
      magnet_offset: 0.123456
subsystem:
  shooter:
    motor:
      hood:
        slot0:
          k_p: 4.5
"""
        with tempfile.TemporaryDirectory() as tmp:
            deploy = Path(tmp)
            (deploy / "robot.yaml").write_text(_SAMPLE_2026_YAML, encoding="utf-8")
            (deploy / "practice.yaml").write_text(overlay_yaml, encoding="utf-8")

            base = RobotConfig.from_deploy("robot.yaml", deploy_dir=deploy)
            self.assertEqual(base.canbus, "rio")
            self.assertIsNotNone(base.driver)
            self.assertEqual(base.driver.port, 0)
            self.assertEqual(len(base.cameras), 2)
            self.assertEqual(base.camera("OV9281-AprilTag1").translation_in, (-7.875, 11.9375, 17.1875))

            assert base.swerve is not None
            self.assertEqual(len(base.swerve.modules), 4)
            self.assertAlmostEqual(base.swerve.modules[0].magnet_offset, 0.042480)
            self.assertAlmostEqual(base.swerve.max_rotation_rad_s, 2.0 * math.tau)

            # Feeder single inline motor
            feeder = base.subsystem("feeder")
            self.assertEqual(feeder.motor().id, 42)
            self.assertIsNotNone(feeder.motor().slot1)

            # Shooter follower + hood soft limits + params
            shooter = base.subsystem("shooter")
            self.assertEqual(shooter.motor("right_flywheel").follower_of, 43)
            self.assertEqual(shooter.motor("hood").soft_limits.forward, 1.3)
            self.assertEqual(len(shooter.param("hub_distances")), 5)

            # Hopper YAML anchor merge + singular canrange map
            hopper = base.subsystem("hopper")
            self.assertEqual(hopper.motor("left").output, "ccwp_coast")
            self.assertEqual(hopper.motor("right").output, "cwp_coast")
            self.assertEqual(hopper.motor("right").sensor_to_mechanism_ratio, 15.665)
            self.assertEqual(hopper.canrange("left").id, 48)
            self.assertEqual(hopper.canrange("right").proximity_threshold_m, 0.12)

            # Practice overlay deep-merges only overridden values
            practice = RobotConfig.from_deploy(
                "robot.yaml", overlay="practice.yaml", deploy_dir=deploy
            )
            assert practice.swerve is not None
            self.assertAlmostEqual(practice.swerve.modules[0].magnet_offset, 0.123456)
            self.assertEqual(practice.swerve.modules[0].drive_id, 11)
            self.assertAlmostEqual(
                practice.subsystem("shooter").motor("hood").slot0.k_p, 4.5
            )
            self.assertAlmostEqual(
                practice.subsystem("shooter").motor("hood").slot0.k_s, 0.425
            )

    def test_missing_file_raises_file_not_found(self) -> None:
        with self.assertRaises(FileNotFoundError):
            RobotConfig.from_yaml("/nonexistent/path/robot.yaml")


if __name__ == "__main__":
    unittest.main()
