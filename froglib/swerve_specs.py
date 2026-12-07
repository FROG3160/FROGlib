"""Declarative swerve drivetrain specs and factories for FROGlib.

Provides ``RotationControllerSpec``, ``SwerveModuleSpec``, and
``SwerveChassisSpec`` for configuring ``SwerveChassis`` drivetrains from
Python or YAML while guaranteeing fresh Phoenix 6 config instances per module.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any, Optional

from wpimath.geometry import Translation2d
from wpimath.units import inchesToMeters

from froglib.factories import CANcoderSpec, GyroSpec, TalonFXSpec, _resolve_length_m

_CORNER_SIGNS: dict[str, tuple[float, float]] = {
    "frontleft": (0.5, 0.5),
    "front_left": (0.5, 0.5),
    "fl": (0.5, 0.5),
    "frontright": (0.5, -0.5),
    "front_right": (0.5, -0.5),
    "fr": (0.5, -0.5),
    "backleft": (-0.5, 0.5),
    "back_left": (-0.5, 0.5),
    "bl": (-0.5, 0.5),
    "backright": (-0.5, -0.5),
    "back_right": (-0.5, -0.5),
    "br": (-0.5, -0.5),
}


@dataclass
class RotationControllerSpec:
    """Declarative specification for ``SwerveChassis`` profiled rotation control.

    Attributes:
        k_p: Proportional gain. Defaults to 0.0.
        k_i: Integral gain. Defaults to 0.0.
        k_d: Derivative gain. Defaults to 0.0.
        max_velocity: Maximum angular velocity in rad/s. Defaults to 0.0.
        max_accel: Maximum angular acceleration in rad/s². Defaults to 0.0.
    """

    k_p: float = 0.0
    k_i: float = 0.0
    k_d: float = 0.0
    max_velocity: float = 0.0
    max_accel: float = 0.0

    def build(self) -> Any:
        """Instantiates a ``RotationControllerConfig``."""
        from froglib.swerve import RotationControllerConfig

        return RotationControllerConfig(
            self.k_p,
            self.k_i,
            self.k_d,
            self.max_velocity,
            self.max_accel,
        )


@dataclass
class SwerveModuleSpec:
    """Declarative specification and factory for a ``SwerveModuleConfig``.

    Supports inheriting shared ``drive_motor``, ``steer_motor``, and ``cancoder``
    templates from ``SwerveChassisSpec`` while specifying per-module CAN IDs,
    magnet offset, and optional location / wheel diameter overrides.
    """

    name: str
    drive_id: int
    steer_id: int
    cancoder_id: int
    magnet_offset: float = 0.0
    location_in: Optional[tuple[float, float]] = None
    location_m: Optional[tuple[float, float]] = None
    drive_motor: Optional[TalonFXSpec] = None
    steer_motor: Optional[TalonFXSpec] = None
    cancoder: Optional[CANcoderSpec] = None
    wheel_diameter_in: Optional[float] = None
    wheel_diameter_m: Optional[float] = None

    def to_translation2d(
        self, default_location: Optional[Translation2d] = None
    ) -> Translation2d:
        """Resolves this module's ``Translation2d`` location in meters."""
        if self.location_m is not None and self.location_in is not None:
            raise ValueError(
                f"Module {self.name!r}: specify either location_m or location_in, not both"
            )
        if self.location_m is not None:
            return Translation2d(float(self.location_m[0]), float(self.location_m[1]))
        if self.location_in is not None:
            return Translation2d(
                inchesToMeters(float(self.location_in[0])),
                inchesToMeters(float(self.location_in[1])),
            )
        if default_location is not None:
            return default_location
        raise ValueError(
            f"Module {self.name!r}: location_in/location_m is required when no "
            "chassis wheel_base/track_width default is available"
        )

    def resolve_wheel_diameter_m(
        self,
        default_wheel_diameter_m: Optional[float] = None,
        drive_template: Optional[TalonFXSpec] = None,
    ) -> float:
        """Resolves wheel diameter in meters from module, drive template, or chassis."""
        own = _resolve_length_m(
            self.wheel_diameter_m,
            self.wheel_diameter_in,
            f"Module {self.name!r}: wheel_diameter",
        )
        if own is not None:
            return own
        drive_spec = self.drive_motor or drive_template
        if drive_spec is not None:
            inherited = _resolve_length_m(
                drive_spec.wheel_diameter_m,
                drive_spec.wheel_diameter_in,
                "wheel_diameter",
            )
            if inherited is not None:
                return inherited
        if default_wheel_diameter_m is not None:
            return float(default_wheel_diameter_m)
        from froglib.sds import WHEEL_DIAMETER

        return float(WHEEL_DIAMETER)

    def build(
        self,
        *,
        default_drive: Optional[TalonFXSpec] = None,
        default_steer: Optional[TalonFXSpec] = None,
        default_cancoder: Optional[CANcoderSpec] = None,
        default_location: Optional[Translation2d] = None,
        default_wheel_diameter_m: Optional[float] = None,
    ) -> Any:
        """Instantiates a fresh ``SwerveModuleConfig`` for this module."""
        from froglib.swerve import SwerveModuleConfig

        drive_spec = self.drive_motor or default_drive
        steer_spec = self.steer_motor or default_steer
        if drive_spec is None:
            raise ValueError(f"Module {self.name!r}: missing drive_motor spec")
        if steer_spec is None:
            raise ValueError(f"Module {self.name!r}: missing steer_motor spec")

        cancoder_template = (
            self.cancoder or default_cancoder or CANcoderSpec(id=self.cancoder_id)
        )
        cancoder_spec = CANcoderSpec(
            id=self.cancoder_id,
            canbus=cancoder_template.canbus,
            magnet_offset=self.magnet_offset,
            discontinuity_point=cancoder_template.discontinuity_point,
            sensor_direction=cancoder_template.sensor_direction,
            update_frequency_hz=cancoder_template.update_frequency_hz,
            name=f"{self.name}CANcoder",
        )

        return SwerveModuleConfig(
            name=self.name,
            location=self.to_translation2d(default_location),
            drive_motor_id=self.drive_id,
            steer_motor_id=self.steer_id,
            cancoder_id=self.cancoder_id,
            drive_motor_config=drive_spec.to_talon_config(),
            steer_motor_config=steer_spec.to_talon_config(),
            cancoder_config=cancoder_spec.to_cancoder_config(),
            wheel_diameter=self.resolve_wheel_diameter_m(
                default_wheel_diameter_m=default_wheel_diameter_m,
                drive_template=default_drive,
            ),
        )


@dataclass
class SwerveChassisSpec:
    """Declarative specification and factory for a ``SwerveChassis`` drivetrain.

    Physical frame dimensions may be given in inches (``wheel_base_in``,
    ``track_width_in``, ``wheel_diameter_in``) or meters (``wheel_base_m``,
    ``track_width_m``, ``wheel_diameter_m``). Speeds are in WPILib SI units
    (``max_speed_mps`` in m/s, ``max_rotation_rad_s`` in rad/s).
    """

    modules: tuple[SwerveModuleSpec, ...] = ()
    drive_motor: Optional[TalonFXSpec] = None
    steer_motor: Optional[TalonFXSpec] = None
    cancoder: Optional[CANcoderSpec] = None
    gyro: GyroSpec = field(default_factory=GyroSpec)
    rotation_controller: RotationControllerSpec = field(
        default_factory=RotationControllerSpec
    )
    wheel_base_in: Optional[float] = None
    track_width_in: Optional[float] = None
    wheel_base_m: Optional[float] = None
    track_width_m: Optional[float] = None
    wheel_diameter_in: Optional[float] = None
    wheel_diameter_m: Optional[float] = None
    max_speed_mps: float = 4.5
    max_rotation_rad_s: float = 2.0 * math.tau
    canbus: str = "rio"
    parent_nt: str = "Drive"

    def resolve_wheel_base_m(self) -> Optional[float]:
        """Returns wheel base in meters, or ``None`` if not specified."""
        return _resolve_length_m(self.wheel_base_m, self.wheel_base_in, "wheel_base")

    def resolve_track_width_m(self) -> Optional[float]:
        """Returns track width in meters, or ``None`` if not specified."""
        return _resolve_length_m(self.track_width_m, self.track_width_in, "track_width")

    def resolve_wheel_diameter_m(self) -> Optional[float]:
        """Returns default wheel diameter in meters, or ``None`` if not specified."""
        return _resolve_length_m(
            self.wheel_diameter_m, self.wheel_diameter_in, "wheel_diameter"
        )

    def _default_module_location(self, module_name: str) -> Optional[Translation2d]:
        wheel_base = self.resolve_wheel_base_m()
        track_width = self.resolve_track_width_m()
        if wheel_base is None or track_width is None:
            return None
        key = module_name.strip().lower().replace(" ", "_")
        signs = _CORNER_SIGNS.get(key)
        if signs is None:
            return None
        return Translation2d(signs[0] * wheel_base, signs[1] * track_width)

    def build_module_configs(self) -> tuple[Any, ...]:
        """Builds a tuple of fresh ``SwerveModuleConfig`` instances for all modules."""
        if not self.modules:
            raise ValueError("SwerveChassisSpec requires at least one module")
        default_diameter = self.resolve_wheel_diameter_m()
        return tuple(
            mod.build(
                default_drive=self.drive_motor,
                default_steer=self.steer_motor,
                default_cancoder=self.cancoder,
                default_location=self._default_module_location(mod.name),
                default_wheel_diameter_m=default_diameter,
            )
            for mod in self.modules
        )

    def build_gyro(self) -> Any:
        """Builds the configured chassis gyro via ``GyroSpec.build()``."""
        return self.gyro.build()

    def build_rotation_controller(self) -> Any:
        """Builds the ``RotationControllerConfig`` for profiled heading control."""
        return self.rotation_controller.build()

    def to_chassis_kwargs(self) -> dict[str, Any]:
        """Builds keyword arguments ready to unpack into ``SwerveChassis.__init__``."""
        return {
            "swerve_module_configs": self.build_module_configs(),
            "gyro": self.build_gyro(),
            "rotation_contoller_config": self.build_rotation_controller(),
            "max_speed": self.max_speed_mps,
            "max_rotation_speed": self.max_rotation_rad_s,
            "parent_nt": self.parent_nt,
        }
