"""Declarative configuration specs and object factories for FROGlib hardware.

Provides typed dataclasses (``TalonFXSpec``, ``CANcoderSpec``, ``CANrangeSpec``,
``GyroSpec``, ``CameraSpec``, ``XboxDriverSpec``, ``XboxTacticalSpec``) and
supporting sub-configuration specs (``PIDGains``, ``CurrentLimits``,
``MotionMagic``, ``SoftwareLimits``) with ``.build()`` factory methods.

Using declarative specs with ``.build()`` avoids creating dedicated ``FROG*`` and
``FROG*Config`` wrapper subclasses for every new hardware device while guaranteeing
fresh Phoenix 6 configuration instances, retry-checked application, and CAN bus
optimization.
"""

from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass, field
import math
from typing import Any, Optional, Sequence, Union

from phoenix6.canbus import CANBus
from phoenix6.configs.cancoder_configs import (
    CANcoderConfiguration,
    MagnetSensorConfigs,
)
from phoenix6.configs.config_groups import (
    CurrentLimitsConfigs,
    FeedbackConfigs,
    Slot0Configs,
    Slot1Configs,
    SoftwareLimitSwitchConfigs,
)
from phoenix6.configs.talon_fx_configs import (
    MotorOutputConfigs,
    TalonFXConfiguration,
)
from phoenix6.hardware.cancoder import CANcoder
from phoenix6.signals.spn_enums import (
    GravityTypeValue,
    InvertedValue,
    NeutralModeValue,
    SensorDirectionValue,
)
from wpimath.geometry import Rotation3d, Transform3d, Translation3d
from wpimath.system.plant import DCMotor
from wpimath.units import degreesToRadians, inchesToMeters

from froglib.ctre import FROGPigeonGyro, FROGTalonFX, apply_ctre_config
from froglib.sds import (
    MK4C_L3_GEARING,
    MK5I_R1_GEARING,
    MK5I_R2_GEARING,
    MK5I_R3_GEARING,
)
from froglib.utils import DriveTrain, GearStage

GEARING_PRESETS: dict[str, list[GearStage]] = {
    "MK4C_L3": MK4C_L3_GEARING,
    "MK5I_R1": MK5I_R1_GEARING,
    "MK5I_R2": MK5I_R2_GEARING,
    "MK5I_R3": MK5I_R3_GEARING,
}
"""dict[str, list[GearStage]]: Named SDS swerve gearing presets."""

_OUTPUT_PRESETS: dict[str, tuple[NeutralModeValue, InvertedValue]] = {
    "cwp_brake": (NeutralModeValue.BRAKE, InvertedValue.CLOCKWISE_POSITIVE),
    "ccwp_brake": (NeutralModeValue.BRAKE, InvertedValue.COUNTER_CLOCKWISE_POSITIVE),
    "cwp_coast": (NeutralModeValue.COAST, InvertedValue.CLOCKWISE_POSITIVE),
    "ccwp_coast": (NeutralModeValue.COAST, InvertedValue.COUNTER_CLOCKWISE_POSITIVE),
}


def _resolve_length_m(
    value_m: Optional[float],
    value_in: Optional[float],
    label: str,
) -> Optional[float]:
    """Resolves a mutually-exclusive meters/inches length pair into meters."""
    if value_m is not None and value_in is not None:
        raise ValueError(f"Specify either {label}_m or {label}_in, not both")
    if value_m is not None:
        return float(value_m)
    if value_in is not None:
        return float(inchesToMeters(value_in))
    return None


def _make_output_preset(output: Union[str, MotorOutputConfigs]) -> MotorOutputConfigs:
    """Resolves an output preset string or copies a ``MotorOutputConfigs`` instance."""
    if isinstance(output, MotorOutputConfigs):
        return deepcopy(output)
    if isinstance(output, str):
        key = output.strip().lower()
        if key in _OUTPUT_PRESETS:
            neutral, inverted = _OUTPUT_PRESETS[key]
            return (
                MotorOutputConfigs()
                .with_neutral_mode(neutral)
                .with_inverted(inverted)
            )
        valid = ", ".join(sorted(_OUTPUT_PRESETS))
        raise ValueError(f"Unknown motor output preset {output!r}. Valid presets: {valid}")
    raise TypeError(
        f"Expected str or MotorOutputConfigs for output, got {type(output).__name__}"
    )


def _resolve_signal_profile(
    profile: Union[str, FROGTalonFX.SignalProfile],
) -> FROGTalonFX.SignalProfile:
    """Resolves a signal profile name or enum member to ``FROGTalonFX.SignalProfile``."""
    if isinstance(profile, FROGTalonFX.SignalProfile):
        return profile
    if isinstance(profile, str):
        key = profile.strip().upper()
        if key in FROGTalonFX.SignalProfile.__members__:
            return FROGTalonFX.SignalProfile[key]
        valid = ", ".join(FROGTalonFX.SignalProfile.__members__)
        raise ValueError(
            f"Unknown signal_profile {profile!r}. Valid profiles: {valid}"
        )
    raise TypeError(
        f"Expected str or SignalProfile, got {type(profile).__name__}"
    )


def _resolve_gravity_type(
    gravity_type: Union[str, GravityTypeValue],
) -> GravityTypeValue:
    """Resolves a gravity type name or enum member to ``GravityTypeValue``."""
    if isinstance(gravity_type, GravityTypeValue):
        return gravity_type
    if isinstance(gravity_type, str):
        key = gravity_type.strip().upper()
        mapping = {
            "ELEVATOR_STATIC": GravityTypeValue.ELEVATOR_STATIC,
            "ARM_COSINE": GravityTypeValue.ARM_COSINE,
        }
        if key in mapping:
            return mapping[key]
        raise ValueError(
            f"Unknown gravity_type {gravity_type!r}. Valid values: elevator_static, arm_cosine"
        )
    raise TypeError(
        f"Expected str or GravityTypeValue, got {type(gravity_type).__name__}"
    )


def _resolve_sensor_direction(
    direction: Union[str, SensorDirectionValue],
) -> SensorDirectionValue:
    """Resolves a sensor direction string or enum to ``SensorDirectionValue``."""
    if isinstance(direction, SensorDirectionValue):
        return direction
    if isinstance(direction, str):
        key = direction.strip().lower()
        mapping = {
            "ccwp": SensorDirectionValue.COUNTER_CLOCKWISE_POSITIVE,
            "counter_clockwise_positive": SensorDirectionValue.COUNTER_CLOCKWISE_POSITIVE,
            "cwp": SensorDirectionValue.CLOCKWISE_POSITIVE,
            "clockwise_positive": SensorDirectionValue.CLOCKWISE_POSITIVE,
        }
        if key in mapping:
            return mapping[key]
        raise ValueError(
            f"Unknown sensor_direction {direction!r}. Valid values: ccwp, cwp, "
            "counter_clockwise_positive, clockwise_positive"
        )
    raise TypeError(
        f"Expected str or SensorDirectionValue, got {type(direction).__name__}"
    )


def _resolve_motor_alignment(alignment: Any) -> Any:
    """Resolves a follower alignment string or enum to ``MotorAlignmentValue``."""
    try:
        from phoenix6.signals import MotorAlignmentValue
    except ImportError:
        from phoenix6.signals.spn_enums import MotorAlignmentValue  # type: ignore

    if isinstance(alignment, MotorAlignmentValue):
        return alignment
    if isinstance(alignment, str):
        key = alignment.strip().lower()
        mapping = {
            "aligned": MotorAlignmentValue.ALIGNED,
            "opposed": MotorAlignmentValue.OPPOSED,
        }
        if key in mapping:
            return mapping[key]
        raise ValueError(
            f"Unknown follower_alignment {alignment!r}. Valid values: aligned, opposed"
        )
    raise TypeError(
        f"Expected str or MotorAlignmentValue, got {type(alignment).__name__}"
    )


def _import_motion_magic_configs() -> Any:
    """Imports ``MotionMagicConfigs`` across Phoenix 6 layout variants and test stubs."""
    try:
        from phoenix6.configs.config_groups import MotionMagicConfigs

        return MotionMagicConfigs
    except ImportError:
        from phoenix6.configs import MotionMagicConfigs  # type: ignore

        return MotionMagicConfigs


def _import_closed_loop_general_configs() -> Any:
    """Imports ``ClosedLoopGeneralConfigs`` across Phoenix 6 layout variants and stubs."""
    try:
        from phoenix6.configs.config_groups import ClosedLoopGeneralConfigs

        return ClosedLoopGeneralConfigs
    except ImportError:
        from phoenix6.configs import ClosedLoopGeneralConfigs  # type: ignore

        return ClosedLoopGeneralConfigs


def _import_canrange_types() -> tuple[Any, Any, Any]:
    """Imports ``CANrange``, ``CANrangeConfiguration``, and ``ProximityParamsConfigs``."""
    try:
        from phoenix6.hardware import CANrange
    except ImportError:
        from phoenix6.hardware.canrange import CANrange  # type: ignore

    try:
        from phoenix6.configs import CANrangeConfiguration, ProximityParamsConfigs
    except ImportError:
        from phoenix6.configs.canrange_configs import (  # type: ignore
            CANrangeConfiguration,
            ProximityParamsConfigs,
        )

    return CANrange, CANrangeConfiguration, ProximityParamsConfigs


@dataclass
class PIDGains:
    """Closed-loop PID and feedforward gains convertible to Phoenix 6 slot configs.

    Attributes:
        k_p: Proportional gain. Defaults to 0.0.
        k_i: Integral gain. Defaults to 0.0.
        k_d: Derivative gain. Defaults to 0.0.
        k_s: Static friction feedforward (Volts). Defaults to 0.0.
        k_v: Velocity feedforward. Defaults to 0.0.
        k_a: Acceleration feedforward. Defaults to 0.0.
        k_g: Gravity feedforward. Defaults to 0.0.
        gravity_type: Optional gravity compensation mode (``"elevator_static"``,
            ``"arm_cosine"``, or ``GravityTypeValue``). Defaults to None.
    """

    k_p: float = 0.0
    k_i: float = 0.0
    k_d: float = 0.0
    k_s: float = 0.0
    k_v: float = 0.0
    k_a: float = 0.0
    k_g: float = 0.0
    gravity_type: Optional[Union[str, GravityTypeValue]] = None

    def _populate_slot(self, slot_cfg: Any) -> Any:
        slot_cfg = (
            slot_cfg.with_k_p(self.k_p)
            .with_k_i(self.k_i)
            .with_k_d(self.k_d)
            .with_k_s(self.k_s)
            .with_k_v(self.k_v)
            .with_k_a(self.k_a)
            .with_k_g(self.k_g)
        )
        if self.gravity_type is not None:
            slot_cfg = slot_cfg.with_gravity_type(
                _resolve_gravity_type(self.gravity_type)
            )
        return slot_cfg

    def to_slot0(self) -> Slot0Configs:
        """Converts gains into a fresh Phoenix 6 ``Slot0Configs`` instance."""
        return self._populate_slot(Slot0Configs())

    def to_slot1(self) -> Slot1Configs:
        """Converts gains into a fresh Phoenix 6 ``Slot1Configs`` instance."""
        return self._populate_slot(Slot1Configs())


@dataclass
class CurrentLimits:
    """Supply and stator current limit configuration for a TalonFX motor.

    Defaults match FROG safe baselines (40 A supply / 60 A stator).

    Attributes:
        supply_limit: Supply current limit in Amperes, or None to disable. Defaults to 40.0.
        supply_enable: Whether supply current limiting is enabled. Defaults to True.
        stator_limit: Stator current limit in Amperes, or None to disable. Defaults to 60.0.
        stator_enable: Whether stator current limiting is enabled. Defaults to True.
    """

    supply_limit: Optional[float] = 40.0
    supply_enable: bool = True
    stator_limit: Optional[float] = 60.0
    stator_enable: bool = True

    def to_phoenix(self) -> CurrentLimitsConfigs:
        """Converts current limits into a ``CurrentLimitsConfigs`` instance."""
        cfg = CurrentLimitsConfigs()
        if self.supply_limit is None:
            cfg = cfg.with_supply_current_limit_enable(False)
        else:
            cfg = cfg.with_supply_current_limit(self.supply_limit).with_supply_current_limit_enable(
                self.supply_enable
            )

        if self.stator_limit is None:
            cfg = cfg.with_stator_current_limit_enable(False)
        else:
            cfg = cfg.with_stator_current_limit(self.stator_limit).with_stator_current_limit_enable(
                self.stator_enable
            )
        return cfg


@dataclass
class MotionMagic:
    """Motion Magic trapezoidal/jerk profile constraints for a TalonFX motor.

    Attributes:
        cruise_velocity: Target cruise velocity in mechanism units/sec. Defaults to 0.0.
        acceleration: Target acceleration in mechanism units/sec². Defaults to 0.0.
        jerk: Optional jerk limit in mechanism units/sec³ (0 disables). Defaults to 0.0.
    """

    cruise_velocity: float = 0.0
    acceleration: float = 0.0
    jerk: float = 0.0

    def to_phoenix(self) -> Any:
        """Converts constraints into a Phoenix 6 ``MotionMagicConfigs`` instance."""
        motion_magic_cls = _import_motion_magic_configs()
        cfg = (
            motion_magic_cls()
            .with_motion_magic_cruise_velocity(self.cruise_velocity)
            .with_motion_magic_acceleration(self.acceleration)
        )
        if hasattr(cfg, "with_motion_magic_jerk"):
            cfg = cfg.with_motion_magic_jerk(self.jerk)
        return cfg


@dataclass
class SoftwareLimits:
    """Forward and reverse software travel limits in mechanism units.

    Attributes:
        forward: Forward limit threshold, or None to disable. Defaults to None.
        reverse: Reverse limit threshold, or None to disable. Defaults to None.
    """

    forward: Optional[float] = None
    reverse: Optional[float] = None

    def to_phoenix(self) -> SoftwareLimitSwitchConfigs:
        """Converts thresholds into a ``SoftwareLimitSwitchConfigs`` instance."""
        cfg = SoftwareLimitSwitchConfigs()
        if self.forward is not None:
            cfg = cfg.with_forward_soft_limit_enable(True).with_forward_soft_limit_threshold(
                self.forward
            )
        else:
            cfg = cfg.with_forward_soft_limit_enable(False)

        if self.reverse is not None:
            cfg = cfg.with_reverse_soft_limit_enable(True).with_reverse_soft_limit_threshold(
                self.reverse
            )
        else:
            cfg = cfg.with_reverse_soft_limit_enable(False)
        return cfg


@dataclass
class TalonFXSpec:
    """Declarative specification and factory for a ``FROGTalonFX`` motor controller.

    Attributes:
        id: CAN ID assigned to the TalonFX.
        name: Descriptive motor name for telemetry and error logs. Defaults to ``""``.
        canbus: CAN bus name (e.g. ``"rio"`` or CANivore name). Defaults to ``"rio"``.
        output: Output preset (``"cwp_brake"``, ``"ccwp_brake"``, ``"cwp_coast"``,
            ``"ccwp_coast"``) or a ``MotorOutputConfigs`` instance. Defaults to ``"ccwp_coast"``.
        signal_profile: Telemetry frame rate profile name or ``FROGTalonFX.SignalProfile``.
            Defaults to ``"BASIC"``.
        sensor_to_mechanism_ratio: Explicit sensor-to-mechanism ratio. Mutually exclusive
            with ``gearing``, ``wheel_diameter_m``, and ``wheel_diameter_in``.
        gearing: Named SDS preset (``"MK4C_L3"``, ``"MK5I_R1"``, ``"MK5I_R2"``,
            ``"MK5I_R3"``) or a sequence of ``GearStage`` objects.
        wheel_diameter_m: Driven wheel/roller diameter in meters.
        wheel_diameter_in: Driven wheel/roller diameter in inches.
        current_limits: Supply and stator current limit settings.
        slot0: Optional Slot 0 PID/feedforward gains.
        slot1: Optional Slot 1 PID/feedforward gains.
        motion_magic: Optional Motion Magic profile constraints.
        soft_limits: Optional forward/reverse software travel limits.
        continuous_wrap: Enables continuous 0..1 rotation wraparound for closed-loop
            position control (e.g., swerve azimuth). Defaults to False.
        follower_of: Optional leader TalonFX CAN ID; when set, ``build()`` configures
            this motor as a Phoenix 6 ``Follower``.
        follower_alignment: Alignment relative to leader (``"aligned"`` or ``"opposed"``
            or ``MotorAlignmentValue``). Defaults to ``"aligned"``.
        motor_model: Optional WPILib ``DCMotor`` model for physics simulation.
    """

    id: int
    name: str = ""
    canbus: str = "rio"
    output: Union[str, MotorOutputConfigs] = "ccwp_coast"
    signal_profile: Union[str, FROGTalonFX.SignalProfile] = "BASIC"
    sensor_to_mechanism_ratio: Optional[float] = None
    gearing: Optional[Union[str, Sequence[GearStage]]] = None
    wheel_diameter_m: Optional[float] = None
    wheel_diameter_in: Optional[float] = None
    current_limits: CurrentLimits = field(default_factory=CurrentLimits)
    slot0: Optional[PIDGains] = None
    slot1: Optional[PIDGains] = None
    motion_magic: Optional[MotionMagic] = None
    soft_limits: Optional[SoftwareLimits] = None
    continuous_wrap: bool = False
    follower_of: Optional[int] = None
    follower_alignment: Any = "aligned"
    motor_model: Optional[DCMotor] = None

    def compute_sensor_to_mechanism_ratio(self) -> float:
        """Computes the effective ``sensor_to_mechanism_ratio`` from spec fields.

        Returns:
            float: Sensor-to-mechanism ratio to write into ``FeedbackConfigs``.

        Raises:
            ValueError: If both ``wheel_diameter_m`` and ``wheel_diameter_in`` are set,
                if ``sensor_to_mechanism_ratio`` is combined with gearing/wheel diameter,
                or if an unknown gearing preset name is given.
        """
        diameter_m = _resolve_length_m(
            self.wheel_diameter_m, self.wheel_diameter_in, "wheel_diameter"
        )

        has_mechanical = self.gearing is not None or diameter_m is not None
        if self.sensor_to_mechanism_ratio is not None and has_mechanical:
            raise ValueError(
                "Specify either sensor_to_mechanism_ratio or gearing/wheel_diameter, not both"
            )

        if self.sensor_to_mechanism_ratio is not None:
            return float(self.sensor_to_mechanism_ratio)

        if not has_mechanical:
            return 1.0

        if self.gearing is None:
            stages: list[GearStage] = []
        elif isinstance(self.gearing, str):
            key = self.gearing.strip().upper()
            if key not in GEARING_PRESETS:
                valid = ", ".join(sorted(GEARING_PRESETS))
                raise ValueError(
                    f"Unknown gearing preset {self.gearing!r}. Valid presets: {valid}"
                )
            stages = list(GEARING_PRESETS[key])
        else:
            stages = list(self.gearing)

        if diameter_m is not None:
            return DriveTrain(gear_stages=stages, wheel_diameter=diameter_m).system_reduction

        return float(math.prod(stage.get_reduction() for stage in stages)) if stages else 1.0

    def to_talon_config(self) -> TalonFXConfiguration:
        """Builds a fresh ``TalonFXConfiguration`` from this spec."""
        cfg = TalonFXConfiguration()
        cfg = cfg.with_motor_output(_make_output_preset(self.output))
        cfg = cfg.with_current_limits(self.current_limits.to_phoenix())
        cfg = cfg.with_feedback(
            FeedbackConfigs().with_sensor_to_mechanism_ratio(
                self.compute_sensor_to_mechanism_ratio()
            )
        )

        if self.slot0 is not None:
            cfg = cfg.with_slot0(self.slot0.to_slot0())
        if self.slot1 is not None:
            cfg = cfg.with_slot1(self.slot1.to_slot1())
        if self.motion_magic is not None:
            cfg = cfg.with_motion_magic(self.motion_magic.to_phoenix())
        if self.soft_limits is not None:
            cfg = cfg.with_software_limit_switch(self.soft_limits.to_phoenix())
        if self.continuous_wrap:
            closed_loop_cls = _import_closed_loop_general_configs()
            cfg = cfg.with_closed_loop_general(
                closed_loop_cls().with_continuous_wrap(True)
            )

        return cfg

    def as_follower(
        self,
        id: int,
        name: str = "",
        alignment: Any = "aligned",
        signal_profile: Union[str, FROGTalonFX.SignalProfile] = "FOLLOWER",
    ) -> TalonFXSpec:
        """Derives a follower ``TalonFXSpec`` referencing this motor as its leader.

        Inherits ``canbus``, ``output``, ``current_limits``, mechanical ratio settings
        (``sensor_to_mechanism_ratio``, ``gearing``, ``wheel_diameter_m``,
        ``wheel_diameter_in``), and ``motor_model`` while clearing closed-loop gain
        slots, Motion Magic, software limits, and continuous wrap.

        Args:
            id: CAN ID for the follower TalonFX.
            name: Descriptive name for the follower motor. Defaults to ``""``.
            alignment: Alignment relative to leader (``"aligned"`` or ``"opposed"``).
                Defaults to ``"aligned"``.
            signal_profile: Signal profile for the follower. Defaults to ``"FOLLOWER"``.

        Returns:
            TalonFXSpec: Configured follower specification.
        """
        return TalonFXSpec(
            id=id,
            name=name,
            canbus=self.canbus,
            output=deepcopy(self.output),
            signal_profile=signal_profile,
            sensor_to_mechanism_ratio=self.sensor_to_mechanism_ratio,
            gearing=deepcopy(self.gearing),
            wheel_diameter_m=self.wheel_diameter_m,
            wheel_diameter_in=self.wheel_diameter_in,
            current_limits=deepcopy(self.current_limits),
            follower_of=self.id,
            follower_alignment=alignment,
            motor_model=self.motor_model,
        )

    def build(self) -> FROGTalonFX:
        """Instantiates and configures a ``FROGTalonFX`` from this spec."""
        motor = FROGTalonFX(
            id=self.id,
            motor_config=self.to_talon_config(),
            canbus=self.canbus,
            motor_name=self.name,
            signal_profile=_resolve_signal_profile(self.signal_profile),
            motor_model=self.motor_model,
        )
        if self.follower_of is not None:
            from phoenix6.controls import Follower

            alignment = _resolve_motor_alignment(self.follower_alignment)
            motor.set_control(Follower(self.follower_of, alignment))
        return motor


@dataclass
class CANcoderSpec:
    """Declarative specification and factory for a Phoenix 6 ``CANcoder``.

    Attributes:
        id: CAN ID assigned to the CANcoder.
        canbus: CAN bus name. Defaults to ``"rio"``.
        magnet_offset: Magnet zero offset in rotations. Defaults to 0.0.
        discontinuity_point: Absolute sensor discontinuity point in rotations.
            Defaults to 0.5 (producing ``[-0.5, 0.5)``).
        sensor_direction: Sensor direction preset (``"ccwp"`` or ``"cwp"``) or
            ``SensorDirectionValue``. Defaults to ``"ccwp"``.
        update_frequency_hz: Update frequency in Hz applied to ``absolute_position``
            and ``position`` status signals alongside CAN bus optimization, or
            ``None`` to leave all signals at Phoenix 6's optimized default (4 Hz).
            Defaults to 100.0.
        name: Human-readable device label for error reporting. Defaults to ``""``.
    """

    id: int
    canbus: str = "rio"
    magnet_offset: float = 0.0
    discontinuity_point: float = 0.5
    sensor_direction: Union[str, SensorDirectionValue] = "ccwp"
    update_frequency_hz: Optional[float] = 100.0
    name: str = ""

    def to_cancoder_config(self) -> CANcoderConfiguration:
        """Builds a fresh ``CANcoderConfiguration`` from this spec."""
        return CANcoderConfiguration().with_magnet_sensor(
            MagnetSensorConfigs()
            .with_magnet_offset(self.magnet_offset)
            .with_absolute_sensor_discontinuity_point(self.discontinuity_point)
            .with_sensor_direction(_resolve_sensor_direction(self.sensor_direction))
        )

    def build(self) -> CANcoder:
        """Instantiates, configures, and optimizes a Phoenix 6 ``CANcoder``."""
        if self.update_frequency_hz is not None and self.update_frequency_hz <= 0:
            raise ValueError("update_frequency_hz must be greater than 0")
        sensor = CANcoder(self.id, CANBus(self.canbus))
        apply_ctre_config(
            sensor,
            self.to_cancoder_config(),
            name=self.name or f"CANcoder({self.id})",
            optimize_bus=True,
        )
        if self.update_frequency_hz is not None:
            sensor.get_absolute_position().set_update_frequency(self.update_frequency_hz)
            sensor.get_position().set_update_frequency(self.update_frequency_hz)
        return sensor


@dataclass
class CANrangeSpec:
    """Declarative specification and factory for a Phoenix 6 ``CANrange`` sensor.

    Eliminates the need for a dedicated ``FROGCANrange`` wrapper class by applying
    configuration with retries and optimizing CAN bus utilization directly.

    Attributes:
        id: CAN ID assigned to the CANrange.
        canbus: CAN bus name. Defaults to ``"rio"``.
        proximity_threshold_m: Detection threshold in meters. Defaults to 0.1.
        proximity_hysteresis_m: Detection hysteresis in meters. Defaults to 0.005.
        min_signal_strength: Optional minimum signal strength for proximity detection.
        update_frequency_hz: Update frequency in Hz applied to ``is_detected`` and
            ``distance`` status signals alongside CAN bus optimization, or ``None``
            to leave all signals at Phoenix 6's optimized default (4 Hz). Defaults to 50.0.
        name: Human-readable device label for error reporting. Defaults to ``""``.
    """

    id: int
    canbus: str = "rio"
    proximity_threshold_m: float = 0.1
    proximity_hysteresis_m: float = 0.005
    min_signal_strength: Optional[float] = None
    update_frequency_hz: Optional[float] = 50.0
    name: str = ""

    def to_canrange_config(self) -> Any:
        """Builds a fresh ``CANrangeConfiguration`` from this spec."""
        _, canrange_cfg_cls, prox_params_cls = _import_canrange_types()
        prox = (
            prox_params_cls()
            .with_proximity_threshold(self.proximity_threshold_m)
            .with_proximity_hysteresis(self.proximity_hysteresis_m)
        )
        if self.min_signal_strength is not None:
            prox = prox.with_min_signal_strength_for_valid_measurement(
                self.min_signal_strength
            )
        return canrange_cfg_cls().with_proximity_params(prox)

    def build(self) -> Any:
        """Instantiates, configures, and optimizes a Phoenix 6 ``CANrange``."""
        if self.update_frequency_hz is not None and self.update_frequency_hz <= 0:
            raise ValueError("update_frequency_hz must be greater than 0")
        canrange_cls, _, _ = _import_canrange_types()
        sensor = canrange_cls(self.id, CANBus(self.canbus))
        apply_ctre_config(
            sensor,
            self.to_canrange_config(),
            name=self.name or f"CANrange({self.id})",
            optimize_bus=True,
        )
        if self.update_frequency_hz is not None:
            sensor.get_is_detected().set_update_frequency(self.update_frequency_hz)
            sensor.get_distance().set_update_frequency(self.update_frequency_hz)
        return sensor


@dataclass
class GyroSpec:
    """Declarative specification and factory for a Pigeon 2.0 or NavX IMU.

    Attributes:
        gyro_type: IMU type (``"pigeon2"`` or ``"navx"``). Defaults to ``"pigeon2"``.
        id: CAN ID (used when ``gyro_type == "pigeon2"``). Defaults to 0.
        canbus: CAN bus name (used when ``gyro_type == "pigeon2"``). Defaults to ``"rio"``.
    """

    gyro_type: str = "pigeon2"
    id: int = 0
    canbus: str = "rio"

    def build(self) -> Any:
        """Instantiates either ``FROGPigeonGyro`` or ``FROGNavXGyro``."""
        key = self.gyro_type.strip().lower()
        if key == "pigeon2":
            return FROGPigeonGyro(self.id, canbus=self.canbus)
        if key == "navx":
            from froglib.navx import FROGNavXGyro

            return FROGNavXGyro()
        raise ValueError(
            f"Unknown gyro_type {self.gyro_type!r}. Valid types: pigeon2, navx"
        )


@dataclass
class CameraSpec:
    """Declarative specification and factory for a ``FROGCameraConfig``.

    Supports specifying translation in either meters or inches, and rotation in
    either radians or degrees, converting to WPILib SI units automatically.

    Attributes:
        name: PhotonVision camera name.
        translation_m: ``(x, y, z)`` offset in meters from robot center to camera.
        translation_in: ``(x, y, z)`` offset in inches from robot center to camera.
        rotation_rad: ``(roll, pitch, yaw)`` angles in radians.
        rotation_deg: ``(roll, pitch, yaw)`` angles in degrees.
    """

    name: str
    translation_m: Optional[tuple[float, float, float]] = None
    translation_in: Optional[tuple[float, float, float]] = None
    rotation_rad: Optional[tuple[float, float, float]] = None
    rotation_deg: Optional[tuple[float, float, float]] = None

    @staticmethod
    def _validate_vec3(values: Sequence[float], label: str) -> tuple[float, float, float]:
        if len(values) != 3:
            raise ValueError(f"{label} must have exactly 3 elements, got {len(values)}")
        return (float(values[0]), float(values[1]), float(values[2]))

    def to_transform3d(self) -> Transform3d:
        """Builds a WPILib ``Transform3d`` in meters and radians."""
        if self.translation_m is not None and self.translation_in is not None:
            raise ValueError("Specify either translation_m or translation_in, not both")
        if self.rotation_rad is not None and self.rotation_deg is not None:
            raise ValueError("Specify either rotation_rad or rotation_deg, not both")

        if self.translation_m is not None:
            tx, ty, tz = self._validate_vec3(self.translation_m, "translation_m")
        elif self.translation_in is not None:
            ix, iy, iz = self._validate_vec3(self.translation_in, "translation_in")
            tx, ty, tz = (
                inchesToMeters(ix),
                inchesToMeters(iy),
                inchesToMeters(iz),
            )
        else:
            tx, ty, tz = 0.0, 0.0, 0.0

        if self.rotation_rad is not None:
            rr, rp, ry = self._validate_vec3(self.rotation_rad, "rotation_rad")
        elif self.rotation_deg is not None:
            dr, dp, dy = self._validate_vec3(self.rotation_deg, "rotation_deg")
            rr, rp, ry = (
                degreesToRadians(dr),
                degreesToRadians(dp),
                degreesToRadians(dy),
            )
        else:
            rr, rp, ry = 0.0, 0.0, 0.0

        return Transform3d(Translation3d(tx, ty, tz), Rotation3d(rr, rp, ry))

    def build(self) -> Any:
        """Instantiates a ``FROGCameraConfig`` for PhotonVision pose estimation."""
        from froglib.vision import FROGCameraConfig

        return FROGCameraConfig(self.name, self.to_transform3d())


@dataclass
class XboxDriverSpec:
    """Declarative specification and factory for a ``FROGXboxDriver`` controller.

    Attributes:
        port: Driver Station USB port index. Defaults to 0.
        deadband: Joystick deadband threshold in ``[0, 1]``. Defaults to 0.15.
        debounce_period: POV button debounce duration in seconds. Defaults to 0.5.
        translation_slew: Translation slew rate limit (units/sec). Defaults to 2.0.
        rot_slew: Rotation slew rate limit (units/sec). Defaults to 2.0.
    """

    port: int = 0
    deadband: float = 0.15
    debounce_period: float = 0.5
    translation_slew: float = 2.0
    rot_slew: float = 2.0

    def build(self) -> Any:
        """Instantiates a configured ``FROGXboxDriver``."""
        from froglib.xbox import FROGXboxDriver

        return FROGXboxDriver(
            self.port,
            self.deadband,
            self.debounce_period,
            self.translation_slew,
            self.rot_slew,
        )


@dataclass
class XboxTacticalSpec:
    """Declarative specification and factory for a ``FROGXboxTactical`` controller.

    Attributes:
        port: Driver Station USB port index. Defaults to 1.
        deadband: Joystick deadband threshold in ``[0, 1]``. Defaults to 0.15.
    """

    port: int = 1
    deadband: float = 0.15

    def build(self) -> Any:
        """Instantiates a configured ``FROGXboxTactical``."""
        from froglib.xbox import FROGXboxTactical

        return FROGXboxTactical(self.port, self.deadband)


from froglib.swerve_specs import (  # noqa: E402, F401
    RotationControllerSpec,
    SwerveChassisSpec,
    SwerveModuleSpec,
)
