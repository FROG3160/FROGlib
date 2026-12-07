"""CTRE Phoenix 6 hardware abstraction and automated characterization for FROGlib.

Provides wrapper classes for CTRE Phoenix 6 devices (TalonFX, CANcoder, Pigeon 2.0)
with optimized CAN bus utilization via update frequency profiling. Also includes
comprehensive automated characterization tools (TalonFXCharacterizer, FROGSysIdHelper)
for empirical gain determination (kS, kV, kA) and pole-placement feedback synthesis (kP, kD).
"""

from dataclasses import dataclass, field
from enum import Enum, auto
import logging
import math
import time
from typing import Any, List, Optional, Tuple
import numpy as np
from ntcore import NetworkTableInstance
from phoenix6 import SignalLogger, unmanaged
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
)
from phoenix6.configs.talon_fx_configs import (
    FeedbackSensorSourceValue,
    MotorOutputConfigs,
    TalonFXConfiguration,
)
from phoenix6.controls import VoltageOut
from phoenix6.hardware.cancoder import CANcoder
from phoenix6.hardware.pigeon2 import Pigeon2
from phoenix6.hardware.talon_fx import TalonFX
from phoenix6.signals.spn_enums import (
    InvertedValue,
    NeutralModeValue,
    SensorDirectionValue,
)
from wpilib.simulation import DCMotorSim
from wpimath.system.plant import DCMotor, LinearSystemId
from wpimath.units import radiansToRotations, volts, seconds
from commands2 import FunctionalCommand, Subsystem
from commands2.sysid import SysIdRoutine

_logger = logging.getLogger(__name__)


def _is_status_ok(status: Any) -> bool:
    """Returns True when a Phoenix 6 StatusCode or integer stub indicates success."""
    if hasattr(status, "is_ok"):
        return bool(status.is_ok())
    return status == 0 or status is True


def apply_ctre_config(
    device: Any,
    config: Any,
    name: str = "",
    attempts: int = 5,
    optimize_bus: bool = False,
) -> Any:
    """Applies a Phoenix 6 configuration to a CTRE device with retries and error reporting.

    Works uniformly across any Phoenix 6 hardware device exposing
    ``configurator.apply(...)`` (e.g., ``TalonFX``, ``CANcoder``, ``CANrange``,
    ``Pigeon2``, ``CANdi``).

    Args:
        device: Phoenix 6 hardware device instance.
        config: Configuration object to apply (e.g., ``TalonFXConfiguration``).
        name: Human-readable device label used in error messages. Defaults to the
            device class name when empty.
        attempts: Maximum number of apply attempts before reporting failure.
            Must be greater than 0. Defaults to 5.
        optimize_bus: If True, calls ``device.optimize_bus_utilization()`` after
            applying configuration. Defaults to False.

    Returns:
        Any: The final ``StatusCode`` (or stub status) returned by ``configurator.apply``.

    Raises:
        ValueError: If ``attempts`` is less than or equal to 0.
    """
    if attempts <= 0:
        raise ValueError("attempts must be greater than 0")

    status: Any = None
    for _ in range(attempts):
        status = device.configurator.apply(config)
        if _is_status_ok(status):
            break

    if not _is_status_ok(status):
        label = name or device.__class__.__name__
        msg = f"[CTRE Config] {label}: failed after {attempts} attempts (status={status})"
        try:
            import wpilib

            if hasattr(wpilib, "reportError"):
                wpilib.reportError(msg, False)
            else:
                _logger.error(msg)
        except ImportError:
            _logger.error(msg)

    if optimize_bus and hasattr(device, "optimize_bus_utilization"):
        device.optimize_bus_utilization()

    return status


# ------------------------------------------------------------------------------
# Standard Motor & Sensor Configurations & Constants
# ------------------------------------------------------------------------------

MAX_FALCON_RPM: int = 6380
"""Maximum free speed RPM for Falcon 500 motor."""

MAX_KRAKEN_X60_RPM: int = 6000
"""Maximum free speed RPM for Kraken X60 motor."""

MOTOR_OUTPUT_CWP_BRAKE: MotorOutputConfigs = (
    MotorOutputConfigs()
    .with_neutral_mode(NeutralModeValue.BRAKE)
    .with_inverted(InvertedValue.CLOCKWISE_POSITIVE)
)
"""MotorOutputConfigs: Brake neutral mode and Clockwise Positive inversion."""

MOTOR_OUTPUT_CCWP_BRAKE: MotorOutputConfigs = (
    MotorOutputConfigs()
    .with_neutral_mode(NeutralModeValue.BRAKE)
    .with_inverted(InvertedValue.COUNTER_CLOCKWISE_POSITIVE)
)
"""MotorOutputConfigs: Brake neutral mode and Counter-Clockwise Positive inversion."""

MOTOR_OUTPUT_CWP_COAST: MotorOutputConfigs = (
    MotorOutputConfigs()
    .with_neutral_mode(NeutralModeValue.COAST)
    .with_inverted(InvertedValue.CLOCKWISE_POSITIVE)
)
"""MotorOutputConfigs: Coast neutral mode and Clockwise Positive inversion."""

MOTOR_OUTPUT_CCWP_COAST: MotorOutputConfigs = (
    MotorOutputConfigs()
    .with_neutral_mode(NeutralModeValue.COAST)
    .with_inverted(InvertedValue.COUNTER_CLOCKWISE_POSITIVE)
)
"""MotorOutputConfigs: Coast neutral mode and Counter-Clockwise Positive inversion."""

MAGNET_CONFIG_CONTWRAP_CCWP = (
    MagnetSensorConfigs()
    .with_absolute_sensor_discontinuity_point(0.5)
    .with_sensor_direction(SensorDirectionValue.COUNTER_CLOCKWISE_POSITIVE)
)
"""MagnetSensorConfigs: Discontinuity point at 0.5 with CCW positive direction."""

MAGNET_SENSOR_CCWP = MAGNET_CONFIG_CONTWRAP_CCWP
"""Backward compatibility alias for MAGNET_CONFIG_CONTWRAP_CCWP."""


def get_frog_talon_config() -> TalonFXConfiguration:
    """Returns a TalonFXConfiguration with FROG safe defaults (40A supply / 60A stator current limits)."""
    return TalonFXConfiguration().with_current_limits(
        CurrentLimitsConfigs()
        .with_supply_current_limit(40)
        .with_supply_current_limit_enable(True)
        .with_stator_current_limit(60)
        .with_stator_current_limit_enable(True)
    )


def get_frog_cancoder_config(steer_offset: float = 0.0) -> CANcoderConfiguration:
    """Returns a CANcoderConfiguration with FROG defaults and optional magnet offset."""
    return CANcoderConfiguration().with_magnet_sensor(
        MagnetSensorConfigs()
        .with_absolute_sensor_discontinuity_point(0.5)
        .with_magnet_offset(steer_offset)
        .with_sensor_direction(SensorDirectionValue.COUNTER_CLOCKWISE_POSITIVE)
    )


class FROGFeedbackConfig(FeedbackConfigs):
    """FROG subclass of FeedbackConfigs that allows parameter passing during instantiation.

    Args:
        remote_sensor_id: CAN ID of the remote sensor. Defaults to 0.
        sensor_source: Sensor source value from FeedbackSensorSourceValue. Defaults to
            FeedbackSensorSourceValue.ROTOR_SENSOR.
        rotor_to_sensor_ratio: Gear ratio between motor rotor and sensor. Defaults to 1.0.
        sensor_to_mechanism_ratio: Gear ratio between sensor and final mechanism. Defaults to 1.0.
    """

    def __init__(
        self,
        remote_sensor_id: int = 0,
        sensor_source: FeedbackSensorSourceValue = FeedbackSensorSourceValue.ROTOR_SENSOR,
        rotor_to_sensor_ratio: float = 1.0,
        sensor_to_mechanism_ratio: float = 1.0,
    ):
        super().__init__()
        self.feedback_remote_sensor_id = remote_sensor_id
        self.feedback_sensor_source = sensor_source
        self.rotor_to_sensor_ratio = rotor_to_sensor_ratio
        self.sensor_to_mechanism_ratio = sensor_to_mechanism_ratio


class FROGTalonFXConfig(TalonFXConfiguration):
    """FROG subclass of TalonFXConfiguration with inline gain and feedback initialization.

    Applies FROG safe default current limits (40A supply / 60A stator current limits).

    Args:
        feedback_config: Feedback configuration for the motor. Defaults to FROGFeedbackConfig().
        slot0gains: Slot 0 PID and feedforward gains. Defaults to Slot0Configs().
        slot1gains: Slot 1 PID and feedforward gains. Defaults to Slot1Configs().
    """

    def __init__(
        self,
        feedback_config: Optional[FeedbackConfigs] = None,
        slot0gains: Optional[Slot0Configs] = None,
        slot1gains: Optional[Slot1Configs] = None,
    ):
        super().__init__()
        frog_defaults = get_frog_talon_config()
        self.current_limits = frog_defaults.current_limits
        self.feedback = (
            feedback_config if feedback_config is not None else FROGFeedbackConfig()
        )
        self.slot0 = slot0gains if slot0gains is not None else Slot0Configs()
        self.slot1 = slot1gains if slot1gains is not None else Slot1Configs()


class FROGCANCoderConfig(CANcoderConfiguration):
    """CANcoderConfiguration subclass that applies FROG CCW and steer offset defaults.

    Args:
        steer_offset: Magnet offset in rotations to calibrate wheel zero heading. Defaults to 0.0.
    """

    def __init__(self, steer_offset: float = 0.0):
        super().__init__()
        self.with_magnet_sensor(
            MagnetSensorConfigs()
            .with_absolute_sensor_discontinuity_point(0.5)
            .with_magnet_offset(steer_offset)
            .with_sensor_direction(SensorDirectionValue.COUNTER_CLOCKWISE_POSITIVE)
        )


# ------------------------------------------------------------------------------
# Mathematical Utilities for Characterization
# ------------------------------------------------------------------------------


def linear_regression(x_data: List[float], y_data: List[float]) -> Tuple[float, float, float]:
    """Computes ordinary least squares linear regression: y = slope * x + intercept.

    Args:
        x_data: Independent variable samples (e.g., velocity in RPS).
        y_data: Dependent variable samples (e.g., effective voltage in Volts).

    Returns:
        Tuple of (slope, intercept, r_squared).
    """
    n = len(x_data)
    if n < 2:
        return 0.0, 0.0, 0.0

    x_mean = sum(x_data) / n
    y_mean = sum(y_data) / n

    ss_xx = sum((x - x_mean) ** 2 for x in x_data)
    ss_xy = sum((x - x_mean) * (y - y_mean) for x, y in zip(x_data, y_data))
    ss_yy = sum((y - y_mean) ** 2 for y in y_data)

    if ss_xx == 0.0:
        return 0.0, float(y_mean), 0.0

    slope = float(ss_xy / ss_xx)
    intercept = float(y_mean - slope * x_mean)

    ss_res = sum((y - (slope * x + intercept)) ** 2 for x, y in zip(x_data, y_data))
    r_squared = 1.0 - float(ss_res / ss_yy) if ss_yy > 0.0 else 1.0

    return slope, intercept, max(0.0, min(1.0, r_squared))


def calculate_feedback_gains(
    k_v: float,
    k_a: float,
    target_bandwidth_rad_s: float = 25.0,
    damping_ratio: float = 1.0,
) -> Tuple[float, float]:
    """Calculates recommended proportional (kP) and derivative (kD) feedback gains
    using second-order continuous pole placement for critically damped response.

    Matching G(s) = 1 / (k_a * s + k_v) with PD controller to s^2 + 2*zeta*omega_n*s + omega_n^2:
        k_p = k_a * omega_n^2
        k_d = 2 * zeta * omega_n * k_a - k_v

    Args:
        k_v: Velocity feedforward gain in Volts / RPS.
        k_a: Acceleration feedforward gain in Volts / (RPS/s).
        target_bandwidth_rad_s: Desired closed-loop natural frequency omega_n in rad/s (default 25.0).
        damping_ratio: Damping ratio zeta (default 1.0 for critical damping).

    Returns:
        Tuple of (k_p, k_d) in units compatible with Phoenix 6 Slot0Configs.
    """
    omega_n = max(0.1, target_bandwidth_rad_s)
    zeta = max(0.1, damping_ratio)
    k_a_safe = max(1e-4, k_a)

    k_p = k_a_safe * (omega_n**2)
    k_d = (2.0 * zeta * omega_n * k_a_safe) - k_v
    k_d = max(0.0, k_d)

    return float(k_p), float(k_d)


# ------------------------------------------------------------------------------
# Characterization Dataclasses
# ------------------------------------------------------------------------------


@dataclass
class CharacterizationConfig:
    """Configuration parameters for automated TalonFX characterization and gain calculation.

    Attributes:
        mechanism_name (str): Identifier name used for telemetry topics and reports.
        is_bounded (bool): Whether mechanism has physical travel limits (e.g., arms, elevators).
        min_test_pos (float): Minimum safe position in mechanism rotations.
        max_test_pos (float): Maximum safe position in mechanism rotations.
        safe_home_pos (float): Safe reset position returned to between test stages in mechanism rotations.
        soft_limit_buffer (float): Safety margin buffer from travel boundaries in rotations.
        max_voltage (float): Absolute voltage clamp during characterization in Volts.
        stator_current_limit_amps (float): Temporary stator current limit clamp in Amperes.
        step_timeout_s (float): Maximum duration before aborting an unresponsive test step in seconds.
        stall_detection_enabled (bool): Whether automatic stall abort protection is active.
        stall_current_threshold (float): Current threshold for stall detection in Amperes.
        stall_velocity_threshold (float): Velocity threshold below which stall timer accumulates in RPS.
        stall_duration_threshold_s (float): Duration of stall before triggering an emergency abort in seconds.
        ramp_rate_v_per_s (float): Voltage ramp rate for static friction breakaway test in Volts/sec.
        breakaway_threshold_rps (float): Velocity threshold to detect initial breakaway movement in RPS.
        kv_test_voltages (List[float]): Discrete voltage setpoints applied during steady-state velocity sweep.
        kv_settle_time_s (float): Settle time allowed at each voltage step before sampling velocity in seconds.
        ka_step_voltage (float): Voltage step applied during short acceleration pulse in Volts.
        ka_step_duration_s (float): Duration of acceleration voltage pulse in seconds.
        target_bandwidth_rad_s (float): Desired closed-loop bandwidth omega_n in rad/s.
        damping_ratio (float): Damping ratio zeta (1.0 = critically damped).
        auto_apply (bool): Whether to automatically apply computed gains to motor slot configuration.
        target_slot (int): Motor configuration slot to apply gains to (0 or 1).
        distance_per_rotation_meters (Optional[float]): Optional conversion factor for linear mechanisms.
    """

    mechanism_name: str = "TalonFX_Mechanism"

    # Mechanism Travel Constraints (for limited-travel systems like arms/elevators)
    is_bounded: bool = False
    min_test_pos: float = float("-inf")  # Minimum safe position in mechanism rotations
    max_test_pos: float = float("inf")  # Maximum safe position in mechanism rotations
    safe_home_pos: float = 0.0  # Safe reset position between test stages
    soft_limit_buffer: float = 0.1  # Margin from travel limits to avoid boundary trip

    # Safety Limits
    max_voltage: float = 10.0  # Maximum voltage allowed during testing (V)
    stator_current_limit_amps: float = 20.0  # Temporary stator current clamp during test (A)
    step_timeout_s: float = 2.5  # Maximum timeout per test step before auto-abort
    stall_detection_enabled: bool = True
    stall_current_threshold: float = 18.0  # Current threshold for stall detection (A)
    stall_velocity_threshold: float = 0.05  # Velocity threshold for stall detection (RPS)
    stall_duration_threshold_s: float = 0.15  # Duration of stall before triggering emergency abort

    # Test Parameters
    ramp_rate_v_per_s: float = 0.5  # Voltage ramp rate for kS breakaway test (V/s)
    breakaway_threshold_rps: float = 0.1  # Velocity threshold to register breakaway motion

    kv_test_voltages: List[float] = field(
        default_factory=lambda: [2.0, 4.0, 6.0, 8.0, 10.0]
    )
    kv_settle_time_s: float = 0.35  # Settling time for steady-state velocity measurement

    ka_step_voltage: float = 6.0  # Voltage step for acceleration/inertia test (V)
    ka_step_duration_s: float = 0.15  # Duration of acceleration pulse (short to limit travel)

    # Feedback Synthesis (Pole Placement)
    target_bandwidth_rad_s: float = 25.0  # Closed-loop natural frequency omega_n (rad/s)
    damping_ratio: float = 1.0  # Critical damping zeta = 1.0

    # Hot-Apply and Slot Configuration
    auto_apply: bool = False  # Whether to apply gains directly to Slot 0/1 on completion
    target_slot: int = 0  # Which slot to configure (0 or 1)
    distance_per_rotation_meters: Optional[float] = None  # Optional conversion for linear mechanisms


@dataclass
class TuningResult:
    """Structured results from automated TalonFX characterization.

    Attributes:
        mechanism_name (str): Identifier name of the characterized mechanism.
        k_s (float): Static friction feedforward gain in Volts.
        k_v (float): Velocity feedforward gain in Volts / RPS.
        k_a (float): Acceleration feedforward gain in Volts / (RPS/s).
        k_g (Optional[float]): Gravity feedforward gain in Volts (for arms/elevators).
        k_p (float): Proportional feedback gain in Volts / rotation (position) or Volts / RPS (velocity).
        k_d (float): Derivative feedback gain in Volts / RPS (position) or Volts / (RPS/s) (velocity).
        r_squared (float): Goodness-of-fit score for kV regression (0.0 to 1.0).
        gearing (float): Sensor-to-mechanism ratio applied during test.
        is_mechanism_units (bool): True if gains are scaled to mechanism output units.
        timestamp (float): Monotonic or epoch timestamp when results were computed.
    """

    mechanism_name: str
    k_s: float  # Volts
    k_v: float  # Volts / RPS
    k_a: float  # Volts / (RPS/s)
    k_g: Optional[float] = None  # Volts (gravity feedforward for arms/elevators)
    k_p: float = 0.0  # Volts / rotation (position) or Volts / RPS (velocity)
    k_d: float = 0.0  # Volts / RPS (position) or Volts / (RPS/s) (velocity)
    r_squared: float = 1.0  # Linearity score of kV regression fit (0.0 to 1.0)
    gearing: float = 1.0  # Sensor-to-mechanism ratio applied
    is_mechanism_units: bool = True
    timestamp: float = field(default_factory=time.time)

    def to_slot0_configs(self) -> Slot0Configs:
        """Exports the tuning results into a Phoenix 6 Slot0Configs object.

        Returns:
            Slot0Configs: Slot 0 configuration object populated with calculated gains.
        """
        configs = Slot0Configs()
        configs.k_s = self.k_s
        configs.k_v = self.k_v
        configs.k_a = self.k_a
        if self.k_g is not None:
            configs.k_g = self.k_g
        configs.k_p = self.k_p
        configs.k_d = self.k_d
        return configs

    def to_slot1_configs(self) -> Slot1Configs:
        """Exports the tuning results into a Phoenix 6 Slot1Configs object.

        Returns:
            Slot1Configs: Slot 1 configuration object populated with calculated gains.
        """
        configs = Slot1Configs()
        configs.k_s = self.k_s
        configs.k_v = self.k_v
        configs.k_a = self.k_a
        if self.k_g is not None:
            configs.k_g = self.k_g
        configs.k_p = self.k_p
        configs.k_d = self.k_d
        return configs

    def to_python_code(self) -> str:
        """Returns executable Python snippet to apply these gains in robot configuration.

        Returns:
            str: Generated Python function applying gains to a TalonFXConfiguration.
        """
        slot_name = "slot0"
        kg_line = f"    cfg.{slot_name}.k_g = {self.k_g:.4f}\n" if self.k_g is not None else ""
        return (
            f"# Generated gains for {self.mechanism_name} (R² = {self.r_squared:.4f})\n"
            f"def configure_gains(cfg: TalonFXConfiguration):\n"
            f"    cfg.{slot_name}.k_s = {self.k_s:.4f}\n"
            f"    cfg.{slot_name}.k_v = {self.k_v:.4f}\n"
            f"    cfg.{slot_name}.k_a = {self.k_a:.4f}\n"
            f"{kg_line}"
            f"    cfg.{slot_name}.k_p = {self.k_p:.4f}\n"
            f"    cfg.{slot_name}.k_d = {self.k_d:.4f}\n"
        )

    def format_report(self) -> str:
        """Returns a formatted multi-line summary of the characterization results.

        Returns:
            str: Multi-line human-readable summary report.
        """
        unit_str = "Mechanism" if self.is_mechanism_units else "Rotor"
        kg_str = f"kG (Gravity)   : {self.k_g:.4f} V\n" if self.k_g is not None else ""
        return (
            f"\n{'=' * 60}\n"
            f"  CHARACTERIZATION REPORT: {self.mechanism_name}\n"
            f"{'=' * 60}\n"
            f"Coordinate Frame: {unit_str} Units (Gearing = {self.gearing:.2f}:1)\n"
            f"R² Fit Score    : {self.r_squared:.4f} ({'Optimal' if self.r_squared >= 0.98 else 'Review Data'})\n"
            f"kS (Static)     : {self.k_s:.4f} V\n"
            f"kV (Velocity)   : {self.k_v:.4f} V / rps\n"
            f"kA (Accel)      : {self.k_a:.4f} V / (rps/s)\n"
            f"{kg_str}"
            f"Recommended kP  : {self.k_p:.4f} V / rotation\n"
            f"Recommended kD  : {self.k_d:.4f} V / rps\n"
            f"{'=' * 60}\n"
        )


# ------------------------------------------------------------------------------
# Autonomous Characterizer & SysId Helper
# ------------------------------------------------------------------------------


class TalonFXCharacterizer:
    """Automated testing routine for determining TalonFX firmware gains.

    Supports both continuous mechanisms (flywheels, swerve drive) and bounded
    mechanisms (elevators, arms, wrists). Automatically manages signal frequencies,
    temporary current limits, stall monitoring, and gear ratio validation.
    """

    class State(Enum):
        IDLE = auto()
        STARTUP = auto()
        KS_FORWARD = auto()
        RETURN_HOME_1 = auto()
        KS_REVERSE = auto()
        RETURN_HOME_2 = auto()
        KV_SWEEP = auto()
        RETURN_HOME_3 = auto()
        KA_STEP = auto()
        RETURN_HOME_4 = auto()
        COMPUTE_AND_FINISH = auto()
        ABORTED = auto()

    def __init__(self, motor: Any, config: Optional[CharacterizationConfig] = None):
        """Initializes the characterizer for a given motor and configuration.

        Args:
            motor: Motor instance to test (must support Phoenix 6 TalonFX methods).
            config: Characterization routine configuration. Defaults to default CharacterizationConfig.
        """
        self.motor = motor
        self.config = config or CharacterizationConfig()
        self.state = self.State.IDLE

        # State tracking
        self._state_start_time = 0.0
        self._current_voltage = 0.0
        self._ks_fwd = 0.0
        self._ks_rev = 0.0
        self._ks_break_vel = 0.0
        self._ks_break_accel = 0.0
        self._kv_samples_rps: List[float] = []
        self._kv_samples_volts: List[float] = []
        self._kv_index = 0
        self._ka_accel = 0.0
        self._ka_vel = 0.0
        self._abort_reason = ""
        self._result: Optional[TuningResult] = None

        self._original_stator_limit = 40.0
        self._stall_start_time: Optional[float] = None

        # NetworkTable publisher for telemetry
        nt_table = f"FROGLib/Tuning/{self.config.mechanism_name}"
        self._state_pub = NetworkTableInstance.getDefault().getStringTopic(f"{nt_table}/State").publish()
        self._volts_pub = NetworkTableInstance.getDefault().getFloatTopic(f"{nt_table}/AppliedVolts").publish()
        self._vel_pub = NetworkTableInstance.getDefault().getFloatTopic(f"{nt_table}/VelocityRPS").publish()

    def validate_gearing(self, measured_kv: float, motor_free_speed_rps: float = 100.0) -> Tuple[bool, str]:
        """Validates that measured kV matches expected theoretical gearing.

        Args:
            measured_kv: Empirical kV determined from linear regression in V/rps.
            motor_free_speed_rps: Manufacturer free-speed of the motor in RPS (default 100.0 for Falcon 500).

        Returns:
            Tuple of (is_valid, message).
        """
        gearing = self.get_active_gearing()
        theoretical_kv = (12.0 / motor_free_speed_rps) * gearing

        if theoretical_kv <= 0.0:
            return True, "No theoretical baseline available."

        discrepancy = abs(measured_kv - theoretical_kv) / theoretical_kv
        if discrepancy > 0.40:
            msg = (
                f"[WARNING] Measured kV ({measured_kv:.4f} V/rps) deviates by {discrepancy * 100:.1f}% "
                f"from theoretical expectation ({theoretical_kv:.4f} V/rps for {gearing:.2f}:1 reduction). "
                f"Verify that sensor_to_mechanism_ratio is configured correctly!"
            )
            return False, msg
        return True, f"Measured kV closely aligns with theoretical expectation ({theoretical_kv:.4f} V/rps)."

    def get_active_gearing(self) -> float:
        """Retrieves the effective gear reduction from the motor's feedback configuration.

        Returns:
            float: Active sensor-to-mechanism ratio (default 1.0 if unspecified).
        """
        try:
            gearing = self.motor.config.feedback.sensor_to_mechanism_ratio
            return gearing if gearing > 0.0 else 1.0
        except AttributeError:
            return 1.0

    def check_safety_guards(self) -> bool:
        """Evaluates active position boundaries, stall detection, and timeout safety guards.

        Returns:
            bool: True if safe to continue, False if an emergency abort was triggered.
        """
        current_pos = self.motor.get_position().value
        current_vel = abs(self.motor.get_velocity().value)
        stator_curr = abs(self.motor.get_stator_current().value)
        now = time.monotonic()

        # 1. Bounded Travel Protection
        if self.config.is_bounded:
            effective_min = self.config.min_test_pos + self.config.soft_limit_buffer
            effective_max = self.config.max_test_pos - self.config.soft_limit_buffer

            if self._current_voltage > 0.0 and current_pos >= effective_max:
                self.emergency_abort(f"Forward travel limit reached ({current_pos:.2f} >= {effective_max:.2f})")
                return False
            if self._current_voltage < 0.0 and current_pos <= effective_min:
                self.emergency_abort(f"Reverse travel limit reached ({current_pos:.2f} <= {effective_min:.2f})")
                return False

        # 2. Stall / Jam Detection
        if self.config.stall_detection_enabled:
            is_stalling = (
                stator_curr > self.config.stall_current_threshold
                and current_vel < self.config.stall_velocity_threshold
                and abs(self._current_voltage) > 1.0
            )

            if is_stalling:
                if self._stall_start_time is None:
                    self._stall_start_time = now
                elif now - self._stall_start_time >= self.config.stall_duration_threshold_s:
                    self.emergency_abort(
                        f"Motor stall detected! Stator current {stator_curr:.1f}A at velocity {current_vel:.2f} RPS"
                    )
                    return False
            else:
                self._stall_start_time = None

        # 3. Step Execution Timeout
        if now - self._state_start_time > self.config.step_timeout_s:
            self.emergency_abort(f"Test step {self.state.name} exceeded maximum timeout of {self.config.step_timeout_s}s")
            return False

        return True

    def emergency_abort(self, reason: str):
        """Immediately zeroes motor output and halts the testing sequence.

        Args:
            reason: Explanation of the condition that triggered the abort.
        """
        self._abort_reason = reason
        self.state = self.State.ABORTED
        self._set_voltage(0.0)
        self.teardown()
        print(f"\n[EMERGENCY ABORT] {self.config.mechanism_name}: {reason}\n")

    def setup(self):
        """Pre-flight setup: switches to 250Hz TUNING profile and clamps current limits."""
        if hasattr(self.motor, "apply_usage_mode"):
            tuning_prof = getattr(FROGTalonFX.SignalProfile, "TUNING", None)
            if tuning_prof is not None:
                self.motor.apply_usage_mode(tuning_prof)

        curr_config = CurrentLimitsConfigs()
        curr_config.stator_current_limit_enable = True
        curr_config.stator_current_limit = self.config.stator_current_limit_amps
        if hasattr(self.motor, "configurator"):
            self.motor.configurator.apply(curr_config)

        self._state_start_time = time.monotonic()
        self._current_voltage = 0.0
        self._kv_samples_rps.clear()
        self._kv_samples_volts.clear()
        self._kv_index = 0
        self._abort_reason = ""
        self._result = None
        self.state = self.State.KS_FORWARD

    def teardown(self):
        """Restores motor to safe zero output and default production profile."""
        self._set_voltage(0.0)

        if hasattr(self.motor, "apply_usage_mode"):
            basic_prof = getattr(FROGTalonFX.SignalProfile, "BASIC", None)
            if basic_prof is not None:
                self.motor.apply_usage_mode(basic_prof)

        curr_config = CurrentLimitsConfigs()
        curr_config.stator_current_limit_enable = True
        curr_config.stator_current_limit = self._original_stator_limit
        if hasattr(self.motor, "configurator"):
            self.motor.configurator.apply(curr_config)

    def _set_voltage(self, volts: float):
        clamped_volts = max(-self.config.max_voltage, min(self.config.max_voltage, volts))
        self._current_voltage = clamped_volts
        if hasattr(self.motor, "set_control"):
            self.motor.set_control(VoltageOut(clamped_volts))

        self._state_pub.set(self.state.name)
        self._volts_pub.set(clamped_volts)
        try:
            self._vel_pub.set(self.motor.get_velocity().value)
        except Exception:
            pass

    def periodic(self) -> bool:
        """Executes one tick of the characterization state machine.

        Returns:
            True if testing has finished (successfully or aborted), False if still running.
        """
        if self.state in (self.State.IDLE, self.State.COMPUTE_AND_FINISH, self.State.ABORTED):
            return True

        if not self.check_safety_guards():
            return True

        now = time.monotonic()
        dt = max(0.001, now - self._state_start_time)
        velocity = self.motor.get_velocity().value

        if self.state == self.State.KS_FORWARD:
            if velocity >= self.config.breakaway_threshold_rps and self._current_voltage > 0.0:
                self._ks_fwd = self._current_voltage
                self._ks_break_vel = abs(velocity)
                self._ks_break_accel = abs(getattr(self.motor.get_acceleration(), "value", 0.0))
                self._transition_to(self.State.RETURN_HOME_1)
            else:
                target_v = dt * self.config.ramp_rate_v_per_s
                self._set_voltage(target_v)
                if velocity >= self.config.breakaway_threshold_rps:
                    self._ks_fwd = self._current_voltage
                    self._ks_break_vel = abs(velocity)
                    self._ks_break_accel = abs(getattr(self.motor.get_acceleration(), "value", 0.0))
                    self._transition_to(self.State.RETURN_HOME_1)

        elif self.state == self.State.RETURN_HOME_1:
            if self._handle_return_home():
                self._transition_to(self.State.KS_REVERSE)

        elif self.state == self.State.KS_REVERSE:
            if velocity <= -self.config.breakaway_threshold_rps and self._current_voltage < 0.0:
                self._ks_rev = abs(self._current_voltage)
                self._ks_break_vel = 0.5 * (self._ks_break_vel + abs(velocity))
                self._ks_break_accel = 0.5 * (
                    self._ks_break_accel + abs(getattr(self.motor.get_acceleration(), "value", 0.0))
                )
                self._transition_to(self.State.RETURN_HOME_2)
            else:
                target_v = -(dt * self.config.ramp_rate_v_per_s)
                self._set_voltage(target_v)
                if velocity <= -self.config.breakaway_threshold_rps:
                    self._ks_rev = abs(self._current_voltage)
                    self._ks_break_vel = 0.5 * (self._ks_break_vel + abs(velocity))
                    self._ks_break_accel = 0.5 * (
                        self._ks_break_accel + abs(getattr(self.motor.get_acceleration(), "value", 0.0))
                    )
                    self._transition_to(self.State.RETURN_HOME_2)

        elif self.state == self.State.RETURN_HOME_2:
            if self._handle_return_home():
                self._kv_index = 0
                self._transition_to(self.State.KV_SWEEP)

        elif self.state == self.State.KV_SWEEP:
            if self._kv_index < len(self.config.kv_test_voltages):
                v_target = self.config.kv_test_voltages[self._kv_index]
                self._set_voltage(v_target)
                if dt >= self.config.kv_settle_time_s:
                    self._kv_samples_volts.append(v_target)
                    self._kv_samples_rps.append(velocity)
                    self._kv_index += 1
                    self._state_start_time = now
            else:
                self._transition_to(self.State.RETURN_HOME_3)

        elif self.state == self.State.RETURN_HOME_3:
            if self._handle_return_home():
                self._transition_to(self.State.KA_STEP)

        elif self.state == self.State.KA_STEP:
            self._set_voltage(self.config.ka_step_voltage)
            if dt >= self.config.ka_step_duration_s:
                accel = getattr(self.motor.get_acceleration(), "value", 0.0)
                if abs(accel) < 0.1 and dt > 0:
                    accel = velocity / dt
                    self._ka_vel = 0.5 * abs(velocity)
                else:
                    self._ka_vel = abs(velocity)
                self._ka_accel = abs(accel)
                self._set_voltage(0.0)
                self._transition_to(self.State.RETURN_HOME_4)

        elif self.state == self.State.RETURN_HOME_4:
            if self._handle_return_home():
                self._compute_results()
                self.teardown()
                self.state = self.State.COMPUTE_AND_FINISH
                return True

        return False

    def _transition_to(self, new_state: State):
        self._set_voltage(0.0)
        self.state = new_state
        self._state_start_time = time.monotonic()
        self._stall_start_time = None

    def _handle_return_home(self) -> bool:
        if not self.config.is_bounded:
            self._set_voltage(0.0)
            return abs(self.motor.get_velocity().value) < 0.05

        current_pos = self.motor.get_position().value
        pos_error = self.config.safe_home_pos - current_pos

        if abs(pos_error) < 0.1:
            self._set_voltage(0.0)
            return abs(self.motor.get_velocity().value) < 0.05

        return_voltage = math.copysign(min(2.0, max(0.5, abs(pos_error) * 2.0)), pos_error)
        self._set_voltage(return_voltage)
        return False

    def _compute_results(self):
        raw_ks = (self._ks_fwd + self._ks_rev) / 2.0 if (self._ks_fwd > 0 and self._ks_rev > 0) else self._ks_fwd
        k_v, _, r_squared = linear_regression(self._kv_samples_rps, self._kv_samples_volts)

        # Compensate breakaway voltage for back-EMF and rotor inertia at the detection threshold
        k_s = max(0.0, raw_ks - (k_v * self._ks_break_vel))
        accel_volts = max(0.0, self.config.ka_step_voltage - k_s - (k_v * self._ka_vel))
        k_a = accel_volts / max(0.1, self._ka_accel) if self._ka_accel > 0 and accel_volts > 0 else 0.005

        if self._ks_break_accel > 0.0 and raw_ks > 0.0:
            k_s = max(0.0, raw_ks - (k_v * self._ks_break_vel) - (k_a * self._ks_break_accel))
            accel_volts = max(0.0, self.config.ka_step_voltage - k_s - (k_v * self._ka_vel))
            if self._ka_accel > 0 and accel_volts > 0:
                k_a = accel_volts / max(0.1, self._ka_accel)

        k_p, k_d = calculate_feedback_gains(
            k_v,
            k_a,
            target_bandwidth_rad_s=self.config.target_bandwidth_rad_s,
            damping_ratio=self.config.damping_ratio,
        )

        gearing = self.get_active_gearing()

        self._result = TuningResult(
            mechanism_name=self.config.mechanism_name,
            k_s=float(k_s),
            k_v=float(k_v),
            k_a=float(k_a),
            k_p=float(k_p),
            k_d=float(k_d),
            r_squared=float(r_squared),
            gearing=float(gearing),
            is_mechanism_units=True,
        )

        is_valid, validation_msg = self.validate_gearing(k_v)
        print(self._result.format_report())
        if not is_valid:
            print(validation_msg)

        if self.config.auto_apply and hasattr(self.motor, "configurator"):
            slot_config = (
                self._result.to_slot1_configs()
                if self.config.target_slot == 1
                else self._result.to_slot0_configs()
            )
            self.motor.configurator.apply(slot_config)
            print(
                f"[HOT APPLY] Successfully applied gains to Slot {self.config.target_slot} on {self.config.mechanism_name}."
            )

    def get_result(self) -> Optional[TuningResult]:
        """Retrieves the characterization result once testing has concluded.

        Returns:
            Optional[TuningResult]: TuningResult if testing completed, None otherwise.
        """
        return self._result

    def create_characterization_command(self) -> FunctionalCommand:
        """Creates a runnable WPILib Command that executes the characterization routine.

        Returns:
            FunctionalCommand: A WPILib command running setup(), periodic(), and teardown().
        """
        return FunctionalCommand(
            onInit=self.setup,
            onExecute=lambda: self.periodic(),
            onEnd=lambda interrupted: self.teardown() if interrupted else None,
            isFinished=lambda: self.state in (self.State.COMPUTE_AND_FINISH, self.State.ABORTED),
        )


class FROGSysIdHelper:
    """Helper class integrating WPILib's SysIdRoutine with CTRE Phoenix 6 SignalLogger.

    Manages automated switching of signal update frequencies to 250Hz TUNING profile
    during SysId routines, records routine states into CTRE hoot log files, and
    safely restores production 20Hz/50Hz signal profiles upon command completion.
    """

    def __init__(
        self,
        motor: Any,
        mechanism_name: str = "Mechanism",
        ramp_rate_v_per_s: float = 1.0,
        step_voltage: float = 7.0,
        timeout_s: float = 10.0,
        is_bounded: bool = False,
        min_pos: float = float("-inf"),
        max_pos: float = float("inf"),
        subsystem: Optional[Subsystem] = None,
    ):
        """Initializes a FROGSysIdHelper instance.

        Args:
            motor: TalonFX motor instance.
            mechanism_name (str, optional): Mechanism name used for SignalLogger logging. Defaults to "Mechanism".
            ramp_rate_v_per_s (float, optional): Ramp rate in Volts/sec for quasistatic tests. Defaults to 1.0.
            step_voltage (float, optional): Step voltage in Volts for dynamic tests. Defaults to 7.0.
            timeout_s (float, optional): Maximum timeout in seconds per SysId routine test. Defaults to 10.0.
            is_bounded (bool, optional): Whether the mechanism has travel limits. Defaults to False.
            min_pos (float, optional): Minimum safe position in mechanism rotations. Defaults to -inf.
            max_pos (float, optional): Maximum safe position in mechanism rotations. Defaults to inf.
            subsystem (Subsystem, optional): Subsystem associated with the SysId routine.
                Defaults to a standalone ``Subsystem()`` if omitted.
        """
        self.motor = motor
        self.mechanism_name = mechanism_name
        self.is_bounded = is_bounded
        self.min_pos = min_pos
        self.max_pos = max_pos
        self._subsystem = subsystem if subsystem is not None else Subsystem()

        routine_config = SysIdRoutine.Config(
            rampRate=float(ramp_rate_v_per_s),
            stepVoltage=volts(step_voltage),
            timeout=seconds(timeout_s),
            recordState=self._record_state,
        )

        mechanism = SysIdRoutine.Mechanism(
            drive=self._drive_voltage,
            log=lambda _log: None,
            subsystem=self._subsystem,
            name=self.mechanism_name,
        )

        self._routine = SysIdRoutine(routine_config, mechanism)

    def _drive_voltage(self, voltage_val: float):
        current_pos = self.motor.get_position().value
        if self.is_bounded:
            if (voltage_val > 0.0 and current_pos >= self.max_pos) or (
                voltage_val < 0.0 and current_pos <= self.min_pos
            ):
                self.motor.set_control(VoltageOut(0.0))
                return
        self.motor.set_control(VoltageOut(voltage_val))

    def _record_state(self, state: Any):
        if SignalLogger is not None:
            SignalLogger.write_string(f"SysIdRoutine_State_{self.mechanism_name}", str(state))

    def quasistatic_forward(self) -> Any:
        """Returns a WPILib Command executing the forward quasistatic SysId test.

        Returns:
            Command: Runnable SysId command with automatic frequency scaling and logging.
        """
        if self._routine is None:
            return None
        return self._wrap_sysid_command(self._routine.quasistatic(SysIdRoutine.Direction.kForward))

    def quasistatic_reverse(self) -> Any:
        """Returns a WPILib Command executing the reverse quasistatic SysId test.

        Returns:
            Command: Runnable SysId command with automatic frequency scaling and logging.
        """
        if self._routine is None:
            return None
        return self._wrap_sysid_command(self._routine.quasistatic(SysIdRoutine.Direction.kReverse))

    def dynamic_forward(self) -> Any:
        """Returns a WPILib Command executing the forward dynamic SysId test.

        Returns:
            Command: Runnable SysId command with automatic frequency scaling and logging.
        """
        if self._routine is None:
            return None
        return self._wrap_sysid_command(self._routine.dynamic(SysIdRoutine.Direction.kForward))

    def dynamic_reverse(self) -> Any:
        """Returns a WPILib Command executing the reverse dynamic SysId test.

        Returns:
            Command: Runnable SysId command with automatic frequency scaling and logging.
        """
        if self._routine is None:
            return None
        return self._wrap_sysid_command(self._routine.dynamic(SysIdRoutine.Direction.kReverse))

    def _wrap_sysid_command(self, cmd: Any) -> FunctionalCommand:
        return FunctionalCommand(
            onInit=lambda: self._on_start(),
            onExecute=cmd.execute,
            onEnd=lambda interrupted: self._on_end(interrupted, cmd),
            isFinished=cmd.isFinished,
        )

    def _on_start(self):
        if hasattr(self.motor, "apply_usage_mode"):
            prof = getattr(FROGTalonFX.SignalProfile, "TUNING", None)
            if prof is not None:
                self.motor.apply_usage_mode(prof)
        if SignalLogger is not None:
            SignalLogger.start()

    def _on_end(self, interrupted: bool, cmd: Any):
        if hasattr(cmd, "end"):
            cmd.end(interrupted)
        if hasattr(self.motor, "set_control"):
            self.motor.set_control(VoltageOut(0.0))
        if hasattr(self.motor, "apply_usage_mode"):
            prof = getattr(FROGTalonFX.SignalProfile, "BASIC", None)
            if prof is not None:
                self.motor.apply_usage_mode(prof)
        if SignalLogger is not None:
            SignalLogger.stop()


# ------------------------------------------------------------------------------
# FROGTalonFX Hardware Abstraction
# ------------------------------------------------------------------------------


class FROGTalonFX(TalonFX):
    """Custom TalonFX hardware abstraction with CAN bus frequency optimization and characterization."""

    class SignalProfile(Enum):
        """Frame-aligned frequency profiles for Phoenix 6.

        Each profile tuple defines: `(primary_hz, secondary_hz, health_hz)`.
        - Primary frame: Motion signals (Position, Velocity, Acceleration).
        - Secondary frame: Electrical signals (Motor Voltage, Stator Current, Supply Voltage).
        - Health frame: Diagnostics (Device Temp, Fault Field).

        Note:
            Semantic role names intentionally share frequency tuples as Python ``Enum``
            aliases (e.g., ``SWERVE_AZIMUTH``/``FLYWHEEL``/``POSITION_MM`` share
            ``(50, 20, 4)``, and ``FOLLOWER``/``BASIC`` share ``(20, 20, 4)``) so
            callers can express mechanism intent and tune profiles independently later.
        """

        SWERVE_DRIVE = (50, 50, 4)
        SWERVE_AZIMUTH = (50, 20, 4)
        FLYWHEEL = (50, 20, 4)
        POSITION_MM = (50, 20, 4)
        FOLLOWER = (20, 20, 4)
        BASIC = (20, 20, 4)

        # --- TUNING MODE ---
        TUNING = (250, 100, 4)
        DISABLED = (4, 4, 4)

    def __init__(
        self,
        id: int,
        motor_config: Optional[TalonFXConfiguration] = None,
        canbus: str = "rio",
        motor_name: str = "",
        signal_profile: SignalProfile = SignalProfile.BASIC,
        motor_model: Optional[DCMotor] = None,
    ):
        """Initializes a FROGTalonFX instance with applied configuration and signal profiling.

        Args:
            id: CAN ID assigned to the TalonFX.
            motor_config: TalonFXConfiguration to apply. Defaults to get_frog_talon_config().
            canbus: CAN bus identifier string (e.g. "rio" or CANivore name). Defaults to "rio".
            motor_name: Descriptive name for telemetry and diagnostics. Defaults to "".
            signal_profile: Preconfigured update frequency profile. Defaults to SignalProfile.BASIC.
            motor_model: Optional DCMotor model for physics simulation. Defaults to None.
        """
        super().__init__(device_id=id, canbus=CANBus(canbus))
        self.motor_name = motor_name if motor_name else f"TalonFX({id})"
        self.config = (
            motor_config if motor_config is not None else get_frog_talon_config()
        )
        self.motor_model = motor_model
        apply_ctre_config(self, self.config, name=self.motor_name, optimize_bus=False)
        self.apply_usage_mode(signal_profile)

    def apply_usage_mode(self, signal_profile: SignalProfile):
        """Sets CAN status frame update frequencies according to the chosen signal profile.

        Args:
            signal_profile: SignalProfile enum member specifying primary, secondary, and health rates.
        """
        primary, secondary, health = signal_profile.value

        # Primary Frame: Motion data
        self.get_position().set_update_frequency(primary)
        self.get_velocity().set_update_frequency(primary)
        self.get_acceleration().set_update_frequency(primary)

        # Secondary Frame: Power data
        self.get_motor_voltage().set_update_frequency(secondary)
        self.get_stator_current().set_update_frequency(secondary)
        self.get_supply_voltage().set_update_frequency(secondary)

        # Health Frame: Thermal/Fault data
        self.get_device_temp().set_update_frequency(health)
        self.get_fault_field().set_update_frequency(health)

        self.optimize_bus_utilization()

    def getMotorVoltage(self) -> float:
        """Retrieves the applied motor output voltage.

        Returns:
            float: Output voltage in Volts.
        """
        return self.get_motor_voltage().value

    def is_stalled(
        self, current_threshold: float = 40.0, velocity_threshold: float = 0.1
    ) -> bool:
        """Returns True if the motor is likely stalled based on current and rotor velocity.

        Args:
            current_threshold: Stator current threshold in Amperes. Defaults to 40.0.
            velocity_threshold: Rotor velocity threshold in RPS. Defaults to 0.1.

        Returns:
            bool: True if stator current exceeds threshold and rotor speed is below threshold.
        """
        stator_current = self.get_stator_current().value
        velocity = abs(self.get_rotor_velocity().value)
        return stator_current > current_threshold and velocity < velocity_threshold

    def get_characterizer(
        self, config: Optional[CharacterizationConfig] = None
    ) -> TalonFXCharacterizer:
        """Creates an autonomous TalonFXCharacterizer instance for this motor.

        Args:
            config: Optional CharacterizationConfig. Defaults to None (uses defaults).

        Returns:
            TalonFXCharacterizer: Configured characterizer instance.
        """
        return TalonFXCharacterizer(self, config)

    def create_characterization_command(
        self, config: Optional[CharacterizationConfig] = None
    ) -> Any:
        """Creates a runnable WPILib Command that executes autonomous characterization on this motor.

        Args:
            config: Optional CharacterizationConfig. Defaults to None.

        Returns:
            Command: WPILib Command executing characterization setup, execution, and teardown.
        """
        characterizer = self.get_characterizer(config)
        return characterizer.create_characterization_command()

    def get_sysid_helper(
        self,
        mechanism_name: str = "Mechanism",
        ramp_rate_v_per_s: float = 1.0,
        step_voltage: float = 7.0,
        timeout_s: float = 10.0,
        is_bounded: bool = False,
        min_pos: float = float("-inf"),
        max_pos: float = float("inf"),
    ) -> FROGSysIdHelper:
        """Creates a FROGSysIdHelper instance wrapping WPILib SysIdRoutine and SignalLogger.

        Args:
            mechanism_name: Descriptive name for logging. Defaults to "Mechanism".
            ramp_rate_v_per_s: Voltage ramp rate for quasistatic test in V/s. Defaults to 1.0.
            step_voltage: Voltage step for dynamic test in Volts. Defaults to 7.0.
            timeout_s: Maximum test timeout in seconds. Defaults to 10.0.
            is_bounded: Whether the mechanism has travel limits. Defaults to False.
            min_pos: Minimum safe position in mechanism rotations. Defaults to -inf.
            max_pos: Maximum safe position in mechanism rotations. Defaults to inf.

        Returns:
            FROGSysIdHelper: Helper configured with SysIdRoutine and SignalLogger.
        """
        return FROGSysIdHelper(
            motor=self,
            mechanism_name=mechanism_name,
            ramp_rate_v_per_s=ramp_rate_v_per_s,
            step_voltage=step_voltage,
            timeout_s=timeout_s,
            is_bounded=is_bounded,
            min_pos=min_pos,
            max_pos=max_pos,
        )

    def simulation_init(
        self,
        moi: float,
        motor_model: Optional[DCMotor] = None,
        gearing: Optional[float] = None,
        measurement_std_devs: Optional[list[float]] = None,
    ):
        """Initialize physics-based simulation for this motor.

        Args:
            moi: Moment of inertia in kg*m^2.
            motor_model: DCMotor gearbox model (e.g. DCMotor.falcon500(1)). Defaults to None.
            gearing: Sensor-to-mechanism gear ratio. Defaults to None (reads motor config).
            measurement_std_devs: Standard deviations of sensor measurement noise [pos, vel].
        """
        if motor_model is None:
            motor_model = self.motor_model or DCMotor.falcon500(1)

        if gearing is None:
            gearing = self.config.feedback.sensor_to_mechanism_ratio

        self._sim_gearing = gearing
        plant = LinearSystemId.DCMotorSystem(motor_model, moi, self._sim_gearing)

        if measurement_std_devs is None:
            measurement_std_devs = [0.0, 0.0]

        devs = np.array(measurement_std_devs)
        self.physim = DCMotorSim(plant, motor_model, devs)
        self.physim.setState(0.0, 0.0)

    def simulation_update(
        self,
        dt: float,
        battery_v: float,
        coupled_motors: Optional[list["FROGTalonFX"]] = None,
        max_velocity_rps: Optional[float] = None,
        velocity_sign_multiplier: int = 1,
    ):
        """Update simulation for this motor and optionally coupled motors.

        Args:
            dt: Time step duration in seconds.
            battery_v: Simulated battery bus voltage in Volts.
            coupled_motors: Optional list of mechanically coupled follower motors.
            max_velocity_rps: Free speed ceiling in RPS for simple kinematic fallback simulation.
            velocity_sign_multiplier: Inversion multiplier (+1 or -1) for velocity sign.
        """
        if hasattr(self, "physim"):
            unmanaged.feed_enable(0.100)
            self.sim_state.set_supply_voltage(battery_v)
            applied_v = self.sim_state.motor_voltage
            self.physim.setInputVoltage(applied_v)
            self.physim.update(dt)

            pos_output = self.physim.getAngularPositionRotations()
            vel_output = radiansToRotations(self.physim.getAngularVelocity())

            pos_rot = pos_output * self._sim_gearing
            vel_rps = vel_output * self._sim_gearing

            self.sim_state.set_raw_rotor_position(pos_rot)
            self.sim_state.set_rotor_velocity(vel_rps)
            if coupled_motors:
                for m in coupled_motors:
                    m.sim_state.set_supply_voltage(battery_v)
                    m.sim_state.set_raw_rotor_position(pos_rot)
                    m.sim_state.set_rotor_velocity(vel_rps)
        else:
            if max_velocity_rps is None:
                max_velocity_rps = 100.0
            self.sim_state.set_supply_voltage(battery_v)
            applied_voltage = self.sim_state.motor_voltage
            target_velocity = (applied_voltage / 12.0) * max_velocity_rps  # type: ignore
            if not hasattr(self, "_sim_velocity"):
                self._sim_velocity = 0.0
            self._sim_velocity += 0.3 * (target_velocity - self._sim_velocity)
            directed_velocity = velocity_sign_multiplier * self._sim_velocity
            self.sim_state.set_rotor_velocity(directed_velocity)
            position_change = directed_velocity * dt
            self.sim_state.add_rotor_position(position_change)


# ------------------------------------------------------------------------------
# Gyro & Encoder Wrappers
# ------------------------------------------------------------------------------


class FROGPigeonGyro(Pigeon2):
    """Pigeon 2.0 gyro wrapper optimized for swerve odometry and heading tracking."""

    def __init__(self, can_id: int, canbus: str = "rio"):
        """Initializes the Pigeon 2.0 gyro with CAN bus optimization and 100Hz yaw update.

        Args:
            can_id: CAN ID assigned to the Pigeon 2.0.
            canbus: CAN bus identifier string. Defaults to "rio".
        """
        super().__init__(can_id, CANBus(canbus))
        self.reset()
        self.optimize_bus_utilization()
        self.get_yaw().set_update_frequency(100)

    def getAngleCCW(self) -> float:
        """Returns the continuous Counter-Clockwise heading angle in degrees.

        CTRE Phoenix 6 ``Pigeon2.get_yaw()`` natively follows the WPILib NWU
        convention (CCW positive), so no sign inversion is required.

        Returns:
            float: Continuous CCW-positive yaw in degrees.
        """
        return self.getYaw()

    def getYaw(self) -> float:
        """Returns the current yaw angle in degrees.

        Returns:
            float: Yaw in degrees.
        """
        return self.get_yaw().value

    def getRoll(self) -> float:
        """Returns the current roll angle in degrees.

        Returns:
            float: Roll in degrees.
        """
        return self.get_roll().value

    def getPitch(self) -> float:
        """Returns the current pitch angle in degrees.

        Returns:
            float: Pitch in degrees.
        """
        return self.get_pitch().value

    def getDegreesPerSecCCW(self) -> float:
        """Returns the angular velocity around the Z axis in degrees per second.

        Returns:
            float: Rotational speed in deg/s.
        """
        return self.get_angular_velocity_z_world().value

    def getRadiansPerSecCCW(self) -> float:
        """Returns the angular velocity around the Z axis in radians per second.

        Returns:
            float: Rotational speed in rad/s.
        """
        return math.radians(self.getDegreesPerSecCCW())

    def setAngleAdjustment(self, angle: float):
        """Sets the yaw angle adjustment offset.

        Args:
            angle: Heading angle in degrees to re-zero or offset yaw.
        """
        self.set_yaw(angle)


class FROGCanCoder(CANcoder):
    """CANcoder absolute encoder wrapper configured with CCW positive direction."""

    def __init__(
        self,
        id: int,
        config: Optional[CANcoderConfiguration] = None,
        canbus: str = "rio",
    ):
        """Initializes the CANcoder with configuration and bus utilization optimization.

        Args:
            id: CAN ID assigned to the CANcoder.
            config: CANcoderConfiguration to apply. Defaults to get_frog_cancoder_config().
            canbus: CAN bus identifier string. Defaults to "rio".
        """
        super().__init__(id, CANBus(canbus))
        if config is None:
            config = get_frog_cancoder_config()
        apply_ctre_config(self, config, name=f"CANcoder({id})", optimize_bus=True)
