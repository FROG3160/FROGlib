"""Unit tests for froglib.factories and froglib.ctre.apply_ctre_config."""

from dataclasses import dataclass
import math
import sys
import types
import unittest
from unittest.mock import MagicMock, patch


# ==============================================================================
# Headless Environment Stubs (augmenting or initializing vendor mocks safely)
# ==============================================================================


def _is_stub_or_missing(module_name: str) -> bool:
    mod = sys.modules.get(module_name)
    if mod is None:
        return True
    return getattr(mod, "__file__", None) is None


def _ensure_module(name: str, **attrs) -> types.ModuleType:
    mod = sys.modules.get(name)
    if mod is None:
        mod = types.ModuleType(name)
        sys.modules[name] = mod
    for k, v in attrs.items():
        if not hasattr(mod, k):
            setattr(mod, k, v)
    return mod


def _ensure_factory_stubs() -> None:
    """Installs or augments headless vendor stubs without breaking test_tuning.py."""
    # --- phoenix6 ---
    try:
        import phoenix6  # noqa: F401
    except ImportError:
        pass

    if _is_stub_or_missing("phoenix6"):
        class GravityTypeValue:
            ELEVATOR_STATIC = 0
            ARM_COSINE = 1

        class InvertedValue:
            CLOCKWISE_POSITIVE = 0
            COUNTER_CLOCKWISE_POSITIVE = 1

        class NeutralModeValue:
            COAST = 0
            BRAKE = 1

        class SensorDirectionValue:
            COUNTER_CLOCKWISE_POSITIVE = 0
            CLOCKWISE_POSITIVE = 1

        class StaticFeedforwardSignValue:
            USE_VELOCITY_SIGN = 0
            USE_CLOSED_LOOP_SIGN = 1

        class MotorAlignmentValue:
            ALIGNED = 0
            OPPOSED = 1

        class FeedbackSensorSourceValue:
            ROTOR_SENSOR = 0
            REMOTE_CANCODER = 1
            FUSED_CANCODER = 2
            SYNC_CANCODER = 3

        class MagnetSensorConfigs:
            def __init__(self):
                self.sensor_direction = SensorDirectionValue.COUNTER_CLOCKWISE_POSITIVE
                self.absolute_sensor_discontinuity_point = 0.5
                self.magnet_offset = 0.0

            def with_sensor_direction(self, val):
                self.sensor_direction = val
                return self

            def with_absolute_sensor_discontinuity_point(self, val: float):
                self.absolute_sensor_discontinuity_point = float(val)
                return self

            def with_magnet_offset(self, val: float):
                self.magnet_offset = float(val)
                return self

            def with_absolute_sensor_range(self, val):
                return self

        class CANcoderConfiguration:
            def __init__(self):
                self.magnet_sensor = MagnetSensorConfigs()
                self.future_proof_configs = True

            def with_magnet_sensor(self, val):
                self.magnet_sensor = val
                return self

            def with_future_proof_configs(self, val: bool):
                self.future_proof_configs = bool(val)
                return self

        class ProximityParamsConfigs:
            def __init__(self):
                self.proximity_threshold = 0.4
                self.proximity_hysteresis = 0.01
                self.min_signal_strength_for_valid_measurement = 2500.0

            def with_proximity_threshold(self, val: float):
                self.proximity_threshold = float(val)
                return self

            def with_proximity_hysteresis(self, val: float):
                self.proximity_hysteresis = float(val)
                return self

            def with_min_signal_strength_for_valid_measurement(self, val: float):
                self.min_signal_strength_for_valid_measurement = float(val)
                return self

        class CANrangeConfiguration:
            def __init__(self):
                self.proximity_params = ProximityParamsConfigs()

            def with_proximity_params(self, val):
                self.proximity_params = val
                return self

        class CurrentLimitsConfigs:
            def __init__(self):
                self.supply_current_limit = 40.0
                self.supply_current_limit_enable = False
                self.stator_current_limit = 60.0
                self.stator_current_limit_enable = False

            def with_supply_current_limit(self, val: float):
                self.supply_current_limit = float(val)
                return self

            def with_supply_current_limit_enable(self, val: bool):
                self.supply_current_limit_enable = bool(val)
                return self

            def with_stator_current_limit(self, val: float):
                self.stator_current_limit = float(val)
                return self

            def with_stator_current_limit_enable(self, val: bool):
                self.stator_current_limit_enable = bool(val)
                return self

        class FeedbackConfigs:
            def __init__(self):
                self.feedback_remote_sensor_id = 0
                self.feedback_sensor_source = FeedbackSensorSourceValue.ROTOR_SENSOR
                self.rotor_to_sensor_ratio = 1.0
                self.sensor_to_mechanism_ratio = 1.0

            def with_feedback_remote_sensor_id(self, val: int):
                self.feedback_remote_sensor_id = int(val)
                return self

            def with_feedback_sensor_source(self, val):
                self.feedback_sensor_source = val
                return self

            def with_rotor_to_sensor_ratio(self, val: float):
                self.rotor_to_sensor_ratio = float(val)
                return self

            def with_sensor_to_mechanism_ratio(self, val: float):
                self.sensor_to_mechanism_ratio = float(val)
                return self

        class Slot0Configs:
            def __init__(self):
                self.k_s = 0.0
                self.k_v = 0.0
                self.k_a = 0.0
                self.k_g = 0.0
                self.k_p = 0.0
                self.k_i = 0.0
                self.k_d = 0.0
                self.gravity_type = None

            def with_k_s(self, val: float):
                self.k_s = float(val)
                return self

            def with_k_v(self, val: float):
                self.k_v = float(val)
                return self

            def with_k_a(self, val: float):
                self.k_a = float(val)
                return self

            def with_k_g(self, val: float):
                self.k_g = float(val)
                return self

            def with_k_p(self, val: float):
                self.k_p = float(val)
                return self

            def with_k_i(self, val: float):
                self.k_i = float(val)
                return self

            def with_k_d(self, val: float):
                self.k_d = float(val)
                return self

            def with_gravity_type(self, val):
                self.gravity_type = val
                return self

        class Slot1Configs(Slot0Configs):
            pass

        class MotionMagicConfigs:
            def __init__(self):
                self.motion_magic_cruise_velocity = 0.0
                self.motion_magic_acceleration = 0.0
                self.motion_magic_jerk = 0.0

            def with_motion_magic_cruise_velocity(self, val: float):
                self.motion_magic_cruise_velocity = float(val)
                return self

            def with_motion_magic_acceleration(self, val: float):
                self.motion_magic_acceleration = float(val)
                return self

            def with_motion_magic_jerk(self, val: float):
                self.motion_magic_jerk = float(val)
                return self

        class ClosedLoopGeneralConfigs:
            def __init__(self):
                self.continuous_wrap = False

            def with_continuous_wrap(self, val: bool):
                self.continuous_wrap = bool(val)
                return self

        class SoftwareLimitSwitchConfigs:
            def __init__(self):
                self.forward_soft_limit_enable = False
                self.forward_soft_limit_threshold = 0.0
                self.reverse_soft_limit_enable = False
                self.reverse_soft_limit_threshold = 0.0

            def with_forward_soft_limit_enable(self, val: bool):
                self.forward_soft_limit_enable = bool(val)
                return self

            def with_forward_soft_limit_threshold(self, val: float):
                self.forward_soft_limit_threshold = float(val)
                return self

            def with_reverse_soft_limit_enable(self, val: bool):
                self.reverse_soft_limit_enable = bool(val)
                return self

            def with_reverse_soft_limit_threshold(self, val: float):
                self.reverse_soft_limit_threshold = float(val)
                return self

        class MotorOutputConfigs:
            def __init__(self):
                self.neutral_mode = NeutralModeValue.COAST
                self.inverted = InvertedValue.COUNTER_CLOCKWISE_POSITIVE

            def with_neutral_mode(self, val):
                self.neutral_mode = val
                return self

            def with_inverted(self, val):
                self.inverted = val
                return self

        class TalonFXConfiguration:
            def __init__(self):
                self.feedback = FeedbackConfigs()
                self.slot0 = Slot0Configs()
                self.slot1 = Slot1Configs()
                self.current_limits = CurrentLimitsConfigs()
                self.motor_output = MotorOutputConfigs()
                self.software_limit_switch = SoftwareLimitSwitchConfigs()
                self.motion_magic = MotionMagicConfigs()
                self.closed_loop_general = ClosedLoopGeneralConfigs()
                self.future_proof_configs = True

            def with_feedback(self, val):
                self.feedback = val
                return self

            def with_slot0(self, val):
                self.slot0 = val
                return self

            def with_slot1(self, val):
                self.slot1 = val
                return self

            def with_current_limits(self, val):
                self.current_limits = val
                return self

            def with_motor_output(self, val):
                self.motor_output = val
                return self

            def with_software_limit_switch(self, val):
                self.software_limit_switch = val
                return self

            def with_motion_magic(self, val):
                self.motion_magic = val
                return self

            def with_closed_loop_general(self, val):
                self.closed_loop_general = val
                return self

            def with_future_proof_configs(self, val: bool):
                self.future_proof_configs = bool(val)
                return self

        # If test_tuning loaded first, ensure its TalonFXConfiguration supports motion_magic/closed_loop_general
        if "phoenix6.configs.talon_fx_configs" in sys.modules:
            existing_tfx_cfg = sys.modules["phoenix6.configs.talon_fx_configs"].TalonFXConfiguration
            if not hasattr(existing_tfx_cfg, "with_motion_magic"):
                def _with_motion_magic(self, val):
                    self.motion_magic = val
                    return self

                existing_tfx_cfg.with_motion_magic = _with_motion_magic
            if not hasattr(existing_tfx_cfg, "with_closed_loop_general"):
                def _with_clg(self, val):
                    self.closed_loop_general = val
                    return self

                existing_tfx_cfg.with_closed_loop_general = _with_clg

        class VoltageOut:
            def __init__(self, output: float = 0.0):
                self.output = float(output)

            def with_output(self, val: float):
                self.output = float(val)
                return self

        class PositionVoltage:
            def __init__(self, position: float = 0.0):
                self.position = float(position)
                self.slot = 0
                self.feed_forward = 0.0

            def with_position(self, val: float):
                self.position = float(val)
                return self

            def with_slot(self, val: int):
                self.slot = int(val)
                return self

            def with_feed_forward(self, val: float):
                self.feed_forward = float(val)
                return self

        class Follower:
            def __init__(self, leader_id: int, motor_alignment=MotorAlignmentValue.ALIGNED):
                self.leader_id = leader_id
                self.motor_alignment = motor_alignment

        class _StatusSignal:
            def __init__(self, value: float = 0.0):
                self.value = value
                self._update_frequency = 4.0

            def set_update_frequency(self, freq: float):
                self._update_frequency = float(freq)
                return 0

            def get_applied_update_frequency(self) -> float:
                return self._update_frequency

        class SignalLogger:
            @staticmethod
            def start():
                pass

            @staticmethod
            def stop():
                pass

            @staticmethod
            def write_string(name: str, val: str):
                pass

        class _Unmanaged:
            @staticmethod
            def feed_enable(seconds: float):
                pass

        class CANBus:
            def __init__(self, name: str = "rio"):
                self.name = name

        class CANcoder:
            def __init__(self, id: int, canbus="rio"):
                self.device_id = id
                self.id = id
                self.canbus = canbus
                self.configurator = self
                self.optimized = False
                self._position = _StatusSignal(0.0)
                self._absolute_position = _StatusSignal(0.0)
                self._velocity = _StatusSignal(0.0)

            def apply(self, cfg):
                self.config = cfg
                return 0

            def refresh(self, cfg):
                return 0

            def optimize_bus_utilization(self):
                self.optimized = True

            def get_position(self):
                return self._position

            def get_absolute_position(self):
                return self._absolute_position

            def get_velocity(self):
                return self._velocity

        class CANrange:
            def __init__(self, id: int, canbus="rio"):
                self.device_id = id
                self.id = id
                self.canbus = canbus
                self.configurator = self
                self.optimized = False
                self.config = None
                self._is_detected = _StatusSignal(False)
                self._distance = _StatusSignal(0.0)

            def apply(self, cfg):
                self.config = cfg
                return 0

            def optimize_bus_utilization(self):
                self.optimized = True

            def get_is_detected(self):
                return self._is_detected

            def get_distance(self):
                return self._distance

        class Pigeon2:
            def __init__(self, id: int, canbus="rio"):
                self.device_id = id
                self.id = id
                self.canbus = canbus
                self.configurator = self
                self._yaw = 0.0
                self._roll = 0.0
                self._pitch = 0.0
                self._ang_vel_z = 0.0

            def reset(self):
                self._yaw = 0.0

            def optimize_bus_utilization(self):
                pass

            def get_yaw(self):
                return _StatusSignal(self._yaw)

            def get_roll(self):
                return _StatusSignal(self._roll)

            def get_pitch(self):
                return _StatusSignal(self._pitch)

            def get_angular_velocity_z_world(self):
                return _StatusSignal(self._ang_vel_z)

            def set_yaw(self, angle: float):
                self._yaw = float(angle)

        class _SimState:
            def __init__(self):
                self.motor_voltage = 0.0
                self.supply_voltage = 12.0
                self.rotor_position = 0.0
                self.rotor_velocity = 0.0

            def set_supply_voltage(self, v: float):
                self.supply_voltage = v

            def set_raw_rotor_position(self, pos: float):
                self.rotor_position = pos

            def set_rotor_velocity(self, vel: float):
                self.rotor_velocity = vel

            def add_rotor_position(self, delta: float):
                self.rotor_position += delta

        class TalonFX:
            def __init__(self, device_id: int, canbus="rio"):
                self.device_id = device_id
                self.id = device_id
                self.canbus = canbus
                self.configurator = self
                self.sim_state = _SimState()
                self.config = TalonFXConfiguration()
                self.last_control = None

            def apply(self, cfg):
                self.config = cfg
                return 0

            def refresh(self, cfg):
                return 0

            def optimize_bus_utilization(self):
                pass

            def get_position(self):
                return _StatusSignal(0.0)

            def get_velocity(self):
                return _StatusSignal(0.0)

            def get_acceleration(self):
                return _StatusSignal(0.0)

            def get_motor_voltage(self):
                return _StatusSignal(0.0)

            def get_stator_current(self):
                return _StatusSignal(0.0)

            def get_supply_voltage(self):
                return _StatusSignal(12.0)

            def get_device_temp(self):
                return _StatusSignal(25.0)

            def get_fault_field(self):
                return _StatusSignal(0.0)

            def get_rotor_velocity(self):
                return _StatusSignal(0.0)

            def set_control(self, control_req):
                self.last_control = control_req
                if hasattr(control_req, "output"):
                    self.sim_state.motor_voltage = control_req.output

        p6 = _ensure_module(
            "phoenix6",
            StatusSignal=_StatusSignal,
            SignalLogger=SignalLogger,
            unmanaged=_Unmanaged(),
        )
        p6_canbus = _ensure_module("phoenix6.canbus", CANBus=CANBus)
        p6.canbus = p6_canbus

        p6_cancoder_configs = _ensure_module(
            "phoenix6.configs.cancoder_configs",
            CANcoderConfiguration=CANcoderConfiguration,
            MagnetSensorConfigs=MagnetSensorConfigs,
        )
        p6_canrange_configs = _ensure_module(
            "phoenix6.configs.canrange_configs",
            CANrangeConfiguration=CANrangeConfiguration,
            ProximityParamsConfigs=ProximityParamsConfigs,
        )
        p6_config_groups = _ensure_module(
            "phoenix6.configs.config_groups",
            CurrentLimitsConfigs=CurrentLimitsConfigs,
            FeedbackConfigs=FeedbackConfigs,
            Slot0Configs=Slot0Configs,
            Slot1Configs=Slot1Configs,
            SoftwareLimitSwitchConfigs=SoftwareLimitSwitchConfigs,
            MotionMagicConfigs=MotionMagicConfigs,
            ClosedLoopGeneralConfigs=ClosedLoopGeneralConfigs,
        )
        p6_talon_fx_configs = _ensure_module(
            "phoenix6.configs.talon_fx_configs",
            FeedbackSensorSourceValue=FeedbackSensorSourceValue,
            MotorOutputConfigs=MotorOutputConfigs,
            TalonFXConfiguration=TalonFXConfiguration,
        )
        p6_configs = _ensure_module(
            "phoenix6.configs",
            cancoder_configs=p6_cancoder_configs,
            canrange_configs=p6_canrange_configs,
            config_groups=p6_config_groups,
            talon_fx_configs=p6_talon_fx_configs,
            MotionMagicConfigs=MotionMagicConfigs,
            ClosedLoopGeneralConfigs=ClosedLoopGeneralConfigs,
            CANrangeConfiguration=CANrangeConfiguration,
            ProximityParamsConfigs=ProximityParamsConfigs,
        )
        p6.configs = p6_configs

        p6_controls = _ensure_module(
            "phoenix6.controls",
            PositionVoltage=PositionVoltage,
            VoltageOut=VoltageOut,
            Follower=Follower,
        )
        p6.controls = p6_controls

        p6_cancoder = _ensure_module("phoenix6.hardware.cancoder", CANcoder=CANcoder)
        p6_canrange = _ensure_module("phoenix6.hardware.canrange", CANrange=CANrange)
        p6_pigeon2 = _ensure_module("phoenix6.hardware.pigeon2", Pigeon2=Pigeon2)
        p6_talon_fx = _ensure_module("phoenix6.hardware.talon_fx", TalonFX=TalonFX)
        p6_hw = _ensure_module(
            "phoenix6.hardware",
            cancoder=p6_cancoder,
            canrange=p6_canrange,
            pigeon2=p6_pigeon2,
            talon_fx=p6_talon_fx,
            CANrange=CANrange,
        )
        p6.hardware = p6_hw

        p6_spn_enums = _ensure_module(
            "phoenix6.signals.spn_enums",
            GravityTypeValue=GravityTypeValue,
            InvertedValue=InvertedValue,
            NeutralModeValue=NeutralModeValue,
            SensorDirectionValue=SensorDirectionValue,
            StaticFeedforwardSignValue=StaticFeedforwardSignValue,
            MotorAlignmentValue=MotorAlignmentValue,
        )
        p6_signals = _ensure_module(
            "phoenix6.signals",
            spn_enums=p6_spn_enums,
            MotorAlignmentValue=MotorAlignmentValue,
        )
        p6.signals = p6_signals

    # --- ntcore ---
    try:
        import ntcore  # noqa: F401
    except ImportError:
        class _DummyPub:
            def set(self, val):
                pass

            def setDefault(self, val):
                pass

        class _DummyTop:
            def publish(self):
                return _DummyPub()

        class _DummyNT:
            def getStringTopic(self, _):
                return _DummyTop()

            def getFloatTopic(self, _):
                return _DummyTop()

        class NetworkTableInstance:
            @staticmethod
            def getDefault():
                return _DummyNT()

        _ensure_module("ntcore", NetworkTableInstance=NetworkTableInstance)

    # --- wpimath ---
    try:
        import wpimath  # noqa: F401
    except ImportError:
        pass

    if _is_stub_or_missing("wpimath"):
        class Rotation2d:
            def __init__(self, value: float = 0.0):
                self.value = float(value)

            @staticmethod
            def fromDegrees(deg: float):
                return Rotation2d(math.radians(deg))

            @staticmethod
            def fromRadians(rad: float):
                return Rotation2d(rad)

            def degrees(self):
                return math.degrees(self.value)

            def radians(self):
                return self.value

        @dataclass
        class Translation3d:
            x: float = 0.0
            y: float = 0.0
            z: float = 0.0

        @dataclass
        class Rotation3d:
            roll: float = 0.0
            pitch: float = 0.0
            yaw: float = 0.0

            @property
            def x(self) -> float:
                return self.roll

            @property
            def y(self) -> float:
                return self.pitch

            @property
            def z(self) -> float:
                return self.yaw

        class Transform3d:
            def __init__(self, translation=None, rotation=None):
                self._translation = translation or Translation3d()
                self._rotation = rotation or Rotation3d()

            def translation(self) -> Translation3d:
                return self._translation

            def rotation(self) -> Rotation3d:
                return self._rotation

        class DCMotor:
            @staticmethod
            def falcon500(count: int = 1):
                return DCMotor()

            @staticmethod
            def krakenX60(count: int = 1):
                return DCMotor()

        class LinearSystemId:
            @staticmethod
            def DCMotorSystem(motor, moi, gearing):
                return object()

        class SlewRateLimiter:
            def __init__(self, rate_limit: float):
                self.rate_limit = rate_limit

            def calculate(self, val: float) -> float:
                return val

        def applyDeadband(val: float, deadband: float) -> float:
            return 0.0 if abs(val) < deadband else val

        wpimath_mod = _ensure_module("wpimath", applyDeadband=applyDeadband)
        geom_mod = _ensure_module(
            "wpimath.geometry",
            Rotation2d=Rotation2d,
            Pose3d=type("Pose3d", (), {}),
            Pose2d=type("Pose2d", (), {}),
            Transform2d=type("Transform2d", (), {}),
            Translation2d=type("Translation2d", (), {}),
        )
        # Replace geometry 3D classes even if test_tuning.py set bare type(..., (), {})
        geom_mod.Translation3d = Translation3d
        geom_mod.Rotation3d = Rotation3d
        geom_mod.Transform3d = Transform3d

        plant_mod = _ensure_module(
            "wpimath.system.plant",
            DCMotor=DCMotor,
            LinearSystemId=LinearSystemId,
        )
        sys_mod = _ensure_module("wpimath.system", plant=plant_mod)
        units_mod = _ensure_module(
            "wpimath.units",
            radiansToRotations=lambda rad: rad / (2.0 * math.pi),
            volts=lambda v: float(v),
            seconds=lambda s: float(s),
            inchesToMeters=lambda inches: float(inches) * 0.0254,
            degreesToRadians=lambda deg: math.radians(float(deg)),
        )
        filter_mod = _ensure_module("wpimath.filter", SlewRateLimiter=SlewRateLimiter)

        wpimath_mod.geometry = geom_mod
        wpimath_mod.system = sys_mod
        wpimath_mod.units = units_mod
        wpimath_mod.filter = filter_mod

    # --- wpilib ---
    try:
        import wpilib  # noqa: F401
    except ImportError:
        pass

    if _is_stub_or_missing("wpilib"):
        class DCMotorSim:
            def __init__(self, plant=None, motor=None, measurement_std_devs=None):
                self._pos = 0.0
                self._vel = 0.0

            def setState(self, pos: float, vel: float):
                self._pos = float(pos)
                self._vel = float(vel)

            def setInputVoltage(self, v: float):
                pass

            def update(self, dt: float):
                pass

            def getAngularPositionRotations(self) -> float:
                return self._pos

            def getAngularVelocity(self) -> float:
                return self._vel

        class Timer:
            def start(self):
                pass

        class DriverStation:
            class Alliance:
                kRed = 0
                kBlue = 1

        class XboxController:
            def __init__(self, port: int = 0):
                self.port = port

        class GenericHID:
            class RumbleType:
                kRightRumble = 1
                kLeftRumble = 0

        sim_mod = _ensure_module("wpilib.simulation", DCMotorSim=DCMotorSim)
        event_mod = _ensure_module("wpilib.event", EventLoop=type("EventLoop", (), {}))
        interfaces_mod = _ensure_module("wpilib.interfaces", GenericHID=GenericHID)
        wpilib_sysid_mod = _ensure_module(
            "wpilib.sysid",
            SysIdRoutineLog=type("SysIdRoutineLog", (), {"State": type("State", (), {})}),
        )
        _ensure_module(
            "wpilib",
            simulation=sim_mod,
            event=event_mod,
            interfaces=interfaces_mod,
            sysid=wpilib_sysid_mod,
            Timer=Timer,
            DriverStation=DriverStation,
            XboxController=XboxController,
            reportError=MagicMock(),
        )

    # --- commands2 ---
    try:
        import commands2  # noqa: F401
    except ImportError:
        pass

    if _is_stub_or_missing("commands2"):
        class Subsystem:
            def getName(self) -> str:
                return type(self).__name__

        class Command:
            pass

        class FunctionalCommand(Command):
            def __init__(self, onInit=None, onExecute=None, onEnd=None, isFinished=None, *requirements):
                self._on_init = onInit
                self._on_execute = onExecute
                self._on_end = onEnd
                self._is_finished = isFinished

        class SysIdRoutine:
            class Direction:
                kForward = 1
                kReverse = -1

            class Config:
                def __init__(self, rampRate=None, stepVoltage=None, timeout=None, recordState=None):
                    pass

            class Mechanism:
                def __init__(self, drive=None, log=None, subsystem=None, name=""):
                    pass

            def __init__(self, config=None, mechanism=None):
                pass

        class _FakeHID:
            def __init__(self, port: int):
                self._port = port

            def getPort(self) -> int:
                return self._port

        class CommandXboxController:
            def __init__(self, port: int):
                self.port = port
                self._hid = _FakeHID(port)

            def getHID(self) -> _FakeHID:
                return self._hid

        class Trigger:
            def __init__(self, *args, **kwargs):
                pass

        class CommandScheduler:
            @staticmethod
            def getInstance():
                return MagicMock()

        sysid_mod = _ensure_module("commands2.sysid", SysIdRoutine=SysIdRoutine)
        button_mod = _ensure_module(
            "commands2.button",
            CommandXboxController=CommandXboxController,
            Trigger=Trigger,
        )
        _ensure_module(
            "commands2",
            Command=Command,
            FunctionalCommand=FunctionalCommand,
            Subsystem=Subsystem,
            CommandScheduler=CommandScheduler,
            sysid=sysid_mod,
            button=button_mod,
        )

    # --- numpy ---
    try:
        import numpy  # noqa: F401
    except ImportError:
        _ensure_module("numpy", array=lambda x, *a, **kw: list(x), ndarray=list)

    # --- navx / photonlibpy / robotpy_apriltag / wpiutil ---
    for _opt in ("navx", "photonlibpy", "robotpy_apriltag", "wpiutil"):
        try:
            __import__(_opt)
        except ImportError:
            pass

    if _is_stub_or_missing("navx"):
        class _FakeAHRS:
            def __init__(self):
                self.angle_adjustment = 0.0

            def setAngleAdjustment(self, offset: float):
                self.angle_adjustment = offset

            def getAngle(self) -> float:
                return 0.0

        class AHRS:
            @staticmethod
            def create_spi():
                return _FakeAHRS()

        _ensure_module("navx", AHRS=AHRS)

    if _is_stub_or_missing("photonlibpy"):
        _ensure_module(
            "photonlibpy",
            PhotonCamera=type("PhotonCamera", (), {}),
            PhotonPoseEstimator=type("PhotonPoseEstimator", (), {}),
            EstimatedRobotPose=type("EstimatedRobotPose", (), {}),
        )
        _ensure_module(
            "photonlibpy.targeting",
            PhotonTrackedTarget=type("PhotonTrackedTarget", (), {}),
        )

    if _is_stub_or_missing("robotpy_apriltag"):
        _ensure_module(
            "robotpy_apriltag",
            AprilTagField=type("AprilTagField", (), {}),
            AprilTagFieldLayout=type("AprilTagFieldLayout", (), {}),
        )

    if _is_stub_or_missing("wpiutil"):
        _ensure_module(
            "wpiutil",
            Sendable=type("Sendable", (), {}),
            SendableBuilder=type("SendableBuilder", (), {}),
        )


_ensure_factory_stubs()

from phoenix6.configs.talon_fx_configs import MotorOutputConfigs
from phoenix6.controls import Follower
from phoenix6.signals import MotorAlignmentValue
from phoenix6.signals.spn_enums import (
    GravityTypeValue,
    InvertedValue,
    NeutralModeValue,
    SensorDirectionValue,
)

from froglib.ctre import FROGPigeonGyro, FROGTalonFX, apply_ctre_config
from froglib.factories import (
    CANcoderSpec,
    CANrangeSpec,
    CameraSpec,
    CurrentLimits,
    GyroSpec,
    MotionMagic,
    PIDGains,
    SoftwareLimits,
    TalonFXSpec,
    XboxDriverSpec,
    XboxTacticalSpec,
)
from froglib.navx import FROGNavXGyro
from froglib.sds import MK5I_R2_GEARING
from froglib.utils import DriveTrain, GearStage
from froglib.vision import FROGCameraConfig
from froglib.xbox import FROGXboxDriver, FROGXboxTactical


class _StatusObj:
    def __init__(self, ok: bool):
        self._ok = ok

    def is_ok(self) -> bool:
        return self._ok


class _FakeDevice:
    def __init__(self, statuses):
        self._statuses = list(statuses)
        self.configurator = self
        self.apply_calls = 0
        self.optimized = False

    def apply(self, cfg):
        idx = min(self.apply_calls, len(self._statuses) - 1)
        self.apply_calls += 1
        return self._statuses[idx]

    def optimize_bus_utilization(self):
        self.optimized = True


class TestApplyCTREConfig(unittest.TestCase):
    """Tests for froglib.ctre.apply_ctre_config."""

    def test_succeeds_immediately_without_bus_optimization(self):
        dev = _FakeDevice([_StatusObj(True)])
        status = apply_ctre_config(dev, object(), name="TestDev", optimize_bus=False)
        self.assertTrue(status.is_ok())
        self.assertEqual(dev.apply_calls, 1)
        self.assertFalse(dev.optimized)

    def test_retries_until_ok_and_optimizes_bus(self):
        dev = _FakeDevice([_StatusObj(False), _StatusObj(False), _StatusObj(True)])
        status = apply_ctre_config(dev, object(), name="TestDev", attempts=5, optimize_bus=True)
        self.assertTrue(status.is_ok())
        self.assertEqual(dev.apply_calls, 3)
        self.assertTrue(dev.optimized)

    def test_exhausts_attempts_and_reports_error(self):
        import wpilib

        dev = _FakeDevice([_StatusObj(False)])
        report_mock = MagicMock()
        orig_report = getattr(wpilib, "reportError", None)
        wpilib.reportError = report_mock
        try:
            status = apply_ctre_config(dev, object(), name="BadMotor", attempts=3)
            self.assertFalse(status.is_ok())
            self.assertEqual(dev.apply_calls, 3)
            report_mock.assert_called_once()
            self.assertIn("BadMotor", report_mock.call_args[0][0])
        finally:
            if orig_report is not None:
                wpilib.reportError = orig_report

    def test_invalid_attempts_raises(self):
        dev = _FakeDevice([_StatusObj(True)])
        with self.assertRaises(ValueError):
            apply_ctre_config(dev, object(), attempts=0)

    def test_integer_zero_stub_status_is_accepted(self):
        dev = _FakeDevice([0])
        status = apply_ctre_config(dev, object(), name="StubDev")
        self.assertEqual(status, 0)
        self.assertEqual(dev.apply_calls, 1)


class TestSubConfigSpecs(unittest.TestCase):
    """Tests for PIDGains, CurrentLimits, MotionMagic, and SoftwareLimits."""

    def test_pid_gains_slot0_and_slot1(self):
        gains = PIDGains(
            k_p=1.2,
            k_i=0.1,
            k_d=0.05,
            k_s=0.2,
            k_v=0.3,
            k_a=0.04,
            k_g=0.15,
            gravity_type="arm_cosine",
        )
        s0 = gains.to_slot0()
        s1 = gains.to_slot1()
        self.assertAlmostEqual(s0.k_p, 1.2)
        self.assertAlmostEqual(s0.k_g, 0.15)
        self.assertEqual(s0.gravity_type, GravityTypeValue.ARM_COSINE)
        self.assertAlmostEqual(s1.k_v, 0.3)
        self.assertEqual(s1.gravity_type, GravityTypeValue.ARM_COSINE)

    def test_pid_gains_invalid_gravity_type_raises(self):
        with self.assertRaises(ValueError):
            PIDGains(gravity_type="unknown").to_slot0()

    def test_current_limits_defaults_and_disable(self):
        default_cfg = CurrentLimits().to_phoenix()
        self.assertTrue(default_cfg.supply_current_limit_enable)
        self.assertAlmostEqual(default_cfg.supply_current_limit, 40.0)
        self.assertTrue(default_cfg.stator_current_limit_enable)
        self.assertAlmostEqual(default_cfg.stator_current_limit, 60.0)

        disabled_cfg = CurrentLimits(supply_limit=None, stator_limit=25.0).to_phoenix()
        self.assertFalse(disabled_cfg.supply_current_limit_enable)
        self.assertTrue(disabled_cfg.stator_current_limit_enable)
        self.assertAlmostEqual(disabled_cfg.stator_current_limit, 25.0)

    def test_motion_magic(self):
        mm = MotionMagic(cruise_velocity=8.0, acceleration=16.0, jerk=40.0).to_phoenix()
        self.assertAlmostEqual(mm.motion_magic_cruise_velocity, 8.0)
        self.assertAlmostEqual(mm.motion_magic_acceleration, 16.0)
        self.assertAlmostEqual(mm.motion_magic_jerk, 40.0)

    def test_software_limits_variants(self):
        fwd_only = SoftwareLimits(forward=1.3, reverse=None).to_phoenix()
        self.assertTrue(fwd_only.forward_soft_limit_enable)
        self.assertAlmostEqual(fwd_only.forward_soft_limit_threshold, 1.3)
        self.assertFalse(fwd_only.reverse_soft_limit_enable)

        rev_only = SoftwareLimits(forward=None, reverse=-0.5).to_phoenix()
        self.assertFalse(rev_only.forward_soft_limit_enable)
        self.assertTrue(rev_only.reverse_soft_limit_enable)
        self.assertAlmostEqual(rev_only.reverse_soft_limit_threshold, -0.5)

        both = SoftwareLimits(forward=2.0, reverse=0.0).to_phoenix()
        self.assertTrue(both.forward_soft_limit_enable)
        self.assertTrue(both.reverse_soft_limit_enable)

        neither = SoftwareLimits().to_phoenix()
        self.assertFalse(neither.forward_soft_limit_enable)
        self.assertFalse(neither.reverse_soft_limit_enable)


class TestTalonFXSpec(unittest.TestCase):
    """Tests for TalonFXSpec configuration generation and factory building."""

    def test_output_presets_and_fresh_copies(self):
        expected = {
            "cwp_brake": (NeutralModeValue.BRAKE, InvertedValue.CLOCKWISE_POSITIVE),
            "ccwp_brake": (NeutralModeValue.BRAKE, InvertedValue.COUNTER_CLOCKWISE_POSITIVE),
            "cwp_coast": (NeutralModeValue.COAST, InvertedValue.CLOCKWISE_POSITIVE),
            "ccwp_coast": (NeutralModeValue.COAST, InvertedValue.COUNTER_CLOCKWISE_POSITIVE),
        }
        configs = []
        for preset, (mode, inv) in expected.items():
            cfg = TalonFXSpec(id=1, output=preset).to_talon_config()
            self.assertEqual(cfg.motor_output.neutral_mode, mode)
            self.assertEqual(cfg.motor_output.inverted, inv)
            configs.append(cfg)

        # Mutating one generated MotorOutputConfigs must not affect another
        cfg_a = TalonFXSpec(id=1, output="cwp_brake").to_talon_config()
        cfg_b = TalonFXSpec(id=2, output="cwp_brake").to_talon_config()
        cfg_a.motor_output.neutral_mode = NeutralModeValue.COAST
        self.assertEqual(cfg_b.motor_output.neutral_mode, NeutralModeValue.BRAKE)

        # Custom MotorOutputConfigs object is also copied rather than shared
        custom = MotorOutputConfigs().with_neutral_mode(NeutralModeValue.BRAKE)
        cfg_c = TalonFXSpec(id=3, output=custom).to_talon_config()
        self.assertIsNot(cfg_c.motor_output, custom)

    def test_invalid_output_preset_raises(self):
        with self.assertRaises(ValueError):
            TalonFXSpec(id=1, output="bad_preset").to_talon_config()

    def test_gearing_and_wheel_diameter_calculation(self):
        spec = TalonFXSpec(id=11, gearing="MK5I_R2", wheel_diameter_in=4.0)
        expected_ratio = DriveTrain(
            gear_stages=MK5I_R2_GEARING, wheel_diameter=4.0 * 0.0254
        ).system_reduction
        self.assertAlmostEqual(spec.compute_sensor_to_mechanism_ratio(), expected_ratio)

        # Gearing only (no wheel diameter) yields overall gear reduction
        gear_only = TalonFXSpec(id=12, gearing=[GearStage(1, 5), GearStage(1, 3)])
        self.assertAlmostEqual(gear_only.compute_sensor_to_mechanism_ratio(), 15.0)

        # Wheel diameter only (direct drive)
        roller = TalonFXSpec(id=40, wheel_diameter_m=0.0254)
        self.assertAlmostEqual(
            roller.compute_sensor_to_mechanism_ratio(), 1.0 / (math.pi * 0.0254)
        )

    def test_conflicting_ratio_fields_raise(self):
        with self.assertRaises(ValueError):
            TalonFXSpec(
                id=1, wheel_diameter_m=0.1, wheel_diameter_in=4.0
            ).compute_sensor_to_mechanism_ratio()

        with self.assertRaises(ValueError):
            TalonFXSpec(
                id=1, sensor_to_mechanism_ratio=10.0, gearing="MK5I_R2"
            ).compute_sensor_to_mechanism_ratio()

    def test_full_build_and_follower_derivation(self):
        leader_spec = TalonFXSpec(
            id=43,
            name="LeftFlywheel",
            canbus="rio",
            output="ccwp_coast",
            signal_profile="FLYWHEEL",
            wheel_diameter_in=4.0,
            current_limits=CurrentLimits(supply_limit=40.0, stator_limit=70.0),
            slot0=PIDGains(k_s=0.1, k_v=0.35, k_a=0.02, k_p=0.5),
            slot1=PIDGains(k_p=1.0),
            motion_magic=MotionMagic(cruise_velocity=10.0, acceleration=20.0),
            soft_limits=SoftwareLimits(forward=5.0, reverse=0.0),
            continuous_wrap=True,
        )
        leader = leader_spec.build()
        follower = None
        try:
            self.assertIsInstance(leader, FROGTalonFX)
            self.assertEqual(leader.device_id, 43)
            self.assertEqual(leader.motor_name, "LeftFlywheel")
            self.assertTrue(leader.config.closed_loop_general.continuous_wrap)
            self.assertAlmostEqual(leader.config.slot0.k_v, 0.35)
            self.assertAlmostEqual(leader.config.slot1.k_p, 1.0)
            self.assertAlmostEqual(leader.config.motion_magic.motion_magic_cruise_velocity, 10.0)
            self.assertTrue(leader.config.software_limit_switch.forward_soft_limit_enable)

            follower_spec = leader_spec.as_follower(
                id=44, name="RightFlywheel", alignment="opposed"
            )
            self.assertIsNone(follower_spec.slot0)
            self.assertIsNone(follower_spec.slot1)
            self.assertIsNone(follower_spec.motion_magic)
            self.assertEqual(follower_spec.follower_of, 43)
            self.assertAlmostEqual(
                follower_spec.compute_sensor_to_mechanism_ratio(),
                leader_spec.compute_sensor_to_mechanism_ratio(),
            )

            with patch.object(
                FROGTalonFX,
                "set_control",
                autospec=True,
                side_effect=FROGTalonFX.set_control,
            ) as mock_set_control:
                follower = follower_spec.build()
                self.assertIsInstance(follower, FROGTalonFX)
                self.assertEqual(follower.device_id, 44)
                self.assertAlmostEqual(
                    follower.config.feedback.sensor_to_mechanism_ratio,
                    leader.config.feedback.sensor_to_mechanism_ratio,
                )
                mock_set_control.assert_called_once()
                control_req = mock_set_control.call_args[0][1]
                self.assertIsInstance(control_req, Follower)
                self.assertEqual(control_req.leader_id, 43)
                self.assertEqual(
                    control_req.motor_alignment, MotorAlignmentValue.OPPOSED
                )
        finally:
            if hasattr(leader, "close"):
                leader.close()
            if follower is not None and hasattr(follower, "close"):
                follower.close()


class TestSensorAndNonCTRESpecs(unittest.TestCase):
    """Tests for CANcoderSpec, CANrangeSpec, GyroSpec, CameraSpec, and Xbox specs."""

    def test_cancoder_spec(self):
        spec = CANcoderSpec(
            id=31,
            canbus="rio",
            magnet_offset=0.042480,
            discontinuity_point=0.5,
            sensor_direction="cwp",
            name="FrontLeftEncoder",
        )
        cfg = spec.to_cancoder_config()
        self.assertAlmostEqual(cfg.magnet_sensor.magnet_offset, 0.042480)
        self.assertEqual(
            cfg.magnet_sensor.sensor_direction,
            SensorDirectionValue.CLOCKWISE_POSITIVE,
        )

        sensor = None
        custom_sensor = None
        unconfigured_sensor = None
        try:
            with patch(
                "froglib.factories.apply_ctre_config", wraps=apply_ctre_config
            ) as mock_apply:
                sensor = spec.build()
                self.assertEqual(sensor.device_id, 31)
                mock_apply.assert_called_once()
                self.assertTrue(mock_apply.call_args.kwargs.get("optimize_bus"))
                self.assertAlmostEqual(
                    sensor.get_absolute_position().get_applied_update_frequency(),
                    100.0,
                )
                self.assertAlmostEqual(
                    sensor.get_position().get_applied_update_frequency(),
                    100.0,
                )

            custom_sensor = CANcoderSpec(id=32, update_frequency_hz=50.0).build()
            self.assertAlmostEqual(
                custom_sensor.get_absolute_position().get_applied_update_frequency(),
                50.0,
            )
            self.assertAlmostEqual(
                custom_sensor.get_position().get_applied_update_frequency(),
                50.0,
            )

            unconfigured_sensor = CANcoderSpec(id=33, update_frequency_hz=None).build()
            self.assertLessEqual(
                unconfigured_sensor.get_absolute_position().get_applied_update_frequency(),
                4.0,
            )
        finally:
            for dev in (sensor, custom_sensor, unconfigured_sensor):
                if dev is not None and hasattr(dev, "close"):
                    dev.close()

        with self.assertRaises(ValueError):
            CANcoderSpec(id=31, sensor_direction="invalid").to_cancoder_config()

        with self.assertRaises(ValueError):
            CANcoderSpec(id=31, update_frequency_hz=0.0).build()

    def test_canrange_spec(self):
        spec = CANrangeSpec(
            id=48,
            canbus="rio",
            proximity_threshold_m=0.12,
            proximity_hysteresis_m=0.005,
            min_signal_strength=3000.0,
            name="HopperLeft",
        )
        cfg = spec.to_canrange_config()
        self.assertAlmostEqual(cfg.proximity_params.proximity_threshold, 0.12)
        self.assertAlmostEqual(cfg.proximity_params.proximity_hysteresis, 0.005)
        self.assertAlmostEqual(
            cfg.proximity_params.min_signal_strength_for_valid_measurement,
            3000.0,
        )

        sensor = None
        custom_sensor = None
        unconfigured_sensor = None
        try:
            with patch(
                "froglib.factories.apply_ctre_config", wraps=apply_ctre_config
            ) as mock_apply:
                sensor = spec.build()
                self.assertEqual(sensor.device_id, 48)
                mock_apply.assert_called_once()
                self.assertTrue(mock_apply.call_args.kwargs.get("optimize_bus"))
                self.assertAlmostEqual(
                    sensor.get_is_detected().get_applied_update_frequency(),
                    50.0,
                )
                self.assertAlmostEqual(
                    sensor.get_distance().get_applied_update_frequency(),
                    50.0,
                )

            custom_sensor = CANrangeSpec(id=49, update_frequency_hz=25.0).build()
            self.assertAlmostEqual(
                custom_sensor.get_is_detected().get_applied_update_frequency(),
                25.0,
            )
            self.assertAlmostEqual(
                custom_sensor.get_distance().get_applied_update_frequency(),
                25.0,
            )

            unconfigured_sensor = CANrangeSpec(id=50, update_frequency_hz=None).build()
            self.assertLessEqual(
                unconfigured_sensor.get_is_detected().get_applied_update_frequency(),
                4.0,
            )
        finally:
            for dev in (sensor, custom_sensor, unconfigured_sensor):
                if dev is not None and hasattr(dev, "close"):
                    dev.close()

        with self.assertRaises(ValueError):
            CANrangeSpec(id=48, update_frequency_hz=-5.0).build()

    def test_gyro_spec(self):
        pigeon = GyroSpec(gyro_type="pigeon2", id=39, canbus="rio").build()
        try:
            self.assertIsInstance(pigeon, FROGPigeonGyro)
            self.assertEqual(pigeon.device_id, 39)
        finally:
            if hasattr(pigeon, "close"):
                pigeon.close()

        navx_gyro = GyroSpec(gyro_type="navx").build()
        self.assertIsInstance(navx_gyro, FROGNavXGyro)

        with self.assertRaises(ValueError):
            GyroSpec(gyro_type="bno055").build()

    def test_camera_spec(self):
        cam = CameraSpec(
            name="OV9281-AprilTag1",
            translation_in=(-7.875, 11.9375, 17.1875),
            rotation_deg=(0.0, -20.0, 92.0),
        ).build()
        self.assertIsInstance(cam, FROGCameraConfig)
        self.assertEqual(cam.name, "OV9281-AprilTag1")
        self.assertAlmostEqual(cam.robotToCamera.translation().x, -7.875 * 0.0254)
        self.assertAlmostEqual(cam.robotToCamera.rotation().y, math.radians(-20.0))

        identity_cam = CameraSpec(name="Identity").build()
        self.assertAlmostEqual(identity_cam.robotToCamera.translation().x, 0.0)
        self.assertAlmostEqual(identity_cam.robotToCamera.rotation().z, 0.0)

        with self.assertRaises(ValueError):
            CameraSpec(
                name="Conflict",
                translation_m=(1.0, 0.0, 0.0),
                translation_in=(1.0, 0.0, 0.0),
            ).to_transform3d()

        with self.assertRaises(ValueError):
            CameraSpec(name="BadLen", translation_m=(1.0, 2.0)).to_transform3d()  # type: ignore

    def test_xbox_specs(self):
        driver = XboxDriverSpec(
            port=0,
            deadband=0.15,
            debounce_period=0.5,
            translation_slew=2.5,
            rot_slew=3.0,
        ).build()
        self.assertIsInstance(driver, FROGXboxDriver)
        self.assertEqual(driver.getHID().getPort(), 0)
        self.assertAlmostEqual(driver.deadband, 0.15)
        self.assertAlmostEqual(driver.debounce_period, 0.5)

        tactical = XboxTacticalSpec(port=1, deadband=0.12).build()
        self.assertIsInstance(tactical, FROGXboxTactical)
        self.assertEqual(tactical.getHID().getPort(), 1)
        self.assertAlmostEqual(tactical.deadband, 0.12)


if __name__ == "__main__":
    unittest.main()
