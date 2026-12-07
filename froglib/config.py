"""Declarative YAML configuration loader for FROGlib robot systems.

Hydrates YAML robot configuration files (with optional overlay files for
practice vs. competition robots) into typed FROGlib hardware specs
(``TalonFXSpec``, ``CANcoderSpec``, ``CANrangeSpec``, ``GyroSpec``,
``CameraSpec``, ``XboxDriverSpec``, ``XboxTacticalSpec``,
``SwerveChassisSpec``) while preserving arbitrary robot- and
subsystem-specific ``params`` dictionaries.

Example:
    ```python
    from froglib.config import RobotConfig

    cfg = RobotConfig.from_deploy("robot.yaml", overlay="practice.yaml")
    shooter_cfg = cfg.subsystem("shooter")
    left = shooter_cfg.motor("left_flywheel").build()
    right = shooter_cfg.motor("right_flywheel").build()
    ```
"""

from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence, TypeVar, Union

from froglib.factories import (
    CANcoderSpec,
    CANrangeSpec,
    CameraSpec,
    CurrentLimits,
    GyroSpec,
    MotionMagic,
    PIDGains,
    RotationControllerSpec,
    SoftwareLimits,
    SwerveChassisSpec,
    SwerveModuleSpec,
    TalonFXSpec,
    XboxDriverSpec,
    XboxTacticalSpec,
)
from froglib.utils import GearStage

_T = TypeVar("_T")
_MISSING = object()
_FEET_TO_METERS = 0.3048


class ConfigError(ValueError):
    """Raised when a YAML robot configuration fails schema or value validation."""


def deep_merge(base: dict[str, Any], overlay: Mapping[str, Any]) -> dict[str, Any]:
    """Recursively merges ``overlay`` onto a deep copy of ``base``.

    Nested mappings are merged recursively. Scalar values, lists, and ``None``
    values in ``overlay`` replace the corresponding value in ``base``.

    Args:
        base: Base configuration mapping.
        overlay: Override mapping applied on top of ``base``.

    Returns:
        dict[str, Any]: Newly allocated merged dictionary.
    """
    merged = deepcopy(base)
    for key, value in overlay.items():
        if (
            key in merged
            and isinstance(merged[key], dict)
            and isinstance(value, Mapping)
        ):
            merged[key] = deep_merge(merged[key], value)
        else:
            merged[key] = deepcopy(value)
    return merged


def _require_mapping(value: Any, path: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ConfigError(
            f"{path}: expected a mapping, got {type(value).__name__}"
        )
    return value


def _check_keys(
    data: Mapping[str, Any],
    allowed: set[str],
    path: str,
    required: set[str] = frozenset(),
) -> None:
    unknown = sorted(set(data.keys()) - allowed)
    if unknown:
        raise ConfigError(
            f"{path}: unknown key(s): {', '.join(unknown)}. "
            f"Allowed keys: {', '.join(sorted(allowed))}"
        )
    missing = sorted(required - set(data.keys()))
    if missing:
        raise ConfigError(f"{path}: missing required key(s): {', '.join(missing)}")


def _as_float(value: Any, path: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f"{path}: expected a number, got {type(value).__name__}")
    return float(value)


def _as_int(value: Any, path: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ConfigError(f"{path}: expected an integer, got {type(value).__name__}")
    return int(value)


def _as_bool(value: Any, path: str) -> bool:
    if not isinstance(value, bool):
        raise ConfigError(f"{path}: expected a boolean, got {type(value).__name__}")
    return value


def _as_str(value: Any, path: str) -> str:
    if not isinstance(value, str):
        raise ConfigError(f"{path}: expected a string, got {type(value).__name__}")
    return value


def _as_float_tuple(value: Any, length: int, path: str) -> tuple[float, ...]:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
        raise ConfigError(f"{path}: expected a list of {length} numbers")
    if len(value) != length:
        raise ConfigError(f"{path}: expected {length} elements, got {len(value)}")
    return tuple(_as_float(v, f"{path}[{i}]") for i, v in enumerate(value))


def _parse_pid_gains(raw: Any, path: str) -> PIDGains:
    data = _require_mapping(raw, path)
    _check_keys(
        data,
        {"k_p", "k_i", "k_d", "k_s", "k_v", "k_a", "k_g", "gravity_type"},
        path,
    )
    kwargs: dict[str, Any] = {}
    for key in ("k_p", "k_i", "k_d", "k_s", "k_v", "k_a", "k_g"):
        if key in data and data[key] is not None:
            kwargs[key] = _as_float(data[key], f"{path}.{key}")
    if "gravity_type" in data and data["gravity_type"] is not None:
        kwargs["gravity_type"] = _as_str(data["gravity_type"], f"{path}.gravity_type")
    return PIDGains(**kwargs)


def _parse_current_limits(raw: Any, path: str) -> CurrentLimits:
    data = _require_mapping(raw, path)
    _check_keys(
        data,
        {"supply_limit", "stator_limit", "supply_enable", "stator_enable"},
        path,
    )
    kwargs: dict[str, Any] = {}
    for key in ("supply_limit", "stator_limit"):
        if key in data:
            kwargs[key] = (
                None if data[key] is None else _as_float(data[key], f"{path}.{key}")
            )
    for key in ("supply_enable", "stator_enable"):
        if key in data:
            kwargs[key] = _as_bool(data[key], f"{path}.{key}")
    return CurrentLimits(**kwargs)


def _parse_motion_magic(raw: Any, path: str) -> MotionMagic:
    data = _require_mapping(raw, path)
    _check_keys(data, {"cruise_velocity", "acceleration", "jerk"}, path)
    kwargs: dict[str, Any] = {}
    for key in ("cruise_velocity", "acceleration", "jerk"):
        if key in data and data[key] is not None:
            kwargs[key] = _as_float(data[key], f"{path}.{key}")
    return MotionMagic(**kwargs)


def _parse_soft_limits(raw: Any, path: str) -> SoftwareLimits:
    data = _require_mapping(raw, path)
    _check_keys(data, {"forward", "reverse"}, path)
    kwargs: dict[str, Any] = {}
    for key in ("forward", "reverse"):
        if key in data:
            kwargs[key] = (
                None if data[key] is None else _as_float(data[key], f"{path}.{key}")
            )
    return SoftwareLimits(**kwargs)


def _parse_gearing(raw: Any, path: str) -> Union[str, list[GearStage]]:
    if isinstance(raw, str):
        return raw
    if isinstance(raw, Sequence) and not isinstance(raw, (str, bytes)):
        stages: list[GearStage] = []
        for idx, item in enumerate(raw):
            item_path = f"{path}[{idx}]"
            if isinstance(item, Sequence) and not isinstance(item, (str, bytes)):
                if len(item) != 2:
                    raise ConfigError(
                        f"{item_path}: expected [driving, driven] pair, got {len(item)} items"
                    )
                stages.append(
                    GearStage(
                        _as_int(item[0], f"{item_path}[0]"),
                        _as_int(item[1], f"{item_path}[1]"),
                    )
                )
            elif isinstance(item, Mapping):
                _check_keys(item, {"driving", "driven"}, item_path, {"driving", "driven"})
                stages.append(
                    GearStage(
                        _as_int(item["driving"], f"{item_path}.driving"),
                        _as_int(item["driven"], f"{item_path}.driven"),
                    )
                )
            else:
                raise ConfigError(
                    f"{item_path}: expected [driving, driven] or {{driving, driven}}"
                )
        return stages
    raise ConfigError(f"{path}: expected a gearing preset string or list of gear stages")


_TALON_ALLOWED_KEYS = {
    "id",
    "name",
    "canbus",
    "output",
    "signal_profile",
    "sensor_to_mechanism_ratio",
    "gearing",
    "wheel_diameter_m",
    "wheel_diameter_in",
    "current_limits",
    "slot0",
    "slot1",
    "motion_magic",
    "soft_limits",
    "continuous_wrap",
    "follower_of",
    "follower_alignment",
}


def _parse_talon_spec(
    raw: Any,
    path: str,
    default_canbus: str = "rio",
    default_name: str = "",
    require_id: bool = True,
) -> TalonFXSpec:
    data = _require_mapping(raw, path)
    required = {"id"} if require_id else set()
    _check_keys(data, _TALON_ALLOWED_KEYS, path, required)

    motor_id = _as_int(data["id"], f"{path}.id") if "id" in data else 0
    kwargs: dict[str, Any] = {
        "id": motor_id,
        "name": _as_str(data["name"], f"{path}.name") if "name" in data else default_name,
        "canbus": (
            _as_str(data["canbus"], f"{path}.canbus")
            if "canbus" in data
            else default_canbus
        ),
    }
    if "output" in data and data["output"] is not None:
        kwargs["output"] = _as_str(data["output"], f"{path}.output")
    if "signal_profile" in data and data["signal_profile"] is not None:
        kwargs["signal_profile"] = _as_str(
            data["signal_profile"], f"{path}.signal_profile"
        )
    if "sensor_to_mechanism_ratio" in data and data["sensor_to_mechanism_ratio"] is not None:
        kwargs["sensor_to_mechanism_ratio"] = _as_float(
            data["sensor_to_mechanism_ratio"], f"{path}.sensor_to_mechanism_ratio"
        )
    if "gearing" in data and data["gearing"] is not None:
        kwargs["gearing"] = _parse_gearing(data["gearing"], f"{path}.gearing")
    if "wheel_diameter_m" in data and data["wheel_diameter_m"] is not None:
        kwargs["wheel_diameter_m"] = _as_float(
            data["wheel_diameter_m"], f"{path}.wheel_diameter_m"
        )
    if "wheel_diameter_in" in data and data["wheel_diameter_in"] is not None:
        kwargs["wheel_diameter_in"] = _as_float(
            data["wheel_diameter_in"], f"{path}.wheel_diameter_in"
        )
    if "current_limits" in data and data["current_limits"] is not None:
        kwargs["current_limits"] = _parse_current_limits(
            data["current_limits"], f"{path}.current_limits"
        )
    if "slot0" in data and data["slot0"] is not None:
        kwargs["slot0"] = _parse_pid_gains(data["slot0"], f"{path}.slot0")
    if "slot1" in data and data["slot1"] is not None:
        kwargs["slot1"] = _parse_pid_gains(data["slot1"], f"{path}.slot1")
    if "motion_magic" in data and data["motion_magic"] is not None:
        kwargs["motion_magic"] = _parse_motion_magic(
            data["motion_magic"], f"{path}.motion_magic"
        )
    if "soft_limits" in data and data["soft_limits"] is not None:
        kwargs["soft_limits"] = _parse_soft_limits(
            data["soft_limits"], f"{path}.soft_limits"
        )
    if "continuous_wrap" in data:
        kwargs["continuous_wrap"] = _as_bool(
            data["continuous_wrap"], f"{path}.continuous_wrap"
        )
    if "follower_of" in data and data["follower_of"] is not None:
        kwargs["follower_of"] = _as_int(data["follower_of"], f"{path}.follower_of")
    if "follower_alignment" in data and data["follower_alignment"] is not None:
        kwargs["follower_alignment"] = _as_str(
            data["follower_alignment"], f"{path}.follower_alignment"
        )

    spec = TalonFXSpec(**kwargs)
    # Fail fast on conflicting ratio/gearing/wheel_diameter or invalid presets.
    try:
        spec.compute_sensor_to_mechanism_ratio()
    except (ValueError, TypeError) as exc:
        raise ConfigError(f"{path}: {exc}") from exc
    return spec


def _parse_cancoder_spec(
    raw: Any,
    path: str,
    default_canbus: str = "rio",
    default_name: str = "",
    require_id: bool = True,
) -> CANcoderSpec:
    data = _require_mapping(raw, path)
    allowed = {
        "id",
        "canbus",
        "magnet_offset",
        "discontinuity_point",
        "sensor_direction",
        "update_frequency_hz",
        "name",
    }
    _check_keys(data, allowed, path, {"id"} if require_id else set())
    kwargs: dict[str, Any] = {
        "id": _as_int(data["id"], f"{path}.id") if "id" in data else 0,
        "canbus": (
            _as_str(data["canbus"], f"{path}.canbus")
            if "canbus" in data
            else default_canbus
        ),
        "name": _as_str(data["name"], f"{path}.name") if "name" in data else default_name,
    }
    if "magnet_offset" in data and data["magnet_offset"] is not None:
        kwargs["magnet_offset"] = _as_float(data["magnet_offset"], f"{path}.magnet_offset")
    if "discontinuity_point" in data and data["discontinuity_point"] is not None:
        kwargs["discontinuity_point"] = _as_float(
            data["discontinuity_point"], f"{path}.discontinuity_point"
        )
    if "sensor_direction" in data and data["sensor_direction"] is not None:
        kwargs["sensor_direction"] = _as_str(
            data["sensor_direction"], f"{path}.sensor_direction"
        )
    if "update_frequency_hz" in data:
        kwargs["update_frequency_hz"] = (
            None
            if data["update_frequency_hz"] is None
            else _as_float(data["update_frequency_hz"], f"{path}.update_frequency_hz")
        )
    return CANcoderSpec(**kwargs)


def _parse_canrange_spec(
    raw: Any,
    path: str,
    default_canbus: str = "rio",
    default_name: str = "",
) -> CANrangeSpec:
    data = _require_mapping(raw, path)
    allowed = {
        "id",
        "canbus",
        "proximity_threshold_m",
        "proximity_hysteresis_m",
        "min_signal_strength",
        "update_frequency_hz",
        "name",
    }
    _check_keys(data, allowed, path, {"id"})
    kwargs: dict[str, Any] = {
        "id": _as_int(data["id"], f"{path}.id"),
        "canbus": (
            _as_str(data["canbus"], f"{path}.canbus")
            if "canbus" in data
            else default_canbus
        ),
        "name": _as_str(data["name"], f"{path}.name") if "name" in data else default_name,
    }
    if "proximity_threshold_m" in data and data["proximity_threshold_m"] is not None:
        kwargs["proximity_threshold_m"] = _as_float(
            data["proximity_threshold_m"], f"{path}.proximity_threshold_m"
        )
    if "proximity_hysteresis_m" in data and data["proximity_hysteresis_m"] is not None:
        kwargs["proximity_hysteresis_m"] = _as_float(
            data["proximity_hysteresis_m"], f"{path}.proximity_hysteresis_m"
        )
    if "min_signal_strength" in data:
        kwargs["min_signal_strength"] = (
            None
            if data["min_signal_strength"] is None
            else _as_float(data["min_signal_strength"], f"{path}.min_signal_strength")
        )
    if "update_frequency_hz" in data:
        kwargs["update_frequency_hz"] = (
            None
            if data["update_frequency_hz"] is None
            else _as_float(data["update_frequency_hz"], f"{path}.update_frequency_hz")
        )
    return CANrangeSpec(**kwargs)


def _parse_gyro_spec(
    raw: Any, path: str, default_canbus: str = "rio"
) -> GyroSpec:
    data = _require_mapping(raw, path)
    _check_keys(data, {"gyro_type", "id", "canbus"}, path)
    kwargs: dict[str, Any] = {
        "canbus": (
            _as_str(data["canbus"], f"{path}.canbus")
            if "canbus" in data
            else default_canbus
        )
    }
    if "gyro_type" in data and data["gyro_type"] is not None:
        kwargs["gyro_type"] = _as_str(data["gyro_type"], f"{path}.gyro_type")
    if "id" in data and data["id"] is not None:
        kwargs["id"] = _as_int(data["id"], f"{path}.id")
    return GyroSpec(**kwargs)


def _parse_camera_spec(raw: Any, path: str, default_name: Optional[str] = None) -> CameraSpec:
    data = _require_mapping(raw, path)
    allowed = {"name", "translation_m", "translation_in", "rotation_rad", "rotation_deg"}
    required = set() if default_name is not None else {"name"}
    _check_keys(data, allowed, path, required)
    name = _as_str(data["name"], f"{path}.name") if "name" in data else str(default_name)
    kwargs: dict[str, Any] = {"name": name}
    for key in ("translation_m", "translation_in", "rotation_rad", "rotation_deg"):
        if key in data and data[key] is not None:
            kwargs[key] = _as_float_tuple(data[key], 3, f"{path}.{key}")
    spec = CameraSpec(**kwargs)
    try:
        spec.to_transform3d()
    except ValueError as exc:
        raise ConfigError(f"{path}: {exc}") from exc
    return spec


def _parse_xbox_driver_spec(raw: Any, path: str) -> XboxDriverSpec:
    data = _require_mapping(raw, path)
    _check_keys(
        data,
        {"port", "deadband", "debounce_period", "translation_slew", "rot_slew"},
        path,
    )
    kwargs: dict[str, Any] = {}
    if "port" in data:
        kwargs["port"] = _as_int(data["port"], f"{path}.port")
    for key in ("deadband", "debounce_period", "translation_slew", "rot_slew"):
        if key in data and data[key] is not None:
            kwargs[key] = _as_float(data[key], f"{path}.{key}")
    return XboxDriverSpec(**kwargs)


def _parse_xbox_tactical_spec(raw: Any, path: str) -> XboxTacticalSpec:
    data = _require_mapping(raw, path)
    _check_keys(data, {"port", "deadband"}, path)
    kwargs: dict[str, Any] = {}
    if "port" in data:
        kwargs["port"] = _as_int(data["port"], f"{path}.port")
    if "deadband" in data and data["deadband"] is not None:
        kwargs["deadband"] = _as_float(data["deadband"], f"{path}.deadband")
    return XboxTacticalSpec(**kwargs)


def _parse_rotation_controller_spec(raw: Any, path: str) -> RotationControllerSpec:
    data = _require_mapping(raw, path)
    _check_keys(
        data,
        {
            "k_p",
            "k_i",
            "k_d",
            "max_velocity",
            "max_accel",
            "max_velocity_rps",
            "max_accel_rps2",
        },
        path,
    )
    if "max_velocity" in data and "max_velocity_rps" in data:
        raise ConfigError(f"{path}: specify either max_velocity or max_velocity_rps, not both")
    if "max_accel" in data and "max_accel_rps2" in data:
        raise ConfigError(f"{path}: specify either max_accel or max_accel_rps2, not both")

    kwargs: dict[str, Any] = {}
    for key in ("k_p", "k_i", "k_d"):
        if key in data and data[key] is not None:
            kwargs[key] = _as_float(data[key], f"{path}.{key}")
    if "max_velocity" in data and data["max_velocity"] is not None:
        kwargs["max_velocity"] = _as_float(data["max_velocity"], f"{path}.max_velocity")
    elif "max_velocity_rps" in data and data["max_velocity_rps"] is not None:
        kwargs["max_velocity"] = _as_float(
            data["max_velocity_rps"], f"{path}.max_velocity_rps"
        ) * math.tau
    if "max_accel" in data and data["max_accel"] is not None:
        kwargs["max_accel"] = _as_float(data["max_accel"], f"{path}.max_accel")
    elif "max_accel_rps2" in data and data["max_accel_rps2"] is not None:
        kwargs["max_accel"] = _as_float(
            data["max_accel_rps2"], f"{path}.max_accel_rps2"
        ) * math.tau
    return RotationControllerSpec(**kwargs)


def _parse_swerve_module_spec(
    name: str,
    raw: Any,
    path: str,
    default_canbus: str,
) -> SwerveModuleSpec:
    data = _require_mapping(raw, path)
    allowed = {
        "name",
        "drive_id",
        "steer_id",
        "cancoder_id",
        "magnet_offset",
        "location_m",
        "location_in",
        "drive_motor",
        "steer_motor",
        "cancoder",
        "wheel_diameter_m",
        "wheel_diameter_in",
    }
    _check_keys(data, allowed, path, {"drive_id", "steer_id", "cancoder_id"})
    kwargs: dict[str, Any] = {
        "name": _as_str(data["name"], f"{path}.name") if "name" in data else name,
        "drive_id": _as_int(data["drive_id"], f"{path}.drive_id"),
        "steer_id": _as_int(data["steer_id"], f"{path}.steer_id"),
        "cancoder_id": _as_int(data["cancoder_id"], f"{path}.cancoder_id"),
    }
    if "magnet_offset" in data and data["magnet_offset"] is not None:
        kwargs["magnet_offset"] = _as_float(data["magnet_offset"], f"{path}.magnet_offset")
    if "location_m" in data and data["location_m"] is not None:
        kwargs["location_m"] = _as_float_tuple(data["location_m"], 2, f"{path}.location_m")
    if "location_in" in data and data["location_in"] is not None:
        kwargs["location_in"] = _as_float_tuple(
            data["location_in"], 2, f"{path}.location_in"
        )
    if "drive_motor" in data and data["drive_motor"] is not None:
        kwargs["drive_motor"] = _parse_talon_spec(
            data["drive_motor"],
            f"{path}.drive_motor",
            default_canbus=default_canbus,
            require_id=False,
        )
    if "steer_motor" in data and data["steer_motor"] is not None:
        kwargs["steer_motor"] = _parse_talon_spec(
            data["steer_motor"],
            f"{path}.steer_motor",
            default_canbus=default_canbus,
            require_id=False,
        )
    if "cancoder" in data and data["cancoder"] is not None:
        kwargs["cancoder"] = _parse_cancoder_spec(
            data["cancoder"],
            f"{path}.cancoder",
            default_canbus=default_canbus,
            require_id=False,
        )
    if "wheel_diameter_m" in data and data["wheel_diameter_m"] is not None:
        kwargs["wheel_diameter_m"] = _as_float(
            data["wheel_diameter_m"], f"{path}.wheel_diameter_m"
        )
    if "wheel_diameter_in" in data and data["wheel_diameter_in"] is not None:
        kwargs["wheel_diameter_in"] = _as_float(
            data["wheel_diameter_in"], f"{path}.wheel_diameter_in"
        )
    return SwerveModuleSpec(**kwargs)


def _parse_swerve_spec(
    raw: Any, path: str, default_canbus: str = "rio"
) -> SwerveChassisSpec:
    data = _require_mapping(raw, path)
    allowed = {
        "canbus",
        "wheel_base_in",
        "track_width_in",
        "wheel_base_m",
        "track_width_m",
        "wheel_diameter_in",
        "wheel_diameter_m",
        "max_speed_mps",
        "max_speed_fps",
        "max_rotation_rad_s",
        "max_rotation_rps",
        "parent_nt",
        "gyro",
        "rotation_controller",
        "drive_motor",
        "steer_motor",
        "cancoder",
        "module",
        "modules",
    }
    _check_keys(data, allowed, path)

    if "max_speed_mps" in data and "max_speed_fps" in data:
        raise ConfigError(f"{path}: specify either max_speed_mps or max_speed_fps, not both")
    if "max_rotation_rad_s" in data and "max_rotation_rps" in data:
        raise ConfigError(
            f"{path}: specify either max_rotation_rad_s or max_rotation_rps, not both"
        )
    if "module" in data and "modules" in data:
        raise ConfigError(f"{path}: specify either 'module' or 'modules', not both")

    canbus = (
        _as_str(data["canbus"], f"{path}.canbus")
        if "canbus" in data and data["canbus"] is not None
        else default_canbus
    )
    kwargs: dict[str, Any] = {}
    for key in (
        "wheel_base_in",
        "track_width_in",
        "wheel_base_m",
        "track_width_m",
        "wheel_diameter_in",
        "wheel_diameter_m",
    ):
        if key in data and data[key] is not None:
            kwargs[key] = _as_float(data[key], f"{path}.{key}")

    if "max_speed_mps" in data and data["max_speed_mps"] is not None:
        kwargs["max_speed_mps"] = _as_float(data["max_speed_mps"], f"{path}.max_speed_mps")
    elif "max_speed_fps" in data and data["max_speed_fps"] is not None:
        kwargs["max_speed_mps"] = (
            _as_float(data["max_speed_fps"], f"{path}.max_speed_fps") * _FEET_TO_METERS
        )

    if "max_rotation_rad_s" in data and data["max_rotation_rad_s"] is not None:
        kwargs["max_rotation_rad_s"] = _as_float(
            data["max_rotation_rad_s"], f"{path}.max_rotation_rad_s"
        )
    elif "max_rotation_rps" in data and data["max_rotation_rps"] is not None:
        kwargs["max_rotation_rad_s"] = (
            _as_float(data["max_rotation_rps"], f"{path}.max_rotation_rps") * math.tau
        )

    if "parent_nt" in data and data["parent_nt"] is not None:
        kwargs["parent_nt"] = _as_str(data["parent_nt"], f"{path}.parent_nt")
    if "gyro" in data and data["gyro"] is not None:
        kwargs["gyro"] = _parse_gyro_spec(data["gyro"], f"{path}.gyro", default_canbus=canbus)
    if "rotation_controller" in data and data["rotation_controller"] is not None:
        kwargs["rotation_controller"] = _parse_rotation_controller_spec(
            data["rotation_controller"], f"{path}.rotation_controller"
        )
    if "drive_motor" in data and data["drive_motor"] is not None:
        kwargs["drive_motor"] = _parse_talon_spec(
            data["drive_motor"],
            f"{path}.drive_motor",
            default_canbus=canbus,
            require_id=False,
        )
    if "steer_motor" in data and data["steer_motor"] is not None:
        kwargs["steer_motor"] = _parse_talon_spec(
            data["steer_motor"],
            f"{path}.steer_motor",
            default_canbus=canbus,
            require_id=False,
        )
    if "cancoder" in data and data["cancoder"] is not None:
        kwargs["cancoder"] = _parse_cancoder_spec(
            data["cancoder"],
            f"{path}.cancoder",
            default_canbus=canbus,
            require_id=False,
        )

    raw_modules = data.get("module") if "module" in data else data.get("modules")
    if raw_modules is not None:
        mod_key = "module" if "module" in data else "modules"
        mod_map = _require_mapping(raw_modules, f"{path}.{mod_key}")
        kwargs["modules"] = tuple(
            _parse_swerve_module_spec(
                str(mname), mraw, f"{path}.{mod_key}.{mname}", default_canbus=canbus
            )
            for mname, mraw in mod_map.items()
        )

    return SwerveChassisSpec(**kwargs)


def _normalize_device_map(
    raw: Any,
    path: str,
    inline_marker_keys: set[str],
) -> dict[str, Mapping[str, Any]]:
    """Normalizes a singular device node into a ``{name: mapping}`` dict.

    Supports both an inline single-device mapping (detected via ``inline_marker_keys``)
    and a mapping of ``{device_name: device_mapping}``.
    """
    data = _require_mapping(raw, path)
    if any(k in data for k in inline_marker_keys):
        return {"default": data}
    return {
        str(name): _require_mapping(val, f"{path}.{name}")
        for name, val in data.items()
    }


def _parse_subsystem_motors(
    raw: Any, path: str, default_canbus: str
) -> dict[str, TalonFXSpec]:
    motor_entries = _normalize_device_map(raw, path, {"id", "follow"})

    leaders: dict[str, TalonFXSpec] = {}
    pending_followers: list[tuple[str, Mapping[str, Any], str]] = []

    for name, entry in motor_entries.items():
        entry_path = f"{path}.{name}"
        if "follow" in entry:
            pending_followers.append((name, entry, entry_path))
        else:
            default_label = "" if name == "default" else name
            leaders[name] = _parse_talon_spec(
                entry,
                entry_path,
                default_canbus=default_canbus,
                default_name=default_label,
                require_id=True,
            )

    result = dict(leaders)
    for name, entry, entry_path in pending_followers:
        _check_keys(
            entry,
            {"id", "name", "follow", "alignment", "signal_profile"},
            entry_path,
            {"id", "follow"},
        )
        leader_name = _as_str(entry["follow"], f"{entry_path}.follow")
        if leader_name not in leaders:
            if leader_name in dict((n, True) for n, _, _ in pending_followers):
                raise ConfigError(
                    f"{entry_path}.follow: cannot follow another follower {leader_name!r}"
                )
            available = ", ".join(sorted(leaders)) or "(none)"
            raise ConfigError(
                f"{entry_path}.follow: unknown leader motor {leader_name!r}. "
                f"Available motors: {available}"
            )
        follower_id = _as_int(entry["id"], f"{entry_path}.id")
        follower_name = (
            _as_str(entry["name"], f"{entry_path}.name")
            if "name" in entry
            else ("" if name == "default" else name)
        )
        alignment = (
            _as_str(entry["alignment"], f"{entry_path}.alignment")
            if "alignment" in entry and entry["alignment"] is not None
            else "aligned"
        )
        sig_profile = (
            _as_str(entry["signal_profile"], f"{entry_path}.signal_profile")
            if "signal_profile" in entry and entry["signal_profile"] is not None
            else "FOLLOWER"
        )
        result[name] = leaders[leader_name].as_follower(
            id=follower_id,
            name=follower_name,
            alignment=alignment,
            signal_profile=sig_profile,
        )

    return result


def _lookup_device(
    devices: dict[str, _T],
    name: Optional[str],
    kind: str,
    subsystem_name: str,
) -> _T:
    if name is None:
        if len(devices) == 1:
            return next(iter(devices.values()))
        if not devices:
            raise ConfigError(
                f"Subsystem {subsystem_name!r} has no {kind} configured"
            )
        available = ", ".join(sorted(devices))
        raise ConfigError(
            f"Subsystem {subsystem_name!r} has multiple {kind}s ({available}); "
            f"pass a name to .{kind}(name)"
        )
    if name not in devices:
        available = ", ".join(sorted(devices)) or "(none)"
        raise ConfigError(
            f"Subsystem {subsystem_name!r}: unknown {kind} {name!r}. "
            f"Available: {available}"
        )
    return devices[name]


@dataclass
class SubsystemConfig:
    """Typed hardware and parameter configuration for a single robot subsystem.

    Attributes:
        name: Subsystem key name from YAML (e.g. ``"shooter"``).
        motors: Mapping of motor name to ``TalonFXSpec``.
        cancoders: Mapping of CANcoder name to ``CANcoderSpec``.
        canranges: Mapping of CANrange name to ``CANrangeSpec``.
        gyros: Mapping of gyro name to ``GyroSpec``.
        params: Arbitrary subsystem-specific tuning/constant values.
    """

    name: str
    motors: dict[str, TalonFXSpec] = field(default_factory=dict)
    cancoders: dict[str, CANcoderSpec] = field(default_factory=dict)
    canranges: dict[str, CANrangeSpec] = field(default_factory=dict)
    gyros: dict[str, GyroSpec] = field(default_factory=dict)
    params: dict[str, Any] = field(default_factory=dict)

    def motor(self, name: Optional[str] = None) -> TalonFXSpec:
        """Returns a ``TalonFXSpec`` by name, or the sole motor if ``name`` is omitted."""
        return _lookup_device(self.motors, name, "motor", self.name)

    def cancoder(self, name: Optional[str] = None) -> CANcoderSpec:
        """Returns a ``CANcoderSpec`` by name, or the sole CANcoder if ``name`` is omitted."""
        return _lookup_device(self.cancoders, name, "cancoder", self.name)

    def canrange(self, name: Optional[str] = None) -> CANrangeSpec:
        """Returns a ``CANrangeSpec`` by name, or the sole CANrange if ``name`` is omitted."""
        return _lookup_device(self.canranges, name, "canrange", self.name)

    def gyro(self, name: Optional[str] = None) -> GyroSpec:
        """Returns a ``GyroSpec`` by name, or the sole gyro if ``name`` is omitted."""
        return _lookup_device(self.gyros, name, "gyro", self.name)

    def param(self, key: str, default: Any = _MISSING) -> Any:
        """Returns a subsystem parameter value by key, or ``default`` if provided."""
        if key in self.params:
            return self.params[key]
        if default is not _MISSING:
            return default
        available = ", ".join(sorted(self.params)) or "(none)"
        raise ConfigError(
            f"Subsystem {self.name!r}: missing param {key!r}. Available: {available}"
        )


def _parse_subsystem_config(
    name: str, raw: Any, path: str, default_canbus: str
) -> SubsystemConfig:
    data = _require_mapping(raw, path)
    allowed = {"canbus", "motor", "cancoder", "canrange", "gyro", "params"}
    _check_keys(data, allowed, path)

    canbus = (
        _as_str(data["canbus"], f"{path}.canbus")
        if "canbus" in data and data["canbus"] is not None
        else default_canbus
    )

    motors: dict[str, TalonFXSpec] = {}
    if "motor" in data and data["motor"] is not None:
        motors = _parse_subsystem_motors(data["motor"], f"{path}.motor", canbus)

    cancoders: dict[str, CANcoderSpec] = {}
    if "cancoder" in data and data["cancoder"] is not None:
        for cname, centry in _normalize_device_map(
            data["cancoder"], f"{path}.cancoder", {"id"}
        ).items():
            cancoders[cname] = _parse_cancoder_spec(
                centry,
                f"{path}.cancoder.{cname}",
                default_canbus=canbus,
                default_name="" if cname == "default" else cname,
            )

    canranges: dict[str, CANrangeSpec] = {}
    if "canrange" in data and data["canrange"] is not None:
        for rname, rentry in _normalize_device_map(
            data["canrange"], f"{path}.canrange", {"id"}
        ).items():
            canranges[rname] = _parse_canrange_spec(
                rentry,
                f"{path}.canrange.{rname}",
                default_canbus=canbus,
                default_name="" if rname == "default" else rname,
            )

    gyros: dict[str, GyroSpec] = {}
    if "gyro" in data and data["gyro"] is not None:
        for gname, gentry in _normalize_device_map(
            data["gyro"], f"{path}.gyro", {"id", "gyro_type"}
        ).items():
            gyros[gname] = _parse_gyro_spec(
                gentry, f"{path}.gyro.{gname}", default_canbus=canbus
            )

    params: dict[str, Any] = {}
    if "params" in data and data["params"] is not None:
        params = deepcopy(dict(_require_mapping(data["params"], f"{path}.params")))

    return SubsystemConfig(
        name=name,
        motors=motors,
        cancoders=cancoders,
        canranges=canranges,
        gyros=gyros,
        params=params,
    )


def _load_yaml_file(path: Union[str, Path]) -> dict[str, Any]:
    try:
        import yaml
    except ImportError as exc:
        raise ConfigError(
            "PyYAML is required to load YAML configuration files. "
            "Install it with `pip install pyyaml`."
        ) from exc

    file_path = Path(path)
    if not file_path.is_file():
        raise ConfigError(f"Robot config YAML not found: {file_path}")
    with file_path.open("r", encoding="utf-8") as fh:
        loaded = yaml.safe_load(fh)
    if loaded is None:
        return {}
    if not isinstance(loaded, dict):
        raise ConfigError(
            f"{file_path}: top-level YAML document must be a mapping, "
            f"got {type(loaded).__name__}"
        )
    return loaded


def _resolve_deploy_dir() -> Path:
    try:
        import wpilib

        return Path(wpilib.getDeployDirectory())
    except Exception:
        return Path("deploy")


@dataclass
class RobotConfig:
    """Top-level declarative robot configuration loaded from YAML.

    Attributes:
        canbus: Default CAN bus name inherited by devices that do not specify one.
        driver: Optional ``XboxDriverSpec`` from ``controller.driver``.
        tactical: Optional ``XboxTacticalSpec`` from ``controller.tactical``.
        cameras: List of ``CameraSpec`` definitions from ``camera``.
        swerve: Optional ``SwerveChassisSpec`` from ``swerve``.
        subsystems: Mapping of subsystem name to ``SubsystemConfig``.
        params: Arbitrary top-level robot parameters.
    """

    canbus: str = "rio"
    driver: Optional[XboxDriverSpec] = None
    tactical: Optional[XboxTacticalSpec] = None
    cameras: list[CameraSpec] = field(default_factory=list)
    swerve: Optional[SwerveChassisSpec] = None
    subsystems: dict[str, SubsystemConfig] = field(default_factory=dict)
    params: dict[str, Any] = field(default_factory=dict)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> RobotConfig:
        """Validates and hydrates a ``RobotConfig`` from a parsed YAML dictionary."""
        root = _require_mapping(data, "<root>")
        allowed = {
            "canbus",
            "controller",
            "camera",
            "swerve",
            "subsystem",
            "params",
        }
        _check_keys(root, allowed, "<root>")

        canbus = (
            _as_str(root["canbus"], "canbus")
            if "canbus" in root and root["canbus"] is not None
            else "rio"
        )

        driver: Optional[XboxDriverSpec] = None
        tactical: Optional[XboxTacticalSpec] = None
        if "controller" in root and root["controller"] is not None:
            ctrl = _require_mapping(root["controller"], "controller")
            _check_keys(ctrl, {"driver", "tactical"}, "controller")
            if "driver" in ctrl and ctrl["driver"] is not None:
                driver = _parse_xbox_driver_spec(ctrl["driver"], "controller.driver")
            if "tactical" in ctrl and ctrl["tactical"] is not None:
                tactical = _parse_xbox_tactical_spec(
                    ctrl["tactical"], "controller.tactical"
                )

        cameras: list[CameraSpec] = []
        if "camera" in root and root["camera"] is not None:
            raw_cam = root["camera"]
            if isinstance(raw_cam, list):
                for idx, entry in enumerate(raw_cam):
                    cameras.append(_parse_camera_spec(entry, f"camera[{idx}]"))
            elif isinstance(raw_cam, Mapping):
                if "name" in raw_cam:
                    cameras.append(_parse_camera_spec(raw_cam, "camera"))
                else:
                    for cname, entry in raw_cam.items():
                        cameras.append(
                            _parse_camera_spec(
                                entry, f"camera.{cname}", default_name=str(cname)
                            )
                        )
            else:
                raise ConfigError(
                    f"camera: expected a list or mapping, got {type(raw_cam).__name__}"
                )

        swerve: Optional[SwerveChassisSpec] = None
        if "swerve" in root and root["swerve"] is not None:
            swerve = _parse_swerve_spec(root["swerve"], "swerve", default_canbus=canbus)

        subsystems: dict[str, SubsystemConfig] = {}
        if "subsystem" in root and root["subsystem"] is not None:
            subs = _require_mapping(root["subsystem"], "subsystem")
            for sub_name, sub_raw in subs.items():
                subsystems[str(sub_name)] = _parse_subsystem_config(
                    str(sub_name),
                    sub_raw,
                    f"subsystem.{sub_name}",
                    default_canbus=canbus,
                )

        params: dict[str, Any] = {}
        if "params" in root and root["params"] is not None:
            params = deepcopy(dict(_require_mapping(root["params"], "params")))

        return cls(
            canbus=canbus,
            driver=driver,
            tactical=tactical,
            cameras=cameras,
            swerve=swerve,
            subsystems=subsystems,
            params=params,
        )

    @classmethod
    def from_yaml(
        cls,
        path: Union[str, Path],
        overlay: Optional[Union[str, Path, Sequence[Union[str, Path]]]] = None,
    ) -> RobotConfig:
        """Loads a ``RobotConfig`` from a YAML file with optional overlay file(s).

        Args:
            path: Path to the base YAML configuration file.
            overlay: Optional path or sequence of paths whose mappings are
                deep-merged on top of the base configuration in order (e.g.,
                a practice-bot override file).

        Returns:
            RobotConfig: Validated robot configuration.
        """
        merged = _load_yaml_file(path)
        if overlay is not None:
            overlays = (
                [overlay] if isinstance(overlay, (str, Path)) else list(overlay)
            )
            for ov_path in overlays:
                merged = deep_merge(merged, _load_yaml_file(ov_path))
        return cls.from_dict(merged)

    @classmethod
    def from_deploy(
        cls,
        filename: str = "robot.yaml",
        overlay: Optional[Union[str, Sequence[str]]] = None,
        deploy_dir: Optional[Union[str, Path]] = None,
    ) -> RobotConfig:
        """Loads a ``RobotConfig`` from the WPILib deploy directory.

        Args:
            filename: Base YAML filename inside the deploy directory.
                Defaults to ``"robot.yaml"``.
            overlay: Optional overlay filename(s) inside the deploy directory.
            deploy_dir: Optional explicit deploy directory path (defaults to
                ``wpilib.getDeployDirectory()``).

        Returns:
            RobotConfig: Validated robot configuration.
        """
        base_dir = Path(deploy_dir) if deploy_dir is not None else _resolve_deploy_dir()
        base_path = base_dir / filename
        overlay_paths: Optional[list[Path]] = None
        if overlay is not None:
            names = [overlay] if isinstance(overlay, str) else list(overlay)
            overlay_paths = [base_dir / n for n in names]
        return cls.from_yaml(base_path, overlay=overlay_paths)

    def subsystem(self, name: str) -> SubsystemConfig:
        """Returns a ``SubsystemConfig`` by name."""
        if name not in self.subsystems:
            available = ", ".join(sorted(self.subsystems)) or "(none)"
            raise ConfigError(
                f"Unknown subsystem {name!r}. Available subsystems: {available}"
            )
        return self.subsystems[name]

    def camera(self, name: str) -> CameraSpec:
        """Returns a ``CameraSpec`` matching ``name``."""
        for cam in self.cameras:
            if cam.name == name:
                return cam
        available = ", ".join(c.name for c in self.cameras) or "(none)"
        raise ConfigError(
            f"Unknown camera {name!r}. Available cameras: {available}"
        )

    def param(self, key: str, default: Any = _MISSING) -> Any:
        """Returns a top-level robot parameter value by key, or ``default`` if provided."""
        if key in self.params:
            return self.params[key]
        if default is not _MISSING:
            return default
        available = ", ".join(sorted(self.params)) or "(none)"
        raise ConfigError(f"Missing robot param {key!r}. Available: {available}")
