"""Declarative YAML configuration loader for FROGlib robot systems.

Hydrates YAML robot configuration files (with optional profile overlays for
practice vs. competition robots) into typed FROGlib hardware specs while
preserving arbitrary robot- and subsystem-specific ``params`` dictionaries.

Example:
    ```python
    from froglib.config import RobotConfig

    cfg = RobotConfig.from_deploy("robot.yaml", overlay="practice.yaml")
    shooter = cfg.subsystem("shooter")
    left = shooter.motor("left_flywheel").build()
    right = shooter.motor("right_flywheel").build()
    ```
"""

from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Sequence, TypeVar, Union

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
from froglib.swerve_specs import (
    RotationControllerSpec,
    SwerveChassisSpec,
    SwerveModuleSpec,
)
from froglib.utils import GearStage

T = TypeVar("T")
FieldParser = Callable[[Any, str], Any]

_MISSING = object()


class ConfigError(ValueError):
    """Raised when a YAML robot configuration fails structural or type validation."""


def deep_merge(base: Mapping[str, Any], overlay: Mapping[str, Any]) -> dict[str, Any]:
    """Recursively merges ``overlay`` onto a deep copy of ``base``.

    Nested mappings merge key-by-key; scalars, lists, and ``None`` replace.
    """
    result = deepcopy(dict(base))
    for key, value in overlay.items():
        if key in result and isinstance(result[key], Mapping) and isinstance(value, Mapping):
            result[key] = deep_merge(result[key], value)
        else:
            result[key] = deepcopy(value)
    return result


# ------------------------------------------------------------------------------
# Primitive & Schema-Driven Field Parsers
# ------------------------------------------------------------------------------


def _require_mapping(value: Any, path: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ConfigError(f"{path}: expected a mapping, got {type(value).__name__}")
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
    missing = sorted(k for k in required if k not in data or data[k] is None)
    if missing:
        raise ConfigError(f"{path}: missing required key(s): {', '.join(missing)}")


def _as_float(value: Any, path: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f"{path}: expected a number, got {type(value).__name__}")
    return float(value)


def _as_int(value: Any, path: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ConfigError(f"{path}: expected an integer, got {type(value).__name__}")
    return value


def _as_bool(value: Any, path: str) -> bool:
    if not isinstance(value, bool):
        raise ConfigError(f"{path}: expected a boolean, got {type(value).__name__}")
    return value


def _as_str(value: Any, path: str) -> str:
    if not isinstance(value, str):
        raise ConfigError(f"{path}: expected a string, got {type(value).__name__}")
    return value


def _vec(length: int) -> FieldParser:
    def _parse(value: Any, path: str) -> tuple[float, ...]:
        if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
            raise ConfigError(
                f"{path}: expected a list of {length} numbers, got {type(value).__name__}"
            )
        if len(value) != length:
            raise ConfigError(f"{path}: expected {length} elements, got {len(value)}")
        return tuple(_as_float(item, f"{path}[{i}]") for i, item in enumerate(value))

    return _parse


def _parse_fields(
    raw: Any,
    path: str,
    parsers: Mapping[str, FieldParser],
    *,
    required: set[str] = frozenset(),
    defaults: Optional[Mapping[str, Any]] = None,
    nullable: set[str] = frozenset(),
) -> dict[str, Any]:
    """Validates keys and parses fields of a YAML mapping using a declarative schema."""
    data = _require_mapping(raw, path)
    _check_keys(data, set(parsers.keys()), path, required)
    kwargs: dict[str, Any] = dict(defaults) if defaults else {}
    for key, parser in parsers.items():
        if key not in data:
            continue
        value = data[key]
        if value is None:
            if key in nullable:
                kwargs[key] = None
            continue
        kwargs[key] = parser(value, f"{path}.{key}")
    return kwargs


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
                parsed = _parse_fields(
                    item,
                    item_path,
                    {"driving": _as_int, "driven": _as_int},
                    required={"driving", "driven"},
                )
                stages.append(GearStage(parsed["driving"], parsed["driven"]))
            else:
                raise ConfigError(
                    f"{item_path}: expected [driving, driven] or {{driving, driven}}"
                )
        return stages
    raise ConfigError(f"{path}: expected a gearing preset string or list of gear stages")


# ------------------------------------------------------------------------------
# Spec Schemas & Parsers
# ------------------------------------------------------------------------------

_PID_SCHEMA: dict[str, FieldParser] = {
    "k_p": _as_float,
    "k_i": _as_float,
    "k_d": _as_float,
    "k_s": _as_float,
    "k_v": _as_float,
    "k_a": _as_float,
    "k_g": _as_float,
    "gravity_type": _as_str,
}

_CURRENT_LIMITS_SCHEMA: dict[str, FieldParser] = {
    "supply_limit": _as_float,
    "stator_limit": _as_float,
    "supply_enable": _as_bool,
    "stator_enable": _as_bool,
}

_MOTION_MAGIC_SCHEMA: dict[str, FieldParser] = {
    "cruise_velocity": _as_float,
    "acceleration": _as_float,
    "jerk": _as_float,
}

_SOFT_LIMITS_SCHEMA: dict[str, FieldParser] = {
    "forward": _as_float,
    "reverse": _as_float,
}

_TALON_SCHEMA: dict[str, FieldParser] = {
    "id": _as_int,
    "name": _as_str,
    "canbus": _as_str,
    "output": _as_str,
    "signal_profile": _as_str,
    "sensor_to_mechanism_ratio": _as_float,
    "gearing": _parse_gearing,
    "wheel_diameter_m": _as_float,
    "wheel_diameter_in": _as_float,
    "current_limits": lambda v, p: CurrentLimits(**_parse_fields(v, p, _CURRENT_LIMITS_SCHEMA)),
    "slot0": lambda v, p: PIDGains(**_parse_fields(v, p, _PID_SCHEMA)),
    "slot1": lambda v, p: PIDGains(**_parse_fields(v, p, _PID_SCHEMA)),
    "motion_magic": lambda v, p: MotionMagic(**_parse_fields(v, p, _MOTION_MAGIC_SCHEMA)),
    "soft_limits": lambda v, p: SoftwareLimits(**_parse_fields(v, p, _SOFT_LIMITS_SCHEMA)),
    "continuous_wrap": _as_bool,
    "follower_of": _as_int,
    "follower_alignment": _as_str,
}

_CANCODER_SCHEMA: dict[str, FieldParser] = {
    "id": _as_int,
    "canbus": _as_str,
    "magnet_offset": _as_float,
    "discontinuity_point": _as_float,
    "sensor_direction": _as_str,
    "update_frequency_hz": _as_float,
    "name": _as_str,
}

_CANRANGE_SCHEMA: dict[str, FieldParser] = {
    "id": _as_int,
    "canbus": _as_str,
    "proximity_threshold_m": _as_float,
    "proximity_hysteresis_m": _as_float,
    "min_signal_strength": _as_float,
    "update_frequency_hz": _as_float,
    "name": _as_str,
}

_GYRO_SCHEMA: dict[str, FieldParser] = {
    "gyro_type": _as_str,
    "id": _as_int,
    "canbus": _as_str,
}

_CAMERA_SCHEMA: dict[str, FieldParser] = {
    "name": _as_str,
    "translation_m": _vec(3),
    "translation_in": _vec(3),
    "rotation_rad": _vec(3),
    "rotation_deg": _vec(3),
}

_XBOX_DRIVER_SCHEMA: dict[str, FieldParser] = {
    "port": _as_int,
    "deadband": _as_float,
    "debounce_period": _as_float,
    "translation_slew": _as_float,
    "rot_slew": _as_float,
}

_XBOX_TACTICAL_SCHEMA: dict[str, FieldParser] = {
    "port": _as_int,
    "deadband": _as_float,
}

_ROTATION_CTRL_SCHEMA: dict[str, FieldParser] = {
    "k_p": _as_float,
    "k_i": _as_float,
    "k_d": _as_float,
    "max_velocity": _as_float,
    "max_accel": _as_float,
    "max_velocity_rps": _as_float,
    "max_accel_rps2": _as_float,
}


def _parse_talon_spec(
    raw: Any,
    path: str,
    default_canbus: str = "rio",
    default_name: str = "",
    require_id: bool = True,
) -> TalonFXSpec:
    kwargs = _parse_fields(
        raw,
        path,
        _TALON_SCHEMA,
        required={"id"} if require_id else frozenset(),
        defaults={"id": 0, "name": default_name, "canbus": default_canbus},
    )
    spec = TalonFXSpec(**kwargs)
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
    kwargs = _parse_fields(
        raw,
        path,
        _CANCODER_SCHEMA,
        required={"id"} if require_id else frozenset(),
        defaults={"id": 0, "canbus": default_canbus, "name": default_name},
        nullable={"update_frequency_hz"},
    )
    return CANcoderSpec(**kwargs)


def _parse_canrange_spec(
    raw: Any,
    path: str,
    default_canbus: str = "rio",
    default_name: str = "",
) -> CANrangeSpec:
    kwargs = _parse_fields(
        raw,
        path,
        _CANRANGE_SCHEMA,
        required={"id"},
        defaults={"canbus": default_canbus, "name": default_name},
        nullable={"min_signal_strength", "update_frequency_hz"},
    )
    return CANrangeSpec(**kwargs)


def _parse_gyro_spec(raw: Any, path: str, default_canbus: str = "rio") -> GyroSpec:
    kwargs = _parse_fields(raw, path, _GYRO_SCHEMA, defaults={"canbus": default_canbus})
    return GyroSpec(**kwargs)


def _parse_camera_spec(
    raw: Any, path: str, default_name: Optional[str] = None
) -> CameraSpec:
    defaults = {"name": default_name} if default_name is not None else None
    required = frozenset() if default_name is not None else {"name"}
    kwargs = _parse_fields(raw, path, _CAMERA_SCHEMA, required=required, defaults=defaults)
    spec = CameraSpec(**kwargs)
    try:
        spec.to_transform3d()
    except ValueError as exc:
        raise ConfigError(f"{path}: {exc}") from exc
    return spec


def _parse_rotation_controller_spec(raw: Any, path: str) -> RotationControllerSpec:
    kwargs = _parse_fields(raw, path, _ROTATION_CTRL_SCHEMA)
    if "max_velocity" in kwargs and "max_velocity_rps" in kwargs:
        raise ConfigError(f"{path}: specify either max_velocity or max_velocity_rps, not both")
    if "max_accel" in kwargs and "max_accel_rps2" in kwargs:
        raise ConfigError(f"{path}: specify either max_accel or max_accel_rps2, not both")
    if "max_velocity_rps" in kwargs:
        kwargs["max_velocity"] = kwargs.pop("max_velocity_rps") * math.tau
    if "max_accel_rps2" in kwargs:
        kwargs["max_accel"] = kwargs.pop("max_accel_rps2") * math.tau
    return RotationControllerSpec(**kwargs)


def _parse_swerve_module_spec(
    raw: Any,
    path: str,
    default_name: Optional[str] = None,
    default_canbus: str = "rio",
) -> SwerveModuleSpec:
    schema: dict[str, FieldParser] = {
        "name": _as_str,
        "drive_id": _as_int,
        "steer_id": _as_int,
        "cancoder_id": _as_int,
        "magnet_offset": _as_float,
        "location_in": _vec(2),
        "location_m": _vec(2),
        "drive_motor": lambda v, p: _parse_talon_spec(v, p, default_canbus, require_id=False),
        "steer_motor": lambda v, p: _parse_talon_spec(v, p, default_canbus, require_id=False),
        "cancoder": lambda v, p: _parse_cancoder_spec(v, p, default_canbus, require_id=False),
        "wheel_diameter_in": _as_float,
        "wheel_diameter_m": _as_float,
    }
    required = {"drive_id", "steer_id", "cancoder_id"}
    defaults = {"name": default_name} if default_name is not None else None
    if default_name is None:
        required.add("name")
    return SwerveModuleSpec(**_parse_fields(raw, path, schema, required=required, defaults=defaults))


def _parse_swerve_spec(
    raw: Any, path: str, default_canbus: str = "rio"
) -> SwerveChassisSpec:
    data = _require_mapping(raw, path)
    canbus = (
        _as_str(data["canbus"], f"{path}.canbus")
        if "canbus" in data and data["canbus"] is not None
        else default_canbus
    )

    def _parse_modules(mod_raw: Any, mod_path: str) -> tuple[SwerveModuleSpec, ...]:
        if isinstance(mod_raw, Mapping):
            return tuple(
                _parse_swerve_module_spec(
                    entry, f"{mod_path}.{name}", default_name=str(name), default_canbus=canbus
                )
                for name, entry in mod_raw.items()
            )
        if isinstance(mod_raw, list):
            return tuple(
                _parse_swerve_module_spec(
                    entry, f"{mod_path}[{i}]", default_name=None, default_canbus=canbus
                )
                for i, entry in enumerate(mod_raw)
            )
        raise ConfigError(
            f"{mod_path}: expected a mapping or list of modules, got {type(mod_raw).__name__}"
        )

    schema: dict[str, FieldParser] = {
        "wheel_base_in": _as_float,
        "track_width_in": _as_float,
        "wheel_base_m": _as_float,
        "track_width_m": _as_float,
        "wheel_diameter_in": _as_float,
        "wheel_diameter_m": _as_float,
        "max_speed_mps": _as_float,
        "max_rotation_rad_s": _as_float,
        "max_rotation_rps": _as_float,
        "drive_motor": lambda v, p: _parse_talon_spec(v, p, canbus, require_id=False),
        "steer_motor": lambda v, p: _parse_talon_spec(v, p, canbus, require_id=False),
        "cancoder": lambda v, p: _parse_cancoder_spec(v, p, canbus, require_id=False),
        "module": _parse_modules,
        "gyro": lambda v, p: _parse_gyro_spec(v, p, canbus),
        "rotation_controller": _parse_rotation_controller_spec,
        "canbus": _as_str,
        "parent_nt": _as_str,
    }
    kwargs = _parse_fields(
        data, path, schema, required={"module"}, defaults={"canbus": canbus}
    )
    if "max_rotation_rad_s" in kwargs and "max_rotation_rps" in kwargs:
        raise ConfigError(
            f"{path}: specify either max_rotation_rad_s or max_rotation_rps, not both"
        )
    if "max_rotation_rps" in kwargs:
        kwargs["max_rotation_rad_s"] = kwargs.pop("max_rotation_rps") * math.tau
    kwargs["modules"] = kwargs.pop("module")

    spec = SwerveChassisSpec(**kwargs)
    try:
        spec.resolve_wheel_base_m()
        spec.resolve_track_width_m()
        spec.resolve_wheel_diameter_m()
    except ValueError as exc:
        raise ConfigError(f"{path}: {exc}") from exc
    return spec


# ------------------------------------------------------------------------------
# Subsystem & Robot Config Containers
# ------------------------------------------------------------------------------


def _normalize_device_map(
    raw: Any, path: str, single_keys: set[str], default_name: str
) -> dict[str, tuple[Mapping[str, Any], str]]:
    """Normalizes a singular device node (single inline dict OR named dict of dicts)."""
    data = _require_mapping(raw, path)
    if any(k in data for k in single_keys):
        return {default_name: (data, path)}
    return {
        str(name): (_require_mapping(entry, f"{path}.{name}"), f"{path}.{name}")
        for name, entry in data.items()
    }


def _parse_subsystem_motors(
    raw: Any, path: str, default_canbus: str
) -> dict[str, TalonFXSpec]:
    entries = _normalize_device_map(raw, path, {"id", "follow"}, "default")
    leaders: dict[str, TalonFXSpec] = {}
    followers: list[tuple[str, Mapping[str, Any], str]] = []

    for name, (entry, entry_path) in entries.items():
        if "follow" in entry and entry["follow"] is not None:
            followers.append((name, entry, entry_path))
        else:
            leaders[name] = _parse_talon_spec(
                entry,
                entry_path,
                default_canbus=default_canbus,
                default_name="" if name == "default" else name,
                require_id=True,
            )

    follower_schema: dict[str, FieldParser] = {
        "id": _as_int,
        "name": _as_str,
        "follow": _as_str,
        "alignment": _as_str,
        "signal_profile": _as_str,
    }
    for name, entry, entry_path in followers:
        parsed = _parse_fields(
            entry,
            entry_path,
            follower_schema,
            required={"id", "follow"},
            defaults={"name": name, "alignment": "aligned", "signal_profile": "FOLLOWER"},
        )
        leader_name = parsed["follow"]
        if leader_name not in leaders:
            available = ", ".join(sorted(leaders)) or "(none)"
            raise ConfigError(
                f"{entry_path}.follow: unknown leader motor {leader_name!r} "
                f"(available: {available})"
            )
        leaders[name] = leaders[leader_name].as_follower(
            id=parsed["id"],
            name=parsed["name"],
            alignment=parsed["alignment"],
            signal_profile=parsed["signal_profile"],
        )

    return leaders


def _lookup_device(
    devices: Mapping[str, T], name: Optional[str], subsystem: str, kind: str
) -> T:
    if name is None:
        if len(devices) == 1:
            return next(iter(devices.values()))
        if not devices:
            raise ConfigError(f"Subsystem {subsystem!r} has no {kind} configured")
        raise ConfigError(
            f"Subsystem {subsystem!r} has multiple {kind}s ({', '.join(devices)}); "
            f"pass a name to .{kind}(name)"
        )
    if name not in devices:
        available = ", ".join(devices) or "(none)"
        raise ConfigError(
            f"Subsystem {subsystem!r} has no {kind} named {name!r} (available: {available})"
        )
    return devices[name]


@dataclass(frozen=True)
class SubsystemConfig:
    """Typed hardware specs and tuning parameters for a single subsystem."""

    name: str
    motors: dict[str, TalonFXSpec] = field(default_factory=dict)
    cancoders: dict[str, CANcoderSpec] = field(default_factory=dict)
    canranges: dict[str, CANrangeSpec] = field(default_factory=dict)
    gyros: dict[str, GyroSpec] = field(default_factory=dict)
    params: dict[str, Any] = field(default_factory=dict)

    def motor(self, name: Optional[str] = None) -> TalonFXSpec:
        """Returns a ``TalonFXSpec`` by name, or the sole motor if ``name`` is omitted."""
        return _lookup_device(self.motors, name, self.name, "motor")

    def cancoder(self, name: Optional[str] = None) -> CANcoderSpec:
        """Returns a ``CANcoderSpec`` by name, or the sole CANcoder if ``name`` is omitted."""
        return _lookup_device(self.cancoders, name, self.name, "cancoder")

    def canrange(self, name: Optional[str] = None) -> CANrangeSpec:
        """Returns a ``CANrangeSpec`` by name, or the sole CANrange if ``name`` is omitted."""
        return _lookup_device(self.canranges, name, self.name, "canrange")

    def gyro(self, name: Optional[str] = None) -> GyroSpec:
        """Returns a ``GyroSpec`` by name, or the sole gyro if ``name`` is omitted."""
        return _lookup_device(self.gyros, name, self.name, "gyro")

    def param(self, key: str, default: Any = _MISSING) -> Any:
        """Returns a subsystem parameter value, or ``default`` if absent."""
        if key in self.params:
            return self.params[key]
        if default is not _MISSING:
            return default
        available = ", ".join(sorted(self.params)) or "(none)"
        raise ConfigError(
            f"Subsystem {self.name!r} has no param {key!r} (available: {available})"
        )


def _parse_subsystem_config(
    name: str, raw: Any, path: str, default_canbus: str
) -> SubsystemConfig:
    data = _require_mapping(raw, path)
    _check_keys(data, {"canbus", "motor", "cancoder", "canrange", "gyro", "params"}, path)
    canbus = (
        _as_str(data["canbus"], f"{path}.canbus")
        if "canbus" in data and data["canbus"] is not None
        else default_canbus
    )

    motors = (
        _parse_subsystem_motors(data["motor"], f"{path}.motor", canbus)
        if data.get("motor") is not None
        else {}
    )

    def _parse_section(
        key: str,
        single_keys: set[str],
        builder: Callable[[Mapping[str, Any], str, str], T],
    ) -> dict[str, T]:
        if data.get(key) is None:
            return {}
        entries = _normalize_device_map(data[key], f"{path}.{key}", single_keys, "default")
        return {
            dev_name: builder(entry, entry_path, "" if dev_name == "default" else dev_name)
            for dev_name, (entry, entry_path) in entries.items()
        }

    cancoders = _parse_section(
        "cancoder",
        {"id"},
        lambda e, p, n: _parse_cancoder_spec(e, p, default_canbus=canbus, default_name=n),
    )
    canranges = _parse_section(
        "canrange",
        {"id"},
        lambda e, p, n: _parse_canrange_spec(e, p, default_canbus=canbus, default_name=n),
    )
    gyros = _parse_section(
        "gyro",
        {"id", "gyro_type"},
        lambda e, p, _n: _parse_gyro_spec(e, p, default_canbus=canbus),
    )
    params = (
        deepcopy(dict(_require_mapping(data["params"], f"{path}.params")))
        if data.get("params") is not None
        else {}
    )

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
        raise FileNotFoundError(f"Robot config YAML not found: {file_path}")
    with file_path.open("r", encoding="utf-8") as fh:
        loaded = yaml.safe_load(fh)
    if loaded is None:
        return {}
    if not isinstance(loaded, dict):
        raise ConfigError(
            f"{file_path}: top-level YAML document must be a mapping, got {type(loaded).__name__}"
        )
    return loaded


def _resolve_deploy_dir() -> Path:
    try:
        import wpilib

        return Path(wpilib.getDeployDirectory())
    except Exception:
        return Path("deploy")


@dataclass(frozen=True)
class RobotConfig:
    """Top-level declarative robot configuration loaded from YAML."""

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
        _check_keys(
            root,
            {"canbus", "controller", "camera", "swerve", "subsystem", "params"},
            "<root>",
        )
        canbus = (
            _as_str(root["canbus"], "canbus")
            if root.get("canbus") is not None
            else "rio"
        )

        driver: Optional[XboxDriverSpec] = None
        tactical: Optional[XboxTacticalSpec] = None
        if root.get("controller") is not None:
            ctrl = _require_mapping(root["controller"], "controller")
            _check_keys(ctrl, {"driver", "tactical"}, "controller")
            if ctrl.get("driver") is not None:
                driver = XboxDriverSpec(
                    **_parse_fields(ctrl["driver"], "controller.driver", _XBOX_DRIVER_SCHEMA)
                )
            if ctrl.get("tactical") is not None:
                tactical = XboxTacticalSpec(
                    **_parse_fields(
                        ctrl["tactical"], "controller.tactical", _XBOX_TACTICAL_SCHEMA
                    )
                )

        cameras: list[CameraSpec] = []
        raw_cam = root.get("camera")
        if raw_cam is not None:
            if isinstance(raw_cam, list):
                cameras = [
                    _parse_camera_spec(entry, f"camera[{i}]")
                    for i, entry in enumerate(raw_cam)
                ]
            elif isinstance(raw_cam, Mapping):
                if "name" in raw_cam:
                    cameras = [_parse_camera_spec(raw_cam, "camera")]
                else:
                    cameras = [
                        _parse_camera_spec(entry, f"camera.{cname}", default_name=str(cname))
                        for cname, entry in raw_cam.items()
                    ]
            else:
                raise ConfigError(
                    f"camera: expected a list or mapping, got {type(raw_cam).__name__}"
                )

        swerve = (
            _parse_swerve_spec(root["swerve"], "swerve", default_canbus=canbus)
            if root.get("swerve") is not None
            else None
        )

        subsystems: dict[str, SubsystemConfig] = {}
        if root.get("subsystem") is not None:
            subs = _require_mapping(root["subsystem"], "subsystem")
            for sub_name, sub_raw in subs.items():
                key = str(sub_name)
                subsystems[key] = _parse_subsystem_config(
                    key, sub_raw, f"subsystem.{key}", default_canbus=canbus
                )

        params = (
            deepcopy(dict(_require_mapping(root["params"], "params")))
            if root.get("params") is not None
            else {}
        )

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
        """Loads a ``RobotConfig`` from a YAML file with optional overlay file(s)."""
        merged = _load_yaml_file(path)
        if overlay is not None:
            overlay_paths = [overlay] if isinstance(overlay, (str, Path)) else list(overlay)
            for ov in overlay_paths:
                merged = deep_merge(merged, _load_yaml_file(ov))
        return cls.from_dict(merged)

    @classmethod
    def from_deploy(
        cls,
        filename: str = "robot.yaml",
        overlay: Optional[Union[str, Sequence[str]]] = None,
        deploy_dir: Optional[Union[str, Path]] = None,
    ) -> RobotConfig:
        """Loads a ``RobotConfig`` from the WPILib deploy directory."""
        base_dir = Path(deploy_dir) if deploy_dir is not None else _resolve_deploy_dir()
        overlay_paths: Optional[list[Path]] = None
        if overlay is not None:
            names = [overlay] if isinstance(overlay, str) else list(overlay)
            overlay_paths = [base_dir / name for name in names]
        return cls.from_yaml(base_dir / filename, overlay=overlay_paths)

    def subsystem(self, name: str) -> SubsystemConfig:
        """Returns a ``SubsystemConfig`` by name."""
        if name not in self.subsystems:
            available = ", ".join(sorted(self.subsystems)) or "(none)"
            raise ConfigError(f"Unknown subsystem {name!r} (available: {available})")
        return self.subsystems[name]

    def camera(self, name: str) -> CameraSpec:
        """Returns a ``CameraSpec`` by name."""
        for cam in self.cameras:
            if cam.name == name:
                return cam
        available = ", ".join(cam.name for cam in self.cameras) or "(none)"
        raise ConfigError(f"Unknown camera {name!r} (available: {available})")

    def param(self, key: str, default: Any = _MISSING) -> Any:
        """Returns a robot-level parameter value, or ``default`` if absent."""
        if key in self.params:
            return self.params[key]
        if default is not _MISSING:
            return default
        available = ", ".join(sorted(self.params)) or "(none)"
        raise ConfigError(f"Robot config has no param {key!r} (available: {available})")
