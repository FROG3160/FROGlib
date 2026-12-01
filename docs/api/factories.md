# Hardware Factories API

The `froglib.factories` module provides declarative specification dataclasses and `.build()` object factories for CTRE Phoenix 6 devices, IMUs, Vision cameras, and Xbox controllers.

---

## Overview

Historically, adding support for a new hardware device required creating dedicated wrapper and configuration subclasses (such as `FROGTalonFXConfig`, `FROGCANCoderConfig`, `FROGFeedbackConfig`, or `FROGCanCoder`). Any device without a wrapper—such as `CANrange`—fell back to manual Phoenix 6 builder chains scattered across subsystems.

`froglib.factories` solves this by separating **configuration specs** from **runtime behavior**:

1. **No Subclass Proliferation**: Devices that only need configuration, retry-checked application, and CAN bus optimization (like `CANcoder` and `CANrange`) are built directly from `CANcoderSpec` and `CANrangeSpec` without extra `FROG*` wrapper classes, while configuring primary signal update frequencies (100 Hz for `CANcoderSpec` positions, 50 Hz for `CANrangeSpec` proximity/distance).
2. **Fresh, Isolated Configs**: `TalonFXSpec.to_talon_config()` always builds a brand-new `TalonFXConfiguration`, preventing accidental shared-state mutation or `deepcopy()` workarounds.
3. **Leader/Follower Derivation**: `TalonFXSpec.as_follower()` derives a follower spec that inherits bus, output, current-limit, and mechanical gearing/wheel ratio defaults (so follower telemetry matches mechanism units) while clearing closed-loop gains and setting `Follower(..., MotorAlignmentValue)`.
4. **Unit-Aware & Preset-Friendly**: Supports named output presets (`"cwp_brake"`, `"ccwp_brake"`, `"cwp_coast"`, `"ccwp_coast"`), SDS gearing presets (`"MK4C_L3"`, `"MK5I_R1"`, `"MK5I_R2"`, `"MK5I_R3"`), and inch/degree helpers (`wheel_diameter_in`, `translation_in`, `rotation_deg`).
5. **Retry-Checked Application**: All CTRE devices built by factories use [`apply_ctre_config`][froglib.ctre.apply_ctre_config] to retry failed CAN applies and log errors automatically.

---

## Key Components

| Component | Type | Description |
| :--- | :--- | :--- |
| [`TalonFXSpec`][froglib.factories.TalonFXSpec] | `dataclass` | Full TalonFX configuration spec with gearing/wheel diameter math, `.as_follower()`, `.to_talon_config()`, and `.build() -> FROGTalonFX`. |
| [`PIDGains`][froglib.factories.PIDGains] | `dataclass` | Closed-loop PID and feedforward gains (`k_p`, `k_i`, `k_d`, `k_s`, `k_v`, `k_a`, `k_g`, `gravity_type`) with `.to_slot0()` and `.to_slot1()`. |
| [`CurrentLimits`][froglib.factories.CurrentLimits] | `dataclass` | Supply and stator current limits (defaults: 40 A supply / 60 A stator). |
| [`MotionMagic`][froglib.factories.MotionMagic] | `dataclass` | Cruise velocity, acceleration, and jerk constraints. |
| [`SoftwareLimits`][froglib.factories.SoftwareLimits] | `dataclass` | Optional forward and reverse software travel limits. |
| [`CANcoderSpec`][froglib.factories.CANcoderSpec] | `dataclass` | CANcoder spec building a configured, bus-optimized `CANcoder`. |
| [`CANrangeSpec`][froglib.factories.CANrangeSpec] | `dataclass` | CANrange proximity spec building a configured, bus-optimized `CANrange`. |
| [`GyroSpec`][froglib.factories.GyroSpec] | `dataclass` | IMU spec building either `FROGPigeonGyro` or `FROGNavXGyro`. |
| [`CameraSpec`][froglib.factories.CameraSpec] | `dataclass` | PhotonVision camera transform spec (meters/inches, radians/degrees) building `FROGCameraConfig`. |
| [`XboxDriverSpec`][froglib.factories.XboxDriverSpec] | `dataclass` | Driver controller spec building `FROGXboxDriver`. |
| [`XboxTacticalSpec`][froglib.factories.XboxTacticalSpec] | `dataclass` | Tactical operator controller spec building `FROGXboxTactical`. |
| `GEARING_PRESETS` | `dict` | Mapping of SDS gearing preset names to `GearStage` lists. |

---

## Usage Examples

### Leader & Opposed Follower Motors (`TalonFXSpec`)

```python
from froglib.factories import CurrentLimits, PIDGains, TalonFXSpec

flywheel_spec = TalonFXSpec(
    id=43,
    name="LeftFlywheel",
    canbus="rio",
    output="ccwp_coast",
    signal_profile="FLYWHEEL",
    wheel_diameter_in=4.0,
    current_limits=CurrentLimits(supply_limit=40.0, stator_limit=60.0),
    slot0=PIDGains(k_s=0.095535, k_v=0.34733, k_a=0.018088, k_p=0.50197),
)

leader = flywheel_spec.build()
follower = flywheel_spec.as_follower(id=44, name="RightFlywheel", alignment="opposed").build()
```

### Sensors (`CANrangeSpec` & `CANcoderSpec`)

```python
from froglib.factories import CANcoderSpec, CANrangeSpec

hopper_sensor = CANrangeSpec(
    id=48,
    canbus="rio",
    proximity_threshold_m=0.12,
    proximity_hysteresis_m=0.005,
    name="HopperLeftSensor",
).build()

steer_encoder = CANcoderSpec(
    id=31,
    magnet_offset=0.042480,
    sensor_direction="ccwp",
    name="FrontLeftCANcoder",
).build()
```

### Non-CTRE Systems (`GyroSpec`, `CameraSpec`, `XboxDriverSpec`)

```python
from froglib.factories import CameraSpec, GyroSpec, XboxDriverSpec

gyro = GyroSpec(gyro_type="pigeon2", id=39, canbus="rio").build()

cam_cfg = CameraSpec(
    name="OV9281-AprilTag1",
    translation_in=(-7.875, 11.9375, 17.1875),
    rotation_deg=(0.0, -20.0, 92.0),
).build()

driver_xbox = XboxDriverSpec(
    port=0,
    deadband=0.15,
    debounce_period=0.5,
    translation_slew=2.0,
    rot_slew=2.0,
).build()
```

---

## Reference

::: froglib.factories
