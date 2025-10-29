## Vehicle Model usage in Tesla CarController

The Tesla lateral controller uses a vehicle model (VM) to convert physics-based curvature limits into steering angle limits that vary with speed and geometry.

### VM initialization

```64:66:/Users/martinl/src/jacobwaller/opendbc/opendbc/car/tesla/carcontroller.py
# Vehicle model used for lateral limiting
self.VM = VehicleModel(get_safety_CP())
```

### Rate limiting from lateral jerk

1) Compute a max curvature rate from the lateral jerk limit, then map curvature rate → steering angle rate using the VM, and convert to deg/frame:

```18:22:/Users/martinl/src/jacobwaller/opendbc/opendbc/car/tesla/carcontroller.py
def get_max_angle_delta(v_ego_raw: float, VM: VehicleModel):
  max_curvature_rate_sec = MAX_LATERAL_JERK / (max(v_ego_raw, 1) ** 2)  # (1/m)/s
  max_angle_rate_sec = math.degrees(VM.get_steer_from_curvature(max_curvature_rate_sec, v_ego_raw, 0))  # deg/s
  return max_angle_rate_sec * (DT_CTRL * CarControllerParams.STEER_STEP)
```

2) Apply the per-frame rate limit (also bounded by `MAX_ANGLE_RATE` to avoid EPS faults):

```29:37:/Users/martinl/src/jacobwaller/opendbc/opendbc/car/tesla/carcontroller.py
def apply_tesla_steer_angle_limits(apply_angle: float, apply_angle_last: float, v_ego_raw: float, steering_angle: float,
                                   lat_active: bool, limits: AngleSteeringLimits, VM: VehicleModel) -> float:
  # *** max lateral jerk limit ***
  max_angle_delta = get_max_angle_delta(v_ego_raw, VM)

  # prevent fault
  max_angle_delta = min(max_angle_delta, MAX_ANGLE_RATE)
  new_apply_angle = rate_limit(apply_angle, apply_angle_last, -max_angle_delta, max_angle_delta)
```

### Magnitude limiting from lateral acceleration

Compute a max curvature from the lateral acceleration limit and map curvature → steering angle using the VM, then clip the command:

```24:26:/Users/martinl/src/jacobwaller/opendbc/opendbc/car/tesla/carcontroller.py
def get_max_angle(v_ego_raw: float, VM: VehicleModel):
  max_curvature = MAX_LATERAL_ACCEL / (max(v_ego_raw, 1) ** 2)  # 1/m
  return math.degrees(VM.get_steer_from_curvature(max_curvature, v_ego_raw, 0))  # deg
```

```38:47:/Users/martinl/src/jacobwaller/opendbc/opendbc/car/tesla/carcontroller.py
  # *** max lateral accel limit ***
  max_angle = get_max_angle(v_ego_raw, VM)
  new_apply_angle = np.clip(new_apply_angle, -max_angle, max_angle)

  # angle is current angle when inactive
  if not lat_active:
    new_apply_angle = steering_angle

  # prevent fault
  return float(np.clip(new_apply_angle, -limits.STEER_ANGLE_MAX, limits.STEER_ANGLE_MAX))
```

In summary, the VM provides a speed- and geometry-aware mapping between curvature limits (from jerk and lateral acceleration) and steering angle limits, ensuring commands respect both vehicle dynamics and EPS safety constraints.

## MAX_ANGLE_RATE in Tesla CarController

- **Meaning**: Hard cap on steering angle change per control frame for Tesla angle-control, measured in degrees per 20 ms frame.
- **Rationale**: Tesla EPS faults at ~12 deg/frame at standstill; set to 10 to stay below the fault threshold.

```10:11:/Users/martinl/src/jacobwaller/opendbc/opendbc/car/tesla/carcontroller.py
MAX_ANGLE_RATE = 10  # deg/20ms frame, EPS faults at 12 at a standstill
```

### How it is used

1) Compute a speed- and vehicle-model-based limit from the maximum lateral jerk, in deg/frame:

```18:22:/Users/martinl/src/jacobwaller/opendbc/opendbc/car/tesla/carcontroller.py
def get_max_angle_delta(v_ego_raw: float, VM: VehicleModel):
  max_curvature_rate_sec = MAX_LATERAL_JERK / (max(v_ego_raw, 1) ** 2)  # (1/m)/s
  max_angle_rate_sec = math.degrees(VM.get_steer_from_curvature(max_curvature_rate_sec, v_ego_raw, 0))  # deg/s
  return max_angle_rate_sec * (DT_CTRL * CarControllerParams.STEER_STEP)
```

2) Clamp that delta by `MAX_ANGLE_RATE` to avoid EPS faults, then rate-limit the command. Afterwards, additional clipping enforces lateral acceleration and absolute angle caps:

```29:37:/Users/martinl/src/jacobwaller/opendbc/opendbc/car/tesla/carcontroller.py
def apply_tesla_steer_angle_limits(apply_angle: float, apply_angle_last: float, v_ego_raw: float, steering_angle: float,
                                   lat_active: bool, limits: AngleSteeringLimits, VM: VehicleModel) -> float:
  # *** max lateral jerk limit ***
  max_angle_delta = get_max_angle_delta(v_ego_raw, VM)

  # prevent fault
  max_angle_delta = min(max_angle_delta, MAX_ANGLE_RATE)
  new_apply_angle = rate_limit(apply_angle, apply_angle_last, -max_angle_delta, max_angle_delta)
```


