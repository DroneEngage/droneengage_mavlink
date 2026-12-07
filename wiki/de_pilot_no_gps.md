# DE-Pilot without GPS: altitude source and position hold

Status: MV-0043 spike answer, with SITL evidence.  
Related: GL-0404 C18 and C19, MV-0035, MV-0042.

## Short answer

1. **Altitude:** keep `GLOBAL_POSITION_INT.relative_alt` as the primary
   home-relative altitude source. It stays valid with GPS off. Do not use
   `GLOBAL_POSITION_INT.lat`, `lng`, or `alt` to decide whether it is valid:
   in the no-GPS run those three fields stayed zero while `relative_alt`
   stayed correct.
2. **Rangefinder:** use the downward `DISTANCE_SENSOR` as height above the
   surface below the copter. It is the best source for a down-camera ground
   range when it is inside its valid range. It is not a replacement for
   home-relative altitude over sloped or changing terrain.
3. **Position hold:** use the flight controller's optical-flow hold. The
   recommendation is **FLOWHOLD as the primary no-GPS hold mode**, with
   LOITER or GUIDED allowed only when the EKF relative-horizontal-position
   flag is present. Do not make a DE-side velocity loop the primary hold.
4. **GUIDED against GUIDED_NOGPS:** keep GUIDED for DE-Pilot operations
   that need position or velocity control. GUIDED_NOGPS is not a drop-in
   replacement. It is an attitude-control mode and drifts with the wind
   when no external attitude command is sent.

## Evidence bundle

The committed evidence is:

- [`evidence/mv0043/depilot_probe_summary_c1.json`](evidence/mv0043/depilot_probe_summary_c1.json)
- [`evidence/mv0043/depilot_probe_c1.jsonl`](evidence/mv0043/depilot_probe_c1.jsonl)

The probe scenario is `tests/depilot/depilot_no_gps_probe.yaml` in
`droneengage_studio`. Reproduce it with:

```bash
cd droneengage_studio
./sim run tests/depilot/depilot_no_gps_probe.yaml
```

The raw run used for this document was:

```text
droneengage_studio/var/results/2026-12-07T00-07-21Z/depilot_no_gps_probe
```

## SITL setup

One ArduCopter quad SITL ran with both GPS receivers disabled:

```yaml
SIM_GPS1_ENABLE: 0
SIM_GPS2_ENABLE: 0
GPS1_TYPE: 0
GPS2_TYPE: 0
AHRS_EKF_TYPE: 3
EK2_ENABLE: 0
EK3_ENABLE: 1
EK3_SRC1_POSXY: 0   # no absolute horizontal position source
EK3_SRC1_VELXY: 5   # optical flow
EK3_SRC1_POSZ: 1    # barometer
EK3_SRC1_VELZ: 0
FLOW_TYPE: 10       # SITL optical flow
SIM_FLOW_ENABLE: 1
RNGFND1_TYPE: 1     # downward analog rangefinder
SIM_WIND_SPD: 1     # 1 m/s disturbance
SIM_WIND_DIR: 225
```

Every airborne sample had EKF flags `367`. Decode:

```text
1   ESTIMATOR_ATTITUDE
2   ESTIMATOR_VELOCITY_HORIZ
4   ESTIMATOR_VELOCITY_VERT
8   ESTIMATOR_POS_HORIZ_REL
32  ESTIMATOR_POS_VERT_ABS
64  ESTIMATOR_POS_VERT_AGL
256 ESTIMATOR_PRED_POS_HORIZ_REL
```

Flag 16 (`ESTIMATOR_POS_HORIZ_ABS`) was not present. This is the important
state: no absolute position, but a valid relative horizontal position and
horizontal velocity from optical flow.

## C18: which altitude source should DE-Pilot use?

### Measured values

The copter held about 10 m. Across 729 airborne samples:

| Comparison | Mean absolute difference | Maximum absolute difference |
|---|---:|---:|
| `GLOBAL_POSITION_INT.relative_alt` against `-LOCAL_POSITION_NED.z` | 0.0066 m | 0.0972 m |
| `GLOBAL_POSITION_INT.relative_alt` against rangefinder distance | 0.0082 m | 0.0273 m |
| `-LOCAL_POSITION_NED.z` against rangefinder distance | 0.0125 m | 0.1024 m |

All 729 airborne `DISTANCE_SENSOR` samples had orientation `25`
(`MAV_SENSOR_ROTATION_PITCH_270`). This is the orientation
`CVehicle::hasLidarAltitude()` and `CVehicle::getLidarAltitude()` use.

A representative airborne row was:

```text
mode                         ALT_HOLD
GLOBAL_POSITION_INT.lat      0
GLOBAL_POSITION_INT.lon      0
GLOBAL_POSITION_INT.alt      0 m
GLOBAL_POSITION_INT.rel_alt  9.802 m
LOCAL_POSITION_NED.z        -9.805 m   (therefore local altitude +9.805 m)
DISTANCE_SENSOR distance     9.790 m, orientation 25
EKF flags                    367
```

### Why `relative_alt` still works

ArduPilot fills `GLOBAL_POSITION_INT.relative_alt` from
`AP_AHRS::get_relative_position_D_home()`: it is the negative of the
home-relative down position. It is not copied from the GPS latitude,
longitude, or AMSL altitude. In this no-GPS configuration the global
position fields are zero, but the home-relative vertical estimate remains
valid because the vertical source is baro/inertial.

`LOCAL_POSITION_NED.z` is also valid here because the optical-flow EKF has
a relative local frame. It matched `relative_alt` to centimetres in the
run. It is a useful cross-check, but DE-Pilot does not need a second
primary altitude source.

### Altitude decision

Use this order:

1. `GLOBAL_POSITION_INT.relative_alt` for home-relative altitude control.
   This is the current DE-Pilot source and the evidence supports keeping it.
2. The downward rangefinder for height above the surface below the copter,
   when `current_distance` is inside `min_distance` and `max_distance`.
   MV-0035 should prefer this value for the down-camera ground range.
3. `GLOBAL_POSITION_INT.relative_alt` as the down-camera range fallback only
   when the ground is approximately level with home.

Do not treat the rangefinder as a home-relative altitude source. It measures
surface clearance. It changes with terrain even when the copter does not
change altitude above home.

## C19: position-hold comparison

The probe first measured the wind drift with centred sticks. It then scored
FC-native FLOWHOLD, FC-native LOITER, and a DE-side PI velocity loop. Each
scored phase lasted about 25 seconds. The truth position resolution was
about 0.011 m because SITL `SIM_STATE` latitude and longitude arrive in
1e-7 degree steps.

| Hold method | Final drift | Drift rate | Mean truth speed | End truth speed |
|---|---:|---:|---:|---:|
| ALT_HOLD, centred sticks | 23.902 m | 0.9655 m/s | 0.9697 m/s | 0.9775 m/s |
| FLOWHOLD | 0.356 m | 0.0144 m/s | 0.0408 m/s | 0.0238 m/s |
| LOITER | 0.000 m final, 0.356 m maximum | 0.0000 m/s final | 0.0358 m/s | 0.0325 m/s |
| DE PI velocity loop in ALT_HOLD | 1.839 m | 0.0742 m/s | 0.0876 m/s | 0.0839 m/s |

The DE loop was not a strawman proportional-only loop. It used:

- `LOCAL_POSITION_NED.vx/vy` from the optical-flow EKF
- a 10 Hz PI controller, kp `0.8` 1/s and ki `0.4` 1/s²
- a ±8 degree lean-angle cap
- the exact combined roll/pitch inverse of the MV-0042 ALT_HOLD stick
  mapping, including the RC dead zone and pitch-channel direction

The loop reduced drift by about 13 times against the uncorrected ALT_HOLD
baseline. FLOWHOLD still did about 5 times better on final drift and drift
rate. LOITER did best in this run.

### Why the FC-native mode wins

FLOWHOLD runs inside the flight controller at the attitude-control rate. It
uses the optical-flow rate directly, filters it, scales it by height, and
runs a PI controller in the same loop that commands attitude. The DE loop
runs at 10 Hz through MAVLink telemetry and UDP RC input. It also depends on
the EKF velocity estimate. In the run the end EKF velocity was near zero
while truth speed was still about 0.084 m/s. A DE controller cannot remove
a bias it cannot observe.

### Why LOITER can work without GPS

`ModeLoiter::requires_position()` is true, but ArduCopter `position_ok()`
accepts either absolute horizontal position or relative horizontal position.
`ekf_has_relative_position()` can be true when optical flow is enabled and
the EKF reports `ESTIMATOR_POS_HORIZ_REL`. That is exactly what happened in
the run: GUIDED and LOITER engaged with no GPS and no absolute horizontal
position.

This does not make LOITER universally safe without GPS. It is valid only
while the optical-flow/relative-position EKF state is healthy.

### Position-hold decision

Use FC-native optical-flow hold. Specifically:

1. Use FLOWHOLD as the primary no-GPS hold mode. It is designed for optical
   flow and `ModeFlowHold::requires_position()` is false.
2. Allow LOITER or GUIDED only when `ESTIMATOR_POS_HORIZ_REL` is present
   and fresh. They use the relative local position and held better in this
   run, but they have a stricter mode gate.
3. Do not implement the DE-side velocity loop as the primary hold. Keep it,
   at most, as a fallback research path for a vehicle that cannot use
   FLOWHOLD.

## GUIDED against GUIDED_NOGPS

The probe also observed the two modes for about 8 seconds each:

| Mode | Engaged without GPS? | Drift in observation | End truth speed |
|---|---:|---:|---:|
| GUIDED | yes | 0.356 m in 7.85 s | 0.0141 m/s |
| GUIDED_NOGPS | yes | 5.796 m in 7.75 s | 0.8935 m/s |

GUIDED engaged because the optical-flow EKF supplied a relative horizontal
position. Once active, its zero-velocity submode held position well.

GUIDED_NOGPS also engaged. It does not require position, but its run method
only runs the angle controller. With no external attitude target stream it
held a level attitude and drifted almost like ALT_HOLD. It is therefore not
a hold mode.

### Guided-mode decision

Keep normal GUIDED as the DE-Pilot compatible mode for operations that need
position or velocity control, but gate it on relative or absolute position
health. Do not replace it with GUIDED_NOGPS.

Use GUIDED_NOGPS only for a future attitude-only control design. That design
must stream attitude or rate commands continuously and must be validated
separately. It must not be presented as a position-hold mode.

## Implementation consequences for DE-Pilot

The implementation task should:

1. Keep `GLOBAL_POSITION_INT.relative_alt` as the primary altitude input.
2. Add freshness and sanity checks instead of checking GPS fix or the zero
   global latitude/longitude fields.
3. Use the downward rangefinder as surface clearance for down-camera ground
   range when it is valid.
4. Add a real internal mode mapping for FLOWHOLD; de_mavlink currently maps
   ArduCopter FLOWHOLD to `VEHICLE_MODE_UNKNOWN`.
5. Add a no-GPS hold policy: FLOWHOLD for optical-flow hold, and LOITER or
   GUIDED only with a healthy relative-position EKF state.
6. Keep normal GUIDED in the DE-Pilot compatible mode set under that health
   gate. Do not treat GUIDED_NOGPS as equivalent.

## Limits of this evidence

- One SITL copter, one seed, one level surface, and one 1 m/s wind were
  tested.
- SITL optical-flow quality was constant at 51. Real flow quality changes
  with light, texture, height, and vibration.
- The rangefinder was the ideal analog SITL backend.
- Truth latitude/longitude resolution was about 0.011 m. Sub-centimetre
  positions are therefore bounded by quantisation, not exact truth.
- The test proves relative-position optical-flow operation. It does not
  prove operation with no optical flow. Without optical flow or another
  relative-position source, LOITER and GUIDED are expected to refuse entry
  and only attitude-style modes remain.
