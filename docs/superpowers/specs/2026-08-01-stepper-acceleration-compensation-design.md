# Stepper Acceleration Compensation Design

## Goal

Restore the disconnected JY61P longitudinal-acceleration compensation path so
the stepper target moves predictably during vehicle acceleration and braking.

## Root Cause

The current firmware parses JY61P acceleration frames but `main.c` no longer
creates or updates `LongitudinalAccel`, does not call
`stepper_set_longitudinal_accel()`, and `stepper_position_control()` no longer
adds the acceleration offset to its target. The configured compensation value
therefore never reaches the actuator.

## Data Flow

1. The JY61P UART interrupt increments `accel_data_sequence` only when a new
   acceleration frame arrives.
2. The main loop compares the sequence value, then sends the new X-axis value
   through `longitudinal_accel_update()`. Its first 50 samples calculate bias;
   the output stays zero until calibration completes.
3. The filtered acceleration in g is passed to `stepper_set_longitudinal_accel()`.
4. A new vision frame calls `stepper_position_control()`. It converts filtered
   acceleration into a bounded step offset and adds it after vision/static-
   friction control but before the mechanical position clamp.

## Tuning Interface

All actuator-side tuning is in `project/code/stepper.h`:

- `STEPPER_LONGITUDINAL_ACCEL_DIRECTION`: use `-1.0f` or `1.0f`; change this
  first if acceleration pushes the pendulum in the wrong direction.
- `STEPPER_LONGITUDINAL_ACCEL_GAIN`: steps per g. Increase gradually after the
  direction is confirmed to make compensation stronger.
- `STEPPER_LONGITUDINAL_ACCEL_MAX_POSITION`: maximum absolute compensation
  offset in steps. This caps disturbance response before the total mechanical
  travel clamp applies.

Initial values are direction `-1.0f`, gain `240.0f` steps/g, and maximum
offset `120` steps. They are intentionally more visible than the previous
90-step cap but remain within the `-380` to `450` mechanical travel.

## Safety and Validation

- A stale acceleration sample is never filtered twice; only a new JY61P frame
  advances the filter.
- Compensation is zero while bias calibration is incomplete.
- Stepper output remains gated by new vision frames and retains the existing
  mechanical target clamp.
- Host tests cover bias calibration, filtering, direction, gain, and maximum
  offset. Keil build validates integration; hardware testing is required to
  validate physical direction and tune gain.
