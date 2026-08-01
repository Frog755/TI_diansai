# Four-Key Firmware Menu Design

## Goal

Replace the existing path-only key handling with a fixed, four-key parameter
menu while preserving all current default control values and hardware mapping.

## Key Behavior

- KEY1 short press starts the vehicle from any screen. It closes the menu and
  returns the display to the normal debug screen. It no longer requests a stop.
- KEY2 short press moves the selection up while browsing and increases the
  selected value while editing.
- KEY3 short press moves the selection down while browsing and decreases the
  selected value while editing.
- KEY4 short press enters the selected group or starts and finishes editing a
  selected value.
- KEY4 long press enters the menu from the normal debug screen. In the menu it
  returns to the parent level, or exits to the normal debug screen from root.

## Menu Tree

- Root
  - Topic: competition topic 1-6 (`topic`)
  - Threshold: track black threshold (`TRACK_BLACK_THRESHOLD`)
  - Parking
    - Path A stop time in 100 ms ticks
    - Path B stop distance in encoder pulses
  - Speed
    - Turn PID: `Kp`, `Kp2`, `Kd`, `Kd2`
    - Target speed
    - Acceleration step per 100 ms
    - Deceleration step per 100 ms
    - Stop encoder threshold per 100 ms

## Variable Ownership

- Path parking thresholds remain owned by `menu.c` because route selection
  consumes them there.
- Speed-ramp values are exported by `motor.c` because `control()` consumes
  them each 100 ms.
- The stop encoder threshold is exported by `motion_stop.c` because
  `motion_stop_update()` owns its comparison.
- Existing defaults remain: path A 160 ticks, path B 5500 pulses, speed 70.0,
  acceleration 5.0, deceleration 3.0, and stop threshold 30 pulses.

## Topic Presets

- Changing Topic applies its preset immediately through
  `topic_apply_parameters()` while the vehicle is stopped. Topic changes are
  rejected while running so the active parking condition cannot disappear.
- Topics 1 and 3 block KEY1 start and do not overwrite tuning values.
- Topic 2 uses path A time stopping: speed 70, acceleration 5, Kp2 0.50,
  Kd 0.24, stationary threshold 30, and A time 160 ticks.
- Topic 4 uses path B distance stopping: speed 70, acceleration 1, Kp2 0.27,
  Kd 0.18, stationary threshold 8, and B distance 5500 pulses.
- Topics 5 and 6 use path A time stopping: speed 45, acceleration 1, Kp2
  0.27, Kd 0.18, stationary threshold 8, and A time 60 ticks.
- Topic presets do not modify Kp, Kd2, or the deceleration step.
- Applying a preset resets parking confirmation and path-B distance latch
  state so a new topic starts with a clean stop decision.

## Display

When active, the menu owns the IPS200 refresh and displays `>` before the
selected line. Normal tracking and debug display writes are suppressed while
the menu is active. The normal debug screen additionally displays acceleration
and deceleration step values.

## Validation

- Add a host test that drives the real menu state machine through stubbed key
  and display APIs.
- Run the existing motion-stop and speed-profile host tests after changing the
  adjustable control variables.
- Build the complete Keil project. Hardware button timing and display behavior
  still require an on-board test.
