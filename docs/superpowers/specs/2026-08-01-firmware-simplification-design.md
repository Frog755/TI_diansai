# Firmware Simplification Design

## Goal

Reduce unnecessary application-level function layers while preserving current
firmware behavior, pins, timer allocation, PID gains, stop thresholds, and
Keil project structure.

## Scope

- Modify only existing application source and header files under `project/code/`
  and `project/user/src/`.
- Preserve all existing uncommitted source changes.
- Do not modify vendor libraries or generated Keil artifacts.
- Do not delete files in this pass.

## Chosen Approach

Use inline state handling inside the owning module when a helper has one caller
and only forwards or transforms local state. Keep interfaces that represent a
hardware or reusable control boundary.

1. Move route-stop confirmation and the stop request into `road_select()`.
   `road_stop()` and `road_stop_confirmed()` are private single-caller wrappers;
   the three-sample confirmation state transition remains unchanged.
2. Move encoder-threshold auto start/stop handling into `lap_timer_update()`.
   This removes `lap_timer_auto_update()` while keeping its threshold and its
   call position in the main loop.
3. Remove only unused local state and duplicate code: the unused path-B timer
   constant and sensor count, the inactive acceleration block, and the unused
   duplicate `lap_timer_reset()` function.
4. Keep `motion_stop.c` and `speed_profile.c` unchanged. They are independent,
   host-tested control formulas; folding them into `control()` would make the
   motor loop longer and harder to inspect without reducing a real call layer.
5. Do not fold stepper, UART, encoder interrupt, JY61P, or PID code. These are
   real timing, interrupt, or reusable control boundaries.
6. Do not remove the unused longitudinal-acceleration module. Doing so changes
   Keil project membership and its existing standalone test coverage beyond the
   approved low-risk refactor.

## Verification

- Rebuild and run the existing `motion_stop` and `speed_profile` host tests
  before refactoring; they establish the formulas that must be retained.
- Build the final Keil project and require `0 Error(s), 0 Warning(s)`.
- Check removed helper symbols are no longer referenced by application code.
- A successful build proves compilation only; real vehicle behavior still
  requires an on-board test.
