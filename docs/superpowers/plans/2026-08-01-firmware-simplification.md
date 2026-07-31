# Firmware Simplification Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Reduce private wrapper functions and single-owner helper modules without changing current firmware behavior.

**Architecture:** Keep hardware and control boundaries intact. Fold only private wrapper helpers into their owning application modules: route stopping into `menu.c` and timer auto state into `timer.c`.

**Tech Stack:** C11-compatible embedded C, SeekFree MSPM0G3507 SDK, Keil MDK, host C test executables.

## Global Constraints

- Preserve pins, timers, PID gains, thresholds, and current uncommitted source behavior.
- Do not edit `libraries/` or generated Keil output.
- Do not add or delete firmware source files or dependencies.
- Preserve interrupt, UART, PID, and actuator function boundaries.

---

### Task 1: Record Existing Helper Behavior

**Files:**
- Test: `tests/test_motion_stop.c`
- Test: `tests/test_speed_profile.c`

**Interfaces:**
- Consumes: current `motion_stop.c` and `speed_profile.c` helper behavior.
- Produces: baseline proof for braking completion and speed-ramp formulas.

- [ ] **Step 1: Build each host test against the current helper source**

```powershell
gcc -std=c11 -Wall -Wextra -Iproject/code tests/test_motion_stop.c project/code/motion_stop.c -o tests/test_motion_stop.exe
gcc -std=c11 -Wall -Wextra -Iproject/code tests/test_speed_profile.c project/code/speed_profile.c -o tests/test_speed_profile.exe
```

- [ ] **Step 2: Run the baseline tests**

```powershell
& .\tests\test_motion_stop.exe
& .\tests\test_speed_profile.exe
```

Expected: both commands return `0` and print `tests passed`. The motion-stop
test must use the current stationary threshold of 8 pulses per 100 ms.

### Task 2: Inline Route Stop and Timer Auto State

**Files:**
- Modify: `project/code/menu.c`
- Modify: `project/code/timer.c`
- Modify: `project/code/timer.h`
- Modify: `project/user/src/main.c`

**Interfaces:**
- Consumes: `tick_100ms`, encoder speed samples, motor stop API, and existing timer state.
- Produces: unchanged `road_select()` and `lap_timer_update()` behavior without private wrapper functions.

- [ ] **Step 1: Inline the stop confirmation counter and stop request into `road_select()`**

```c
if (stop_match_ticks >= STOP_CONFIRM_TICKS)
{
    motor_request_stop();
    stop_match_ticks = 0U;
}
```

- [ ] **Step 2: Fold auto start/stop threshold handling into `lap_timer_update()`**

```c
if (timer.state == TIMER_RUNNING)
{
    timer.elapsed = tick_100ms - timer.start_tick;
}
/* The same call decides whether encoder movement starts or stops the timer. */
```

- [ ] **Step 3: Replace `lap_timer_auto_update()` in the main loop with `lap_timer_update()` and remove its declaration**

```c
stepper_position_control();
lap_timer_update();
```

- [ ] **Step 4: Remove unused local variables, constants, and the duplicate reset API**

```c
/* Delete PATH_1_MIN_TICKS and the unused tracking_ok counter. */
/* Delete lap_timer_reset(), which duplicates lap_timer_init() and has no caller. */
```

### Task 3: Verify the Refactor

**Files:**
- Test: `tests/test_motion_stop.c`
- Test: `tests/test_speed_profile.c`
- Build: `project/mdk/chasu_newdache.uvprojx`

**Interfaces:**
- Consumes: refactored application source.
- Produces: compiler and static-reference evidence that no stale helper calls remain.

- [ ] **Step 1: Search for removed helper references**

```powershell
rg "road_stop_confirmed|road_stop|lap_timer_auto_update" project/code project/user/src
```

Expected: no implementation calls remain; test reference files are intentionally excluded.

- [ ] **Step 2: Build the Keil project**

```powershell
& 'D:\Develop\Keil5\keil_mdk\UV4\UV4.exe' -b 'project\mdk\chasu_newdache.uvprojx'
```

Expected: process exit code `0` and `0 Error(s), 0 Warning(s)` in the build output.

- [ ] **Step 3: Inspect source changes and report hardware validation scope**

Run `git diff --check`, then inspect the source-only diff under `project/code` and `project/user/src`.

Expected: no whitespace errors; source changes match the approved scope. Confirm real vehicle behavior separately.
