# Stepper Acceleration Compensation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Reconnect filtered JY61P longitudinal acceleration to the bounded stepper target compensation interface.

**Architecture:** The main loop owns new-frame detection and acceleration filtering. The stepper owns only the latest filtered g value and converts it to a bounded target offset during the existing vision-synchronized control update.

**Tech Stack:** C11-compatible embedded C, SeekFree MSPM0G3507 SDK, Keil MDK, host C tests.

## Global Constraints

- Preserve JY61P X-axis (`dat[0]`) as the selected longitudinal input.
- Do not add interrupt work or move actuator control outside the existing vision-frame gate.
- Keep total target mechanical limits `STEPPER_MIN_POSITION` and `STEPPER_MAX_POSITION` authoritative.
- Tune only direction, gain, and maximum offset after on-board direction testing.

---

### Task 1: Lock Acceleration Helper Behavior

**Files:**
- Modify: `tests/test_longitudinal_accel.c`
- Test: `project/code/longitudinal_accel.c`

**Interfaces:**
- Consumes: `longitudinal_accel_update()` and `longitudinal_accel_to_stepper_offset()`.
- Produces: host checks for calibration gating, gain conversion, direction inversion, and offset clamp.

- [ ] **Step 1: Add a failing calibration-gating test**

```c
longitudinal_accel_init(&accel);
longitudinal_accel_update(&accel, 0.20f);
assert(longitudinal_accel_is_ready(&accel) == 0U);
assert(longitudinal_accel_get_g(&accel) == 0.0f);
```

- [ ] **Step 2: Add a failing 240 steps/g conversion test**

```c
assert(longitudinal_accel_to_stepper_offset(0.25f, -1.0f, 240.0f, 120) == -60);
assert(longitudinal_accel_to_stepper_offset(-0.25f, -1.0f, 240.0f, 120) == 60);
```

- [ ] **Step 3: Run the host test before production changes**

```powershell
gcc -std=c11 -Wall -Wextra -Iproject/code tests/test_longitudinal_accel.c project/code/longitudinal_accel.c -o $env:TEMP\test_longitudinal_accel.exe
& $env:TEMP\test_longitudinal_accel.exe
```

Expected: the existing implementation cannot prove the new actuator tuning
contract until the explicit test cases are added.

### Task 2: Document Stepper Tuning and Restore Target Offset

**Files:**
- Modify: `project/code/stepper.h`
- Modify: `project/code/stepper.c`

**Interfaces:**
- Consumes: filtered acceleration supplied by `stepper_set_longitudinal_accel(float accel_g)`.
- Produces: bounded target offset in `stepper_position_control()`.

- [ ] **Step 1: Group every stepper macro with Chinese unit and tuning comments**

```c
/* 纵向加速度补偿：方向 -> 增益 -> 最大偏移，按此顺序调参。 */
#define STEPPER_LONGITUDINAL_ACCEL_DIRECTION (-1.0f)
#define STEPPER_LONGITUDINAL_ACCEL_GAIN      (240.0f)
#define STEPPER_LONGITUDINAL_ACCEL_MAX_POSITION (120)
```

- [ ] **Step 2: Initialize the stored acceleration and add its bounded offset before the existing mechanical clamp**

```c
accel_feedforward = longitudinal_accel_to_stepper_offset(
    longitudinal_accel_g,
    STEPPER_LONGITUDINAL_ACCEL_DIRECTION,
    STEPPER_LONGITUDINAL_ACCEL_GAIN,
    STEPPER_LONGITUDINAL_ACCEL_MAX_POSITION);
target_position += accel_feedforward;
```

### Task 3: Connect New JY61P Frames

**Files:**
- Modify: `project/user/src/main.c`

**Interfaces:**
- Consumes: `JY61P_GetNewAccelX(uint16 *, float *)`.
- Produces: one filtered stepper acceleration update per new JY61P frame.

- [ ] **Step 1: Restore acceleration state initialization**

```c
LongitudinalAccel longitudinal_accel;
uint16 last_accel_sequence = 0U;
float accel_x;
longitudinal_accel_init(&longitudinal_accel);
```

- [ ] **Step 2: Update only on a new acceleration sequence**

```c
if (JY61P_GetNewAccelX(&last_accel_sequence, &accel_x))
{
    longitudinal_accel_update(&longitudinal_accel, accel_x);
    stepper_set_longitudinal_accel(longitudinal_accel_get_g(&longitudinal_accel));
}
```

### Task 4: Verify Integration

**Files:**
- Test: `tests/test_longitudinal_accel.c`
- Build: `project/mdk/chasu_newdache.uvprojx`

- [ ] **Step 1: Run all host tests**

```powershell
gcc -std=c11 -Wall -Wextra -Iproject/code tests/test_motion_stop.c project/code/motion_stop.c -o $env:TEMP\test_motion_stop.exe
gcc -std=c11 -Wall -Wextra -Iproject/code tests/test_speed_profile.c project/code/speed_profile.c -o $env:TEMP\test_speed_profile.exe
gcc -std=c11 -Wall -Wextra -Iproject/code tests/test_longitudinal_accel.c project/code/longitudinal_accel.c -o $env:TEMP\test_longitudinal_accel.exe
& $env:TEMP\test_motion_stop.exe
& $env:TEMP\test_speed_profile.exe
& $env:TEMP\test_longitudinal_accel.exe
```

- [ ] **Step 2: Check the data path and build firmware**

```powershell
rg "JY61P_GetNewAccelX|longitudinal_accel_update|stepper_set_longitudinal_accel|longitudinal_accel_to_stepper_offset" project/code project/user/src
& 'D:\Develop\Keil5\keil_mdk\UV4\UV4.exe' -b 'project\mdk\chasu_newdache.uvprojx'
```

Expected: every data-path function has a live caller; build output reports
`0 Error(s), 0 Warning(s)`.
