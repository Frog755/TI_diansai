# chasu_newdache Firmware Rules

## Scope

- Application code lives in `project/code/` and `project/user/src/`.
- `libraries/` is vendor code. Do not modify it for application refactors.
- `project/mdk/` contains Keil configuration and generated build output. Do not edit generated files by hand.
- `tests/` contains host-side behavior checks for standalone control helpers.
- `docs/superpowers/specs/` stores approved design notes; `docs/superpowers/plans/` stores implementation plans. These files are not part of the firmware build.

## Refactoring Rules

- Preserve control behavior, pin assignments, timer allocation, PID gains, and user-set thresholds unless the task explicitly changes them.
- Prefer modifying an existing application module over adding a source file.
- Merge a helper only when it has one caller and does not define an interrupt, hardware, PID, or UART ownership boundary.
- Keep interrupt callbacks, peripheral initialization, PID routines, and actuator drivers as separate functions.
- Use short comments to explain hardware constraints, state transitions, and non-obvious units. Do not narrate obvious assignments.
- Keep application source files in their existing encoding. New documentation and new comments must be ASCII unless the file is already UTF-8.

## Verification

- Run the three host tests in `tests/` when their corresponding modules change.
- Build the complete firmware with:
  `& 'D:\Develop\Keil5\keil_mdk\UV4\UV4.exe' -b 'project\mdk\chasu_newdache.uvprojx'`
- A successful build proves compilation only. Hardware behavior still requires an on-board test.

## Worktree Safety

- Preserve existing uncommitted changes and generated Keil artifacts.
- Do not delete files, directories, or Git history without explicit user approval.
