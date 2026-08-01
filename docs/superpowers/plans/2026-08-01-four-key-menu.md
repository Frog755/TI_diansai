# Four-Key Firmware Menu Implementation Plan

**Goal:** Add the approved four-key menu and expose the requested existing
control values for adjustment without changing their defaults.

## Tasks

- [ ] Add a host-side menu interaction test with SDK stubs and verify it fails
      before the new menu interfaces exist.
- [ ] Export the acceleration/deceleration and stopping threshold variables
      from their owning control modules, retaining the current defaults.
- [ ] Replace the path-only `menu.c` behavior with the fixed menu tree,
      browsing/editing state, pointer rendering, and long-press return logic.
- [ ] Make `main.c` reserve KEY1 for start, restore the normal debug screen
      after starting, suppress debug overlays while the menu is active, and
      add acceleration/deceleration values to that screen.
- [ ] Prevent tracking display writes from overwriting the active menu.
- [ ] Add a centralized topic preset table, immediate apply interface, topic
      start permission, and topic-specific A/B stopping selection.
- [ ] Run the menu, motion-stop, speed-profile, and longitudinal-acceleration
      host tests; then build the Keil project.
