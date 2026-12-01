# Motion lab software patch — 22 November 2026

## IMPORTANT: BUILD/PATCH STATUS — NOT APPROVED FOR POWERED GANTRY OPERATION

This package is derived from the uploaded `Timer_Test(1).zip`. It contains updated sources and STM32CubeIDE configuration XML, **not** rebuilt STM32 executable binaries. The upload's old `.elf` files are intentionally excluded from this package to avoid stale-build confusion.

The environment used for editing does **not** have `arm-none-eabi-gcc`. STM32 builds, embedded runtime tests, CAN bus testing and mechanical motion have NOT been performed. A native GCC syntax-only check on changed C files passed, and the updated host authorization-policy test suite passed **18/18**. The host tests use mocked HAL and mocked motion authorization functions; they are not drive-state or physical safety tests.

## Builds

STM32CubeIDE `.cproject` contains:
- `Motion_lab` — original unchanged diagnostic fallback configuration;
- `Motion_lab_X` — `CAN_TX_LEVEL=2`, `ENABLE_MOTION_COMMANDS=1`, `ENABLE_Z_MOTION=0`;
- `Motion_lab_XZ` — same, with `ENABLE_Z_MOTION=1`.

Both motion configurations define `MOTION_LAB_MAX_DELTA=250`, `MOTION_LAB_MAX_VELOCITY=30`, and **`LAB_ACTUATION_APPROVED=0`**. This is intentional: actuation is locked at compile time while drive unit scaling, stored target, referenced axes and stopping behavior are unresolved. Do **not** flip this guard to `1` merely because firmware compiles. The constants are raw **drive units**, not validated motor turns, millimetres, or physical velocity.

## Source changes

- `Core/Inc/lab_motion_limits.h`: shared bounds and default compile-time lock.
- `Core/Src/main.c`: console `enable x|z`, `disable x|z`, bounded `move x|z <delta>`; submode readback and stale stored-target sanity check before enabling, READY/armed/reference checks before movement; movement gate opens only during the checked synchronous call.
- `Core/Src/motion_control.c`: checked `Motion_HaltAxis` independent of motion permission; `Motion_ProfilePosition` enforces lab velocity cap and a fresh position-relative delta cap, protecting callers other than the console.
- `Core/Src/can_driver.c`: exact RPDO1 controlwords `0x0006` (Shutdown) and `0x010F` (Halt), matching mode/submode/COB-ID/DLC, allowed independently of normal motion gating; other motion RPDOs remain gated. Existing Quick Stop `0x0002` exception remains.
- `tests/can_authorization/test_policy.c`: 8 extra stop-policy checks; **18/18** pass.

## Known blockers before powered test

1. `LAB_ACTUATION_APPROVED=0` prevents enabling and movement even though console commands exist. Independent supervised approval and evidence are required before enabling actuation.
2. `axis->bench_reference_validated` is not established by this patch. Do not bypass it without establishing a valid physical reference, clearance and drive position scale.
3. Previously observed drive stored X target `0x607A=-1000` conflicts with software limit minimum `-870`. The new `enable x` precheck rejects an out-of-limit or non-current stored target, but it does not repair a drive configuration.
4. `0x0006` and `0x010F` are software drive controlword requests, **not a certified emergency stop**. `disable` is not guaranteed if CAN/SDO communication fails. Hardware emergency stop/power removal and safe deceleration require supervised validation.
5. `Motion_ProfilePosition()` is synchronous and can block console handling during movement. Console commands `halt`/`disable` are not an appropriate real-time safety stop during that call. Existing fault handling still requires review. **Do not rely on keyboard stops.**
6. Units for velocity 30 and displacement 250 are unverified. The claim that 250 units = five turns has not been established.
7. The authorization flag remains a non-atomic short-lived boolean; the complete `Motion_EnableAxis()` CiA 402 transitions are not host-tested.
8. Z uses a vertical axis and has not had independent safety validation. `Motion_lab_XZ` is a compile configuration only; it is not approved for powered Z operation.
9. Direct `HAL_CAN_AddTxMessage` calls can bypass `CAN_Driver_IsAllowed`; audit remaining calls before hardware testing.

## In your own STM32CubeIDE

1. Back up your existing workspace project.
2. Open or import the provided `Timer_Test` project **as a separate copy**.
3. Select `Motion_lab_X`, **Project → Clean**, then **Build**. Check compiler `-D` flags and resolve *all* build errors.
4. Select `Motion_lab_XZ`, Clean + Build separately. Do not flash either build.
5. From project root, run `./tools/hash_motion_builds.sh` to produce `MOTION_BUILD_SHA256SUMS.txt` for the freshly built ELFs. These checksums prove file identity, not operational safety.
6. Run `./tools/run_motion_policy_tests.sh` for host policy regression tests.
7. Review drive mode/submode, current/stored target, soft limits, reference, physical stop and brake behavior with the lab supervisor before making a separate actuation-approved build.

Do not use old `.elf` files from the original ZIP: their contents precede these source edits.
