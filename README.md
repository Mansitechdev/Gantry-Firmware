# STM32 gantry controller — Week 16 handover

This firmware is the real-time portion of the NUC + STM32 architecture for the
magnet manipulation gantry. It supports bounded Profile Position (PP) and
Cyclic Synchronous Position (CSP) experiments on an STM32 NUCLEO-F767ZI with
Nanotec PD4-E591L42-E-65-2 CANopen drives. X is node 1; Z is node 3.
Nominal CAN bitrate is 1 Mbit/s; the configured MCU clock is 96 MHz.
The future NUC application is outside this firmware handover.

**Scope:** the Week 16 refactor relocates application code and configuration,
adds a command registry, echo, structured replies and diagnostic sub-reasons.
Existing motion authorization, CAN write policy and stop mechanisms are retained.
Software observations are not safety-rated. Independent machine safeguards,
physical clearance, supervision and vertical load support remain necessary.
A successful software reply does not authorize another motion.

## 1. File map and data flow

All application files below are in `Core/Src`, with corresponding public
interfaces in `Core/Inc` unless noted.

| File / module | Responsibility |
|---|---|
| `main.c` | CubeMX initialization, application objects and initialization, loop and HAL callback forwarding. |
| `app_config.h` | Named application configuration and bounds; includes `csp_config.h`. |
| `csp_config.h` | Compile-time period, derived microseconds and hold-cycle counts. |
| `lab_motion_limits.h` | Compatibility include for application motion configuration. |
| `axis.h` | Axis state, identity, feedback, authorization-related fields and reference data. |
| `console.c` | UART RX interrupt, line buffer, CR/LF, bounded main-loop echo, cancellation latch. |
| `console_commands.c` | Command handlers, application session state, monitoring and motion orchestration. |
| `console_registry.h` | Single ordered command registry: predicates, handlers, stable reply keys, gate partition and help. |
| `console_reply.c`, `console_errors.h` | Final command reply encoding and stable error codes. |
| `app_diagnostics.c` | Read-only drive inventory, scaling/PDO and timing-log output helpers. |
| `motion_control.c` | Motion authorization, preparation, PP, clear/disable and stop handling. |
| `cia402.c` | CiA 402 state decoding. |
| `pdo_mode.c` | Guarded PDO configuration transaction and verification. |
| `can_driver.c` | CAN queues, receive service, guarded transmit policy and diagnostics. |
| `canopen_nmt.c` | NMT request/heartbeat handling. |
| `canopen_sdo.c` | Object dictionary access and confirmed writes. |
| `canopen_pdo.c` | PDO encoding and feedback decoding. |
| `canopen_sync.c` | Timer-based SYNC, mailbox ownership, target TX completion, deadlines and first latched scheduler fault. |
| `csp.c` | Fixed-point trajectory generation and feedback checking. |
| `csp_exchange.c` | Cyclic exchange phase state machine. |
| `csp_production.c` | Production preflight, coordinated exchange, shutdown request and read-only stop observation. |
| `timing_log.c` | Fixed-size RAM timing capture. |
| `sync_group.c` | Legacy X1/X2 synchronization group state and diagnostics; not the physical X/Z application mapping. |
| `makefile.defs` (root) | Build extension for extracted files when existing generated CubeIDE source lists omit them. |

Application flow:
```text
USART3 RX interrupt -> Console_OnRxComplete -> line buffer / cancellation
main loop -> CAN RX service + application supervision + Console_Process
Console_Process -> Console_HandleCommand -> ordered registry -> handler
  PP -> motion_control -> guarded CANopen requests
  CSP -> csp_production -> csp + csp_exchange -> canopen_sync -> can_driver
                       -> timing_log + shutdown / stop observation
handler result -> Console_Reply -> UART final reply
CAN / timer interrupts -> scheduler and receive capture -> main-context service
```

CubeMX owns the peripheral and clock configuration in `Timer_Test.ioc`.
Preserve the application forwarding calls and includes in the `USER CODE`
blocks in generated files. The extracted modules are ordinary project sources.
After regeneration, review the diff, source list, callbacks, settings and all
builds before accepting the regenerated output. Do not regenerate merely to
change an application constant. Vendor HAL, startup and system files retain
their existing documentation.

## 2. Change a parameter

Use `Core/Inc/app_config.h` for the application values. Keep build overrides
and hard upper bounds distinct. Do not substitute historical reference
coordinates for physical limits.

| Setting | Current setting / meaning |
|---|---|
| `APP_X_NODE_ID`, `APP_Z_NODE_ID` | 1, 3 |
| `APP_CORE_CLOCK_HZ`, `APP_CAN_BITRATE_BPS` | 96 MHz, 1 Mbit/s; reference values, not hardware clock programming |
| `MOTION_LAB_MAX_DELTA` | Default 50; lab build override 250; hard cap 250 position units |
| `MOTION_LAB_MAX_VELOCITY` | 30 drive-specific velocity units; **not** 30 position units/s |
| `CSP_STEP_MAX_TENTHS` | 3 tenths of a position unit per baseline 10 ms; equivalent generator cap 30 position units/s |
| `CSP_FOLLOW_MAX` | Individual CSP following error bound, 20 drive position units |
| `CSP_AXIS_ERROR_MAX` | Signed axis-error difference bound, 10 drive position units |
| `CSP_FEEDBACK_MAX_AGE_MS` | Existing coarse 20 ms age ceiling; separate from current-cycle check |
| `CSP_HOLD_DURATION_MS` | 500 ms per end |
| `TIMING_LOG_CAPACITY` | 2048 cycle records |

The current-cycle feedback test in `CANopen_SYNC_FeedbackIsCurrent` uses
the selected period and DWT timestamps. It remains mandatory in addition to
the coarse age ceiling; the latter is **not** a substitute for the
period-dependent check. Exchange phase budgets (8/12/8 ms) and startup,
shutdown observation and SDO budgets are preserved; they are not scheduler
deadlines or safety-rated stop times.

Reference offsets are supplied at runtime after physical clearance validation,
relative to actual position. They are not permanent limits. A restarted
drive can report a different coordinate frame.

## 3. Change the CSP period

`csp_config.h` defaults to 10 ms and accepts only 10, 5, 2 or 1 ms.
Build each variant with a consistent `-DCSP_CYCLE_PERIOD_MS=<value>U` define
on all application translation units. Period in microseconds, hold counts,
generator stepping and current-cycle checking follow this selection.
The build banner identifies the selected variant.

The generator uses the largest selected displacement to establish the common
motion cycle count. For nonzero displacement D (in drive position units),
the expected total records are ceil(D * 1000 / (30 * period_ms)) plus two
500 ms holds (each divided by period_ms). At 10 ms and D=100 this is 434;
at 1 ms and D=30 it is 2000. At 1 ms and D=100 it is 4334, exceeding the
existing 2048-record buffer: the production preflight rejects the plan.
Changing buffer size, hold duration or generator speed is a separate
behavioral change, not part of this refactor.

The compile-time period does not automatically change all drive settings.
The existing transaction permits the validated 1-to-10 ms interpolation
transition and requires shorter-period builds to find matching drive
interpolation settings. Both drives must pass configuration/readback;
0x60C2:02 must match -3 and 0x1006 must be zero or the selected period
in microseconds. The shorter-period write extension is not implemented
at this baseline. Do not bypass the existing policy to make a build run.

The legacy idle scheduler can report 20 ms while SYNC is off.
`sync on 10` is a separate disabled-drive diagnostic, not a way to change
production CSP period.

## 4. UART protocol and command extension

USART3: 115200 baud, 8 data bits, no parity, one stop bit. Send one command
line at a time (CR, LF or CRLF); wait for its terminal reply before sending
another. The line buffer holds up to 63 command characters. Echo is
best-effort and drained in short main-loop batches, never transmitted from
the RX interrupt. Do not rely on echo as an acknowledgement. Terminal
local echo should be disabled when using firmware echo. During active
CSP, input is cancellation rather than a new command (the LF completing
a prior CRLF is consumed). This is not an emergency stop.

Typical reply envelope:
```text
status
STATUS | ...
AXIS X | ...
AXIS Z | ...
OK status
```

Each dispatched command has one final reply: `OK <key>` or
`ERR <key> <code> <short text>`. The key is the stable registry response
key, not necessarily the complete input string. Preserve detailed lines
above it; `DETAIL ERR ...` is not a terminal reply. `EVT ...` lines are
asynchronous notifications, including boot and link/motion faults.
Ignore echo when classifying replies, and treat events separately.
An event can occur outside any outstanding command. Do not pipeline commands;
if a reply or communication is lost, do not automatically repeat motion.
See `console_errors.h` for the complete code list. The console error
namespace is separate from the PP result/stage and CSP reason/detail values.

To add a command:
1. Add a row to `CONSOLE_COMMAND_LIST` in `console_registry.h` with unique
   handler ID, syntax, response key, gate partition, predicate and help.
2. Define `Handle<ID>(const char *, const console_command_args_t *)` in
   `console_commands.c`. Return a `console_error_t` from all paths;
   leave final reply emission to the dispatcher.
3. Preserve matching order, existing authorization and active-SYNC gate.
   Do not add a gate exception merely to expose a new command.
4. Add registry/handler tests and review generated help. Build and verify
   behavior offline before any supervised hardware validation.

The registry is the source of truth for help. Command families (not a
powered-motion procedure):

| Syntax | Reply key | Purpose |
|---|---|---|
| `status` | `status` | Read system and axis status. |
| `log start` | `log_start` | Start disabled-drive diagnostic capture; SYNC must already be active. |
| `log stop` | `log_stop` | Stop diagnostic capture. |
| `sync off` | `sync_off` | Stop diagnostic SYNC and capture. |
| `sync reset` | `sync_reset` | Request transport-fault reset; existing guards apply. |
| `sync on 10` | `sync_on` | Start 10 ms disabled-drive SYNC diagnostic only. |
| `pdo mode pp\|csp` | `pdo_mode` | Select and verify PDO configuration while disarmed. |
| `ref x\|z <minus> <plus>` | `ref` | Validate manual clearance window; not homing. |
| `nmt start\|preop x\|z\|all` | `nmt` | Request NMT state; existing guards apply. |
| `arm` | `arm` | Request software motion authorization; no automatic motion. |
| `enable x\|z pp` | `enable` | Prepare/enable PP; standalone CSP enable remains refused. |
| `disarm` | `disarm` | Revoke software authorization; holding torque unchanged. |
| `disable x\|z\|all` | `disable` | Request drive disable; approved Z load support required. |
| `clear x\|z` | `clear` | Request fault clear. |
| `csp x\|z <delta>; csp xz <dx> <dz>` | `csp` | Run bounded CSP trajectory using existing preflight. |
| `csp inspect [x\|z]` | `csp_inspect` | Read CSP capability and timing configuration. |
| `pdo map x\|z` | `pdo_map` | Read PDO maps and transmission types. |
| `tx diag` | `tx_diag` | Read last CAN transmit diagnostic. |
| `scaling x` | `scaling_x` | Read X scaling and torque objects. |
| `scaling z` | `scaling_z` | Read Z scaling and torque objects. |
| `x stop feedback` | `x_stop_feedback` | Read X stop feedback; not safety-rated. |
| `halt x\|z` | `halt` | Request existing guarded halt; not an E-stop. |
| `halttest x <delta> <20..500ms>` | `halttest` | Existing supervised X halt experiment. |
| `move xz <dx> <dz>` | `move_xz` | Bounded coordinated PP move; existing guards apply. |
| `move x\|z <delta>` | `move_axis` | Bounded independent PP move; existing guards apply. |
| `log dump` | `log_dump` | Print retained timing records when capture stopped. |
| `log clear` | `log_clear` | Clear timing records. |
| `help` | `help` | List the command syntax and purpose. |

## 5. CSP diagnostics and timing evidence

`CSP RUN` retains original result, reason, attempted/accepted cycles,
tracking limits, final mask and shutdown masks. `CSP STOP OBS` records
read-only observations, not safety-rated stop measurements.

```text
CSP DIAG | detail=<id> axis_bit=<mask> cycle=<n> sync_fault=<id> FIRST_FAILED_CHECK
```

- Original reasons: 0 OK, 1 invalid/start, 2 SYNC, 3 stale feedback,
  4 drive, 5 window, 6 following, 7 skew, 8 cancelled, 9 transport, 10 log.
- `csp_production.h`: `CSP_DIAG_*` detail enum. 101–125 cover startup
  and run refusal; 201–220 cover exchange/transport/shutdown checks.
- `canopen_sync.h`: `SYNC_DIAG_*` identifies scheduler errors (0 means
  no latched detail); separates missing/pending target, pending SYNC,
  controller busy, submission/abort/CAN errors and timeout.
- Axis bit: 1 X, 2 Z, 0 system/unspecified. Cycle 0 is pre/post-run.
- An earlier check can mask a later failure; the first diagnostic is
  evidence of the failed check, not automatic proof of root cause.

Save `log dump` output before another trajectory or reset of capture.
The CSV is delimited by LOG_BEGIN and LOG_END and may be followed by a
terminal reply. Time columns use DWT counts (96 MHz configured clock;
use unsigned modular subtraction across wrap). Legacy x1/x2 CSV columns
carry X/Z feedback in the physical X/Z production runs; the target mask
identifies valid targets. A record is an accepted cycle, not necessarily
every attempted cycle. Keep the summary and raw CSV together, with
firmware commit, period, ELF hash and experiment identity.

## 6. Offline regression and build

From the repository root, run the existing scripts and transaction model:

```bash
bash tools/run_motion_policy_tests.sh
bash tools/run_csp_generator_tests.sh
bash tools/run_csp_period_tests.sh
work=$(mktemp -d)
gcc -std=c11 -Wall -Wextra -Werror \
    tests/period_transaction/test_transaction.c -o "$work/transaction"
"$work/transaction"
rm -rf "$work"
```

The period runner tests 10, 5, 2 and 1 ms. The transaction model is separate
from the actual production PDO transaction tests. Host results exercise
software and simulated bus behavior, not physical hardware.

Use the existing CubeIDE `lab_csp` configuration and ARM cross compiler.
Keep its existing supervised lab defines (including the selected lab
displacement/velocity caps and production opt-in); do not change defaults
or interlocks. For each period use the corresponding define, perform a
clean build and save its ELF, MAP, build log, compiler version, Git commit,
memory usage and SHA-256. The generated make build uses
`make -C lab_csp clean` and `make -C lab_csp -j4 all`.
With a toolchain lacking the CubeIDE-specific
`-fcyclomatic-complexity` option, use a compatible compiler or remove
only that unsupported reporting flag temporarily from the generated build
files and restore them afterwards. Review the build banner and effective
defines, not just filenames. The build identifier is period-specific,
not commit-specific. Never overwrite archived regression binaries.

## 7. Validation status and known limitations

### Verified baseline

- Original validated firmware: v1.0 (2961b48).
- Refactored firmware baseline: 9a873e7.
- 973 host-test checks and groups passed.
- Firmware builds verified at 10, 5, 2 and 1 ms.
- Post-refactoring 10 ms independent and coordinated PP tests passed.
- Post-refactoring 10 ms independent and coordinated CSP tests passed.
- All 400 attempted CSP exchanges in those two runs were accepted.
- Maximum individual CSP tracking error: 1 position unit.
- Maximum coordinated axis-error difference: 2 position units.
- UART echo, help, structured replies and timing logs verified on hardware.

### Supported development configuration

Use the lab_csp CubeIDE build configuration for the
supervised CSP bench implementation.

Generated build directories are excluded from version control.
Regenerate the build and debug launch configuration in CubeIDE.

Older project configurations are retained for historical
reproducibility and are not the recommended handover configuration.

### Known limitations

- Independent X operation at 1 ms was demonstrated before refactoring.
- Coordinated operation at 1 ms is not yet validated.
- Powered 2 ms and 5 ms validation remains outstanding.
- Shorter-period drive configuration writes remain limited.
- The experimental first-SYNC timing fix is maintained separately.
- Hardware cancellation validation evidence remains to be confirmed.
- CST and the NUC-side application are outside the completed implementation.

### Safety and operating prerequisites

The implementation is intended for supervised bench experiments.
Software reference windows are not homing or physical safety devices.

Firmware shutdown observations are not safety-rated stopping
measurements. Follow the approved laboratory operating and
independent emergency-stop procedures.

Do not rearm on an unresolved fault.
