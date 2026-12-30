# SEDS CoreLib on the DAQ Board

DAQ-Board takes [SEDS CoreLib](https://github.com/University-at-Buffalo-SEDS/seds-corelib),
the shared application code of the SEDS boards, after the PowerBoard26 pilot.
It uses CoreLib v0.1.1, pinned by commit
`19e854fc985ec19355682ad91b678d36b40530c6` in `cmake/seds_corelib_fetch.cmake`,
the same way as LaunchCore: the checkout is cached in
`.deps/seds-corelib-<commit>/` (it survives `build.py clean`, and with that
commit there no network is needed), and a cached checkout at any other commit
is fetched again. `-DFETCHCONTENT_SOURCE_DIR_SEDS_CORELIB=/path` builds
against a local CoreLib checkout instead.

CoreLib is built with the board's toolchain and flags (it is added after
SEDSnet and `TELEMETRY_ENABLED`), only with the modules below, and with
`SEDS_CORE_FAIL_REPORT=OFF` (a failure is the returned status; no text tables).
The release link is not LTO: CoreLib is an ordinary static library built
with the board's flags (`-ffunction-sections -fdata-sections`), and the link
keeps only the functions the board calls. STAMP and HEALTH are header-only
(inline). Without telemetry (`--no-telemetry`) only CoreLib's include path
is used.

## Where the code lives now

| was in this repository | now | this board's name for it |
|---|---|---|
| the two unchecked `(void)seds_dtype_set_scheduling_class(..., -1)` lines in `telemetry_configure_timesync_locked()` | CoreLib SAFETY `seds_core_declare_safety_types()` with the table `k_telemetry_safety` in `telemetry.c` | `telemetry_declare_safety_locked()`, retried by `telemetry_retry_safety_locked()` |
| the tuning block in `init_telemetry_router_locked()` (`payload_compress_threshold = SIZE_MAX`, `batch_max_delay_ms = 0`, with its own get/set) | CoreLib SAFETY `seds_core_tuning_no_batch(true)` (the same get, two fields, set), still before `seds_router_new()` | - |
| `board_temperature_math.h` | CoreLib HEALTH `seds_core_temperature_convert()` / `seds_core_temperature_pack()` | `board_temperature_math.h` keeps `board_temperature_convert/pack` as macros |
| BOARD_HEALTH words 0..4 and the TLSF words 7..10 with flag bit 0 in `board_health_poll()` | CoreLib HEALTH `seds_core_health_begin()`, `seds_core_health_put_tlsf()` | word 6 (watchdog missing mask), words 11..23 (SD, configuration, ADC blocks) and the board flags stay in `board_health.c` |
| `board_stamp_epoch()` / `board_stamp_ms()` in `board_stamp.h` | CoreLib STAMP `seds_core_stamp_epoch()` / `seds_core_stamp_ms()` | `board_stamp.h` keeps both names as macros |
| `log_error_impl[_locked]()` behind `log_error_{a,}synchronous()` (and the `asyncronous`/`syncronous` spellings), `print_telemetry_error()` | CoreLib LOG `seds_core_log_error_v()`, `seds_core_print_error()`, bound at build time by `Core/Inc/board_corelib_port.h` (`SEDS_CORE_PORT_HEADER`): router `g_router.r` made by `init_telemetry_router()`, lock `telemetry_router_enter/leave()`, sink `printf` to stdout, type `SEDS_DT_TELEMETRY_ERROR` (SEDSnet's built-in 0) | the same five names in `telemetry.c` as thin wrappers |

## The error log

The error string frame is unchanged: the same 513-byte format buffer, the
length clamped to 512 (the fix of de07493 is CoreLib's too), sent with
`seds_router_log_string_ex(router, SEDS_DT_TELEMETRY_ERROR, ...)`, queued for
the asynchronous names and at once for the synchronous ones, under the
router mutex, with the router made on first use. CoreLib 0.1.0 refused type 0
and would have dropped every string; 0.1.1 sends the bound type as given.
`print_telemetry_error()` writes `Error: <SEDSnet's text>\r\n` to stdout as
before; two corner cases differ: the text is cut at 95 bytes (SEDSnet 11.0's
longest is 21), and if SEDSnet cannot produce the text the result is returned
without the old follow-up TELEMETRY_ERROR frame. Nothing in this board calls
these functions today, so the release image contains none of them; they stay
for code that reports errors. `tests/test_corelib_log_router.py` sends through
the actual wrappers into a real host SDK router and checks the frame its side
emits is type 0 with the text; `tests/test_error_format_bounds.py` checks the
clamp under ASan against CoreLib's `log.c` built with the board's port header.

## The safety types

`k_telemetry_safety` declares **ABORT and FLIGHT_COMMAND** urgent, exactly
the two types this board declared before (`telemetry_configure_timesync_locked()`
called `seds_dtype_set_scheduling_class()` for `SEDS_DT_ABORT` and
`SEDS_DT_FLIGHT_COMMAND`, in that order), ABORT first. The set is not
changed: VALVE_COMMAND and ACTUATOR_COMMAND are added with the SEDSnet 11.1
bump, in the same commit, because under SEDSnet 11.0 an urgent type is
scheduled at 255 instead of its schema priority in this board's queues.

Under SEDSnet 11.0, SEDSnet still protects the name `ABORT` itself and never
batches `*_COMMAND`; the urgent table adds the scheduling priority. From
SEDSnet 11.1 the urgent table is the only protection, which is why the
declaration is checked.

CoreLib checks every type before declaring any (an unknown type declares
none; a full urgent table keeps those declared before it) and checks every
SEDSnet result. **On a failure the board keeps running** (the PowerBoard26
policy). The declaration still runs first in
`telemetry_configure_timesync_locked()`, before time sync, but a refusal no
longer goes unnoticed and does not fail the router: it

- prints `Error: failed services 0x10 (<status>)` on the board's stdout,
- sets bit `0x10` of `g_telemetry_service_faults`, sent in BOARD_HEALTH
  word 6 bits 16..23 (so word 6 bit 20; bits 0..15 stay the watchdog missing
  mask). The GroundStation already decodes these bits for every board
  (`service_faults`),
- is retried every `TELEMETRY_SERVICE_RETRY_MS` (5 s) from
  `telemetry_poll_timesync_locked()` until it succeeds; the router, CAN,
  discovery, acquisition and BOARD_HEALTH keep running meanwhile.

`seds_core_safety_failed_type()` names the type it stopped at (debugger).
`tests/test_corelib_safety.py` runs the actual declaration and retry code
with CoreLib's `safety.c` on the host SDK: refusal, fault bit, no retry
before 5 s, retry clearing it, the 32-bit wrap, and only ABORT then
FLIGHT_COMMAND declared.

## Not moved yet

- **`board_stamp_key()`**: not identical. This board refuses
  `ms >= 2^48 - 1`, CoreLib's `seds_core_stamp_key()` only `ms > 2^48 - 1`
  (one value later; CoreLib `docs/migration.md`, drift 7). The key stays in
  `board_stamp.h` until that drift is settled in its own change.
- **ROUTER**: not drop-in. `log_telemetry_asynchronous()` here keeps the
  simulator's refusal snapshot (`SEDS_FIRMWARE_SIM_TEST`),
  `process_all_queues_timeout()` keeps this board's queue-service counters,
  and `log_telemetry_captured()` / `log_telemetry_heartbeat_asynchronous()`
  have no CoreLib counterpart. The release link is not LTO, so the board's
  callers would also pay a call into CoreLib that they do not pay today.
- **CRC32**: not drop-in. CoreLib's unit stays off the fast path until its
  self-test passes and drops the board's split-call test (a behaviour change,
  as on PowerBoard26).
- **PERSIST**: new in CoreLib; the board's `persistent_store` records are not
  replaced by CoreLib 0.1.1.

## Tests

`tests/corelib_src.py` finds the pinned CoreLib checkout (or
`SEDS_CORELIB_DIR` / `FETCHCONTENT_SOURCE_DIR_SEDS_CORELIB`) and clones the
pinned commit into `.deps/` when no build has fetched it yet. Host tests that
compile board sources take `-I corelib_include()`; tests that read moved code
read `corelib_src("log.c")`.
