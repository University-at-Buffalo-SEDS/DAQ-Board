Native ownership tests run through the normal command:

```sh
python3 build.py test --release
```

The test prerequisite selects the project's configured SEDSnet `main` or `dev` source and offline fallbacks, then prepares a matching host static library automatically. SEDSnet 4.3.6 or newer, Python 3.11+, Rust/Cargo, CMake and a compatible C sanitizer toolchain are required. Firmware builds keep their existing target, features, allocator, pools and stack settings.

`build/host-sdk/` contains ignored source snapshots, build logs and verified cache metadata. Explicit SDK source overrides are read-only inputs: the helper copies sources and path dependencies before building. Cache identity includes source/header/lock inputs, toolchain, build flags and preparation code; concurrent invocations use an OS lock and publish only complete artifacts. Failed build evidence is retained with its diagnostic path.

No archive environment variable is needed. Qualification tooling may optionally supply `SEDSNET_TEST_SOURCE`, `SEDSNET_TEST_NATIVE_ARCHIVE` and `SEDSNET_TEST_NATIVE_PROOF` together; the helper checks source, header, archive and ignored lock identity before reuse. An arbitrary or stale library is rejected.

The lifecycle regressions insert live production constructor, cache, receive and mutex functions into a host fixture linked to the actual SDK codec/cache. Hardware callbacks are inert. These tests do not prove physical outputs, MCU timing, stack peaks or hardware recovery. The macOS link path does not require GNU `--wrap` or Linux `libdl`; an MSVC host SDK uses `sedsnet.lib`, while the C sanitizer harness requires an appropriate GNU-compatible compiler/pthreads environment (for example Linux/WSL). Platform filename/link handling is distinct from actual Windows/macOS compiler qualification.

Host C builds that compile firmware sources add `-Wno-attributes`: those sources carry GCC-only attributes (`externally_visible`, `noclone`) that clang, Apple's included, reports as unknown, which `-Werror` turns into a build failure. GCC accepts the flag and the firmware build flags are unchanged. Harnesses that paste in static helpers they do not all call pass `-Wno-unused-function`, since clang also warns on unused static inline functions in the compiled file where GCC does not. Tests compare paths after `resolve()`, because macOS temporary folders (`/var`, `/tmp`) resolve into `/private`.

On macOS (Apple clang, ld64) the host tests drop `-no-pie`/`-fno-pie` (ld64 links arm64 executables position-independent only), use `-Wl,-dead_strip` where Linux uses `-Wl,--gc-sections`, run ASan with `detect_leaks=0` (Apple's ASan has no LeakSanitizer), and skip the tests that map the STM32 flash at 0x08000000 (inside the 4 GB `__PAGEZERO` of a macOS arm64 process) or link through GNU `--wrap`. The SD throughput model builds with `-ffp-contract=off` there, since arm64 clang otherwise fuses float multiply-adds and the golden file bytes come out different; the spectral-lines test is skipped when numpy is missing. Linux commands are unchanged.
