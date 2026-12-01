# LaunchCore 3.0 security model

DAQ-Board runs the SEDS LaunchCore 3.0 security model (LaunchCore
`4d11fbd`, pinned in `cmake/launchcore_stm32.cmake`): the bootloader checks an Ed25519
signature on every application image it installs or boots, and trusts only
the team signing key. LaunchCore's own documents describe the model in full:
`docs/security_model.md`, `docs/key_management.md`, `docs/provisioning.md`
and `docs/migration.md` in the pinned checkout
(`build/<subdir>/_deps/sedslaunchcore-src/`).

## What the bootloader checks

- **Signing bootloader** (flight, the default build): the image header must
  be signed by a built-in key; CRC-32, SHA-256 and the signature of the slot
  are checked on every boot (`LAUNCHCORE_VERIFY_AT_BOOT`), and a slot that
  fails is not run.
- **No-sign bootloader** (bench, `--no-sign`): checks CRC-32 and SHA-256 but
  no signature, and runs signed (flight) and unsigned images alike, so bench
  boards can use the release artifacts. Never fly it.
- `strings` on the bootloader binary tells them apart:
  `LAUNCHCORE-SIGNING-ED25519` or `LAUNCHCORE-NO-SIGN-BENCH-BUILD`.

Verifier: Monocypher (`LAUNCHCORE_ED25519_BACKEND=monocypher`, about 13-17 ms per check at 160 MHz). Hashing hardware: the U585 CRC unit computes CRC-32 in the bootloader (`crc32_stm32.c`; the application keeps the software CRC-32, see Sizes) and its HASH peripheral SHA-256 (`sha256_stm32_hal.c`, `LAUNCHCORE_HARDWARE_SHA256`) in the bootloader and the application; verify-at-boot of a 1 MiB image takes about 45-60 ms.

## Team key

`keys/seds-signing.pub` is a copy of LaunchCore's `keys/seds-signing.pub`
(the same file in every board repository): key id `0x8c831a93`, fingerprint
`SHA256:931a838c8477e3bccb9dcf49d8ff39c3`. Every signing bootloader is built
with it (`LAUNCHCORE_SIGNING_PUBLIC_KEYS`), and `tests/test_launchcore_security.py`
checks its key id. The encrypted private key is not copied into this
repository: images are signed with `keys/seds-signing.lckey` of the pinned
LaunchCore checkout, or the file given with `--key-file`. Only the passphrase
is secret; see LaunchCore's `docs/key_management.md`.

## Building

```sh
./build.py build --release                 # flight: signing bootloader, signed image (asks for the passphrase)
./build.py build --release --passphrase-fd 3  # passphrase from a pipe
./build.py build --release --no-sign       # bench: no-sign bootloader, unsigned image
./build.py test --all --release            # simulator qualification (throwaway key)
```

- **Flight** (default): CMake builds the signing bootloader and packages the
  application unsigned; `build.py` then signs the image with
  `tools/launchcore_sign.py image` and rebuilds the factory image from it.
  The passphrase comes from `--passphrase-fd N`, `--passphrase-file F`
  (mode 600), `LAUNCHCORE_KEY_PASSPHRASE_FD`/`_FILE`, the OS password store
  (`tools/launchcore_keys.py remember --key-file <lckey>` in the LaunchCore
  checkout; `--no-keyring` ignores it) or the terminal prompt. The OTA
  `.seds` file is made from the signed image.
- **Python packages for signing**: LaunchCore's key and signing tools need
  `cryptography`, `argon2-cffi` and `keyring`. On first use they create a venv
  in this repository's `.venv` (git-ignored; `uv` when installed, else
  `python3 -m venv`), install LaunchCore's pinned `tools/requirements.txt`
  there and reuse it for every build tree. `LAUNCHCORE_VENV=DIR` puts it
  elsewhere. If uv's cache is not writable (a `~/.cache/uv` once created with
  `sudo`), the install retries without the cache and then with pip; fix the
  cache with `sudo chown -R "$USER" ~/.cache/uv` or `uv cache clean`.
- **Bench** (`--no-sign`): no-sign bootloader, image labelled unsigned
  (`mkimage.py --no-sign`). Bench boards run signed flight images too.
- **Simulator** (`build.py test --all`, and peers built by the network bay):
  `SEDS_FIRMWARE_SIM_TEST=1` builds trust a throwaway key that CMake creates in
  the build tree (`build/<subdir>/launchcore-test-key/`), and the image is
  signed with it, so qualification exercises the signing bootloader without
  the team passphrase. CMake refuses that key outside simulator builds.
  The simulator models no HASH peripheral, so simulator builds give the
  bootloader the software SHA-256 (flight and bench bootloaders use HASH),
  and `sim/board.json` gives the factory boot 3000 ms of virtual time for
  hashing the whole image in software.

`cmake/launchcore_signing.py` holds this logic (the same file in every board
repository).

## Flash layout

| Region | LaunchCore 2.x | LaunchCore 3.0 |
| --- | --- | --- |
| Bootloader | `0x08000000, 32 KiB` | `unchanged` |
| Slot A (header 0x400) | `0x08008000, 1856 KiB` | `unchanged` |
| Delta | `0x081D8000, 128 KiB` | `unchanged` |
| Metadata 0/1 | `0x081F8000 / 0x081FA000` | `unchanged` |
| Persistent store | `0x081FC000, 16 KiB` | `unchanged` |

The DAQ already had a 32 KiB bootloader region, so the layout is unchanged; the signing bootloader fits it with 10 KiB to spare. `tests/test_launchcore_security.py` checks that `Bootloader/board_config.h`, the linker scripts, the CMake addresses and `sim/board.json` agree.

## Sizes (Release)

| | Before (LaunchCore 2.x, `a2f9369`) | After (3.0) |
| --- | --- | --- |
| Bootloader | 10,200 B of 32,768 (31.1 %) | 22,056 B of 32,768 (67.3 %); no-sign 11,008 B |
| Application | 941,544 B of 1,899,520 | 941,576 B of 1,899,520 (957,944 B free, 49.6 %) |

The application keeps LaunchCore's software CRC-32 and is within a few bytes of its 2.x size. An application built with the CRC-unit backend (`crc32_stm32.c`, about +0.6 KB) failed the full-bay network simulation on Valve: the backend masks interrupts while it borrows the CRC unit that `Core/Src/board_crc32.c` uses for SEDSnet frames, and Valve then dropped CAN TX frames (14 rejections) and ThreadX's check of its data-acquisition thread stack failed in 4 of 5 runs. With the software CRC-32 in the application there were no rejections and that check failed in 1 of 8 runs (0 of 2 for the 2.x firmware); the remaining failure is a write into that stack array (the watermark stays at 2.9 KB free) and is an open item for the Valve firmware. The application only checks metadata and persistent records, so the software CRC costs nothing measurable; the bootloader, which checks the whole image on every boot, uses the CRC unit.

## Provisioning

The DAQ bootloader has no recovery link (LCRP): it never had one (its
`platform_recovery_requested()` returns false and no transport is built), so
it cannot receive provisioning records, and no provisioning region was added.
SEDSnet cryptography is enabled on this board with the HASH-backed provider
(`Core/Src/sedsnet_hardware_crypto.c`), but no end-to-end key is compiled into
the image: keys are registered at run time through
`sedsnet_hardware_crypto_register_key()`, which nothing calls today.
Follow-up: to provision an E2E key, give the bootloader an LCRP transport (a
UART such as the ST-Link VCP), add a one-page provisioning region (8 KiB,
for example taken from the end of the delta region), add the region to the
flash profile, and register the provisioned key at startup with
`launchcore_provision_get(LAUNCHCORE_PROVISION_TAG_E2E_KEY, ...)`.

## Hardware checks before flight (HITL)

- [ ] Wired factory flash of the new layout (`./build.py flash --release --method stm32prog-cli`, factory image, persistent store erased): a 2.x bootloader cannot be replaced by OTA here (bootloader bundles are not used on this board), and a 3.0 signing bootloader needs a signed image.
- [ ] `strings` on the flashed bootloader binary shows `LAUNCHCORE-SIGNING-ED25519`.
- [ ] Signed boot: the team-key-signed factory image boots, the application confirms, ThreadX and CAN come up; boot is about 50-80 ms slower (verify-at-boot: CRC unit, HASH, Monocypher).
- [ ] Unsigned image refused: an app-only flash of a `--no-sign` (or test-key) image at `0x08008000` does not run; the board stays in the bootloader. Re-flash the signed image afterwards.
- [ ] OTA: a delta `.seds` built from two signed images installs over the network and the new image boots and confirms.
- [ ] Rollback: an OTA image that never confirms is rejected after the boot attempts and the previous signed image runs again.
- [ ] Watchdog: with the IWDG option bytes in software mode the bootloader's verify time cannot trip the watchdog; confirm the option bytes (IWDG_SW) on one board.
- [ ] Bench boards: a `--no-sign` bootloader runs the signed release image.
