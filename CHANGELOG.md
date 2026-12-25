# Changelog

All notable changes to the **`as7343`** driver crate are documented here.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

> This crate is pre-1.0 (`0.x`). Per SemVer, breaking changes are expected on minor
> bumps; the entries below are not yet released, so they are grouped under
> **Unreleased**.

## [Unreleased]

A large internal refactor of the `as7343` driver to remove duplication between the
blocking and async drivers, delete dead code, and tighten the public surface, plus
new integer (no-FPU) calibration and additional `wire` packets. No on-the-wire or
hardware behavior changes to the existing data path — the register sequences are
byte-for-byte the same; the existing `embedded-hal-mock` test suite locks that in.

### Added

- `ChannelData::from_hw_order(&[u16; 18], Gain, bool)` — the single source of truth
  for the SMUX cycle-to-channel remap (replaces the three hand-rolled copies).
- `as7343::I2C_ADDRESS` — the default `0x39` address, re-exported at the crate root
  (previously only reachable via `As7343Core::address()`).
- `As7343::<Idle>::apply_config` is now available on the **blocking** driver too
  (under the `wire` feature); it was previously async-only. This closes a
  blocking/async asymmetry.
- `src/driver.rs` — a shared module holding the typestate markers and the driver
  `Error` type so both drivers share one definition (see _Changed_).
- **Integer (no-FPU) calibration** (`core::calibration`): `Calibration` +
  `CalibratedChannels`, built from a dark capture and a dark-corrected white
  reference and applied as parts-per-thousand. `calibrate_dark` / `calibrate_white`
  / `build_calibration` capture helpers on `As7343<_, Active>` (blocking + async),
  reusing the existing `RawCounts`/`BasicCounts`/`PermilleOfBasic` primitives.

#### Wire protocol (`wire` feature)

- `CalibrationPacket` (`0x08`, 64 B, zerocopy) — calibration coefficients
  (per-channel dark offsets + dark-corrected white reference + gain/ATIME/ASTEP
  provenance), transmittable and flash-storable, with
  `from_calibration`/`to_calibration` conversions.
- `ChangeEventPacket` (`0x09`, 12 B) — device→host config-change push: a
  changed-field bitmask plus the resulting config snapshot, so consumers react
  immediately instead of polling the `StatusPacket` heartbeat.
- `DbQueryPacket` (`0x0A`) + `History` records (`0x0B`, reusing the `SpectralPacket`
  layout) — on-demand replay of stored spectral history, terminated by an
  end-of-replay `AckPacket`.

### Changed

- **Typestate markers and `Error` are now driver-agnostic.** `Uninit`, `Sleep`,
  `Idle`, `Active`, and `Error<E>` are defined once in `crate::driver` and
  re-exported from both `blocking` and `asynch`. As a result `blocking::Idle` and
  `asynch::Idle` (and the other markers/`Error`) are now the **same** type rather
  than two distinct ones, so code generic over sensor state works against either
  driver. Existing paths (`as7343::blocking::Idle`, `as7343::asynch::Error`, the
  crate-root re-exports) continue to resolve.
- `Error::Timeout` now exists only when compiled with
  `all(feature = "embassy-interrupt", feature = "embassy-time")` — the only paths
  that produce it. Blocking and default builds no longer carry the variant.
- The blocking and async drivers are now generated from shared method-body macros
  (`src/driver_macros.rs`), eliminating ~2,200 lines of near-verbatim duplication.
  The `As7343` struct itself stays per-module by necessity: a single type cannot
  host both the sync and async inherent method impls (a type implementing both
  `embedded_hal::i2c::I2c` and `embedded_hal_async::i2c::I2c` would get duplicate
  methods — `rustc` E0592).
- The following `Copy` enum methods now take `self` by value instead of `&self`:
  `Gain::multiplier`, `SmuxMode::cycles`, `Channel::index`,
  `Channel::peak_wavelength_nm`.
- **Driver `apply_config` returns `Result<(), Error<E>>`** (was bare `E`), matching
  `measure_once`/`calibrate_*`; the per-field setters convert via the existing `From<E>`.

### Removed

- **`As7343Core`** and the **`core::state`** module. It was a `Config` + `address`
  bag with no I/O-free state-machine logic (despite the "sans-IO core" docs); the
  `config`/`address` are now plain fields on the driver. Use `As7343::config()` /
  `As7343::address()`, `Config` directly, and `as7343::I2C_ADDRESS`.
- **`SpectralData`** and its `from_bytes` / `to_channel_data`, plus
  `ChannelData::from_spectral_data`. It was a strictly-worse duplicate of the
  zero-copy `SpectralDataRaw`. Use `SpectralDataRaw` (and `to_channel_data`) or the
  new `ChannelData::from_hw_order`.
- `src/legacy/**` (~3,000 lines) — dead code that was not part of the compiled
  crate (undeclared, no `mod legacy`).

### Internal

- `debug_assert_eq!(dark.gain, white.gain)` added to `build_calibration` (both
  drivers) as a provenance guard. `MAX_ENCODED_SIZE` rationale updated to cite the
  64-B `CalibrationPacket`.
- Documented the load-bearing `expect` in `read_register` (the buffer is sized to
  `R::WIDTH`, so decode is infallible — a failure would be a register-table bug).
- Updated the two integration tests that referenced the removed `As7343Core` /
  `SpectralData` to exercise the driver accessors and `ChannelData::from_hw_order`.

## [0.1.0]

- Initial AS7343 driver: blocking + async typestate drivers, zero-copy data path,
  COBS wire format (`wire` feature), and Embassy interrupt/streaming support.
