# as7343

Platform-agnostic Rust driver for the **AS7343** 14-channel spectral sensor
(ams OSRAM). `no_std`, built on `embedded-hal` 1.0, with both blocking and async
APIs generated from a single source.

## Highlights

- **Typestate state machine** — `Uninit → Sleep → Idle → Active` enforced at
  compile time; invalid transitions don't compile.
- **One driver, written once** — the blocking and async drivers share identical
  register sequences via macros (`src/driver_macros.rs`); the async type is
  re-exported as `As7343` at the crate root.
- **Zero-copy data path** — a single I2C burst read (ASTATUS + DATA_0..17) is
  overlaid with `zerocopy` (`SpectralDataRaw`) and converted to `ChannelData`
  with no per-sample allocation.
- **`wire` feature** — COBS-framed `#[repr(C)]` packets (`SpectralPacket`,
  `CompactPacket`, `StatusPacket`, `CommandPacket`, …) for USB/serial transport.

## Features

The domain types compile with **zero features**. Features gate driver flavors and
integrations:

| feature | enables |
|---|---|
| `blocking` | blocking `embedded-hal` driver (default) |
| `async` | async `embedded-hal-async` driver (default) |
| `shared-bus` | `embedded-hal-bus` shared-I2C support |
| `async-stream` | `futures`/`async-stream` streaming helpers |
| `embassy-interrupt` | embassy interrupt-driven reads |
| `embassy-time` | embassy timing |
| `embassy-streaming` | embassy interrupt + time streaming |
| `defmt-03` | `defmt` logging derives |
| `wire` | COBS wire packets for host transport |

## Datasheet

The registers follow the AS7343 datasheet, DS001046, from
[ams OSRAM](https://ams-osram.com).

## Tests

Driver unit/integration tests run on the desktop:

```bash
cargo test --features "blocking,async,embassy-interrupt,embassy-time,embassy-streaming"
cargo test --test core_types          # a single integration-test file
cargo test --features wire wire::      # filter by module/name
```

## License

MIT OR Apache-2.0
