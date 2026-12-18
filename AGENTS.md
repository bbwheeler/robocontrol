# AGENTS.md — RoboControl

## Architecture

`main.rs` is wiring: load config, bind the UDP socket, run the receive/watchdog
loop, handle SIGINT/SIGTERM. `control.rs` is the pure control state (raw µs →
calibrated µs → slew, failsafe). `pwm.rs` holds the PCA9685 timing math (µs ↔
counts, derived prescale) and `Output`, the only hardware-coupled type. `config.rs`
is serde + validation. Dependency direction: `main → {config, control, pwm}`,
`pwm → control`, `control → config`; tests live inline as `#[cfg(test)]` modules.

`config.toml` is µs-based and rejects unknown keys. The `ROBOCONTROL_` environment
prefix also merges into config: `ROBOCONTROL_MAV.PORT=14551` (underscore after the
prefix, dots between levels). Only `RC_CHANNELS_OVERRIDE` is decoded.

## Developer commands

```bash
cargo test                                  # hardware-free suite, no Pi needed
cargo clippy --all-targets -- -D warnings
cargo fmt --check

cargo build --release                       # native build, on the Pi
cargo build --release --target armv7-unknown-linux-gnueabihf   # cross build
RUST_LOG=debug ./target/release/robocontrol # run from the dir holding config.toml
```

Host tests use the host toolchain; `.cargo/config.toml` maps only the armv7 target
to the cross linker. Cross prerequisites: `rustup target add
armv7-unknown-linux-gnueabihf` and
`sudo apt install gcc-arm-linux-gnueabihf libc6-dev-armhf-cross git`.
Needs Rust ≥ 1.85. `git` must be on `PATH` — mavlink's build script shells out to
it (no network needed). The cross binary requires glibc ≥ 2.34 on the Pi:
bookworm is fine, bullseye must build natively.

## Gotchas

- **ESC arming**: startup writes `neutral_us` once and the PCA9685 holds it, so
  that write is the arming window. There is no separate arming routine and **no
  dedicated disarm (low-pulse) sequence**; on any clean exit `Output::drop`
  leaves the chip enabled at neutral, and a hard disconnect relies on the ESC's
  own failsafe.
- **Watchdog failsafe**: 500 ms without an `RC_CHANNELS_OVERRIDE` snaps every
  channel to neutral in one step (not slewed) and latches until the next RC frame.
  Heartbeats and other traffic never refresh it, and it is armed only after the
  first RC frame.
- **MAVLink port**: binds `0.0.0.0:<mav.port>` (14550 by default) and ignores
  `target_system`/`target_component`.
- **Channel mapping**: each `[[channel]]` maps one `mavlink_channel` (1–8) to one
  `pwm_channel` (0–15) with µs calibration. Raw 1000–2000 maps linearly onto
  `min_us`/`neutral_us`/`max_us` (identity with the shipped defaults); `0` and
  `u16::MAX` mean neutral; anything else out of range is clamped and warned once
  per excursion. `max_step_us` is per received frame at the nominal 64 Hz, so
  frame loss slows sweeps. No deadband or expo here — the basestation applies
  both.
- **Shutdown**: SIGINT/SIGTERM/SIGHUP are handled. Never add `panic = "abort"` to
  a profile: it skips `Drop` and leaves the last pulse on the chip.
- **Working directory**: `config.toml` is found relative to the current directory;
  there are no CLI options. The example unit in `scripts/systemd/` pins
  `WorkingDirectory=/etc/robocontrol` for this reason.

### Tools

Credentials for the Forgejo instance git.wheeli.ca can be found in the parent directory (../credentials.md)
