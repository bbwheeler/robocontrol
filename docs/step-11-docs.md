# Step 11 — Documentation refresh

Scope: DESIGN.md §4 Step 11 (issue B4). Branch `review/simplify-robocontrol`.
Files changed: `README.md` (rewrite), `AGENTS.md` (rewrite of architecture,
commands and gotchas), `plan.md`, `notes.md`, `code-review.md` (historical
banner), `DESIGN.md` (status, target tree, Step 11 marked done), plus this file.

No source, config or dependency changes.

## README.md

Rewritten against the Step 1–10 implementation. The old text described a
keyboard app (`crossterm`, WASD controls, `arm_esc()`, `STEER_LEFT_US`,
`rc_car_controller`, counts-based `prescale`) that no longer exists.

New structure:

1. What it is, and the architecture diagram (basestation → WFB-NG → UDP
   `:14550` → `control`/`Output` → PCA9685).
2. Hardware wiring (kept, plus the address note).
3. Pi setup: I2C enable, `i2cdetect`, `i2c` group, Rust 1.85+, `git`.
4. Build: native on the Pi, and the verified cross-compile block, plus
   prerequisites (`git`, ARM gcc, `libc6-dev-armhf-cross`, glibc 2.34 floor and
   the bullseye caveat).
5. Running: `config.toml` is found relative to the working directory, `RUST_LOG`
   levels, the four startup log lines, the "no RC" warning, no CLI options.
6. Configuration reference: every field with unit, valid range and shipped
   value, the extra startup rules (`deny_unknown_fields`, ordering, period
   check, uniqueness), `ROBOCONTROL_` overrides, raw-value mapping, calibration
   procedure.
7. Basestation contract (message, transport, rate, channels, shaping, sender
   failsafe).
8. WFB-NG: plain UDP tunnel, per-frame slew tolerates loss, 500 ms latency
   budget, heartbeats cannot hold the output.
9. Safety behaviour: startup neutral, 500 ms RC-only watchdog that snaps and
   latches, clean SIGINT/SIGTERM/SIGHUP shutdown via `Drop`, no dedicated disarm,
   SIGKILL limitation, never `panic = "abort"`.
10. Testing (`cargo test`, clippy, fmt; hardware-free).
11. Limitations.

## AGENTS.md

Replaced the stale architecture paragraph (mentioned a PWM prescale in config
and dead helpers) with the actual module split and dependency direction.
Corrected the developer commands (host `cargo test`/clippy work; native and
cross builds are separate; `RUST_LOG=debug` run from the config directory) and
the cross-build prerequisites. Gotchas now describe:

* ESC arming: one startup neutral write, no arming routine, no disarm pulse.
* Watchdog: 500 ms, `RC_CHANNELS_OVERRIDE` only, snap-and-latch, armed only
  after the first frame.
* Port: `0.0.0.0:<mav.port>`, target fields ignored.
* Channel mapping: `mavlink_channel` → `pwm_channel` with µs calibration,
  sentinel values, clamp-and-warn, `max_step_us` per frame.
* Shutdown and the `panic = "abort"` prohibition.
* `config.toml` is relative to the working directory; no CLI options.

`arm_esc()`, `translate_message()`, `mavlink_*_to_pwm()`, `HashMap` and the
counts/`prescale` config are gone from both files.

## Historical banners

`plan.md`, `notes.md` and `code-review.md` each start with:

> **Historical document, preserved for reference — superseded by DESIGN.md and
> the current implementation.**

Contents untouched, per DESIGN.md §2.4.

## DESIGN.md

* Status line: was "plan only, no source changes"; now records that Steps 1–11
  are implemented and Step 12 is bench verification on a Pi (the cross build is
  already verified).
* §3 target tree: line estimates replaced with measured sizes and a note that
  the inline `#[cfg(test)]` modules account for most of `config.rs` and
  `control.rs`; `docs/` added.
* §4 Step 11 heading marked done, matching Steps 9 and 10.

Nothing else in DESIGN.md was rewritten; §1, §2 and §3.1–3.4 already matched the
implementation.

## Claims verified rather than copied

| Claim | How checked |
|---|---|
| `ROBOCONTROL_` override syntax | Ran the release binary with `ROBOCONTROL_MAV.PORT=14551` and `ROBOCONTROL_PWM.FREQUENCY_HZ=100`; both took effect in the startup log. `ROBOCONTROL_MAV__PORT` and `ROBOCONTROL_MAV_PORT` are rejected (`unknown field`), so the README documents the dotted form. |
| `config.toml` is read relative to the working directory | `config::load` uses `File::with_name("config")`; the binary runs from the crate root in the same test. |
| Cross build and glibc floor | `cargo build --release --target armv7-unknown-linux-gnueabihf` → ok; `readelf --version-info` highest requirement `GLIBC_2.34`; binary 2 615 592 B. |
| `RUST_LOG` default is `error` | `env_logger::init()` with no default filter: without `RUST_LOG` only the `ERROR` line is printed; `RUST_LOG=info` adds the startup lines. |
| SIGHUP handled | `ctrlc` 3 `termination` feature registers `SIGTERM` and `SIGHUP` (`src/platform/unix/mod.rs`). |
| Every `config.toml` key appears in the README | `grep` over the key names; all ten present. |
| No stale identifiers in README/AGENTS | `grep -nE "crossterm\|arm_esc\|rc_car_controller\|translate_message\|mavlink_.*_to_pwm\|HashMap"` → no hits. |

## Verification

```
cargo fmt --check                              # clean
cargo clippy --all-targets -- -D warnings      # Finished, no warnings
cargo test                                     # 66 passed; 0 failed (0.077 s wall)
cargo build --release --target armv7-unknown-linux-gnueabihf   # ok
readelf --version-info … | grep GLIBC          # highest: GLIBC_2.34
```

`config.toml` was not edited, so the shipped-config guard tests
(`shipped_config_is_valid`, `config_file_is_discovered_by_name`) still pass.

## Left for later

Bench verification (Step 12) is unchanged: pulses, watchdog timing, Ctrl+C and
link-loss behaviour still need a Pi. The README documents the expected values so
Step 12 can check them against measurements.
