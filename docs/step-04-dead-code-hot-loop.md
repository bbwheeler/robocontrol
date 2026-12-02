# Step 4 — Dead code and hot-loop cleanup

Scope: DESIGN.md §4 Step 4 (issues S4, S7, S8, S9, S10). S5 is deferred to
Step 5 because the reviewer's correction showed that deleting the
`i32::MAX` branch breaks `scaled_neutral_magic_returns_neutral`; Step 5 deletes
the branch and that test together. Branch `review/simplify-robocontrol`.
Files changed: `src/main.rs`, `src/pwm.rs` (+ this file).

## Removed

| Item | Where | Why |
|---|---|---|
| `clamp_to_channel` and its 3 tests | `pwm.rs` | No caller. The only remaining range logic is `guard_pwm_value`, which Step 5 deletes. |
| 17-arm `to_pca_channel` match | `main.rs` | `pwm_pca9685::Channel` already implements `TryFrom<u8>` with `Error = ()` (`types.rs:94-108` of the crate). |
| `iter().position()` scan | `main.rs` | The outputs are built once in `app.channels` order, so the index was always the iteration index. |
| Unreachable `None` branch of that scan | `main.rs` | It built an output that startup had already built. Config validation makes `pwm_channel` unique and in range. |
| `if prev_value == duty { duty } else { slew(..) }` | `main.rs` | `slew` already returns `current` when `current == target`. |
| Per-iteration `set_read_timeout` | `main.rs` | Fixed for the life of the socket; now set once after `bind`. |
| Per-iteration `[0u8; 4096]` temporary | `main.rs` | The kernel zeroed 4 KiB on every 15.6 ms iteration. Now `[0u8; 280]`, allocated once. |
| `#[allow(dead_code)]` on `parse_rc_override` | `main.rs` | See "Deviations"; no `allow` remains in the crate. |

## Hot loop, after

```text
bind + set_read_timeout + buffer        (once, before the loop)
loop {
    match recv_frame(&udp, &mut buf) {  // Option<(MavHeader, [u16; 8])>
        Some((header, raw)) => {
            ... one-time info!, debug! ...
            process_raw_channels(&mut pwm_dev, &app, &mut active_outputs, &raw)?;
            last_rc_time = Instant::now();
            failsafe = false;
        }
        None => { ... no-RC warning, watchdog to neutral ... }
    }
}
```

`process_raw_channels` is now:

```rust
for (ch, output) in app.channels.iter().zip(active_outputs.iter_mut()) {
    let mav_ch = (ch.mavlink_channel - 1) as usize;
    let target = pwm::mavlink_raw_to_pwm(raw_values[mav_ch], ch.min, ch.max, ch.neutral);
    output.value = pwm::slew(output.value, target, ch.max_step);
}
apply_all(pwm_dev, active_outputs)
```

No allocation, no linear search, no branch that cannot run. `grep -n "vec!\["
src/main.rs` finds only the test encoder's 280-byte buffer.

Two guards disappeared with the fixed `[u16; 8]`:

* `raw_values: &[u16]` became `&[u16; 8]`, so the `mav_ch >= raw_values.len()`
  check is gone. Config validation restricts `mavlink_channel` to `1..=8`, so
  `mav_ch` is always in `0..=7`. A `0` would now panic instead of being
  skipped, and config validation rejects it before startup (Step 3, P6).
* `active_outputs: &mut Vec<..>` became `&mut [..]`, which is what lets the
  loop hold one mutable borrow for the `zip` pair.

## Output construction

Startup builds the outputs through a new `build_outputs(&[ChannelConfig])`,
which replaces the inline loop and the `to_pca_channel` call:

```rust
let channel = Channel::try_from(ch.pwm_channel)
    .map_err(|()| anyhow!("pwm_channel {} is out of range (valid 0..=15)", ch.pwm_channel))?;
```

`build_outputs` keeps config order and starts every channel at `neutral`. The
new `zip` in `process_raw_channels` depends on both properties, so they now
have a test (see below). Step 6 replaces this function with `Control::new` and
`Output::open`.

## Tests

Two tests added for the constructor that replaced the 17-arm match; the rest of
the suite is unchanged.

| Test | Property |
|---|---|
| `outputs_follow_config_order_and_start_at_neutral` | Outputs stay in config order (3, then 0), map each `pwm_channel` to the same `Channel`, start at `neutral`, and carry the configured bounds. Order matters because `process_raw_channels` pairs by `zip`. |
| `build_outputs_rejects_out_of_range_pwm_channel` | `pwm_channel = 16` fails with a message naming the channel instead of silently mapping to C0. Config validation rejects this first; the constructor fails loudly anyway. |

Red-green check: setting `value: ch.min` in `build_outputs` fails
`outputs_follow_config_order_and_start_at_neutral` (`50 passed; 1 failed`);
restoring `ch.neutral` returns `51 passed; 0 failed`.

Test count: 52 before this step, 51 after. The three `clamp_*` tests are gone
and two tests are new (`52 - 3 + 2 = 51`).

## Deviations from DESIGN.md Step 4

1. **`parse_rc_override` is `#[cfg(test)]` rather than the production entry
   point.** DESIGN Step 4 item 4 keeps `recv_frame -> Option<(MavHeader,
   [u16; 8])>` (corrected by the reviewer so the Step 2 `info!` can still name
   the sender) *and* wants `parse_rc_override` to become the receive path. A
   function that returns only `[u16; 8]` cannot also return the header, so
   production would have to parse the datagram twice. I kept the single parse
   in `recv_frame` and made `parse_rc_override` the byte-level entry point that
   the tests drive. That drops the `allow` without duplicating the parse. Step
   6 removes the header, at which point `parse_rc_override` can lose the
   `cfg(test)` and `recv_frame` can call it.
2. **`build_outputs` extracted into a function.** DESIGN says to make only the
   minimal change to `process_raw_channels`; it does not mention startup. The
   extraction is 18 lines and gives the `Channel::try_from` mapping and the
   order invariant one test each, which the inline loop could not have without
   opening I2C.
3. **`set_read_timeout` errors now propagate** (`?` with context) instead of
   being swallowed with `.ok()` once per iteration. A socket that cannot take
   the timeout is a startup failure, and the loop no longer has a place to hide
   it.
4. **`process_raw_channels` uses `ch.neutral` as the mapping argument**, not
   `output.neutral`. Both come from the same `ChannelConfig`, so they are equal;
   using the config value keeps the `raw -> pwm` call reading like the config.

## Verification

```
cargo test                                             # 51 passed; 0 failed
cargo test -- --test-threads=1                         # 51 passed; 0 failed
cargo clippy --all-targets -- -D warnings               # Finished, no warnings
cargo build --release                                  # Finished
grep -rn "allow(" src/                                 # no hits
grep -n "vec!\[" src/main.rs                           # only the test encoder
```

`cargo clippy --all-targets -- -D warnings` passes without any allowance.
Before this step the same command failed on `clamp_to_channel`; the five
diagnostics once covered by `-A dead_code`/`-A private_interfaces` are gone.

`cargo fmt -- --check` is still not clean repo-wide and was not before. The
lines added by this step are rustfmt-clean, and the step removes five
pre-existing formatting hunks (code deleted in `main.rs`).

Behaviour check with the built binary, run from a directory containing the
shipped `config.toml` and no I2C bus:

```
Config loaded: 2 active channels, I2C path=/dev/i2c-1, port=14550
MAVLink listener on 0.0.0.0:14550
Error: init pca9685 on /dev/i2c-1
Caused by: Failed to open I2C bus '/dev/i2c-1': No such file or directory
exit=1
```

Startup order and messages are unchanged.

## Left for later steps

* `scaled_to_pwm` and its `i32::MAX` branch, `mavlink_raw_to_pwm`,
  `guard_pwm_value` and the `LogCapture` harness: Step 5 item 4.
* `apply_all` writes every channel every frame even when the value did not
  change: Step 6 (`Output::write` skips unchanged counts).
* `process_raw_channels`, `send_neutral`, `absolute_outputs`: Step 6.

No hardware was touched; the bench run is Step 12.
