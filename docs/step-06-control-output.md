# Step 6 — Extract pure `Control` and thin `Output`

Scope: DESIGN.md §4 Step 6 (decisions D5, D7, D8; issues S7, S11). Branch
`review/simplify-robocontrol`. Files changed: new `src/control.rs`,
`src/pwm.rs`, `src/main.rs`, plus this file.

The per-frame decision logic used to live in `main.rs` (`build_outputs`,
`process_raw_channels`, `send_neutral`) on top of `pwm::AbsoluteControlOutput`.
It is now a pure state machine with no I2C, socket or clock dependency, and the
only hardware-coupled type is `pwm::Output`.

## Module layout

```
main.rs      wiring: config, socket, watchdog loop, MAVLink decode
config.rs    unchanged (validation)
control.rs   new: raw→target µs, slew, failsafe, per-channel state (pure)
pwm.rs       µs↔counts math (pure) + Output hardware wrapper + Drop
```

Dependency edges used: `main → {config, control, pwm}`, `control → config`,
`pwm → control`. `control` also calls `pwm::counts_for_us` from
`neutral_output`, as DESIGN prescribes, so the two modules reference each other
(legal within a crate; there is no crate cycle).

## `control::Control`

```rust
pub struct ChannelState {
    pub pwm_channel: u8,
    pub channel: Channel,      // Channel::try_from(pwm_channel)
    mav_index: usize,          // mavlink_channel - 1, into [u16; 8]
    min_us: u16, neutral_us: u16, max_us: u16, max_step_us: u16,
    current_us: u16,           // starts at neutral_us
    oob_warned: bool,
}

pub struct Control { channels: Vec<ChannelState> }

impl Control {
    pub fn new(cfg: &AppConfig) -> Self                        // infallible
    pub fn apply(&mut self, raw: &[u16; 8])                    // map, then slew
    pub fn failsafe(&mut self)                                 // current = neutral
    pub fn channels(&self) -> &[ChannelState]
    pub fn neutral_output(&self, prescale: u8) -> Vec<(u8, Channel, u16)>
}
```

`raw_to_us` and `slew` moved here unchanged from `pwm.rs`; `ChannelState`
absorbed `AbsoluteControlOutput::apply_raw` (including the warn-once
`oob_warned` latch). `apply` clamps nothing itself: `raw_to_us` already bounds
the target to `[min_us, max_us]`.

`failsafe` sets `current_us = neutral_us` directly, in one step. The old
`snap_to_neutral` free function and `AbsoluteControlOutput` are gone.

`neutral_output` is the pure answer to "what does Drop write": each channel's
neutral in counts, using the same `counts_for_us` as a normal write. At 50 Hz
(prescale 121) both shipped channels yield 307 counts.

## `pwm::Output`

```rust
pub struct Output {
    dev: Pca9685<I2cdev>,
    prescale: u8,
    neutral: Vec<(u8, Channel, u16)>,
    last: [u16; 16],          // indexed by pwm_channel, u16::MAX = unknown
}

impl Output {
    pub fn open(path: &str, address: u8, prescale: u8,
                neutral: Vec<(u8, Channel, u16)>) -> Result<Self>;
    pub fn write(&mut self, channels: &[control::ChannelState]) -> Result<()>;
    fn write_one(&mut self, pwm_channel: u8, channel: Channel, counts: u16) -> Result<()>;
}

impl Drop for Output { /* write neutral, keep the chip enabled */ }
```

`open` also absorbed `open_pca9685` and the prescale/enable calls, so `main`
does not import `linux-embedded-hal` or `pwm-pca9685` at all. `write` converts
`current_us` with `counts_for_us` at write time; `write_one` skips the I2C
transaction when the channel's last written counts are unchanged (D7, S11).

`Drop` replays the precomputed neutral list and logs
`outputs neutral on shutdown`. It does not disable the chip: the ESC must keep
seeing a valid neutral signal rather than silence. Error handling matches the
plan: the first failed write logs `failed to write neutral on shutdown: …` and
stops.

## Receive path

`recv_frame` now returns `Option<[u16; 8]>` and calls `parse_rc_override`, which
is production code rather than `#[cfg(test)]`. One `read_v2_msg` decode returns
the message; any other message type logs `ignoring non-RC message` and returns
`None`, so only RC frames refresh the watchdog. `parse_mavlink` and
`rc_channels` were folded into `parse_rc_override`.

## Main loop

```rust
loop {
    match recv_frame(&socket, &mut buf) {
        Some(raw) => {
            control.apply(&raw);
            output.write(control.channels())?;
            last_rc = Instant::now();
            failsafe = false;
        }
        None if rc_seen && !failsafe && last_rc.elapsed() >= WATCHDOG => {
            log::warn!("no RC overrides for {}ms — outputs to neutral", …);
            control.failsafe();
            output.write(control.channels())?;
            failsafe = true;
        }
        None => {}
    }
}
```

The `failsafe` bool remains the write latch (DESIGN item 4): after the snap it
prevents rewriting identical neutral counts every 50 ms timeout. `rc_seen` is
kept from Step 2 so the first 500 ms before any frame do not log a spurious
watchdog warning; the 2 s "no RC overrides received" warning still fires once.

Removed from `main.rs`: `build_outputs`, `process_raw_channels`, `apply_all`,
`send_neutral`, `open_pca9685`, `parse_mavlink`, `rc_channels`, and
`AbsoluteControlOutput`.

## Tests

Test count 52 → 53. Moved unchanged: 5 `raw_*`, 7 `slew_*`, 3 `apply_raw_*`
(adapted to `Control`), 2 failsafe tests (snap, resume-from-neutral). New:

| Test | Pins |
|---|---|
| `control_starts_at_neutral_in_config_order` | config order, channel mapping, `mav_index`, initial neutral, clear latch |
| `apply_reads_each_channels_configured_mavlink_index` | PWM 0 ← chan1, PWM 1 ← chan3: a frame moves only its own channel |
| `neutral_output_is_the_neutral_counts_per_channel` | `[(0, C0, 307), (3, C3, 307)]` at prescale 121 — the values `Drop` writes |
| `needs_write_only_when_counts_change` | unknown channel writes once; equal counts skip; changed counts write; per-channel tracking |

Deleted: `build_outputs_rejects_out_of_range_pwm_channel` (constructor is now
infallible; config validation owns the check) and
`snap_to_neutral_is_idempotent_and_preserves_channel_mapping` (the function no
longer exists; `failsafe` + mapping are covered by the tests above).
`outputs_follow_config_order_and_start_at_neutral` became
`control_starts_at_neutral_in_config_order`. The main link tests lost their
`MavHeader` assertions with the header.

Drop itself is not exercised (it needs `/dev/i2c-1`); what it writes and when a
write is skipped are both pure functions and are tested.

## Deviations from DESIGN.md Step 6

1. **`recv_frame` drops the header**, per the Step 6 pseudocode, so the
   first-frame `info!` no longer names `sys#`/`comp#`; it now reads
   `RC_CHANNELS_OVERRIDE received — driving outputs`. The per-frame debug log
   keeps the raw channel values. Step 2's header-carrying receiver existed only
   to serve that log line.
2. **`rc_seen` guard kept** in the watchdog branch. DESIGN's pseudocode fails
   safe after 500 ms even before the first frame; the outputs are already
   neutral then, so that would only produce a spurious warning.
3. **`Control::new` uses `expect`** because config validation has already
   rejected `pwm_channel > 15`. This is what makes the constructor infallible
   as the plan specifies; the old fallible builder and its test are gone.
4. **`main.rs` is 178 production lines**, not ~120 (255 with tests). The extra
   is `recv_frame`/`parse_rc_override` (~50 lines) and the Step 2 startup
   logging; the loop body itself is ~40 lines and contains no allocation or
   sleeps beyond the 50 ms socket timeout.
5. **`control` and `pwm` reference each other.** `Control::neutral_output`
   needs `counts_for_us`, and `Output::write` needs `ChannelState`. DESIGN's
   §3 edge list says `pwm → control` only, but its own Step 6 API requires this
   mutual reference; it stays inside one crate and is not a build cycle.

## Verification

```
cargo fmt --check                              # clean
cargo test                                     # 53 passed; 0 failed
cargo test -- --test-threads=1                 # 53 passed; 0 failed
cargo clippy --all-targets -- -D warnings      # Finished, no warnings
grep -rn "AbsoluteControlOutput|snap_to_neutral|apply_all|send_neutral|\
process_raw_channels|build_outputs|active_outputs|parse_mavlink|rc_channels(" src/
                                               # no hits
grep -rn "allow(" src/                         # no hits
```

Startup on the host (no I2C bus), unchanged shape:

```
Config loaded: 2 active channels, I2C path=/dev/i2c-1, port=14550, 50 Hz
MAVLink listener on 0.0.0.0:14550
Error: init PCA9685 on /dev/i2c-1
Caused by:
    0: Failed to open I2C bus '/dev/i2c-1'
    1: No such file or directory (os error 2)
```

## Left for later steps

* `max_step_us` upper bound of 500 and the slew write-up: Step 7.
* Ctrl+C/SIGTERM and `ExitCode` wiring; `Drop` already runs on `?` and panic
  (no `panic = "abort"`): Step 8.
* Bench check that Drop logs `outputs neutral on shutdown` and leaves 1500 µs on
  both pins: Step 12.
