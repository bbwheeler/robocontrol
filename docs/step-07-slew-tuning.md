# Step 7 — Slew tuning and documented defaults

Scope: DESIGN.md §4 Step 7. Branch `review/simplify-robocontrol`. Files changed:
`config.toml`, `src/config.rs`, `src/control.rs`, `DESIGN.md`, plus this file.

## The reconciliation

The plan quoted two different "sweep" spans for the same step:

| Source | Claim | Math |
|---|---|---|
| `config.toml`, DESIGN §3.1 | steering: 500 µs in 7 frames ≈ 110 ms | 500/80 = 6.25 → 7 frames = 109 ms ✓ |
| `config.toml`, DESIGN §3.1 | throttle: 500 µs in 25 frames ≈ 390 ms | 500/20 = 25 frames = 391 ms ✓ |
| DESIGN Step 12 bench | steering full-left→full-right ≈ 0.1 s | 1000 µs at 80/frame = 13 frames = 203 ms ✗ |

The 0.1 s claim treated one 500 µs deflection as the full lock-to-lock move.
There is no way to satisfy all three with one step size, because a
centre→full deflection is 500 µs while extreme→extreme is 1000 µs, and the
rounding differs: one 1000 µs move is 13 frames, not two rounded-up 7-frame
legs (14).

Resolution: **a "sweep" is one centre→full deflection (500 µs)**, stated
explicitly in `config.toml` and DESIGN Step 7. It is the span the design's
targets were written against (steering snappy, throttle neutral→full smooth),
and it is the only reading under which both the ~110 ms and ~390 ms targets
hold. Extreme→extreme is documented separately rather than derived by doubling.

The shipped `max_step_us = 80`/`20` are unchanged. Raising steering to 143
would make lock-to-lock 109 ms, but it would also halve the time of every other
steering move (the design target is a centre→full sweep) and the values are
already pinned by the shipped-config test. Throttle stays at 20: 391 ms
neutral→full is the plan's smooth target and keeps a full-stick jump away from
the ESC.

## Numbers (nominal 64 Hz → 15.625 ms/frame)

| Channel | `max_step_us` | centre→full (500 µs) | extreme→extreme (1000 µs) |
|---|---|---|---|
| steering (PWM 0 ← chan1) | 80 | 7 frames, 109.4 ms | 13 frames, 203.1 ms |
| throttle (PWM 1 ← chan3) | 20 | 25 frames, 390.6 ms | 50 frames, 781.3 ms |

Steering is 3.6× faster than throttle over the same 500 µs deflection. The
step is applied per received frame: 50 % packet loss doubles every figure above
(D4). A time-based slew would remove that coupling but needs clock bookkeeping
in the pure control core; rejected in D4.

`config.toml` now states the frame interval, both spans and the packet-loss
caveat next to each channel. DESIGN §3.1 carries the same block verbatim.

## Validation

`max_step_us` was only checked for `>= 1`. Step 7 bounds it to `1..=500`: 500 µs
is a whole centre→full deflection at the shipped calibration, so a larger step
is not a slew limit. The check reuses a new `MAX_STEP_US` range constant in
`src/config.rs`; the zero-step test message changes from
`max_step_us must be at least 1` to the range form, and
`max_step_above_500us_is_rejected` covers 501.

## Feel math and tests

`src/control.rs` gains a test-support feel model (`#[cfg(test)]`, so it cannot
dead-code the release build):

```rust
pub const FRAME_INTERVAL_US: u32 = 15_625;          // 64 Hz
pub fn frames_to_travel(travel_us: u16, max_step_us: u16) -> u32
pub fn travel_time_us(travel_us: u16, max_step_us: u16) -> u32
```

`frames_to_travel` uses `div_ceil` to match `slew`, which clamps at the target:
a partial last step still costs a frame.

| Test | Pins |
|---|---|
| `shipped_steps_hit_the_documented_feel_targets` | 500 µs at 80 → 7 frames / 109 375 µs and at 20 → 25 frames / 390 625 µs; steering inside 80–140 ms, throttle inside 300–500 ms, steering ≥ 3× faster |
| `full_travel_times_match_the_documented_lock_to_lock_numbers` | 1000 µs at 80 → 203 125 µs (13 frames, not 14) and at 20 → 781 250 µs |
| `shipped_config_is_valid` (config) | derives the same 109 375 / 390 625 µs from the shipped `config.toml`, so a step change that is not reflected in the comments/docs fails |

The config test is the drift guard: editing `config.toml`'s step without
updating the documented time fails the suite. Verified by perturbing the shipped
file to `max_step_us = 100`, which fails `shipped_config_is_valid`.

## Deviations from DESIGN.md Step 7

1. **No values changed.** The plan's target durations are preserved; only the
   definition of "sweep" and the arithmetic are made explicit. The bench
   expectation in Step 12 is corrected (0.1 s → 0.2 s) rather than the tuning.
2. **Validation is in `config.rs`, not `control.rs`.** All config range checks
   already live there; `control::Control::new` stays infallible.
3. **The feel helpers are `#[cfg(test)]`.** They document the model and are used
   by both test modules; no production code path needs them.
4. **No production feel log line.** A startup log of "frames/ms per sweep"
   would be useful on the bench but is not in the plan; Step 12 measures it.

## Verification

```
cargo fmt --check                              # clean
cargo test                                     # 56 passed; 0 failed
cargo test -- --test-threads=1                 # 56 passed; 0 failed
cargo clippy --all-targets -- -D warnings      # Finished, no warnings
```

Test count 53 → 56 (two feel tests in `control`, one config range test).

## Left for later steps

* Ctrl+C/SIGTERM wiring and `ExitCode`: Step 8.
* README/AGENTS slew write-up (still describes counts and slewed failsafe):
  Step 11.
* Bench timing of the 109 ms / 391 ms sweeps: Step 12.
