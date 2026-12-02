# Step 10 — Test suite (hardware-free, fast)

Scope: DESIGN.md §4 Step 10. Branch `review/simplify-robocontrol`. Files
changed: `src/pwm.rs`, `src/control.rs`, `src/config.rs`, `src/main.rs` (test
modules only; no production code changed), plus this file.

Goal: every pure decision has a test, no test touches `/dev/i2c*`. All 66 tests
run on the host in well under a second. Two loopback UDP tests bind
`127.0.0.1:0`; nothing else touches I/O.

## Coverage audit

### By area

| Area | Before | Action | After |
|---|---|---|---|
| `prescale_for_hz` (50/400/24, upper clamp 1526) | 4 | audited, complete | 4 |
| `period_us` (prescale 121) | 1 | audited, complete | 1 |
| `counts_for_us` values / monotonic / saturation | 3 | added zero + rounding; extended saturation to the full-period boundary | 4 |
| `needs_write` skip-unchanged | 1 | audited, kept (the only host-side coverage of D7) | 1 |
| `raw_to_us` mapping (identity, sentinels, clamp, asymmetric) | 5 | audited, complete | 5 |
| `slew` direction/target/zero step | 7 | replaced one misnamed duplicate with the untested down-underflow case | 7 |
| Feel model (500 µs sweep, lock-to-lock) | 2 | audited, complete | 2 |
| `Control` construction / `apply` | 5 | added 25-frame throttle travel; trimmed private-field assertions from the initial-state test | 6 |
| Failsafe snap and resume-from-neutral | 2 | audited, complete | 2 |
| `neutral_output` for `Drop` | 1 | strengthened: two different neutrals prove per-channel values | 1 |
| Shipped config + file discovery | 2 | audited, complete | 2 |
| Accepted configs | 1 | added range-endpoint acceptance and full-period pulse | 3 |
| Rejected configs | 19 | audited against the Step 10 list, complete | 19 |
| `parse_rc_override` / `recv_frame` | 5 | removed a tautological getter test; added neutral, all-channel, tail, truncation and empty-datagram cases | 9 |

Total: **58 before → 66 after** (2 removed, 10 added, 1 replaced).

### Removed

| Test | Why |
|---|---|
| `stop_is_only_requested_after_the_flag_is_set` | Asserts `AtomicBool::load`, i.e. the standard library. It cannot catch a production bug: `stop_requested` has one caller and no logic to get wrong. |
| `slew_underflow_saturates_at_target` | Name and body disagreed (it tested a normal upward step, already covered by `slew_up_steps_by_max_step`) and it did not test underflow. Replaced by `slew_down_never_underflows`, which fails if `saturating_sub` is removed. |

### Added

| Test | Catches |
|---|---|
| `pwm::counts_start_at_zero_and_round_to_nearest` | Truncating instead of rounding in `counts_for_us`; the 0 µs boundary. |
| `pwm::counts_saturate_at_4095` (extended) | A full 19 988 µs period converting to 4096 (register overflow) instead of saturating. |
| `control::slew_down_never_underflows` | Replacing `saturating_sub` with `-` (panic in debug, wrap in release). |
| `control::apply_reaches_full_travel_in_25_frames_at_step_20` | The Step 10 throttle requirement (1500 → 2000 at 20 µs/frame) was never exercised through `apply`. |
| `control::neutral_output_is_each_channels_neutral_counts` (strengthened) | Writing channel 0's neutral to every pin on shutdown. |
| `config::boundary_values_are_accepted` | Off-by-one at any validation endpoint: 24 Hz minimum, 1526 Hz maximum, address 0x00, port 1, PWM 15, MAVLink 8, pulses 500/2500, step 1. |
| `config::pulse_equal_to_the_period_is_accepted` | Rejecting `max_us == period_us`, which the design allows (only a longer pulse wraps the cycle). |
| `tests::rc_override_neutral_frame_round_trips` | Neutral-stick frame (1500/1500) failing to decode. |
| `tests::rc_override_full_deflection_covers_all_eight_channels` | Channel-order mistakes; leaking `target_system`/`target_component` into channel values. |
| `tests::rc_override_with_trailing_bytes_parses_the_first_frame` | Refusing a datagram whose first frame is valid but has a tail (§1.1). |
| `tests::truncated_frame_is_not_rc_override` | A short/malformed datagram decoding as RC traffic and refreshing the watchdog. |
| `tests::recv_path_ignores_empty_datagrams` | A zero-byte datagram being treated as a frame, or the receive path panicking on it. |

Config rejections needed no additions: every item in Step 10's list (MAVLink
channel 0/9, duplicate PWM and MAVLink channels, PWM 16, all three pulse-order
violations, 400/2600 µs, period overflow, frequency 10/2000, zero step, empty
channel list, unknown `[controls]`/`prescale`/`max_step`) already had a test
from Step 3. Step 7's `max_step_us = 501` rejection is kept.

## Behaviour, not implementation

Two existing tests inspected private fields rather than driving behaviour:

* `control_starts_at_neutral_in_config_order` asserted `mav_index`,
  `max_step_us` and `oob_warned`. It now asserts only the observable contract:
  config order, public `pwm_channel`/`channel`, and `current_us == 1500`.
  Channel-to-index mapping is covered behaviourally by
  `apply_reads_each_channels_configured_mavlink_index`.
* `neutral_output...` used one neutral value for both channels, so a bug that
  reused the first channel's neutral would pass. It now uses 1500 µs and
  1450 µs and expects 307 and 297 counts.

No other test duplicates coverage. `recv_path_ignores_heartbeats_and_accepts_rc_override`
overlaps the pure decode tests deliberately: it is the only test of the
`recv_frame` boundary that decides whether the watchdog is refreshed (P3).

## Deviation from DESIGN.md Step 10

The plan's round-trip snippet lists `chan9_raw` … `chan18_raw` in
`RC_CHANNELS_OVERRIDE_DATA`. With `mavlink 0.17` and `features = ["common"]`
that struct has only `chan1_raw` … `chan8_raw` plus `target_system` and
`target_component`; the extension channels are not generated. The test uses the
fields that exist and asserts the non-zero target is ignored. The plan's
example is stale on this point, not the code.

## Mutation check

Each new assertion was verified to fail against a deliberate production change,
then the change was reverted:

| Mutation | Result |
|---|---|
| `counts_for_us` truncates instead of rounding | caught by `counts_start_at_zero_and_round_to_nearest` |
| `neutral_output` uses channel 0's neutral for all channels | caught by `neutral_output_is_each_channels_neutral_counts` |
| Validation minimum frequency 24 → 25 | caught by `boundary_values_are_accepted` |
| `parse_rc_override` reads `chan4_raw` into the chan2 slot | caught by `rc_override_full_deflection_covers_all_eight_channels` |
| `saturating_sub` → `-` in `slew` | caught by `slew_down_never_underflows` |

## Verification

```
cargo fmt --check                              # clean
cargo clippy --all-targets -- -D warnings      # clean
cargo test                                     # 66 passed; 0 failed
cargo test -- --test-threads=1                 # 66 passed; 0 failed
```

Suite runtime is 0.00 s reported, with no `/dev/i2c` access; the two UDP tests
use loopback sockets only.

## Left for later steps

* README/AGENTS test and bench documentation: Step 11.
* Bench pulse-width and link-loss measurements: Step 12.
