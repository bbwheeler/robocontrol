# Step 5 — Microsecond config, derived prescale, real calibration

Scope: DESIGN.md §4 Step 5 (decision D1/D2; issues P5, P7, P8, S6). Branch
`review/simplify-robocontrol`. Files changed: `config.toml`, `src/config.rs`,
`src/pwm.rs`, `src/main.rs`, plus this file.

The config used to express pulse widths as raw 12-bit duty counts with a
hand-tuned `[pwm] prescale = 110`. At that prescale one count is 4.44 µs, so the
"neutral" 400 counts came out as 1776 µs: the servo and ESC saw values up to
33 % outside their 1000–2000 µs window (P5). Counts are a chip implementation
detail; they are now derived.

## Config schema

| Before | After |
|---|---|
| `[pwm] prescale = 110` | `[pwm] frequency_hz = 50` |
| `min = 250` (counts) | `min_us = 1000` |
| `neutral = 400` (counts) | `neutral_us = 1500` |
| `max = 550` (counts) | `max_us = 2000` |
| `max_step = 25` (counts/frame) | `max_step_us = 80` (µs/frame) |

`deny_unknown_fields` stays, so the old names (`prescale`, `max_step`, `min`,
`neutral`, `max`) are hard errors instead of silently ignored keys.

Validation (`config.rs`):

| Rule | Error names |
|---|---|
| `pwm.frequency_hz` in `24..=1526` (prescale 3..=255) | `pwm.frequency_hz <v> is out of range (valid 24..=1526 Hz)` |
| `min_us`/`neutral_us`/`max_us` in `500..=2500` | `channel[i]: <field> <v> is out of range (valid 500..=2500 us)` |
| `min_us <= neutral_us <= max_us` | the three values |
| `max_us <= period_us(prescale_for_hz(frequency_hz))` | `max_us <v> exceeds the <period> us PWM period at <hz> Hz` |
| `max_step_us >= 1` | `max_step_us must be at least 1` |

The period check is what closes P7: a pulse longer than one PWM cycle would
hold the output high across the next frame, and the old counts-based config
could not express that constraint at all.

## Derived math (`src/pwm.rs`)

```rust
pub fn prescale_for_hz(hz: u16) -> u8        // round(25e6 / (4096*hz)) - 1, clamped 3..=255
pub fn period_us(prescale: u8) -> u32        // 4096*(p+1)/25
pub fn counts_for_us(us: u16, prescale: u8) -> u16  // rounded, saturating at 4095
pub fn raw_to_us(raw: u16, min_us: u16, neutral_us: u16, max_us: u16) -> (u16, bool)
```

`raw_to_us` maps 1000–2000 µs onto the channel's calibrated range, maps the
`0`/`u16::MAX` sentinels to `neutral_us`, and clamps anything else to the range
edge while reporting `was_out_of_range`. With the shipped calibration
(1000/1500/2000) the mapping is the identity.

The control loop now keeps microseconds and converts once per write:

```rust
output.apply_raw(raw_values[mav_ch]);                 // raw → target_us → slewed current_us
let counts = pwm::counts_for_us(output.current_us, prescale);
pwm_dev.set_channel_on_off(output.channel, 0, counts)?;
```

`prescale` is computed once at startup from `frequency_hz` and logged with the
resulting period.

## Out-of-range input (P8)

`AbsoluteControlOutput` carries `oob_warned`. The first frame of an excursion
logs

```
CH0: raw 900 outside 1000..=2000 us, clamping to 1000 us
```

and further frames of the same excursion stay silent. The flag clears as soon
as a value lands back in range, so the next excursion warns again. That keeps
the 64 Hz loop from producing 64 warnings per second. Step 6 moves the flag to
`ChannelState`.

## Removed (S6, plus the S5 debt from Step 4)

| Item | Why it can go |
|---|---|
| `mavlink_raw_to_pwm` | Replaced by `raw_to_us`; the µs domain is the config's own unit. |
| `scaled_to_pwm` and its `i32::MAX` sentinel branch | Unreachable branch, only caller passed `-10000..=10000`. |
| `guard_pwm_value` | Counts can no longer be out of range: config caps `max_us` at the period and `counts_for_us` saturates at 4095. |
| `LogCapture` test harness | Existed only for the `guard_*` tests. |
| `MAVLINK_CHANNEL_UNUSED_RAW`, `MAVLINK_CHANNEL_NEUTRAL_RAW` | Only used by the deleted scaling functions; `raw_to_us` handles both sentinels. |
| 19 tests | 6 `scaled_*`, 4 `asymmetric_*`, 5 `raw_*`, 4 `guard_*`. |

`slew` and its 7 tests stay. `slew_zero_max_step_returns_target` is renamed to
`slew_zero_max_step_never_moves`: the old name claimed the opposite of what the
assertion checks.

## Tests

New assertions, with the numbers they pin:

| Test | Numbers |
|---|---|
| `prescale_for_50hz_is_121` | 50 Hz → prescale 121 |
| `prescale_for_400hz_is_14`, `..._24hz_is_253`, `..._1526hz_clamps_at_3` | 14, 253, 3 |
| `period_at_prescale_121_is_19988us` | 4096·122/25 = 19 988 µs |
| `counts_at_prescale_121_are_205_307_410` | 1000/1500/2000 µs → 205/307/410 counts |
| `counts_never_decrease_as_pulse_grows` | non-decreasing over 1000..=2000 µs |
| `counts_saturate_at_4095` | 20 000 µs and `u16::MAX` → 4095 |
| `raw_identity_with_shipped_calibration` | 1000..2000 → itself, not flagged |
| `raw_sentinels_map_to_neutral_without_flagging` | 0 and `u16::MAX` → 1500 (or the calibrated neutral), not flagged |
| `raw_below_range_...`, `raw_above_range_...` | 900/1/999 → 1000, flagged; 2001/2100/65534 → 2000, flagged |
| `raw_maps_onto_asymmetric_calibration` | 1100/1500/1900: 1250→1300, 1750→1700 |
| `apply_raw_slews_toward_the_target` | 1500→2000 at 80 µs/frame: 1580 after one frame, 2000 after 7 |
| `apply_raw_sentinel_drives_neutral_without_warning` | sentinel slews toward neutral, flag clear |
| `apply_raw_warns_once_per_out_of_range_excursion` | flag set on excursion, held while still out, cleared in range, set again on the next excursion |
| `shipped_config_is_valid` | 50 Hz, port 14550, address 0x40, `(pwm 0 ← ch1, 1000/1500/2000, step 80)`, `(pwm 1 ← ch3, ..., step 20)`, prescale 121, counts 205/307/410 |
| `pulse_longer_than_the_pwm_period_is_rejected` | 400 Hz → 2457 µs period, `max_us = 2500` rejected |
| `frequency_below/above_maximum_is_rejected` | 10 Hz and 2000 Hz rejected |
| `pulse_below_500us_...`, `pulse_above_2500us_...` | 400 µs and 2600 µs rejected |
| `unknown_keys_are_rejected` | `[controls]`, `prescale`, `max_step` rejected |

Red-green checks (each perturbation applied, the named test run, the file
restored):

| Perturbation | Failing tests |
|---|---|
| `prescale_for_hz` drops the `- 1` | all 4 `prescale_for_*` |
| `counts_for_us` drops the `+ div/2` rounding | `counts_at_prescale_121_are_205_307_410` (204/307/410) |
| `raw_to_us` lower half-range divided by 1000 | `raw_maps_onto_asymmetric_calibration` (1250 → 1400) |
| `oob_warned` never cleared | `apply_raw_warns_once_per_out_of_range_excursion` |
| period check disabled | `pulse_longer_than_the_pwm_period_is_rejected` |
| frequency bounds widened to `1..=5000` | both `frequency_*_is_rejected` |

Test count: 51 before, 52 after. 19 deleted, 16 new `pwm` tests, and the
config suite goes 16 → 20 (one counts-range test replaced by four µs/period/
frequency tests).

## Final `config.toml`

```toml
# PCA9685 on the Pi's primary I2C bus. 0x40 = all address jumpers open.
[i2c]
address = 0x40
path = "/dev/i2c-1"

# Servo/ESC refresh rate. 50 Hz = 20 ms period, standard for hobby servos and ESCs.
# The prescale register is derived from this: round(25e6 / (4096 * 50)) - 1 = 121.
[pwm]
frequency_hz = 50

# Listen for MAVLink RC_CHANNELS_OVERRIDE (64 Hz) here.
[mav]
port = 14550

# Channel 0: steering servo (MAVLink chan1).
# 80 us per received frame ≈ 5120 us/s → full 500 us sweep in ~7 frames ≈ 110 ms.
[[channel]]
pwm_channel = 0
mavlink_channel = 1
min_us = 1000
neutral_us = 1500
max_us = 2000
max_step_us = 80

# Channel 1: throttle ESC (MAVLink chan3).
# 20 us per frame ≈ 1280 us/s → full 500 us sweep in 25 frames ≈ 390 ms.
[[channel]]
pwm_channel = 1
mavlink_channel = 3
min_us = 1000
neutral_us = 1500
max_us = 2000
max_step_us = 20
```

## Deviations from DESIGN.md Step 5

1. **`raw_to_us` lives in `pwm.rs`, not `control.rs`.** DESIGN §3.4 annotates it
   as `control.rs`, but that module is created in Step 6. Step 5 puts it next to
   the other pure pulse math; Step 6 moves it unchanged.
2. **The per-frame update is `AbsoluteControlOutput::apply_raw`, not an inline
   loop body.** DESIGN item 5 describes `duty = counts_for_us(slew(...))`
   inside `process_raw_channels`. Extracting the raw→target→slew→latch step
   keeps it unit-testable without hardware, which is the only way to test the
   warn-once latch (item 6) at all. `process_raw_channels` is now two lines, and
   Step 6 folds `apply_raw` into `Control::apply`.
3. **`snap_to_neutral` and `AbsoluteControlOutput` are kept and renamed to µs
   fields** instead of being deleted. DESIGN deletes them in Step 6 together
   with `Control::failsafe`; removing them here would break the Step 1 failsafe
   with nothing to replace it.
4. **The `raw_*` sentinel constants are gone but `RAW_MIN/RAW_NEUTRAL/RAW_MAX`
   stay** as private `pwm.rs` constants. DESIGN §3.4 declares them in
   `control.rs`; they move with `raw_to_us` in Step 6.
5. **`config.rs` now imports `crate::pwm`** for `prescale_for_hz`/`period_us`
   in the period check, as DESIGN item 1 prescribes. Both functions are pure
   math with no hardware dependency, so the extra edge does not couple config
   loading to I2C.

## Verification

```
cargo test                                    # 52 passed; 0 failed
cargo test -- --test-threads=1                # 52 passed; 0 failed
cargo clippy --all-targets -- -D warnings     # Finished, no warnings
cargo build                                   # Finished
grep -rn "guard_pwm_value\|scaled_to_pwm\|mavlink_raw_to_pwm\|LogCapture" src/   # no hits
grep -rn "allow(" src/                        # no hits
```

`cargo fmt --check` still reports three pre-existing hunks in `main.rs`
(`open_pca9685`, its call site, and the `recv_path_*` test); the lines this step
adds are rustfmt-clean.

Startup with the shipped config, run from a directory with no I2C bus:

```
Config loaded: 2 active channels, I2C path=/dev/i2c-1, port=14550, 50 Hz
MAVLink listener on 0.0.0.0:14550
Error: init pca9685 on /dev/i2c-1
Caused by:
    0: Failed to open I2C bus '/dev/i2c-1'
    1: No such file or directory (os error 2)
```

Bad configs fail before any I2C access:

```
Caused by: unknown field `prescale`, expected `frequency_hz` for key `pwm`
Caused by: pwm.frequency_hz 10 is out of range (valid 24..=1526 Hz)
```

The prescale line (`PCA9685 initialized ... at 50 Hz (prescale 121, 19988 us
period)`) is logged after the I2C device opens, so it needs the bench run in
Step 12.

## Left for later steps

* `Control`/`Output` extraction, `ChannelState` (with `oob_warned`),
  `Drop → neutral`, skip-unchanged writes: Step 6.
* `max_step_us` upper bound of 500 and the slew tuning write-up: Step 7.
* Bench measurement of 1500 µs neutral and 1000/2000 µs extremes: Step 12.
