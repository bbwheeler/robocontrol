# Step 3 — Config validation and dead-config removal

Scope: DESIGN.md §4 Step 3 (issues P6, P7, S1, S2, S3). Branch
`review/simplify-robocontrol`.
Files changed: `src/config.rs`, `src/main.rs`, `src/pwm.rs`, `config.toml`
(+ this file).

## What was wrong

| # | Problem |
|---|---|
| P6 | `mavlink_channel` was never range-checked. `0` reached `main.rs` as `0 - 1`: a debug-build panic, and in release a wrap to 255 that silently never drove the channel. `9..=255` was skipped by the `mav_ref >= raw_values.len()` guard without a word. |
| P7 | `min`/`neutral`/`max` were only ordered, not capped. A value above 4095 made `set_channel_on_off` return `InvalidInputData`, `main` returned `Err` and exited while the PCA9685 kept emitting the last pulse. |
| S1 | `[controls] steering/throttle` was parsed, validated and stored, then never read. |
| S2 | `AppConfig::mavlink_to_index` was built and never read. |
| S3 | `RawChannelConfig` and `ChannelConfigBlock` were field-identical, and `build()` copied one into the other. |

## Change

`src/config.rs` was rewritten around one deserialized type per table:

```
RawConfig { i2c, pwm, mav, channel: Vec<ChannelConfig> }
  └─ validate(&raw)          // every check, each naming field + value
  └─ AppConfig { static_config, channels: Vec<ChannelConfig> }
```

* `Controls`, `ConfigStatic::controls`, `mavlink_to_index`, `channel_blocks:
  [Option<ChannelConfigBlock>; 16]`, `channel_bounds()` and `channel_count()`
  are gone. `AppConfig::channels` holds the validated entries in config order;
  validation guarantees `pwm_channel` is unique, so the 16-slot index array no
  longer buys anything.
* `RawChannelConfig` + `ChannelConfigBlock` collapsed into one `ChannelConfig`
  that deserializes directly. No copy in `build()` (now `AppConfig::from_raw`).
* `#[serde(deny_unknown_fields)]` on `RawConfig`, `I2cConfig`, `PwmConfig`,
  `MavlinkConfig` and `ChannelConfig`. A leftover `[controls]`, a `prescale`
  typo, or `max_step` instead of `max_step_us` is now a startup error.
* Validation, in this order per entry: `pwm_channel <= 15`, `mavlink_channel in
  1..=8`, `min`/`neutral`/`max` <= 4095, `min <= neutral <= max`, `max_step >=
  1`, duplicate `pwm_channel`, duplicate `mavlink_channel`; plus `i2c.address <=
  0x7f`, `mav.port != 0` and a non-empty channel list. The three old ordering
  checks collapsed into one message that prints all three values.
* `main.rs`: iterates `app.channels` instead of `app.channel_blocks.iter()
  .flatten()`, so `AbsoluteControlOutput` now carries `min`/`max` (from the
  entry) and `apply_all` clamps against those. `apply_all` and `send_neutral`
  lost their `&AppConfig` parameter, which only existed for the
  `channel_bounds()` lookup.
* The startup log line counts `app.channels.len()` (DESIGN Step 3 item 5).
* `config.toml`: the `[controls]` table is removed. Nothing else changed —
  counts, `prescale = 110` and the calibrated ranges stay until Step 5.

## Deviations from DESIGN.md Step 3

1. **`config.rs` keeps `RawConfig` as a separate deserialize target** instead
   of deserializing straight into `AppConfig`. `AppConfig` is what the control
   loop uses and has no serde derives; the split is what makes the
   `from_toml_str` test helper possible.
2. **`validate` reports the entry as `channel[0]`, not `CH0`.** The index is
   the `[[channel]]` position in the file, which is what a user edits; the
   `pwm_channel` value is printed alongside. (The old messages used the
   `pwm_channel` value as the identifier, which was ambiguous once the same
   port could appear twice — exactly the duplicate case.)
3. **`AppConfig::from_raw` + free `validate`** rather than doing the checks
   inside `build()`. Same shape as the plan's ordering (validate, then wrap);
   the difference is only that `build` no longer copies anything.
4. **`min > max` is not checked separately.** `min <= neutral && neutral <= max`
   implies it, and one message showing all three values is easier to act on
   than three near-identical ones. The rejection test covers it explicitly.
5. **`MAX_STEP` upper bound is not tightened here** (DESIGN Step 7 owns
   `1..=500`); this step only rejects `0`.
6. **`pwm.prescale` is not validated** — Step 5 replaces it with
   `frequency_hz == 50` and derives the prescale, so a range check here would
   be deleted a step later.
7. **`deny_unknown_fields` also applies to the `ROBOCONTROL_` environment
   source.** The env layer only ever produced top-level keys (there is no
   separator, so a nested override such as `ROBOCONTROL_MAV=1` already failed
   with "expected struct MavlinkConfig"), but an unrelated stray variable is
   now a startup error instead of being ignored:

   ```
   $ ROBOCONTROL_DEBUG=1 ./robocontrol
   Caused by: unknown field `debug`, expected one of `i2c`, `pwm`, `mav`, `channel`
   ```

   That follows the plan's intent (stale keys must be hard errors) and there
   is no documented use of the prefix beyond `AGENTS.md`'s one-line note.
   Anyone relying on it gets a clear message rather than silent divergence.

## Tests

`src/config.rs` has a `from_toml_str` helper (same `config::File::from_str`
path `load()` uses, minus file and environment) and a `Ch` struct with the
shipped values as `Default`, so each case reads as one field change.

| Test | Property |
|---|---|
| `shipped_config_is_valid` | `include_str!("../config.toml")` parses: 0x40, `/dev/i2c-1`, prescale 110, port 14550, two channels `(pwm 0 <- ch1, max_step 25)` and `(pwm 1 <- ch3, max_step 10)` |
| `valid_asymmetric_calibration_is_accepted` | 300/500/1000 is accepted |
| `mavlink_channel_zero_is_rejected` | P6: message names `mavlink_channel 0` |
| `mavlink_channel_nine_is_rejected` | P6: message names `mavlink_channel 9` |
| `pwm_channel_sixteen_is_rejected` | existing check kept |
| `bound_above_pca9685_range_is_rejected` | P7: 4096 rejected for `min`, `neutral` and `max`, each message naming the field |
| `min_above_neutral_is_rejected` / `neutral_above_max_is_rejected` / `min_above_max_is_rejected` | ordering, one message (`min <= neutral <= max`) |
| `zero_max_step_is_rejected` | step 0 rejected |
| `duplicate_pwm_channel_is_rejected` / `duplicate_mavlink_channel_is_rejected` | duplicates rejected and named |
| `empty_channel_list_is_rejected` | missing `channel` key and `channel = []` both rejected |
| `i2c_address_out_of_range_is_rejected`, `zero_mav_port_is_rejected` | 0x80 and port 0 rejected |
| `unknown_keys_are_rejected` | `[controls]`, `prescale_`, `max_step_us` are hard errors |

Red-green check: disabling every new check and both duplicate checks at once
makes exactly 10 tests fail (`42 passed; 10 failed`); restoring the checks
gives `52 passed; 0 failed`. Each check was also disabled on its own first
(2 / 1 / 2 / 3 failing tests for the channel-range, 4095, duplicate and
ordering checks).

## Verification

```
cargo test                                             # 52 passed; 0 failed
cargo test -- --test-threads=1                         # 52 passed; 0 failed
cargo clippy --all-targets -- -D warnings -A dead_code # Finished, no warnings
cargo clippy --all-targets -- -D warnings              # only clamp_to_channel (Step 4)
```

The `-A private_interfaces` allowance from Steps 1–2 is no longer needed: the
leak was `ConfigStatic::controls` pointing at the private `Controls`. Four of
the five previously-allowed dead-code diagnostics are gone; the fifth
(`clamp_to_channel`) is DESIGN Step 4.

Behaviour check with the built binary, run from a directory containing a
`config.toml` and no I2C bus:

| Edited file | Output | Exit |
|---|---|---|
| `mavlink_channel = 0` | `Caused by: channel[0]: mavlink_channel 0 is out of range (valid 1..=8)` | 1 |
| `mavlink_channel = 9` | `... channel[0]: mavlink_channel 9 is out of range (valid 1..=8)` | 1 |
| `max = 4096` | `... channel[0]: max 4096 exceeds the PCA9685 range (max 4095)` | 1 |
| `max_step = 0` | `... channel[0]: max_step must be at least 1` | 1 |
| leftover `[controls]` | `... unknown field \`controls\`, expected one of \`i2c\`, \`pwm\`, \`mav\`, \`channel\`` | 1 |
| shipped file | `Config loaded: 2 active channels ...` then the expected `Failed to open I2C bus '/dev/i2c-1'` | 1 |

Every rejection exits before `MAVLink listener on 0.0.0.0:14550`, so no socket
is bound and no I2C write is attempted (DESIGN Step 3 "Verify").

`cargo fmt -- --check` is not clean repo-wide and was not before this step;
`src/config.rs` is rustfmt-clean, and `src/main.rs`/`src/pwm.rs` keep their
existing formatting except for the lines this step had to touch.

No hardware was touched; the bench run is Step 12.
