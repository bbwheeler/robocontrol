# RoboControl — Design & Implementation Plan

Status: Steps 1–11 are implemented on branch `review/simplify-robocontrol`. Step
12 is bench verification on a Pi: the cross build is already verified, but the
program has not yet been exercised against real hardware.
Scope: make `robocontrol` a small, correct, testable bridge from MAVLink
`RC_CHANNELS_OVERRIDE` over UDP to PCA9685 servo/ESC pulses, with defaults that
actually produce 1000/1500/2000 µs and a failsafe that actually reaches neutral.

---

## 1. Architecture

```
basestation (gcs_gamepad.py)
  pygame sticks → RC_CHANNELS_OVERRIDE (64 Hz, sysid 255, udpout → :14550)
        │
        ▼  WFB-NG transparent UDP tunnel (no special handling)
robocontrol (Raspberry Pi 3B, armv7)
  UdpSocket 0.0.0.0:14550
        │  parse one MAVLink v2 frame per datagram
        ▼
  control::Control   (pure: raw µs → target µs → slewed current µs, failsafe)
        ▼
  pwm::Output        (µs → PCA9685 counts, I2C writes, Drop → neutral)
        │
        ▼
  PCA9685 @ 0x40, /dev/i2c-1, 50 Hz → ch0 steering servo, ch1 ESC
```

### 1.1 Contract with the basestation (verified in `gcs_gamepad.py`)

| Item | Value |
|---|---|
| Message | `RC_CHANNELS_OVERRIDE` (id 70), MAVLink v2 |
| Transport | UDP, `robocontrol` binds `0.0.0.0:14550`; sender uses `udpout:<host>:14550` |
| Rate | `RC_SEND_INTERVAL = 0.015625` s → **64 Hz** |
| Source | `source_system = 255`, component `MAV_COMP_ID_MISSIONPLANNER` |
| `target_system` / `target_component` | `0` / `0` (broadcast) — robocontrol ignores both |
| Steering | `chan1_raw`, 1000–2000 µs, centre 1500 |
| Throttle | `chan3_raw`, 1000–2000 µs, centre 1500 (1000–1500 reverse, 1500–2000 forward) |
| Unused channels | `chan2`, `chan4..chan8` sent as `0` |
| Other traffic | `HEARTBEAT` at 1 Hz |
| Stick shaping | Deadzone 8 %, expo 0.5, applied **in the basestation** |
| Sender failsafe | Sends neutral (`1500/1500`) after 0.5 s without stick input, and while disarmed/ESTOP |

(An inline comment in `gcs_gamepad.py:297` still says "20 Hz"; the
`RC_SEND_INTERVAL = 0.015625` constant is authoritative → 64 Hz.)

Consequences:

* **No deadband and no expo in robocontrol.** The base station already does both;
  adding them again would make the car feel wrong and lose resolution near centre.
* **`robocontrol` must not require arming frames.** It is a dumb actuator bridge.
  Safety lives in the GCS (arm/disarm/ESTOP) plus the local watchdog.
* `chan*_raw` semantics: `0` = "channel not used", `65535` = "pass through/neutral".
  Both map to the configured `neutral_us`. Only channels named in `config.toml` are
  driven, so the `0`s on chan2/4..8 are ignored.
* Exactly **one** MAVLink frame per datagram (pymavlink `udpout` behaviour). The
  receiver parses the first frame of a datagram and ignores any tail.

### 1.2 Design decisions (and what is deliberately not built)

| # | Decision | Why |
|---|---|---|
| D1 | Config expresses pulse widths in **microseconds** (`min_us`, `neutral_us`, `max_us`, `max_step_us`) and PWM **frequency** in Hz | Removes the counts/µs confusion that produced the current 1110–2442 µs pulses. Defaults become self-documenting (`1000/1500/2000`). |
| D2 | `prescale` is derived from `frequency_hz`; µs→counts uses that same prescale | The µs↔counts relation is exact instead of depending on a hand-tuned magic number. |
| D3 | Only `RC_CHANNELS_OVERRIDE` is handled | It is the entire contract. `RC_CHANNELS_RAW`, `SERVO_OUTPUT_RAW` and `RC_CHANNELS` have no sender here; supporting them is dead code. Documented in README instead. |
| D4 | Slew is **per received frame**, expressed in µs of stick travel | 6 lines of arithmetic, no clock bookkeeping, no jitter sensitivity. Documented assumption: 64 Hz nominal. |
| D5 | Failsafe = **immediate** snap to neutral (not slewed) | Safety beats smoothness; a car must lose throttle now, not in 500 ms of stepping. Also fixes the current latch bug. |
| D6 | Watchdog 500 ms, refreshed only by `RC_CHANNELS_OVERRIDE` | ~32 frames of slack absorbs WFB-NG bursts; heartbeats can no longer keep a dead stick alive. |
| D7 | One I2C write per configured channel (2 writes/frame), not a 16-channel burst | Two 6-byte transactions ≈ 1.1 ms at 100 kHz ≈ 7 % of the 15.6 ms frame interval; a 66-byte burst is ~5.9 ms ≈ 38 % and would also rewrite all 16 outputs every frame. Unchanged channels are skipped. |
| D8 | Control state is pure and unit-tested; hardware I/O is a thin `Output` with `Drop → neutral` | Everything except the I2C calls can be tested on the host with no hardware. |
| — | *Not built:* RC_CHANNELS support, per-channel invert, time-based slew, variable watchdog, disarm pulse, telemetry back to the GCS | Each adds code without a user today. Listed in README "Limitations" so the next person knows. A systemd unit ships as an example in `scripts/systemd/` (F3). |

---

## 2. Current problems (verified against the tree at commit `007a40b`)

### 2.1 Safety / correctness

| # | Where | Problem | Fixed in |
|---|---|---|---|
| P1 | `main.rs:89-93`, `272-290` | Watchdog calls `send_neutral`, which **slews one `max_step` toward neutral and then latches** (`failsafe = true`). The output is stuck one `max_step` short of neutral (e.g. full throttle at `max` counts → `max - max_step`, with `max_step = 10` counts ≈ 44 µs at prescale 110) forever. Outputs never reach neutral. | Step 1 |
| P2 | `main.rs:272-290` | `send_neutral` builds a **new** `Vec` and takes `active_outputs` by shared ref, so the software state still holds the pre-failsafe values. State diverges from hardware; the next frame slews from a stale value. | Step 1 |
| P3 | `main.rs:99,103` | `last_message_time = now` runs for **any** parseable message, and the ignore arm covers `HEARTBEAT`/`PARAM_VALUE`/`STATUSTEXT`. A dead RC stream plus a live 1 Hz heartbeat keeps the last stick position applied (`gcs_gamepad.py` sends heartbeats) — the car drives away. | Step 2 |
| P4 | `main.rs:104-136` | `RC_CHANNELS` (id 65) is not handled at all. Decision D3: intentionally unsupported, now documented. | Step 2/11 |
| P5 | `config.toml:6,18-20,26-28` + `pwm_pca9685` | prescale 110 → 54.99 Hz, 4.44 µs/count (period 18 186 µs). So counts 250/400/550 = **1110/1776/2442 µs** (steering) and 200/400/600 = **888/1776/2664 µs** (throttle). Overshoots the ESC's 1000–2000 µs window by up to 33 %; neutral is not 1.5 ms. | Steps 3, 5 |
| P6 | `config.rs:107-175` | `mavlink_channel` is never range-checked. `0` underflows at `main.rs:158` (`0 - 1`): debug panic, release wraps to 255 → channel silently never driven. Values `> 8` are silently skipped at `main.rs:159`. | Step 3 |
| P7 | `config.rs:125-148` | Bounds are only checked for `min ≤ neutral ≤ max`. Nothing caps them at 4095, so a typo makes `set_channel_on_off` return `InvalidInputData`, `main` returns `Err`, the process exits, and the PCA9685 **keeps emitting the last pulse**. | Steps 3, 5 |
| P8 | `main.rs:104-136`, `pwm.rs:99-115` | Raw values 1–999 clamp to `min`, 2001–65534 clamp to `max`, silently. Benign but invisible; a stuck-at-max input looks like full stick. | Step 5 |
| P9 | whole crate | **No `Drop`, no signal handling.** Panic, `?`, Ctrl+C or SIGTERM all leave the chip emitting the last pulse (a running ESC). | Step 8 |
| P10 | `main.rs:193-206` | No I2C transaction retry; a single bus error aborts. Acceptable (documented) — the ESC's own failsafe plus `Drop` cover it. | Step 8 (note) |

### 2.2 Simplicity

| # | Where | Problem | Fixed in |
|---|---|---|---|
| S1 | `config.rs:8-14,84-90`, `config.toml:11-13` | `[controls] steering/throttle` parsed, validated, stored, never used. | Step 3 |
| S2 | `config.rs:56,105,157,174` | `mavlink_to_index: HashMap` built and never read. | Step 3 |
| S3 | `config.rs:32-50` | `RawChannelConfig` and `ChannelConfigBlock` are field-identical twins; `build()` copies field by field. | Step 3 |
| S4 | `pwm.rs:58-60` | `clamp_to_channel` — unused. | Step 4 |
| S5 | `pwm.rs:120-126` | `scaled_to_pwm`'s `i32::MAX` sentinel branch is unreachable (only caller passes `-10000..=10000`). | Step 4 |
| S6 | `pwm.rs:76-93` | `guard_pwm_value` + `LogCapture` test harness exist only because config can produce out-of-range counts; with D1 it becomes structurally impossible. | Step 5 |
| S7 | `main.rs:173-192` | `Vec<AbsoluteControlOutput>` + O(n) `position()` scan + a "defensive" re-derivation branch that can never run. | Step 4/6 |
| S8 | `main.rs:176-180` | `if prev_value == duty { duty } else { slew(...) }` duplicates `slew`'s own early return. | Step 4 |
| S9 | `main.rs:298-318` | 17-arm `to_pca_channel`; `Channel: TryFrom<u8>` already exists in the crate (`pwm-pca9685-1.0.0/src/types.rs:94`). | Step 4 |
| S10 | `main.rs:80,81,105,116,127,273` | Per-iteration `set_read_timeout`, per-iteration 4096-byte buffer on the stack object, per-message `Vec<u16>` (×3 arms), per-failsafe `Vec`. | Step 4 |
| S11 | `main.rs:251-264` | `apply_all` looks up `channel_bounds` per write and calls `set_channel_on_off` even for unchanged values. | Step 6 |

### 2.3 Build / cross-compile

| # | Where | Problem | Fixed in |
|---|---|---|---|
| B1 | `.cargo/config.toml:1-2` | `aarch64-unknown-linux-gnu` maps to `arm-linux-gnueabihf-gcc` (wrong architecture, silently produces a broken build if used). | Step 9 |
| B2 | `Cargo.toml:10` | `linux-embedded-hal` defaults pull `gpio-cdev`, `sysfs_gpio`, `spidev`; only `I2cdev` is used. | Step 9 |
| B3 | `Cargo.toml:12` | `mavlink` defaults enable the `ardupilotmega` dialect (much larger than `common`) plus `udp`/`tcp`/`direct-serial`/`serde`, none of which this crate uses. Build time and binary size for nothing. | Step 9 |
| B4 | `README.md`, `notes.md` | README describes a keyboard app (WASD controls, `STEER_LEFT_US` constants, `arm_esc()`, binary name `rc_car_controller`) that does not match the MAVLink bridge; no cross-compile instructions. | Step 11 |

### 2.4 Dead documentation

`plan.md`, `notes.md`, `code-review.md` describe earlier iterations. Keep them,
mark them historical at the top, spend no further effort.

---

## 3. Target tree

```
src/
  main.rs      ~210 lines  wiring: load config, bind socket, watchdog loop, Ctrl+C
  config.rs    ~230 lines  serde types + validation (unit tested)
  control.rs   ~210 lines  pure state: raw→target µs, slew, failsafe  (unit tested)
  pwm.rs       ~125 lines  µs↔counts math (unit tested) + Output hardware wrapper + Drop
config.toml              shipped, calibrated defaults
.cargo/config.toml       armv7 linker only
Cargo.toml               trimmed features
docs/                    per-step implementation records
```

Line counts exclude the inline `#[cfg(test)]` modules that live at the bottom of
each source file (the bulk of `config.rs` and `control.rs`).

Dependency direction: `main → {config, control, pwm}`, `pwm → control`, `control → config`.
No cycles, no `mod` is hardware-coupled except `pwm::Output`.

### 3.1 Final `config.toml`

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
# The slew limit is per received RC frame (nominal 64 Hz, 15.625 ms/frame):
# 80 us/frame = 5120 us/s, so a centre->full deflection (500 us) takes
# ceil(500/80) = 7 frames = 109 ms, and full lock (1000 us) 13 frames = 203 ms.
# Losing half the frames doubles these times; the limit is deliberately
# frame-based rather than time-based (DESIGN.md D4).
[[channel]]
pwm_channel = 0
mavlink_channel = 1
min_us = 1000
neutral_us = 1500
max_us = 2000
max_step_us = 80

# Channel 1: throttle ESC (MAVLink chan3).
# 20 us/frame = 1280 us/s: a centre->full deflection (500 us) takes
# ceil(500/20) = 25 frames = 391 ms, and full travel (1000 us) 50 frames =
# 781 ms. Three times slower than steering on purpose: a full-stick jump must
# not slam the ESC.
[[channel]]
pwm_channel = 1
mavlink_channel = 3
min_us = 1000
neutral_us = 1500
max_us = 2000
max_step_us = 20
```

### 3.2 Final `Cargo.toml`

```toml
[package]
name = "robocontrol"
version = "0.2.0"
edition = "2021"
rust-version = "1.85"   # highest floor in the graph: config 0.15 (Step 9)

[dependencies]
anyhow = "1"
config = { version = "0.15", default-features = false, features = ["toml"] }
ctrlc = { version = "3", features = ["termination"] }
env_logger = "0.11"
linux-embedded-hal = { version = "0.4", default-features = false, features = ["i2c"] }
log = "0.4"
mavlink = { version = "0.17", default-features = false, features = ["std", "common"] }
pwm-pca9685 = { version = "1.0", features = ["std"] }
serde = { version = "1", features = ["derive"] }
```

* Only TOML is read, so `config` runs with `features = ["toml"]` (added in
  Step 9; the default set also pulls JSON, YAML, INI, RON, JSON5, `async` and
  `convert-case`). See `docs/step-09-build-hardening.md`.
* `rust-version` is 1.85 rather than 1.80: `mavlink 0.17` needs 1.80, but
  `config 0.15` and its `toml 1.x` dependencies need 1.85.
* Do **not** set `panic = "abort"` anywhere: `Drop` must run on panic.
* `mavlink`'s build script requires the `git` binary (it shells out to
  `git submodule update --init` via `Command::status()`). Because it only
  inspects whether git could be *spawned* — the `Err` arm of `status()` — a
  git that runs but exits non-zero (e.g. `fatal: not a git repository` when the
  crate lives in the cargo registry cache, which is not a git repo) is
  **not** treated as a failure and the build continues against the vendored
  definitions. The message definitions are vendored in the crate, so no network
  is needed. (Verified: `cargo build --no-default-features --features
  common,std` succeeds from a non-git directory. Verified in Step 9: a `PATH`
  without `git` fails the build with `error: Git is not installed or could not
  be found.`, so `sudo apt install git` is a hard build prerequisite.)

### 3.3 Final `.cargo/config.toml`

```toml
[target.armv7-unknown-linux-gnueabihf]
linker = "arm-linux-gnueabihf-gcc"
```

Delete the `aarch64-unknown-linux-gnu` stanza. Do **not** add a `[build] target`,
so host `cargo test` keeps working.

Cross toolchain on a Debian/Ubuntu host: `gcc-arm-linux-gnueabihf` **and**
`libc6-dev-armhf-cross` (the latter supplies the armhf `Scrt1.o`/`crti.o`;
without it the link fails). The resulting binary requires glibc **≥ 2.34** on the
Pi, so a bookworm Pi (2.36) is fine and a bullseye Pi (2.31) needs a native
build. Measured with `readelf --version-info`; details in
`docs/step-09-build-hardening.md`.

### 3.4 Core math (implement exactly)

```rust
// pwm.rs
pub const PCA9685_OSC_HZ: u32 = 25_000_000;
pub const PCA9685_COUNTS: u32 = 4096;

/// round(25e6 / (4096*hz)) - 1, the PCA9685 PRE_SCALE value.
pub fn prescale_for_hz(hz: u16) -> u8 {
    let div = PCA9685_COUNTS * hz as u32;
    let p = (PCA9685_OSC_HZ + div / 2) / div; // rounded
    (p - 1).clamp(3, 255) as u8
}

/// Full PWM period in microseconds for a prescale value.
pub fn period_us(prescale: u8) -> u32 {
    PCA9685_COUNTS * (prescale as u32 + 1) / 25 // = 4096*(p+1)*1e6/25e6
}

/// Microseconds → 12-bit off-count, rounded, clamped to the PCA9685 range.
pub fn counts_for_us(us: u16, prescale: u8) -> u16 {
    let div = prescale as u32 + 1;
    ((us as u32 * 25 + div / 2) / div).min(4095) as u16
}

// control.rs
pub const RAW_MIN: u16 = 1000;
pub const RAW_NEUTRAL: u16 = 1500;
pub const RAW_MAX: u16 = 2000;

/// Map a 1000–2000 µs MAVLink value onto this channel's calibrated µs range.
/// 0 and u16::MAX are the protocol's "unused"/"pass-through" sentinels → neutral.
/// Returns (target_us, was_out_of_range).
pub fn raw_to_us(raw: u16, min_us: u16, neutral_us: u16, max_us: u16) -> (u16, bool) {
    // 0 = "channel unused", u16::MAX = "pass through" (RC_CHANNELS_OVERRIDE spec).
    let (raw, out_of_range) = match raw {
        0 | u16::MAX => return (neutral_us, false),
        r if r < RAW_MIN => (RAW_MIN, true),
        r if r > RAW_MAX => (RAW_MAX, true),
        r => (r, false),
    };

    let delta = raw as i32 - RAW_NEUTRAL as i32; // -500..=500
    let neutral = neutral_us as i32;
    let target = if delta >= 0 {
        neutral + delta * (max_us as i32 - neutral) / 500
    } else {
        neutral + delta * (neutral - min_us as i32) / 500
    };
    (target as u16, out_of_range)
}
```

Check with the shipped defaults (`min/neutral/max = 1000/1500/2000`): the mapping
is the identity, so 1000→1000, 1500→1500, 2000→2000 exactly. At prescale 121 those
become **205 / 307 / 410** counts on a 19 988 µs period (4.880 µs/count), i.e.
1000.4 / 1498.1 / 2000.8 µs — error ≤ 1.9 µs (0.13 %, at neutral).

`prescale_for_hz` assumes `hz >= 24` (config validation guarantees `24..=1526`, so
`div` is never zero and the result is always inside `3..=255`).

Asymmetric calibration must still work (limits servo travel):
`min=1100, neutral=1500, max=1900`: 1250 → 1300 µs, 1750 → 1700 µs.

---

## 4. Implementation steps

Ordering rationale: safety first (Steps 1–2), then remove what cannot work, then the
calibration/units rewrite (the only breaking config change), then structure,
shutdown, build, tests, docs. Every step leaves the tree compiling; run
`cargo test` + `cargo clippy --all-targets -- -D warnings` after each one where a
toolchain is available (§6), and commit each step separately (per AGENTS.md),
message style `<area>: <what>`.

| Step | Summary | Issues closed |
|---|---|---|
| 1 | Failsafe writes neutral in one step and syncs state | P1, P2 |
| 2 | Only `RC_CHANNELS_OVERRIDE` refreshes the watchdog | P3, P4 |
| 3 | Config validation + delete dead config | P6, P7, S1, S2, S3 |
| 4 | Dead code + hot-loop cleanup, introduce `parse_rc_override` | S4, S5, S7, S8, S9, S10 |
| 5 | Microsecond config, derived prescale, OOB warnings | P5, P7, P8, S6 |
| 6 | Extract pure `Control` + thin `Output` | D5, D7, D8, S7, S11 |
| 7 | Slew tuning and documented defaults | — |
| 8 | Clean shutdown (`Drop`, Ctrl+C) | P9, P10 |
| 9 | Build/cross-compile hardening | B1, B2, B3 |
| 10 | Test suite | — |
| 11 | Documentation rewrite | B4 |
| 12 | Cross-build + bench verification | — |

---

### Step 1 — Make the failsafe actually reach neutral (P1, P2)

**Goal:** a watchdog timeout must put every configured channel exactly at
`neutral_us` and leave software state agreeing with the hardware.

**Files:** `src/main.rs`, `src/pwm.rs` (doc comment).

**Do:**
1. In `send_neutral`, stop slewing: `value: ch_block.neutral` for every configured
   channel, unconditionally (delete the `prev` lookup and the `pwm::slew` call).
2. Rewrite the signature to take mutable state, set it before applying, so software
   and hardware agree:

```rust
fn send_neutral(
    pwm_dev: &mut Pca9685<I2cdev>,
    app: &AppConfig,
    active: &mut Vec<pwm::AbsoluteControlOutput>,
) -> Result<()> {
    for output in active.iter_mut() {
        // `output` was built from a configured block, so the lookup always succeeds.
        output.value = app.channel_blocks[output.pwm_channel as usize]
            .as_ref().expect("output built from configured channel").neutral;
    }
    apply_all(pwm_dev, app, active)
}
```
   No `Vec` allocation, no `slew`, no stale state.
3. Update the `send_neutral` doc comment: neutral is applied in one step, not slewed;
   this is an intentional safety choice, and there is still no dedicated ESC disarm
   pulse (documented limitation).
4. Keep the one-shot latch for now (it is replaced in Step 6).

**Verify:**
* `cargo test` (no behavioural tests cover this yet — Step 10 adds them).
* `cargo clippy --all-targets -- -D warnings`.
* Read the function: the only value written per channel is `ch_block.neutral`, and
  `active_outputs[*].value == neutral` afterwards.

---

### Step 2 — Only RC traffic keeps the output alive (P3, P4)

**Goal:** heartbeats, parameter traffic and garbage must not hold the last stick
position; only `RC_CHANNELS_OVERRIDE` refreshes the watchdog.

**Files:** `src/main.rs`.

**Do:**
1. Replace the `PARAM_VALUE | HEARTBEAT | STATUSTEXT` ignore arm with a single
   catch-all that logs at `debug!` ("ignoring non-RC message") and returns without
   touching `last_message_time`.
2. Delete the `RC_CHANNELS_RAW` and `SERVO_OUTPUT_RAW` arms. Only
   `RC_CHANNELS_OVERRIDE` is in the contract (D3).
3. Update `last_message_time` (rename to `last_rc_time`) and clear `failsafe`
   **inside** the `RC_CHANNELS_OVERRIDE` arm only.
4. Add a one-time `info!` on the first accepted frame naming `system_id`, and a
   `warn!` if the first frame has not arrived 2 s after start ("no RC overrides
   received — check basestation/WFB link"). Optional but cheap on the bench.
   To keep this, have `recv_frame` return `Option<(MavHeader, [u16; 8])>` (the
   header is cheap to carry); only `parse_rc_override` is pure/header-free (see
   Step 4 item 4 and the Step 10 test).
5. Leave `RC_CHANNELS` (id 65) unhandled; it is documented in Step 11.

**Verify:** `cargo test`, `cargo clippy`. On the bench (Step 12): stop the
basestation's RC sender but keep heartbeats flowing (kill the gamepad loop) — the
warning must appear and the outputs must go neutral within 500 ms.

---

### Step 3 — Config validation and dead-config removal (P6, P7, S1, S2, S3)

**Goal:** every invalid configuration fails at startup with a message naming the
field; stale config keys are rejected instead of ignored.

**Files:** `src/config.rs`, `config.toml`.

**Do:**
1. Delete `Controls`, `ConfigStatic.controls`, `mavlink_to_index`, and the `[controls]`
   table from `config.toml`.
2. Collapse `RawChannelConfig` + `ChannelConfigBlock` into one `ChannelConfig`
   (deserialize directly into it), and use `channel: Vec<ChannelConfig>` in the
   deserialized struct. No copying in `build()`.
3. Add `#[serde(deny_unknown_fields)]` to every config struct so typos like
   `max_step` (vs `max_step_us`) or a leftover `[controls]` are hard errors.
4. Add validation, each with a `bail!` naming the field and value:
   * `channel` non-empty.
   * `pwm_channel ≤ 15` (already present — keep).
   * `mavlink_channel` in `1..=8` (**new**; 8 because only the base channels of
     `RC_CHANNELS_OVERRIDE` are used — extensions chan9..18 are ignored).
   * `min ≤ neutral ≤ max` (keep the three existing checks; collapse to one message).
   * `min`, `neutral`, `max` ≤ 4095 (**new**; driver limit, prevents frozen outputs).
   * `max_step` ≥ 1.
   * duplicates for `pwm_channel` and `mavlink_channel` (keep).
   * `i2c.address ≤ 0x7F`, `mav.port != 0`.
5. Replace `AppConfig`'s `[Option<ChannelConfig>; 16]` index array and
   `channel_bounds()` / `channel_count()` with a plain `channels: Vec<ChannelConfig>`
   in config order (validation already guarantees unique `pwm_channel`). Update
   `main.rs`: build `active_outputs` by iterating `app.channels`, store `min`/`max`
   on each `AbsoluteControlOutput`, and have `apply_all` clamp against the output's
   own bounds — the per-write lookup disappears. Also update the startup log line
   (`config.rs:203`, currently `result.channel_count()`) to count `app.channels`;
   `channel_bounds`' only other caller is `apply_all` at `main.rs:253`, which item 5
   removes.

**Verify:** `cargo test`; then hand-edit `config.toml` (e.g. `mavlink_channel = 0`)
and confirm the process exits with a clear message and non-zero status, before any
I2C write. `cargo clippy`.

---

### Step 4 — Dead code and hot-loop cleanup (S4, S5, S7, S8, S9, S10)

**Goal:** delete code that cannot run, and stop allocating in the 64 Hz loop.

**Files:** `src/main.rs`, `src/pwm.rs`.

**Do:**
1. `pwm.rs`: delete `clamp_to_channel` and its 3 tests (`clamp_above_max…`,
   `clamp_below_min…`, `clamp_in_range…`). The `i32::MAX` sentinel branch in
   `scaled_to_pwm` is also dead (S5), but deleting it here would break
   `scaled_neutral_magic_returns_neutral` — so **leave it for now**: `scaled_to_pwm`
   and `mavlink_raw_to_pwm` are both deleted wholesale in Step 5 item 4, which
   removes the branch and its test together. (If you prefer, skip straight to Step 5
   and delete all of it there.)
2. `main.rs`: delete `to_pca_channel`; use `Channel::try_from(ch as u8)`
   (`pca9685::Channel` implements `TryFrom<u8>`, `Error = ()`).
3. `main.rs`: hoist the receive buffer as `let mut buf = [0u8; 280];` (max MAVLink v2
   frame incl. signature) before the loop, and call
   `udp.set_read_timeout(Some(Duration::from_millis(50)))?` **once** after bind.
4. Replace the three `Vec<u16>` constructions with a fixed `[u16; 8]`. Introduce
   the pure, header-free `fn parse_rc_override(data: &[u8]) -> Option<[u16; 8]>`
   (wrapping the existing `parse_mavlink` + a `MavMessage::RC_CHANNELS_OVERRIDE`
   match), and keep a thin `recv_frame(&socket, &mut buf) ->
   Option<(MavHeader, [u16; 8])>` around it — the header is carried so Step 2's
   `info!`/`warn!` still work; `main` sees `(MavHeader, [u16; 8])` from now on.
5. In `process_raw_channels`, drop the `position()` scan and the unreachable
   `None` branch: `active_outputs` is built once at startup in `app.channels`
   order, so iterate `app.channels.iter().zip(active_outputs.iter_mut())`.
   (Step 6 replaces this wholesale with `Control`; make only the minimal change here.)
6. Delete the `if prev_value == duty` branch — `slew` already returns early.
7. `send_neutral`: build the outputs into a pre-allocated `Vec` created once
   (or reuse Step 1's in-place mutation).

**Verify:** `cargo test`, `cargo clippy`; `grep -n "vec!\[" src/main.rs` should
show no allocation inside the loop body.

---

### Step 5 — Microsecond config, derived prescale, real calibration (D1, D2, P5, P7, P8, S6)

**Goal:** `config.toml` speaks microseconds; defaults produce true 1000/1500/2000 µs
pulses at 50 Hz; out-of-range inputs warn once per excursion.

**Files:** `src/config.rs`, `src/pwm.rs`, `config.toml` (full content in §3.1).

**Do:**
1. `PwmConfig { frequency_hz: u16 }` replaces `prescale: u8`. Add validation
   `24..=1526` (prescale 3..=255) and `max_us as u32 <= pwm::period_us(prescale)`
   so a pulse can never exceed one PWM period.
2. `ChannelConfig { pwm_channel, mavlink_channel, min_us, neutral_us, max_us, max_step_us }`.
   Validation range for pulses: `500..=2500` µs plus the period check.
3. Implement `pwm::prescale_for_hz`, `pwm::period_us`, `pwm::counts_for_us` (§3.4)
   with unit tests (expected: `prescale_for_hz(50) == 121`, `period_us(121) == 19988`,
   `counts_for_us(1000/1500/2000, 121) == 205/307/410`, monotonic, saturates at 4095).
4. Replace `mavlink_raw_to_pwm`/`scaled_to_pwm` with `control`-level
   `raw_to_us(raw, min_us, neutral_us, max_us) -> (u16, bool)` (§3.4). Delete
   `scaled_to_pwm`, `mavlink_raw_to_pwm`, `guard_pwm_value`, the `LogCapture` test
   harness, the `MAVLINK_CHANNEL_*_RAW` constants, and all of their tests — that is
   the 10 `scaled_*`/`asymmetric_*` tests, the 5 `raw_*` tests, and the 4 `guard_*`
   tests (19 tests total). `clamp_to_channel` and its 3 tests were already removed in
   Step 4 item 1. Keep `slew` and its 7 tests.
5. Wire the main loop to the µs path: `duty = counts_for_us(slew(current_us, target_us, max_step_us), prescale)`.
6. Out-of-range logging: add a temporary `oob_warned: bool` to
   `AbsoluteControlOutput` (Step 6 moves it to `ChannelState`). On a new excursion
   `warn!("CH{}: raw {} outside 1000..=2000 us, clamping to {} us", pwm_channel, raw, target_us)`; clear the flag when
   the value lands back in range. Never warn per frame (64 Hz spam).
7. Write the new `config.toml` verbatim from §3.1 (remove `[controls]`,
   `prescale`, counts).

**Verify:** `cargo test` (new tests from item 3/4); `cargo run` on the Pi with a
servo tester: 1500 µs neutral, 1000/2000 µs at stick extremes.

---

### Step 6 — Extract pure `Control` and thin `Output` (D5, D7, D8, S7, S11)

**Goal:** all decision logic is a pure, testable state machine; `main` is wiring.

**Files:** new `src/control.rs`; `src/pwm.rs`; `src/main.rs`.

**Do:**
1. `control.rs`:

```rust
pub struct ChannelState {
    pub pwm_channel: u8,
    pub channel: Channel,        // Channel::try_from(pwm_channel) at startup
    mav_index: usize,            // mavlink_channel - 1
    min_us: u16, neutral_us: u16, max_us: u16, max_step_us: u16,
    current_us: u16,             // starts at neutral_us
    oob_warned: bool,
}

pub struct Control { channels: Vec<ChannelState> }

impl Control {
    pub fn new(cfg: &AppConfig) -> Self          // infallible: config validated
    pub fn apply(&mut self, raw: &[u16; 8])      // target = raw_to_us(..); current = slew(current, target, max_step_us)
    pub fn failsafe(&mut self)                   // current_us = neutral_us for all
    pub fn channels(&self) -> &[ChannelState]
    pub fn neutral_output(&self, prescale: u8) -> Vec<(u8, Channel, u16)> // for Drop
}
```
   `apply` must clamp nothing else — `raw_to_us` already bounds the target to
   `[min_us, max_us]`.
2. `pwm.rs`: replace `AbsoluteControlOutput` and the free `apply_all` with

```rust
pub struct Output {
    dev: Pca9685<I2cdev>,
    prescale: u8,
    neutral: Vec<(u8, Channel, u16)>, // (pwm_channel, channel, counts) for Drop
    last: [u16; 16],                  // indexed by pwm_channel, 0xFFFF = unknown
}

impl Output {
    pub fn open(path: &str, address: u8, prescale: u8,
                neutral: Vec<(u8, Channel, u16)>) -> Result<Self>;
    pub fn write(&mut self, channels: &[control::ChannelState]) -> Result<()>;
    fn write_one(&mut self, pwm_channel: u8, channel: Channel, counts: u16) -> Result<()>;
}

impl Drop for Output {
    fn drop(&mut self) {
        let neutral = self.neutral.clone(); // cheap, once, avoids borrowing self twice
        for (pwm_channel, channel, counts) in neutral {
            if let Err(e) = self.write_one(pwm_channel, channel, counts) {
                log::error!("failed to write neutral on shutdown: {e:#}");
                return;
            }
        }
        log::info!("outputs neutral on shutdown");
    }
}
```
   `write` converts `current_us` with `counts_for_us` and calls
   `write_one`, which skips the I2C write when `last[pwm_channel] == counts`.
   Keep the PWM **enabled** after shutdown so the ESC sees a valid neutral signal
   rather than nothing.
3. `main.rs` loop becomes:

```rust
let mut control = control::Control::new(&cfg);
let mut output = pwm::Output::open(&cfg.i2c.path, cfg.i2c.address, prescale,
                                   control.neutral_output(prescale))?;
output.write(control.channels())?;              // startup neutral = ESC arm window

let mut last_rc = Instant::now();
let mut failsafe = false;
while running.load(Ordering::Relaxed) {
    let frame = recv_frame(&socket, &mut buf);  // Option<[u16; 8]>
    match frame {
        Some(raw) => {
            control.apply(&raw);
            output.write(control.channels())?;
            last_rc = Instant::now();
            failsafe = false;
        }
        None if !failsafe && last_rc.elapsed() >= WATCHDOG => {
            log::warn!("no RC overrides for {}ms — outputs to neutral", WATCHDOG.as_millis());
            control.failsafe();
            output.write(control.channels())?;
            failsafe = true;
        }
        None => {}
    }
}
```
4. Keep the neutral-write latch (`failsafe`) — it avoids re-writing identical
   values, and `Control::failsafe` makes the state explicit.
5. Delete `active_outputs`, `process_raw_channels`, `apply_all`, `send_neutral`,
   `AbsoluteControlOutput`.

**Verify:** `cargo test` (Step 10 adds failsafe/slew tests here); `cargo clippy`;
`main.rs` under ~130 lines; `grep -n "slew\|neutral" src/main.rs` shows only the
three lines in the loop above.

---

### Step 7 — Slew tuning (smoothness)

**Goal:** full-deflection response in the target envelope, independent of camera
jitter, with the numbers documented next to the values.

A "sweep" here is one **centre→full stick deflection**: 500 µs with the shipped
1000/1500/2000 µs calibration. Extreme→extreme (1000 µs) is quoted separately
because the two round differently — one 1000 µs move is 13 frames, not
2 × 7 = 14. The step applies per received frame at the nominal 64 Hz.

**Files:** `config.toml`, `src/config.rs` (validation), `src/control.rs` (feel
model + tests), `DESIGN.md`, `docs/step-07-slew-tuning.md`.

**Do:**
1. Ship `max_step_us = 80` (steering) and `20` (throttle):
   * steering: ceil(500/80) = 7 frames → **109 ms**, 5120 µs/s; 1000 µs
     lock-to-lock = 13 frames = 203 ms.
   * throttle: ceil(500/20) = 25 frames → **391 ms**, 1280 µs/s; 1000 µs
     full travel = 50 frames = 781 ms.
2. Validate `1..=500` for `max_step_us` in config; reject 0 and anything larger
   than one whole deflection (no smoothing left).
3. Document in `config.toml` comments that the step is **per received frame** at a
   nominal 64 Hz, that 50 % packet loss doubles the sweep time, and that a
   time-based slew was rejected to keep the code pure (D4).
4. Do **not** add a deadband (§1.1: the basestation already applies 8 % + expo).

**Verify:** `cargo test`; the `control` feel tests assert 500 µs at 80 → 7
frames / 109 ms and at 20 → 25 frames / 391 ms, that throttle stays inside
300–500 ms, and that steering is ≥ 3× snappier; the shipped-config test asserts
the same numbers derived from `config.toml` itself.

---

### Step 8 — Clean shutdown (P9)

**Goal:** Ctrl+C, SIGTERM, `?` errors and panics all leave the outputs at neutral
instead of holding the last stick command.

**Files:** `src/main.rs`, `Cargo.toml`
(add `ctrlc = { version = "3", features = ["termination"] }`).

**Do:**
1. Change `fn main() -> Result<()>` to
   `fn main() -> std::process::ExitCode` calling `fn run() -> Result<()>`; on error
   `log::error!("{e:#}")` and return `ExitCode::FAILURE`. All locals (including
   `Output`) drop before the error is reported.
2. Install a Ctrl+C/SIGTERM handler flipping an `Arc<AtomicBool>`; the loop condition
   checks it. With a 50 ms receive timeout, shutdown latency is ≤ 50 ms.
3. Verify `Drop` runs on the error path: a deliberate `bail!` inside `run()` must
   still log "outputs neutral on shutdown" on hardware.
4. Note in a comment that `panic = "abort"` must never be enabled (it would skip
   `Drop`).
5. Add one line to the README shutdown section: SIGKILL cannot be handled — the ESC's
   own failsafe is the last resort.

**Verify:** `cargo test`, `cargo clippy`; bench: Ctrl+C while at half throttle →
servo/ESC returns to neutral, log line present, no pulse stuck.

---

### Step 9 — Build and cross-compile hardening (B1, B2, B3) — done

**Goal:** minimal dependency graph, one correct linker config, documented commands.

**Files:** `Cargo.toml`, `.cargo/config.toml`, `Cargo.lock` (regenerated),
`src/config.rs` (one guard test). Record: `docs/step-09-build-hardening.md`.

**Do:**
1. Apply §3.2 (`linux-embedded-hal` with `default-features = false, features = ["i2c"]`,
   `mavlink` with `default-features = false, features = ["std", "common"]`,
   `config` with `default-features = false, features = ["toml"]`).
   Leave `serde` (needed by `config`), `anyhow`, `log`, `env_logger`, `pwm-pca9685`.
2. Apply §3.3 (delete the `aarch64` stanza).
3. `cargo build` + `cargo tree` to confirm `gpio-cdev`, `sysfs_gpio`, `spidev` are
   gone. (`serialport` still appears: it is a non-optional dependency of
   `linux-embedded-hal` 0.4.1 — out of our control, harmless.)
4. Confirm the build script still runs: `cargo clean -p mavlink && cargo build`
   requires the `git` binary to exist (it exits non-zero in a registry crate and the
   script ignores that; the XML definitions are vendored). Document
   `sudo apt install git` as a build prerequisite.
5. Regenerate and commit `Cargo.lock`.
6. Cross-build once on a machine with the toolchain (§3.3 prerequisites) and
   record the artefact's ELF attributes and glibc floor for the README.

**Verify:** `cargo build` (host), `cargo test`, `cargo clippy`;
`cargo tree -e features -i mavlink` shows only `common` + `std`.
Measured: `Cargo.lock` 147 → 95 packages, cross release binary 3.77 MB → 2.62 MB.

---

### Step 10 — Test suite (hardware-free, fast) — done

**Goal:** every pure decision has a test; no test touches `/dev/i2c*`.

**Files:** `src/config.rs`, `src/control.rs`, `src/pwm.rs`, `src/main.rs` (test modules).

**Do:**
1. `pwm.rs`:
   * `prescale_for_hz(50) == 121`, `prescale_for_hz(400) == 14`,
     `prescale_for_hz(24) == 253` (all inside the 3..=255 clamp).
   * `period_us(121) == 19_988`.
   * `counts_for_us(1000|1500|2000, 121) == 205|307|410`; monotonic over
     `1000..=2000`; `counts_for_us(20_000, 121) == 4095` (saturating).
   * keep the 7 existing `slew_*` tests.
2. `control.rs`:
   * identity mapping with shipped defaults: 1000/1500/2000 → same.
   * sentinels: `0` and `u16::MAX` → neutral, `was_out_of_range == false`.
   * out-of-range: `900 → min_us`, `2100 → max_us`, both flagged.
   * asymmetric calibration: `min=1100, neutral=1500, max=1900` → 1250→1300,
     1750→1700.
   * `slew` reaches target in 25 frames from 1500→2000 at `max_step_us = 20`.
   * **failsafe snaps:** set `current_us = max_us`, `Control::failsafe()` →
     `current_us == neutral_us` (not one step) for every channel.
   * **failsafe then re-arm:** after `failsafe()`, the first `apply()` moves at most
     `max_step_us` away from neutral.
   * out-of-range latch: warn flag set on excursion, cleared when back in range.
3. `config.rs` (use `include_str!("../config.toml")` so the shipped file is tested,
   plus a `from_toml_str` helper built on
   `config::File::from_str(s, config::FileFormat::Toml)`):
   * shipped config is valid; `frequency_hz == 50`, port 14550, address 0x40;
     two channels mapping `(pwm 0 ← ch1, step 80)` and `(pwm 1 ← ch3, step 20)`,
     pulses 1000/1500/2000.
   * reject: `mavlink_channel = 0`, `= 9`; duplicate `pwm_channel`; duplicate
     `mavlink_channel`; `pwm_channel = 16`; `min_us > neutral_us`;
     `neutral_us > max_us`; `min_us > max_us`; `min_us = 400`; `max_us = 2600`;
     `max_us >= period_us` (e.g. `frequency_hz = 400`, `max_us = 2500`);
     `frequency_hz = 10` and `2000`; `max_step_us = 0`; empty channel list;
     unknown key (`[controls]`, `prescale`, `max_step`).
   * one valid asymmetric config is accepted.
4. `main.rs` link test (the encoder is available host-side, no hardware):
```rust
use mavlink::common::{MavMessage, RC_CHANNELS_OVERRIDE_DATA};
use mavlink::MavHeader;
#[test]
fn rc_override_round_trip() {
    let msg = MavMessage::RC_CHANNELS_OVERRIDE(RC_CHANNELS_OVERRIDE_DATA {
        target_system: 0, target_component: 0,
        chan1_raw: 1600, chan2_raw: 0, chan3_raw: 1400, chan4_raw: 0,
        chan5_raw: 0, chan6_raw: 0, chan7_raw: 0, chan8_raw: 0,
        chan9_raw: 0, chan10_raw: 0, chan11_raw: 0, chan12_raw: 0,
        chan13_raw: 0, chan14_raw: 0, chan15_raw: 0, chan16_raw: 0,
        chan17_raw: 0, chan18_raw: 0,
    });
    let mut buf = [0u8; 280];
    let n = mavlink::write_v2_msg(&mut &mut buf[..],
        MavHeader { system_id: 255, component_id: 190, sequence: 0 }, &msg).unwrap();
    let out = parse_rc_override(&buf[..n]).unwrap();
    assert_eq!(out, [1600, 0, 1400, 0, 0, 0, 0, 0]);
}
```
   Plus: a `HEARTBEAT` frame and 8 bytes of garbage both return `None` (proving
   non-RC traffic cannot refresh the watchdog).
5. Do **not** add an I2C fake unless you want extra credit; the pure path above
   covers the failsafe requirement. If you do, make `Output` generic over
   `embedded_hal::i2c::I2c` and add `embedded-hal = "1"` as a dev-dependency.

**Verify:** `cargo test` (all green, < 1 s, no `/dev/i2c` access);
`cargo test -- --test-threads=1` also green.

---

### Step 11 — Documentation (B4) — done

**Goal:** the docs describe the program that exists.

**Files:** `README.md` (rewrite), `AGENTS.md` (update gotchas), `plan.md`,
`notes.md`, `code-review.md` (one-line "historical" banner).

**Do:**
1. README, in this order: what it is (MAVLink UDP → PCA9685, no keyboard);
   wiring table (keep the existing one); Pi setup (enable I2C, `i2cdetect -y 1`,
   `usermod -aG i2c`); **config.toml reference table** (`i2c.address`, `i2c.path`,
   `pwm.frequency_hz`, `mav.port`, and per-channel `pwm_channel`, `mavlink_channel`,
   `min_us`, `neutral_us`, `max_us`, `max_step_us`, with units and valid ranges);
   the basestation contract (§1.1); cross-compile section (§3.3 + Step 12 commands);
   WFB-NG note (plain UDP, bind 0.0.0.0:14550, watchdog 500 ms, no special config);
   calibration procedure (servo tester, adjust `min_us`/`max_us` per vehicle);
   failsafe behaviour (immediate neutral, latched, no disarm pulse, SIGKILL
   limitation); limitations (RC_CHANNELS unsupported, slew is per-frame).
   Delete the entire keyboard-controls table, `arm_esc()`, `STEER_LEFT_US` constants
   and the `rc_car_controller` binary name.
2. AGENTS.md: fix the "ESC arming" and "Watchdog failsafe" gotchas (neutral is now
   applied in one step; only RC frames refresh the watchdog), and the channel
   mapping paragraph (µs config, `raw_to_us`, `max_step_us` per frame).
3. Prepend `> Historical document — describes an earlier iteration (see DESIGN.md).`
   to `plan.md`, `notes.md`, `code-review.md`.

**Verify:** `grep -n "crossterm\|arm_esc\|rc_car_controller" README.md` → no hits;
every key in `config.toml` appears in the README table.

---

### Step 12 — Cross-build and bench verification

**Goal:** prove the artefact runs on the Pi and the pulses are right.

**Files:** none (verification only).

**Do (cross build, on a host with the toolchain):**
```bash
rustup target add armv7-unknown-linux-gnueabihf
# Debian/Ubuntu host linker (`libc6-dev-armhf-cross` supplies Scrt1.o/crti.o):
sudo apt install gcc-arm-linux-gnueabihf libc6-dev-armhf-cross git
cargo build --release --target armv7-unknown-linux-gnueabihf
file target/armv7-unknown-linux-gnueabihf/release/robocontrol   # ARM, EABI5, hard-float
```
glibc skew: the cross toolchain's glibc must be ≤ the Pi's. On a newer host you get
`version 'GLIBC_2.xx' not found` at runtime. The bookworm cross build made in
Step 9 needs **GLIBC_2.34**, so it runs on a bookworm Pi (2.36) and not on
bullseye (2.31). If that happens, build **on the Pi**
(`cargo build --release`, Pi 3B handles this crate in a few minutes with `-j3`) or
use a matching cross image. Document whichever path you used.

**Do (bench, wheels off the ground):**
1. `i2cdetect -y 1` shows `0x40`.
2. `RUST_LOG=debug ./robocontrol` → startup log shows 2 channels, prescale 121.
3. Servo tester/scope on ch0/ch1: neutral = 1500 µs ±5 µs at start (also the ESC
   arm window), full stick = 1000/2000 µs ±5 µs.
4. Steering: full-left→full-right (1000 µs) in ~0.2 s (13 frames), no visible
   stepping.
5. Throttle: neutral→full (500 µs) in ~0.4 s (25 frames).
6. Kill the basestation (or unplug the WFB link): within ~500 ms + one frame the
   outputs snap to 1500 µs and `no RC overrides for 500ms — outputs to neutral`
   is logged exactly once.
7. Ctrl+C at half throttle: outputs return to 1500 µs, `outputs neutral on shutdown`
   logged.
8. Restart the basestation: control resumes from neutral with no jump (slew from
   neutral).

**Verify:** all eight observations hold; record the measured pulse widths in the
commit message or PR description.

---

## 5. Verification checklist (definition of done)

- [ ] `cargo fmt --check`
- [ ] `cargo clippy --all-targets -- -D warnings`
- [ ] `cargo test` — green, hardware-free, < 1 s
- [ ] `cargo build --release --target armv7-unknown-linux-gnueabihf` succeeds
      (or a documented native-on-Pi build, if the host toolchain is unavailable —
      see §6)
- [ ] `file` on the artefact reports 32-bit ARM hard-float
- [ ] `config.toml` validates and yields prescale 121 → counts 205/307/410
- [ ] Bench: 1500 µs neutral at rest, 1000/2000 µs at extremes, measured
- [ ] Bench: link loss → neutral in ≤ ~600 ms, warning logged once
- [ ] Bench: Ctrl+C → neutral, no stuck pulse
- [ ] README matches the code (no keyboard, no `arm_esc`, correct binary name)
- [ ] All steps committed and pushed

## 6. Environment note for the implementer

This workspace ships with **no vendored dependencies and no cross linker**, and
**no default Rust toolchain configured** (`rustc`/`cargo`/`rustup` live in
`/usr/local/cargo/bin/` but `rustup default` is unset, so a bare `cargo` errors
"could not choose a version … no default is configured"). `which
arm-linux-gnueabihf-gcc` → not found; `~/.cargo/registry` is empty (deps are
fetched from crates.io on the first build). Consequences:

* Write the code so tests are obviously correct. The minimum viable check is
  `cargo test` + `cargo clippy --all-targets -- -D warnings`; the armv7 build
  additionally needs `rustup target add armv7-unknown-linux-gnueabihf` and
  `gcc-arm-linux-gnueabihf`.
* To run the host checks here, pick a toolchain (Rust ≥ 1.80, mavlink 0.17's
  MSRV): `rustup default stable` (downloads rustc/cargo) and let the first
  `cargo build` fetch the crate index/dependencies from crates.io. A host build
  then works; the checklist should still be run on a machine with Rust ≥ 1.80 or
  on the Pi itself, which also removes the glibc-skew risk.
* For an offline/pre-fetch-free environment, note that `mavlink`'s build script
  needs the `git` binary but **not** network access (message definitions are
  vendored in the crate).

**Update after Step 9.** The conditions above no longer hold in this workspace.
`rustup default stable` resolved to rustc 1.100.1, `~/.cargo/registry` is
populated, and both the armv7 std target and the cross toolchain are installed
(`apt install gcc-arm-linux-gnueabihf libc6-dev-armhf-cross git`), so
`cargo build --release --target armv7-unknown-linux-gnueabihf` runs here and the
checklist item above is met. What is still missing is a Pi: the artefact cannot
be executed, so every bench item waits for Step 12. Toolchain details and the
measured glibc floor (2.34) are in `docs/step-09-build-hardening.md`.

## 7. Risks and rollback

| Risk | Mitigation |
|---|---|
| A vehicle whose servo travel is not 1000–2000 µs | `min_us`/`max_us` are per channel; mapping is linear between them |
| ESC misbehaves at 50 Hz | `frequency_hz` is configurable (24–1526 Hz); counts are derived from it |
| WFB-NG hiccups > 500 ms cause nuisance failsafes | measure on the bench; if needed raise `WATCHDOG_MS` deliberately (documented trade-off), never remove it |
| Immediate failsafe is mechanically harsh | accepted: it is a safety path; slew only applies to normal stick input |
| `mavlink` feature trimming breaks compilation | fallback: keep `default-features = false, features = ["std", "common"]` and if the API differs, add `udp` back (it only affects `mavlink::connect`, unused) |
