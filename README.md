# RoboControl

MAVLink RC bridge for a Raspberry Pi: it turns `RC_CHANNELS_OVERRIDE` messages
from a base station into PWM pulses on a PCA9685, driving a steering servo and a
throttle ESC.

There is no keyboard input and no joystick handling in this program. The base
station owns the sticks, arming and the deadzone/expo shaping; robocontrol is a
dumb, safety-conscious actuator bridge.

```
basestation (gcs_gamepad.py)
  pygame sticks → RC_CHANNELS_OVERRIDE, 64 Hz, UDP → <pi>:14550
        │
        ▼   WFB-NG link (transparent UDP tunnel; drone mavlink peer must
        │             target 127.0.0.1:14550 — see the WFB-NG section)
robocontrol (Raspberry Pi 3B, armv7)
  UdpSocket 0.0.0.0:14550
        │   one MAVLink v2 frame per datagram
        ▼
  control   (pure: raw µs → calibrated target µs → slewed output, failsafe)
        ▼
  Output    (µs → PCA9685 counts, I2C writes, neutral on Drop)
        │
        ▼
  PCA9685 @ 0x40, /dev/i2c-1, 50 Hz → ch0 steering servo, ch1 ESC
```

---

## Hardware Wiring

```
Raspberry Pi          PCA9685
─────────────         ───────────────────
3.3 V  (Pin 1)  ───►  VCC
GND    (Pin 6)  ───►  GND
SDA    (Pin 3)  ───►  SDA
SCL    (Pin 5)  ───►  SCL

PCA9685               RC Hardware
─────────────         ───────────────────
V+  / GND       ───►  External 5–6 V BEC / servo rail
Channel 0       ───►  Steering servo signal wire
Channel 1       ───►  ESC signal wire
```

> **Power note:** Never power servos/ESC from the Pi's 3.3 V or 5 V pins.
> Use the PCA9685's external V+ terminal fed by a proper BEC or the ESC's
> built-in BEC (typically 5–6 V, up to 3 A).

The PCA9685's I2C address is `0x40` when all address jumpers are open; set a
different one with `i2c.address` in `config.toml`.

---

## Raspberry Pi Setup

### 1. Enable I2C

```bash
sudo raspi-config
# → Interface Options → I2C → Enable
```

### 2. Verify the PCA9685 is detected

```bash
sudo apt install -y i2c-tools
i2cdetect -y 1
# You should see 0x40 (or your configured address) in the grid
```

### 3. Let your user open the I2C bus

```bash
sudo usermod -aG i2c "$USER"
# Log out and back in for the change to take effect
```

### 4. Install the build tools

```bash
sudo apt install -y git build-essential
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
source "$HOME/.cargo/env"
```

`git` is not optional: the `mavlink` crate's build script runs it (see
[Build prerequisites](#build-prerequisites)). Rust **1.85 or newer** is
required (`rust-version` in `Cargo.toml`).

---

## Build

`config.toml` is read at run time, not compiled in, so a build only needs the
source tree.

### Native build on the Pi

The simplest path, and the one without any glibc-skew risk:

```bash
cd robocontrol
cargo build --release
# binary: ./target/release/robocontrol
```

A Pi 3B takes a few minutes; add `-j3` if you want to leave it some headroom.

### Cross-compile from a Debian/Ubuntu host

```bash
# One-time setup
rustup target add armv7-unknown-linux-gnueabihf
sudo apt install -y gcc-arm-linux-gnueabihf libc6-dev-armhf-cross git

# Build (the linker is configured in .cargo/config.toml)
cargo build --release --target armv7-unknown-linux-gnueabihf
scp target/armv7-unknown-linux-gnueabihf/release/robocontrol \
    pi@raspberrypi:/home/pi/robocontrol/
scp config.toml pi@raspberrypi:/home/pi/robocontrol/
```

Cross-build caveats:

* `gcc-arm-linux-gnueabihf` alone is not enough: without `libc6-dev-armhf-cross`
  the link fails on missing `Scrt1.o`/`crti.o`.
* The resulting binary needs **glibc ≥ 2.34** (measured with
  `readelf --version-info`). Raspbian bookworm (glibc 2.36) is fine; Raspbian
  bullseye (glibc 2.31) fails at startup with
  `version 'GLIBC_2.34' not found`. For bullseye, build natively on the Pi or
  use a cross sysroot that matches it.
* `.cargo/config.toml` only maps the `armv7-unknown-linux-gnueabihf` target to
  the cross linker, so `cargo test` and `cargo clippy` keep using the host
  toolchain.

### Build prerequisites

* Rust ≥ 1.85.
* The `git` binary on `PATH`. `mavlink`'s build script shells out to it and
  aborts with `error: Git is not installed or could not be found.` when it is
  missing. No network access is needed: the MAVLink definitions are vendored in
  the crate.
* A C linker for the target: `build-essential` on the Pi, the ARM cross
  toolchain plus `libc6-dev-armhf-cross` when cross-compiling.

---

## Running

Run from the directory that contains `config.toml` — the file is looked up by
name relative to the working directory.

```bash
cd /home/pi/robocontrol
RUST_LOG=info ./robocontrol
```

Without `RUST_LOG` only errors are printed (`env_logger`'s default is `error`).
At `info` level startup logs look like this:

```
[INFO robocontrol::config] Config loaded: 2 active channels, I2C path=/dev/i2c-1, port=14550, 50 Hz
[INFO robocontrol] MAVLink listener on 0.0.0.0:14550
[INFO robocontrol] PCA9685 on /dev/i2c-1 at 50 Hz (prescale 121, 19988 us period)
[INFO robocontrol] RC_CHANNELS_OVERRIDE received — driving outputs
```

If no RC frame has arrived two seconds after start, it warns once:
`No RC overrides received in 2s — check basestation/WFB link`. `RUST_LOG=debug`
additionally logs every frame and every ignored message.

There are no command-line options: everything comes from `config.toml` (and the
`ROBOCONTROL_` environment overrides, below).

---

## Deployment (systemd)

`scripts/systemd/robocontrol.service` is an example unit that survives reboots,
restarts on failure, and gives the service access to `/dev/i2c-1`. Install it:

```bash
# Binary and config: robocontrol finds `config.toml` relative to its working
# directory, so the unit pins WorkingDirectory=/etc/robocontrol — keep the
# config there.
sudo install -Dm755 target/release/robocontrol /usr/local/bin/robocontrol
sudo install -Dm644 config.toml /etc/robocontrol/config.toml

sudo install -Dm644 scripts/systemd/robocontrol.service \
    /etc/systemd/system/robocontrol.service
sudo systemctl daemon-reload
sudo systemctl enable --now robocontrol.service
journalctl -u robocontrol.service -f
```

Adjust `User=` in the unit if your rover runs under a different account; the
user needs access to `/dev/i2c-1` (the README's I2C group step above, via the
unit's `SupplementaryGroups=i2c`).

After deploying, run the wheeli-ng repository's `scripts/verify-deployment.sh
--profile drone` to check the wfb-ng side of the link (streams, listeners,
config drift, channel, keys) before flight.

---

## Configuration

`config.toml` is read at startup and validated in full before the UDP socket or
the I2C bus is touched. An invalid or misspelled key is a hard startup error
that names the field, the value and the entry index (`deny_unknown_fields`), so
nothing is silently ignored.

Environment variables with the `ROBOCONTROL_` prefix override file values. The
prefix is separated from the key by `_` and nesting uses a dot:

```bash
ROBOCONTROL_MAV.PORT=14551 ROBOCONTROL_PWM.FREQUENCY_HZ=100 ./robocontrol
```

### `[i2c]`

| Key | Unit | Valid range | Shipped |
|---|---|---|---|
| `address` | 7-bit I2C address | `0x00..=0x7f` | `0x40` |
| `path` | device path | any existing I2C device | `/dev/i2c-1` |

### `[pwm]`

| Key | Unit | Valid range | Shipped |
|---|---|---|---|
| `frequency_hz` | Hz (servo/ESC refresh rate) | `24..=1526` | `50` |

The PCA9685 prescale is derived from the frequency, and the µs→counts
conversion uses the same prescale. At the shipped 50 Hz the prescale is 121, the
period is 19 988 µs (4.88 µs per count), and 1000/1500/2000 µs become
205/307/410 counts — within about 2 µs of the requested pulse.

### `[mav]`

| Key | Unit | Valid range | Shipped |
|---|---|---|---|
| `port` | UDP port | `1..=65535` | `14550` |

The socket binds `0.0.0.0:<port>`, so any interface (including the WFB-NG
interface) can deliver frames.

### `[[channel]]` (one or more required)

| Key | Unit | Valid range | Shipped ch0 / ch1 |
|---|---|---|---|
| `pwm_channel` | PCA9685 output | `0..=15`, unique | `0` / `1` |
| `mavlink_channel` | `RC_CHANNELS_OVERRIDE` channel | `1..=8`, unique | `1` / `3` |
| `min_us` | µs at full negative stick | `500..=2500` | `1000` |
| `neutral_us` | µs at centre / failsafe | `500..=2500` | `1500` |
| `max_us` | µs at full positive stick | `500..=2500` | `2000` |
| `max_step_us` | µs of slew per received frame | `1..=500` | `80` / `20` |

Additional rules enforced at startup:

* At least one `[[channel]]` entry.
* `min_us <= neutral_us <= max_us`.
* `max_us` must not exceed one PWM period (at 50 Hz that is 19 988 µs, so the
  `500..=2500` range is the binding limit).
* `pwm_channel` and `mavlink_channel` may each be assigned only once.

### How raw values are mapped

`chan*_raw` values are assumed to be 1000–2000 µs with 1500 at centre. Each
channel maps that range linearly onto its own `min_us..=max_us`, so an
asymmetric calibration (say `1100/1500/1900`) limits servo travel without any
other change. With the shipped `1000/1500/2000` the mapping is the identity.

* `0` ("channel unused") and `65535` ("pass through") mean neutral.
* Any other value outside 1000–2000 is clamped to the nearest end of that range
  and logged once per excursion, not once per frame.

### Calibration

1. Leave the drive wheels off the ground and the steering linkage disconnected
   or free to move.
2. Set `neutral_us` first and confirm the servo and ESC sit still at centre.
3. With `min_us`/`max_us`, drive to each extreme and back off by 50–100 µs as
   soon as the servo buzzes or the linkage binds. A servo tester or scope on the
   signal wire makes this much easier.
4. Tune `max_step_us` last. One sweep is 500 µs with the shipped calibration:
   `ceil(500 / max_step_us)` frames at the basestation's nominal 64 Hz. The
   shipped 80 µs/frame gives ~109 ms centre→full for steering and 20 µs/frame
   gives ~391 ms for throttle, deliberately three times slower so a full-stick
   jump cannot slam the ESC. Halving the frame rate doubles both times.

---

## Basestation contract

robocontrol consumes exactly one message. The base station
(`gcs_gamepad.py`, not part of this repository) sends:

| Item | Value |
|---|---|
| Message | `RC_CHANNELS_OVERRIDE` (id 70), MAVLink v2 |
| Transport | UDP; robocontrol binds `0.0.0.0:14550`, sender uses `udpout:<pi>:14550` |
| Rate | 64 Hz (`RC_SEND_INTERVAL = 0.015625` s) |
| Source | system 255, component `MAV_COMP_ID_MISSIONPLANNER` |
| `target_system` / `target_component` | `0` / `0` — robocontrol ignores both |
| Steering | `chan1_raw`, 1000–2000 µs, centre 1500 |
| Throttle | `chan3_raw`, 1000–2000 µs, centre 1500 (reverse / forward) |
| Unused channels | `chan2`, `chan4..chan8` sent as `0` |
| Other traffic | `HEARTBEAT` at 1 Hz, ignored |
| Stick shaping | 8 % deadzone and 0.5 expo, applied in the basestation |
| Sender failsafe | neutral (`1500/1500`) after 0.5 s without stick input, and while disarmed/ESTOP |

Consequences worth knowing:

* robocontrol applies **no deadband and no expo** — they are already in the
  base station.
* It requires no arming handshake. Safety lives in the GCS (arm/disarm/ESTOP)
  plus the local watchdog described below.
* Only channels named in `config.toml` are driven, so the `0`s on the unused
  channels are ignored.
* One MAVLink frame per datagram is expected (pymavlink `udpout` behaviour); the
  receiver parses the first frame of a datagram and ignores any tail.

---

## WFB-NG

The link is a plain UDP tunnel: robocontrol has no WFB-NG-specific code or
configuration, it just listens on `0.0.0.0:14550`. Nothing needs to be mirrored
or forwarded explicitly.

**The drone-side wfb-ng mavlink peer must deliver to robocontrol.** Upstream
wfb-ng's `master.cfg` ships `[drone_mavlink] peer = 'listen://0.0.0.0:14560'`,
which binds 14560 on the drone — nothing bridges 14560 to 14550, so received
control frames go nowhere and control is dead on an otherwise healthy link. The
rover's `/etc/wifibroadcast.cfg` must use the connect form instead:

```ini
[drone_mavlink]
peer = 'connect://127.0.0.1:14550'   # deliver to robocontrol's listener
```

The complete, corrected drone config (video, mavlink, tunnel, audio and every
peer section) is kept in the `wheeli-ng` repository at
`configs/wifibroadcast-drone.cfg`. For the full end-to-end link troubleshooting
guide — defect catalogue, checks, and corrected configs for both hosts — see
the `basetation` repository's `docs/troubleshooting.md`.

Packet loss and jitter are tolerated by design. The slew limit is per received
frame, so a dropped frame slows a sweep rather than skipping it, and the
PCA9685 keeps emitting the last pulse width between frames. The one hard
requirement is latency: 500 ms without an `RC_CHANNELS_OVERRIDE` trips the
failsafe, so the link's one-way delay plus loss-induced gaps must stay well
under that. Heartbeats cannot hold the output alive — only RC frames refresh the
watchdog.

---

## Safety behaviour

* **Startup neutral.** Every configured channel is driven to `neutral_us` once
  before the control loop starts, and the PCA9685 keeps emitting that pulse. This
  is the ESC's arming window.
* **Watchdog failsafe.** After the first RC frame, 500 ms without another one
  snaps every channel to its configured `neutral_us` in a single step — not
  slewed — and logs `no RC overrides for 500ms — outputs to neutral` once. The
  failsafe latches: it holds neutral until a real RC frame arrives, and control
  then resumes from neutral with no jump. Before the first RC frame the outputs
  are already neutral, so there is nothing to fail safe from.
* **Clean shutdown.** SIGINT (Ctrl+C), SIGTERM (`systemctl stop`) and SIGHUP
  stop the loop within about 50 ms; the I2C output is dropped, every channel is
  written to neutral, and `outputs neutral on shutdown` is logged. Error returns
  and panics take the same path. The chip stays **enabled** at neutral so the ESC
  sees a valid signal rather than silence.
* **No dedicated ESC disarm.** There is no low-pulse disarm sequence. On a hard
  disconnect the ESC's own watchdog/failsafe is the last resort; choose
  `neutral_us` (and external wiring) so that this is sufficient if your ESC needs
  a specific sequence.
* **SIGKILL, power loss and hard crashes cannot be handled.** The PCA9685 keeps
  emitting whatever pulse was last written; a crash that unwinds still reaches
  `Drop`, but `SIGKILL` and power loss do not.

Never enable `panic = "abort"`: `Output`'s `Drop` is what writes neutral on
panic.

---

## Testing

```bash
cargo test                                  # hardware-free, well under a second
cargo clippy --all-targets -- -D warnings
cargo fmt --check
```

The tests need no Pi, no I2C bus and no network: they cover the µs↔counts and
prescale math, the raw→calibrated mapping, slew and failsafe behaviour, the
MAVLink receive path, and validation of the shipped `config.toml` itself.

---

## Limitations

* Only `RC_CHANNELS_OVERRIDE` is handled. `RC_CHANNELS`, `RC_CHANNELS_RAW` and
  `SERVO_OUTPUT_RAW` are ignored — nothing sends them in this setup.
* Only the eight base channels are read; the extension channels `chan9..chan18`
  are ignored.
* Slew is per received frame, not time-based. That keeps the code pure and
  clock-free, but frame loss slows the response proportionally.
* No telemetry is sent back to the base station.
* No systemd package is shipped; an example unit lives in `scripts/systemd/`
  and is installed as described under [Deployment (systemd)](#deployment-systemd).
* `linux-embedded-hal` unconditionally depends on `serialport`, so that crate is
  compiled in even though only I2C is used.
