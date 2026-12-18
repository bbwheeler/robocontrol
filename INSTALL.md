# RoboControl v0.0.2 Installation

Install RoboControl on a Raspberry Pi 3B running Raspberry Pi OS bookworm. The
release tarball `robocontrol-v0.0.2-linux-armv7.tar.gz` contains:

| File | Purpose |
|---|---|
| `robocontrol` | Cross-compiled ARMv7 binary |
| `config.toml` | Shipped µs-based configuration (ch0 steering, ch1 throttle) |
| `robocontrol.service` | Example systemd unit |
| `INSTALL.md` | This file |

The binary requires glibc ≥ 2.34. Bookworm ships glibc 2.36, so it runs there.
Bullseye ships glibc 2.31 and fails at startup with
`version 'GLIBC_2.34' not found`; build natively on bullseye instead (see
`README.md`).

The repository is at <https://git.wheeli.ca/brian/robocontrol>. The service
user needs access to `/dev/i2c-1`, and the PCA9685 defaults to address `0x40`
on I2C bus 1.

## 1. Copy the release to the Pi

From the machine that downloaded the release assets:

```bash
scp robocontrol-v0.0.2-linux-armv7.tar.gz \
    robocontrol-v0.0.2-linux-armv7.tar.gz.sha256 \
    pi@raspberrypi:~/
```

The checksum file holds the bare tarball filename, so verify from the target
directory:

```bash
ssh pi@raspberrypi
cd ~
sha256sum -c robocontrol-v0.0.2-linux-armv7.tar.gz.sha256
tar -xzf robocontrol-v0.0.2-linux-armv7.tar.gz
cd robocontrol-v0.0.2-linux-armv7
```

`sha256sum -c` must print
`robocontrol-v0.0.2-linux-armv7.tar.gz: OK`. Stop and re-download the assets if
it does not.

## 2. Prepare the Pi

### Enable I2C

```bash
sudo raspi-config
# Interface Options → I2C → Enable
```

### Confirm the PCA9685 is visible

```bash
sudo apt install -y i2c-tools
i2cdetect -y 1
```

The grid must show `0x40` for the default address (or the address set with
`i2c.address` in `config.toml`).

### Check the wiring

Connect the PCA9685 logic side to the Pi's 3.3 V, GND and I2C pins (SDA pin 3,
SCL pin 5), and power the servo/ESC rail from the PCA9685's external V+ terminal
fed by a BEC or the ESC's built-in BEC. Never power servos or the ESC from the
Pi's 3.3 V or 5 V pins.

See the wiring diagram in `README.md` for the complete pinout.

## 3. Install the files

Run these from inside the extracted `robocontrol-v0.0.2-linux-armv7` directory:

```bash
sudo install -Dm755 robocontrol /usr/local/bin/robocontrol
sudo install -Dm644 config.toml /etc/robocontrol/config.toml
sudo install -Dm644 robocontrol.service /etc/systemd/system/robocontrol.service
```

`robocontrol` resolves `config.toml` relative to its working directory and
accepts no command-line options. The unit pins `WorkingDirectory=/etc/robocontrol`
to match the config install path above. If you move `config.toml`, update
`WorkingDirectory=` in the unit to the same directory.

The shipped `config.toml` is µs-based and rejects unknown keys. A misspelled or
missing key aborts startup with an error naming the field, value, and entry
index.

## 4. Service user and groups

The example unit runs as `User=pi` with `SupplementaryGroups=i2c`. To let `pi`
open `/dev/i2c-1` outside systemd as well, run:

```bash
sudo usermod -aG i2c pi
# Log out and back in for the group change to take effect.
```

If your rover runs under a different account, edit `User=` in
`/etc/systemd/system/robocontrol.service` and add that account to the `i2c`
group. The unit's `SupplementaryGroups=i2c` grants the service access to
`/dev/i2c-1` regardless of the login session.

## 5. Enable and start the service

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now robocontrol.service
systemctl status robocontrol.service
```

Expected status is `active (running)`. If the service restarts, check the logs
before changing anything else.

## 6. Logs

```bash
journalctl -u robocontrol.service -f
```

The unit sets `Environment=RUST_LOG=info`. At `info` level a healthy start logs
the loaded config, the MAVLink listener, the PCA9685 prescale, and
`RC_CHANNELS_OVERRIDE received — driving outputs` once frames arrive.
`RUST_LOG=debug` logs every frame and every ignored message.

Without `RUST_LOG`, the binary prints errors only. Override it for a manual run
or by editing the unit's `Environment=` line:

```bash
RUST_LOG=debug ./robocontrol
```

If no RC frame has arrived two seconds after start, the log shows
`No RC overrides received in 2s — check basestation/WFB link`. Check that the
basestation is sending `RC_CHANNELS_OVERRIDE` and that the WFB-NG link is
running.

## 7. WFB-NG peer

The drone-side WFB-NG `[drone_mavlink]` peer must deliver frames to robocontrol's
UDP listener on port 14550. Set this in the drone's
`/etc/wifibroadcast.cfg`:

```ini
[drone_mavlink]
peer = 'connect://127.0.0.1:14550'
```

The upstream default `listen://0.0.0.0:14560` binds a different port and leaves
robocontrol without control input. See the WFB-NG section of `README.md` for the
full corrected config and troubleshooting notes.

## 8. Stopping safely

```bash
sudo systemctl stop robocontrol.service
```

SIGTERM exits cleanly within about 50 ms: the control loop stops, `Output::drop`
writes every channel to neutral, and the log shows `outputs neutral on shutdown`.
The PCA9685 stays enabled at neutral, so the ESC keeps seeing a valid neutral
signal.

Do not use `kill -9` / SIGKILL and do not change the unit's `KillMode` or
`KillSignal` away from the defaults. SIGKILL, user-space crashes that skip
unwinding, and power loss never reach `Drop`, so the PCA9685 keeps emitting the
last pulse written and shutdown safety falls to the ESC's own failsafe.

Never add `panic = "abort"` to a Cargo profile: it skips `Drop` and leaves the
last pulse on the chip.

## Safety notes

* **ESC arming window:** at startup, robocontrol writes each configured
  channel's `neutral_us` once and the PCA9685 holds that pulse. That write is the
  ESC's arming window.
* **No disarm routine:** there is no separate arming routine and no dedicated
  low-pulse disarm sequence. A clean exit leaves the PCA9685 enabled at neutral.
* **Watchdog failsafe:** after the first RC frame, 500 ms without another
  `RC_CHANNELS_OVERRIDE` snaps every channel to its configured `neutral_us` in
  one step (not slewed) and latches until the next real RC frame. Heartbeats and
  other traffic do not refresh the watchdog. Before the first RC frame the
  outputs are already neutral.
* **Hard disconnect:** power loss, SIGKILL, or a crash without unwinding leaves
  the last pulse on the chip; the ESC's own failsafe is the final backstop.

## Post-deployment check

After the service is running, run `wheeli-ng`'s deployment verification:

```bash
scripts/verify-deployment.sh --profile drone
```

This checks the WFB-NG streams, listeners, config drift, channel, and keys before
flight. The details live in the `wheeli-ng` repository and the `README.md`
deployment section.
