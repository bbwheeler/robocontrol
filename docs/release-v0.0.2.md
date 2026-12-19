# Release v0.0.2

Release plan for robocontrol v0.0.2, tagged `v0.0.2` on `main` after the release
PR merges. The previous release is tagged `review-build-0635a6c`.

- Repository: <https://git.wheeli.ca/brian/robocontrol>
- Release branch: `release-v0.0.2` (created from `main` at `cc2f2ea`)
- Cargo package version: `0.2.0` (`Cargo.toml`); the git tag is `v0.0.2`
- Target: Raspberry Pi 3B, `armv7-unknown-linux-gnueabihf`, Raspberry Pi OS
  bookworm (glibc ≥ 2.34)
- Credentials: `/home/brian/workspace/credentials.md` (also `../credentials.md`
  from the repository root)

---

## RELEASE-NOTES

### robocontrol v0.0.2

First tagged release since `review-build-0635a6c`. Includes the µs-based bridge
refactor, deployment unit, and review fixes.

**Highlights**

- **µs-based configuration and control (PR #6).** `config.toml` and the control
  path now use calibrated microseconds (`min_us`, `neutral_us`, `max_us`,
  `max_step_us`) instead of raw counts. Raw `RC_CHANNELS_OVERRIDE` values
  (1000–2000, centre 1500) map linearly onto each channel's calibration;
  `0` and `65535` map to neutral, and out-of-range values are clamped and warned
  once per excursion. The PCA9685 prescale is derived from the configured PWM
  frequency (shipped 50 Hz → prescale 121).
- **Safety behaviour.** Startup writes each configured channel's `neutral_us`
  once. The 500 ms RC watchdog snaps all channels to neutral in one step and
  latches until the next RC frame. SIGINT, SIGTERM and SIGHUP exit cleanly and
  `Output::drop` writes neutral while leaving the PCA9685 enabled. There is no
  dedicated low-pulse disarm sequence.
- **Systemd unit and WFB-NG correction (PR #7).** Added
  `scripts/systemd/robocontrol.service` (`WorkingDirectory=/etc/robocontrol`,
  `User=pi`, `SupplementaryGroups=i2c`, `Restart=on-failure`, SIGTERM-friendly
  defaults) with an inline test guarding the required directives. Corrected the
  WFB-NG guidance: the drone-side `[drone_mavlink]` peer must be
  `connect://127.0.0.1:14550`, not the upstream
  `listen://0.0.0.0:14560` default. Documented deployment and the
  `wheeli-ng` deployment verification script.
- **Build and test hardening.** `.cargo/config.toml` maps only
  `armv7-unknown-linux-gnueabihf` to the cross linker so host checks keep using
  the host toolchain; hardware-free tests cover the timing math, calibration,
  slew, failsafe, MAVLink receive path and the shipped configuration. README,
  DESIGN and AGENTS documentation updated.

**Review fixes**

- Tightened the systemd unit test and fixed an F3 plan document typo (`2b1aa78`).
- Documented the `wheeli-ng` `scripts/verify-deployment.sh --profile drone`
  check after deployment (`69adba3`).

**Version note**

`Cargo.toml` reports package version `0.2.0`, while this release's git tag is
`v0.0.2`. The tag is the release identifier; the `Cargo.toml` version is
intentionally unchanged for this release.

**Artifacts**

- `robocontrol-v0.0.2-linux-armv7.tar.gz` — cross-compiled ARMv7 binary,
  shipped `config.toml`, `robocontrol.service` and `INSTALL.md`.
- `robocontrol-v0.0.2-linux-armv7.tar.gz.sha256` — SHA-256 checksum.

**Upgrade / compatibility**

- Cross-built binaries require glibc ≥ 2.34; use Raspberry Pi OS bookworm or
  newer, or build natively on bullseye.
- `config.toml` is µs-based and rejects unknown keys; update any pre-refactor
  count-based configuration.
- The binary accepts no CLI options; `config.toml` is resolved relative to the
  working directory (`/etc/robocontrol` under the example unit).

---

## Implementation steps

Execute these steps from the repository root on branch `release-v0.0.2`. Do not
push until step 7.

### 1. Pre-flight verification

Confirm the branch is based on the latest `origin/main` and run the host-side
checks. Record the exact command output (commit hash and pass/fail results) in
the release PR or release checklist.

```bash
git fetch origin
git switch release-v0.0.2
git merge-base --is-ancestor origin/main HEAD && echo "up to date with origin/main"
git log --oneline origin/main..HEAD

cargo fmt --check
cargo clippy --all-targets -- -D warnings
cargo test
```

All three Cargo commands must exit 0. If `origin/main` has advanced, rebase or
merge it into `release-v0.0.2` before continuing.

### 2. Cross-compile

Install the ARMv7 target and cross toolchain if missing, then build the release
binary. `git` must be on `PATH` for the `mavlink` build script.

```bash
rustup target add armv7-unknown-linux-gnueabihf
# Only if missing:
# sudo apt install -y gcc-arm-linux-gnueabihf libc6-dev-armhf-cross git

cargo build --release --target armv7-unknown-linux-gnueabihf

BIN=target/armv7-unknown-linux-gnueabihf/release/robocontrol
test -x "$BIN"
file "$BIN"
```

Expected `file` output includes `ELF 32-bit LSB pie executable, ARM, EABI5`.
Record the binary path `target/armv7-unknown-linux-gnueabihf/release/robocontrol`.
The binary requires glibc ≥ 2.34 (bookworm is fine; bullseye must build
natively).

### 3. Assemble release artifacts

Build the tarball in a git-ignored location (`target/dist/`, never committed)
and compute its SHA-256. **The tarball is built into `target/` and attached to
the Forgejo release; it is NOT committed to the repository.** `INSTALL.md` at
the repository root IS committed (step 4).

Run the final `install`/`tar`/`sha256sum` commands below after step 4 creates
`INSTALL.md`, or re-run them at the end of step 4.

```bash
VERSION=v0.0.2
STAGE=target/dist/robocontrol-${VERSION}-linux-armv7
TARBALL=target/dist/robocontrol-${VERSION}-linux-armv7.tar.gz

rm -rf "$STAGE" "$TARBALL" "${TARBALL}.sha256"
mkdir -p "$STAGE"
install -m755 target/armv7-unknown-linux-gnueabihf/release/robocontrol "$STAGE/robocontrol"
install -m644 config.toml "$STAGE/config.toml"
install -m644 scripts/systemd/robocontrol.service "$STAGE/robocontrol.service"
install -m644 INSTALL.md "$STAGE/INSTALL.md"

tar -C target/dist -czf "$TARBALL" "robocontrol-${VERSION}-linux-armv7"
# Checksum against the bare file name, so end users can verify the attached
# .sha256 with `sha256sum -c` from whatever directory they downloaded it to.
(cd target/dist && sha256sum "robocontrol-${VERSION}-linux-armv7.tar.gz") | tee "${TARBALL}.sha256"

tar -tzf "$TARBALL"
git status --short   # target/dist must not appear; tarball is ignored
```

Record the SHA-256 value from `${TARBALL}.sha256` for step 8.

### 4. Write INSTALL.md

Create `INSTALL.md` at the repository root (committed, shipped next to the code
and copied into the tarball) with complete end-user install instructions for a
Raspberry Pi 3B running Raspberry Pi OS bookworm. Keep it consistent with
`README.md` and `scripts/systemd/robocontrol.service`. It must cover:

- Copying the tarball to the Pi and verifying it:
  ```bash
  scp robocontrol-v0.0.2-linux-armv7.tar.gz robocontrol-v0.0.2-linux-armv7.tar.gz.sha256 pi@raspberrypi:~/
  ssh pi@raspberrypi
  cd ~
  sha256sum -c robocontrol-v0.0.2-linux-armv7.tar.gz.sha256
  tar -xzf robocontrol-v0.0.2-linux-armv7.tar.gz
  cd robocontrol-v0.0.2-linux-armv7
  ```
- Prerequisites on bookworm: enable I2C (`sudo raspi-config` → Interface
  Options → I2C → Enable), install `i2c-tools` if desired, and confirm the
  PCA9685 with `i2cdetect -y 1` (expected `0x40` by default). Mention wiring
  power safety briefly (external BEC/servo rail, never Pi 3.3 V/5 V).
- File installation:
  ```bash
  sudo install -Dm755 robocontrol /usr/local/bin/robocontrol
  sudo install -Dm644 config.toml /etc/robocontrol/config.toml
  sudo install -Dm644 robocontrol.service /etc/systemd/system/robocontrol.service
  ```
  Note that the unit pins `WorkingDirectory=/etc/robocontrol` because the binary
  resolves `config.toml` relative to the working directory and takes no CLI
  options.
- Group membership and service user: the example unit runs as `User=pi` with
  `SupplementaryGroups=i2c`; ensure `pi` (or the adjusted `User=`) can access
  `/dev/i2c-1`, e.g. `sudo usermod -aG i2c pi` (log out/in), and mention
  adjusting `User=` if using a different account.
- Enable and start:
  ```bash
  sudo systemctl daemon-reload
  sudo systemctl enable --now robocontrol.service
  systemctl status robocontrol.service
  ```
- Logs: `journalctl -u robocontrol.service -f` (the unit sets
  `Environment=RUST_LOG=info`); mention the "No RC overrides received in 2s"
  warning and checking the basestation/WFB-NG link.
- WFB-NG peer requirement: drone-side `[drone_mavlink]` peer must be
  `connect://127.0.0.1:14550` (point to README's WFB-NG section).
- Safe stop: `sudo systemctl stop robocontrol.service`. SIGTERM exits cleanly;
  `Output::drop` writes neutral and logs `outputs neutral on shutdown`, leaving
  the PCA9685 enabled at neutral.
- Safety note on ESC arming: startup writes each channel's `neutral_us` once so
  the PCA9685 holds neutral — that write is the ESC's arming window. There is no
  separate arming routine and **no dedicated low-pulse disarm sequence**. A
  clean exit leaves the chip enabled at neutral; a hard disconnect (power loss,
  SIGKILL, crash without unwind) relies on the ESC's own failsafe. Never add
  `panic = "abort"`, and keep the unit's default SIGTERM/`KillMode` so shutdown
  reaches `Drop`.
- Optional post-deploy check: run `wheeli-ng`'s
  `scripts/verify-deployment.sh --profile drone` as noted in README.

Commit `INSTALL.md` and refresh the tarball from step 3 so it contains the
committed file:

```bash
git add INSTALL.md
git commit -m "docs: add v0.0.2 installation instructions"
# Re-run the STAGE/TARBALL install, tar and sha256sum commands from step 3.
```

### 5. Write release notes content

The `RELEASE-NOTES` section above is the release notes for this version. Verify
it still matches the commit range and update it if anything changed:

```bash
git log --oneline review-build-0635a6c..HEAD
git diff --stat review-build-0635a6c..HEAD
```

Keep the explicit note that `Cargo.toml` version `0.2.0` differs from tag
`v0.0.2`. Commit the release plan (and any release-note edits) on
`release-v0.0.2`:

```bash
git add docs/release-v0.0.2.md
git commit -m "docs: add v0.0.2 release plan"
```

### 6. Tagging

Do **not** create or push the tag from the local clone before the PR merges.
The tag `v0.0.2` is created on `main` after the release PR is merged, as part of
creating the Forgejo release (step 8); the Forgejo release form creates the tag
at the selected `main` commit. If the Forgejo release UI does not create it
automatically, tag the merge commit on `main` only after merge:

```bash
# Only after the PR is merged, and only if the Forgejo release did not create
# the tag automatically:
git fetch origin
git tag v0.0.2 origin/main
git push origin v0.0.2
```

Verify the tag after step 8:

```bash
git fetch --tags origin
git ls-remote --tags origin v0.0.2
```

### 7. PR

Push the release branch and open a pull request to `main` on
<https://git.wheeli.ca/brian/robocontrol> titled **"Release v0.0.2"**, using the
`RELEASE-NOTES` section above as the description. Use the Forgejo web UI or the
Forgejo MCP; authenticate with the credentials in
`/home/brian/workspace/credentials.md` if needed.

```bash
git push -u origin release-v0.0.2
```

PR compare URL:
<https://git.wheeli.ca/brian/robocontrol/compare/main...release-v0.0.2>

Confirm the PR includes `docs/release-v0.0.2.md` and `INSTALL.md`, and does not
include `target/dist/` or any tarball. Merge only after review and after the
step 1 checks pass.

### 8. Forgejo release

After the PR is merged to `main`, create the release on
<https://git.wheeli.ca/brian/robocontrol/releases/new> (or via the Forgejo MCP)
with:

- Tag: `v0.0.2` (created from `main`; see step 6)
- Target: `main`
- Title: `v0.0.2`
- Description: the `RELEASE-NOTES` section above
- Attachments:
  - `target/dist/robocontrol-v0.0.2-linux-armv7.tar.gz`
  - `target/dist/robocontrol-v0.0.2-linux-armv7.tar.gz.sha256`

Publish the release, then verify the tag and assets:

```bash
git fetch --tags origin
git ls-remote --tags origin v0.0.2
sha256sum target/dist/robocontrol-v0.0.2-linux-armv7.tar.gz
# Compare with the release page and the attached .sha256 file.
```

The release page must show the tarball, its checksum, and the release notes.
The tarball remains an attached release asset only; it is never committed to the
repository.
