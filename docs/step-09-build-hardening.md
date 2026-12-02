# Step 9 — Build and cross-compile hardening

Scope: DESIGN.md §4 Step 9 (issues B1–B3), applying §3.2 and §3.3. Branch
`review/simplify-robocontrol`. Files changed: `Cargo.toml`, `Cargo.lock`,
`.cargo/config.toml`, `src/config.rs` (one guard test), `DESIGN.md`, this file.

## What changed

### `.cargo/config.toml` (B1)

The old file mapped **both** targets to `arm-linux-gnueabihf-gcc`:

```toml
[target.aarch64-unknown-linux-gnu]
linker = "arm-linux-gnueabihf-gcc"     # wrong architecture
```

A 64-bit build would silently link 32-bit objects. Per §3.3 the aarch64 stanza
is deleted; the Pi 3B on Raspbian runs `armv7-unknown-linux-gnueabihf`, which is
the only target kept. No `[build] target` is set, so `cargo test` and
`cargo clippy` still use the host toolchain.

### `Cargo.toml` dependency features (B2, B3)

| Dependency | Before | After |
|---|---|---|
| `config` | `0.15.22` (defaults: toml, json, yaml, ini, ron, json5, convert-case, async) | `default-features = false, features = ["toml"]` |
| `linux-embedded-hal` | `0.4.1` (defaults: gpio_cdev, gpio_sysfs, i2c, spi) | `default-features = false, features = ["i2c"]` |
| `mavlink` | `0.17.1` (defaults: ardupilotmega, common, udp, tcp, direct-serial, serde, std, format-generated-code) | `default-features = false, features = ["std", "common"]` |

`anyhow`, `ctrlc` (with `termination`, Step 8), `env_logger`, `log`,
`pwm-pca9685` (`std`) and `serde` (`derive`) are unchanged.

The `config` trim is not in §3.2, which kept the default feature set. Only
`config.toml` is read, so the other six formats and `convert-case` are dead
weight. §3.2 was updated to match and a guard test was added (see below).

`version = "0.2.0"` comes from §3.2. `rust-version` does not follow it: the
design said `"1.80"` ("mavlink 0.17 requires it"), but the real floor is 1.85
because `config 0.15.22` and its `toml 1.x` dependencies declare it. Measured
with `cargo metadata`: the only packages above 1.80 are `config 0.15.22`,
`serde_spanned`, `toml`, `toml_datetime` and `toml_parser`, and all of them
declare 1.85. §3.2 is corrected.

### Resulting graph

```
cargo tree -e features -i mavlink
mavlink v0.17.1
├── mavlink feature "common"    ← robocontrol
└── mavlink feature "std"       ← robocontrol

cargo tree -e features -i linux-embedded-hal
linux-embedded-hal v0.4.1
├── linux-embedded-hal feature "i2c"     ← robocontrol
└── linux-embedded-hal feature "i2cdev"  ← feature "i2c"
```

`gpio-cdev`, `sysfs_gpio` and `spidev` are gone. `serialport` remains, as the
plan predicted: `linux-embedded-hal 0.4.1` declares it non-optional
(`[dependencies.serialport] version = "4.2.0"`, no `optional = true`), so no
feature combination removes it. It costs compile time and a little binary size
and cannot be avoided short of replacing the crate.

| Metric | Before | After |
|---|---|---|
| `Cargo.lock` packages | 147 | 95 |
| Crates dropped | — | 52, none added |
| Cross release binary (`armv7-unknown-linux-gnueabihf`) | 3 772 644 B | 2 615 592 B |

The 31 % smaller binary is mostly the `ardupilotmega` dialect no longer being
generated and linked, plus the format crates `config` used to pull in. Dropped
top-level crates include `serde_json`,
`yaml-rust2`, `ron`, `rust-ini`, `json5`, `serde-untagged`, `async-trait`,
`convert_case`, `gpio-cdev`, `sysfs_gpio` and `spidev`, plus their trees
(`pest`, `sha2`, `digest`, `hashbrown`, `encoding_rs`, …). Both figures were
measured in this environment; the "before" binary was built from a temporary
copy of the pristine `Cargo.toml`/`Cargo.lock`.

### `mavlink`'s build script (Step 9 item 4)

`git` is a hard prerequisite. Verified by building with the `git` directory
removed from `PATH`:

```
error: failed to run custom build command for `mavlink v0.17.1`
error: Git is not installed or could not be found.
```

With `git` present the script runs `git --version`, then
`git submodule update --init` in the crate directory. In the registry cache that
directory is not a git repository, git exits non-zero, and the script only
treats a failure to *spawn* it as fatal, so the build continues from the
vendored XML. No network is required. `cargo clean -p mavlink && cargo build`
reruns the script and succeeds.

## Cross-build verification

Environment: Debian 12 (bookworm) x86_64, rustc 1.100.1, `arm-linux-gnueabihf-gcc`
and `file` initially absent, passwordless apt available.

```bash
rustup target add armv7-unknown-linux-gnueabihf
sudo apt install gcc-arm-linux-gnueabihf libc6-dev-armhf-cross git
cargo build --release --target armv7-unknown-linux-gnueabihf
```

That build succeeds here. `file` is not installed in this image, so the artefact
was inspected with `readelf`:

```
$ readelf -h target/armv7-unknown-linux-gnueabihf/release/robocontrol
  Class:  ELF32
  Machine: ARM
  Type:   DYN (Position-Independent Executable file)
$ readelf -l … | grep interpreter
  [Requesting program interpreter: /lib/ld-linux-armhf.so.3]
$ readelf -A … | grep -E 'CPU_arch|VFP_args'
  Tag_CPU_arch: v7
  Tag_ABI_VFP_args: VFP registers
```

So: 32-bit ARM, ARMv7-A, hard-float, PIE — the §5 checklist's "32-bit ARM
hard-float" requirement, shown from the ELF header rather than from `file`,
which is not installed here.

Two toolchain facts that are not in the plan and matter for Step 11:

1. `gcc-arm-linux-gnueabihf` alone is **not** enough on Debian: linking fails
   with `cannot find Scrt1.o` / `cannot find crti.o`. `libc6-dev-armhf-cross`
   supplies the armhf startup objects.
2. glibc skew is concrete, not hypothetical. `readelf --version-info` on the
   artefact shows a highest requirement of **GLIBC_2.34** (full list: 2.4, 2.16,
   2.17, 2.18, 2.25, 2.28, 2.30, 2.32, 2.33, 2.34), from the bookworm cross
   toolchain's glibc 2.36. A Pi on Raspbian bookworm (glibc 2.36) runs it; a Pi
   on bullseye (glibc 2.31) fails at startup with
   `version 'GLIBC_2.34' not found`. Build on the Pi (`cargo build --release
   -j3`) or with a matching cross sysroot when targeting bullseye.

The binary was **not** executed: this host has no Pi, no qemu and no I2C bus.
`cargo test --target armv7-unknown-linux-gnueabihf` cannot run here for the same
reason. Bench behaviour remains Step 12.

## Host verification

```
cargo fmt --check                              # clean
cargo clippy --all-targets -- -D warnings      # clean
cargo test                                     # 58 passed; 0 failed
cargo build                                    # ok
cargo build --release                          # ok
grep -c '^name = ' Cargo.lock                  # 95
```

`config::load()` was exercised against the trimmed features, not just compiled:

```
$ RUST_LOG=info ./target/release/robocontrol
[INFO robocontrol::config] Config loaded: 2 active channels, I2C path=/dev/i2c-1, port=14550, 50 Hz
[INFO robocontrol] MAVLink listener on 0.0.0.0:14550
[ERROR robocontrol] init PCA9685 on /dev/i2c-1: Failed to open I2C bus '/dev/i2c-1': No such file or directory (os error 2)
```

## Guard test

`load()` resolves `config.toml` with `File::with_name("config")`, which infers
the format from the extension. Trimming `config` to TOML-only makes that
inference depend on the `toml` feature, so
`config::tests::config_file_is_discovered_by_name` loads the shipped file the
same way `load()` does and asserts it parses. `cargo test` runs with the crate
root as working directory, so the relative name resolves.

Red/green evidence, both runs made here:

* Without the `toml` feature the crate does not even compile
  (`no variant … named 'Toml' found for enum 'FileFormat'`), so the feature
  cannot be dropped by accident.
* With the feature enabled and the lookup pointed at `config-missing`, the test
  fails with `configuration file "config-missing" not found`; pointed back at
  `config` it passes. The assertion therefore exercises real discovery rather
  than passing vacuously.

Test count 57 → 58.

## Deviations from DESIGN.md

| Deviation | Reason |
|---|---|
| `config` trimmed to `default-features = false, features = ["toml"]` | §3.2 kept defaults; only TOML is used. Guard test added; §3.2 updated. |
| `rust-version = "1.85"` instead of `"1.80"` | `config 0.15.22` and `toml 1.x` declare 1.85; claiming 1.80 would be wrong. §3.2 updated. |
| `libc6-dev-armhf-cross` added to the host prerequisites | Without it the link fails on missing `Scrt1.o`/`crti.o`; §3.3 and Step 12 updated. |
| glibc floor recorded as 2.34 | Measured from the artefact instead of left as "2.xx"; §3.3 updated. |

Nothing was dropped from the plan's Step 9 list.

## For Step 11 (README cross-compile section)

Verified command block, Debian/Ubuntu host:

```bash
rustup target add armv7-unknown-linux-gnueabihf
sudo apt install gcc-arm-linux-gnueabihf libc6-dev-armhf-cross git
cargo build --release --target armv7-unknown-linux-gnueabihf
file target/armv7-unknown-linux-gnueabihf/release/robocontrol   # needs the `file` package
```

Caveats to carry into the README: the cross `git` is needed by mavlink's build
script; `libc6-dev-armhf-cross` supplies the ARM startup objects; the resulting
binary needs glibc ≥ 2.34, so bullseye targets must build on the Pi.
