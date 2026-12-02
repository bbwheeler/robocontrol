# DESIGN.md — Verification Log

Reviewed DESIGN.md (commit `4180a03`, branch `review/simplify-robocontrol`) against the
source tree and the actual upstream crate sources (fetched from crates.io). This log
records what was checked and the edits applied to DESIGN.md. **No source files were
changed; DESIGN.md was the only file edited.**

## Crate API claims (fetched and read from crates.io)

| Claim | Source | Verdict |
|---|---|---|
| `pwm-pca9685::Channel: TryFrom<u8>`, `Error = ()` | `pwm-pca9685-1.0.0/src/types.rs:94-108` (`impl_try_from_for_channel!(u8)`, `type Error = ()`) | **Correct** (also `TryFrom<u16>`, `TryFrom<usize>`) |
| mavlink 0.17 features `common`, `std` exist | `mavlink-0.17.1/Cargo.toml [features]` | **Correct** |
| `mavlink::write_v2_msg(w, header, data)` signature | `mavlink-core-0.17.1/src/lib.rs:2053` | **Correct** |
| `MavHeader { system_id, component_id, sequence }` | `mavlink-core-0.17.1/src/lib.rs:243` | **Correct** |
| `RC_CHANNELS_OVERRIDE` (id 70) → `MavMessage::RC_CHANNELS_OVERRIDE(RC_CHANNELS_OVERRIDE_DATA { target_system, target_component, chan1_raw..chan18_raw })` | `mavlink-0.17.1/mavlink/message_definitions/v1.0/common.xml:5846` | **Correct** |
| mavlink 0.17 MSRV = 1.80 | `mavlink-0.17.1/Cargo.toml:14` (`rust-version = "1.80.0"`) | **Correct** |
| mavlink build script needs `git`, ignores a non-zero submodule exit, no network | `mavlink-0.17.1/build/main.rs:20-29` — uses `.status()` + `if let Err`, which matches only a **spawn** error, not a non-zero exit code | **Correct (behaviorally)** — verified empirically below |

### Empirical build-script test
Copied `mavlink-0.17.1` into a **non-git** directory (exactly the cargo registry-cache
situation, where `git submodule update --init` exits 128) and ran
`cargo build --no-default-features --features common,std` — **build succeeded**. So the
script does proceed past a non-zero git exit; the "ignores a non-zero exit" wording is
accurate in effect. (It is not that the script reads the exit code and ignores it — it
never inspects the code at all; `.status()` only errors when git cannot be spawned.)

## Toolchain / environment claims (§6)

| Claim in §6 | Reality (verified) | Verdict |
|---|---|---|
| "no Rust toolchain … `rustc`/`cargo`/`rustup` absent" | `rustup` present at `/usr/local/cargo/bin/`; **no default toolchain configured** — `rustup default stable` fetched rustc/cargo 1.100.1 (≥ 1.80). Host `cargo build`/`test`/`clippy` run after that. | **False as written** — corrected |
| "no cross linker … `arm-linux-gnueabihf-gcc` not found" | `which arm-linux-gnueabihf-gcc` → not found | **Correct** |
| "`~/.cargo/registry` empty" | empty at writing (deps not vendored → first build fetches from crates.io) | **Correct** |

## Math claims

| Claim | Recomputed | Verdict |
|---|---|---|
| prescale 121 → 50.03 Hz, period 19 988 µs, counts 205/307/410 | `period_us(121)=4096*122/25=19988`; µs/count = 19988.48/4096 = 4.87988; 205→1000.4, 307→**1498.1**, 410→**2000.8** | period/counts **correct**; the prose µs values **1498.4 / 2000.6 were wrong** → corrected to 1498.1 / 2000.8, max error ≈ **1.9 µs** (at neutral), not 1.6 |
| prescale_for_hz(50)=121, (400)=14, (24)=253 | recomputed | **Correct** |
| P1 "throttle at 2000 stays at 1990 forever (`max_step = 10`)" | `value`/`max_step` are in **counts**, not µs; full throttle = `max` counts | imprecise → corrected to counts |

## Test-deletion accounting (Steps 4 & 5)

`src/pwm.rs` has 29 tests: 7 `slew_*`, 3 `clamp_*`, 4 `guard_*`, 10 `scaled_*`/`asymmetric_*`,
5 `raw_*`.

- **Step 4 item 1** deletes `clamp_to_channel` + its 3 `clamp_*` tests. Deleting the
  `i32::MAX` branch also breaks `scaled_neutral_magic_returns_neutral` (pwm.rs:398); the
  cleanest path is to **leave the branch** and delete it in Step 5.
- **Step 5 item 4** then deletes `scaled_to_pwm`, `mavlink_raw_to_pwm`, `guard_pwm_value`,
  the `LogCapture` harness, and the remaining **19** tests (4 `guard_*`, 10 `scaled_*`/
  `asymmetric_*`, 5 `raw_*`). Kept: `slew` + 7 tests.

## Config call sites (Step 3)

- `channel_count()` is called at `config.rs:203` (startup log line) — removing it needs
  that call site updated. `channel_bounds()` is used at `main.rs:253` (in `apply_all`).
  DESIGN mentioned updating `main.rs` but not the `config.rs:203` site → corrected.

## Step 2 / Step 4 header tension

Step 2 item 4 adds an `info!` naming `system_id` (needs the `MavHeader`), but Step 4 item 4
collapses the receive path to `Option<[u16; 8]>` (no header). Resolved by keeping
`recv_frame` returning `Option<(MavHeader, [u16; 8])>` while `parse_rc_override` stays a
pure, header-free `Option<[u16; 8]>` (so the Step 10 round-trip test still calls
`parse_rc_override(&buf[..n])`).

## Edits applied to DESIGN.md

1. §2.1 P1 — phrase the latch example in counts, not µs.
2. §2.3 B4 — README names no library; drop the unsupported "crossterm" claim.
3. §3.2 — tighten the build-script wording (only a spawn error fails it).
4. §3.4 — fix 1498.4/2000.6 → 1498.1/2000.8 µs, error ≤ 1.9 µs (0.13%).
5. §3 Step 2 item 4 / Step 4 item 4 — reconcile the `system_id`/header tension.
6. §4 Step 3 item 5 — note the `config.rs:203` `channel_count()` call site.
7. §4 Step 4 item 1 — deleting the `i32::MAX` branch also needs `scaled_neutral_magic_returns_neutral`; recommend deferring to Step 5.
8. §4 Step 5 item 4 — enumerate the 19 tests to delete (10 `scaled_*`/`asymmetric_*`, 5 `raw_*`, 4 `guard_*`); clamp trio already gone in Step 4.
9. §6 — rewrite the environment note to match the verified toolchain state.
