# Step 1 — Failsafe verification log

Scope: DESIGN.md §4 Step 1 (issues P1, P2). Branch `review/simplify-robocontrol`,
commit `2043d2c`. Files changed: `src/pwm.rs`, `src/main.rs`.

## What was broken

`send_neutral` (watchdog path) did two wrong things:

1. It called `pwm::slew(prev.value, neutral, max_step)` and then set the
   `failsafe` latch. The latch stops further writes, so the output froze one
   `max_step` short of neutral (P1).
2. It built a fresh `Vec` from `&active_outputs`. The software state kept the
   pre-failsafe values, so a later frame slewed from a stale position (P2).

## Fix

* `pwm::snap_to_neutral(&mut [AbsoluteControlOutput])` — pure: every output's
  `value` becomes its own `neutral` in one step.
* `AbsoluteControlOutput` gained a `neutral: u16` field (copied from the
  configured channel at construction), so the failsafe needs no config lookup
  and no `expect`.
* `send_neutral(&mut pwm_dev, &app, &mut [AbsoluteControlOutput])` mutates the
  live output state via `snap_to_neutral`, then calls `apply_all`. One write
  pass, no allocation, state and hardware agree.
* The one-shot latch and the single `warn!` on timeout are unchanged.

## Tests (written first)

| Test | Property |
|---|---|
| `snap_to_neutral_reaches_neutral_in_one_step` | full-deflection values land exactly on each channel's neutral |
| `snap_to_neutral_is_idempotent_and_preserves_channel_mapping` | second call is a no-op; `pwm_channel`/`channel` untouched |
| `control_resumes_from_neutral_after_failsafe` | slew after failsafe starts at neutral (`400 -> 410` at step 10) |

Red-green check: re-implementing `snap_to_neutral` as
`value = slew(value, neutral, 10)` makes all three tests fail
(`29 passed; 3 failed`); restoring the fix returns `32 passed; 0 failed`.

## Verification commands

```
cargo test                                   # 32 passed; 0 failed
cargo clippy --all-targets -- -D warnings -A dead_code -A private_interfaces
                                             # Finished, no warnings
```

The two allowances cover lints that already fail at the branch base and are
deleted by later steps: `clamp_to_channel` (Step 4), `Controls` /
`controls` / `mavlink_to_index` (Step 3). `cargo clippy --all-targets -- -D
warnings` on the unmodified base commit reports exactly the same five
diagnostics, so this step introduces no new lints. New code is `rustfmt`-clean;
the repository as a whole is not formatted and was left alone.

No hardware was touched: the failsafe decision is now a pure function tested on
the host. Bench confirmation (outputs at 1500 µs within ~600 ms of link loss)
remains Step 12.
