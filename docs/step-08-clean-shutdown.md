# Step 8 — Clean shutdown

Scope: DESIGN.md §4 Step 8. Branch `review/simplify-robocontrol`. Files changed:
`src/main.rs`, `Cargo.toml`, `Cargo.lock`, `README.md`, `DESIGN.md`, plus this file.

## What changed

`main` now returns `std::process::ExitCode` and delegates to `run() -> Result<()>`.
A SIGINT/SIGTERM handler built with the `ctrlc` crate sets an `AtomicBool`; the
receive loop checks it through `stop_requested()` and exits when it is set.

```rust
fn main() -> ExitCode {
    env_logger::init();
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => { log::error!("{e:#}"); ExitCode::FAILURE }
    }
}
```

`Output` lives in `run()`, so it drops before `main` reports the error. `Drop`
already writes the precomputed neutral counts to every channel and logs
`outputs neutral on shutdown`; Step 8 adds no second neutral write.

The loop's 50 ms socket read timeout bounds shutdown latency: the handler returns
immediately, the blocked `recv_from` wakes with `WouldBlock`, and the next loop
condition sees the flag. No hardware is touched on the way out beyond the normal
`Drop` write.

## Dependency

`ctrlc` was added. Its feature list is empty by default, and `SIGTERM` handling is
behind the `termination` feature. The plan wrote `ctrlc = "3"`; used verbatim,
that would catch Ctrl+C but not `systemctl stop`, which is the failure this step
exists to fix. `Cargo.toml` therefore carries:

```toml
ctrlc = { version = "3", features = ["termination"] }
```

`termination` also covers `SIGHUP`. DESIGN.md §3.2 and Step 8 are corrected so
Step 9 does not regress this. The lock pulled in `nix 0.32`, `dispatch2`,
`objc2*` and `block2` (macOS-only) and bumped `libc` to 0.2.191. Step 9 prunes
what it can.

`Cargo.toml` gained a comment: never add `panic = "abort"` to a profile. Abort
skips `Drop`, so the chip would keep the last pulse. The repository sets no
profile at all; verified with `grep -rn panic --include='*.toml'` (no matches).

## Exit paths

| Path | `Output::drop` runs? | Exit |
|---|---|---|
| SIGINT / SIGTERM / SIGHUP | yes, normal return from `run` | `SUCCESS` |
| `?` error (config, bind, I2C, write) | yes, `run`'s locals drop while returning `Err` | `FAILURE` |
| panic | yes, default unwinding drops `run`'s locals | `FAILURE` (101) |
| SIGKILL | no | immediate |

The error path logs the anyhow chain with `{e:#}` after the neutral write has
happened. Watchdog and failsafe logic is unchanged: those still write through
`Output::write` and latch as before.

## Test

`src/main.rs` gains one pure test. `stop_requested` is the only new logic that
does not need a socket or I2C:

```rust
#[test]
fn stop_is_only_requested_after_the_flag_is_set() {
    let stop = AtomicBool::new(false);
    assert!(!stop_requested(&stop));
    stop.store(true, Ordering::Relaxed);
    assert!(stop_requested(&stop));
}
```

Written first; it failed on the missing function, then passed after the
implementation.

Installing a real handler in the test process is process-global and permanent,
and a raised signal would race the test harness, so the handler wiring itself is
verified on the bench (DESIGN.md Step 12): Ctrl+C at half throttle, expect
`shutdown requested` then `outputs neutral on shutdown`, and the servo/ESC back
at 1500 µs.

## Verification

```
cargo fmt --check                              # clean
cargo test                                     # 57 passed; 0 failed
cargo clippy --all-targets -- -D warnings      # Finished, no warnings
grep -rn panic --include='*.toml' .            # no profile setting
```

Test count 56 → 57.

## Left for later steps

* Bench measurement of shutdown latency and neutral pulse: Step 12.
* README still has stale count-based and slewed-failsafe prose: Step 11. Only
  the SIGKILL line was added here, as the plan requires.
* Dependency pruning (`ctrlc`'s transitive macOS crates, `libc`): Step 9.
