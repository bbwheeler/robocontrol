# Step 2 — Only RC traffic keeps the output alive

Scope: DESIGN.md §4 Step 2 (issues P3, P4). Branch `review/simplify-robocontrol`.
Files changed: `src/main.rs` (+ `docs/step-02-rc-only-watchdog.md`).

## What was broken

The receive loop reset `last_message_time` and cleared the failsafe latch for
**any** parseable MAVLink message, before the message type was even inspected.
`gcs_gamepad.py` sends `HEARTBEAT` at 1 Hz alongside the 64 Hz RC stream, so
losing the RC stream (gamepad loop dies, WFB drop for the sticks path) still
kept the last stick position applied: a co-located heartbeat is enough to drive
the car away (P3).

Two further message arms, `RC_CHANNELS_RAW` (35) and `SERVO_OUTPUT_RAW` (36),
were also treated as RC sources. Nothing in the contract sends them (D3), so
they were attack surface plus three copies of the same `Vec` construction.

## Change

`main.rs` now has exactly one path from a datagram to the outputs:

```
UdpSocket::recv_from
  └─ recv_frame            -> Option<(MavHeader, [u16; 8])>
       └─ parse_mavlink    -> Option<(MavHeader, MavMessage)>   (one parse)
            └─ rc_channels -> Some([chan1..chan8]) only for RC_CHANNELS_OVERRIDE
```

* `recv_frame` replaces `recv_from`. It returns `None` for a read timeout, an
  unparseable datagram, an empty datagram, or any message that is not
  `RC_CHANNELS_OVERRIDE`. The header rides along solely so the one-time
  `info!` can name the sender's `system_id`.
* The `PARAM_VALUE | HEARTBEAT | STATUSTEXT` ignore arm, the `RC_CHANNELS_RAW`
  arm and the `SERVO_OUTPUT_RAW` arm are gone. The single catch-all in
  `rc_channels` logs `debug!("ignoring non-RC message")`.
* `last_message_time` is renamed `last_rc_time` and, together with
  `failsafe = false`, is updated only inside the `RC_CHANNELS_OVERRIDE` arm.
  Every non-RC datagram now falls into the `None` branch, which only ever
  reads the clock.
* One-time `info!` on the first accepted frame (`sys#`, `comp#`), and a
  one-time `warn!` if no RC frame has arrived 2 s after the loop starts.
* `RC_CHANNELS` (id 65) stays unhandled (D3), documented in Step 11.

The three per-message `Vec<u16>` allocations in the loop disappear as a side
effect (the `[u16; 8]` is built in `rc_channels`). The per-iteration
`set_read_timeout` call and the 4096-byte temporary buffer are still there;
both are Step 4 items.

## Deviations from DESIGN.md Step 2

1. **`rc_seen` gates the watchdog.** The failsafe only engages, and only logs,
   after the first RC frame. Before that the outputs are already at their
   startup neutral and there is no stick position to lose, so the 500 ms
   timeout would otherwise print a misleading "going neutral" line half a
   second after every start. Safety is unchanged: with no RC traffic the
   outputs never leave neutral.
2. **`WATCHDOG_MS: u64` became `WATCHDOG: Duration`.** The value is only used
   in a duration comparison and one log line (`WATCHDOG.as_millis()`), which is
   the shape Steps 6 and 10 prescribe.
3. **`parse_rc_override` carries `#[allow(dead_code)]`.** DESIGN wants it
   header-free *and* wants `recv_frame` to keep the header for logging, so a
   single parse in `recv_frame` goes through the message-level `rc_channels`
   and the byte-level `parse_rc_override` is used by the tests only. It becomes
   the receive path in Step 4, when the header is dropped.
4. **Dialect detail found while writing tests:** with the trimmed `common`
   dialect, `RC_CHANNELS_OVERRIDE_DATA` has only `chan1..chan8` plus the target
   ids. The sample test in DESIGN.md Step 10 sets `chan9_raw..chan18_raw` and
   will not compile as written; the tests here use `..Default::default()`.

## Tests

| Test | Property |
|---|---|
| `rc_override_round_trip_yields_base_channels` | encode → decode returns `[1600, 0, 1400, 0, 0, 0, 0, 0]` (the Step 10 round trip, early) |
| `heartbeat_is_not_rc_override` | a real `HEARTBEAT` frame decodes to `None` |
| `garbage_is_not_rc_override` | 8 zero bytes and zero bytes both decode to `None` |
| `recv_path_ignores_heartbeats_and_accepts_rc_override` | over a loopback UDP socket: a heartbeat yields `None` from `recv_frame`, an RC override yields `(sys#255, channels)` |

Red-green check: making the `rc_channels` catch-all return `Some([0; 8])`
(the old "any message keeps it alive" behaviour) fails exactly the two
heartbeat tests (`34 passed; 2 failed`); restoring the catch-all returns
`36 passed; 0 failed`.

## Verification

```
cargo test                                                    # 36 passed; 0 failed
cargo test -- --test-threads=1                                # 36 passed; 0 failed
cargo clippy --all-targets -- -D warnings -A dead_code -A private_interfaces
                                                              # Finished, no warnings
```

The two allowances cover the same five diagnostics that already exist at the
branch base (`Controls`, `controls`, `mavlink_to_index`, `steering`/`throttle`,
`clamp_to_channel`); this step adds no new ones. New code is `rustfmt`-clean;
the rest of the repository is not formatted and was left alone.

No hardware was touched. Bench confirmation (stop the RC sender, keep
heartbeats flowing → warning appears, outputs neutral within ~500 ms) is
Step 12, item 6.
