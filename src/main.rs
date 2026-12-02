//! RoboControl - PCA9685 PWM output driven by MAVLink commands.
//!
//! Runs on a Raspberry Pi with a PCA9685 on I2C. Loads `config.toml`, listens
//! for MAVLink `RC_CHANNELS_OVERRIDE` frames on the configured UDP port, and
//! maps their raw channel values to calibrated, slew-limited pulse widths.
//!
//! This file is only wiring. The decision logic is [`control::Control`] (pure,
//! unit-tested) and the I2C writes are [`pwm::Output`]. Only
//! `RC_CHANNELS_OVERRIDE` is acted on (design decision D3): it is the only
//! message the basestation sends, and only it may refresh the watchdog.

mod config;
mod control;
mod pwm;

use anyhow::{Context, Result};
use mavlink::common::MavMessage;
use mavlink::peek_reader::PeekReader;
use std::net::UdpSocket;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// No `RC_CHANNELS_OVERRIDE` for this long → outputs snap to neutral.
const WATCHDOG: Duration = Duration::from_millis(500);

/// If no RC frame has arrived this long after start, say so once.
const NO_RC_WARN_AFTER: Duration = Duration::from_secs(2);

fn main() -> ExitCode {
    env_logger::init();

    // `run` owns `Output`, so every exit path — a `?` error, a panic caught by
    // the unwinder, or a normal return — drops it and drives neutral before
    // anything is reported here. Never enable `panic = "abort"` in Cargo.toml:
    // it skips `Drop` and leaves the last pulse on the chip.
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            log::error!("{e:#}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<()> {
    // SIGINT (Ctrl+C) and SIGTERM (systemd stop) flip this flag; the loop below
    // checks it once per 50 ms receive timeout, so shutdown is prompt and `Drop`
    // still runs. SIGKILL cannot be handled — the ESC's own failsafe is last.
    let stop = Arc::new(AtomicBool::new(false));
    ctrlc::set_handler({
        let stop = Arc::clone(&stop);
        move || stop.store(true, Ordering::Relaxed)
    })
    .context("install SIGINT/SIGTERM handler")?;

    let cfg = config::load().context("failed to load config")?;

    let bind_addr = format!("0.0.0.0:{}", cfg.static_config.mav.port);
    let socket = UdpSocket::bind(&bind_addr).with_context(|| format!("bind {bind_addr}"))?;
    // The 50 ms read timeout is what lets the loop notice the watchdog and
    // (from Step 8) a shutdown flag without blocking.
    socket
        .set_read_timeout(Some(Duration::from_millis(50)))
        .context("set MAVLink socket read timeout")?;
    log::info!("MAVLink listener on {bind_addr}");

    // The prescale is derived from the configured frequency, so the µs→counts
    // conversion at write time uses the timing the chip actually runs at.
    let prescale = pwm::prescale_for_hz(cfg.static_config.pwm.frequency_hz);
    let mut control = control::Control::new(&cfg);
    let i2c = &cfg.static_config.i2c;
    let mut output = pwm::Output::open(
        &i2c.path,
        i2c.address,
        prescale,
        control.neutral_output(prescale),
    )
    .with_context(|| format!("init PCA9685 on {}", i2c.path))?;
    log::info!(
        "PCA9685 on {} at {} Hz (prescale {}, {} us period)",
        i2c.path,
        cfg.static_config.pwm.frequency_hz,
        prescale,
        pwm::period_us(prescale),
    );
    for ch in control.channels() {
        log::debug!("{ch:?}");
    }

    // Startup neutral is the ESC arming window: the chip keeps emitting these
    // pulses until the first command arrives.
    output
        .write(control.channels())
        .context("apply startup neutral outputs")?;

    // A MAVLink v2 frame is at most 280 bytes including the optional signature.
    let mut buf = [0u8; 280];

    let mut last_rc = Instant::now();
    let mut failsafe = false;
    let start = Instant::now();
    let mut rc_seen = false;
    let mut no_rc_warned = false;

    while !stop_requested(&stop) {
        // `None` covers a timeout, an unparseable datagram and any non-RC
        // message — none of which may refresh the watchdog or move the outputs.
        match recv_frame(&socket, &mut buf) {
            Some(raw) => {
                if !rc_seen {
                    rc_seen = true;
                    log::info!("RC_CHANNELS_OVERRIDE received — driving outputs");
                }
                log::debug!("RC_CHANNELS_OVERRIDE: {raw:?}");
                control.apply(&raw);
                output
                    .write(control.channels())
                    .context("apply PWM outputs")?;
                last_rc = Instant::now();
                failsafe = false;
            }
            None => {
                if !rc_seen && !no_rc_warned && start.elapsed() >= NO_RC_WARN_AFTER {
                    no_rc_warned = true;
                    log::warn!(
                        "No RC overrides received in {}s — check basestation/WFB link",
                        NO_RC_WARN_AFTER.as_secs(),
                    );
                }
                // Before the first frame there is nothing to fail safe from —
                // the outputs are already neutral. After a timeout, snap once
                // and latch until a real RC frame re-arms the outputs.
                if rc_seen && !failsafe && last_rc.elapsed() >= WATCHDOG {
                    log::warn!(
                        "no RC overrides for {}ms — outputs to neutral",
                        WATCHDOG.as_millis()
                    );
                    control.failsafe();
                    output
                        .write(control.channels())
                        .context("apply watchdog PWM outputs")?;
                    failsafe = true;
                }
            }
        }
    }

    log::info!("shutdown requested");
    Ok(())
}

/// Whether a signal handler has asked the loop to stop.
fn stop_requested(stop: &AtomicBool) -> bool {
    stop.load(Ordering::Relaxed)
}

/// Receive the next RC frame from the UDP socket.
///
/// Returns the eight base channel values, or `None` on read timeout, an
/// unparseable datagram, or a message that is not `RC_CHANNELS_OVERRIDE`.
/// Callers therefore cannot refresh the watchdog from non-RC traffic
/// (heartbeats, parameter values, …).
fn recv_frame(socket: &UdpSocket, buf: &mut [u8]) -> Option<[u16; 8]> {
    let received = match socket.recv_from(buf) {
        Ok((received, _addr)) => received,
        // Read timeout: no datagram this iteration.
        Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => return None,
        Err(e) => {
            log::error!("MAVLink socket read error: {e}");
            return None;
        }
    };
    if received == 0 {
        // Zero-byte datagram: nothing to parse; avoid spinning on it.
        log::debug!("recv_from: ignoring empty datagram");
        return None;
    }
    parse_rc_override(&buf[..received])
}

/// Decode one MAVLink V2 frame into the eight base `RC_CHANNELS_OVERRIDE`
/// channels, or `None` for a malformed frame or any other message type.
///
/// `chan*_raw` of `0` ("channel unused") and `u16::MAX` ("pass through") are
/// passed through unchanged; [`control::raw_to_us`] maps both to neutral.
fn parse_rc_override(data: &[u8]) -> Option<[u16; 8]> {
    let mut reader = PeekReader::new(data);
    match mavlink::read_v2_msg::<MavMessage, _>(&mut reader) {
        Ok((_, MavMessage::RC_CHANNELS_OVERRIDE(msg))) => Some([
            msg.chan1_raw,
            msg.chan2_raw,
            msg.chan3_raw,
            msg.chan4_raw,
            msg.chan5_raw,
            msg.chan6_raw,
            msg.chan7_raw,
            msg.chan8_raw,
        ]),
        Ok(_) => {
            log::debug!("ignoring non-RC message");
            None
        }
        Err(e) => {
            log::debug!("parse error: {e}");
            None
        }
    }
}

// ── Unit Tests ──

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::common::{HEARTBEAT_DATA, RC_CHANNELS_OVERRIDE_DATA};
    use mavlink::MavHeader;

    /// Encode `msg` as a MAVLink V2 frame, the way the basestation's `udpout`
    /// link sends it (sender system id 255).
    fn encode(msg: &MavMessage) -> Vec<u8> {
        let header = MavHeader {
            system_id: 255,
            component_id: 190,
            sequence: 0,
        };
        let mut buf = vec![0u8; 280];
        let n = mavlink::write_v2_msg(&mut &mut buf[..], header, msg).expect("encode frame");
        buf.truncate(n);
        buf
    }

    fn rc_override(chan1: u16, chan3: u16) -> MavMessage {
        MavMessage::RC_CHANNELS_OVERRIDE(RC_CHANNELS_OVERRIDE_DATA {
            chan1_raw: chan1,
            chan3_raw: chan3,
            ..Default::default()
        })
    }

    #[test]
    fn stop_is_only_requested_after_the_flag_is_set() {
        let stop = AtomicBool::new(false);
        assert!(!stop_requested(&stop));
        stop.store(true, Ordering::Relaxed);
        assert!(stop_requested(&stop));
    }

    #[test]
    fn rc_override_round_trip_yields_base_channels() {
        let frame = encode(&rc_override(1600, 1400));

        assert_eq!(
            parse_rc_override(&frame),
            Some([1600, 0, 1400, 0, 0, 0, 0, 0])
        );
    }

    #[test]
    fn heartbeat_is_not_rc_override() {
        // A co-located 1 Hz heartbeat must not be able to refresh the watchdog,
        // so it has to decode as "not RC traffic" here.
        let frame = encode(&MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()));

        assert_eq!(parse_rc_override(&frame), None);
    }

    #[test]
    fn garbage_is_not_rc_override() {
        assert_eq!(parse_rc_override(&[0u8; 8]), None);
        assert_eq!(parse_rc_override(&[]), None);
    }

    #[test]
    fn recv_path_ignores_heartbeats_and_accepts_rc_override() {
        // The watchdog refresh lives in the `Some(..)` arm of the receive
        // loop, so a heartbeat must decode to `None` there (P3: a co-located
        // 1 Hz heartbeat must not keep a dead RC stream alive).
        let rx = UdpSocket::bind("127.0.0.1:0").expect("bind rx");
        rx.set_read_timeout(Some(Duration::from_secs(1)))
            .expect("timeout");
        let addr = rx.local_addr().expect("local addr");
        let tx = UdpSocket::bind("127.0.0.1:0").expect("bind tx");
        let mut buf = [0u8; 280];

        let heartbeat = encode(&MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()));
        tx.send_to(&heartbeat, addr).expect("send heartbeat");
        assert_eq!(recv_frame(&rx, &mut buf), None);

        let rc = encode(&rc_override(1600, 1400));
        tx.send_to(&rc, addr).expect("send rc override");
        assert_eq!(
            recv_frame(&rx, &mut buf),
            Some([1600, 0, 1400, 0, 0, 0, 0, 0])
        );
    }
}
