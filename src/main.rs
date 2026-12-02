//! RoboControl - PCA9685 PWM output driven by MAVLink commands.
//!
//! Runs on a Raspberry Pi with a PCA9685 on I2C. Loads `config.toml`,
//! listens for MAVLink `RC_CHANNELS_OVERRIDE` frames on the configured UDP
//! port, and maps their raw channel values to calibrated pulse widths with
//! slew limiting. Only `RC_CHANNELS_OVERRIDE` is acted on (design decision
//! D3): it is the only message the basestation sends, and only it may refresh
//! the watchdog.

mod config;
mod pwm;

use anyhow::{bail, Context, Result};
use config::AppConfig;
use linux_embedded_hal::I2cdev;
use mavlink::common::MavMessage;
use mavlink::peek_reader::PeekReader;
use mavlink::MavHeader;
use pwm::guard_pwm_value;
use pwm_pca9685::{Address, Channel, Pca9685};
use std::net::UdpSocket;
use std::time::{Duration, Instant};

/// No `RC_CHANNELS_OVERRIDE` for this long → outputs snap to neutral.
const WATCHDOG: Duration = Duration::from_millis(500);

/// If no RC frame has arrived this long after start, say so once.
const NO_RC_WARN_AFTER: Duration = Duration::from_secs(2);

fn main() -> Result<()> {
    env_logger::init();

    let app = config::load().context("failed to load config")?;

    // Open the MAVLink UDP socket for receiving commands.
    let bind_addr = format!("0.0.0.0:{}", app.static_config.mav.port);
    let udp = UdpSocket::bind(&bind_addr).with_context(|| format!("bind {}", bind_addr))?;
    log::info!("MAVLink listener on {}", bind_addr);

    // Initialize PCA9685 driver using linux-embedded-hal.
    let dev_path = &app.static_config.i2c.path;
    let addr = app.static_config.i2c.address;
    let mut pwm_dev = open_pca9685(dev_path, addr)
        .with_context(|| format!("init pca9685 on {}", dev_path))?;
    pwm_dev
        .set_prescale(app.static_config.pwm.prescale)
        .context("PCA9685 set_prescale")?;
    pwm_dev.enable().context("PCA9685 enable")?;
    log::info!("PCA9685 initialized on {}", dev_path);

    // Log configured channels.
    for ch_block in app.channel_blocks.iter().flatten() {
        log::debug!(
            "CH{}: min={} max={} neutral={} mavlink_ch={} step={}",
            ch_block.pwm_channel,
            ch_block.min,
            ch_block.max,
            ch_block.neutral,
            ch_block.mavlink_channel,
            ch_block.max_step,
        );
    }

    // Apply neutral pulses to all channels on startup (ESC arming window).
    // Written once here, then the main loop begins; the PCA9685 keeps the last
    // written neutral pulse until the first MAVLink command overwrites it,
    // covering the ~1–2 s neutral window most ESCs need to arm.
    let mut active_outputs: Vec<pwm::AbsoluteControlOutput> = Vec::new();
    for ch_block in app.channel_blocks.iter().flatten() {
        let channel = match to_pca_channel(ch_block.pwm_channel) {
            Some(ch) => ch,
            None => bail!("pwm_channel {} is out of range (valid 0..=15)", ch_block.pwm_channel),
        };
        active_outputs.push(pwm::AbsoluteControlOutput {
            pwm_channel: ch_block.pwm_channel,
            channel,
            value: ch_block.neutral,
            neutral: ch_block.neutral,
        });
    }
    apply_all(&mut pwm_dev, &app, &active_outputs).context("apply startup neutral outputs")?;

    let mut last_rc_time = Instant::now();
    let mut failsafe = false;
    let start = Instant::now();
    let mut rc_seen = false;
    let mut no_rc_warned = false;

    loop {
        // Read one MAVLink frame with a short timeout. `None` covers a timeout,
        // an unparseable datagram and any non-RC message — none of which may
        // refresh the watchdog or touch the outputs.
        udp.set_read_timeout(Some(Duration::from_millis(50))).ok();
        match recv_frame(&udp, &mut [0u8; 4096]) {
            Some((header, raw)) => {
                if !rc_seen {
                    rc_seen = true;
                    log::info!(
                        "RC_CHANNELS_OVERRIDE from sys#{} comp#{} — driving outputs",
                        header.system_id,
                        header.component_id,
                    );
                }
                log::debug!(
                    "RC_CHANNELS_OVERRIDE from sys#{} comp#{}: {:?}",
                    header.system_id,
                    header.component_id,
                    raw,
                );
                process_raw_channels(&mut pwm_dev, &app, &mut active_outputs, &raw)?;
                last_rc_time = Instant::now();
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
                // the outputs are already sitting at neutral, so stay quiet.
                // After a timeout, drive neutral once and latch: `last_rc_time`
                // is deliberately not reset, so the latch holds until a real
                // RC frame re-arms the outputs.
                if rc_seen && !failsafe && last_rc_time.elapsed() >= WATCHDOG {
                    log::warn!(
                        "Watchdog timeout ({}ms) going neutral",
                        WATCHDOG.as_millis()
                    );
                    send_neutral(&mut pwm_dev, &app, &mut active_outputs)?;
                    failsafe = true;
                }
            }
        }
    }
}

/// Translate 8 raw MAVLink channel values into slewed PWM duty counts and write
/// them to the PCA9685.
///
/// `raw_values` is indexed by MAVLink channel position (0-based), matching the
/// order the sending GCS emitted.
fn process_raw_channels(
    pwm_dev: &mut Pca9685<I2cdev>,
    app: &AppConfig,
    active_outputs: &mut Vec<pwm::AbsoluteControlOutput>,
    raw_values: &[u16],
) -> Result<()> {
    for ch_block in app.channel_blocks.iter().flatten() {
        let mav_ch = (ch_block.mavlink_channel - 1) as usize;
        if mav_ch >= raw_values.len() {
            continue;
        }
        let raw_val = raw_values[mav_ch];

        // Translate raw MAVLink pulse width to calibrated PWM duty count.
        let duty = pwm::mavlink_raw_to_pwm(
            raw_val, ch_block.min, ch_block.max, ch_block.neutral,
        );

        // Reuse the `Channel` cached on the previous `AbsoluteControlOutput`
        // (populated at startup) and update `value` in place. `to_pca_channel`
        // is only the defensive fallback for a channel that was never
        // pre-populated (unreachable in practice).
        match active_outputs.iter().position(|o| o.pwm_channel == ch_block.pwm_channel) {
            Some(pos) => {
                let prev_value = active_outputs[pos].value;
                let new_value = if prev_value == duty {
                    duty
                } else {
                    pwm::slew(prev_value, duty, ch_block.max_step)
                };
                active_outputs[pos].value = new_value;
            }
            None => {
                let channel = to_pca_channel(ch_block.pwm_channel)
                    .with_context(|| format!("pwm_channel {} is out of range (valid 0..=15)", ch_block.pwm_channel))?;
                active_outputs.push(pwm::AbsoluteControlOutput {
                    pwm_channel: ch_block.pwm_channel,
                    channel,
                    value: duty,
                    neutral: ch_block.neutral,
                });
            }
        }
    }

    apply_all(pwm_dev, app, active_outputs).context("apply PWM outputs")
}

/// Open and initialize a PCA9685 device on the given I2C bus.
fn open_pca9685(path: &str, addr: u8) -> Result<Pca9685<I2cdev>> {
    let i2c = I2cdev::new(path)
        .with_context(|| format!("Failed to open I2C bus '{path}'"))?;
    let address = Address::from(addr);
    let pca = Pca9685::new(i2c, address)
        .with_context(|| "PCA9685 new".to_string())?;
    Ok(pca)
}

/// Receive the next RC frame from the UDP socket.
///
/// Returns the frame's header (for logging who is commanding us) and its eight
/// base channel values, or `None` on read timeout, an unparseable datagram, or
/// a message that is not `RC_CHANNELS_OVERRIDE`. Callers therefore cannot
/// refresh the watchdog from non-RC traffic (heartbeats, parameter values, …).
fn recv_frame(socket: &UdpSocket, buf: &mut [u8]) -> Option<(MavHeader, [u16; 8])> {
    let received = match socket.recv_from(buf) {
        Ok((received, _addr)) => received,
        // Read timeout: no datagram this iteration.
        Err(ref e) if e.kind() == std::io::ErrorKind::WouldBlock => return None,
        Err(e) => {
            log::error!("MAVLink socket read error: {}", e);
            return None;
        }
    };
    if received == 0 {
        // Zero-byte datagram: nothing to parse; avoid spinning on it.
        log::debug!("recv_from: ignoring empty datagram");
        return None;
    }
    // One parse yields both the header and the message.
    let (header, msg) = parse_mavlink(&buf[..received])?;
    rc_channels(&msg).map(|raw| (header, raw))
}

/// Parse raw bytes as a MAVLink V2 message.
///
/// Returns the packet header (which carries the source system/component id)
/// alongside the decoded message, so callers can log who sent what.
fn parse_mavlink(data: &[u8]) -> Option<(MavHeader, MavMessage)> {
    let mut reader = PeekReader::new(data);
    match mavlink::read_v2_msg::<MavMessage, _>(&mut reader) {
        Ok((header, msg)) => Some((header, msg)),
        Err(e) => {
            log::debug!("Parse error: {}", e);
            None
        }
    }
}

/// Decode one MAVLink V2 frame and return the eight base RC channels of an
/// `RC_CHANNELS_OVERRIDE`, or `None` for a malformed frame or any other
/// message type.
///
/// Pure: no socket, no hardware, no timestamp. [`recv_frame`] also needs the
/// frame's header and so parses once through [`rc_channels`]; this byte-level
/// entry point is what the tests drive.
#[allow(dead_code)]
fn parse_rc_override(data: &[u8]) -> Option<[u16; 8]> {
    parse_mavlink(data).and_then(|(_, msg)| rc_channels(&msg))
}

/// The eight base channel values of an `RC_CHANNELS_OVERRIDE` message, or
/// `None` if `msg` is anything else.
///
/// `chan*_raw` of `0` ("channel unused") and `u16::MAX` ("pass through") are
/// passed through unchanged; `pwm` maps both to the configured neutral.
fn rc_channels(msg: &MavMessage) -> Option<[u16; 8]> {
    match msg {
        MavMessage::RC_CHANNELS_OVERRIDE(msg) => Some([
            msg.chan1_raw,
            msg.chan2_raw,
            msg.chan3_raw,
            msg.chan4_raw,
            msg.chan5_raw,
            msg.chan6_raw,
            msg.chan7_raw,
            msg.chan8_raw,
        ]),
        _ => {
            log::debug!("ignoring non-RC message");
            None
        }
    }
}

/// Write all active outputs to the PCA9685 hardware.
///
/// Every value is validated against its channel's calibrated `[min, max]`
/// bounds *before* it is written (code review item #16). An out-of-range
/// value is clamped into range and a warning is logged, instead of being
/// silently accepted by the chip's register clamping — which would hide the
/// underlying bug (e.g. a config typo with swapped min/max, or a computed
/// value that escaped the scaling helpers).
fn apply_all(pwm_dev: &mut Pca9685<I2cdev>, app: &AppConfig, outputs: &[pwm::AbsoluteControlOutput]) -> Result<()> {
    for output in outputs {
        let value = match app.channel_bounds(output.pwm_channel) {
            Some((min, max)) => guard_pwm_value(output.pwm_channel, output.value, min, max),
            // No bounds are known for this channel (shouldn't happen, as
            // outputs are only built from configured channels) — pass through.
            None => output.value,
        };
        pwm_dev
            .set_channel_on_off(output.channel, 0, value)
            .with_context(|| format!("PCA9685 set_channel_on_off on channel {:?}", output.channel))?;
    }
    Ok(())
}

/// Drive all channels to their configured `neutral` (watchdog failsafe).
///
/// Neutral is applied in **one step**, not slewed: safety beats smoothness, and
/// slewing toward neutral meant a channel could sit one `max_step` short of
/// neutral forever. The active output state is updated in place, so software
/// and hardware agree and control later resumes from neutral.
///
/// This is **not** a dedicated ESC disarm (low-pulse) sequence — a hard
/// disconnect relies on the ESC's own watchdog/failsafe behavior.
fn send_neutral(
    pwm_dev: &mut Pca9685<I2cdev>,
    app: &AppConfig,
    active_outputs: &mut [pwm::AbsoluteControlOutput],
) -> Result<()> {
    pwm::snap_to_neutral(active_outputs);
    apply_all(pwm_dev, app, active_outputs).context("apply watchdog PWM outputs")
}

/// Convert the config's raw PWM channel number (0–15) into the pca9685 Channel enum.
///
/// Returns `None` for any value >= 16: the PCA9685 exposes only channels 0–15,
/// and callers must surface a clear error rather than silently mapping an
/// invalid channel onto C0. (Normally unreachable — `config::build` rejects
/// out-of-range `pwm_channel` values at config load time — but defense in depth.)
fn to_pca_channel(ch: u8) -> Option<Channel> {
    match ch {
        0  => Some(Channel::C0),
        1  => Some(Channel::C1),
        2  => Some(Channel::C2),
        3  => Some(Channel::C3),
        4  => Some(Channel::C4),
        5  => Some(Channel::C5),
        6  => Some(Channel::C6),
        7  => Some(Channel::C7),
        8  => Some(Channel::C8),
        9  => Some(Channel::C9),
        10 => Some(Channel::C10),
        11 => Some(Channel::C11),
        12 => Some(Channel::C12),
        13 => Some(Channel::C13),
        14 => Some(Channel::C14),
        15 => Some(Channel::C15),
        _ => None,
    }
}

// ── Unit Tests ──

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::common::{HEARTBEAT_DATA, RC_CHANNELS_OVERRIDE_DATA};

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

    #[test]
    fn rc_override_round_trip_yields_base_channels() {
        let frame = encode(&MavMessage::RC_CHANNELS_OVERRIDE(
            RC_CHANNELS_OVERRIDE_DATA {
                chan1_raw: 1600,
                chan3_raw: 1400,
                ..Default::default()
            },
        ));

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
        rx.set_read_timeout(Some(Duration::from_secs(1))).expect("timeout");
        let addr = rx.local_addr().expect("local addr");
        let tx = UdpSocket::bind("127.0.0.1:0").expect("bind tx");
        let mut buf = [0u8; 280];

        let heartbeat = encode(&MavMessage::HEARTBEAT(HEARTBEAT_DATA::default()));
        tx.send_to(&heartbeat, addr).expect("send heartbeat");
        assert_eq!(recv_frame(&rx, &mut buf), None);

        let rc = encode(&MavMessage::RC_CHANNELS_OVERRIDE(
            RC_CHANNELS_OVERRIDE_DATA {
                chan1_raw: 1600,
                chan3_raw: 1400,
                ..Default::default()
            },
        ));
        tx.send_to(&rc, addr).expect("send rc override");
        let (header, raw) = recv_frame(&rx, &mut buf).expect("RC frame decoded");
        assert_eq!(header.system_id, 255);
        assert_eq!(raw, [1600, 0, 1400, 0, 0, 0, 0, 0]);
    }
}
