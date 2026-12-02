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

use anyhow::{anyhow, Context, Result};
use config::{AppConfig, ChannelConfig};
use linux_embedded_hal::I2cdev;
use mavlink::common::MavMessage;
use mavlink::peek_reader::PeekReader;
use mavlink::MavHeader;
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
    // Set once: `recv_frame` treats the timeout as "no datagram this iteration",
    // and the 50 ms bound is what caps the Ctrl+C latency in Step 8.
    udp.set_read_timeout(Some(Duration::from_millis(50)))
        .context("set MAVLink socket read timeout")?;
    log::info!("MAVLink listener on {}", bind_addr);

    // Initialize PCA9685 driver using linux-embedded-hal.
    let dev_path = &app.static_config.i2c.path;
    let addr = app.static_config.i2c.address;
    let mut pwm_dev = open_pca9685(dev_path, addr)
        .with_context(|| format!("init pca9685 on {}", dev_path))?;
    // The prescale is derived from the configured frequency, so the µs→counts
    // conversion below uses the same timing the chip actually runs at.
    let prescale = pwm::prescale_for_hz(app.static_config.pwm.frequency_hz);
    pwm_dev
        .set_prescale(prescale)
        .context("PCA9685 set_prescale")?;
    pwm_dev.enable().context("PCA9685 enable")?;
    log::info!(
        "PCA9685 initialized on {} at {} Hz (prescale {}, {} us period)",
        dev_path,
        app.static_config.pwm.frequency_hz,
        prescale,
        pwm::period_us(prescale),
    );

    // Log configured channels.
    for ch in &app.channels {
        log::debug!(
            "CH{}: mavlink_ch={} min={}us neutral={}us max={}us step={}us",
            ch.pwm_channel,
            ch.mavlink_channel,
            ch.min_us,
            ch.neutral_us,
            ch.max_us,
            ch.max_step_us,
        );
    }

    // Apply neutral pulses to all channels on startup (ESC arming window).
    // Written once here, then the main loop begins; the PCA9685 keeps the last
    // written neutral pulse until the first MAVLink command overwrites it,
    // covering the ~1–2 s neutral window most ESCs need to arm.
    let mut active_outputs = build_outputs(&app.channels).context("build output state")?;
    apply_all(&mut pwm_dev, &active_outputs, prescale).context("apply startup neutral outputs")?;

    // Allocated once: a MAVLink v2 frame is at most 280 bytes including the
    // optional signature, so the loop never re-zeroes a 4 KiB stack object.
    let mut buf = [0u8; 280];

    let mut last_rc_time = Instant::now();
    let mut failsafe = false;
    let start = Instant::now();
    let mut rc_seen = false;
    let mut no_rc_warned = false;

    loop {
        // Read one MAVLink frame. `None` covers a timeout, an unparseable
        // datagram and any non-RC message — none of which may refresh the
        // watchdog or touch the outputs.
        match recv_frame(&udp, &mut buf) {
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
                process_raw_channels(&mut pwm_dev, &app, &mut active_outputs, &raw, prescale)?;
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
                    send_neutral(&mut pwm_dev, &mut active_outputs, prescale)?;
                    failsafe = true;
                }
            }
        }
    }
}

/// Build the per-channel output state from the validated config.
///
/// The outputs come out in `channels` order — [`process_raw_channels`] pairs
/// them back up with `zip` — and each starts at its configured neutral so the
/// first frame slews from neutral rather than jumping.
fn build_outputs(channels: &[ChannelConfig]) -> Result<Vec<pwm::AbsoluteControlOutput>> {
    channels
        .iter()
        .map(|ch| {
            let channel = Channel::try_from(ch.pwm_channel).map_err(|()| {
                anyhow!(
                    "pwm_channel {} is out of range (valid 0..=15)",
                    ch.pwm_channel
                )
            })?;
            Ok(pwm::AbsoluteControlOutput {
                pwm_channel: ch.pwm_channel,
                channel,
                current_us: ch.neutral_us,
                min_us: ch.min_us,
                neutral_us: ch.neutral_us,
                max_us: ch.max_us,
                max_step_us: ch.max_step_us,
                oob_warned: false,
            })
        })
        .collect()
}

/// Translate 8 raw MAVLink channel values into slewed pulse widths and write
/// the resulting counts to the PCA9685.
///
/// `raw_values` is indexed by MAVLink channel position (0-based). Both
/// `active_outputs` and `app.channels` are in config order — the outputs are
/// built from the channels once at startup — so a plain `zip` pairs each
/// channel with its output and the old `position()` scan is unnecessary.
fn process_raw_channels(
    pwm_dev: &mut Pca9685<I2cdev>,
    app: &AppConfig,
    active_outputs: &mut [pwm::AbsoluteControlOutput],
    raw_values: &[u16; 8],
    prescale: u8,
) -> Result<()> {
    for (ch, output) in app.channels.iter().zip(active_outputs.iter_mut()) {
        // Config validation guarantees `mavlink_channel` is in 1..=8, so the
        // 0-based index always lands inside the fixed `[u16; 8]`.
        let mav_ch = (ch.mavlink_channel - 1) as usize;
        output.apply_raw(raw_values[mav_ch]);
    }

    apply_all(pwm_dev, active_outputs, prescale).context("apply PWM outputs")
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
/// Pure: no socket, no hardware, no timestamp. It is the byte-level entry
/// point the tests drive; [`recv_frame`] parses the same frame once through
/// [`parse_mavlink`] because it also needs the sender header for logging.
#[cfg(test)]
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
/// The slewed pulse width in microseconds is converted to a 12-bit off-count
/// here, with the prescale the chip is actually running at. Config validation
/// guarantees `max_us` fits inside one PWM period, and [`pwm::counts_for_us`]
/// saturates at 4095, so no value can reach the driver out of range.
fn apply_all(
    pwm_dev: &mut Pca9685<I2cdev>,
    outputs: &[pwm::AbsoluteControlOutput],
    prescale: u8,
) -> Result<()> {
    for output in outputs {
        let counts = pwm::counts_for_us(output.current_us, prescale);
        pwm_dev
            .set_channel_on_off(output.channel, 0, counts)
            .with_context(|| {
                format!("PCA9685 set_channel_on_off on channel {:?}", output.channel)
            })?;
    }
    Ok(())
}

/// Drive all channels to their configured `neutral_us` (watchdog failsafe).
///
/// Neutral is applied in **one step**, not slewed: safety beats smoothness, and
/// slewing toward neutral meant a channel could sit one `max_step_us` short of
/// neutral forever. The active output state is updated in place, so software
/// and hardware agree and control later resumes from neutral.
///
/// This is **not** a dedicated ESC disarm (low-pulse) sequence — a hard
/// disconnect relies on the ESC's own watchdog/failsafe behavior.
fn send_neutral(
    pwm_dev: &mut Pca9685<I2cdev>,
    active_outputs: &mut [pwm::AbsoluteControlOutput],
    prescale: u8,
) -> Result<()> {
    pwm::snap_to_neutral(active_outputs);
    apply_all(pwm_dev, active_outputs, prescale).context("apply watchdog PWM outputs")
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

    /// A `[[channel]]` entry with the given PWM output and otherwise arbitrary
    /// but valid values.
    fn channel_config(pwm_channel: u8) -> ChannelConfig {
        ChannelConfig {
            pwm_channel,
            mavlink_channel: 1,
            min_us: 1000,
            neutral_us: 1500,
            max_us: 2000,
            max_step_us: 10,
        }
    }

    #[test]
    fn outputs_follow_config_order_and_start_at_neutral() {
        // `process_raw_channels` pairs config entries with outputs by `zip`,
        // so the construction has to preserve config order and never drop an
        // entry — a mismatch would drive the wrong PWM channel.
        let channels = [channel_config(3), channel_config(0)];
        let outputs = build_outputs(&channels).expect("valid channels");

        assert_eq!(outputs.len(), channels.len());
        for (ch, out) in channels.iter().zip(&outputs) {
            assert_eq!(out.pwm_channel, ch.pwm_channel);
            assert_eq!(out.channel, Channel::try_from(ch.pwm_channel).unwrap());
            assert_eq!(out.current_us, ch.neutral_us, "outputs start at neutral");
            assert_eq!(
                (out.min_us, out.neutral_us, out.max_us, out.max_step_us),
                (ch.min_us, ch.neutral_us, ch.max_us, ch.max_step_us)
            );
            assert!(!out.oob_warned);
        }
    }

    #[test]
    fn build_outputs_rejects_out_of_range_pwm_channel() {
        // Config validation rejects this first; the constructor still fails
        // loudly instead of silently mapping the port onto C0.
        let err = build_outputs(&[channel_config(16)]).expect_err("channel 16 is invalid");
        assert!(
            format!("{err:#}").contains("pwm_channel 16"),
            "error should name the channel, got: {err:#}"
        );
    }
}
