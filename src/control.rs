//! Pure control core: MAVLink raw values → slewed pulse widths.
//!
//! Nothing here touches I2C, a socket or the clock, so the whole per-frame
//! decision path — calibration mapping, slew limiting and the failsafe — is
//! unit-tested on the host. [`crate::pwm::Output`] is the only hardware-coupled
//! type in the crate.

use crate::config::AppConfig;
use crate::pwm;
use pwm_pca9685::Channel;

/// The raw MAVLink pulse range this application assumes (1000–2000 µs).
///
/// These are application assumptions about `RC_CHANNELS_OVERRIDE`, not protocol
/// constants: `0` means "channel unused" and `u16::MAX` means "pass through
/// neutral" (both map to the configured neutral).
const RAW_MIN: u16 = 1000;
const RAW_NEUTRAL: u16 = 1500;
const RAW_MAX: u16 = 2000;

/// Map a 1000–2000 µs MAVLink value onto a channel's calibrated µs range.
///
/// `0` and `u16::MAX` are the protocol's "unused"/"pass-through" sentinels and
/// map to `neutral_us` without being reported as out of range. Any other value
/// outside 1000..=2000 is clamped to that edge and reported: the returned flag
/// is `true` exactly when the caller's input was clamped.
pub fn raw_to_us(raw: u16, min_us: u16, neutral_us: u16, max_us: u16) -> (u16, bool) {
    let (raw, out_of_range) = match raw {
        0 | u16::MAX => return (neutral_us, false),
        r if r < RAW_MIN => (RAW_MIN, true),
        r if r > RAW_MAX => (RAW_MAX, true),
        r => (r, false),
    };

    let delta = raw as i32 - RAW_NEUTRAL as i32; // -500..=500
    let neutral = neutral_us as i32;
    let target = if delta >= 0 {
        neutral + delta * (max_us as i32 - neutral) / 500
    } else {
        neutral + delta * (neutral - min_us as i32) / 500
    };
    (target as u16, out_of_range)
}

/// Slew-rate-limited step: moves `current` toward `target` by at most `max_step`.
///
/// If `current == target`, returns `current` immediately.
#[inline]
pub fn slew(current: u16, target: u16, max_step: u16) -> u16 {
    if current == target {
        return current;
    }
    if target > current {
        (current + max_step).min(target)
    } else {
        (current.saturating_sub(max_step)).max(target)
    }
}

/// One PWM channel's control state, in microseconds.
#[derive(Debug, Clone, Copy)]
pub struct ChannelState {
    pub pwm_channel: u8,
    pub channel: Channel,
    /// 0-based index into the eight base `RC_CHANNELS_OVERRIDE` values.
    mav_index: usize,
    min_us: u16,
    neutral_us: u16,
    max_us: u16,
    max_step_us: u16,
    /// Pulse width currently applied, in microseconds.
    current_us: u16,
    /// Set while the last raw value was out of range, so each excursion warns
    /// once instead of at 64 Hz. Cleared when the input returns to range.
    oob_warned: bool,
}

impl ChannelState {
    /// Advance this channel by one received frame.
    ///
    /// The raw MAVLink value is mapped onto the channel's calibrated µs range
    /// (which also flags out-of-range input), then slewed toward it by at most
    /// `max_step_us`.
    fn apply_raw(&mut self, raw: u16) {
        let (target_us, out_of_range) = raw_to_us(raw, self.min_us, self.neutral_us, self.max_us);

        if out_of_range {
            if !self.oob_warned {
                self.oob_warned = true;
                log::warn!(
                    "CH{}: raw {} outside 1000..=2000 us, clamping to {} us",
                    self.pwm_channel,
                    raw,
                    target_us
                );
            }
        } else {
            self.oob_warned = false;
        }

        self.current_us = slew(self.current_us, target_us, self.max_step_us);
    }

    /// Pulse width currently applied, in microseconds.
    pub fn current_us(&self) -> u16 {
        self.current_us
    }
}

/// The pure control state for every configured channel.
pub struct Control {
    channels: Vec<ChannelState>,
}

impl Control {
    /// Build the per-channel state from validated config.
    ///
    /// Infallible: config validation already guarantees `pwm_channel <= 15` and
    /// `mavlink_channel` in `1..=8`. Channels start at their configured neutral,
    /// so the first frame slews from neutral rather than jumping.
    pub fn new(cfg: &AppConfig) -> Self {
        let channels = cfg
            .channels
            .iter()
            .map(|ch| ChannelState {
                pwm_channel: ch.pwm_channel,
                channel: Channel::try_from(ch.pwm_channel)
                    .expect("config validation guarantees pwm_channel <= 15"),
                mav_index: usize::from(ch.mavlink_channel - 1),
                min_us: ch.min_us,
                neutral_us: ch.neutral_us,
                max_us: ch.max_us,
                max_step_us: ch.max_step_us,
                current_us: ch.neutral_us,
                oob_warned: false,
            })
            .collect();

        Self { channels }
    }

    /// Advance every channel by one received `RC_CHANNELS_OVERRIDE` frame.
    pub fn apply(&mut self, raw: &[u16; 8]) {
        for ch in &mut self.channels {
            // Config validation guarantees `mav_index` is in 0..=7.
            ch.apply_raw(raw[ch.mav_index]);
        }
    }

    /// Watchdog failsafe: snap every channel to its configured neutral.
    ///
    /// One step, deliberately not slewed: safety beats smoothness, and slewing
    /// toward neutral could leave a channel one step short of neutral forever.
    /// Updating the state in place keeps software and hardware in agreement, so
    /// control resumes from neutral instead of a stale value.
    ///
    /// This is **not** a dedicated ESC disarm (low-pulse) sequence — a hard
    /// disconnect relies on the ESC's own watchdog/failsafe behavior.
    pub fn failsafe(&mut self) {
        for ch in &mut self.channels {
            ch.current_us = ch.neutral_us;
        }
    }

    /// The current state of every configured channel, in config order.
    pub fn channels(&self) -> &[ChannelState] {
        &self.channels
    }

    /// The counts each channel needs for neutral, for [`crate::pwm::Output`]'s
    /// `Drop` impl. Pure: the same µs→counts conversion used for normal writes.
    pub fn neutral_output(&self, prescale: u8) -> Vec<(u8, Channel, u16)> {
        self.channels
            .iter()
            .map(|ch| {
                (
                    ch.pwm_channel,
                    ch.channel,
                    pwm::counts_for_us(ch.neutral_us, prescale),
                )
            })
            .collect()
    }
}

// ── Feel model (test support) ──

/// Nominal interval of the basestation's `RC_CHANNELS_OVERRIDE` stream
/// (`RC_SEND_INTERVAL = 0.015625 s` → 64 Hz), in microseconds.
#[cfg(test)]
pub const FRAME_INTERVAL_US: u32 = 15_625;

/// Frames needed to slew `travel_us` at `max_step_us` per received frame.
///
/// [`slew`] clamps at the target, so a partial final step still costs a whole
/// frame: 500 µs at 80 µs/frame needs `ceil(500/80) = 7` frames, not 6.25.
#[cfg(test)]
pub fn frames_to_travel(travel_us: u16, max_step_us: u16) -> u32 {
    u32::from(travel_us).div_ceil(u32::from(max_step_us))
}

/// Time to slew `travel_us` at `max_step_us` per frame at the nominal 64 Hz.
///
/// This is the arithmetic the shipped `config.toml` comments and DESIGN Step 7
/// quote; the tests pin the shipped steps to its targets.
#[cfg(test)]
pub fn travel_time_us(travel_us: u16, max_step_us: u16) -> u32 {
    frames_to_travel(travel_us, max_step_us) * FRAME_INTERVAL_US
}

// ── Unit Tests ──

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{ChannelConfig, ConfigStatic, I2cConfig, MavlinkConfig, PwmConfig};

    // ── raw → µs mapping tests ──

    #[test]
    fn raw_identity_with_shipped_calibration() {
        // min/neutral/max = 1000/1500/2000 makes the mapping the identity, so
        // what the basestation sends is exactly what the servo sees.
        for raw in [1000, 1001, 1250, 1500, 1750, 1999, 2000] {
            assert_eq!(raw_to_us(raw, 1000, 1500, 2000), (raw, false), "raw {raw}");
        }
    }

    #[test]
    fn raw_sentinels_map_to_neutral_without_flagging() {
        // 0 = "channel unused", u16::MAX = "pass through": both mean neutral,
        // and neither is a fault, so no warning.
        assert_eq!(raw_to_us(0, 1000, 1500, 2000), (1500, false));
        assert_eq!(raw_to_us(u16::MAX, 1000, 1500, 2000), (1500, false));
        // The sentinel wins over the calibration: it is the calibrated neutral.
        assert_eq!(raw_to_us(0, 1100, 1400, 1900), (1400, false));
        assert_eq!(raw_to_us(u16::MAX, 1100, 1400, 1900), (1400, false));
    }

    #[test]
    fn raw_below_range_clamps_to_min_and_flags() {
        assert_eq!(raw_to_us(900, 1000, 1500, 2000), (1000, true));
        assert_eq!(raw_to_us(1, 1000, 1500, 2000), (1000, true));
        assert_eq!(raw_to_us(999, 1000, 1500, 2000), (1000, true));
    }

    #[test]
    fn raw_above_range_clamps_to_max_and_flags() {
        assert_eq!(raw_to_us(2100, 1000, 1500, 2000), (2000, true));
        assert_eq!(raw_to_us(65534, 1000, 1500, 2000), (2000, true));
        assert_eq!(raw_to_us(2001, 1000, 1500, 2000), (2000, true));
    }

    #[test]
    fn raw_maps_onto_asymmetric_calibration() {
        // A vehicle whose servo travel is limited: 1250/1750 raw land half way
        // through the reduced 400 µs half-ranges.
        let (min_us, neutral_us, max_us) = (1100, 1500, 1900);
        assert_eq!(raw_to_us(1000, min_us, neutral_us, max_us), (1100, false));
        assert_eq!(raw_to_us(1250, min_us, neutral_us, max_us), (1300, false));
        assert_eq!(raw_to_us(1500, min_us, neutral_us, max_us), (1500, false));
        assert_eq!(raw_to_us(1750, min_us, neutral_us, max_us), (1700, false));
        assert_eq!(raw_to_us(2000, min_us, neutral_us, max_us), (1900, false));
    }

    // ── slew tests ──

    #[test]
    fn slew_current_equals_target_returns_unchanged() {
        assert_eq!(slew(500, 500, 25), 500);
    }

    #[test]
    fn slew_up_steps_by_max_step() {
        assert_eq!(slew(100, 300, 25), 125);
    }

    #[test]
    fn slew_down_steps_by_max_step() {
        assert_eq!(slew(300, 100, 25), 275);
    }

    #[test]
    fn slew_up_exceeding_target_stops_at_target() {
        assert_eq!(slew(490, 510, 25), 510);
    }

    #[test]
    fn slew_down_exceeding_target_stops_at_target() {
        assert_eq!(slew(510, 490, 25), 490);
    }

    #[test]
    fn slew_zero_max_step_never_moves() {
        // max_step = 0 cannot reach the target; config validation rejects it.
        assert_eq!(slew(100, 300, 0), 100);
        assert_eq!(slew(300, 100, 0), 300);
        assert_eq!(slew(500, 500, 0), 500);
    }

    #[test]
    fn slew_down_never_underflows() {
        // Downward moves shorter than `max_step` land exactly on the target:
        // the saturating subtraction is what stops 10 - 100 from panicking.
        assert_eq!(slew(10, 0, 100), 0);
        assert_eq!(slew(10, 5, 100), 5);
    }

    // ── feel (slew) tuning tests ──

    #[test]
    fn shipped_steps_hit_the_documented_feel_targets() {
        // Shipped steps: steering 80 µs/frame, throttle 20 µs/frame. One
        // "sweep" in config.toml / DESIGN Step 7 is a centre→full deflection,
        // 500 µs with the 1000/1500/2000 µs calibration.
        let deflection = 500;
        let (steering_step, throttle_step) = (80, 20);

        assert_eq!(frames_to_travel(deflection, steering_step), 7);
        assert_eq!(travel_time_us(deflection, steering_step), 109_375); // 109 ms
        assert_eq!(frames_to_travel(deflection, throttle_step), 25);
        assert_eq!(travel_time_us(deflection, throttle_step), 390_625); // 391 ms

        // Envelope: steering snappy (~110 ms), throttle smooth (~390 ms) and at
        // least 3x slower, so a full-stick jump cannot slam the ESC.
        let (steering, throttle) = (
            travel_time_us(deflection, steering_step),
            travel_time_us(deflection, throttle_step),
        );
        assert!(
            (80_000..=140_000).contains(&steering),
            "steering {steering} us"
        );
        assert!(
            (300_000..=500_000).contains(&throttle),
            "throttle {throttle} us"
        );
        assert!(
            steering * 3 < throttle,
            "steering {steering} us vs throttle {throttle} us"
        );
    }

    #[test]
    fn full_travel_times_match_the_documented_lock_to_lock_numbers() {
        // Extreme→extreme is 1000 µs, and one 1000 µs move needs one fewer
        // frame than two rounded-up 500 µs sweeps: 12.5 → 13 frames, not 14.
        assert_eq!(travel_time_us(1000, 80), 203_125);
        assert_eq!(travel_time_us(1000, 20), 781_250);
    }

    // ── Control state tests ──

    /// A `[[channel]]` entry with the shipped calibration.
    fn channel_config(pwm_channel: u8, mavlink_channel: u8, max_step_us: u16) -> ChannelConfig {
        ChannelConfig {
            pwm_channel,
            mavlink_channel,
            min_us: 1000,
            neutral_us: 1500,
            max_us: 2000,
            max_step_us,
        }
    }

    fn control(channels: Vec<ChannelConfig>) -> Control {
        Control::new(&AppConfig {
            static_config: ConfigStatic {
                i2c: I2cConfig {
                    address: 0x40,
                    path: "/dev/i2c-1".to_string(),
                },
                pwm: PwmConfig { frequency_hz: 50 },
                mav: MavlinkConfig { port: 14550 },
            },
            channels,
        })
    }

    /// A steering-like control: PWM 0 driven by MAVLink chan1, 80 µs/frame.
    fn steering() -> Control {
        control(vec![channel_config(0, 1, 80)])
    }

    #[test]
    fn control_starts_at_neutral_in_config_order() {
        let control = control(vec![channel_config(3, 3, 20), channel_config(0, 1, 80)]);

        let channels = control.channels();
        assert_eq!(channels.len(), 2);
        // Config order is preserved: PWM 3 (from chan3) then PWM 0 (from chan1).
        for (state, pwm_channel) in channels.iter().zip([3, 0]) {
            assert_eq!(state.pwm_channel, pwm_channel);
            assert_eq!(state.channel, Channel::try_from(pwm_channel).unwrap());
            assert_eq!(state.current_us(), 1500, "starts at its neutral");
        }
    }

    #[test]
    fn apply_maps_raw_onto_the_calibration_and_slews() {
        let mut control = steering();

        control.apply(&[2000, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(
            control.channels()[0].current_us(),
            1580,
            "one frame = one step"
        );

        // 500 µs at 80 µs/frame: ceil(500/80) = 7 frames to reach full travel.
        for _ in 0..6 {
            control.apply(&[2000, 0, 0, 0, 0, 0, 0, 0]);
        }
        assert_eq!(control.channels()[0].current_us(), 2000);
    }

    #[test]
    fn apply_reaches_full_travel_in_25_frames_at_step_20() {
        // Throttle-like channel: 1500 → 2000 at 20 µs/frame. 24 frames leave
        // it one step short; the 25th lands exactly on max (DESIGN Step 10).
        let mut control = control(vec![channel_config(1, 3, 20)]);

        for frame in 1..=24 {
            control.apply(&[0, 0, 2000, 0, 0, 0, 0, 0]);
            assert_eq!(control.channels()[0].current_us(), 1500 + 20 * frame);
        }
        control.apply(&[0, 0, 2000, 0, 0, 0, 0, 0]);
        assert_eq!(control.channels()[0].current_us(), 2000);
    }

    #[test]
    fn apply_reads_each_channels_configured_mavlink_index() {
        // PWM 0 ← chan1 (step 80), PWM 1 ← chan3 (step 20): only the values
        // addressed to each channel may move it.
        let mut control = control(vec![channel_config(0, 1, 80), channel_config(1, 3, 20)]);

        control.apply(&[1500, 0, 2000, 0, 0, 0, 0, 0]);

        assert_eq!(control.channels()[0].current_us(), 1500);
        assert_eq!(control.channels()[1].current_us(), 1520);
    }

    #[test]
    fn apply_sentinel_drives_neutral_without_warning() {
        let mut control = steering();
        control.apply(&[2000, 0, 0, 0, 0, 0, 0, 0]);
        control.apply(&[2000, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(control.channels()[0].current_us(), 1660);

        control.apply(&[0, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(control.channels()[0].current_us(), 1580);
        assert!(!control.channels()[0].oob_warned);
    }

    #[test]
    fn apply_warns_once_per_out_of_range_excursion() {
        let mut control = steering();

        // Excursion begins: flag set, target clamped to min.
        control.apply(&[900, 0, 0, 0, 0, 0, 0, 0]);
        assert!(control.channels()[0].oob_warned);
        assert_eq!(control.channels()[0].current_us(), 1420);

        // Still out of range: flag stays set, so no second warning.
        control.apply(&[800, 0, 0, 0, 0, 0, 0, 0]);
        assert!(control.channels()[0].oob_warned);

        // Back in range: flag clears, so the next excursion warns again.
        control.apply(&[1500, 0, 0, 0, 0, 0, 0, 0]);
        assert!(!control.channels()[0].oob_warned);
        control.apply(&[2100, 0, 0, 0, 0, 0, 0, 0]);
        assert!(control.channels()[0].oob_warned);
    }

    #[test]
    fn failsafe_snaps_every_channel_to_neutral_in_one_step() {
        // Channels sitting at full deflection must land exactly on their own
        // configured neutral immediately — a single `max_step_us` toward
        // neutral is a safety failure.
        let mut control = control(vec![
            channel_config(0, 1, 80),
            ChannelConfig {
                neutral_us: 1450,
                ..channel_config(1, 3, 20)
            },
        ]);
        control.channels[0].current_us = 2000;
        control.channels[1].current_us = 1000;

        control.failsafe();

        let currents: Vec<u16> = control.channels().iter().map(|c| c.current_us()).collect();
        assert_eq!(currents, vec![1500, 1450]);
    }

    #[test]
    fn control_resumes_from_neutral_after_failsafe() {
        // Software state must agree with the hardware after the failsafe, so a
        // later full-stick frame slews from neutral instead of a stale value.
        let mut control = steering();
        for _ in 0..7 {
            control.apply(&[2000, 0, 0, 0, 0, 0, 0, 0]);
        }
        assert_eq!(control.channels()[0].current_us(), 2000);

        control.failsafe();
        assert_eq!(control.channels()[0].current_us(), 1500);

        control.apply(&[2000, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(control.channels()[0].current_us(), 1580);
    }

    #[test]
    fn neutral_output_is_each_channels_neutral_counts() {
        // This is exactly what `pwm::Output::drop` writes: at prescale 121,
        // 1500 µs is 307 counts and 1450 µs is 297. Different neutrals prove
        // each channel uses its own value, not the first channel's.
        let control = control(vec![
            channel_config(0, 1, 80),
            ChannelConfig {
                neutral_us: 1450,
                ..channel_config(3, 3, 20)
            },
        ]);

        assert_eq!(
            control.neutral_output(121),
            vec![(0, Channel::C0, 307), (3, Channel::C3, 297)]
        );
    }
}
