//! PCA9685 timing math, MAVLink µs mapping and slew-rate limiting.
//!
//! Every function here is pure and hardware-free, so the whole pulse-width
//! chain is unit-tested on the host.

use pwm_pca9685::Channel;

/// PCA9685 internal oscillator frequency.
pub const PCA9685_OSC_HZ: u32 = 25_000_000;

/// PCA9685 PWM resolution: 12 bits.
pub const PCA9685_COUNTS: u32 = 4096;

// The raw MAVLink pulse range this application assumes (1000–2000 µs). These
// are application assumptions about `RC_CHANNELS_OVERRIDE`, not protocol
// constants: `0` means "channel unused" and `u16::MAX` means "pass through
// neutral".
const RAW_MIN: u16 = 1000;
const RAW_NEUTRAL: u16 = 1500;
const RAW_MAX: u16 = 2000;

/// Per-channel control state: the pulse the PCA9685 should emit right now.
///
/// Values are microseconds, exactly as written in `config.toml`; the 12-bit
/// counts are derived with [`counts_for_us`] only when a write happens.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AbsoluteControlOutput {
    pub pwm_channel: u8,
    pub channel: Channel,
    /// Slewed pulse width currently applied, in microseconds.
    pub current_us: u16,
    pub min_us: u16,
    pub neutral_us: u16,
    pub max_us: u16,
    pub max_step_us: u16,
    /// Set while the last raw value was out of range, so each excursion warns
    /// once instead of at 64 Hz. Cleared when the input returns to range.
    pub oob_warned: bool,
}

impl AbsoluteControlOutput {
    /// Advance this channel by one received frame.
    ///
    /// The raw MAVLink value is mapped onto the channel's calibrated µs range
    /// (which also flags out-of-range input), then slewed toward it by at most
    /// `max_step_us`.
    pub fn apply_raw(&mut self, raw: u16) {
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
}

/// round(25e6 / (4096*hz)) - 1: the PCA9685 `PRE_SCALE` value for `hz`.
///
/// Callers must pass `hz >= 24` (config validation allows `24..=1526`), so the
/// divisor is never zero and the result lands in `3..=255`.
pub fn prescale_for_hz(hz: u16) -> u8 {
    let div = PCA9685_COUNTS * hz as u32;
    let p = (PCA9685_OSC_HZ + div / 2) / div; // rounded
    (p - 1).clamp(3, 255) as u8
}

/// Full PWM period in microseconds for a prescale value.
pub fn period_us(prescale: u8) -> u32 {
    PCA9685_COUNTS * (prescale as u32 + 1) / 25 // = 4096*(p+1)*1e6/25e6
}

/// Microseconds → 12-bit off-count, rounded, clamped to the PCA9685 range.
pub fn counts_for_us(us: u16, prescale: u8) -> u16 {
    let div = prescale as u32 + 1;
    ((us as u32 * 25 + div / 2) / div).min(4095) as u16
}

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

/// Drive every output straight to its own configured `neutral_us` in one step.
///
/// This is the watchdog failsafe: intentionally **not** slewed. Safety beats
/// smoothness — a car must lose throttle now, not after `max_step_us`-sized
/// increments. Mutating the outputs in place (instead of building a separate
/// neutral list) keeps the software state identical to what is written to the
/// hardware, so control resumes from neutral rather than a stale value.
pub fn snap_to_neutral(outputs: &mut [AbsoluteControlOutput]) {
    for output in outputs {
        output.current_us = output.neutral_us;
    }
}

// ── Unit Tests ──

#[cfg(test)]
mod tests {
    use super::*;

    // ── PCA9685 timing tests ──

    #[test]
    fn prescale_for_50hz_is_121() {
        // round(25e6 / (4096 * 50)) - 1 = 121, the shipped configuration.
        assert_eq!(prescale_for_hz(50), 121);
    }

    #[test]
    fn prescale_for_400hz_is_14() {
        assert_eq!(prescale_for_hz(400), 14);
    }

    #[test]
    fn prescale_for_24hz_is_253() {
        assert_eq!(prescale_for_hz(24), 253);
    }

    #[test]
    fn prescale_for_1526hz_clamps_at_3() {
        // The fastest legal frequency: round(25e6/(4096*1526)) - 1 = 3.
        assert_eq!(prescale_for_hz(1526), 3);
    }

    #[test]
    fn period_at_prescale_121_is_19988us() {
        // 4096 * 122 / 25 = 19988.48 → 19988 µs (4.880 µs per count).
        assert_eq!(period_us(121), 19_988);
    }

    #[test]
    fn counts_at_prescale_121_are_205_307_410() {
        // The numbers the whole calibration rests on: at 50 Hz, 1000/1500/2000
        // µs are 205/307/410 counts, i.e. 1000.4/1498.1/2000.8 µs back.
        assert_eq!(counts_for_us(1000, 121), 205);
        assert_eq!(counts_for_us(1500, 121), 307);
        assert_eq!(counts_for_us(2000, 121), 410);
    }

    #[test]
    fn counts_never_decrease_as_pulse_grows() {
        let mut previous = counts_for_us(1000, 121);
        for us in 1001..=2000 {
            let counts = counts_for_us(us, 121);
            assert!(
                counts >= previous,
                "counts dropped from {previous} to {counts} at {us} us"
            );
            previous = counts;
        }
    }

    #[test]
    fn counts_saturate_at_4095() {
        // A pulse longer than one period is a config error (rejected at load),
        // but the conversion must stay total: 4095 is the 12-bit maximum.
        assert_eq!(counts_for_us(20_000, 121), 4095);
        assert_eq!(counts_for_us(u16::MAX, 121), 4095);
    }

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
    fn slew_underflow_saturates_at_target() {
        // current < max_step: (current + max_step) = 110, min(110, target=300) = 110
        let result = slew(10, 300, 100);
        assert_eq!(result, 110);
    }

    // ── per-frame update tests ──

    /// A steering-like channel: 1000/1500/2000 µs, 80 µs per frame.
    fn output() -> AbsoluteControlOutput {
        AbsoluteControlOutput {
            pwm_channel: 0,
            channel: Channel::C0,
            current_us: 1500,
            min_us: 1000,
            neutral_us: 1500,
            max_us: 2000,
            max_step_us: 80,
            oob_warned: false,
        }
    }

    #[test]
    fn apply_raw_slews_toward_the_target() {
        let mut out = output();

        out.apply_raw(2000);
        assert_eq!(out.current_us, 1580, "one frame moves one max_step_us");

        // 500 µs at 80 µs/frame: ceil(500/80) = 7 frames to reach full travel.
        for _ in 0..6 {
            out.apply_raw(2000);
        }
        assert_eq!(out.current_us, 2000);
    }

    #[test]
    fn apply_raw_sentinel_drives_neutral_without_warning() {
        let mut out = output();
        out.apply_raw(2000);
        out.apply_raw(2000);
        assert_eq!(out.current_us, 1660);

        out.apply_raw(0);
        assert_eq!(out.current_us, 1580);
        assert!(!out.oob_warned);
    }

    #[test]
    fn apply_raw_warns_once_per_out_of_range_excursion() {
        let mut out = output();

        // Excursion begins: flag set, target clamped to min.
        out.apply_raw(900);
        assert!(out.oob_warned);
        assert_eq!(out.current_us, 1420);

        // Still out of range: flag stays set, so no second warning.
        out.apply_raw(800);
        assert!(out.oob_warned);

        // Back in range: flag clears, so the next excursion warns again.
        out.apply_raw(1500);
        assert!(!out.oob_warned);
        out.apply_raw(2100);
        assert!(out.oob_warned);
    }

    // ── failsafe (snap to neutral) tests ──

    #[test]
    fn snap_to_neutral_reaches_neutral_in_one_step() {
        // Outputs sitting at (or beyond) full deflection must land exactly on
        // their configured neutral immediately — a single `max_step_us` toward
        // neutral is a safety failure.
        let mut outputs = [
            AbsoluteControlOutput {
                pwm_channel: 0,
                channel: Channel::C0,
                current_us: 2000,
                min_us: 1000,
                neutral_us: 1500,
                max_us: 2000,
                max_step_us: 10,
                oob_warned: false,
            },
            AbsoluteControlOutput {
                pwm_channel: 1,
                channel: Channel::C1,
                current_us: 1000,
                min_us: 1000,
                neutral_us: 1450,
                max_us: 2000,
                max_step_us: 10,
                oob_warned: false,
            },
        ];

        snap_to_neutral(&mut outputs);

        assert_eq!(
            outputs.iter().map(|o| o.current_us).collect::<Vec<_>>(),
            vec![1500, 1450]
        );
    }

    #[test]
    fn snap_to_neutral_is_idempotent_and_preserves_channel_mapping() {
        let mut outputs = [AbsoluteControlOutput {
            pwm_channel: 3,
            channel: Channel::C3,
            current_us: 2000,
            min_us: 1000,
            neutral_us: 1500,
            max_us: 2000,
            max_step_us: 10,
            oob_warned: false,
        }];

        snap_to_neutral(&mut outputs);
        let after_first = outputs[0];
        assert_eq!(after_first.current_us, 1500);
        // The hardware mapping must be untouched: the applied counts come from
        // these fields, so changing them would write neutral to the wrong pin.
        assert_eq!(after_first.pwm_channel, 3);
        assert_eq!(after_first.channel, Channel::C3);

        snap_to_neutral(&mut outputs);
        assert_eq!(outputs[0], after_first);
    }

    #[test]
    fn control_resumes_from_neutral_after_failsafe() {
        // Software state must agree with the hardware after the failsafe, so a
        // later full-stick frame slews from neutral instead of a stale value.
        let mut outputs = [output()];
        outputs[0].current_us = 2000;

        snap_to_neutral(&mut outputs);

        assert_eq!(outputs[0].current_us, 1500);
        outputs[0].apply_raw(2000);
        assert_eq!(outputs[0].current_us, 1580);
    }
}
