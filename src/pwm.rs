//! PCA9685 timing math and the thin hardware output layer.
//!
//! The timing functions are pure and hardware-free, so the whole pulse-width
//! chain is unit-tested on the host. [`Output`] is the only type in the crate
//! that touches I2C: it converts microseconds to counts at write time, skips
//! channels whose value did not change, and drives every channel back to
//! neutral when it is dropped.

use crate::control;
use anyhow::{Context, Result};
use linux_embedded_hal::I2cdev;
use pwm_pca9685::{Address, Channel, Pca9685};

/// PCA9685 internal oscillator frequency.
pub const PCA9685_OSC_HZ: u32 = 25_000_000;

/// PCA9685 PWM resolution: 12 bits.
pub const PCA9685_COUNTS: u32 = 4096;

/// "Nothing written yet" marker for [`Output::last`]; real counts are 12-bit.
const UNKNOWN_COUNTS: u16 = u16::MAX;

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

/// A PCA9685 driven with per-channel pulse widths in microseconds.
pub struct Output {
    dev: Pca9685<I2cdev>,
    prescale: u8,
    /// `(pwm_channel, channel, counts)` to write from `Drop`.
    neutral: Vec<(u8, Channel, u16)>,
    /// Last counts written per PWM channel, indexed by `pwm_channel`.
    last: [u16; 16],
}

impl Output {
    /// Open the I2C bus, configure the prescale and enable the outputs.
    ///
    /// `neutral` is the precomputed neutral write for every configured channel
    /// (see [`control::Control::neutral_output`]); it is kept so `Drop` can put
    /// the hardware back to neutral without consulting the control state.
    pub fn open(
        path: &str,
        address: u8,
        prescale: u8,
        neutral: Vec<(u8, Channel, u16)>,
    ) -> Result<Self> {
        let i2c = I2cdev::new(path).with_context(|| format!("Failed to open I2C bus '{path}'"))?;
        let mut dev = Pca9685::new(i2c, Address::from(address)).context("PCA9685 new")?;
        dev.set_prescale(prescale).context("PCA9685 set_prescale")?;
        dev.enable().context("PCA9685 enable")?;

        Ok(Self {
            dev,
            prescale,
            neutral,
            last: [UNKNOWN_COUNTS; 16],
        })
    }

    /// Write every channel's current pulse width.
    ///
    /// Channels whose counts did not change since the last write are skipped
    /// (D7), so an idle stick costs no I2C traffic.
    pub fn write(&mut self, channels: &[control::ChannelState]) -> Result<()> {
        for ch in channels {
            let counts = counts_for_us(ch.current_us(), self.prescale);
            self.write_one(ch.pwm_channel, ch.channel, counts)?;
        }
        Ok(())
    }

    /// Write one channel unless the same counts were already written.
    fn write_one(&mut self, pwm_channel: u8, channel: Channel, counts: u16) -> Result<()> {
        if !needs_write(&self.last, pwm_channel, counts) {
            return Ok(());
        }
        self.dev
            .set_channel_on_off(channel, 0, counts)
            .with_context(|| format!("PCA9685 set_channel_on_off on channel {channel:?}"))?;
        self.last[usize::from(pwm_channel)] = counts;
        Ok(())
    }
}

impl Drop for Output {
    fn drop(&mut self) {
        // Cheap clone of the precomputed neutral list so `self` can be borrowed
        // mutably for the writes.
        let neutral = self.neutral.clone();
        for (pwm_channel, channel, counts) in neutral {
            if let Err(e) = self.write_one(pwm_channel, channel, counts) {
                log::error!("failed to write neutral on shutdown: {e:#}");
                return;
            }
        }
        // The chip stays enabled: the ESC must see a valid neutral signal, not
        // silence. A dedicated disarm (low-pulse) sequence is not sent.
        log::info!("outputs neutral on shutdown");
    }
}

/// Whether `counts` differs from the last value written to `pwm_channel`.
fn needs_write(last: &[u16; 16], pwm_channel: u8, counts: u16) -> bool {
    last[usize::from(pwm_channel)] != counts
}

// ── Unit Tests ──

#[cfg(test)]
mod tests {
    use super::*;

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
        // A full period is already 4096 counts (the 12-bit register only holds
        // 0..=4095), and the conversion must stay total for longer pulses even
        // though config validation rejects them.
        assert_eq!(counts_for_us(19_988, 121), 4095, "a whole period saturates");
        assert_eq!(counts_for_us(20_000, 121), 4095);
        assert_eq!(counts_for_us(u16::MAX, 121), 4095);
    }

    #[test]
    fn counts_start_at_zero_and_round_to_nearest() {
        // 4.88 µs per count at prescale 121: 2 µs is 0.41 counts → 0, 3 µs is
        // 0.61 counts → 1. Truncating instead of rounding would give 0 for
        // 3 µs, so this pins the rounding.
        assert_eq!(counts_for_us(0, 121), 0);
        assert_eq!(counts_for_us(2, 121), 0);
        assert_eq!(counts_for_us(3, 121), 1);
        assert_eq!(counts_for_us(49, 121), 10);
        assert_eq!(counts_for_us(52, 121), 11);
    }

    #[test]
    fn needs_write_only_when_counts_change() {
        let mut last = [UNKNOWN_COUNTS; 16];
        assert!(
            needs_write(&last, 0, 307),
            "unknown channel is written once"
        );

        last[0] = 307;
        assert!(!needs_write(&last, 0, 307), "same value is skipped");
        assert!(needs_write(&last, 0, 410), "changed value is written");
        assert!(
            needs_write(&last, 1, 307),
            "each channel tracks its own last value"
        );
    }
}
