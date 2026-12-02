//! Configuration loading and validation for RoboControl.
//!
//! Every value that drives hardware is range-checked here, before the I2C bus
//! or the UDP socket is opened: a bad `config.toml` must fail at startup with
//! a message naming the offending field, never half-way through the control
//! loop. Unknown keys are hard errors (`deny_unknown_fields`) so a stale or
//! misspelled key cannot be ignored silently.
//!
//! Pulse widths are microseconds and the PWM frequency is hertz: the PCA9685
//! prescale and the 12-bit counts are derived from those values in [`crate::pwm`].

use crate::pwm;
use anyhow::{bail, Result};
use serde::Deserialize;
use std::collections::HashSet;
use std::ops::RangeInclusive;

/// Number of PWM channels on a PCA9685 (0–15).
const PWM_CHANNEL_COUNT: u8 = 16;

/// `RC_CHANNELS_OVERRIDE` base channels 1–8. The extension channels
/// (chan9..chan18) are outside this crate's contract (DESIGN D3).
const MAVLINK_CHANNELS: RangeInclusive<u8> = 1..=8;

/// PCA9685 prescale 3..=255 expressed as a frequency (D2).
const FREQUENCY_HZ: RangeInclusive<u16> = 24..=1526;

/// Servo/ESC pulse-width range accepted from `config.toml`, in microseconds.
const PULSE_US: RangeInclusive<u16> = 500..=2500;

/// Slew limit per received frame, in microseconds. 500 µs is a whole
/// centre→full deflection, so a larger step would mean no smoothing at all.
const MAX_STEP_US: RangeInclusive<u16> = 1..=500;

/// 7-bit I2C address space.
const I2C_MAX_ADDRESS: u8 = 0x7F;

#[derive(Debug, Clone)]
pub struct ConfigStatic {
    pub i2c: I2cConfig,
    pub pwm: PwmConfig,
    pub mav: MavlinkConfig,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct I2cConfig {
    pub address: u8,
    pub path: String,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PwmConfig {
    /// Servo/ESC refresh rate; the prescale register is derived from it.
    pub frequency_hz: u16,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MavlinkConfig {
    pub port: u16,
}

/// One `[[channel]]` entry: a PWM output and the MAVLink channel driving it.
///
/// `min_us`/`neutral_us`/`max_us` are the calibrated pulse widths of the
/// attached servo or ESC; `max_step_us` is the slew limit per received frame.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChannelConfig {
    pub pwm_channel: u8,
    pub mavlink_channel: u8,
    pub min_us: u16,
    pub neutral_us: u16,
    pub max_us: u16,
    pub max_step_us: u16,
}

#[derive(Debug)]
pub struct AppConfig {
    pub static_config: ConfigStatic,
    /// Validated channel entries in config order (unique `pwm_channel`).
    pub channels: Vec<ChannelConfig>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawConfig {
    i2c: I2cConfig,
    pwm: PwmConfig,
    mav: MavlinkConfig,
    channel: Vec<ChannelConfig>,
}

impl AppConfig {
    /// Validate a deserialized document and wrap it into the runtime config.
    fn from_raw(raw: RawConfig) -> Result<Self> {
        validate(&raw)?;
        Ok(Self {
            static_config: ConfigStatic {
                i2c: raw.i2c,
                pwm: raw.pwm,
                mav: raw.mav,
            },
            channels: raw.channel,
        })
    }
}

/// Reject every configuration the control loop or the PCA9685 cannot honour.
///
/// Errors name the field, the value and the entry index, so a bad
/// `config.toml` is fixable without reading the source.
fn validate(raw: &RawConfig) -> Result<()> {
    if raw.i2c.address > I2C_MAX_ADDRESS {
        bail!(
            "i2c.address 0x{:02x} is out of range (valid 0x00..=0x7f)",
            raw.i2c.address,
        );
    }
    if raw.mav.port == 0 {
        bail!("mav.port 0 is not a valid UDP port");
    }
    if !FREQUENCY_HZ.contains(&raw.pwm.frequency_hz) {
        bail!(
            "pwm.frequency_hz {} is out of range (valid 24..=1526 Hz)",
            raw.pwm.frequency_hz,
        );
    }
    if raw.channel.is_empty() {
        bail!("no [[channel]] entries configured — nothing to drive");
    }

    // The prescale the frequency implies, and the pulse width it allows. A
    // pulse longer than one period would make the chip hold the line high
    // across the next cycle, so it is rejected here instead of on the bench.
    let prescale = pwm::prescale_for_hz(raw.pwm.frequency_hz);
    let period_us = pwm::period_us(prescale);

    let mut seen_pwm: HashSet<u8> = HashSet::new();
    let mut seen_mav: HashSet<u8> = HashSet::new();

    for (i, ch) in raw.channel.iter().enumerate() {
        // The PCA9685 exposes channels 0–15 only.
        if ch.pwm_channel >= PWM_CHANNEL_COUNT {
            bail!(
                "channel[{i}]: pwm_channel {} is out of range (valid 0..=15)",
                ch.pwm_channel,
            );
        }
        if !MAVLINK_CHANNELS.contains(&ch.mavlink_channel) {
            bail!(
                "channel[{i}]: mavlink_channel {} is out of range (valid 1..=8)",
                ch.mavlink_channel,
            );
        }
        for (field, value) in [
            ("min_us", ch.min_us),
            ("neutral_us", ch.neutral_us),
            ("max_us", ch.max_us),
        ] {
            if !PULSE_US.contains(&value) {
                bail!("channel[{i}]: {field} {value} is out of range (valid 500..=2500 us)");
            }
        }
        if !(ch.min_us <= ch.neutral_us && ch.neutral_us <= ch.max_us) {
            bail!(
                "channel[{i}]: pulse widths must satisfy min_us <= neutral_us <= max_us, \
                 got min_us={} neutral_us={} max_us={}",
                ch.min_us,
                ch.neutral_us,
                ch.max_us,
            );
        }
        if ch.max_us as u32 > period_us {
            bail!(
                "channel[{i}]: max_us {} exceeds the {period_us} us PWM period at {} Hz",
                ch.max_us,
                raw.pwm.frequency_hz,
            );
        }
        if !MAX_STEP_US.contains(&ch.max_step_us) {
            bail!(
                "channel[{i}]: max_step_us {} is out of range (valid 1..=500 us)",
                ch.max_step_us,
            );
        }
        if !seen_pwm.insert(ch.pwm_channel) {
            bail!(
                "channel[{i}]: duplicate pwm_channel {} — each PWM port may be assigned once",
                ch.pwm_channel,
            );
        }
        if !seen_mav.insert(ch.mavlink_channel) {
            bail!(
                "channel[{i}]: duplicate mavlink_channel {} — each MAVLink channel may be assigned once",
                ch.mavlink_channel,
            );
        }
    }

    Ok(())
}

/// Load and validate configuration from `config.toml` + environment variables.
pub fn load() -> Result<AppConfig> {
    // `?` propagates `ConfigError` through anyhow so the full error chain
    // (cause + source) is preserved instead of being flattened into a string.
    let raw: RawConfig = config::Config::builder()
        .add_source(config::File::with_name("config"))
        .add_source(config::Environment::with_prefix("ROBOCONTROL"))
        .build()?
        .try_deserialize()?;

    let result = AppConfig::from_raw(raw)?;

    log::info!(
        "Config loaded: {} active channels, I2C path={}, port={}, {} Hz",
        result.channels.len(),
        result.static_config.i2c.path,
        result.static_config.mav.port,
        result.static_config.pwm.frequency_hz,
    );

    Ok(result)
}

// ── Unit Tests ──

#[cfg(test)]
mod tests {
    use super::*;

    /// Deserialize and validate a TOML document the way [`load`] does, minus
    /// the filesystem and the environment.
    fn from_toml_str(text: &str) -> Result<AppConfig> {
        let raw: RawConfig = config::Config::builder()
            .add_source(config::File::from_str(text, config::FileFormat::Toml))
            .build()?
            .try_deserialize()?;
        AppConfig::from_raw(raw)
    }

    /// A `[[channel]]` entry for tests, defaulting to the shipped values.
    struct Ch {
        pwm_channel: u8,
        mavlink_channel: u8,
        min_us: u16,
        neutral_us: u16,
        max_us: u16,
        max_step_us: u16,
    }

    impl Default for Ch {
        fn default() -> Self {
            Self {
                pwm_channel: 0,
                mavlink_channel: 1,
                min_us: 1000,
                neutral_us: 1500,
                max_us: 2000,
                max_step_us: 80,
            }
        }
    }

    impl Ch {
        fn toml(&self) -> String {
            format!(
                "[[channel]]\npwm_channel = {}\nmavlink_channel = {}\n\
                 min_us = {}\nneutral_us = {}\nmax_us = {}\nmax_step_us = {}\n",
                self.pwm_channel,
                self.mavlink_channel,
                self.min_us,
                self.neutral_us,
                self.max_us,
                self.max_step_us,
            )
        }
    }

    /// A complete document around the given raw `[[channel]]` section.
    fn doc_with(channels: &str) -> String {
        format!(
            "[i2c]\naddress = 0x40\npath = \"/dev/i2c-1\"\n\n\
             [pwm]\nfrequency_hz = 50\n\n\
             [mav]\nport = 14550\n\n{channels}"
        )
    }

    /// A complete document around the given channel entries.
    fn doc(channels: &[Ch]) -> String {
        let section: String = channels.iter().map(Ch::toml).collect();
        doc_with(&section)
    }

    #[track_caller]
    fn assert_rejected(toml: &str, needle: &str) {
        let err = from_toml_str(toml).expect_err("config must be rejected");
        let msg = format!("{err:#}");
        assert!(
            msg.contains(needle),
            "error should mention {needle:?}, got: {msg}"
        );
    }

    #[test]
    fn shipped_config_is_valid() {
        let cfg = from_toml_str(include_str!("../config.toml")).expect("shipped config is valid");

        assert_eq!(cfg.static_config.i2c.address, 0x40);
        assert_eq!(cfg.static_config.i2c.path, "/dev/i2c-1");
        assert_eq!(cfg.static_config.pwm.frequency_hz, 50);
        assert_eq!(cfg.static_config.mav.port, 14550);

        let channels: Vec<(u8, u8, u16, u16, u16, u16)> = cfg
            .channels
            .iter()
            .map(|c| {
                (
                    c.pwm_channel,
                    c.mavlink_channel,
                    c.min_us,
                    c.neutral_us,
                    c.max_us,
                    c.max_step_us,
                )
            })
            .collect();
        assert_eq!(
            channels,
            vec![(0, 1, 1000, 1500, 2000, 80), (1, 3, 1000, 1500, 2000, 20)]
        );

        // The shipped config is the calibration the design documents: 50 Hz →
        // prescale 121, and 1000/1500/2000 µs → 205/307/410 counts.
        let prescale = pwm::prescale_for_hz(cfg.static_config.pwm.frequency_hz);
        assert_eq!(prescale, 121);
        assert_eq!(pwm::period_us(prescale), 19_988);
        for ch in &cfg.channels {
            assert_eq!(
                (
                    pwm::counts_for_us(ch.min_us, prescale),
                    pwm::counts_for_us(ch.neutral_us, prescale),
                    pwm::counts_for_us(ch.max_us, prescale),
                ),
                (205, 307, 410)
            );
        }

        // Feel envelope (DESIGN Step 7): one sweep is a centre→full deflection,
        // 500 µs with this calibration. Steering must stay snappy, throttle
        // smooth, at the basestation's nominal 64 Hz.
        let sweep_us = |ch: &ChannelConfig| crate::control::travel_time_us(500, ch.max_step_us);
        let (steering, throttle) = (sweep_us(&cfg.channels[0]), sweep_us(&cfg.channels[1]));
        assert_eq!((steering, throttle), (109_375, 390_625), "109 ms / 391 ms");
        assert!(
            (80_000..=140_000).contains(&steering),
            "steering {steering} us"
        );
        assert!(
            (300_000..=500_000).contains(&throttle),
            "throttle {throttle} us"
        );
    }

    #[test]
    fn config_file_is_discovered_by_name() {
        // `load()` reads the file with `File::with_name("config")`, which lets
        // the `config` crate infer the format from the extension. Only the
        // `toml` feature is enabled (Step 9), so this guards that the shipped
        // `config.toml` is still found and parsed. `cargo test` runs with the
        // crate root as the working directory, so the relative name resolves.
        let raw: RawConfig = config::Config::builder()
            .add_source(config::File::with_name("config"))
            .build()
            .expect("config.toml must be discoverable by name")
            .try_deserialize()
            .expect("config.toml must deserialize");
        let cfg = AppConfig::from_raw(raw).expect("shipped config is valid");

        assert_eq!(cfg.static_config.mav.port, 14550);
        assert_eq!(cfg.channels.len(), 2);
    }

    #[test]
    fn valid_asymmetric_calibration_is_accepted() {
        // min/neutral/max need not be symmetric around neutral.
        let cfg = from_toml_str(&doc(&[
            Ch {
                min_us: 1100,
                neutral_us: 1500,
                max_us: 1900,
                ..Default::default()
            },
            Ch {
                pwm_channel: 1,
                mavlink_channel: 3,
                ..Default::default()
            },
        ]))
        .expect("asymmetric bounds are valid");

        assert_eq!(cfg.channels.len(), 2);
        assert_eq!(cfg.channels[0].neutral_us, 1500);
        assert_eq!(
            (cfg.channels[0].min_us, cfg.channels[0].max_us),
            (1100, 1900)
        );
    }

    #[test]
    fn boundary_values_are_accepted() {
        // Slowest legal frequency (24 Hz → prescale 253), widest legal pulses,
        // last PWM channel and last MAVLink channel: every range endpoint at
        // once, so an off-by-one in any check fails here.
        let slowest = from_toml_str(
            &doc(&[Ch {
                pwm_channel: 15,
                mavlink_channel: 8,
                min_us: 500,
                neutral_us: 500,
                max_us: 2500,
                max_step_us: 1,
            }])
            .replace("frequency_hz = 50", "frequency_hz = 24")
            .replace("address = 0x40", "address = 0x00")
            .replace("port = 14550", "port = 1"),
        )
        .expect("range endpoints are valid");
        assert_eq!(pwm::prescale_for_hz(24), 253);
        assert_eq!(pwm::period_us(253), 41_615);
        assert_eq!(slowest.channels[0].max_us, 2500);

        // Fastest legal frequency (1526 Hz → prescale 3) only permits pulses up
        // to its 655 µs period, so max_us is the largest legal value here.
        let fastest = from_toml_str(
            &doc(&[Ch {
                min_us: 500,
                neutral_us: 500,
                max_us: 655,
                ..Default::default()
            }])
            .replace("frequency_hz = 50", "frequency_hz = 1526"),
        )
        .expect("the fastest legal frequency is valid");
        assert_eq!(
            pwm::prescale_for_hz(fastest.static_config.pwm.frequency_hz),
            3
        );
        assert_eq!(pwm::period_us(3), 655);
    }

    #[test]
    fn pulse_equal_to_the_period_is_accepted() {
        // Validation rejects `max_us` *above* one period, not equal to it: at
        // 400 Hz the period is 2457 µs and a full-cycle pulse is still one
        // cycle, not a wrap into the next.
        let cfg = from_toml_str(
            &doc(&[Ch {
                max_us: 2457,
                ..Default::default()
            }])
            .replace("frequency_hz = 50", "frequency_hz = 400"),
        )
        .expect("a full-period pulse is accepted");

        assert_eq!(cfg.channels[0].max_us, 2457);
    }

    #[test]
    fn mavlink_channel_zero_is_rejected() {
        // 0 underflows `mavlink_channel - 1` in the control loop (P6).
        let toml = doc(&[Ch {
            mavlink_channel: 0,
            ..Default::default()
        }]);
        assert_rejected(&toml, "mavlink_channel 0 is out of range");
    }

    #[test]
    fn mavlink_channel_nine_is_rejected() {
        // chan9..chan18 are not part of the contract, so > 8 would be ignored
        // silently (P6).
        let toml = doc(&[Ch {
            mavlink_channel: 9,
            ..Default::default()
        }]);
        assert_rejected(&toml, "mavlink_channel 9 is out of range");
    }

    #[test]
    fn pwm_channel_sixteen_is_rejected() {
        let toml = doc(&[Ch {
            pwm_channel: 16,
            ..Default::default()
        }]);
        assert_rejected(&toml, "pwm_channel 16 is out of range");
    }

    #[test]
    fn frequency_below_minimum_is_rejected() {
        // 10 Hz would need a prescale above the PCA9685's 8-bit register.
        let toml = doc(&[Ch::default()]).replace("frequency_hz = 50", "frequency_hz = 10");
        assert_rejected(&toml, "pwm.frequency_hz 10 is out of range");
    }

    #[test]
    fn frequency_above_maximum_is_rejected() {
        let toml = doc(&[Ch::default()]).replace("frequency_hz = 50", "frequency_hz = 2000");
        assert_rejected(&toml, "pwm.frequency_hz 2000 is out of range");
    }

    #[test]
    fn pulse_below_500us_is_rejected() {
        let toml = doc(&[Ch {
            min_us: 400,
            ..Default::default()
        }]);
        assert_rejected(&toml, "min_us 400 is out of range");
    }

    #[test]
    fn pulse_above_2500us_is_rejected() {
        let toml = doc(&[Ch {
            max_us: 2600,
            ..Default::default()
        }]);
        assert_rejected(&toml, "max_us 2600 is out of range");
    }

    #[test]
    fn pulse_longer_than_the_pwm_period_is_rejected() {
        // 400 Hz → prescale 14 → 2457 µs period, so a 2500 µs pulse would run
        // into the next cycle (P7: never let a pulse exceed the period).
        let toml = doc(&[Ch {
            max_us: 2500,
            ..Default::default()
        }])
        .replace("frequency_hz = 50", "frequency_hz = 400");
        assert_rejected(&toml, "exceeds the 2457 us PWM period at 400 Hz");
    }

    #[test]
    fn min_above_neutral_is_rejected() {
        let toml = doc(&[Ch {
            min_us: 1600,
            ..Default::default()
        }]);
        assert_rejected(&toml, "min_us <= neutral_us <= max_us");
    }

    #[test]
    fn neutral_above_max_is_rejected() {
        let toml = doc(&[Ch {
            neutral_us: 2100,
            ..Default::default()
        }]);
        assert_rejected(&toml, "min_us <= neutral_us <= max_us");
    }

    #[test]
    fn min_above_max_is_rejected() {
        let toml = doc(&[Ch {
            min_us: 2000,
            neutral_us: 1000,
            ..Default::default()
        }]);
        assert_rejected(&toml, "min_us <= neutral_us <= max_us");
    }

    #[test]
    fn zero_max_step_is_rejected() {
        // A zero step can never reach the target.
        let toml = doc(&[Ch {
            max_step_us: 0,
            ..Default::default()
        }]);
        assert_rejected(&toml, "max_step_us 0 is out of range");
    }

    #[test]
    fn max_step_above_500us_is_rejected() {
        // 500 µs is the whole centre→full deflection: a bigger step is not a
        // slew limit at all.
        let toml = doc(&[Ch {
            max_step_us: 501,
            ..Default::default()
        }]);
        assert_rejected(&toml, "max_step_us 501 is out of range");
    }

    #[test]
    fn duplicate_pwm_channel_is_rejected() {
        let toml = doc(&[
            Ch::default(),
            Ch {
                mavlink_channel: 3,
                ..Default::default()
            },
        ]);
        assert_rejected(&toml, "duplicate pwm_channel 0");
    }

    #[test]
    fn duplicate_mavlink_channel_is_rejected() {
        let toml = doc(&[
            Ch::default(),
            Ch {
                pwm_channel: 1,
                ..Default::default()
            },
        ]);
        assert_rejected(&toml, "duplicate mavlink_channel 1");
    }

    #[test]
    fn empty_channel_list_is_rejected() {
        // Missing key (serde's own error) and present-but-empty (our check).
        assert_rejected(&doc_with(""), "channel");
        // `channel = []` is a top-level key, so it must precede the tables.
        assert_rejected(&format!("channel = []\n{}", doc_with("")), "no [[channel]]");
    }

    #[test]
    fn i2c_address_out_of_range_is_rejected() {
        let toml = doc(&[Ch::default()]).replace("address = 0x40", "address = 0x80");
        assert_rejected(&toml, "i2c.address 0x80 is out of range");
    }

    #[test]
    fn zero_mav_port_is_rejected() {
        let toml = doc(&[Ch::default()]).replace("port = 14550", "port = 0");
        assert_rejected(&toml, "mav.port 0");
    }

    #[test]
    fn unknown_keys_are_rejected() {
        // Stale keys must not pass silently: `[controls]` was removed in
        // Step 3, and `prescale`/`max_step` are pre-Step-5 names.
        let with_controls = format!(
            "[controls]\nsteering = 0\nthrottle = 1\n\n{}",
            doc(&[Ch::default()])
        );
        assert_rejected(&with_controls, "controls");

        let with_prescale = doc(&[Ch::default()]).replace("frequency_hz = 50", "prescale = 110");
        assert_rejected(&with_prescale, "prescale");

        let with_counts_typo = doc(&[Ch::default()]).replace("max_step_us = 80", "max_step = 80");
        assert_rejected(&with_counts_typo, "max_step");
    }
}
