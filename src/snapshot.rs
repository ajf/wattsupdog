//! Decoded view of the generator: everything the HTTP surface renders.
//!
//! Decode formulas are the Evo2 air-cooled paths from docs/evo2-protocol.md
//! §3; the golden test at the bottom reproduces the live readings genmon
//! reported during the 2026-08-27 outage.

use crate::registers::{RawRegisters, rated_watts, reg};
use crate::state::{EngineState, LedState, SwitchState, alarm_name};
use serde::{Deserialize, Serialize};

/// Nominal line voltage for the Evo2 air-cooled single-phase units; used
/// only for the current out-of-bounds clamp (protocol §3.5).
const NOMINAL_LINE_VOLTS: f64 = 240.0;

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Identity {
    pub model_id: u16,
    pub rated_watts: Option<u32>,
    pub serial: Option<String>,
    pub firmware: String,
    pub hardware: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Alarm {
    pub code: u16,
    pub name: Option<&'static str>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct ServiceDue {
    pub hours_remaining: u16,
    pub due_epoch_seconds: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ExerciseFrequency {
    Weekly,
    Biweekly,
    Monthly,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Exercise {
    pub frequency: ExerciseFrequency,
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    pub quiet: bool,
}

/// One decoded generator state. All fields are Options: a register that has
/// not been read (or failed validation) simply isn't reported.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct Snapshot {
    pub identity: Option<Identity>,
    pub switch_state: Option<SwitchState>,
    pub engine_state: Option<EngineState>,
    pub led_state: Option<LedState>,
    pub alarm: Option<Alarm>,
    pub last_alarm_code: Option<u16>,
    pub rpm: Option<u16>,
    pub frequency_hertz: Option<f64>,
    pub utility_volts: Option<u16>,
    pub output_volts: Option<u16>,
    pub battery_volts: Option<f64>,
    pub battery_charger_amps: Option<f64>,
    pub ambient_fahrenheit: Option<u16>,
    pub leg1_amps: Option<f64>,
    pub leg2_amps: Option<f64>,
    pub output_amps: Option<f64>,
    pub output_watts: Option<f64>,
    pub utility_threshold_volts: Option<u16>,
    pub utility_pickup_volts: Option<u16>,
    pub startup_delay_seconds: Option<u16>,
    pub run_hours: Option<u32>,
    pub activation_hours: Option<u16>,
    pub service_a: Option<ServiceDue>,
    pub service_b: Option<ServiceDue>,
    pub battery_check_epoch_seconds: Option<u64>,
    pub exercise: Option<Exercise>,
}

impl Snapshot {
    pub fn decode(raw: &RawRegisters) -> Self {
        let state = raw.u32(reg::STATE);
        let switch_state = state.map(SwitchState::from_reg0001);
        let engine_state = state.map(EngineState::from_reg0001);

        let mut snap = Self {
            identity: Self::decode_identity(raw),
            switch_state,
            engine_state,
            led_state: raw.u16(reg::LED_STATE).map(LedState::from_reg0062),
            alarm: state.and_then(|v| {
                let code = (v & 0xFFFF) as u16;
                (switch_state == Some(SwitchState::InAlarm)).then_some(Alarm {
                    code,
                    name: alarm_name(code),
                })
            }),
            last_alarm_code: raw.u16(reg::LAST_ALARM_CODE),
            rpm: raw.u16(reg::RPM),
            // Evo air-cooled reports whole Hz (divisor 1.0) — §3.7.
            frequency_hertz: raw.u16(reg::FREQUENCY).map(f64::from),
            utility_volts: raw.u16(reg::UTILITY_VOLTS),
            output_volts: raw.u16(reg::OUTPUT_VOLTS),
            battery_volts: raw.u16(reg::BATTERY_VOLTS).map(|v| f64::from(v) / 10.0),
            battery_charger_amps: raw
                .u16(reg::CHARGER_MILLIAMPS)
                .map(|ma| f64::from(ma) / 1000.0),
            ambient_fahrenheit: raw.u16(reg::AMBIENT_TEMP_F),
            utility_threshold_volts: raw.u16(reg::THRESHOLD_VOLTS),
            utility_pickup_volts: raw.u16(reg::PICKUP_VOLTS),
            startup_delay_seconds: raw.u16(reg::STARTUP_DELAY),
            run_hours: raw.u32(reg::RUN_HOURS),
            activation_hours: raw.u16(reg::ACTIVATION_HOURS),
            service_a: Self::decode_service(raw, reg::SERVICE_A_HOURS, reg::SERVICE_A_DATE),
            service_b: Self::decode_service(raw, reg::SERVICE_B_HOURS, reg::SERVICE_B_DATE),
            battery_check_epoch_seconds: raw
                .u16(reg::BATTERY_CHECK_DATE)
                .map(|days| u64::from(days) * 86_400),
            exercise: Self::decode_exercise(raw),
            ..Self::default()
        };
        snap.decode_currents(raw);
        snap
    }

    fn decode_identity(raw: &RawRegisters) -> Option<Identity> {
        let version = raw.u16(reg::FW_HW_VERSION)?;
        let model_id = raw.u16(reg::MODEL_ID)?;
        Some(Identity {
            model_id,
            rated_watts: rated_watts(model_id),
            serial: raw.ascii(reg::SERIAL_NUMBER),
            firmware: format!("V{:.2}", f64::from(version & 0xFF) / 100.0),
            hardware: format!("V{:.2}", f64::from(version >> 8) / 100.0),
        })
    }

    fn decode_service(
        raw: &RawRegisters,
        hours: crate::proto::Reg,
        date: crate::proto::Reg,
    ) -> Option<ServiceDue> {
        Some(ServiceDue {
            hours_remaining: raw.u16(hours)?,
            due_epoch_seconds: u64::from(raw.u16(date)?) * 86_400,
        })
    }

    fn decode_exercise(raw: &RawRegisters) -> Option<Exercise> {
        let time = raw.u16(reg::EXERCISE_TIME)?;
        let day_quiet = raw.u16(reg::EXERCISE_DAY_QUIET)?;
        let frequency = match raw.u16(reg::EXERCISE_FREQUENCY)? & 0xFF {
            0x01 => ExerciseFrequency::Biweekly,
            0x02 => ExerciseFrequency::Monthly,
            _ => ExerciseFrequency::Weekly,
        };
        Some(Exercise {
            frequency,
            day: (day_quiet >> 8) as u8,
            hour: (time >> 8) as u8,
            minute: (time & 0xFF) as u8,
            quiet: day_quiet & 0x01 != 0,
        })
    }

    /// Air-cooled CT decode (§3.5): per-leg = raw/10, total = |Σ|/20 (the
    /// divisor folds the CT ÷10 scale and the two-leg average together).
    /// Currents only exist while the engine is active; the clamp only
    /// applies when the generator is actually producing voltage.
    fn decode_currents(&mut self, raw: &RawRegisters) {
        let active = self.engine_state.is_some_and(EngineState::engine_active);
        let (Some(ct1), Some(ct2)) = (raw.u16(reg::CURRENT_CT1), raw.u16(reg::CURRENT_CT2)) else {
            return;
        };
        if !active {
            return;
        }
        self.leg1_amps = Some(f64::from(ct1) / 10.0);
        self.leg2_amps = Some(f64::from(ct2) / 10.0);
        let mut total = f64::from(u32::from(ct1) + u32::from(ct2)) / 20.0;
        if self.output_volts.is_some_and(|v| v > 100) {
            let max_amps = self
                .identity
                .as_ref()
                .and_then(|i| i.rated_watts)
                .map(|w| f64::from(w) / NOMINAL_LINE_VOLTS);
            if let Some(max) = max_amps
                && total > max + 2.0
            {
                total = max;
            }
        }
        self.output_amps = Some(total);
        self.output_watts = self.output_volts.map(|volts| f64::from(volts) * total);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Register values captured from the live generator mid-outage
    /// (protocol §5 validation table).
    fn live_raw() -> RawRegisters {
        let mut raw = RawRegisters::default();
        raw.insert(reg::STATE, vec![0x00, 0x03, 0x00, 0x00]); // Running, Auto
        raw.insert(reg::RPM, vec![0x0E, 0x10]); // 3600
        raw.insert(reg::FREQUENCY, vec![0x00, 0x3C]); // 60
        raw.insert(reg::UTILITY_VOLTS, vec![0x00, 0x00]); // outage
        raw.insert(reg::BATTERY_VOLTS, vec![0x00, 0x89]); // 13.7
        raw.insert(reg::OUTPUT_VOLTS, vec![0x00, 0xEE]); // 238
        raw.insert(reg::CURRENT_CT1, vec![0x00, 0xC4]); // 19.6 A
        raw.insert(reg::CURRENT_CT2, vec![0x00, 0x5A]); // 9.0 A
        raw.insert(reg::CHARGER_MILLIAMPS, vec![0x05, 0xDC]); // 1500 mA
        raw.insert(reg::AMBIENT_TEMP_F, vec![0x00, 0x3E]); // 62 °F
        raw.insert(reg::LED_STATE, vec![0x01, 0x55]); // 'U'
        raw.insert(reg::RUN_HOURS, vec![0x00, 0x00, 0x00, 0xB6]); // 182
        raw.insert(reg::ACTIVATION_HOURS, vec![0xA7, 0x99]); // 42905
        raw.insert(reg::THRESHOLD_VOLTS, vec![0x00, 0x9C]); // 156
        raw.insert(reg::PICKUP_VOLTS, vec![0x00, 0xBE]); // 190
        raw.insert(reg::STARTUP_DELAY, vec![0x00, 0x05]);
        raw.insert(reg::FW_HW_VERSION, vec![0x65, 0x76]); // HW 1.01 / FW 1.18
        raw.insert(reg::MODEL_ID, vec![0x00, 0x15]); // 21 = 24 kW
        raw.insert(reg::PRODUCT_MODEL, vec![0x00, 0x15]);
        raw.insert(reg::SERIAL_NUMBER, b"3008505476".to_vec());
        raw
    }

    #[test]
    fn live_outage_snapshot_reproduces_genmon() {
        let snap = Snapshot::decode(&live_raw());
        assert_eq!(snap.switch_state, Some(SwitchState::Auto));
        assert_eq!(snap.engine_state, Some(EngineState::Running));
        assert_eq!(snap.led_state, Some(LedState::RunningNoAlarms));
        assert_eq!(snap.alarm, None);
        assert_eq!(snap.rpm, Some(3600));
        assert_eq!(snap.frequency_hertz, Some(60.0));
        assert_eq!(snap.utility_volts, Some(0));
        assert_eq!(snap.output_volts, Some(238));
        assert_eq!(snap.battery_volts, Some(13.7));
        assert_eq!(snap.battery_charger_amps, Some(1.5));
        assert_eq!(snap.ambient_fahrenheit, Some(62));
        assert_eq!(snap.leg1_amps, Some(19.6));
        assert_eq!(snap.leg2_amps, Some(9.0));
        // total = (196 + 90) / 20 = 14.3 A; power = 238 × 14.3 = 3403.4 W —
        // matching genmon's "Output Current 14.10–14.4 A / 3.36–3.43 kW" band.
        assert_eq!(snap.output_amps, Some(14.3));
        assert_eq!(snap.output_watts, Some(238.0 * 14.3));
        assert_eq!(snap.run_hours, Some(182));
        assert_eq!(snap.activation_hours, Some(42905));
        assert_eq!(snap.utility_threshold_volts, Some(156));
        assert_eq!(snap.utility_pickup_volts, Some(190));

        let id = snap.identity.expect("identity decoded");
        assert_eq!(id.firmware, "V1.18");
        assert_eq!(id.hardware, "V1.01");
        assert_eq!(id.rated_watts, Some(24_000));
        assert_eq!(id.serial.as_deref(), Some("3008505476"));
    }

    #[test]
    fn stopped_engine_reports_no_currents() {
        let mut raw = live_raw();
        raw.insert(reg::STATE, vec![0x00, 0x00, 0x00, 0x00]); // Off - Ready
        let snap = Snapshot::decode(&raw);
        assert_eq!(snap.output_amps, None);
        assert_eq!(snap.output_watts, None);
        assert_eq!(snap.leg1_amps, None);
    }

    #[test]
    fn overrange_current_clamps_to_rated() {
        let mut raw = live_raw();
        raw.insert(reg::CURRENT_CT1, vec![0x07, 0xD0]); // 2000 counts
        raw.insert(reg::CURRENT_CT2, vec![0x07, 0xD0]);
        let snap = Snapshot::decode(&raw);
        // (2000+2000)/20 = 200 A > 24000/240 + 2 → clamped to 100 A.
        assert_eq!(snap.output_amps, Some(100.0));
    }

    #[test]
    fn alarm_is_reported_when_in_alarm() {
        let mut raw = live_raw();
        raw.insert(reg::STATE, vec![0x00, 0x08, 0x00, 0x0A]); // stopped, low oil
        let snap = Snapshot::decode(&raw);
        assert_eq!(
            snap.alarm,
            Some(Alarm {
                code: 0x0A,
                name: Some("Low Oil Pressure")
            })
        );
    }
}
