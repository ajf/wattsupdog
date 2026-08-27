//! Register catalog for the Evolution 2.0 air-cooled controller
//! (docs/evo2-protocol.md §3) and the raw-value store the poller fills.

use crate::proto::{Reg, Words};
use std::collections::HashMap;

pub mod reg {
    use crate::proto::Reg;

    pub const PRODUCT_MODEL: Reg = Reg(0x0000);
    pub const STATE: Reg = Reg(0x0001); // 32-bit switch/engine/alarm bitfield
    pub const INDEX_COMMAND: Reg = Reg(0x0003); // write: triggers indexed command
    pub const INDEX_VALUE: Reg = Reg(0x0004); // write: stages a command parameter
    pub const EXERCISE_TIME: Reg = Reg(0x0005);
    pub const EXERCISE_DAY_QUIET: Reg = Reg(0x0006);
    pub const RPM: Reg = Reg(0x0007);
    pub const FREQUENCY: Reg = Reg(0x0008);
    pub const UTILITY_VOLTS: Reg = Reg(0x0009);
    pub const BATTERY_VOLTS: Reg = Reg(0x000A);
    pub const RUN_HOURS: Reg = Reg(0x000B); // 32-bit
    pub const CLOCK_HHMM: Reg = Reg(0x000E);
    pub const CLOCK_MMDD: Reg = Reg(0x000F);
    pub const CLOCK_DOW_YEAR: Reg = Reg(0x0010);
    pub const THRESHOLD_VOLTS: Reg = Reg(0x0011);
    pub const OUTPUT_VOLTS: Reg = Reg(0x0012);
    pub const MODEL_ID: Reg = Reg(0x0019);
    pub const SERVICE_A_HOURS: Reg = Reg(0x001A);
    pub const SERVICE_A_DATE: Reg = Reg(0x001B);
    pub const SERVICE_B_HOURS: Reg = Reg(0x001E);
    pub const SERVICE_B_DATE: Reg = Reg(0x001F);
    pub const BATTERY_CHECK_DATE: Reg = Reg(0x0022);
    pub const FW_HW_VERSION: Reg = Reg(0x002A);
    pub const STARTUP_DELAY: Reg = Reg(0x002B);
    pub const EXERCISE_WRITE_TIME: Reg = Reg(0x002C);
    pub const EXERCISE_FREQUENCY: Reg = Reg(0x002D);
    pub const EXERCISE_WRITE_DAY: Reg = Reg(0x002E);
    pub const QUIET_MODE: Reg = Reg(0x002F);
    pub const ACTIVATION_HOURS: Reg = Reg(0x0054);
    pub const LED_STATE: Reg = Reg(0x0062);
    pub const SERIAL_NUMBER: Reg = Reg(0x01F4); // 5 words, ASCII
    pub const PICKUP_VOLTS: Reg = Reg(0x023B);
    pub const AMBIENT_TEMP_F: Reg = Reg(0x05ED);
    pub const CHARGER_MILLIAMPS: Reg = Reg(0x05EE);
    pub const LAST_ALARM_CODE: Reg = Reg(0x05F1);
    pub const CURRENT_CT1: Reg = Reg(0x05F4);
    pub const CURRENT_CT2: Reg = Reg(0x05F5);
}

/// One register the poller reads: address + width.
#[derive(Debug, Clone, Copy)]
pub struct RegSpec {
    pub reg: Reg,
    pub words: Words,
}

const fn spec(reg: Reg, words: u8) -> RegSpec {
    RegSpec {
        reg,
        words: Words(words),
    }
}

/// Fast group: telemetry that moves while the engine runs (design §5).
pub const FAST_GROUP: &[RegSpec] = &[
    spec(reg::STATE, 2),
    spec(reg::RPM, 1),
    spec(reg::FREQUENCY, 1),
    spec(reg::UTILITY_VOLTS, 1),
    spec(reg::BATTERY_VOLTS, 1),
    spec(reg::OUTPUT_VOLTS, 1),
    spec(reg::CURRENT_CT1, 1),
    spec(reg::CURRENT_CT2, 1),
    spec(reg::CHARGER_MILLIAMPS, 1),
    spec(reg::AMBIENT_TEMP_F, 1),
    spec(reg::LED_STATE, 1),
];

/// Slow group: counters, schedules, and thresholds that drift in hours.
pub const SLOW_GROUP: &[RegSpec] = &[
    spec(reg::RUN_HOURS, 2),
    spec(reg::ACTIVATION_HOURS, 1),
    spec(reg::SERVICE_A_HOURS, 1),
    spec(reg::SERVICE_A_DATE, 1),
    spec(reg::SERVICE_B_HOURS, 1),
    spec(reg::SERVICE_B_DATE, 1),
    spec(reg::BATTERY_CHECK_DATE, 1),
    spec(reg::THRESHOLD_VOLTS, 1),
    spec(reg::PICKUP_VOLTS, 1),
    spec(reg::STARTUP_DELAY, 1),
    spec(reg::EXERCISE_TIME, 1),
    spec(reg::EXERCISE_DAY_QUIET, 1),
    spec(reg::EXERCISE_FREQUENCY, 1),
    spec(reg::EXERCISE_WRITE_DAY, 1),
    spec(reg::LAST_ALARM_CODE, 1),
];

/// Static group: identity, read at startup until every value validates.
pub const STATIC_GROUP: &[RegSpec] = &[
    spec(reg::PRODUCT_MODEL, 1),
    spec(reg::MODEL_ID, 1),
    spec(reg::FW_HW_VERSION, 1),
    spec(reg::SERIAL_NUMBER, 5),
];

/// Raw register payloads as read off the wire (big-endian bytes per word).
#[derive(Debug, Default, Clone)]
pub struct RawRegisters {
    values: HashMap<Reg, Vec<u8>>,
}

impl RawRegisters {
    pub fn insert(&mut self, reg: Reg, payload: Vec<u8>) {
        self.values.insert(reg, payload);
    }

    pub fn bytes(&self, reg: Reg) -> Option<&[u8]> {
        self.values.get(&reg).map(Vec::as_slice)
    }

    /// Value of a single-word register.
    pub fn u16(&self, reg: Reg) -> Option<u16> {
        match self.bytes(reg)? {
            [hi, lo] => Some(u16::from_be_bytes([*hi, *lo])),
            _ => None,
        }
    }

    /// Value of a two-word (32-bit) register.
    pub fn u32(&self, reg: Reg) -> Option<u32> {
        match self.bytes(reg)? {
            [a, b, c, d] => Some(u32::from_be_bytes([*a, *b, *c, *d])),
            _ => None,
        }
    }

    /// ASCII string register (serial number): bytes up to the first NUL.
    /// A payload starting 0xFF means a replaced controller with no serial
    /// programmed (protocol §4.1) — reported as None.
    pub fn ascii(&self, reg: Reg) -> Option<String> {
        let bytes = self.bytes(reg)?;
        if bytes.first() == Some(&0xFF) {
            return None;
        }
        let text: String = bytes
            .iter()
            .take_while(|&&b| b != 0)
            .map(|&b| b as char)
            .collect();
        text.chars().all(|c| c.is_ascii_graphic()).then_some(text)
    }
}

/// Nominal ratings by model ID (`ModelLookUp_EvoAC2`). Only the IDs we can
/// verify are listed; unknown IDs simply yield no rated-watts metric.
pub fn rated_watts(model_id: u16) -> Option<u32> {
    match model_id {
        21 => Some(24_000), // Guardian 24 kW (validated on the live unit)
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn u16_and_u32_decode() {
        let mut raw = RawRegisters::default();
        raw.insert(reg::BATTERY_VOLTS, vec![0x00, 0x89]);
        raw.insert(reg::RUN_HOURS, vec![0x00, 0x00, 0x00, 0xB6]);
        assert_eq!(raw.u16(reg::BATTERY_VOLTS), Some(0x0089));
        assert_eq!(raw.u32(reg::RUN_HOURS), Some(182));
        assert_eq!(raw.u16(reg::RUN_HOURS), None, "width mismatch is None");
    }

    #[test]
    fn serial_number_ascii() {
        let mut raw = RawRegisters::default();
        // Live unit serial 3008505476 (protocol §4.1).
        raw.insert(reg::SERIAL_NUMBER, b"3008505476".to_vec());
        assert_eq!(raw.ascii(reg::SERIAL_NUMBER), Some("3008505476".into()));
    }

    #[test]
    fn replaced_controller_serial_is_none() {
        let mut raw = RawRegisters::default();
        raw.insert(reg::SERIAL_NUMBER, vec![0xFF; 10]);
        assert_eq!(raw.ascii(reg::SERIAL_NUMBER), None);
    }
}
