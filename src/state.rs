//! Typed decode of the Evolution 2.0 state registers (protocol §3.3–3.4).

use serde::Serialize;

/// Front-panel switch position, from register 0001's low 16 bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SwitchState {
    Auto,
    Off,
    OffRemote,
    Manual,
    TwoWireStop,
    InAlarm,
}

impl SwitchState {
    pub fn from_reg0001(v: u32) -> Self {
        match v & 0xFFFF {
            0x0000 => Self::Auto,
            0x0007 => Self::Off,
            0x0006 => Self::Manual,
            0x0017 => Self::TwoWireStop,
            _ if v & 0x000F_0000 == 0x000F_0000 => Self::OffRemote,
            _ => Self::InAlarm,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::Off => "off",
            Self::OffRemote => "off_remote",
            Self::Manual => "manual",
            Self::TwoWireStop => "two_wire_stop",
            Self::InAlarm => "in_alarm",
        }
    }
}

/// Engine state, from register 0001 bits 16–20 (mask 0x001F0000).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum EngineState {
    OffReady,
    StartupDelay,
    Cranking,
    Running,
    Exercising,
    CoolingDown,
    RunningInWarning,
    StoppedInAlarm,
    Stopped,
    StoppedInWarning,
    CrankingPaused,
    CrankingInWarning,
    CrankingInAlarm,
    OffRemoteSwitch,
    FirmwareUpdate,
    Unknown,
}

impl EngineState {
    pub fn from_reg0001(v: u32) -> Self {
        match v & 0x001F_0000 {
            0x0000_0000 => Self::OffReady,
            0x0001_0000 => Self::StartupDelay,
            0x0002_0000 => Self::Cranking,
            0x0003_0000 => Self::Running,
            0x0004_0000 => Self::Exercising,
            0x0005_0000 => Self::CoolingDown,
            0x0006_0000 => Self::RunningInWarning,
            0x0008_0000 => Self::StoppedInAlarm,
            0x0009_0000 => Self::Stopped,
            0x000A_0000 => Self::StoppedInWarning,
            0x000B_0000 => Self::CrankingPaused,
            0x000D_0000 => Self::CrankingInWarning,
            0x000E_0000 => Self::CrankingInAlarm,
            0x000F_0000 => Self::OffRemoteSwitch,
            0x001F_0000 => Self::FirmwareUpdate,
            _ => Self::Unknown,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::OffReady => "off_ready",
            Self::StartupDelay => "startup_delay",
            Self::Cranking => "cranking",
            Self::Running => "running",
            Self::Exercising => "exercising",
            Self::CoolingDown => "cooling_down",
            Self::RunningInWarning => "running_in_warning",
            Self::StoppedInAlarm => "stopped_in_alarm",
            Self::Stopped => "stopped",
            Self::StoppedInWarning => "stopped_in_warning",
            Self::CrankingPaused => "cranking_paused",
            Self::CrankingInWarning => "cranking_in_warning",
            Self::CrankingInAlarm => "cranking_in_alarm",
            Self::OffRemoteSwitch => "off_remote_switch",
            Self::FirmwareUpdate => "firmware_update",
            Self::Unknown => "unknown",
        }
    }

    /// True for states where the engine is turning (or about to): genmon
    /// computes output current for any state not "Stopped"/"Off"-family.
    pub fn engine_active(self) -> bool {
        !matches!(
            self,
            Self::OffReady
                | Self::OffRemoteSwitch
                | Self::Stopped
                | Self::StoppedInAlarm
                | Self::StoppedInWarning
                | Self::Unknown
                | Self::FirmwareUpdate
        )
    }

    /// True when actually producing rotation (for the `engine_running` bool).
    pub fn is_running(self) -> bool {
        matches!(
            self,
            Self::Cranking
                | Self::CrankingPaused
                | Self::CrankingInWarning
                | Self::CrankingInAlarm
                | Self::Running
                | Self::RunningInWarning
                | Self::Exercising
                | Self::CoolingDown
        )
    }
}

/// "Generator State" LED register 0062 (protocol §3.4).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum LedState {
    ReadyToRun,
    NotRunningAlarmsActive,
    SwitchOffOrAlarms,
    RunningNoAlarms,
    RunningWithWarnings,
    Unknown,
}

impl LedState {
    pub fn from_reg0062(v: u16) -> Self {
        match (v & 0x00FF) as u8 {
            b'G' => Self::ReadyToRun,
            b'Y' => Self::NotRunningAlarmsActive,
            b'R' => Self::SwitchOffOrAlarms,
            b'U' => Self::RunningNoAlarms,
            b'N' => Self::RunningWithWarnings,
            _ => Self::Unknown,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::ReadyToRun => "ready_to_run",
            Self::NotRunningAlarmsActive => "not_running_alarms_active",
            Self::SwitchOffOrAlarms => "switch_off_or_alarms",
            Self::RunningNoAlarms => "running_no_alarms",
            Self::RunningWithWarnings => "running_with_warnings",
            Self::Unknown => "unknown",
        }
    }
}

/// Validity filter genmon applies to register 0001 before trusting it
/// (`Reg0001IsValid`): all bits outside the known switch/engine fields must
/// be zero, else the previous value is kept.
pub fn reg0001_is_valid(v: u32) -> bool {
    v & 0xFFF0_FFC0 == 0
}

/// Alarm-code → name table for Evo2 (protocol §3.3 `AlarmValues`).
pub fn alarm_name(code: u16) -> Option<&'static str> {
    Some(match code {
        0x01 => "Low Battery",
        0x02 => "High Temperature",
        0x03 => "Controller Fault",
        0x05 => "Low Fuel Pressure",
        0x08 => "Low Coolant",
        0x0A => "Low Oil Pressure",
        0x0B => "Overcrank",
        0x0C => "Overspeed",
        0x0D => "RPM Sense Loss",
        0x0F => "Change Oil & Filter",
        0x10 => "Inspect Air Filter",
        0x11 => "Change Air Filter",
        0x12 => "Check Spark Plugs",
        0x13 => "Change Spark Plugs",
        0x14 => "Check Battery",
        0x15 => "Underspeed",
        0x16 => "Change Coolant",
        0x18 => "Wiring Error",
        0x19 => "Check Engine",
        0x1A => "Missing Cam Pulse",
        0x1B => "Missing Crank Pulse",
        0x1C => "Throttle Failure",
        0x1D => "Over Voltage",
        0x1E => "Under Voltage",
        0x1F => "Service A Due",
        0x20 => "Service B Due",
        0x22 => "CANbus Error",
        0x23 => "Ignition Fault",
        0x24 => "Overload",
        0x27 => "Firmware Error-25",
        0x28 => "Fuse Problem",
        0x29 => "Battery Problem",
        0x2A => "Charger Warning",
        0x2B => "Charger Missing AC",
        0x2D => "Overload Cooldown",
        0x30 => "Ruptured Tank",
        0x31 => "Low Fuel Level",
        0x32 => "Low Fuel Pressure",
        0x34 => "Emergency Stop",
        0x38 => "Very Low Battery",
        0x72 => "No Rotation Warning",
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn live_running_auto_decodes() {
        // The generator is running an outage in Auto right now: engine
        // Running (0x0003xxxx), switch Auto (low 16 = 0).
        let v = 0x0003_0000;
        assert_eq!(SwitchState::from_reg0001(v), SwitchState::Auto);
        assert_eq!(EngineState::from_reg0001(v), EngineState::Running);
        assert!(reg0001_is_valid(v));
        assert!(EngineState::from_reg0001(v).is_running());
    }

    #[test]
    fn off_ready_decodes() {
        let v = 0x0000_0000;
        assert_eq!(SwitchState::from_reg0001(v), SwitchState::Auto);
        assert_eq!(EngineState::from_reg0001(v), EngineState::OffReady);
        assert!(!EngineState::from_reg0001(v).engine_active());
    }

    #[test]
    fn alarm_state_decodes() {
        // Stopped in alarm with Low Oil Pressure (0x0A).
        let v = 0x0008_000A;
        assert_eq!(SwitchState::from_reg0001(v), SwitchState::InAlarm);
        assert_eq!(EngineState::from_reg0001(v), EngineState::StoppedInAlarm);
        assert_eq!(alarm_name(0x0A), Some("Low Oil Pressure"));
    }

    #[test]
    fn validity_filter_rejects_garbage() {
        assert!(!reg0001_is_valid(0xDEAD_BEEF));
        assert!(reg0001_is_valid(0x0009_0000));
    }

    #[test]
    fn led_state_decodes() {
        // High byte 0x01 = fresh flag; low byte ASCII letter.
        assert_eq!(LedState::from_reg0062(0x0155), LedState::RunningNoAlarms);
        assert_eq!(LedState::from_reg0062(0x0147), LedState::ReadyToRun);
    }
}
