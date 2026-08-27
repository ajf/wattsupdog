//! Controller commands (docs/evo2-protocol.md §6).
//!
//! Remote actions go through the indexed-register mechanism: optionally
//! stage a parameter into reg 0004, then write the command code to reg
//! 0003 — that second write triggers the action, so ordering inside the
//! batch is load-bearing. Quiet mode, exercise schedule, and the clock
//! write their registers directly.

use crate::bus::WriteOp;
use crate::registers::reg;
use crate::snapshot::ExerciseFrequency;
use serde::Deserialize;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case", tag = "command")]
pub enum Command {
    Stop,
    Start,
    StartTransfer,
    StartExercise,
    ResetAlarm,
    PanelAuto,
    PanelManual,
    PanelOff,
    QuietMode {
        on: bool,
    },
    SetExercise {
        frequency: ExerciseFrequency,
        day: u8,
        hour: u8,
        minute: u8,
    },
    /// Sets the controller clock from the host clock.
    SetClock,
    /// Intended index codes for the maintenance resets. genmon's own
    /// implementation of these is buggy (its typo sends a stop instead), so
    /// these codes have likely never run on this unit — gated behind
    /// `control.allow_dangerous` until live-verified.
    ResetMaintTimer,
    ResetMaintAlarm,
}

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum CommandError {
    #[error("{0}")]
    Invalid(String),
    #[error("command requires control.allow_dangerous = true")]
    Dangerous,
}

/// Wall-clock fields for SetClock, passed in so this module stays pure.
#[derive(Debug, Clone, Copy)]
pub struct ClockFields {
    pub hour: u8,
    pub minute: u8,
    pub month: u8,
    pub day: u8,
    pub year: u16,
}

impl Command {
    pub fn label(self) -> &'static str {
        match self {
            Self::Stop => "stop",
            Self::Start => "start",
            Self::StartTransfer => "start_transfer",
            Self::StartExercise => "start_exercise",
            Self::ResetAlarm => "reset_alarm",
            Self::PanelAuto => "panel_auto",
            Self::PanelManual => "panel_manual",
            Self::PanelOff => "panel_off",
            Self::QuietMode { .. } => "quiet_mode",
            Self::SetExercise { .. } => "set_exercise",
            Self::SetClock => "set_clock",
            Self::ResetMaintTimer => "reset_maint_timer",
            Self::ResetMaintAlarm => "reset_maint_alarm",
        }
    }

    pub fn is_dangerous(self) -> bool {
        matches!(self, Self::ResetMaintTimer | Self::ResetMaintAlarm)
    }

    /// The exact register writes this command performs, in order.
    pub fn write_ops(self, clock: ClockFields) -> Result<Vec<WriteOp>, CommandError> {
        match self {
            Self::Stop => Ok(indexed(0x0000)),
            Self::Start => Ok(indexed(0x0001)),
            Self::StartTransfer => Ok(indexed(0x0002)),
            Self::StartExercise => Ok(indexed(0x0003)),
            Self::ResetAlarm => Ok(indexed(0x000D)),
            Self::PanelManual => Ok(indexed(0x000E)),
            Self::PanelAuto => Ok(indexed(0x000F)),
            Self::PanelOff => Ok(indexed(0x0010)),
            Self::ResetMaintAlarm => Ok(indexed(0x0008)),
            Self::ResetMaintTimer => Ok(indexed(0x0009)),
            Self::QuietMode { on } => Ok(vec![WriteOp {
                reg: reg::QUIET_MODE,
                data: vec![0x00, u8::from(on)],
            }]),
            Self::SetExercise {
                frequency,
                day,
                hour,
                minute,
            } => exercise_ops(frequency, day, hour, minute),
            Self::SetClock => Ok(vec![WriteOp {
                reg: reg::CLOCK_HHMM,
                data: vec![
                    clock.hour,
                    clock.minute,
                    clock.month,
                    clock.day,
                    // Day-of-week byte is always written as 0 (protocol §6.7).
                    0x00,
                    (clock.year.saturating_sub(2000) & 0xFF) as u8,
                ],
            }]),
        }
    }
}

/// Indexed command: the code goes to reg 0003; no parameter stage is needed
/// for any of the plain remote commands (protocol §6.4).
fn indexed(code: u16) -> Vec<WriteOp> {
    vec![WriteOp {
        reg: reg::INDEX_COMMAND,
        data: code.to_be_bytes().to_vec(),
    }]
}

fn exercise_ops(
    frequency: ExerciseFrequency,
    day: u8,
    hour: u8,
    minute: u8,
) -> Result<Vec<WriteOp>, CommandError> {
    if hour > 23 || minute > 59 {
        return Err(CommandError::Invalid(format!(
            "invalid time {hour:02}:{minute:02}"
        )));
    }
    let (freq_code, max_day) = match frequency {
        ExerciseFrequency::Weekly => (0x00u8, 6),
        ExerciseFrequency::Biweekly => (0x01, 6),
        ExerciseFrequency::Monthly => (0x02, 28),
    };
    if day > max_day {
        return Err(CommandError::Invalid(format!(
            "day {day} out of range for {frequency:?} (max {max_day})"
        )));
    }
    // Order per protocol §6.6: frequency, then day, then time.
    Ok(vec![
        WriteOp {
            reg: reg::EXERCISE_FREQUENCY,
            data: vec![0x00, freq_code],
        },
        WriteOp {
            reg: reg::EXERCISE_WRITE_DAY,
            data: vec![0x00, day],
        },
        WriteOp {
            reg: reg::EXERCISE_WRITE_TIME,
            data: vec![hour, minute],
        },
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::Reg;

    fn clock() -> ClockFields {
        ClockFields {
            hour: 15,
            minute: 30,
            month: 8,
            day: 27,
            year: 2026,
        }
    }

    #[test]
    fn remote_start_writes_index_register() {
        let ops = Command::Start.write_ops(clock()).expect("valid");
        assert_eq!(
            ops,
            vec![WriteOp {
                reg: Reg(0x0003),
                data: vec![0x00, 0x01]
            }]
        );
    }

    #[test]
    fn maint_resets_use_intended_codes_not_genmons_bug() {
        // genmon's typo sends index 0 (stop) for these; we send the codes
        // it *meant* to send.
        let timer = Command::ResetMaintTimer.write_ops(clock()).expect("valid");
        assert_eq!(timer[0].data, vec![0x00, 0x09]);
        let alarm = Command::ResetMaintAlarm.write_ops(clock()).expect("valid");
        assert_eq!(alarm[0].data, vec![0x00, 0x08]);
        assert!(Command::ResetMaintTimer.is_dangerous());
    }

    #[test]
    fn exercise_sequence_order_and_validation() {
        let ops = Command::SetExercise {
            frequency: ExerciseFrequency::Weekly,
            day: 2,
            hour: 11,
            minute: 15,
        }
        .write_ops(clock())
        .expect("valid");
        assert_eq!(
            ops.iter().map(|o| o.reg).collect::<Vec<_>>(),
            vec![Reg(0x002D), Reg(0x002E), Reg(0x002C)],
            "frequency, day, time — in that order"
        );
        assert_eq!(ops[2].data, vec![11, 15]);

        let bad = Command::SetExercise {
            frequency: ExerciseFrequency::Monthly,
            day: 30,
            hour: 11,
            minute: 0,
        }
        .write_ops(clock());
        assert!(matches!(bad, Err(CommandError::Invalid(_))));
    }

    #[test]
    fn set_clock_layout() {
        let ops = Command::SetClock.write_ops(clock()).expect("valid");
        assert_eq!(ops[0].reg, Reg(0x000E));
        assert_eq!(ops[0].data, vec![15, 30, 8, 27, 0x00, 26]);
    }

    #[test]
    fn quiet_mode_writes_002f_directly() {
        let ops = Command::QuietMode { on: true }
            .write_ops(clock())
            .expect("valid");
        assert_eq!(
            ops,
            vec![WriteOp {
                reg: Reg(0x002F),
                data: vec![0x00, 0x01]
            }]
        );
    }

    #[test]
    fn commands_deserialize_from_json() {
        let cmd: Command = serde_json::from_str(r#"{"command":"start_transfer"}"#).expect("parses");
        assert_eq!(cmd, Command::StartTransfer);
        let cmd: Command =
            serde_json::from_str(r#"{"command":"quiet_mode","on":true}"#).expect("parses");
        assert_eq!(cmd, Command::QuietMode { on: true });
    }
}
