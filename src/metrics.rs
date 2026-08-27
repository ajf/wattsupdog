//! Prometheus text rendering. Metric names are the stable API (design §6);
//! changing one is a breaking change for the dashboards.

use crate::bus::CommStats;
use crate::poller::{PollIntervals, Published};
use crate::state::{EngineState, LedState, SwitchState};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::sync::Mutex;
use std::sync::atomic::Ordering;
use std::time::UNIX_EPOCH;

/// Outcome counters for control commands, keyed (command, result).
#[derive(Debug, Default)]
pub struct CommandStats {
    counts: Mutex<BTreeMap<(&'static str, &'static str), u64>>,
}

impl CommandStats {
    pub fn record(&self, command: &'static str, result: &'static str) {
        let mut counts = self.counts.lock().expect("command stats mutex");
        *counts.entry((command, result)).or_insert(0) += 1;
    }
}

const ALL_SWITCH: &[SwitchState] = &[
    SwitchState::Auto,
    SwitchState::Off,
    SwitchState::OffRemote,
    SwitchState::Manual,
    SwitchState::TwoWireStop,
    SwitchState::InAlarm,
];

const ALL_ENGINE: &[EngineState] = &[
    EngineState::OffReady,
    EngineState::StartupDelay,
    EngineState::Cranking,
    EngineState::Running,
    EngineState::Exercising,
    EngineState::CoolingDown,
    EngineState::RunningInWarning,
    EngineState::StoppedInAlarm,
    EngineState::Stopped,
    EngineState::StoppedInWarning,
    EngineState::CrankingPaused,
    EngineState::CrankingInWarning,
    EngineState::CrankingInAlarm,
    EngineState::OffRemoteSwitch,
    EngineState::FirmwareUpdate,
    EngineState::Unknown,
];

const ALL_LED: &[LedState] = &[
    LedState::ReadyToRun,
    LedState::NotRunningAlarmsActive,
    LedState::SwitchOffOrAlarms,
    LedState::RunningNoAlarms,
    LedState::RunningWithWarnings,
    LedState::Unknown,
];

pub fn render(
    published: &Published,
    intervals: PollIntervals,
    comm: &CommStats,
    commands: &CommandStats,
) -> String {
    let mut out = String::with_capacity(4096);
    let snap = &published.snapshot;

    gauge(
        &mut out,
        "generac_up",
        "1 when the fast register group succeeded within 3 intervals",
        &[],
        f64::from(u8::from(published.up(intervals))),
    );

    if let Some(id) = &snap.identity {
        gauge(
            &mut out,
            "generac_info",
            "Controller identity",
            &[
                ("model_id", id.model_id.to_string()),
                ("serial", id.serial.clone().unwrap_or_default()),
                ("firmware", id.firmware.clone()),
                ("hardware", id.hardware.clone()),
            ],
            1.0,
        );
        if let Some(watts) = id.rated_watts {
            gauge(
                &mut out,
                "generac_rated_watts",
                "Nameplate rating",
                &[],
                f64::from(watts),
            );
        }
    }

    if let Some(current) = snap.switch_state {
        enum_metric(
            &mut out,
            "generac_switch_state",
            "Front-panel switch position",
            ALL_SWITCH,
            |s| s.label(),
            |s| s == current,
        );
    }
    if let Some(current) = snap.engine_state {
        enum_metric(
            &mut out,
            "generac_engine_state",
            "Engine state from reg 0001",
            ALL_ENGINE,
            |s| s.label(),
            |s| s == current,
        );
        gauge(
            &mut out,
            "generac_engine_running",
            "1 while cranking or running",
            &[],
            f64::from(u8::from(current.is_running())),
        );
    }
    if let Some(current) = snap.led_state {
        enum_metric(
            &mut out,
            "generac_generator_state",
            "Generator State LED (reg 0062)",
            ALL_LED,
            |s| s.label(),
            |s| s == current,
        );
    }

    gauge(
        &mut out,
        "generac_alarm_active",
        "1 when the controller reports an alarm",
        &[],
        f64::from(u8::from(snap.alarm.is_some())),
    );
    if let Some(alarm) = snap.alarm {
        gauge(
            &mut out,
            "generac_alarm_code",
            "Active alarm code (low 16 of reg 0001)",
            &[],
            f64::from(alarm.code),
        );
    }
    opt(
        &mut out,
        "generac_last_alarm_code",
        "Last alarm code (reg 05f1)",
        snap.last_alarm_code.map(f64::from),
    );

    opt(
        &mut out,
        "generac_utility_volts",
        "Utility line voltage",
        snap.utility_volts.map(f64::from),
    );
    opt(
        &mut out,
        "generac_utility_threshold_volts",
        "Utility dropout threshold",
        snap.utility_threshold_volts.map(f64::from),
    );
    opt(
        &mut out,
        "generac_utility_pickup_volts",
        "Utility pickup voltage",
        snap.utility_pickup_volts.map(f64::from),
    );
    opt(
        &mut out,
        "generac_output_volts",
        "Generator output voltage",
        snap.output_volts.map(f64::from),
    );
    opt(
        &mut out,
        "generac_output_frequency_hertz",
        "Generator output frequency",
        snap.frequency_hertz,
    );
    opt(
        &mut out,
        "generac_rpm",
        "Engine RPM",
        snap.rpm.map(f64::from),
    );
    if let Some(amps) = snap.leg1_amps {
        gauge(
            &mut out,
            "generac_leg_current_amps",
            "Per-leg output current",
            &[("leg", "L1".into())],
            amps,
        );
    }
    if let Some(amps) = snap.leg2_amps {
        // TYPE/HELP already emitted with L1; write the sample directly.
        sample(
            &mut out,
            "generac_leg_current_amps",
            &[("leg", "L2".into())],
            amps,
        );
    }
    opt(
        &mut out,
        "generac_output_current_amps",
        "Total output current",
        snap.output_amps,
    );
    opt(
        &mut out,
        "generac_output_power_watts",
        "Computed output power (V × A)",
        snap.output_watts,
    );
    opt(
        &mut out,
        "generac_battery_volts",
        "Battery voltage",
        snap.battery_volts,
    );
    opt(
        &mut out,
        "generac_battery_charger_amps",
        "Battery charger current",
        snap.battery_charger_amps,
    );
    opt(
        &mut out,
        "generac_ambient_temp_fahrenheit",
        "Ambient temperature sensor",
        snap.ambient_fahrenheit.map(f64::from),
    );
    opt(
        &mut out,
        "generac_startup_delay_seconds",
        "Configured startup delay",
        snap.startup_delay_seconds.map(f64::from),
    );

    if let Some(hours) = snap.run_hours {
        counter(
            &mut out,
            "generac_run_hours_total",
            "Lifetime engine run hours",
            f64::from(hours),
        );
    }
    opt(
        &mut out,
        "generac_time_since_activation_hours",
        "Hours since controller activation",
        snap.activation_hours.map(f64::from),
    );

    let services = [("A", snap.service_a), ("B", snap.service_b)];
    services
        .iter()
        .filter_map(|(name, s)| s.map(|s| (*name, s)))
        .for_each(|(name, due)| {
            sample_with_meta(
                &mut out,
                "generac_service_due_hours",
                "Run hours until scheduled service",
                "gauge",
                &[("service", name.into())],
                f64::from(due.hours_remaining),
            );
            sample_with_meta(
                &mut out,
                "generac_service_due_timestamp_seconds",
                "Scheduled service due date",
                "gauge",
                &[("service", name.into())],
                due.due_epoch_seconds as f64,
            );
        });
    if let Some(epoch) = snap.battery_check_epoch_seconds {
        sample_with_meta(
            &mut out,
            "generac_service_due_timestamp_seconds",
            "Scheduled service due date",
            "gauge",
            &[("service", "battery".into())],
            epoch as f64,
        );
    }

    for (kind, value) in [
        ("crc", comm.crc_errors.load(Ordering::Relaxed)),
        ("timeout", comm.timeouts.load(Ordering::Relaxed)),
        ("frame", comm.frame_errors.load(Ordering::Relaxed)),
        ("exception_ack", comm.ack_exceptions.load(Ordering::Relaxed)),
        (
            "exception_other",
            comm.other_exceptions.load(Ordering::Relaxed),
        ),
    ] {
        sample_with_meta(
            &mut out,
            "generac_comm_errors_total",
            "Modbus transaction errors",
            "counter",
            &[("kind", kind.into())],
            value as f64,
        );
    }
    counter(
        &mut out,
        "generac_comm_transactions_total",
        "Modbus transactions attempted",
        comm.transactions.load(Ordering::Relaxed) as f64,
    );
    counter(
        &mut out,
        "generac_unlock_sequences_total",
        "Evo2 unlock sequences sent to recover from an ACK-exception lockout",
        comm.unlock_sequences.load(Ordering::Relaxed) as f64,
    );

    for (group, at) in [
        ("fast", published.fast_ok_at),
        ("slow", published.slow_ok_at),
    ] {
        if let Some(epoch) = at.and_then(|t| t.duration_since(UNIX_EPOCH).ok()) {
            sample_with_meta(
                &mut out,
                "generac_poll_last_success_timestamp_seconds",
                "Last fully-successful poll per group",
                "gauge",
                &[("group", group.into())],
                epoch.as_secs_f64(),
            );
        }
    }

    commands
        .counts
        .lock()
        .expect("command stats mutex")
        .iter()
        .for_each(|((command, result), count)| {
            sample_with_meta(
                &mut out,
                "generac_commands_total",
                "Control commands processed",
                "counter",
                &[("command", (*command).into()), ("result", (*result).into())],
                *count as f64,
            );
        });

    out
}

fn enum_metric<T: Copy>(
    out: &mut String,
    name: &str,
    help: &str,
    all: &[T],
    label: impl Fn(T) -> &'static str,
    is_current: impl Fn(T) -> bool,
) {
    meta(out, name, help, "gauge");
    all.iter().for_each(|&s| {
        sample(
            out,
            name,
            &[("state", label(s).into())],
            f64::from(u8::from(is_current(s))),
        );
    });
}

fn opt(out: &mut String, name: &str, help: &str, value: Option<f64>) {
    if let Some(v) = value {
        gauge(out, name, help, &[], v);
    }
}

fn gauge(out: &mut String, name: &str, help: &str, labels: &[(&str, String)], value: f64) {
    sample_with_meta(out, name, help, "gauge", labels, value);
}

fn counter(out: &mut String, name: &str, help: &str, value: f64) {
    sample_with_meta(out, name, help, "counter", &[], value);
}

fn sample_with_meta(
    out: &mut String,
    name: &str,
    help: &str,
    kind: &str,
    labels: &[(&str, String)],
    value: f64,
) {
    // Repeated TYPE/HELP lines for the same metric are tolerated by
    // Prometheus only if identical, which ours are; suppress duplicates
    // anyway to keep the exposition clean.
    if !out.contains(&format!("# TYPE {name} ")) {
        meta(out, name, help, kind);
    }
    sample(out, name, labels, value);
}

fn meta(out: &mut String, name: &str, help: &str, kind: &str) {
    let _ = writeln!(out, "# HELP {name} {help}");
    let _ = writeln!(out, "# TYPE {name} {kind}");
}

fn sample(out: &mut String, name: &str, labels: &[(&str, String)], value: f64) {
    let _ = write!(out, "{name}");
    if !labels.is_empty() {
        let rendered: Vec<String> = labels
            .iter()
            .map(|(k, v)| format!("{k}=\"{}\"", v.replace('\\', "\\\\").replace('"', "\\\"")))
            .collect();
        let _ = write!(out, "{{{}}}", rendered.join(","));
    }
    let _ = writeln!(out, " {value}");
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::registers::{RawRegisters, reg};
    use crate::snapshot::Snapshot;
    use std::time::SystemTime;

    fn published() -> Published {
        let mut raw = RawRegisters::default();
        raw.insert(reg::STATE, vec![0x00, 0x03, 0x00, 0x00]);
        raw.insert(reg::UTILITY_VOLTS, vec![0x00, 0x00]);
        raw.insert(reg::OUTPUT_VOLTS, vec![0x00, 0xEE]);
        raw.insert(reg::CURRENT_CT1, vec![0x00, 0xC4]);
        raw.insert(reg::CURRENT_CT2, vec![0x00, 0x5A]);
        raw.insert(reg::BATTERY_VOLTS, vec![0x00, 0x89]);
        Published {
            snapshot: Snapshot::decode(&raw),
            fast_ok_at: Some(SystemTime::now()),
            slow_ok_at: None,
            static_ok: false,
        }
    }

    fn intervals() -> PollIntervals {
        PollIntervals {
            fast: std::time::Duration::from_secs(2),
            slow: std::time::Duration::from_secs(60),
        }
    }

    #[test]
    fn renders_core_metrics() {
        let comm = CommStats::default();
        let commands = CommandStats::default();
        commands.record("start", "ok");
        let text = render(&published(), intervals(), &comm, &commands);

        assert!(text.contains("generac_up 1"));
        assert!(text.contains("generac_engine_state{state=\"running\"} 1"));
        assert!(text.contains("generac_engine_state{state=\"off_ready\"} 0"));
        assert!(text.contains("generac_switch_state{state=\"auto\"} 1"));
        assert!(text.contains("generac_utility_volts 0"));
        assert!(text.contains("generac_output_volts 238"));
        assert!(text.contains("generac_leg_current_amps{leg=\"L1\"} 19.6"));
        assert!(text.contains("generac_leg_current_amps{leg=\"L2\"} 9"));
        assert!(text.contains("generac_output_power_watts 3403."));
        assert!(text.contains("generac_battery_volts 13.7"));
        assert!(text.contains("generac_commands_total{command=\"start\",result=\"ok\"} 1"));
        assert!(text.contains("# TYPE generac_comm_errors_total counter"));
    }

    #[test]
    fn stale_fast_group_reports_down() {
        let mut p = published();
        p.fast_ok_at = Some(SystemTime::now() - std::time::Duration::from_secs(60));
        let text = render(
            &p,
            intervals(),
            &CommStats::default(),
            &CommandStats::default(),
        );
        assert!(text.contains("generac_up 0"));
    }

    #[test]
    fn type_lines_are_not_duplicated() {
        let text = render(
            &published(),
            intervals(),
            &CommStats::default(),
            &CommandStats::default(),
        );
        let count = text.matches("# TYPE generac_leg_current_amps ").count();
        assert_eq!(count, 1);
    }
}
