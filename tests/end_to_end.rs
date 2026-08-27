//! Full-stack test: the real bus executor and poller running against the
//! simulated Generac, asserting the decoded snapshot, the rendered
//! metrics, and a command round-trip whose effect shows up in the next
//! poll — exactly the loop the deployed daemon runs.

use std::sync::Arc;
use std::time::Duration;
use wattsupdog::bus::{self, CommStats};
use wattsupdog::command::{ClockFields, Command};
use wattsupdog::metrics::{self, CommandStats};
use wattsupdog::poller::{PollIntervals, Poller, Published, channel};
use wattsupdog::sim::{SimTransport, SimulatedGenerac};
use wattsupdog::snapshot::Snapshot;
use wattsupdog::state::{EngineState, SwitchState};

fn clock() -> ClockFields {
    ClockFields {
        hour: 12,
        minute: 0,
        month: 1,
        day: 1,
        year: 2026,
    }
}

async fn wait_for(
    rx: &mut tokio::sync::watch::Receiver<Published>,
    what: &str,
    predicate: impl Fn(&Published) -> bool,
) -> Published {
    tokio::time::timeout(Duration::from_secs(10), async {
        loop {
            if predicate(&rx.borrow()) {
                return rx.borrow().clone();
            }
            rx.changed().await.expect("poller alive");
        }
    })
    .await
    .unwrap_or_else(|_| panic!("timed out waiting for: {what}"))
}

fn snapshot_ready(p: &Published) -> bool {
    p.static_ok && p.fast_ok_at.is_some() && p.slow_ok_at.is_some()
}

#[tokio::test]
async fn poller_reproduces_the_live_outage_readings() {
    let comm = Arc::new(CommStats::default());
    let bus = bus::spawn(
        SimTransport::new(SimulatedGenerac::live_outage()),
        Arc::clone(&comm),
    );
    let intervals = PollIntervals {
        fast: Duration::from_millis(20),
        slow: Duration::from_millis(100),
    };
    let (tx, mut rx) = channel();
    let poller = tokio::spawn(Poller::new(bus.clone(), intervals, tx).run());

    let published = wait_for(&mut rx, "first full snapshot", snapshot_ready).await;
    let snap: &Snapshot = &published.snapshot;

    // The values genmon reported for the same (simulated) registers.
    assert_eq!(snap.switch_state, Some(SwitchState::Auto));
    assert_eq!(snap.engine_state, Some(EngineState::Running));
    assert_eq!(snap.rpm, Some(3600));
    assert_eq!(snap.frequency_hertz, Some(60.0));
    assert_eq!(snap.utility_volts, Some(0));
    assert_eq!(snap.output_volts, Some(238));
    assert_eq!(snap.battery_volts, Some(13.7));
    assert_eq!(snap.output_amps, Some(14.3));
    assert_eq!(snap.run_hours, Some(182));
    let identity = snap.identity.as_ref().expect("static group read");
    assert_eq!(identity.serial.as_deref(), Some("3008505476"));
    assert_eq!(identity.firmware, "V1.18");

    // Rendered metrics agree.
    let text = metrics::render(&published, intervals, &comm, &CommandStats::default());
    assert!(text.contains("generac_up 1"));
    assert!(text.contains("generac_engine_state{state=\"running\"} 1"));
    assert!(text.contains("generac_info{model_id=\"21\",serial=\"3008505476\",firmware=\"V1.18\",hardware=\"V1.01\"} 1"));

    poller.abort();
}

#[tokio::test]
async fn remote_stop_is_observed_by_the_next_poll() {
    let comm = Arc::new(CommStats::default());
    let bus = bus::spawn(
        SimTransport::new(SimulatedGenerac::live_outage()),
        Arc::clone(&comm),
    );
    let intervals = PollIntervals {
        fast: Duration::from_millis(20),
        slow: Duration::from_millis(100),
    };
    let (tx, mut rx) = channel();
    let poller = tokio::spawn(Poller::new(bus.clone(), intervals, tx).run());

    wait_for(&mut rx, "running state", |p| {
        p.snapshot.engine_state == Some(EngineState::Running)
    })
    .await;

    let ops = Command::Stop.write_ops(clock()).expect("valid command");
    bus.write_batch(ops).await.expect("write accepted");

    let published = wait_for(&mut rx, "engine off after stop", |p| {
        p.snapshot.engine_state == Some(EngineState::OffReady)
    })
    .await;
    assert_eq!(published.snapshot.switch_state, Some(SwitchState::Auto));
    assert_eq!(
        published.snapshot.output_amps, None,
        "no current when stopped"
    );

    poller.abort();
}

#[tokio::test]
async fn recovers_from_an_ack_exception_lockout() {
    // Reproduces the 2026-08-27 field failure: the controller locked when
    // utility power returned, ACK-excepting every read until it received
    // the Evo2 unlock sequence.
    let comm = Arc::new(CommStats::default());
    let mut transport = SimTransport::new(SimulatedGenerac::live_outage());
    transport.sim_mut().lock();
    let bus = bus::spawn(transport, Arc::clone(&comm));
    let intervals = PollIntervals {
        fast: Duration::from_millis(20),
        slow: Duration::from_millis(100),
    };
    let (tx, mut rx) = channel();
    let poller = tokio::spawn(Poller::new(bus.clone(), intervals, tx).run());

    // Despite the lockout, the daemon sends the unlock sequence and comes
    // back up on its own — no restart, no intervention.
    let published = wait_for(&mut rx, "recovery after unlock", snapshot_ready).await;
    assert_eq!(published.snapshot.engine_state, Some(EngineState::Running));
    assert_eq!(published.snapshot.rpm, Some(3600));
    assert!(
        comm.unlock_sequences
            .load(std::sync::atomic::Ordering::Relaxed)
            >= 1,
        "at least one unlock sequence must have been sent"
    );
    assert!(published.up(intervals));

    poller.abort();
}

#[tokio::test]
async fn exercise_schedule_round_trips_through_the_sim() {
    let comm = Arc::new(CommStats::default());
    let bus = bus::spawn(
        SimTransport::new(SimulatedGenerac::idle()),
        Arc::clone(&comm),
    );
    let intervals = PollIntervals {
        fast: Duration::from_millis(20),
        slow: Duration::from_millis(50),
    };
    let (tx, mut rx) = channel();
    let poller = tokio::spawn(Poller::new(bus.clone(), intervals, tx).run());

    wait_for(&mut rx, "first snapshot", snapshot_ready).await;

    let ops = Command::SetExercise {
        frequency: wattsupdog::snapshot::ExerciseFrequency::Monthly,
        day: 14,
        hour: 9,
        minute: 30,
    }
    .write_ops(clock())
    .expect("valid command");
    bus.write_batch(ops).await.expect("write accepted");

    let published = wait_for(&mut rx, "exercise schedule visible", |p| {
        p.snapshot
            .exercise
            .is_some_and(|e| e.hour == 9 && e.minute == 30)
    })
    .await;
    let exercise = published.snapshot.exercise.expect("exercise decoded");
    assert_eq!(
        exercise.frequency,
        wattsupdog::snapshot::ExerciseFrequency::Monthly
    );

    poller.abort();
}
