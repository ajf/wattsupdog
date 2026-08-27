//! Polling schedules (design §5): fast telemetry, slow counters, static
//! identity. Publishes a decoded [`Snapshot`] plus per-group freshness over
//! a `watch` channel; readers never touch the bus.

use crate::bus::{BusError, BusHandle};
use crate::registers::{FAST_GROUP, RawRegisters, RegSpec, SLOW_GROUP, STATIC_GROUP, reg};
use crate::snapshot::Snapshot;
use crate::state::reg0001_is_valid;
use std::time::{Duration, SystemTime};
use tokio::sync::watch;

#[derive(Debug, Clone, Copy)]
pub struct PollIntervals {
    pub fast: Duration,
    pub slow: Duration,
}

/// What the poller publishes: the decoded snapshot and when each register
/// group last completed without a single error.
#[derive(Debug, Clone, Default)]
pub struct Published {
    pub snapshot: Snapshot,
    pub fast_ok_at: Option<SystemTime>,
    pub slow_ok_at: Option<SystemTime>,
    pub static_ok: bool,
}

impl Published {
    /// Liveness: the fast group succeeded within 3 of its intervals.
    pub fn up(&self, intervals: PollIntervals) -> bool {
        self.fast_ok_at
            .and_then(|t| t.elapsed().ok())
            .is_some_and(|age| age <= intervals.fast * 3)
    }
}

pub fn channel() -> (watch::Sender<Published>, watch::Receiver<Published>) {
    watch::channel(Published::default())
}

pub struct Poller {
    bus: BusHandle,
    intervals: PollIntervals,
    tx: watch::Sender<Published>,
    raw: RawRegisters,
    fast_ok_at: Option<SystemTime>,
    slow_ok_at: Option<SystemTime>,
    static_ok: bool,
    consecutive_failures: u32,
}

impl Poller {
    pub fn new(bus: BusHandle, intervals: PollIntervals, tx: watch::Sender<Published>) -> Self {
        Self {
            bus,
            intervals,
            tx,
            raw: RawRegisters::default(),
            fast_ok_at: None,
            slow_ok_at: None,
            static_ok: false,
            consecutive_failures: 0,
        }
    }

    pub async fn run(mut self) {
        let mut ticker = tokio::time::interval(self.intervals.fast);
        ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Delay);
        loop {
            ticker.tick().await;
            if !self.static_ok {
                self.static_ok = self.poll_group(STATIC_GROUP).await
                    && self.raw.ascii(reg::SERIAL_NUMBER).is_some();
            }
            let slow_due = self
                .slow_ok_at
                .and_then(|t| t.elapsed().ok())
                .is_none_or(|age| age >= self.intervals.slow);
            if slow_due && self.poll_group(SLOW_GROUP).await {
                self.slow_ok_at = Some(SystemTime::now());
            }
            if self.poll_group(FAST_GROUP).await {
                self.fast_ok_at = Some(SystemTime::now());
                self.consecutive_failures = 0;
            } else {
                self.consecutive_failures += 1;
                if self.consecutive_failures == 1 {
                    tracing::warn!("fast poll group failed; controller unreachable?");
                }
            }
            self.publish();
        }
    }

    /// Read every register in the group; true only if all succeeded.
    async fn poll_group(&mut self, group: &[RegSpec]) -> bool {
        let mut all_ok = true;
        for spec in group {
            match self.bus.read(*spec).await {
                Ok(payload) => self.store(*spec, payload),
                Err(BusError::Closed) => return false,
                Err(err) => {
                    tracing::debug!(reg = %spec.reg, %err, "register read failed");
                    all_ok = false;
                }
            }
        }
        all_ok
    }

    fn store(&mut self, spec: RegSpec, payload: Vec<u8>) {
        // The state register gets genmon's validity filter: garbage keeps
        // the previous value rather than glitching every derived state.
        if spec.reg == reg::STATE {
            let valid = match payload.as_slice() {
                [a, b, c, d] => reg0001_is_valid(u32::from_be_bytes([*a, *b, *c, *d])),
                _ => false,
            };
            if !valid {
                tracing::debug!(payload = ?payload, "reg 0001 failed validity filter; keeping previous");
                return;
            }
        }
        self.raw.insert(spec.reg, payload);
    }

    fn publish(&self) {
        let _ = self.tx.send(Published {
            snapshot: Snapshot::decode(&self.raw),
            fast_ok_at: self.fast_ok_at,
            slow_ok_at: self.slow_ok_at,
            static_ok: self.static_ok,
        });
    }
}
