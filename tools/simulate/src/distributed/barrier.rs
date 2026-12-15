//! A single deadline covers all players. Start every exchange before waiting
//! for any of them. Integrate once under the world lock, then publish the clock
//! only after every acknowledgement passes validation.
use super::{
    metrics::Histogram,
    peer::{Peer, Response},
};
use crate::{RobotId, exchange::Step, observations::Frame, robot_io::Observation};
use ros_z::time::Time;
use simulator_protocol::{Metrics, STEP_NS};
use std::{
    sync::{
        Arc, Mutex,
        atomic::{AtomicBool, AtomicU64, Ordering},
    },
    time::{Duration, Instant},
};

const SLOW_STEP: Duration = Duration::from_millis(100);

#[derive(Default)]
struct Totals {
    first_step: Option<Instant>,
    elapsed: Duration,
    step: Histogram,
    physics: Histogram,
    camera: Histogram,
    barrier: Histogram,
    missed: u64,
    watchdogs: u64,
    limiting: Option<RobotId>,
}

#[derive(Default)]
pub(crate) struct Progress {
    requested: AtomicU64,
    completed: AtomicU64,
    accounted_tick: AtomicU64,
    totals: Mutex<Totals>,
}

impl Progress {
    pub fn request_sample(&self) -> u64 {
        self.requested.fetch_add(1, Ordering::AcqRel) + 1
    }
    pub fn sampled(&self, sequence: u64) -> bool {
        self.completed.load(Ordering::Acquire) >= sequence
    }
    pub fn accounted(&self, tick: u64) -> bool {
        self.accounted_tick.load(Ordering::Acquire) >= tick
    }
    pub fn reset(&self) {
        *self.totals.lock().unwrap() = Totals::default();
    }
    pub fn metrics(&self) -> (Metrics, Option<RobotId>) {
        let totals = self.totals.lock().unwrap();
        (
            Metrics {
                elapsed_ns: totals.elapsed.as_nanos() as u64,
                step: totals.step.snapshot(),
                physics: totals.physics.snapshot(),
                camera: totals.camera.snapshot(),
                barrier: totals.barrier.snapshot(),
                missed_budgets: totals.missed,
                watchdogs: totals.watchdogs,
                ..Default::default()
            },
            totals.limiting,
        )
    }
}

pub(crate) struct Barrier {
    progress: Arc<Progress>,
    refresh: u64,
    initialized: bool,
    tick: u64,
    physics: Duration,
    camera: Duration,
    sent: Instant,
    pending: Vec<Peer>,
    received: Vec<Response>,
}

impl Barrier {
    pub fn new(progress: Arc<Progress>) -> Self {
        Self {
            progress,
            refresh: 0,
            initialized: false,
            tick: 0,
            physics: Duration::ZERO,
            camera: Duration::ZERO,
            sent: Instant::now(),
            pending: Vec::with_capacity(10),
            received: Vec::with_capacity(10),
        }
    }
    pub fn begin(&mut self) -> bool {
        self.refresh = self.progress.requested.load(Ordering::Acquire);
        !self.progress.sampled(self.refresh)
    }
    pub fn sampled(&mut self, physics: Duration) {
        self.physics = physics;
    }
    pub fn integrated(&mut self, duration: Duration) {
        // Integration overlaps worker execution. The measured barrier starts
        // before integration, so these two distributions are not additive.
        self.physics += duration;
    }
    pub fn dispatch(&mut self, elapsed: Duration) {
        self.camera = elapsed.saturating_sub(self.physics);
        self.sent = Instant::now();
    }
    pub fn submit(
        &mut self,
        peer: &Peer,
        sample: Observation,
        time: Time,
        epoch: u64,
        frame: Option<Frame>,
        advancing: bool,
    ) -> Result<(), String> {
        if !advancing && self.initialized && peer.failure().is_some() {
            // A disconnected player at a clean pause is replaceable.
            return Ok(());
        }
        let capture_ns = time.as_nanos();
        let step = Step {
            tick: self.tick + u64::from(advancing),
            capture_ns,
            next_ns: capture_ns + if advancing { STEP_NS } else { 0 },
            epoch,
            sample,
            camera: frame.map(Into::into),
            events: Vec::new(),
        };
        if let Err(error) = peer.submit(step) {
            if !advancing && self.initialized {
                peer.vacate(error);
                return Ok(());
            }
            return Err(self.error(peer, &error));
        }
        self.pending.push(peer.clone());
        Ok(())
    }
    fn error(&self, peer: &Peer, detail: &str) -> String {
        let mut totals = self.progress.totals.lock().unwrap();
        totals.watchdogs += 1;
        totals.limiting = Some(peer.id());
        format!(
            "Player {} at last acknowledged tick {}: {detail}",
            peer.id(),
            self.tick
        )
    }

    pub fn finish(&mut self, advancing: bool, stopped: &AtomicBool) -> Result<(), String> {
        // A slow advancing step can still finish with the original grant and a
        // fresh packet. Never retry a grant or give each peer its own budget.
        // Stationary edits retain their short, replaceable-slot timeout.
        let timeout = if advancing {
            super::STEP_TIMEOUT
        } else {
            SLOW_STEP
        };
        let mut last = None;
        for peer in &self.pending {
            let response = match peer.wait(self.sent, timeout, stopped) {
                Ok(response) => response,
                Err(message) if stopped.load(Ordering::Acquire) => return Err(message),
                Err(message) if !advancing && self.initialized => {
                    // A stationary edit grants no new time. Losing a worker at
                    // this boundary leaves a replaceable, vacant roster slot.
                    peer.vacate(message);
                    continue;
                }
                Err(message) => return Err(self.error(peer, &message)),
            };
            if !advancing {
                peer.accept(response, self.sent, false, false);
                continue;
            }
            if last.is_none_or(|(_, t)| response.received > t) {
                last = Some((peer.id(), response.received));
            }
            self.received.push(response);
        }
        let limiting = last.map(|(id, _)| id);
        // Keep the accepted set all-or-nothing. The control thread can only read
        // the roster with the same world lock that protects this operation.
        for (peer, response) in self.pending.drain(..).zip(self.received.drain(..)) {
            peer.accept(response, self.sent, advancing, limiting == Some(peer.id()));
        }
        if advancing {
            self.tick += 1;
            if let Some((id, received)) = last {
                let elapsed = received.saturating_duration_since(self.sent);
                if elapsed > SLOW_STEP {
                    eprintln!(
                        "Recovered slow tick {} after {} ms, last reply from {id}",
                        self.tick,
                        elapsed.as_millis()
                    );
                }
            }
            let mut totals = self.progress.totals.lock().unwrap();
            totals.physics.record(self.physics);
            totals.camera.record(self.camera);
            totals.barrier.record(self.sent.elapsed());
            totals.limiting = limiting;
        }
        self.pending.clear();
        self.initialized = true;
        self.progress
            .completed
            .store(self.refresh, Ordering::Release);
        Ok(())
    }

    pub fn record(&self, started: Instant, missed: bool) {
        let finished = Instant::now();
        let mut totals = self.progress.totals.lock().unwrap();
        totals.elapsed = finished.duration_since(*totals.first_step.get_or_insert(started));
        totals.step.record(finished.duration_since(started));
        totals.missed += u64::from(missed);
        self.progress
            .accounted_tick
            .store(self.tick, Ordering::Release);
    }
}
