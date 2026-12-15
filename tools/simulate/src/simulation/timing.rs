//! Optional in-process timing for the MCP and Twix performance controls.
//! No file, histogram allocation or extra clock sampling on the default path.
use crate::timing::Histogram;
use serde_json::json;
use std::{
    fs,
    path::PathBuf,
    time::{Duration, Instant},
};

pub(super) struct LocalTiming {
    directory: PathBuf,
    mark: Instant,
    control: Histogram,
    solver: Histogram,
    camera: Histogram,
    publication: Histogram,
    integration: Histogram,
    clock: Histogram,
    work: Histogram,
    step: Histogram,
    missed: u64,
}

impl LocalTiming {
    pub fn from_environment() -> Option<Self> {
        let directory = PathBuf::from(std::env::var_os("SIMULATOR_STEP_TIMINGS")?);
        Some(Self {
            directory,
            mark: Instant::now(),
            control: Histogram::default(),
            solver: Histogram::default(),
            camera: Histogram::default(),
            publication: Histogram::default(),
            integration: Histogram::default(),
            clock: Histogram::default(),
            work: Histogram::default(),
            step: Histogram::default(),
            missed: 0,
        })
    }

    fn elapsed(&mut self) -> Duration {
        let now = Instant::now();
        now.duration_since(std::mem::replace(&mut self.mark, now))
    }

    pub fn controlled(&mut self, started: Instant) {
        self.mark = Instant::now();
        self.control.record(self.mark.duration_since(started));
    }

    pub fn sampled(&mut self) {
        let elapsed = self.elapsed();
        self.solver.record(elapsed);
    }

    pub fn camera(&mut self) {
        let elapsed = self.elapsed();
        self.camera.record(elapsed);
    }

    pub fn dispatched(&mut self) {
        let elapsed = self.elapsed();
        self.publication.record(elapsed);
    }

    pub fn integrated(&mut self) {
        let elapsed = self.elapsed();
        self.integration.record(elapsed);
    }

    pub fn finished(&mut self, started: Instant, budget: Duration) {
        let elapsed = self.elapsed();
        self.clock.record(elapsed);
        let work = self.mark.duration_since(started);
        self.work.record(work);
        self.missed += u64::from(work > budget);
    }

    pub fn paced(&mut self, started: Instant) {
        self.step.record(started.elapsed());
    }

    fn write(&self) -> std::io::Result<()> {
        fs::create_dir_all(&self.directory)?;
        let file = tempfile::Builder::new()
            .prefix("physics-")
            .suffix(".json")
            .tempfile_in(&self.directory)?;
        serde_json::to_writer_pretty(
            &file,
            &json!({
                "pid":std::process::id(), "clock":"monotonic",
                "step":self.step.snapshot(), "work":self.work.snapshot(),
                "control":self.control.snapshot(), "solver_and_body":self.solver.snapshot(),
                "camera":self.camera.snapshot(), "publication":self.publication.snapshot(),
                "integration":self.integration.snapshot(), "synchronization":self.clock.snapshot(),
                "missed_budgets":self.missed
            }),
        )?;
        file.keep()?;
        Ok(())
    }
}

impl Drop for LocalTiming {
    fn drop(&mut self) {
        if let Err(error) = self.write() {
            eprintln!("Writing step timings: {error}");
        }
    }
}
