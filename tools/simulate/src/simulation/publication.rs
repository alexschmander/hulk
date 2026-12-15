use crate::robotics::Robotics;
use std::thread;

// At most one sample per robot may be in flight. Publication overlaps the next
// physics tick, with a barrier before camera frames and before the next sample.
// Custom controls require a fresh actuator packet before each physics tick.
struct SensorPublication {
    io: Robotics,
    observation: crate::robot_io::Observation,
    time: ros_z::time::Time,
    completed: std::sync::mpsc::SyncSender<Result<(), String>>,
}

pub(super) struct ObservationWorkers {
    sender: Option<crossbeam_channel::Sender<SensorPublication>>,
    workers: Vec<thread::JoinHandle<()>>,
}
impl ObservationWorkers {
    pub(super) fn new(count: usize) -> Result<Self, String> {
        // Every robot has at most one sample in flight, with at most ten robots.
        let (sender, receiver) = crossbeam_channel::bounded::<SensorPublication>(10);
        let mut pool = Self {
            sender: Some(sender),
            workers: Vec::new(),
        };
        for index in 0..count {
            let receiver = receiver.clone();
            let worker = thread::Builder::new()
                .name(format!("simulator-pub-{index}"))
                .spawn(move || {
                    crate::cpu_affinity::worker();
                    while let Ok(sample) = receiver.recv() {
                        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                            sample
                                .io
                                .publish_observation(&sample.observation, sample.time)
                                .map_err(|e| format!("Sensor publication: {e:#}"))
                        }))
                        .unwrap_or_else(|_| Err("Sensor worker panicked".into()));
                        let _ = sample.completed.send(result);
                    }
                })
                .map_err(|e| format!("Sensor worker: {e}"))?;
            pool.workers.push(worker);
        }
        Ok(pool)
    }
}
impl Drop for ObservationWorkers {
    fn drop(&mut self) {
        self.sender.take();
        for worker in self.workers.drain(..) {
            let _ = worker.join();
        }
    }
}
pub(super) struct ObservationPublisher {
    sender: crossbeam_channel::Sender<SensorPublication>,
    io: Robotics,
    completed: std::sync::mpsc::SyncSender<Result<(), String>>,
    completion: std::sync::mpsc::Receiver<Result<(), String>>,
    pending: bool,
}
impl ObservationPublisher {
    pub(super) fn new(io: Robotics, pool: &ObservationWorkers) -> Self {
        let (completed, completion) = std::sync::mpsc::sync_channel(1);
        Self {
            sender: pool.sender.as_ref().unwrap().clone(),
            io,
            completed,
            completion,
            pending: false,
        }
    }
    pub(super) fn send(
        &mut self,
        observation: crate::robot_io::Observation,
        time: ros_z::time::Time,
    ) -> Result<(), String> {
        if self.pending {
            return Err("Previous sensor publication has not completed".into());
        }
        self.sender
            .send(SensorPublication {
                io: self.io.clone(),
                observation,
                time,
                completed: self.completed.clone(),
            })
            .map_err(|_| "Sensor workers stopped".to_owned())?;
        self.pending = true;
        Ok(())
    }
    pub(super) fn finish(&mut self) -> Result<(), String> {
        if !self.pending {
            return Ok(());
        }
        let result = self
            .completion
            .recv()
            .map_err(|_| "Sensor worker stopped".to_owned())?;
        self.pending = false;
        result
    }
}
impl Drop for ObservationPublisher {
    fn drop(&mut self) {
        let _ = self.finish();
    }
}
