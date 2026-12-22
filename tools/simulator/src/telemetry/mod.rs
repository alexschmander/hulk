//! Simulator-owned diagnostics. No robotics node needs to know about capture or recording.

use color_eyre::Result;

pub struct RobotRuntime(Option<tokio::runtime::Runtime>);
impl RobotRuntime {
    pub fn new() -> Result<Self> {
        Ok(Self(Some(
            tokio::runtime::Builder::new_multi_thread()
                // CPU-heavy nodes use block_in_place; keep sensor callbacks on one worker.
                .worker_threads(1)
                .thread_name("simulator-robot")
                .enable_all()
                .build()?,
        )))
    }
    pub fn handle(&self) -> tokio::runtime::Handle {
        self.0.as_ref().unwrap().handle().clone()
    }
}
impl Drop for RobotRuntime {
    fn drop(&mut self) {
        if let Some(runtime) = self.0.take() {
            runtime.shutdown_background();
        }
    }
}
