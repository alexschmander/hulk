//! The backend records locations and completeness. It never opens worker paths.
use super::{connections::Claim, peer::Peer};
use crate::RobotId;
use color_eyre::eyre::{Result, WrapErr, bail};
use crossbeam_channel::{Sender, TrySendError, bounded};
use parking_lot::Mutex;
use serde::Serialize;
use simulator_protocol::{Build, scene::Placement, worker::Recording};
use std::{
    fs,
    path::{Path, PathBuf},
    sync::Arc,
    thread::{self, JoinHandle},
};

#[derive(Serialize)]
pub(super) struct Index {
    #[serde(skip)]
    directory: PathBuf,
    #[serde(skip)]
    writer: Option<Writer>,
    session: String,
    server_binary: String,
    origin_ns: i64,
    // A worker can record one granted but uncommitted tick at Stop or on
    // failure. Keep the end of the authoritative timeline explicit.
    pub last_acknowledged_tick: u64,
    players: Vec<Entry>,
    replacements: Vec<Handover>,
}

#[derive(Serialize)]
struct Entry {
    id: RobotId,
    instance: String,
    host: String,
    build: Build,
    joined_tick: Option<u64>,
    retired_tick: Option<u64>,
    recording: Recording,
    failure: Option<String>,
}

#[derive(Serialize)]
struct Handover {
    id: RobotId,
    old: String,
    new: String,
    tick: u64,
    placement: Placement,
}

impl Index {
    pub fn new(
        directory: PathBuf,
        session: &str,
        server_binary: &str,
        origin_ns: i64,
    ) -> Result<Self> {
        fs::create_dir_all(&directory)
            .wrap_err_with(|| format!("Writing {}", directory.display()))?;
        let mut index = Self {
            directory,
            writer: None,
            session: session.to_owned(),
            server_binary: server_binary.to_owned(),
            origin_ns,
            last_acknowledged_tick: 0,
            players: Vec::new(),
            replacements: Vec::new(),
        };
        // Check the destination synchronously before accepting connections.
        let path = index.directory.clone();
        persist(&path, &serde_json::to_vec_pretty(&index)?)?;
        index.writer = Some(Writer::start(move |bytes| persist(&path, bytes))?);
        Ok(index)
    }
    pub fn reserve(&mut self, instance: &str, claim: &Claim) {
        self.players.push(Entry {
            id: claim.id,
            instance: instance.into(),
            host: claim.host.clone(),
            build: claim.build.clone(),
            joined_tick: None,
            retired_tick: None,
            recording: Recording::default(),
            failure: None,
        });
    }
    pub fn joined(&mut self, instance: &str, tick: u64) {
        self.entry(instance).joined_tick = Some(tick);
    }
    fn entry(&mut self, instance: &str) -> &mut Entry {
        self.players
            .iter_mut()
            .find(|row| row.instance == instance)
            .expect("registered recording owner")
    }
    pub fn observe(&mut self, peer: &Peer) {
        let row = self.entry(&peer.name());
        row.recording = peer
            .finalized()
            .unwrap_or_else(|| peer.health().status.recording.clone());
        if let Some(error) = peer.failure() {
            row.failure = Some(error);
        }
    }
    pub fn failed(&mut self, instance: &str, error: String) {
        self.entry(instance).failure = Some(error);
    }
    pub fn handover(&mut self, old: String, new: String, tick: u64, placement: Placement) {
        self.entry(&old).retired_tick = Some(tick);
        self.entry(&new).joined_tick = Some(tick);
        self.replacements.push(Handover {
            id: placement.id,
            old,
            new,
            tick,
            placement,
        });
    }
    pub fn checkpoint(&self) -> Result<()> {
        self.writer
            .as_ref()
            .unwrap()
            .submit(serde_json::to_vec_pretty(self)?)
    }

    pub fn finish(&mut self) -> Result<()> {
        // Never allow an older, slow write to replace the final index.
        if let Some(writer) = self.writer.take() {
            writer.finish();
        }
        persist(&self.directory, &serde_json::to_vec_pretty(self)?)
    }
}

fn persist(directory: &Path, bytes: &[u8]) -> Result<()> {
    let temp = directory.join("index.json.tmp");
    fs::write(&temp, bytes)?;
    fs::rename(&temp, directory.join("index.json"))?;
    Ok(())
}

/// One in-flight write and one replaceable snapshot. A busy filesystem
/// cannot block the operator, cause an unbounded queue or reorder writes.
struct Writer {
    wake: Sender<()>,
    state: Arc<Mutex<Pending>>,
    task: JoinHandle<()>,
}

#[derive(Default)]
struct Pending {
    snapshot: Option<Vec<u8>>,
    error: Option<String>,
}

impl Writer {
    fn start(write: impl Fn(&[u8]) -> Result<()> + Send + 'static) -> Result<Self> {
        let (wake, rx) = bounded(1);
        let state = Arc::new(Mutex::new(Pending::default()));
        let pending = state.clone();
        let task = thread::Builder::new()
            .name("match-index".into())
            .spawn(move || {
                while rx.recv().is_ok() {
                    let bytes = pending.lock().snapshot.take();
                    if let Some(bytes) = bytes {
                        let error = write(&bytes).err().map(|error| format!("{error:#}"));
                        pending.lock().error = error;
                    }
                }
            })?;
        Ok(Self { wake, state, task })
    }

    fn submit(&self, bytes: Vec<u8>) -> Result<()> {
        let mut state = self.state.lock();
        state.snapshot = Some(bytes);
        if let Err(TrySendError::Disconnected(_)) = self.wake.try_send(()) {
            bail!("Index writer stopped");
        }
        if let Some(error) = &state.error {
            bail!("{error}");
        }
        Ok(())
    }

    fn finish(self) {
        drop(self.wake);
        if self.task.join().is_err() {
            eprintln!("Index writer panicked. Retrying the final write.");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn blocked_writer_does_not_block_control_and_keeps_only_the_latest_index() {
        let (sent, writes) = bounded(8);
        let (release, stalled) = bounded(1);
        let writer = Writer::start(move |bytes| {
            sent.send(bytes[0]).unwrap();
            if bytes == [1] {
                stalled.recv_timeout(Duration::from_secs(2)).unwrap();
            }
            Ok(())
        })
        .unwrap();
        writer.submit(vec![1]).unwrap();
        assert_eq!(writes.recv_timeout(Duration::from_secs(1)).unwrap(), 1);
        for i in 2..=100 {
            writer.submit(vec![i]).unwrap();
        }
        release.send(()).unwrap();
        writer.finish();
        assert_eq!(writes.try_iter().collect::<Vec<_>>(), [100]);
    }
}
