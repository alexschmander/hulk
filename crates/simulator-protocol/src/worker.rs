//! Low-rate observability for one execution instance. A replacement starts new counters.
//! Times are absolute nanoseconds on the worker's logical clock unless explicitly marked wall.
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Status {
    pub clock_ns: i64,
    pub process_id: u32,
    pub primary: String,
    pub filtered_game_state: Option<String>,
    pub raw_game_state: Option<String>,
    /// From this robot's perspective, either Hulks or Opponent.
    pub kicking_team: Option<String>,
    pub penalized: Vec<u8>,
    pub remaining_time_s: Option<u64>,
    pub remaining_messages: Option<u16>,
    pub posture: String,
    pub mode: String,
    pub command_sequence: u64,
    pub generation: u64,
    pub away: bool,
    pub ready: bool,
    /// None when the localization estimator is disabled.
    pub localized: Option<bool>,
    pub detail: String,
    pub led: Option<[u8; 3]>,
    pub jersey: Option<[u8; 3]>,
    pub motion: String,
    /// Ground-frame forward and left velocities (m/s) and yaw rate (rad/s).
    pub velocity: Option<[f32; 3]>,
    /// Ground-frame ball position (m) and kick heading (rad).
    pub kick: Option<[f32; 3]>,
    pub samples: u64,
    pub camera_frames: u64,
    pub skipped_frames: u64,
    pub localization: Option<Localization>,
    pub recording: Recording,
    pub udp: UdpTraffic,
}

/// Successful datagram sends on one active adapter, excluding private warm-up.
/// Counts are per execution instance, including activity while physics is paused.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct UdpTraffic {
    /// Controller states injected into the production endpoint.
    pub states: u64,
    /// Robot return packets forwarded to the gateway.
    pub returns: u64,
    /// Original HSL broadcasts forwarded to the gateway.
    pub broadcasts: u64,
    /// Teammate injections by player number minus one. The local socket
    /// receives its own broadcasts natively, so its slot stays at zero.
    pub received_by_player: [u64; 5],
}

/// Latest 3D estimate compared with the current measured trunk pose in this team's field frame.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Localization {
    pub stamp_ns: i64,
    pub age_ns: i64,
    pub position_error_m: f32,
    pub yaw_error_rad: f32,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Recording {
    /// Worker-local path. This is informational, not a path on the viewer or server.
    pub directory: String,
    pub mcap_enabled: bool,
    pub start_ns: i64,
    /// The private warm-up before this time is outside the match timeline.
    pub join_ns: i64,
    pub end_ns: i64,
    /// Number of leading files captured before join, including the final held sample.
    pub warmup_segments: u32,
    /// Finalized MCAP files relative to the worker-local directory.
    pub segments: Vec<String>,
    pub dropped_samples: u64,
    pub dropped_logs: u64,
    pub error: Option<String>,
    /// True only after the recorder and log writer finalized successfully.
    pub complete: bool,
}

impl Status {
    /// Validate display data before publishing it to the viewer. Registration
    /// and clock agreement belong to the transport and may still be pending.
    pub fn validate(&self) -> Result<(), &'static str> {
        if self
            .velocity
            .iter()
            .chain(&self.kick)
            .flatten()
            .any(|value| !value.is_finite())
        {
            return Err("Non-finite motion vector");
        }
        if let Some(position) = &self.localization
            && (!position.position_error_m.is_finite()
                || position.position_error_m < 0.
                || !(0.0..=std::f32::consts::PI).contains(&position.yaw_error_rad)
                || position.age_ns < 0
                || self.clock_ns.checked_sub(position.stamp_ns) != Some(position.age_ns))
        {
            return Err("Invalid localization metrics");
        }
        if self.camera_frames > self.samples
            || self.penalized.len() > 5
            || self.penalized.iter().any(|id| !(1..=5).contains(id))
            || self.penalized.windows(2).any(|pair| pair[0] >= pair[1])
        {
            return Err("Invalid worker counters or roster");
        }
        self.recording.validate()
    }
}

impl Recording {
    pub fn validate(&self) -> Result<(), &'static str> {
        if self.start_ns > self.join_ns || self.join_ns > self.end_ns {
            return Err("Invalid recording time range");
        }
        if self.complete
            && (self.error.is_some() || self.dropped_logs != 0 || self.dropped_samples != 0)
        {
            return Err("Recording with errors or drops marked complete");
        }
        if self.warmup_segments as usize > self.segments.len()
            || (!self.mcap_enabled && !self.segments.is_empty())
            || (self.mcap_enabled
                && self.complete
                && self.warmup_segments as usize == self.segments.len())
        {
            return Err("Inconsistent MCAP segment count");
        }
        let mut files = std::collections::BTreeSet::new();
        for name in &self.segments {
            if !name.ends_with(".mcap") || name.contains(['/', '\\', '\0']) || !files.insert(name) {
                return Err("Invalid or duplicate recording segment name");
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_accepts_pending_peers_and_rejects_bad_display_data() {
        let mut status = Status::default();
        status.validate().unwrap();
        status.velocity = Some([0., f32::NAN, 1.]);
        assert!(status.validate().is_err());
        status.velocity = None;
        status.clock_ns = 30;
        status.localization = Some(Localization {
            stamp_ns: 20,
            age_ns: 9,
            ..Default::default()
        });
        assert!(status.validate().is_err());
        status.localization.as_mut().unwrap().age_ns = 10;
        status.penalized = vec![1, 3, 5];
        status.validate().unwrap();
        status.penalized.push(5);
        assert!(status.validate().is_err());
    }

    #[test]
    fn recording_disambiguates_private_and_live_files_even_at_the_same_clock() {
        let mut recording = Recording {
            mcap_enabled: true,
            start_ns: 20,
            join_ns: 40,
            end_ns: 40,
            warmup_segments: 1,
            segments: vec!["recording.mcap".into()],
            ..Default::default()
        };
        recording.validate().unwrap();
        recording.complete = true;
        assert!(recording.validate().is_err());
        recording.segments.push("recording-000001.mcap".into());
        recording.validate().unwrap();
        recording.dropped_samples = 1;
        assert!(recording.validate().is_err());
        recording.complete = false;
        recording.validate().unwrap();
        recording.segments[1] = "../other.mcap".into();
        assert!(recording.validate().is_err());
        recording.segments[1] = "recording.mcap".into();
        assert!(recording.validate().is_err());
    }
}
