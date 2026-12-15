//! Bind the shared desk to a single complete match snapshot. A spectator can
//! navigate the desk and change the inspected player without a control lease.
use super::{Viewer, short};
use crate::backend::RobotBackend;
use eframe::egui::Ui;
use simulator_protocol::{
    Command, RobotId, Snapshot, robot_namespace,
    scene::{Decision, Referee, RefereeCall as Call},
};
use simulator_ui::{
    referee::{self, Controls, Desk},
    referee_panel,
};
use std::time::{Duration, Instant};

/// Arrival times follow the newest-first, bounded log. Do not replay old calls
/// on attach, or extend a toast each time the paused scene is republished.
#[derive(Default)]
pub(super) struct Arrivals(Vec<Option<Instant>>);

fn decisions(frame: &Snapshot) -> Option<&[Decision]> {
    Some(&frame.scene.as_ref()?.referee.as_ref()?.decisions)
}

impl Arrivals {
    pub fn observe(&mut self, previous: Option<&Snapshot>, current: &Snapshot) {
        let new = decisions(current).unwrap_or_default();
        let Some(old) = previous
            .filter(|old| old.session == current.session)
            .and_then(decisions)
        else {
            self.0 = vec![None; new.len()];
            return;
        };
        if new == old {
            return;
        }
        let shared = (0..=old.len().min(new.len()))
            .rev()
            .find(|&n| new[new.len() - n..] == old[..n])
            .unwrap_or_default();
        self.0.truncate(shared);
        self.0.splice(
            ..0,
            std::iter::repeat_n(Some(Instant::now()), new.len() - shared),
        );
    }

    pub fn age(&self, index: usize) -> Duration {
        self.0
            .get(index)
            .copied()
            .flatten()
            .map_or(Duration::MAX, |t| t.elapsed())
    }
}

struct RemoteControls<'a> {
    viewer: &'a mut Viewer,
    game: &'a Referee,
    editable: bool,
}

impl Controls for RemoteControls<'_> {
    fn editable(&self) -> bool {
        self.editable
    }

    fn allowed(&mut self, call: Call) -> bool {
        self.game.allowed.contains(&call)
    }

    fn submit(&mut self, call: Call) {
        if self.editable {
            self.viewer.send(Command::Referee(call));
        }
    }

    fn help(&self, call: Call, allowed: bool) -> String {
        if !self.editable {
            return "Match control is required to make a referee call".into();
        }
        if !allowed {
            return format!(
                "{} is unavailable in the current GameController state",
                call.label()
            );
        }
        match call {
            Call::StopPlay => "Halt play while the simulation keeps running".into(),
            Call::ResumePlay => "Let the stopped match continue".into(),
            Call::Kickoff => "Send the robots to their kickoff positions".into(),
            Call::Set => "End Ready early and place the ball for the restart".into(),
            Call::Whistle => "Start play with a whistle every robot hears".into(),
            Call::BallFree => "Allow both teams to play the ball".into(),
            Call::DroppedBall => "Neutral kickoff for a stuck game".into(),
            Call::FinishHalf => "End this half now".into(),
            Call::SecondHalf => "End halftime and switch sides".into(),
            Call::RefereeTimeout => "Stop the match clock for a referee timeout".into(),
            Call::AddMinute => "Add one minute to the match clock".into(),
            Call::Goal(team) | Call::Timeout(team) | Call::Restart(team, _) => {
                format!("{} for {}", call.label(), referee::name(team))
            }
            Call::Penalize(id, _) => {
                format!("Penalize {} for {}", short(id), call.label().to_lowercase())
            }
            Call::Release(id) => format!("Let {} return to the field", short(id)),
            Call::Enable(_) => call.label().into(),
        }
    }

    fn decision_age(&self, index: usize) -> Duration {
        self.viewer.decisions.age(index)
    }
}

impl Viewer {
    pub(super) fn with_referee<T>(
        &mut self,
        frame: &Snapshot,
        game: &Referee,
        show: impl FnOnce(&mut Desk<'_>) -> T,
    ) -> T {
        let editable = self.can_edit(frame);
        let mut controls = RemoteControls {
            viewer: self,
            game,
            editable,
        };
        show(&mut Desk {
            game,
            controls: &mut controls,
        })
    }

    pub(super) fn referee_desk(
        &mut self,
        ui: &mut Ui,
        frame: &Snapshot,
        game: &Referee,
        selected: Option<RobotId>,
        backend: &RobotBackend,
    ) {
        let players: Vec<_> = frame.players.iter().map(|p| p.id).collect();
        let selection = self.with_referee(frame, game, |desk| {
            referee_panel(ui, |ui| referee::contents(ui, desk, &players, selected))
        });
        if let Some(id) = selection
            && let Err(error) = backend.set_namespace(robot_namespace(id))
        {
            self.error = Some(format!("{error:#}"));
        }
    }

    pub(super) fn referee_keys(&mut self, ui: &mut Ui, frame: &Snapshot, game: &Referee) {
        let captured = self.viewport.as_ref().is_some_and(|view| view.captured());
        let (stop, next) = simulator_ui::referee_keys(ui, captured, &mut self.show_desk);
        if self.can_edit(frame) {
            if stop {
                self.send(Command::Referee(if game.stopped {
                    Call::ResumePlay
                } else {
                    Call::StopPlay
                }));
            } else if next && let Some(call) = game.next {
                self.send(Command::Referee(call));
            }
        }
    }
}
