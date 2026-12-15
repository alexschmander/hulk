//! Present one GameController state to the local desk and to remote viewers.
//! Availability in a snapshot is advisory. The core checks legality again at use.
#[cfg(feature = "distributed")]
use super::AutoRef;
use super::{
    Engine,
    calls::{self, Call},
    clock,
    engine::Origin,
    halftime, side, team, timer_running,
};
use crate::RobotId;
#[cfg(any(feature = "distributed", test))]
use crate::TeamId;
use game_controller_core::types::{
    Penalty as PlayerState, PenaltyCall, Phase, PlayerNumber, SetPlay, Side,
};
use simulator_protocol::{
    STEP_NS,
    scene::{Decision, Penalty, PlayerPenalty, Referee, RefereeCall, Restart},
};
use std::time::Duration;

fn tick(time: Duration) -> u64 {
    (time.as_nanos() / STEP_NS as u128) as u64
}

pub(super) fn operator_call(command: RefereeCall) -> Option<Call> {
    use RefereeCall as Wire;
    Some(match command {
        Wire::Enable(_) => return None,
        Wire::StopPlay => Call::StopPlay,
        Wire::ResumePlay => Call::ResumePlay,
        Wire::Kickoff => Call::Kickoff,
        Wire::Set => Call::Set,
        Wire::Whistle => Call::Whistle,
        Wire::BallFree => Call::BallFree,
        Wire::DroppedBall => Call::DroppedBall,
        Wire::FinishHalf => Call::FinishHalf,
        Wire::SecondHalf => Call::SecondHalf,
        Wire::RefereeTimeout => Call::RefereeTimeout,
        Wire::AddMinute => Call::AddMinute,
        Wire::Goal(team) => Call::Goal(team),
        Wire::Timeout(team) => Call::Timeout(team),
        Wire::Release(id) => Call::Release(id),
        Wire::Restart(team, kind) => Call::Restart(
            team,
            match kind {
                Restart::ThrowIn => SetPlay::ThrowIn,
                Restart::CornerKick => SetPlay::CornerKick,
                Restart::GoalKick => SetPlay::GoalKick,
                Restart::DirectFreeKick => SetPlay::DirectFreeKick,
                Restart::IndirectFreeKick => SetPlay::IndirectFreeKick,
                Restart::PenaltyKick => SetPlay::PenaltyKick,
            },
        ),
        Wire::Penalize(id, kind) => Call::Penalize(
            id,
            match kind {
                Penalty::Pushing => PenaltyCall::Pushing,
                Penalty::IncapableRobot => PenaltyCall::IncapableRobot,
                Penalty::LeavingTheField => PenaltyCall::LeavingTheField,
                Penalty::IllegalPosition => PenaltyCall::IllegalPosition,
                Penalty::MotionInSet => PenaltyCall::MotionInSet,
                Penalty::MotionInStop => PenaltyCall::MotionInStop,
                Penalty::BallHolding => PenaltyCall::BallHolding,
                Penalty::LocalGameStuck => PenaltyCall::LocalGameStuck,
                Penalty::RequestForPickUp => PenaltyCall::RequestForPickUp,
                Penalty::PlayingWithArmsHands => PenaltyCall::PlayingWithArmsHands,
                Penalty::Caution => PenaltyCall::Caution,
                Penalty::SendOff => PenaltyCall::SendOff,
            },
        ),
    })
}

const MATCH_CALLS: [RefereeCall; 11] = [
    RefereeCall::StopPlay,
    RefereeCall::ResumePlay,
    RefereeCall::Kickoff,
    RefereeCall::Set,
    RefereeCall::Whistle,
    RefereeCall::BallFree,
    RefereeCall::DroppedBall,
    RefereeCall::FinishHalf,
    RefereeCall::SecondHalf,
    RefereeCall::RefereeTimeout,
    RefereeCall::AddMinute,
];

#[cfg(any(feature = "distributed", test))]
fn desk_calls(roster: &[RobotId]) -> impl Iterator<Item = RefereeCall> + '_ {
    MATCH_CALLS
        .into_iter()
        .chain(TeamId::ALL.into_iter().flat_map(|team| {
            [RefereeCall::Goal(team), RefereeCall::Timeout(team)]
                .into_iter()
                .chain(Restart::ALL.map(|kind| RefereeCall::Restart(team, kind)))
        }))
        .chain(roster.iter().flat_map(|&id| {
            [RefereeCall::Release(id)]
                .into_iter()
                .chain(Penalty::ALL.map(|kind| RefereeCall::Penalize(id, kind)))
        }))
}

#[cfg(feature = "distributed")]
impl AutoRef {
    pub(crate) fn away(&self, team: TeamId) -> bool {
        self.engine.lock().unwrap().away(team)
    }

    pub(crate) fn placed(&self, id: RobotId, pose: simulator_protocol::scene::Pose) {
        self.engine.lock().unwrap().placed(id, pose);
    }

    pub(crate) fn apply(&self, command: RefereeCall) -> Result<(), String> {
        let mut engine = self.engine.lock().unwrap();
        if let RefereeCall::Enable(enabled) = command {
            engine.enabled = enabled;
            return Ok(());
        }
        let call = operator_call(command).ok_or("Unknown referee call")?;
        engine.call(call)
    }

    pub(crate) fn desk_snapshot(&self, roster: &[RobotId]) -> Referee {
        self.engine.lock().unwrap().desk_snapshot(roster)
    }

    pub(crate) fn penalized(&self, id: RobotId) -> bool {
        let engine = self.engine.lock().unwrap();
        calls::player_penalty(engine.core.get_game(false), id) != PlayerState::NoPenalty
    }
}

impl Engine {
    #[cfg(any(feature = "distributed", test))]
    fn desk_snapshot(&mut self, roster: &[RobotId]) -> Referee {
        let mut allowed = vec![RefereeCall::Enable(!self.enabled)];
        allowed.extend(
            desk_calls(roster).filter(|&candidate| {
                operator_call(candidate).is_some_and(|call| self.allowed(call))
            }),
        );
        let mut game = self.desk_view(roster, 32);
        game.allowed = allowed;
        game
    }

    /// The local UI checks legality lazily for visible controls. Only the open
    /// decision log needs to copy the history.
    pub(super) fn desk_view(&self, roster: &[RobotId], history: usize) -> Referee {
        let game = self.core.get_game(false);
        let next = Call::next(game).and_then(|next| {
            MATCH_CALLS
                .into_iter()
                .find(|&candidate| operator_call(candidate) == Some(next))
        });
        let (mut penalties, mut returns) = (Vec::new(), Vec::new());
        for &id in roster {
            if let Some(&time) = self.returns.get(&(id.team.wire_number(), id.number)) {
                returns.push((id, tick(time)));
            }
            let player = &game.teams[side(id.team)][PlayerNumber::new(id.number)];
            if player.penalty != PlayerState::NoPenalty {
                penalties.push(PlayerPenalty {
                    id,
                    label: calls::penalty_label(player.penalty).into(),
                    clock: timer_running(&player.penalty_timer)
                        .then(|| clock(player.penalty_timer.get_remaining())),
                });
            }
        }
        let at_break = halftime(game);
        let phase = if at_break {
            "Halftime"
        } else {
            match game.phase {
                Phase::FirstHalf => "1st half",
                Phase::SecondHalf => "2nd half",
                Phase::FirstExtraHalf => "1st extra half",
                Phase::SecondExtraHalf => "2nd extra half",
                Phase::PenaltyShootout => "Shootout",
            }
        };
        let sides = [Side::Home, Side::Away];
        Referee {
            enabled: self.enabled,
            score: sides.map(|side| game.teams[side].score),
            budgets: sides.map(|side| game.teams[side].message_budget),
            returns,
            phase: phase.into(),
            state: format!("{:?}", game.state),
            clock: clock(
                if at_break {
                    &game.secondary_timer
                } else {
                    &game.primary_timer
                }
                .get_remaining(),
            ),
            secondary_clock: (!at_break && timer_running(&game.secondary_timer))
                .then(|| clock(game.secondary_timer.get_remaining())),
            stopped: game.stopped,
            set_play: calls::set_play_label(game.set_play).into(),
            kicking: game.kicking_side.map(team),
            next,
            allowed: Vec::new(),
            penalties,
            decisions: self
                .events
                .iter()
                .rev()
                .take(history)
                .map(decision)
                .collect(),
        }
    }
}

pub(super) fn decision(event: &super::engine::Event) -> Decision {
    Decision {
        tick: tick(event.time),
        text: event.text.clone(),
        automatic: event.origin == Origin::Automatic,
        accepted: event.accepted,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wire_actions_and_labels_cover_the_local_desk() {
        let id = RobotId::FIRST;
        for (wire, local) in Penalty::ALL.into_iter().zip(calls::PENALTIES) {
            assert_eq!(
                operator_call(RefereeCall::Penalize(id, wire)),
                Some(Call::Penalize(id, local))
            );
        }
        for (wire, local) in Restart::ALL.into_iter().zip(calls::RESTARTS) {
            assert_eq!(
                operator_call(RefereeCall::Restart(id.team, wire)),
                Some(Call::Restart(id.team, local))
            );
        }
        for command in desk_calls(&[id]) {
            assert_eq!(command.label(), operator_call(command).unwrap().label());
        }
    }

    #[test]
    fn desk_uses_game_controller_legality_and_reports_rejected_calls() {
        let field = crate::FieldConfiguration::load(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../etc/parameters"),
            "hsl_middle",
        )
        .unwrap();
        let mut engine = Engine::new(crate::Competition::Middle, field).unwrap();
        let roster = [RobotId::FIRST];
        let desk = engine.desk_snapshot(&roster);
        assert_eq!(desk.next, Some(RefereeCall::Kickoff));
        assert!(desk.allowed.contains(&RefereeCall::Kickoff));
        assert!(!desk.allowed.contains(&RefereeCall::Goal(TeamId::Hulks)));
        assert!(engine.call(Call::Goal(TeamId::Hulks)).is_err());
        let desk = engine.desk_snapshot(&roster);
        assert_eq!(desk.score, [0, 0]);
        assert!(!desk.decisions[0].accepted);
        engine.call(Call::Kickoff).unwrap();
        let desk = engine.desk_snapshot(&roster);
        assert_eq!(desk.next, Some(RefereeCall::Set));
        assert_eq!(desk.state, "Ready");
        assert!(desk.decisions[0].accepted);
        assert_eq!(desk.decisions[0].tick, 0);
    }
}
