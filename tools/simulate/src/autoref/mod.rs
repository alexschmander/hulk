//! Adapt upstream match state and referee decisions to simulator physics and transport.
mod calls;
#[cfg(feature = "local")]
mod desk;
mod engine;
mod physics;
#[cfg(feature = "distributed")]
mod remote;
mod stuck;
#[cfg(test)]
mod tests;
pub(crate) mod transport;

use crate::Competition;
#[cfg(test)]
use crate::Division;
#[cfg(all(test, feature = "local"))]
use crate::RefereeMode;
#[cfg(feature = "local")]
use crate::RobotId;
use crate::TeamId;
#[cfg(feature = "local")]
pub(crate) use calls::{name, short};
#[cfg(feature = "local")]
pub(crate) use desk::team_color;
pub(crate) use engine::{Ball, Engine, Robot, Snapshot};
use game_controller_core::{
    timer::{SignedDuration, Timer},
    types::{Game, Phase, Side, State},
};
use std::sync::{Arc, Mutex};

pub(crate) fn side(team: TeamId) -> Side {
    match team {
        TeamId::Hulks => Side::Home,
        TeamId::Opponents => Side::Away,
    }
}

pub(crate) fn team(side: Side) -> TeamId {
    match side {
        Side::Home => TeamId::Hulks,
        Side::Away => TeamId::Opponents,
    }
}

fn halftime(game: &Game) -> bool {
    (game.phase == Phase::FirstHalf && game.state == State::Finished)
        || (game.phase == Phase::SecondHalf
            && game.state == State::Initial
            && game.secondary_timer.get_remaining().is_positive())
}

fn clock(remaining: SignedDuration) -> String {
    let seconds = remaining.whole_seconds();
    format!(
        "{}{}:{:02}",
        if seconds < 0 { "−" } else { "" },
        seconds.abs() / 60,
        seconds.abs() % 60
    )
}

fn timer_running(timer: &Timer) -> bool {
    matches!(timer, Timer::Started { .. })
}

pub(crate) struct AutoRef {
    pub engine: Arc<Mutex<Engine>>,
    transport: transport::Transport,
    observer: Mutex<physics::Observer>,
}
impl AutoRef {
    pub async fn new(configuration: &crate::Configuration) -> color_eyre::Result<Self> {
        let engine = Arc::new(Mutex::new(Engine::new(
            configuration.competition,
            configuration.field_configuration.as_ref().unwrap().clone(),
        )?));
        let transport = transport::Transport::new(engine.clone()).await?;
        Ok(Self {
            engine,
            transport,
            observer: Mutex::new(physics::Observer::default()),
        })
    }
    pub fn network(&self) -> transport::Endpoints {
        self.transport.endpoints()
    }
    pub fn connect(&mut self, destination: std::net::SocketAddr, clock: ros_z::time::Clock) {
        self.transport
            .connect(destination, self.engine.clone(), clock);
    }
    #[cfg(feature = "local")]
    pub(crate) fn command(&self, name: &str, arguments: &serde_json::Value) -> Result<(), String> {
        use calls::Call;
        let side = || match arguments["team"].as_str() {
            Some("hulks") => Ok(TeamId::Hulks),
            Some("opponents") => Ok(TeamId::Opponents),
            _ => Err("Expected team hulks or opponents".to_owned()),
        };
        let robot = || -> Result<RobotId, String> {
            let number = arguments["number"]
                .as_u64()
                .filter(|n| (1..=5).contains(n))
                .ok_or("Expected robot number 1..5")?;
            Ok(RobotId {
                team: side()?,
                number: number as u8,
            })
        };
        let call = match name {
            "stop_play" => Call::StopPlay,
            "resume_play" => Call::ResumePlay,
            "kickoff" => Call::Kickoff,
            "set" => Call::Set,
            "whistle" => Call::Whistle,
            "ball_free" => Call::BallFree,
            "dropped_ball" => Call::DroppedBall,
            "finish_half" => Call::FinishHalf,
            "second_half" => Call::SecondHalf,
            "referee_timeout" => Call::RefereeTimeout,
            "add_minute" => Call::AddMinute,
            "goal" => Call::Goal(side()?),
            "timeout" => Call::Timeout(side()?),
            "release" => Call::Release(robot()?),
            "restart" => Call::Restart(
                side()?,
                calls::RESTARTS
                    .into_iter()
                    .find(|v| {
                        Some(format!("{v:?}")) == arguments["set_play"].as_str().map(str::to_owned)
                    })
                    .ok_or("Unknown set play")?,
            ),
            "penalize" => Call::Penalize(
                robot()?,
                calls::PENALTIES
                    .into_iter()
                    .find(|v| {
                        Some(format!("{v:?}")) == arguments["penalty"].as_str().map(str::to_owned)
                    })
                    .ok_or("Unknown penalty")?,
            ),
            _ => return Err(format!("Unknown referee call {name}")),
        };
        self.engine.lock().unwrap().call(call)
    }
    pub fn poll(&self) -> Option<String> {
        self.transport.poll()
    }
    pub fn update(
        &self,
        world: &mut crate::bevy_mujoco::MujocoWorld,
        members: &[crate::team::Member],
        dt: std::time::Duration,
    ) -> Result<(), String> {
        self.observer
            .lock()
            .unwrap()
            .update(&mut self.engine.lock().unwrap(), world, members, dt)
    }
    #[cfg(feature = "local")]
    pub fn match_strip(&self, ui: &mut eframe::egui::Ui, desk: &mut bool, compact: bool) {
        desk::match_strip(ui, &mut self.engine.lock().unwrap(), desk, compact);
    }
    /// Returns a player selected from the desk.
    #[cfg(feature = "local")]
    pub fn desk(
        &self,
        ui: &mut eframe::egui::Ui,
        robots: &[RobotId],
        selected: Option<RobotId>,
    ) -> Option<RobotId> {
        desk::desk(ui, &mut self.engine.lock().unwrap(), robots, selected)
    }
    /// Penalty state and calls for the selected player in the panel header.
    #[cfg(feature = "local")]
    pub fn player_calls(&self, ui: &mut eframe::egui::Ui, id: RobotId) {
        let mut engine = self.engine.lock().unwrap();
        desk::penalty_status(ui, engine.core.get_game(false), id);
        desk::penalty_menu(ui, &mut engine, id, false);
        desk::release_button(ui, &mut engine, id);
    }
    #[cfg(feature = "local")]
    pub fn shortcut(&self, stop: bool, next: bool) {
        desk::shortcut(&mut self.engine.lock().unwrap(), stop, next);
    }
    #[cfg(feature = "local")]
    pub fn toast(&self, ui: &eframe::egui::Ui, rect: eframe::egui::Rect) {
        desk::toast(ui, rect, &self.engine.lock().unwrap());
    }
}

/// Runtime catalog for the same calls accepted by the referee command adapter.
#[cfg(feature = "local")]
pub(crate) fn command_schemas() -> serde_json::Value {
    use serde_json::json;
    let mut schemas = serde_json::Map::new();
    for name in [
        "stop_play",
        "resume_play",
        "kickoff",
        "set",
        "whistle",
        "ball_free",
        "dropped_ball",
        "finish_half",
        "second_half",
        "referee_timeout",
        "add_minute",
        "goal",
        "timeout",
        "release",
        "restart",
        "penalize",
    ] {
        let mut fields = serde_json::Map::new();
        if matches!(
            name,
            "goal" | "timeout" | "release" | "restart" | "penalize"
        ) {
            fields.insert(
                "team".into(),
                json!({"type":"string","enum":["hulks","opponents"]}),
            );
        }
        if matches!(name, "release" | "penalize") {
            fields.insert(
                "number".into(),
                json!({"type":"integer","minimum":1,"maximum":5}),
            );
        }
        if name == "restart" {
            fields.insert("set_play".into(),json!({"type":"string","enum":calls::RESTARTS.iter().map(|v|format!("{v:?}")).collect::<Vec<_>>()}));
        }
        if name == "penalize" {
            fields.insert("penalty".into(),json!({"type":"string","enum":calls::PENALTIES.iter().map(|v|format!("{v:?}")).collect::<Vec<_>>()}));
        }
        schemas.insert(name.into(),json!({"type":"object","required":fields.keys().collect::<Vec<_>>(),"properties":fields,"additionalProperties":false}));
    }
    schemas.into()
}
