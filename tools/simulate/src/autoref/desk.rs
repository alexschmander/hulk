//! Bind the shared controls to the local GameController. In-process actions
//! still take effect immediately, even while simulation time is stopped.
use super::{
    calls::Call,
    engine::Engine,
    presentation::{decision, operator_call},
};
use crate::RobotId;
use eframe::egui::{Rect, Ui};
use simulator_protocol::scene::RefereeCall;
use simulator_ui::referee::{self, Controls, Desk};
use std::time::Duration;

impl Controls for Engine {
    fn editable(&self) -> bool {
        true
    }

    fn allowed(&mut self, command: RefereeCall) -> bool {
        operator_call(command).is_none_or(|call| self.allowed(call))
    }

    fn submit(&mut self, command: RefereeCall) {
        if let RefereeCall::Enable(enabled) = command {
            self.enabled = enabled;
        } else if let Some(call) = operator_call(command) {
            let _ = self.call(call);
        }
    }

    fn help(&self, command: RefereeCall, allowed: bool) -> String {
        let Some(call) = operator_call(command) else {
            return command.label().into();
        };
        let game = self.core.get_game(false);
        if allowed {
            call.hint(game)
        } else {
            call.refusal(game)
        }
    }

    fn decision_age(&self, index: usize) -> Duration {
        self.events
            .iter()
            .rev()
            .nth(index)
            .map_or(Duration::MAX, |event| event.logged.elapsed())
    }
}

pub fn match_strip(ui: &mut Ui, engine: &mut Engine, open: &mut bool, compact: bool) {
    let game = engine.desk_view(&[], 0);
    referee::match_strip(
        ui,
        &mut Desk {
            game: &game,
            controls: engine,
        },
        open,
        compact,
    );
}

pub fn player_calls(ui: &mut Ui, engine: &mut Engine, id: RobotId) {
    let game = engine.desk_view(&[id], 0);
    referee::player_calls(
        ui,
        &mut Desk {
            game: &game,
            controls: engine,
        },
        id,
    );
}

pub fn desk(
    ui: &mut Ui,
    engine: &mut Engine,
    robots: &[RobotId],
    selected: Option<RobotId>,
) -> Option<RobotId> {
    let game = engine.desk_view(robots, engine.events.len());
    referee::contents(
        ui,
        &mut Desk {
            game: &game,
            controls: engine,
        },
        robots,
        selected,
    )
}

pub fn toast(ui: &Ui, rect: Rect, engine: &Engine) {
    if let Some(event) = engine.events.back() {
        referee::toast(ui, rect, &decision(event), event.logged.elapsed());
    }
}

/// Keyboard calls from the running panel: Shift+Space stops or resumes play, N advances.
pub fn shortcut(engine: &mut Engine, stop: bool, next: bool) {
    let game = engine.core.get_game(false);
    let call = if stop {
        Some(if game.stopped {
            Call::ResumePlay
        } else {
            Call::StopPlay
        })
    } else if next {
        Call::next(game)
    } else {
        None
    };
    // Refusals are logged and shown like any other call.
    if let Some(call) = call {
        let _ = engine.call(call);
    }
}
