//! An operator attaches to an existing match. Nothing here owns physics,
//! launches workers, or stops the match on drop.
mod controls;
mod field;
mod robot;
mod viewport;
mod visual;

use crate::{backend::RobotBackend, remote::Session};
use eframe::egui::{self, RichText, Ui};
use simulator_protocol::{Command, Input, Phase, RobotId, Snapshot, robot_id, robot_namespace};
use std::{
    sync::Arc,
    time::{Duration, Instant},
};
use viewport::Viewport;

pub(super) struct Viewer {
    session: Arc<Session>,
    frame: Option<Arc<Snapshot>>,
    samples: visual::Frames,
    viewport: Option<Viewport>,
    error: Option<String>,
    held: Option<Held>,
    steps: u64,
    show_workers: bool,
    show_desk: bool,
    confirm_stop: bool,
}

struct Held {
    id: RobotId,
    index: u8,
    instance: Option<String>,
    start: Instant,
}

impl Viewer {
    pub fn new(session: Arc<Session>) -> Self {
        let error = session.open_panel().err();
        Self {
            session,
            error,
            frame: None,
            samples: Default::default(),
            viewport: None,
            held: None,
            steps: 1,
            show_workers: false,
            show_desk: false,
            confirm_stop: false,
        }
    }

    fn send(&mut self, command: Command) -> bool {
        let Some(frame) = &self.frame else {
            return false;
        };
        match self.session.client.send_at(frame, command) {
            Ok(()) => {
                self.error = None;
                true
            }
            Err(error) => {
                self.error = Some(error);
                false
            }
        }
    }

    fn can_edit(&self, frame: &Snapshot) -> bool {
        !self.session.stale()
            && self.session.client.has_lease()
            && matches!(frame.phase, Phase::Running | Phase::Paused)
            && frame.replacement.is_none()
    }

    pub fn toggle_pause(&mut self) {
        if let Some(frame) = &self.frame
            && self.can_edit(frame)
        {
            self.send(if frame.phase == Phase::Paused {
                Command::Resume
            } else {
                Command::Pause
            });
        }
    }

    pub fn cancel_inputs(&mut self) {
        if let Some(held) = self.held.take() {
            self.send(Command::Button(held.id, Input::Cancel));
        }
        if self.viewport.as_mut().is_some_and(Viewport::cancel_drag) {
            self.send(Command::Cancel);
        }
    }

    pub fn header(&mut self, ui: &mut Ui, backend: &RobotBackend) {
        let Some(frame) = self.session.client.snapshot() else {
            ui.spinner();
            ui.label(format!("Connecting to {}…", self.session.address));
            return;
        };
        let namespace = backend.namespace();
        let selected = robot_id(&namespace);
        if self
            .frame
            .as_ref()
            .is_some_and(|old| old.session != frame.session)
        {
            self.held = None;
            self.viewport = None;
            self.confirm_stop = false;
        }
        self.frame = Some(frame.clone());
        if !self.can_edit(&frame)
            || !ui.input(|i| i.focused)
            || self.held.as_ref().is_some_and(|held| {
                selected != Some(held.id)
                    || !frame
                        .players
                        .iter()
                        .any(|p| p.id == held.id && p.instance == held.instance)
            })
        {
            self.cancel_inputs();
        }
        ui.vertical(|ui| self.controls(ui, &frame, selected, backend));
    }

    pub fn ui(&mut self, ui: &mut Ui, backend: &RobotBackend) {
        if let Some(error) = &self.error {
            ui.colored_label(ui.visuals().error_fg_color, error);
        }
        if let Some(error) = self.session.client.error() {
            ui.colored_label(ui.visuals().warn_fg_color, error);
        }
        let Some(frame) = self.frame.clone() else {
            ui.weak("The simulator can run without this window. Check the match address and the backend process.");
            return;
        };
        if let Some(error) = &frame.error {
            ui.colored_label(ui.visuals().error_fg_color, error);
        }
        if frame.phase == Phase::Stopped {
            ui.weak("This match has ended. Use Settings → Switch match to join another.");
        } else if self.session.stale() {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                "Scene is stale. Waiting for the backend before enabling controls.",
            );
        }
        if matches!(frame.phase, Phase::Paused | Phase::Running) {
            for player in frame.players.iter().filter(|p| p.instance.is_none()) {
                ui.colored_label(
                    ui.visuals().error_fg_color,
                    format!(
                        "{} · {}. Replace this player before running.",
                        short(player.id),
                        player.state
                    ),
                );
            }
        }
        let recording_alerts = frame
            .players
            .iter()
            .filter_map(|player| {
                let recording = &player.status.as_ref()?.recording;
                (recording.error.is_some()
                    || recording.dropped_logs != 0
                    || recording.dropped_samples != 0)
                    .then(|| short(player.id))
            })
            .collect::<Vec<_>>();
        if !recording_alerts.is_empty() {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(
                    ui.visuals().error_fg_color,
                    format!(
                        "Recording errors or drops on {}",
                        recording_alerts.join(", ")
                    ),
                );
                if ui.link("Review worker details").clicked() {
                    self.show_workers = true;
                }
            });
        }
        let selected = robot_id(&backend.namespace());
        self.dialogs(ui, &frame, selected, backend);
        let Some(scene) = &frame.scene else {
            egui::ScrollArea::vertical().show(ui, |ui| self.roster(ui, &frame, selected, backend));
            return;
        };
        let rect = ui.available_rect_before_wrap();
        if !rect.is_finite() || rect.width() < 2. || rect.height() < 2. {
            self.cancel_inputs();
            return;
        }
        if self
            .viewport
            .as_ref()
            .is_none_or(|view| view.field() != scene.field)
        {
            let renderer = ui
                .ctx()
                .data(|data| data.get_temp(egui::Id::unique(super::RENDER_STATE_ID)));
            let Some(renderer) = renderer else {
                ui.label("The simulator requires Twix's wgpu renderer.");
                return;
            };
            match Viewport::new(renderer, scene.field, rect.aspect_ratio()) {
                Ok(view) => self.viewport = Some(view),
                Err(error) => {
                    ui.colored_label(ui.visuals().error_fg_color, error);
                    return;
                }
            }
        }
        let enabled = self.can_edit(&frame);
        let now = Instant::now();
        self.samples.push(frame.clone(), now);
        let Some(display) = self.samples.display(now) else {
            return;
        };
        let view = self.viewport.as_mut().unwrap();
        let action = view.ui(ui, rect, &frame, &display, selected, enabled);
        if let Some(id) = action.selection
            && let Err(error) = backend.set_namespace(robot_namespace(id))
        {
            self.error = Some(format!("{error:#}"));
        }
        for command in action.commands {
            if !self.send(command) {
                self.cancel_inputs();
                break;
            }
        }
        if frame.phase == Phase::Running
            || self.held.is_some()
            || self.viewport.as_ref().is_some_and(Viewport::interacting)
        {
            ui.ctx().request_repaint_after(Duration::from_millis(16));
        }
    }
}

impl Drop for Viewer {
    fn drop(&mut self) {
        self.cancel_inputs();
        self.session.close_panel();
    }
}

fn short(id: RobotId) -> String {
    format!(
        "{}{}",
        if id.team == simulator_protocol::TeamId::Hulks {
            "H"
        } else {
            "O"
        },
        id.number
    )
}

fn player_color(frame: &Snapshot, id: RobotId) -> egui::Color32 {
    frame
        .players
        .iter()
        .find(|p| p.id == id)
        .and_then(|p| p.status.as_ref()?.jersey)
        .map(|[r, g, b]| egui::Color32::from_rgb(r, g, b))
        .unwrap_or_else(|| {
            if id.team == simulator_protocol::TeamId::Hulks {
                egui::Color32::from_rgb(28, 110, 184)
            } else {
                egui::Color32::from_rgb(204, 70, 65)
            }
        })
}

fn clock(tick: u64) -> RichText {
    let ms = tick.saturating_mul(simulator_protocol::STEP_NS as u64) / 1_000_000;
    RichText::new(format!(
        "{:02}:{:02}.{:03}",
        ms / 60_000,
        (ms / 1000) % 60,
        ms % 1000
    ))
    .monospace()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::remote::{
        IDLE_SCOPE, Remote,
        tests::{serve, snapshot},
    };
    use egui::{Context, Event, FullOutput, PointerButton, Pos2, RawInput, Rect, epaint::Shape};
    use simulator_protocol::scene::{Referee, RefereeCall, SceneEdit};
    use std::sync::Mutex;
    use tokio::{
        runtime::Handle,
        time::{sleep, timeout},
    };

    fn button(output: &FullOutput, label: &str) -> Pos2 {
        output
            .shapes
            .iter()
            .find_map(|shape| match &shape.shape {
                Shape::Text(text) if text.galley.text() == label => {
                    Some(Rect::from_min_size(text.pos, text.galley.size()).center())
                }
                _ => None,
            })
            .unwrap_or_else(|| panic!("missing button {label}"))
    }

    fn pointer(pos: Pos2, pressed: bool) -> Event {
        Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Default::default(),
        }
    }

    fn click(pos: Pos2) -> Vec<Event> {
        vec![
            Event::PointerMoved(pos),
            pointer(pos, true),
            pointer(pos, false),
        ]
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn match_toolbar_submits_actions_and_cancels_a_hold_on_focus_loss() {
        let wait = Duration::from_secs(5);
        let mut frame = snapshot();
        frame.phase = Phase::Paused;
        let id = frame.players[0].id;
        let state = Arc::new(Mutex::new(frame));
        let (address, commands) = serve(state.clone());
        let next = || commands.recv_timeout(wait).expect("no viewer command");
        let context = Context::default();
        let backend = RobotBackend::new_scoped(
            Handle::current(),
            None,
            robot_namespace(id),
            Some(IDLE_SCOPE.into()),
        )
        .await
        .unwrap();
        let remote = Remote::connect(address, &context, false);
        let mut viewer = Viewer::new(remote.session.clone());
        assert!(matches!(next(), Command::Acquire));
        timeout(wait, async {
            while !remote.session.client.has_lease() {
                sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .unwrap();
        let mut draw = |events, focused| {
            context.run_ui(
                RawInput {
                    screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(1150., 700.))),
                    focused,
                    events,
                    ..Default::default()
                },
                |ui| {
                    ui.horizontal(|ui| viewer.header(ui, &backend));
                },
            )
        };
        draw(vec![], true);
        let mut output = draw(vec![], true);
        for label in [
            "Run",
            "Step",
            "Whistle",
            "Add ball",
            "Reset pose",
            "Replace…",
        ] {
            output = draw(click(button(&output, label)), true);
            match (label, next()) {
                ("Run", Command::Resume)
                | ("Step", Command::Advance(1))
                | ("Whistle", Command::Whistle)
                | ("Add ball", Command::Edit(SceneEdit::AddBall { .. })) => {}
                ("Reset pose", Command::Edit(SceneEdit::ResetRobot { id: target }))
                | ("Replace…", Command::PrepareReplacement(target)) => assert_eq!(target, id),
                (label, command) => panic!("unexpected command {command:?} for {label}"),
            }
        }
        let stand = button(&output, "Stand");
        draw(vec![Event::PointerMoved(stand), pointer(stand, true)], true);
        assert!(matches!(next(), Command::Button(robot, Input::Press(1)) if robot == id));
        draw(vec![], false);
        assert!(matches!(next(), Command::Button(robot, Input::Cancel) if robot == id));
        draw(vec![pointer(stand, false)], true);
        assert!(
            commands.recv_timeout(Duration::from_millis(100)).is_err(),
            "cancelled button re-fired on release"
        );
        state.lock().unwrap().scene.as_mut().unwrap().referee = Some(Referee {
            enabled: true,
            score: [0; 2],
            budgets: [1200; 2],
            returns: vec![],
            phase: "First half".into(),
            state: "Set".into(),
            clock: "10:00".into(),
            secondary_clock: None,
            stopped: false,
            set_play: String::new(),
            kicking: Some(id.team),
            next: Some(RefereeCall::Whistle),
            allowed: vec![RefereeCall::Whistle],
            penalties: Vec::new(),
            decisions: Vec::new(),
        });
        timeout(wait, async {
            while remote
                .session
                .client
                .snapshot()
                .unwrap()
                .scene
                .as_ref()
                .unwrap()
                .referee
                .is_none()
            {
                sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .unwrap();
        draw(vec![], true);
        let output = draw(vec![], true);
        draw(click(button(&output, "Whistle")), true);
        let whistle = next();
        assert!(
            matches!(whistle, Command::Referee(RefereeCall::Whistle)),
            "{whistle:?}"
        );
        draw(click(button(&output, "Stop match…")), true);
        assert!(viewer.confirm_stop);
        assert!(commands.try_recv().is_err());
        drop(viewer);
        assert!(matches!(next(), Command::Release));
    }
}
