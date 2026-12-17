//! An operator attaches to an existing match. Nothing here owns physics,
//! launches workers, or stops the match on drop.
mod controls;
mod field;
mod referee;
mod robot;
mod viewport;
mod visual;

use crate::{backend::RobotBackend, remote::Session};
use eframe::egui::{self, Ui};
use simulator_protocol::{Command, Input, Phase, RobotId, Snapshot, robot_id, robot_namespace};
use simulator_ui::referee::short;
use std::{
    sync::Arc,
    time::{Duration, Instant},
};
use viewport::Viewport;

#[derive(PartialEq, Eq)]
enum WorkerTab {
    Players,
    Timing,
    Match,
}

pub(super) struct Viewer {
    session: Arc<Session>,
    frame: Option<Arc<Snapshot>>,
    samples: visual::Frames,
    viewport: Option<Viewport>,
    error: Option<String>,
    held: Option<Held>,
    steps: u64,
    show_workers: bool,
    worker_tab: WorkerTab,
    show_desk: bool,
    decisions: referee::Arrivals,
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
            worker_tab: WorkerTab::Players,
            show_desk: false,
            decisions: Default::default(),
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
        !self.confirm_stop
            && !self.session.stale()
            && self.session.client.has_lease()
            && matches!(frame.phase, Phase::Running | Phase::Paused)
            && frame.replacement.is_none()
            && !frame.deployment.as_ref().is_some_and(|d| d.pending)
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
        if let Some(replacement) = &frame.replacement
            && self
                .frame
                .as_ref()
                .and_then(|f| f.replacement.as_ref())
                .is_none_or(|old| old.token != replacement.token)
        {
            self.show_desk = false;
            self.show_workers = true;
        }
        self.decisions.observe(self.frame.as_deref(), &frame);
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
                    self.worker_tab = WorkerTab::Players;
                    self.show_desk = false;
                }
            });
        }
        if let Some(deployment) = frame.deployment.as_ref().filter(|d| d.pending) {
            ui.horizontal_wrapped(|ui| {
                ui.spinner();
                ui.label(format!(
                    "Deploying at tick {}   ·   {} of {} in Initial",
                    deployment.tick,
                    deployment.ready,
                    deployment.plan.targets.len()
                ));
                if self.session.client.has_lease() && ui.button("Cancel deployment").clicked() {
                    self.send(Command::CancelDeployment(deployment.plan.token.clone()));
                }
            });
        }
        let selected = robot_id(&backend.namespace());
        self.stop_overlay(ui, &frame);
        let Some(scene) = &frame.scene else {
            egui::ScrollArea::vertical().show(ui, |ui| self.roster(ui, &frame, selected, backend));
            return;
        };
        if let Some(game) = &scene.referee
            && !self.confirm_stop
        {
            let was_open = self.show_desk;
            self.referee_keys(ui, &frame, game);
            if self.show_desk && !was_open {
                self.show_workers = false;
            }
        }
        if self.show_workers {
            self.worker_panel(ui, &frame, selected, backend);
        } else if self.show_desk
            && let Some(game) = &scene.referee
        {
            self.referee_desk(ui, &frame, game, selected, backend);
        }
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
        let notices = if frame.phase == Phase::Paused && !view.interacting() {
            simulator_ui::paused_chip(ui, rect)
        } else {
            rect
        };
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
        if let Some(event) = scene
            .referee
            .as_ref()
            .and_then(|game| game.decisions.first())
        {
            simulator_ui::referee::toast(ui, notices, event, self.decisions.age(0));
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::remote::{
        IDLE_SCOPE, Remote,
        tests::{serve, snapshot},
    };
    use egui::{Context, Event, FullOutput, PointerButton, Pos2, RawInput, Rect, epaint::Shape};
    use simulator_protocol::scene::{Decision, Referee, RefereeCall, SceneEdit};
    use std::sync::{Mutex, mpsc};
    use tokio::{
        runtime::Handle,
        time::{sleep, timeout},
    };

    const WAIT: Duration = Duration::from_secs(5);

    async fn operator(
        state: Arc<Mutex<Snapshot>>,
    ) -> (Context, RobotBackend, Viewer, mpsc::Receiver<Command>) {
        let id = state.lock().unwrap().players[0].id;
        let (address, commands) = serve(state);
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
        let viewer = Viewer::new(remote.session);
        assert!(matches!(
            commands.recv_timeout(WAIT).unwrap(),
            Command::Acquire
        ));
        timeout(WAIT, async {
            while !viewer.session.client.has_lease() {
                sleep(Duration::from_millis(5)).await;
            }
        })
        .await
        .unwrap();
        (context, backend, viewer, commands)
    }

    fn button(output: &FullOutput, label: &str) -> Pos2 {
        output
            .shapes
            .iter()
            .find_map(|shape| match &shape.shape {
                Shape::Text(text)
                    if text.galley.text() == label
                        || text
                            .galley
                            .text()
                            .strip_suffix(label)
                            .is_some_and(|p| p.ends_with(' ')) =>
                {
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

    fn referee(id: RobotId) -> Referee {
        Referee {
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
        }
    }

    #[test]
    fn only_new_decisions_in_the_same_match_trigger_notifications() {
        let mut frame = snapshot();
        let mut game = referee(frame.players[0].id);
        let decision = |text: &str| Decision {
            tick: frame.tick,
            text: text.into(),
            accepted: true,
            automatic: false,
        };
        game.decisions = vec![decision("Play stopped"), decision("Kickoff")];
        frame.scene.as_mut().unwrap().referee = Some(game.clone());
        let mut log = referee::Arrivals::default();
        log.observe(None, &frame);
        assert_eq!(log.age(0), Duration::MAX);

        // The bounded log discarded the oldest event. The paused tick is unchanged.
        let mut resumed = frame.clone();
        game.decisions.pop();
        game.decisions.insert(0, decision("Play resumed"));
        resumed.scene.as_mut().unwrap().referee = Some(game);
        log.observe(Some(&frame), &resumed);
        let age = log.age(0);
        assert!(age < Duration::MAX);
        assert_eq!(log.age(1), Duration::MAX);
        log.observe(Some(&resumed), &resumed);
        assert!(log.age(0) >= age);
        let mut other = resumed.clone();
        other.session.push_str("-new");
        log.observe(Some(&resumed), &other);
        assert_eq!(log.age(0), Duration::MAX);
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn referee_and_worker_tiles_reserve_space_beside_or_below_the_scene() {
        let mut frame = snapshot();
        let id = frame.players[0].id;
        frame.scene.as_mut().unwrap().referee = Some(referee(id));
        let (context, backend, mut viewer, _commands) = operator(Arc::new(Mutex::new(frame))).await;
        for width in [1060., 590.] {
            let draw = |viewer: &mut Viewer, events| {
                let mut area = Rect::NOTHING;
                let output = context.run_ui(
                    RawInput {
                        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(width, 700.))),
                        events,
                        ..Default::default()
                    },
                    |ui| {
                        ui.horizontal(|ui| viewer.header(ui, &backend));
                        viewer.ui(ui, &backend);
                        area = ui.available_rect_before_wrap();
                    },
                );
                (area, output)
            };
            let toggle = |area: Rect, output: &FullOutput| {
                if width >= 760. {
                    return click(button(output, "Referee desk"));
                }
                let key = |pressed| Event::Key {
                    key: egui::Key::R,
                    physical_key: None,
                    pressed,
                    repeat: false,
                    modifiers: egui::Modifiers::NONE,
                };
                vec![Event::PointerMoved(area.center()), key(true), key(false)]
            };
            draw(&mut viewer, vec![]);
            let (full, output) = draw(&mut viewer, vec![]);
            draw(&mut viewer, toggle(full, &output));
            let (scene, output) = draw(&mut viewer, vec![]);
            if width > 760. {
                assert!(
                    scene.width() < full.width() - 240.,
                    "desk must dock on the right"
                );
                assert_eq!(scene.height(), full.height());
            } else {
                assert!(
                    scene.height() < full.height() - 100.,
                    "desk must dock at the bottom"
                );
                assert_eq!(scene.width(), full.width());
            }
            assert!(!scene.contains(button(&output, "Automatic calls")));
            draw(&mut viewer, click(button(&output, "Workers")));
            let (workers, output) = draw(&mut viewer, vec![]);
            assert!(viewer.show_workers && !viewer.show_desk);
            assert!(!workers.contains(button(&output, "Timing")));
            if width >= 760. {
                assert!(workers.width() < full.width() - 240.);
                assert_eq!(workers.height(), full.height());
            } else {
                assert!(workers.height() < full.height() - 100.);
                assert_eq!(workers.width(), full.width());
            }
            draw(&mut viewer, click(button(&output, "Workers")));
            assert_eq!(draw(&mut viewer, vec![]).0, full);
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn live_telemetry_keeps_toolbar_targets_and_viewport_in_place() {
        let frame = snapshot();
        let id = frame.players[0].id;
        let (context, backend, mut viewer, _commands) =
            operator(Arc::new(Mutex::new(frame.clone()))).await;
        let mut later = frame.clone();
        later.tick = 3_654_321;
        later.scene.as_mut().unwrap().sampled_tick = later.tick;
        later.actual_speed = 12.35;
        later.limiting = Some(id);
        for width in [1150., 830., 760., 640., 590., 485.] {
            let mut draw = |snapshot: &Snapshot| {
                let mut bottom = 0.;
                let output = context.run_ui(
                    RawInput {
                        screen_rect: Some(Rect::from_min_size(Pos2::ZERO, egui::vec2(width, 700.))),
                        ..Default::default()
                    },
                    |ui| {
                        ui.horizontal(|ui| {
                            ui.vertical(|ui| viewer.controls(ui, snapshot, Some(id), &backend));
                        });
                        bottom = ui.cursor().top();
                    },
                );
                (output, bottom)
            };
            draw(&frame);
            let (before, top) = draw(&frame);
            let (after, new_top) = draw(&later);
            let mut paused = later.clone();
            paused.phase = Phase::Paused;
            let (stopped, paused_top) = draw(&paused);
            for label in ["Workers", "Stand", "Step"] {
                assert_eq!(
                    button(&before, label),
                    button(&after, label),
                    "{label} moved as the telemetry changed at width {width}"
                );
                assert_eq!(
                    button(&before, label),
                    button(&stopped, label),
                    "{label} moved on pause at width {width}"
                );
            }
            assert_eq!(top, new_top, "viewport shifted at width {width}");
            assert_eq!(
                top, paused_top,
                "viewport shifted on pause at width {width}"
            );
            assert!(
                !after.shapes.iter().any(|s| matches!(&s.shape,
                    Shape::Text(t) if t.galley.text().ends_with(" ms")
                )),
                "snapshot age belongs in the timing details"
            );
            if width >= 590. {
                let mut kickoff = frame.clone();
                let mut game = referee(id);
                game.phase = "1st half".into();
                game.state = "Initial".into();
                game.next = Some(RefereeCall::Kickoff);
                kickoff.scene.as_mut().unwrap().referee = Some(game.clone());
                let (initial, _) = draw(&kickoff);
                game.state = "Ready".into();
                game.next = Some(RefereeCall::Set);
                game.set_play = "Kickoff".into();
                game.secondary_clock = Some("0:45".into());
                kickoff.scene.as_mut().unwrap().referee = Some(game);
                let (ready, _) = draw(&kickoff);
                assert_eq!(
                    button(&initial, "Step"),
                    button(&ready, "Step"),
                    "restart details shifted the simulation controls at width {width}"
                );
            }
        }
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn match_toolbar_submits_actions_and_cancels_a_hold_on_focus_loss() {
        let mut frame = snapshot();
        frame.phase = Phase::Paused;
        let id = frame.players[0].id;
        let state = Arc::new(Mutex::new(frame));
        let (context, backend, mut viewer, commands) = operator(state.clone()).await;
        let session = viewer.session.clone();
        let next = || commands.recv_timeout(WAIT).expect("no viewer command");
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
        state.lock().unwrap().scene.as_mut().unwrap().referee = Some(referee(id));
        timeout(WAIT, async {
            while session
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
