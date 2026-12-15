use super::{Held, Viewer, clock, short};
use crate::backend::RobotBackend;
use eframe::egui::{self, Button, Color32, RichText, Ui};
use simulator_protocol::{
    Build, Command, Input, Phase, Player, RobotId, SPEEDS, Snapshot, TeamId, robot_namespace,
    scene::{MAX_BALLS, Penalty, Pose, Referee, RefereeCall as Call, Restart, Scene, SceneEdit},
};
use std::time::Instant;

impl Viewer {
    pub(super) fn controls(
        &mut self,
        ui: &mut Ui,
        frame: &Snapshot,
        selected: Option<RobotId>,
        backend: &RobotBackend,
    ) {
        let referee = frame.scene.as_ref().and_then(|s| s.referee.as_ref());
        let enabled = self.can_edit(frame);
        let operator = self.session.client.has_lease() && !self.session.stale();
        if let Some(game) = referee {
            ui.horizontal_wrapped(|ui| {
                ui.strong(format!(
                    "HULKs  {} – {}  Opponents",
                    game.score[0], game.score[1]
                ));
                ui.monospace(&game.clock);
                ui.label(format!("{} · {}", game.phase, game.state));
                if !game.set_play.is_empty() {
                    ui.label(&game.set_play);
                }
                if let Some(team) = game.kicking {
                    ui.weak(team.name());
                }
                if let Some(clock) = &game.secondary_clock {
                    ui.monospace(clock);
                }
                ui.add_enabled_ui(enabled, |ui| {
                    let stop = if game.stopped {
                        Call::ResumePlay
                    } else {
                        Call::StopPlay
                    };
                    self.call(ui, game, stop);
                    if let Some(next) = game.next {
                        self.call(ui, game, next);
                    }
                });
                ui.toggle_value(&mut self.show_desk, "Referee desk");
            });
        }
        ui.horizontal_wrapped(|ui| {
            let paused = frame.phase == Phase::Paused;
            let label = match frame.phase {
                Phase::Paused => "Run",
                Phase::Running => "Pause",
                Phase::Waiting => "Waiting",
                Phase::Failed => "Failed",
                Phase::Stopped => "Stopped",
            };
            if ui.add_enabled(enabled, Button::new(RichText::new(label).strong()))
                .on_hover_text("Run or pause at a complete physics tick (Space)").clicked()
            {
                self.toggle_pause();
            }
            ui.label(clock(frame.tick)).on_hover_ui(|ui| {
                ui.label(format!("Match tick {} · scene revision {}", frame.tick, frame.revision));
                self.acknowledgement(ui);
            });
            if let Some(scene) = &frame.scene {
                ui.weak(format!("Pose @ {}", scene.sampled_tick))
                    .on_hover_text("Physics tick at which the latest link and ball poses were evaluated");
            }
            ui.add_enabled_ui(enabled && paused, |ui| {
                if ui.button("Step").on_hover_text("Advance exactly one physics tick (2 ms)").clicked() {
                    self.send(Command::Advance(1));
                }
                ui.menu_button("Advance", |ui| {
                    ui.add(egui::DragValue::new(&mut self.steps).range(1..=500_000).suffix(" ticks"));
                    if ui.button(format!("Advance {:.3} s", self.steps as f64 * 0.002)).clicked() {
                        self.send(Command::Advance(self.steps));
                        ui.close();
                    }
                });
            });
            if let Some(steps) = frame.remaining_steps.filter(|n| *n > 0) {
                ui.label(format!("{steps} left"));
            }
            ui.add_enabled_ui(enabled, |ui| {
                egui::ComboBox::from_id_salt("match_speed")
                    .width(55.).selected_text(format!("{}×", frame.speed))
                    .show_ui(ui, |ui| {
                        for speed in SPEEDS {
                            if ui.selectable_label(frame.speed == speed, format!("{speed}×")).clicked() {
                                self.send(Command::SetSpeed(speed));
                            }
                        }
                    });
            });
            if frame.phase == Phase::Running {
                ui.weak(format!("{:.2}× actual", frame.actual_speed));
                if let Some(id) = frame.limiting {
                    ui.weak(format!("Limit {}", short(id))).on_hover_text("Slowest worker on the latest completed exchange");
                }
            }
            if let Some(age) = self.session.client.age() {
                ui.weak(format!("{} ms", age.as_millis())).on_hover_text("Age of last complete snapshot on this laptop");
            }
            ui.toggle_value(&mut self.show_workers, "Workers");
            if operator {
                if ui.button("Release control").on_hover_text(
                    "Release the simulator command lease. ROS-Z writes remain available on this trusted router."
                ).clicked() {
                    self.cancel_inputs();
                    self.send(Command::Release);
                }
                if ui.add_enabled(frame.phase != Phase::Stopped, Button::new("Stop match…")).clicked() {
                    self.confirm_stop = true;
                }
            } else if ui.add_enabled(frame.phase != Phase::Stopped && !self.session.stale(), Button::new("Take control")).on_hover_text(
                "Request the simulator command lease. The current operator can release it."
            ).clicked() {
                self.send(Command::Acquire);
            }
        });
        if let Some(scene) = &frame.scene {
            ui.horizontal_wrapped(|ui| {
                if referee.is_none() {
                    ui.add_enabled_ui(enabled, |ui| {
                        if ui
                            .button("Whistle")
                            .on_hover_text("Send a 750 ms whistle to both teams")
                            .clicked()
                        {
                            self.send(Command::Whistle);
                        }
                        let placement = ball_placement(scene);
                        if ui
                            .add_enabled(placement.is_some(), Button::new("Add ball"))
                            .on_disabled_hover_text("Ball limit reached or no space near midfield")
                            .clicked()
                            && let Some(pose) = placement
                        {
                            self.send(Command::Edit(SceneEdit::AddBall {
                                pose,
                                velocity_m_s: [0.; 3],
                            }));
                        }
                    });
                    if frame.speed != 1. {
                        ui.weak("External GC stays at 1×");
                    }
                }
                ui.separator();
                egui::ComboBox::from_id_salt("selected_player")
                    .width(52.)
                    .selected_text(selected.map(short).unwrap_or_else(|| "Player".into()))
                    .show_ui(ui, |ui| {
                        for player in &frame.players {
                            if ui
                                .selectable_label(
                                    Some(player.id) == selected,
                                    format!("/{}", player.id),
                                )
                                .clicked()
                                && let Err(error) =
                                    backend.set_namespace(robot_namespace(player.id))
                            {
                                self.error = Some(format!("{error:#}"));
                            }
                        }
                    });
                if let Some(player) = frame.players.iter().find(|p| Some(p.id) == selected) {
                    if let Some(status) = &player.status {
                        let led = status
                            .led
                            .map_or(Color32::GRAY, |[r, g, b]| Color32::from_rgb(r, g, b));
                        ui.colored_label(led, "●")
                            .on_hover_text(format!("LED {:?}", status.led));
                        ui.label(&status.primary).on_hover_text(&status.detail);
                        ui.weak(if status.recording.mcap_enabled {
                            "REC"
                        } else {
                            "LOGS"
                        })
                        .on_hover_text(format!("{} · {}", player.host, status.recording.directory));
                    }
                    ui.add_enabled_ui(enabled && player.scope.is_some(), |ui| {
                        self.buttons(ui, player);
                        if ui
                            .button("Reset pose")
                            .on_hover_text(
                                "Return this player to its spawn slot at a complete tick",
                            )
                            .clicked()
                        {
                            self.send(Command::Edit(SceneEdit::ResetRobot { id: player.id }));
                        }
                    });
                    if ui
                        .add_enabled(enabled, Button::new("Replace…"))
                        .on_hover_text("Pause at a completed tick and stage a fresh robot stack")
                        .clicked()
                    {
                        self.cancel_inputs();
                        self.send(Command::PrepareReplacement(player.id));
                    }
                    if let Some(game) = referee {
                        ui.add_enabled_ui(enabled, |ui| self.player_calls(ui, game, player.id));
                    }
                }
                if let Some(viewport) = &mut self.viewport {
                    viewport.toolbar(ui);
                }
            });
        }
    }

    fn buttons(&mut self, ui: &mut Ui, player: &Player) {
        let id = player.id;
        for (index, label, tip) in [
            (0, "F1", "Tap to enter Damping"),
            (
                1,
                "Stand",
                "Tap for Prepare. Hold for one second and release to enter Initial.",
            ),
            (
                2,
                "Walk",
                "Hold for one second and release to enter Playing from Initial.",
            ),
        ] {
            let response = ui.button(label).on_hover_text(tip);
            let down = response.is_pointer_button_down_on();
            let held_here = self
                .held
                .as_ref()
                .is_some_and(|h| h.id == id && h.index == index);
            if held_here {
                if !down {
                    self.held = None;
                    self.send(Command::Button(id, Input::Release(index)));
                } else if let Some(held) = &self.held {
                    let elapsed = held.start.elapsed().as_secs_f32().min(1.);
                    let mut bar = response.rect.shrink(2.);
                    bar.set_top(bar.bottom() - 3.);
                    bar.set_width(bar.width() * elapsed);
                    ui.painter()
                        .rect_filled(bar, 1., ui.visuals().selection.stroke.color);
                }
            } else if ui.is_enabled()
                && self.held.is_none()
                // A pointer-up after a cancellation can still count as an
                // egui click. Only a fresh press may start a pointer gesture.
                && ui.input(|i| {
                    i.focused && ((i.pointer.primary_pressed() && (down || response.clicked()))
                        || (!i.pointer.primary_released() && response.clicked()))
                })
                && self.send(Command::Button(id, Input::Press(index)))
            {
                if down {
                    self.held = Some(Held {
                        id,
                        index,
                        instance: player.instance.clone(),
                        start: Instant::now(),
                    });
                } else {
                    self.send(Command::Button(id, Input::Release(index)));
                }
            }
        }
    }

    fn call(&mut self, ui: &mut Ui, game: &Referee, call: Call) {
        if ui
            .add_enabled(game.allowed.contains(&call), Button::new(call.label()))
            .clicked()
        {
            self.send(Command::Referee(call));
        }
    }

    fn player_calls(&mut self, ui: &mut Ui, game: &Referee, id: RobotId) {
        if let Some(penalty) = game.penalties.iter().find(|entry| entry.id == id) {
            ui.strong(&penalty.label);
            if let Some(clock) = &penalty.clock {
                ui.monospace(clock);
            }
        }
        ui.menu_button("Penalty", |ui| {
            for penalty in Penalty::ALL {
                self.call(ui, game, Call::Penalize(id, penalty));
            }
        });
        self.call(ui, game, Call::Release(id));
    }

    fn referee_desk(&mut self, ui: &mut Ui, frame: &Snapshot, game: &Referee) {
        let enabled = self.can_edit(frame);
        ui.add_enabled_ui(enabled, |ui| {
            let mut automatic = game.enabled;
            if ui.checkbox(&mut automatic, "Automatic calls").changed() {
                self.send(Command::Referee(Call::Enable(automatic)));
            }
            ui.horizontal_wrapped(|ui| {
                for call in [
                    Call::StopPlay,
                    Call::ResumePlay,
                    Call::Kickoff,
                    Call::Set,
                    Call::Whistle,
                    Call::BallFree,
                    Call::DroppedBall,
                    Call::FinishHalf,
                    Call::SecondHalf,
                    Call::RefereeTimeout,
                    Call::AddMinute,
                ] {
                    self.call(ui, game, call);
                }
            });
            for (index, team) in TeamId::ALL.into_iter().enumerate() {
                ui.separator();
                ui.horizontal_wrapped(|ui| {
                    ui.strong(if team == TeamId::Hulks {
                        "HULKs"
                    } else {
                        "Opponents"
                    });
                    ui.weak(format!("{} messages left", game.budgets[index]));
                    self.call(ui, game, Call::Goal(team));
                    self.call(ui, game, Call::Timeout(team));
                    ui.menu_button("Restart", |ui| {
                        for restart in Restart::ALL {
                            self.call(ui, game, Call::Restart(team, restart));
                        }
                    });
                });
                for player in frame.players.iter().filter(|p| p.id.team == team) {
                    ui.horizontal_wrapped(|ui| {
                        ui.monospace(short(player.id));
                        self.player_calls(ui, game, player.id);
                        if let Some((_, tick)) =
                            game.returns.iter().find(|(id, _)| *id == player.id)
                        {
                            ui.weak(format!("Last return @ {tick}"));
                        }
                    });
                }
            }
        });
        ui.separator();
        ui.strong("Recent decisions");
        for decision in &game.decisions {
            ui.horizontal_wrapped(|ui| {
                ui.label(clock(decision.tick));
                ui.weak(if decision.automatic { "Auto" } else { "Desk" });
                if decision.accepted {
                    ui.label(&decision.text);
                } else {
                    ui.colored_label(ui.visuals().warn_fg_color, &decision.text);
                }
            });
        }
    }

    fn acknowledgement(&self, ui: &mut Ui) {
        if let Some(outcome) = self.session.client.last_outcome() {
            let result = if outcome.error.is_none() {
                "applied"
            } else {
                "rejected"
            };
            ui.label(format!(
                "Last command {result} at tick {} · revision {}",
                outcome.tick, outcome.revision,
            ));
        }
    }

    pub(super) fn roster(
        &mut self,
        ui: &mut Ui,
        frame: &Snapshot,
        selected: Option<RobotId>,
        backend: &RobotBackend,
    ) {
        ui.label(format!(
            "{} · match {}",
            self.session.address, frame.session
        ));
        ui.weak(&frame.router);
        self.acknowledgement(ui);
        ui.weak("Trusted LAN only. The operator lease covers match controls. ROS-Z clients can still write parameters.");
        ui.collapsing("Match settings", |ui| {
            ui.monospace(serde_json::to_string_pretty(&frame.settings).unwrap_or_default());
            ui.label("Backend binary");
            ui.monospace(&frame.server_binary);
        });
        let metrics = &frame.metrics;
        ui.label(format!(
            "Barrier p50 {:.0} µs   p99 {:.0} µs   ·   {} missed budgets   ·   {} watchdogs",
            metrics.barrier.p50_ns as f64 / 1000.,
            metrics.barrier.p99_ns as f64 / 1000.,
            metrics.missed_budgets,
            metrics.watchdogs,
        ));
        ui.collapsing("Timing details", |ui| {
            egui::Grid::new(ui.scope_id().with("match_timing"))
                .striped(true)
                .show(ui, |ui| {
                    for label in ["Time (µs)", "p50", "p95", "p99", "p99.9", "Max"] {
                        ui.strong(label);
                    }
                    ui.end_row();
                    for (label, timing) in [
                        ("Step", &metrics.step),
                        ("Physics", &metrics.physics),
                        ("Camera", &metrics.camera),
                        ("Barrier", &metrics.barrier),
                    ] {
                        ui.label(label);
                        for ns in [
                            timing.p50_ns,
                            timing.p95_ns,
                            timing.p99_ns,
                            timing.p999_ns,
                            timing.max_ns,
                        ] {
                            ui.monospace(format!("{:.0}", ns as f64 / 1000.));
                        }
                        ui.end_row();
                    }
                });
            ui.label(format!("Startup {:.2} s", metrics.startup_ns as f64 / 1e9));
            if let Some(time) = metrics.replacement_ns {
                ui.label(format!("Last replacement {:.2} s", time as f64 / 1e9));
            }
        });
        for player in &frame.players {
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                if ui
                    .selectable_label(Some(player.id) == selected, format!("/{}", player.id))
                    .clicked()
                    && let Err(error) = backend.set_namespace(robot_namespace(player.id))
                {
                    self.error = Some(format!("{error:#}"));
                }
                ui.label(&player.host);
                ui.strong(&player.state);
                if player.workspace {
                    ui.weak("Workspace");
                }
                let lag = frame.tick.saturating_sub(player.last_tick);
                if lag > 1 {
                    ui.colored_label(ui.visuals().warn_fg_color, format!("{} ticks behind", lag));
                } else {
                    ui.label(format!("Tick {}", player.last_tick));
                }
                if let Some(build) = &player.build {
                    ui.monospace(revision(build));
                    if let Some(reference) = frame
                        .players
                        .iter()
                        .find_map(|p| (!p.workspace).then_some(p.build.as_ref()).flatten())
                    {
                        differences(ui, reference, build);
                    }
                }
            });
            if let Some(status) = &player.status {
                ui.horizontal_wrapped(|ui| {
                    ui.label(format!(
                        "{} · {} · {}",
                        status.primary, status.mode, status.posture
                    ));
                    ui.weak(if status.ready {
                        "Profile ready"
                    } else {
                        "Profile initializing"
                    });
                    if let Some(localized) = status.localized {
                        ui.weak(if localized {
                            "Localized"
                        } else {
                            "Acquiring position"
                        });
                    }
                    ui.weak(if status.recording.mcap_enabled {
                        "MCAP"
                    } else {
                        "Logs only"
                    });
                });
            }
            ui.push_id(player.id, |ui| {
                ui.collapsing("Worker details", |ui| {
                    if let Some(instance) = &player.instance {
                        ui.monospace(format!("Instance {instance}"));
                    }
                    if let Some(scope) = &player.scope {
                        ui.monospace(scope);
                    }
                    if let Some(build) = &player.build {
                        fingerprints(ui, build);
                    }
                    let metrics = &player.metrics;
                    if metrics.estimate_wait.total_ns > 0 {
                        ui.label(format!(
                            "Waiting for localization · {:.1} ms total · {:.1} ms longest",
                            metrics.estimate_wait.total_ns as f64 / 1e6,
                            metrics.estimate_wait.max_ns as f64 / 1e6,
                        ));
                    }
                    if !metrics.process.host.is_empty() {
                        ui.label(format!("Running on {} · {:.1} MiB RSS", metrics.process.host,
                            metrics.process.rss_bytes as f64 / 1_048_576.));
                    }
                    ui.label(format!(
                        "Round trip p50 {:.0} µs · p99 {:.0} µs · slowest for {} ticks",
                        metrics.round_trip.p50_ns as f64 / 1000.,
                        metrics.round_trip.p99_ns as f64 / 1000.,
                        metrics.limiting_ticks,
                    ));
                    ui.label(format!(
                        "SDK wait p99 {:.0} µs · motor age p99 {:.0} µs · {} bytes sent / {} received",
                        metrics.sdk_wait.p99_ns as f64 / 1000.,
                        metrics.command_age.p99_ns as f64 / 1000.,
                        metrics.sent_bytes, metrics.received_bytes,
                    ));
                    if let Some(status) = &player.status {
                        ui.label(format!("PID {} · {}", status.process_id, status.detail));
                        ui.label(format!(
                            "{} · sequence {} · generation {}",
                            status.motion, status.command_sequence, status.generation
                        ));
                        ui.label(format!(
                            "{} samples · {} camera frames · {} skipped",
                            status.samples, status.camera_frames, status.skipped_frames
                        ));
                        ui.label(format!(
                            "{} · {} samples and {} logs dropped",
                            status.recording.directory,
                            status.recording.dropped_samples,
                            status.recording.dropped_logs
                        ));
                        let recording = &status.recording;
                        if let Some(error) = &recording.error {
                            ui.colored_label(ui.visuals().error_fg_color, error);
                        }
                        if recording.mcap_enabled {
                            ui.label(format!(
                                "{} segments finalized · {} during warm-up · joined at {} ns",
                                recording.segments.len(), recording.warmup_segments, recording.join_ns
                            ));
                        }
                        ui.label(format!(
                            "GameController {} packets / {} returns · {} team broadcasts",
                            status.udp.states, status.udp.returns, status.udp.broadcasts
                        ));
                        if let Some(localization) = &status.localization {
                            ui.label(format!(
                                "Localization age {:.0} ms · {:.3} m · {:.3} rad",
                                localization.age_ns as f64 / 1e6,
                                localization.position_error_m,
                                localization.yaw_error_rad
                            ));
                        }
                        if let Some(state) = &status.filtered_game_state {
                            ui.label(format!(
                                "GameController {state} · {} side",
                                if status.away { "away" } else { "home" }
                            ));
                        }
                    }
                })
            });
        }
    }

    pub(super) fn dialogs(
        &mut self,
        ui: &Ui,
        frame: &Snapshot,
        selected: Option<RobotId>,
        backend: &RobotBackend,
    ) {
        let window = |title: &'static str| {
            egui::Window::new(title)
                .id(ui.scope_id().with(title))
                .default_width(430.)
                .vscroll(true)
        };
        let mut open = self.show_desk;
        if let Some(game) = frame.scene.as_ref().and_then(|s| s.referee.as_ref()) {
            window("Referee desk")
                .open(&mut open)
                .show(ui.ctx(), |ui| self.referee_desk(ui, frame, game));
        }
        self.show_desk = open;
        let mut open = self.show_workers;
        window("Workers")
            .open(&mut open)
            .show(ui.ctx(), |ui| self.roster(ui, frame, selected, backend));
        self.show_workers = open;
        if let Some(replacement) = &frame.replacement {
            window("Replace player").show(ui.ctx(), |ui| {
                let placement = &replacement.placement;
                let [x,y,z] = placement.pose.position_m;
                let forward = super::visual::transform(placement.pose).rotation * bevy::prelude::Vec3::X;
                let heading = (-forward.z).atan2(forward.x).to_degrees();
                ui.strong(format!("/{} · frozen at tick {} · {}", replacement.id, frame.tick, replacement.stage));
                if let Some(previous) = frame.players.iter().find(|p| p.id == replacement.id) {
                    ui.label(format!("Current host {}", previous.host));
                    if let Some(build) = &previous.build {
                        ui.label(format!("Current build {}", revision(build)));
                        ui.collapsing("Current fingerprints", |ui| fingerprints(ui, build));
                    }
                }
                if let Some(candidate) = &replacement.candidate {
                    ui.label(format!("Candidate {}", revision(candidate)));
                    if let Some(previous) = frame.players.iter().find(|p| p.id == replacement.id)
                        .and_then(|p| p.build.as_ref()) {
                        differences(ui, previous, candidate);
                    }
                    ui.collapsing("Candidate fingerprints", |ui| fingerprints(ui, candidate));
                }
                if self.session.client.has_lease() && replacement.candidate.is_none()
                    && let Some(command) = replacement_command(&self.session.address, replacement.id, &replacement.token) {
                    ui.label("Start the new worker in its checkout");
                    ui.add(egui::Label::new(RichText::new(&command).monospace()).selectable(true).wrap());
                    if ui.button("Copy command").clicked() { ui.ctx().copy_text(command); }
                    ui.weak("Add --host NAME to change the placement label.");
                }
                ui.separator();
                ui.label(format!("Stand upright at ({x:.2}, {y:.2}, {z:.2}) m · heading {heading:.1}°"));
                ui.weak("The new stack starts fresh. This player stops moving. The match stays paused after handover.");
                if let Some(reason) = &placement.blocked { ui.colored_label(ui.visuals().warn_fg_color, reason); }
                ui.add_enabled_ui(self.session.client.has_lease() && !self.session.stale(), |ui| {
                    let mut reposition = placement.reposition;
                    if ui.checkbox(&mut reposition, "Move to a vacant slot").changed() {
                        self.send(Command::Reposition(reposition));
                    }
                    ui.horizontal(|ui| {
                        if ui.add_enabled(replacement.ready && placement.blocked.is_none(), Button::new("Commit replacement")).clicked() {
                            self.send(Command::CommitReplacement);
                        }
                        if ui.button("Cancel replacement").clicked() {
                            self.send(Command::CancelReplacement);
                        }
                    });
                });
            });
        }
        if self.confirm_stop {
            window("Stop the match?").show(ui.ctx(), |ui| {
                ui.label("This stops every player and finalizes worker recordings. Close the panel to leave the match running.");
                ui.horizontal(|ui| {
                    if ui.button("Keep running").clicked() { self.confirm_stop = false; }
                    if ui.button("Stop match").clicked() {
                        self.cancel_inputs();
                        self.send(Command::Stop);
                        self.confirm_stop = false;
                    }
                });
            });
        }
    }
}

/// Choose the nearest free midfield grid point. Repeated additions at the same
/// frozen tick must not stack bodies in MuJoCo.
fn ball_placement(scene: &Scene) -> Option<Pose> {
    if scene.balls.len() >= MAX_BALLS {
        return None;
    }
    let radius = scene.field.ball_radius;
    let spacing = (2.5 * radius).max(0.35);
    let grid = (-8_i32..=8).flat_map(|x| (-8_i32..=8).map(move |y| (x, y)));
    let (x, y) = grid
        .filter(|&(ix, iy)| {
            let x = ix as f32 * spacing;
            let y = iy as f32 * spacing;
            let distance = |p: Pose| (x - p.position_m[0]).hypot(y - p.position_m[1]);
            x.abs() + radius < 0.5 * scene.field.length
                && y.abs() + radius < 0.5 * scene.field.width
                && scene
                    .balls
                    .iter()
                    .all(|ball| distance(ball.pose) > radius * 2.1)
                && scene
                    .robots
                    .iter()
                    .all(|robot| distance(robot.pose) > radius + 0.4)
        })
        .min_by_key(|&(x, y)| x * x + y * y)?;
    Some(Pose {
        position_m: [x as f32 * spacing, y as f32 * spacing, radius],
        ..Default::default()
    })
}

fn replacement_command(address: &str, id: RobotId, token: &str) -> Option<String> {
    if token.is_empty()
        || !token
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'_' | b'-'))
    {
        return None;
    }
    let loopback = address
        .parse::<std::net::SocketAddr>()
        .is_ok_and(|s| s.ip().is_loopback())
        || address
            .split_once(':')
            .is_some_and(|(host, _)| host.eq_ignore_ascii_case("localhost"));
    let lan = if loopback { "" } else { " --lan" };
    Some(format!(
        "simulator-robot --server {address} --robot /{id} --replace {token}{lan}"
    ))
}

fn differences(ui: &mut Ui, reference: &Build, build: &Build) {
    let mut changed = Vec::new();
    if reference.binary != build.binary {
        changed.push("binary");
    }
    if reference.models != build.models {
        changed.push("models");
    }
    if reference.parameters != build.parameters {
        changed.push("parameters");
    }
    if !changed.is_empty() {
        ui.weak(format!("Different {}", changed.join(", ")));
    }
}

fn revision(build: &Build) -> String {
    format!(
        "{}{}",
        build.revision.chars().take(12).collect::<String>(),
        if build.dirty { " + edits" } else { "" }
    )
}

fn fingerprints(ui: &mut Ui, build: &Build) {
    for (name, value) in [
        ("Revision", &build.revision),
        ("Binary", &build.binary),
        ("Models", &build.models),
        ("Parameters", &build.parameters),
        ("Contract", &build.contract),
        ("Geometry", &build.field),
    ] {
        ui.weak(name);
        ui.add(
            egui::Label::new(RichText::new(value).monospace())
                .wrap()
                .selectable(true),
        );
    }
    for (model, digest) in &build.model_digests {
        ui.weak(model);
        ui.add(
            egui::Label::new(RichText::new(digest).monospace())
                .wrap()
                .selectable(true),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repeated_ball_placement_avoids_existing_bodies_and_stops_at_the_limit() {
        let mut scene = crate::remote::tests::snapshot().scene.unwrap();
        scene.robots[0].pose.position_m = [0., 0., 0.6];
        for id in 1..MAX_BALLS {
            let pose = ball_placement(&scene).unwrap();
            let [x, y, z] = pose.position_m;
            assert_eq!(z, scene.field.ball_radius);
            assert!(x.hypot(y) > z + 0.4);
            assert!(scene.balls.iter().all(|ball| {
                let [bx, by, _] = ball.pose.position_m;
                (x - bx).hypot(y - by) > z * 2.
            }));
            scene.balls.push(simulator_protocol::scene::BallPose {
                id: id as u64 + 7,
                pose,
                velocity_m_s: [0.; 3],
                epoch: 0,
            });
        }
        assert_eq!(ball_placement(&scene), None);
    }

    #[test]
    fn copied_worker_command_opts_into_a_trusted_lan_only_for_remote_addresses() {
        for address in ["127.0.0.1:7600", "localhost:7600", "[::1]:7600"] {
            let command = replacement_command(address, RobotId::FIRST, "replacement-123").unwrap();
            assert!(!command.contains("--lan"));
            assert!(command.contains("--robot /hulks/1 --replace replacement-123"));
        }
        for address in ["sim.lan:7600", "192.168.10.10:7600"] {
            let command = replacement_command(address, RobotId::FIRST, "replacement-123").unwrap();
            assert!(command.ends_with("--lan"));
        }
        assert!(replacement_command("lab:7600", RobotId::FIRST, "invalid value").is_none());
    }
}
