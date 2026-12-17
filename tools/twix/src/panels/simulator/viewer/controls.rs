use super::{Held, Viewer, WorkerTab, short};
use crate::backend::RobotBackend;
use eframe::egui::{self, Button, RichText, Ui};
use egui_material_icons::icons;
use simulator_protocol::{
    Build, Command, Input, Phase, Player, RobotId, STEP_NS, Snapshot, robot_namespace,
    scene::{MAX_BALLS, Pose, Scene, SceneEdit},
};
use simulator_ui::{self as widgets, referee};
use std::time::{Duration, Instant};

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
        let compact = ui.available_width() < 640.;
        if let Some(game) = referee {
            let mut open = self.show_desk;
            self.with_referee(frame, game, |desk| {
                referee::match_strip(ui, desk, &mut open, compact)
            });
            if open && !self.show_desk {
                self.show_workers = false;
            }
            self.show_desk = open;
        }
        let player = frame.players.iter().find(|p| Some(p.id) == selected);
        ui.horizontal_wrapped(|ui| {
            let paused = frame.phase == Phase::Paused;
            let (icon, label) = match frame.phase {
                Phase::Paused => (icons::ICON_PLAY_ARROW.codepoint, "Run"),
                Phase::Running => (icons::ICON_PAUSE.codepoint, "Pause"),
                Phase::Waiting => (icons::ICON_PLAY_ARROW.codepoint, "Waiting"),
                Phase::Failed => (icons::ICON_ERROR.codepoint, "Failed"),
                Phase::Stopped => (icons::ICON_STOP.codepoint, "Stopped"),
            };
            if ui
                .add_enabled_ui(enabled, |ui| widgets::primary(ui, icon, label))
                .inner
                .on_hover_text("Run or pause at a complete physics tick (Space)")
                .clicked()
            {
                self.toggle_pause();
            }
            let elapsed = Duration::from_nanos(frame.tick.saturating_mul(STEP_NS as u64));
            widgets::elapsed(ui, elapsed).on_hover_ui(|ui| self.timing(ui, frame));
            if let Some(speed) = ui
                .add_enabled_ui(enabled, |ui| widgets::speed_picker(ui, frame.speed))
                .inner
            {
                self.send(Command::SetSpeed(speed));
            }
            if referee.is_none() && frame.speed != 1. {
                ui.weak("External GC stays at 1×");
            }
            ui.separator();
            if referee.is_none()
                && let Some(scene) = &frame.scene
            {
                ui.add_enabled_ui(enabled, |ui| self.external_actions(ui, scene, compact));
            }
            ui.add_enabled_ui(enabled && paused, |ui| {
                if widgets::action(ui, icons::ICON_SKIP_NEXT.codepoint, "Step", false)
                    .on_hover_text("Advance exactly one physics tick (2 ms)")
                    .clicked()
                {
                    self.send(Command::Advance(1));
                }
                ui.menu_button("Advance", |ui| {
                    ui.add(
                        egui::DragValue::new(&mut self.steps)
                            .range(1..=500_000)
                            .suffix(" ticks"),
                    );
                    if ui
                        .button(format!("Advance {:.3} s", self.steps as f64 * 0.002))
                        .clicked()
                    {
                        self.send(Command::Advance(self.steps));
                        ui.close();
                    }
                });
            });
            if ui
                .toggle_value(
                    &mut self.show_workers,
                    if frame.replacement.is_some() {
                        "Replacement"
                    } else {
                        "Workers"
                    },
                )
                .on_hover_text("Placement, recordings, timing and match control")
                .changed()
                && self.show_workers
            {
                self.show_desk = false;
            }
            // Leave room for the recording indicator and the visible action.
            let reserve = if !operator {
                136. // Take control
            } else if compact {
                80. // Stop icon
            } else {
                158. // Stop match…
            };
            if frame.phase == Phase::Running {
                let player = frame.limiting.map(short).unwrap_or_else(|| "--".into());
                widgets::actual_speed(ui, frame.actual_speed, Some(&player), reserve);
            }
            widgets::trailing(ui, reserve, |ui| {
                if let Some((player, status)) = player.and_then(|p| Some((p, p.status.as_ref()?))) {
                    ui.weak(if status.recording.mcap_enabled {
                        "REC"
                    } else {
                        "LOGS"
                    })
                    .on_hover_text(format!("{} · {}", player.host, status.recording.directory));
                }
                if operator {
                    if ui
                        .add_enabled_ui(frame.phase != Phase::Stopped, |ui| {
                            widgets::action(ui, icons::ICON_STOP.codepoint, "Stop match…", compact)
                        })
                        .inner
                        .on_hover_text("Stop the server and finalize all worker recordings")
                        .clicked()
                    {
                        self.cancel_inputs();
                        self.confirm_stop = true;
                    }
                } else {
                    self.lease_button(ui, frame);
                }
            });
        });
        if frame.scene.is_some() {
            ui.horizontal_wrapped(|ui| {
                ui.weak("Player");
                let label = match selected {
                    Some(id) => RichText::new(short(id))
                        .strong()
                        .color(referee::team_color(ui.visuals(), id.team)),
                    None => RichText::new("No robot").weak(),
                };
                let selector = egui::ComboBox::from_id_salt("selected_player")
                    .width(46.)
                    .selected_text(label)
                    .show_ui(ui, |ui| {
                        for player in &frame.players {
                            if ui
                                .selectable_label(
                                    Some(player.id) == selected,
                                    robot_namespace(player.id),
                                )
                                .clicked()
                                && let Err(error) =
                                    backend.set_namespace(robot_namespace(player.id))
                            {
                                self.error = Some(format!("{error:#}"));
                            }
                        }
                    });
                if let Some(player) = player {
                    let status = player.status.as_ref();
                    selector.response.on_hover_ui(|ui| {
                        ui.label(robot_namespace(player.id));
                        if let Some(status) = status {
                            ui.label(&status.primary);
                            ui.weak(&status.detail);
                        }
                    });
                    widgets::led(ui, status.and_then(|s| s.led));
                    ui.separator();
                    ui.add_enabled_ui(enabled && player.scope.is_some(), |ui| {
                        self.buttons(ui, player);
                        if widgets::action(
                            ui,
                            icons::ICON_RESTART_ALT.codepoint,
                            "Reset pose",
                            false,
                        )
                        .on_hover_text("Pause and return this player to its spawn pose")
                        .clicked()
                        {
                            self.send(Command::Edit(SceneEdit::ResetRobot { id: player.id }));
                        }
                    });
                    if let Some(game) = referee {
                        ui.separator();
                        self.with_referee(frame, game, |desk| {
                            referee::player_calls(ui, desk, player.id)
                        });
                    }
                    let pinned = frame
                        .pinned_teams
                        .as_ref()
                        .is_some_and(|teams| teams.contains(&player.id.team));
                    if ui
                        .add_enabled(enabled && !pinned, Button::new("Replace…"))
                        .on_disabled_hover_text(if pinned {
                            "Unpin this team in Deploy robot code first"
                        } else {
                            "Requires control of the match"
                        })
                        .on_hover_text("Pause at a completed tick and stage a fresh robot stack")
                        .clicked()
                    {
                        self.cancel_inputs();
                        self.send(Command::PrepareReplacement(player.id));
                    }
                }
                if let Some(viewport) = &mut self.viewport {
                    widgets::trailing(ui, if compact { 83. } else { 155. }, |ui| {
                        viewport.toolbar(ui, compact)
                    });
                }
            });
        }
    }

    fn lease_button(&mut self, ui: &mut Ui, frame: &Snapshot) {
        if self.session.client.has_lease() && !self.session.stale() {
            if ui.button("Release control").on_hover_text(
                "Let another viewer take control. ROS-Z writes remain available on this trusted router."
            ).clicked() {
                self.cancel_inputs();
                self.send(Command::Release);
            }
        } else if ui
            .add_enabled(
                frame.phase != Phase::Stopped && !self.session.stale(),
                Button::new("Take control"),
            )
            .on_hover_text(
                "Request the simulator command lease. The current operator can release it.",
            )
            .clicked()
        {
            self.send(Command::Acquire);
        }
    }

    fn external_actions(&mut self, ui: &mut Ui, scene: &Scene, compact: bool) {
        if widgets::action(ui, icons::ICON_SPORTS.codepoint, "Whistle", compact)
            .on_hover_text("Send a 750 ms whistle to both teams")
            .clicked()
        {
            self.send(Command::Whistle);
        }
        let placement = ball_placement(scene);
        if ui
            .add_enabled_ui(placement.is_some(), |ui| {
                widgets::action(ui, icons::ICON_SPORTS_SOCCER.codepoint, "Add ball", compact)
            })
            .inner
            .on_disabled_hover_text("Ball limit reached or no space near midfield")
            .clicked()
            && let Some(pose) = placement
        {
            self.send(Command::Edit(SceneEdit::AddBall {
                pose,
                velocity_m_s: [0.; 3],
            }));
        }
    }

    fn buttons(&mut self, ui: &mut Ui, player: &Player) {
        let id = player.id;
        for (index, response) in widgets::body_buttons(ui).into_iter().enumerate() {
            let index = index as u8;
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
                    widgets::hold_progress(ui, response.rect, held.start.elapsed().as_secs_f32());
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

    fn timing(&self, ui: &mut Ui, frame: &Snapshot) {
        let player = frame.limiting.map(short).unwrap_or_else(|| "--".into());
        ui.monospace(format!(
            "{:5.2}× actual · limiting player {player}",
            frame.actual_speed
        ));
        ui.monospace(format!(
            "Match tick {} · scene revision {}",
            frame.tick, frame.revision
        ));
        if let Some(scene) = &frame.scene {
            ui.monospace(format!("Poses sampled at tick {}", scene.sampled_tick));
        }
        if let Some(steps) = frame.remaining_steps.filter(|n| *n > 0) {
            ui.monospace(format!("Advance · {steps} ticks left"));
        }
        if let Some(age) = self.session.client.age() {
            ui.monospace(format!("Snapshot age {:4} ms", age.as_millis()));
        }
        self.acknowledgement(ui);
        let metrics = &frame.metrics;
        ui.label(format!(
            "Barrier p50 {:.0} µs   p99 {:.0} µs   ·   {} missed budgets   ·   {} watchdogs",
            metrics.barrier.p50_ns as f64 / 1000.,
            metrics.barrier.p99_ns as f64 / 1000.,
            metrics.missed_budgets,
            metrics.watchdogs,
        ));
        egui::ScrollArea::horizontal().show(ui, |ui| {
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
        ui.horizontal_wrapped(|ui| {
            self.lease_button(ui, frame);
            if frame.pinned_teams.is_some() && ui.button("Deploy robot code…").clicked() {
                crate::remote::manager::request_deploy(ui.ctx());
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut self.worker_tab, WorkerTab::Players, "Players");
            ui.selectable_value(&mut self.worker_tab, WorkerTab::Timing, "Timing");
            ui.selectable_value(&mut self.worker_tab, WorkerTab::Match, "Match");
        });
        match self.worker_tab {
            WorkerTab::Match => {
                ui.separator();
                ui.monospace(&self.session.address);
                ui.strong("Session");
                ui.monospace(&frame.session);
                ui.strong("Private router");
                ui.monospace(&frame.router);
                ui.label("Use a trusted LAN. ROS-Z clients can write parameters without the match control lease.");
                ui.separator();
                ui.strong("Match settings");
                ui.monospace(serde_json::to_string_pretty(&frame.settings).unwrap_or_default());
                ui.strong("Backend binary");
                ui.monospace(&frame.server_binary);
                return;
            }
            WorkerTab::Timing => {
                ui.separator();
                self.timing(ui, frame);
                return;
            }
            WorkerTab::Players => {}
        }
        let reference = frame
            .players
            .iter()
            .filter(|player| !player.workspace)
            .find_map(|player| player.build.as_ref());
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
                if let (Some(build), Some(reference)) = (&player.build, reference) {
                    differences(ui, reference, build);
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
                        ui.monospace(revision(build));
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

    pub(super) fn worker_panel(
        &mut self,
        ui: &mut Ui,
        frame: &Snapshot,
        selected: Option<RobotId>,
        backend: &RobotBackend,
    ) {
        widgets::scene_panel(ui, "match_workers", 382., |ui| {
            ui.spacing_mut().item_spacing.y = 5.;
            if ui.visuals().dark_mode {
                ui.visuals_mut().widgets.noninteractive.fg_stroke.color =
                    egui::Color32::from_gray(202);
            }
            if let Some(replacement) = &frame.replacement {
                ui.heading("Replace player");
                let placement = &replacement.placement;
                let [x, y, z] = placement.pose.position_m;
                let forward =
                    super::visual::transform(placement.pose).rotation * bevy::prelude::Vec3::X;
                let heading = (-forward.z).atan2(forward.x).to_degrees();
                ui.strong(format!(
                    "/{} · frozen at tick {} · {}",
                    replacement.id, frame.tick, replacement.stage
                ));
                if let Some(previous) = frame.players.iter().find(|p| p.id == replacement.id) {
                    ui.label(format!("Current host {}", previous.host));
                    if let Some(build) = &previous.build {
                        ui.label(format!("Current build {}", revision(build)));
                        ui.collapsing("Current fingerprints", |ui| fingerprints(ui, build));
                    }
                }
                if let Some(candidate) = &replacement.candidate {
                    ui.label(format!("Candidate {}", revision(candidate)));
                    if let Some(previous) = frame
                        .players
                        .iter()
                        .find(|p| p.id == replacement.id)
                        .and_then(|p| p.build.as_ref())
                    {
                        differences(ui, previous, candidate);
                    }
                    ui.collapsing("Candidate fingerprints", |ui| fingerprints(ui, candidate));
                }
                if self.session.client.has_lease()
                    && replacement.candidate.is_none()
                    && let Some(command) = replacement_command(
                        &self.session.address,
                        replacement.id,
                        &replacement.token,
                    )
                {
                    ui.label("Start the new worker in its checkout");
                    ui.add(
                        egui::Label::new(RichText::new(&command).monospace())
                            .selectable(true)
                            .wrap(),
                    );
                    if ui.button("Copy command").clicked() {
                        ui.ctx().copy_text(command);
                    }
                    ui.weak("Add --host NAME to change the placement label.");
                }
                ui.separator();
                ui.label(format!(
                    "Stand upright at ({x:.2}, {y:.2}, {z:.2}) m · heading {heading:.1}°"
                ));
                ui.weak("The new stack starts fresh. This player stops moving. The match stays paused after handover.");
                if let Some(reason) = &placement.blocked {
                    ui.colored_label(ui.visuals().warn_fg_color, reason);
                }
                ui.add_enabled_ui(
                    self.session.client.has_lease() && !self.session.stale(),
                    |ui| {
                        let mut reposition = placement.reposition;
                        if ui
                            .checkbox(&mut reposition, "Move to a vacant slot")
                            .changed()
                        {
                            self.send(Command::Reposition(reposition));
                        }
                        ui.horizontal_wrapped(|ui| {
                            if ui
                                .add_enabled(
                                    replacement.ready && placement.blocked.is_none(),
                                    Button::new("Commit replacement"),
                                )
                                .clicked()
                            {
                                self.send(Command::CommitReplacement);
                            }
                            if ui.button("Cancel replacement").clicked() {
                                self.send(Command::CancelReplacement);
                            }
                        });
                    },
                );

                ui.separator();
            }
            ui.horizontal(|ui| {
                ui.heading("Workers");
                let active = frame
                    .players
                    .iter()
                    .filter(|p| p.instance.is_some())
                    .count();
                ui.label(format!("{active} of {} connected", frame.players.len()));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui
                        .button(icons::ICON_CLOSE.codepoint)
                        .on_hover_text("Close workers")
                        .clicked()
                    {
                        self.show_workers = false;
                    }
                });
            });
            self.roster(ui, frame, selected, backend);
        });
    }

    pub(super) fn stop_overlay(&mut self, ui: &Ui, frame: &Snapshot) {
        if !self.confirm_stop {
            return;
        }
        let allowed = self.session.client.has_lease()
            && !self.session.stale()
            && frame.phase != Phase::Stopped;
        let response = egui::Modal::new(ui.scope_id().with("stop_match")).show(ui.ctx(), |ui| {
            ui.set_width(380_f32.min((ui.ctx().content_rect().width() - 48.).max(160.)));
            ui.heading("Stop the match?");
            ui.add_space(6.);
            ui.label("This ends the match for everyone and finalizes worker recordings. Close the simulator tab to leave it running.");
            ui.add_space(16.);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let stop = ui.add_enabled(allowed, Button::new(
                    RichText::new("Stop match").color(ui.visuals().error_fg_color)
                )).clicked();
                if ui.button("Keep running").clicked() {
                    ui.close();
                }
                stop
            }).inner
        });
        if response.inner {
            self.send(Command::Stop);
        }
        if response.inner || response.should_close() || frame.phase == Phase::Stopped {
            self.confirm_stop = false;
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
