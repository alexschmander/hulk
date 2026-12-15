//! The local Twix adapter keeps ownership of its in-process simulator.
use super::*;
use bevy_mujoco::{SharedPhysics, SimulationMode};
use std::sync::atomic::{AtomicBool, Ordering};

use bevy::prelude::*;
use color_eyre::{Result, eyre::ensure};
use eframe::{
    egui::{self, RichText, Ui, Widget},
    egui_wgpu::RenderState,
};
use egui_bevy::BevyWidget;
use egui_material_icons::icons;
use tokio::runtime::Handle;

static RUNNING: AtomicBool = AtomicBool::new(false);

impl Drop for Lease {
    fn drop(&mut self) {
        RUNNING.store(false, Ordering::Release);
    }
}

pub struct PreparedSimulator {
    team: team::Team,
}
impl PreparedSimulator {
    pub async fn new(
        runtime: Handle,
        configuration: Configuration,
        cancelled: std::sync::Arc<AtomicBool>,
    ) -> Result<Self> {
        ensure!(
            !RUNNING.swap(true, Ordering::AcqRel),
            "A simulator is already running. Close it before starting another."
        );
        let lease = Lease;
        {
            use mujoco_rs::prelude::MjSpec;
            let mut spec = MjSpec::from_xml(assets::simulator_root().join("assets/k1_robot.xml"))?;
            spec.compile()?;
            for name in ["football_base_color.png", "football_normal.png"] {
                let bytes =
                    std::fs::read(assets::simulator_root().join("assets/textures").join(name))?;
                ensure!(
                    bytes.starts_with(b"\x89PNG\r\n\x1a\n"),
                    "Missing simulator texture {name}; run git lfs pull"
                );
            }
        }
        let team =
            team::Team::new_cancellable(runtime, configuration, cancelled, Some(lease)).await?;
        Ok(Self { team })
    }
}

pub struct Simulator {
    // Stop and join physics before the Bevy world drops its node resources.
    physics: simulation::PhysicsWorker,
    widget: BevyWidget,
    buttons: buttons::BodyButtons,
    viewport: viewport::Viewport,
    error: Option<String>,
    pending_robot: Option<tokio_util::task::AbortOnDropHandle<()>>,
    added_robot: Option<std::sync::mpsc::Receiver<Result<RobotId, String>>>,
    selected: Option<RobotId>,
    started: ros_z::time::Time,
    desk: bool,
    selection: Option<RobotId>,
}

impl Drop for Simulator {
    fn drop(&mut self) {
        self.widget
            .bevy_app
            .world()
            .resource::<team::Team>()
            .cancel();
        if let Some(task) = self.pending_robot.take() {
            let runtime = self
                .widget
                .bevy_app
                .world()
                .resource::<team::Team>()
                .runtime()
                .clone();
            tokio::task::block_in_place(|| {
                let _ = runtime.block_on(task);
            });
        }
        if let Some(member) = self
            .widget
            .bevy_app
            .world()
            .resource::<team::Team>()
            .selected()
        {
            let _ = self.buttons.cancel(member.local());
        }
    }
}

impl Simulator {
    pub fn new(prepared: PreparedSimulator, renderer: RenderState) -> Self {
        let started = prepared.team.now();
        let mut widget = BevyWidget::new(renderer);
        let app = &mut widget.bevy_app;
        let first = prepared.team.members()[0].local().clone();
        app.add_plugins(parameters::SimulatorParametersPlugin::new(
            first.parameters.clone(),
            first.field_dimensions,
            prepared
                .team
                .configuration()
                .field_configuration
                .as_ref()
                .unwrap()
                .goal_height,
        ))
        .insert_resource(first)
        .insert_resource(prepared.team.clone())
        .add_plugins((
            bevy_mujoco::MujocoWorldPlugin,
            scene::field::FieldPlugin,
            scene::ObjectsPlugin,
            simulation::MotionSimulationPlugin,
        ))
        .add_systems(PreUpdate, viewport::setup_scene);
        app.finish();
        app.cleanup();
        app.world().resource::<SharedPhysics>().lock().mode = SimulationMode::Paused;
        let physics = simulation::PhysicsWorker::start_team(
            app.world().resource::<SharedPhysics>().clone(),
            prepared.team,
        );
        Self {
            physics,
            widget,
            buttons: buttons::BodyButtons::default(),
            viewport: viewport::Viewport::default(),
            error: None,
            pending_robot: None,
            added_robot: None,
            selected: Some(RobotId::FIRST),
            started,
            desk: true,
            selection: None,
        }
    }

    pub fn select_robot(&mut self, number: Option<RobotId>) {
        let team = self.widget.bevy_app.world().resource::<team::Team>();
        if number != self.selected {
            if let Some(member) = team.selected()
                && let Err(error) = self.buttons.cancel(member.local())
            {
                self.error = Some(format!("{error:#}"));
            }
            self.selected = number;
        }
        team.select(number);
    }

    pub fn toggle_pause(&mut self) {
        if self.error.is_some() || !self.physics.ready() {
            return;
        }
        self.widget
            .bevy_app
            .world()
            .resource::<SharedPhysics>()
            .toggle_mode();
    }

    /// A player chosen inside the panel, for Twix to select its namespace.
    pub fn take_selection(&mut self) -> Option<RobotId> {
        self.selection.take()
    }

    /// Controls for Twix's panel header: the match, the whole simulation, then the selected
    /// player. Returns whether Stop simulator was pressed.
    pub fn header(&mut self, ui: &mut Ui) -> bool {
        let compact = ui.available_width() < 640.0;
        // Do not touch physics after a worker panic may have poisoned its mutex.
        let failed = self.physics.poll().is_some();
        let mut stop = false;
        ui.vertical(|ui| {
            if !failed
                && let Some(referee) = self
                    .widget
                    .bevy_app
                    .world()
                    .resource::<team::Team>()
                    .referee()
            {
                referee.match_strip(ui, &mut self.desk, compact);
            }
            ui.horizontal_wrapped(|ui| {
                if !failed {
                    self.simulation_controls(ui, compact);
                }
                widgets::trailing(ui, 190.0, |ui| {
                    let team = self.widget.bevy_app.world().resource::<team::Team>();
                    if let Some(member) = team.selected()
                        && let Some((directory, _)) = member.local().recording_status()
                    {
                        let (label, description) = if member.local().mcap_enabled() {
                            ("REC", "MCAP recording enabled.")
                        } else {
                            (
                                "LOGS",
                                "MCAP recording disabled; robot logs remain enabled.",
                            )
                        };
                        ui.weak(label).on_hover_text(format!(
                            "{description}\nSelected robot: {}",
                            directory.display()
                        ));
                    }
                    stop = widgets::action(ui, icons::ICON_STOP.codepoint, "Stop simulator", false)
                        .clicked();
                });
            });
            if !failed {
                ui.horizontal_wrapped(|ui| {
                    self.player_controls(ui);
                    widgets::trailing(ui, 130.0, |ui| self.viewport.toolbar(ui, compact));
                });
            }
        });
        let team = self.widget.bevy_app.world().resource::<team::Team>();
        for member in team.members() {
            if let Some((_, Some(error))) = member.local().recording_status() {
                ui.colored_label(
                    ui.visuals().error_fg_color,
                    format!("{}: {error}", team::robot_namespace(member.id)),
                );
            }
        }
        stop
    }

    fn simulation_controls(&mut self, ui: &mut Ui, compact: bool) {
        let world = self.widget.bevy_app.world_mut();
        let team = world.resource::<team::Team>().clone();
        let ready = self.physics.ready();
        let paused = world.resource::<SharedPhysics>().view().mode == SimulationMode::Paused;
        let (icon, label) = if paused {
            (icons::ICON_PLAY_ARROW.codepoint, "Run")
        } else {
            (icons::ICON_PAUSE.codepoint, "Pause")
        };
        if ui
            .add_enabled_ui(self.error.is_none() && ready, |ui| {
                widgets::primary(ui, icon, label)
            })
            .inner
            .on_hover_text(
                "Run or pause physics, robotics and match clocks (Space).\n\
                 Stop play is the referee's call and keeps the simulation running.",
            )
            .clicked()
        {
            world.resource::<SharedPhysics>().toggle_mode();
        }
        let actual = self.physics.actual_speed();
        simulator_ui::elapsed(ui, team.now().duration_since(self.started)).on_hover_text(format!(
            "Simulation time since start. It stops while paused.\n{actual:.2}× actual speed"
        ));
        let mut speed = self.physics.speed();
        if let Some(factor) = simulator_ui::speed_picker(ui, speed.factor())
            && let Ok(next) = simulation::Speed::from_factor(factor)
        {
            speed = next;
            self.physics.set_speed(speed);
        }
        if !paused && actual > 0.0 {
            simulator_ui::actual_speed(ui, actual, None, 190.0);
        }
        if team.referee().is_none() && speed != simulation::Speed::Normal {
            ui.weak("External GC stays at 1×")
                .on_hover_text("The external GameController owns its clock; speed changes apply to physics and robotics only");
        }
        if !ready {
            ui.spinner();
            ui.weak("Initializing robot…");
        }
        ui.separator();
        // With the embedded referee, its Whistle call starts play and it owns the one match ball.
        if team.referee().is_none()
            && widgets::action(ui, icons::ICON_SPORTS.codepoint, "Whistle", compact)
                .on_hover_text("Send a whistle detection to every robot")
                .clicked()
        {
            for member in team.members() {
                member.local().whistle();
            }
        }
        if team.referee().is_none()
            && ui
                .add_enabled_ui(ready, |ui| {
                    widgets::action(ui, icons::ICON_SPORTS_SOCCER.codepoint, "Add ball", compact)
                })
                .inner
                .on_hover_text("Place a ball one meter from the center")
                .clicked()
        {
            world.resource_scope(|world, assets: Mut<scene::visual::ObjectVisualAssets>| {
                scene::ball::spawn(
                    &mut world.commands(),
                    &assets.ball,
                    Transform::from_xyz(1.0, 0.0, 0.0),
                );
            });
        }
        let mut add_team = None;
        ui.add_enabled_ui(self.pending_robot.is_none() && ready, |ui| {
            ui.menu_button(
                format!("{} Add robot", icons::ICON_PERSON_ADD.codepoint),
                |ui| {
                    for side in TeamId::ALL {
                        let count = team
                            .members()
                            .iter()
                            .filter(|member| member.id.team == side)
                            .count();
                        if ui
                            .add_enabled(
                                count < 5,
                                egui::Button::new(format!("{} ({count}/5)", side.name())),
                            )
                            .clicked()
                        {
                            add_team = Some(side);
                            ui.close();
                        }
                    }
                },
            );
        });
        if let Some(side) = add_team {
            let occupied = {
                let physics = world.resource::<SharedPhysics>().view();
                // Include members whose model addition is still queued.
                team.members()
                    .iter()
                    .map(|member| {
                        member
                            .entity
                            .and_then(|entity| physics.object_pose(entity))
                            .unwrap_or(member.pose)
                    })
                    .collect::<Vec<_>>()
            };
            let field = world
                .resource::<parameters::CurrentSimulatorParameters>()
                .field_dimensions;
            if let Some(pose) = team::vacant_spawn(&field, &occupied, team.away(side)) {
                let (sender, receiver) = std::sync::mpsc::channel();
                self.added_robot = Some(receiver);
                let team = team.clone();
                let runtime = team.runtime().clone();
                let repaint = ui.ctx().clone();
                self.pending_robot = Some(tokio_util::task::AbortOnDropHandle::new(
                    runtime.clone().spawn_blocking(move || {
                        let result = runtime
                            .block_on(team.add(side, pose))
                            .map_err(|error| format!("{error:#}"));
                        let _ = sender.send(result);
                        repaint.request_repaint();
                    }),
                ));
            } else {
                self.error = Some("No free sideline spawn position".into());
            }
        }
        if self.pending_robot.is_some() {
            ui.spinner();
        }
    }

    fn player_controls(&mut self, ui: &mut Ui) {
        let world = self.widget.bevy_app.world_mut();
        let selected = world
            .resource::<team::Team>()
            .selected()
            .expect("team always has a selected player");
        let exists = Some(selected.id) == self.selected;
        let referee = world.resource::<team::Team>().referee().is_some();
        let name = self
            .selected
            .map_or_else(|| "No robot".into(), autoref::short);
        ui.weak("Player");
        if exists {
            ui.label(
                RichText::new(name)
                    .strong()
                    .color(autoref::team_color(ui.visuals(), selected.id.team)),
            )
            .on_hover_text(robot_namespace(selected.id));
        } else {
            ui.label(RichText::new(name).weak()).on_hover_text(format!(
                "No robot runs as {}. Add robot starts the next free player.",
                self.selected
                    .map_or_else(|| "this player".into(), robot_namespace)
            ));
        }
        let led = exists.then(|| selected.local().led_color()).flatten();
        simulator_ui::led(ui, led.map(|color| [color.r, color.g, color.b]));
        ui.separator();
        ui.add_enabled_ui(self.physics.ready() && exists, |ui| {
            if let Err(error) = self.buttons.ui(ui, selected.local()) {
                self.error = Some(format!("{error:#}"));
            }
            if widgets::action(ui, icons::ICON_RESTART_ALT.codepoint, "Reset pose", false)
                .on_hover_text("Pause and return this robot to its spawn pose")
                .clicked()
            {
                simulation::reset(world);
            }
        });
        if referee && exists {
            ui.separator();
            if let Some(referee) = world.resource::<team::Team>().referee() {
                referee.player_calls(ui, selected.id);
            }
        }
    }

    pub fn ui(&mut self, ui: &mut Ui) {
        if let Some(error) = self.physics.poll() {
            widgets::error_banner(ui, &error);
            self.error = Some(error);
            // Do not touch physics after a worker panic may have poisoned its mutex.
            return;
        }
        if let Some(receiver) = &self.added_robot {
            match receiver.try_recv() {
                Ok(result) => {
                    if let Err(error) = result {
                        self.error = Some(error);
                    }
                    self.added_robot = None;
                    self.pending_robot = None;
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    self.error = Some("Robot startup stopped unexpectedly".into());
                    self.added_robot = None;
                    self.pending_robot = None;
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {}
            }
        }
        let world = self.widget.bevy_app.world_mut();
        let selected = world
            .resource::<team::Team>()
            .selected()
            .expect("team always has a selected player");
        if let Some(error) = world.resource::<SharedPhysics>().take_edit_error() {
            self.error = Some(error);
        }
        if let Some(error) = selected.local().poll() {
            self.error = Some(error.to_owned());
            world
                .resource::<SharedPhysics>()
                .set_mode(SimulationMode::Paused);
        }
        if let Some(error) = self.error.as_deref() {
            widgets::error_banner(ui, error);
            ui.add_space(4.0);
        }
        let team = self
            .widget
            .bevy_app
            .world()
            .resource::<team::Team>()
            .clone();
        if let Some(referee) = team.referee() {
            self.referee_keys(ui, referee);
            if self.desk {
                self.desk_ui(ui, &team, referee);
            }
        }
        let rect = ui.available_rect_before_wrap();
        self.viewport
            .input(ui, rect, self.widget.bevy_app.world_mut());
        self.widget.ui(ui);
        self.viewport
            .paint(ui, rect, self.widget.bevy_app.world_mut(), self.selected);
        if let Some(id) = self.viewport.take_selection() {
            self.selection = Some(id);
        }
        let paused = self
            .widget
            .bevy_app
            .world()
            .resource::<SharedPhysics>()
            .view()
            .mode
            == SimulationMode::Paused;
        let notices = if paused && self.physics.ready() && !self.viewport.captured() {
            simulator_ui::paused_chip(ui, rect)
        } else {
            rect
        };
        if let Some(referee) = team.referee() {
            referee.toast(ui, notices);
        }
        ui.ctx()
            .request_repaint_after(std::time::Duration::from_millis(16));
    }

    /// Referee shortcuts while the pointer is over the panel: Shift+Space stops or resumes
    /// play, N takes the next match step and R toggles the desk.
    fn referee_keys(&mut self, ui: &mut Ui, referee: &autoref::AutoRef) {
        let (stop, next) = simulator_ui::referee_keys(ui, self.viewport.captured(), &mut self.desk);
        referee.shortcut(stop, next);
    }

    fn desk_ui(&mut self, ui: &mut Ui, team: &team::Team, referee: &autoref::AutoRef) {
        let robots: Vec<_> = team.members().iter().map(|member| member.id).collect();
        let selection =
            simulator_ui::referee_panel(ui, |ui| referee.desk(ui, &robots, self.selected));
        if selection.is_some() {
            self.selection = selection;
        }
    }
}

/// The same storage-buffer limit used by Twix's legacy Bevy panels.
pub fn configure_renderer(options: &mut eframe::NativeOptions) {
    options.renderer = eframe::Renderer::Wgpu;
    if let eframe::egui_wgpu::WgpuSetup::CreateNew(setup) = &mut options.wgpu_options.wgpu_setup {
        let descriptor = setup.device_descriptor.clone();
        setup.device_descriptor = std::sync::Arc::new(move |adapter| {
            let mut descriptor = descriptor(adapter);
            descriptor
                .required_limits
                .max_storage_buffers_per_shader_stage = 9;
            descriptor
        });
    }
}
