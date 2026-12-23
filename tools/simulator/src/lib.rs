//! Twix's simulator. All hardware substitutes and node wiring live in this tool.

use std::sync::atomic::{AtomicBool, Ordering};

use bevy::prelude::*;
use color_eyre::{Result, eyre::ensure};
use eframe::{egui, egui_wgpu::RenderState, wgpu::DeviceType};
use egui_bevy::BevyWidget;
use tokio::runtime::Handle;

mod controller;
mod demand;
mod field;
mod headless;
mod hud;
pub use headless::run_headless;
mod network;
mod team;
pub use field::{BallSize, FieldConfiguration};
pub use team::{RobotId, TeamId, robot_id, robot_namespace, transport_scope};
mod autoref;
mod behavior_inputs;
mod bevy_mujoco;
mod buttons;
mod camera;
mod observations;
mod parameters;
pub use autoref::{Competition, Division, RefereeMode};
mod profiles;
mod readiness;
mod reference;
mod robot_io;
mod robotics;
mod scene;
mod sensors;
pub mod setup;
mod simulated_sdk;
mod simulation;
mod telemetry;
mod theme;
pub mod transport;
mod viewport;
#[cfg(test)]
mod viewport_benchmark;
mod whistle;

use bevy_mujoco::{SharedPhysics, SimulationMode};
pub use profiles::{Estimators, Profile};
pub use robotics::Configuration;
use scene::environment::Environment;
pub use scene::environment::EnvironmentRenderer;
pub use telemetry::finish_recordings;

/// Global transport scope, including the otherwise unnamespaced Booster SDK.
pub const ZENOH_NAMESPACE: &str = "hulk_simulator";

static RUNNING: AtomicBool = AtomicBool::new(false);
struct Lease;
impl Drop for Lease {
    fn drop(&mut self) {
        RUNNING.store(false, Ordering::Release);
    }
}

pub struct PreparedSimulator {
    renderer: RenderState,
    environment: Option<Environment>,
    assets: scene::visual::PreparedAssets,
    team: team::Team,
}
impl PreparedSimulator {
    pub async fn new(
        runtime: Handle,
        configuration: Configuration,
        cancelled: std::sync::Arc<AtomicBool>,
        renderer: RenderState,
        environment: Option<(&std::path::Path, EnvironmentRenderer)>,
    ) -> Result<Self> {
        ensure!(
            !RUNNING.swap(true, Ordering::AcqRel),
            "A simulator is already running. Close it before starting another."
        );
        let lease = Lease;
        {
            use mujoco_rs::prelude::MjSpec;
            let mut spec =
                MjSpec::from_xml(concat!(env!("CARGO_MANIFEST_DIR"), "/assets/k1_robot.xml"))?;
            spec.compile()?;
        }
        let environment = environment
            .map(|(path, backend)| {
                Environment::load(
                    path,
                    backend,
                    &configuration.field,
                    renderer.clone(),
                    &cancelled,
                )
            })
            .transpose()?;
        let assets = scene::visual::PreparedAssets::load()?;
        let team =
            team::Team::new_cancellable(runtime, configuration, cancelled, Some(lease)).await?;
        Ok(Self {
            team,
            renderer,
            assets,
            environment,
        })
    }
}

pub struct Simulator {
    // Stop and join physics before the Bevy world drops its node resources.
    physics: simulation::PhysicsWorker,
    widget: BevyWidget,
    environment: Option<Environment>,
    buttons: buttons::BodyButtons,
    viewport: viewport::Viewport,
    error: Option<String>,
    pending_robot: Option<tokio_util::task::AbortOnDropHandle<Result<RobotId, String>>>,
    selected: Option<RobotId>,
    started: ros_z::time::Time,
    /// Whether the referee sheet is open.
    desk: bool,
    /// Whether the dock asks to end the session.
    ending: bool,
    /// Size of the control dock in the last frame, to place the player card around it.
    dock: egui::Vec2,
    selection: Option<RobotId>,
    /// The operator's choice, see [`Self::reduced_graphics`].
    reduced_graphics: Option<bool>,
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
            let _ = self.buttons.cancel(&member.io);
        }
    }
}

impl Simulator {
    /// `reduced_graphics` overrides the default for this GPU.
    pub fn new(prepared: PreparedSimulator, reduced_graphics: Option<bool>) -> Self {
        let started = prepared.team.now();
        let renderer = prepared.renderer;
        let mut environment = prepared.environment;
        let weak_gpu = renderer.adapter.get_info().device_type != DeviceType::DiscreteGpu;
        let mut widget = BevyWidget::new(renderer);
        widget.set_preserve_srgb(environment.is_some());
        let app = &mut widget.bevy_app;
        let first = prepared.team.members()[0].io.clone();
        app.insert_resource(first)
            .insert_resource(prepared.team.clone())
            .add_plugins((
                bevy_mujoco::MujocoWorldPlugin,
                scene::field::FieldPlugin,
                scene::ObjectsPlugin,
                simulation::MotionSimulationPlugin,
            ))
            .add_systems(PreUpdate, viewport::setup_scene);
        if let Some(environment) = &mut environment {
            environment.install(app);
            if let Some(lighting) = environment.lighting.take() {
                scene::lighting::install(app, lighting);
            }
            app.insert_resource(ClearColor(Color::NONE))
                .insert_resource(scene::field::Venue::Capture);
        }
        prepared.assets.install(app.world_mut());
        app.finish();
        app.cleanup();
        app.world().resource::<SharedPhysics>().lock().mode = SimulationMode::Paused;
        let physics = simulation::PhysicsWorker::start_team(
            app.world().resource::<SharedPhysics>().clone(),
            prepared.team,
        );
        let mut simulator = Self {
            physics,
            widget,
            environment,
            buttons: buttons::BodyButtons::default(),
            viewport: viewport::Viewport::default(),
            error: None,
            pending_robot: None,
            selected: Some(RobotId::FIRST),
            started,
            desk: false,
            ending: false,
            dock: egui::Vec2::ZERO,
            selection: None,
            reduced_graphics,
        };
        simulator.reduce_graphics(reduced_graphics.unwrap_or(weak_gpu));
        simulator
    }

    /// Whether the operator reduced the graphics, unless the choice was left to the GPU.
    pub fn reduced_graphics(&self) -> Option<bool> {
        self.reduced_graphics
    }

    fn reduce_graphics(&mut self, reduced: bool) {
        self.widget.reduced_resolution = reduced;
        self.widget
            .bevy_app
            .insert_resource(scene::ReducedGraphics(reduced));
    }

    pub fn select_robot(&mut self, number: Option<RobotId>) {
        let team = self.widget.bevy_app.world().resource::<team::Team>();
        if number != self.selected {
            if let Some(member) = team.selected()
                && let Err(error) = self.buttons.cancel(&member.io)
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

    /// Show an error of the application hosting this panel.
    pub fn report(&mut self, error: String) {
        self.error = Some(error);
    }

    /// A player chosen inside the panel, for Twix to select its namespace.
    pub fn take_selection(&mut self) -> Option<RobotId> {
        self.selection.take()
    }
}

/// Bevy requires nine storage buffers per shader stage for the scene.
pub fn configure_renderer(options: &mut eframe::NativeOptions) {
    options.renderer = eframe::Renderer::Wgpu;
    if let eframe::egui_wgpu::WgpuSetup::CreateNew(setup) = &mut options.wgpu_options.wgpu_setup {
        let descriptor = setup.device_descriptor.clone();
        setup.device_descriptor = std::sync::Arc::new(move |adapter| {
            let mut descriptor = descriptor(adapter);
            descriptor
                .required_limits
                .max_storage_buffers_per_shader_stage = 9;
            let limits = adapter.limits();
            // The Gaussian plugin uses 1024-thread GPU radix sort workgroups.
            descriptor
                .required_limits
                .max_compute_invocations_per_workgroup =
                limits.max_compute_invocations_per_workgroup;
            descriptor.required_limits.max_compute_workgroup_size_x =
                limits.max_compute_workgroup_size_x;
            descriptor.required_limits.max_buffer_size = limits.max_buffer_size;
            descriptor.required_limits.max_storage_buffer_binding_size =
                limits.max_storage_buffer_binding_size;
            descriptor
        });
    }
}
