pub const RENDER_STATE_ID: &str = "twix_render_state";

use eframe::{egui::Ui, egui_wgpu::RenderState};
use serde_json::Value;
use simulator::{
    PreparedSimulator, Simulator,
    setup::{Busy, Setup},
};
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};
use tokio_util::task::AbortOnDropHandle;

use crate::panel::{Panel, PanelCreationContext, PanelUiContext};

/// Hosts the simulator, which brings its own interface and fills the whole pane.
pub struct SimulatorPanel {
    setup: Setup,
    cancelled: Arc<AtomicBool>,
    state: State,
    error: Option<String>,
}

#[derive(Default)]
enum State {
    #[default]
    Setup,
    Starting(AbortOnDropHandle<Result<PreparedSimulator, String>>),
    Running(Box<Simulator>),
    Finishing(tokio::task::JoinHandle<Vec<String>>),
}

impl Drop for SimulatorPanel {
    fn drop(&mut self) {
        self.cancelled.store(true, Ordering::Release);
    }
}
impl SimulatorPanel {
    pub fn select_robot(&mut self, number: Option<simulator::RobotId>) {
        if let State::Running(simulator) = &mut self.state {
            simulator.select_robot(number);
        }
    }
}
impl Panel for SimulatorPanel {
    const STORAGE_ID: &'static str = "motion_simulator";
    const DISPLAY_NAME: &'static str = "Simulator";
    const ICON: &'static str = egui_material_icons::icons::ICON_SPORTS_SOCCER.codepoint;
    const FULL_BLEED: bool = true;

    fn new(context: PanelCreationContext<'_>) -> Self {
        let settings = context
            .value
            .and_then(|value| serde_json::from_value(value.clone()).ok())
            .unwrap_or_default();
        Self {
            setup: Setup::new(settings),
            cancelled: Arc::new(AtomicBool::new(false)),
            state: State::Setup,
            error: None,
        }
    }

    fn toggle_pause(&mut self) {
        if let State::Running(simulator) = &mut self.state {
            simulator.toggle_pause();
        }
    }

    fn ui(&mut self, ui: &mut Ui, context: PanelUiContext<'_>) {
        if !context.backend.transport_scope().is_some_and(|scope| {
            scope == simulator::ZENOH_NAMESPACE
                || scope.starts_with(&format!("{}/", simulator::ZENOH_NAMESPACE))
        }) {
            launch_hint(ui, "The simulator needs its own transport scope.");
            return;
        }
        self.advance(&context);
        let busy = match &mut self.state {
            State::Running(simulator) => {
                if let Some(id) = simulator::robot_id(&context.backend.namespace()) {
                    simulator.select_robot(Some(id));
                }
                let ended = simulator.ui(ui);
                self.setup.settings.reduced_graphics = simulator.reduced_graphics();
                if let Some(id) = simulator.take_selection() {
                    let namespace = simulator::robot_namespace(id);
                    if let Err(error) = context.backend.set_namespace(namespace) {
                        simulator.report(format!("{error:#}"));
                    }
                }
                if ended {
                    // Drop the team before waiting for its recording writers.
                    self.state = State::Setup;
                    let runtime = context.backend.runtime_handle();
                    self.state =
                        State::Finishing(runtime.spawn_blocking(simulator::finish_recordings));
                }
                return;
            }
            State::Setup => None,
            State::Starting(_) => Some(Busy::Starting),
            State::Finishing(_) => Some(Busy::Saving),
        };
        if self.setup.ui(ui, busy, &mut self.error) {
            self.start(ui, &context);
        }
    }

    fn save(&self) -> Value {
        serde_json::to_value(&self.setup.settings).unwrap()
    }
}
impl SimulatorPanel {
    /// Pick up a finished startup or recording finalization.
    fn advance(&mut self, context: &PanelUiContext<'_>) {
        let reduced_graphics = self.setup.settings.reduced_graphics;
        let runtime = context.backend.runtime_handle();
        match std::mem::take(&mut self.state) {
            State::Finishing(task) if task.is_finished() => match runtime.block_on(task) {
                Ok(errors) if !errors.is_empty() => self.error = Some(errors.join("\n")),
                Err(error) => self.error = Some(format!("Recording finalization: {error}")),
                _ => {}
            },
            State::Starting(task) if task.is_finished() => {
                let result = runtime
                    .block_on(task)
                    .unwrap_or_else(|error| Err(format!("Simulator startup failed: {error}")))
                    .map(|prepared| Box::new(Simulator::new(prepared, reduced_graphics)));
                match result {
                    Ok(mut simulator) => {
                        let first = simulator::robot_namespace(simulator::RobotId::FIRST);
                        if let Err(error) = context.backend.set_namespace(first) {
                            simulator.report(format!("{error:#}"));
                        }
                        self.state = State::Running(simulator);
                    }
                    Err(error) => self.error = Some(error),
                }
            }
            state => self.state = state,
        }
    }

    fn start(&mut self, ui: &Ui, context: &PanelUiContext<'_>) {
        self.cancelled = Arc::new(AtomicBool::new(false));
        self.error = None;
        let router = context.backend.router().map(str::to_owned);
        let configuration = match self.setup.settings.configuration(router) {
            Ok(configuration) => configuration,
            Err(error) => {
                self.error = Some(format!("{error:#}"));
                return;
            }
        };
        let id = eframe::egui::Id::unique(RENDER_STATE_ID);
        let Some(renderer) = ui.ctx().data(|data| data.get_temp::<RenderState>(id)) else {
            self.error = Some("The simulator requires Twix's wgpu renderer.".into());
            return;
        };
        let environment = self.setup.settings.environment();
        let cancelled = self.cancelled.clone();
        let runtime = context.backend.runtime_handle().clone();
        let repaint = ui.ctx().clone();
        self.state = State::Starting(AbortOnDropHandle::new(runtime.clone().spawn_blocking(
            move || {
                let result = runtime
                    .block_on(PreparedSimulator::new(
                        runtime.clone(),
                        configuration,
                        cancelled,
                        renderer,
                        environment
                            .as_ref()
                            .map(|(path, renderer)| (path.as_path(), *renderer)),
                    ))
                    .map_err(|error| format!("{error:#}"));
                repaint.request_repaint();
                result
            },
        )));
    }
}

fn launch_hint(ui: &mut Ui, reason: &str) {
    use eframe::egui::RichText;
    ui.vertical_centered(|ui| {
        ui.add_space((ui.available_height() * 0.3).max(12.0));
        ui.label(
            RichText::new(egui_material_icons::icons::ICON_SPORTS_SOCCER.codepoint)
                .size(36.0)
                .weak(),
        );
        ui.add_space(6.0);
        ui.label(RichText::new(reason).strong());
        ui.add_space(4.0);
        ui.weak("Restart Twix with");
        ui.code("twix --simulator /hulks/1");
    });
}
