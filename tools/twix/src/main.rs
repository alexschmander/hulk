#[cfg(all(feature = "simulator", target_os = "linux"))]
#[global_allocator]
static ALLOCATOR: tikv_jemallocator::Jemalloc = tikv_jemallocator::Jemalloc;

use std::{env::current_dir, path::PathBuf, str::FromStr, sync::Arc};

use clap::{CommandFactory, Parser};
use color_eyre::{
    Result,
    eyre::{Context as _, ContextCompat as _},
};
use configuration::{
    Configuration,
    keybind_plugin::{self, KeybindSystem},
    keys::KeybindAction,
};
use eframe::{
    App, CreationContext, Frame, NativeOptions, Renderer, Storage,
    egui::{CentralPanel, Layout, Panel as EguiPanel, Ui},
    egui_wgpu::{WgpuConfiguration, WgpuSetup},
    emath::Align,
    run_native,
};
use hulk_widgets::CompletionEdit;
use layout::{FocusDirection, TwixLayout};
use log::{error, warn};
use panels::{
    AudioPanel, BehaviorTreePanel, ImagePanel, LogsPanel, Map3DPanel, MapPanel, ParameterPanel,
    PlotPanel, SimulatorPanel, TextPanel, TimelinePanel,
};
use repository::{Repository, inspect_version::check_for_update};
use tracing_subscriber::{EnvFilter, fmt, layer::SubscriberExt, util::SubscriberInitExt};
use visuals::Visuals;

use crate::{backend::RobotBackend, repaint::ObservationRepaint};

mod backend;
mod configuration;
mod graph;
mod layout;
mod namespace_discovery;
mod panel;
mod panels;
mod presets;
mod repaint;
mod replay;
mod selectable_panel_macro;
mod topic_source;
mod visuals;

impl_selectable_panel!(
    TextPanel,
    LogsPanel,
    ImagePanel,
    MapPanel,
    Map3DPanel,
    ParameterPanel,
    AudioPanel,
    BehaviorTreePanel,
    PlotPanel,
    TimelinePanel,
    SimulatorPanel
);

#[derive(Debug, Clone, clap::Parser)]
struct Arguments {
    /// Target ROS-Z namespace, for example /42.
    namespace: Option<String>,

    /// Native Zenoh session configuration file.
    #[arg(long, env = "ZENOH_CONFIG", value_name = "PATH")]
    config: Option<PathBuf>,

    /// Replace the Zenoh connection endpoints (repeatable).
    #[arg(long, value_name = "ENDPOINT")]
    connect: Vec<String>,

    /// Connect only to the specified Zenoh router.
    #[arg(long, conflicts_with = "connect", value_name = "ENDPOINT")]
    router: Option<String>,

    /// Global Zenoh key prefix, including discovery and raw SDK traffic.
    #[arg(long)]
    zenoh_namespace: Option<String>,

    /// Use the simulator's isolated transport instead of connecting to live robots.
    #[arg(long, conflicts_with_all = ["zenoh_namespace", "connect"])]
    simulator: bool,

    /// Alternative repository root for local Twix version checks.
    #[arg(long)]
    repository_root: Option<PathBuf>,

    /// Start with one blank workspace, ignoring the saved session.
    #[arg(long)]
    clear: bool,
}

impl Arguments {
    fn zenoh_config(&self) -> zenoh::Result<zenoh::Config> {
        // An explicit router and simulator sessions must not inherit live robot endpoints.
        if let Some(endpoint) = &self.router {
            return ros_z::config::isolated_client_config(endpoint);
        }
        if self.simulator {
            return Ok(ros_z::config::loopback_router_config());
        }
        let mut config = self
            .config
            .as_deref()
            .map(zenoh::Config::from_file)
            .transpose()?
            .unwrap_or_default();
        if !self.connect.is_empty() {
            config.insert_json5(
                "connect/endpoints",
                &serde_json::json!(self.connect).to_string(),
            )?;
        }
        Ok(config)
    }
}

impl Arguments {
    fn transport_scope(&self) -> Result<Option<String>> {
        if self.simulator {
            #[cfg(feature = "simulator")]
            return Ok(Some(simulate::ZENOH_NAMESPACE.to_owned()));
            #[cfg(not(feature = "simulator"))]
            color_eyre::eyre::bail!(
                "This Twix build has no simulator. Install it with \
                 `pepsi install twix --features simulator`."
            );
        }
        Ok(self.zenoh_namespace.clone())
    }
}

struct TwixApp {
    layout: TwixLayout,
    namespace_editor: String,
    _graph_repaint: ObservationRepaint,
    namespace_focused: bool,
    visual: Visuals,
    backend: Arc<RobotBackend>,
    runtime: tokio::runtime::Runtime,
    #[cfg(feature = "simulator")]
    simulator_router: Option<Arc<RobotBackend>>,
    #[cfg(feature = "simulator")]
    pending_backend: Option<(String, tokio::task::JoinHandle<Result<RobotBackend>>)>,
}

impl TwixApp {
    fn create(
        creation_context: &CreationContext,
        arguments: Arguments,
        runtime: tokio::runtime::Runtime,
        backend: Arc<RobotBackend>,
        configuration: Configuration,
    ) -> Self {
        if let Some(renderer) = &creation_context.wgpu_render_state {
            creation_context.egui_ctx.data_mut(|data| {
                data.insert_temp(
                    eframe::egui::Id::unique(panels::simulator::RENDER_STATE_ID),
                    renderer.clone(),
                )
            });
        }
        let namespace_editor = backend.namespace();
        let graph_repaint = ObservationRepaint::graph(&backend, creation_context.egui_ctx.clone());
        if let Some(render_state) = &creation_context.wgpu_render_state {
            creation_context.egui_ctx.data_mut(|data| {
                data.insert_temp(
                    eframe::egui::Id::unique("render_state"),
                    render_state.clone(),
                );
            });
        }
        if let Some(scope) = backend.transport_scope() {
            log::info!("Zenoh transport namespace: {scope}");
        }

        let layout = TwixLayout::load(
            creation_context.storage,
            &creation_context.egui_ctx,
            &backend,
            arguments.clear,
        );

        keybind_plugin::register(&creation_context.egui_ctx);
        creation_context
            .egui_ctx
            .set_keybinds(Arc::new(configuration.keys));

        let visual = creation_context
            .storage
            .and_then(|storage| storage.get_string("style"))
            .and_then(|theme| Visuals::from_str(&theme).ok())
            .unwrap_or(Visuals::Dark);
        visual.set_visual(&creation_context.egui_ctx);

        Self {
            #[cfg(feature = "simulator")]
            simulator_router: (backend.transport_scope() == Some(simulate::ZENOH_NAMESPACE))
                .then(|| backend.clone()),
            #[cfg(feature = "simulator")]
            pending_backend: None,
            layout,
            namespace_editor,
            _graph_repaint: graph_repaint,
            namespace_focused: false,
            visual,
            backend,
            runtime,
        }
    }
    fn namespace_completions(&self) -> Vec<String> {
        #[cfg(feature = "simulator")]
        if let Some(root) = &self.simulator_router {
            return root.namespace_completions();
        }
        self.backend.namespace_completions()
    }

    #[cfg(feature = "simulator")]
    fn synchronize_simulator_target(&mut self, context: &eframe::egui::Context) {
        let Some(root) = &self.simulator_router else {
            return;
        };
        let namespace = self.backend.namespace();
        let number = simulate::robot_id(&namespace);
        self.layout.select_simulator_robot(number);
        let scope = number.map_or_else(
            || simulate::ZENOH_NAMESPACE.to_owned(),
            simulate::transport_scope,
        );
        if self
            .pending_backend
            .as_ref()
            .is_some_and(|(pending, _)| *pending != scope)
            && let Some((_, task)) = self.pending_backend.take()
        {
            task.abort();
        }
        if self
            .pending_backend
            .as_ref()
            .is_some_and(|(_, task)| task.is_finished())
        {
            let (_, task) = self.pending_backend.take().unwrap();
            match self.runtime.block_on(task) {
                Ok(Ok(backend)) => {
                    self.backend = Arc::new(backend);
                    self._graph_repaint = ObservationRepaint::graph(&self.backend, context.clone());
                    self.layout.reconnect(&self.backend, context);
                }
                Ok(Err(error)) => log::error!("Switching simulator connection: {error:#}"),
                Err(error) => log::error!("Switching simulator task: {error}"),
            }
        }
        if self.backend.transport_scope() != Some(scope.as_str()) && self.pending_backend.is_none()
        {
            let runtime = self.runtime.handle().clone();
            let router = root.router().map(str::to_owned);
            let requested_scope = scope.clone();
            let repaint = context.clone();
            self.pending_backend = Some((
                scope,
                self.runtime.spawn(async move {
                    let result =
                        RobotBackend::new_scoped(runtime, router, namespace, Some(requested_scope))
                            .await;
                    repaint.request_repaint();
                    result
                }),
            ));
        }
    }
}

impl App for TwixApp {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut Frame) {
        let runtime_handle = self.runtime.handle().clone();
        let _runtime_guard = runtime_handle.enter();
        let context = ui.ctx().clone();
        let shortcuts_enabled = !self.layout.dialog_open();

        EguiPanel::top("top_bar").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                    // Follow namespace changes made elsewhere, e.g. by selecting a simulated
                    // robot, unless the operator is editing the namespace.
                    if !self.namespace_focused {
                        self.namespace_editor = self.backend.namespace();
                    }
                    ui.label("Namespace:");
                    let namespaces = self.namespace_completions();
                    let namespace_response = ui
                        .add(
                            CompletionEdit::new(
                                ui.scope_id().with("namespace"),
                                &namespaces,
                                &mut self.namespace_editor,
                            )
                            .request_focus(
                                shortcuts_enabled
                                    && context.keybind_pressed(KeybindAction::FocusNamespace),
                            ),
                        )
                        .on_hover_text(
                            "Discovered namespaces. You can also enter a namespace manually.",
                        );

                    self.namespace_focused = namespace_response.has_focus();
                    if self.namespace_focused {
                        context.request_repaint_after(std::time::Duration::from_millis(250));
                    }
                    if (namespace_response.changed() || namespace_response.lost_focus())
                        && self.namespace_editor != self.backend.namespace()
                        && let Err(error) =
                            self.backend.set_namespace(self.namespace_editor.clone())
                    {
                        log::error!("failed to set namespace: {error:#}");
                        self.namespace_editor = self.backend.namespace();
                    }
                });

                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    ui.menu_button("Settings", |ui| {
                        ui.menu_button("Theme", |ui| {
                            ui.vertical(|ui| {
                                for visual in Visuals::iter() {
                                    if ui.button(visual.to_string()).clicked() {
                                        self.visual = visual;
                                        self.visual.set_visual(&context);
                                    }
                                }
                            })
                        });
                    });
                });
            })
        });

        self.backend.replay().update(&context, &self.backend);

        #[cfg(feature = "simulator")]
        self.synchronize_simulator_target(&context);

        CentralPanel::default().show(ui, |ui| {
            let layout = &mut self.layout;
            if shortcuts_enabled {
                if context.keybind_pressed(KeybindAction::FocusPanel) {
                    layout.open_selector(&context);
                }
                for (action, direction) in [
                    (KeybindAction::FocusLeft, FocusDirection::Left),
                    (KeybindAction::FocusBelow, FocusDirection::Below),
                    (KeybindAction::FocusAbove, FocusDirection::Above),
                    (KeybindAction::FocusRight, FocusDirection::Right),
                ] {
                    if context.keybind_pressed(action) {
                        layout.focus(direction, &context);
                    }
                }
                if context.keybind_pressed(KeybindAction::FocusTopic) {
                    layout.focus_topic(&context);
                }
                if context.keybind_pressed(KeybindAction::OpenSplit) {
                    layout.open_split(&self.backend, &context);
                }
                if context.keybind_pressed(KeybindAction::OpenTab) {
                    layout.open_tab(&self.backend, &context);
                }
                if context.keybind_pressed(KeybindAction::DuplicateTab) {
                    layout.duplicate_focused(&self.backend, &context);
                }
                if context.keybind_pressed(KeybindAction::CloseTab) {
                    layout.close_focused(&self.backend, &context);
                }
                if context.keybind_pressed(KeybindAction::CloseAll) {
                    layout.reset(&self.backend, &context);
                }
            }
            layout.ui(ui, &self.backend);
        });
        self.layout.dialogs(&context);
        self.backend.replay().dispatch(&context, &self.backend);
    }

    fn save(&mut self, storage: &mut dyn Storage) {
        self.layout.save(storage);
        storage.set_string("namespace", self.backend.namespace());
        storage.set_string("style", self.visual.to_string());
    }
}

fn setup_logger() -> Result<()> {
    let filter = EnvFilter::try_from_default_env()
        .unwrap_or_else(|_| EnvFilter::new("info,bevy_render=warn"));
    let layer = fmt::layer()
        .with_target(true)
        .with_thread_ids(false)
        .with_level(true)
        .with_file(false)
        .with_line_number(true)
        .compact();

    tracing_subscriber::registry()
        .with(filter)
        .with(layer)
        .try_init()
        .wrap_err("failed to initialize tracing subscriber")?;

    Ok(())
}

fn main() -> eframe::Result<()> {
    let arguments = Arguments::parse();
    let transport_scope = arguments.transport_scope().unwrap_or_else(|error| {
        Arguments::command()
            .error(clap::error::ErrorKind::InvalidValue, error.to_string())
            .exit()
    });
    color_eyre::install().expect("failed to install color-eyre");
    setup_logger().expect("failed to setup logger");
    let zenoh_config = arguments
        .zenoh_config()
        .map_err(eframe::Error::AppCreation)?;
    let repository = arguments
        .repository_root
        .clone()
        .map(Repository::new)
        .map(Ok)
        .unwrap_or_else(|| {
            let current_directory = current_dir().wrap_err("failed to get current directory")?;
            Repository::find_root(current_directory).wrap_err("failed to find repository root")
        });
    match &repository {
        Ok(repository) => {
            if let Err(error) = check_for_update(
                env!("CARGO_PKG_VERSION"),
                repository.root.join("tools/twix/Cargo.toml"),
                "twix",
            ) {
                error!("{error:#}");
            }
        }
        Err(error) => {
            warn!("{error:#}");
        }
    }

    let configuration = Configuration::load()
        .unwrap_or_else(|error| panic!("failed to load configuration: {error}"));
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
        .expect("failed to build Tokio runtime");
    let runtime_handle = runtime.handle().clone();

    let mut wgpu_options = WgpuConfiguration::default();
    if let WgpuSetup::CreateNew(setup) = &mut wgpu_options.wgpu_setup {
        let previous = setup.device_descriptor.clone();
        setup.device_descriptor = Arc::new(move |adapter| {
            let mut descriptor = previous(adapter);
            descriptor
                .required_limits
                .max_storage_buffers_per_shader_stage = 9;
            descriptor
        });
    }

    let result = run_native(
        "Twix",
        {
            #[allow(unused_mut)]
            let mut options = NativeOptions {
                renderer: Renderer::Wgpu,
                wgpu_options,
                ..Default::default()
            };
            #[cfg(feature = "simulator")]
            simulate::configure_renderer(&mut options);
            options
        },
        Box::new(move |creation_context| {
            egui_extras::install_image_loaders(&creation_context.egui_ctx);
            egui_material_icons::initialize(&creation_context.egui_ctx);
            let namespace = arguments
                .namespace
                .clone()
                .or_else(|| creation_context.storage?.get_string("namespace"))
                .unwrap_or_else(|| "/".to_string());
            let backend = runtime.block_on(RobotBackend::new_configured(
                runtime_handle.clone(),
                arguments.router.clone(),
                namespace,
                transport_scope.clone(),
                zenoh_config,
            ))?;
            Ok(Box::new(TwixApp::create(
                creation_context,
                arguments.clone(),
                runtime,
                Arc::new(backend),
                configuration,
            )))
        }),
    );
    #[cfg(feature = "simulator")]
    for error in simulate::finish_recordings() {
        log::error!("{error}");
    }
    result
}

#[cfg(test)]
mod tests {
    use std::{env, fs};

    use super::*;

    #[test]
    fn connect_replaces_only_the_configured_endpoints() {
        let base = r#"{
            mode: "client",
            connect: { endpoints: ["tcp/127.0.0.1:7447"], timeout_ms: 500 },
            listen: { endpoints: ["tcp/127.0.0.1:0"] },
            scouting: { multicast: { enabled: false } },
        }"#;
        let path = env::temp_dir().join(format!("twix-connect-{}.json5", uuid::Uuid::new_v4()));
        fs::write(&path, base).unwrap();

        let mut command = vec!["twix", "/42", "--config", path.to_str().unwrap()];
        let without_connect = Arguments::parse_from(&command).zenoh_config();
        command.extend([
            "--connect",
            "tcp/10.0.24.42:7447",
            "--connect",
            "tcp/10.0.24.43:7447",
        ]);
        let with_connect = Arguments::parse_from(&command).zenoh_config();
        fs::remove_file(path).unwrap();

        let mut expected = serde_json::to_value(zenoh::Config::from_json5(base).unwrap()).unwrap();
        assert_eq!(
            serde_json::to_value(without_connect.unwrap()).unwrap(),
            expected
        );
        expected["connect"]["endpoints"] =
            serde_json::json!(["tcp/10.0.24.42:7447", "tcp/10.0.24.43:7447"]);
        assert_eq!(
            serde_json::to_value(with_connect.unwrap()).unwrap(),
            expected
        );
    }

    #[test]
    fn invalid_endpoint_is_rejected_during_config_construction() {
        let arguments = Arguments {
            namespace: None,
            config: None,
            router: None,
            simulator: false,
            zenoh_namespace: None,
            connect: vec!["not-an-endpoint".to_owned()],
            repository_root: None,
            clear: false,
        };
        assert!(arguments.zenoh_config().is_err());
    }
}

#[cfg(test)]
mod argument_tests {
    use super::*;

    #[test]
    fn live_and_custom_transport_selection_are_preserved() {
        let live = Arguments::try_parse_from(["twix", "/42"]).unwrap();
        assert_eq!(live.namespace.as_deref(), Some("/42"));
        assert_eq!(live.transport_scope().unwrap(), None);

        let custom =
            Arguments::try_parse_from(["twix", "--zenoh-namespace", "custom", "/42"]).unwrap();
        assert_eq!(custom.transport_scope().unwrap().as_deref(), Some("custom"));
    }

    #[test]
    fn simulator_and_explicit_router_ignore_live_transport_config() {
        for args in [
            vec!["twix", "--simulator"],
            vec!["twix", "--simulator", "--router", "tcp/127.0.0.1:7447"],
            vec!["twix", "--router", "tcp/127.0.0.1:7447"],
        ] {
            let mut arguments = Arguments::parse_from(args);
            arguments.config = Some("missing-live-robot-config.json5".into());
            let config = serde_json::to_value(arguments.zenoh_config().unwrap()).unwrap();
            assert_eq!(config["scouting"]["multicast"]["enabled"], false);
            if let Some(endpoint) = arguments.router {
                assert_eq!(config["mode"], "client");
                assert_eq!(
                    config["connect"]["endpoints"],
                    serde_json::json!([endpoint])
                );
            } else {
                assert_eq!(config["mode"], "router");
                assert_eq!(
                    config["listen"]["endpoints"],
                    serde_json::json!(["tcp/127.0.0.1:0"])
                );
            }
        }
    }

    #[test]
    fn simulator_rejects_an_explicit_transport_override() {
        let error = Arguments::try_parse_from(["twix", "--simulator", "--zenoh-namespace", "live"])
            .unwrap_err();
        assert_eq!(error.kind(), clap::error::ErrorKind::ArgumentConflict);
    }

    #[cfg(feature = "simulator")]
    #[test]
    fn simulator_is_a_binary_option_in_any_argument_position() {
        for args in [
            vec!["twix", "--simulator", "/hulks/1", "--clear"],
            vec!["twix", "/hulks/1", "--clear", "--simulator"],
            vec![
                "twix",
                "--router",
                "tcp/127.0.0.1:7447",
                "--simulator",
                "/hulks/1",
            ],
        ] {
            let arguments = Arguments::try_parse_from(args).unwrap();
            assert_eq!(arguments.namespace.as_deref(), Some("/hulks/1"));
            assert_eq!(
                arguments.transport_scope().unwrap().as_deref(),
                Some(simulate::ZENOH_NAMESPACE)
            );
        }
    }

    #[cfg(not(feature = "simulator"))]
    #[test]
    fn simulator_option_explains_how_to_install_support() {
        let arguments = Arguments::try_parse_from(["twix", "--simulator"]).unwrap();
        assert!(
            arguments
                .transport_scope()
                .unwrap_err()
                .to_string()
                .contains("pepsi install twix --features simulator")
        );
    }
}
