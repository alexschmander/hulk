//! Runs unmodified robot nodes against simulated sensors and the Booster transport.
use std::{
    path::PathBuf,
    sync::{Arc, Mutex},
};

use bevy::prelude::Resource;
use color_eyre::Result;
use ros_z::{
    parameter::NodeParameters,
    prelude::*,
    time::{Clock, Time},
};
use tokio::{runtime::Handle, sync::watch, task::JoinSet};
use types::{
    filtered_game_controller_state::FilteredGameControllerState, motion_command::MotionCommand,
};

use crate::{
    observations::Frame, parameters::SimulatorParameters, profiles::Profile, robot_io::Observation,
};
#[cfg(test)]
use types::time_wrapper::TimeWrapper;

#[derive(Clone)]
pub struct Configuration {
    pub referee: crate::RefereeMode,
    pub competition: crate::Competition,
    pub parameter_root: PathBuf,
    pub model_directory: PathBuf,
    pub router: Option<String>,
    pub location: String,
    pub robot_count: u8,
    pub opponent_count: u8,
    pub field: crate::FieldConfiguration,
    pub profile: Profile,
    /// Overrides the recording parameter for this session; None uses the parameter layers.
    pub mcap_enabled: Option<bool>,
}

#[derive(Resource, Clone)]
pub struct Robotics(Arc<RobotStack>);
impl std::ops::Deref for Robotics {
    type Target = RobotStack;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}
pub(crate) struct RobotSettings {
    pub lease: Option<Arc<crate::Lease>>,
    pub recording_directory: PathBuf,
    pub player: hsl_network_messages::PlayerNumber,
    pub id: crate::RobotId,
    pub clock: Clock,
    pub ports: crate::network::Ports,
}
impl Robotics {
    pub(crate) async fn new_robot(
        configuration: Configuration,
        settings: RobotSettings,
    ) -> Result<Self> {
        std::fs::create_dir_all(&settings.recording_directory)?;
        std::fs::write(
            settings.recording_directory.join("robot.json"),
            serde_json::to_vec_pretty(&serde_json::json!({
                "namespace": crate::robot_namespace(settings.id), "transport_scope": crate::transport_scope(settings.id),
                "player": settings.player, "profile": configuration.profile,
                "spawn_simulation_time": settings.clock.now().as_nanos(),
            }))?,
        )?;
        let owned_runtime = Arc::new(crate::telemetry::RobotRuntime::new()?);
        let runtime = owned_runtime.handle();
        let handle = runtime.clone();
        let owner = owned_runtime.clone();
        let task = tokio_util::task::AbortOnDropHandle::new(runtime.spawn(async move {
            let mut stack = RobotStack::new(handle, configuration, settings, owner.clone()).await?;
            stack.owned_runtime = Some(owner);
            Ok::<_, color_eyre::Report>(stack)
        }));
        let stack = task.await??;
        Ok(Self(Arc::new(stack)))
    }
}

pub struct RobotStack {
    owned_runtime: Option<Arc<crate::telemetry::RobotRuntime>>,
    lease: Option<Arc<crate::Lease>>,
    telemetry: Option<crate::telemetry::Telemetry>,
    runtime: Handle,
    context: Arc<Context>,
    _node: Arc<Node>,
    // The set owns every task, including the SDK receiver, through shutdown and failed startup.
    tasks: Mutex<JoinSet<(&'static str, Result<()>)>>,
    _overrides: Option<tempfile::TempDir>,
    pub parameters: NodeParameters<SimulatorParameters>,
    pub field_dimensions: types::field_dimensions::FieldDimensions,
    pub profile: Profile,
    whistle: watch::Sender<Option<Time>>,
    frames: watch::Sender<Option<Frame>>,
    body: crate::reference::BodyReferences,
    detection_demand: crate::demand::Demand,
    sensors: tokio::sync::Mutex<crate::sensors::Sensors>,
    readiness: crate::readiness::Readiness,
    pub primary: ros_z::cache::Cache<types::primary_state::PrimaryState>,
    pub inference: ros_z::cache::Cache<motion_inference::node::Status>,
    pub safe_pose: ros_z::cache::Cache<bool>,
    pub(crate) posture: ros_z::cache::Cache<types::fall_detection::FallDetection>,
    default_away: bool,
    game: Arc<ros_z::cache::Cache<FilteredGameControllerState>>,
    game_state: ros_z::cache::Cache<Option<types::game_controller_state::GameControllerState>>,
    motion: ros_z::cache::Cache<MotionCommand>,
    emergency: ros_z::cache::Cache<()>,
    commands: watch::Receiver<crate::simulated_sdk::Control>,
    failure: Mutex<Option<String>>,
}

impl RobotStack {
    async fn new(
        runtime: Handle,
        configuration: Configuration,
        settings: RobotSettings,
        owner: Arc<crate::telemetry::RobotRuntime>,
    ) -> Result<Self> {
        let overrides = tempfile::tempdir()?;
        // Twix can write this last layer without changing the robot parameter files.
        std::fs::write(
            overrides.path().join("behavior_node.json5"),
            r#"{control: {injected_motion_command: null}}"#,
        )?;
        std::fs::create_dir(overrides.path().join("live"))?;
        if let Some(enabled) = configuration.mcap_enabled {
            std::fs::write(
                overrides.path().join("simulator_recording.json5"),
                serde_json::to_vec(&serde_json::json!({"mcap_enabled": enabled}))?,
            )?;
        }
        write_calibration(overrides.path())?;
        std::fs::write(
            overrides.path().join("motion_inference.json5"),
            serde_json::to_vec(
                &serde_json::json!({"neural_networks_folder": configuration.model_directory.canonicalize()?}),
            )?,
        )?;
        std::fs::write(
            overrides.path().join("message_receiver.json5"),
            serde_json::to_vec(&serde_json::json!({
                "ports": {"game_controller_state": settings.ports.state, "game_controller_return": settings.ports.returns,
                    "hsl": settings.ports.team, "hsl_broadcast_address": {"octets": [127,255,255,255]}}
            }))?,
        )?;
        std::fs::write(
            overrides.path().join("global.json5"),
            serde_json::to_vec(&serde_json::json!({
                "field_dimensions": configuration.field.dimensions,
                "player_number": settings.player,
            }))?,
        )?;
        let namespace = crate::robot_namespace(settings.id);
        let scope = crate::transport_scope(settings.id);
        let layers = vec![
            configuration.parameter_root.join("base"),
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("parameters"),
            configuration
                .parameter_root
                .join("location")
                .join(&configuration.location),
            overrides.path().to_owned(),
            overrides.path().join("live"),
        ];
        let builder = scoped_transport(configuration.router.as_deref(), &scope)?
            .with_clock(settings.clock.clone())
            .with_namespace(&namespace)
            .with_parameter_layers(layers.clone());
        let mut context = builder.build().await?;
        // Verify transport isolation before starting nodes that send SDK traffic.
        crate::transport::verify_scope(&context, &scope)?;
        let telemetry = crate::telemetry::Telemetry::start(
            settings.recording_directory.clone(),
            &mut context,
            &namespace,
            &layers,
            owner,
        )
        .await?;
        let context = Arc::new(context);
        let node = Arc::new(context.create_node("simulator").build().await?);
        match Self::start_nodes(
            runtime,
            context.clone(),
            node,
            configuration,
            settings,
            overrides,
        )
        .await
        {
            Ok(mut stack) => {
                stack.telemetry = Some(telemetry);
                Ok(stack)
            }
            Err(error) => {
                tracing::error!(error = %error, "Robot startup failed");
                {
                    telemetry
                        .health
                        .error(format!("Robot startup failed: {error:#}"));
                    telemetry.finish().await;
                }
                let _ = context.shutdown();
                Err(error)
            }
        }
    }

    async fn start_nodes(
        runtime: Handle,
        context: Arc<Context>,
        node: Arc<Node>,
        configuration: Configuration,
        settings: RobotSettings,
        overrides: tempfile::TempDir,
    ) -> Result<Self> {
        let default_away = settings.id.team.default_away();
        let parameters = node.bind_parameter_as::<SimulatorParameters>("simulator")?;
        parameters.add_validation_hook(SimulatorParameters::validate)?;
        let height = configuration.field.goal_height;
        parameters.add_validation_hook(move |parameters| {
            if parameters.goal_height != height {
                return Err("Goal height is shared. Edit the location and restart.".into());
            }
            Ok(())
        })?;
        let inference = node
            .subscriber(motion_inference::node::STATUS_TOPIC)
            .qos(QosProfile {
                durability: ros_z::qos::QosDurability::TransientLocal,
                ..Default::default()
            })
            .cache(1)
            .build()
            .await?;
        let primary = node
            .subscriber("primary_state")
            .qos(QosProfile {
                durability: ros_z::qos::QosDurability::TransientLocal,
                ..Default::default()
            })
            .cache(1)
            .build()
            .await?;
        let safe_pose = node.subscriber("is_safe_pose").cache(1).build().await?;
        let posture = node
            .subscriber("fall_detection/status")
            .cache(1)
            .build()
            .await?;
        let initial_field = node
            .subscriber::<types::field_dimensions::FieldDimensions>("field_dimensions")
            .qos(QosProfile {
                durability: ros_z::qos::QosDurability::TransientLocal,
                ..Default::default()
            })
            .build()
            .await?;
        let body = crate::reference::BodyReferences::new(&node, configuration.profile).await?;
        let sensors = crate::sensors::Sensors::new(context.session()).await?;
        let behavior =
            crate::behavior_inputs::BehaviorInputs::new(&node, configuration.profile).await?;
        let camera_inputs = crate::observations::CameraInputs::new(
            &node,
            configuration.profile,
            parameters.clone(),
        )
        .await?;
        let detection_demand = camera_inputs.detection_demand();
        let readiness = crate::readiness::Readiness::new(&node, configuration.profile).await?;
        let game = Arc::new(
            node.subscriber::<FilteredGameControllerState>("filtered_game_controller_state")
                .cache(1)
                .build()
                .await?,
        );
        let game_state = node
            .subscriber("game_controller_state")
            .cache(1)
            .build()
            .await?;
        let motion = node
            .subscriber("behavior/motion_command")
            .cache(1)
            .build()
            .await?;
        let emergency = node
            .subscriber("motion/emergency_stop")
            .cache(1)
            .build()
            .await?;
        let mut tasks = JoinSet::new();
        let (commands, sdk_task) = crate::simulated_sdk::start(&runtime, &context).await?;
        // Abort the receiver if startup fails or the panel is closed.
        let sdk_task = tokio_util::task::AbortOnDropHandle::new(sdk_task);
        tasks.spawn(async move {
            (
                "booster_sdk",
                async {
                    sdk_task.await?;
                    Ok(())
                }
                .await,
            )
        });
        for spec in configuration.profile.nodes() {
            let future = (spec.run)(context.clone());
            tasks.spawn(async move {
                let result = future.await;
                if let Err(error) = &result {
                    tracing::error!(node = spec.name, error = %error, "Robot node failed");
                }
                (spec.name, result)
            });
        }
        let (whistle, pulse) = watch::channel(None);
        let whistle_context = context.clone();
        tasks.spawn(async move {
            (
                "simulator_whistle",
                crate::whistle::run(&whistle_context, pulse).await,
            )
        });
        let (frames, mut receiver) = watch::channel::<Option<Frame>>(None);
        let game_cache = game.clone();
        tasks.spawn(async move {
            let result = async {
                let mut camera_inputs = camera_inputs;
                loop {
                    receiver.changed().await?;
                    let frame = receiver.borrow_and_update().clone();
                    let Some(frame) = frame else {
                        continue;
                    };
                    let side = game_cache
                        .get_latest()
                        .map(|game| game.global_field_side)
                        .unwrap_or(if default_away {
                            types::field_dimensions::GlobalFieldSide::Away
                        } else {
                            types::field_dimensions::GlobalFieldSide::Home
                        });
                    behavior.publish(&frame, side).await?;
                    camera_inputs.publish(&frame).await?;
                }
            }
            .await;
            ("simulator_observations", result)
        });
        let field_dimensions =
            tokio::time::timeout(std::time::Duration::from_secs(3), initial_field.recv()).await??;
        crate::parameters::validate_field_dimensions(&field_dimensions)
            .map_err(|error| color_eyre::eyre::eyre!(error))?;
        {
            let expected = configuration.field.dimensions;
            color_eyre::eyre::ensure!(
                field_dimensions == expected,
                "Robot received unexpected field dimensions"
            );
            tasks.spawn(async move {
                let result: Result<()> = async {
                    loop {
                        let actual = initial_field.recv().await?;
                        color_eyre::eyre::ensure!(actual == expected,
                            "Field dimensions changed while running; stop the simulator, edit the location parameters and restart");
                    }
                }.await;
                ("shared_field_guard", result)
            });
        }
        Ok(Self {
            owned_runtime: None,
            lease: settings.lease,
            telemetry: None,
            runtime,
            context,
            _node: node,
            tasks: Mutex::new(tasks),
            _overrides: Some(overrides),
            parameters,
            field_dimensions,
            profile: configuration.profile,
            default_away,
            whistle,
            frames,
            body,
            detection_demand,
            sensors: tokio::sync::Mutex::new(sensors),
            readiness,
            primary,
            inference,
            safe_pose,
            posture,
            game,
            game_state,
            motion,
            emergency,
            commands,
            failure: Mutex::new(None),
        })
    }

    pub fn recording_status(&self) -> Option<(&std::path::Path, Option<String>)> {
        self.telemetry
            .as_ref()
            .map(|telemetry| (telemetry.directory.as_path(), telemetry.status()))
    }

    pub fn mcap_enabled(&self) -> bool {
        self.telemetry
            .as_ref()
            .is_some_and(|telemetry| telemetry.mcap_enabled())
    }

    pub fn poll(&self) -> Option<String> {
        let mut tasks = self.tasks.lock().unwrap();
        let mut failure = self.failure.lock().unwrap();
        if failure.is_some() {
            return failure.clone();
        }
        if let Some(result) = tasks.try_join_next() {
            *failure = Some(match result {
                Ok((name, Ok(()))) => format!("Simulator node {name} exited"),
                Ok((name, Err(error))) => format!("Simulator node {name} failed: {error:#}"),
                Err(error) => format!("Simulator task failed: {error}"),
            });
            tasks.abort_all();
        }
        failure.clone()
    }

    pub fn status(&self) -> String {
        if let Some(failure) = &*self.failure.lock().unwrap() {
            return failure.clone();
        }
        if self.emergency.get_latest().is_some() {
            return "Emergency stop. Restart the simulator to clear it.".into();
        }
        if !self.ready() {
            return format!(
                "{} · {}",
                self.profile.label(),
                self.readiness.status(self.now())
            );
        }
        let game = match self.game.latest_stamp() {
            None => "Waiting for HSL Game Controller",
            Some(stamp) if self.now().duration_since(stamp) > std::time::Duration::from_secs(3) => {
                "HSL Game Controller state is stale"
            }
            Some(_) => "HSL Game Controller connected",
        };
        format!(
            "{} · {} · {}",
            self.profile.label(),
            self.readiness.status(self.now()),
            game,
        )
    }

    pub fn actuator_control(&self) -> crate::simulated_sdk::Control {
        self.actuator_control_ref().clone()
    }

    // Keep this guard within synchronous control application; never across an await.
    pub(crate) fn actuator_control_ref(&self) -> watch::Ref<'_, crate::simulated_sdk::Control> {
        self.commands.borrow()
    }

    // Standing also needs bounded feedback delay. Mode and packet freshness,
    // rather than the asynchronous behavior cache, decide whether to wait.
    pub(crate) fn finish_actuator_cycle(
        &self,
        previous: u64,
        stopped: &std::sync::atomic::AtomicBool,
    ) -> Result<(), String> {
        if self.commands.borrow().actuator_cycle_ready(previous) {
            return Ok(());
        }
        self.runtime
            .block_on(crate::simulated_sdk::finish_actuator_cycle(
                self.commands.clone(),
                previous,
                stopped,
            ))
    }

    pub(crate) fn startup_commands(
        &self,
    ) -> Result<ros_z::cache::Cache<types::robot_command::RobotCommand>> {
        Ok(self.runtime.block_on(
            self._node
                .subscriber("commands/robot_command")
                .cache(1)
                .build(),
        )?)
    }

    pub fn jersey_color(&self, player: u8) -> Option<hsl_network_messages::TeamColor> {
        let state = self.game_state.get_latest()?;
        let team = &state.as_ref().as_ref()?.hulks_team;
        Some(
            if team
                .goal_keeper_player_number
                .is_some_and(|number| number as u8 + 1 == player)
            {
                team.goal_keeper_color.clone()
            } else {
                team.field_player_color.clone()
            },
        )
    }

    pub fn led_color(&self) -> Option<booster::LedColor> {
        self.commands.borrow().led
    }

    pub(crate) fn received_second_half_initial(&self) -> bool {
        use types::primary_state::PrimaryState;
        self.game.get_latest().is_some_and(|game| {
            game.half == hsl_network_messages::Half::Second
                && game.game_state == types::filtered_game_state::FilteredGameState::Initial
        }) && self.primary.get_latest().is_some_and(|primary| {
            matches!(*primary, PrimaryState::Initial | PrimaryState::Penalized)
        })
    }

    pub fn away(&self) -> bool {
        self.game.get_latest().map_or(self.default_away, |game| {
            game.global_field_side == types::field_dimensions::GlobalFieldSide::Away
        })
    }

    pub(crate) fn last_motion_command_time(&self) -> Option<Time> {
        self.motion.latest_stamp()
    }

    pub fn active_motion(&self) -> MotionCommand {
        self.motion
            .get_latest()
            .map(|value| value.as_ref().clone())
            .unwrap_or(MotionCommand::Damping)
    }

    pub fn button_event(&self, button: i32, event: booster::ButtonEventType) -> Result<()> {
        self.runtime.block_on(crate::buttons::publish(
            self.context.session(),
            button,
            event,
        ))
    }

    #[cfg(test)]
    pub(crate) fn node(&self) -> &Arc<Node> {
        &self._node
    }

    pub fn now(&self) -> Time {
        self.context.clock().now()
    }

    pub(crate) fn advance_time(&self, period: std::time::Duration) -> Result<()> {
        self.context.clock().advance(period)?;
        Ok(())
    }

    pub(crate) fn synchronize_time(&self, time: Time) -> Result<()> {
        self.context.clock().set_time(time)?;
        Ok(())
    }

    pub fn whistle(&self) {
        self.whistle
            .send_replace(Some(self.now() + crate::whistle::PULSE_DURATION));
    }

    pub fn ready(&self) -> bool {
        self.readiness.ready(self.now())
    }

    pub fn publish_observation(&self, observation: &Observation, time: Time) -> Result<()> {
        self.runtime.block_on(async {
            self.body.publish(observation, time).await?;
            self.sensors
                .lock()
                .await
                .publish(&observation.low_state, time)
                .await
        })
    }

    pub fn needs_detections(&self) -> bool {
        self.profile.filtering() || self.profile.localization() || self.detection_demand.active()
    }

    pub fn publish_frame(&self, frame: Frame) {
        self.frames.send_replace(Some(frame));
    }
}

impl Drop for RobotStack {
    fn drop(&mut self) {
        let mut tasks = std::mem::take(self.tasks.get_mut().unwrap());
        if let Some(telemetry) = self.telemetry.take() {
            let context = self.context.clone();
            let node = self._node.clone();
            let runtime = self.runtime.clone();
            let owner = self.owned_runtime.take();
            let lease = self.lease.take();
            let overrides = self._overrides.take();
            crate::telemetry::finalize(move || {
                // Keep schema services and parameter layers alive until the recording drains.
                let error = runtime.block_on(async {
                    let error = telemetry.finish().await;
                    tasks.abort_all();
                    while tasks.join_next().await.is_some() {}
                    error
                });
                drop(node);
                let shutdown_error = context.shutdown().err().map(|error| error.to_string());
                drop(context);
                drop(overrides);
                drop(owner);
                drop(lease);
                error.or(shutdown_error)
            });
        } else {
            tasks.abort_all();
            let mut shutdown = || {
                self.runtime
                    .block_on(async { while tasks.join_next().await.is_some() {} })
            };
            if tokio::runtime::Handle::try_current().is_ok() {
                tokio::task::block_in_place(shutdown);
            } else {
                shutdown();
            }
            if let Err(error) = self.context.shutdown() {
                log::error!("Simulator shutdown: {error:#}");
            }
        }
    }
}

#[cfg(test)]
fn spawn_network(context: &Arc<Context>, tasks: &mut JoinSet<Result<()>>) {
    for spec in crate::profiles::NETWORK {
        tasks.spawn((spec.run)(context.clone()));
    }
}

#[cfg(test)]
#[path = "network_tests.rs"]
mod network_tests;

pub(crate) fn write_calibration(root: &std::path::Path) -> Result<()> {
    // Calibrate the unmodified checks against our SDK Prepare pose, not a recorded robot.
    let pose: kinematics::joints::Joints = crate::simulated_sdk::PREPARE_POSE.into_iter().collect();
    let motors = pose.map(|position| booster::MotorState {
        position,
        ..Default::default()
    });
    std::fs::write(
        root.join("safe_pose_checker.json5"),
        serde_json::to_vec(&serde_json::json!({
            "prep_mode_serial_motor_states": motors,
            "prep_mode_imu_state": { "rpy": [0,0,0], "gyro": [0,0,0], "acc": [0,0,9.81] }
        }))?,
    )?;
    std::fs::write(
        root.join("fall_detection.json5"),
        serde_json::to_vec(&serde_json::json!({"standing_up": {"start_pose": pose.body()}}))?,
    )?;
    Ok(())
}

pub(crate) fn scoped_transport(router: Option<&str>, scope: &str) -> Result<ContextBuilder> {
    let config = match router {
        Some(endpoint) => crate::transport::isolated_client_config(endpoint)
            .map_err(|error| color_eyre::eyre::eyre!("{error}"))?,
        None => ros_z::config::isolated_config(),
    };
    crate::transport::scoped_context(config, scope)
}

#[cfg(test)]
pub(crate) fn test_router() -> ContextBuilder {
    ContextBuilder::default().with_zenoh_config(crate::transport::loopback_router_config())
}
