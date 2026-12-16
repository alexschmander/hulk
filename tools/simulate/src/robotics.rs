//! Runs unmodified robot nodes against simulated sensors and the Booster transport.
use std::{
    path::PathBuf,
    sync::{Arc, Mutex},
};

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
#[cfg(any(all(test, feature = "local"), feature = "distributed"))]
use types::time_wrapper::TimeWrapper;

pub use crate::Configuration;

#[cfg_attr(feature = "local", derive(bevy::prelude::Resource))]
#[derive(Clone)]
pub struct Robotics(Arc<RobotStack>);
impl std::ops::Deref for Robotics {
    type Target = RobotStack;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}
pub(crate) struct RobotSettings {
    /// One server grant bounds the distributed worker's wall waits.
    pub step_timeout: Option<std::time::Duration>,
    #[cfg(feature = "distributed")]
    pub shared_ball: Option<crate::parameters::BallParameters>,
    pub lease: Option<Arc<crate::Lease>>,
    pub recording_directory: PathBuf,
    pub default_away: bool,
    pub player: hsl_network_messages::PlayerNumber,
    pub scope: String,
    pub clock: Clock,
    pub ports: crate::network::Ports,
}
impl Robotics {
    pub(crate) async fn new_robot(
        configuration: Configuration,
        settings: RobotSettings,
    ) -> Result<Self> {
        let startup = crate::telemetry::Startup::new(
            settings.recording_directory.clone(),
            settings.clock.clone(),
        )?;
        std::fs::write(
            startup.directory.join("robot.json"),
            serde_json::to_vec_pretty(&serde_json::json!({
                "namespace": configuration.namespace, "transport_scope": settings.scope,
                "player": settings.player, "profile": configuration.profile,
                "node_groups": configuration.profile.node_groups().map(|group| serde_json::json!({
                    "name": group.label, "nodes": group.nodes.iter().map(|node| node.name).collect::<Vec<_>>(),
                })).collect::<Vec<_>>(),
                "supplied_inputs": crate::profiles::REFERENCES.iter()
                    .filter(|reference| reference.production(configuration.profile).is_some())
                    .map(|reference| serde_json::json!({"topic": reference.topic, "meaning": reference.meaning}))
                    .collect::<Vec<_>>(),
                "spawn_simulation_time": settings.clock.now().as_nanos(),
            }))?,
        )?;
        let owned_runtime = Arc::new(crate::telemetry::RobotRuntime::new(
            startup.capture.clone(),
        )?);
        let runtime = owned_runtime.handle();
        let handle = runtime.clone();
        let owner = owned_runtime.clone();
        let task = tokio_util::task::AbortOnDropHandle::new(runtime.spawn(async move {
            let mut stack = RobotStack::new(
                handle,
                configuration,
                Some(settings),
                Some((startup, owner.clone())),
            )
            .await?;
            stack.owned_runtime = Some(owner);
            Ok::<_, color_eyre::Report>(stack)
        }));
        let stack = task.await??;
        Ok(Self(Arc::new(stack)))
    }
    #[cfg(all(test, feature = "local"))]
    pub async fn new(runtime: Handle, configuration: Configuration) -> Result<Self> {
        Ok(Self(Arc::new(
            RobotStack::new(runtime, configuration, None, None).await?,
        )))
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
    #[cfg(feature = "distributed")]
    published_frame: watch::Receiver<(u64, u64)>,
    body: crate::reference::BodyReferences,
    detection_demand: crate::demand::Demand,
    sensors: tokio::sync::Mutex<crate::sensors::Sensors>,
    readiness: crate::readiness::Readiness,
    pub primary: ros_z::cache::Cache<types::primary_state::PrimaryState>,
    pub inference: ros_z::cache::Cache<motion_inference::node::Status>,
    pub safe_pose: ros_z::cache::Cache<bool>,
    pub(crate) posture: ros_z::cache::Cache<types::fall_detection::FallDetection>,
    #[cfg(all(test, feature = "local"))]
    pub field: ros_z::cache::Cache<types::field_dimensions::FieldDimensions>,
    default_away: bool,
    game: Arc<ros_z::cache::Cache<FilteredGameControllerState>>,
    game_state: ros_z::cache::Cache<Option<types::game_controller_state::GameControllerState>>,
    motion: ros_z::cache::Cache<MotionCommand>,
    emergency: ros_z::cache::Cache<()>,
    commands: watch::Receiver<crate::simulated_sdk::Control>,
    step_timeout: Option<std::time::Duration>,
    failure: Mutex<Option<String>>,
}

impl RobotStack {
    async fn new(
        runtime: Handle,
        configuration: Configuration,
        settings: Option<RobotSettings>,
        telemetry_startup: Option<(
            crate::telemetry::Startup,
            Arc<crate::telemetry::RobotRuntime>,
        )>,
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
        #[cfg(feature = "distributed")]
        if let Some(ball) = settings
            .as_ref()
            .and_then(|settings| settings.shared_ball.as_ref())
        {
            ball.validate()
                .map_err(|error| color_eyre::eyre::eyre!(error))?;
            std::fs::write(
                overrides.path().join("simulator.json5"),
                serde_json::to_vec(&serde_json::json!({"ball": ball}))?,
            )?;
        }
        write_calibration(overrides.path())?;
        std::fs::write(
            overrides.path().join("motion_inference.json5"),
            serde_json::to_vec(
                &serde_json::json!({"neural_networks_folder": configuration.model_directory.canonicalize()?}),
            )?,
        )?;
        let mut global = serde_json::Map::new();
        if let Some(field) = &configuration.field_configuration {
            field
                .validate()
                .map_err(|error| color_eyre::eyre::eyre!(error))?;
            global.insert(
                "field_dimensions".into(),
                serde_json::to_value(field.dimensions)?,
            );
        }
        if let Some(settings) = &settings {
            global.insert(
                "player_number".into(),
                serde_json::to_value(settings.player)?,
            );
            std::fs::write(
                overrides.path().join("message_receiver.json5"),
                serde_json::to_vec(&serde_json::json!({
                    "ports": {"game_controller_state": settings.ports.state, "game_controller_return": settings.ports.returns,
                        "hsl": settings.ports.team, "hsl_broadcast_address": {"octets": [127,255,255,255]}}
                }))?,
            )?;
        }
        std::fs::write(
            overrides.path().join("global.json5"),
            serde_json::to_vec(&global)?,
        )?;
        let scope = settings
            .as_ref()
            .map_or(crate::ZENOH_NAMESPACE, |settings| settings.scope.as_str());
        let mut layers = vec![
            configuration.parameter_root.join("base"),
            crate::assets::simulator_root().join("parameters"),
        ];
        if let Some(location) = &configuration.location {
            layers.push(configuration.parameter_root.join("location").join(location));
        }
        layers.extend([overrides.path().to_owned(), overrides.path().join("live")]);
        let builder = scoped_transport(configuration.router.as_deref(), scope)?
            .with_clock(settings.as_ref().map_or_else(
                || Clock::logical(Clock::wallclock().now()),
                |settings| settings.clock.clone(),
            ))
            .with_namespace(&configuration.namespace)
            .with_parameter_layers(layers.clone());
        let context = Arc::new(builder.build().await?);
        // Verify transport isolation before starting nodes that send SDK traffic.
        color_eyre::eyre::ensure!(
            context
                .session()
                .config()
                .get("namespace")
                .is_ok_and(
                    |value| serde_json::from_str::<String>(&value).ok().as_deref() == Some(scope)
                ),
            "unexpected simulator transport namespace"
        );
        let node = Arc::new(context.create_node("simulator").build().await?);
        let telemetry = if let Some((startup, owner)) = telemetry_startup {
            Some(
                crate::telemetry::Telemetry::start(
                    startup,
                    &context,
                    &configuration.namespace,
                    &layers,
                    owner,
                )
                .await?,
            )
        } else {
            None
        };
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
                stack.telemetry = telemetry;
                Ok(stack)
            }
            Err(error) => {
                tracing::error!(error = %error, "Robot startup failed");
                if let Some(telemetry) = telemetry {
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
        settings: Option<RobotSettings>,
        overrides: tempfile::TempDir,
    ) -> Result<Self> {
        let default_away = settings
            .as_ref()
            .is_some_and(|settings| settings.default_away);
        let parameters = node.bind_parameter_as::<SimulatorParameters>("simulator")?;
        parameters.add_validation_hook(SimulatorParameters::validate)?;
        if let Some(field) = &configuration.field_configuration {
            let height = field.goal_height;
            parameters.add_validation_hook(move |parameters| {
                if parameters.goal_height != height {
                    return Err("Goal height is shared by all robots; change the location parameters and restart".into());
                }
                Ok(())
            })?;
        }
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
        #[cfg(all(test, feature = "local"))]
        let field = node
            .subscriber("field_dimensions")
            .qos(QosProfile {
                durability: ros_z::qos::QosDurability::TransientLocal,
                ..Default::default()
            })
            .cache(1)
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
        let step_timeout = settings.as_ref().and_then(|settings| settings.step_timeout);
        for spec in configuration.profile.nodes() {
            let future = (spec.run)(context.clone(), step_timeout);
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
        #[cfg(feature = "distributed")]
        let (frame_ack, published_frame) = watch::channel((0, 0));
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
                    behavior
                        .publish(
                            frame.sample.ground_to_world,
                            frame
                                .balls
                                .first()
                                .map(|ball| (ball.position, ball.velocity)),
                            &frame.field,
                            side,
                            &frame.robots,
                            frame.time,
                        )
                        .await?;
                    camera_inputs.publish(&frame).await?;
                    #[cfg(feature = "distributed")]
                    frame_ack.send_replace((frame.sequence, camera_inputs.skipped_frames()));
                }
            }
            .await;
            ("simulator_observations", result)
        });
        let field_dimensions =
            tokio::time::timeout(std::time::Duration::from_secs(3), initial_field.recv()).await??;
        crate::parameters::validate_field_dimensions(&field_dimensions)
            .map_err(|error| color_eyre::eyre::eyre!(error))?;
        if settings.is_some() {
            let expected = serde_json::to_value(field_dimensions)?;
            tasks.spawn(async move {
                let result: Result<()> = async {
                    loop {
                        let actual = initial_field.recv().await?;
                        color_eyre::eyre::ensure!(serde_json::to_value(actual)? == expected,
                            "Field dimensions changed while running; stop the simulator, edit the location parameters and restart");
                    }
                }.await;
                ("shared_field_guard", result)
            });
        }
        Ok(Self {
            owned_runtime: None,
            lease: settings
                .as_ref()
                .and_then(|settings| settings.lease.clone()),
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
            #[cfg(feature = "distributed")]
            published_frame,
            body,
            detection_demand,
            sensors: tokio::sync::Mutex::new(sensors),
            readiness,
            primary,
            inference,
            safe_pose,
            posture,
            #[cfg(all(test, feature = "local"))]
            field,
            game,
            game_state,
            motion,
            emergency,
            commands,
            step_timeout,
            failure: Mutex::new(None),
        })
    }

    pub(crate) async fn recording_checkpoint(&self) -> Result<serde_json::Value> {
        let telemetry = self
            .telemetry
            .as_ref()
            .ok_or_else(|| color_eyre::eyre::eyre!("Recording unavailable"))?;
        let checkpoint = telemetry.recording_checkpoint().await?;
        Ok(serde_json::to_value(checkpoint)?)
    }

    #[cfg(feature = "local")]
    pub(crate) async fn controller_input(
        &self,
        value: types::controller_input::ControllerInput,
        duration: std::time::Duration,
        cancel: tokio_util::sync::CancellationToken,
    ) -> Result<()> {
        let publisher = self
            ._node
            .publisher::<types::controller_input::ControllerInput>("inputs/controller_input")
            .build()
            .await?;
        let deadline = tokio::time::Instant::now() + duration;
        loop {
            publisher.publish(self._node.clock().now(), &value).await?;
            if tokio::time::Instant::now() >= deadline || cancel.is_cancelled() {
                break;
            }
            tokio::select! {_ = tokio::time::sleep(std::time::Duration::from_millis(20)) => {}, _ = cancel.cancelled() => {}}
        }
        publisher
            .publish(
                self._node.clock().now(),
                &types::controller_input::ControllerInput::default(),
            )
            .await?;
        Ok(())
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
        if self.emergency_stopped() {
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
                self.step_timeout,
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

    #[cfg(feature = "local")]
    pub fn led_color(&self) -> Option<booster::LedColor> {
        self.commands.borrow().led
    }

    pub fn away(&self) -> bool {
        self.game.get_latest().map_or(self.default_away, |game| {
            game.global_field_side == types::field_dimensions::GlobalFieldSide::Away
        })
    }

    pub(crate) fn emergency_stopped(&self) -> bool {
        self.emergency.get_latest().is_some()
    }

    pub(crate) fn behavior_stamp(&self) -> Option<Time> {
        self.motion.latest_stamp()
    }

    pub fn active_motion(&self) -> MotionCommand {
        self.motion
            .get_latest()
            .map(|value| value.as_ref().clone())
            .unwrap_or(MotionCommand::Damping)
    }

    pub fn button_event(&self, button: i32, event: booster::ButtonEventType) -> Result<()> {
        self.runtime
            .block_on(self.publish_button_event(button, event))
    }

    pub(crate) async fn publish_button_event(
        &self,
        button: i32,
        event: booster::ButtonEventType,
    ) -> Result<()> {
        crate::buttons::publish(self.context.session(), button, event).await
    }

    #[cfg(all(test, feature = "local"))]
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

    pub(crate) fn sensor_demand(&self) -> crate::robot_io::SensorDemand {
        self.body.sensor_demand()
    }

    pub fn needs_detections(&self) -> bool {
        self.profile.filtering() || self.profile.localization() || self.detection_demand.active()
    }

    pub fn publish_frame(&self, frame: Frame) {
        self.frames.send_replace(Some(frame));
    }
}

#[cfg(feature = "distributed")]
pub(crate) type FrameGeometry = Subscriber<TimeWrapper<types::camera_geometry::CameraGeometry>>;

#[cfg(feature = "distributed")]
impl RobotStack {
    /// Only a network worker needs to synchronize the synthetic frame with
    /// geometry derived asynchronously from the raw serial sample.
    pub(crate) fn frame_geometry(&self) -> Result<Option<FrameGeometry>> {
        if !self.profile.body_state() || !(self.profile.filtering() || self.profile.localization())
        {
            return Ok(None);
        }
        let updates = self.runtime.block_on(
            self._node
                .subscriber("camera_geometry")
                .queue_capacity(std::num::NonZeroUsize::MIN)
                // This subscriber needs only the most recent body timestamp
                // at camera cadence. Production consumers keep their own queues.
                .queue_overflow_reporting(QueueOverflowReporting::Silent)
                .build(),
        )?;
        Ok(Some(updates))
    }

    pub(crate) fn router_connected(&self) -> bool {
        use zenoh::Wait;
        self.context.session().info().routers_zid().wait().count() == 1
    }

    pub(crate) fn localized(&self) -> Option<bool> {
        self.readiness.localized(self.now())
    }

    pub(crate) fn estimate(
        &self,
    ) -> Option<(
        Time,
        linear_algebra::Isometry3<coordinate_systems::Robot, coordinate_systems::Field>,
    )> {
        self.readiness.estimate()
    }

    pub(crate) fn filtered_game(&self) -> Option<Arc<FilteredGameControllerState>> {
        self.game.get_latest()
    }

    pub(crate) fn raw_game(
        &self,
    ) -> Option<Arc<Option<types::game_controller_state::GameControllerState>>> {
        self.game_state.get_latest()
    }

    pub(crate) fn recording_drops(&self) -> (u64, u64) {
        self.telemetry
            .as_ref()
            .map_or((0, 0), |recorder| recorder.drops())
    }

    /// The local UI can pipeline frame publication. A worker must finish the frame
    /// paired with this body before acknowledging a pause or the final step.
    pub(crate) fn publish_and_confirm_frame(
        &self,
        frame: Frame,
        geometry: Option<&FrameGeometry>,
    ) -> Result<u64> {
        let sequence = frame.sequence;
        let mut completed = self.published_frame.clone();
        self.runtime.block_on(async move {
            // The first frame supplies camera_info to the real calculator.
            // Thereafter give the serial bridge and kinematics a chance to
            // finish before field association and VO read their camera caches.
            // A missing estimator output must never require another clock grant.
            if let Some(geometry) = geometry
                && completed.borrow().0 != 0
            {
                let ready = async {
                    while geometry.recv().await?.time < frame.time {}
                    Ok::<_, ros_z::Error>(())
                };
                if let Ok(result) =
                    tokio::time::timeout(std::time::Duration::from_millis(2), ready).await
                {
                    result?;
                }
            }
            self.publish_frame(frame);
            let result = tokio::time::timeout(
                std::time::Duration::from_millis(100),
                completed.wait_for(|(published, _)| *published >= sequence),
            )
            .await??;
            color_eyre::eyre::ensure!(result.0 == sequence, "Camera publication overtook sample");
            Ok(result.1)
        })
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

#[cfg(all(test, feature = "local"))]
fn spawn_network(context: &Arc<Context>, tasks: &mut JoinSet<Result<()>>) {
    for spec in crate::profiles::NETWORK {
        tasks.spawn((spec.run)(context.clone(), None));
    }
}

#[cfg(all(test, feature = "local"))]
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
    let mut config = match router {
        Some(endpoint) => ros_z::config::isolated_client_config(endpoint)
            .map_err(|error| color_eyre::eyre::eyre!("{error}"))?,
        None => ros_z::config::isolated_config(),
    };
    config
        .insert_json5("namespace", &serde_json::to_string(scope)?)
        .map_err(|error| color_eyre::eyre::eyre!("{error}"))?;
    Ok(ContextBuilder::default().with_zenoh_config(config))
}

#[cfg(test)]
pub(crate) fn test_router() -> ContextBuilder {
    ContextBuilder::default().with_zenoh_config(ros_z::config::loopback_router_config())
}
