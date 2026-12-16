use crate::Configuration;
#[cfg(all(test, feature = "local"))]
use crate::robot_id;
pub(crate) use crate::{RobotId, TeamId};
#[cfg(feature = "distributed")]
use crate::{distributed::peer::Peer, parameters::BallParameters};
#[cfg(feature = "local")]
use crate::{
    network::Network,
    robotics::{RobotSettings, Robotics},
};
#[cfg(feature = "local")]
pub(crate) use crate::{robot_namespace, transport_scope};
use bevy::prelude::*;
#[cfg(feature = "local")]
use color_eyre::{
    Result,
    eyre::{ensure, eyre},
};
use ros_z::time::Clock;
use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex},
};
#[cfg(feature = "local")]
use tokio::runtime::Handle;

#[derive(Clone)]
pub(crate) struct Member {
    pub id: RobotId,
    pub endpoint: Endpoint,
    pub entity: Option<Entity>,
    pub pose: Transform,
}

#[derive(Clone)]
pub(crate) enum Endpoint {
    #[cfg(feature = "local")]
    Local {
        io: Robotics,
        _network: Arc<crate::network::Connection>,
    },
    #[cfg(feature = "distributed")]
    Remote(Peer),
}

impl Member {
    /// Used only by the owned Twix and MCP adapters.
    #[cfg(feature = "local")]
    pub fn local(&self) -> &Robotics {
        match &self.endpoint {
            Endpoint::Local { io, .. } => io,
            #[cfg(feature = "distributed")]
            Endpoint::Remote(_) => unreachable!("a local adapter cannot own a network player"),
        }
    }

    pub fn away(&self) -> bool {
        match self.endpoint {
            #[cfg(feature = "local")]
            Endpoint::Local { ref io, .. } => io.away(),
            #[cfg(feature = "distributed")]
            Endpoint::Remote(ref peer) => peer.accepted().away,
        }
    }
    pub fn penalized(&self) -> bool {
        match self.endpoint {
            #[cfg(feature = "local")]
            Endpoint::Local { ref io, .. } => io
                .primary
                .get_latest()
                .is_some_and(|state| *state == types::primary_state::PrimaryState::Penalized),
            #[cfg(feature = "distributed")]
            Endpoint::Remote(ref peer) => peer.accepted().penalized,
        }
    }
    pub fn whistle(&self) -> color_eyre::Result<()> {
        match self.endpoint {
            #[cfg(feature = "local")]
            Endpoint::Local { ref io, .. } => io.whistle(),
            #[cfg(feature = "distributed")]
            Endpoint::Remote(ref peer) => peer.input(simulator_protocol::Input::Whistle)?,
        }
        Ok(())
    }
    pub fn sensor_demand(&self) -> crate::robot_io::SensorDemand {
        match &self.endpoint {
            #[cfg(feature = "local")]
            Endpoint::Local { io, .. } => io.sensor_demand(),
            #[cfg(feature = "distributed")]
            Endpoint::Remote(peer) => peer.accepted().sensors,
        }
    }

    pub fn needs_detections(&self) -> bool {
        match self.endpoint {
            #[cfg(feature = "local")]
            Endpoint::Local { ref io, .. } => io.needs_detections(),
            #[cfg(feature = "distributed")]
            Endpoint::Remote(ref peer) => peer.accepted().needs_detections,
        }
    }
}

#[derive(Resource, Clone)]
pub(crate) struct Team(Arc<Inner>);

struct Inner {
    configuration: Configuration,
    clock: Clock,
    referee: Option<crate::autoref::AutoRef>,
    members: Mutex<BTreeMap<RobotId, Member>>,
    #[cfg(feature = "local")]
    local: Option<Local>,
    #[cfg(feature = "distributed")]
    ball: Mutex<Option<BallParameters>>,
}

#[cfg(feature = "local")]
type ClockSink = Arc<dyn Fn(i64) + Send + Sync>;

#[cfg(feature = "local")]
struct Local {
    cancelled: Arc<std::sync::atomic::AtomicBool>,
    runtime: Handle,
    clock_sink: Mutex<Option<ClockSink>>,
    recording_directory: std::path::PathBuf,
    network: tokio::sync::Mutex<Network>,
    selected: Mutex<RobotId>,
    controller: Mutex<Option<crate::controller::Controller>>,
    _lease: Option<Arc<crate::Lease>>,
}

#[cfg(feature = "distributed")]
impl Team {
    pub(crate) fn distributed(
        configuration: Configuration,
        clock: Clock,
        referee: Option<crate::autoref::AutoRef>,
        ball: BallParameters,
        players: BTreeMap<RobotId, Peer>,
    ) -> Self {
        let field = &configuration
            .field_configuration
            .as_ref()
            .unwrap()
            .dimensions;
        let members = players
            .into_iter()
            .map(|(id, peer)| {
                let pose = on_field_side(spawn_pose(field, id.number - 1), peer.accepted().away);
                (
                    id,
                    Member {
                        id,
                        endpoint: Endpoint::Remote(peer),
                        entity: None,
                        pose,
                    },
                )
            })
            .collect();
        Self(Arc::new(Inner {
            configuration,
            clock,
            referee,
            members: Mutex::new(members),
            ball: Mutex::new(Some(ball)),
            #[cfg(feature = "local")]
            local: None,
        }))
    }

    /// The caller holds the physics lock at a fully acknowledged pause.
    pub(crate) fn replace(&self, id: RobotId, peer: Peer) {
        self.0
            .members
            .lock()
            .unwrap()
            .get_mut(&id)
            .unwrap()
            .endpoint = Endpoint::Remote(peer);
    }

    pub(crate) fn ball_parameters(&self) -> BallParameters {
        self.0
            .ball
            .lock()
            .unwrap()
            .as_ref()
            .expect("distributed ball settings")
            .clone()
    }

    pub(crate) fn set_ball_parameters(&self, ball: BallParameters) {
        *self.0.ball.lock().unwrap() = Some(ball);
    }
}

#[cfg(feature = "local")]
fn check_initial_players(
    results: impl IntoIterator<Item = (RobotId, Result<RobotId>)>,
) -> Result<()> {
    // The first player in roster order can be a sibling that was cancelled
    // after a later player failed. Keep every failure and its robot identity.
    let failures: Vec<_> = results
        .into_iter()
        .filter_map(|(id, result)| result.err().map(|error| format!("{id}: {error:#}")))
        .collect();
    ensure!(
        failures.is_empty(),
        "Robot initialization failed\n{}",
        failures.join("\n")
    );
    Ok(())
}

#[cfg(feature = "local")]
impl Team {
    fn local(&self) -> &Local {
        self.0.local.as_ref().expect("locally owned team")
    }
    #[cfg(test)]
    pub async fn new(runtime: Handle, configuration: Configuration) -> Result<Self> {
        Self::new_cancellable(
            runtime,
            configuration,
            Arc::new(std::sync::atomic::AtomicBool::new(false)),
            None,
        )
        .await
    }
    pub async fn new_cancellable(
        runtime: Handle,
        configuration: Configuration,
        cancelled: Arc<std::sync::atomic::AtomicBool>,
        lease: Option<crate::Lease>,
    ) -> Result<Self> {
        Self::new_with_controller(runtime, configuration, cancelled, lease, true).await
    }
    pub(crate) async fn new_with_controller(
        runtime: Handle,
        configuration: Configuration,
        cancelled: Arc<std::sync::atomic::AtomicBool>,
        lease: Option<crate::Lease>,
        physical_controller: bool,
    ) -> Result<Self> {
        ensure!(
            (1..=5).contains(&configuration.robot_count),
            "Choose one to five robots"
        );
        ensure!(
            configuration.opponent_count <= 5,
            "Choose zero to five opponents"
        );
        let field = configuration
            .field_configuration
            .as_ref()
            .ok_or_else(|| eyre!("Missing field configuration"))?;
        field.validate().map_err(|error| eyre!(error))?;
        let clock = Clock::logical(Clock::wallclock().now());
        let recording_directory = crate::telemetry::session(&configuration, &clock)?;
        let mut referee = if configuration.referee == crate::RefereeMode::Automatic {
            Some(crate::autoref::AutoRef::new(&configuration).await?)
        } else {
            None
        };
        let network = if let Some(referee) = &mut referee {
            let network = Network::automatic(referee.network()).await?;
            referee.connect(network.address()?, clock.clone());
            network
        } else {
            Network::new(3838, 3939).await?
        };
        let team = Self(Arc::new(Inner {
            clock,
            referee,
            members: Mutex::new(BTreeMap::new()),
            configuration: configuration.clone(),
            #[cfg(feature = "distributed")]
            ball: Mutex::new(None),
            local: Some(Local {
                cancelled,
                _lease: lease.map(Arc::new),
                runtime,
                clock_sink: Mutex::new(None),
                recording_directory,
                network: tokio::sync::Mutex::new(network),
                selected: Mutex::new(RobotId::FIRST),
                controller: Mutex::new(None),
            }),
        }));
        // Initial players have fixed, distinct identities and a frozen shared clock.
        // Allocate network endpoints serially, then warm their independent stacks
        // concurrently. Dynamic additions still serialize allocation and startup.
        let mut initial = Vec::new();
        for (side, count) in [
            (TeamId::Hulks, configuration.robot_count),
            (TeamId::Opponents, configuration.opponent_count),
        ] {
            for index in 0..count {
                let connection = Arc::new(team.local().network.lock().await.add_robot(side).await?);
                initial.push((
                    RobotId {
                        team: side,
                        number: index + 1,
                    },
                    on_field_side(spawn_pose(&field.dimensions, index), side.default_away()),
                    connection,
                ));
            }
        }
        std::thread::scope(|scope| -> Result<()> {
            let workers: Vec<_> = initial
                .into_iter()
                .map(|(id, pose, connection)| {
                    let team = &team;
                    let worker = scope.spawn(move || {
                        let result = team
                            .runtime()
                            .block_on(team.add_connected(id, pose, connection));
                        if result.is_err() {
                            team.cancel();
                        }
                        result
                    });
                    (id, worker)
                })
                .collect();
            // Join every initializer before releasing the team or its recorder owners.
            check_initial_players(workers.into_iter().map(|(id, worker)| {
                let result = worker
                    .join()
                    .unwrap_or_else(|_| Err(eyre!("Initializer panicked")));
                (id, result)
            }))
        })?;
        for member in team.0.members.lock().unwrap().values_mut() {
            if member.away() != member.id.team.default_away() {
                member.pose = on_field_side(member.pose, true);
            }
        }
        if physical_controller {
            let controller =
                crate::controller::Controller::new(&configuration, team.members()).await?;
            *team.local().controller.lock().unwrap() = Some(controller);
        }
        Ok(team)
    }
}
impl Team {
    pub fn referee(&self) -> Option<&crate::autoref::AutoRef> {
        self.0.referee.as_ref()
    }
    pub fn poll_controller(&self) -> Option<String> {
        if let Some(error) = self.referee().and_then(|r| r.poll()) {
            return Some(error);
        }
        #[cfg(feature = "local")]
        if let Some(local) = &self.0.local {
            return local
                .controller
                .lock()
                .unwrap()
                .as_mut()
                .and_then(|controller| controller.poll());
        }
        None
    }
    pub fn now(&self) -> ros_z::time::Time {
        self.0.clock.now()
    }
    pub fn advance(&self, period: std::time::Duration) -> color_eyre::Result<()> {
        #[cfg(feature = "local")]
        if let Some(local) = &self.0.local {
            // Serialize dynamic joins with the clock update.
            let members = self.0.members.lock().unwrap();
            let time = self.0.clock.advance(period)?;
            for member in members.values() {
                member.local().synchronize_time(time)?;
            }
            drop(members);
            if let Some(sink) = local.clock_sink.lock().unwrap().as_ref() {
                sink(time.as_nanos());
            }
            return Ok(());
        }
        // Network players have already acknowledged the exact target time.
        self.0.clock.advance(period)?;
        Ok(())
    }
    #[cfg(feature = "local")]
    pub(crate) fn set_clock_sink(&self, sink: ClockSink) {
        sink(self.now().as_nanos());
        *self.local().clock_sink.lock().unwrap() = Some(sink);
    }
    #[cfg(feature = "local")]
    pub fn cancel(&self) {
        self.local()
            .cancelled
            .store(true, std::sync::atomic::Ordering::Release);
    }
    #[cfg(feature = "local")]
    pub fn runtime(&self) -> &Handle {
        &self.local().runtime
    }
    pub fn configuration(&self) -> &Configuration {
        &self.0.configuration
    }
    pub fn members(&self) -> Vec<Member> {
        self.0.members.lock().unwrap().values().cloned().collect()
    }
    #[cfg(feature = "local")]
    pub fn selected(&self) -> Option<Member> {
        self.0
            .members
            .lock()
            .unwrap()
            .get(&*self.local().selected.lock().unwrap())
            .cloned()
    }
    #[cfg(feature = "local")]
    pub fn select(&self, id: Option<RobotId>) {
        if let Some(controller) = self.local().controller.lock().unwrap().as_ref() {
            controller.select(id);
        }
        if let Some(id) = id.filter(|id| self.0.members.lock().unwrap().contains_key(id)) {
            *self.local().selected.lock().unwrap() = id;
        }
    }
    pub fn away(&self, side: TeamId) -> bool {
        let members = self.members();
        members
            .iter()
            .find(|member| member.id.team == side)
            .map(|member| member.away())
            .or_else(|| members.first().map(|member| !member.away()))
            .unwrap_or(side.default_away())
    }
    pub fn bind(&self, id: RobotId, entity: Entity) {
        self.0.members.lock().unwrap().get_mut(&id).unwrap().entity = Some(entity);
    }
    #[cfg(feature = "local")]
    pub async fn add(&self, side: TeamId, pose: Transform) -> Result<RobotId> {
        ensure!(
            !self
                .local()
                .cancelled
                .load(std::sync::atomic::Ordering::Acquire),
            "Simulator stopped"
        );
        // Serializes allocation and startup, including dynamic additions.
        let mut network = self.local().network.lock().await;
        let number = (1..=5)
            .find(|number| {
                !self.0.members.lock().unwrap().contains_key(&RobotId {
                    team: side,
                    number: *number,
                })
            })
            .ok_or_else(|| eyre!("All five player numbers are in use"))?;
        let id = RobotId { team: side, number };
        let connection = Arc::new(network.add_robot(side).await?);
        self.add_connected(id, pose, connection).await
    }
    #[cfg(feature = "local")]
    async fn add_connected(
        &self,
        id: RobotId,
        pose: Transform,
        connection: Arc<crate::network::Connection>,
    ) -> Result<RobotId> {
        let player = [
            hsl_network_messages::PlayerNumber::One,
            hsl_network_messages::PlayerNumber::Two,
            hsl_network_messages::PlayerNumber::Three,
            hsl_network_messages::PlayerNumber::Four,
            hsl_network_messages::PlayerNumber::Five,
        ][usize::from(id.number - 1)];
        let mut configuration = self.0.configuration.clone();
        configuration.namespace = robot_namespace(id);
        let io = Robotics::new_robot(
            configuration,
            RobotSettings {
                step_timeout: None,
                #[cfg(feature = "distributed")]
                shared_ball: None,
                lease: self.local()._lease.clone(),
                recording_directory: crate::telemetry::robot_directory(
                    &self.local().recording_directory,
                    &robot_namespace(id),
                ),
                player,
                default_away: id.team.default_away(),
                scope: transport_scope(id),
                clock: Clock::logical(self.now() - crate::simulation::STARTUP_WARMUP),
                ports: connection.ports,
            },
        )
        .await?;
        crate::simulation::bootstrap(&io, &self.0.clock, &self.local().cancelled)?;
        let member = Member {
            id,
            endpoint: Endpoint::Local {
                io,
                _network: connection,
            },
            entity: None,
            pose,
        };
        if let Some(controller) = self.local().controller.lock().unwrap().as_ref() {
            controller.add(member.clone());
        }
        let mut members = self.0.members.lock().unwrap();
        member.local().synchronize_time(self.now())?;
        members.insert(id, member);
        Ok(id)
    }
}
pub(crate) fn spawn_pose(field: &types::field_dimensions::FieldDimensions, index: u8) -> Transform {
    let side = if index.is_multiple_of(2) { 1.0 } else { -1.0 };
    Transform::from_xyz(
        -field.length / 2.0 + 0.5 + f32::from(index / 2) * 0.9,
        0.0,
        side * field.width / 2.0,
    )
    .with_rotation(Quat::from_rotation_y(side * std::f32::consts::FRAC_PI_2))
}
pub(crate) fn on_field_side(mut pose: Transform, away: bool) -> Transform {
    if away {
        pose.translation.x = -pose.translation.x;
        pose.translation.z = -pose.translation.z;
        pose.rotation = Quat::from_rotation_y(std::f32::consts::PI) * pose.rotation;
    }
    pose
}
pub(crate) fn vacant_spawn(
    field: &types::field_dimensions::FieldDimensions,
    occupied: &[Transform],
    away: bool,
) -> Option<Transform> {
    for side in 0..2 {
        for slot in 0..((field.length / 2.0 - 0.5) / 0.9).ceil() as u8 {
            let pose = on_field_side(spawn_pose(field, slot * 2 + side), away);
            if occupied.iter().all(|other| {
                let delta = pose.translation - other.translation;
                Vec2::new(delta.x, delta.z).length() >= 0.8
            }) {
                return Some(pose);
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(feature = "local")]
    #[test]
    fn cancelled_teammate_does_not_hide_the_failed_player() {
        let opponent = RobotId {
            team: TeamId::Opponents,
            number: 2,
        };
        let error = check_initial_players([
            (RobotId::FIRST, Err(eyre!("Robot startup cancelled"))),
            (opponent, Err(eyre!("Emergency stop during robot warm-up"))),
        ])
        .unwrap_err();
        let message = error.to_string();
        assert!(
            message.contains("hulks/1: Robot startup cancelled"),
            "{message}"
        );
        assert!(message.contains("opponents/2"), "{message}");
        assert!(
            message.contains("Emergency stop during robot warm-up"),
            "{message}"
        );
    }

    #[test]
    fn initial_and_dynamic_slots_stay_in_own_half_and_avoid_occupied_positions() {
        let field = crate::FieldConfiguration::load(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../etc/parameters")
                .as_path(),
            "hsl_small",
        )
        .unwrap()
        .dimensions;
        let occupied: Vec<_> = (0..5).map(|i| spawn_pose(&field, i)).collect();
        assert_eq!(occupied.iter().filter(|p| p.translation.z > 0.0).count(), 3);
        assert!(occupied.iter().all(|p| p.translation.x < 0.0));
        let next = vacant_spawn(&field, &occupied, false).unwrap();
        assert!(next.translation.x < 0.0);
        assert!(
            occupied
                .iter()
                .all(|p| p.translation.distance(next.translation) >= 0.8)
        );
        assert!(vacant_spawn(&field, &[], true).unwrap().translation.x > 0.0);
    }
}

#[cfg(all(test, feature = "local"))]
mod runtime_tests {
    use super::*;
    use crate::{
        bevy_mujoco::{MjcfObject, MujocoWorldPlugin, SharedPhysics, SimulationMode},
        simulation::PhysicsWorker,
    };
    use ros_z::prelude::*;
    use std::{
        thread,
        time::{Duration, Instant},
    };
    fn bind_scene(app: &mut App, team: &Team) {
        for member in team.members() {
            if member.entity.is_some() {
                continue;
            }
            let entity = app
                .world_mut()
                .spawn((
                    MjcfObject::new(
                        concat!(env!("CARGO_MANIFEST_DIR"), "/assets/k1_robot.xml"),
                        "Trunk",
                    )
                    .with_free_joint("world_joint")
                    .grounded(),
                    member.pose,
                ))
                .id();
            team.bind(member.id, entity);
        }
        app.update();
    }
    fn wait(worker: &mut PhysicsWorker, mut predicate: impl FnMut() -> bool) {
        let deadline = Instant::now() + Duration::from_secs(20);
        loop {
            assert!(worker.poll().is_none(), "physics worker failed");
            if predicate() {
                break;
            }
            assert!(Instant::now() < deadline, "condition timed out");
            thread::sleep(Duration::from_millis(10));
        }
    }
    fn validate_team_channels(runtime: &tokio::runtime::Runtime, members: &[Member]) {
        use hsl_network_messages::{HulkMessage, PlayerNumber, StateMessage};
        use types::{
            messages::{IncomingMessage, OutgoingMessage},
            time_wrapper::TimeWrapper,
        };
        runtime.block_on(async {
            let mut readers = tokio::task::JoinSet::new();
            let mut publishers = Vec::new();
            for member in members {
                let node = member.local().node();
                let subscriber = node
                    .subscriber::<TimeWrapper<IncomingMessage>>("filtered_message")
                    .build()
                    .await
                    .unwrap();
                let id = member.id;
                readers.spawn(async move {
                    let deadline = tokio::time::Instant::now() + Duration::from_secs(1);
                    let mut received = 0;
                    while let Ok(Ok(message)) =
                        tokio::time::timeout_at(deadline, subscriber.recv()).await
                    {
                        if let IncomingMessage::Hsl(HulkMessage::State(state)) = message.inner
                            && state.head_yaw.abs() == 1.234
                        {
                            assert_ne!(
                                id.number, 1,
                                "production filter must discard its own player number"
                            );
                            assert_eq!(
                                state.head_yaw > 0.0,
                                id.team == TeamId::Hulks,
                                "cross-team message at {id}"
                            );
                            received += 1;
                        }
                    }
                    if id.number != 1 {
                        assert!(received > 0, "{id} missed teammate messages");
                    }
                });
                if id.number == 1 {
                    publishers.push((
                        id.team,
                        node.publisher::<OutgoingMessage>("outputs/message")
                            .build()
                            .await
                            .unwrap(),
                    ));
                }
            }
            for _ in 0..10 {
                for (side, publisher) in &publishers {
                    publisher
                        .publish(
                            ros_z::time::Clock::wallclock().now(),
                            &OutgoingMessage::Hsl(HulkMessage::State(StateMessage {
                                player_number: PlayerNumber::One,
                                head_yaw: if *side == TeamId::Hulks {
                                    1.234
                                } else {
                                    -1.234
                                },
                                pose: linear_algebra::Pose2::zero(),
                                ball_position: None,
                            })),
                        )
                        .await
                        .unwrap();
                }
                tokio::time::sleep(Duration::from_millis(50)).await;
            }
            while let Some(result) = readers.join_next().await {
                result.unwrap();
            }
        });
    }
    fn validate_game_controller(
        runtime: &tokio::runtime::Runtime,
        team: &Team,
        physics: &SharedPhysics,
        worker: &mut PhysicsWorker,
        exchange: &std::path::Path,
    ) {
        use types::filtered_game_state::FilteredGameState;
        let members = team.members();
        let observations = runtime.block_on(async {
            let mut observations = Vec::new();
            for member in &members {
                let node = member.local().node();
                let filtered = node.subscriber::<types::filtered_game_controller_state::FilteredGameControllerState>("filtered_game_controller_state").cache(1).build().await.unwrap();
                let raw = node.subscriber::<Option<types::game_controller_state::GameControllerState>>("game_controller_state").cache(1).build().await.unwrap();
                observations.push((filtered,raw));
            }
            observations
        });
        physics.lock().mode = SimulationMode::Running;
        let selfplay = members
            .iter()
            .any(|member| member.id.team == TeamId::Opponents);
        let mut stages = vec![
            ("ready", None),
            ("penalized", Some(TeamId::Hulks)),
            ("unpenalized", None),
        ];
        if selfplay {
            stages.extend([
                ("opponent_penalized", Some(TeamId::Opponents)),
                ("opponent_unpenalized", None),
            ]);
        }
        for (stage, penalized) in stages {
            wait(worker, || {
                observations
                    .iter()
                    .zip(&members)
                    .all(|((state, _), member)| {
                        state.get_latest().is_some_and(|state| {
                            state.game_state == FilteredGameState::Ready
                                && state.penalties[hsl_network_messages::PlayerNumber::Three]
                                    .is_some()
                                    == (penalized == Some(member.id.team))
                        })
                    })
            });
            if let Some(side) = penalized {
                wait(worker, || {
                    members.iter().all(|member| {
                        member.local().primary.get_latest().is_some_and(|state| {
                            (*state == types::primary_state::PrimaryState::Penalized)
                                == (member.id.team == side && member.id.number == 3)
                        })
                    })
                });
            }
            for (member, (_, raw)) in members.iter().zip(&observations) {
                let state = raw.get_latest().unwrap();
                let state = state.as_ref().as_ref().unwrap();
                assert_eq!(
                    state.global_field_side == types::field_dimensions::GlobalFieldSide::Away,
                    member.id.team == TeamId::Opponents
                );
                assert_eq!(
                    state.kicking_team,
                    Some(if member.id.team == TeamId::Hulks {
                        hsl_network_messages::Team::Hulks
                    } else {
                        hsl_network_messages::Team::Opponent
                    })
                );
            }
            std::fs::write(exchange.join(stage), "observed by all robots").unwrap();
        }
        wait(worker, || {
            observations.iter().all(|(state, _)| {
                state
                    .get_latest()
                    .is_some_and(|state| state.game_state == FilteredGameState::Set)
            })
        });
        for member in &members {
            member.local().whistle();
        }
        wait(worker, || {
            observations.iter().all(|(state, _)| {
                state.get_latest().is_some_and(|state| {
                    matches!(state.game_state, FilteredGameState::Playing { .. })
                })
            })
        });
        std::fs::write(exchange.join("whistle_in_set"), "observed").unwrap();
        wait(worker, || {
            observations.iter().all(|(_, state)| {
                state.get_latest().is_some_and(|state| {
                    state.as_ref().as_ref().is_some_and(|state| {
                        state.game_state == hsl_network_messages::GameState::Playing
                    })
                })
            })
        });
        wait(worker, || {
            TeamId::ALL
                .into_iter()
                .filter(|side| *side == TeamId::Hulks || selfplay)
                .all(|side| {
                    members
                        .iter()
                        .filter(|member| member.id.team == side)
                        .any(|member| {
                            matches!(
                                member.local().active_motion(),
                                types::motion_command::MotionCommand::Walk { .. }
                                    | types::motion_command::MotionCommand::WalkWithVelocity { .. }
                            )
                        })
                })
        });
        physics.lock().mode = SimulationMode::Paused;
        thread::sleep(Duration::from_millis(50));
        let frozen = team.now();
        let remaining = observations[0]
            .1
            .get_latest()
            .unwrap()
            .as_ref()
            .as_ref()
            .unwrap()
            .remaining_time_in_half;
        wait(worker, || {
            observations.iter().all(|(_, state)| {
                state.get_latest().is_some_and(|state| {
                    state.as_ref().as_ref().is_some_and(|state| {
                        remaining.saturating_sub(state.remaining_time_in_half)
                            >= Duration::from_secs(2)
                    })
                })
            })
        });
        assert_eq!(team.now(), frozen);
        std::fs::write(exchange.join("paused_clock"), "observed").unwrap();
        wait(worker, || exchange.join("returns_paused").exists());
        physics.lock().mode = SimulationMode::Running;
        wait(worker, || exchange.join("returns_resumed").exists());
    }

    #[test]
    #[ignore = "requires motion models, ONNX Runtime and GameController ports"]
    fn five_players_dynamic_spawn_namespaces_and_shared_time() {
        let _ = tracing_subscriber::fmt().with_env_filter("motion=warn,hardware_interface=warn,motion_inference=warn,primary_state_filter=warn").try_init();
        let runtime = tokio::runtime::Runtime::new().unwrap();
        let router = runtime
            .block_on(crate::robotics::test_router().build())
            .unwrap();
        let endpoint =
            runtime.block_on(async { router.session().info().locators().await[0].to_string() });
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let parameter_root = root.join("../../etc/parameters");
        let profile = std::env::var("SIMULATOR_TEST_PROFILE")
            .ok()
            .map(|name| serde_json::from_value(serde_json::Value::String(name)).unwrap())
            .unwrap_or(crate::Profile::MotionBehavior);
        let configuration = Configuration {
            referee: crate::RefereeMode::External,
            competition: crate::Competition::default(),
            field_configuration: Some(
                crate::FieldConfiguration::load(&parameter_root, "incheon_small").unwrap(),
            ),
            parameter_root,
            model_directory: root.join("../../etc/neural_networks"),
            router: Some(endpoint),
            namespace: robot_namespace(RobotId::FIRST),
            location: Some("incheon_small".into()),
            opponent_count: std::env::var("SIMULATOR_TEST_OPPONENTS")
                .ok()
                .map(|n| n.parse().unwrap())
                .unwrap_or(0),
            robot_count: std::env::var("SIMULATOR_TEST_ROBOTS")
                .ok()
                .map(|n| n.parse().unwrap())
                .unwrap_or(2),
            profile,
            mcap_enabled: std::env::var("SIMULATOR_TEST_MCAP_ENABLED")
                .ok()
                .map(|enabled| enabled.parse::<bool>().unwrap()),
        };
        let mcap_enabled = configuration.mcap_enabled;
        let team = runtime
            .block_on(Team::new(runtime.handle().clone(), configuration))
            .unwrap();
        for member in team.members() {
            let control = member.local().actuator_control();
            assert_eq!(
                control.mode,
                booster::RobotMode::Custom,
                "{} reached Initial without completing the SDK Prepare phase",
                member.id
            );
            let command = control
                .command
                .expect("startup must deliver a joint command");
            assert!(
                command.motor_commands[10..]
                    .iter()
                    .all(|motor| motor.kp > 0.0),
                "{} has no active leg support at startup",
                member.id
            );
        }
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, MujocoWorldPlugin));
        if std::env::var_os("HSL_EXCHANGE").is_some() {
            let member = &team.members()[0];
            let parameters = member.local().parameters.snapshot().typed().ball.clone();
            let radius = f64::from(member.local().field_dimensions.ball_radius);
            app.world_mut().spawn((
                MjcfObject::from_factory(
                    move || crate::scene::ball::ball_spec(radius, &parameters),
                    "ball",
                )
                .with_free_joint("ball_free_joint")
                .grounded(),
                Transform::from_xyz(0.0, 0.0, 0.0),
                crate::scene::ball::Ball,
            ));
        }
        bind_scene(&mut app, &team);
        let physics = app.world().resource::<SharedPhysics>().clone();
        physics.lock().mode = SimulationMode::Paused;
        let mut worker = PhysicsWorker::start_team(physics.clone(), team.clone());
        wait(&mut worker, || {
            team.members().iter().all(|member| member.entity.is_some())
        });
        let first = team.members()[0].entity.unwrap();
        thread::sleep(Duration::from_millis(100));
        let initial_pose = physics.lock().object_pose(first).unwrap();
        let time = team.now();
        let add_while_running = std::env::var_os("SIMULATOR_TEST_ADD_RUNNING").is_some();
        if add_while_running {
            physics.lock().mode = SimulationMode::Running;
        }
        let selfplay = team.configuration().opponent_count > 0;
        for side in TeamId::ALL {
            if side == TeamId::Opponents && !selfplay {
                continue;
            }
            let count = team
                .members()
                .iter()
                .filter(|member| member.id.team == side)
                .count() as u8;
            for number in count + 1..=5 {
                let occupied = {
                    let world = physics.lock();
                    world
                        .robots
                        .iter()
                        .filter_map(|id| world.object_pose(*id))
                        .collect::<Vec<_>>()
                };
                let pose = vacant_spawn(
                    &team.members()[0].local().field_dimensions,
                    &occupied,
                    team.away(side),
                )
                .unwrap();
                assert_eq!(
                    runtime.block_on(team.add(side, pose)).unwrap().number,
                    number
                );
                bind_scene(&mut app, &team);
                thread::sleep(Duration::from_millis(100));
                wait(&mut worker, || {
                    team.members().iter().all(|member| member.entity.is_some())
                });
                if !add_while_running {
                    assert_eq!(
                        team.now(),
                        time,
                        "Adding a robot must not advance a paused simulation"
                    );
                    assert!(
                        physics
                            .lock()
                            .object_pose(first)
                            .unwrap()
                            .translation
                            .distance(initial_pose.translation)
                            < 1e-6
                    );
                }
            }
            assert!(
                runtime
                    .block_on(team.add(side, Transform::default()))
                    .is_err()
            );
        }
        let members = team.members();
        let recording_directories: Vec<_> = members
            .iter()
            .map(|member| {
                if let Some(enabled) = mcap_enabled {
                    assert_eq!(member.local().mcap_enabled(), enabled, "{}", member.id);
                }
                member.local().recording_status().unwrap().0.to_owned()
            })
            .collect();
        let ids = runtime.block_on(async {
            let mut ids = Vec::new();
            for member in &members {
                let node = member.local().node();
                let player = node
                    .subscriber::<hsl_network_messages::PlayerNumber>("player_number")
                    .qos(QosProfile {
                        durability: ros_z::qos::QosDurability::TransientLocal,
                        ..Default::default()
                    })
                    .build()
                    .await
                    .unwrap();
                let player = tokio::time::timeout(Duration::from_secs(3), player.recv())
                    .await
                    .unwrap()
                    .unwrap();
                ids.push(player.to_string());
            }
            ids
        });
        let expected: Vec<_> = (0..if selfplay { 2 } else { 1 })
            .flat_map(|_| (1..=5).map(|number| number.to_string()))
            .collect();
        assert_eq!(ids, expected);
        for member in &members {
            assert_eq!(robot_id(&robot_namespace(member.id)), Some(member.id));
            assert_eq!(member.pose.translation.x > 0.0, member.away());
        }
        validate_team_channels(&runtime, &members);
        if let Ok(exchange) = std::env::var("HSL_EXCHANGE") {
            validate_game_controller(
                &runtime,
                &team,
                &physics,
                &mut worker,
                std::path::Path::new(&exchange),
            );
        } else {
            for member in &members {
                assert_eq!(member.local().now(), team.now());
                assert_eq!(
                    *member.local().primary.get_latest().unwrap(),
                    types::primary_state::PrimaryState::Initial,
                    "player {}: {}",
                    member.id,
                    member.local().status()
                );
                assert_eq!(member.local().field_dimensions.length, 8.95);
            }
            if profile.localization() {
                let estimates = runtime.block_on(async {
                    let mut caches = Vec::new();
                    for member in &members {
                        caches.push((
                            member
                                .local()
                                .node()
                                .subscriber::<types::localization::LocalizationEstimate>(
                                    "localization/estimate",
                                )
                                .cache(1)
                                .build()
                                .await
                                .unwrap(),
                            member
                                .local()
                                .node()
                                .subscriber::<linear_algebra::Isometry2<
                                    coordinate_systems::Ground,
                                    coordinate_systems::Field,
                                >>("ground_truth/ground_to_field")
                                .cache(1)
                                .build()
                                .await
                                .unwrap(),
                        ));
                    }
                    caches
                });
                physics.lock().mode = SimulationMode::Running;
                wait(&mut worker, || {
                    estimates.iter().all(|(estimate, truth)| {
                        estimate
                            .get_latest()
                            .is_some_and(|estimate| estimate.robot_to_field.is_some())
                            && truth.get_latest().is_some()
                    })
                });
                for (index, (estimate, truth)) in estimates.iter().enumerate() {
                    let estimate = estimate.get_latest().unwrap();
                    let actual = estimate
                        .robot_to_field
                        .unwrap()
                        .pose
                        .inner
                        .cast::<f32>()
                        .translation
                        .vector;
                    let truth = truth.get_latest().unwrap();
                    let expected = truth.inner.translation.vector;
                    assert!(
                        (actual.x - expected.x).hypot(actual.y - expected.y) < 0.3,
                        "Player {} localization: {actual:?} vs {expected:?}",
                        index + 1
                    );
                }
            }
            eprintln!(
                "{} {profile:?} players ready; running additions: {add_while_running}",
                members.len()
            );
            let standing_since = team.now();
            physics.lock().mode = SimulationMode::Running;
            wait(&mut worker, || {
                let world = physics.lock();
                for member in &members {
                    let pose = world.object_pose(member.entity.unwrap()).unwrap();
                    assert!(
                        pose.translation.y > 0.4 && (pose.rotation * Vec3::Y).dot(Vec3::Y) > 0.5,
                        "{} fell immediately after startup: {pose:?}",
                        member.id
                    );
                }
                team.now().duration_since(standing_since) >= Duration::from_secs(2)
            });
            members[0]
                .local()
                .button_event(0, booster::ButtonEventType::PressDown)
                .unwrap();
            members[0]
                .local()
                .button_event(0, booster::ButtonEventType::PressUp)
                .unwrap();
            physics.lock().mode = SimulationMode::Running;
            wait(&mut worker, || {
                members[0]
                    .local()
                    .primary
                    .get_latest()
                    .is_some_and(|state| *state == types::primary_state::PrimaryState::Damping)
                    && team.now().duration_since(time) >= Duration::from_secs(1)
            });
            assert_eq!(
                *members[0].local().primary.get_latest().unwrap(),
                types::primary_state::PrimaryState::Damping
            );
            for member in &members[1..] {
                assert_eq!(
                    *member.local().primary.get_latest().unwrap(),
                    types::primary_state::PrimaryState::Initial,
                    "player {}: {}",
                    member.id,
                    member.local().status()
                );
            }
        }
        physics.lock().mode = SimulationMode::Paused;
        thread::sleep(Duration::from_millis(50));
        let paused = team.now();
        thread::sleep(Duration::from_millis(150));
        assert_eq!(team.now(), paused);
        for member in &members {
            assert_eq!(member.local().now(), paused);
        }
        drop(worker);
        drop(members);
        drop(team);
        drop(app);
        let errors = crate::finish_recordings();
        assert!(errors.is_empty(), "{errors:?}");
        for directory in recording_directories {
            assert!(
                std::fs::metadata(directory.join("logs.jsonl"))
                    .unwrap()
                    .len()
                    > 0
            );
            if let Some(enabled) = mcap_enabled {
                assert_eq!(directory.join("recording.mcap").exists(), enabled);
                let finished: serde_json::Value = serde_json::from_slice(
                    &std::fs::read(directory.join("finished.json")).unwrap(),
                )
                .unwrap();
                assert_eq!(finished["mcap_enabled"], enabled);
            }
        }
        router.shutdown().unwrap();
        std::net::UdpSocket::bind("0.0.0.0:3838").unwrap();
    }
}
