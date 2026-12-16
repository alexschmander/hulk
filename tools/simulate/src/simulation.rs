//! Physics and sensor publication run independently of Twix's repaint rate and active tab.
#[cfg(feature = "distributed")]
use crate::distributed::barrier::{Barrier, Progress};
use crate::{
    bevy_mujoco::{SharedPhysics, SimulationMode},
    robot_io::{GroundContacts, RobotBinding},
    team::Endpoint,
};
#[cfg(feature = "local")]
use crate::{
    robotics::Robotics,
    scene::{robot, visual::ObjectVisualAssets},
};
use bevy::prelude::*;
use rayon::prelude::*;
use std::{
    f32::consts::FRAC_PI_2,
    sync::{
        Arc,
        atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering},
    },
    thread,
    time::{Duration, Instant},
};
use types::field_dimensions::FieldDimensions;

#[cfg(feature = "local")]
#[derive(Component)]
pub struct ControlledRobot;

#[cfg(feature = "local")]
pub struct MotionSimulationPlugin;
#[cfg(feature = "local")]
impl Plugin for MotionSimulationPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(PreUpdate, (spawn_robot, spawn_match_ball));
    }
}
#[cfg(feature = "local")]
fn spawn_match_ball(
    mut commands: Commands,
    assets: Res<ObjectVisualAssets>,
    team: Res<crate::team::Team>,
    mut done: Local<bool>,
) {
    if !*done && team.referee().is_some() {
        crate::scene::ball::spawn(&mut commands, &assets.ball, Transform::default());
    }
    *done = true;
}
fn initial_pose(field: &FieldDimensions) -> Transform {
    // Localization's prior is (-length/2, -width/2, yaw +90°) in field coordinates.
    // Bevy uses (field x, height, -field y); physics sets the standing height.
    Transform::from_xyz(-field.length / 2.0, 0.0, field.width / 2.0)
        .with_rotation(Quat::from_rotation_y(FRAC_PI_2))
}

#[cfg(feature = "local")]
fn spawn_robot(
    mut commands: Commands,
    assets: Res<ObjectVisualAssets>,
    team: Res<crate::team::Team>,
) {
    for member in team.members() {
        if member.entity.is_some() {
            continue;
        }
        let robot = robot::spawn(&mut commands, &assets.robot, member.pose);
        commands.entity(robot).insert(ControlledRobot);
        team.bind(member.id, robot);
    }
}

#[cfg(feature = "local")]
pub(crate) use crate::worker::STARTUP_WARMUP;

/// Capture once on the physics host. No private startup clock can advance
/// the authoritative world, including when a player is being replaced.
pub(crate) fn held_pose(
    field: &FieldDimensions,
    away: bool,
) -> color_eyre::Result<crate::robot_io::Observation> {
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, crate::bevy_mujoco::MujocoWorldPlugin));
    let entity = app
        .world_mut()
        .spawn((crate::scene::robot_body(), Transform::default()))
        .id();
    app.update();
    let physics = app.world().resource::<SharedPhysics>();
    let mut world = physics.lock();
    let binding = RobotBinding::new(world.data(), &format!("object_{}_", entity.to_bits()))?;
    binding.reset_joints(world.data_mut());
    world
        .ground_object(
            entity,
            crate::team::on_field_side(initial_pose(field), away),
        )
        .map_err(|error| color_eyre::eyre::eyre!(error))?;
    let mut sample = binding.observe(world.data());
    sample.stationary();
    Ok(sample)
}

#[cfg(feature = "local")]
pub(crate) fn bootstrap(
    io: &Robotics,
    clock: &ros_z::time::Clock,
    cancelled: &AtomicBool,
) -> color_eyre::Result<()> {
    thread::scope(|scope| {
        scope
            .spawn(|| {
                let observation = held_pose(&io.field_dimensions, io.away())?;
                crate::worker::bootstrap(io, clock, &observation, cancelled)
            })
            .join()
            .map_err(|_| color_eyre::eyre::eyre!("Robot initialization panicked"))?
    })
}

/// Playback changes wall pacing, never the physics timestep or robotics time per step.
#[derive(Clone, Copy, Default, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum Speed {
    Quarter,
    Half,
    #[default]
    Normal,
    Double,
    Quadruple,
    Octuple,
    Sixteenfold,
}
impl Speed {
    pub const ALL: [Self; 7] = [
        Self::Quarter,
        Self::Half,
        Self::Normal,
        Self::Double,
        Self::Quadruple,
        Self::Octuple,
        Self::Sixteenfold,
    ];
    pub fn factor(self) -> f64 {
        match self {
            Self::Quarter => 0.25,
            Self::Half => 0.5,
            Self::Normal => 1.0,
            Self::Double => 2.0,
            Self::Quadruple => 4.0,
            Self::Octuple => 8.0,
            Self::Sixteenfold => 16.0,
        }
    }
    pub(crate) fn from_factor(factor: f64) -> color_eyre::Result<Self> {
        Self::ALL
            .into_iter()
            .find(|speed| speed.factor() == factor)
            .ok_or_else(|| color_eyre::eyre::eyre!("Invalid playback speed {factor}"))
    }
}
struct Playback {
    speed: AtomicU8,
    actual: AtomicU32,
}
impl Default for Playback {
    fn default() -> Self {
        Self {
            speed: AtomicU8::new(Speed::Normal as u8),
            actual: AtomicU32::new(0),
        }
    }
}
impl Playback {
    fn speed(&self) -> Speed {
        Speed::ALL[self.speed.load(Ordering::Relaxed) as usize]
    }
}
struct Pacing {
    measured_at: Instant,
    simulated: Duration,
}
impl Pacing {
    fn new() -> Self {
        Self {
            measured_at: Instant::now(),
            simulated: Duration::ZERO,
        }
    }
    fn finish(&mut self, started: Instant, step: Duration, advanced: bool, playback: &Playback) {
        if advanced {
            self.simulated += step;
        }
        let elapsed = self.measured_at.elapsed();
        if elapsed >= Duration::from_millis(500) {
            let actual = self.simulated.as_secs_f32() / elapsed.as_secs_f32();
            playback.actual.store(actual.to_bits(), Ordering::Relaxed);
            self.measured_at = Instant::now();
            self.simulated = Duration::ZERO;
        }
        let budget = if advanced {
            step.div_f64(playback.speed().factor())
        } else {
            step
        };
        // Rebase each step on wall time: never catch up a pause, rebuild, or overloaded frame.
        thread::sleep(budget.saturating_sub(started.elapsed()));
    }
}

#[cfg(feature = "local")]
mod publication;
#[cfg(feature = "local")]
mod timing;
#[cfg(feature = "local")]
use publication::{ObservationPublisher, ObservationWorkers};

struct State {
    binding: RobotBinding,
    controller: crate::simulated_sdk::Controller,
    command_sequence: u64,
    #[cfg(feature = "local")]
    publisher: Option<ObservationPublisher>,
    #[cfg(feature = "distributed")]
    instance: Option<uuid::Uuid>,
}

impl State {
    fn apply(
        &mut self,
        endpoint: &Endpoint,
        data: &mut crate::robot_io::Data,
        _stopped: &AtomicBool,
    ) -> Result<(), String> {
        match *endpoint {
            #[cfg(feature = "local")]
            Endpoint::Local { ref io, .. } => {
                io.finish_actuator_cycle(self.command_sequence, _stopped)?;
                let control = io.actuator_control_ref();
                self.controller.apply(&self.binding, data, &control);
                self.command_sequence = control.command_sequence();
            }
            #[cfg(feature = "distributed")]
            Endpoint::Remote(ref peer) => {
                if self.instance != Some(peer.instance()) {
                    self.controller = Default::default();
                    self.command_sequence = 0;
                    self.instance = Some(peer.instance());
                }
                // Acknowledgements are validated before the barrier is released.
                // Independently guard against double consumption at the actuator.
                let accepted = peer.accepted();
                if !accepted.control.actuator_cycle_ready(self.command_sequence) {
                    return Err(format!(
                        "{} reused a Custom joint packet at tick {}",
                        peer.id(),
                        accepted.tick
                    ));
                }
                self.controller
                    .apply(&self.binding, data, &accepted.control);
                self.command_sequence = accepted.control.command_sequence();
            }
        }
        Ok(())
    }
}

#[cfg(feature = "local")]
fn finish_publications(
    states: &mut std::collections::BTreeMap<crate::RobotId, State>,
) -> Result<(), String> {
    for state in states.values_mut() {
        if let Some(publisher) = &mut state.publisher {
            publisher.finish()?;
        }
    }
    Ok(())
}

pub struct PhysicsWorker {
    #[cfg(feature = "distributed")]
    pub(crate) progress: Arc<Progress>,
    playback: Arc<Playback>,
    stop: Arc<AtomicBool>,
    failure: Option<String>,
    ready: Arc<AtomicBool>,
    thread: Option<thread::JoinHandle<Result<(), String>>>,
}

// MuJoCo counts additional workers. The physics thread also solves islands.
fn mujoco_workers() -> Result<i32, String> {
    const KEY: &str = "HULK_SIMULATOR_MUJOCO_THREADS";
    let Some(value) = std::env::var_os(KEY) else {
        return Ok(0);
    };
    let threads = value
        .to_str()
        .and_then(|v| v.parse::<std::num::NonZeroUsize>().ok())
        .ok_or_else(|| format!("{KEY} must be a positive integer including the physics thread"))?;
    let available = thread::available_parallelism().map_or(1, usize::from);
    Ok((threads.get().min(available) - 1) as i32)
}

impl PhysicsWorker {
    pub(crate) fn start_team(physics: SharedPhysics, team: crate::team::Team) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let stopped = stop.clone();
        let ready = Arc::new(AtomicBool::new(false));
        let initialized = ready.clone();
        let playback = Arc::new(Playback::default());
        let pacing_settings = playback.clone();
        #[cfg(feature = "distributed")]
        let progress = Arc::new(Progress::default());
        #[cfg(feature = "distributed")]
        let measurements = progress.clone();
        let run = move || {
            let cameras = rayon::ThreadPoolBuilder::new()
                .num_threads(4)
                .thread_name(|i| format!("simulator-cam-{i}"))
                .start_handler(|_| crate::cpu_affinity::worker())
                .build()
                .map_err(|e| format!("Camera workers: {e}"))?;
            #[cfg(feature = "local")]
            let publications = ObservationWorkers::new(
                if team
                    .members()
                    .iter()
                    .any(|m| matches!(&m.endpoint, Endpoint::Local { .. }))
                {
                    4
                } else {
                    0
                },
            )?;
            #[cfg(feature = "distributed")]
            let mut barrier = Barrier::new(measurements);
            #[cfg(feature = "distributed")]
            let mut last_boundary = crate::bevy_mujoco::LastBoundary::default();
            #[cfg(feature = "distributed")]
            let networked = team
                .members()
                .iter()
                .any(|member| matches!(&member.endpoint, Endpoint::Remote(_)));
            #[cfg(not(feature = "distributed"))]
            let networked = false;
            #[cfg(feature = "local")]
            let mut timings = (!networked)
                .then(timing::LocalTiming::from_environment)
                .flatten();
            let mujoco_workers = mujoco_workers()?;
            crate::cpu_affinity::physics();
            let mut pacing = Pacing::new();
            let mut states = std::collections::BTreeMap::<crate::RobotId, State>::new();
            let mut contacts = GroundContacts::default();
            let mut placed = std::collections::HashSet::new();
            let mut generation = None;
            let mut last_frame = None;
            let mut sequence = 0;
            #[cfg(feature = "local")]
            let mut pending_frames = Vec::<(Robotics, crate::observations::Frame)>::new();
            let mut samples = Vec::new();
            let mut observations = Vec::new();
            let mut robot_positions = Vec::new();
            while !stopped.load(Ordering::Acquire) {
                let started = Instant::now();
                if let Some(error) = team.poll_controller() {
                    return Err(error);
                }
                let period;
                let mut advanced = false;
                if let Some(mut world) = physics.try_lock() {
                    physics.apply_edits(&mut world);
                    // A scene rebuild or robot replacement installs fresh mjData.
                    // Linux threads inherit the creator's mask, so start helpers
                    // off the dedicated core before pinning the caller again.
                    if mujoco_workers > 0 && world.data().ffi().threadpool == 0 {
                        crate::cpu_affinity::worker();
                        world.data_mut().set_threadpool(mujoco_workers);
                        crate::cpu_affinity::physics();
                    }
                    // Resolve the roster under the same lock as physical handover.
                    let members = team.members();
                    #[cfg(feature = "local")]
                    for member in &members {
                        match member.endpoint {
                            Endpoint::Local { ref io, .. } => {
                                if let Some(error) = io.poll() {
                                    return Err(format!("Player {}: {error}", member.id));
                                }
                            }
                            #[cfg(feature = "distributed")]
                            Endpoint::Remote(_) => {}
                        }
                    }
                    #[cfg(feature = "distributed")]
                    let refresh = barrier.begin();
                    #[cfg(not(feature = "distributed"))]
                    let refresh = false;
                    let rebuilt = generation != Some(world.generation);
                    if rebuilt {
                        let mut previous = std::mem::take(&mut states);
                        for member in &members {
                            if let Some(entity) = member.entity
                                && world.contains_object(entity)
                            {
                                let binding = RobotBinding::new(
                                    world.data(),
                                    &format!("object_{}_", entity.to_bits()),
                                )
                                .map_err(|error| {
                                    format!("Player {} binding: {error:#}", member.id)
                                })?;
                                if placed.insert(member.id) {
                                    binding.reset_joints(world.data_mut());
                                    world.ground_object(entity, member.pose)?;
                                }
                                let state = match previous.remove(&member.id) {
                                    Some(state) => State { binding, ..state },
                                    None => State {
                                        binding,
                                        controller: Default::default(),
                                        command_sequence: 0,
                                        #[cfg(feature = "distributed")]
                                        instance: None,
                                        #[cfg(feature = "local")]
                                        publisher: match member.endpoint {
                                            Endpoint::Local { ref io, .. } => {
                                                Some(ObservationPublisher::new(
                                                    io.clone(),
                                                    &publications,
                                                ))
                                            }
                                            #[cfg(feature = "distributed")]
                                            Endpoint::Remote(_) => None,
                                        },
                                    },
                                };
                                states.insert(member.id, state);
                            }
                        }
                        generation = Some(world.generation);
                    }
                    period = Duration::from_secs_f64(world.data().model_opt().timestep);
                    let running = world.mode == SimulationMode::Running;
                    #[cfg(feature = "local")]
                    if !running {
                        finish_publications(&mut states)?;
                        for (io, frame) in pending_frames.drain(..) {
                            io.publish_frame(frame);
                        }
                    }
                    let ready = states.len() == members.len();
                    // The match owner explicitly requests one stationary
                    // sample after finishing all parts of a remote edit.
                    let initial = !initialized.load(Ordering::Relaxed);
                    if running || !ready || rebuilt && (!networked || initial) || refresh {
                        let time = team.now();
                        if running {
                            world.prepare_step(|data| {
                                // Cameras must follow their corresponding body inputs.
                                // Other ticks can finish dynamics while publication runs.
                                #[cfg(feature = "local")]
                                if !pending_frames.is_empty() {
                                    finish_publications(&mut states)?;
                                    for (io, frame) in pending_frames.drain(..) {
                                        io.publish_frame(frame);
                                    }
                                }
                                for member in &members {
                                    if let Some(state) = states.get_mut(&member.id) {
                                        state.apply(&member.endpoint, data, &stopped)?;
                                    }
                                }
                                #[cfg(feature = "local")]
                                if let Some(timing) = &mut timings {
                                    timing.controlled(started);
                                }
                                Ok(())
                            })?;
                            advanced = true;
                        }
                        if !running {
                            world.forward();
                        }
                        if running && let Some(referee) = team.referee() {
                            referee.update(&mut world, &members, period)?;
                        }
                        let frame_due = refresh
                            || rebuilt
                            || !ready
                            || last_frame.is_none_or(|last| {
                                time.duration_since(last) >= Duration::from_millis(33)
                            });
                        contacts.update(world.data());
                        observations.extend(members.iter().enumerate().filter_map(
                            |(index, member)| {
                                let mut demand = member.sensor_demand();
                                demand.camera |= frame_due;
                                let mut observation = states
                                    .get(&member.id)?
                                    .binding
                                    .observe_with_contacts(world.data(), &contacts, demand);
                                if !running {
                                    observation.stationary();
                                }
                                Some((index, observation))
                            },
                        ));
                        #[cfg(feature = "local")]
                        if advanced && let Some(timing) = &mut timings {
                            timing.sampled();
                        }
                        #[cfg(feature = "distributed")]
                        barrier.sampled(started.elapsed());
                        if frame_due {
                            sequence += 1;
                            last_frame = Some(time);
                            robot_positions.clear();
                            robot_positions.extend(observations.iter().map(
                                |(index, observation)| {
                                    let p = observation.ground_to_world.translation.vector;
                                    (members[*index].id, [p.x, p.y, p.z])
                                },
                            ));
                        }
                        let balls = if frame_due {
                            crate::observations::balls(&world)
                        } else {
                            Vec::new()
                        };
                        let make_sample =
                            |(index, observation): (usize, crate::robot_io::Observation)| {
                                let member = &members[index];
                                let frame = if frame_due {
                                    let others = robot_positions
                                        .iter()
                                        .filter(|(id, _)| *id != member.id)
                                        .map(|(_, position)| *position)
                                        .collect::<Vec<_>>();
                                    let field = team
                                        .configuration()
                                        .field_configuration
                                        .as_ref()
                                        .unwrap()
                                        .dimensions;
                                    let detections = member.needs_detections().then(|| {
                                        crate::observations::detect_scene(
                                            world.data(),
                                            &observation,
                                            &balls,
                                            &field,
                                            &others,
                                            team.configuration()
                                                .field_configuration
                                                .as_ref()
                                                .unwrap()
                                                .goal_height,
                                        )
                                    });
                                    Some(crate::observations::Frame {
                                        #[cfg(feature = "robot")]
                                        time,
                                        sequence,
                                        #[cfg(feature = "robot")]
                                        epoch: world.object_epoch(member.entity.unwrap()),
                                        #[cfg(feature = "robot")]
                                        sample: observation.clone(),
                                        balls: balls.clone(),
                                        robots: others,
                                        detections,
                                        #[cfg(feature = "robot")]
                                        field,
                                    })
                                } else {
                                    None
                                };
                                (index, observation, time, frame)
                            };
                        if frame_due && observations.len() >= 4 {
                            cameras.install(|| {
                                observations
                                    .par_drain(..)
                                    .map(make_sample)
                                    .collect_into_vec(&mut samples)
                            });
                        } else {
                            samples.extend(observations.drain(..).map(make_sample));
                        }
                    }
                    #[cfg(feature = "local")]
                    if advanced && let Some(timing) = &mut timings {
                        timing.camera();
                    }
                    #[cfg(feature = "local")]
                    finish_publications(&mut states)?;
                    #[cfg(feature = "distributed")]
                    barrier.dispatch(started.elapsed());
                    for (index, observation, time, frame) in samples.drain(..) {
                        let member = &members[index];
                        match member.endpoint {
                            #[cfg(feature = "local")]
                            Endpoint::Local { ref io, .. } => {
                                let state = states.get_mut(&member.id).unwrap();
                                state.publisher.as_mut().unwrap().send(observation, time)?;
                                if let Some(frame) = frame {
                                    pending_frames.push((io.clone(), frame));
                                }
                            }
                            #[cfg(feature = "distributed")]
                            Endpoint::Remote(ref peer) => {
                                let epoch = world.object_epoch(member.entity.unwrap());
                                barrier.submit(peer, observation, time, epoch, frame, advanced)?;
                            }
                        }
                    }
                    if advanced {
                        #[cfg(feature = "local")]
                        if let Some(timing) = &mut timings {
                            timing.dispatched();
                        }
                        #[cfg(feature = "distributed")]
                        let integration = Instant::now();
                        #[cfg(feature = "distributed")]
                        if networked {
                            last_boundary.capture(&world);
                        }
                        world.integrate();
                        #[cfg(feature = "distributed")]
                        if networked && world.remaining_steps != Some(1) {
                            world.prepare_kinematics();
                        }
                        #[cfg(feature = "distributed")]
                        barrier.integrated(integration.elapsed());
                        #[cfg(feature = "local")]
                        if let Some(timing) = &mut timings {
                            timing.integrated();
                        }
                    }
                    #[cfg(feature = "distributed")]
                    if let Err(error) = barrier.finish(advanced, &stopped) {
                        if networked && advanced {
                            last_boundary.restore_view(&mut world);
                        }
                        return Err(error);
                    }
                    if advanced {
                        team.advance(period)
                            .map_err(|error| format!("Simulation clock: {error:#}"))?;
                        if let Some(remaining) = &mut world.remaining_steps {
                            *remaining = remaining.saturating_sub(1);
                            if *remaining == 0 {
                                world.mode = SimulationMode::Paused;
                                #[cfg(feature = "distributed")]
                                world.forward();
                            }
                        }
                    }
                    initialized.store(ready, Ordering::Release);
                    physics.publish_view_if_requested(&world);
                } else {
                    // A scene reader only borrowed the world. Retry promptly rather
                    // than spending an entire physics tick idle after it releases it.
                    period = Duration::from_micros(100);
                }
                #[cfg(feature = "local")]
                if advanced && let Some(timing) = &mut timings {
                    timing.finished(started, period.div_f64(pacing_settings.speed().factor()));
                }
                #[cfg(feature = "distributed")]
                let missed = advanced
                    && started.elapsed() > period.div_f64(pacing_settings.speed().factor());
                pacing.finish(started, period, advanced, &pacing_settings);
                #[cfg(feature = "local")]
                if advanced && let Some(timing) = &mut timings {
                    timing.paced(started);
                }
                #[cfg(feature = "distributed")]
                if advanced {
                    barrier.record(started, missed);
                }
            }
            #[cfg(feature = "local")]
            finish_publications(&mut states)?;
            #[cfg(feature = "local")]
            for (io, frame) in pending_frames {
                io.publish_frame(frame);
            }
            Ok(())
        };
        let thread = thread::Builder::new()
            .name("simulator-physics".into())
            .spawn(run)
            .expect("failed to start physics worker");
        Self {
            #[cfg(feature = "distributed")]
            progress,
            playback,
            stop,
            ready,
            failure: None,
            thread: Some(thread),
        }
    }

    pub(crate) fn speed(&self) -> Speed {
        self.playback.speed()
    }
    pub(crate) fn set_speed(&self, speed: Speed) {
        self.playback.speed.store(speed as u8, Ordering::Relaxed);
    }
    pub(crate) fn actual_speed(&self) -> f32 {
        f32::from_bits(self.playback.actual.load(Ordering::Relaxed))
    }

    #[cfg(feature = "distributed")]
    pub(crate) fn interrupt(&self) {
        self.stop.store(true, Ordering::Release);
    }

    pub fn ready(&self) -> bool {
        self.ready.load(Ordering::Acquire)
    }

    pub fn poll(&mut self) -> Option<String> {
        if self.failure.is_none()
            && self
                .thread
                .as_ref()
                .is_some_and(|thread| thread.is_finished())
        {
            self.failure = Some(match self.thread.take().unwrap().join() {
                Ok(Err(error)) => error,
                Ok(Ok(())) => "Physics worker exited unexpectedly".into(),
                Err(_) => "Physics worker panicked".into(),
            });
        }
        self.failure.clone()
    }
    #[cfg(all(test, feature = "local"))]
    pub fn start(physics: SharedPhysics, io: Robotics) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let stopped = stop.clone();
        let ready = Arc::new(AtomicBool::new(false));
        let initialized = ready.clone();
        let playback = Arc::new(Playback::default());
        let pacing_settings = playback.clone();
        let thread = thread::spawn(move || {
            let mut pacing = Pacing::new();
            let mut startup = crate::buttons::Startup::default();
            let mut placed = false;
            let mut generation = None;
            let mut binding = None;
            let mut controller = crate::simulated_sdk::Controller::default();
            let mut last_frame = None;
            let mut sequence = 0;
            let mut startup_complete = false;
            let startup_deadline = Instant::now();
            let mut period = Duration::from_millis(2);
            while !stopped.load(Ordering::Acquire) {
                let started = Instant::now();
                let failed = io.poll().is_some();
                let mut sample = None;
                let mut frame = None;
                // Both physics and robotics time stop during a scene rebuild.
                // Never restamp a frozen observation or catch up elapsed wall time.
                if let Some(mut world) = physics.try_lock() {
                    physics.apply_edits(&mut world);
                    if failed {
                        world.mode = SimulationMode::Paused;
                    }
                    if generation != Some(world.generation) {
                        binding = world
                            .robots
                            .first()
                            .copied()
                            .map(|robot| {
                                RobotBinding::new(
                                    world.data(),
                                    &format!("object_{}_", robot.to_bits()),
                                )
                                .map_err(|error| format!("Robot binding failed: {error:#}"))
                            })
                            .transpose()?;
                        generation = Some(world.generation);
                    }
                    period = Duration::from_secs_f64(world.data().model_opt().timestep);
                    if let Some(robot) = &binding {
                        if !placed {
                            robot.reset_joints(world.data_mut());
                            let entity = *world.robots.first().expect("bound robot");
                            world.ground_object(entity, initial_pose(&io.field_dimensions))?;
                            placed = true;
                        }
                        if !startup_complete
                            && io.actuator_control().mode == booster::RobotMode::Prepare
                        {
                            world.mode = SimulationMode::Running;
                        }
                        // Startup must run the real button/mode pipeline and fill
                        // sensor caches before exposing the initially paused scene.
                        if !failed
                            && (world.mode == SimulationMode::Running
                                || !initialized.load(Ordering::Acquire))
                        {
                            let time = io.now();
                            if world.mode == SimulationMode::Running {
                                world.prepare_step(|data| {
                                    controller.apply(robot, data, &io.actuator_control());
                                    Ok(())
                                })?;
                            }
                            if world.mode != SimulationMode::Running {
                                world.forward();
                            }
                            let mut observation = robot.observe(world.data());
                            if world.mode == SimulationMode::Paused {
                                observation.stationary();
                            }
                            if last_frame.is_none_or(|last| {
                                time.duration_since(last) >= Duration::from_millis(33)
                            }) {
                                sequence += 1;
                                last_frame = Some(time);
                                let mut balls = crate::observations::balls(&world);
                                if world.mode == SimulationMode::Paused {
                                    for ball in &mut balls {
                                        ball.velocity = [0.0; 3];
                                    }
                                }
                                let field = io
                                    .field
                                    .get_latest()
                                    .map(|f| *f)
                                    .unwrap_or(io.field_dimensions);
                                let detections = crate::observations::detect(
                                    world.data_mut(),
                                    &observation,
                                    &balls,
                                    &field,
                                );
                                frame = Some(crate::observations::Frame {
                                    time,
                                    sequence,
                                    epoch: world.motion_epoch,
                                    sample: observation.clone(),
                                    balls,
                                    robots: Vec::new(),
                                    detections: Some(detections),
                                    field,
                                });
                            }
                            sample = Some((observation, time));
                            if world.mode == SimulationMode::Running {
                                world.integrate();
                            }
                        }
                    }
                    physics.publish_view_if_requested(&world);
                }
                let advanced = sample.is_some();
                if let Some((sample, time)) = sample {
                    // Make the sensors available before waking robotics timers.
                    io.publish_observation(&sample, time)
                        .map_err(|error| format!("Simulator sensor publication: {error:#}"))?;
                    io.advance_time(period)
                        .map_err(|error| format!("Simulator clock: {error:#}"))?;
                    if let Some(frame) = frame {
                        io.publish_frame(frame);
                    }
                    if !startup_complete && startup.advance(&io)? {
                        physics.lock().mode = SimulationMode::Paused;
                        startup_complete = true;
                    }
                    if startup_complete && io.ready() {
                        initialized.store(true, Ordering::Release);
                    }
                }
                if !initialized.load(Ordering::Acquire)
                    && startup_deadline.elapsed() > Duration::from_secs(20)
                {
                    return Err(format!("Simulator startup timed out: {}", io.status()));
                }
                // No burst of stale catch-up samples after rendering or model recompilation.
                pacing.finish(started, period, advanced, &pacing_settings);
            }
            Ok(())
        });
        Self {
            #[cfg(feature = "distributed")]
            progress: Default::default(),
            playback,
            stop,
            failure: None,
            ready,
            thread: Some(thread),
        }
    }
}
impl Drop for PhysicsWorker {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

#[cfg(feature = "local")]
pub fn reset(world: &mut World) {
    let selected = world.resource::<crate::team::Team>().selected();
    world.resource::<SharedPhysics>().edit(move |physics| {
        physics.mode = SimulationMode::Paused;
        if let Some(member) = selected
            && let Some(robot) = member.entity
        {
            if !physics.contains_object(robot) {
                return Ok(());
            }
            let binding =
                RobotBinding::new(physics.data(), &format!("object_{}_", robot.to_bits()))
                    .map_err(|error| format!("Reset robot: {error:#}"))?;
            binding.reset_joints(physics.data_mut());
            physics.ground_object(
                robot,
                crate::team::on_field_side(
                    member.pose,
                    (member.pose.translation.x > 0.0) != member.away(),
                ),
            )?;
        }
        Ok(())
    });
}

#[cfg(all(test, feature = "local"))]
#[path = "profile_tests.rs"]
mod tests;
