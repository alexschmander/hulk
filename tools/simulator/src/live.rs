//! Blocking operations for the CLI and the server's initial scene. The
//! protocol client keeps polling and renewing the lease on its own thread.
use crate::scenario::Scene;
use eyre::{Result, bail, ensure, eyre};
use simulator_protocol::{
    Client, Command, Outcome, Phase, Snapshot, robot_id,
    scene::{ObjectId, Pose, SceneEdit},
};
use std::{
    sync::Arc,
    thread,
    time::{Duration, Instant},
};

pub(super) fn wait(
    client: &Client,
    session: Option<&str>,
    seconds: u64,
    description: &str,
    mut predicate: impl FnMut(&Snapshot) -> Result<bool>,
) -> Result<Arc<Snapshot>> {
    let deadline = Instant::now() + Duration::from_secs(seconds);
    loop {
        if let Some(frame) = client.snapshot() {
            ensure!(
                session.is_none_or(|s| s == frame.session),
                "Match session changed"
            );
            if predicate(&frame)? {
                return Ok(frame);
            }
            if matches!(frame.phase, Phase::Failed | Phase::Stopped) {
                bail!(
                    "Match {:?} at tick {}. {}",
                    frame.phase,
                    frame.tick,
                    frame.error.as_deref().unwrap_or_default()
                );
            }
        }
        ensure!(
            Instant::now() < deadline,
            "Timed out waiting for {description}. {}",
            client.error().unwrap_or_default()
        );
        thread::sleep(Duration::from_millis(15));
    }
}

pub(super) fn connect(address: &str, session: Option<&str>) -> Result<(Client, Arc<Snapshot>)> {
    let client = Client::connect(address.to_owned());
    let frame = wait(&client, session, 5, "the simulator", |_| Ok(true))?;
    Ok((client, frame))
}

pub(super) fn apply(client: &Client, frame: &Snapshot, command: Command) -> Result<Outcome> {
    let receipt = client
        .send_with_receipt(frame, command)
        .map_err(|e| eyre!(e))?;
    let outcome = receipt
        .recv_timeout(Duration::from_secs(6))
        .map_err(|e| eyre!("Waiting for the server to acknowledge the command. {e}"))?;
    if let Some(error) = outcome.error {
        bail!("{error}");
    }
    Ok(outcome)
}

pub(super) fn acquire(client: &Client, frame: &Snapshot) -> Result<Arc<Snapshot>> {
    ensure!(
        frame.operator.is_none(),
        "Another viewer has control. Use Twix there or release control first"
    );
    apply(client, frame, Command::Acquire)?;
    wait(client, Some(&frame.session), 5, "operator lease", |_| {
        Ok(client.has_lease())
    })
}

fn aligned(f: &Snapshot) -> bool {
    f.phase == Phase::Paused
        && f.scene.as_ref().is_some_and(|s| s.sampled_tick == f.tick)
        && !f.players.is_empty()
        && f.players.iter().all(|p| {
            p.instance.is_some()
                && p.last_tick == f.tick
                && p.status.as_ref().is_some_and(|s| {
                    s.samples > 0
                        && s.clock_ns == f.origin_ns + f.tick as i64 * simulator_protocol::STEP_NS
                })
        })
}

pub(super) fn arrange(
    address: &str,
    session: &str,
    scene: &Scene,
    check: impl Fn() -> Result<()>,
) -> Result<Arc<Snapshot>> {
    let (client, first) = connect(address, Some(session))?;
    acquire(&client, &first)?;
    let mut frame = wait(
        &client,
        Some(session),
        120,
        "paused players and matching clocks",
        |f| {
            check()?;
            Ok(aligned(f))
        },
    )?;
    ensure!(frame.tick == 0, "Match has already advanced");
    let edit = |current: &Snapshot, command| -> Result<Arc<Snapshot>> {
        let outcome = apply(&client, current, Command::Edit(command))?;
        wait(&client, Some(session), 5, "initial scene", |f| {
            Ok(aligned(f) && f.revision >= outcome.revision)
        })
    };
    for (name, [x, y, heading]) in &scene.robots {
        let id = robot_id(name).ok_or_else(|| eyre!("Invalid player {name}"))?;
        let robot = frame
            .scene
            .as_ref()
            .unwrap()
            .robots
            .iter()
            .find(|r| r.id == id)
            .ok_or_else(|| eyre!("Missing player {name}"))?;
        let (sin, cos) = (heading.to_radians() / 2.).sin_cos();
        let pose = Pose {
            position_m: [*x as f32, *y as f32, robot.pose.position_m[2]],
            orientation_xyzw: [0., 0., sin as f32, cos as f32],
        };
        frame = edit(
            &frame,
            SceneEdit::Move {
                object: ObjectId::Robot(id),
                pose,
                clear_velocity: true,
            },
        )?;
    }
    if let Some([x, y]) = scene.ball {
        let view = frame.scene.as_ref().unwrap();
        let pose = Pose {
            position_m: [x as f32, y as f32, view.field.ball_radius],
            ..Default::default()
        };
        let action = match view.balls.first() {
            Some(ball) => SceneEdit::Move {
                object: ObjectId::Ball(ball.id),
                pose,
                clear_velocity: true,
            },
            None => SceneEdit::AddBall {
                pose,
                velocity_m_s: [0.; 3],
            },
        };
        frame = edit(&frame, action)?;
    }
    ensure!(frame.tick == 0, "Unexpected startup clock");
    apply(&client, &frame, Command::Release)?;
    Ok(frame)
}
