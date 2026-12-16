//! Binary sensor and actuator payloads shared by the physics and worker builds.
//!
//! The transport checks the session and execution instance. Within that stream,
//! an advancing sample captures state at t, acknowledges tick n+1 and grants the
//! worker exactly t + 2 ms. Stationary observations use the camera sequence as an
//! independent revision. Their logical clock and tick stay unchanged.
//!
//! Distances are metres, angles radians and time nanoseconds. World is the
//! right-handed MuJoCo field frame (Z up). Ground has robot heading and lies
//! between the feet. Camera axes are right/down/forward. Nalgebra encodes unit
//! quaternions as [x, y, z, w]. Serial motor order is robot_io::JOINTS.
#[cfg(feature = "physics")]
use crate::observations::Frame;
#[cfg(any(feature = "robot", test))]
use crate::robot_io::JOINTS;
use crate::{
    observations::Ball,
    robot_io::{Observation, SensorDemand, validate_command},
    simulated_sdk::Control,
};
#[cfg(any(feature = "robot", test))]
use booster::CommandType;
use booster::RobotMode;
use serde::{Deserialize, Serialize};
pub(crate) use simulator_protocol::Input;
use simulator_protocol::STEP_NS;
#[cfg(any(feature = "robot", test))]
use simulator_protocol::scene::MAX_BALLS;
#[cfg(feature = "robot")]
pub(crate) use simulator_protocol::worker::{Recording, Status};
use types::object_detection::{Object, RobocupObjectLabel};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(crate) struct Step {
    pub tick: u64,
    pub capture_ns: i64,
    pub next_ns: i64,
    pub epoch: u64,
    pub sample: Observation,
    pub camera: Option<Camera>,
    pub events: Vec<Input>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(crate) struct Camera {
    pub sequence: u64,
    pub balls: Vec<Ball>,
    pub robots: Vec<[f32; 3]>,
    pub detections: Option<Vec<Object<RobocupObjectLabel>>>,
}

#[cfg(feature = "physics")]
impl From<Frame> for Camera {
    fn from(frame: Frame) -> Self {
        // The capture time, reset epoch and body sample come from the parent step.
        // Field dimensions have already been checked during registration.
        Self {
            sequence: frame.sequence,
            balls: frame.balls,
            robots: frame.robots,
            detections: frame.detections,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub(crate) struct StepResult {
    pub tick: u64,
    pub clock_ns: i64,
    pub control: Control,
    pub penalized: bool,
    pub away: bool,
    pub needs_detections: bool,
    /// Optional measurements requested in the next sample on this stream.
    pub sensors: SensorDemand,
    pub publication_ns: u64,
    pub estimate_wait_ns: u64,
    pub wait_ns: u64,
}

#[cfg(any(feature = "robot", test))]
impl Step {
    /// Returns true only for the next advancing tick. Validation precedes all side effects.
    pub(crate) fn validate(
        &self,
        tick: u64,
        clock_ns: i64,
        last_camera: u64,
        last_epoch: u64,
        mut sensors: SensorDemand,
    ) -> Result<bool, String> {
        if self.capture_ns != clock_ns || clock_ns < 0 {
            return Err("Sample capture time disagrees with worker clock".into());
        }
        let advanced = self.next_ns != self.capture_ns;
        if advanced {
            if tick.checked_add(1) != Some(self.tick)
                || clock_ns.checked_add(STEP_NS) != Some(self.next_ns)
            {
                return Err("Duplicate, skipped or out-of-order physics step".into());
            }
        } else if self.tick != tick || self.camera.is_none() {
            return Err("Stationary update needs an unchanged tick and a fresh frame".into());
        }
        if self.epoch < last_epoch {
            return Err("Stale object epoch".into());
        }
        if self.events.len() > 32
            || self
                .events
                .iter()
                .any(|event| matches!(event, Input::Press(3..) | Input::Release(3..)))
        {
            return Err("Invalid step inputs".into());
        }
        sensors.camera |= self.camera.is_some();
        validate_observation(&self.sample, sensors)?;
        if let Some(camera) = &self.camera {
            camera.validate(last_camera)?;
        }
        Ok(advanced)
    }
}

#[cfg(any(feature = "robot", test))]
impl Camera {
    fn validate(&self, last_camera: u64) -> Result<(), String> {
        if self.sequence <= last_camera {
            return Err("Duplicate or out-of-order camera frame".into());
        }
        if self.robots.len() > 9
            || self.balls.len() > MAX_BALLS
            || self
                .detections
                .as_ref()
                .is_some_and(|objects| objects.len() > 256)
        {
            return Err("Oversized camera frame".into());
        }
        if self.robots.iter().flatten().any(|v| !v.is_finite())
            || self.balls.iter().any(|ball| {
                ball.position
                    .iter()
                    .chain(&ball.velocity)
                    .any(|v| !(*v as f32).is_finite())
            })
            || self.detections.iter().flatten().any(|object| {
                let b = &object.bounding_box;
                !b.confidence.is_finite()
                    || b.area
                        .min
                        .inner
                        .iter()
                        .chain(b.area.max.inner.iter())
                        .any(|v| !v.is_finite())
            })
        {
            return Err("Non-finite camera frame".into());
        }
        Ok(())
    }
}

#[cfg(any(feature = "robot", test))]
pub(crate) fn validate_observation(
    sample: &Observation,
    required: SensorDemand,
) -> Result<(), String> {
    let low = &sample.low_state;
    if !low.motor_state_parallel.is_empty() || low.motor_state_serial.len() != JOINTS.len() {
        return Err("Expected exactly 22 serial motor samples".into());
    }
    for motor in &low.motor_state_serial {
        if motor.command_type != CommandType::Serial
            || ![
                motor.position,
                motor.velocity,
                motor.acceleration,
                motor.torque,
            ]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err("Invalid serial motor sample".into());
        }
    }
    let imu = &low.imu_state;
    if [
        imu.roll_pitch_yaw,
        imu.angular_velocity,
        imu.linear_acceleration,
    ]
    .iter()
    .any(|v| v.inner.iter().any(|x| !x.is_finite()))
    {
        return Err("Non-finite inertial sample".into());
    }

    if required.kinematics && sample.kinematics.is_none()
        || required.camera && sample.camera.is_none()
    {
        return Err("Missing requested body measurements".into());
    }
    let is_unit =
        |q: &nalgebra::UnitQuaternion<f32>| (q.quaternion().norm_squared() - 1.0).abs() <= 1e-3;
    let valid = |t: &nalgebra::Isometry3<f32>| {
        t.translation.vector.iter().all(|v| v.is_finite()) && is_unit(&t.rotation)
    };
    if !valid(&sample.robot_to_world)
        || !valid(&sample.ground_to_world)
        || !valid(&sample.ground_to_robot.inner)
    {
        return Err("Invalid body transform or quaternion".into());
    }
    if let Some(k) = &sample.kinematics
        && ![
            &k.torso.torso_to_robot.inner,
            &k.head.neck_to_robot.inner,
            &k.head.head_to_robot.inner,
            &k.left_arm.inner_shoulder_to_robot.inner,
            &k.left_arm.outer_shoulder_to_robot.inner,
            &k.left_arm.upper_arm_to_robot.inner,
            &k.left_arm.forearm_to_robot.inner,
            &k.right_arm.inner_shoulder_to_robot.inner,
            &k.right_arm.outer_shoulder_to_robot.inner,
            &k.right_arm.upper_arm_to_robot.inner,
            &k.right_arm.forearm_to_robot.inner,
            &k.left_leg.pelvis_to_robot.inner,
            &k.left_leg.hip_to_robot.inner,
            &k.left_leg.thigh_to_robot.inner,
            &k.left_leg.tibia_to_robot.inner,
            &k.left_leg.ankle_to_robot.inner,
            &k.left_leg.foot_to_robot.inner,
            &k.left_leg.sole_to_robot.inner,
            &k.right_leg.pelvis_to_robot.inner,
            &k.right_leg.hip_to_robot.inner,
            &k.right_leg.thigh_to_robot.inner,
            &k.right_leg.tibia_to_robot.inner,
            &k.right_leg.ankle_to_robot.inner,
            &k.right_leg.foot_to_robot.inner,
            &k.right_leg.sole_to_robot.inner,
        ]
        .into_iter()
        .all(valid)
    {
        return Err("Invalid kinematics transform".into());
    }
    let Some(camera) = &sample.camera else {
        return Ok(());
    };
    let c = &camera.camera_matrix;
    if ![
        &camera.camera_to_world,
        &c.ground_to_robot.inner,
        &c.robot_to_head.inner,
        &c.head_to_camera.inner,
        &c.ground_to_camera.inner,
    ]
    .into_iter()
    .all(valid)
        || !is_unit(&c.correction_in_robot.inner)
    {
        return Err("Invalid camera transform or quaternion".into());
    }
    if !c
        .intrinsics
        .focals
        .iter()
        .all(|f| f.is_finite() && *f > 0.0)
        || !c
            .intrinsics
            .optical_center
            .inner
            .iter()
            .all(|v| v.is_finite())
        || !c
            .image_size
            .inner
            .iter()
            .all(|v| (1.0..=65536.0).contains(v))
        || !c.field_of_view.iter().all(|v| v.is_finite())
        || !c.pixel_to_ground.as_matrix().iter().all(|v| v.is_finite())
        || c.ground_to_pixel
            != projection::camera_projection::CameraProjection::new(
                c.ground_to_camera,
                c.intrinsics,
            )
        || c.horizon.is_some_and(|h| {
            h.normal
                .inner
                .iter()
                .chain(h.vanishing_point.inner.iter())
                .any(|v| !v.is_finite())
        })
    {
        return Err("Invalid camera calibration".into());
    }
    Ok(())
}

impl StepResult {
    pub(crate) fn validate(
        &self,
        tick: u64,
        clock_ns: i64,
        previous: Option<&Control>,
        advanced: bool,
    ) -> Result<(), String> {
        if self.tick != tick || self.clock_ns != clock_ns || clock_ns < 0 {
            return Err("Unexpected worker tick or clock".into());
        }
        let control = &self.control;
        if !matches!(
            control.mode,
            RobotMode::Damping | RobotMode::Prepare | RobotMode::Custom
        ) {
            return Err("Unsupported SDK mode".into());
        }
        if let Some(command) = &control.command {
            // A callback can race the grant of the next clock. Its logical
            // receipt must still fall within this cycle. At initial join the
            // final held-pose command must already be on the frozen clock.
            let oldest = if previous.is_none() {
                clock_ns
            } else {
                (clock_ns - STEP_NS).max(0)
            };
            if control.mode != RobotMode::Custom
                || control.command_sequence() == 0
                || !(oldest..=clock_ns).contains(&control.received_ns)
            {
                return Err("Invalid ownership or timestamp for joint packet".into());
            }
            validate_command(command).map_err(|error| error.to_string())?;
        }
        let Some(old) = previous else {
            if !control.supports_standing() {
                return Err("Initial control does not support standing".into());
            }
            return Ok(());
        };
        let same_generation = control.generation == old.generation;
        if control.generation < old.generation
            || control.command_sequence() < old.command_sequence()
            || same_generation
                && (control.mode != old.mode || old.command.is_some() && control.command.is_none())
        {
            return Err("Invalid SDK generation or motor sequence".into());
        }
        if let Some(command) = &control.command
            && control.command_sequence() == old.command_sequence()
        {
            if advanced || !same_generation || old.command.is_none() {
                return Err("Missing fresh Custom joint packet".into());
            }
            // A stationary refresh may carry a new LED value with the exact
            // same validated joint packet. Never accept a different target
            // under the previous sequence number.
            if control.received_ns != old.received_ns
                || bincode::serialize(command).map_err(|e| e.to_string())?
                    != bincode::serialize(old.command.as_ref().unwrap())
                        .map_err(|e| e.to_string())?
            {
                return Err("Changed joint packet under an existing sequence".into());
            }
        } else if control.command.is_some() && control.received_ns < old.received_ns {
            return Err("Out-of-order joint receipt time".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
