//! Complete articulated state for one viewer frame. Each frame carries the
//! description needed to interpret it, even immediately after a reconnect.
//! Pose units and axes are identical to the headless simulator's world frame.
pub mod goal;

use crate::{RobotId, TeamId};
use serde::{Deserialize, Serialize};

/// Version of the ordered link table and visual assets shipped with the viewer.
pub const VISUAL_VERSION: u16 = 1;
pub const MAX_BALLS: usize = 32;

/// Positions use metres, +x along the field, +y to the left, +z upwards.
/// Quaternions are unit rotations from the object's local frame into the world.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pose {
    pub position_m: [f32; 3],
    pub orientation_xyzw: [f32; 4],
}

impl Default for Pose {
    fn default() -> Self {
        Self {
            position_m: [0.0; 3],
            orientation_xyzw: [0.0, 0.0, 0.0, 1.0],
        }
    }
}

impl Pose {
    pub fn validate(&self) -> Result<(), &'static str> {
        if !self.position_m.iter().all(|x| x.is_finite()) {
            return Err("Object position must be finite");
        }
        let norm = self.orientation_xyzw.iter().map(|x| x * x).sum::<f32>();
        if !norm.is_finite() || (norm - 1.0).abs() > 0.0002 {
            return Err("Object orientation must be a normalized xyzw quaternion");
        }
        Ok(())
    }
}

/// IDs survive model recompilation and player replacement. Ball IDs are never
/// reused within a match. Goals 0 and 1 start at negative and positive x.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ObjectId {
    Robot(RobotId),
    Ball(u64),
    Goal(u8),
}

impl ObjectId {
    fn validate(self) -> Result<(), &'static str> {
        match self {
            Self::Robot(id) if !(1..=5).contains(&id.number) => Err("Invalid player number"),
            Self::Goal(index) if index > 1 => Err("Invalid goal index"),
            Self::Ball(0) => Err("Invalid ball ID"),
            _ => Ok(()),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum SceneEdit {
    AddBall {
        pose: Pose,
        velocity_m_s: [f32; 3],
    },
    RemoveBall {
        id: u64,
    },
    Move {
        object: ObjectId,
        pose: Pose,
        clear_velocity: bool,
    },
    ResetRobot {
        id: RobotId,
    },
}

impl SceneEdit {
    pub fn validate(&self) -> Result<(), &'static str> {
        match self {
            Self::AddBall { pose, velocity_m_s } => {
                if !velocity_m_s.iter().all(|v| v.is_finite()) {
                    return Err("Ball velocity must be finite");
                }
                pose.validate()
            }
            Self::Move { object, pose, .. } => {
                object.validate()?;
                pose.validate()
            }
            Self::RemoveBall { id } => ObjectId::Ball(*id).validate(),
            Self::ResetRobot { id } => ObjectId::Robot(*id).validate(),
        }
    }
}

/// Server-generated proposal for replacing a player at a paused boundary.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Placement {
    pub id: RobotId,
    pub pose: Pose,
    pub reposition: bool,
    pub blocked: Option<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Field {
    pub ball_radius: f32,
    pub length: f32,
    pub width: f32,
    pub line_width: f32,
    pub penalty_marker_size: f32,
    pub goal_box_area_length: f32,
    pub goal_box_area_width: f32,
    pub penalty_area_length: f32,
    pub penalty_area_width: f32,
    pub penalty_marker_distance: f32,
    pub center_circle_diameter: f32,
    pub border_strip_width: f32,
    pub goal_inner_width: f32,
    pub goal_post_diameter: f32,
    pub goal_depth: f32,
    pub corner_arc_radius: f32,
    pub goal_height: f32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Scene {
    pub visual_version: u16,
    /// Tick of the evaluated body transforms, before physics integration.
    pub sampled_tick: u64,
    pub field: Field,
    pub robots: Vec<RobotPose>,
    pub balls: Vec<BallPose>,
    pub goals: [Pose; 2],
    pub referee: Option<Referee>,
}

impl Scene {
    /// Validate the complete frame before replacing the viewer's last good one.
    pub fn validate(&self) -> Result<(), String> {
        if self.visual_version != VISUAL_VERSION {
            return Err(format!(
                "Unsupported visual asset version {}",
                self.visual_version
            ));
        }
        let f = self.field;
        if [
            f.length,
            f.width,
            f.line_width,
            f.ball_radius,
            f.penalty_marker_size,
            f.goal_box_area_length,
            f.goal_box_area_width,
            f.penalty_area_length,
            f.penalty_area_width,
            f.penalty_marker_distance,
            f.center_circle_diameter,
            f.goal_inner_width,
            f.goal_post_diameter,
            f.goal_depth,
            f.goal_height,
        ]
        .iter()
        .any(|x| !x.is_finite() || *x <= 0.0)
            || [f.border_strip_width, f.corner_arc_radius]
                .iter()
                .any(|x| !x.is_finite() || *x < 0.0)
            || f.goal_box_area_length > f.penalty_area_length
            || f.goal_box_area_width > f.penalty_area_width
            || f.penalty_area_length > f.length / 2.0
            || f.penalty_area_width > f.width
            || f.penalty_marker_distance > f.length / 2.0
            || f.center_circle_diameter > f.length.min(f.width)
            || f.corner_arc_radius > f.length.min(f.width) / 2.0
            || f.goal_inner_width + 2.0 * f.goal_post_diameter > f.width
        {
            return Err("Invalid field geometry".into());
        }
        for goal in &self.goals {
            goal.validate()?;
        }
        if !(1..=10).contains(&self.robots.len()) || self.balls.len() > MAX_BALLS {
            return Err("Invalid object count".into());
        }
        for (index, robot) in self.robots.iter().enumerate() {
            ObjectId::Robot(robot.id).validate()?;
            if self.robots[..index]
                .iter()
                .any(|other| other.id == robot.id)
            {
                return Err("Duplicate robot ID".into());
            }
            if robot.links.len() != LINKS.len() {
                return Err("Incomplete K1 link table".into());
            }
            if robot.links[0] != robot.pose || robot.links[1] != robot.pose {
                return Err("Inconsistent K1 trunk poses".into());
            }
            robot.pose.validate()?;
            for link in &robot.links {
                link.validate()?;
            }
        }
        for (index, ball) in self.balls.iter().enumerate() {
            ObjectId::Ball(ball.id).validate()?;
            if self.balls[..index].iter().any(|other| other.id == ball.id)
                || ball.velocity_m_s.iter().any(|v| !v.is_finite())
            {
                return Err("Invalid or duplicate ball".into());
            }
            ball.pose.validate()?;
        }
        if let Some(referee) = &self.referee {
            let in_roster = |id| self.robots.iter().any(|robot| robot.id == id);
            if self.balls.len() != 1
                || referee.penalties.iter().any(|p| !in_roster(p.id))
                || referee.returns.iter().any(|&(id, _)| !in_roster(id))
            {
                return Err("Referee state does not match the scene".into());
            }
        }
        Ok(())
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RobotPose {
    pub id: RobotId,
    pub pose: Pose,
    /// Absolute poses in LINKS order, including both meshes on the trunk.
    pub links: Vec<Pose>,
    pub epoch: u64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct BallPose {
    pub id: u64,
    pub pose: Pose,
    pub epoch: u64,
    pub velocity_m_s: [f32; 3],
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Referee {
    pub enabled: bool,
    /// HULKs, opponents.
    pub score: [u8; 2],
    pub budgets: [u16; 2],
    /// Logical tick of each player's latest GameController return.
    pub returns: Vec<(RobotId, u64)>,
    pub phase: String,
    pub state: String,
    pub clock: String,
    pub secondary_clock: Option<String>,
    pub stopped: bool,
    pub set_play: String,
    pub kicking: Option<TeamId>,
    pub next: Option<RefereeCall>,
    /// Action legality is decided by the GameController on the backend.
    pub allowed: Vec<RefereeCall>,
    pub penalties: Vec<PlayerPenalty>,
    /// Most recent first.
    pub decisions: Vec<Decision>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PlayerPenalty {
    pub id: RobotId,
    pub label: String,
    pub clock: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Decision {
    pub tick: u64,
    pub text: String,
    pub accepted: bool,
    pub automatic: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RefereeCall {
    Enable(bool),
    StopPlay,
    ResumePlay,
    Kickoff,
    Set,
    Whistle,
    BallFree,
    DroppedBall,
    FinishHalf,
    SecondHalf,
    RefereeTimeout,
    AddMinute,
    Goal(TeamId),
    Restart(TeamId, Restart),
    Timeout(TeamId),
    Penalize(RobotId, Penalty),
    Release(RobotId),
}

impl RefereeCall {
    pub fn label(self) -> &'static str {
        match self {
            Self::Enable(_) => "Automatic calls",
            Self::StopPlay => "Stop play",
            Self::ResumePlay => "Resume play",
            Self::Kickoff => "Ready",
            Self::Set => "Set",
            Self::Whistle => "Whistle",
            Self::BallFree => "Ball free",
            Self::DroppedBall => "Dropped ball",
            Self::FinishHalf => "End half",
            Self::SecondHalf => "Second half",
            Self::RefereeTimeout => "Referee timeout",
            Self::AddMinute => "Add a minute",
            Self::Goal(_) => "Goal",
            Self::Restart(_, restart) => restart.label(),
            Self::Timeout(_) => "Timeout",
            Self::Penalize(_, penalty) => penalty.label(),
            Self::Release(_) => "Release",
        }
    }
}

macro_rules! options {
    ($name:ident, $($variant:ident => $label:literal),+ $(,)?) => {
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
        #[serde(rename_all = "snake_case")]
        pub enum $name { $($variant),+ }

        impl $name {
            pub const ALL: [Self; [$($label),+].len()] = [$(Self::$variant),+];

            pub fn label(self) -> &'static str {
                match self { $(Self::$variant => $label),+ }
            }
        }
    }
}

options!(Restart,
    ThrowIn => "Kick-in",
    CornerKick => "Corner kick",
    GoalKick => "Goal kick",
    DirectFreeKick => "Direct free kick",
    IndirectFreeKick => "Indirect free kick",
    PenaltyKick => "Penalty kick",
);
options!(Penalty,
    Pushing => "Pushing",
    IncapableRobot => "Incapable robot",
    LeavingTheField => "Leaving the field",
    IllegalPosition => "Illegal position",
    MotionInSet => "Motion in Set",
    MotionInStop => "Motion in Stop",
    BallHolding => "Ball holding",
    LocalGameStuck => "Local game stuck",
    RequestForPickUp => "Pick-up",
    PlayingWithArmsHands => "Arms or hands",
    Caution => "Yellow card",
    SendOff => "Red card",
);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RobotMaterial {
    Silver,
    Black,
    Metal,
    Logo,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Link {
    pub body: &'static str,
    pub mesh: &'static str,
    pub material: RobotMaterial,
}

pub const LINKS: &[Link] = &[
    Link {
        body: "Trunk",
        mesh: "Trunk.STL",
        material: RobotMaterial::Silver,
    },
    Link {
        body: "Trunk",
        mesh: "K1logo.STL",
        material: RobotMaterial::Logo,
    },
    Link {
        body: "Head_1",
        mesh: "Head_1.STL",
        material: RobotMaterial::Black,
    },
    Link {
        body: "Head_2",
        mesh: "Head_2.STL",
        material: RobotMaterial::Black,
    },
    Link {
        body: "Left_Arm_1",
        mesh: "Left_Arm_1.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "Left_Arm_2",
        mesh: "Left_Arm_2.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "Left_Arm_3",
        mesh: "Left_Arm_3.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "left_hand_link",
        mesh: "Left_Arm_4.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "Right_Arm_1",
        mesh: "Right_Arm_1.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "Right_Arm_2",
        mesh: "Right_Arm_2.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "Right_Arm_3",
        mesh: "Right_Arm_3.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "right_hand_link",
        mesh: "Right_Arm_4.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "Left_Hip_Pitch",
        mesh: "Left_Hip_Pitch.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "Left_Hip_Roll",
        mesh: "Left_Hip_Roll.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "Left_Hip_Yaw",
        mesh: "Left_Hip_Yaw.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "Left_Shank",
        mesh: "Left_Shank.STL",
        material: RobotMaterial::Black,
    },
    Link {
        body: "Left_Ankle_Cross",
        mesh: "Left_Ankle_Cross.STL",
        material: RobotMaterial::Black,
    },
    Link {
        body: "left_foot_link",
        mesh: "Left_Foot.STL",
        material: RobotMaterial::Silver,
    },
    Link {
        body: "Right_Hip_Pitch",
        mesh: "Right_Hip_Pitch.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "Right_Hip_Roll",
        mesh: "Right_Hip_Roll.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "Right_Hip_Yaw",
        mesh: "Right_Hip_Yaw.STL",
        material: RobotMaterial::Metal,
    },
    Link {
        body: "Right_Shank",
        mesh: "Right_Shank.STL",
        material: RobotMaterial::Black,
    },
    Link {
        body: "Right_Ankle_Cross",
        mesh: "Right_Ankle_Cross.STL",
        material: RobotMaterial::Black,
    },
    Link {
        body: "right_foot_link",
        mesh: "Right_Foot.STL",
        material: RobotMaterial::Silver,
    },
];

#[cfg(test)]
mod tests {
    use super::*;
    use serde::de::DeserializeOwned;
    use std::{collections::BTreeSet, fmt::Debug};

    fn round_trip<T: Debug + PartialEq + Serialize + DeserializeOwned>(value: T) {
        let wire = serde_json::to_vec(&value).unwrap();
        assert_eq!(serde_json::from_slice::<T>(&wire).unwrap(), value);
    }

    #[test]
    fn v1_maps_each_visual_mesh_to_its_articulated_body() {
        assert_eq!(VISUAL_VERSION, 1);
        assert_eq!(LINKS.len(), 24);
        assert_eq!(
            LINKS.iter().map(|l| l.mesh).collect::<BTreeSet<_>>().len(),
            24
        );
        assert_eq!(
            LINKS.iter().map(|l| l.body).collect::<BTreeSet<_>>().len(),
            23
        );
        assert_eq!(LINKS[0].body, "Trunk");
        assert_eq!(LINKS[1].body, "Trunk");
        assert_eq!(LINKS[1].mesh, "K1logo.STL");
        assert_eq!(LINKS[7].body, "left_hand_link");
        assert_eq!(LINKS[17].body, "left_foot_link");
        assert_eq!(LINKS[23].body, "right_foot_link");
    }

    #[test]
    fn all_scene_edits_and_referee_commands_round_trip() {
        let pose = Pose {
            position_m: [1.0, -0.5, 0.1],
            orientation_xyzw: [0.0, 0.0, 1.0, 0.0],
        };
        let id = RobotId {
            team: TeamId::Opponents,
            number: 3,
        };
        for object in [ObjectId::Robot(id), ObjectId::Ball(23), ObjectId::Goal(1)] {
            round_trip(SceneEdit::Move {
                object,
                pose,
                clear_velocity: true,
            });
        }
        round_trip(SceneEdit::AddBall {
            pose,
            velocity_m_s: [1.2, 0.0, 0.0],
        });
        round_trip(SceneEdit::RemoveBall { id: 8 });
        round_trip(SceneEdit::ResetRobot { id });
        round_trip(Placement {
            id,
            pose,
            reposition: true,
            blocked: Some("Occupied".into()),
        });
        use RefereeCall::*;
        for command in [
            Enable(false),
            StopPlay,
            ResumePlay,
            Kickoff,
            Set,
            Whistle,
            BallFree,
            DroppedBall,
            FinishHalf,
            SecondHalf,
            RefereeTimeout,
            AddMinute,
            Goal(TeamId::Hulks),
            Timeout(id.team),
            Release(id),
        ] {
            round_trip(command);
        }
        for kind in super::Restart::ALL {
            round_trip(Restart(id.team, kind));
        }
        for kind in Penalty::ALL {
            round_trip(Penalize(id, kind));
        }
    }

    #[test]
    fn reject_invalid_poses_and_unknown_edit_fields() {
        for orientation_xyzw in [[0.0; 4], [f32::NAN; 4], [0.1, 0.2, 0.3, f32::INFINITY]] {
            let pose = Pose {
                orientation_xyzw,
                ..Default::default()
            };
            assert!(pose.validate().is_err());
        }
        let pose = Pose {
            position_m: [0.0, 0.0, f32::NAN],
            ..Default::default()
        };
        assert!(pose.validate().is_err());
        assert!(SceneEdit::RemoveBall { id: 0 }.validate().is_err());
        assert!(
            SceneEdit::ResetRobot {
                id: RobotId {
                    team: TeamId::Hulks,
                    number: 6
                },
            }
            .validate()
            .is_err()
        );
        assert!(
            SceneEdit::Move {
                object: ObjectId::Goal(2),
                pose: Pose::default(),
                clear_velocity: true,
            }
            .validate()
            .is_err()
        );
        assert!(
            serde_json::from_str::<SceneEdit>(r#"{"remove_ball":{"id":1,"entity":2}}"#).is_err()
        );
    }
}
