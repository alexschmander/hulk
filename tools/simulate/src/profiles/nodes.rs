use std::{future::Future, pin::Pin, sync::Arc, time::Duration};

use super::{Estimators, Profile};
use color_eyre::Result;
use ros_z::context::Context;

impl Profile {
    pub(crate) fn filtering(self) -> bool {
        self.estimators().filtering
    }
    pub(crate) fn body_state(self) -> bool {
        self.estimators().body_state
    }
    pub(crate) fn localization(self) -> bool {
        self.estimators().localization
    }
    pub(crate) fn detections(self) -> bool {
        self.filtering() || self.localization()
    }

    /// Real node groups launched for every robot, in launch order.
    pub(crate) fn node_groups(self) -> impl Iterator<Item = &'static NodeGroup> {
        NODE_GROUPS.iter().filter(move |group| {
            group
                .estimator
                .is_none_or(|estimator| estimator.enabled(self.estimators()))
        })
    }
    pub(crate) fn nodes(self) -> impl Iterator<Item = &'static NodeSpec> {
        self.node_groups().flat_map(|group| group.nodes)
    }

    /// Whether the simulator owns a reference's production topic in this profile.
    pub(crate) fn publishes(self, topic: &str) -> bool {
        REFERENCES
            .iter()
            .find(|reference| reference.topic == topic)
            .unwrap_or_else(|| panic!("{topic} is not a simulator reference"))
            .production(self)
            .is_some()
    }
}

#[derive(Clone, Copy)]
pub(crate) enum Estimator {
    Filtering,
    BodyState,
    Localization,
}
impl Estimator {
    pub fn enabled(self, estimators: Estimators) -> bool {
        match self {
            Self::Filtering => estimators.filtering,
            Self::BodyState => estimators.body_state,
            Self::Localization => estimators.localization,
        }
    }
}

pub(crate) struct NodeGroup {
    pub label: &'static str,
    /// None for the behavior, motion, protection and game/team stack that always runs.
    pub estimator: Option<Estimator>,
    pub nodes: &'static [NodeSpec],
}
const NODE_GROUPS: [NodeGroup; 5] = [
    NodeGroup {
        label: "Behavior, motion & hardware",
        estimator: None,
        nodes: COMMON,
    },
    NodeGroup {
        label: "HSL communication & game state",
        estimator: None,
        nodes: NETWORK,
    },
    NodeGroup {
        label: "Ball and obstacle filtering",
        estimator: Some(Estimator::Filtering),
        nodes: FILTERING,
    },
    NodeGroup {
        label: "Body state & odometry",
        estimator: Some(Estimator::BodyState),
        nodes: BODY_STATE,
    },
    NodeGroup {
        label: "Localization",
        estimator: Some(Estimator::Localization),
        nodes: LOCALIZATION,
    },
];

/// A physical reference declared under `ground_truth/`, published when observed.
pub(crate) struct ReferenceSpec {
    pub topic: &'static str,
    pub meaning: &'static str,
    production: Production,
}
#[derive(Clone, Copy)]
enum Production {
    /// Comparison only.
    Never,
    /// Ideal input while the corresponding real estimator is disabled.
    Unless(Estimator),
    /// Synthetic object observations needed by object filtering or localization.
    Detections,
    /// Synthetic camera motion needed by localization.
    VisualOdometry,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Supply {
    /// Truth replaces the output of a production node that does not run.
    Perfect,
    /// Simulated measurements stand in for perception that does not run.
    Synthetic,
}
impl ReferenceSpec {
    /// How the simulator also publishes this reference to its production topic, if at all.
    pub fn production(&self, profile: Profile) -> Option<Supply> {
        match self.production {
            Production::Unless(estimator) if !estimator.enabled(profile.estimators()) => {
                Some(Supply::Perfect)
            }
            Production::Detections if profile.detections() => Some(Supply::Synthetic),
            Production::VisualOdometry if profile.localization() => Some(Supply::Synthetic),
            _ => None,
        }
    }
}
macro_rules! references {
    ($($topic:literal: $production:expr, $meaning:literal;)*) => {
        &[$(ReferenceSpec { topic: $topic, meaning: $meaning, production: $production }),*]
    };
}
pub(crate) const REFERENCES: &[ReferenceSpec] = {
    use {Estimator::*, Production::*};
    references! {
        "localization/estimate": Unless(Localization), "Exact 3D robot pose";
        "ground_to_field": Never, "Exact planar field pose";
        "ball_filter/ball_position": Unless(Filtering), "First scene ball, whether visible or not";
        "visual_kick/ball_position": Unless(Filtering), "First scene ball, for visual kicks";
        "obstacles": Unless(Filtering), "Goal posts and every other robot";
        "robot_to_ground": Unless(BodyState), "Physical body/ground geometry";
        "ground_to_robot": Unless(BodyState), "Physical ground/body geometry";
        "robot_kinematics": Unless(BodyState), "MuJoCo link transforms";
        "support_foot_state": Unless(BodyState), "Support foot from physical contacts";
        "camera_matrix": Unless(BodyState), "Exact camera geometry and intrinsics";
        "camera_geometry": Unless(BodyState), "Exact body-relative camera geometry";
        "odometry/kinematic_delta": Unless(BodyState), "Planar motion between grounded samples";
        "inputs/odometry": Unless(BodyState), "Exact planar movement since the odometry origin";
        "detected_objects": Detections, "Visible objects as image boxes; the robot receives optional noise";
        "visual_odometry/current_left_camera_to_visual_odometer": VisualOdometry, "Accumulated camera motion, standing in for stereo VO";
        "balls": Never, "Every scene ball with a stable identity";
    }
};

type Runner =
    fn(Arc<Context>, Option<Duration>) -> Pin<Box<dyn Future<Output = Result<()>> + Send>>;
pub(crate) struct NodeSpec {
    pub name: &'static str,
    pub run: Runner,
}
macro_rules! nodes {
    (@session $node:ident) => { |ctx, _| $node::run_boxed(ctx.clone(), ctx.session().clone()) };
    (@run primary_state_filter) => { nodes!(@session primary_state_filter) };
    (@run hardware_interface) => { nodes!(@session hardware_interface) };
    (@run button_event_bridge) => { nodes!(@session button_event_bridge) };
    (@run low_state_bridge) => { nodes!(@session low_state_bridge) };
    (@run motion) => { motion::run_boxed_with_step_timeout };
    (@run $node:ident) => { |ctx, _| $node::run_boxed(ctx) };
    ($($node:ident),* $(,)?) => { &[$(NodeSpec { name: stringify!($node), run: nodes!(@run $node) }),*] };
}
const COMMON: &[NodeSpec] = nodes![
    led_handler,
    behavior_node,
    search_suggestor,
    ball_state_composer,
    rule_obstacle_composer,
    motion,
    motion_inference,
    hardware_interface,
    fall_detection,
    safe_pose_checker,
    button_event_bridge,
    button_event_handler,
    global_parameter_provider,
    low_state_bridge,
    whistle_filter,
    world_to_field_provider,
];
pub(crate) const NETWORK: &[NodeSpec] = nodes![
    message_handler,
    message_filter,
    game_controller_filter,
    game_controller_state_filter,
    primary_state_filter,
    player_states_receiver,
    team_ball_filter
];
const FILTERING: &[NodeSpec] = nodes![ball_filter, visual_kick_ball_selector, obstacle_filter];
const BODY_STATE: &[NodeSpec] = nodes![
    kinematics_provider,
    support_foot_estimator,
    ground_provider,
    camera_matrix_calculator,
    odometry
];
const LOCALIZATION: &[NodeSpec] = nodes![localization_3d];
