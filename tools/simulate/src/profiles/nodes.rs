use std::{future::Future, pin::Pin, sync::Arc};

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
        "ground_to_field": Unless(Localization), "Exact planar field pose";
        "ball_filter/ball_position": Unless(Filtering), "First scene ball, whether visible or not";
        "visual_kick/ball_position": Unless(Filtering), "First scene ball, for visual kicks";
        "obstacles": Unless(Filtering), "Goal posts and every other robot";
        "robot_to_ground": Unless(BodyState), "Physical body/ground geometry";
        "ground_to_robot": Unless(BodyState), "Physical ground/body geometry";
        "robot_kinematics": Unless(BodyState), "MuJoCo link transforms";
        "support_foot_state": Unless(BodyState), "Support foot from physical contacts";
        "camera_matrix": Unless(BodyState), "Exact camera geometry and intrinsics";
        "camera_geometry": Unless(BodyState), "Exact body-relative camera geometry";
        "inputs/odometry": Unless(BodyState), "Exact planar movement since the odometry origin";
        "detected_objects": Detections, "Visible objects as image boxes; the robot receives optional noise";
        "visual_odometry/current_left_camera_to_visual_odometer": VisualOdometry, "Accumulated camera motion, standing in for stereo VO";
        "visual_odometry/current_left_camera_to_previous_left_camera": VisualOdometry, "Exact camera-motion delta";
        "balls": Never, "Every scene ball with a stable identity";
    }
};

type Runner = fn(Arc<Context>) -> Pin<Box<dyn Future<Output = Result<()>> + Send>>;
pub(crate) struct NodeSpec {
    pub name: &'static str,
    pub run: Runner,
}
macro_rules! nodes {
    (@run primary_state_filter) => { |ctx| primary_state_filter::run_boxed(ctx.clone(), ctx.session().clone()) };
    (@run $node:ident) => { $node::run_boxed };
    ($($node:ident),* $(,)?) => { &[$(NodeSpec { name: stringify!($node), run: nodes!(@run $node) }),*] };
}
const COMMON: &[NodeSpec] = &[
    NodeSpec {
        name: "led_handler",
        run: led_handler::run_boxed,
    },
    NodeSpec {
        name: "behavior_node",
        run: behavior_node::run_boxed,
    },
    NodeSpec {
        name: "search_suggestor",
        run: search_suggestor::run_boxed,
    },
    NodeSpec {
        name: "ball_state_composer",
        run: ball_state_composer::run_boxed,
    },
    NodeSpec {
        name: "rule_obstacle_composer",
        run: rule_obstacle_composer::run_boxed,
    },
    NodeSpec {
        name: "motion",
        run: motion::run_boxed,
    },
    NodeSpec {
        name: "motion_inference",
        run: motion_inference::run_boxed,
    },
    NodeSpec {
        name: "hardware_interface",
        run: |ctx| hardware_interface::run_boxed(ctx.clone(), ctx.session().clone()),
    },
    NodeSpec {
        name: "fall_detection",
        run: fall_detection::run_boxed,
    },
    NodeSpec {
        name: "safe_pose_checker",
        run: safe_pose_checker::run_boxed,
    },
    NodeSpec {
        name: "button_event_bridge",
        run: |ctx| button_event_bridge::run_boxed(ctx.clone(), ctx.session().clone()),
    },
    NodeSpec {
        name: "button_event_handler",
        run: button_event_handler::run_boxed,
    },
    NodeSpec {
        name: "global_parameter_provider",
        run: global_parameter_provider::run_boxed,
    },
    NodeSpec {
        name: "low_state_bridge",
        run: |ctx| low_state_bridge::run_boxed(ctx.clone(), ctx.session().clone()),
    },
    NodeSpec {
        name: "whistle_filter",
        run: whistle_filter::run_boxed,
    },
    NodeSpec {
        name: "world_to_field_provider",
        run: world_to_field_provider::run_boxed,
    },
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
const LOCALIZATION: &[NodeSpec] = nodes![field_mark_association, localization_3d, localization_2d];
