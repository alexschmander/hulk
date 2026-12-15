use serde::{Deserialize, Serialize};

/// Presets retain their saved names; custom selections enable estimators independently.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Profile {
    #[default]
    MotionBehavior,
    Filtering,
    BodyStateOdometry,
    Localization,
    Custom(Estimators),
}

impl Profile {
    pub const PRESETS: [Self; 4] = [
        Self::MotionBehavior,
        Self::Filtering,
        Self::BodyStateOdometry,
        Self::Localization,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::MotionBehavior => "Motion & behavior",
            Self::Filtering => "Ball and obstacle filtering",
            Self::BodyStateOdometry => "Body state & odometry",
            Self::Localization => "Localization",
            Self::Custom(_) => "Custom",
        }
    }

    pub fn description(self) -> &'static str {
        match self {
            Self::MotionBehavior => "Perfect ball, obstacles, body geometry and field pose.",
            Self::Filtering => {
                "Real ball and obstacle filters; perfect body geometry, odometry and field pose."
            }
            Self::BodyStateOdometry => {
                "Real body estimation and odometry; perfect field pose and synthetic detections."
            }
            Self::Localization => {
                "Real localization from synthetic detections and camera motion; no images required."
            }
            Self::Custom(_) => "Independent estimators; disabled groups receive simulator truth.",
        }
    }

    pub fn estimators(self) -> Estimators {
        match self {
            Self::MotionBehavior => Estimators::default(),
            Self::Filtering => Estimators {
                filtering: true,
                ..Default::default()
            },
            Self::BodyStateOdometry => Estimators {
                filtering: true,
                body_state: true,
                localization: false,
            },
            Self::Localization => Estimators {
                filtering: true,
                body_state: true,
                localization: true,
            },
            Self::Custom(estimators) => estimators,
        }
    }

    /// Reuse a preset name whenever the effective selection matches it.
    pub fn from_estimators(estimators: Estimators) -> Self {
        Self::PRESETS
            .into_iter()
            .find(|preset| preset.estimators() == estimators)
            .unwrap_or(Self::Custom(estimators))
    }
}

/// Real estimation pipelines. Disabled pipelines are replaced at their output topics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Estimators {
    pub filtering: bool,
    pub body_state: bool,
    pub localization: bool,
}

#[cfg(feature = "robot")]
mod nodes;
#[cfg(feature = "robot")]
pub(crate) use nodes::*;

#[cfg(all(test, feature = "robot"))]
pub(crate) fn test_profiles() -> [Profile; 8] {
    std::array::from_fn(|bits| {
        Profile::from_estimators(Estimators {
            filtering: bits & 1 != 0,
            body_state: bits & 2 != 0,
            localization: bits & 4 != 0,
        })
    })
}

#[cfg(all(test, feature = "robot"))]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn presets_are_cumulative_and_keep_all_common_nodes() {
        let mut previous = HashSet::new();
        for (profile, count) in Profile::PRESETS.into_iter().zip([23, 26, 31, 34]) {
            let names: HashSet<_> = profile.nodes().map(|node| node.name).collect();
            assert_eq!(names.len(), count);
            assert!(previous.is_subset(&names));
            for required in [
                "low_state_bridge",
                "led_handler",
                "whistle_filter",
                "world_to_field_provider",
                "message_handler",
                "button_event_handler",
                "search_suggestor",
            ] {
                assert!(names.contains(required));
            }
            previous = names;
        }
    }

    #[test]
    fn all_estimator_combinations_preserve_production_owners() {
        let names: HashSet<_> = REFERENCES.iter().map(|reference| reference.topic).collect();
        assert_eq!(names.len(), REFERENCES.len());
        for profile in test_profiles() {
            for (topics, perfect) in [
                (
                    &[
                        "ball_filter/ball_position",
                        "visual_kick/ball_position",
                        "obstacles",
                    ][..],
                    !profile.filtering(),
                ),
                (
                    &[
                        "robot_to_ground",
                        "ground_to_robot",
                        "robot_kinematics",
                        "support_foot_state",
                        "camera_matrix",
                        "camera_geometry",
                        "inputs/odometry",
                    ],
                    !profile.body_state(),
                ),
                (&["ground_to_field"], !profile.localization()),
            ] {
                for topic in topics {
                    assert_eq!(profile.publishes(topic), perfect, "{profile:?}: {topic}");
                }
            }
            assert_eq!(
                profile.publishes("detected_objects"),
                profile.filtering() || profile.localization()
            );
            assert_eq!(
                profile.publishes("visual_odometry/current_left_camera_to_visual_odometer"),
                profile.localization()
            );
            assert!(!profile.publishes("balls"));
            assert_eq!(
                profile.publishes("visual_odometry/current_left_camera_to_previous_left_camera"),
                profile.localization()
            );
            let nodes: Vec<_> = profile.nodes().map(|node| node.name).collect();
            assert_eq!(nodes.iter().collect::<HashSet<_>>().len(), nodes.len());
            assert!(nodes.contains(&"search_suggestor"));
            for (node, expected) in [
                ("ball_filter", profile.filtering()),
                ("visual_kick_ball_selector", profile.filtering()),
                ("obstacle_filter", profile.filtering()),
                ("kinematics_provider", profile.body_state()),
                ("support_foot_estimator", profile.body_state()),
                ("ground_provider", profile.body_state()),
                ("camera_matrix_calculator", profile.body_state()),
                ("odometry", profile.body_state()),
                ("field_mark_association", profile.localization()),
                ("localization_3d", profile.localization()),
                ("localization_2d", profile.localization()),
            ] {
                assert_eq!(nodes.contains(&node), expected, "{profile:?}: {node}");
            }
        }
    }
    #[test]
    fn preset_serialization_stays_compatible_and_custom_choices_round_trip() {
        for (profile, name) in Profile::PRESETS.into_iter().zip([
            "motion_behavior",
            "filtering",
            "body_state_odometry",
            "localization",
        ]) {
            let saved = serde_json::Value::String(name.into());
            assert_eq!(serde_json::to_value(profile).unwrap(), saved);
            assert_eq!(serde_json::from_value::<Profile>(saved).unwrap(), profile);
            assert_eq!(Profile::from_estimators(profile.estimators()), profile);
        }
        for profile in test_profiles() {
            assert_eq!(
                serde_json::from_value::<Profile>(serde_json::to_value(profile).unwrap()).unwrap(),
                profile
            );
        }
    }
}
