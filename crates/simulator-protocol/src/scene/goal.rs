//! Goal solids and net segments for MuJoCo and both 3D viewers. Positions
//! are in metres relative to the goal, rotations in MuJoCo wxyz order. The
//! cylinder/capsule axis before rotation is local +z.
use super::Field;

const SUPPORT_RADIUS: f64 = 0.01;
const NET_RADIUS: f64 = 0.001;

const IDENTITY: [f64; 4] = [1.0, 0.0, 0.0, 0.0];
const ALONG_X: [f64; 4] = [
    std::f64::consts::FRAC_1_SQRT_2,
    0.0,
    std::f64::consts::FRAC_1_SQRT_2,
    0.0,
];
const ALONG_Y: [f64; 4] = [
    std::f64::consts::FRAC_1_SQRT_2,
    std::f64::consts::FRAC_1_SQRT_2,
    0.0,
    0.0,
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GoalDimensions {
    pub inner_width: f64,
    pub post_diameter: f64,
    pub depth: f64,
    pub height: f64,
}

impl From<&Field> for GoalDimensions {
    fn from(dimensions: &Field) -> Self {
        Self {
            inner_width: f64::from(dimensions.goal_inner_width),
            post_diameter: f64::from(dimensions.goal_post_diameter),
            depth: f64::from(dimensions.goal_depth),
            height: f64::from(dimensions.goal_height),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GoalShape {
    Cylinder,
    Capsule,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GoalPrimitive {
    pub kind: GoalShape,
    pub radius: f64,
    pub half_length: f64,
    pub position: [f64; 3],
    pub rotation: [f64; 4],
    pub collides: bool,
}

pub fn goal_primitives(dimensions: GoalDimensions) -> Vec<GoalPrimitive> {
    let half_span = (dimensions.inner_width + dimensions.post_diameter) / 2.0;
    let post_radius = dimensions.post_diameter / 2.0;
    let mut parts = Vec::with_capacity(70);
    let mut add = |kind, radius, half_length, position, rotation, collides| {
        parts.push(GoalPrimitive {
            kind,
            radius,
            half_length,
            position,
            rotation,
            collides,
        });
    };

    for y in [-half_span, half_span] {
        add(
            GoalShape::Cylinder,
            SUPPORT_RADIUS,
            dimensions.height / 2.0,
            [-dimensions.depth, y, dimensions.height / 2.0],
            IDENTITY,
            true,
        );
    }
    for z in [SUPPORT_RADIUS, dimensions.height] {
        add(
            GoalShape::Capsule,
            SUPPORT_RADIUS,
            half_span,
            [-dimensions.depth, 0.0, z],
            ALONG_Y,
            true,
        );
    }
    for y in [-half_span, half_span] {
        for z in [SUPPORT_RADIUS, dimensions.height] {
            add(
                GoalShape::Cylinder,
                SUPPORT_RADIUS,
                dimensions.depth / 2.0,
                [-dimensions.depth / 2.0, y, z],
                ALONG_X,
                true,
            );
        }
    }
    for y in [-half_span, half_span] {
        add(
            GoalShape::Cylinder,
            post_radius,
            dimensions.height / 2.0,
            [0.0, y, dimensions.height / 2.0],
            IDENTITY,
            true,
        );
    }
    add(
        GoalShape::Capsule,
        post_radius,
        half_span,
        [0.0, 0.0, dimensions.height],
        ALONG_Y,
        true,
    );

    for index in 1..=15 {
        let y = -half_span + 2.0 * half_span * index as f64 / 16.0;
        add(
            GoalShape::Cylinder,
            NET_RADIUS,
            dimensions.height / 2.0,
            [-dimensions.depth, y, dimensions.height / 2.0],
            IDENTITY,
            false,
        );
    }
    for index in 2..=7 {
        let z = dimensions.height * index as f64 / 8.0;
        add(
            GoalShape::Cylinder,
            NET_RADIUS,
            half_span,
            [-dimensions.depth, 0.0, z],
            ALONG_Y,
            false,
        );
    }
    for y in [-half_span, half_span] {
        for index in 1..=4 {
            let x = -dimensions.depth + dimensions.depth * index as f64 / 4.0;
            add(
                GoalShape::Cylinder,
                NET_RADIUS,
                dimensions.height / 2.0,
                [x, y, dimensions.height / 2.0],
                IDENTITY,
                false,
            );
        }
        for index in 2..=7 {
            let z = dimensions.height * index as f64 / 8.0;
            add(
                GoalShape::Cylinder,
                NET_RADIUS,
                dimensions.depth / 2.0,
                [-dimensions.depth / 2.0, y, z],
                ALONG_X,
                false,
            );
        }
    }
    for index in 1..=3 {
        let x = -dimensions.depth + dimensions.depth * index as f64 / 4.0;
        add(
            GoalShape::Cylinder,
            NET_RADIUS,
            half_span,
            [x, 0.0, dimensions.height],
            ALONG_Y,
            false,
        );
    }
    for index in 1..=15 {
        let y = -half_span + 2.0 * half_span * index as f64 / 16.0;
        add(
            GoalShape::Cylinder,
            NET_RADIUS,
            dimensions.depth / 2.0,
            [-dimensions.depth / 2.0, y, dimensions.height],
            ALONG_X,
            false,
        );
    }

    debug_assert_eq!(parts.len(), 70);
    parts
}
