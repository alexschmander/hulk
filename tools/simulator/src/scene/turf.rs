//! The playing surface: turf, lines and paved surroundings, with grass blades around a low camera.
use bevy::{
    asset::{RenderAssetUsages, embedded_asset},
    image::{ImageAddressMode, ImageSampler, ImageSamplerDescriptor},
    light::NotShadowCaster,
    pbr::{ExtendedMaterial, MaterialExtension},
    prelude::*,
    render::render_resource::{AsBindGroup, Extent3d, ShaderType, TextureDimension, TextureFormat},
    shader::ShaderRef,
};
use types::field_dimensions::FieldDimensions;

use super::{
    ReducedGraphics, ball::Ball, crowd::Random, mesh::MeshParts, robot::RobotFoot, stadium,
};
use crate::team::Team;

type TurfMaterial = ExtendedMaterial<StandardMaterial, TurfExtension>;

const BLADE_SPACING: f32 = 0.008;
const BLADE_HEIGHT: f32 = 0.030;
/// Every blade grows within this distance of the camera. Each ring around that disc doubles
/// the distance and the spacing, so blades stay equally dense on the screen.
const DENSE_RADIUS: f32 = 1.6;
const RINGS: u8 = 4;
/// Sectors out of view cost nothing.
const SECTORS: u8 = 8;
/// The camera height above which the texture of the ground alone shows the grass.
const HIGHEST: f32 = 5.0;
/// Matches `Turf::pressed` in turf.wesl.
const MAX_PRESSED: usize = 24;

/// The bands of one half between the halfway line, penalty area, goal area and goal line: how
/// long each is and how many mown stripes it holds, so that stripes end at the lines.
fn stripes(field: &FieldDimensions) -> [(f32, u8); 3] {
    const WIDTH: f32 = 1.1;
    [
        field.length / 2.0 - field.penalty_area_length,
        field.penalty_area_length - field.goal_box_area_length,
        field.goal_box_area_length,
    ]
    .map(|length| (length, (length / WIDTH).round().max(1.0) as u8))
}

/// Where the mown stripes of one half begin and end, from the halfway line to the goal line.
pub fn stripe_edges(field: &FieldDimensions) -> Vec<f32> {
    let mut edges = vec![0.0];
    let mut start = 0.0;
    for (length, count) in stripes(field) {
        edges.extend((1..=count).map(|i| start + length * f32::from(i) / f32::from(count)));
        start += length;
    }
    edges
}

#[derive(Asset, AsBindGroup, TypePath, Clone)]
struct TurfExtension {
    #[uniform(100)]
    turf: Turf,
    #[texture(101)]
    #[sampler(102)]
    grass: Handle<Image>,
}

#[derive(ShaderType, Clone)]
struct Turf {
    field: Vec4,
    areas: Vec4,
    marks: Vec4,
    blades: Vec4,
    stripes: Vec4,
    bowl: Vec4,
    pressed: [Vec4; MAX_PRESSED],
}

impl From<&FieldDimensions> for Turf {
    fn from(field: &FieldDimensions) -> Self {
        Self {
            field: Vec4::new(
                field.length / 2.0,
                field.width / 2.0,
                field.line_width,
                field.border_strip_width,
            ),
            areas: Vec4::new(
                field.penalty_area_length,
                field.penalty_area_width / 2.0,
                field.goal_box_area_length,
                field.goal_box_area_width / 2.0,
            ),
            marks: Vec4::new(
                field.penalty_marker_distance,
                field.penalty_marker_size,
                field.center_circle_diameter / 2.0,
                field.corner_arc_radius,
            ),
            blades: Vec4::new(BLADE_SPACING, BLADE_HEIGHT, DENSE_RADIUS, 0.0),
            stripes: Vec3::from(stripes(field).map(|(_, count)| f32::from(count))).extend(HIGHEST),
            bowl: (stadium::pitch_half_extent(field) + stadium::APRON)
                .extend(stadium::CORNER)
                .extend(0.0),
            pressed: [Vec4::ZERO; MAX_PRESSED],
        }
    }
}

impl MaterialExtension for TurfExtension {
    fn vertex_shader() -> ShaderRef {
        "embedded://simulator/scene/turf.wesl".into()
    }
    fn fragment_shader() -> ShaderRef {
        Self::vertex_shader()
    }
}

/// A sector of the blades around the camera, `scale` times as far apart as the closest ones.
#[derive(Component)]
struct Blades {
    scale: f32,
}

#[derive(Resource)]
struct Lawn {
    ground: Handle<TurfMaterial>,
    blades: Handle<TurfMaterial>,
    /// Recovering imprints of feet and balls.
    imprints: Vec<Vec4>,
}

pub struct TurfPlugin;

impl Plugin for TurfPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "turf.wesl");
        app.add_plugins(MaterialPlugin::<TurfMaterial>::default())
            .add_systems(Startup, spawn)
            .add_systems(PostUpdate, grow.before(TransformSystems::Propagate));
    }
}

fn spawn(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<TurfMaterial>>,
    mut images: ResMut<Assets<Image>>,
    team: Res<Team>,
) {
    let field = &team.configuration().field.dimensions;
    let material = TurfMaterial {
        base: StandardMaterial {
            // Drawn after opaque meshes, so parts below the stands cost nothing.
            alpha_mode: AlphaMode::Mask(0.0),
            ..default()
        },
        extension: TurfExtension {
            turf: field.into(),
            grass: images.add(grass_texture()),
        },
    };
    let half = stadium::ground_half_extent(field);
    let mut ground = Plane3d::default()
        .mesh()
        .size(half.x * 2.0, half.y * 2.0)
        .build();
    ground.insert_attribute(Mesh::ATTRIBUTE_UV_0, vec![[0.0, -1.0]; 4]);
    let plane = meshes.add(ground);
    let ground = materials.add(material.clone());
    commands.spawn((
        super::field::Ground,
        Mesh3d(plane),
        MeshMaterial3d(ground.clone()),
        NotShadowCaster,
    ));
    let blades = materials.add(TurfMaterial {
        base: StandardMaterial {
            cull_mode: None,
            ..default()
        },
        ..material
    });
    for sector in 0..SECTORS {
        // Rings overlap a little, because each one follows the camera in its own steps.
        let disc = meshes.add(blade_mesh(sector, 0.0));
        let ring = meshes.add(blade_mesh(sector, 0.46));
        for level in 0..=RINGS {
            commands.spawn((
                Blades {
                    scale: f32::from(1u8 << level),
                },
                Mesh3d(if level == 0 { &disc } else { &ring }.clone()),
                MeshMaterial3d(blades.clone()),
                Transform::default(),
                Visibility::Hidden,
                NotShadowCaster,
            ));
        }
    }
    commands.insert_resource(Lawn {
        ground,
        blades,
        imprints: Vec::new(),
    });
}

/// Blades of one sector, from `inner` to 1 times the dense radius. Every blade starts on its
/// grid cell; the vertex shader shapes it from the world position.
fn blade_mesh(sector: u8, inner: f32) -> Mesh {
    let outer = DENSE_RADIUS / BLADE_SPACING;
    let cells = outer as i32;
    let mut blades = MeshParts::default();
    for x in -cells..=cells {
        for z in -cells..=cells {
            let cell = Vec2::new(x as f32, z as f32);
            let turn = cell.to_angle() / std::f32::consts::TAU + 0.5;
            if (turn * f32::from(SECTORS)) as u8 % SECTORS != sector
                || !(inner * outer..=outer).contains(&cell.length())
            {
                continue;
            }
            blades.triangles([0, 1, 2, 2, 1, 3, 2, 3, 4]);
            let root = cell * BLADE_SPACING;
            blades.positions.extend([Vec3::new(root.x, 0.0, root.y); 5]);
            let outline = [
                (-1.0, 0.0),
                (1.0, 0.0),
                (-1.0, 0.55),
                (1.0, 0.55),
                (0.0, 1.0),
            ];
            blades.uvs.extend(outline.map(Vec2::from));
        }
    }
    blades.normals = vec![Vec3::Y; blades.positions.len()];
    blades.finish()
}

/// A tile of lawn seen from above. Red holds the brightness of its blades, green their tint and
/// blue noise with detail at every size. Mipmaps keep all of it calm in the distance.
fn grass_texture() -> Image {
    const SIZE: usize = 1024;
    const BLADES: u32 = 30_000;
    let mut random = Random(7);
    let wrap = |value: f32| (value.rem_euclid(1.0) * SIZE as f32) as usize % SIZE;
    let mut texels = vec![Vec3::new(0.16, 0.5, 0.0); SIZE * SIZE];

    // Later blades lie on top and catch more light.
    for blade in 0..BLADES {
        let layer = blade as f32 / BLADES as f32;
        let root = Vec2::new(random.next(), random.next());
        // Mowing combs most of them along the stripes.
        let angle = std::f32::consts::FRAC_PI_2
            + std::f32::consts::TAU * (random.next() - 0.5) * random.next();
        let along = Vec2::from_angle(angle) * (0.012 + 0.016 * random.next());
        let brightness = (0.3 + 0.7 * layer) * (0.7 + 0.6 * random.next());
        let tint = random.next();
        for step in 0..32u8 {
            let t = f32::from(step) / 31.0;
            let half_width = 0.0017 * (1.0 - t * 0.8);
            for side in -2..=2i8 {
                let offset = along.normalize().perp() * half_width * f32::from(side) / 2.0;
                let point = root + along * t + offset;
                texels[wrap(point.y) * SIZE + wrap(point.x)] =
                    Vec3::new(brightness * (0.45 + 0.55 * t), tint, 0.0);
            }
        }
    }
    for cells in [8, 16, 32, 64, 128, 256, 512] {
        let lattice: Vec<f32> = (0..cells * cells).map(|_| random.next() - 0.5).collect();
        let at = |x: usize, y: usize| lattice[y % cells * cells + x % cells];
        let step = SIZE / cells;
        for (index, texel) in texels.iter_mut().enumerate() {
            let (x, y) = (index % SIZE, index / SIZE);
            let ease = |t: f32| t * t * (3.0 - 2.0 * t);
            let [u, v] = [x, y].map(|value| ease((value % step) as f32 / step as f32));
            let (x, y) = (x / step, y / step);
            texel.z += at(x, y)
                .lerp(at(x + 1, y), u)
                .lerp(at(x, y + 1).lerp(at(x + 1, y + 1), u), v);
        }
    }
    let mean = texels.iter().sum::<Vec3>() / texels.len() as f32;
    for texel in &mut texels {
        *texel = Vec3::new(
            texel.x * 0.4 / mean.x,
            texel.y - mean.y + 0.5,
            texel.z * 0.33 + 0.5,
        );
    }

    let mut data = Vec::with_capacity(SIZE * SIZE * 6);
    let mut size = SIZE;
    loop {
        data.extend(
            texels
                .iter()
                .flat_map(|texel| texel.extend(1.0).to_array())
                .map(|value| (value.clamp(0.0, 1.0) * 255.0).round() as u8),
        );
        if size == 1 {
            break;
        }
        let half = size / 2;
        texels = (0..half * half)
            .map(|index| {
                let corner = index / half * 2 * size + index % half * 2;
                (texels[corner]
                    + texels[corner + 1]
                    + texels[corner + size]
                    + texels[corner + size + 1])
                    / 4.0
            })
            .collect();
        size = half;
    }
    let mut image = Image::new_uninit(
        Extent3d {
            width: SIZE as u32,
            height: SIZE as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        TextureFormat::Rgba8Unorm,
        RenderAssetUsages::RENDER_WORLD,
    );
    image.texture_descriptor.mip_level_count = SIZE.ilog2() + 1;
    image.data = Some(data);
    image.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
        address_mode_u: ImageAddressMode::Repeat,
        address_mode_v: ImageAddressMode::Repeat,
        anisotropy_clamp: 16,
        ..ImageSamplerDescriptor::linear()
    });
    image
}

/// Keep the blades around a low camera and press them down where robots and balls touch them.
#[allow(clippy::type_complexity)]
fn grow(
    camera: Single<&Transform, (With<Camera3d>, Without<Blades>)>,
    mut blades: Query<(&Blades, &mut Transform, &mut Visibility), Without<Camera3d>>,
    contacts: Query<&Transform, (Or<(With<Ball>, With<RobotFoot>)>, Without<Blades>)>,
    mut lawn: ResMut<Lawn>,
    (reduced, venue): (Res<ReducedGraphics>, Res<super::field::Venue>),
    mut materials: ResMut<Assets<TurfMaterial>>,
    time: Res<Time>,
) {
    if venue.is_changed() {
        for handle in [&lawn.ground, &lawn.blades] {
            if let Some(mut material) = materials.get_mut(handle) {
                material.extension.turf.bowl.w =
                    f32::from(*venue == super::field::Venue::CaptureWithTurf);
            }
        }
    }
    let eye = camera.translation;
    // The ground is darker below blades. Without any, they end just above it.
    let highest = if reduced.0 { 0.001 } else { HIGHEST };
    let changed = materials
        .get(&lawn.ground)
        .is_some_and(|material| material.extension.turf.stripes.w != highest);
    if changed && let Some(mut material) = materials.get_mut(&lawn.ground) {
        material.extension.turf.stripes.w = highest;
    }
    let visible = eye.y < highest && *venue != super::field::Venue::Capture;
    for (Blades { scale }, mut transform, mut visibility) in &mut blades {
        visibility.set_if_neq(if visible {
            Visibility::Visible
        } else {
            Visibility::Hidden
        });
        let spacing = BLADE_SPACING * scale;
        transform.set_if_neq(
            Transform::from_translation((eye.with_y(0.0) / spacing).round() * spacing)
                .with_scale(Vec3::splat(*scale)),
        );
    }
    if !visible {
        lawn.imprints.clear();
        return;
    }

    // Fresh contacts replace the imprint below them; older ones recover within two seconds.
    let recovery = time.delta_secs() * 0.5;
    lawn.imprints.retain_mut(|imprint| {
        imprint.w -= recovery;
        imprint.w > 0.0
    });
    for contact in &contacts {
        let position = contact.translation;
        // Farther away nobody sees them.
        if position.y > 0.2 || position.distance(eye) > 6.0 {
            continue;
        }
        lawn.imprints
            .retain(|imprint| imprint.xz().distance(position.xz()) > 0.06);
        lawn.imprints.push(position.extend(1.0));
    }
    let excess = lawn.imprints.len().saturating_sub(MAX_PRESSED);
    lawn.imprints.drain(..excess);
    let mut pressed = [Vec4::ZERO; MAX_PRESSED];
    pressed[..lawn.imprints.len()].copy_from_slice(&lawn.imprints);
    // Touching the material uploads it again, so leave it alone while nothing moves.
    let changed = materials
        .get(&lawn.blades)
        .is_some_and(|material| material.extension.turf.pressed != pressed);
    if changed && let Some(mut material) = materials.get_mut(&lawn.blades) {
        material.extension.turf.pressed = pressed;
        material.extension.turf.blades.w = lawn.imprints.len() as f32;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stripes_end_at_the_field_lines() {
        for (length, penalty_area, goal_area) in
            [(22.0, 3.5, 1.0), (14.0, 3.0, 1.0), (8.98, 1.66, 0.61)]
        {
            let field = FieldDimensions {
                length,
                penalty_area_length: penalty_area,
                goal_box_area_length: goal_area,
                ..FieldDimensions::SPL_2025
            };
            let edges = stripe_edges(&field);
            let goal_line = length / 2.0;
            for line in [
                0.0,
                goal_line - penalty_area,
                goal_line - goal_area,
                goal_line,
            ] {
                assert!(edges.iter().any(|edge| (edge - line).abs() < 1e-4));
            }
            assert!(edges.windows(2).all(|edge| edge[1] - edge[0] > 0.5));
        }
    }
}
