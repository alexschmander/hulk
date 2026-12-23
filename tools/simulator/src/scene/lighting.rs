//! Captured diffuse light and moving contact shadows for the spectator view.
use std::path::Path;

use super::{ball::Ball, field::Venue, robot::RobotFoot};
use crate::team::Team;
use bevy::{
    asset::RenderAssetUsages,
    image::ImageSampler,
    light::{EnvironmentMapLight, IrradianceVolume},
    prelude::*,
};
use color_eyre::{
    Result,
    eyre::{WrapErr, ensure},
};
use eframe::{egui, wgpu};

pub(crate) struct Lighting {
    diffuse: Image,
    specular: Image,
}

#[derive(Resource)]
struct Reflection(EnvironmentMapLight);

pub(super) fn load(manifest: &Path, capture_hash: &[u8; 32]) -> Result<Option<Lighting>> {
    let path = manifest.with_extension("irradiance");
    if !path.try_exists()? {
        return Ok(None);
    }
    let mut bytes = std::fs::read(&path).wrap_err_with(|| format!("Reading {}", path.display()))?;
    // bake_lighting.py packs six RGBA8 faces per cell, prefixed with the PLY digest.
    let size = wgpu::Extent3d {
        width: 48,
        height: 8 * 2,
        depth_or_array_layers: 36 * 3,
    };
    const DIFFUSE_BYTES: usize = 48 * 8 * 36 * 6 * 4;
    ensure!(
        bytes.len() == 32 + DIFFUSE_BYTES + 64 * 64 * 6 * 8,
        "Invalid irradiance volume size for {}",
        path.display()
    );
    ensure!(
        &bytes[..32] == capture_hash,
        "Lighting belongs to another capture. Rebuild {}",
        path.display()
    );
    bytes.drain(..32);
    let mut specular = Image::new(
        wgpu::Extent3d {
            width: 64,
            height: 64,
            depth_or_array_layers: 6,
        },
        wgpu::TextureDimension::D2,
        bytes.split_off(DIFFUSE_BYTES),
        wgpu::TextureFormat::Rgba16Float,
        RenderAssetUsages::default(),
    );
    specular.texture_view_descriptor = Some(bevy::render::render_resource::TextureViewDescriptor {
        dimension: Some(wgpu::TextureViewDimension::Cube),
        ..default()
    });
    specular.sampler = ImageSampler::linear();
    let mut image = Image::new(
        size,
        wgpu::TextureDimension::D3,
        bytes,
        wgpu::TextureFormat::Rgba8Unorm,
        RenderAssetUsages::default(),
    );
    image.sampler = ImageSampler::linear();
    Ok(Some(Lighting {
        diffuse: image,
        specular,
    }))
}

pub(crate) fn install(app: &mut App, lighting: Lighting) {
    let dimensions = app
        .world()
        .resource::<Team>()
        .configuration()
        .field
        .dimensions;
    let mut images = app.world_mut().resource_mut::<Assets<Image>>();
    let voxels = images.add(lighting.diffuse);
    let reflection = images.add(lighting.specular);
    // Bevy uses the volume for diffuse and the view cubemap for specular.
    app.insert_resource(Reflection(EnvironmentMapLight {
        diffuse_map: reflection.clone(),
        specular_map: reflection,
        intensity: 4000.,
        ..default()
    }));
    app.world_mut().spawn((
        // The turf lies on y=0. Keep it inside the probe, off the lower boundary.
        Transform::from_xyz(0., 0.98, 0.).with_scale(Vec3::new(
            dimensions.length + 2.,
            2.,
            dimensions.width + 2.,
        )),
        IrradianceVolume {
            voxels,
            intensity: 2900.,
            ..default()
        },
    ));
    app.add_systems(Update, switch_lighting);
}

fn switch_lighting(
    venue: Res<Venue>,
    mut camera: Single<&mut EnvironmentMapLight, With<Camera3d>>,
    reflection: Res<Reflection>,
    mut probes: Query<&mut Visibility, With<IrradianceVolume>>,
    mut light: Single<(&mut DirectionalLight, &mut Transform)>,
    mut stadium: Local<Option<(EnvironmentMapLight, DirectionalLight, Transform)>>,
) {
    if !venue.is_changed() {
        return;
    }
    // Preserve the stadium's gradient, warm sunlight and shadow settings.
    let (sun, transform) = &mut *light;
    let (gradient, sunlight, direction) =
        stadium.get_or_insert_with(|| ((**camera).clone(), **sun, **transform));
    let captured = *venue != Venue::Stadium;
    for mut volume in &mut probes {
        *volume = if captured {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        };
    }
    **camera = if captured {
        reflection.0.clone()
    } else {
        gradient.clone()
    };
    **sun = *sunlight;
    **transform = *direction;
    if captured {
        sun.illuminance = 1800.;
        sun.color = Color::WHITE;
        sun.shadow_maps_enabled = *venue == Venue::CaptureWithTurf;
        if sun.shadow_maps_enabled {
            // Light the grass from above, avoiding the stadium's long sunset shadows.
            **transform = Transform::from_xyz(-0.2, 1., 0.15).looking_at(Vec3::ZERO, Vec3::Y);
        }
    }
}

fn contact_alpha(clearance: f32) -> f32 {
    // FloorShadows._contact fades occlusion to zero over eight centimetres.
    (1. - clearance.clamp(0., 0.08) / 0.08).powi(2)
}

// Composite onto the captured turf before Bevy paints the opaque actors.
pub(super) fn contacts(world: &mut World, clip: Mat4, rect: egui::Rect) -> egui::Shape {
    let radius = world
        .resource::<Team>()
        .configuration()
        .field
        .dimensions
        .ball_radius;
    let mut mesh = egui::Mesh::default();
    let mut actors=world.query_filtered::<(&GlobalTransform, &Visibility, Has<Ball>),Or<(With<RobotFoot>, With<Ball>)>>();
    for (pose, visibility, ball) in actors.iter(world) {
        if *visibility == Visibility::Hidden {
            continue;
        }
        let (center, along, across) = if ball {
            (
                pose.translation() - radius * Vec3::Y,
                Vec3::X * radius,
                Vec3::Z * radius,
            )
        } else {
            // Centre and half extents of the K1 sole in k1_robot.xml.
            (
                pose.transform_point(Vec3::new(0.026, -0.038, 0.)),
                pose.rotation() * Vec3::X * 0.09,
                pose.rotation() * Vec3::Z * 0.035,
            )
        };
        let strength = contact_alpha(center.y);
        if strength <= 0. {
            continue;
        }
        let project = |point: Vec3| {
            let p = clip * Vec4::new(point.x, 0., point.z, 1.);
            (p.w > 0.01).then(|| {
                rect.center() + egui::vec2(p.x * rect.width(), -p.y * rect.height()) * (0.5 / p.w)
            })
        };
        let Some(origin) = project(center) else {
            continue;
        };
        let first = mesh.vertices.len() as u32;
        mesh.colored_vertex(
            origin,
            egui::Color32::from_black_alpha((170. * strength) as u8),
        );
        const SEGMENTS: u32 = 20;
        for i in 0..SEGMENTS {
            let (s, c) = (std::f32::consts::TAU * i as f32 / SEGMENTS as f32).sin_cos();
            let ray = along * c + across * s;
            let Some(edge) = project(center + ray * 1.95) else {
                break;
            };
            let Some(inner) = project(center + ray * 0.9) else {
                break;
            };
            mesh.colored_vertex(
                inner,
                egui::Color32::from_black_alpha((98. * strength) as u8),
            );
            mesh.colored_vertex(edge, egui::Color32::TRANSPARENT);
        }
        if mesh.vertices.len() as u32 != first + 1 + 2 * SEGMENTS {
            mesh.vertices.truncate(first as usize);
            continue;
        }
        for i in 0..SEGMENTS {
            let a = first + 1 + 2 * i;
            let b = first + 1 + 2 * ((i + 1) % SEGMENTS);
            mesh.add_triangle(first, a, b);
            mesh.add_triangle(a, b, b + 1);
            mesh.add_triangle(a, a + 1, b + 1);
        }
    }
    egui::Shape::mesh(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn contact_fades_with_clearance() {
        assert_eq!(contact_alpha(-0.02), 1.);
        assert_eq!(contact_alpha(0.04), 0.25);
        assert_eq!(contact_alpha(0.08), 0.);
        assert_eq!(contact_alpha(0.15), 0.);
    }

    #[test]
    fn baked_lighting_is_optional_and_bound_to_the_capture() {
        let temp = tempfile::tempdir().unwrap();
        let path = temp.path().join("lab.json");
        assert!(load(&path, &[0; 32]).unwrap().is_none());
        let file = path.with_extension("irradiance");
        std::fs::write(&file, [0; 32]).unwrap();
        assert!(load(&path, &[0; 32]).is_err());
        std::fs::write(&file, vec![0; 528416]).unwrap();
        assert!(load(&path, &[1; 32]).is_err());
        let lights = load(&path, &[0; 32]).unwrap().unwrap();
        assert_eq!(
            lights.diffuse.texture_descriptor.size.depth_or_array_layers,
            108
        );
        assert_eq!(
            lights
                .specular
                .texture_descriptor
                .size
                .depth_or_array_layers,
            6
        );
    }
}
