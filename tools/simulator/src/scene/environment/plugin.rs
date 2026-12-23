//! Native Bevy transparent pass. Use the same decoded PLY and roof mask as the viewer.
use super::*;
use crate::scene::field::Venue;
use bevy_gaussian_splatting::{
    CloudSettings, GaussianCamera, GaussianSplattingPlugin, PlanarGaussian3d,
    PlanarGaussian3dHandle, SphericalHarmonicCoefficients,
    gaussian::{f32::ScaleOpacity, settings::DrawMode},
    sort::SortConfig,
};
use wgpu_3dgs_viewer::core::PlyGaussianPod;

pub(super) struct Clouds {
    pose: Transform,
    parts: Vec<PlanarGaussian3d>,
}

impl Clouds {
    pub(super) fn new(
        data: Vec<PlyGaussianPod>,
        pose: Transform,
        cutaway: &[u8],
        limits: &wgpu::Limits,
    ) -> Result<Self> {
        ensure!(
            limits
                .max_compute_invocations_per_workgroup
                .min(limits.max_compute_workgroup_size_x)
                >= 1024,
            "Bevy radix sort requires 1024 threads per workgroup"
        );
        let capacity = limits
            .max_storage_buffer_binding_size
            .min(limits.max_buffer_size) as usize
            / size_of::<SphericalHarmonicCoefficients>();
        ensure!(capacity > 0, "Insufficient GPU storage for SH3");
        let mut parts = Vec::new();
        // The plugin sorts each storage binding independently. Keep each
        // partition spatially contiguous to limit cross-cloud blending errors.
        let chunk_size = data.len().div_ceil(data.len().div_ceil(capacity));
        let mut order: Vec<_> = (0..data.len()).collect();
        let mut remaining = order.as_mut_slice();
        while remaining.len() > chunk_size {
            let field_x = |i: usize| pose.transform_point(Vec3::from(data[i].pos)).x;
            remaining
                .select_nth_unstable_by(chunk_size, |&a, &b| field_x(a).total_cmp(&field_x(b)));
            remaining = &mut remaining[chunk_size..];
        }
        for chunk in order.chunks(chunk_size) {
            let mut cloud = PlanarGaussian3d {
                position_visibility: Vec::with_capacity(chunk.len()),
                spherical_harmonic: Vec::with_capacity(chunk.len()),
                rotation: Vec::with_capacity(chunk.len()),
                scale_opacity: Vec::with_capacity(chunk.len()),
            };
            for &index in chunk {
                let g = &data[index];
                let visible = cutaway[index / 8] & (1 << (index % 8)) == 0;
                let [x, y, z] = g.pos;
                cloud
                    .position_visibility
                    .push([x, y, z, if visible { 1. } else { 0. }].into());
                cloud.rotation.push(
                    Vec4::from(g.rot)
                        .try_normalize()
                        .unwrap_or(Vec4::X)
                        .to_array()
                        .into(),
                );
                cloud.scale_opacity.push(ScaleOpacity {
                    scale: g.scale.map(f32::exp),
                    opacity: 1. / (1. + (-g.alpha).exp()),
                });
                let mut sh = SphericalHarmonicCoefficients::default();
                sh.coefficients[..3].copy_from_slice(&g.color);
                for (i, value) in g.sh.iter().enumerate() {
                    sh.set((1 + i % 15) * 3 + i / 15, *value);
                }
                cloud.spherical_harmonic.push(sh);
            }
            parts.push(cloud);
        }
        Ok(Self { pose, parts })
    }

    pub(super) fn spawn(&mut self, app: &mut App, exterior: bool) {
        for part in self.parts.drain(..) {
            let handle = app
                .world_mut()
                .resource_mut::<Assets<PlanarGaussian3d>>()
                .add(part);
            app.world_mut().spawn((
                PlanarGaussian3dHandle(handle),
                CloudSettings::default(),
                self.pose,
                CaptureSide(exterior),
            ));
        }
    }
}

#[derive(Component)]
struct CaptureSide(bool);

pub(super) fn install(app: &mut App, plane: Option<Vec4>) {
    app.add_plugins(GaussianSplattingPlugin)
        .insert_resource(SortConfig { period_ms: 0 })
        .insert_resource(ExteriorPlane(plane))
        .add_systems(PostStartup, setup_camera)
        .add_systems(Update, select_capture);
}

#[derive(Resource)]
struct ExteriorPlane(Option<Vec4>);

fn setup_camera(mut commands: Commands, camera: Single<Entity, With<Camera3d>>) {
    commands.entity(*camera).insert(GaussianCamera::default());
}

fn select_capture(
    camera: Single<&Transform, With<Camera3d>>,
    venue: Res<Venue>,
    plane: Res<ExteriorPlane>,
    mut clouds: Query<(&CaptureSide, &mut Visibility, &mut CloudSettings)>,
) {
    let position = camera.translation;
    let exterior = plane.0.is_some_and(|p| outside(p, position));
    for (side, mut visibility, mut settings) in &mut clouds {
        *visibility = if *venue == Venue::Capture && side.0 == exterior {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
        settings.draw_mode = if position.y > 2.5 {
            DrawMode::Selected
        } else {
            DrawMode::All
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spatial_split_preserves_sh_rotation_opacity_and_cutaway() {
        let gaussian = |x| PlyGaussianPod {
            pos: [x, 0., 0.],
            normal: [0.; 3],
            rot: [2., 0., 0., 0.],
            scale: [0.; 3],
            alpha: 0.,
            color: [x, 2., 3.],
            sh: std::array::from_fn(|i| i as f32),
        };
        let limits = wgpu::Limits {
            max_storage_buffer_binding_size: 2 * size_of::<SphericalHarmonicCoefficients>() as u64,
            max_compute_invocations_per_workgroup: 1024,
            max_compute_workgroup_size_x: 1024,
            ..default()
        };
        let data = vec![gaussian(4.), gaussian(1.), gaussian(3.), gaussian(2.)];
        let clouds = Clouds::new(data, Transform::IDENTITY, &[1], &limits).unwrap();
        assert_eq!(clouds.parts.len(), 2);
        for (i, part) in clouds.parts.iter().enumerate() {
            assert_eq!(part.position_visibility.len(), 2);
            for (j, point) in part.position_visibility.iter().enumerate() {
                let x = point.position[0];
                assert_eq!(x > 2., i == 1);
                assert_eq!(point.visibility == 0., x == 4.);
                let sh = &part.spherical_harmonic[j].coefficients;
                assert_eq!(sh[..6], [x, 2., 3., 0., 15., 30.]);
                assert_eq!(sh[45..], [14., 29., 44.]);
                assert_eq!(part.scale_opacity[j].opacity, 0.5);
                assert_eq!(part.scale_opacity[j].scale, [1.; 3]);
                assert_eq!(part.rotation[j].rotation, [1., 0., 0., 0.]);
            }
        }
    }
}
