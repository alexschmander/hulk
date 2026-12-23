//! Draw the original R4 captures with the same wgpu device as the Bevy widget.
use bevy::prelude::*;
use color_eyre::{
    Result,
    eyre::{Context, ensure},
};
use eframe::{egui, egui_wgpu::RenderState, wgpu};
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::{
    fs::File,
    io::{self, BufReader, Read, Seek},
    path::{Path, PathBuf},
    sync::atomic::{AtomicBool, Ordering},
};
use wgpu_3dgs_viewer::{
    CameraPod, Viewer,
    core::{
        BufferWrapper, Gaussian, GaussianMaxStdDev, GaussianPod,
        GaussianPodWithShHalfCov3dSingleConfigs as Splat,
        GaussianPodWithShNorm8Cov3dSingleConfigs as CompactSplat, PlyGaussians,
    },
};

mod nyx;
mod plugin;
use super::field::Venue;
use crate::FieldConfiguration;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, Deserialize)]
pub enum EnvironmentRenderer {
    #[default]
    Wgpu,
    Bevy,
    Nyx,
}

impl EnvironmentRenderer {
    pub fn label(self) -> &'static str {
        match self {
            Self::Wgpu => "wgpu-3dgs-viewer",
            Self::Bevy => "bevy_gaussian_splatting",
            Self::Nyx => "Nyx (synth Python)",
        }
    }
}

enum Model {
    Viewer(Box<dyn Draw>),
    Bevy(plugin::Clouds),
    Nyx(nyx::Worker),
}

const FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;

// Accept a synth venue manifest directly. Only the asset references are needed.
#[derive(Deserialize)]
struct Manifest {
    config: ManifestConfig,
}
#[derive(Deserialize)]
struct ManifestConfig {
    #[serde(flatten)]
    inside: Capture,
    splat_exterior: Option<Exterior>,
    splat_meter_gain: Option<f32>,
}
#[derive(Deserialize)]
struct Exterior {
    #[serde(flatten)]
    capture: Capture,
    plane: [f32; 4],
}
#[derive(Deserialize)]
struct Capture {
    splat_path: PathBuf,
    splat_calibration: PathBuf,
}
#[derive(Deserialize)]
struct Calibration {
    dimensions: Dimensions,
    field_to_splat: Alignment,
    splat_sha256: String,
}
#[derive(Deserialize)]
struct Dimensions {
    goal_height: Option<f32>,
    length: f32,
    width: f32,
}
#[derive(Deserialize)]
struct Alignment {
    position: [f32; 3],
    rotation_degrees: [f32; 3],
    scale: f32,
}

impl Alignment {
    fn to_bevy(&self) -> Transform {
        let [x, y, z] = self.rotation_degrees.map(f32::to_radians);
        // Invert synth's extrinsic XYZ rotation, then map field (x,y,z) to Bevy (x,z,-y).
        let rotation = Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2)
            * Quat::from_euler(EulerRot::ZYX, z, y, x).inverse();
        Transform {
            translation: rotation * -Vec3::from(self.position) / self.scale,
            rotation,
            scale: Vec3::splat(self.scale.recip()),
        }
    }
}

// Allow the viewer to choose either coefficient format without duplicating render code.
trait Draw: Send + Sync {
    fn draw(
        &mut self,
        queue: &wgpu::Queue,
        camera: &CameraPod,
        simulated_pitch: bool,
        encoder: &mut wgpu::CommandEncoder,
        view: &wgpu::TextureView,
    );
}
struct CaptureViewer<G: GaussianPod> {
    viewer: Viewer<G>,
    cutaway: Vec<u8>,
    goals: Vec<u8>,
    selection: (bool, bool),
}

impl<G: GaussianPod + Send + Sync> Draw for CaptureViewer<G> {
    fn draw(
        &mut self,
        queue: &wgpu::Queue,
        camera: &CameraPod,
        simulated_pitch: bool,
        encoder: &mut wgpu::CommandEncoder,
        view: &wgpu::TextureView,
    ) {
        let overhead = camera.view.inverse().w_axis.y > 2.5;
        let selection = (overhead, simulated_pitch);
        if self.selection != selection {
            let buffer = self.viewer.selection_buffer.buffer();
            match selection {
                (false, false) => encoder.clear_buffer(buffer, 0, None),
                (true, false) => queue.write_buffer(buffer, 0, &self.cutaway),
                (false, true) => queue.write_buffer(buffer, 0, &self.goals),
                (true, true) => {
                    let combined: Vec<_> = self
                        .cutaway
                        .iter()
                        .zip(&self.goals)
                        .map(|(a, b)| a | b)
                        .collect();
                    queue.write_buffer(buffer, 0, &combined);
                }
            }
            self.selection = selection;
        }
        self.viewer.update_camera_with_pod(queue, camera);
        self.viewer.render(encoder, view);
    }
}

impl Capture {
    fn load(
        &self,
        root: &Path,
        field: &FieldConfiguration,
        state: &RenderState,
        cancelled: &AtomicBool,
        gain: f32,
        backend: EnvironmentRenderer,
    ) -> Result<(Model, [u8; 32])> {
        let calibration: Calibration =
            serde_json::from_reader(File::open(root.join(&self.splat_calibration))?)?;
        let Dimensions {
            length,
            width,
            goal_height,
        } = calibration.dimensions;
        ensure!(
            (field.dimensions.length - length).abs() < 0.2
                && (field.dimensions.width - width).abs() < 0.2,
            "Capture is for a {length:.2} × {width:.2} m field. Select a matching location."
        );
        ensure!(
            calibration.field_to_splat.scale > 0.,
            "Invalid capture scale"
        );
        let mut file = File::open(root.join(&self.splat_path))?;
        let mut digest = Sha256::new();
        while io::copy(&mut file.by_ref().take(8 << 20), &mut digest)? > 0 {
            ensure!(
                !cancelled.load(Ordering::Relaxed),
                "Simulator startup cancelled"
            );
        }
        let digest = digest.finalize();
        ensure!(
            format!("{digest:x}") == calibration.splat_sha256,
            "Capture and calibration SHA-256 do not match"
        );
        if backend == EnvironmentRenderer::Nyx {
            let worker = nyx::Worker::new(
                &root.join(&self.splat_path),
                &root.join(&self.splat_calibration),
                gain,
            )?;
            return Ok((Model::Nyx(worker), digest.into()));
        }
        file.rewind()?;
        let mut reader = BufReader::new(file);
        let header = PlyGaussians::read_header(&mut reader)?;
        let count = header.count().unwrap_or(0);
        let limits = state.device.limits();
        let limit = limits
            .max_storage_buffer_binding_size
            .min(limits.max_buffer_size);
        ensure!(
            count > 0
                && (backend == EnvironmentRenderer::Bevy
                    || count as u64 <= limit / size_of::<CompactSplat>() as u64),
            "Capture has {count} Gaussians. The device supports at most {} per capture.",
            limit / size_of::<CompactSplat>() as u64
        );
        ensure!(
            count as u64
                <= u64::from(limits.max_compute_workgroups_per_dimension)
                    * u64::from(
                        limits
                            .max_compute_invocations_per_workgroup
                            .min(limits.max_compute_workgroup_size_x)
                    ),
            "Capture exceeds GPU workgroup limits"
        );
        let pose = calibration.field_to_splat.to_bevy();
        // The viewer's selection is inverted by default. Mark the roof and the
        // near sideline barrier to hide them only from the high spectator view.
        let mut cutaway = vec![0_u8; count.div_ceil(32) * 4];
        let mut goals = vec![0_u8; cutaway.len()];
        let mut data = Vec::with_capacity(count);
        for gaussian in PlyGaussians::read_gaussians(&mut reader, header)? {
            ensure!(
                !cancelled.load(Ordering::Relaxed),
                "Simulator startup cancelled"
            );
            let mut gaussian = gaussian?;
            if gain != 1. {
                // Approximate R4 metering before the viewer quantizes colors.
                // SH0 encodes (rgb - 0.5) / C0, higher bands have no offset.
                for dc in &mut gaussian.color {
                    *dc = *dc * gain + (gain - 1.) * 0.5 / Gaussian::SH0_TO_LINEAR_FACTOR;
                }
                for coefficient in &mut gaussian.sh {
                    *coefficient *= gain;
                }
            }
            let point = pose.transform_point(Vec3::from(gaussian.pos));
            if point.y > 2.3 || (point.z > width / 2. - 0.1 && point.y > 0.1) {
                let index = data.len();
                cutaway[index / 8] |= 1 << (index % 8);
            }
            // Hide the scanned frame and net when the simulated goals are drawn.
            // The Lab 3.2 net reaches 0.9 m behind the calibrated goal
            // line even though the simulation's goal is 0.5 m deep.
            let behind_line = point.x.abs() - length / 2.;
            if (-0.2..=field.dimensions.goal_depth.max(0.9) + 0.05).contains(&behind_line)
                && point.z.abs() < field.dimensions.goal_inner_width / 2. + 0.25
                && (0.015..goal_height.unwrap_or(field.goal_height) + 0.25).contains(&point.y)
            {
                let index = data.len();
                goals[index / 8] |= 1 << (index % 8);
            }
            data.push(gaussian);
        }
        if backend == EnvironmentRenderer::Bevy {
            return Ok((
                Model::Bevy(plugin::Clouds::new(data, pose, &cutaway, &limits)?),
                digest.into(),
            ));
        }
        let data = PlyGaussians(data);
        fn create<G: GaussianPod>(
            state: &RenderState,
            data: &PlyGaussians,
            pose: Transform,
            cutaway: Vec<u8>,
            goals: Vec<u8>,
        ) -> Result<CaptureViewer<G>> {
            let mut viewer = Viewer::new(&state.device, FORMAT, data)?;
            viewer.update_model_transform(
                &state.queue,
                pose.translation,
                pose.rotation,
                pose.scale,
            );
            // The viewer uses exp(-r²), with axes scaled by both size and
            // radius. Keep the PLY covariance and truncate tails at 3 sigma.
            let radius = GaussianMaxStdDev::new(3. / std::f32::consts::SQRT_2).unwrap();
            viewer.update_gaussian_transform(
                &state.queue,
                4. / 3.,
                default(),
                default(),
                false,
                radius,
            );
            Ok(CaptureViewer {
                viewer,
                cutaway,
                goals,
                selection: (false, false),
            })
        }
        let model: Box<dyn Draw> = if count as u64 <= limit / size_of::<Splat>() as u64 {
            Box::new(create::<Splat>(state, &data, pose, cutaway, goals)?)
        } else {
            Box::new(create::<CompactSplat>(state, &data, pose, cutaway, goals)?)
        };
        Ok((Model::Viewer(model), digest.into()))
    }
}

struct Frame {
    camera: Option<CameraPod>,
    id: egui::TextureId,
    view: wgpu::TextureView,
}

pub(crate) struct Environment {
    pub(crate) venue: Venue,
    pub(crate) lighting: Option<super::lighting::Lighting>,
    state: RenderState,
    inside: Model,
    outside: Option<(Vec4, Model)>,
    cached: Option<Frame>,
}

impl Environment {
    pub fn load(
        path: &Path,
        backend: EnvironmentRenderer,
        field: &FieldConfiguration,
        state: RenderState,
        cancelled: &AtomicBool,
    ) -> Result<Self> {
        let Manifest { config } = serde_json::from_reader(
            File::open(path).wrap_err_with(|| format!("Opening {}", path.display()))?,
        )?;
        let root = path.parent().unwrap_or(Path::new("."));
        let gain = config.splat_meter_gain.unwrap_or(1.);
        ensure!(gain.is_finite() && gain > 0., "Invalid capture gain");
        let load = |capture: &Capture| {
            capture
                .load(root, field, &state, cancelled, gain, backend)
                .wrap_err_with(|| format!("Loading {}", capture.splat_path.display()))
        };
        let (inside, hash) = load(&config.inside)?;
        let lighting = super::lighting::load(path, &hash)?;
        let outside = if let Some(spec) = config.splat_exterior {
            Some((Vec4::from(spec.plane), load(&spec.capture)?.0))
        } else {
            None
        };
        Ok(Self {
            venue: Venue::Capture,
            lighting,
            state,
            inside,
            outside,
            cached: None,
        })
    }

    pub fn supports_turf(&self) -> bool {
        matches!(self.inside, Model::Viewer(_))
    }

    pub fn set_venue(&mut self, venue: Venue) {
        self.venue = venue;
        if let Some(frame) = &mut self.cached {
            frame.camera = None;
        }
    }

    pub fn install(&mut self, app: &mut App) {
        app.add_systems(
            Update,
            super::field::select_venue.after(crate::bevy_mujoco::MujocoPoseUpdateSet),
        );
        if let Model::Bevy(inside) = &mut self.inside {
            plugin::install(app, self.outside.as_ref().map(|(plane, _)| *plane));
            inside.spawn(app, false);
            if let Some((_, Model::Bevy(outside))) = &mut self.outside {
                outside.spawn(app, true);
            }
        }
    }

    pub fn paint(
        &mut self,
        world: &mut World,
        ui: &egui::Ui,
        rect: egui::Rect,
        slot: egui::layers::ShapeIdx,
    ) -> Result<()> {
        let Ok((camera, pose)) = world
            .query_filtered::<(&Camera, &GlobalTransform), With<Camera3d>>()
            .single(world)
        else {
            return Ok(());
        };
        let Some(size) = camera.physical_viewport_size() else {
            return Ok(());
        };
        if size.min_element() == 0 {
            return Ok(());
        }
        // Convert Bevy reverse Z to the viewer’s forward depth convention.
        let mut proj = camera.clip_from_view();
        proj.z_axis.z = -1.;
        proj.w_axis.z = -proj.w_axis.z;
        let pod = CameraPod {
            view: pose.to_matrix().inverse(),
            proj,
            // Bevy supersamples the actors. Keep the cached background at display
            // resolution and respect reduced graphics on slower adapters.
            size: size.as_vec2().min(
                (Vec2::new(rect.width(), rect.height()) * ui.pixels_per_point())
                    .round()
                    .max(Vec2::ONE),
            ),
            _padding: [0; 2],
        };
        if matches!(self.inside, Model::Bevy(_)) {
            let contacts = super::lighting::contacts(world, pod.proj * pod.view, rect);
            ui.painter().with_clip_rect(rect).add(contacts);
            return Ok(());
        }
        let Some(id) = self.render(pod, pose.translation())? else {
            ui.painter().text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "Loading Nyx environment…",
                egui::FontId::proportional(17.),
                ui.visuals().text_color(),
            );
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(32));
            return Ok(());
        };
        let background = egui::Shape::image(
            id,
            rect,
            egui::Rect::from_min_max(egui::Pos2::ZERO, egui::pos2(1., 1.)),
            egui::Color32::WHITE,
        );
        let contacts = if self.venue == Venue::CaptureWithTurf {
            egui::Shape::Noop // The turf receives Bevy shadows.
        } else {
            super::lighting::contacts(world, pod.proj * pod.view, rect)
        };
        ui.painter()
            .with_clip_rect(rect)
            .set(slot, egui::Shape::Vec(vec![background, contacts]));
        Ok(())
    }

    #[cfg(test)]
    pub(crate) fn render_reference(&mut self, camera: CameraPod, view: &wgpu::TextureView) {
        self.draw(camera, camera.view.inverse().w_axis.truncate(), view)
            .unwrap();
    }

    #[cfg(test)]
    pub(crate) fn loading(&self) -> bool {
        self.venue != Venue::Stadium && self.cached.as_ref().is_some_and(|f| f.camera.is_none())
    }

    fn draw(
        &mut self,
        camera: CameraPod,
        position: Vec3,
        view: &wgpu::TextureView,
    ) -> Result<bool> {
        let viewer = match &mut self.outside {
            Some((plane, exterior)) if outside(*plane, position) => exterior,
            _ => &mut self.inside,
        };
        match viewer {
            Model::Viewer(viewer) => {
                let mut encoder = self.state.device.create_command_encoder(&default());
                viewer.draw(
                    &self.state.queue,
                    &camera,
                    self.venue == Venue::CaptureWithTurf,
                    &mut encoder,
                    view,
                );
                self.state.queue.submit([encoder.finish()]);
            }
            Model::Nyx(worker) => return worker.draw(&self.state.queue, &camera, view.texture()),
            Model::Bevy(_) => unreachable!("Bevy renders in the main pass"),
        }
        Ok(true)
    }

    fn render(&mut self, camera: CameraPod, position: Vec3) -> Result<Option<egui::TextureId>> {
        if let Some(frame) = &self.cached
            && frame.camera == Some(camera)
        {
            return Ok(Some(frame.id));
        }
        if self.cached.as_ref().is_some_and(|frame| {
            frame.view.texture().size().width != camera.size.x as u32
                || frame.view.texture().size().height != camera.size.y as u32
        }) {
            self.free();
        }
        let device = &self.state.device;
        let frame = self.cached.get_or_insert_with(|| {
            let view = device
                .create_texture(&wgpu::TextureDescriptor {
                    label: Some("Venue"),
                    size: wgpu::Extent3d {
                        width: camera.size.x as u32,
                        height: camera.size.y as u32,
                        depth_or_array_layers: 1,
                    },
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: wgpu::TextureDimension::D2,
                    format: FORMAT,
                    usage: wgpu::TextureUsages::TEXTURE_BINDING
                        | wgpu::TextureUsages::RENDER_ATTACHMENT
                        | wgpu::TextureUsages::COPY_DST,
                    view_formats: &[],
                })
                .create_view(&default());
            let id = self.state.renderer.write().register_native_texture(
                device,
                &view,
                wgpu::FilterMode::Linear,
            );
            Frame {
                camera: None,
                id,
                view,
            }
        });
        frame.camera = None;
        let (id, view) = (frame.id, frame.view.clone());
        if !self.draw(camera, position, &view)? {
            return Ok(None);
        }
        self.cached.as_mut().unwrap().camera = Some(camera);
        Ok(Some(id))
    }

    fn free(&mut self) {
        if let Some(frame) = self.cached.take() {
            self.state.renderer.write().free_texture(&frame.id);
        }
    }
}

fn outside(plane: Vec4, position: Vec3) -> bool {
    plane.dot(Vec4::new(position.x, -position.z, position.y, 1.)) < 0.
}

impl Drop for Environment {
    fn drop(&mut self) {
        self.free();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lab_switches_to_exterior_beyond_window() {
        let plane = Vec4::new(0., 1., 0., 2.985);
        assert!(!outside(plane, Vec3::new(-1., 0.8, 2.985)));
        assert!(outside(plane, Vec3::new(-1., 0.8, 2.986)));
        assert!(!outside(plane, Vec3::new(-1., 4., -3.)));
    }

    #[test]
    fn calibration_inverts_field_transform_and_changes_up_axis() {
        let alignment = Alignment {
            position: [5., 3., 1.],
            rotation_degrees: [0., 0., 90.],
            scale: 2.,
        };
        // Field (1,2,3) rotated 90 degrees about Z, scaled and translated.
        let point = alignment.to_bevy().transform_point(Vec3::new(1., 5., 7.));
        assert!(point.abs_diff_eq(Vec3::new(1., 3., -2.), 1e-5));
    }
}
