//! Offscreen benchmark of the actual simulator panel, including egui composition.
use super::*;
use eframe::{egui_wgpu, wgpu};
use std::{env, path::Path, sync::Arc, time::Instant};

const WIDTH: u32 = 1280;
const HEIGHT: u32 = 720;

#[test]
#[ignore = "requires a GPU, K1 assets and motion models"]
fn benchmark_viewport() -> Result<()> {
    let runtime = tokio::runtime::Runtime::new()?;
    let mut options = eframe::NativeOptions::default();
    configure_renderer(&mut options);
    let mut config = options.wgpu_options;
    if let Ok(pci) = env::var("SIMULATOR_GPU_PCI")
        && let egui_wgpu::WgpuSetup::CreateNew(setup) = &mut config.wgpu_setup
    {
        setup.native_adapter_selector = Some(Arc::new(move |adapters, _| {
            adapters
                .iter()
                .find(|a| a.get_info().device_pci_bus_id == pci)
                .cloned()
                .ok_or_else(|| format!("No adapter on {pci}"))
        }));
    }
    let instance = runtime.block_on(config.wgpu_setup.new_instance());
    let state = runtime.block_on(RenderState::create(
        &config,
        &instance,
        None,
        Default::default(),
    ))?;
    let info = state.adapter.get_info();
    eprintln!(
        "{} {} {:?}",
        info.name, info.device_pci_bus_id, info.backend
    );
    eprintln!(
        "Max storage {}",
        state.device.limits().max_storage_buffer_binding_size
    );
    let etc = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../etc");
    let parameter_root = etc.join("parameters");
    let location = env::var("SIMULATOR_LOCATION").unwrap_or_else(|_| "leipzig".into());
    let field = FieldConfiguration::load(&parameter_root, &location)?;
    let length = field.dimensions.length;
    let backend = match env::var("SIMULATOR_SPLAT_RENDERER")
        .as_deref()
        .unwrap_or("wgpu")
    {
        "wgpu" => EnvironmentRenderer::Wgpu,
        "bevy" => EnvironmentRenderer::Bevy,
        "nyx" => EnvironmentRenderer::Nyx,
        other => color_eyre::eyre::bail!("Unknown renderer {other}"),
    };
    let started = Instant::now();
    let prepared = runtime.block_on(PreparedSimulator::new(
        runtime.handle().clone(),
        Configuration {
            location: location.clone(),
            field,
            parameter_root,
            model_directory: etc.join("neural_networks"),
            robot_count: 1,
            opponent_count: 0,
            referee: RefereeMode::Automatic,
            competition: Default::default(),
            profile: Profile::default(),
            router: None,
            mcap_enabled: Some(false),
        },
        Default::default(),
        state.clone(),
        env::var_os("SIMULATOR_SPLAT")
            .as_deref()
            .map(|path| (Path::new(path), backend)),
    ))?;
    let mut sim = Simulator::new(prepared, None);
    if env::var_os("SIMULATOR_TURF").is_some() {
        ensure!(
            sim.environment
                .as_ref()
                .is_some_and(Environment::supports_turf),
            "Simulated turf requires a wgpu capture"
        );
        sim.select_venue(scene::field::Venue::CaptureWithTurf);
    }
    eprintln!(
        "{} on {location}",
        sim.environment
            .as_ref()
            .map_or("Pitch", |_| backend.label())
    );
    sim.desk = false;
    if let Some(path) = env::var_os("SIMULATOR_REFERENCE_FRAME") {
        ensure!(
            backend == EnvironmentRenderer::Wgpu,
            "Reference mode requires wgpu"
        );
        let environment = sim.environment.as_mut().expect("SIMULATOR_SPLAT required");
        let dir = env::var_os("SIMULATOR_SCREENSHOTS").expect("SIMULATOR_SCREENSHOTS required");
        reference(&state, environment, Path::new(&path), Path::new(&dir))?;
    }
    if backend == EnvironmentRenderer::Wgpu
        && let Some(environment) = &mut sim.environment
        && env::var_os("SIMULATOR_PANEL_ONLY").is_none()
    {
        benchmark_capture(&state, environment, length)?;
    }
    let ctx = egui::Context::default();
    egui_material_icons::initialize(&ctx);
    let target = state.device.create_texture(&wgpu::TextureDescriptor {
        label: None,
        size: wgpu::Extent3d {
            width: WIDTH,
            height: HEIGHT,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: state.target_format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let view = target.create_view(&Default::default());
    let mut modes = vec!["overview"];
    if sim
        .environment
        .as_ref()
        .is_some_and(Environment::supports_turf)
    {
        modes.extend(["stadium", "turf", "capture", "restored"]);
    }
    modes.extend(["robot", "static", "flight", "live"]);
    let initial = sim.environment.as_ref().map(|env| env.venue);
    for mode in modes {
        use scene::field::Venue;
        let switch = match mode {
            "stadium" => Some(Venue::Stadium),
            "turf" => Some(Venue::CaptureWithTurf),
            "capture" => Some(Venue::Capture),
            "restored" => initial,
            _ => None,
        };
        if let Some(venue) = switch {
            sim.select_venue(venue);
        }
        let team = sim.widget.bevy_app.world().resource::<team::Team>().clone();
        let before = team.now();
        if mode == "live" {
            ensure!(sim.physics.ready(), "Physics failed to initialize");
            sim.toggle_pause();
        }
        let mut times = Vec::new();
        let mut i = -40;
        let end = if switch.is_some() { 0 } else { 240 };
        let warmup = Instant::now();
        while i < end {
            let start = Instant::now();
            if mode != "overview" && switch.is_none() {
                let t = if matches!(mode, "flight" | "live") {
                    i as f32 * std::f32::consts::TAU / 240.
                } else {
                    0.
                };
                let pose = if mode == "robot" {
                    let robot =
                        team::spawn_pose(&team.configuration().field.dimensions, 0).translation;
                    Transform::from_translation(robot + Vec3::new(1.0, 0.68, -1.42))
                        .looking_at(robot + 0.48 * Vec3::Y, Vec3::Y)
                } else {
                    flight_camera(length, t)
                };
                sim.viewport.set_pose(pose);
            }
            let output = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(WIDTH as f32, HEIGHT as f32),
                    )),
                    ..default()
                },
                |ui| {
                    sim.ui(ui);
                },
            );
            ensure!(sim.error.is_none(), "{:?}", sim.error);
            let jobs = ctx.tessellate(output.shapes, output.pixels_per_point);
            let screen = egui_wgpu::ScreenDescriptor {
                size_in_pixels: [WIDTH, HEIGHT],
                pixels_per_point: output.pixels_per_point,
            };
            let mut encoder = state.device.create_command_encoder(&Default::default());
            let mut renderer = state.renderer.write();
            for (id, delta) in &output.textures_delta.set {
                for d in delta {
                    renderer.update_texture(&state.device, &state.queue, *id, d);
                }
            }
            let buffers =
                renderer.update_buffers(&state.device, &state.queue, &mut encoder, &jobs, &screen);
            let mut pass = encoder
                .begin_render_pass(&wgpu::RenderPassDescriptor {
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    ..default()
                })
                .forget_lifetime();
            renderer.render(&mut pass, &jobs, &screen);
            drop(pass);
            state
                .queue
                .submit(buffers.into_iter().chain([encoder.finish()]));
            for id in &output.textures_delta.free {
                renderer.free_texture(id);
            }
            drop(renderer);
            state.device.poll(wgpu::PollType::wait_indefinitely())?;
            if sim.environment.as_ref().is_some_and(Environment::loading) {
                ensure!(i < 0, "Scene changed during timed frames");
                ensure!(warmup.elapsed().as_secs() < 120, "Timeout loading {mode}");
                std::thread::sleep(std::time::Duration::from_millis(32));
                continue;
            }
            if i == -40 && mode == "overview" {
                eprintln!("First frame {:.2}s", started.elapsed().as_secs_f32());
            }
            if i >= 0 {
                times.push(start.elapsed().as_secs_f64() * 1000.);
            }
            i += 1;
        }
        if mode == "live" {
            ensure!(team.now() > before, "Physics clock stalled");
        }
        if switch.is_none() {
            report(mode, times);
        }
        if let Some(dir) = env::var_os("SIMULATOR_SCREENSHOTS") {
            save(
                &state,
                &target,
                &Path::new(&dir).join(format!("{mode}.png")),
            )?;
        }
    }
    drop(sim);
    ensure!(finish_recordings().is_empty(), "Recording error");
    Ok(())
}

fn flight_camera(length: f32, t: f32) -> Transform {
    Transform::from_xyz(
        length * (-0.39 + 0.12 * t.sin()),
        1.5 + 0.45 * t.sin(),
        length * 0.22 * t.cos(),
    )
    .looking_at(Vec3::new(1.0, 0.6, 0.0), Vec3::Y)
}

// Isolate the same camera path as the Nyx probe. No UI, actors or simulation steps.
fn benchmark_capture(
    state: &RenderState,
    environment: &mut Environment,
    length: f32,
) -> Result<()> {
    let texture = capture_target(state, WIDTH, HEIGHT);
    let view = texture.create_view(&default());
    let proj = bevy::math::proj::perspective(
        std::f32::consts::FRAC_PI_4,
        WIDTH as f32 / HEIGHT as f32,
        0.05,
        100.,
    );
    let mut times = Vec::new();
    for i in -40..240 {
        let start = Instant::now();
        let pose = flight_camera(length, i as f32 * std::f32::consts::TAU / 240.);
        environment.render_reference(
            wgpu_3dgs_viewer::CameraPod {
                view: pose.to_matrix().inverse(),
                proj,
                size: Vec2::new(WIDTH as f32, HEIGHT as f32),
                _padding: [0; 2],
            },
            &view,
        );
        state.device.poll(wgpu::PollType::wait_indefinitely())?;
        if i >= 0 {
            times.push(start.elapsed().as_secs_f64() * 1000.);
        }
    }
    report("capture", times);
    if let Some(dir) = env::var_os("SIMULATOR_SCREENSHOTS") {
        save(state, &texture, &Path::new(&dir).join("capture.png"))?;
    }
    Ok(())
}

fn save(state: &RenderState, texture: &wgpu::Texture, path: &Path) -> Result<()> {
    let width = texture.width();
    let height = texture.height();
    let row_bytes = (width * 4).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT);
    let buffer = state.device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: (row_bytes * height) as u64,
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    let mut encoder = state.device.create_command_encoder(&Default::default());
    encoder.copy_texture_to_buffer(
        texture.as_image_copy(),
        wgpu::TexelCopyBufferInfo {
            buffer: &buffer,
            layout: wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(row_bytes),
                rows_per_image: None,
            },
        },
        texture.size(),
    );
    state.queue.submit([encoder.finish()]);
    buffer
        .slice(..)
        .map_async(wgpu::MapMode::Read, |result| result.unwrap());
    state.device.poll(wgpu::PollType::wait_indefinitely())?;
    let mut data: Vec<u8> = buffer
        .slice(..)
        .get_mapped_range()?
        .chunks_exact(row_bytes as usize)
        .flat_map(|row| row[..(width * 4) as usize].iter().copied())
        .collect();
    if matches!(
        texture.format(),
        wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb
    ) {
        for pixel in data.as_chunks_mut::<4>().0 {
            pixel.swap(0, 2);
        }
    }
    image::save_buffer(path, &data, width, height, image::ColorType::Rgba8)?;
    Ok(())
}

// Reproduce a rectified R4 camera without the dynamic actors or sensor processing.
fn reference(
    state: &RenderState,
    environment: &mut Environment,
    path: &Path,
    dir: &Path,
) -> Result<()> {
    #[derive(serde::Deserialize)]
    struct CameraInfo {
        width: u32,
        height: u32,
        near: f32,
        far: f32,
    }
    #[derive(serde::Deserialize)]
    struct Frame {
        world_to_camera: [[f32; 4]; 4],
        intrinsics: [[f32; 3]; 3],
        scene: Scene,
    }
    #[derive(serde::Deserialize)]
    struct Scene {
        camera: CameraInfo,
    }
    let frame: Frame = serde_json::from_slice(&std::fs::read(path)?)?;
    let c = frame.scene.camera;
    // R4 exports rectified optical axes (right, down, forward) in Z-up field coordinates.
    let view = Mat4::from_scale(Vec3::new(1., -1., -1.))
        * Mat4::from_cols_array_2d(&frame.world_to_camera).transpose()
        * Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2);
    let k = frame.intrinsics;
    let (w, h) = (c.width as f32, c.height as f32);
    let mut proj = bevy::math::proj::perspective(1., w / h, c.near, c.far);
    proj.x_axis.x = 2. * k[0][0] / w;
    proj.y_axis.y = 2. * k[1][1] / h;
    proj.z_axis.x = 1. - 2. * k[0][2] / w;
    proj.z_axis.y = 2. * k[1][2] / h - 1.;
    let texture = capture_target(state, c.width, c.height);
    environment.render_reference(
        wgpu_3dgs_viewer::CameraPod {
            view,
            proj,
            size: Vec2::new(w, h),
            _padding: [0; 2],
        },
        &texture.create_view(&default()),
    );
    save(state, &texture, &dir.join("reference.png"))
}

fn report(mode: &str, mut times: Vec<f64>) {
    times.sort_by(f64::total_cmp);
    let mean = times.iter().sum::<f64>() / times.len() as f64;
    eprintln!(
        "{mode} mean {mean:.3} ms, median {:.3}, p95 {:.3}, {:.1} fps",
        times[120],
        times[227],
        1000. / mean
    );
}

fn capture_target(state: &RenderState, width: u32, height: u32) -> wgpu::Texture {
    state.device.create_texture(&wgpu::TextureDescriptor {
        label: None,
        size: wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    })
}
