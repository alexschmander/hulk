use bevy::{
    camera::{ManualTextureViewHandle, RenderTarget, Viewport},
    camera_controller::pan_orbit_camera::{
        controller::{MinimalPanOrbitCameraPlugin, inputs::MotionInputs},
        prelude::PanOrbitCamera,
    },
    input::{
        ButtonState, InputSystems,
        mouse::{
            AccumulatedMouseMotion, AccumulatedMouseScroll, MouseButtonInput, MouseMotion,
            MouseScrollPixelsPerLine, MouseScrollUnit, MouseWheel,
        },
        touch::TouchPhase as BevyTouchPhase,
    },
    prelude::*,
    render::{
        RenderDebugFlags, RenderPlugin,
        render_resource::Texture,
        renderer::{RenderAdapter, RenderAdapterInfo, RenderDevice, RenderInstance, RenderQueue},
        settings::RenderCreation,
        texture::ManualTextureView,
    },
};
use eframe::{
    egui::{
        self, Event, ImageSource, MouseWheelUnit, PointerButton, Pos2, Response, Sense, Ui, Widget,
        load::SizedTexture,
    },
    wgpu,
};
use log::debug;

pub struct BevyWidget {
    pub bevy_app: App,
    /// Whether the GPU can afford to render twice the resolution, see [`resolution_scale`].
    fast_gpu: bool,
    /// Render fewer pixels than the screen has, for weak GPUs. Can change at any time.
    pub reduced_resolution: bool,
}

impl BevyWidget {
    pub fn new(wgpu_state: eframe::egui_wgpu::RenderState) -> Self {
        let mut bevy_app = App::new();
        let fast_gpu = wgpu_state.adapter.get_info().device_type == wgpu::DeviceType::DiscreteGpu;

        let plugins = DefaultPlugins.build();
        // eframe owns the event loop, including when a plugin pulls in winit.
        #[cfg(feature = "embedded_winit")]
        let plugins = plugins.disable::<bevy::winit::WinitPlugin>();
        bevy_app.add_plugins(
            plugins
                .add_before::<RenderPlugin>(EguiRenderPlugin::new(wgpu_state))
                .disable::<RenderPlugin>(),
        );

        Self {
            bevy_app,
            fast_gpu,
            reduced_resolution: false,
        }
    }

    /// Keep Bevy's display-encoded sRGB values when compositing with egui images.
    pub fn set_preserve_srgb(&mut self, enabled: bool) {
        let mut target = self.bevy_app.world_mut().resource_mut::<BevyRenderTarget>();
        if target.preserve_srgb != enabled {
            target.preserve_srgb = enabled;
            target.update_view();
        }
    }
}

impl Widget for &mut BevyWidget {
    fn ui(self, ui: &mut eframe::egui::Ui) -> eframe::egui::Response {
        let response = ui.allocate_response(ui.available_size(), Sense::all());
        process_egui_input(self.bevy_app.world_mut(), ui, &response);

        let mut render_target = self.bevy_app.world_mut().resource_mut::<BevyRenderTarget>();
        let pixels = (response.rect.size() * ui.pixels_per_point()).round();
        let scale = if self.reduced_resolution {
            reduced_scale(ui.pixels_per_point())
        } else if self.fast_gpu {
            resolution_scale(pixels, ui.pixels_per_point(), render_target.largest_side())
        } else {
            1.0
        };
        render_target.set_output_size((pixels * scale).round());
        let image = egui::Image::new(render_target.image_source())
            .maintain_aspect_ratio(false)
            .fit_to_exact_size(response.rect.size())
            .uv(render_target.uv());

        self.bevy_app.update();

        ui.put(response.rect, image)
    }
}

/// Rendered pixels per screen pixel along each axis. Twice the resolution smooths the edges, thin
/// details and highlights that multisampling misses; dense screens do without.
fn resolution_scale(pixels: egui::Vec2, pixels_per_point: f32, largest_side: f32) -> f32 {
    if pixels_per_point < 1.5 && pixels.max_elem() * 2.0 <= largest_side {
        2.0
    } else {
        1.0
    }
}

/// Dense screens can do without more of their pixels.
fn reduced_scale(pixels_per_point: f32) -> f32 {
    (1.2 / pixels_per_point).min(0.75)
}

#[derive(Resource)]
struct BevyRenderTarget {
    texture: wgpu::Texture,
    texture_id: egui::TextureId,
    preserve_srgb: bool,
    output_size: egui::Vec2,
    wgpu_state: eframe::egui_wgpu::RenderState,
}

impl BevyRenderTarget {
    const TEXTURE_HANDLE: ManualTextureViewHandle = ManualTextureViewHandle(0);

    fn set_output_size(&mut self, size: egui::Vec2) {
        let allocated = self.allocated_size();
        // Some headroom keeps resizing a panel from allocating in every frame.
        let needed = (size.max(egui::Vec2::splat(1.0)) / 256.0).ceil() * 256.0;
        // Bevy's own buffers are as large as the texture, so do not keep one far too large.
        let wasteful = allocated.x * allocated.y > 1.7 * needed.x * needed.y;
        if allocated.x < size.x || allocated.y < size.y || wasteful {
            let new_size = if wasteful {
                needed
            } else {
                needed.max(allocated)
            };
            let new_size = Vec2::new(new_size.x, new_size.y);
            debug!("New render texture size: {new_size}");
            self.texture = Self::create_texture(new_size, &self.wgpu_state);
            self.update_view();
        }
        self.output_size = size;
    }

    fn largest_side(&self) -> f32 {
        self.wgpu_state.device.limits().max_texture_dimension_2d as f32
    }

    fn update_view(&self) {
        // egui samples gamma-encoded colors. A non-sRGB view avoids hardware
        // decoding the sRGB render target back into linear RGB on sampling.
        let view = self.texture.create_view(&wgpu::TextureViewDescriptor {
            format: self
                .preserve_srgb
                .then_some(wgpu::TextureFormat::Rgba8Unorm),
            ..Default::default()
        });
        self.wgpu_state
            .renderer
            .write()
            .update_egui_texture_from_wgpu_texture(
                &self.wgpu_state.device,
                &view,
                wgpu::FilterMode::Linear,
                self.texture_id,
            );
    }

    fn uv(&self) -> egui::Rect {
        egui::Rect::from_min_max(
            Pos2::ZERO,
            (self.output_size / self.allocated_size()).to_pos2(),
        )
    }

    fn image_source<'a>(&self) -> ImageSource<'a> {
        ImageSource::Texture(SizedTexture {
            id: self.texture_id,
            size: self.allocated_size(),
        })
    }

    fn allocated_size(&self) -> egui::Vec2 {
        egui::Vec2::new(
            self.texture.size().width as f32,
            self.texture.size().height as f32,
        )
    }

    fn create_texture(size: Vec2, wgpu_state: &eframe::egui_wgpu::RenderState) -> wgpu::Texture {
        let size = wgpu::Extent3d {
            width: size.x as u32,
            height: size.y as u32,
            depth_or_array_layers: 1,
        };

        let texture_desc = wgpu::TextureDescriptor {
            label: Some("bevy_render_target"),
            size,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8UnormSrgb,
            usage: wgpu::TextureUsages::TEXTURE_BINDING
                | wgpu::TextureUsages::COPY_DST
                | wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[wgpu::TextureFormat::Rgba8Unorm],
        };

        wgpu_state.device.create_texture(&texture_desc)
    }
}

struct EguiRenderPlugin {
    wgpu_state: eframe::egui_wgpu::RenderState,
}

impl Plugin for EguiRenderPlugin {
    fn build(&self, app: &mut App) {
        let instance = self.wgpu_state.instance.clone();
        let queue = self.wgpu_state.queue.clone();
        let device = self.wgpu_state.device.clone();
        let adapter = self.wgpu_state.adapter.clone();

        let bevy_render_target =
            BevyRenderTarget::create_texture(Vec2::new(512.0, 512.0), &self.wgpu_state);
        let texture_id = self.wgpu_state.renderer.write().register_native_texture(
            &device,
            &bevy_render_target.create_view(&default()),
            wgpu::FilterMode::Linear,
        );
        let plugin = RenderPlugin {
            render_creation: RenderCreation::manual(
                RenderDevice::new(device),
                RenderQueue::new(queue),
                RenderAdapterInfo::new(adapter.get_info()),
                RenderAdapter::new(adapter),
                RenderInstance::new(instance),
            ),
            synchronous_pipeline_compilation: true,
            debug_flags: RenderDebugFlags::empty(),
        };

        app.add_plugins(plugin)
            .insert_resource(BevyRenderTarget {
                texture: bevy_render_target,
                texture_id,
                preserve_srgb: false,
                output_size: egui::Vec2::new(512.0, 512.0),
                wgpu_state: self.wgpu_state.clone(),
            })
            .add_plugins(MinimalPanOrbitCameraPlugin)
            .add_systems(
                PreUpdate,
                update_pan_orbit_camera_input
                    .after(InputSystems)
                    .before(PanOrbitCamera::update_camera_positions),
            )
            .add_systems(Startup, setup_camera)
            .add_systems(Startup, setup_scene)
            .add_systems(Update, update_camera_render_target);
    }
}

impl EguiRenderPlugin {
    fn new(wgpu_state: eframe::egui_wgpu::RenderState) -> Self {
        Self { wgpu_state }
    }
}

fn setup_scene(mut commands: Commands) {
    commands.spawn((
        DirectionalLight::default(),
        Transform::from_xyz(6.0, 16.0, 8.0).looking_at(Vec3::ZERO, Vec3::Z),
    ));
}

fn setup_camera(
    mut commands: Commands,
    mut texture_views: ResMut<ManualTextureViews>,
    render_target: Res<BevyRenderTarget>,
) {
    let texture = Texture::from(render_target.texture.clone());
    if texture_views
        .insert(
            BevyRenderTarget::TEXTURE_HANDLE,
            ManualTextureView::with_default_format(
                texture.create_view(&wgpu::TextureViewDescriptor::default()),
                UVec2::new(
                    render_target.output_size.x as u32,
                    render_target.output_size.y as u32,
                ),
            ),
        )
        .is_some()
    {
        panic!("ManualTextureViewHandle 0 already exists");
    }

    commands.spawn((
        Camera3d::default(),
        Camera {
            clear_color: Color::linear_rgba(0.3, 0.3, 0.3, 0.3).into(),
            ..Default::default()
        },
        RenderTarget::TextureView(BevyRenderTarget::TEXTURE_HANDLE),
        Transform::from_xyz(1.0, 1.0, 1.0).looking_at(Vec3::ZERO, Vec3::Y),
        PanOrbitCamera::default(),
    ));
}

fn update_camera_render_target(
    mut camera: Single<&mut Camera>,
    target: Res<BevyRenderTarget>,
    mut manual_texture_view: ResMut<ManualTextureViews>,
) {
    let texture = Texture::from(target.texture.clone());
    manual_texture_view.insert(
        BevyRenderTarget::TEXTURE_HANDLE,
        ManualTextureView::with_default_format(
            texture.create_view(&wgpu::TextureViewDescriptor::default()),
            UVec2::new(target.texture.size().width, target.texture.size().height),
        ),
    );
    camera.viewport = Some(Viewport {
        physical_size: UVec2::new(target.output_size.x as u32, target.output_size.y as u32),
        ..Viewport::default()
    });
}

fn update_pan_orbit_camera_input(
    mut camera: Single<&mut PanOrbitCamera>,
    mouse_motion: Res<AccumulatedMouseMotion>,
    mouse_scroll: Res<AccumulatedMouseScroll>,
    pixels_per_line: Res<MouseScrollPixelsPerLine>,
    mouse_input: Res<ButtonInput<MouseButton>>,
) {
    let zoom = mouse_scroll.to_pixels(&pixels_per_line).delta.y;
    let should_end_move = match camera.motion_inputs() {
        Some(MotionInputs::OrbitZoom { .. }) => mouse_input.just_released(MouseButton::Left),
        Some(MotionInputs::PanZoom { .. }) => mouse_input.just_released(MouseButton::Right),
        Some(MotionInputs::Zoom { .. }) => zoom == 0.0,
        None => false,
    };

    if should_end_move {
        camera.end_move();
    }

    if !camera.is_actively_controlled() {
        if mouse_input.just_pressed(MouseButton::Left) {
            camera.start_orbit(None);
        } else if mouse_input.just_pressed(MouseButton::Right) {
            camera.start_pan(None);
        } else if zoom != 0.0 && camera.motion_inputs().is_none() {
            camera.start_zoom(None);
        }
    }

    camera.send_screenspace_input(mouse_motion.delta);
    camera.send_zoom_input(zoom);
}

fn process_egui_input(world: &mut World, ui: &mut Ui, response: &Response) {
    if !response.hovered() && !response.is_pointer_button_down_on() && !response.drag_stopped() {
        return;
    };

    ui.input(|input| {
        for event in &input.events {
            match event {
                // TODO: Forward these events
                // Event::Copy => todo!(),
                // Event::Cut => todo!(),
                // Event::Paste(_) => todo!(),
                // Event::Text(_) => todo!(),
                // Event::Key {
                //     key,
                //     physical_key,
                //     pressed,
                //     repeat,
                //     modifiers,
                // } => {}
                // Event::PointerMoved(pos2) => {}
                Event::MouseMoved(egui::Vec2 { x, y }) => {
                    let mut mouse = world.resource_mut::<Messages<MouseMotion>>();
                    mouse.write(MouseMotion {
                        delta: Vec2 { x: *x, y: *y },
                    });
                }
                Event::PointerButton {
                    pos: _,
                    button,
                    pressed,
                    modifiers: _,
                } => {
                    let button = match button {
                        PointerButton::Primary => MouseButton::Left,
                        PointerButton::Secondary => MouseButton::Right,
                        PointerButton::Middle => MouseButton::Middle,
                        PointerButton::Extra1 => MouseButton::Forward,
                        PointerButton::Extra2 => MouseButton::Back,
                    };
                    let mut buttons = world.resource_mut::<Messages<MouseButtonInput>>();
                    buttons.write(MouseButtonInput {
                        button,
                        state: if *pressed {
                            ButtonState::Pressed
                        } else {
                            ButtonState::Released
                        },
                        window: Entity::PLACEHOLDER,
                    });
                }
                // Event::PointerGone => {}
                // Event::Zoom(_) => todo!(),
                // Event::Ime(ime_event) => todo!(),
                // Event::Touch {
                //     device_id,
                //     id,
                //     phase,
                //     pos,
                //     force,
                // } => todo!(),
                Event::MouseWheel {
                    unit, delta, phase, ..
                } => {
                    let unit = match unit {
                        MouseWheelUnit::Point => MouseScrollUnit::Pixel,
                        MouseWheelUnit::Line => MouseScrollUnit::Line,
                        MouseWheelUnit::Page => {
                            unimplemented!("this seems to be unused anyways")
                        }
                    };
                    let mut buttons = world.resource_mut::<Messages<MouseWheel>>();
                    buttons.write(MouseWheel {
                        unit,
                        x: delta.x,
                        y: delta.y,
                        window: Entity::PLACEHOLDER,
                        phase: match phase {
                            egui::TouchPhase::Start => BevyTouchPhase::Started,
                            egui::TouchPhase::Move => BevyTouchPhase::Moved,
                            egui::TouchPhase::End => BevyTouchPhase::Ended,
                            egui::TouchPhase::Cancel => BevyTouchPhase::Canceled,
                        },
                    });
                }
                _ => {}
            }
        }
    });
}
