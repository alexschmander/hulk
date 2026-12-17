use std::{collections::HashMap, f32::consts::FRAC_PI_2, ffi::CStr, path::PathBuf, ptr, sync::Arc};

use bevy::{platform::cell::SyncCell, prelude::*};
use mujoco_rs::{
    mujoco_c::{mj_recompile, mjData, mjModel, mjSpec, mjs_getError},
    prelude::{
        Attach, MjData, MjModel, MjSpec, MjtGeomBase, MjtObjBase, SpecElement, SpecItem, SpecObject,
    },
    wrappers::mj_editing::SendableSpec,
};

type MjcfFactory = Arc<dyn Fn() -> Result<MjSpec, String> + Send + Sync>;

#[derive(Clone, Component)]
pub struct MjcfObject {
    factory: MjcfFactory,
    mesh_source: Option<PathBuf>,
    root_body: String,
    pose_target: PoseTarget,
    grounded: bool,
    reapply_pose_on_change: bool,
}

impl std::fmt::Debug for MjcfObject {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter
            .debug_struct("MjcfObject")
            .field("root_body", &self.root_body)
            .field("pose_target", &self.pose_target)
            .field("grounded", &self.grounded)
            .field("reapply_pose_on_change", &self.reapply_pose_on_change)
            .finish_non_exhaustive()
    }
}

#[derive(Clone, Debug)]
enum PoseTarget {
    Fixed,
    FreeJoint(String),
    MocapBody(String),
}

impl MjcfObject {
    pub fn new(path: impl Into<PathBuf>, root_body: impl Into<String>) -> Self {
        let path = path.into();
        Self {
            mesh_source: None,
            factory: Arc::new(move || MjSpec::from_xml(&path).map_err(|error| error.to_string())),
            root_body: root_body.into(),
            pose_target: PoseTarget::Fixed,
            grounded: false,
            reapply_pose_on_change: false,
        }
    }

    /// Reuse immutable geometry meshes across instances of the same MJCF.
    /// Use only when meshes are referenced by geoms, as in the K1 model.
    pub fn from_shared_file(path: impl Into<PathBuf>, root_body: impl Into<String>) -> Self {
        let path = path.into();
        let mut object = Self::new(path.clone(), root_body);
        object.mesh_source = Some(path);
        object
    }

    pub fn from_factory<F>(factory: F, root_body: impl Into<String>) -> Self
    where
        F: Fn() -> Result<MjSpec, String> + Send + Sync + 'static,
    {
        Self {
            factory: Arc::new(factory),
            mesh_source: None,
            root_body: root_body.into(),
            pose_target: PoseTarget::Fixed,
            grounded: false,
            reapply_pose_on_change: false,
        }
    }

    pub fn with_free_joint(mut self, name: impl Into<String>) -> Self {
        self.pose_target = PoseTarget::FreeJoint(name.into());
        self
    }

    pub fn with_mocap_body(mut self, name: impl Into<String>) -> Self {
        self.pose_target = PoseTarget::MocapBody(name.into());
        self
    }

    pub fn grounded(mut self) -> Self {
        self.grounded = true;
        self
    }

    #[cfg(feature = "local")]
    pub fn reapply_pose_on_change(mut self) -> Self {
        self.reapply_pose_on_change = true;
        self
    }
}

#[cfg(any(feature = "local", test))]
#[derive(Component, Debug)]
pub struct MujocoBody {
    name: String,
}

#[cfg(any(feature = "local", test))]
impl MujocoBody {
    pub fn new(object: Entity, name: &str) -> Self {
        Self {
            name: qualified_name(object, name),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, Resource)]
pub enum SimulationMode {
    #[default]
    Running,
    Paused,
}

#[derive(Debug)]
struct ObjectBinding {
    root_body: String,
    pose_target: PoseTarget,
}

#[path = "shared_physics.rs"]
mod shared_physics;
pub use shared_physics::SharedPhysics;

pub struct MujocoWorld {
    pub mode: SimulationMode,
    /// A bounded run consumes this budget under the physics lock.
    pub remaining_steps: Option<u64>,
    pub robots: Vec<Entity>,
    pub balls: Vec<Entity>,
    // Neither entity bits nor MuJoCo indices are stable identifiers for a
    // network client. Keep these across replacement of the same object's spec.
    next_ball_id: u64,
    ball_ids: HashMap<Entity, u64>,
    #[cfg(feature = "distributed")]
    evaluated_time: f64,
    #[cfg(feature = "distributed")]
    prepared: bool,
    spec: SyncCell<Option<SendableSpec>>,
    data: Option<MjData<Box<MjModel>>>,
    objects: HashMap<Entity, ObjectBinding>,
    shared_meshes: HashMap<(PathBuf, String), String>,
    pub generation: u64,
    pub motion_epoch: u64,
    object_epochs: HashMap<Entity, u64>,
}

impl Default for MujocoWorld {
    fn default() -> Self {
        let mut spec = new_spec();
        let model = spec.compile().expect("empty MuJoCo model should compile");

        Self {
            mode: SimulationMode::Paused,
            remaining_steps: None,
            robots: Vec::new(),
            balls: Vec::new(),
            next_ball_id: 1,
            ball_ids: HashMap::new(),
            #[cfg(feature = "distributed")]
            evaluated_time: 0.0,
            #[cfg(feature = "distributed")]
            prepared: false,
            // SAFETY: new_spec creates an independent world with no attachments.
            spec: SyncCell::new(Some(unsafe { spec.into_sendable() })),
            data: Some(MjData::new(Box::new(model))),
            objects: HashMap::new(),
            shared_meshes: HashMap::new(),
            generation: 0,
            motion_epoch: 0,
            object_epochs: HashMap::new(),
        }
    }
}

/// Minimal state needed to render the last completed boundary if an
/// acknowledgement fails. The failed solver is never used to resume play.
#[cfg(feature = "distributed")]
#[derive(Default)]
pub(crate) struct LastBoundary {
    time: f64,
    qpos: Vec<f64>,
    qvel: Vec<f64>,
}

#[cfg(feature = "distributed")]
impl LastBoundary {
    pub fn capture(&mut self, world: &MujocoWorld) {
        let data = world.data();
        self.time = data.time();
        self.qpos.clear();
        self.qpos.extend_from_slice(data.qpos());
        self.qvel.clear();
        self.qvel.extend_from_slice(data.qvel());
    }

    pub fn restore_view(&self, world: &mut MujocoWorld) {
        let data = world.data_mut();
        data.set_time(self.time);
        data.qpos_mut().copy_from_slice(&self.qpos);
        data.qvel_mut().copy_from_slice(&self.qvel);
        world.forward();
    }
}

impl MujocoWorld {
    pub fn data(&self) -> &MjData<Box<MjModel>> {
        self.data.as_ref().expect("MuJoCo model should be compiled")
    }

    pub fn data_mut(&mut self) -> &mut MjData<Box<MjModel>> {
        #[cfg(feature = "distributed")]
        {
            self.prepared = false;
        }
        self.data.as_mut().expect("MuJoCo model should be compiled")
    }

    /// Called at a completed boundary by the local UI and both headless
    /// adapters. An explicit pause cancels any remaining advance budget.
    pub(crate) fn pause(&mut self) -> bool {
        let running = self.mode == SimulationMode::Running;
        self.mode = SimulationMode::Paused;
        self.remaining_steps = None;
        running
    }

    pub(crate) fn play(&mut self, steps: Option<u64>) -> Result<(), String> {
        if let Some(steps) = steps {
            if self.mode != SimulationMode::Paused {
                return Err("Advance requires paused simulation".into());
            }
            if steps == 0 {
                return Err("Advance requires positive steps".into());
            }
        } else if self.remaining_steps.is_some_and(|n| n > 0) {
            return Err("Advance in progress".into());
        }
        self.remaining_steps = steps;
        self.mode = SimulationMode::Running;
        Ok(())
    }

    pub(crate) fn forward(&mut self) {
        #[cfg(feature = "distributed")]
        {
            self.prepared = false;
            self.evaluated_time = self.data().time();
        }
        self.data.as_mut().unwrap().forward();
    }

    /// xpos and xquat are still at the last evaluated state after integration.
    /// The logical clock is already at the *next* tick at that point.
    #[cfg(feature = "distributed")]
    pub(crate) fn sampled_tick(&self) -> u64 {
        (self.evaluated_time / self.data().model_opt().timestep).round() as u64
    }

    /// Only position and velocity calculations are independent of the next
    /// actuator command. Execute them once, while the tick replies are in flight.
    #[cfg(feature = "distributed")]
    pub(crate) fn prepare_kinematics(&mut self) {
        debug_assert!(!self.prepared);
        let data = self.data.as_mut().unwrap();
        data.step1();
        self.evaluated_time = data.time();
        self.prepared = true;
    }

    /// Evaluate dynamics and sensors at the current physics time. Capture all
    /// observations before `integrate`, so no second forward pass is needed.
    pub(crate) fn prepare_step(
        &mut self,
        control: impl FnOnce(&mut MjData<Box<MjModel>>) -> Result<(), String>,
    ) -> Result<(), String> {
        #[cfg(feature = "distributed")]
        {
            if !self.prepared {
                self.prepare_kinematics();
            }
            self.prepared = false;
        }
        let data = self.data.as_mut().unwrap();
        #[cfg(not(feature = "distributed"))]
        data.step1();
        control(data)?;
        // MuJoCo also clears acceleration-sensor caches in this entry point.
        data.forward_skip(mujoco_rs::prelude::MjtStage::mjSTAGE_VEL, false);
        data.check_acc();
        if data.model_opt().enableflags & mujoco_rs::mujoco_c::mjtEnableBit::mjENBL_FWDINV as i32
            != 0
        {
            data.compare_fwd_inv();
        }
        Ok(())
    }

    pub(crate) fn integrate(&mut self) {
        let data = self.data.as_mut().unwrap();
        match data.model_opt().integrator {
            n if n == mujoco_rs::mujoco_c::mjtIntegrator::mjINT_EULER as i32 => data.euler(),
            n if n == mujoco_rs::mujoco_c::mjtIntegrator::mjINT_RK4 as i32 => data.runge_kutta(4),
            _ => data.implicit(),
        }
    }

    fn edit_spec<R>(&mut self, edit: impl FnOnce(&mut MjSpec, &mut Self) -> R) -> R {
        let mut spec = self.spec.get().take().expect("nested model edit").take();
        let result = edit(&mut spec, self);
        // SAFETY: world edits attach only freshly constructed children, which
        // are dropped before returning. No other spec shares these elements,
        // and no user pointers or element handles escape an edit.
        *self.spec.get() = Some(unsafe { spec.into_sendable() });
        result
    }

    fn add_object(&mut self, entity: Entity, object: &MjcfObject) -> Result<(), String> {
        if self.objects.contains_key(&entity) {
            return Err(format!("physics object {entity:?} already exists"));
        }

        let child = (object.factory)()?;
        let meshes: Vec<_> = if object.mesh_source.is_some() {
            child
                .mesh_iter()
                .map(|mesh| mesh.name().to_owned())
                .collect()
        } else {
            Vec::new()
        };
        self.edit_spec(|spec, world| {
            attach_mjcf(spec, entity, child, &object.root_body)?;
            if let Some(source) = &object.mesh_source {
                world.share_meshes(spec, entity, source, meshes)?;
            }
            Ok::<_, String>(())
        })?;
        if object.root_body == "Trunk" {
            self.robots.push(entity);
        }
        if object.root_body == "ball" {
            self.ball_ids.entry(entity).or_insert_with(|| {
                let id = self.next_ball_id;
                self.next_ball_id += 1;
                id
            });
            self.balls.push(entity);
            self.balls.sort_by_key(|ball| self.ball_ids[ball]);
        }
        self.objects.insert(
            entity,
            ObjectBinding {
                root_body: qualified_name(entity, &object.root_body),
                pose_target: match &object.pose_target {
                    PoseTarget::Fixed => PoseTarget::Fixed,
                    PoseTarget::FreeJoint(name) => {
                        PoseTarget::FreeJoint(qualified_name(entity, name))
                    }
                    PoseTarget::MocapBody(name) => {
                        PoseTarget::MocapBody(qualified_name(entity, name))
                    }
                },
            },
        );
        Ok(())
    }

    // Shared-file instances use identical, immutable mesh definitions. Keep
    // one asset per source/name, while bodies, geoms and state stay per object.
    // Otherwise MuJoCo duplicates the mesh BVHs and clears all of them in every
    // collision pass. Procedural factories retain independent assets.
    fn share_meshes(
        &mut self,
        spec: &mut MjSpec,
        entity: Entity,
        source: &std::path::Path,
        meshes: Vec<String>,
    ) -> Result<(), String> {
        let mut aliases = HashMap::new();
        let mut duplicates = Vec::new();
        for name in meshes {
            let attached = qualified_name(entity, &name);
            if spec.mesh(&attached).is_none() {
                continue;
            }
            let next = self.shared_meshes.len();
            let shared = self
                .shared_meshes
                .entry((source.to_owned(), name))
                .or_insert_with(|| format!("shared_mesh_{next}"))
                .clone();
            if spec.mesh(&shared).is_some() {
                duplicates.push(attached.clone());
            } else {
                spec.mesh_mut(&attached)
                    .unwrap()
                    .set_name(&shared)
                    .map_err(|e| e.to_string())?;
            }
            aliases.insert(attached, shared);
        }
        for geom in spec.geom_iter_mut() {
            if let Some(shared) = aliases.get(geom.meshname()) {
                geom.set_meshname(shared);
            }
        }
        for name in duplicates {
            let mesh = spec.mesh_mut(&name).unwrap();
            // The spec owns this element; all geometry references were replaced
            // above and no Rust borrow of the mesh survives this deletion.
            unsafe { mesh.delete() }.map_err(|e| e.to_string())?;
        }
        Ok(())
    }

    fn remove_object(&mut self, entity: Entity) -> Result<bool, String> {
        let removed = self.detach_object(entity)?;
        self.ball_ids.remove(&entity);
        self.object_epochs.remove(&entity);
        Ok(removed)
    }

    fn detach_object(&mut self, entity: Entity) -> Result<bool, String> {
        let Some(binding) = self.objects.get(&entity) else {
            return Ok(false);
        };
        let root = binding.root_body.clone();
        self.edit_spec(|spec, _| {
            let body = spec
                .body_mut(&root)
                .ok_or_else(|| format!("MuJoCo body {root:?} does not exist"))?;
            // SAFETY: this is a fresh lookup and no subtree handles are retained.
            unsafe { body.delete() }.map_err(|error| error.to_string())
        })?;
        self.objects.remove(&entity);
        self.balls.retain(|ball| *ball != entity);
        self.robots.retain(|robot| *robot != entity);
        Ok(true)
    }

    pub(crate) fn ball_id(&self, entity: Entity) -> u64 {
        self.ball_ids[&entity]
    }

    #[cfg(feature = "distributed")]
    pub(crate) fn ball_entity(&self, id: u64) -> Option<Entity> {
        self.balls
            .iter()
            .copied()
            .find(|&entity| self.ball_id(entity) == id)
    }

    pub fn object_epoch(&self, entity: Entity) -> u64 {
        self.object_epochs.get(&entity).copied().unwrap_or_default()
    }
    pub fn set_object_pose(&mut self, entity: Entity, transform: Transform) -> Result<(), String> {
        self.set_object_pose_with_velocity(entity, transform, true)
    }
    pub(crate) fn set_object_velocity(
        &mut self,
        entity: Entity,
        velocity: [f64; 3],
    ) -> Result<(), String> {
        let binding = self
            .objects
            .get(&entity)
            .ok_or_else(|| format!("Unknown object {entity:?}"))?;
        let PoseTarget::FreeJoint(joint) = &binding.pose_target else {
            return Err("Object has no free joint".into());
        };
        let data = self.data.as_mut().unwrap();
        let info = data
            .joint(joint)
            .ok_or_else(|| "Missing free joint".to_owned())?;
        info.view_mut(data).qvel[..3].copy_from_slice(&velocity);
        #[cfg(feature = "distributed")]
        {
            self.prepared = false;
        }
        Ok(())
    }
    pub(crate) fn set_object_pose_with_velocity(
        &mut self,
        entity: Entity,
        transform: Transform,
        clear_velocity: bool,
    ) -> Result<(), String> {
        let binding = self
            .objects
            .get(&entity)
            .ok_or_else(|| format!("unknown physics object {entity:?}"))?;
        let data = self.data.as_mut().expect("MuJoCo model should be compiled");
        Self::set_pose(data, &binding.pose_target, transform, clear_velocity)?;
        self.mark_placement(entity);
        Ok(())
    }

    fn mark_placement(&mut self, entity: Entity) {
        *self.object_epochs.entry(entity).or_default() += 1;
        if self.robots.contains(&entity) {
            self.motion_epoch += 1;
        }
        #[cfg(feature = "distributed")]
        {
            self.prepared = false;
            self.evaluated_time = self.data().time();
        }
    }

    fn set_pose(
        data: &mut MjData<Box<MjModel>>,
        target: &PoseTarget,
        transform: Transform,
        clear_velocity: bool,
    ) -> Result<(), String> {
        let (position, rotation) = to_mujoco(transform);

        match target {
            PoseTarget::Fixed => return Err("Physics object is fixed".into()),
            PoseTarget::FreeJoint(joint) => {
                let info = data
                    .joint(joint)
                    .ok_or_else(|| format!("MuJoCo joint {joint:?} does not exist"))?;
                let mut view = info.view_mut(data);

                if view.qpos.len() != 7 || view.qvel.len() != 6 {
                    return Err(format!("MuJoCo joint {joint:?} is not free"));
                }

                view.qpos.copy_from_slice(&[
                    position[0],
                    position[1],
                    position[2],
                    rotation[0],
                    rotation[1],
                    rotation[2],
                    rotation[3],
                ]);
                if clear_velocity {
                    view.qvel.fill(0.0);
                }
            }
            PoseTarget::MocapBody(body) => {
                let body_id = data
                    .model()
                    .name_to_id(MjtObjBase::mjOBJ_BODY, body)
                    .ok_or_else(|| format!("MuJoCo body {body:?} does not exist"))?;
                let mocap_id = usize::try_from(data.model().body_mocapid()[body_id])
                    .map_err(|_| format!("MuJoCo body {body:?} is not a mocap body"))?;
                data.mocap_pos_mut()[mocap_id] = position;
                data.mocap_quat_mut()[mocap_id] = rotation;
            }
        }

        data.forward();
        Ok(())
    }

    pub fn object_pose(&self, entity: Entity) -> Option<Transform> {
        let binding = self.objects.get(&entity)?;
        self.body_pose(&binding.root_body)
    }

    pub fn contains_object(&self, entity: Entity) -> bool {
        self.objects.contains_key(&entity)
    }

    pub fn ground_object(&mut self, entity: Entity, transform: Transform) -> Result<(), String> {
        let binding = self.objects.get(&entity).ok_or("Unknown physics object")?;
        let data = self.data.as_mut().expect("MuJoCo model should be compiled");
        Self::ground(data, binding, transform)?;
        self.mark_placement(entity);
        Ok(())
    }

    fn ground(
        data: &mut MjData<Box<MjModel>>,
        binding: &ObjectBinding,
        mut transform: Transform,
    ) -> Result<Transform, String> {
        Self::set_pose(data, &binding.pose_target, transform, true)?;
        let minimum_z = Self::minimum_z(data, binding).ok_or("Physics object has no geometry")?;
        transform.translation.y -= minimum_z as f32;
        Self::set_pose(data, &binding.pose_target, transform, true)?;
        Ok(transform)
    }

    /// Test the staged posture on a copy. Nothing on the running timeline,
    /// including solver history and camera epochs, changes during a preview.
    #[cfg(feature = "distributed")]
    pub(crate) fn ground_preview(
        &self,
        data: &mut MjData<Box<MjModel>>,
        entity: Entity,
        transform: Transform,
    ) -> Result<Transform, String> {
        let binding = self.objects.get(&entity).ok_or("Unknown physics object")?;
        Self::ground(data, binding, transform)
    }

    /// The caller stages, validates and commits under one world lock.
    #[cfg(feature = "distributed")]
    pub(crate) fn commit_preview(
        &mut self,
        data: MjData<Box<MjModel>>,
        entities: impl IntoIterator<Item = Entity>,
    ) {
        // The preview owns a clone of this exact model. Swap it in so dropping
        // the old data releases its pool (mj_copyData clears the pool pointer).
        *self.data_mut() = data;
        for entity in entities {
            self.mark_placement(entity);
        }
    }

    #[cfg(test)]
    fn minimum_object_z(&self, entity: Entity) -> Option<f64> {
        Self::minimum_z(self.data.as_ref()?, self.objects.get(&entity)?)
    }

    fn minimum_z(data: &MjData<Box<MjModel>>, binding: &ObjectBinding) -> Option<f64> {
        let model = data.model();
        let root = model.name_to_id(MjtObjBase::mjOBJ_BODY, &binding.root_body)?;
        let parents = model.body_parentid();

        model
            .geom_bodyid()
            .iter()
            .enumerate()
            .filter_map(|(geom, &body)| {
                if model.geom_contype()[geom] == 0 && model.geom_conaffinity()[geom] == 0 {
                    return None;
                }
                let body = usize::try_from(body).ok()?;
                is_descendant(body, root, parents).then(|| {
                    let [cx, cy, cz, hx, hy, hz] = model.geom_aabb()[geom];
                    let [_, _, _, _, _, _, r20, r21, r22] = data.geom_xmat()[geom];
                    let center = data.geom_xpos()[geom][2] + r20 * cx + r21 * cy + r22 * cz;
                    center - r20.abs() * hx - r21.abs() * hy - r22.abs() * hz
                })
            })
            .filter(|height| height.is_finite())
            .reduce(f64::min)
    }

    fn body_pose(&self, name: &str) -> Option<Transform> {
        let data = self.data.as_ref()?;
        let body = data.body(name)?.view(data);
        Some(from_mujoco(
            [body.xpos[0], body.xpos[1], body.xpos[2]],
            [body.xquat[0], body.xquat[1], body.xquat[2], body.xquat[3]],
        ))
    }

    fn recompile(&mut self) {
        // mj_recompile reinitializes the contents of mjData in place.
        self.data_mut().set_threadpool(0);
        self.edit_spec(|spec, world| {
            let result = unsafe {
                let data = world.data_mut();
                let model = data.model_mut().ffi_mut() as *mut mjModel;
                let data = data.ffi_mut() as *mut mjData;
                mj_recompile(spec.ffi_mut() as *mut mjSpec, ptr::null(), model, data)
            };
            if result != 0 {
                std::mem::forget(world.data.take().expect("MuJoCo data should exist"));
                let error = unsafe { mjs_getError(spec.ffi_mut()) };
                let message = if error.is_null() {
                    "unknown error".into()
                } else {
                    unsafe { CStr::from_ptr(error) }.to_string_lossy()
                };
                panic!("MuJoCo model compilation failed: {message}");
            }
        });
        self.forward();
    }
}

pub struct MujocoWorldPlugin;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, SystemSet)]
pub struct MujocoModelUpdateSet;

#[cfg(feature = "local")]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, SystemSet)]
pub struct MujocoPoseUpdateSet;

impl Plugin for MujocoWorldPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<SharedPhysics>()
            .configure_sets(PreUpdate, MujocoModelUpdateSet)
            .add_systems(PreUpdate, update_objects.in_set(MujocoModelUpdateSet));
        #[cfg(feature = "local")]
        app.add_systems(Update, sync_bodies.in_set(MujocoPoseUpdateSet));
    }
}

fn update_objects(
    mut removed: RemovedComponents<MjcfObject>,
    objects: Query<(Entity, Ref<MjcfObject>, Option<&Transform>)>,
    physics: Res<SharedPhysics>,
) {
    let removed: Vec<_> = removed.read().collect();
    let changed: Vec<_> = objects
        .iter()
        .filter(|(_, object, _)| object.is_changed())
        .map(|(entity, object, transform)| {
            (
                entity,
                (*object).clone(),
                transform.copied().unwrap_or_default(),
                object.is_added(),
            )
        })
        .collect();
    if removed.is_empty() && changed.is_empty() {
        return;
    }
    physics.edit(move |world| {
        let mut modified = false;
        for entity in removed {
            modified |= world.remove_object(entity)?;
        }
        let mut poses_to_apply = Vec::new();
        let mut preserved_joints = Vec::new();
        for (entity, object, transform, added) in changed {
            if !added {
                // mj_recompile preserves the state of surviving joints, but
                // detaching a spec destroys its joint identity. Retain the
                // full pose, spin and linear velocity on ball tuning changes.
                if !object.reapply_pose_on_change
                    && let PoseTarget::FreeJoint(name) = &object.pose_target
                {
                    let name = qualified_name(entity, name);
                    let data = world.data();
                    if let Some(joint) = data.joint(&name) {
                        let view = joint.view(data);
                        preserved_joints.push((name, view.qpos.to_vec(), view.qvel.to_vec()));
                    }
                }
                world.detach_object(entity)?;
            }
            world.add_object(entity, &object)?;
            if !matches!(object.pose_target, PoseTarget::Fixed)
                && (added || object.reapply_pose_on_change)
            {
                poses_to_apply.push((entity, transform, added && object.grounded));
            }
            modified = true;
        }
        if !modified {
            return Ok(());
        }
        world.recompile();
        if !preserved_joints.is_empty() {
            let data = world.data_mut();
            for (name, position, velocity) in preserved_joints {
                let info = data
                    .joint(&name)
                    .ok_or_else(|| format!("Lost free joint {name} during recompile"))?;
                let mut view = info.view_mut(data);
                view.qpos.copy_from_slice(&position);
                view.qvel.copy_from_slice(&velocity);
            }
            world.forward();
        }
        world.generation += 1;
        for (entity, transform, grounded) in poses_to_apply {
            if grounded {
                world.ground_object(entity, transform)?;
            } else {
                world.set_object_pose(entity, transform)?;
            }
        }
        Ok(())
    });
}

#[cfg(feature = "local")]
fn sync_bodies(
    physics: Res<SharedPhysics>,
    mut bodies: Query<(&MujocoBody, &mut Transform, Option<&mut Visibility>)>,
) {
    let world = physics.view();
    for (body, mut transform, visibility) in &mut bodies {
        if let Some(pose) = world.body_pose(&body.name) {
            *transform = pose;
            if let Some(mut visibility) = visibility {
                *visibility = Visibility::Visible;
            }
        }
    }
}

fn new_spec() -> MjSpec {
    let mut spec = MjSpec::new();
    let world = spec.world_body_mut();
    world
        .add_geom()
        .with_name("ground")
        .with_type(MjtGeomBase::mjGEOM_PLANE)
        .with_size([0.0, 0.0, 0.01]);
    world
        .add_frame()
        .set_name("object_attachments")
        .expect("attachment frame name should be unique");
    spec
}

fn attach_mjcf(
    spec: &mut MjSpec,
    entity: Entity,
    mut child: MjSpec,
    root_body: &str,
) -> Result<(), String> {
    let prefix = format!("object_{}_", entity.to_bits());
    let parent = spec
        .frame_mut("object_attachments")
        .expect("attachment frame should exist");
    let child = child
        .body_mut(root_body)
        .ok_or_else(|| format!("MJCF root body {root_body:?} does not exist"))?;
    parent
        .attach_by_deep_copy(child, &prefix, "")
        .map_err(|e| e.to_string())
}

fn qualified_name(entity: Entity, name: &str) -> String {
    format!("object_{}_{name}", entity.to_bits())
}

fn is_descendant(mut body: usize, root: usize, parents: &[i32]) -> bool {
    for _ in 0..parents.len() {
        if body == root {
            return true;
        }
        let Ok(parent) = usize::try_from(parents[body]) else {
            return false;
        };
        if parent == body {
            return false;
        }
        body = parent;
    }
    false
}

pub(crate) fn from_mujoco(position: [f64; 3], rotation: [f64; 4]) -> Transform {
    let basis = Quat::from_rotation_x(-FRAC_PI_2);
    let rotation = Quat::from_xyzw(
        rotation[1] as f32,
        rotation[2] as f32,
        rotation[3] as f32,
        rotation[0] as f32,
    );

    Transform::from_translation(Vec3::new(
        position[0] as f32,
        position[2] as f32,
        -position[1] as f32,
    ))
    .with_rotation(basis * rotation * basis.inverse())
}

fn to_mujoco(transform: Transform) -> ([f64; 3], [f64; 4]) {
    let basis = Quat::from_rotation_x(-FRAC_PI_2);
    let rotation = (basis.inverse() * transform.rotation * basis).normalize();
    let position = transform.translation;

    (
        [position.x as f64, -position.z as f64, position.y as f64],
        [
            rotation.w as f64,
            rotation.x as f64,
            rotation.y as f64,
            rotation.z as f64,
        ],
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        parameters::BallParameters,
        scene::{
            ball::ball_spec,
            goal::{GOAL_HEIGHT, dimensions, goal_spec},
        },
    };
    use types::field_dimensions::FieldDimensions;

    const ROBOT_MJCF: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/assets/k1_robot.xml");

    fn ball_object() -> MjcfObject {
        let parameters = BallParameters {
            mass: 0.450,
            joint_damping: 0.002,
            joint_friction_loss: 0.0,
            friction: [1.0, 0.005, 0.0001],
            solref: [0.08, 0.25],
            solimp: [0.9, 0.95, 0.001, 0.5, 2.0],
        };
        MjcfObject::from_factory(move || ball_spec(0.105, &parameters), "ball")
            .with_free_joint("ball_free_joint")
    }

    fn goal_object() -> MjcfObject {
        let dimensions = dimensions(&FieldDimensions::SPL_2025, GOAL_HEIGHT as f32);
        MjcfObject::from_factory(move || goal_spec(dimensions), "goal").with_mocap_body("goal")
    }

    fn mesh_test_world(ids: &[Entity], shared: bool) -> MujocoWorld {
        let mut world = MujocoWorld::default();
        for &id in ids {
            let object = if shared {
                MjcfObject::from_shared_file(ROBOT_MJCF, "Trunk")
            } else {
                MjcfObject::from_factory(
                    || MjSpec::from_xml(ROBOT_MJCF).map_err(|e| e.to_string()),
                    "Trunk",
                )
            }
            .with_free_joint("world_joint");
            world.add_object(id, &object).unwrap();
        }
        world.recompile();
        for (i, &id) in ids.iter().enumerate() {
            world
                .ground_object(id, Transform::from_xyz(i as f32, 0.0, 0.0))
                .unwrap();
        }
        world
    }

    #[test]
    fn parallel_islands_preserve_motion_and_release_workers_on_rebuild() {
        let mut entities = World::new();
        let ids = [entities.spawn_empty().id(), entities.spawn_empty().id()];
        let mut world = mesh_test_world(&ids, true);
        let mut serial = world.data().clone();
        world.data_mut().set_threadpool(1);
        assert_ne!(world.data().ffi().threadpool, 0);
        for _ in 0..100 {
            world.prepare_step(|_| Ok(())).unwrap();
            world.integrate();
            serial.step();
            for (parallel, reference) in world.data().qpos().iter().zip(serial.qpos()) {
                assert!((parallel - reference).abs() < 1e-10);
            }
        }
        assert!(world.data().ffi().nisland >= 2);
        world.remove_object(ids[1]).unwrap();
        world.recompile();
        assert_eq!(world.data().ffi().threadpool, 0);
        world.data_mut().step();
    }

    /// Measures the split step alone, without robot code, network or rendering.
    #[test]
    #[ignore = "manual MuJoCo timing comparison"]
    fn bench_mujoco_threads() {
        use std::time::Instant;

        let mut entities = World::new();
        let ids: Vec<_> = (0..10).map(|_| entities.spawn_empty().id()).collect();
        let available = std::thread::available_parallelism().map_or(1, usize::from);
        for count in [1, 2, 10] {
            let mut world = mesh_test_world(&ids[..count], true);
            let initial = world.data().clone();
            for threads in [1, 2, 4, 8, 16, 32].into_iter().filter(|n| *n <= available) {
                let mut trials = [0.0; 5];
                for elapsed in &mut trials {
                    *world.data_mut() = initial.clone();
                    world.data_mut().set_threadpool(threads as i32 - 1);
                    let mut advance = |steps| {
                        for _ in 0..steps {
                            world.prepare_step(|_| Ok(())).unwrap();
                            world.integrate();
                        }
                    };
                    advance(100);
                    let start = Instant::now();
                    advance(500);
                    *elapsed = start.elapsed().as_secs_f64() * 1e6 / 500.;
                }
                trials.sort_by(f64::total_cmp);
                eprintln!(
                    "{count} robots, {threads} threads: {:.1} µs/step (median)",
                    trials[2]
                );
            }
        }
    }

    #[test]
    fn shared_meshes_preserve_collision_dynamics_sensors_and_visibility() {
        use mujoco_rs::mujoco_c::mjtIntegrator;
        let mut entities = World::new();
        let ids: Vec<_> = (0..4).map(|_| entities.spawn_empty().id()).collect();
        let before = mesh_test_world(&ids, false);
        let after = mesh_test_world(&ids, true);
        let old = before.data().model().ffi();
        let new = after.data().model().ffi();
        assert_eq!(old.nbody, new.nbody);
        assert_eq!(old.ngeom, new.ngeom);
        assert_eq!(old.nmesh, new.nmesh * 4);
        assert!(new.nbvh < old.nbvh / 3);
        for integrator in [
            mjtIntegrator::mjINT_EULER,
            mjtIntegrator::mjINT_IMPLICIT,
            mjtIntegrator::mjINT_IMPLICITFAST,
            mjtIntegrator::mjINT_RK4,
        ] {
            let mut reference = before.data().clone();
            let mut candidate = after.data().clone();
            // These models are exclusively owned. The integrator changes no array sizes.
            unsafe {
                reference.model_mut().opt_mut().integrator = integrator as i32;
                candidate.model_mut().opt_mut().integrator = integrator as i32;
            }
            for tick in 0..100 {
                for (i, value) in reference.ctrl_mut().iter_mut().enumerate() {
                    *value = (tick as f64 * 0.05 + i as f64 * 0.1).sin() * 0.1;
                }
                candidate.ctrl_mut().copy_from_slice(reference.ctrl());
                reference.step();
                candidate.step();
                for (actual, expected) in candidate
                    .qpos()
                    .iter()
                    .chain(candidate.qvel())
                    .chain(candidate.sensordata())
                    .zip(
                        reference
                            .qpos()
                            .iter()
                            .chain(reference.qvel())
                            .chain(reference.sensordata()),
                    )
                {
                    assert!(
                        (actual - expected).abs() < 1e-10,
                        "{integrator:?} tick {tick}: {actual} != {expected}"
                    );
                }
            }
            for x in [-0.2, 0.0, 0.2, 1.0, 2.0, 3.0] {
                let query = |data: &mut MjData<Box<MjModel>>| {
                    data.ray(&[x, -2.0, 0.5], &[0.0, 1.0, 0.0], None, true, None, None)
                };
                assert_eq!(query(&mut reference), query(&mut candidate));
            }
        }
    }

    #[test]
    fn shared_meshes_survive_owner_removal_and_reuse_on_addition() {
        let mut entities = World::new();
        let ids: Vec<_> = (0..4).map(|_| entities.spawn_empty().id()).collect();
        let mut world = mesh_test_world(&ids[..3], true);
        let meshes = world.data().model().ffi().nmesh;
        let pose = world.body_pose(&qualified_name(ids[1], "Trunk")).unwrap();
        world.remove_object(ids[0]).unwrap();
        world.recompile();
        assert_eq!(world.data().model().ffi().nmesh, meshes);
        assert_eq!(
            world.body_pose(&qualified_name(ids[1], "Trunk")).unwrap(),
            pose
        );
        world
            .add_object(
                ids[3],
                &MjcfObject::from_shared_file(ROBOT_MJCF, "Trunk").with_free_joint("world_joint"),
            )
            .unwrap();
        world.recompile();
        assert_eq!(world.data().model().ffi().nmesh, meshes);
        assert_eq!(
            world.body_pose(&qualified_name(ids[1], "Trunk")).unwrap(),
            pose
        );
    }

    #[test]
    fn sampled_step_matches_mujoco_integrators_and_capture_time() {
        use mujoco_rs::mujoco_c::mjtIntegrator;
        for integrator in [
            mjtIntegrator::mjINT_EULER,
            mjtIntegrator::mjINT_IMPLICIT,
            mjtIntegrator::mjINT_IMPLICITFAST,
            mjtIntegrator::mjINT_RK4,
        ] {
            let mut app = App::new();
            app.add_plugins((MinimalPlugins, MujocoWorldPlugin));
            app.world_mut().spawn((
                MjcfObject::new(ROBOT_MJCF, "Trunk")
                    .with_free_joint("world_joint")
                    .grounded(),
                Transform::default(),
            ));
            app.update();
            let mut world = app.world().resource::<SharedPhysics>().lock();
            // The model is exclusively owned; changing integrators does not resize data.
            unsafe {
                world.data_mut().model_mut().opt_mut().integrator = integrator as i32;
            }
            let mut reference = world.data().clone();
            for tick in 0..100 {
                let control = (tick as f64 * 0.05).sin() * 0.1;
                reference.ctrl_mut().fill(control);
                let capture_time = world.data().time();
                world
                    .prepare_step(|data| {
                        data.ctrl_mut().fill(control);
                        Ok(())
                    })
                    .unwrap();
                assert_eq!(world.data().time(), capture_time);
                let sensors = world.data().sensordata().to_vec();
                world.integrate();
                reference.step();
                assert_eq!(world.data().time(), reference.time());
                for (actual, expected) in world
                    .data()
                    .qpos()
                    .iter()
                    .chain(world.data().qvel())
                    .zip(reference.qpos().iter().chain(reference.qvel()))
                {
                    assert!(
                        (actual - expected).abs() < 1e-10,
                        "{integrator:?} tick {tick}: {actual} != {expected}"
                    );
                }
                // MuJoCo's ordinary step leaves sensors at its pre-integration state.
                // RK4 also evaluates intermediate sensors during its four stages.
                if integrator != mjtIntegrator::mjINT_RK4 {
                    for (index, (actual, expected)) in
                        sensors.iter().zip(reference.sensordata()).enumerate()
                    {
                        assert!(
                            (actual - expected).abs() < 1e-9,
                            "{integrator:?} tick {tick} sensor {index}: {actual} != {expected}"
                        );
                    }
                }
                // Exercise both ways of reaching the next control callback.
                // Overlap must not run position/velocity dynamics twice or
                // change the next command's effect.
                #[cfg(feature = "distributed")]
                if tick % 3 != 0 {
                    world.prepare_kinematics();
                }
            }
        }
    }

    #[test]
    fn coordinate_conversion_round_trips() {
        let input = Transform::from_xyz(1.0, 2.0, 3.0).with_rotation(Quat::from_euler(
            EulerRot::XYZ,
            0.2,
            -0.4,
            0.7,
        ));
        let (position, rotation) = to_mujoco(input);
        let output = from_mujoco(position, rotation);

        assert!(input.translation.abs_diff_eq(output.translation, 1e-6));
        assert!(input.rotation.abs_diff_eq(output.rotation, 1e-6));
    }

    #[test]
    fn objects_are_grounded_and_removed() {
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, MujocoWorldPlugin));

        let ball = app
            .world_mut()
            .spawn((ball_object().grounded(), Transform::from_xyz(1.0, 0.0, 2.0)))
            .id();
        let robot = app
            .world_mut()
            .spawn((
                MjcfObject::new(ROBOT_MJCF, "Trunk")
                    .with_free_joint("world_joint")
                    .grounded(),
                Transform::from_xyz(-1.0, 0.0, 0.0),
            ))
            .id();
        let goal = app
            .world_mut()
            .spawn((
                goal_object().grounded(),
                Transform::from_xyz(0.0, 0.0, -2.0),
            ))
            .id();
        app.update();

        let world = app.world().resource::<SharedPhysics>().lock();
        for object in [ball, robot, goal] {
            assert!(world.minimum_object_z(object).unwrap().abs() < 1e-6);
        }
        let ball_body = MujocoBody::new(ball, "ball");
        let ball_pose = world.body_pose(&ball_body.name).unwrap();
        assert!((ball_pose.translation.x - 1.0).abs() < 1e-6);
        assert!((ball_pose.translation.z - 2.0).abs() < 1e-6);

        drop(world);
        app.world_mut().despawn(ball);
        app.update();
        assert!(
            app.world()
                .resource::<SharedPhysics>()
                .lock()
                .body_pose(&ball_body.name)
                .is_none()
        );
    }

    #[cfg(feature = "local")]
    #[test]
    fn panel_pose_update_does_not_wait_for_busy_physics() {
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, MujocoWorldPlugin));
        let ball = app.world_mut().spawn(ball_object()).id();
        let visual = app
            .world_mut()
            .spawn((MujocoBody::new(ball, "ball"), Transform::default()))
            .id();
        app.update();
        let previous = *app.world().get::<Transform>(visual).unwrap();
        let shared = app.world().resource::<SharedPhysics>().clone();
        let (sender, receiver) = std::sync::mpsc::channel();
        let worker = std::thread::spawn(move || {
            let _world = shared.lock();
            sender.send(()).unwrap();
            std::thread::sleep(std::time::Duration::from_millis(150));
        });
        receiver.recv().unwrap();
        let started = std::time::Instant::now();
        app.update();
        let elapsed = started.elapsed();
        worker.join().unwrap();
        assert_eq!(*app.world().get::<Transform>(visual).unwrap(), previous);
        assert!(
            elapsed < std::time::Duration::from_millis(50),
            "panel update waited {elapsed:?} for physics"
        );
    }

    #[test]
    fn pending_model_changes_survive_a_busy_frame() {
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, MujocoWorldPlugin));
        let old = app.world_mut().spawn(ball_object()).id();
        app.update();
        let shared = app.world().resource::<SharedPhysics>().clone();
        let previous = shared.view();
        let moved = Transform::from_xyz(1.0, 0.5, 2.0);
        let new = app.world_mut().spawn((ball_object(), moved)).id();
        app.world_mut().despawn(old);
        let (sender, receiver) = std::sync::mpsc::channel();
        let other = shared.clone();
        let worker = std::thread::spawn(move || {
            let mut world = other.lock();
            sender.send(()).unwrap();
            std::thread::sleep(std::time::Duration::from_millis(150));
            other.apply_edits(&mut world);
            other.publish_view_if_requested(&world);
        });
        receiver.recv().unwrap();
        let started = std::time::Instant::now();
        app.update();
        let elapsed = started.elapsed();
        worker.join().unwrap();
        assert!(
            elapsed < std::time::Duration::from_millis(50),
            "scene update waited {elapsed:?}"
        );
        let current = shared.view();
        assert!(current.object_pose(old).is_none());
        assert!(
            current
                .object_pose(new)
                .unwrap()
                .translation
                .distance(moved.translation)
                < 1e-6
        );
        assert!(previous.object_pose(old).is_some());
        assert!(previous.object_pose(new).is_none());
        assert!(shared.take_edit_error().is_none());
    }

    #[test]
    fn snapshot_motion_pose_matches_robot_observation() {
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, MujocoWorldPlugin));
        let robot = app
            .world_mut()
            .spawn((
                MjcfObject::from_shared_file(ROBOT_MJCF, "Trunk")
                    .with_free_joint("world_joint")
                    .grounded(),
                Transform::from_xyz(1.0, 0.0, 2.0).with_rotation(Quat::from_rotation_y(0.7)),
            ))
            .id();
        app.update();
        let physics = app.world().resource::<SharedPhysics>();
        let expected = {
            let mut world = physics.lock();
            let binding = crate::robot_io::RobotBinding::new(
                world.data(),
                &format!("object_{}_", robot.to_bits()),
            )
            .unwrap();
            binding.reset_joints(world.data_mut());
            world.forward();
            binding.observe(world.data())
        };
        let view = physics.view();
        let (ground, position) = view.motion_pose(robot).unwrap();
        assert_eq!(ground, expected.ground_to_world);
        assert_eq!(position.coords, expected.robot_to_world.translation.vector);
        assert_eq!(view.object_pose(robot), physics.lock().object_pose(robot));
    }

    #[test]
    fn structural_changes_preserve_existing_state() {
        let mut app = App::new();
        app.add_plugins((MinimalPlugins, MujocoWorldPlugin));
        app.world().resource::<SharedPhysics>().lock().mode = SimulationMode::Paused;

        let ball = app.world_mut().spawn(ball_object()).id();
        let robot = app
            .world_mut()
            .spawn(MjcfObject::new(ROBOT_MJCF, "Trunk").with_free_joint("world_joint"))
            .id();
        let goal = app.world_mut().spawn(goal_object()).id();
        app.update();

        let ball_pose =
            Transform::from_xyz(1.2, 0.8, -2.3).with_rotation(Quat::from_rotation_y(0.4));
        let goal_pose =
            Transform::from_xyz(-1.5, 0.0, 2.0).with_rotation(Quat::from_rotation_y(-0.6));
        let ball_joint = qualified_name(ball, "ball_free_joint");
        let robot_joint = qualified_name(robot, "Left_Knee_Pitch");

        {
            let mut world = app.world().resource::<SharedPhysics>().lock();
            world.set_object_pose(ball, ball_pose).unwrap();
            world.set_object_pose(goal, goal_pose).unwrap();
            let data = world.data.as_mut().unwrap();
            data.joint(&ball_joint)
                .unwrap()
                .view_mut(data)
                .qvel
                .copy_from_slice(&[0.1, -0.2, 0.3, -0.4, 0.5, -0.6]);
            let mut joint = data.joint(&robot_joint).unwrap().view_mut(data);
            joint.qpos[0] = 0.7;
            joint.qvel[0] = -0.8;
            let actuator = data
                .model()
                .name_to_id(MjtObjBase::mjOBJ_ACTUATOR, &robot_joint)
                .unwrap();
            data.ctrl_mut()[actuator] = 3.25;
            data.set_time(12.5);
            data.forward();
        }

        let expected = state(&app, ball, robot, goal);
        let added = app.world_mut().spawn(ball_object()).id();
        app.update();
        assert_state_eq(&expected, &state(&app, ball, robot, goal));

        app.world_mut().despawn(added);
        app.update();
        assert_state_eq(&expected, &state(&app, ball, robot, goal));
    }

    struct State {
        ball_qpos: Vec<f64>,
        ball_qvel: Vec<f64>,
        robot_qpos: Vec<f64>,
        robot_qvel: Vec<f64>,
        robot_ctrl: f64,
        goal_pose: Transform,
        time: f64,
    }

    fn state(app: &App, ball: Entity, robot: Entity, goal: Entity) -> State {
        let world = app.world().resource::<SharedPhysics>().lock();
        let data = world.data.as_ref().unwrap();
        let ball_joint = data
            .joint(&qualified_name(ball, "ball_free_joint"))
            .unwrap()
            .view(data);
        let robot_name = qualified_name(robot, "Left_Knee_Pitch");
        let robot_joint = data.joint(&robot_name).unwrap().view(data);
        let actuator = data
            .model()
            .name_to_id(MjtObjBase::mjOBJ_ACTUATOR, &robot_name)
            .unwrap();

        State {
            ball_qpos: ball_joint.qpos.to_vec(),
            ball_qvel: ball_joint.qvel.to_vec(),
            robot_qpos: robot_joint.qpos.to_vec(),
            robot_qvel: robot_joint.qvel.to_vec(),
            robot_ctrl: data.ctrl()[actuator],
            goal_pose: world.object_pose(goal).unwrap(),
            time: data.time(),
        }
    }

    fn assert_state_eq(expected: &State, actual: &State) {
        assert_eq!(expected.ball_qpos, actual.ball_qpos);
        assert_eq!(expected.ball_qvel, actual.ball_qvel);
        assert_eq!(expected.robot_qpos, actual.robot_qpos);
        assert_eq!(expected.robot_qvel, actual.robot_qvel);
        assert_eq!(expected.robot_ctrl, actual.robot_ctrl);
        assert!(
            expected
                .goal_pose
                .translation
                .abs_diff_eq(actual.goal_pose.translation, 1e-12)
        );
        assert!(
            expected
                .goal_pose
                .rotation
                .abs_diff_eq(actual.goal_pose.rotation, 1e-12)
        );
        assert_eq!(expected.time, actual.time);
    }
}
