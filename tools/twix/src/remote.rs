//! The match connection outlives individual ROS-Z connections and viewer panels.
//! A roster binding is the only authority for joining a robot's transport scope.
use crate::{PanelKind, backend::RobotBackend};
use color_eyre::Result;
use eframe::egui::{self, Context, Ui};
use simulator_protocol::{Client, Command, Phase, Player, Snapshot, robot_id, robot_namespace};
use std::{
    sync::{
        Arc, Mutex, Weak,
        atomic::{AtomicUsize, Ordering},
        mpsc::{self, TryRecvError},
    },
    time::{Duration, Instant},
};
use tokio::runtime::Handle;
use tokio_util::task::AbortOnDropHandle;

#[cfg(test)]
pub(crate) mod tests;

/// An unconnected peer while waiting for an assigned instance. In particular
/// this isn't the simulator root that discovers children, including candidates.
pub const IDLE_SCOPE: &str = "hulk_simulator/viewer";
pub const STALE_AFTER: Duration = Duration::from_secs(2);

fn session_key() -> egui::Id {
    egui::Id::unique("twix_remote_match")
}

pub struct Session {
    pub address: String,
    pub client: Client,
    panels: AtomicUsize,
    inspection: Mutex<Option<String>>,
}

impl Session {
    pub fn get(context: &Context) -> Option<Arc<Self>> {
        context
            .data(|data| data.get_temp::<Weak<Session>>(session_key()))?
            .upgrade()
    }

    pub fn stale(&self) -> bool {
        self.client.age().is_none_or(|age| age > STALE_AFTER)
    }

    pub fn inspection_error(&self, backend: &RobotBackend, panel: PanelKind) -> Option<String> {
        if let Some(message) = self.inspection.lock().unwrap().clone() {
            return Some(message);
        }
        // A click in one pane can change the namespace before the other panes
        // paint, and a replacement can arrive between two calls to poll().
        let namespace = backend.namespace();
        let binding = self
            .client
            .snapshot()
            .and_then(|frame| Target::resolve(&frame, &namespace));
        if self.stale()
            || binding.as_ref().map(|target| target.scope.as_str()) != backend.transport_scope()
        {
            return Some(format!("Switching the connection to {namespace}…"));
        }
        schema_error(backend, panel)
    }

    /// The last panel to close releases only operator ownership. Robot panels
    /// can still inspect the active roster without holding the match lease.
    pub fn open_panel(&self) -> Result<(), String> {
        if self.panels.fetch_add(1, Ordering::Relaxed) == 0 {
            self.client.send(Command::Acquire)?;
        }
        Ok(())
    }

    pub fn close_panel(&self) {
        if self.panels.fetch_sub(1, Ordering::Relaxed) == 1
            && let Err(error) = self.client.send(Command::Release)
        {
            log::warn!("Failed to release simulator lease. {error}");
        }
    }
}

/// Compare active typed subscriptions with the worker's actual publishers.
/// A topic may be absent until demand appears. The dynamic panels discover
/// their own schemas, so a change must not prevent opening Text or Plot.
fn schema_error(backend: &RobotBackend, panel: PanelKind) -> Option<String> {
    let topics: &[&str] = match panel {
        PanelKind::BehaviorTreePanel => &["behavior/tree_layout", "behavior/trace"],
        PanelKind::Map3DPanel => &[
            "field_dimensions",
            "localization/estimate",
            "localization/status",
            "visual_odometry/current_left_camera_to_visual_odometer",
            "robot_kinematics",
            "camera_matrix",
            "inputs/left_image",
            "field_mark_association/visual_localization_local",
        ],
        PanelKind::MapPanel => &[
            "field_dimensions",
            "ground_to_field",
            "behavior/blackboard",
            "obstacle_filter_hypotheses",
            "obstacles",
            "inputs/odometry",
            "inputs/booster_odometry",
            "ball_filter/ball_position",
            "team_ball",
            "ball_filter/ball_filter_state",
            "ball_filter/ball_percepts",
            "ball_search_heatmap",
            "behavior/motion_command",
        ],
        _ => return None,
    };
    let node = backend.node();
    let namespace = format!("{}/", backend.namespace().trim_end_matches('/'));
    let graph = backend.graph().lock();
    for subscription in graph
        .subscriptions()
        .filter(|subscriber| subscriber.node.name == node.name())
    {
        if subscription
            .topic
            .strip_prefix(&namespace)
            .is_some_and(|topic| topics.contains(&topic))
            && graph
                .publishers_on(&subscription.topic)
                .any(|publisher| publisher.type_info != subscription.type_info)
        {
            return Some(format!(
                "{} is unavailable. The worker advertises an incompatible schema for {}. Open Text to inspect the live value.",
                panel.display_name(),
                subscription.topic,
            ));
        }
    }
    None
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct Target {
    session: String,
    router: String,
    namespace: String,
    instance: String,
    scope: String,
}

impl Target {
    fn resolve(snapshot: &Snapshot, namespace: &str) -> Option<Self> {
        let id = robot_id(namespace)?;
        let player = snapshot.players.iter().find(|player| player.id == id)?;
        let (instance, scope) = active_binding(player)?;
        Some(Self {
            session: snapshot.session.clone(),
            router: snapshot.router.clone(),
            namespace: robot_namespace(id),
            instance: instance.to_owned(),
            scope: scope.to_owned(),
        })
    }
}

fn active_binding(player: &Player) -> Option<(&str, &str)> {
    let instance = player.instance.as_deref()?;
    let scope = player.scope.as_deref()?;
    if instance.is_empty()
        || !instance
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_'))
        || simulator_protocol::scope(player.id, instance) != scope
    {
        return None;
    }
    Some((instance, scope))
}

struct Pending {
    target: Option<Target>,
    result: mpsc::Receiver<Result<RobotBackend, String>>,
    _task: AbortOnDropHandle<()>,
}

pub struct Remote {
    pub session: Arc<Session>,
    active: Option<Target>,
    pending: Option<Pending>,
    retry_at: Instant,
    pick_initial: bool,
}

impl Remote {
    pub fn connect(address: String, context: &Context, pick_initial: bool) -> Self {
        let session = Arc::new(Session {
            client: Client::connect(address.clone()),
            address,
            inspection: Mutex::new(Some("Waiting for the match roster…".into())),
            panels: AtomicUsize::new(0),
        });
        // Only this explicit action creates a connection. No addresses, leases
        // or instance IDs are serialized into egui layouts.
        context.data_mut(|data| data.insert_temp(session_key(), Arc::downgrade(&session)));
        Self {
            session,
            active: None,
            pending: None,
            retry_at: Instant::now(),
            pick_initial,
        }
    }

    pub fn namespaces(&self) -> Vec<String> {
        self.session
            .client
            .snapshot()
            .map_or_else(Vec::new, |snapshot| {
                snapshot
                    .players
                    .iter()
                    .filter(|p| active_binding(p).is_some())
                    .map(|p| robot_namespace(p.id))
                    .collect()
            })
    }

    /// Never wait for Zenoh on the paint thread. A switch cancels obsolete
    /// opens and hides the previous panel contents until the replacement binds.
    pub fn poll(&mut self, backend: &RobotBackend, context: &Context) -> Option<RobotBackend> {
        let mut namespace = backend.namespace();
        let frame = self.session.client.snapshot();
        if self.pick_initial
            && let Some(frame) = &frame
            && let Some(first) = frame.players.first()
        {
            if !frame
                .players
                .iter()
                .any(|p| Some(p.id) == robot_id(&namespace))
            {
                namespace = robot_namespace(first.id);
            }
            // An unscoped live-robot peer must never inherit a simulator name.
            if backend.transport_scope() == Some(IDLE_SCOPE) {
                let _ = backend.set_namespace(namespace.clone());
                self.pick_initial = false;
            }
        }
        let desired = frame.and_then(|snapshot| {
            (!self.session.stale() && snapshot.phase != Phase::Stopped)
                .then(|| Target::resolve(&snapshot, &namespace))
                .flatten()
        });
        let mut inspection = self.session.inspection.lock().unwrap();
        if self
            .pending
            .as_ref()
            .is_some_and(|pending| pending.target != desired)
        {
            self.pending = None;
            self.retry_at = Instant::now();
        }
        context.request_repaint_after(Duration::from_millis(100));
        if self.active == desired
            && (desired.is_some() || backend.transport_scope() == Some(IDLE_SCOPE))
        {
            *inspection = desired
                .is_none()
                .then(|| format!("Waiting for an active worker for {namespace}…"));
            return None;
        }
        if let Some(pending) = &self.pending {
            let result = match pending.result.try_recv() {
                Ok(result) => result,
                Err(TryRecvError::Disconnected) => Err("Connection task exited".into()),
                Err(TryRecvError::Empty) => return None,
            };
            self.pending = None;
            match result {
                Ok(mut_backend) => {
                    // Namespace edits are permitted while an isolated peer opens.
                    if let Some(target) = &desired {
                        log::info!(
                            "Inspecting {} in match {} with instance {}",
                            target.namespace,
                            target.session,
                            target.instance
                        );
                        self.pick_initial = false;
                    } else {
                        let _ = mut_backend.set_namespace(namespace.clone());
                    }
                    self.active = desired;
                    *inspection = self
                        .active
                        .is_none()
                        .then(|| format!("Waiting for an active worker for {namespace}…"));
                    return Some(mut_backend);
                }
                Err(error) => {
                    *inspection =
                        Some(format!("Could not inspect {namespace}. {error}. Retrying…"));
                    self.retry_at = Instant::now() + Duration::from_secs(1);
                }
            }
        }
        if Instant::now() < self.retry_at {
            return None;
        }

        *inspection = Some(format!("Connecting to {namespace}…"));
        let runtime = backend.runtime_handle().clone();
        let repaint = context.clone();
        let (send, result) = mpsc::sync_channel(1);
        let target = desired.clone();
        let task = runtime.clone().spawn(async move {
            let result = open_target(runtime, target, namespace).await;
            let _ = send.send(result);
            repaint.request_repaint();
        });
        self.pending = Some(Pending {
            target: desired,
            result,
            _task: AbortOnDropHandle::new(task),
        });
        None
    }
}

async fn open_target(
    runtime: Handle,
    target: Option<Target>,
    current_namespace: String,
) -> Result<RobotBackend, String> {
    let (router, scope, namespace) = match target {
        Some(target) => (Some(target.router), target.scope, target.namespace),
        None => (None, IDLE_SCOPE.to_owned(), current_namespace),
    };
    tokio::time::timeout(
        Duration::from_secs(5),
        RobotBackend::new_scoped(runtime, router, namespace, Some(scope)),
    )
    .await
    .map_err(|_| "Zenoh connection timed out".to_string())?
    .map_err(|error| format!("{error:#}"))
}

pub fn attach_ui(ui: &mut Ui, current: Option<&str>) -> Option<String> {
    if let Some(name) = simulator_protocol::transport_override() {
        ui.colored_label(
            ui.visuals().error_fg_color,
            format!("Unset {name} and restart Twix to join a match on its private router."),
        );
        return None;
    }
    let id = ui.scope_id().with("match_address");
    let mut address = ui
        .data(|data| data.get_temp::<String>(id))
        .unwrap_or_else(|| current.unwrap_or("127.0.0.1:7600").to_owned());
    ui.label("Connect to a running simulator");
    ui.label("Use a trusted LAN. Robot panels will switch to the match router.");
    if ui.text_edit_singleline(&mut address).changed() {
        ui.data_mut(|data| data.insert_temp(id, address.clone()));
    }
    ui.add_enabled(
        valid_address(address.trim()),
        egui::Button::new("Attach to match"),
    )
    .clicked()
    .then(|| address.trim().to_owned())
}

/// Validate the spelling without doing DNS resolution on the paint thread.
pub fn valid_address(address: &str) -> bool {
    if let Ok(socket) = address.parse::<std::net::SocketAddr>() {
        return socket.port() != 0;
    }
    address.rsplit_once(':').is_some_and(|(host, port)| {
        !host.is_empty()
            && host
                .bytes()
                .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'.' | b'-' | b'_'))
            && port.parse::<u16>().is_ok_and(|value| value != 0)
    })
}
