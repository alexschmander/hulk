use std::{
    collections::BTreeSet,
    sync::{
        Arc, Mutex, MutexGuard,
        atomic::{AtomicU64, Ordering},
    },
};

use crate::replay::ReplaySession;
use color_eyre::{Result, eyre::Context as _};
use ros_z::{context::ContextBuilder, graph::Graph, node::Node, prelude::*};
use ros_z_debug::{
    TopicObserver, TopicObserverOptions,
    query::{Connection, Cursor, CursorHandle, Live, LiveRetention, RemoteMcap, TopicList},
};
use tokio::runtime::Handle;
use uuid::Uuid;

pub struct RobotBackend {
    runtime_handle: Handle,
    #[cfg(feature = "simulator")]
    router: Option<String>,
    transport_scope: Option<String>,
    #[cfg(feature = "simulator")]
    namespace_discovery: Option<crate::namespace_discovery::NamespaceDiscovery>,
    context: Arc<Context>,
    node: Arc<Node>,
    observer: TopicObserver,
    namespace: Mutex<String>,
    connection_generation: AtomicU64,
    replay: Mutex<ReplaySession>,
    connection: Mutex<Connection>,
    live: Arc<Live>,
}

impl RobotBackend {
    #[cfg(test)]
    pub(crate) async fn isolated_for_test(
        runtime_handle: Handle,
        namespace: String,
    ) -> Result<Self> {
        Self::new_configured(
            runtime_handle,
            #[cfg(feature = "simulator")]
            None,
            namespace,
            None,
            ros_z::config::isolated_config(),
        )
        .await
    }

    #[cfg(feature = "simulator")]
    pub async fn connect_simulator_target(&self, namespace: String, scope: String) -> Result<Self> {
        let router = self
            .router()
            .ok_or_else(|| color_eyre::eyre::eyre!("missing simulator router"))?;
        let config = simulator::transport::isolated_client_config(router)
            .map_err(|error| color_eyre::eyre::eyre!("{error}"))?;
        Self::new_configured(
            self.runtime_handle.clone(),
            Some(router.to_owned()),
            namespace,
            Some(scope),
            config,
        )
        .await
    }

    pub async fn new_configured(
        runtime_handle: Handle,
        #[cfg(feature = "simulator")] router: Option<String>,
        namespace: String,
        transport_scope: Option<String>,
        config: zenoh::Config,
    ) -> Result<Self> {
        #[cfg(feature = "simulator")]
        let local_simulator_router =
            router.is_none() && transport_scope.as_deref() == Some(simulator::ZENOH_NAMESPACE);
        let builder = match &transport_scope {
            #[cfg(feature = "simulator")]
            Some(scope) => simulator::transport::scoped_context(config, scope)?,
            _ => ContextBuilder::default().with_zenoh_config(config),
        };
        let context = Arc::new(
            builder
                .with_namespace("/_twix")
                .build()
                .await
                .wrap_err("failed to build ROS-Z context")?,
        );
        #[cfg(feature = "simulator")]
        if let Some(scope) = &transport_scope {
            simulator::transport::verify_scope(&context, scope)?;
        }
        #[cfg(feature = "simulator")]
        let router = if local_simulator_router {
            Some(
                context
                    .session()
                    .info()
                    .locators()
                    .await
                    .first()
                    .ok_or_else(|| color_eyre::eyre::eyre!("simulator router has no listener"))?
                    .to_string(),
            )
        } else {
            router
        };
        #[cfg(feature = "simulator")]
        let namespace_discovery = if local_simulator_router {
            Some(crate::namespace_discovery::NamespaceDiscovery::new(context.session()).await?)
        } else {
            None
        };
        let node_name = twix_node_name();
        let node = Arc::new(
            context
                .create_node(node_name)
                .build()
                .await
                .wrap_err("failed to create Twix ROS-Z node")?,
        );
        let options = TopicObserverOptions::with_namespace(namespace.clone())
            .wrap_err("failed to configure initial Twix namespace")?;
        let observer = TopicObserver::new(Arc::clone(&node), options);
        let live = Arc::new(Live::new(Arc::clone(&node), LiveRetention::default()));
        let connection = Connection {
            backend: live.clone(),
            cursor: CursorHandle::new(Cursor::Live),
        };

        // Live simulation can pause independently of the observer's wall clock.
        if transport_scope.is_none() {
            observer.set_backend(connection.clone());
        }
        Ok(Self {
            runtime_handle,
            #[cfg(feature = "simulator")]
            router,
            transport_scope,
            #[cfg(feature = "simulator")]
            namespace_discovery,
            context,
            node,
            observer,
            namespace: Mutex::new(namespace),
            connection_generation: AtomicU64::new(0),
            replay: Mutex::new(Default::default()),
            connection: Mutex::new(connection),
            live,
        })
    }

    pub fn transport_scope(&self) -> Option<&str> {
        self.transport_scope.as_deref()
    }

    #[cfg(feature = "simulator")]
    pub fn router(&self) -> Option<&str> {
        self.router.as_deref()
    }

    pub fn runtime_handle(&self) -> &Handle {
        &self.runtime_handle
    }

    pub fn node(&self) -> Arc<Node> {
        self.node.clone()
    }

    pub fn graph(&self) -> &Graph {
        self.context.graph().as_ref()
    }

    pub fn observer(&self) -> &TopicObserver {
        &self.observer
    }

    pub fn query_connection(&self) -> Connection {
        self.connection.lock().expect("connection mutex").clone()
    }

    pub fn topics(&self) -> TopicList {
        self.connection
            .lock()
            .expect("connection mutex")
            .backend
            .topics()
    }

    pub fn use_recording(&self, remote: Arc<RemoteMcap>, cursor: CursorHandle) {
        self.set_connection(Connection {
            backend: remote,
            cursor,
        });
    }

    pub fn use_live(&self) {
        self.set_connection(Connection {
            backend: self.live.clone(),
            cursor: CursorHandle::new(Cursor::Live),
        });
    }

    fn set_connection(&self, connection: Connection) {
        self.observer.set_backend(connection.clone());
        let mut current = self.connection.lock().expect("connection mutex");
        *current = connection;
        self.connection_generation.fetch_add(1, Ordering::Relaxed);
    }

    pub fn namespace(&self) -> String {
        self.namespace
            .lock()
            .expect("namespace mutex should not be poisoned")
            .clone()
    }

    pub fn namespaces(&self) -> Vec<String> {
        #[cfg(feature = "simulator")]
        if let Some(discovery) = &self.namespace_discovery {
            return discovery.namespaces();
        }
        let graph = self.graph().lock();
        graph
            .nodes()
            .map(|node| node.namespace.trim_matches('/'))
            .filter(|namespace| *namespace != "_twix")
            .collect::<BTreeSet<_>>()
            .into_iter()
            .map(|namespace| format!("/{namespace}"))
            .collect()
    }

    pub fn set_namespace(&self, namespace: String) -> Result<()> {
        self.observer
            .set_namespace(namespace.clone())
            .wrap_err("failed to set Twix target namespace")?;
        *self
            .namespace
            .lock()
            .expect("namespace mutex should not be poisoned") = namespace;
        Ok(())
    }

    /// Connection replacements and cursor seeks independently invalidate presentation state.
    pub fn presentation_identity(&self) -> (u64, u64) {
        let connection = self.connection.lock().expect("connection mutex");
        (
            self.connection_generation.load(Ordering::Relaxed),
            connection.cursor.position().revision,
        )
    }

    pub fn replay(&self) -> MutexGuard<'_, ReplaySession> {
        self.replay
            .lock()
            .expect("replay mutex should not be poisoned")
    }
}

impl Drop for RobotBackend {
    fn drop(&mut self) {
        if let Err(error) = self.context.shutdown() {
            log::error!("failed to shut down ROS-Z context: {error:#}");
        }
    }
}

fn twix_node_name() -> String {
    let host = std::env::var("HOSTNAME").unwrap_or_else(|_| "unknown-host".to_string());
    let host = sanitize_node_component(&host);
    let id = Uuid::new_v4().simple().to_string();
    let short_id = &id[..8];
    format!("twix_{short_id}_{host}")
}

fn sanitize_node_component(value: &str) -> String {
    let sanitized: String = value
        .chars()
        .map(|character| {
            if character.is_ascii_alphanumeric() || character == '_' || character == '-' {
                character
            } else {
                '_'
            }
        })
        .collect();

    if sanitized.is_empty() {
        "unknown-host".to_string()
    } else {
        sanitized
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    async fn backend_keeps_its_namespace_separate_from_target_and_environment() {
        const CHILD: &str = "TWIX_NAMESPACE_TEST_CHILD";
        if std::env::var_os(CHILD).is_some() {
            let backend = RobotBackend::isolated_for_test(Handle::current(), "/target".into())
                .await
                .unwrap();
            assert_eq!(backend.node().namespace(), "/_twix");
            assert_eq!(backend.namespace(), "/target");
            return;
        }

        let output = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "backend::tests::backend_keeps_its_namespace_separate_from_target_and_environment",
            ])
            .env(CHILD, "1")
            .env("ROS_Z_NAMESPACE", "/invalid/*")
            .output()
            .unwrap();
        assert!(
            output.status.success(),
            "{}\n{}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        );
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    async fn connection_replacements_have_distinct_presentation_identities_at_revision_zero() {
        let backend = RobotBackend::isolated_for_test(Handle::current(), "/".into())
            .await
            .unwrap();
        let initial = backend.presentation_identity();
        assert_eq!(initial.1, 0);

        backend.set_connection(Connection {
            backend: Arc::new(Live::new(backend.node(), LiveRetention::default())),
            cursor: CursorHandle::new(Cursor::Live),
        });
        let replacement = backend.presentation_identity();
        assert_eq!(replacement.1, 0);
        assert_ne!(replacement.0, initial.0);

        backend.use_live();
        let live = backend.presentation_identity();
        assert_eq!(live.1, 0);
        assert_ne!(live.0, replacement.0);
        assert_ne!(live.0, initial.0);
    }
}
