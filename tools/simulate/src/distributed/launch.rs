use color_eyre::eyre::{Result, WrapErr, ensure, eyre};
use std::{
    net::{SocketAddr, ToSocketAddrs},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
};
use tokio::runtime::Runtime;

pub(super) fn environment() -> Result<()> {
    if let Some(name) = simulator_protocol::transport_override() {
        return Err(eyre!("Unset {name} to use a private simulator router"));
    }
    Ok(())
}

pub(super) fn address(name: &str, lan: bool) -> Result<SocketAddr> {
    let endpoints = name
        .to_socket_addrs()
        .wrap_err_with(|| format!("Cannot resolve {name}"))?
        .collect::<Vec<_>>();
    ensure!(
        lan || endpoints.iter().all(|addr| addr.ip().is_loopback()),
        "Trusted LAN operation requires --lan"
    );
    let endpoint = endpoints
        .iter()
        .find(|a| a.is_ipv4())
        .or_else(|| endpoints.first())
        .ok_or_else(|| eyre!("No address for {name}"))?;
    ensure!(
        !endpoint.ip().is_multicast() && !endpoint.ip().is_unspecified() && endpoint.port() != 0,
        "Invalid advertised endpoint {name}"
    );
    Ok(*endpoint)
}

pub(super) fn runtime(threads: usize) -> Result<(Runtime, Arc<AtomicBool>)> {
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(threads)
        .enable_all()
        .build()?;
    let stopped = Arc::new(AtomicBool::new(false));
    let interrupted = stopped.clone();
    #[cfg(unix)]
    {
        use tokio::signal::unix::{SignalKind, signal};
        let _guard = runtime.enter();
        let mut term = signal(SignalKind::terminate())?;
        let mut interrupt = signal(SignalKind::interrupt())?;
        runtime.spawn(async move {
            tokio::select! { _ = term.recv() => (), _ = interrupt.recv() => () }
            interrupted.store(true, Ordering::Release);
        });
    }
    Ok((runtime, stopped))
}
