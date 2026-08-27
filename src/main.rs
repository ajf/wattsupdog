use anyhow::Context;
use std::path::PathBuf;
use std::sync::Arc;
use wattsupdog::bus::{CommStats, SerialTransport};
use wattsupdog::config::Config;
use wattsupdog::http::{AppState, router};
use wattsupdog::metrics::CommandStats;
use wattsupdog::poller::{PollIntervals, Poller, channel};

fn config_path() -> PathBuf {
    std::env::args_os()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("/etc/wattsupdog/config.toml"))
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .init();

    let path = config_path();
    let config = Config::load(&path).with_context(|| format!("loading {}", path.display()))?;
    let intervals = PollIntervals {
        fast: config.fast_interval(),
        slow: config.slow_interval(),
    };

    let transport = SerialTransport::open(&config.device)
        .with_context(|| format!("opening serial device {}", config.device))?;
    tracing::info!(device = %config.device, listen = %config.listen, "wattsupdog starting");

    let comm = Arc::new(CommStats::default());
    let bus = wattsupdog::bus::spawn(transport, Arc::clone(&comm));

    let (tx, rx) = channel();
    let poller = tokio::spawn(Poller::new(bus.clone(), intervals, tx).run());

    let state = AppState {
        published: rx,
        intervals,
        comm,
        commands: Arc::new(CommandStats::default()),
        bus,
        control: config.control.clone().map(Arc::new),
    };
    if state.control.is_none() {
        tracing::info!("control surface disabled (no [control] in config)");
    }

    let listener = tokio::net::TcpListener::bind(config.listen)
        .await
        .with_context(|| format!("binding {}", config.listen))?;
    axum::serve(
        listener,
        router(state).into_make_service_with_connect_info::<std::net::SocketAddr>(),
    )
    .with_graceful_shutdown(shutdown_signal())
    .await
    .context("http server")?;

    poller.abort();
    tracing::info!("wattsupdog stopped");
    Ok(())
}

async fn shutdown_signal() {
    let mut sigterm = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
        .expect("installing SIGTERM handler cannot fail");
    tokio::select! {
        _ = tokio::signal::ctrl_c() => {}
        _ = sigterm.recv() => {}
    }
}
