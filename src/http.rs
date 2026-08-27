//! HTTP surface: /metrics for Prometheus, /status for humans and HA,
//! /command for control (bearer-token gated, disabled without config).

use crate::bus::{BusHandle, CommStats};
use crate::command::{ClockFields, Command, CommandError};
use crate::config::ControlConfig;
use crate::metrics::{self, CommandStats};
use crate::poller::{PollIntervals, Published};
use axum::Json;
use axum::extract::{ConnectInfo, State};
use axum::http::{HeaderMap, StatusCode, header};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use serde_json::json;
use std::net::SocketAddr;
use std::sync::Arc;
use std::time::UNIX_EPOCH;
use tokio::sync::watch;

#[derive(Clone)]
pub struct AppState {
    pub published: watch::Receiver<Published>,
    pub intervals: PollIntervals,
    pub comm: Arc<CommStats>,
    pub commands: Arc<CommandStats>,
    pub bus: BusHandle,
    pub control: Option<Arc<ControlConfig>>,
}

pub fn router(state: AppState) -> axum::Router {
    axum::Router::new()
        .route("/metrics", get(metrics_handler))
        .route("/status", get(status_handler))
        .route("/command", post(command_handler))
        .with_state(state)
}

async fn metrics_handler(State(state): State<AppState>) -> Response {
    let text = metrics::render(
        &state.published.borrow(),
        state.intervals,
        &state.comm,
        &state.commands,
    );
    ([(header::CONTENT_TYPE, "text/plain; version=0.0.4")], text).into_response()
}

async fn status_handler(State(state): State<AppState>) -> Response {
    let published = state.published.borrow().clone();
    let epoch = |t: Option<std::time::SystemTime>| {
        t.and_then(|t| t.duration_since(UNIX_EPOCH).ok())
            .map(|d| d.as_secs())
    };
    Json(json!({
        "up": published.up(state.intervals),
        "static_registers_ok": published.static_ok,
        "fast_poll_ok_at": epoch(published.fast_ok_at),
        "slow_poll_ok_at": epoch(published.slow_ok_at),
        "control_enabled": state.control.is_some(),
        "generator": published.snapshot,
    }))
    .into_response()
}

async fn command_handler(
    State(state): State<AppState>,
    ConnectInfo(peer): ConnectInfo<SocketAddr>,
    headers: HeaderMap,
    body: Result<Json<Command>, axum::extract::rejection::JsonRejection>,
) -> Response {
    let Some(control) = &state.control else {
        return reply(
            StatusCode::FORBIDDEN,
            "control surface is disabled (no [control] config)",
        );
    };
    if !authorized(&headers, &control.token) {
        return reply(StatusCode::UNAUTHORIZED, "missing or invalid bearer token");
    }
    let command = match body {
        Ok(Json(command)) => command,
        Err(rejection) => return reply(StatusCode::BAD_REQUEST, &rejection.to_string()),
    };
    if command.is_dangerous() && !control.allow_dangerous {
        state.commands.record(command.label(), "refused");
        return reply(StatusCode::FORBIDDEN, &CommandError::Dangerous.to_string());
    }
    let ops = match command.write_ops(local_clock()) {
        Ok(ops) => ops,
        Err(err) => {
            state.commands.record(command.label(), "invalid");
            return reply(StatusCode::BAD_REQUEST, &err.to_string());
        }
    };
    tracing::info!(command = command.label(), %peer, "executing controller command");
    match state.bus.write_batch(ops).await {
        Ok(()) => {
            state.commands.record(command.label(), "ok");
            // The protocol can only promise the write echo (§6.2); effect
            // shows up in /status on the next poll.
            Json(json!({ "result": "accepted", "command": command.label() })).into_response()
        }
        Err(err) => {
            state.commands.record(command.label(), "error");
            tracing::warn!(command = command.label(), %err, "controller command failed");
            reply(StatusCode::BAD_GATEWAY, &err.to_string())
        }
    }
}

/// Plain comparison is fine here: the token is a LAN-only shared secret and
/// the transport is the bottleneck, not timing oracles.
fn authorized(headers: &HeaderMap, token: &str) -> bool {
    headers
        .get(header::AUTHORIZATION)
        .and_then(|v| v.to_str().ok())
        .and_then(|v| v.strip_prefix("Bearer "))
        .is_some_and(|presented| presented == token)
}

fn local_clock() -> ClockFields {
    let now = chrono::Local::now();
    use chrono::{Datelike, Timelike};
    ClockFields {
        hour: now.hour() as u8,
        minute: now.minute() as u8,
        month: now.month() as u8,
        day: now.day() as u8,
        year: now.year().clamp(2000, 2255) as u16,
    }
}

fn reply(code: StatusCode, message: &str) -> Response {
    (code, Json(json!({ "error": message }))).into_response()
}
