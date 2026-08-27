//! wattsupdog: Generac Evolution 2.0 serial monitor, Prometheus exporter, and
//! control daemon. See docs/design.md (the contract) and
//! docs/evo2-protocol.md (the wire protocol).

pub mod bus;
pub mod command;
pub mod config;
pub mod encap;
pub mod http;
pub mod metrics;
pub mod poller;
pub mod proto;
pub mod registers;
pub mod sim;
pub mod snapshot;
pub mod state;
