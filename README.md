# wattsupdog

watt + watchdog, pronounced "what's up, dog?" — the faithful hound that
guards the power.

A Rust daemon for Generac Evolution 2.0 controllers (Guardian standby
generators). It owns the controller's Modbus serial link directly — no
genmon middleman — and provides:

- **Prometheus metrics** at `:9127/metrics` (`generac_*`)
- **JSON status** at `/status`
- **Control** at `POST /command` (remote start/stop/transfer, quiet mode,
  exercise schedule, alarm reset) — disabled unless a bearer token is
  configured

Docs:
- `docs/design.md` — the implementation contract
- `docs/evo2-protocol.md` — the wire protocol, clean-room extracted from
  genmon and validated against a live generator mid-outage

Test without hardware: `cargo run --bin simgen` serves a simulated
Evolution 2.0 on a pty; point `device` at the printed path.

License: GPL-3.0-or-later.
