# wattsupdog — Generac Evolution 2.0 Serial Monitor & Prometheus Exporter — Implementation Brief

**Name:** `wattsupdog` — watt + watchdog, pronounced "what's up, dog?" — the faithful hound that guards the power. Crate name, binary name, systemd unit (`wattsupdog.service`), and metric-file identity are all `wattsupdog`. Metrics themselves use the `generac_` prefix (they describe the generator, not the daemon).

**Status:** Design brief; implementation by Claude Code (2026-08-27, written while the generator carried a live outage).
**Target hardware:** Generac Guardian 24 kW air-cooled, **Evolution 2.0 controller** (FW V1.18), Modbus-over-serial at `/dev/ttyGenerac` (udev symlink) on host `pioneer`.
**Language:** Rust (2024 edition), idiomatic per the conventions below.
**License:** GPL-3.0-or-later.

This document is the contract: *what* to build and *how it must be shaped*. The wire protocol is specified separately in `docs/evo2-protocol.md` (clean-room extraction from genmon's Python — register maps, decode formulas, write sequences, validated against live readings). Do not silently deviate from resolved decisions; **OPEN** marks the unresolved ones.

---

## 1. Problem statement

genmon (Python, in a podman quadlet) currently owns the generator's serial link. It has no Prometheus story: its data is only reachable through its own web UI/API or add-ons (SNMP/MQTT) that bolt more middleware on. We want generator telemetry in the existing Prometheus → Grafana stack, natively, **with no genmon middleman**: a single Rust daemon that speaks the controller's Modbus dialect directly on `/dev/ttyGenerac`, exposes `/metrics`, and also carries the *control* surface the serial protocol offers (remote start/stop/transfer, quiet mode, exercise schedule, alarm reset) so genmon is not needed for those either.

The serial line has exactly one master. Deploying wattsupdog **replaces** genmon (resolved decision — the quadlet gets disabled, not deleted, so it can be revived by hand if ever needed).

## 2. Goals and non-goals

**Goals**

- Own `/dev/ttyGenerac` exclusively; poll the Evolution 2.0 register set continuously.
- Serve Prometheus `/metrics` (native text format) on `:9127` with typed, unit-suffixed `generac_*` gauges/counters — engine state, alarms, utility/output voltage, per-leg current, computed power, frequency, RPM, battery, ambient temp, run hours, service-due data, controller identity.
- Serve a small JSON status endpoint (`GET /status`) — the full decoded snapshot, for humans and future HA REST sensors.
- Expose controller **write commands** over HTTP (`POST /command`): remote stop/start/start-with-transfer/start-exercise, alarm reset, front-panel auto/manual/off, quiet mode on/off, set exercise schedule, set controller clock. Disabled unless a bearer token is configured.
- Survive serial flakiness: bounded timeouts, CRC validation, retry-on-next-cycle, staleness surfaced in metrics (`generac_up`, per-group last-success timestamps) rather than by crashing.
- systemd service on pioneer (host, not container — it needs one device node and nothing else), scraped by the existing containerized Prometheus.

**Non-goals**

- No web UI, no notifications/email/SMS, no outage-log bookkeeping, no fuel estimation — Prometheus records history; Grafana/Alertmanager/HA render and notify.
- No support (yet) for other controllers (Nexus, Evo1, liquid-cooled, HPanel). The decode layer is structured so they *could* be added, but only the Evo2 air-cooled path is implemented and only it is tested.
- No MQTT/HA discovery in v1 (**OPEN** below).

**Evo2 unlock encapsulation — implemented (2026-08-27).** Originally deferred, but the controller demanded it in the field: when utility power was restored after the deploy-day outage, the Evolution 2.0 began ACK-excepting (`0x05`) *every* read and stayed locked. This is exactly the state genmon's AES "unlock" sequence recovers from. `src/encap.rs` ports it (spec §2.6): AES-128 with genmon's key[0]/IV, the nibble-swap, three framed writes to `0xEA60`. The bus executor (`Unlocker`) counts ACK exceptions and, past `MAX_ACK_EXCEPTIONS` (2), prefixes transactions with the unlock sequence — rate-limited like genmon (re-send only when the exception count advances or 3 min elapse). Because genmon resets the CBC cipher per block, each 16-byte block is really `AES128(block XOR IV)`. `generac_unlock_sequences_total` counts recoveries; the simulator's `lock()` mode drives the full recovery loop in tests (`recovers_from_an_ack_exception_lockout`). Verified against the real controller on deploy day.

## 3. Platform facts (validated — see docs/evo2-protocol.md)

- Wire protocol is **plain Modbus RTU**: 9600 8N1, slave address `0x9D`, fn `0x03` read / `0x10` write, CRC-16/MODBUS (init `0xFFFF`, low byte first). The "Evo2 variant" differs only in the optional unlock encapsulation (not needed in normal operation).
- Register `0001` (32-bit) is the state crux: switch state (low 16), engine state (bits 16–20), alarm code (low 16 when in alarm). Validity filter: `(v & 0xFFF0FFC0) == 0`, else keep previous value.
- Air-cooled current: per-leg = `raw/10.0` A; total = `abs(signed32(ct1+ct2))/20.0` A; **power is computed** (`output_volts × total_amps`), not read. Clamp only when output voltage > 100 V.
- Writes are two-step indexed for remote commands: stage parameter → reg `0x0004` (when present), then command code → reg `0x0003` (**this write triggers the action**). Quiet mode / exercise / clock write their registers directly. Success = the fn-`0x10` echo; confirmation = observing `0001`/`0062` change on subsequent polls.
- genmon's `resetmainttimer`/`resetmaintalarm` code paths contain a `==`-for-`=` typo and actually send *stop*. wattsupdog implements the intended codes (`0x0009`/`0x0008`) — **not** the bug — and marks them `dangerous: true` in the command table until live-verified.
- A full transaction round-trip is ~30 ms; per-transaction timeout ≈ 3 s.

## 4. High-level architecture

Single binary, tokio runtime. The serial port lives on a **dedicated blocking thread** (same pattern as miapd's SDK thread): it owns the `serialport` handle and executes one transaction at a time from an `mpsc` request queue, replying over oneshots. Everything above it is async and hardware-free.

```
        ┌────────────────────────────────────────────────┐
        │                daemon (root)                    │
        │   config, wiring, shutdown, supervision         │
        └────────┬──────────────────┬────────────────────┘
                 │                  │
        ┌────────▼────────┐  ┌──────▼──────────────────┐
        │ Poller          │  │ HttpServer (axum)        │
        │ fast/slow/static│  │ GET /metrics /status     │
        │ schedules       │  │ POST /command (token)    │
        └────────┬────────┘  └──────┬───────────────────┘
                 │ read reqs        │ write reqs (Command → WriteOp sequence)
        ┌────────▼──────────────────▼───────┐     ┌──────────────────────┐
        │ Evo2Bus (trait)                    │     │ watch::<Snapshot>    │
        │  ├ SerialBus (thread + mpsc)       │────▶│ poller publishes,    │
        │  └ MockBus (tests: canned frames)  │     │ /metrics + /status   │
        └────────┬──────────────────────────┘     │ render from it       │
        ┌────────▼──────────────────────────┐     └──────────────────────┘
        │ proto: frame build/parse, CRC      │
        │ registers: typed decode (pure fns) │
        └───────────────────────────────────┘
```

Key seams:
- **`Evo2Bus` is a trait** (`read_registers(Reg, words) -> Result<RegValue>`, `write_registers(Reg, &[u8]) -> Result<()>`). The real impl serializes all traffic through the serial thread — polling and commands cannot interleave mid-transaction (genmon's `CommAccessLock`, but enforced structurally by the single-consumer queue). Multi-write command sequences are submitted as one atomic batch the serial thread executes back-to-back.
- **Decode is pure.** `proto`/`registers` never touch I/O; golden-frame and golden-decode tests come straight from the spec's validation table (which is itself validated against the *live running generator*).
- **`Snapshot`** is the one typed struct both HTTP endpoints render from; the poller is the only writer (via `tokio::sync::watch`).

## 5. Polling model

Three schedules, all configurable, defaults:

| Group | Registers | Interval |
|---|---|---|
| **fast** | `0001` state/alarm, `0007` RPM, `0008` Hz, `0009` utility V, `000a` battery V, `0012` output V, `05f4`/`05f5` CTs, `05ee` charger mA, `05ed` ambient °F, `0062` LED state | 2 s |
| **slow** | `000b` run hours, `0054` activation hours, `001a`/`001b`/`001e`/`001f`/`0022` service due, `0011` threshold V, `023b` pickup V, `002b` startup delay, `0005`/`0006`/`002d`/`002e` exercise schedule, `05f1` last alarm code | 60 s |
| **static** | `0000` model detect, `0019` model ID, `002a` FW/HW, `01f4` serial number | startup, retried until valid |

Each group records `last_success: Instant`; `/metrics` exposes staleness. A failed read keeps the previous value (matching genmon's `FilterReg0001` semantics for `0001`, and plain last-known-good elsewhere) and increments a typed error counter (`crc`, `timeout`, `exception{code}`, `short_frame`).

## 6. Metrics (Prometheus text, `generac_` prefix)

Gauges unless noted. Names are the stable API — dashboards hang off them; changing one is a breaking change.

- `generac_up` — 1 when the fast group succeeded within 3× its interval.
- `generac_info{model,controller,serial,fw,hw}` 1 — static identity.
- `generac_switch_state{state}` / `generac_engine_state{state}` / `generac_generator_state{state}` — one series per observed state, value 1 for current (enum pattern); plus `generac_engine_running` 0/1 and `generac_alarm_active` 0/1 derived booleans.
- `generac_alarm_code` — low-16 alarm bits of `0001` when in alarm, else 0; `generac_last_alarm_code` from `05f1`.
- `generac_utility_volts`, `generac_utility_threshold_volts`, `generac_utility_pickup_volts` — outage state derives in PromQL (`utility < threshold`), it is not a register.
- `generac_output_volts`, `generac_output_frequency_hertz`, `generac_rpm`.
- `generac_leg_current_amps{leg="L1"|"L2"}`, `generac_output_current_amps` (total, ÷20 rule), `generac_output_power_watts` (computed), `generac_rated_watts` (24 000, from model table).
- `generac_battery_volts`, `generac_battery_charger_amps`.
- `generac_ambient_temp_fahrenheit`.
- `generac_run_hours_total` (counter), `generac_time_since_activation_hours`.
- `generac_service_due_hours{service="A"|"B"}`, `generac_service_due_timestamp_seconds{service="A"|"B"|"battery"}`.
- `generac_comm_errors_total{kind="crc"|"timeout"|"exception_ack"|"exception_other"|"frame"}` (counter), `generac_poll_last_success_timestamp_seconds{group}`, `generac_commands_total{command,result}` (counter).

## 7. Control surface (`POST /command`)

JSON body `{"command": "...", args...}`; commands are a closed `enum Command`:

`stop`, `start`, `start_transfer`, `start_exercise`, `reset_alarm`, `panel_auto`, `panel_manual`, `panel_off`, `quiet_mode {on: bool}`, `set_exercise {frequency: weekly|biweekly|monthly, day, hour, minute}`, `set_clock` (from host time), `reset_maint_timer` / `reset_maint_alarm` (implemented with the *intended* codes, gated behind `allow_dangerous: true` in config until live-verified — see §3).

Rules:
- **Disabled entirely unless `control.token` is set in config**; every request needs `Authorization: Bearer <token>`. 403 otherwise. The token lives in the root-0600 config file.
- Commands go through the same serialized bus; a command's write sequence (e.g. exercise = 3 writes) is one atomic batch.
- Response reports transport success only (echo verified) — the caller confirms effect via `/status` on the next poll, matching what the protocol can actually promise. Every command attempt is logged at `info` with source IP and increments `generac_commands_total`.
- wattsupdog never initiates writes on its own. No auto-anything; it is an instrument panel, not an operator.

## 8. Configuration

TOML at `/etc/wattsupdog/config.toml` (root:root 0600 once a token is set):

```toml
device = "/dev/ttyGenerac"        # baud fixed at 9600 8N1 (protocol constant)
listen = "0.0.0.0:9127"

[poll]                             # optional; defaults per §5
fast_seconds = 2
slow_seconds = 60

[control]                          # omit table entirely → control disabled
token = "..."
allow_dangerous = false
```

Parsed into typed config at startup (serde + validation); no runtime reload in v1 (systemd restart is fine for a homelab daemon).

## 9. Rust design conventions (hard requirements — same regime as miapd)

- Edition 2024, `rust-toolchain.toml`. `cargo fmt --check`, `cargo clippy --all-targets --all-features -- -D warnings`, `cargo deny check licenses` all green; `justfile` targets `build/test/clippy/fmt/deny`.
- **No stringly/primitively-typed domain values.** `Reg(u16)` newtype with named constants; `Words`/`ByteLen` distinct; `Volts`, `Amps`, `Watts`, `Rpm`, `Hertz`, `Fahrenheit`, `Hours` newtypes; `SwitchState`/`EngineState`/`AlarmCode`/`LedState`/`Command`/`ExerciseFrequency` are enums with explicit decode `impl`s. Parsing at the boundary, once.
- Traits at the seams: `Evo2Bus` real + mock. All decode logic testable without hardware.
- `thiserror` enums in library modules; `anyhow` only in `main`. No `unwrap`/`expect` on runtime-fallible paths.
- tokio, structured concurrency, graceful shutdown on SIGTERM (drain the serial thread, then exit).
- Functional iteration where it reads cleanly; methods over freestanding functions; comments state constraints code can't show.
- Dependencies (all GPLv3-compatible): `tokio`, `axum`, `serde`/`serde_json`, `toml`, `thiserror`, `anyhow`, `tracing`, `tracing-subscriber`, `serialport` (default-features off — no libudev; we open a known path, never enumerate). CRC-16/MODBUS is ~15 lines: implement in `proto`, golden-tested, no crate.
- Repo stays free of environment specifics beyond documented defaults (no tokens, no host names in code).

## 10. Testing strategy

- **Golden frame tests:** exact request bytes for representative reads/writes (addresses, CRC low-first) and parse of canned response frames — byte tables derived from the spec.
- **Golden decode tests:** the spec §5 validation table *is* the fixture: `000a=0x0089` → 13.7 V, `002a=0x6576` → FW V1.18/HW V1.01, `0001` engine-state masks, CT math incl. signed-32 and ÷10/÷20, serial-number ASCII, service-date epoch math.
- **Bus-level tests with `MockBus`:** poller schedules populate a `Snapshot`; stale-group handling; `0001` validity filtering keeps prior value; command batches emit the exact write sequences in order (`0x0004` before `0x0003`; exercise = `002d`,`002e`,`002c`).
- **Metrics render test:** snapshot → text format snapshot-tested.
- **Simulated Generac (`simgen`):** a slave-side Evolution 2.0 implementation built from the reverse-engineered spec — it parses RTU request frames byte-by-byte (address `0x9D`, fn `0x03`/`0x10`, CRC check) against a register file modeled on the live capture, and behaves like the controller: `0001` state machine transitions on indexed commands written via `0x0003`/`0x0004` (remote start moves Off→Cranking→Running, stop → Cooling Down→Off, quiet-mode/exercise/clock writes land in their registers), correct `0x10` echo responses, exception frames on demand, and fault injection (dropped bytes, bad CRC, timeouts, ACK-exception storms) to exercise the error paths. It ships two ways: (a) in-process behind the frame layer for integration tests, and (b) a `simgen` binary serving a pty — point `device` at the pty and run the *real* daemon, serial I/O included, against a generator that isn't there. End-to-end tests assert `/metrics` output and command round-trips against simulated state.
- **Live validation (deploy time, one shot):** with genmon stopped, wattsupdog's first snapshot must reproduce the values genmon reported minutes earlier (same generator, same outage). Divergence in any decoded value blocks cutover.

## 11. Deployment & cutover (pioneer)

1. `cargo build --release`; install binary to `/usr/local/bin/wattsupdog`, config to `/etc/wattsupdog/config.toml`.
2. systemd unit: `DynamicUser=yes`, `SupplementaryGroups=uucp` (serial access), `DeviceAllow`/`ProtectSystem=strict` hardening, `Restart=always`, `After=dev-ttyGenerac.device`.
3. Cutover: `systemctl disable --now genmon` (quadlet stays on disk) → `systemctl enable --now wattsupdog` → live validation (§10) → Prometheus job `generac` → `pioneer.home.forgue.io:9127` (15 s scrape) → restart prometheus (no lifecycle endpoint).
4. Grafana: new **Power** provisioning folder; dashboard generated by `~/projects/gen_power_dashboards.py` (same edit-the-generator-never-the-JSON rule as Networking).
5. Rollback is symmetric: stop wattsupdog, `systemctl enable --now genmon`.

## 12. Open questions

- **MQTT / Home Assistant:** v2 candidate — either HA REST sensors against `/status` (zero new code) or native MQTT discovery. Deferred.
- **Log-page reading** (start/alarm/service history registers): protocol documented; not polled in v1. Prometheus history largely covers it. Revisit if alarm forensics are wanted.
- **Unlock encapsulation:** implement only if `exception_ack` errors ever appear in the field (§3).
- **`reset_maint_*` live verification:** first use should be deliberate, watching `/status`, given genmon's bug means these codes have likely never been exercised on this unit.
