//! Serialized access to the controller.
//!
//! Exactly one Modbus transaction is in flight at a time: a dedicated
//! blocking thread owns the transport and consumes requests from a queue
//! (genmon's `CommAccessLock`, enforced structurally). Commands submit
//! multi-write batches that execute back-to-back, so polling can never
//! interleave between a staged parameter (reg 0004) and its trigger
//! (reg 0003).

use crate::proto::{
    ExceptionCode, Frame, FrameError, ParseOutcome, Reg, build_read_request, build_write_request,
    parse_response,
};
use crate::registers::RegSpec;
use std::io;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};
use tokio::sync::{mpsc, oneshot};

/// Per-transaction response deadline (protocol §1: ≈3 s at 9600 baud).
const RESPONSE_TIMEOUT: Duration = Duration::from_secs(3);
/// Settle time after a framing error before flushing garbage (genmon
/// sleeps 1 s; we keep it shorter to not stall the poll loop).
const ERROR_DRAIN: Duration = Duration::from_millis(250);
/// ACK exceptions (0x05) tolerated before we start prefixing transactions
/// with the Evo2 unlock sequence (genmon's `MaxExceptions`).
const MAX_ACK_EXCEPTIONS: u64 = 2;
/// Minimum spacing between unlock sends while ACK exceptions persist
/// (genmon's `evo2_unlock_interval`, 3 minutes).
const UNLOCK_INTERVAL: Duration = Duration::from_secs(180);
/// How long to wait for the (non-standard) encapsulation response before
/// moving on.
const UNLOCK_RESPONSE_WAIT: Duration = Duration::from_millis(600);

/// Byte transport under the framing layer. Implemented by the real serial
/// port and by the in-memory simulator.
pub trait Transport: Send {
    fn send(&mut self, frame: &[u8]) -> io::Result<()>;
    /// Read some bytes; returns Ok(0) when the internal timeout elapses
    /// with nothing received.
    fn recv(&mut self, buf: &mut [u8]) -> io::Result<usize>;
    fn flush_rx(&mut self) -> io::Result<()>;
}

/// Serial-port transport: 9600 8N1 with a short read timeout so the
/// executor can poll its deadline.
pub struct SerialTransport {
    port: Box<dyn serialport::SerialPort>,
}

impl SerialTransport {
    pub fn open(device: &str) -> Result<Self, serialport::Error> {
        let port = serialport::new(device, 9600)
            .data_bits(serialport::DataBits::Eight)
            .parity(serialport::Parity::None)
            .stop_bits(serialport::StopBits::One)
            .flow_control(serialport::FlowControl::None)
            .timeout(Duration::from_millis(50))
            .open()?;
        Ok(Self { port })
    }
}

impl Transport for SerialTransport {
    fn send(&mut self, frame: &[u8]) -> io::Result<()> {
        self.port.write_all(frame)
    }

    fn recv(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        match self.port.read(buf) {
            Ok(n) => Ok(n),
            Err(e) if e.kind() == io::ErrorKind::TimedOut => Ok(0),
            Err(e) => Err(e),
        }
    }

    fn flush_rx(&mut self) -> io::Result<()> {
        self.port
            .clear(serialport::ClearBuffer::Input)
            .map_err(io::Error::other)
    }
}

#[derive(Debug, thiserror::Error, Clone, PartialEq, Eq)]
pub enum BusError {
    #[error("no response within {}ms", RESPONSE_TIMEOUT.as_millis())]
    Timeout,
    #[error("framing: {0}")]
    Frame(#[from] FrameError),
    #[error("controller exception {0:#04x}")]
    Exception(u8),
    #[error("response payload length {got} != expected {expected}")]
    PayloadLength { expected: usize, got: usize },
    #[error("write echo for {got} but wrote {expected}")]
    EchoMismatch { expected: Reg, got: Reg },
    #[error("transport I/O: {0}")]
    Io(String),
    #[error("bus executor stopped")]
    Closed,
}

/// Comm-health counters, shared with the metrics renderer.
#[derive(Debug, Default)]
pub struct CommStats {
    pub transactions: AtomicU64,
    pub crc_errors: AtomicU64,
    pub timeouts: AtomicU64,
    pub frame_errors: AtomicU64,
    pub ack_exceptions: AtomicU64,
    pub other_exceptions: AtomicU64,
    /// Evo2 unlock sequences sent to recover from an ACK-exception lockout.
    pub unlock_sequences: AtomicU64,
}

impl CommStats {
    fn count(&self, err: &BusError) {
        match err {
            BusError::Timeout => &self.timeouts,
            BusError::Frame(FrameError::Crc) => &self.crc_errors,
            BusError::Frame(_) | BusError::PayloadLength { .. } | BusError::EchoMismatch { .. } => {
                &self.frame_errors
            }
            BusError::Exception(0x05) => &self.ack_exceptions,
            BusError::Exception(_) => &self.other_exceptions,
            BusError::Io(_) | BusError::Closed => return,
        }
        .fetch_add(1, Ordering::Relaxed);
    }
}

/// A single register write within a command batch.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WriteOp {
    pub reg: Reg,
    pub data: Vec<u8>,
}

enum RequestKind {
    Read(RegSpec),
    WriteBatch(Vec<WriteOp>),
}

enum Reply {
    Payload(Vec<u8>),
    Done,
}

struct Request {
    kind: RequestKind,
    resp: oneshot::Sender<Result<Reply, BusError>>,
}

/// Cloneable async handle to the bus executor thread.
#[derive(Clone)]
pub struct BusHandle {
    tx: mpsc::Sender<Request>,
}

impl BusHandle {
    pub async fn read(&self, spec: RegSpec) -> Result<Vec<u8>, BusError> {
        match self.request(RequestKind::Read(spec)).await? {
            Reply::Payload(bytes) => Ok(bytes),
            Reply::Done => Err(BusError::Closed),
        }
    }

    pub async fn write_batch(&self, ops: Vec<WriteOp>) -> Result<(), BusError> {
        self.request(RequestKind::WriteBatch(ops)).await.map(|_| ())
    }

    async fn request(&self, kind: RequestKind) -> Result<Reply, BusError> {
        let (tx, rx) = oneshot::channel();
        self.tx
            .send(Request { kind, resp: tx })
            .await
            .map_err(|_| BusError::Closed)?;
        rx.await.map_err(|_| BusError::Closed)?
    }
}

/// Spawn the executor thread that owns `transport`. The thread exits when
/// every `BusHandle` clone is dropped.
pub fn spawn(transport: impl Transport + 'static, stats: Arc<CommStats>) -> BusHandle {
    let (tx, rx) = mpsc::channel::<Request>(32);
    std::thread::Builder::new()
        .name("wattsupdog-bus".into())
        .spawn(move || executor(transport, stats, rx))
        .expect("spawning the bus thread cannot fail at startup");
    BusHandle { tx }
}

fn executor(mut transport: impl Transport, stats: Arc<CommStats>, mut rx: mpsc::Receiver<Request>) {
    let mut unlocker = Unlocker::default();
    while let Some(req) = rx.blocking_recv() {
        let result = match req.kind {
            RequestKind::Read(spec) => {
                unlocker.maybe_unlock(&mut transport, &stats, spec.reg, spec.words.0);
                let r = transact_read(&mut transport, &stats, spec).map(Reply::Payload);
                unlocker.observe(&r);
                r
            }
            RequestKind::WriteBatch(ops) => {
                if let Some(first) = ops.first() {
                    let words = (first.data.len() / 2).clamp(1, u8::MAX as usize) as u8;
                    unlocker.maybe_unlock(&mut transport, &stats, first.reg, words);
                }
                let r = ops
                    .iter()
                    .try_for_each(|op| transact_write(&mut transport, &stats, op))
                    .map(|()| Reply::Done);
                unlocker.observe(&r);
                r
            }
        };
        if let Err(err) = &result {
            stats.count(err);
            // Let any in-flight garbage land, then flush so the next
            // transaction starts clean (genmon does the same on errors).
            std::thread::sleep(ERROR_DRAIN);
            let _ = transport.flush_rx();
        }
        let _ = req.resp.send(result);
    }
}

/// Drives the Evo2 unlock recovery (docs/evo2-protocol.md §2.6): once the
/// controller has ACK-excepted more than `MAX_ACK_EXCEPTIONS` times, prefix
/// transactions with the unlock sequence — rate-limited so we don't send it
/// before every read once one has already landed.
#[derive(Default)]
struct Unlocker {
    ack_seen: u64,
    last_unlock_at_ack: u64,
    last_unlock: Option<Instant>,
}

impl Unlocker {
    fn observe<T>(&mut self, result: &Result<T, BusError>) {
        if matches!(result, Err(BusError::Exception(0x05))) {
            self.ack_seen += 1;
        }
    }

    fn should_unlock(&self, now: Instant) -> bool {
        // genmon: re-send only when the exception count advanced, we have
        // never unlocked, or the interval elapsed.
        self.ack_seen > MAX_ACK_EXCEPTIONS
            && (self.ack_seen != self.last_unlock_at_ack
                || self
                    .last_unlock
                    .is_none_or(|t| now.duration_since(t) > UNLOCK_INTERVAL))
    }

    fn maybe_unlock(
        &mut self,
        transport: &mut impl Transport,
        stats: &CommStats,
        reg: Reg,
        words: u8,
    ) {
        let now = Instant::now();
        if !self.should_unlock(now) {
            return;
        }
        self.last_unlock = Some(now);
        self.last_unlock_at_ack = self.ack_seen;
        stats.unlock_sequences.fetch_add(1, Ordering::Relaxed);
        tracing::warn!(reg = %reg, ack_exceptions = self.ack_seen, "controller locked; sending Evo2 unlock sequence");
        for frame in crate::encap::unlock_frames(reg, words) {
            stats.transactions.fetch_add(1, Ordering::Relaxed);
            let _ = transport.flush_rx();
            if transport.send(&frame).is_err() {
                return;
            }
            drain(transport, Instant::now() + UNLOCK_RESPONSE_WAIT);
        }
    }
}

/// Read and discard bytes until the line goes idle or the deadline passes.
/// The encapsulation responses are non-standard (`F1 23`, `F1 65`, …) and
/// genmon simply ignores them, so we only need to clear them off the wire.
fn drain(transport: &mut impl Transport, deadline: Instant) {
    let mut chunk = [0u8; 64];
    let mut got_any = false;
    while Instant::now() < deadline {
        match transport.recv(&mut chunk) {
            Ok(0) if got_any => break,
            Ok(0) => continue,
            Ok(_) => got_any = true,
            Err(_) => break,
        }
    }
    let _ = transport.flush_rx();
}

fn transact_read(
    transport: &mut impl Transport,
    stats: &CommStats,
    spec: RegSpec,
) -> Result<Vec<u8>, BusError> {
    let frame = exchange(transport, stats, &build_read_request(spec.reg, spec.words))?;
    match frame {
        Frame::ReadResponse { payload } => {
            let expected = usize::from(spec.words.0) * 2;
            if payload.len() != expected {
                return Err(BusError::PayloadLength {
                    expected,
                    got: payload.len(),
                });
            }
            Ok(payload)
        }
        Frame::Exception { code, .. } => Err(BusError::Exception(exception_byte(code))),
        Frame::WriteEcho { .. } => Err(BusError::Frame(FrameError::Function(0x10))),
    }
}

fn transact_write(
    transport: &mut impl Transport,
    stats: &CommStats,
    op: &WriteOp,
) -> Result<(), BusError> {
    let request = build_write_request(op.reg, &op.data)?;
    match exchange(transport, stats, &request)? {
        // The 0x10 echo must name the register we wrote (protocol §6.2).
        Frame::WriteEcho { reg, .. } if reg == op.reg => Ok(()),
        Frame::WriteEcho { reg, .. } => Err(BusError::EchoMismatch {
            expected: op.reg,
            got: reg,
        }),
        Frame::Exception { code, .. } => Err(BusError::Exception(exception_byte(code))),
        Frame::ReadResponse { .. } => Err(BusError::Frame(FrameError::Function(0x03))),
    }
}

fn exception_byte(code: ExceptionCode) -> u8 {
    match code {
        ExceptionCode::Acknowledge => 0x05,
        ExceptionCode::Other(b) => b,
    }
}

fn exchange(
    transport: &mut impl Transport,
    stats: &CommStats,
    request: &[u8],
) -> Result<Frame, BusError> {
    stats.transactions.fetch_add(1, Ordering::Relaxed);
    transport
        .flush_rx()
        .map_err(|e| BusError::Io(e.to_string()))?;
    transport
        .send(request)
        .map_err(|e| BusError::Io(e.to_string()))?;

    let deadline = Instant::now() + RESPONSE_TIMEOUT;
    let mut rx_buf = Vec::with_capacity(64);
    let mut chunk = [0u8; 64];
    while Instant::now() < deadline {
        let n = transport
            .recv(&mut chunk)
            .map_err(|e| BusError::Io(e.to_string()))?;
        if n == 0 {
            continue;
        }
        rx_buf.extend_from_slice(&chunk[..n]);
        match parse_response(&rx_buf)? {
            ParseOutcome::Incomplete => {}
            ParseOutcome::Complete { frame, .. } => return Ok(frame),
        }
    }
    Err(BusError::Timeout)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::{SLAVE_ADDRESS, Words, crc16};
    use crate::registers::reg;
    use std::collections::VecDeque;

    /// Transport that replies to each sent frame from a script.
    struct Scripted {
        replies: VecDeque<Vec<u8>>,
        rx: VecDeque<u8>,
        sent: Vec<Vec<u8>>,
    }

    impl Scripted {
        fn new(replies: Vec<Vec<u8>>) -> Self {
            Self {
                replies: replies.into(),
                rx: VecDeque::new(),
                sent: Vec::new(),
            }
        }
    }

    impl Transport for Scripted {
        fn send(&mut self, frame: &[u8]) -> io::Result<()> {
            self.sent.push(frame.to_vec());
            if let Some(reply) = self.replies.pop_front() {
                self.rx.extend(reply);
            }
            Ok(())
        }

        fn recv(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            if self.rx.is_empty() {
                // Pretend the 50 ms serial timeout elapsed; without this a
                // scripted timeout test would spin for the full deadline.
                std::thread::sleep(Duration::from_millis(1));
                return Ok(0);
            }
            let n = buf
                .iter_mut()
                .zip(std::iter::from_fn(|| self.rx.pop_front()))
                .fold(0, |n, (slot, byte)| {
                    *slot = byte;
                    n + 1
                });
            Ok(n)
        }

        fn flush_rx(&mut self) -> io::Result<()> {
            self.rx.clear();
            Ok(())
        }
    }

    fn framed(body: &[u8]) -> Vec<u8> {
        let mut v = body.to_vec();
        let crc = crc16(body);
        v.push((crc & 0xFF) as u8);
        v.push((crc >> 8) as u8);
        v
    }

    #[test]
    fn read_round_trip() {
        let reply = framed(&[SLAVE_ADDRESS, 0x03, 0x02, 0x00, 0x89]);
        let mut t = Scripted::new(vec![reply]);
        let stats = CommStats::default();
        let payload = transact_read(
            &mut t,
            &stats,
            RegSpec {
                reg: reg::BATTERY_VOLTS,
                words: Words(1),
            },
        )
        .expect("read succeeds");
        assert_eq!(payload, vec![0x00, 0x89]);
        assert_eq!(stats.transactions.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn payload_length_mismatch_is_error() {
        let reply = framed(&[SLAVE_ADDRESS, 0x03, 0x02, 0x00, 0x89]);
        let mut t = Scripted::new(vec![reply]);
        let stats = CommStats::default();
        let err = transact_read(
            &mut t,
            &stats,
            RegSpec {
                reg: reg::STATE,
                words: Words(2),
            },
        )
        .expect_err("2-word read got 1 word");
        assert_eq!(
            err,
            BusError::PayloadLength {
                expected: 4,
                got: 2
            }
        );
    }

    #[test]
    fn write_echo_verifies_register() {
        let good = framed(&[SLAVE_ADDRESS, 0x10, 0x00, 0x03, 0x00, 0x01]);
        let mut t = Scripted::new(vec![good]);
        let stats = CommStats::default();
        transact_write(
            &mut t,
            &stats,
            &WriteOp {
                reg: Reg(0x0003),
                data: vec![0x00, 0x01],
            },
        )
        .expect("write succeeds");

        let wrong = framed(&[SLAVE_ADDRESS, 0x10, 0x00, 0x99, 0x00, 0x01]);
        let mut t = Scripted::new(vec![wrong]);
        let err = transact_write(
            &mut t,
            &stats,
            &WriteOp {
                reg: Reg(0x0003),
                data: vec![0x00, 0x01],
            },
        )
        .expect_err("echo names the wrong register");
        assert_eq!(
            err,
            BusError::EchoMismatch {
                expected: Reg(0x0003),
                got: Reg(0x0099)
            }
        );
    }

    #[test]
    fn ack_exception_is_counted() {
        let reply = framed(&[SLAVE_ADDRESS, 0x83, 0x05]);
        let mut t = Scripted::new(vec![reply]);
        let stats = CommStats::default();
        let err = transact_read(
            &mut t,
            &stats,
            RegSpec {
                reg: reg::STATE,
                words: Words(2),
            },
        )
        .expect_err("exception response");
        assert_eq!(err, BusError::Exception(0x05));
        stats.count(&err);
        assert_eq!(stats.ack_exceptions.load(Ordering::Relaxed), 1);
    }
}
