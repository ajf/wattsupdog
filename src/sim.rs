//! Simulated Generac Evolution 2.0 (design §10): the slave side of the
//! protocol, byte-in/byte-out, with a register file modeled on the live
//! capture and enough behavior to exercise the daemon end-to-end — indexed
//! commands mutate the state register the way the real controller does,
//! and faults can be injected to hit the error paths.

use crate::proto::{FN_READ, FN_WRITE, Reg, SLAVE_ADDRESS, crc16};
use crate::registers::reg;
use std::collections::HashMap;

/// Fault to apply to the next response(s).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Fault {
    #[default]
    None,
    /// Swallow the response entirely (read timeout at the master).
    Drop,
    /// Flip a CRC byte.
    CorruptCrc,
    /// Return a Modbus ACK exception (0x05), the Evo2 encapsulation trigger.
    AckException,
}

#[derive(Debug)]
pub struct SimulatedGenerac {
    regs: HashMap<Reg, Vec<u8>>,
    staged_value: u16,
    pub fault: Fault,
    /// When true, every register read is answered with an ACK exception
    /// (0x05) until the three-message unlock sequence arrives at 0xEA60 —
    /// the lockout the real controller entered when utility power returned.
    locked: bool,
    unlock_step: u8,
    pub unlock_count: u64,
    /// Requests seen, for assertions.
    pub reads: u64,
    pub writes: u64,
}

impl SimulatedGenerac {
    /// Register file matching the 2026-08-27 live capture: running an
    /// outage in Auto, 3.4 kW load.
    pub fn live_outage() -> Self {
        let mut sim = Self {
            regs: HashMap::new(),
            staged_value: 0,
            fault: Fault::None,
            locked: false,
            unlock_step: 0,
            unlock_count: 0,
            reads: 0,
            writes: 0,
        };
        sim.set(reg::PRODUCT_MODEL, &[0x00, 0x15]);
        sim.set(reg::MODEL_ID, &[0x00, 0x15]);
        sim.set(reg::FW_HW_VERSION, &[0x65, 0x76]);
        sim.set(reg::SERIAL_NUMBER, b"3008505476");
        sim.set(reg::STATE, &[0x00, 0x03, 0x00, 0x00]);
        sim.set(reg::RPM, &[0x0E, 0x10]);
        sim.set(reg::FREQUENCY, &[0x00, 0x3C]);
        sim.set(reg::UTILITY_VOLTS, &[0x00, 0x00]);
        sim.set(reg::BATTERY_VOLTS, &[0x00, 0x89]);
        sim.set(reg::OUTPUT_VOLTS, &[0x00, 0xEE]);
        sim.set(reg::CURRENT_CT1, &[0x00, 0xC4]);
        sim.set(reg::CURRENT_CT2, &[0x00, 0x5A]);
        sim.set(reg::CHARGER_MILLIAMPS, &[0x05, 0xDC]);
        sim.set(reg::AMBIENT_TEMP_F, &[0x00, 0x3E]);
        sim.set(reg::LED_STATE, &[0x01, 0x55]);
        sim.set(reg::RUN_HOURS, &[0x00, 0x00, 0x00, 0xB6]);
        sim.set(reg::ACTIVATION_HOURS, &[0xA7, 0x99]);
        sim.set(reg::THRESHOLD_VOLTS, &[0x00, 0x9C]);
        sim.set(reg::PICKUP_VOLTS, &[0x00, 0xBE]);
        sim.set(reg::STARTUP_DELAY, &[0x00, 0x05]);
        sim.set(reg::SERVICE_A_HOURS, &[0x00, 0xB6]);
        sim.set(reg::SERVICE_A_DATE, &[0x52, 0xE2]);
        sim.set(reg::SERVICE_B_HOURS, &[0x01, 0x7E]);
        sim.set(reg::SERVICE_B_DATE, &[0x55, 0xBC]);
        sim.set(reg::BATTERY_CHECK_DATE, &[0x51, 0x6A]);
        sim.set(reg::EXERCISE_TIME, &[0x0B, 0x0F]); // 11:15
        sim.set(reg::EXERCISE_DAY_QUIET, &[0x02, 0x01]); // Tuesday, quiet
        sim.set(reg::EXERCISE_FREQUENCY, &[0x00, 0x00]); // weekly
        sim.set(reg::EXERCISE_WRITE_DAY, &[0x00, 0x02]);
        sim.set(reg::LAST_ALARM_CODE, &[0x00, 0x00]);
        sim.set(reg::QUIET_MODE, &[0x00, 0x01]);
        sim
    }

    /// Same unit, utility restored, engine off-ready.
    pub fn idle() -> Self {
        let mut sim = Self::live_outage();
        sim.set(reg::STATE, &[0x00, 0x00, 0x00, 0x00]);
        sim.set(reg::UTILITY_VOLTS, &[0x00, 0xF2]); // 242 V
        sim.set(reg::RPM, &[0x00, 0x00]);
        sim.set(reg::FREQUENCY, &[0x00, 0x00]);
        sim.set(reg::OUTPUT_VOLTS, &[0x00, 0x00]);
        sim.set(reg::LED_STATE, &[0x01, 0x47]); // 'G' ready
        sim
    }

    pub fn set(&mut self, register: Reg, payload: &[u8]) {
        self.regs.insert(register, payload.to_vec());
    }

    /// Put the controller into the ACK-exception lockout that the real unit
    /// entered when utility power returned.
    pub fn lock(&mut self) {
        self.locked = true;
        self.unlock_step = 0;
    }

    pub fn is_locked(&self) -> bool {
        self.locked
    }

    pub fn state_u32(&self) -> u32 {
        match self.regs.get(&reg::STATE).map(Vec::as_slice) {
            Some([a, b, c, d]) => u32::from_be_bytes([*a, *b, *c, *d]),
            _ => 0,
        }
    }

    fn set_state(&mut self, v: u32) {
        self.regs.insert(reg::STATE, v.to_be_bytes().to_vec());
    }

    /// Process one master request frame; returns the response bytes (empty
    /// when the fault swallows it or the frame isn't addressed to us).
    pub fn handle_request(&mut self, frame: &[u8]) -> Vec<u8> {
        let Some(parsed) = parse_master_frame(frame) else {
            return Vec::new();
        };
        let response = match parsed {
            // While locked, every read is ACK-excepted until unlocked.
            MasterFrame::Read { .. } if self.locked => {
                self.reads += 1;
                framed(vec![SLAVE_ADDRESS, FN_READ | 0x80, 0x05])
            }
            MasterFrame::Read { register, words } => {
                self.reads += 1;
                match self.read_payload(register, words) {
                    Some(payload) => {
                        let mut body = vec![SLAVE_ADDRESS, FN_READ, payload.len() as u8];
                        body.extend_from_slice(&payload);
                        framed(body)
                    }
                    // Unknown register → Illegal Data Address exception.
                    None => framed(vec![SLAVE_ADDRESS, FN_READ | 0x80, 0x02]),
                }
            }
            MasterFrame::Write { register, data } => {
                self.writes += 1;
                self.track_unlock(register, &data);
                self.apply_write(register, &data);
                let words = (data.len() / 2) as u16;
                framed(vec![
                    SLAVE_ADDRESS,
                    FN_WRITE,
                    (register.0 >> 8) as u8,
                    (register.0 & 0xFF) as u8,
                    (words >> 8) as u8,
                    (words & 0xFF) as u8,
                ])
            }
        };
        match std::mem::take(&mut self.fault) {
            Fault::None => response,
            Fault::Drop => Vec::new(),
            Fault::CorruptCrc => {
                let mut r = response;
                if let Some(last) = r.last_mut() {
                    *last ^= 0xFF;
                }
                r
            }
            Fault::AckException => framed(vec![SLAVE_ADDRESS, FN_READ | 0x80, 0x05]),
        }
    }

    /// Recognize the three-message unlock handshake written to 0xEA60
    /// (F1 01 → F1 51 → F1 A7) and clear the lockout on completion. We
    /// match on the command prefix bytes, not the crypto payload — the sim
    /// exercises the daemon's send sequencing and recovery state machine,
    /// while crypto correctness is proven only against the real controller.
    fn track_unlock(&mut self, register: Reg, data: &[u8]) {
        if register != crate::encap::ENCAP_REG || data.first() != Some(&0xF1) {
            return;
        }
        match (data.get(1), self.unlock_step) {
            (Some(0x01), _) => self.unlock_step = 1,
            (Some(0x51), 1) => self.unlock_step = 2,
            (Some(0xA7), 2) => {
                self.locked = false;
                self.unlock_step = 0;
                self.unlock_count += 1;
            }
            _ => self.unlock_step = 0,
        }
    }

    fn read_payload(&self, register: Reg, words: u8) -> Option<Vec<u8>> {
        let stored = self.regs.get(&register)?;
        let wanted = usize::from(words) * 2;
        // The controller answers exactly what was asked; pad the serial
        // number string with NULs out to the requested width.
        let mut payload = stored.clone();
        payload.resize(wanted, 0x00);
        Some(payload)
    }

    fn apply_write(&mut self, register: Reg, data: &[u8]) {
        match register {
            reg::INDEX_VALUE => {
                if let [hi, lo] = data {
                    self.staged_value = u16::from_be_bytes([*hi, *lo]);
                }
            }
            reg::INDEX_COMMAND => {
                if let [hi, lo] = data {
                    self.apply_index_command(u16::from_be_bytes([*hi, *lo]));
                }
            }
            // Clock: single 3-register write starting at 000E.
            reg::CLOCK_HHMM if data.len() == 6 => {
                self.set(reg::CLOCK_HHMM, &data[0..2]);
                self.set(reg::CLOCK_MMDD, &data[2..4]);
                self.set(reg::CLOCK_DOW_YEAR, &data[4..6]);
            }
            // The controller reflects the exercise write-registers back
            // into the readable schedule registers (0005/0006).
            reg::EXERCISE_WRITE_TIME if data.len() == 2 => {
                self.set(reg::EXERCISE_WRITE_TIME, data);
                self.set(reg::EXERCISE_TIME, data);
            }
            reg::EXERCISE_WRITE_DAY if data.len() == 2 => {
                self.set(reg::EXERCISE_WRITE_DAY, data);
                let quiet = self
                    .regs
                    .get(&reg::EXERCISE_DAY_QUIET)
                    .and_then(|v| v.last().copied())
                    .unwrap_or(0);
                self.set(reg::EXERCISE_DAY_QUIET, &[data[1], quiet]);
            }
            other => {
                self.regs.insert(other, data.to_vec());
            }
        }
    }

    /// The behavioral heart: index codes move the state register the way
    /// the controller does (protocol §6.4).
    fn apply_index_command(&mut self, code: u16) {
        let state = self.state_u32();
        let switch = state & 0xFFFF;
        match code {
            0x0000 => self.set_state(switch), // stop → engine off
            0x0001 | 0x0002 => self.set_state(0x0003_0000 | switch),
            0x0003 => self.set_state(0x0004_0000 | switch),
            0x000D => self.set_state(state & 0xFFFF_0000), // clear alarm bits
            0x000E => self.set_state((state & 0xFFFF_0000) | 0x0006),
            0x000F => self.set_state(state & 0xFFFF_0000),
            0x0010 => self.set_state(0x0007), // off: switch off, engine off
            _ => {}
        }
    }
}

enum MasterFrame {
    Read { register: Reg, words: u8 },
    Write { register: Reg, data: Vec<u8> },
}

/// Parse a complete master request. Returns None for frames not addressed
/// to us, truncated frames, or CRC failures (a real slave stays silent).
fn parse_master_frame(frame: &[u8]) -> Option<MasterFrame> {
    if frame.len() < 8 || frame[0] != SLAVE_ADDRESS {
        return None;
    }
    let crc_ok = |len: usize| {
        frame.len() >= len
            && crc16(&frame[..len - 2]) == u16::from_le_bytes([frame[len - 2], frame[len - 1]])
    };
    let register = Reg(u16::from_be_bytes([frame[2], frame[3]]));
    match frame[1] {
        FN_READ if crc_ok(8) => Some(MasterFrame::Read {
            register,
            words: frame[5],
        }),
        FN_WRITE => {
            let byte_count = usize::from(*frame.get(6)?);
            let total = 7 + byte_count + 2;
            crc_ok(total).then(|| MasterFrame::Write {
                register,
                data: frame[7..7 + byte_count].to_vec(),
            })
        }
        _ => None,
    }
}

/// Expected wire length of a master request starting at buf[0], if it can
/// be determined yet. Used by frame-stream consumers (simgen, SimTransport).
pub fn request_frame_len(buf: &[u8]) -> Option<usize> {
    match buf {
        [_, FN_READ, ..] => Some(8),
        [_, FN_WRITE, _, _, _, _, byte_count, ..] => Some(7 + usize::from(*byte_count) + 2),
        [_, FN_WRITE, ..] => None, // need the byte-count byte
        [] | [_] => None,
        // Unknown function: skip a byte at a time until we resync.
        _ => Some(1),
    }
}

fn framed(mut body: Vec<u8>) -> Vec<u8> {
    let crc = crc16(&body);
    body.push((crc & 0xFF) as u8);
    body.push((crc >> 8) as u8);
    body
}

/// In-memory [`crate::bus::Transport`] backed by the simulator: what the
/// integration tests plug into the real bus executor.
pub struct SimTransport {
    sim: SimulatedGenerac,
    tx_buf: Vec<u8>,
    rx_buf: std::collections::VecDeque<u8>,
}

impl SimTransport {
    pub fn new(sim: SimulatedGenerac) -> Self {
        Self {
            sim,
            tx_buf: Vec::new(),
            rx_buf: std::collections::VecDeque::new(),
        }
    }

    pub fn sim_mut(&mut self) -> &mut SimulatedGenerac {
        &mut self.sim
    }
}

impl crate::bus::Transport for SimTransport {
    fn send(&mut self, frame: &[u8]) -> std::io::Result<()> {
        self.tx_buf.extend_from_slice(frame);
        while let Some(len) = request_frame_len(&self.tx_buf) {
            if self.tx_buf.len() < len {
                break;
            }
            let request: Vec<u8> = self.tx_buf.drain(..len).collect();
            self.rx_buf.extend(self.sim.handle_request(&request));
        }
        Ok(())
    }

    fn recv(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        if self.rx_buf.is_empty() {
            // Emulate the 50 ms serial timeout without burning a core.
            std::thread::sleep(std::time::Duration::from_millis(1));
            return Ok(0);
        }
        let n = buf
            .iter_mut()
            .zip(std::iter::from_fn(|| self.rx_buf.pop_front()))
            .map(|(slot, byte)| *slot = byte)
            .count();
        Ok(n)
    }

    fn flush_rx(&mut self) -> std::io::Result<()> {
        self.rx_buf.clear();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::{Words, build_read_request, build_write_request, parse_response};

    fn read(sim: &mut SimulatedGenerac, register: Reg, words: u8) -> Vec<u8> {
        let response = sim.handle_request(&build_read_request(register, Words(words)));
        match parse_response(&response).expect("valid response") {
            crate::proto::ParseOutcome::Complete {
                frame: crate::proto::Frame::ReadResponse { payload },
                ..
            } => payload,
            other => panic!("expected read response, got {other:?}"),
        }
    }

    #[test]
    fn serves_the_live_register_file() {
        let mut sim = SimulatedGenerac::live_outage();
        assert_eq!(read(&mut sim, reg::BATTERY_VOLTS, 1), vec![0x00, 0x89]);
        assert_eq!(read(&mut sim, reg::STATE, 2), vec![0x00, 0x03, 0x00, 0x00]);
        let serial = read(&mut sim, reg::SERIAL_NUMBER, 5);
        assert_eq!(&serial, b"3008505476");
    }

    #[test]
    fn remote_stop_then_start_transitions_state() {
        let mut sim = SimulatedGenerac::live_outage();
        let stop = build_write_request(reg::INDEX_COMMAND, &[0x00, 0x00]).expect("frame");
        sim.handle_request(&stop);
        assert_eq!(sim.state_u32(), 0x0000_0000, "engine off, switch auto");

        let start = build_write_request(reg::INDEX_COMMAND, &[0x00, 0x01]).expect("frame");
        sim.handle_request(&start);
        assert_eq!(sim.state_u32(), 0x0003_0000, "running, switch auto");
    }

    #[test]
    fn write_gets_correct_echo() {
        let mut sim = SimulatedGenerac::live_outage();
        let request = build_write_request(reg::QUIET_MODE, &[0x00, 0x00]).expect("frame");
        let response = sim.handle_request(&request);
        match parse_response(&response).expect("valid") {
            crate::proto::ParseOutcome::Complete {
                frame: crate::proto::Frame::WriteEcho { reg: echoed, .. },
                ..
            } => assert_eq!(echoed, reg::QUIET_MODE),
            other => panic!("expected write echo, got {other:?}"),
        }
    }

    #[test]
    fn bad_crc_request_is_ignored() {
        let mut sim = SimulatedGenerac::live_outage();
        let mut request = build_read_request(reg::STATE, Words(2));
        request[6] ^= 0xFF;
        assert!(
            sim.handle_request(&request).is_empty(),
            "slave stays silent"
        );
    }

    #[test]
    fn lockout_ack_excepts_reads_until_unlock_handshake() {
        let mut sim = SimulatedGenerac::live_outage();
        sim.lock();
        // Reads are refused while locked.
        let resp = sim.handle_request(&build_read_request(reg::STATE, Words(2)));
        match parse_response(&resp).expect("valid") {
            crate::proto::ParseOutcome::Complete {
                frame: crate::proto::Frame::Exception { code, .. },
                ..
            } => assert_eq!(code, crate::proto::ExceptionCode::Acknowledge),
            other => panic!("expected ACK exception while locked, got {other:?}"),
        }
        assert!(sim.is_locked());

        // Drive the real unlock frames through the sim; the F1 A7 message
        // clears the lockout.
        for frame in crate::encap::unlock_frames(reg::STATE, 2) {
            sim.handle_request(&frame);
        }
        assert!(
            !sim.is_locked(),
            "unlock handshake should clear the lockout"
        );
        assert_eq!(sim.unlock_count, 1);
        assert_eq!(read(&mut sim, reg::STATE, 2), vec![0x00, 0x03, 0x00, 0x00]);
    }

    #[test]
    fn partial_unlock_does_not_clear_lockout() {
        let mut sim = SimulatedGenerac::live_outage();
        sim.lock();
        let [m1, m2, _m3] = crate::encap::unlock_frames(reg::STATE, 2);
        sim.handle_request(&m1);
        sim.handle_request(&m2);
        assert!(sim.is_locked(), "two of three messages must not unlock");
    }

    #[test]
    fn fault_injection_works() {
        let mut sim = SimulatedGenerac::live_outage();
        sim.fault = Fault::AckException;
        let response = sim.handle_request(&build_read_request(reg::STATE, Words(2)));
        match parse_response(&response).expect("valid") {
            crate::proto::ParseOutcome::Complete {
                frame: crate::proto::Frame::Exception { code, .. },
                ..
            } => assert_eq!(code, crate::proto::ExceptionCode::Acknowledge),
            other => panic!("expected exception, got {other:?}"),
        }
        // One-shot: next request is healthy again.
        assert!(
            !sim.handle_request(&build_read_request(reg::STATE, Words(2)))
                .is_empty()
        );
    }
}
