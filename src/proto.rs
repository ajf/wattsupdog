//! Modbus RTU framing for the Generac Evolution 2.0 controller.
//!
//! The Evo2 speaks classic Modbus RTU at 9600 8N1 with slave address 0x9D,
//! function 0x03 (read holding registers) and 0x10 (write multiple
//! registers). See docs/evo2-protocol.md §2. The AES "unlock" encapsulation
//! is a recovery path we deliberately do not implement (design §2); we only
//! count the ACK exceptions that would trigger it.

use std::fmt;

/// Slave/master address used by both ends of the Generac link.
pub const SLAVE_ADDRESS: u8 = 0x9D;

pub const FN_READ: u8 = 0x03;
pub const FN_WRITE: u8 = 0x10;
const ERROR_BIT: u8 = 0x80;

/// A 16-bit Modbus register address on the wire.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Reg(pub u16);

impl fmt::Display for Reg {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:04x}", self.0)
    }
}

/// Register count of a read request, in 16-bit words.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Words(pub u8);

#[derive(Debug, thiserror::Error, Clone, PartialEq, Eq)]
pub enum FrameError {
    #[error("write data must be a non-empty even number of bytes, got {0}")]
    BadWriteLength(usize),
    #[error("frame CRC mismatch")]
    Crc,
    #[error("unexpected response address {0:#04x}")]
    Address(u8),
    #[error("unexpected function code {0:#04x}")]
    Function(u8),
}

/// Modbus exception codes the controller can return (protocol §2.4).
/// `Acknowledge` is the one that would eventually demand the Evo2 unlock
/// sequence; it gets its own counter so we can see that coming.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExceptionCode {
    Acknowledge,
    Other(u8),
}

impl From<u8> for ExceptionCode {
    fn from(code: u8) -> Self {
        match code {
            0x05 => Self::Acknowledge,
            other => Self::Other(other),
        }
    }
}

/// A complete, CRC-valid frame received from the controller.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Frame {
    /// Function 0x03 response: raw register payload, 2 bytes per word,
    /// big-endian within each register.
    ReadResponse { payload: Vec<u8> },
    /// Function 0x10 echo confirming a write.
    WriteEcho { reg: Reg, words: Words },
    /// Exception frame (function | 0x80).
    Exception { function: u8, code: ExceptionCode },
}

/// CRC-16/MODBUS: reflected poly 0xA001, init 0xFFFF, xorout 0.
pub fn crc16(data: &[u8]) -> u16 {
    data.iter().fold(0xFFFFu16, |crc, &byte| {
        (0..8).fold(crc ^ u16::from(byte), |c, _| {
            if c & 1 != 0 {
                (c >> 1) ^ 0xA001
            } else {
                c >> 1
            }
        })
    })
}

fn with_crc(mut frame: Vec<u8>) -> Vec<u8> {
    let crc = crc16(&frame);
    // Low byte first on the wire (protocol §2.5).
    frame.push((crc & 0xFF) as u8);
    frame.push((crc >> 8) as u8);
    frame
}

pub fn build_read_request(reg: Reg, words: Words) -> Vec<u8> {
    with_crc(vec![
        SLAVE_ADDRESS,
        FN_READ,
        (reg.0 >> 8) as u8,
        (reg.0 & 0xFF) as u8,
        0x00,
        words.0,
    ])
}

pub fn build_write_request(reg: Reg, data: &[u8]) -> Result<Vec<u8>, FrameError> {
    if data.is_empty() || !data.len().is_multiple_of(2) || data.len() > 0xFF {
        return Err(FrameError::BadWriteLength(data.len()));
    }
    let words = (data.len() / 2) as u8;
    let mut frame = vec![
        SLAVE_ADDRESS,
        FN_WRITE,
        (reg.0 >> 8) as u8,
        (reg.0 & 0xFF) as u8,
        0x00,
        words,
        data.len() as u8,
    ];
    frame.extend_from_slice(data);
    Ok(with_crc(frame))
}

/// Outcome of attempting to parse a response from an RX buffer prefix.
#[derive(Debug, PartialEq, Eq)]
pub enum ParseOutcome {
    /// Not enough bytes yet; keep reading.
    Incomplete,
    /// A full frame was parsed, consuming `consumed` bytes of the buffer.
    Complete { frame: Frame, consumed: usize },
}

/// Parse one response frame from the start of `buf`.
///
/// The controller is a polled slave: the buffer should contain exactly one
/// in-flight response, so we frame by structure (address/function/length)
/// and CRC rather than by inter-byte gaps, the same way genmon does.
pub fn parse_response(buf: &[u8]) -> Result<ParseOutcome, FrameError> {
    if buf.len() < 2 {
        return Ok(ParseOutcome::Incomplete);
    }
    if buf[0] != SLAVE_ADDRESS {
        return Err(FrameError::Address(buf[0]));
    }
    let function = buf[1];
    if function & ERROR_BIT != 0 {
        return parse_fixed(buf, 5, |b| Frame::Exception {
            function: function & !ERROR_BIT,
            code: ExceptionCode::from(b[2]),
        });
    }
    match function {
        FN_READ => {
            if buf.len() < 3 {
                return Ok(ParseOutcome::Incomplete);
            }
            let byte_count = buf[2] as usize;
            parse_fixed(buf, byte_count + 5, |b| Frame::ReadResponse {
                payload: b[3..3 + byte_count].to_vec(),
            })
        }
        FN_WRITE => parse_fixed(buf, 8, |b| Frame::WriteEcho {
            reg: Reg(u16::from_be_bytes([b[2], b[3]])),
            words: Words(b[5]),
        }),
        other => Err(FrameError::Function(other)),
    }
}

fn parse_fixed(
    buf: &[u8],
    len: usize,
    decode: impl FnOnce(&[u8]) -> Frame,
) -> Result<ParseOutcome, FrameError> {
    if buf.len() < len {
        return Ok(ParseOutcome::Incomplete);
    }
    let frame = &buf[..len];
    let expected = u16::from_le_bytes([frame[len - 2], frame[len - 1]]);
    if crc16(&frame[..len - 2]) != expected {
        return Err(FrameError::Crc);
    }
    Ok(ParseOutcome::Complete {
        frame: decode(frame),
        consumed: len,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_matches_modbus_reference() {
        // Classic CRC-16/MODBUS check value for "123456789".
        assert_eq!(crc16(b"123456789"), 0x4B37);
    }

    #[test]
    fn read_request_layout() {
        // Read the 32-bit state register 0001 (2 words): protocol §2.2.
        let frame = build_read_request(Reg(0x0001), Words(2));
        assert_eq!(&frame[..6], &[0x9D, 0x03, 0x00, 0x01, 0x00, 0x02]);
        assert_eq!(frame.len(), 8);
        let crc = crc16(&frame[..6]);
        assert_eq!(frame[6], (crc & 0xFF) as u8, "CRC low byte first");
        assert_eq!(frame[7], (crc >> 8) as u8);
    }

    #[test]
    fn write_request_layout() {
        // Stage index command 0x0001 (remote start) into reg 0003: §6.3/6.4.
        let frame = build_write_request(Reg(0x0003), &[0x00, 0x01]).expect("valid write");
        assert_eq!(
            &frame[..9],
            &[0x9D, 0x10, 0x00, 0x03, 0x00, 0x01, 0x02, 0x00, 0x01]
        );
        assert_eq!(frame.len(), 11);
    }

    #[test]
    fn write_request_rejects_odd_and_empty_data() {
        assert_eq!(
            build_write_request(Reg(0x0003), &[]),
            Err(FrameError::BadWriteLength(0))
        );
        assert_eq!(
            build_write_request(Reg(0x0003), &[1]),
            Err(FrameError::BadWriteLength(1))
        );
    }

    fn framed(body: &[u8]) -> Vec<u8> {
        with_crc(body.to_vec())
    }

    #[test]
    fn parses_read_response() {
        // Battery voltage register 000a = 0x0089 → 13.7 V (§5 validation).
        let frame = framed(&[0x9D, 0x03, 0x02, 0x00, 0x89]);
        let ParseOutcome::Complete { frame, consumed } = parse_response(&frame).expect("parses")
        else {
            panic!("expected complete frame")
        };
        assert_eq!(consumed, 7);
        assert_eq!(
            frame,
            Frame::ReadResponse {
                payload: vec![0x00, 0x89]
            }
        );
    }

    #[test]
    fn parses_write_echo() {
        let frame = framed(&[0x9D, 0x10, 0x00, 0x03, 0x00, 0x01]);
        let ParseOutcome::Complete { frame, .. } = parse_response(&frame).expect("parses") else {
            panic!("expected complete frame")
        };
        assert_eq!(
            frame,
            Frame::WriteEcho {
                reg: Reg(0x0003),
                words: Words(1)
            }
        );
    }

    #[test]
    fn parses_exception() {
        let frame = framed(&[0x9D, 0x83, 0x05]);
        let ParseOutcome::Complete { frame, .. } = parse_response(&frame).expect("parses") else {
            panic!("expected complete frame")
        };
        assert_eq!(
            frame,
            Frame::Exception {
                function: 0x03,
                code: ExceptionCode::Acknowledge
            }
        );
    }

    #[test]
    fn incomplete_frames_ask_for_more() {
        let frame = framed(&[0x9D, 0x03, 0x04, 0x00, 0x00, 0x0E, 0x10]);
        (0..frame.len()).for_each(|n| match parse_response(&frame[..n]) {
            Ok(ParseOutcome::Incomplete) => {}
            other => panic!("prefix of {n} bytes should be incomplete, got {other:?}"),
        });
    }

    #[test]
    fn bad_crc_is_rejected() {
        let mut frame = framed(&[0x9D, 0x03, 0x02, 0x00, 0x89]);
        let last = frame.len() - 1;
        frame[last] ^= 0xFF;
        assert_eq!(parse_response(&frame), Err(FrameError::Crc));
    }

    #[test]
    fn wrong_address_is_rejected() {
        assert_eq!(
            parse_response(&[0x01, 0x03]),
            Err(FrameError::Address(0x01))
        );
    }
}
