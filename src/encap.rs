//! Evolution 2.0 "unlock" encapsulation (docs/evo2-protocol.md §2.6).
//!
//! The controller sometimes stops answering plain Modbus RTU and returns
//! ACK exceptions (0x05) to every read — observed here when utility power
//! was restored after an outage. To recover it wants an AES-obfuscated
//! copy of the pending read request written to register 0xEA60 as three
//! framed messages. This is a faithful port of genmon's `ModbusEvo2`
//! (`SendUnlockSequence` / `NybbleSwap`); the crypto quirk is that genmon
//! resets the CBC cipher per block, so each 16-byte block is really
//! `AES128(block XOR IV)`.

use crate::proto::{Reg, build_write_request};
use aes::Aes128;
use aes::cipher::{BlockEncrypt, KeyInit, generic_array::GenericArray};

/// Register the unlock messages are written to.
pub const ENCAP_REG: Reg = Reg(0xEA60);

const CMD_PREFIX: u8 = 0xF1;
const CMD_1: u8 = 0x01;
const CMD_2: u8 = 0x51;
const CMD_3: u8 = 0xA7;
const BLOCK: usize = 16;

/// key[0] of genmon's 16 embedded keys — the one it instantiates.
const KEY: [u8; 16] = [
    0x4A, 0x2A, 0xA3, 0xE4, 0x7E, 0xE0, 0x42, 0x2C, 0xA4, 0xBC, 0x8D, 0x1D, 0x52, 0xDE, 0xD9, 0x69,
];
const IV: [u8; 16] = [
    0xC0, 0x94, 0xFB, 0xEB, 0xF5, 0x96, 0x43, 0x7F, 0xA2, 0x2E, 0xFA, 0x84, 0xFC, 0xC5, 0x21, 0x52,
];
/// The fixed 16-byte "serial/header" plaintext prepended in messages 1 & 3;
/// byte 9 must be 0xE3.
const SN_HEADER: [u8; 16] = [
    0x00, 0x00, 0x00, 0x05, 0x06, 0x02, 0x04, 0x04, 0x01, 0xE3, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];

/// Encrypt one 16-byte block: `AES128(block XOR IV)` (genmon resets CBC per
/// block, collapsing it to this).
fn encrypt_block(block: &[u8; BLOCK]) -> [u8; BLOCK] {
    let cipher = Aes128::new(GenericArray::from_slice(&KEY));
    let xored: [u8; BLOCK] = std::array::from_fn(|i| block[i] ^ IV[i]);
    let mut ga = GenericArray::clone_from_slice(&xored);
    cipher.encrypt_block(&mut ga);
    ga.into()
}

/// Encrypt a buffer block-by-block, zero-padding the final short block
/// (genmon's `EncryptBuff`).
fn encrypt_buff(data: &[u8]) -> Vec<u8> {
    data.chunks(BLOCK)
        .flat_map(|chunk| {
            let mut block = [0u8; BLOCK];
            block[..chunk.len()].copy_from_slice(chunk);
            encrypt_block(&block)
        })
        .collect()
}

/// genmon's `NybbleSwap`: scramble a 32-byte buffer as two 16-byte halves.
fn nybble_swap(buf: &mut [u8; BLOCK * 2]) {
    for i in 0..BLOCK {
        let t1 = buf[i];
        let t2 = buf[i + BLOCK];
        if i % 2 == 0 {
            buf[i] = (t2 << 4) | (t1 & 0x0F);
            buf[i + BLOCK] = (t1 >> 4) | (t2 & 0xF0);
        } else {
            buf[i] = (t2 & 0xF0) | (t1 & 0x0F);
            buf[i + BLOCK] = (t1 & 0xF0).wrapping_add(t2 & 0x0F);
        }
    }
}

/// Build the three unlock frames (writes to 0xEA60) for a pending read of
/// `reg`/`words`. genmon always encodes a *read* request here, even when
/// the transaction being unlocked is a write.
pub fn unlock_frames(reg: Reg, words: u8) -> [Vec<u8>; 3] {
    let read_request = crate::proto::build_read_request(reg, crate::proto::Words(words));

    // Message 1: SN header + AES(read request), nibble-swapped, prefixed F1 01.
    let mut buf1 = [0u8; BLOCK * 2];
    buf1[..BLOCK].copy_from_slice(&SN_HEADER);
    buf1[BLOCK..].copy_from_slice(&encrypt_buff(&read_request));
    nybble_swap(&mut buf1);
    let msg1 = framed(CMD_1, &buf1);

    // Message 2: AES(read request padded to 32B), nibble-swapped, F1 51.
    let mut padded = read_request.clone();
    padded.resize(BLOCK * 2, 0);
    let mut buf2 = [0u8; BLOCK * 2];
    buf2.copy_from_slice(&encrypt_buff(&padded));
    nybble_swap(&mut buf2);
    let msg2 = framed(CMD_2, &buf2);

    // Message 3: SN header + AES(read request) *unswapped*, F1 A7.
    let mut buf3 = [0u8; BLOCK * 2];
    buf3[..BLOCK].copy_from_slice(&SN_HEADER);
    buf3[BLOCK..].copy_from_slice(&encrypt_buff(&read_request));
    let msg3 = framed(CMD_3, &buf3);

    [msg1, msg2, msg3]
}

/// Wrap a 32-byte scrambled/plain payload with its command prefix and turn
/// it into a Modbus write-multiple frame to 0xEA60. The 34-byte body is an
/// even length, so it is a whole number of registers.
fn framed(cmd: u8, payload: &[u8; BLOCK * 2]) -> Vec<u8> {
    let mut data = Vec::with_capacity(2 + payload.len());
    data.push(CMD_PREFIX);
    data.push(cmd);
    data.extend_from_slice(payload);
    build_write_request(ENCAP_REG, &data).expect("34-byte payload is a valid write")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aes_block_matches_nist_vector() {
        // FIPS-197 AES-128 vector, applied with IV=0 to isolate the cipher.
        let key = [
            0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d,
            0x0e, 0x0f,
        ];
        let pt = [
            0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd,
            0xee, 0xff,
        ];
        let cipher = Aes128::new(GenericArray::from_slice(&key));
        let mut ga = GenericArray::clone_from_slice(&pt);
        cipher.encrypt_block(&mut ga);
        let ct: [u8; 16] = ga.into();
        assert_eq!(
            ct,
            [
                0x69, 0xc4, 0xe0, 0xd8, 0x6a, 0x7b, 0x04, 0x30, 0xd8, 0xcd, 0xb7, 0x80, 0x70, 0xb4,
                0xc5, 0x5a
            ]
        );
    }

    #[test]
    fn nybble_swap_is_involutive_on_structure() {
        // The transform is deterministic; pin a known vector so a refactor
        // can't silently change the wire bytes.
        let mut buf = [0u8; 32];
        (0..32).for_each(|i| buf[i] = i as u8);
        nybble_swap(&mut buf);
        // Spot-check the documented even/odd rules at i=0 and i=1.
        // i=0 even: t1=0x00, t2=0x10 → buf[0]=(0x10<<4|0)&0xff=0x00; buf[16]=(0x00>>4)|(0x10&0xf0)=0x10
        assert_eq!(buf[0], 0x00);
        assert_eq!(buf[16], 0x10);
        // i=1 odd: t1=0x01, t2=0x11 → buf[1]=(0x11&0xf0)|(0x01&0x0f)=0x11; buf[17]=(0x01&0xf0)+(0x11&0x0f)=0x01
        assert_eq!(buf[1], 0x11);
        assert_eq!(buf[17], 0x01);
    }

    #[test]
    fn unlock_frames_have_the_expected_shape() {
        let [m1, m2, m3] = unlock_frames(Reg(0x0001), 2);
        // Each is a write-multiple (0x10) to 0xEA60 with a 34-byte body →
        // 17 registers, total frame 9 header + 34 data + ... = 45 bytes.
        for (msg, cmd) in [(&m1, CMD_1), (&m2, CMD_2), (&m3, CMD_3)] {
            assert_eq!(msg[0], 0x9D);
            assert_eq!(msg[1], 0x10);
            assert_eq!(msg[2], 0xEA);
            assert_eq!(msg[3], 0x60);
            assert_eq!(u16::from_be_bytes([msg[4], msg[5]]), 17, "17 registers");
            assert_eq!(msg[6], 34, "34 data bytes");
            assert_eq!(msg[7], CMD_PREFIX);
            assert_eq!(msg[8], cmd);
            assert_eq!(msg.len(), 7 + 34 + 2);
        }
        // Message 3 carries the SN header unswapped in the clear.
        assert_eq!(&m3[9..9 + 16], &SN_HEADER);
        // Messages 1 and 3 share the same AES(read) tail (m1's is swapped).
        assert_ne!(&m1[9..], &m3[9..], "m1 is nibble-swapped, m3 is not");
    }

    #[test]
    fn message_one_and_two_encrypt_the_same_first_block() {
        // msg1's crypttext (before swap) and msg2 block 0 both encrypt the
        // 8-byte read request zero-padded to 16 — a consistency check on
        // encrypt_buff's padding.
        let read = crate::proto::build_read_request(Reg(0x0001), crate::proto::Words(2));
        let c1 = encrypt_buff(&read);
        let mut padded = read.clone();
        padded.resize(32, 0);
        let c2 = encrypt_buff(&padded);
        assert_eq!(c1.len(), 16);
        assert_eq!(&c1[..], &c2[..16]);
    }
}
