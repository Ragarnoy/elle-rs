//! Host tests for the CRSF frame length check, run in front of the real `crsf`
//! crate the way `elle-hardware`'s receiver does.
//!
//!   cargo test -p elle-control --target x86_64-unknown-linux-gnu --test crsf_frame

use crsf::{Packet, Parser, ParserConfig};
use elle_control::crsf_frame::long_enough;

/// CRC-8/DVB-S2 over type and payload, as CRSF uses it.
fn crc8(data: &[u8]) -> u8 {
    data.iter().fold(0, |crc, byte| {
        (0..8).fold(crc ^ byte, |c, _| {
            if c & 0x80 != 0 {
                (c << 1) ^ 0xD5
            } else {
                c << 1
            }
        })
    })
}

/// A whole frame with a valid CRC.
fn frame(typ: u8, payload: &[u8]) -> Vec<u8> {
    let mut body = vec![typ];
    body.extend_from_slice(payload);
    body.push(crc8(&body));
    let mut out = vec![0xC8, body.len() as u8];
    out.extend(body);
    out
}

/// The receiver's path: raw frame, length check, then interpret. `true` when a
/// packet came out.
fn receive(bytes: &[u8]) -> bool {
    let mut parser = Parser::new(ParserConfig::default());
    let (raw, rest) = parser.push_bytes_raw(bytes).expect("a whole frame");
    assert!(rest.is_empty());
    let raw = raw.expect("the CRC matches");
    long_enough(raw.data()) && Packet::parse(raw).is_ok()
}

#[test]
fn short_extended_frames_are_dropped() {
    // Both panicked `Packet::parse` in flight builds.
    let command = frame(0x32, &[]);
    assert_eq!(command, [0xC8, 0x02, 0x32, 0x89]);
    assert!(!receive(&command));
    let ping = frame(0x28, &[0x00]);
    assert_eq!(ping, [0xC8, 0x03, 0x28, 0x00, 0xED]);
    assert!(!receive(&ping));
}

#[test]
fn no_type_or_length_panics() {
    for typ in 0..=u8::MAX {
        for len in 0..=60 {
            for fill in [0x00, 0xC8, 0xFF] {
                let _ = receive(&frame(typ, &vec![fill; len]));
            }
        }
    }
}

#[test]
fn valid_frames_still_pass() {
    assert!(receive(&frame(0x16, &[0; 22])), "RC channels");
    assert!(receive(&frame(0x14, &[0; 10])), "link statistics");
    // The shortest frame that passes: an extended ping, addresses only.
    assert!(receive(&frame(0x28, &[0x00, 0xEA])));
}
