// SPDX-License-Identifier: GPL-2.0-only
//
// DDC/CI messages (VESA DDC/CI 1.1, MCCS 2.2), our own code from the
// standards' message layouts (redox-rpi#913). No I/O: the `ddc` tool sends
// what this builds through vc4d's /scheme/ddc and parses what comes back.
//
// On the wire a message from the host to the monitor (I2C address 0x37,
// 0x6e with the write bit) is: source address 0x51, 0x80 | length, the
// payload (opcode and arguments), and a checksum that is the XOR of all
// bytes before it, starting with the destination 0x6e. The I2C address
// byte itself is sent by the controller, so `request()` starts at 0x51.
//
// A reply read from 0x37 starts with the monitor's source address 0x6e,
// then 0x80 | length, the payload and a checksum. Its checksum starts with
// 0x50 (the "host" address of the reply) in place of the destination.
// Length 0 is the null message: the monitor has nothing (yet) or is busy.
//
// Also here: the capability string parser (caps.rs), the access rule for
// /scheme/ddc (access.rs), the Monitor type that talks to /scheme/ddc
// (monitor.rs) and the monitor app's slider arithmetic (slider.rs).

use std::fmt;

pub mod access;
pub mod caps;
pub mod monitor;
pub mod slider;
pub mod value;

/// Destination address of a request (0x37 << 1).
const DEST: u8 = 0x6e;
/// Source address of a request (the host).
const SOURCE: u8 = 0x51;
/// The address the reply's checksum starts with.
const REPLY_SEED: u8 = 0x50;
const LEN_FLAG: u8 = 0x80;

const GET_VCP: u8 = 0x01;
const GET_VCP_REPLY: u8 = 0x02;
const SET_VCP: u8 = 0x03;
const CAPS_REQUEST: u8 = 0xf3;
const CAPS_REPLY: u8 = 0xe3;

/// The longest payload DDC/CI allows (32 bytes of data plus opcode and
/// offset in a capability fragment).
pub const MAX_PAYLOAD: usize = 35;
/// The most bytes a reply can take: address, length, payload, checksum.
pub const MAX_REPLY: usize = MAX_PAYLOAD + 3;
/// A Get VCP Feature reply: 0x6e, 0x88, 8 payload bytes, checksum.
pub const VCP_REPLY: usize = 11;

/// Waits the standard asks for (milliseconds): after a Get VCP request
/// before reading the reply, after a Set VCP, and after a capability
/// request before reading the fragment.
pub const WAIT_GET_MS: u64 = 40;
pub const WAIT_SET_MS: u64 = 50;
pub const WAIT_CAPS_MS: u64 = 50;

#[derive(Debug, PartialEq, Eq)]
pub enum Error {
    /// The reply does not start with the monitor's address 0x6e: often no
    /// DDC/CI at all (switched off in the monitor's menu) and the bus
    /// reads 0xff.
    NotDdcCi(u8),
    /// Length byte without its 0x80 flag, or longer than the bytes read.
    BadLength(u8),
    /// The checksum does not match: (computed, received).
    Checksum(u8, u8),
    /// The null message: the monitor had no answer ready.
    Null,
    /// A reply to a different request: (expected opcode, got).
    Opcode(u8, u8),
    /// A Get VCP reply for another code: (asked, got).
    Code(u8, u8),
    /// The monitor says it does not support the VCP code.
    Unsupported(u8),
    /// Too short for its opcode.
    Short(usize),
    /// A capability fragment for another offset: (asked, got).
    Offset(u16, u16),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::NotDdcCi(b) => write!(f, "no DDC/CI reply (first byte {b:#04x}; is DDC/CI on in the monitor's menu?)"),
            Error::BadLength(b) => write!(f, "bad length byte {b:#04x}"),
            Error::Checksum(want, got) => write!(f, "checksum {got:#04x}, expected {want:#04x}"),
            Error::Null => write!(f, "null message (monitor busy or no answer)"),
            Error::Opcode(want, got) => write!(f, "reply opcode {got:#04x}, expected {want:#04x}"),
            Error::Code(want, got) => write!(f, "reply for VCP {got:#04x}, asked for {want:#04x}"),
            Error::Unsupported(code) => write!(f, "VCP {code:#04x} not supported by the monitor"),
            Error::Short(len) => write!(f, "reply payload of {len} bytes is too short"),
            Error::Offset(want, got) => write!(f, "capability fragment at {got}, asked for {want}"),
        }
    }
}

impl std::error::Error for Error {}

fn xor(seed: u8, bytes: &[u8]) -> u8 {
    bytes.iter().fold(seed, |acc, b| acc ^ b)
}

/// A request message with `payload` (opcode and arguments), as written to
/// /scheme/ddc: source, length, payload, checksum.
pub fn request(payload: &[u8]) -> Vec<u8> {
    assert!(payload.len() <= MAX_PAYLOAD);
    let mut msg = Vec::with_capacity(payload.len() + 3);
    msg.push(SOURCE);
    msg.push(LEN_FLAG | payload.len() as u8);
    msg.extend_from_slice(payload);
    msg.push(xor(DEST, &msg));
    msg
}

/// Get VCP Feature for `code`.
pub fn get_vcp(code: u8) -> Vec<u8> {
    request(&[GET_VCP, code])
}

/// Set VCP Feature: `code` to `value`.
pub fn set_vcp(code: u8, value: u16) -> Vec<u8> {
    let [hi, lo] = value.to_be_bytes();
    request(&[SET_VCP, code, hi, lo])
}

/// Capabilities Request for the fragment at `offset`.
pub fn caps_request(offset: u16) -> Vec<u8> {
    let [hi, lo] = offset.to_be_bytes();
    request(&[CAPS_REQUEST, hi, lo])
}

/// Checks a reply read from the monitor and returns its payload.
pub fn reply(buf: &[u8]) -> Result<&[u8], Error> {
    let (&first, rest) = buf.split_first().ok_or(Error::Short(0))?;
    if first != DEST {
        return Err(Error::NotDdcCi(first));
    }
    let &len_byte = rest.first().ok_or(Error::Short(0))?;
    if len_byte & LEN_FLAG == 0 {
        return Err(Error::BadLength(len_byte));
    }
    let len = usize::from(len_byte & !LEN_FLAG);
    if len > MAX_PAYLOAD || buf.len() < len + 3 {
        return Err(Error::BadLength(len_byte));
    }
    let want = xor(REPLY_SEED, &buf[..len + 2]);
    let got = buf[len + 2];
    if want != got {
        return Err(Error::Checksum(want, got));
    }
    if len == 0 {
        return Err(Error::Null);
    }
    Ok(&buf[2..len + 2])
}

/// A VCP feature's value as the monitor reports it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Vcp {
    pub code: u8,
    /// 0: set parameter (continuous), 1: momentary.
    pub kind: u8,
    pub max: u16,
    pub current: u16,
}

/// Parses the payload of a Get VCP Feature reply to the request for `code`.
pub fn parse_vcp(payload: &[u8], code: u8) -> Result<Vcp, Error> {
    if payload.first() != Some(&GET_VCP_REPLY) {
        return Err(Error::Opcode(GET_VCP_REPLY, payload.first().copied().unwrap_or(0)));
    }
    if payload.len() < 8 {
        return Err(Error::Short(payload.len()));
    }
    if payload[2] != code {
        return Err(Error::Code(code, payload[2]));
    }
    if payload[1] != 0 {
        return Err(Error::Unsupported(code));
    }
    Ok(Vcp {
        code,
        kind: payload[3],
        max: u16::from_be_bytes([payload[4], payload[5]]),
        current: u16::from_be_bytes([payload[6], payload[7]]),
    })
}

/// Parses the payload of a capability fragment asked for at `offset` and
/// returns its data; empty data ends the string.
pub fn parse_caps(payload: &[u8], offset: u16) -> Result<&[u8], Error> {
    if payload.first() != Some(&CAPS_REPLY) {
        return Err(Error::Opcode(CAPS_REPLY, payload.first().copied().unwrap_or(0)));
    }
    if payload.len() < 3 {
        return Err(Error::Short(payload.len()));
    }
    let got = u16::from_be_bytes([payload[1], payload[2]]);
    if got != offset {
        return Err(Error::Offset(offset, got));
    }
    Ok(&payload[3..])
}

/// Names for common VCP codes (MCCS 2.2).
pub const NAMES: &[(&str, u8)] = &[
    ("brightness", 0x10),
    ("contrast", 0x12),
    ("input", 0x60),
    ("volume", 0x62),
    ("power", 0xd6),
    ("version", 0xdf),
];

/// Values of VCP 0xD6 (power mode).
pub const POWER: &[(&str, u16)] = &[("on", 1), ("standby", 2), ("suspend", 3), ("off", 4), ("hard-off", 5)];

/// A VCP code from a name, 0x-hex or decimal.
pub fn parse_code(s: &str) -> Option<u8> {
    let s = s.to_ascii_lowercase();
    if let Some(&(_, code)) = NAMES.iter().find(|(name, _)| *name == s) {
        return Some(code);
    }
    parse_number(&s).and_then(|n| u8::try_from(n).ok())
}

/// A value for `code`: a number, or a power mode name for 0xD6.
pub fn parse_value(code: u8, s: &str) -> Option<u16> {
    let s = s.to_ascii_lowercase();
    if code == 0xd6 {
        if let Some(&(_, v)) = POWER.iter().find(|(name, _)| *name == s) {
            return Some(v);
        }
    }
    parse_number(&s).and_then(|n| u16::try_from(n).ok())
}

fn parse_number(s: &str) -> Option<u32> {
    match s.strip_prefix("0x") {
        Some(hex) => u32::from_str_radix(hex, 16).ok(),
        None => s.parse().ok(),
    }
}

/// The name of a VCP code, if it has one here.
pub fn code_name(code: u8) -> Option<&'static str> {
    NAMES.iter().find(|(_, c)| *c == code).map(|(name, _)| *name)
}

/// The name of a power mode value.
pub fn power_name(value: u16) -> Option<&'static str> {
    POWER.iter().find(|(_, v)| *v == value).map(|(name, _)| *name)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A reply as a monitor would send it, with its checksum.
    fn monitor(payload: &[u8]) -> Vec<u8> {
        let mut msg = vec![DEST, LEN_FLAG | payload.len() as u8];
        msg.extend_from_slice(payload);
        msg.push(xor(REPLY_SEED, &msg));
        msg
    }

    #[test]
    fn get_vcp_brightness() {
        // The well-known bytes of "get brightness": 51 82 01 10 ac.
        assert_eq!(get_vcp(0x10), [0x51, 0x82, 0x01, 0x10, 0xac]);
    }

    #[test]
    fn set_vcp_brightness_30() {
        let msg = set_vcp(0x10, 30);
        assert_eq!(&msg[..6], &[0x51, 0x84, 0x03, 0x10, 0x00, 0x1e]);
        assert_eq!(msg[6], 0x6e ^ 0x51 ^ 0x84 ^ 0x03 ^ 0x10 ^ 0x00 ^ 0x1e);
    }

    #[test]
    fn set_vcp_power_standby() {
        let msg = set_vcp(0xd6, parse_value(0xd6, "standby").unwrap());
        assert_eq!(&msg[..6], &[0x51, 0x84, 0x03, 0xd6, 0x00, 0x02]);
    }

    #[test]
    fn caps_request_offsets() {
        assert_eq!(caps_request(0), [0x51, 0x83, 0xf3, 0x00, 0x00, 0x6e ^ 0x51 ^ 0x83 ^ 0xf3]);
        let msg = caps_request(0x0120);
        assert_eq!(&msg[2..5], &[0xf3, 0x01, 0x20]);
    }

    #[test]
    fn vcp_reply_parses() {
        // Brightness 70 of 100.
        let buf = monitor(&[0x02, 0x00, 0x10, 0x00, 0x00, 0x64, 0x00, 0x46]);
        assert_eq!(buf.len(), VCP_REPLY);
        let vcp = parse_vcp(reply(&buf).unwrap(), 0x10).unwrap();
        assert_eq!(vcp, Vcp { code: 0x10, kind: 0, max: 100, current: 70 });
    }

    #[test]
    fn vcp_reply_unsupported() {
        let buf = monitor(&[0x02, 0x01, 0x62, 0x00, 0x00, 0x00, 0x00, 0x00]);
        assert_eq!(parse_vcp(reply(&buf).unwrap(), 0x62), Err(Error::Unsupported(0x62)));
    }

    #[test]
    fn vcp_reply_wrong_code() {
        let buf = monitor(&[0x02, 0x00, 0x12, 0x00, 0x00, 0x64, 0x00, 0x32]);
        assert_eq!(parse_vcp(reply(&buf).unwrap(), 0x10), Err(Error::Code(0x10, 0x12)));
    }

    #[test]
    fn reply_checksum_mismatch() {
        let mut buf = monitor(&[0x02, 0x00, 0x10, 0x00, 0x00, 0x64, 0x00, 0x46]);
        buf[9] ^= 1;
        assert!(matches!(reply(&buf), Err(Error::Checksum(_, _))));
    }

    #[test]
    fn reply_with_trailing_bytes() {
        // A read longer than the reply (the tool reads the most a fragment
        // can be) still parses by the length byte.
        let mut buf = monitor(&[0x02, 0x00, 0x10, 0x00, 0x00, 0x64, 0x00, 0x46]);
        buf.extend_from_slice(&[0xff; 20]);
        assert!(reply(&buf).is_ok());
    }

    #[test]
    fn null_message() {
        // 6e 80 be: the null message.
        assert_eq!(reply(&[0x6e, 0x80, 0xbe]), Err(Error::Null));
    }

    #[test]
    fn no_ddcci() {
        assert_eq!(reply(&[0xff; 11]), Err(Error::NotDdcCi(0xff)));
    }

    #[test]
    fn bad_length() {
        assert_eq!(reply(&[0x6e, 0x08, 0, 0]), Err(Error::BadLength(0x08)));
        assert_eq!(reply(&[0x6e, 0x88, 0x02, 0x00]), Err(Error::BadLength(0x88)));
    }

    #[test]
    fn caps_fragments() {
        let first = monitor(&[0xe3, 0x00, 0x00, b'(', b'p', b'r', b'o', b't']);
        assert_eq!(parse_caps(reply(&first).unwrap(), 0).unwrap(), b"(prot");
        let last = monitor(&[0xe3, 0x00, 0x05]);
        assert_eq!(parse_caps(reply(&last).unwrap(), 5).unwrap(), b"");
        assert_eq!(parse_caps(reply(&last).unwrap(), 0), Err(Error::Offset(0, 5)));
    }

    #[test]
    fn caps_fragment_full_size() {
        let mut payload = vec![0xe3, 0x00, 0x20];
        payload.extend_from_slice(&[b'x'; 32]);
        let buf = monitor(&payload);
        assert_eq!(buf.len(), MAX_REPLY);
        assert_eq!(parse_caps(reply(&buf).unwrap(), 0x20).unwrap().len(), 32);
    }

    #[test]
    fn codes_and_values() {
        assert_eq!(parse_code("brightness"), Some(0x10));
        assert_eq!(parse_code("Input"), Some(0x60));
        assert_eq!(parse_code("0xD6"), Some(0xd6));
        assert_eq!(parse_code("98"), Some(0x62));
        assert_eq!(parse_code("256"), None);
        assert_eq!(parse_code("nope"), None);
        assert_eq!(parse_value(0xd6, "on"), Some(1));
        assert_eq!(parse_value(0x10, "on"), None);
        assert_eq!(parse_value(0x10, "0x1e"), Some(30));
        assert_eq!(code_name(0x62), Some("volume"));
        assert_eq!(power_name(4), Some("off"));
    }
}
