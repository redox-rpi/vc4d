// SPDX-License-Identifier: GPL-2.0-only
//
// The display driver chosen at boot (redox-rpi#967). Images ship rpi-fbd
// and vc4d; `DISPLAY_DRIVER=vc4d` in cmdline.txt picks vc4d, `rpi-fb`
// picks rpi-fbd. Unset, the board decides: vc4d on the BCM2711 (Pi 4 and
// 400) when the firmware read an EDID at boot, rpi-fbd otherwise. rpi-fbd starts from the initfs, before /etc is
// there, so the choice is a boot key like rpi-fbd's RPI_FB: the
// environment first, else the firmware's command line, which this asks
// for through rpi-firmwared's property file (as rpi-fbd does).
//
// vc4d starts only when it is chosen (and the image says it must be
// chosen, VC4D_OPT_IN=1); ddcd ends when vc4d is chosen, since vc4d then
// owns the DDC bus.

use std::fs::OpenOptions;
use std::os::unix::fs::FileExt;

const RESPONSE_OK: u32 = 0x8000_0000;
const TAG_RESPONSE: u32 = 1 << 31;
const TAG_GET_COMMAND_LINE: u32 = 0x0005_0001;
const TAG_GET_BOARD_REVISION: u32 = 0x0001_0002;
const TAG_GET_EDID_BLOCK: u32 = 0x0003_0020;
/// Room for the command line, in words: what fits next to the headers in
/// rpi-firmwared's 256-word message buffer.
const COMMAND_LINE_WORDS: usize = 240;

/// One firmware property tag through rpi-firmwared's property file: the
/// tag's answer bytes, if rpi-firmwared and the firmware answer.
fn property(tag: u32, answer_words: usize) -> Option<Vec<u8>> {
    let file = OpenOptions::new().read(true).write(true).open("/scheme/rpi-firmware/property").ok()?;
    let mut words = vec![0u32, 0, tag, (answer_words * 4) as u32, 0];
    let first = words.len();
    words.resize(first + answer_words, 0);
    words.push(0); // end tag
    words[0] = (words.len() * 4) as u32;
    let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    file.write_at(&bytes, 0).ok()?;
    let mut answer = vec![0u8; bytes.len()];
    if file.read_at(&mut answer, 0).ok()? != answer.len() {
        return None;
    }
    let word = |i: usize| u32::from_le_bytes(answer[i * 4..i * 4 + 4].try_into().unwrap());
    if word(1) != RESPONSE_OK || word(first - 1) & TAG_RESPONSE == 0 {
        return None;
    }
    let len = ((word(first - 1) & !TAG_RESPONSE) as usize).min(answer_words * 4);
    Some(answer[first * 4..first * 4 + len].to_vec())
}

/// The firmware's command line (cmdline.txt), if rpi-firmwared answers.
fn firmware_command_line() -> Option<String> {
    let text = property(TAG_GET_COMMAND_LINE, COMMAND_LINE_WORDS)?;
    let end = text.iter().position(|&b| b == 0).unwrap_or(text.len());
    Some(String::from_utf8_lossy(&text[..end]).into_owned())
}

/// The board revision code from the firmware (new-style codes: the
/// processor in bits 12-15).
fn board_revision() -> Option<u32> {
    let bytes = property(TAG_GET_BOARD_REVISION, 1)?;
    Some(u32::from_le_bytes(bytes.get(..4)?.try_into().ok()?))
}

/// True if the firmware reads EDID block 0 (a monitor was there at boot;
/// the firmware then enabled the HDMI channel that vc4d takes over).
fn monitor_at_boot() -> bool {
    // Answer: block number, status (0: read), 128 bytes of EDID.
    property(TAG_GET_EDID_BLOCK, 2 + 32).is_some_and(|b| {
        b.get(4..8) == Some(&[0, 0, 0, 0][..]) && b.get(8..136).is_some_and(valid_edid)
    })
}

/// EDID block 0 with its header and checksum, as rpi-fbd checks it, so that
/// both drivers agree on "a monitor at boot".
pub fn valid_edid(block: &[u8]) -> bool {
    block.len() >= 128
        && block[..8] == [0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00]
        && block[..128].iter().fold(0u8, |sum, b| sum.wrapping_add(*b)) == 0
}

/// True on a BCM2711 (Pi 4, Pi 400, CM4): a new-style revision code
/// (bit 23) with processor 3.
pub fn is_bcm2711(revision: u32) -> bool {
    revision & (1 << 23) != 0 && (revision >> 12) & 0xf == 3
}

/// A boot key: the environment, else the firmware's command line.
pub fn boot_key(name: &str) -> Option<String> {
    if let Ok(value) = std::env::var(name) {
        return Some(value);
    }
    firmware_command_line()?
        .split_whitespace()
        .find_map(|arg| arg.strip_prefix(name)?.strip_prefix('='))
        .map(str::to_owned)
}

/// The two display drivers.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Driver {
    RpiFb,
    Vc4d,
}

/// The driver for a boot key, a board revision and whether the firmware
/// read an EDID at boot. Unset or empty: vc4d on the BCM2711 with a monitor
/// at boot (redox-rpi#667: vc4d is the Pi 4/400's display driver; it keeps
/// the display the firmware enabled, so it needs one), rpi-fbd elsewhere:
/// on the BCM283x, with no monitor at boot (rpi-fbd draws the console
/// anyway and follows a monitor plugged in later), and when the revision is
/// unknown. `rpi-fb` and `vc4d`
/// choose that driver; anything else is unknown and means rpi-fbd. The
/// second value is the reason, for the log. rpi-fbd decides the same way
/// (redox-rpi experiment rpi-fb, base 0079).
pub fn choose(key: Option<&str>, revision: Option<u32>, monitor: bool) -> (Driver, &'static str) {
    match key {
        Some("vc4d") => (Driver::Vc4d, "DISPLAY_DRIVER=vc4d"),
        Some("rpi-fb") => (Driver::RpiFb, "DISPLAY_DRIVER=rpi-fb"),
        None | Some("") if revision.is_some_and(is_bcm2711) && monitor => {
            (Driver::Vc4d, "the default on the BCM2711 with a monitor at boot")
        }
        None | Some("") if revision.is_some_and(is_bcm2711) => {
            (Driver::RpiFb, "no monitor at boot (no EDID), rpi-fb follows a later one")
        }
        None | Some("") => (Driver::RpiFb, "the default on this board"),
        Some(_) => (Driver::RpiFb, "DISPLAY_DRIVER is unknown"),
    }
}

/// The driver chosen at boot, logged when the key is unknown.
pub fn display_driver() -> Driver {
    let key = boot_key("DISPLAY_DRIVER");
    let (revision, monitor) = match key.as_deref() {
        None | Some("") => {
            let revision = board_revision();
            (revision, revision.is_some_and(is_bcm2711) && monitor_at_boot())
        }
        _ => (None, false),
    };
    let (driver, why) = choose(key.as_deref(), revision, monitor);
    if let Some(other) = key.as_deref().filter(|k| !matches!(*k, "" | "vc4d" | "rpi-fb")) {
        log!("DISPLAY_DRIVER={other} is unknown, rpi-fb");
    } else {
        log!("display driver {driver:?}: {why}");
    }
    driver
}

#[cfg(test)]
mod tests {
    use super::*;

    const PI400: u32 = 0xc03130;
    const PI4B: u32 = 0xd03114;
    const PI3BP: u32 = 0xa020d3;
    const ZERO2W: u32 = 0x902120;

    #[test]
    fn default_follows_the_board() {
        assert!(is_bcm2711(PI400) && is_bcm2711(PI4B));
        assert!(!is_bcm2711(PI3BP) && !is_bcm2711(ZERO2W));
        assert!(!is_bcm2711(0x0013)); // old-style code (Pi 1 B+)
        assert_eq!(choose(None, Some(PI400), true).0, Driver::Vc4d);
        assert_eq!(choose(Some(""), Some(PI4B), true).0, Driver::Vc4d);
        assert_eq!(choose(None, Some(PI3BP), true).0, Driver::RpiFb);
        assert_eq!(choose(None, Some(ZERO2W), true).0, Driver::RpiFb);
        assert_eq!(choose(None, None, false).0, Driver::RpiFb);
    }

    #[test]
    fn no_monitor_keeps_rpi_fb() {
        assert_eq!(choose(None, Some(PI400), false).0, Driver::RpiFb);
        assert_eq!(choose(Some(""), Some(PI4B), false).0, Driver::RpiFb);
    }

    #[test]
    fn edid_check() {
        let mut block = [0u8; 128];
        block[..8].copy_from_slice(&[0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00]);
        let sum = block.iter().fold(0u8, |s, b| s.wrapping_add(*b));
        block[127] = 0u8.wrapping_sub(sum);
        assert!(valid_edid(&block));
        block[20] ^= 1;
        assert!(!valid_edid(&block));
        assert!(!valid_edid(&[0u8; 128]));
    }

    #[test]
    fn the_key_wins() {
        assert_eq!(choose(Some("rpi-fb"), Some(PI400), true).0, Driver::RpiFb);
        assert_eq!(choose(Some("vc4d"), Some(PI3BP), false).0, Driver::Vc4d);
        assert_eq!(choose(Some("vesa"), Some(PI400), true).0, Driver::RpiFb);
    }
}
