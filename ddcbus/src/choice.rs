// SPDX-License-Identifier: GPL-2.0-only
//
// The display driver chosen at boot (redox-rpi#967). Images ship rpi-fbd
// and vc4d; `DISPLAY_DRIVER=vc4d` in cmdline.txt picks vc4d, unset or
// `rpi-fb` picks rpi-fbd. rpi-fbd starts from the initfs, before /etc is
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
/// Room for the command line, in words: what fits next to the headers in
/// rpi-firmwared's 256-word message buffer.
const COMMAND_LINE_WORDS: usize = 240;

/// The firmware's command line (cmdline.txt), if rpi-firmwared answers.
fn firmware_command_line() -> Option<String> {
    let file = OpenOptions::new().read(true).write(true).open("/scheme/rpi-firmware/property").ok()?;
    let mut words = vec![0u32, 0, TAG_GET_COMMAND_LINE, (COMMAND_LINE_WORDS * 4) as u32, 0];
    let first = words.len();
    words.resize(first + COMMAND_LINE_WORDS, 0);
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
    let len = ((word(first - 1) & !TAG_RESPONSE) as usize).min(COMMAND_LINE_WORDS * 4);
    let text = &answer[first * 4..first * 4 + len];
    let end = text.iter().position(|&b| b == 0).unwrap_or(text.len());
    Some(String::from_utf8_lossy(&text[..end]).into_owned())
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

/// The driver chosen at boot. Unset, empty or unknown: rpi-fbd, with a log
/// line for an unknown value.
pub fn display_driver() -> Driver {
    match boot_key("DISPLAY_DRIVER").as_deref() {
        Some("vc4d") => Driver::Vc4d,
        None | Some("") | Some("rpi-fb") => Driver::RpiFb,
        Some(other) => {
            log!("DISPLAY_DRIVER={other} is unknown, rpi-fb");
            Driver::RpiFb
        }
    }
}
