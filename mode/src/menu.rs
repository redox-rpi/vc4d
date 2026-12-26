// SPDX-License-Identifier: GPL-2.0-only
//
// The text protocol of vc4d's /scheme/displaymode (redox-rpi#824 step 3),
// shared by vc4d and the vc4mode tool, and the list of modes in it.
//
// Reading gives one line per fact:
//   mode 1920x1080@60 current settable
//   mode 1280x720@60 settable
//   mode 720x576@50
//   state idle | changing | confirm 12
//   last ok | failed <why>
// A write is one request: "set 1280x720@60", "confirm" or "back".

use vc4_edid::{Edid, Mode};

/// Seconds until a mode nobody confirmed is taken back.
pub const CONFIRM_SECS: u64 = 15;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    Set(Mode),
    /// Keep the mode that was just set.
    Confirm,
    /// Back to the mode before it, now.
    Back,
}

/// "1280x720" (60 Hz) or "1280x720@50".
pub fn parse_mode(text: &str) -> Option<Mode> {
    let (size, hz) = text.split_once('@').unwrap_or((text, "60"));
    let (width, height) = size.split_once('x')?;
    let number = |s: &str| s.parse::<u32>().ok().filter(|&n| n > 0 && n < 10_000);
    Some(Mode { width: number(width)?, height: number(height)?, hz: number(hz)?, interlaced: false })
}

impl Request {
    pub fn parse(text: &str) -> Option<Request> {
        let mut words = text.split_whitespace();
        let request = match (words.next()?, words.next()) {
            ("set", Some(mode)) => Request::Set(parse_mode(mode)?),
            ("confirm", None) => Request::Confirm,
            ("back", None) => Request::Back,
            _ => return None,
        };
        words.next().is_none().then_some(request)
    }
}

/// The modes the monitor names in its EDID, each once, largest first.
/// Interlaced ones are left out: vc4d drives none.
pub fn monitor_modes(edid: &Edid) -> Vec<Mode> {
    let cea = edid.cea.iter();
    let timings = edid.timings.iter().chain(cea.clone().flat_map(|c| &c.timings)).map(|t| Mode {
        width: t.hactive,
        height: t.vactive,
        hz: (t.refresh_mhz() + 500) / 1000,
        interlaced: t.interlaced,
    });
    let vics = cea.flat_map(|c| &c.vics).filter_map(|&(vic, _)| vc4_edid::vic_mode(vic));
    let named = edid.established.iter().chain(&edid.standard).copied();
    let mut modes: Vec<Mode> = timings.chain(vics).chain(named).filter(|m| !m.interlaced).collect();
    modes.sort_by_key(|m| std::cmp::Reverse((m.width * m.height, m.width, m.hz)));
    modes.dedup();
    modes
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum State {
    Idle,
    Changing,
    /// A new mode waits for its confirmation, for this many seconds.
    Confirm(u64),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Status {
    /// Mode, current, settable.
    pub modes: Vec<(Mode, bool, bool)>,
    pub state: State,
    /// How the last request ended.
    pub last: Result<(), String>,
}

impl Status {
    pub fn text(&self) -> String {
        let mut out = String::new();
        for (mode, current, settable) in &self.modes {
            out += &format!("mode {mode}");
            out += if *current { " current" } else { "" };
            out += if *settable { " settable\n" } else { "\n" };
        }
        out += &match self.state {
            State::Idle => "state idle\n".to_owned(),
            State::Changing => "state changing\n".to_owned(),
            State::Confirm(secs) => format!("state confirm {secs}\n"),
        };
        match &self.last {
            Ok(()) => out += "last ok\n",
            Err(why) => out += &format!("last failed {why}\n"),
        }
        out
    }

    pub fn parse(text: &str) -> Option<Status> {
        let mut status = Status { modes: Vec::new(), state: State::Idle, last: Ok(()) };
        let mut complete = false;
        for line in text.lines() {
            let words: Vec<&str> = line.split_whitespace().collect();
            match words[..] {
                ["mode", mode, ref flags @ ..] => {
                    status.modes.push((parse_mode(mode)?, flags.contains(&"current"), flags.contains(&"settable")));
                }
                ["state", "idle"] => status.state = State::Idle,
                ["state", "changing"] => status.state = State::Changing,
                ["state", "confirm", secs] => status.state = State::Confirm(secs.parse().ok()?),
                ["last", "ok"] => complete = true,
                ["last", "failed", ..] => {
                    status.last = Err(line["last failed".len()..].trim().to_owned());
                    complete = true;
                }
                _ => return None,
            }
        }
        complete.then_some(status)
    }

    pub fn current(&self) -> Option<Mode> {
        self.modes.iter().find(|m| m.1).map(|m| m.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn m(width: u32, height: u32, hz: u32) -> Mode {
        Mode { width, height, hz, interlaced: false }
    }

    #[test]
    fn requests() {
        assert_eq!(Request::parse("set 1280x720\n"), Some(Request::Set(m(1280, 720, 60))));
        assert_eq!(Request::parse("set 1280x720@50"), Some(Request::Set(m(1280, 720, 50))));
        assert_eq!(Request::parse("confirm"), Some(Request::Confirm));
        assert_eq!(Request::parse("back\n"), Some(Request::Back));
        for bad in ["", "set", "set 1280", "set 0x720", "set 1280x720 now", "confirm it", "set 99999x9", "set -1x5"] {
            assert_eq!(Request::parse(bad), None, "{bad}");
        }
    }

    #[test]
    fn status_survives_the_text() {
        for (state, last) in [
            (State::Idle, Ok(())),
            (State::Changing, Ok(())),
            (State::Confirm(12), Err("the encoder counts 3 frames/s".to_owned())),
        ] {
            let status = Status {
                modes: vec![(m(1920, 1080, 60), true, true), (m(1280, 720, 60), false, true), (m(720, 576, 50), false, false)],
                state,
                last,
            };
            assert_eq!(Status::parse(&status.text()), Some(status.clone()));
            assert_eq!(status.current(), Some(m(1920, 1080, 60)));
        }
        // A cut-off text is not a status.
        assert_eq!(Status::parse("mode 1920x1080@60 current\n"), None);
    }

    #[test]
    fn monitor_modes_once_each_without_interlaced() {
        // The NanoKVM's EDID (redox-rpi/pi-tests, report 1170).
        let mut data = vec![0u8; 256];
        let raw: &[(usize, &str)] = &[
            (0x00, "00ffffffffffff004e04013315000000"),
            (0x10, "1e2301038030 1b782a6925a35b50a327"),
            (0x20, "115054a54b00d1c08180010101010101"),
            (0x30, "010101010101023a801871382d40582c"),
            (0x40, "4500dc0c1100001e000000ff004e616e"),
            (0x50, "6f4b564d0a2020202020000000fc004e"),
            (0x60, "616e6f4b564d0a2020202020000000fd"),
            (0x70, "00384c1e5311000a20202020202001f5"),
            (0x80, "0203113046041f1413011065030c0010"),
            (0x90, "00023a801871382d40582c4500dc0c11"),
            (0xa0, "00001e011d007251d01e206e285500dc"),
            (0xb0, "0c1100001e0000000000000000000000"),
            (0xf0, "000000000000000000000000000000da"),
        ];
        for (at, hex) in raw {
            let hex: String = hex.split_whitespace().collect();
            for i in 0..16 {
                data[at + i] = u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).unwrap();
            }
        }
        let modes = monitor_modes(&Edid::parse(&data).unwrap());
        assert_eq!(modes[..2], [m(1920, 1080, 60), m(1920, 1080, 50)]);
        assert_eq!(modes.iter().filter(|&&x| x == m(1280, 720, 60)).count(), 1);
        assert!(modes.contains(&m(1280, 720, 50)));
        assert!(modes.iter().all(|m| !m.interlaced));
    }
}
