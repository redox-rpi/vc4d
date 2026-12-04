// SPDX-License-Identifier: GPL-2.0-only
//
// A monitor behind vc4d's /scheme/ddc: sends the messages of this crate,
// waits as the standard asks and tries a bad or null reply again. Shared
// by the `ddc` tool and the `monitor` app.

use std::fs::{File, OpenOptions};
use std::io::{Read, Write};
use std::thread::sleep;
use std::time::Duration;

use crate::caps::{self, Caps};
use crate::{Error, Vcp};

pub const DEVICE: &str = "/scheme/ddc";
const TRIES: usize = 3;
/// Ends a capability loop with a monitor that never sends the last fragment.
const MAX_FRAGMENTS: usize = 256;

fn wait(ms: u64) {
    sleep(Duration::from_millis(ms));
}

pub struct Monitor {
    dev: File,
}

impl Monitor {
    pub fn open() -> Result<Monitor, String> {
        let dev = OpenOptions::new().read(true).write(true).open(DEVICE).map_err(|e| {
            format!("{DEVICE}: {e} (vc4d running, with the EDID read on the Pi 4/400? root or group display?)")
        })?;
        Ok(Monitor { dev })
    }

    fn send(&mut self, msg: &[u8]) -> Result<(), String> {
        self.dev.write_all(msg).map_err(|e| format!("write: {e} (no monitor, or no DDC/CI)"))
    }

    fn receive(&mut self, len: usize) -> Result<Vec<u8>, String> {
        let mut buf = vec![0u8; len];
        self.dev.read_exact(&mut buf).map_err(|e| format!("read: {e}"))?;
        Ok(buf)
    }

    /// Sends `msg`, waits `ms`, reads `len` bytes and hands the payload to
    /// `parse`; a bad or null reply is tried again.
    fn ask<T>(&mut self, msg: &[u8], ms: u64, len: usize, parse: impl Fn(&[u8]) -> Result<T, Error>) -> Result<T, String> {
        let mut last = String::new();
        for _ in 0..TRIES {
            self.send(msg)?;
            wait(ms);
            let buf = self.receive(len)?;
            match crate::reply(&buf).and_then(&parse) {
                Ok(value) => return Ok(value),
                // A definite answer: no point in asking again.
                Err(err @ Error::Unsupported(_)) => return Err(err.to_string()),
                Err(err) => last = err.to_string(),
            }
            wait(crate::WAIT_SET_MS);
        }
        Err(last)
    }

    pub fn get(&mut self, code: u8) -> Result<Vcp, String> {
        self.ask(&crate::get_vcp(code), crate::WAIT_GET_MS, crate::VCP_REPLY, |p| crate::parse_vcp(p, code))
    }

    pub fn set(&mut self, code: u8, value: u16) -> Result<(), String> {
        self.send(&crate::set_vcp(code, value))?;
        wait(crate::WAIT_SET_MS);
        Ok(())
    }

    /// The raw capability string.
    pub fn caps_string(&mut self) -> Result<String, String> {
        let mut caps = Vec::new();
        for _ in 0..MAX_FRAGMENTS {
            let offset = caps.len() as u16;
            let data = self.ask(&crate::caps_request(offset), crate::WAIT_CAPS_MS, crate::MAX_REPLY, |p| {
                crate::parse_caps(p, offset).map(<[u8]>::to_vec)
            })?;
            if data.is_empty() {
                // Some monitors end the string with a NUL.
                while caps.last() == Some(&0) {
                    caps.pop();
                }
                return Ok(String::from_utf8_lossy(&caps).into_owned());
            }
            caps.extend_from_slice(&data);
            wait(crate::WAIT_CAPS_MS);
        }
        Err(format!("no end after {MAX_FRAGMENTS} fragments"))
    }

    /// The parsed capability string.
    pub fn caps(&mut self) -> Result<Caps, String> {
        self.caps_string().map(|s| caps::parse(&s))
    }
}
