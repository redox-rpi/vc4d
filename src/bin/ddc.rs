// SPDX-License-Identifier: GPL-2.0-only
//
// ddc: controls the monitor over DDC/CI (redox-rpi#913) through vc4d's
// /scheme/ddc. The messages come from the vc4-ddcci crate (ddcci/); this
// file only sends them, waits as the standard asks and retries.
//
//   ddc detect                 DDC/CI there? brightness and MCCS version
//   ddc get <code>             a VCP feature: current and maximum value
//   ddc set <code> <value>     sets a VCP feature
//   ddc caps                   the monitor's capability string
//
// <code> is a name (brightness, contrast, input, volume, power, version),
// 0x-hex or decimal. Power takes on, standby, suspend, off, hard-off or a
// number. The monitor must have DDC/CI switched on in its menu.

use std::fs::{File, OpenOptions};
use std::io::{Read, Write};
use std::process::ExitCode;
use std::thread::sleep;
use std::time::Duration;

use vc4_ddcci as ddcci;

const DEVICE: &str = "/scheme/ddc";
const TRIES: usize = 3;
/// A monitor answers the capability string in at most a few hundred
/// fragments; this ends a loop with a monitor that never sends the last.
const MAX_FRAGMENTS: usize = 256;

fn wait(ms: u64) {
    sleep(Duration::from_millis(ms));
}

struct Monitor {
    dev: File,
}

impl Monitor {
    fn open() -> Result<Monitor, String> {
        let dev = OpenOptions::new()
            .read(true)
            .write(true)
            .open(DEVICE)
            .map_err(|e| format!("{DEVICE}: {e} (vc4d running, with the EDID read on the Pi 4/400? root?)"))?;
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
    fn ask<T>(
        &mut self,
        msg: &[u8],
        ms: u64,
        len: usize,
        parse: impl Fn(&[u8]) -> Result<T, ddcci::Error>,
    ) -> Result<T, String> {
        let mut last = String::new();
        for _ in 0..TRIES {
            self.send(msg)?;
            wait(ms);
            let buf = self.receive(len)?;
            match ddcci::reply(&buf).and_then(&parse) {
                Ok(value) => return Ok(value),
                // A definite answer: no point in asking again.
                Err(err @ ddcci::Error::Unsupported(_)) => return Err(err.to_string()),
                Err(err) => last = err.to_string(),
            }
            wait(ddcci::WAIT_SET_MS);
        }
        Err(last)
    }

    fn get(&mut self, code: u8) -> Result<ddcci::Vcp, String> {
        self.ask(&ddcci::get_vcp(code), ddcci::WAIT_GET_MS, ddcci::VCP_REPLY, |p| ddcci::parse_vcp(p, code))
    }

    fn set(&mut self, code: u8, value: u16) -> Result<(), String> {
        self.send(&ddcci::set_vcp(code, value))?;
        wait(ddcci::WAIT_SET_MS);
        Ok(())
    }

    fn caps(&mut self) -> Result<String, String> {
        let mut caps = Vec::new();
        for _ in 0..MAX_FRAGMENTS {
            let offset = caps.len() as u16;
            let data = self.ask(&ddcci::caps_request(offset), ddcci::WAIT_CAPS_MS, ddcci::MAX_REPLY, |p| {
                ddcci::parse_caps(p, offset).map(<[u8]>::to_vec)
            })?;
            if data.is_empty() {
                // Some monitors end the string with a NUL.
                while caps.last() == Some(&0) {
                    caps.pop();
                }
                return Ok(String::from_utf8_lossy(&caps).into_owned());
            }
            caps.extend_from_slice(&data);
            wait(ddcci::WAIT_CAPS_MS);
        }
        Err(format!("no end after {MAX_FRAGMENTS} fragments"))
    }
}

fn describe(vcp: &ddcci::Vcp) -> String {
    let name = ddcci::code_name(vcp.code).map_or(String::new(), |n| format!(" ({n})"));
    let value = match (vcp.code, ddcci::power_name(vcp.current)) {
        (0xd6, Some(mode)) => format!("{} ({mode})", vcp.current),
        (0xdf, _) => format!("{}.{}", vcp.current >> 8, vcp.current & 0xff),
        _ => vcp.current.to_string(),
    };
    format!("VCP {:#04x}{name}: {value}, max {}", vcp.code, vcp.max)
}

fn usage() -> ExitCode {
    eprintln!("usage: ddc detect | get <code> | set <code> <value> | caps");
    eprintln!("codes: brightness contrast input volume power version, or 0x-hex / decimal");
    eprintln!("power values: on standby suspend off hard-off");
    ExitCode::from(2)
}

fn run(args: &[String]) -> Result<(), String> {
    let known = matches!(
        (args.first().map(String::as_str), args.len()),
        (Some("detect" | "caps"), 1) | (Some("get"), 2) | (Some("set"), 3)
    );
    if !known {
        return Err(String::new());
    }
    let mut mon = Monitor::open()?;
    match args {
        [cmd] if cmd == "detect" => {
            let brightness = mon.get(0x10).map_err(|e| format!("no DDC/CI: {e}"))?;
            println!("DDC/CI: yes");
            println!("{}", describe(&brightness));
            match mon.get(0xdf) {
                Ok(v) => println!("MCCS version {}.{}", v.current >> 8, v.current & 0xff),
                Err(e) => println!("MCCS version: {e}"),
            }
            Ok(())
        }
        [cmd, code] if cmd == "get" => {
            let code = ddcci::parse_code(code).ok_or(format!("unknown VCP code {code}"))?;
            println!("{}", describe(&mon.get(code)?));
            Ok(())
        }
        [cmd, code, value] if cmd == "set" => {
            let code = ddcci::parse_code(code).ok_or(format!("unknown VCP code {code}"))?;
            let value = ddcci::parse_value(code, value).ok_or(format!("bad value {value}"))?;
            mon.set(code, value)?;
            println!("VCP {code:#04x} set to {value}");
            Ok(())
        }
        [cmd] if cmd == "caps" => {
            println!("{}", mon.caps()?);
            Ok(())
        }
        _ => Err(String::new()),
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match run(&args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) if err.is_empty() => usage(),
        Err(err) => {
            eprintln!("ddc: {err}");
            ExitCode::FAILURE
        }
    }
}
