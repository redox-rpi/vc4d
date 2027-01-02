// SPDX-License-Identifier: GPL-2.0-only
//
// ddc: controls the monitor over DDC/CI (redox-rpi#913) through vc4d's
// /scheme/ddc. The messages, waits and retries are in the vc4-ddcci crate
// (ddcci/, Monitor in monitor.rs); this file is the command line.
//
//   ddc detect                 DDC/CI there? brightness and MCCS version
//   ddc get <code>             a VCP feature: current and maximum value
//   ddc set <code> <value>     sets a VCP feature; <value> may also be a
//                              step (+10, -10) or, for the input, the n-th
//                              input the monitor lists (#2 or pos:2)
//   ddc caps                   the monitor's capability string
//
// <code> is a name (brightness, contrast, input, volume, power, version),
// 0x-hex or decimal. Power takes on, standby, suspend, off, hard-off or a
// number. Steps and list positions (vc4_ddcci::value) work the same on
// any monitor, for hot keys (redox-rpi#936): `ddc set brightness +10`,
// `ddc set input #2` (the order of the monitor app's keys 1 to 9). In ion
// `#` starts a comment, so there it is `'#2'` or `pos:2`. The
// monitor must have DDC/CI switched on in its menu.

use std::process::ExitCode;

use vc4_ddcci as ddcci;
use vc4_ddcci::monitor::Monitor;
use vc4_ddcci::value::{self, Target};

fn describe(vcp: &ddcci::Vcp) -> String {
    let name = ddcci::code_name(vcp.code).map_or(String::new(), |n| format!(" ({n})"));
    let value = match (vcp.code, ddcci::power_name(vcp.current)) {
        (0xd6, Some(mode)) => format!("{} ({mode})", vcp.current),
        (0xdf, _) => format!("{}.{}", vcp.current >> 8, vcp.current & 0xff),
        _ => vcp.current.to_string(),
    };
    format!("VCP {:#04x}{name}: {value}, max {}", vcp.code, vcp.max)
}

/// Whether a live driver serves /scheme/ddc. The name stays in /scheme after
/// its ddcd ended (opens then fail with ENODEV), so ask the scheme: a path
/// below it is refused with EACCES before any bus access (ddcbus/scheme.rs).
fn ddc_alive() -> bool {
    match std::fs::File::open("/scheme/ddc/probe") {
        Ok(_) => true,
        Err(err) => !matches!(err.raw_os_error(), Some(2 | 19)) // ENOENT, ENODEV
    }
}

fn usage() -> ExitCode {
    eprintln!("usage: ddc detect | get <code> | set <code> <value> | caps");
    eprintln!("codes: brightness contrast input volume power version, or 0x-hex / decimal");
    eprintln!("power values: on standby suspend off hard-off");
    eprintln!("values may be steps (+10, -10); input #N or pos:N is the monitor's N-th input");
    eprintln!("(in ion, # starts a comment: write '#2' or pos:2)");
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
    if !ddc_alive() {
        return Err("/scheme/ddc is not there, so ddcd does not run (and vc4d is not the display \
                    driver). Start it as root with `ddcd --background`, or reboot: its service \
                    starts it at boot"
            .into());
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
            let target = value::parse(code, value).ok_or(format!("bad value {value}"))?;
            let value = match target {
                Target::Set(v) => v,
                Target::Step(_) => {
                    let now = mon.get(code)?;
                    value::resolve(target, now.current, now.max, &[])?
                }
                Target::Input(_) => {
                    let caps = mon.caps()?;
                    value::resolve(target, 0, 0, caps.inputs())?
                }
            };
            mon.set(code, value)?;
            println!("VCP {code:#04x} set to {value}");
            Ok(())
        }
        [cmd] if cmd == "caps" => {
            println!("{}", mon.caps_string()?);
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
