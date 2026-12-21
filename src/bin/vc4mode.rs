// SPDX-License-Identifier: GPL-2.0-only
//
// vc4mode: lists the monitor's modes and sets one (redox-rpi#824 step 3),
// through vc4d's /scheme/displaymode.
//
//   vc4mode                    the modes; * is the one on the screen
//   vc4mode 1280x720 [60]      sets it and asks; without "y" within 15 s
//                              vc4d goes back to the mode before
//                              (1280x720@60 works too, but Redox's shell
//                              ion takes the @ for a variable: quote it)
//   vc4mode confirm            keeps a mode that waits for the answer
//   vc4mode back               back at once
//
// The time runs in vc4d: closing this tool also brings the old mode back.
// The mode is not saved; the next boot starts with the firmware's.

use std::io::Write;
use std::process::ExitCode;
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use vc4_mode::menu::{parse_mode, State, Status};

const SCHEME: &str = "/scheme/displaymode";

fn status() -> Result<Status, String> {
    let text = std::fs::read_to_string(SCHEME).map_err(|e| match e.raw_os_error() {
        Some(syscall::EACCES) => format!("{SCHEME}: only root and the group display may use it"),
        _ => format!("{SCHEME}: {e} (vc4d must be the display driver)"),
    })?;
    Status::parse(&text).ok_or_else(|| format!("{SCHEME}: cannot read the answer"))
}

fn request(text: &str) -> Result<(), String> {
    let mut file = std::fs::OpenOptions::new().write(true).open(SCHEME).map_err(|e| format!("{SCHEME}: {e}"))?;
    file.write(text.as_bytes()).map(|_| ()).map_err(|e| match e.raw_os_error() {
        Some(syscall::EBUSY) => "another change is running or waits for its answer".into(),
        Some(syscall::EINVAL) => "vc4d does not take this now".into(),
        _ => e.to_string(),
    })
}

/// Waits until the change is over; its result.
fn settled() -> Result<Status, String> {
    let start = Instant::now();
    loop {
        let now = status()?;
        if now.state != State::Changing {
            return match &now.last {
                Ok(()) => Ok(now),
                Err(why) => Err(format!("the mode failed its checks, the one before is back: {why}")),
            };
        }
        if start.elapsed() > Duration::from_secs(20) {
            return Err("vc4d does not finish the change".into());
        }
        thread::sleep(Duration::from_millis(200));
    }
}

fn list(status: &Status) {
    for (mode, current, _) in status.modes.iter().filter(|m| m.2 || m.1) {
        println!("{} {}x{} {}", if *current { "*" } else { " " }, mode.width, mode.height, mode.hz);
    }
    let others: Vec<String> = status.modes.iter().filter(|m| !m.2 && !m.1).map(|m| m.0.to_string()).collect();
    if !others.is_empty() {
        println!("The monitor also has these, vc4d cannot set them yet:\n  {}", others.join(" "));
    }
    if let State::Confirm(secs) = status.state {
        println!("Not confirmed yet, back in {secs} s: vc4mode confirm, or vc4mode back");
    }
}

fn set(text: &str) -> Result<(), String> {
    let mode = parse_mode(text).ok_or_else(|| format!("\"{text}\" is no mode, write it as 1280x720 or 1280x720 60"))?;
    let before = status()?;
    if before.current() == Some(mode) {
        println!("{mode} is on already");
        return Ok(());
    }
    if !before.modes.iter().any(|m| m.0 == mode && m.2) {
        return Err(format!("{mode} cannot be set here; vc4mode lists what can"));
    }
    request(&format!("set {mode}"))?;
    let State::Confirm(secs) = settled()?.state else {
        return Err("vc4d is back in the mode before".into());
    };
    print!("{mode} is on. Keep it? Type y and Enter within {secs} s: ");
    let _ = std::io::stdout().flush();
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || {
        let mut line = String::new();
        let _ = std::io::stdin().read_line(&mut line);
        let _ = tx.send(line);
    });
    let start = Instant::now();
    loop {
        match rx.recv_timeout(Duration::from_millis(500)) {
            Ok(line) if matches!(line.trim(), "y" | "Y" | "yes") => {
                // vc4d may have gone back in the same moment.
                request("confirm").map_err(|_| "too late, vc4d is back in the mode before".to_owned())?;
                println!("{mode} stays until the next boot");
                return Ok(());
            }
            Ok(_) => {
                let _ = request("back");
                break;
            }
            Err(_) => {}
        }
        // Confirmed or taken back elsewhere, or the time is over.
        let now = status()?;
        if !matches!(now.state, State::Confirm(_)) || start.elapsed() > Duration::from_secs(30) {
            println!();
            break;
        }
    }
    let now = settled()?;
    match now.current() {
        Some(current) => println!("{current} is on"),
        None => println!("unknown mode"),
    }
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let words: Vec<&str> = args.iter().map(String::as_str).collect();
    let result = match words[..] {
        [] => status().map(|s| list(&s)),
        ["confirm"] => request("confirm"),
        ["back"] => request("back").and_then(|()| settled().map(|s| list(&s))),
        ["-h" | "--help"] => {
            println!("usage: vc4mode [<width>x<height> [<hz>] | confirm | back]");
            Ok(())
        }
        [mode] => set(mode),
        [size, hz] if !size.contains('@') => set(&format!("{size}@{hz}")),
        _ => Err("usage: vc4mode [<width>x<height> [<hz>] | confirm | back]".into()),
    };
    // Leaves without waiting for the thread that may still read stdin.
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(why) => {
            eprintln!("vc4mode: {why}");
            ExitCode::FAILURE
        }
    }
}
