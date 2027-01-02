// SPDX-License-Identifier: GPL-2.0-only
//
// ddcd: /scheme/ddc without vc4d (redox-rpi#958). The `ddc` tool, the
// monitor app and the hot key service talk to the monitor over DDC/CI
// through /scheme/ddc (RFC 0008). vc4d serves it when it drives the
// display; next to the firmware framebuffer driver rpi-fbd, ddcd does,
// with the same code (ddcbus/): the same scheme, only address 0x37, root
// and the group display.
//
// One owner of the bus: when /scheme/ddc is already there (vc4d), ddcd
// ends at once. The firmware still owns HDMI under rpi-fbd and reads the
// EDID itself on a hot plug, on the same bus. So ddcd opens the bus only
// when a client first opens /scheme/ddc (on the BCM2711 that also takes it
// from the firmware's auto-i2c engine), waits while another transfer runs,
// and tries a failed transfer twice more after a pause.
//
// Environment: DDCD=off ends it at once, and so does DISPLAY_DRIVER=vc4d
// (redox-rpi#967, ddcbus/src/choice.rs).
//
// `ddcd --background` starts ddcd as a process of its own, with its output
// in the system log, and returns once /scheme/ddc is there: for the
// package's trigger, so `ddc` works right after `pkg install ddc`, without
// a reboot (redox-rpi#1741). pkg waits for the trigger's output, so the
// started ddcd must not keep this one's stdout and stderr.

use std::fs::OpenOptions;
use std::os::unix::process::CommandExt;
use std::process::{Command, ExitCode, Stdio};
use std::time::{Duration, Instant};

use fdt::Fdt;
use vc4_ddcbus::Bus;
use vc4_ddcbus::scheme::{self, Options};

/// Whether a live driver serves /scheme/ddc. The name stays in /scheme after
/// its ddcd ended (opens then fail with ENODEV), so ask the scheme: a path
/// below it is refused with EACCES before any bus access (ddcbus/scheme.rs).
fn ddc_alive() -> bool {
    match std::fs::File::open("/scheme/ddc/probe") {
        Ok(_) => true,
        Err(err) => !matches!(err.raw_os_error(), Some(2 | 19)) // ENOENT, ENODEV
    }
}

fn devicetree() -> Vec<u8> {
    std::fs::read("/scheme/kernel.dtb").unwrap_or_default()
}

/// The system log for a ddcd started with --background, else nothing.
fn log_output() -> Stdio {
    match OpenOptions::new().write(true).open("/scheme/log") {
        Ok(file) => Stdio::from(file),
        Err(_) => Stdio::null(),
    }
}

unsafe extern "C" {
    // relibc (and any libc): a new session, so no terminal and no process
    // group of the caller's.
    fn setsid() -> i32;
}

/// Starts ddcd again without --background, detached from this process's
/// output and session, and waits up to 5 s for its /scheme/ddc. Without its
/// own session it stays in the caller's process group, and ptyd's SIGHUP to
/// that group when the terminal (a devsh command, an SSH login) closes ends
/// it (pi-tests Test 1421).
fn background() -> ExitCode {
    let exe = std::env::current_exe().unwrap_or_else(|_| "/usr/bin/ddcd".into());
    let mut command = Command::new(&exe);
    command.stdin(Stdio::null()).stdout(log_output()).stderr(log_output());
    // SAFETY: setsid is async-signal-safe and touches no memory of ours.
    unsafe {
        command.pre_exec(|| {
            if setsid() < 0 {
                return Err(std::io::Error::last_os_error());
            }
            Ok(())
        });
    }
    let mut child = match command.spawn() {
        Ok(child) => child,
        Err(err) => {
            println!("ddcd: cannot start {}: {err}", exe.display());
            return ExitCode::FAILURE;
        }
    };
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(5) {
        if ddc_alive() {
            println!("ddcd: started, /scheme/ddc is there");
            return ExitCode::SUCCESS;
        }
        if let Ok(Some(status)) = child.try_wait() {
            println!("ddcd: ended without /scheme/ddc ({status}), see the system log");
            return ExitCode::FAILURE;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    println!("ddcd: runs, but no /scheme/ddc after 5 s");
    ExitCode::FAILURE
}

fn main() -> ExitCode {
    vc4_ddcbus::set_name("ddcd");
    // physmap of the DDC controller needs the memory scheme's root fd
    // (pi-tests Test 864: ddcd panicked at the first open without it).
    common::init();
    if std::env::var("DDCD").is_ok_and(|v| v == "off") {
        println!("ddcd: off (DDCD=off)");
        return ExitCode::SUCCESS;
    }
    if vc4_ddcbus::choice::display_driver() == vc4_ddcbus::choice::Driver::Vc4d {
        println!("ddcd: vc4d is the display driver (DISPLAY_DRIVER=vc4d), it serves /scheme/ddc");
        return ExitCode::SUCCESS;
    }
    if ddc_alive() {
        println!("ddcd: /scheme/ddc is there already (vc4d or ddcd), nothing to do");
        return ExitCode::SUCCESS;
    }
    if std::env::args().nth(1).is_some_and(|a| a == "--background") {
        return background();
    }
    let dtb = devicetree();
    let Ok(fdt) = Fdt::new(&dtb) else {
        println!("ddcd: no devicetree, so no DDC controller");
        return ExitCode::FAILURE;
    };
    // The BCM2711 (Pi 4, Pi 400) has its own HDMI I2C controller.
    let vc5 = fdt.find_compatible(&["brcm,bcm2711-hdmi0"]).is_some();
    println!(
        "ddcd: {}, the bus opens at the first use of /scheme/ddc",
        if vc5 { "BCM2711 HDMI0 I2C" } else { "BCM283x BSC2" }
    );
    let opener: scheme::Opener = Box::new(move || {
        let dtb = devicetree();
        let fdt = Fdt::new(&dtb).map_err(|err| format!("no devicetree: {err:?}"))?;
        Bus::open(Some(&fdt), vc5)
    });
    match scheme::serve_lazy(opener, Options::shared()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            println!("ddcd: {err}");
            ExitCode::FAILURE
        }
    }
}
