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

use std::process::ExitCode;
use std::time::Duration;

use fdt::Fdt;
use vc4_ddcbus::Bus;
use vc4_ddcbus::scheme::{self, Options};

/// Tries after the first failed one, and the pause before each.
const RETRIES: u32 = 2;
const PAUSE: Duration = Duration::from_millis(30);

fn scheme_exists(name: &str) -> bool {
    std::fs::read_dir("/scheme")
        .map(|dir| dir.flatten().any(|entry| entry.file_name() == name))
        .unwrap_or(false)
}

fn devicetree() -> Vec<u8> {
    std::fs::read("/scheme/kernel.dtb").unwrap_or_default()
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
    if scheme_exists("ddc") {
        println!("ddcd: /scheme/ddc is there already (vc4d), nothing to do");
        return ExitCode::SUCCESS;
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
    match scheme::serve_lazy(opener, Options { retries: RETRIES, pause: PAUSE }) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            println!("ddcd: {err}");
            ExitCode::FAILURE
        }
    }
}
