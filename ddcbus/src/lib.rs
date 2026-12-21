// SPDX-License-Identifier: GPL-2.0-only
//
// The HDMI DDC bus of the Raspberry Pi and /scheme/ddc on it, shared by
// vc4d (which also drives the display) and ddcd (DDC/CI next to the
// firmware framebuffer driver rpi-fbd, redox-rpi#958):
//
// - bsc.rs: the BCM283x's BSC2 (Pi 3, 3B+, Zero 2 W), the Bus over both
//   controllers, and the EDID read that vc4d logs;
// - stb.rs: the BCM2711's HDMI I2C controller (Pi 4, Pi 400);
// - scheme.rs: /scheme/ddc, raw transfers to the DDC/CI address 0x37 for
//   the `ddc` tool and the monitor app (RFC 0008);
// - choice.rs: the display driver chosen at boot (DISPLAY_DRIVER).
//
// Log lines start with the name of the program (set_name), so the same
// code logs as "vc4d:" or "ddcd:".

use std::sync::{Mutex, MutexGuard, OnceLock};

use fdt::Fdt;

/// println! with the program name in front.
macro_rules! log {
    ($($arg:tt)*) => {
        println!("{}: {}", $crate::name(), format_args!($($arg)*))
    };
}
pub mod bsc;
pub mod choice;
pub mod scheme;
pub mod stb;

pub use bsc::{Bus, log_edid, open_bus};


static NAME: OnceLock<&'static str> = OnceLock::new();

/// Sets the program name the log lines start with (default "vc4d").
pub fn set_name(name: &'static str) {
    let _ = NAME.set(name);
}

pub(crate) fn name() -> &'static str {
    NAME.get().copied().unwrap_or("vc4d")
}

/// Physical address of a bus address under `/soc`, from its ranges.
pub fn soc_phys(fdt: &Fdt, bus_addr: usize) -> usize {
    fdt.find_node("/soc")
        .and_then(|soc| soc.ranges())
        .and_then(|mut ranges| {
            ranges.find(|r| r.child_bus_address <= bus_addr && bus_addr - r.child_bus_address < r.size)
        })
        .map(|r| r.parent_bus_address + (bus_addr - r.child_bus_address))
        .unwrap_or(bus_addr)
}

static BUS: Mutex<()> = Mutex::new(());

/// Held for one transfer (a DDC/CI message, an EDID read): vc4d also reads
/// the EDID after a mode change, while /scheme/ddc may be in use.
pub fn lock() -> MutexGuard<'static, ()> {
    BUS.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}
