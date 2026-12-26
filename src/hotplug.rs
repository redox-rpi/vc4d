// SPDX-License-Identifier: GPL-2.0-only
//
// redox-rpi#824 step 4: another monitor while vc4d runs (BCM2837).
//
// The Pi 3 family has no hot plug interrupt for vc4d: the HPD line sits on
// the firmware's GPIO expander. So vc4d reads the first EDID block over DDC
// every POLL. When it differs from the last one, vc4d reads the whole EDID
// (logged as at the start), lists the new monitor's modes in
// /scheme/displaymode and sets the mode the monitor prefers, or the largest
// one vc4d can set (vc4_mode::menu::hotplug_mode), without the trial of a
// mode someone asked for: the monitor names the mode itself.
//
// A monitor that stops answering for GONE_AFTER polls in a row counts as
// unplugged: the mode stays (hdmi_force_hotplug=1 keeps HDMI on), and the
// next monitor that answers, the same one again too, gets its mode. A
// failed read or a bad checksum alone changes nothing: the firmware also
// reads the EDID on a hot plug, and a transfer that meets its own fails.
//
// VC4D_HOTPLUG=off leaves the poll out.

use std::time::Duration;

use fdt::Fdt;
use vc4_ddcbus::Bus;

/// How often the EDID is read.
pub const POLL: Duration = Duration::from_secs(2);
/// Polls without an answer before the monitor counts as unplugged.
const GONE_AFTER: u32 = 2;

pub enum Event {
    /// No monitor answers any more.
    Gone,
    /// Another monitor (or the same one after it was gone), with its EDID.
    New(vc4_edid::Edid),
}

pub struct Watch {
    bus: Bus,
    /// The first block of the monitor that answered last; None: none.
    last: Option<[u8; vc4_edid::BLOCK]>,
    misses: u32,
}

impl Watch {
    /// The watch for the monitor vc4d found at the start (its EDID, if one
    /// answered); None when it is off or the bus cannot be opened.
    pub fn start(fdt: Option<&Fdt>) -> Option<Watch> {
        if std::env::var("VC4D_HOTPLUG").is_ok_and(|v| v == "off") {
            println!("vc4d: hotplug: off (VC4D_HOTPLUG=off)");
            return None;
        }
        let bus = match Bus::open(fdt, false) {
            Ok(bus) => bus,
            Err(err) => {
                println!("vc4d: hotplug: no DDC bus, no poll: {err}");
                return None;
            }
        };
        let mut watch = Watch { bus, last: None, misses: 0 };
        watch.last = watch.read();
        println!(
            "vc4d: hotplug: EDID read every {} s, {}",
            POLL.as_secs(),
            if watch.last.is_some() { "a monitor answers" } else { "no monitor answers" }
        );
        Some(watch)
    }

    /// The first block, if a monitor answers with a good checksum.
    fn read(&self) -> Option<[u8; vc4_edid::BLOCK]> {
        let mut block = [0u8; vc4_edid::BLOCK];
        let _bus = vc4_ddcbus::lock();
        self.bus.read_edid(0, &mut block).ok().filter(|_| vc4_edid::checksum(&block) == 0).map(|_| block)
    }

    /// One poll: what changed, if anything.
    pub fn poll(&mut self) -> Option<Event> {
        let Some(block) = self.read() else {
            self.misses += 1;
            if self.misses == GONE_AFTER && self.last.take().is_some() {
                println!("vc4d: hotplug: the monitor no longer answers: unplugged, the mode stays");
                return Some(Event::Gone);
            }
            return None;
        };
        self.misses = 0;
        if self.last == Some(block) {
            return None;
        }
        self.last = Some(block);
        println!("vc4d: hotplug: a monitor answers with another EDID");
        let edid = {
            let _bus = vc4_ddcbus::lock();
            vc4_ddcbus::log_edid(&self.bus)
        };
        match edid {
            Some(edid) => Some(Event::New(edid)),
            None => {
                // Read again at the next poll.
                self.last = None;
                None
            }
        }
    }
}
