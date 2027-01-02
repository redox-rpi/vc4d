// SPDX-License-Identifier: GPL-2.0-only
//
// vc4d: display driver for the VideoCore IV (Raspberry Pi 3, Zero 2 W),
// stage 1 of redox-rpi#188: HVS planes.
//
// The firmware still sets up HDMI, the pixel valve and the mode at
// power-on, and leaves one HVS channel running with its own display list
// (its framebuffer). vc4d takes that channel over: it writes its own
// display list with a primary plane that scans out the client's dumb
// buffer directly, and a 64x64 cursor plane, so moving the pointer only
// changes one word of the list. It registers as a display like rpi-fbd, so
// fbcond and Orbital use it unchanged.
//
// Translated from Linux v6.12 drivers/gpu/drm/vc4/ (see hvs.rs and
// adapter.rs for the files). soc_phys() and ram_bus_offset() come from
// redox-rpi's rpi-fbd (MIT).
//
// Environment: VC4D=off leaves the display to vesad or rpi-fbd. With
// VC4D_OPT_IN=1 (images with both drivers, redox-rpi#967) vc4d runs only
// when DISPLAY_DRIVER=vc4d is set at boot (ddcbus/src/choice.rs).
// VC4D_FAKE=WIDTHxHEIGHT runs against an HVS in memory (QEMU has none):
// everything but the picture. VC4D_LOG=1 logs every new display list (the
// first ones are always logged). VC4D_CHECK=off skips the check without a
// screen (check.rs) that runs before the handover and watches after it.
// VC4D_EDID=off skips reading the monitor's EDID over DDC (ddcbus/), which
// runs first, also without an HVS (QEMU with an i2c-ddc device).
// VC4D_DDCCI=off leaves out /scheme/ddc, DDC/CI transfers to the monitor
// at I2C address 0x37 for the `ddc` tool (ddcbus/, redox-rpi#913); on the
// BCM2711 without the EDID read it opens the bus at the first use
// (redox-rpi#1648).
// VC4D_MODE=write lets vc4d program pixel valve 2 and the HDMI timing
// itself when its values equal the firmware's (mode.rs, stages 3a and 3b);
// without it vc4d only compares. On the Pi 4 and 400 the EDID read is
// opt-in (VC4D_EDID=on or /etc/vc4d-edid-on; HDMI0's own I2C controller,
// ddcbus/src/stb.rs); vc4d then compares pixel valve 2 and the HDMI0 timing for
// the preferred mode with the firmware's, and with VC4D_MODE=write or
// /etc/vc4d-mode-write writes them itself when they match (redox-rpi#671).
// VC4D_MODE=720p (or /etc/vc4d-mode-720p) switches to 1280x720 and back
// (BCM2711: mode720.rs, redox-rpi#671 step 4; BCM2837: mode720_bcm2837.rs,
// redox-rpi#824 step 2).
// VC4D_FLIP=off scans the client's buffer
// out directly, as before (adapter.rs, Flip): without it the primary
// plane is double buffered. VC4D_FLIP=gpu (or /etc/vc4d-gpu-direct) is for
// clients that render into the display buffers with the GPU (Orbital with
// GL, redox-rpi#1113): flip off, so every dumb buffer is contiguous and
// scanned out directly, and no shadow buffers, so the GPU draws into the
// buffer that is shown. Without it the copy path stays, as for boards or
// images without a GPU driver.

use std::env;
use std::thread;
use std::os::unix::fs::OpenOptionsExt;
use std::os::unix::io::AsRawFd;
use std::time::Duration;

use driver_graphics::GraphicsScheme;
use event::{user_data, EventQueue};
use fdt::Fdt;

use crate::adapter::Vc4Adapter;
use crate::hvs::{Gen, Hvs, CHANNELS, HVS_BUS_ADDR};

mod adapter;
mod check;
mod firmware;
mod irqprobe;
mod vblank;
mod mode;
mod mode720;
mod mode720_bcm2837;
mod displaymode;
mod hotplug;
use vc4_hvs as hvs;
mod shot;
mod trace;

/// Bus address minus physical address of RAM when the devicetree has no
/// dma-ranges: the BCM283x's uncached alias.
const RAM_BUS_OFFSET: usize = 0xc000_0000;

/// How often a frame waiting for the HVS is looked at (a quarter frame).
const FLUSH_TICK: Duration = Duration::from_millis(4);
/// With the vertical blank interrupt, the timer only catches a frame the
/// interrupt missed.
const FLUSH_FALLBACK: Duration = Duration::from_millis(20);

/// Arms the timer `after` from now; false if the clock cannot be read.
fn arm(time: &mut std::fs::File, after: Duration) -> bool {
    use std::io::{Read, Write};
    let mut now = syscall::TimeSpec::default();
    if time.read(&mut now).is_err() {
        return false;
    }
    let nanos = now.tv_nsec as i64 + after.as_nanos() as i64;
    now.tv_sec += nanos / 1_000_000_000;
    now.tv_nsec = (nanos % 1_000_000_000) as i32;
    time.write(&now).is_ok()
}

fn main() {
    common::init();
    daemon::Daemon::new(daemon);
}

/// Ends the daemon without a display; the console stays where it is.
fn give_up(daemon: daemon::Daemon, why: &str) -> ! {
    println!("vc4d: {why}, display left as it is");
    daemon.ready();
    std::process::exit(0);
}

fn daemon(daemon: daemon::Daemon) -> ! {
    if env::var("VC4D").is_ok_and(|v| v == "off") {
        give_up(daemon, "off (VC4D=off)");
    }
    // Images with both rpi-fbd and vc4d (redox-rpi#967) start vc4d with
    // VC4D_OPT_IN=1: it then runs only when it is the chosen driver
    // (DISPLAY_DRIVER=vc4d in cmdline.txt, or unset on the BCM2711 with a
    // monitor at boot), and
    // rpi-fbd has stayed off.
    if env::var("VC4D_OPT_IN").is_ok_and(|v| v == "1")
        && vc4_ddcbus::choice::display_driver() != vc4_ddcbus::choice::Driver::Vc4d
    {
        give_up(daemon, "not chosen (DISPLAY_DRIVER, or rpi-fb by default on this board)");
    }

    let dtb = std::fs::read("/scheme/kernel.dtb").unwrap_or_default();
    let fdt = Fdt::new(&dtb).ok();
    let generation = fdt.as_ref().map_or(Gen::Vc4, hvs_generation);
    // On the BCM2711 the EDID read is opt-in (VC4D_EDID=on, redox-rpi#671
    // step 1): it takes the DDC bus from the firmware's auto-i2c engine.
    let vc5 = generation == Gen::Vc5;
    let edid_on =
        env::var("VC4D_EDID").is_ok_and(|v| v == "on") || std::path::Path::new("/etc/vc4d-edid-on").exists();
    if vc5 {
        println!(
            "vc4d: BCM2711, HVS5: the firmware's mode, no mode registers{}",
            if edid_on { "" } else { ", no EDID (VC4D_EDID=on or /etc/vc4d-edid-on reads it)" }
        );
    }
    let bus = if env::var("VC4D_EDID").is_ok_and(|v| v == "off") || (vc5 && !edid_on) {
        None
    } else {
        vc4_ddcbus::open_bus(fdt.as_ref(), vc5)
    };
    let edid = bus.as_ref().and_then(vc4_ddcbus::log_edid);
    let ddc_on = bus.is_some();
    // After the EDID read the bus belongs to /scheme/ddc (DDC/CI). On the
    // BCM2711 without the EDID read the scheme is still there, but opens
    // the bus only at its first use, so `ddc` works without a flag
    // (redox-rpi#1648).
    let ddcci_off = env::var("VC4D_DDCCI").is_ok_and(|v| v == "off");
    if ddcci_off {
        println!("vc4d: ddc: off (VC4D_DDCCI=off)");
    } else if let Some(bus) = bus {
        vc4_ddcbus::scheme::start(bus);
    } else if vc5 && !edid_on && !env::var("VC4D_EDID").is_ok_and(|v| v == "off") {
        vc4_ddcbus::scheme::start_lazy(true);
    }
    let bus_addr = fdt
        .as_ref()
        .and_then(|fdt| fdt.find_compatible(&["brcm,bcm2711-hvs", "brcm,bcm2835-hvs"]))
        .and_then(|node| node.reg())
        .and_then(|mut reg| reg.next())
        .map(|reg| reg.starting_address as usize)
        .unwrap_or(HVS_BUS_ADDR);
    let phys = fdt.as_ref().map_or(bus_addr, |fdt| soc_phys(fdt, bus_addr));
    let ram_bus_offset = fdt.as_ref().map_or(RAM_BUS_OFFSET, ram_bus_offset);

    let fake = env::var("VC4D_FAKE").ok().and_then(|v| parse_size(&v));
    let hvs = match fake {
        Some((width, height)) => {
            println!("vc4d: VC4D_FAKE: an HVS in memory at {width}x{height}, nothing on the screen");
            Hvs::fake(width, height, generation)
        }
        None => {
            let regs = match unsafe {
                common::physmap(phys, generation.size(), common::Prot::RW, common::MemoryType::DeviceMemory)
            } {
                Ok(regs) => regs as *mut u32,
                Err(err) => give_up(daemon, &format!("failed to map the HVS at {phys:#x}: {err:?}")),
            };
            unsafe { Hvs::new(regs, generation) }
        }
    };
    println!(
        "vc4d: HVS at {phys:#x}, id {:#010x}, {}",
        hvs.id(),
        if hvs.enabled() { "enabled" } else { "disabled" }
    );
    if !hvs.enabled() {
        give_up(daemon, "the firmware left the HVS off (or this is QEMU, which has none)");
    }
    // The firmware's display runs: compare its pixel valve 2 with what
    // vc4d would write for the EDID's preferred mode (read only).
    // The mode registers below are the BCM283x's.
    let mut same_bcm2837 = None;
    if let (Some(edid), None, false) = (&edid, fake, vc5) {
        let same = mode::compare(fdt.as_ref(), edid);
        if env::var("VC4D_MODE").is_ok_and(|v| v == "write") {
            match &same {
                Some(same) => {
                    mode::write_mode(fdt.as_ref(), same);
                }
                None => println!("vc4d: mode: write: skipped, pixel valve 2 differs from the firmware's"),
            }
        }
        same_bcm2837 = same;
    }

    // The firmware's channels and lists, for the log: what the Pi tests
    // compare against.
    let mut found = None;
    println!("vc4d: {}", hvs.describe_global());
    for index in 0..CHANNELS {
        println!("vc4d: channel {index}: {}", hvs.describe(index));
        if let Some(channel) = hvs.channel(index) {
            let list = hvs.read_list(hvs.list_start(index), 32);
            println!("vc4d: channel {index}: {}x{}, list {list:08x?}", channel.width, channel.height);
            found.get_or_insert(channel);
        }
    }
    let Some(mut channel) = found else {
        give_up(daemon, "no HVS channel enabled");
    };
    // A channel the firmware set up but does not scan out would show
    // nothing; its frame count moves only when it runs.
    let before = hvs.frame_count(channel.index);
    thread::sleep(Duration::from_millis(50));
    if fake.is_none() && hvs.frame_count(channel.index) == before {
        give_up(daemon, &format!("channel {} does not run", channel.index));
    }
    // redox-rpi#824 step 2: 1280x720 on the BCM2837, then back unless kept.
    let mut switch = None;
    if let (Some(_), None, false, Some(after)) = (&edid, fake, vc5, mode720::wanted()) {
        match &same_bcm2837 {
            Some(same) => {
                switch = mode720_bcm2837::at_start(fdt.as_ref(), &hvs, channel.index, same, after);
                channel = hvs.channel(channel.index).unwrap_or(channel);
            }
            None => println!("vc4d: mode4: 720p: skipped, the firmware's mode registers differ from vc4d's"),
        }
    }
    // The BCM2711 compares and dumps read only (redox-rpi#671 step 2), now
    // that a channel is seen running: the HDMI block is clocked.
    if let (Some(edid), None, true, Some(fdt)) = (&edid, fake, vc5, fdt.as_ref()) {
        let same = mode::compare_bcm2711(fdt, edid);
        // Step 3: write the same mode (VC4D_MODE=write or /etc/vc4d-mode-write).
        if env::var("VC4D_MODE").is_ok_and(|v| v == "write") || std::path::Path::new("/etc/vc4d-mode-write").exists() {
            match &same {
                Some(same) => {
                    mode::write_mode_bcm2711(fdt, same);
                }
                None => println!("vc4d: mode5: write: skipped, the mode registers differ from the firmware's"),
            }
        }
        // Step 4: 1280x720, then back to the firmware's mode unless kept
        // (VC4D_MODE=720p or /etc/vc4d-mode-720p).
        if let Some(after) = mode720::wanted() {
            match &same {
                Some(same) => {
                    if mode720::switch(fdt, &hvs, channel.index, same, after) {
                        channel = hvs.channel(channel.index).unwrap_or(channel);
                    }
                }
                None => println!("vc4d: mode5: 720p: skipped, the firmware's mode registers differ from vc4d's"),
            }
        }
    }
    println!(
        "vc4d: taking over channel {} at {}x{}",
        channel.index, channel.width, channel.height
    );
    // G1 (redox-rpi#667): which display interrupts the firmware uses, before
    // vc4d waits on one. Read only. VC4D_IRQ_PROBE=off skips it.
    if let (Some(fdt), Gen::Vc5, None) = (fdt.as_ref(), generation, fake) {
        if !env::var("VC4D_IRQ_PROBE").is_ok_and(|v| v == "off") {
            irqprobe::run(fdt);
        }
    }

    let checking = !env::var("VC4D_CHECK").is_ok_and(|v| v == "off");
    if checking {
        let passed = check::self_check(&hvs, channel, ram_bus_offset, fake.is_some());
        println!("vc4d: check: {}", if passed { "PASSED" } else { "FAILED" });
    }
    let watched = hvs.share();
    if let Some(path) = trace::path() {
        trace::start(&path, hvs.share(), hvs.share(), channel.index);
    }
    let shown = shot::Shown::default();

    // The mode clients get: /etc/vc4d-mode ("1280x720"), shown scaled to
    // the firmware's mode by the HVS. Smaller modes mean fewer pixels to
    // draw and copy.
    let screen = std::fs::read_to_string("/etc/vc4d-mode")
        .ok()
        .and_then(|s| {
            let (w, h) = s.trim().split_once('x')?;
            Some((w.parse::<u32>().ok()?, h.parse::<u32>().ok()?))
        })
        .filter(|&(w, h)| (64..=channel.width).contains(&w) && (64..=channel.height).contains(&h))
        .unwrap_or((channel.width, channel.height));
    // For scaled planes: every plane with /etc/vc4d-mode, and video.
    hvs.upload_kernel();
    if screen != (channel.width, channel.height) {
        println!(
            "vc4d: mode: {}x{} for clients, scaled to {}x{} (/etc/vc4d-mode)",
            screen.0, screen.1, channel.width, channel.height
        );
    }

    let gpu_direct = env::var("VC4D_FLIP").is_ok_and(|v| v == "gpu")
        || std::path::Path::new("/etc/vc4d-gpu-direct").exists();
    let flip_off = gpu_direct
        || env::var("VC4D_FLIP").is_ok_and(|v| v == "off")
        || std::path::Path::new("/etc/vc4d-flip-off").exists();
    let flip = if gpu_direct {
        println!("vc4d: flip: off for GPU rendering (VC4D_FLIP=gpu or /etc/vc4d-gpu-direct), clients' buffers scanned out directly, no shadow buffers");
        None
    } else if flip_off {
        println!("vc4d: flip: off (VC4D_FLIP=off or /etc/vc4d-flip-off), clients' buffers scanned out directly");
        None
    } else {
        // Large enough for the firmware's mode too, if vc4d starts at 720p
        // and changes back later (displaymode).
        let largest = same_bcm2837.as_ref().map_or((0, 0), |s| (s.timing.hactive, s.timing.vactive));
        let flip = if screen == (channel.width, channel.height) {
            adapter::Flip::new(screen.0.max(largest.0), screen.1.max(largest.1))
        } else {
            adapter::Flip::new(screen.0, screen.1)
        };
        println!(
            "vc4d: flip: {}",
            if flip.is_some() { "two scanout buffers, damage copied" } else { "no contiguous memory for two buffers, off" }
        );
        flip
    };
    let shot_screen = shot::Screen::new(std::sync::Mutex::new(screen));
    // For mode changes from the main loop.
    let mode_hvs = hvs.share();
    let firmware_list = switch.as_ref().map_or_else(|| hvs.list_start(channel.index), |s| s.firmware_list());
    let adapter = Vc4Adapter {
        firmware_list,
        hvs,
        channel,
        screen,
        ram_bus_offset,
        next_slot: 0,
        list_frame: None,
        list_pending: false,
        primary: None,
        cursor: None,
        overlays: Vec::new(),
        blanked: false,
        log_lists: fake.is_some() || env::var("VC4D_LOG").is_ok(),
        lists: 0,
        shown: shown.clone(),
        shot_screen: shot_screen.clone(),
        flip,
        gpu_direct,
        fake: fake.is_some(),
    };
    let mut scheme = GraphicsScheme::new(adapter, "display.vc4".to_owned(), false);

    user_data! {
        enum Source {
            Scheme,
            Time,
            Vblank,
            Mode,
            ModeTime,
            Hotplug,
        }
    }
    let event_queue: EventQueue<Source> =
        EventQueue::new().expect("vc4d: failed to create event queue");
    event_queue
        .subscribe(scheme.event_handle().raw(), Source::Scheme, event::EventFlags::READ)
        .unwrap();
    // A frame that waits for the HVS (flip) is shown from this timer.
    let mut time = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(syscall::O_NONBLOCK as i32)
        .open(format!("/scheme/time/{}", syscall::CLOCK_MONOTONIC))
        .expect("vc4d: failed to open /scheme/time");
    event_queue
        .subscribe(time.as_raw_fd() as usize, Source::Time, event::EventFlags::READ)
        .unwrap();
    let mut armed = false;
    // G1 (redox-rpi#667): flips on pixel valve 2's vertical blank on the
    // BCM2711. VC4D_VBLANK=off keeps the timer.
    let mut vblank = match (fdt.as_ref(), generation, fake) {
        (Some(fdt), Gen::Vc5, None) if !env::var("VC4D_VBLANK").is_ok_and(|v| v == "off") => {
            match vblank::Vblank::open(fdt) {
                Ok(v) => {
                    event_queue.subscribe(v.fd(), Source::Vblank, event::EventFlags::READ).unwrap();
                    println!("vc4d: vblank: pixel valve 2, {}", v.path);
                    Some(v)
                }
                Err(err) => {
                    println!("vc4d: vblank: {err}: flips on the {} ms timer", FLUSH_TICK.as_millis());
                    None
                }
            }
        }
        _ => None,
    };
    // redox-rpi#824 step 3: /scheme/displaymode. Changes only on the BCM2837
    // so far, and not while the HVS scales (/etc/vc4d-mode).
    let (mut modes, listing) = {
        let scaled = screen != (channel.width, channel.height);
        let firmware = same_bcm2837.as_ref().filter(|s| s.hdmi.is_some() && !scaled).map(|s| s.timing);
        let listing = Listing::new(firmware, channel, fake.is_some());
        (modes_scheme(edid.as_ref(), &listing, channel), listing)
    };
    // redox-rpi#824 step 4: another monitor while vc4d runs (BCM2837).
    // With VC4D_FAKE too, on QEMU's i2c-ddc: the poll without a picture.
    let mut watch = if ddc_on && modes.is_some() && !vc5 {
        hotplug::Watch::start(fdt.as_ref())
    } else {
        None
    };
    let mut hotplug_time = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(syscall::O_NONBLOCK as i32)
        .open(format!("/scheme/time/{}", syscall::CLOCK_MONOTONIC))
        .expect("vc4d: failed to open /scheme/time");
    if watch.is_some() {
        event_queue
            .subscribe(hotplug_time.as_raw_fd() as usize, Source::Hotplug, event::EventFlags::READ)
            .unwrap();
        arm(&mut hotplug_time, hotplug::POLL);
    }
    let mut mode_time = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(syscall::O_NONBLOCK as i32)
        .open(format!("/scheme/time/{}", syscall::CLOCK_MONOTONIC))
        .expect("vc4d: failed to open /scheme/time");
    if let Some((handler, _)) = &modes {
        event_queue.subscribe(handler.socket().inner().raw(), Source::Mode, event::EventFlags::READ).unwrap();
        event_queue
            .subscribe(mode_time.as_raw_fd() as usize, Source::ModeTime, event::EventFlags::READ)
            .unwrap();
    }
    let (mut on_vblank, mut on_timer) = (0u64, 0u64);

    daemon.ready();
    check::watch(watched, channel, shot_screen, fake.is_some(), checking, shown);

    let all = [Source::Scheme, Source::Mode];
    for event in all.into_iter().chain(event_queue.filter_map(|e| match e {
        Ok(e) => Some(e.user_data),
        Err(err) if err.is_interrupt() => None,
        Err(err) => panic!("vc4d: failed to get next event: {err}"),
    })) {
        match event {
            Source::Scheme => scheme.tick().expect("vc4d: failed to handle scheme events"),
            Source::Time => {
                armed = false;
                if scheme.adapter_mut().flip_pending() {
                    scheme.adapter_mut().flush();
                    on_timer += u64::from(!scheme.adapter_mut().flip_pending());
                }
            }
            Source::Mode | Source::ModeTime => {
                let Some((handler, mode)) = &mut modes else { continue };
                while handler
                    .process_requests_nonblocking(mode)
                    .expect("vc4d: failed to handle displaymode requests")
                    .is_continue()
                {}
                run_mode_job(&mut scheme, &mut switch, fdt.as_ref(), &mode_hvs, channel.index, same_bcm2837.as_ref(), mode);
                if let Some(left) = mode.deadline() {
                    arm(&mut mode_time, left + Duration::from_millis(5));
                }
            }
            Source::Hotplug => {
                arm(&mut hotplug_time, hotplug::POLL);
                let (Some(watch), Some((_, mode))) = (&mut watch, &mut modes) else { continue };
                let Some(hotplug::Event::New(edid)) = watch.poll() else { continue };
                let list = listing.modes(&vc4_mode::menu::monitor_modes(&edid), mode.current());
                let wanted = vc4_mode::menu::hotplug_mode(&edid, |m| list.contains(&(*m, true)));
                match wanted {
                    Some(m) if m == mode.current() => println!("vc4d: hotplug: {m} for the new monitor, already on"),
                    Some(m) => println!("vc4d: hotplug: {m} for the new monitor"),
                    None => println!("vc4d: hotplug: no mode of the new monitor can be set, the mode stays"),
                }
                mode.monitor(list, wanted);
                run_mode_job(&mut scheme, &mut switch, fdt.as_ref(), &mode_hvs, channel.index, same_bcm2837.as_ref(), mode);
            }
            Source::Vblank => {
                if let Some(v) = vblank.as_mut() {
                    if v.handle() && scheme.adapter_mut().flip_pending() {
                        scheme.adapter_mut().flush();
                        on_vblank += u64::from(!scheme.adapter_mut().flip_pending());
                    }
                    if [60, 600, 3000, 6000, 12000, 18000, 24000, 60000].contains(&v.count) {
                        println!(
                            "vc4d: vblank: {} interrupts; flips shown on the interrupt {on_vblank}, on the timer {on_timer}",
                            v.count
                        );
                        if let Some(flip) = &scheme.adapter_mut().flip {
                            println!(
                                "vc4d: flip: {} copies, {} MB, {} deferred, {} changed before flush",
                                flip.copies,
                                flip.bytes >> 20,
                                flip.deferred,
                                flip.raced
                            );
                        }
                    }
                }
            }
        }
        let pending = scheme.adapter_mut().flip_pending();
        if let Some(v) = vblank.as_mut() {
            v.want(pending);
        }
        if !armed && pending {
            armed = arm(&mut time, if vblank.is_some() { FLUSH_FALLBACK } else { FLUSH_TICK });
        }
    }

    panic!();
}

/// The HVS5 on the BCM2711 (Pi 4, Pi 400), else the BCM283x's HVS.
pub fn hvs_generation(fdt: &Fdt) -> Gen {
    let bcm2711 = fdt.find_compatible(&["brcm,bcm2711-hvs"]).is_some()
        || fdt.root().compatible().all().any(|c| c == "brcm,bcm2711");
    if bcm2711 { Gen::Vc5 } else { Gen::Vc4 }
}

fn parse_size(value: &str) -> Option<(u32, u32)> {
    let (w, h) = value.split_once('x')?;
    let (w, h) = (w.parse().ok()?, h.parse().ok()?);
    ((1..=4096).contains(&w) && (1..=4096).contains(&h)).then_some((w, h))
}

/// The CPU physical address of a peripheral's bus address, through `/soc`'s
/// ranges.
fn soc_phys(fdt: &Fdt, bus_addr: usize) -> usize {
    vc4_ddcbus::soc_phys(fdt, bus_addr)
}

/// Bus address minus physical address of RAM, from the first entry of
/// `/soc`'s dma-ranges (one cell each for bus address, physical address and
/// size on the BCM283x).
fn ram_bus_offset(fdt: &Fdt) -> usize {
    fdt.find_node("/soc")
        .and_then(|soc| soc.property("dma-ranges"))
        .filter(|prop| prop.value.len() >= 12)
        .map(|prop| {
            let cell = |i: usize| u32::from_be_bytes(prop.value[i * 4..i * 4 + 4].try_into().unwrap());
            (cell(0) as usize).wrapping_sub(cell(1) as usize)
        })
        .unwrap_or(RAM_BUS_OFFSET)
}

type ModeHandler = scheme_utils::Blocking<Box<redox_scheme::Socket>>;

/// What /scheme/displaymode's list is made from, also for another
/// monitor (hotplug.rs).
struct Listing {
    /// The firmware's mode.
    own: vc4_edid::Mode,
    /// vc4d can leave the firmware's mode and come back.
    switch: bool,
    fake: bool,
}

impl Listing {
    /// `firmware` is the mode vc4d can leave and come back to; None: it
    /// only lists.
    fn new(firmware: Option<vc4_edid::Timing>, channel: hvs::Channel, fake: bool) -> Listing {
        let own = match firmware {
            Some(t) => named(t.hactive, t.vactive, (t.refresh_mhz() + 500) / 1000),
            None => named(channel.width, channel.height, 60),
        };
        Listing { own, switch: firmware.is_some() || fake, fake }
    }

    /// The monitor's modes, the firmware's and the current one, each with
    /// whether vc4d can set it (vc4_mode::menu::mode_list).
    fn modes(&self, monitor: &[vc4_edid::Mode], current: vc4_edid::Mode) -> Vec<(vc4_edid::Mode, bool)> {
        let always: Vec<_> = [self.own, current].into_iter().chain(self.fake.then_some(P720)).collect();
        vc4_mode::menu::mode_list(monitor, self.own, &always, self.switch)
    }
}

const fn named(width: u32, height: u32, hz: u32) -> vc4_edid::Mode {
    vc4_edid::Mode { width, height, hz, interlaced: false }
}

const P720: vc4_edid::Mode = named(1280, 720, 60);

/// /scheme/displaymode with the monitor's modes.
fn modes_scheme(
    edid: Option<&vc4_edid::Edid>,
    listing: &Listing,
    channel: hvs::Channel,
) -> Option<(ModeHandler, displaymode::DisplayMode)> {
    use redox_scheme::scheme::SchemeSync;
    let current = if (channel.width, channel.height) == (1280, 720) { P720 } else { listing.own };
    let monitor = edid.map(vc4_mode::menu::monitor_modes).unwrap_or_default();
    let modes = listing.modes(&monitor, current);
    let mut scheme = displaymode::DisplayMode::new(modes, current);
    let register = || -> syscall::Result<ModeHandler> {
        let socket = redox_scheme::Socket::nonblock()?;
        let root = scheme.scheme_root()?;
        redox_scheme::scheme::register_scheme_inner(&socket, displaymode::NAME, root)?;
        Ok(scheme_utils::Blocking::new(Box::new(socket), 16))
    };
    match { register }() {
        Ok(handler) => Some((handler, scheme)),
        Err(err) => {
            println!("vc4d: displaymode: no scheme: {err}");
            None
        }
    }
}

/// Carries out the job /scheme/displaymode or hotplug.rs left, if any.
fn run_mode_job(
    scheme: &mut GraphicsScheme<Vc4Adapter>,
    switch: &mut Option<mode720_bcm2837::Switch>,
    fdt: Option<&Fdt>,
    hvs: &Hvs,
    ch: usize,
    same: Option<&mode::Same>,
    mode: &mut displaymode::DisplayMode,
) {
    use displaymode::Job;
    if let Some(Job::Try(wanted) | Job::Return(wanted) | Job::Monitor(wanted)) = mode.take() {
        let result = change_mode(scheme, switch, fdt, hvs, ch, same, wanted);
        if let Err(why) = &result {
            println!("vc4d: displaymode: {wanted} not set: {why}");
        }
        mode.done(result);
    }
}

/// Changes the mode while clients run: the registers, the adapter, then a
/// hot plug event, on which the console and Orbital take the new size.
fn change_mode(
    scheme: &mut GraphicsScheme<Vc4Adapter>,
    switch: &mut Option<mode720_bcm2837::Switch>,
    fdt: Option<&Fdt>,
    hvs: &Hvs,
    ch: usize,
    same: Option<&mode::Same>,
    wanted: vc4_edid::Mode,
) -> Result<(), String> {
    let firmware_list = if scheme.adapter_mut().fake {
        hvs.set_channel_size(ch, wanted.width, wanted.height);
        scheme.adapter_mut().firmware_list
    } else {
        if switch.is_none() {
            // The first change: the firmware's mode is still on the screen.
            let same = same.ok_or("the firmware's mode registers differ from vc4d's")?;
            let list = scheme.adapter_mut().firmware_list;
            *switch = Some(mode720_bcm2837::Switch::open(fdt, hvs, ch, same, list)?);
        }
        let switch = switch.as_mut().ok_or("no mode registers")?;
        let result = switch.set(fdt, hvs, &wanted, &format!("{wanted}"));
        let list = switch.firmware_list();
        result?;
        list
    };
    let channel = hvs.channel(ch).ok_or("the HVS channel is off")?;
    scheme.adapter_mut().mode_changed(channel, firmware_list);
    let connector = scheme.kms_objects().connector_ids()[0];
    scheme.notify_connector_hotplug(connector);
    println!("vc4d: displaymode: {wanted} on, console and desktop told");
    Ok(())
}
