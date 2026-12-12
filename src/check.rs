// SPDX-License-Identifier: GPL-2.0-only
//
// A check that needs no screen and no person: it shows a test picture with
// a cursor plane on the HVS channel, moves the cursor, and reads back from
// the HVS that it took the lists, keeps scanning out and reports no errors.
// Then a thread watches the channel for two minutes while fbcond and
// Orbital use it. Everything goes to the log (serial), lines start with
// "vc4d: check:".
//
// The register meanings follow Linux v6.12 drivers/gpu/drm/vc4/vc4_regs.h
// (SCALER_DISPSTAT, SCALER_DISPSTATX, SCALER_DISPLACTX) and the underrun
// handling of vc4_hvs.c (vc4_hvs_irq_handler()).

use std::thread;
use std::time::{Duration, Instant};

use common::dma::Dma;

use crate::hvs::{self, Channel, Hvs, Plane};
use crate::shot;

/// Where the check's lists go: apart from the adapter's.
const CHECK_SLOTS: [usize; 2] = [0x880, 0x8c0];

/// When the watch thread looks, after the handover.
const WATCH_SECONDS: [u64; 6] = [2, 5, 10, 30, 60, 120];

fn dma_buffer(len: usize) -> Option<Dma<[u32]>> {
    match Dma::<[u32]>::zeroed_slice(len) {
        Ok(dma) => Some(unsafe { dma.assume_init() }),
        Err(err) => {
            println!("vc4d: check: no contiguous memory for {len} pixels: {err}");
            None
        }
    }
}

/// Waits for `frames` new frames of the channel; false on timeout.
fn wait_frames(hvs: &Hvs, index: usize, frames: u32) -> bool {
    let start = Instant::now();
    let mut last = hvs.frame_count(index);
    let mut seen = 0;
    while seen < frames {
        if start.elapsed() > Duration::from_millis(100 * u64::from(frames) + 200) {
            return false;
        }
        thread::sleep(Duration::from_millis(1));
        let now = hvs.frame_count(index);
        if now != last {
            seen += 1;
            last = now;
        }
    }
    true
}

struct Results {
    passed: u32,
    failed: u32,
}

impl Results {
    fn report(&mut self, ok: bool, what: &str) {
        println!("vc4d: check: {} {what}", if ok { "PASS" } else { "FAIL" });
        if ok {
            self.passed += 1;
        } else {
            self.failed += 1;
        }
    }
}

/// Shows the list on the channel and checks that the HVS took it: the
/// channel points at it, the words read back as written, the active word
/// is inside it and frames go on.
fn show(hvs: &Hvs, channel: Channel, slot: usize, list: &[u32], fake: bool, r: &mut Results) {
    let index = channel.index;
    hvs.write_dlist(slot, list);
    hvs.set_list_start(index, slot);
    let frames_go_on = fake || wait_frames(hvs, index, 2);
    let back = hvs.read_list(slot, list.len());
    r.report(hvs.list_start(index) == slot, &format!("channel {index} list start is {slot}"));
    // The HVS keeps its own state in the context words while it scans the
    // plane out (seen on the Pi, row 220a): a changed context word shows it
    // read the list. All other words must read back as written.
    let same = back.len() == list.len()
        && back.iter().zip(list).all(|(&b, &w)| w == hvs::CONTEXT || b == w);
    let used = back.iter().zip(list).filter(|&(&b, &w)| w == hvs::CONTEXT && b != w).count();
    r.report(
        same,
        &format!("list at {slot} reads back as written, {used} context words filled in by the HVS: {back:08x?}"),
    );
    if !fake {
        r.report(frames_go_on, "frame count advances (2 frames)");
        let active = hvs.active(index);
        r.report(
            (slot..=slot + list.len()).contains(&active),
            &format!("active word {active} is in the list {slot}..={}", slot + list.len()),
        );
    }
}

/// Runs the check; true if every part passed. With `fake`, there is no
/// hardware behind the registers: frames and the active word are skipped.
pub fn self_check(hvs: &Hvs, channel: Channel, ram_bus_offset: usize, fake: bool) -> bool {
    let index = channel.index;
    let mut r = Results { passed: 0, failed: 0 };
    let firmware_list = hvs.list_start(index);
    println!("vc4d: check: start on channel {index}, {}", hvs.describe(index));
    println!("vc4d: check: before: errors {:?}, {}", hvs.errors(index), hvs.describe_global());

    let (width, height) = (channel.width as usize, channel.height as usize);
    let (Some(mut screen), Some(mut cursor)) = (dma_buffer(width * height), dma_buffer(64 * 64)) else {
        r.report(false, "buffers in contiguous memory");
        return false;
    };
    // Test 939 (debug only): where the check's DMA buffers lie.
    println!(
        "vc4d: check: dma screen phys {:#x} ({} bytes), cursor phys {:#x}, bus offset {:#x}",
        screen.physical(),
        width * height * 4,
        cursor.physical(),
        ram_bus_offset
    );
    // Eight colour bars, and a white cursor square with a black edge.
    const BARS: [u32; 8] = [
        0xffffffff, 0xffffff00, 0xff00ffff, 0xff00ff00, 0xffff00ff, 0xffff0000, 0xff0000ff, 0xff000000,
    ];
    for (i, pixel) in screen.iter_mut().enumerate() {
        *pixel = BARS[(i % width) * 8 / width];
    }
    for (i, pixel) in cursor.iter_mut().enumerate() {
        let (x, y) = (i % 64, i / 64);
        let edge = x < 2 || y < 2 || x >= 62 || y >= 62;
        *pixel = if edge { 0xff000000 } else { 0xffffffff };
    }
    println!("vc4d: check: dma fill done (Test 939 debug)");
    let primary = Plane {
        bus: (screen.physical() + ram_bus_offset) as u32,
        pitch: (width * 4) as u32,
        x: 0,
        y: 0,
        width: width as u32,
        height: height as u32,
        alpha: false,
        scale: None,
    };
    let at = |x: u32, y: u32| Plane {
        bus: (cursor.physical() + ram_bus_offset) as u32,
        pitch: 64 * 4,
        x,
        y,
        width: 64.min(channel.width - x),
        height: 64.min(channel.height - y),
        alpha: true,
        scale: None,
    };
    let moves = [(16, 16), (channel.width / 2, channel.height / 2)];

    debug_939_regs();
    debug_939_write_probe();
    println!("vc4d: check: clearing HVS errors (Test 939 debug, first HVS register write)");
    hvs.clear_errors(index);
    println!("vc4d: check: HVS errors cleared (Test 939 debug)");
    for (n, &(x, y)) in moves.iter().enumerate() {
        let list = hvs.list(&[primary, at(x, y)]);
        let slot = CHECK_SLOTS[n % 2];
        show(hvs, channel, slot, &list, fake, &mut r);
        // Position word 0 of the cursor plane, the second plane's second word.
        let start = hvs::plane_start(hvs.generation(), hvs.dlist_word(slot + primary.words(hvs.generation()).len() + 1));
        r.report(start == (x, y), &format!("cursor at {start:?} in the HVS, wanted ({x}, {y})"));
    }
    if !fake {
        // A few more frames on the test picture, for underruns to show.
        wait_frames(hvs, index, 10);
    }
    let errors = hvs.errors(index);
    r.report(errors.is_empty(), &format!("no HVS errors on channel {index}: {errors:?}"));

    hvs.set_list_start(index, firmware_list);
    if !fake {
        wait_frames(hvs, index, 2);
    }
    println!(
        "vc4d: check: back on the firmware list {firmware_list}; {} passed, {} failed",
        r.passed, r.failed
    );
    r.failed == 0
}

/// How often the watch thread looks for a screenshot request.
const SHOT_POLL: Duration = Duration::from_secs(3);

/// Logs the channel's state a few times over two minutes after the
/// handover, while fbcond and Orbital draw: the list it points at, whether
/// frames go on, and new errors. Then (and in between) it answers
/// screenshot requests.
pub fn watch(hvs: Hvs, channel: Channel, screen: (u32, u32), fake: bool, checking: bool, shown: shot::Shown) {
    let index = channel.index;
    // Screenshots in the clients' mode (/etc/vc4d-mode), as they drew it.
    let (width, height) = (screen.0 as usize, screen.1 as usize);
    thread::spawn(move || {
        hvs.clear_errors(index);
        let start = Instant::now();
        let mut frame = hvs.frame_count(index);
        for seconds in WATCH_SECONDS.iter().copied().filter(|_| checking) {
            while start.elapsed() < Duration::from_secs(seconds) {
                let wait = Duration::from_secs(seconds).saturating_sub(start.elapsed());
                thread::sleep(wait.min(SHOT_POLL));
                shot::serve(&shown, width, height);
            }
            let now = hvs.frame_count(index);
            let errors = hvs.errors(index);
            let moving = fake || now != frame || wait_frames(&hvs, index, 1);
            println!(
                "vc4d: check: after {seconds} s: {} frames {}, errors {errors:?}, {}",
                if errors.is_empty() && moving { "PASS" } else { "FAIL" },
                if fake { "(fake)" } else if moving { "advance" } else { "STOPPED" },
                hvs.describe(index)
            );
            frame = now;
        }
        loop {
            thread::sleep(SHOT_POLL);
            shot::serve(&shown, width, height);
        }
    });
}

/// Test 939 debug (BCM2837 only, not for merge): HVS globals and the ARM
/// control block, read before vc4d's first HVS write, for rof vs start.elf.
fn debug_939_regs() {
    fn dump(name: &str, phys: usize, regs: &[(&str, usize)]) {
        match unsafe { common::physmap(phys, 0x1000, common::Prot::RO, common::MemoryType::DeviceMemory) } {
            Ok(base) => {
                let base = base as *const u32;
                let mut line = format!("vc4d: check: debug939 {name} {phys:#x}:");
                for &(reg, off) in regs {
                    let v = unsafe { base.add(off / 4).read_volatile() };
                    line += &format!(" {reg}[{off:#x}]={v:#010x}");
                }
                println!("{line}");
                let _ = unsafe { syscall::funmap(base as usize, 0x1000) };
            }
            Err(err) => println!("vc4d: check: debug939 {name} {phys:#x}: cannot map: {err}"),
        }
    }
    dump(
        "hvs",
        0x3f40_0000,
        &[
            ("DISPCTRL", 0x00),
            ("DISPSTAT", 0x04),
            ("DISPID", 0x08),
            ("DISPECTRL", 0x0c),
            ("DISPPROF", 0x10),
            ("DISPDITHER", 0x14),
            ("DISPEOLN", 0x18),
        ],
    );
    dump("armctrl", 0x3f00_b000, &[("ARM_CONTROL0", 0x000), ("ARM_CONTROL1", 0x440), ("ARM_STATUS", 0x444), ("ARM_ERRHALT", 0x448)]);
}

/// Test 939 debug (BCM2837 only, not for merge): which ARM writes to the HVS
/// fault under rof. Each write puts back the value just read and reads it
/// again, so the write completes (and a bus error arrives) before the next
/// line. Order: display list memory, then a plain register, then (in the
/// check itself) SCALER_DISPSTAT.
fn debug_939_write_probe() {
    const HVS: usize = 0x3f40_0000;
    const LEN: usize = 0x6000;
    let base = match unsafe { common::physmap(HVS, LEN, common::Prot::RW, common::MemoryType::DeviceMemory) } {
        Ok(base) => base as *mut u32,
        Err(err) => {
            println!("vc4d: check: probe939 cannot map the HVS RW: {err}");
            return;
        }
    };
    let probe = |name: &str, off: usize| {
        let v = unsafe { base.add(off / 4).read_volatile() };
        println!("vc4d: check: probe939 writing {name} [{off:#x}] = {v:#010x} (ARM write to the HVS)");
        unsafe { base.add(off / 4).write_volatile(v) };
        let back = unsafe { base.add(off / 4).read_volatile() };
        println!("vc4d: check: probe939 {name} write ok, read back {back:#010x}");
    };
    // The last word of display list memory: no list of the firmware or of
    // vc4d reaches it.
    probe("dlist last word", 0x2000 + 0x4000 - 4);
    probe("DISPEOLN", 0x18);
    probe("DISPPROF", 0x10);
    let _ = unsafe { syscall::funmap(base as usize, LEN) };
}
