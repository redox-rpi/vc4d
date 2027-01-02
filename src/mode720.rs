// SPDX-License-Identifier: GPL-2.0-only
//
// redox-rpi#671 step 4: a real mode change on the BCM2711 (Pi 4, Pi 400),
// from the firmware's mode to 1280x720 at 60 Hz (CEA-861 VIC 4), with the
// way back built in. Opt-in: VC4D_MODE=720p or /etc/vc4d-mode-720p.
//
// The firmware keeps the encoder set up (colour space converter, packet
// scheduler, video enable); vc4d changes what depends on the mode, in the
// order of Linux's vc4_crtc.c and vc4_hdmi.c:
//   pixel valve 2 off and its FIFO emptied,
//   HVS channel size and a display list for the new size,
//   HDMI PHY for the new TMDS rate (vc5_hdmi_phy_init(), mode crate),
//   HDMI0 timing, pixel valve 2 timing, valve and video on,
//   HDMI FIFO recentred (vc4_hdmi_recenter_fifo()).
// The firmware's HDMI state machine and BVB clocks are read through the
// firmware (firmware.rs) and raised only if they are too slow for the new
// rate; at 720p the firmware's 1080p rates are enough.
//
// No person needed to see a black screen: after the change vc4d checks
// that every register reads back as written, that the HDMI encoder's
// frame counter and the HVS channel count as fast as in the firmware's
// mode, scaled by the refresh rates (the frame rate follows the PHY's pixel clock and the timing:
// 74.25 MHz / (1650 x 750) = 60 Hz), that the HVS reports no underrun, that
// the packet scheduler is active and the FIFO recentres, and that the
// monitor still answers on DDC (EDID, and no SCDC lock bit lost against
// the firmware's mode on HDMI 2.0 monitors). Any check failing restores the firmware's values at once.
// Otherwise vc4d keeps 720p for a few seconds and then restores the
// firmware's mode and checks it again ("restore N" in the file, default
// 15), unless the file says "keep": then the desktop starts at 720p.

use std::thread;
use std::time::{Duration, Instant};

use fdt::Fdt;
use vc4_edid::Timing;
use vc4_mode::{Pv, Region, Step};

use crate::firmware::{Firmware, CLOCK_BVB, CLOCK_HDMI};
use crate::hvs::{self, Hvs, Plane};
use crate::mode::Same;

/// CEA-861 VIC 4: 1280x720 at 60 Hz, sync pulses positive.
pub const P720: Timing = Timing {
    pixel_khz: 74_250,
    hactive: 1280,
    hfp: 110,
    hsync: 40,
    hbp: 220,
    vactive: 720,
    vfp: 5,
    vsync: 5,
    vbp: 20,
    hsync_positive: true,
    vsync_positive: true,
    interlaced: false,
};

/// Where the display list for the switch goes: after vc4d's own three
/// slots (adapter.rs), before the filter kernel.
// Above the adapter's list slots (0x700 to 0x9ff) and the filter kernel
// (0xa00), as a change also happens while they are used (Live).
const SWITCH_LIST: usize = 0xa40;
/// The firmware's picture cut to the mode set now (Live).
const FIRMWARE_CUT_LIST: usize = 0xa80;
const PV_SIZE: usize = 0x100;

// HDMI0 "hdmi" region.
const HDMI_FIFO_CTL: usize = 0x074;
const HDMI_SCHEDULER_CONTROL: usize = 0x0e0;
const HDMI_MISC_CONTROL: usize = 0x100;
const FIFO_CTL_RECENTER: u32 = 1 << 6;
const FIFO_CTL_RECENTER_DONE: u32 = 1 << 14;
const FIFO_VALID_WRITE_MASK: u32 = 0xefff;
const SCHEDULER_MANUAL_FORMAT: u32 = 1 << 15;
const SCHEDULER_IGNORE_VSYNC_PREDICTS: u32 = 1 << 5;
const SCHEDULER_HDMI_ACTIVE: u32 = 1 << 1;
// HDMI0 in the shared "hd" region.
const HD_VID_CTL: usize = 0x044;
const HD_FRAME_COUNT: usize = 0x060;
/// SCDC of HDMI 2.0 monitors: sink version (0x01), status flags 0 (0x40:
/// clock detected, channels 0-2 locked).
const SCDC_ADDR: u8 = 0x54;
const SCDC_SINK_VERSION: u8 = 0x01;
const SCDC_STATUS_FLAGS_0: u8 = 0x40;

/// How the 720p switch ends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum After {
    /// Back to the firmware's mode after this many seconds.
    Restore(u64),
    /// Stay at 720p; the desktop starts at 720p.
    Keep,
}

/// The opt-in: VC4D_MODE=720p or /etc/vc4d-mode-720p ("keep" or
/// "restore N").
pub fn wanted() -> Option<After> {
    let file = std::fs::read_to_string("/etc/vc4d-mode-720p").ok();
    let env = std::env::var("VC4D_MODE").is_ok_and(|v| v == "720p");
    if file.is_none() && !env {
        return None;
    }
    let text = file.unwrap_or_default();
    let mut words = text.split_whitespace();
    Some(match (words.next(), words.next().and_then(|n| n.parse().ok())) {
        (Some("keep"), _) => After::Keep,
        (Some("restore"), Some(n)) => After::Restore(n),
        _ => After::Restore(15),
    })
}

fn map(phys: usize, size: usize, what: &str) -> Option<*mut u32> {
    let base = phys & !0xfff;
    let len = (phys - base + size + 0xfff) & !0xfff;
    match unsafe { common::physmap(base, len, common::Prot::RW, common::MemoryType::DeviceMemory) } {
        Ok(regs) => Some(unsafe { (regs as *mut u8).add(phys - base) } as *mut u32),
        Err(err) => {
            println!("vc4d: mode5: failed to map {what} at {phys:#x}: {err:?}");
            None
        }
    }
}

/// HDMI0's region `name` (its reg-names entry), mapped.
fn hdmi0_region(fdt: &Fdt, name: &str) -> Option<*mut u32> {
    let node = fdt.find_compatible(&["brcm,bcm2711-hdmi0"])?;
    let names = node.property("reg-names")?.value;
    let index = names.split(|&b| b == 0).position(|n| n == name.as_bytes())?;
    let region = node.reg()?.nth(index)?;
    let phys = crate::soc_phys(fdt, region.starting_address as usize);
    map(phys, region.size.unwrap_or(0x100).max(4), name)
}

#[derive(Clone, Copy)]
pub(crate) struct Regs(pub(crate) *mut u32);

impl Regs {
    pub(crate) fn rd(self, offset: usize) -> u32 {
        unsafe { self.0.add(offset / 4).read_volatile() }
    }
    pub(crate) fn wr(self, offset: usize, value: u32) {
        unsafe { self.0.add(offset / 4).write_volatile(value) }
    }
}

struct Blocks {
    pv: Regs,
    hdmi: Regs,
    phy: Regs,
    rm: Regs,
    hd: Regs,
}

impl Blocks {
    fn open(fdt: &Fdt) -> Option<Blocks> {
        let pv_bus = fdt
            .find_compatible(&["brcm,bcm2711-pixelvalve2"])
            .and_then(|n| n.reg()?.next())
            .map(|r| r.starting_address as usize)
            .unwrap_or(0x7e20_a000);
        Some(Blocks {
            pv: Regs(map(crate::soc_phys(fdt, pv_bus), PV_SIZE, "pixel valve 2")?),
            hdmi: Regs(hdmi0_region(fdt, "hdmi")?),
            phy: Regs(hdmi0_region(fdt, "phy")?),
            rm: Regs(hdmi0_region(fdt, "rm")?),
            hd: Regs(hdmi0_region(fdt, "hd")?),
        })
    }

    fn region(&self, region: Region) -> Regs {
        match region {
            Region::Phy => self.phy,
            Region::Rm => self.rm,
        }
    }
}

/// Everything the switch changes, as the firmware left it.
struct Saved {
    pv: Pv,
    hdmi: [(usize, &'static str, u32); 6],
    phy: Vec<(Region, usize, &'static str, u32)>,
    hvs_ctrl: u32,
    hvs_list: usize,
}

fn save(b: &Blocks, hvs: &Hvs, ch: usize) -> Saved {
    let pv = Pv {
        control: b.pv.rd(0x00),
        v_control: b.pv.rd(0x04),
        horza: b.pv.rd(0x0c),
        horzb: b.pv.rd(0x10),
        verta: b.pv.rd(0x14),
        vertb: b.pv.rd(0x18),
    };
    let mut hdmi = [(0, "", 0); 6];
    for (i, &(offset, name)) in
        [(0x0e4, "HORZA"), (0x0e8, "HORZB"), (0x0ec, "VERTA0"), (0x0f0, "VERTB0"), (0x0f4, "VERTA1"), (0x0f8, "VERTB1")]
            .iter()
            .enumerate()
    {
        hdmi[i] = (offset, name, b.hdmi.rd(offset));
    }
    let phy = vc4_mode::PHY5_REGS.iter().map(|&(r, o, n)| (r, o, n, b.region(r).rd(o))).collect();
    Saved { pv, hdmi, phy, hvs_ctrl: hvs.channel_ctrl(ch), hvs_list: hvs.list_start(ch) }
}

/// The target of one change: a computed mode, or the saved firmware state.
/// Only passed by reference, so the size of the variants does not matter.
#[allow(clippy::large_enum_variant)]
enum Target<'a> {
    Mode { t: &'a Timing, pv: Pv, hdmi: [(usize, &'static str, u32); 6], phy: vc4_mode::Phy5 },
    Firmware(&'a Saved),
}

pub(crate) fn frame_ms(t: &Timing) -> u64 {
    1_000_000 / u64::from(t.refresh_mhz().max(1000)) + 1
}

/// Runs the change: valve off, then (where the HDMI timing would go) the
/// HVS, the PHY and the HDMI timing, then the valve's timing and on.
fn apply(b: &Blocks, hvs: &Hvs, ch: usize, target: &Target, now: &Timing) {
    let (pv, hdmi) = match target {
        Target::Mode { pv, hdmi, .. } => (*pv, *hdmi),
        Target::Firmware(s) => (s.pv, s.hdmi),
    };
    let wait = |t: &Timing, n: u32| thread::sleep(Duration::from_millis(frame_ms(t) * u64::from(n)));
    let steps = vc4_mode::mode_program_regs(&pv, Some(&hdmi));
    let split = steps.iter().position(|s| matches!(s, Step::Hdmi(..))).unwrap_or(steps.len());
    let new_timing = match target {
        Target::Mode { t, .. } => **t,
        Target::Firmware(_) => *now,
    };
    let run = |step: &Step, t: &Timing| match *step {
        Step::Write(offset, _, value) => b.pv.wr(offset, value),
        Step::Hdmi(offset, _, value) => b.hdmi.wr(offset, value),
        Step::WaitFrames(n) => wait(t, n),
    };
    for step in &steps[..split] {
        run(step, now);
    }
    // The valve is off: nothing pulls from the HVS channel or feeds the
    // encoder.
    match target {
        Target::Mode { t, phy, .. } => {
            hvs.set_list_start(ch, SWITCH_LIST);
            hvs.set_channel_size(ch, t.hactive, t.vactive);
            for step in vc4_mode::phy5_program(phy) {
                let regs = b.region(step.region);
                regs.wr(step.offset, step.apply(regs.rd(step.offset)));
            }
        }
        Target::Firmware(s) => {
            hvs.set_list_start(ch, s.hvs_list);
            hvs.set_channel_ctrl(ch, s.hvs_ctrl);
            // The firmware's PHY values, the PLL held in reset until the
            // rest is written.
            b.phy.wr(vc4_mode::PHY5_RESET_CTL, 0x0f);
            for &(r, o, _, v) in &s.phy {
                if (r, o) != (Region::Phy, vc4_mode::PHY5_RESET_CTL) {
                    b.region(r).wr(o, v);
                }
            }
            let reset = s.phy.iter().find(|p| p.0 == Region::Phy && p.1 == vc4_mode::PHY5_RESET_CTL).map_or(0x30, |p| p.3);
            b.phy.wr(vc4_mode::PHY5_RESET_CTL, reset & !0x30);
            b.phy.wr(vc4_mode::PHY5_RESET_CTL, reset);
        }
    }
    let sched = b.hdmi.rd(HDMI_SCHEDULER_CONTROL);
    b.hdmi.wr(HDMI_SCHEDULER_CONTROL, sched | SCHEDULER_MANUAL_FORMAT | SCHEDULER_IGNORE_VSYNC_PREDICTS);
    for step in &steps[split..] {
        run(step, &new_timing);
    }
    recenter(b);
}

/// vc4_hdmi_recenter_fifo(); true when the encoder reports it done.
fn recenter(b: &Blocks) -> bool {
    let drift = b.hdmi.rd(HDMI_FIFO_CTL) & FIFO_VALID_WRITE_MASK;
    for _ in 0..2 {
        b.hdmi.wr(HDMI_FIFO_CTL, drift & !FIFO_CTL_RECENTER);
        b.hdmi.wr(HDMI_FIFO_CTL, drift | FIFO_CTL_RECENTER);
        thread::sleep(Duration::from_millis(1));
    }
    let start = Instant::now();
    while start.elapsed() < Duration::from_millis(20) {
        if b.hdmi.rd(HDMI_FIFO_CTL) & FIFO_CTL_RECENTER_DONE != 0 {
            return true;
        }
        thread::sleep(Duration::from_millis(1));
    }
    false
}

/// Frames per second over one second: the encoder's frame counter and the
/// HVS channel's (6 bits, sampled often enough not to wrap).
fn measure(b: &Blocks, hvs: &Hvs, ch: usize) -> (u32, u32) {
    let hd0 = b.hd.rd(HD_FRAME_COUNT);
    let mut last = hvs.frame_count(ch);
    let mut frames = 0;
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(1) {
        thread::sleep(Duration::from_millis(5));
        let now = hvs.frame_count(ch);
        frames += now.wrapping_sub(last) & 0x3f;
        last = now;
    }
    (b.hd.rd(HD_FRAME_COUNT).wrapping_sub(hd0), frames)
}

/// What the counters and the monitor show in the firmware's own mode,
/// before the switch: the checks compare with it. The HVS5's frame field
/// counts four per frame (Test 707: 240 at the firmware's 60 Hz), and a
/// monitor may report fewer SCDC lock bits at HDMI 1.4 rates (0x03 on the
/// HP 27 FHD in the firmware's mode).
struct Base {
    hz: u32,
    hd_fps: u32,
    hvs_fps: u32,
    scdc: Option<u8>,
}

/// SCDC version and status flags 0, if the monitor answers at 0x54.
fn scdc(fdt: &Fdt) -> Result<(u8, u8), String> {
    let ddc = vc4_ddcbus::stb::StbDdc::open(fdt)?;
    let (mut version, mut flags) = ([0u8; 1], [0u8; 1]);
    ddc.read_reg(SCDC_ADDR, SCDC_SINK_VERSION, &mut version)?;
    ddc.read_reg(SCDC_ADDR, SCDC_STATUS_FLAGS_0, &mut flags)?;
    Ok((version[0], flags[0]))
}

fn scdc_text(f: u8) -> String {
    format!(
        "clock {}, locked ch0 {} ch1 {} ch2 {}",
        if f & 1 != 0 { "detected" } else { "NOT detected" },
        f >> 1 & 1,
        f >> 2 & 1,
        f >> 3 & 1
    )
}

/// The checks without a person; true when all pass.
/// The hardware the checks look at.
#[derive(Clone, Copy)]
struct Hw<'a> {
    b: &'a Blocks,
    hvs: &'a Hvs,
    ch: usize,
    fdt: &'a Fdt<'a>,
}

fn verify(hw: Hw, target: &Target, t: &Timing, base: &Base, what: &str) -> bool {
    let Hw { b, hvs, ch, fdt } = hw;
    let mut ok = true;
    let mut fail = |why: String| {
        println!("vc4d: mode5: {what}: check FAILED: {why}");
        ok = false;
    };
    // 1. Read-back.
    let (pv, hdmi) = match target {
        Target::Mode { pv, hdmi, .. } => (*pv, *hdmi),
        Target::Firmware(s) => (s.pv, s.hdmi),
    };
    for (offset, name, value) in pv.regs() {
        let got = b.pv.rd(offset);
        if got != value & vc4_mode::readback_mask(offset) {
            fail(format!("pv2 {name} wrote {value:#010x} reads {got:#010x}"));
        }
    }
    for (offset, name, value) in hdmi {
        let got = b.hdmi.rd(offset);
        if got != value {
            fail(format!("hdmi {name} wrote {value:#010x} reads {got:#010x}"));
        }
    }
    let size = hvs.channel(ch).map(|c| (c.width, c.height));
    if size != Some((t.hactive, t.vactive)) {
        fail(format!("HVS channel {ch} is {size:?}, not {}x{}", t.hactive, t.vactive));
    }
    let phy_now: Vec<String> =
        vc4_mode::PHY5_REGS.iter().map(|&(r, o, n)| format!("{n}={:08x}", b.region(r).rd(o))).collect();
    println!("vc4d: mode5: {what}: phy {}", phy_now.join(" "));
    // 2. Frames per second: they follow the pixel clock and the timing.
    thread::sleep(Duration::from_millis(300));
    hvs.clear_errors(ch);
    let (hd_fps, hvs_fps) = measure(b, hvs, ch);
    // Expected counts: the firmware mode's counts, scaled by the refresh
    // rates (the counters need not count one per frame).
    let want = t.refresh_mhz().div_ceil(1000);
    let expect = |before: u32| before * want / base.hz.max(1);
    let near = |fps: u32, before: u32| {
        let e = expect(before);
        let slack = (e / 25).max(2);
        fps + slack >= e && fps <= e + slack
    };
    println!(
        "vc4d: mode5: {what}: {hvs_fps} HVS counts/s (expected {}), {hd_fps} encoder frames/s (expected {}), frame count {:#010x}",
        expect(base.hvs_fps),
        expect(base.hd_fps),
        b.hd.rd(HD_FRAME_COUNT)
    );
    if base.hvs_fps > 0 && !near(hvs_fps, base.hvs_fps) {
        fail(format!("HVS channel counts {hvs_fps}/s, expected {}", expect(base.hvs_fps)));
    }
    if base.hd_fps > 0 && !near(hd_fps, base.hd_fps) {
        fail(format!("encoder frame counter counts {hd_fps}/s, expected {}", expect(base.hd_fps)));
    }
    let errors = hvs.errors(ch);
    if !errors.is_empty() {
        fail(format!("HVS errors on channel {ch}: {}", errors.join(" ")));
    }
    // 3. Encoder status.
    let sched = b.hdmi.rd(HDMI_SCHEDULER_CONTROL);
    if sched & SCHEDULER_HDMI_ACTIVE == 0 {
        fail(format!("packet scheduler not active (SCHEDULER_CONTROL {sched:#010x})"));
    }
    let fifo = b.hdmi.rd(HDMI_FIFO_CTL);
    if fifo & FIFO_CTL_RECENTER_DONE == 0 {
        fail(format!("HDMI FIFO not recentred (FIFO_CTL {fifo:#010x})"));
    }
    println!(
        "vc4d: mode5: {what}: SCHEDULER_CONTROL {sched:#010x} FIFO_CTL {fifo:#010x} MISC_CONTROL {:#010x} VID_CTL {:#010x}",
        b.hdmi.rd(HDMI_MISC_CONTROL),
        b.hd.rd(HD_VID_CTL)
    );
    // 4. The monitor on DDC: EDID, and SCDC lock status where it has one.
    match vc4_ddcbus::stb::StbDdc::open(fdt) {
        Ok(ddc) => {
            let mut block = [0u8; 128];
            match ddc.read_edid(0, &mut block) {
                Ok(()) if vc4_edid::checksum(&block) == 0 => println!("vc4d: mode5: {what}: EDID still answers, checksum good"),
                Ok(()) => fail("EDID checksum bad after the change".into()),
                Err(err) => fail(format!("EDID no longer answers: {err}")),
            }
            match (scdc(fdt), base.scdc) {
                (Ok((version, f)), Some(before)) => {
                    println!(
                        "vc4d: mode5: {what}: SCDC version {version} status {f:#04x}: {} (firmware's mode {before:#04x})",
                        scdc_text(f)
                    );
                    if f & before & 0x0f != before & 0x0f {
                        fail(format!("the monitor's SCDC lost lock bits: {f:#04x}, firmware's mode {before:#04x}"));
                    }
                }
                (Ok((version, f)), None) => {
                    println!("vc4d: mode5: {what}: SCDC version {version} status {f:#04x}: {} (no value before)", scdc_text(f))
                }
                (Err(_), Some(before)) => fail(format!("SCDC no longer answers (firmware's mode {before:#04x})")),
                (Err(_), None) => println!("vc4d: mode5: {what}: no SCDC (monitor without HDMI 2.0 status)"),
            }
        }
        Err(err) => println!("vc4d: mode5: {what}: DDC not opened: {err}"),
    }
    println!("vc4d: mode5: {what}: {}", if ok { "PASS" } else { "FAILED" });
    ok
}

/// The firmware's HDMI clocks, raised where 720p needs more (it never
/// does after 1080p). A clock the firmware reports as 0 Hz is not one it
/// tracks (the HSM clock, id 13, in Test 707) and is left alone. Returns
/// None if a clock is too slow and cannot be raised, else the clocks set
/// with their old rates, for the restore.
fn clocks(tmds_hz: u64, what: &str) -> Option<Vec<(u32, u32)>> {
    let need_hsm = (tmds_hz / 100 * 101) as u32;
    let need_bvb: u32 = if tmds_hz > 297_000_000 {
        300_000_000
    } else if tmds_hz > 148_500_000 {
        150_000_000
    } else {
        75_000_000
    };
    let fw = match Firmware::open() {
        Ok(fw) => fw,
        Err(err) => {
            println!("vc4d: mode5: {what}: clocks not read ({err}), left as the firmware set them for its mode");
            return Some(Vec::new());
        }
    };
    let mut ok = true;
    let mut set = Vec::new();
    for (id, name, need) in [(CLOCK_HDMI, "hdmi (HSM)", need_hsm), (CLOCK_BVB, "bvb", need_bvb)] {
        match fw.clock_rate(id) {
            Ok(0) => println!("vc4d: mode5: {what}: clock {name} (firmware id {id}) reported as 0 Hz: not tracked, left alone"),
            Ok(rate) if rate >= need => {
                println!("vc4d: mode5: {what}: clock {name} (firmware id {id}) {rate} Hz, needs {need}: kept")
            }
            Ok(rate) => match fw.set_clock_rate(id, need) {
                Ok(new) => {
                    println!("vc4d: mode5: {what}: clock {name} (firmware id {id}) {rate} Hz, needs {need}: set, now {new}");
                    ok &= new >= need;
                    set.push((id, rate));
                }
                Err(err) => {
                    println!("vc4d: mode5: {what}: clock {name} {rate} Hz, needs {need}: setting failed: {err}");
                    ok = false;
                }
            },
            Err(err) => println!("vc4d: mode5: {what}: clock {name} (firmware id {id}) not read: {err}"),
        }
    }
    ok.then_some(set)
}

/// Puts the clocks `clocks` raised back to their old rates.
fn restore_clocks(set: &[(u32, u32)]) {
    let Ok(fw) = Firmware::open() else { return };
    for &(id, rate) in set {
        match fw.set_clock_rate(id, rate) {
            Ok(now) => println!("vc4d: mode5: restore: clock id {id} back to {rate} Hz, now {now}"),
            Err(err) => println!("vc4d: mode5: restore: clock id {id} not set back: {err}"),
        }
    }
}

/// Step 4. `same` is the firmware's mode as vc4d computed it (step 2
/// compared it equal). Returns true when the screen stays at 720p.
pub fn switch(fdt: &Fdt, hvs: &Hvs, ch: usize, same: &Same, after: After) -> bool {
    switch_to(fdt, hvs, ch, &same.timing, &P720, "720p", after)
}

/// The opt-out of the native mode: VC4D_MODE=firmware or
/// /etc/vc4d-mode-firmware keeps the firmware's mode (vc4d#66).
pub fn native_wanted() -> bool {
    !(std::env::var("VC4D_MODE").is_ok_and(|v| v == "firmware") || std::path::Path::new("/etc/vc4d-mode-firmware").exists())
}

/// The firmware's mode as HDMI0's timing registers hold it; the pixel
/// clock from the HVS channel's frame rate (four counts a frame on the
/// HVS5), else the encoder's.
pub fn firmware_timing(fdt: &Fdt, hvs: &Hvs, ch: usize) -> Option<Timing> {
    let b = Blocks::open(fdt)?;
    let h = vc4_mode::HdmiTiming {
        horza: b.hdmi.rd(0x0e4),
        horzb: b.hdmi.rd(0x0e8),
        verta0: b.hdmi.rd(0x0ec),
        vertb0: b.hdmi.rd(0x0f0),
        verta1: b.hdmi.rd(0x0f4),
        vertb1: b.hdmi.rd(0x0f8),
    };
    let (hd_fps, hvs_fps) = measure(&b, hvs, ch);
    let hz = if hvs_fps >= 4 * 20 { (hvs_fps + 2) / 4 } else { hd_fps };
    if !(20..=250).contains(&hz) {
        println!("vc4d: mode5: native: the firmware's frame rate not measured ({hvs_fps} HVS counts/s, {hd_fps} encoder frames/s)");
        return None;
    }
    let mut t = vc4_mode::timing_from_hdmi_bcm2711(&h, 0);
    t.pixel_khz = vc4_mode::pixel_khz_at(&t, hz);
    Some(t)
}

/// The highest pixel clock vc4d drives on HDMI0: HDMI 1.4's 297 MHz
/// (3840x2160 at 30 Hz). Above that needs scrambling (HDMI 2.0, SCDC),
/// which vc4d does not set up.
const NATIVE_MAX_KHZ: u32 = 297_000;

/// vc4d#66: the monitor's preferred mode (the EDID's first detailed
/// timing) instead of the firmware's, kept. Nothing changes when the
/// firmware already shows that size at that rate. Returns true when the
/// screen changed mode.
pub fn native(fdt: &Fdt, hvs: &Hvs, ch: usize, edid: &vc4_edid::Edid) -> bool {
    let Some(want) = edid.preferred().copied() else {
        println!("vc4d: mode5: native: no preferred mode in the EDID, the firmware's mode stays");
        return false;
    };
    let name = |t: &Timing| format!("{}x{}@{}", t.hactive, t.vactive, t.refresh_mhz().div_ceil(1000));
    let Some(fw_t) = firmware_timing(fdt, hvs, ch) else {
        println!("vc4d: mode5: native: the firmware's mode not read, it stays");
        return false;
    };
    let same_rate = fw_t.refresh_mhz().abs_diff(want.refresh_mhz()) <= 1000;
    if fw_t.hactive == want.hactive && fw_t.vactive == want.vactive && same_rate {
        println!("vc4d: mode5: native: the firmware's {} is the monitor's preferred mode, kept", name(&fw_t));
        return false;
    }
    if want.interlaced {
        println!("vc4d: mode5: native: the preferred {} is interlaced, the firmware's {} stays", name(&want), name(&fw_t));
        return false;
    }
    if want.pixel_khz > NATIVE_MAX_KHZ {
        println!(
            "vc4d: mode5: native: the preferred {} needs {} kHz, above {NATIVE_MAX_KHZ} (no HDMI 2.0 scrambling), the firmware's {} stays",
            name(&want),
            want.pixel_khz,
            name(&fw_t)
        );
        return false;
    }
    println!("vc4d: mode5: native: the firmware shows {}, the monitor prefers {}", name(&fw_t), name(&want));
    switch_to(fdt, hvs, ch, &fw_t, &want, "native", After::Keep)
}

/// From the firmware's mode `fw_t` to `t`; `what` names it in the log.
/// Returns true when the screen stays at `t`.
fn switch_to(fdt: &Fdt, hvs: &Hvs, ch: usize, fw_t: &Timing, t: &Timing, what: &str, after: After) -> bool {
    let fw_t = *fw_t;
    let t = *t;
    let tmds = u64::from(t.pixel_khz) * 1000;
    println!(
        "vc4d: mode5: {what}: from the firmware's {}x{}@{} to {}x{}@{} on channel {ch} ({after:?})",
        fw_t.hactive,
        fw_t.vactive,
        fw_t.refresh_mhz().div_ceil(1000),
        t.hactive,
        t.vactive,
        t.refresh_mhz().div_ceil(1000)
    );
    let (Ok(pv), Ok(h)) = (vc4_mode::pv_bcm2711(&t), vc4_mode::hdmi_timing_bcm2711(&t)) else {
        println!("vc4d: mode5: {what}: skipped, the mode does not fit the registers");
        return false;
    };
    let Some(b) = Blocks::open(fdt) else {
        println!("vc4d: mode5: {what}: skipped, HDMI0 regions not mapped");
        return false;
    };
    let saved = save(&b, hvs, ch);
    // Read only: the PHY values vc4d would write for the firmware's own
    // rate, next to the firmware's.
    let fw_phy = vc4_mode::phy5(u64::from(fw_t.pixel_khz) * 1000);
    let ours = vc4_mode::phy5_result(&fw_phy, |r, o| {
        saved.phy.iter().find(|p| p.0 == r && p.1 == o).map_or(0, |p| p.3)
    });
    let mut phy_same = 0;
    for (&(_, _, name, firmware), &(_, _, _, value)) in saved.phy.iter().zip(ours.iter()) {
        phy_same += usize::from(value == firmware);
        println!(
            "vc4d: mode5: phy({}) {name:<9} ours {value:#010x} firmware {firmware:#010x}{}",
            fw_t.vactive,
            if value == firmware { "" } else { "  DIFFERENT" }
        );
    }
    println!("vc4d: mode5: phy({}): {phy_same} of {} registers equal the firmware's", fw_t.vactive, ours.len());
    let Some(raised) = clocks(tmds, what) else {
        println!("vc4d: mode5: {what}: skipped, the HDMI clocks are too slow");
        return false;
    };
    let (hd_fps, hvs_fps) = measure(&b, hvs, ch);
    println!(
        "vc4d: mode5: before: {hvs_fps} HVS frames/s, {hd_fps} encoder frames/s (frame count {:#010x}, VID_CTL {:#010x})",
        b.hd.rd(HD_FRAME_COUNT),
        b.hd.rd(HD_VID_CTL)
    );
    let scdc_before = match scdc(fdt) {
        Ok((version, f)) => {
            println!("vc4d: mode5: before: SCDC version {version} status {f:#04x}: {}", scdc_text(f));
            Some(f)
        }
        Err(err) => {
            println!("vc4d: mode5: before: no SCDC ({err})");
            None
        }
    };
    let base = Base { hz: fw_t.refresh_mhz().div_ceil(1000), hd_fps, hvs_fps, scdc: scdc_before };
    // The firmware's picture, its top left 1280x720, while the switch is
    // checked; vc4d's own list replaces it when it takes over.
    let first = hvs::decode_list(hvs.generation(), &hvs.read_list(saved.hvs_list, 32)).into_iter().next();
    let list = match first {
        Some(p) => hvs.list(&[Plane {
            bus: p.bus,
            pitch: p.pitch,
            x: 0,
            y: 0,
            width: t.hactive.min(p.width),
            height: t.vactive.min(p.height),
            alpha: false,
            scale: None,
            yuv: None,
        }]),
        None => hvs.list(&[]),
    };
    hvs.write_dlist(SWITCH_LIST, &list);
    let target = Target::Mode { t: &t, pv, hdmi: vc4_mode::hdmi_bcm2711_regs(&h), phy: vc4_mode::phy5(tmds) };
    println!("vc4d: mode5: {what}: switching (screen blank for a moment)");
    apply(&b, hvs, ch, &target, &fw_t);
    let hw = Hw { b: &b, hvs, ch, fdt };
    let good = verify(hw, &target, &t, &base, what);
    let restore = |why: &str| {
        println!("vc4d: mode5: restore: {why}, back to the firmware's mode");
        let fw = Target::Firmware(&saved);
        apply(&b, hvs, ch, &fw, &t);
        restore_clocks(&raised);
        verify(hw, &fw, &fw_t, &base, "restore")
    };
    if !good {
        restore(&format!("{what} failed its checks"));
        return false;
    }
    match after {
        After::Keep => {
            println!("vc4d: mode5: {what}: kept, the desktop starts at {}x{}", t.hactive, t.vactive);
            true
        }
        After::Restore(secs) => {
            println!("vc4d: mode5: {what}: holding for {secs} s");
            thread::sleep(Duration::from_secs(secs));
            restore(&format!("{secs} s are over"));
            false
        }
    }
}


/// The first plane of the list at `from`, cut to `t`, as a list at `to`.
fn cut_list(hvs: &Hvs, from: usize, to: usize, t: &Timing) {
    let first = hvs::decode_list(hvs.generation(), &hvs.read_list(from, 32)).into_iter().next();
    let list = match first {
        Some(p) => hvs.list(&[Plane {
            bus: p.bus,
            pitch: p.pitch,
            x: 0,
            y: 0,
            width: t.hactive.min(p.width),
            height: t.vactive.min(p.height),
            alpha: false,
            scale: None,
            yuv: None,
        }]),
        None => hvs.list(&[]),
    };
    hvs.write_dlist(to, &list);
}

/// The registers for `t`, or why vc4d cannot drive it.
fn mode_target(t: &Timing) -> Result<Target<'_>, String> {
    if t.interlaced {
        return Err("interlaced".into());
    }
    if t.pixel_khz > NATIVE_MAX_KHZ {
        return Err(format!("{} kHz pixel clock, above {NATIVE_MAX_KHZ} (no HDMI 2.0 scrambling)", t.pixel_khz));
    }
    let pv = vc4_mode::pv_bcm2711(t).map_err(|e| format!("pixel valve: {e:?}"))?;
    let h = vc4_mode::hdmi_timing_bcm2711(t).map_err(|e| format!("HDMI timing: {e:?}"))?;
    let tmds = u64::from(t.pixel_khz) * 1000;
    Ok(Target::Mode { t, pv, hdmi: vc4_mode::hdmi_bcm2711_regs(&h), phy: vc4_mode::phy5(tmds) })
}

/// Mode changes while vc4d runs (/scheme/displaymode, redox-rpi#671 and
/// #824): from the mode vc4d found on the screen when the first change
/// came (the firmware's, or the native one) to a CEA-861 mode and back,
/// with the checks and the way back of switch_to().
pub struct Live {
    b: Blocks,
    ch: usize,
    /// The mode found at the first change, its registers and list.
    saved: Saved,
    fw_t: Timing,
    base: Base,
    /// Clocks raised for a mode, with their old rates.
    raised: Vec<(u32, u32)>,
    /// The mode set now; None: the one found.
    now: Option<Timing>,
}

impl Live {
    /// Reads what changes need; writes nothing. `fw_list` is the list with
    /// the picture of the mode found (the adapter's firmware list).
    pub fn open(fdt: &Fdt, hvs: &Hvs, ch: usize, fw_list: usize) -> Result<Live, String> {
        let fw_t = firmware_timing(fdt, hvs, ch).ok_or("the mode on the screen could not be read")?;
        let b = Blocks::open(fdt).ok_or("HDMI0 regions not mapped")?;
        let mut saved = save(&b, hvs, ch);
        saved.hvs_list = fw_list;
        let (hd_fps, hvs_fps) = measure(&b, hvs, ch);
        if hd_fps == 0 || hvs_fps == 0 {
            return Err("the frame counters do not run".into());
        }
        let scdc = scdc(fdt).ok().map(|(_, f)| f);
        let base = Base { hz: fw_t.refresh_mhz().div_ceil(1000), hd_fps, hvs_fps, scdc };
        println!(
            "vc4d: mode5: live: found {}x{}@{}, {hvs_fps} HVS counts/s, {hd_fps} encoder frames/s",
            fw_t.hactive,
            fw_t.vactive,
            base.hz
        );
        Ok(Live { b, ch, saved, fw_t, base, raised: Vec::new(), now: None })
    }

    /// The list with the picture of the mode found, in the mode set now.
    pub fn firmware_list(&self) -> usize {
        match self.now {
            None => self.saved.hvs_list,
            Some(_) => FIRMWARE_CUT_LIST,
        }
    }

    /// The timing for `mode`: None is the mode found.
    fn timing(&self, mode: &vc4_edid::Mode) -> Result<Option<Timing>, String> {
        let t = &self.fw_t;
        if (t.hactive, t.vactive, t.refresh_mhz().div_ceil(1000)) == (mode.width, mode.height, mode.hz) {
            return Ok(None);
        }
        vc4_mode::cea_mode(mode).map(|(_, t)| Some(t)).ok_or_else(|| "vc4d has no timing for this mode".into())
    }

    /// Sets the mode and checks it. If a check fails, the mode before it
    /// is set again and the reason returned. Until the caller writes its
    /// next display list, the screen shows the bottom plane, cut to the
    /// mode.
    pub fn set(&mut self, fdt: &Fdt, hvs: &Hvs, mode: &vc4_edid::Mode, what: &str) -> Result<(), String> {
        let (from, to) = (self.now, self.timing(mode)?);
        if to == from {
            return Ok(());
        }
        let ch = self.ch;
        let old_t = from.unwrap_or(self.fw_t);
        let new_t = to.unwrap_or(self.fw_t);
        let new = match &to {
            Some(t) => mode_target(t)?,
            None => Target::Firmware(&self.saved),
        };
        let old = match &from {
            Some(t) => mode_target(t)?,
            None => Target::Firmware(&self.saved),
        };
        let hz = |t: &Timing| t.refresh_mhz().div_ceil(1000);
        if to.is_some() {
            let more = clocks(u64::from(new_t.pixel_khz) * 1000, what).ok_or("the HDMI clocks are too slow")?;
            self.raised.extend(more);
        }
        let before = hvs.list_start(ch);
        cut_list(hvs, before, SWITCH_LIST, &new_t);
        println!(
            "vc4d: mode5: {what}: {}x{}@{} to {}x{}@{}, switching (screen blank for a moment)",
            old_t.hactive,
            old_t.vactive,
            hz(&old_t),
            new_t.hactive,
            new_t.vactive,
            hz(&new_t)
        );
        // A mode: the cut list; the mode found: its own list.
        apply(&self.b, hvs, ch, &new, &old_t);
        let hw = Hw { b: &self.b, hvs, ch, fdt };
        if !verify(hw, &new, &new_t, &self.base, what) {
            println!("vc4d: mode5: restore: {what} failed its checks, back to the mode before");
            apply(&self.b, hvs, ch, &old, &new_t);
            hvs.set_list_start(ch, before);
            verify(hw, &old, &old_t, &self.base, "restore");
            return Err(format!("{what} failed its checks (the log names them)"));
        }
        if to.is_none() {
            restore_clocks(&self.raised);
            self.raised.clear();
        } else {
            cut_list(hvs, self.saved.hvs_list, FIRMWARE_CUT_LIST, &new_t);
        }
        println!("vc4d: mode5: {what}: PASS");
        self.now = to;
        Ok(())
    }
}
