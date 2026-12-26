// SPDX-License-Identifier: GPL-2.0-only
//
// redox-rpi#824 step 2: a real mode change on the BCM2837 (Pi 3, Zero 2 W),
// from the firmware's mode to another CEA-861 mode (vc4_mode::cea_mode()),
// with the way back built in. The opt-in for 1280x720 at 60 Hz at the start
// is the BCM2711's (mode720.rs): VC4D_MODE=720p or /etc/vc4d-mode-720p.
//
// The firmware keeps the encoder set up; vc4d changes what depends on the
// mode, in the order of Linux's vc4_crtc.c and vc4_hdmi.c:
//   AVI packet off (it names the mode to the monitor),
//   pixel valve 2 off and its FIFO emptied, HDMI PHY in reset,
//   HVS channel reset, new size and a display list for it,
//   pixel clock: PLLH_PIX, the divider after PLLH (clk-bcm2835.c),
//   HDMI PHY out of reset (vc4_hdmi_phy_init()),
//   HDMI timing, pixel valve 2 timing, valve and video on,
//   HDMI FIFO recentred, AVI packet for the new mode on.
// PLLH itself keeps running: 148.5 and 74.25 MHz are its rate for 1080p60
// divided by 1 and 2. Modes whose pixel clock is no such part of the rate
// cannot be set.
//
// The checks are the BCM2711's without SCDC (HDMI 2.0 only): every register
// reads back, the encoder and the HVS channel count frames at the expected
// rate, no HVS error, the packet scheduler is active, the FIFO recentres,
// the monitor still answers with its EDID. A failed check restores the
// firmware's values at once.

use std::thread;
use std::time::{Duration, Instant};

use fdt::Fdt;
use vc4_edid::{Mode, Timing};
use vc4_mode::{Pv, Step, PACKET_WORDS};

use crate::hvs::{self, Hvs, Plane};
use crate::mode::{self, Same};
use crate::mode720::{frame_ms, After, Regs};

/// Where the display lists for a switch go: above the adapter's slots and
/// the filter kernel (0xa00), as a switch also happens while they are used.
const SWITCH_LIST: usize = 0xa40;
/// The firmware's picture cut to the mode, for when no client has one.
const FIRMWARE_CUT_LIST: usize = 0xa80;

// HDMI core.
const FIFO_CTL: usize = 0x05c;
const RAM_PACKET_CONFIG: usize = 0x0a0;
const RAM_PACKET_STATUS: usize = 0x0a4;
const SCHEDULER_CONTROL: usize = 0x0c0;
const TX_PHY_RESET_CTL: usize = 0x2c0;
const PACKET_AVI: u32 = 1 << 2;
const PACKET_AVI_START: usize = 0x400 + 2 * 0x24;
const FIFO_CTL_RECENTER: u32 = 1 << 6;
const FIFO_CTL_RECENTER_DONE: u32 = 1 << 14;
const FIFO_VALID_WRITE_MASK: u32 = 0xefff;
const SCHEDULER_HDMI_ACTIVE: u32 = 1 << 1;
const PHY_IN_RESET: u32 = 0xf << 16;
// The "hd" block.
const HD_BUS_ADDR: usize = 0x7e80_8000;
const HD_SIZE: usize = 0x1000;
const HD_FRAME_COUNT: usize = 0x068;
// Clock manager and its analogue part.
const CM_PLLH: usize = 0x110;
const CM_PLLH_LOADPIX: u32 = 1 << 0;
const A2W_BUS_ADDR: usize = 0x7e10_2000;
const A2W_SIZE: usize = 0x1000;
const A2W_PLLH_ANA1: usize = 0x074;
const A2W_PLLH_CTRL: usize = 0x160;
const A2W_PLLH_FRAC: usize = 0x260;
const A2W_PLLH_PIX: usize = 0x560;
const CM_PASSWORD: u32 = 0x5a00_0000;
/// SCALER_DISPCTRLX: reset the channel (vc4_hvs_init_channel()).
const DISPCTRLX_RESET: u32 = 1 << 30;

struct Blocks {
    pv: Regs,
    hdmi: Regs,
    hd: Regs,
    cm: Regs,
    a2w: Regs,
}

impl Blocks {
    fn open(fdt: Option<&Fdt>) -> Option<Blocks> {
        let map = |bus, size, what| mode::map(fdt, bus, size, common::Prot::RW, what).map(Regs);
        Some(Blocks {
            pv: map(mode::PV2_BUS_ADDR, mode::PV_SIZE, "pixel valve 2")?,
            hdmi: map(mode::HDMI_BUS_ADDR, mode::HDMI_SIZE, "the HDMI core")?,
            hd: map(HD_BUS_ADDR, HD_SIZE, "the HD block")?,
            cm: map(mode::CM_BUS_ADDR, mode::CM_SIZE, "the clock manager")?,
            a2w: map(A2W_BUS_ADDR, A2W_SIZE, "the PLL registers")?,
        })
    }

    fn avi(&self) -> [u32; PACKET_WORDS] {
        std::array::from_fn(|i| self.hdmi.rd(PACKET_AVI_START + 4 * i))
    }

    /// Stops sending the AVI packet; true once the encoder has let go of it
    /// (vc4_hdmi_stop_packet()).
    fn stop_avi(&self) -> bool {
        self.hdmi.wr(RAM_PACKET_CONFIG, self.hdmi.rd(RAM_PACKET_CONFIG) & !PACKET_AVI);
        wait_for(100, || self.hdmi.rd(RAM_PACKET_STATUS) & PACKET_AVI == 0)
    }

    /// The pixel clock's divider (bcm2835_pll_divider_set_rate()).
    fn set_pix_div(&self, div: u32) {
        self.a2w.wr(A2W_PLLH_PIX, CM_PASSWORD | div);
        let cm = self.cm.rd(CM_PLLH) & 0x00ff_ffff;
        self.cm.wr(CM_PLLH, CM_PASSWORD | cm | CM_PLLH_LOADPIX);
        self.cm.wr(CM_PLLH, CM_PASSWORD | cm & !CM_PLLH_LOADPIX);
    }
}

fn wait_for(ms: u64, done: impl Fn() -> bool) -> bool {
    let start = Instant::now();
    loop {
        if done() {
            return true;
        }
        if start.elapsed() > Duration::from_millis(ms) {
            return false;
        }
        thread::sleep(Duration::from_millis(1));
    }
}

/// What one change writes: a mode as computed, or what the firmware had.
struct Target {
    t: Timing,
    pv: Pv,
    hdmi: [(usize, &'static str, u32); 6],
    pix_div: u32,
    /// None: the firmware sends no valid AVI packet (a DVI monitor).
    avi: Option<[u32; PACKET_WORDS]>,
    hvs_ctrl: u32,
}

/// The change itself, with the display list at `list`. `now` is the mode on
/// the screen before it.
fn apply(b: &Blocks, hvs: &Hvs, ch: usize, target: &Target, list: usize, now: &Timing) {
    if target.avi.is_some() && !b.stop_avi() {
        println!("vc4d: mode4: the encoder still sends the AVI packet");
    }
    let steps = vc4_mode::mode_program_regs(&target.pv, Some(&target.hdmi));
    let split = steps.iter().position(|s| matches!(s, Step::Hdmi(..))).unwrap_or(steps.len());
    let run = |step: &Step, t: &Timing| match *step {
        Step::Write(offset, _, value) => b.pv.wr(offset, value),
        Step::Hdmi(offset, _, value) => b.hdmi.wr(offset, value),
        Step::WaitFrames(n) => thread::sleep(Duration::from_millis(frame_ms(t) * u64::from(n))),
    };
    for step in &steps[..split] {
        run(step, now);
    }
    // The valve is off: nothing pulls from the HVS channel or feeds the
    // encoder.
    b.hdmi.wr(TX_PHY_RESET_CTL, PHY_IN_RESET);
    hvs.set_channel_ctrl(ch, 0);
    hvs.set_channel_ctrl(ch, DISPCTRLX_RESET);
    hvs.set_channel_ctrl(ch, 0);
    hvs.set_list_start(ch, list);
    hvs.set_channel_ctrl(ch, target.hvs_ctrl);
    b.set_pix_div(target.pix_div);
    thread::sleep(Duration::from_millis(1));
    b.hdmi.wr(TX_PHY_RESET_CTL, 0);
    for step in &steps[split..] {
        run(step, &target.t);
    }
    recenter(b);
    if let Some(avi) = &target.avi {
        for (i, &word) in avi.iter().enumerate() {
            b.hdmi.wr(PACKET_AVI_START + 4 * i, word);
        }
        b.hdmi.wr(RAM_PACKET_CONFIG, b.hdmi.rd(RAM_PACKET_CONFIG) | PACKET_AVI);
    }
}

/// vc4_hdmi_recenter_fifo().
fn recenter(b: &Blocks) {
    let drift = b.hdmi.rd(FIFO_CTL) & FIFO_VALID_WRITE_MASK;
    for _ in 0..2 {
        b.hdmi.wr(FIFO_CTL, drift & !FIFO_CTL_RECENTER);
        b.hdmi.wr(FIFO_CTL, drift | FIFO_CTL_RECENTER);
        thread::sleep(Duration::from_millis(1));
    }
    wait_for(20, || b.hdmi.rd(FIFO_CTL) & FIFO_CTL_RECENTER_DONE != 0);
}

/// Counts over one second: the encoder's frames and the HVS channel's (6
/// bits, sampled often enough not to wrap).
fn measure(b: &Blocks, hvs: &Hvs, ch: usize) -> (u32, u32) {
    let first = b.hd.rd(HD_FRAME_COUNT);
    let mut last = hvs.frame_count(ch);
    let mut frames = 0;
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(1) {
        thread::sleep(Duration::from_millis(5));
        let now = hvs.frame_count(ch);
        frames += now.wrapping_sub(last) & 0x3f;
        last = now;
    }
    (b.hd.rd(HD_FRAME_COUNT).wrapping_sub(first), frames)
}

/// The checks without a person; the first failure if any. `expected` are
/// the encoder's and the HVS channel's counts per second.
fn verify(
    b: &Blocks,
    hvs: &Hvs,
    ch: usize,
    fdt: Option<&Fdt>,
    target: &Target,
    expected: (u32, u32),
    what: &str,
) -> Result<(), String> {
    let mut first = Ok(());
    let mut fail = |why: String| {
        println!("vc4d: mode4: {what}: check FAILED: {why}");
        if first.is_ok() {
            first = Err(why);
        }
    };
    // 1. Read-back.
    for (offset, name, value) in target.pv.regs() {
        let got = b.pv.rd(offset);
        if got != value & vc4_mode::readback_mask(offset) {
            fail(format!("pv2 {name} wrote {value:#010x} reads {got:#010x}"));
        }
    }
    for (offset, name, value) in target.hdmi {
        let got = b.hdmi.rd(offset);
        if got != value {
            fail(format!("hdmi {name} wrote {value:#010x} reads {got:#010x}"));
        }
    }
    let div = b.a2w.rd(A2W_PLLH_PIX) & 0x1ff;
    if div != target.pix_div {
        fail(format!("PLLH_PIX wrote {} reads {div}", target.pix_div));
    }
    if let Some(avi) = target.avi {
        if b.avi() != avi {
            fail(format!("AVI packet wrote {avi:08x?} reads {:08x?}", b.avi()));
        }
    }
    let size = hvs.channel(ch).map(|c| (c.width, c.height));
    if size != Some((target.t.hactive, target.t.vactive)) {
        fail(format!("HVS channel {ch} is {size:?}, not {}x{}", target.t.hactive, target.t.vactive));
    }
    // 2. Frames per second: they follow the pixel clock and the timing.
    thread::sleep(Duration::from_millis(300));
    hvs.clear_errors(ch);
    let (hd_fps, hvs_fps) = measure(b, hvs, ch);
    println!(
        "vc4d: mode4: {what}: {hvs_fps} HVS counts/s (expected {}), {hd_fps} encoder frames/s (expected {})",
        expected.1, expected.0
    );
    let near = |fps: u32, e: u32| fps.abs_diff(e) <= (e / 25).max(2);
    if !near(hvs_fps, expected.1) {
        fail(format!("the HVS channel counts {hvs_fps}/s, expected {}", expected.1));
    }
    if !near(hd_fps, expected.0) {
        fail(format!("the encoder counts {hd_fps} frames/s, expected {}", expected.0));
    }
    let errors = hvs.errors(ch);
    if !errors.is_empty() {
        fail(format!("HVS errors on channel {ch}: {}", errors.join(" ")));
    }
    // 3. Encoder status.
    let sched = b.hdmi.rd(SCHEDULER_CONTROL);
    if sched & SCHEDULER_HDMI_ACTIVE == 0 {
        fail(format!("packet scheduler not active (SCHEDULER_CONTROL {sched:#010x})"));
    }
    let fifo = b.hdmi.rd(FIFO_CTL);
    if fifo & FIFO_CTL_RECENTER_DONE == 0 {
        fail(format!("HDMI FIFO not recentred (FIFO_CTL {fifo:#010x})"));
    }
    let (config, status) = (b.hdmi.rd(RAM_PACKET_CONFIG), b.hdmi.rd(RAM_PACKET_STATUS));
    if target.avi.is_some() && status & PACKET_AVI == 0 {
        fail(format!("the AVI packet is not sent (RAM_PACKET_STATUS {status:#010x})"));
    }
    println!(
        "vc4d: mode4: {what}: SCHEDULER_CONTROL {sched:#010x} FIFO_CTL {fifo:#010x} RAM_PACKET_CONFIG {config:#010x} STATUS {status:#010x} PLLH_PIX {div}"
    );
    // 4. The monitor on DDC.
    let mut block = [0u8; 128];
    let _bus = vc4_ddcbus::lock();
    match vc4_ddcbus::bsc::Ddc::open(fdt).and_then(|ddc| ddc.read_edid(0, &mut block)) {
        Ok(()) if vc4_edid::checksum(&block) == 0 => println!("vc4d: mode4: {what}: EDID still answers, checksum good"),
        Ok(()) => fail("EDID checksum bad after the change".into()),
        Err(err) => fail(format!("EDID no longer answers: {err}")),
    }
    println!("vc4d: mode4: {what}: {}", if first.is_ok() { "PASS" } else { "FAILED" });
    first
}

/// 1280x720 at 60 Hz, the mode of the opt-in at the start.
const P720: Mode = Mode { width: 1280, height: 720, hz: 60, interlaced: false };

/// Everything for changes between the firmware's mode and others.
pub struct Switch {
    b: Blocks,
    ch: usize,
    fw: Target,
    /// The other modes, by CEA-861 number.
    others: Vec<(u8, Target)>,
    /// The one on the screen; None: the firmware's mode.
    now: Option<u8>,
    /// The firmware's display list.
    fw_list: usize,
    /// Frames per second in the firmware's mode: encoder, HVS channel.
    rates: (u32, u32),
}

/// The first plane of the list at `from`, cut to the mode's size, as a
/// list at `to`.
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

impl Switch {
    /// Reads what a change needs while the firmware's mode is on the
    /// screen; writes no mode register. `same` is that mode as vc4d
    /// computed it, compared equal; `fw_list` is the firmware's list.
    pub fn open(fdt: Option<&Fdt>, hvs: &Hvs, ch: usize, same: &Same, fw_list: usize) -> Result<Switch, String> {
        let fw_t = same.timing;
        // `same.hdmi` also says that the HSM clock runs: without it, reading
        // the HDMI core can hang the bus.
        let fw_hdmi = same.hdmi.ok_or("the HDMI core's timing is not the firmware's mode, or its clock is off")?;
        let b = Blocks::open(fdt).ok_or("registers not mapped")?;
        let fw_div = b.a2w.rd(A2W_PLLH_PIX) & 0x1ff;
        let pll = vc4_mode::pllh_hz(b.a2w.rd(A2W_PLLH_CTRL), b.a2w.rd(A2W_PLLH_FRAC), b.a2w.rd(A2W_PLLH_ANA1)).unwrap_or(0);
        let div = |t: &Timing| vc4_mode::pllh_pix_div(pll, u64::from(t.pixel_khz) * 1000);
        println!("vc4d: mode4: PLLH {pll} Hz, PLLH_PIX {fw_div}");
        if div(&fw_t) != Some(fw_div) {
            return Err("PLLH does not give the firmware's pixel clock as vc4d computes it".into());
        }
        let fw_avi = b.avi();
        let sent = b.hdmi.rd(RAM_PACKET_CONFIG) & PACKET_AVI != 0;
        let avi = |vic| if sent { vc4_mode::avi_with_vic(&fw_avi, vic) } else { None };
        println!("vc4d: mode4: AVI packet {fw_avi:08x?}, {}", if avi(0).is_some() { "valid" } else { "not sent or not valid, left alone" });
        let rates = measure(&b, hvs, ch);
        println!("vc4d: mode4: before: {} HVS counts/s, {} encoder frames/s", rates.1, rates.0);
        if rates.0 == 0 || rates.1 == 0 {
            return Err("the frame counters do not run".into());
        }
        let fw = Target {
            t: fw_t,
            pv: same.pv,
            hdmi: fw_hdmi.regs(),
            pix_div: fw_div,
            avi: avi(0).map(|_| fw_avi),
            hvs_ctrl: hvs.channel_ctrl(ch),
        };
        let others = vc4_mode::CEA_MODES
            .into_iter()
            .filter_map(|(vic, t)| {
                let (pv, h, pix_div) = (vc4_mode::pv2(&t).ok()?, vc4_mode::hdmi_timing(&t).ok()?, div(&t)?);
                let hvs_ctrl = hvs.channel_ctrl_sized(ch, t.hactive, t.vactive);
                Some((vic, Target { t, pv, hdmi: h.regs(), pix_div, avi: avi(vic), hvs_ctrl }))
            })
            .collect();
        Ok(Switch { b, ch, fw, others, now: None, fw_list, rates })
    }

    /// None: the mode's pixel clock is no part of PLLH's rate.
    fn target(&self, vic: Option<u8>) -> Option<&Target> {
        match vic {
            None => Some(&self.fw),
            Some(vic) => self.others.iter().find(|o| o.0 == vic).map(|o| &o.1),
        }
    }

    /// The number of a mode for target(): None is the firmware's.
    fn number(&self, mode: &Mode) -> Result<Option<u8>, String> {
        let t = &self.fw.t;
        if (t.hactive, t.vactive, (t.refresh_mhz() + 500) / 1000) == (mode.width, mode.height, mode.hz) {
            return Ok(None);
        }
        vc4_mode::cea_mode(mode).map(|(vic, _)| Some(vic)).ok_or_else(|| "vc4d has no timing for this mode".into())
    }

    /// The list with the firmware's picture in the mode set now.
    pub fn firmware_list(&self) -> usize {
        match self.now {
            None => self.fw_list,
            Some(_) => FIRMWARE_CUT_LIST,
        }
    }

    /// Sets the mode and checks it. If a check fails, the mode before it is
    /// set again and the reason returned. Until the caller writes its next
    /// display list, the screen shows the bottom plane, cut to the mode.
    pub fn set(&mut self, fdt: Option<&Fdt>, hvs: &Hvs, mode: &Mode, what: &str) -> Result<(), String> {
        let (from, to) = (self.now, self.number(mode)?);
        if to == from {
            return Ok(());
        }
        let ch = self.ch;
        let hz = |t: &Timing| t.refresh_mhz().div_ceil(1000).max(1);
        let expected = |t: &Timing| {
            let scaled = |count: u32| count * hz(t) / hz(&self.fw.t);
            (scaled(self.rates.0), scaled(self.rates.1))
        };
        let (Some(new), Some(old)) = (self.target(to), self.target(from)) else {
            return Err("its pixel clock needs another PLLH rate".into());
        };
        let before = hvs.list_start(ch);
        cut_list(hvs, before, SWITCH_LIST, &new.t);
        println!(
            "vc4d: mode4: {what}: {}x{}@{} to {}x{}@{}, switching (screen blank for a moment)",
            old.t.hactive,
            old.t.vactive,
            hz(&old.t),
            new.t.hactive,
            new.t.vactive,
            hz(&new.t)
        );
        apply(&self.b, hvs, ch, new, SWITCH_LIST, &old.t);
        if let Err(why) = verify(&self.b, hvs, ch, fdt, new, expected(&new.t), what) {
            println!("vc4d: mode4: restore: {what} failed its checks, back to the mode before");
            apply(&self.b, hvs, ch, old, before, &new.t);
            let _ = verify(&self.b, hvs, ch, fdt, old, expected(&old.t), "restore");
            return Err(why);
        }
        // Only now: until the change, `before` can be this very list.
        cut_list(hvs, self.fw_list, FIRMWARE_CUT_LIST, &new.t);
        self.now = to;
        Ok(())
    }
}

/// Step 2, at the start (the opt-in): 720p, then back unless kept. Returns
/// the switch for later changes, if this board and mode allow them.
pub fn at_start(fdt: Option<&Fdt>, hvs: &Hvs, ch: usize, same: &Same, after: After) -> Option<Switch> {
    println!(
        "vc4d: mode4: 720p: from the firmware's {}x{}@{} to 1280x720@60 on channel {ch} ({after:?})",
        same.timing.hactive,
        same.timing.vactive,
        same.timing.refresh_mhz() / 1000
    );
    let mut switch = match Switch::open(fdt, hvs, ch, same, hvs.list_start(ch)) {
        Ok(switch) => switch,
        Err(why) => {
            println!("vc4d: mode4: 720p: skipped, {why}");
            return None;
        }
    };
    if switch.set(fdt, hvs, &P720, "720p").is_err() {
        return Some(switch);
    }
    match after {
        After::Keep => println!("vc4d: mode4: 720p: kept (keep), the desktop starts at 1280x720"),
        After::Restore(secs) => {
            println!("vc4d: mode4: 720p: holding for {secs} s");
            thread::sleep(Duration::from_secs(secs));
            println!("vc4d: mode4: restore: {secs} s are over, back to the firmware's mode");
            let t = &same.timing;
            let hz = (t.refresh_mhz() + 500) / 1000;
            let firmware = Mode { width: t.hactive, height: t.vactive, hz, interlaced: false };
            let _ = switch.set(fdt, hvs, &firmware, "restore");
        }
    }
    Some(switch)
}
