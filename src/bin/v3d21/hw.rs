// SPDX-License-Identifier: GPL-2.0-only
//
// V3D 2.1 hardware of the BCM2837 (redox-rpi#664): registers, the GRAFX
// power domain as Linux's bcm2835-power drives it, the V3D clock, and
// ERRSTAT. Shared by v3d21probe and the daemon v3d21d (step 3b); each
// binary has its own say() and fail().
#![allow(dead_code)]

use std::fs;
use std::thread;
use std::time::{Duration, Instant};

use crate::{fail, say};


// BCM2837 (bcm2837.dtsi, /soc ranges 0x7e000000 -> 0x3f000000):
// v3d@7ec00000 and the power manager watchdog@7e100000.
pub const V3D_PHYS: usize = 0x3fc0_0000;
pub const PM_PHYS: usize = 0x3f10_0000;
// /soc dma-ranges: bus 0xc0000000 is RAM from 0, through no L2 cache
// alias, as the VideoCore's DMA masters see it (vc4d uses the same offset).
pub const RAM_BUS: u32 = 0xc000_0000;

// drivers/watchdog/bcm2835_wdt.c
pub const PM_RSTC: usize = 0x1c;
pub const PM_WDOG: usize = 0x24;
pub const PM_PASSWORD: u32 = 0x5a00_0000;
pub const PM_WDOG_TIME_SET: u32 = 0x000f_ffff;
pub const PM_RSTC_WRCFG_CLR: u32 = 0xffff_ffcf;
pub const PM_RSTC_WRCFG_FULL_RESET: u32 = 0x0000_0020;
pub const PM_RSTC_RESET: u32 = 0x0000_0102;
pub const PM_GRAFX: usize = 0x10c;
// drivers/pmdomain/bcm/bcm2835-power.c: the GRAFX domain bits.
pub const PM_ENAB: u32 = 1 << 12;
pub const PM_INRUSH_SHIFT: u32 = 13;
pub const PM_INRUSH_MASK: u32 = 3 << PM_INRUSH_SHIFT;
pub const PM_V3DRSTN: u32 = 1 << 6;
pub const PM_ISFUNC: u32 = 1 << 5;
pub const PM_MRDONE: u32 = 1 << 4;
pub const PM_MEMREP: u32 = 1 << 3;
pub const PM_ISPOW: u32 = 1 << 2;
pub const PM_POWOK: u32 = 1 << 1;
pub const PM_POWUP: u32 = 1 << 0;
// The async bridges in front of V3D (watchdog@7e100000 reg "asb",
// 0x7e00a000).
pub const ASB_PHYS: usize = 0x3f00_a000;
pub const ASB_V3D_S_CTRL: usize = 0x08;
pub const ASB_V3D_M_CTRL: usize = 0x0c;
pub const ASB_AXI_BRDG_ID: usize = 0x20;
pub const ASB_REQ_STOP: u32 = 1 << 0;
pub const ASB_ACK: u32 = 1 << 1;
pub const BCM2835_BRDG_ID: u32 = 0x6272_6467;
pub const WATCHDOG_SECS: u32 = 10;

// vc4_regs.h
pub const V3D_IDENT0: usize = 0x000;
pub const V3D_IDENT1: usize = 0x004;
pub const V3D_IDENT2: usize = 0x008;
pub const V3D_L2CACTL: usize = 0x020;
pub const V3D_L2CACTL_L2CCLR: u32 = 1 << 2;
pub const V3D_SLCACTL: usize = 0x024;
pub const V3D_INTCTL: usize = 0x030;
pub const V3D_CT0CS: usize = 0x100;
pub const V3D_CT1CS: usize = 0x104;
pub const V3D_CT0EA: usize = 0x108;
pub const V3D_CT0CA: usize = 0x110;
pub const V3D_PCS: usize = 0x130;
pub const V3D_BFC: usize = 0x134;
pub const V3D_BPCA: usize = 0x300;
pub const V3D_BPCS: usize = 0x304;
pub const V3D_CT1EA: usize = 0x10c;
pub const V3D_CT1CA: usize = 0x114;
pub const V3D_CTRUN: u32 = 1 << 5;
pub const V3D_CTERR: u32 = 1 << 3;
pub const V3D_RFC: usize = 0x138;
pub const V3D_VPACNTL: usize = 0x500;
pub const V3D_VPMBASE: usize = 0x504;
pub const V3D_ERRSTAT: usize = 0xf20;
// vc4_v3d.c: "V3D" and version 2.
pub const V3D_EXPECTED_IDENT0: u32 = (2 << 24) | ((b'D' as u32) << 16) | ((b'3' as u32) << 8) | b'V' as u32;

pub const V3D_POWER: &str = "/scheme/rpi-firmware/v3d_power";

pub struct Regs {
    base: *mut u32,
    name: &'static str,
}

impl Regs {
    pub fn map(phys: usize, size: usize, name: &'static str) -> Regs {
        say(&format!("map {name} at {phys:#x}"));
        let base = unsafe { common::physmap(phys, size, common::Prot::RW, common::MemoryType::DeviceMemory) }
            .unwrap_or_else(|err| fail(&format!("cannot map {name} at {phys:#x}: {err:?}")));
        Regs { base: base as *mut u32, name }
    }

    pub fn read(&self, offset: usize) -> u32 {
        unsafe { self.base.add(offset / 4).read_volatile() }
    }

    pub fn write(&self, offset: usize, value: u32) {
        unsafe { self.base.add(offset / 4).write_volatile(value) }
    }

    pub fn show(&self, offset: usize, what: &str) -> u32 {
        // Printed before the read too: if the read hangs, the log says which.
        say(&format!("read {} {offset:#05x} ({what})", self.name));
        let v = self.read(offset);
        say(&format!("  = {v:#010x}"));
        v
    }
}

/// V3D_ERRSTAT with its set bits named (vc4_regs.h).
pub fn errstat(v: u32) -> String {
    const NAMES: [&str; 16] = [
        "VPAEABB", "VPAERGS", "VPAEBRGL", "VPAERRGL", "VPMEWR", "VPMERR", "VPMERNA", "VPMEWNA",
        "VPMEFNA", "VPMEAS", "VDWE", "VCDE", "VCDI", "VCMRE", "VCMBE", "L2CARE",
    ];
    let set: Vec<&str> = (0..16).filter(|b| v & (1 << b) != 0).map(|b| NAMES[b]).collect();
    format!("{v:#x} ({})", if set.is_empty() { "none".to_string() } else { set.join(" ") })
}


pub fn pm_read(pm: &Regs, reg: usize) -> u32 {
    pm.read(reg) & 0x00ff_ffff
}

pub fn pm_write(pm: &Regs, reg: usize, value: u32) {
    pm.write(reg, PM_PASSWORD | (value & 0x00ff_ffff));
}

/// Polls until `done` or `limit`; true if done.
pub fn poll(limit: Duration, mut done: impl FnMut() -> bool) -> bool {
    let start = Instant::now();
    while !done() {
        if start.elapsed() > limit {
            return done();
        }
        thread::sleep(Duration::from_micros(10));
    }
    true
}

/// bcm2835_power_power_on(PM_GRAFX), then bcm2835_asb_power_on() for V3D.
/// PM power registers around GRAFX (bcm2835-power.c names).
pub fn pm_dump(pm: &Regs, when: &str) {
    let regs = [
        (PM_RSTC, "RSTC"),
        (0x20, "RSTS"),
        (PM_WDOG, "WDOG"),
        (0x100, "GNRIC"),
        (0x104, "AUDIO"),
        (0x108, "IMAGE"),
        (0x10c, "GRAFX"),
        (0x110, "PROC"),
    ];
    let text: Vec<String> = regs.iter().map(|(off, name)| format!("{name} {:#x}", pm_read(pm, *off))).collect();
    say(&format!("PM {when}: {}", text.join(", ")));
}

pub fn grafx_power_on(pm: &Regs, asb: &Regs, hold: u32) -> Result<(), String> {
    let id = asb.show(ASB_AXI_BRDG_ID, "ASB_AXI_BRDG_ID");
    if id != BCM2835_BRDG_ID {
        return Err(format!("bridge id {id:#x}, not \"brdg\" ({BCM2835_BRDG_ID:#x}): wrong address"));
    }
    asb.show(ASB_V3D_M_CTRL, "ASB_V3D_M_CTRL");
    asb.show(ASB_V3D_S_CTRL, "ASB_V3D_S_CTRL");
    let g = pm_read(pm, PM_GRAFX);
    say(&format!(
        "PM_GRAFX {g:#x}: enab {}, powup {}, powok {}, ispow {}, mrdone {}, isfunc {}, V3D reset {}",
        g & PM_ENAB != 0,
        g & PM_POWUP != 0,
        g & PM_POWOK != 0,
        g & PM_ISPOW != 0,
        g & PM_MRDONE != 0,
        g & PM_ISFUNC != 0,
        if g & PM_V3DRSTN != 0 { "released" } else { "asserted" }
    ));
    // "If it was already powered on by the fw, leave it that way."
    if g & PM_POWUP == 0 {
        if g & PM_MEMREP != 0 {
            pm_write(pm, PM_GRAFX, g & !PM_MEMREP);
            say(&format!("MEMREP left from a power off: cleared, PM_GRAFX {:#x}", pm_read(pm, PM_GRAFX)));
        }
        // Pi test 964: on the first try after boot, no inrush step gave
        // POWOK within 1 ms; the next call got it at once. So each step
        // waits 10 ms, and the ramp runs a second time after the switches
        // were open for 10 ms.
        let mut powok = false;
        'ramp: for round in 1..=2 {
            for inrush in 0..=3 {
                let v = (pm_read(pm, PM_GRAFX) & !PM_INRUSH_MASK) | (inrush << PM_INRUSH_SHIFT) | PM_POWUP;
                pm_write(pm, PM_GRAFX, v);
                let start = Instant::now();
                powok = poll(Duration::from_millis(10), || pm_read(pm, PM_GRAFX) & PM_POWOK != 0);
                say(&format!(
                    "POWUP round {round}, inrush step {inrush}: PM_GRAFX {:#x}, power ok {powok} after {} us",
                    pm_read(pm, PM_GRAFX),
                    start.elapsed().as_micros()
                ));
                if powok {
                    break 'ramp;
                }
            }
            pm_write(pm, PM_GRAFX, pm_read(pm, PM_GRAFX) & !PM_POWUP);
            thread::sleep(Duration::from_millis(10));
        }
        if !powok && hold > 0 {
            pm_write(pm, PM_GRAFX, pm_read(pm, PM_GRAFX) | (3 << PM_INRUSH_SHIFT) | PM_POWUP);
            let start = Instant::now();
            powok = poll(Duration::from_millis(hold.into()), || pm_read(pm, PM_GRAFX) & PM_POWOK != 0);
            say(&format!(
                "--hold {hold} ms: PM_GRAFX {:#x}, power ok {powok} after {} us",
                pm_read(pm, PM_GRAFX),
                start.elapsed().as_micros()
            ));
        }
        if !powok {
            pm_write(pm, PM_GRAFX, pm_read(pm, PM_GRAFX) & !PM_POWUP);
            return Err("no POWOK: power switches opened again".into());
        }
        // Electrical isolation off, memory repair, functional isolation off.
        pm_write(pm, PM_GRAFX, pm_read(pm, PM_GRAFX) | PM_ISPOW);
        pm_write(pm, PM_GRAFX, pm_read(pm, PM_GRAFX) | PM_MEMREP);
        if !poll(Duration::from_millis(1), || pm_read(pm, PM_GRAFX) & PM_MRDONE != 0) {
            let g = pm_read(pm, PM_GRAFX);
            pm_write(pm, PM_GRAFX, g & !(PM_ISPOW | PM_POWUP));
            return Err(format!("no MRDONE ({g:#x}): isolation and power switches back"));
        }
        pm_write(pm, PM_GRAFX, pm_read(pm, PM_GRAFX) | PM_ISFUNC);
        say(&format!("GRAFX powered: PM_GRAFX {:#x}", pm_read(pm, PM_GRAFX)));
    }
    // bcm2835_asb_power_on(): the reset, then the bridges, master first.
    pm_write(pm, PM_GRAFX, pm_read(pm, PM_GRAFX) | PM_V3DRSTN);
    thread::sleep(Duration::from_micros(10));
    for (reg, name) in [(ASB_V3D_M_CTRL, "master"), (ASB_V3D_S_CTRL, "slave")] {
        asb.write(reg, PM_PASSWORD | (asb.read(reg) & !ASB_REQ_STOP & 0x00ff_ffff));
        if !poll(Duration::from_millis(1), || asb.read(reg) & ASB_ACK == 0) {
            return Err(format!("ASB {name} bridge: no ack ({:#x})", asb.read(reg)));
        }
        say(&format!("ASB {name} bridge open: {:#x}", asb.read(reg)));
    }
    say(&format!("V3D reset released: PM_GRAFX {:#x}", pm_read(pm, PM_GRAFX)));
    Ok(())
}

/// bcm2835_asb_power_off() and bcm2835_power_power_off() for V3D.
pub fn grafx_power_off(pm: &Regs, asb: &Regs) {
    for reg in [ASB_V3D_S_CTRL, ASB_V3D_M_CTRL] {
        asb.write(reg, PM_PASSWORD | ((asb.read(reg) | ASB_REQ_STOP) & 0x00ff_ffff));
        poll(Duration::from_millis(1), || asb.read(reg) & ASB_ACK != 0);
    }
    pm_write(pm, PM_GRAFX, pm_read(pm, PM_GRAFX) & !PM_V3DRSTN);
    pm_write(pm, PM_GRAFX, pm_read(pm, PM_GRAFX) & !PM_ISFUNC);
    pm_write(pm, PM_GRAFX, pm_read(pm, PM_GRAFX) & !PM_ISPOW);
    pm_write(pm, PM_GRAFX, pm_read(pm, PM_GRAFX) & !PM_POWUP);
    // Not in bcm2835_power_power_off(): back to the state at boot, from
    // which POWUP works (Pi test 966).
    pm_write(pm, PM_GRAFX, pm_read(pm, PM_GRAFX) & !PM_MEMREP);
    say(&format!("GRAFX off again: bridges closed, reset asserted, PM_GRAFX {:#x}", pm_read(pm, PM_GRAFX)));
}

pub fn read_v3d_power() -> String {
    match fs::read_to_string(V3D_POWER) {
        Ok(state) => state.trim().to_owned(),
        Err(err) => format!("({err})"),
    }
}

// drivers/clk/bcm/clk-bcm2835.c: clock manager registers (CTL, DIV).
pub const CM_PHYS: usize = 0x3f10_1000;
pub const CM_CLOCKS: [(usize, &str); 4] = [(0x008, "VPU"), (0x028, "H264"), (0x030, "ISP"), (0x038, "V3D")];

pub const CM_PASSWORD: u32 = 0x5a00_0000;
pub const CM_V3DCTL: usize = 0x038;
pub const CM_V3DDIV: usize = 0x03c;
pub const CM_ENABLE: u32 = 1 << 4;
pub const CM_BUSY: u32 = 1 << 7;
pub const CM_SRC_MASK: u32 = 0xf;
pub const CM_SRC_OSC: u32 = 1;

/// bcm2835_clock_off(): ENAB off, then wait until BUSY is gone.
pub fn cm_v3d_off(cm: &Regs) {
    cm.write(CM_V3DCTL, CM_PASSWORD | (cm.read(CM_V3DCTL) & 0x00ff_ffff & !CM_ENABLE));
    if !poll(Duration::from_millis(10), || cm.read(CM_V3DCTL) & CM_BUSY == 0) {
        say(&format!("CM_V3DCTL still busy: {:#x}", cm.read(CM_V3DCTL)));
    }
}

/// The V3D clock from the crystal (19.2 MHz, divider 1); returns CTL/DIV
/// as they were.
pub fn cm_v3d_slow(cm: &Regs) -> (u32, u32) {
    let saved = (cm.read(CM_V3DCTL) & 0x00ff_ffff, cm.read(CM_V3DDIV) & 0x00ff_ffff);
    cm_v3d_off(cm);
    cm.write(CM_V3DDIV, CM_PASSWORD | (1 << 12));
    let ctl = (saved.0 & !CM_ENABLE & !CM_SRC_MASK) | CM_SRC_OSC;
    cm.write(CM_V3DCTL, CM_PASSWORD | ctl);
    cm.write(CM_V3DCTL, CM_PASSWORD | ctl | CM_ENABLE);
    say(&format!(
        "V3D clock from the crystal for the power-up: CM_V3DCTL {:#x} -> {:#x}, CM_V3DDIV {:#x} -> {:#x}",
        saved.0,
        cm.read(CM_V3DCTL),
        saved.1,
        cm.read(CM_V3DDIV)
    ));
    saved
}

/// The V3D clock back to the CTL/DIV `cm_v3d_slow` saved.
pub fn cm_v3d_restore(cm: &Regs, (ctl, div): (u32, u32)) {
    cm_v3d_off(cm);
    cm.write(CM_V3DDIV, CM_PASSWORD | div);
    cm.write(CM_V3DCTL, CM_PASSWORD | (ctl & !CM_ENABLE));
    cm.write(CM_V3DCTL, CM_PASSWORD | ctl);
    say(&format!(
        "V3D clock back: CM_V3DCTL {:#x}, CM_V3DDIV {:#x}",
        cm.read(CM_V3DCTL),
        cm.read(CM_V3DDIV)
    ));
}


#[repr(C)]
pub struct Timespec {
    pub tv_sec: i64,
    pub tv_nsec: i64,
}

unsafe extern "C" {
    fn clock_gettime(clock: i32, tp: *mut Timespec) -> i32;
}

/// Seconds since boot (CLOCK_MONOTONIC, 4 on Redox), for the log.
pub fn uptime() -> String {
    let mut t = Timespec { tv_sec: 0, tv_nsec: 0 };
    match unsafe { clock_gettime(4, &mut t) } {
        0 => format!("{}.{:03} s", t.tv_sec, t.tv_nsec / 1_000_000),
        _ => "(no clock)".into(),
    }
}
