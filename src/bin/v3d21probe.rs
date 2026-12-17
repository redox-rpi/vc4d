// SPDX-License-Identifier: GPL-2.0-only
//
// v3d21probe: step 1 of 3D on the Pi 3 family (BCM2837, VideoCore IV 3D,
// V3D 2.1), redox-rpi#664. Root only, no validation: it powers V3D as
// mainline Linux does, reads V3D_IDENT0..2 and, with --clear, runs one render job
// that clears a buffer object to a known colour, then reads the BO back.
// The daemon with validated jobs (Linux vc4_validate.c, vc4_render_cl.c)
// comes later; the design is on redox-rpi#664.
//
// Translated from Linux v6.12:
// - drivers/pmdomain/bcm/bcm2835-power.c: on the BCM2835 family mainline
//   Linux powers V3D itself (BCM2835_POWER_DOMAIN_GRAFX_V3D):
//   bcm2835_power_power_on() for PM_GRAFX (POWUP with a rising inrush
//   current until POWOK, then ISPOW, MEMREP until MRDONE, ISFUNC) and
//   bcm2835_asb_power_on() (V3D reset released, then the async bridges
//   opened, master first). Pi test 960: the firmware's V3D domain reads
//   "on" after SET_DOMAIN_STATE, but PM_GRAFX stays 0x1000 (PM_ENAB only)
//   and V3D reads 0xdeadbeef (the firmware's domain sets PM_IMAGE bit 7,
//   not GRAFX). So v3d21probe leaves the firmware's domain alone
//   (--firmware for the old way) and does what bcm2835-power does, with
//   two steps more than Linux:
//   - The V3D clock runs from the crystal during POWUP (Pi tests 969-971:
//     at the firmware's turbo V3D clock, PLLA/2, POWUP never gets POWOK;
//     the firmware runs turbo for about 60 s after boot and whenever the
//     ARM clock is at its maximum).
//   - MEMREP, which bcm2835_power_power_off() leaves set, is cleared
//     before POWUP (Pi test 966: from PM_GRAFX 0x1018 no POWOK, from
//     0x1000, the state at boot, at once).
// - drivers/gpu/drm/vc4/vc4_v3d.c: vc4_v3d_bind() checks V3D_IDENT0
//   against V3D_EXPECTED_IDENT0, vc4_v3d_init_hw() sets V3D_VPMBASE to 0.
//   On the BCM2837 power comes from bcm2835-power, not the firmware.
// - drivers/gpu/drm/vc4/vc4_gem.c: vc4_flush_caches() (L2CACTL, SLCACTL)
//   and submit_cl(): CT1CA, then CT1EA, whose write starts the job.
// - drivers/gpu/drm/vc4/vc4_render_cl.c: vc4_create_rcl() for a job with a
//   clear and a colour write and no bin job: CLEAR_COLORS,
//   TILE_RENDERING_MODE_CONFIG, a store in None mode at tile (0, 0) that
//   loads the clear colour into the tile buffer, then per tile
//   TILE_COORDINATES and STORE_MS_TILE_BUFFER (_AND_EOF on the last).
// - drivers/gpu/drm/vc4/vc4_packet.h, vc4_regs.h: packets and registers.
//
// Step 2 (--triangle): one flat-shaded triangle through a bin job and a
// render job, with the checks the daemon will run on client jobs
// (v3d21/cl.rs: a vc4_validate.c subset for the bin control list and the
// shader records, the render control list built by the daemon;
// v3d21/qpu.rs: a vc4_validate_shaders.c subset and the fixed fragment
// shader). The client's part is built here too; the probe then plays the
// daemon: it checks the job, fills in the addresses and submits it.
//
// Step 3a (--gl-triangle): the same triangle with GL shader state: a
// coordinate and a vertex shader (pass-through, v3d21/qpu.rs) run on the
// QPUs before the fragment shader, read their attributes from the VPM and
// write the shaded vertices back; the checker gains GL shader records and
// the vertex-shader rules (VPM read, write and setup; never VPM_ADDR).
// Every stage logs V3D_ERRSTAT with its bits named (step 2 showed bit 8,
// VPMEFNA, after renders from 640x480 on).
//
// v3d21probe [--clear | --triangle | --gl-triangle] [--width W] [--height H]
//            [--colour 0xAABBGGRR] [--off] [--no-watchdog] [--firmware]
//            [--fw-settle MS] [--hold MS] [--no-v3d-slow] [--retry]
//            [--power-wait S] [--watch S]
//   --clear: the render job, a W x H (default 256 x 256) RGBA8888 linear
//     BO cleared to the colour (default 0xff336699); PASS if every pixel
//     holds the colour and the render frame count went up by one
//   --triangle: bin job + render job: the BO cleared to the colour, one
//     triangle (corners (W/2, H/8), (W/8, 7H/8), (7W/8, 7H/8)) in
//     0xff00ff00 (or 0xffff00ff if the colour is green); PASS if its pixel
//     count is within 2 % of the area, its centre has the triangle colour,
//     the top corners the clear colour, and the checker rejected its bad
//     cases
//   --gl-triangle: as --triangle, with GL shader state (step 3a); PASS on
//     the same conditions, the GL checker cases included
//   --check-only: only the checker's own cases (the good triangle jobs,
//     NV and GL, and the bad ones) and the shader checks, without touching
//     V3D (QEMU)
//   --off: V3D power off afterwards (GRAFX, and the firmware's domain if
//     it is on), whoever switched it on
//   --no-watchdog: do not arm the SoC watchdog around the V3D accesses
//   --firmware: ask the firmware for its V3D domain first (the way that
//     blocks POWOK on the BCM2837, for diagnosis only)
//   --fw-settle MS: wait after the firmware's domain (default 5)
//   --hold MS: after a ramp without POWOK, hold POWUP up to MS and log
//     when POWOK comes
//   --no-v3d-slow: power up GRAFX at whatever V3D clock the firmware runs
//     (diagnosis only). By default the V3D clock runs from the 19.2 MHz
//     crystal during the GRAFX power-up and goes back to what it was after
//     it (clk-bcm2835's off/set/on). Pi test 970: POWOK comes only while
//     the firmware runs V3D at PLLA/3, never at PLLA/2 (its turbo: the
//     first 60 s after boot and whenever the ARM clock is at its maximum);
//     start.elf too sets a slow clock before its own power-up. Pi test
//     971: with the crystal clock POWOK comes in 1-2 us, also in turbo.
//   --watch S: no V3D access, only a log for up to S seconds: once a second
//     a 10 ms POWUP test (switched off again at once), with the uptime,
//     PM_GRAFX/IMAGE/RSTC, the clock manager's VPU/H264/ISP/V3D clocks
//     and the firmware's clocks, temperature, throttle state and governor;
//     the registers and the firmware state are logged only when they
//     change. Stops 10 s after the first POWOK. Pi test 969: no POWOK before
//     about 60 s of uptime; this shows what changes at that moment.
//   --retry: try a power-up without POWOK again once a second for up to
//     --power-wait S (default 120) seconds, the watchdog fed in between
//     (diagnosis of Pi test 969; not needed with the crystal clock)
//
// The first V3D accesses can hang the bus (a block without power or clock),
// so v3d21probe arms the PM watchdog (Linux's bcm2835_wdt) for
// WATCHDOG_SECS before it reads V3D and stops it at the end: a hang resets
// the SoC instead of needing a person.

use std::env;
use std::fs;
use std::io::Write;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use common::dma::Dma;

#[path = "v3d21/cl.rs"]
#[allow(dead_code)]
mod cl;
#[path = "v3d21/hw.rs"]
mod hw;
#[path = "v3d21/qpu.rs"]
mod qpu;

use hw::*;


/// The --clear job: one render job without a bin job. True on PASS.
fn clear_job(v3d: &Regs, width: u32, height: u32, colour: u32) -> bool {
    const POISON: u32 = 0xdead_beef;
    let pixels = (width * height) as usize;
    let mut fb = match Dma::<[u32]>::zeroed_slice(pixels) {
        Ok(dma) => unsafe { dma.assume_init() },
        Err(err) => {
            say(&format!("FAIL: no contiguous memory for the {width}x{height} BO: {err}"));
            return false;
        }
    };
    fb.iter_mut().for_each(|p| *p = POISON);
    let fb_bus = RAM_BUS | fb.physical() as u32;
    let rcl = cl::render_list(fb_bus, cl::RENDER_CONFIG_FORMAT_RGBA8888, width, height, colour, None);
    let mut cl = match Dma::<[u8]>::zeroed_slice(rcl.len()) {
        Ok(dma) => unsafe { dma.assume_init() },
        Err(err) => {
            say(&format!("FAIL: no contiguous memory for the control list: {err}"));
            return false;
        }
    };
    cl.copy_from_slice(&rcl);
    let cl_bus = RAM_BUS | cl.physical() as u32;
    say(&format!(
        "clear: BO {width}x{height} RGBA8888 linear at phys {:#x} (bus {fb_bus:#x}), filled with {POISON:#x}; \
         render control list {} bytes at bus {cl_bus:#x}, {}x{} tiles, colour {colour:#010x}",
        fb.physical(),
        rcl.len(),
        width.div_ceil(cl::TILE),
        height.div_ceil(cl::TILE),
    ));

    // vc4_flush_caches(): L2 cache clear, then the slice caches (ICC, UCC,
    // T0CC, T1CC all 0xf).
    v3d.write(V3D_L2CACTL, V3D_L2CACTL_L2CCLR);
    v3d.write(V3D_SLCACTL, 0x0f0f_0f0f);
    let rfc = v3d.read(V3D_RFC) & 0xff;
    say(&format!("before: CT1CS {:#x}, RFC {rfc}, INTCTL {:#x}", v3d.read(V3D_CT1CS), v3d.read(V3D_INTCTL)));
    // submit_cl(): the current address, then the end address, whose write
    // starts the render thread.
    let start = Instant::now();
    v3d.write(V3D_CT1CA, cl_bus);
    v3d.write(V3D_CT1EA, cl_bus + rcl.len() as u32);
    let mut done = false;
    while start.elapsed() < Duration::from_millis(500) {
        if v3d.read(V3D_RFC) & 0xff != rfc {
            done = true;
            break;
        }
        thread::sleep(Duration::from_micros(100));
    }
    let took = start.elapsed();
    let cs = v3d.read(V3D_CT1CS);
    let rfc_after = v3d.read(V3D_RFC) & 0xff;
    say(&format!(
        "after {} us: CT1CS {cs:#x} (run {}, error {}), CT1CA {:#x}, RFC {rfc_after}, INTCTL {:#x}, ERRSTAT {}",
        took.as_micros(),
        cs & V3D_CTRUN != 0,
        cs & V3D_CTERR != 0,
        v3d.read(V3D_CT1CA),
        v3d.read(V3D_INTCTL),
        errstat(v3d.read(V3D_ERRSTAT)),
    ));
    if !done {
        say("FAIL: the render job did not end within 500 ms (RFC did not change)");
        return false;
    }

    let good = fb.iter().filter(|&&p| p == colour).count();
    let poison = fb.iter().filter(|&&p| p == POISON).count();
    let first_bad = fb.iter().position(|&p| p != colour);
    say(&format!(
        "BO read back: {good} of {pixels} pixels {colour:#010x}, {poison} still {POISON:#x}, first pixels {:#010x} {:#010x}, last {:#010x}",
        fb[0],
        fb[1],
        fb[pixels - 1],
    ));
    if let Some(i) = first_bad {
        say(&format!("first other pixel at ({}, {}): {:#010x}", i as u32 % width, i as u32 / width, fb[i]));
    }
    let ok = good == pixels && rfc_after == (rfc + 1) & 0xff;
    say(&format!(
        "{}: clear of {width}x{height} to {colour:#010x}, render frame count {rfc} -> {rfc_after}, {} us",
        if ok { "PASS" } else { "FAIL" },
        took.as_micros()
    ));
    ok
}

/// A BO in contiguous memory, with its bus address.
fn bo(len: usize, what: &str) -> Option<Dma<[u8]>> {
    match Dma::<[u8]>::zeroed_slice(len.max(4)) {
        Ok(dma) => Some(unsafe { dma.assume_init() }),
        Err(err) => {
            say(&format!("FAIL: no contiguous memory for {what} ({len} bytes): {err}"));
            None
        }
    }
}

fn bus(dma: &Dma<[u8]>) -> u32 {
    RAM_BUS | dma.physical() as u32
}

/// Jobs the checker must reject (the host tests in v3d21/cl.rs and qpu.rs
/// have more); run on the Pi too, so its log shows them. True if all were
/// rejected.
fn checker_self_test(width: u32, height: u32) -> bool {
    let shader = qpu::bytes(&qpu::FLAT_COLOUR);
    let info = qpu::validate(&shader).ok();
    let indices = [0u8, 1, 2, 0];
    let vertices = [0u8; 36];
    let bos = [
        cl::Bo { bus: 0xc000_0000, size: shader.len() as u32, data: &shader, shader: info },
        cl::Bo { bus: 0xc000_1000, size: 4, data: &indices, shader: None },
        cl::Bo { bus: 0xc000_2000, size: 36, data: &vertices, shader: None },
    ];
    let rec = |uniforms: usize, shader_bo: u32| cl::NvShaderRec {
        flags: 1,
        stride: 12,
        varyings: 0,
        shader_bo,
        vertex_bo: 2,
        vertex_offset: 0,
        uniforms: vec![0; uniforms],
    };
    let layout = cl::Layout { tile_state: 0, tile_alloc: 0, tile_alloc_size: 0, recs: 0, uniforms: 0 };
    let good = cl::triangle_bcl(width, height, 1, 2);
    let mut branch = good.clone();
    branch.insert(branch.len() - 1, cl::BRANCH);
    branch.splice(branch.len() - 1..branch.len() - 1, [0u8; 4]);
    let cases: [(&str, Vec<u8>, Vec<cl::NvShaderRec>); 5] = [
        ("a branch in the bin list", branch, vec![rec(1, 0)]),
        ("a maximum index past the vertex BO", cl::triangle_bcl(width, height, 1, 3), vec![rec(1, 0)]),
        ("a shader record whose shader BO was not checked", good.clone(), vec![rec(1, 2)]),
        ("a shader record with too few uniforms", good.clone(), vec![rec(0, 0)]),
        ("no flush at the end", good[..good.len() - 1].to_vec(), vec![rec(1, 0)]),
    ];
    let mut ok = true;
    for (what, bcl, recs) in &cases {
        match cl::validate(&cl::BinJob { bcl, recs, gl_recs: &[], bos: &bos, width, height }, &layout) {
            Err(why) => say(&format!("checker: rejected {what}: {why}")),
            Ok(_) => {
                say(&format!("checker: FAIL: accepted {what}"));
                ok = false;
            }
        }
    }
    // A shader that writes the VPM DMA address.
    let vpm = qpu::bytes(&[qpu::alu(qpu::SIG_NONE, 50, qpu::R_UNIF, qpu::MUX_A), qpu::nop(qpu::SIG_PROG_END), qpu::nop(qpu::SIG_NONE), qpu::nop(qpu::SIG_NONE)]);
    match qpu::validate(&vpm) {
        Err(why) => say(&format!("checker: rejected a shader writing VPM_ADDR: {why}")),
        Ok(_) => {
            say("checker: FAIL: accepted a shader writing VPM_ADDR");
            ok = false;
        }
    }
    ok
}

/// Step 3a: the GL triangle job passes, and the bad GL cases are rejected.
fn gl_checker_self_test(width: u32, height: u32) -> bool {
    let fs = qpu::bytes(&qpu::FLAT_COLOUR);
    let vs = qpu::bytes(&qpu::pass_through(3));
    let cs = qpu::bytes(&qpu::pass_through(7));
    let indices = [0u8, 1, 2, 0];
    let vertices = [0u8; 84];
    let bos = [
        cl::Bo { bus: 0xc000_0000, size: fs.len() as u32, data: &fs, shader: qpu::validate_kind(&fs, qpu::Kind::Fragment).ok() },
        cl::Bo { bus: 0xc000_1000, size: 4, data: &indices, shader: None },
        cl::Bo { bus: 0xc000_2000, size: 84, data: &vertices, shader: None },
        cl::Bo { bus: 0xc000_3000, size: vs.len() as u32, data: &vs, shader: qpu::validate_kind(&vs, qpu::Kind::Vertex).ok() },
        cl::Bo { bus: 0xc000_4000, size: cs.len() as u32, data: &cs, shader: qpu::validate_kind(&cs, qpu::Kind::Vertex).ok() },
    ];
    let layout = cl::Layout { tile_state: 0xc010_0000, tile_alloc: 0xc020_0000, tile_alloc_size: 0x4_0000, recs: 0xc030_0000, uniforms: 0xc040_0000 };
    let good = cl::gl_triangle_bcl(width, height, 1, 2, 2);
    let rec = |change: &dyn Fn(&mut cl::GlShaderRec)| {
        let mut r = cl::gl_triangle_rec(0, 3, 4, 2, 0xff00_ff00);
        change(&mut r);
        r
    };
    let run = |bcl: &[u8], r: cl::GlShaderRec| cl::validate(&cl::BinJob { bcl, recs: &[], gl_recs: &[r], bos: &bos, width, height }, &layout);
    let mut ok = match run(&good, rec(&|_| {})) {
        Ok(v) => {
            say(&format!(
                "checker: accepted the GL triangle job: shaders {} + {} + {} instructions, bin list {} -> {} bytes, GL record {} bytes",
                fs.len() / 8,
                vs.len() / 8,
                cs.len() / 8,
                good.len(),
                v.bcl.len(),
                v.recs.len()
            ));
            true
        }
        Err(why) => {
            say(&format!("checker: FAIL: the GL triangle job: {why}"));
            false
        }
    };
    let mut extended = good.clone();
    let gs = extended.iter().position(|&b| b == cl::GL_SHADER_STATE).unwrap_or(0);
    extended[gs + 1] |= 1 << 3;
    let cases: [(&str, Vec<u8>, cl::GlShaderRec); 5] = [
        ("a fragment shader as the vertex shader", good.clone(), rec(&|r| r.vs_bo = 0)),
        ("a coordinate shader BO that is no checked shader", good.clone(), rec(&|r| r.cs_bo = 2)),
        ("a maximum index past the attribute arrays", cl::gl_triangle_bcl(width, height, 1, 3, 2), rec(&|_| {})),
        ("an extended GL shader record", extended, rec(&|_| {})),
        ("a coordinate shader VPM offset past its attributes", good.clone(), rec(&|r| r.attrs[1].cs_vpm_offset = 20)),
    ];
    for (what, bcl, r) in cases {
        match run(&bcl, r) {
            Err(why) => say(&format!("checker: rejected {what}: {why}")),
            Ok(_) => {
                say(&format!("checker: FAIL: accepted {what}"));
                ok = false;
            }
        }
    }
    // A vertex shader that starts a VPM DMA (VPM_ADDR, both files).
    for file_b in [false, true] {
        let dma = qpu::bytes(&[qpu::ldi(50, file_b, 0), qpu::nop(qpu::SIG_PROG_END), qpu::nop(qpu::SIG_NONE), qpu::nop(qpu::SIG_NONE)]);
        match qpu::validate_kind(&dma, qpu::Kind::Vertex) {
            Err(why) => say(&format!("checker: rejected a vertex shader writing VPM_ADDR on file {}: {why}", if file_b { "B" } else { "A" })),
            Ok(_) => {
                say("checker: FAIL: accepted a vertex shader writing VPM_ADDR");
                ok = false;
            }
        }
    }
    ok
}

/// The --triangle job: a bin job and a render job; with `gl`, GL shader
/// state (--gl-triangle). True on PASS.
fn triangle_job(v3d: &Regs, width: u32, height: u32, colour: u32, gl: bool) -> bool {
    let mode = if gl { "GL triangle" } else { "triangle" };
    let checker = checker_self_test(width, height) && (!gl || gl_checker_self_test(width, height));
    let tri_colour = if colour == 0xff00_ff00 { 0xffff_00ff } else { 0xff00_ff00 };

    // The client's BOs.
    let check = |code: &[u8], kind: qpu::Kind, what: &str| match qpu::validate_kind(code, kind) {
        Ok(info) => {
            say(&format!("shader: {what}: {} instructions, {} uniform(s), passed the {kind:?} check", info.instructions, info.uniforms));
            Some(info)
        }
        Err(why) => {
            say(&format!("FAIL: the fixed {what} did not pass the check: {why}"));
            None
        }
    };
    let code = qpu::bytes(&qpu::FLAT_COLOUR);
    let vs_code = qpu::bytes(&qpu::pass_through(3));
    let cs_code = qpu::bytes(&qpu::pass_through(7));
    let Some(info) = check(&code, qpu::Kind::Fragment, "fragment shader") else {
        return false;
    };
    let (vs_info, cs_info) = if gl {
        let (Some(v), Some(c)) = (check(&vs_code, qpu::Kind::Vertex, "vertex shader"), check(&cs_code, qpu::Kind::Vertex, "coordinate shader")) else {
            return false;
        };
        (Some(v), Some(c))
    } else {
        (None, None)
    };
    let corners = [(width / 2, height / 8), (width / 8, height * 7 / 8), (width * 7 / 8, height * 7 / 8)];
    let mut vdata = cl::Cl::default();
    for (x, y) in corners {
        if gl {
            // Clip coordinates, then the screen position (cl::gl_vertex).
            for w in cl::gl_vertex(width, height, x, y) {
                vdata.u32(w);
            }
        } else {
            // X, Y in 12.4 fixed point, Z, 1/W; no varyings.
            vdata.u16((x << 4) as u16).u16((y << 4) as u16).f32(1.0).f32(1.0);
        }
    }
    let (Some(mut shader), Some(mut indices), Some(mut vertices), Some(fb), Some(mut vs), Some(mut cs)) = (
        bo(code.len(), "the shader BO"),
        bo(4, "the index BO"),
        bo(vdata.0.len(), "the vertex BO"),
        bo((width * height * 4) as usize, "the colour BO"),
        bo(vs_code.len(), "the vertex shader BO"),
        bo(cs_code.len(), "the coordinate shader BO"),
    ) else {
        return false;
    };
    shader[..code.len()].copy_from_slice(&code);
    vs[..vs_code.len()].copy_from_slice(&vs_code);
    cs[..cs_code.len()].copy_from_slice(&cs_code);
    indices[..3].copy_from_slice(&[0, 1, 2]);
    vertices[..vdata.0.len()].copy_from_slice(&vdata.0);
    let mut fb = fb;
    for p in fb.chunks_exact_mut(4) {
        p.copy_from_slice(&0xdead_beefu32.to_le_bytes());
    }
    let bcl_in = if gl { cl::gl_triangle_bcl(width, height, 1, 2, 2) } else { cl::triangle_bcl(width, height, 1, 2) };
    let recs_in = if gl {
        vec![]
    } else {
        vec![cl::NvShaderRec { flags: 1, stride: 12, varyings: 0, shader_bo: 0, vertex_bo: 2, vertex_offset: 0, uniforms: vec![tri_colour] }]
    };
    let gl_recs_in = if gl { vec![cl::gl_triangle_rec(0, 3, 4, 2, tri_colour)] } else { vec![] };

    // The daemon's side: its memory, the check, the copies.
    // BOs: 0 fragment shader, 1 indices, 2 vertices, 3 vertex shader,
    // 4 coordinate shader.
    let bos = [
        cl::Bo { bus: bus(&shader), size: code.len() as u32, data: &shader[..code.len()], shader: Some(info) },
        cl::Bo { bus: bus(&indices), size: 3, data: &indices[..3], shader: None },
        cl::Bo { bus: bus(&vertices), size: vdata.0.len() as u32, data: &vertices[..vdata.0.len()], shader: None },
        cl::Bo { bus: bus(&vs), size: vs_code.len() as u32, data: &vs[..vs_code.len()], shader: vs_info },
        cl::Bo { bus: bus(&cs), size: cs_code.len() as u32, data: &cs[..cs_code.len()], shader: cs_info },
    ];
    let job = cl::BinJob { bcl: &bcl_in, recs: &recs_in, gl_recs: &gl_recs_in, bos: &bos, width, height };
    // The binner's further blocks come from the tile allocation memory
    // too; 256 KiB is far more than one triangle needs.
    let (state_len, alloc_len, recs_len, unif_len) = cl::sizes(&job, 256 * 1024);
    let (Some(tile_state), Some(tile_alloc), Some(mut recs), Some(mut unifs)) = (
        bo(state_len as usize, "the tile state"),
        bo(alloc_len as usize, "the tile allocation"),
        bo(recs_len as usize, "the shader records"),
        bo(unif_len as usize, "the uniforms"),
    ) else {
        return false;
    };
    let layout = cl::Layout {
        tile_state: bus(&tile_state),
        tile_alloc: bus(&tile_alloc),
        tile_alloc_size: alloc_len,
        recs: bus(&recs),
        uniforms: bus(&unifs),
    };
    let v = match cl::validate(&job, &layout) {
        Ok(v) => v,
        Err(why) => {
            say(&format!("FAIL: the {mode} job did not pass the check: {why}"));
            return false;
        }
    };
    recs[..v.recs.len()].copy_from_slice(&v.recs);
    for (i, u) in v.uniforms.iter().enumerate() {
        unifs[i * 4..i * 4 + 4].copy_from_slice(&u.to_le_bytes());
    }
    let rcl = cl::render_list(bus(&fb), cl::RENDER_CONFIG_FORMAT_RGBA8888, width, height, colour, Some(layout.tile_alloc));
    let (Some(mut bcl), Some(mut rcl_bo)) = (bo(v.bcl.len(), "the bin list"), bo(rcl.len(), "the render list")) else {
        return false;
    };
    bcl[..v.bcl.len()].copy_from_slice(&v.bcl);
    rcl_bo[..rcl.len()].copy_from_slice(&rcl);
    say(&format!(
        "{mode}: checked: bin list {} -> {} bytes, {} primitive(s), {}x{} tiles; tile state {state_len} bytes at {:#x}, \
         tile allocation {alloc_len} bytes at {:#x}, render list {} bytes; colour BO at {:#x}, clear {colour:#010x}, triangle {tri_colour:#010x}",
        bcl_in.len(),
        v.bcl.len(),
        v.primitives,
        v.tiles_x,
        v.tiles_y,
        layout.tile_state,
        layout.tile_alloc,
        rcl.len(),
        bus(&fb),
    ));

    // vc4_flush_caches(), then the bin job on thread 0 and, once its flush
    // counted, the render job on thread 1 (vc4_submit_next_bin_job(),
    // vc4_submit_next_render_job(); here polled instead of the FLDONE and
    // FRDONE interrupts).
    v3d.write(V3D_L2CACTL, V3D_L2CACTL_L2CCLR);
    v3d.write(V3D_SLCACTL, 0x0f0f_0f0f);
    let (bfc, rfc) = (v3d.read(V3D_BFC) & 0xff, v3d.read(V3D_RFC) & 0xff);
    let state = |when: &str| {
        say(&format!(
            "{when}: CT0CS {:#x} CT0CA {:#x} CT1CS {:#x} CT1CA {:#x} PCS {:#x} BFC {} RFC {} BPCA {:#x} BPCS {:#x} INTCTL {:#x} ERRSTAT {}",
            v3d.read(V3D_CT0CS),
            v3d.read(V3D_CT0CA),
            v3d.read(V3D_CT1CS),
            v3d.read(V3D_CT1CA),
            v3d.read(V3D_PCS),
            v3d.read(V3D_BFC) & 0xff,
            v3d.read(V3D_RFC) & 0xff,
            v3d.read(V3D_BPCA),
            v3d.read(V3D_BPCS),
            v3d.read(V3D_INTCTL),
            errstat(v3d.read(V3D_ERRSTAT)),
        ))
    };
    state("before");
    let wait = |reg: usize, from: u32| {
        let start = Instant::now();
        while start.elapsed() < Duration::from_millis(500) {
            if v3d.read(reg) & 0xff != from {
                return Some(start.elapsed());
            }
            thread::sleep(Duration::from_micros(100));
        }
        None
    };
    v3d.write(V3D_CT0CA, bus(&bcl));
    v3d.write(V3D_CT0EA, bus(&bcl) + v.bcl.len() as u32);
    let Some(bin_time) = wait(V3D_BFC, bfc) else {
        state("bin timeout");
        say("FAIL: the bin job did not flush within 500 ms (BFC did not change)");
        return false;
    };
    state("after bin");
    v3d.write(V3D_CT1CA, bus(&rcl_bo));
    v3d.write(V3D_CT1EA, bus(&rcl_bo) + rcl.len() as u32);
    let Some(render_time) = wait(V3D_RFC, rfc) else {
        state("render timeout");
        say("FAIL: the render job did not end within 500 ms (RFC did not change)");
        return false;
    };
    state("after render");

    let pixel = |x: u32, y: u32| u32::from_le_bytes(fb[((y * width + x) * 4) as usize..][..4].try_into().unwrap());
    let (mut tri, mut clear, mut other) = (0u64, 0u64, 0u64);
    for p in fb.chunks_exact(4) {
        match u32::from_le_bytes(p.try_into().unwrap()) {
            c if c == tri_colour => tri += 1,
            c if c == colour => clear += 1,
            _ => other += 1,
        }
    }
    let area = u64::from(width * 3 / 4) * u64::from(height * 3 / 4) / 2;
    let centre = pixel(width / 2, height * 5 / 8);
    let (tl, tr) = (pixel(1, 1), pixel(width - 2, 1));
    say(&format!(
        "BO read back: {tri} triangle pixels (area {area}), {clear} clear, {other} other; centre {centre:#010x}, top corners {tl:#010x} {tr:#010x}"
    ));
    let close = tri.abs_diff(area) * 50 <= area;
    let ok = checker && close && other == 0 && centre == tri_colour && tl == colour && tr == colour;
    say(&format!(
        "{}: {mode} {width}x{height}, bin {} us, render {} us, checker {}",
        if ok { "PASS" } else { "FAIL" },
        bin_time.as_micros(),
        render_time.as_micros(),
        if checker { "rejected all bad cases" } else { "FAILED" },
    ));
    ok
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let flag = |name: &str| args.iter().any(|a| a == name);
    let value = |name: &str| args.iter().position(|a| a == name).and_then(|i| args.get(i + 1));
    let number = |name: &str, default: u32| -> u32 {
        value(name)
            .map(|s| {
                let parsed = match s.strip_prefix("0x") {
                    Some(hex) => u32::from_str_radix(hex, 16),
                    None => s.parse(),
                };
                parsed.unwrap_or_else(|_| fail(&format!("{name}: not a number: {s}")))
            })
            .unwrap_or(default)
    };
    let run_clear = flag("--clear");
    let run_triangle = flag("--triangle");
    let run_gl = flag("--gl-triangle");
    let off = flag("--off");
    let watchdog = !flag("--no-watchdog");
    let width = number("--width", 256);
    let height = number("--height", 256);
    let colour = number("--colour", 0xff33_6699);
    // Diagnostics for Pi tests 965 and 966: the firmware's domain, the wait
    // after it, a POWUP hold after a failed ramp.
    let use_firmware = flag("--firmware");
    let fw_settle = number("--fw-settle", 5);
    let hold = number("--hold", 0);
    let retry = flag("--retry");
    let power_wait = number("--power-wait", 120);
    let watch_secs = number("--watch", 0);
    let v3d_slow = !flag("--no-v3d-slow");
    if width == 0 || height == 0 || width > 2048 || height > 2048 {
        fail("--width and --height: 1 to 2048");
    }
    if flag("--check-only") {
        let ok = checker_self_test(width, height) && {
            let shader = qpu::bytes(&qpu::FLAT_COLOUR);
            let info = qpu::validate(&shader);
            let indices = [0u8, 1, 2, 0];
            let vertices = [0u8; 36];
            let bos = [
                cl::Bo { bus: 0xc000_0000, size: shader.len() as u32, data: &shader, shader: info.clone().ok() },
                cl::Bo { bus: 0xc000_1000, size: 4, data: &indices, shader: None },
                cl::Bo { bus: 0xc000_2000, size: 36, data: &vertices, shader: None },
            ];
            let recs = [cl::NvShaderRec { flags: 1, stride: 12, varyings: 0, shader_bo: 0, vertex_bo: 2, vertex_offset: 0, uniforms: vec![0xff00_ff00] }];
            let bcl = cl::triangle_bcl(width, height, 1, 2);
            let layout = cl::Layout { tile_state: 0xc010_0000, tile_alloc: 0xc020_0000, tile_alloc_size: 0x4_0000, recs: 0xc030_0000, uniforms: 0xc040_0000 };
            match (info, cl::validate(&cl::BinJob { bcl: &bcl, recs: &recs, gl_recs: &[], bos: &bos, width, height }, &layout)) {
                (Ok(i), Ok(v)) => {
                    say(&format!("checker: accepted the triangle job: shader {} instructions, bin list {} -> {} bytes, {} primitive(s)", i.instructions, bcl.len(), v.bcl.len(), v.primitives));
                    true
                }
                (i, v) => {
                    say(&format!("checker: FAIL: the triangle job: shader {:?}, bin list {:?}", i.err(), v.err()));
                    false
                }
            }
        } && gl_checker_self_test(width, height);
        say(&format!("{}: checker only, no V3D access", if ok { "PASS" } else { "FAIL" }));
        std::process::exit(if ok { 0 } else { 1 });
    }
    common::init();

    match fs::read_to_string("/scheme/rpi-firmware/board") {
        Ok(board) => board.lines().for_each(|l| say(&format!("board: {l}"))),
        Err(err) => say(&format!("board: {err}")),
    }
    match fs::read_to_string("/scheme/rpi-firmware/clocks") {
        Ok(clocks) => clocks.lines().for_each(|l| say(&format!("clock: {l}"))),
        Err(err) => say(&format!("clocks: {err}")),
    }

    let pm = Regs::map(PM_PHYS, 0x1000, "pm");
    if watch_secs > 0 {
        watch(&pm, watch_secs);
        std::process::exit(0);
    }
    say(&format!("uptime {}", uptime()));
    pm_dump(&pm, "at start");
    let before = read_v3d_power();
    say(&format!("firmware's V3D domain (v3d_power): {before}"));
    let mut powered = false;
    match before.as_str() {
        "off" if use_firmware => {
            say(&format!("asking the firmware for V3D power ({V3D_POWER} = on), then {fw_settle} ms"));
            if let Err(err) = fs::write(V3D_POWER, "on") {
                fail(&format!("{V3D_POWER}: {err}"));
            }
            powered = true;
            thread::sleep(Duration::from_millis(fw_settle.into()));
            say(&format!("v3d_power now: {}", read_v3d_power()));
            pm_dump(&pm, "after the firmware");
        }
        _ if use_firmware && before != "on" => fail(&format!("--firmware: {V3D_POWER}: {before}")),
        _ => {}
    }

    let v3d = Regs::map(V3D_PHYS, 0x1000, "v3d");
    if watchdog {
        // bcm2835_wdt_start()
        pm.write(PM_WDOG, PM_PASSWORD | ((WATCHDOG_SECS << 16) & PM_WDOG_TIME_SET));
        let cur = pm.read(PM_RSTC);
        pm.write(PM_RSTC, PM_PASSWORD | (cur & PM_RSTC_WRCFG_CLR) | PM_RSTC_WRCFG_FULL_RESET);
        say(&format!("watchdog armed: {WATCHDOG_SECS} s, then a full SoC reset if v3d21probe hangs"));
    }

    let asb = Regs::map(ASB_PHYS, 0x1000, "asb");
    let cm = Regs::map(CM_PHYS, 0x1000, "cm");
    let mut grafx_done = false;
    if v3d.read(V3D_IDENT0) != V3D_EXPECTED_IDENT0 {
        say(&format!("V3D_IDENT0 {:#010x}: powering GRAFX as Linux's bcm2835-power", v3d.read(V3D_IDENT0)));
        let start = Instant::now();
        let mut attempt = 0;
        loop {
            let saved = v3d_slow.then(|| cm_v3d_slow(&cm));
            let result = grafx_power_on(&pm, &asb, hold);
            if let Some(saved) = saved {
                cm_v3d_restore(&cm, saved);
            }
            QUIET.store(false, Ordering::Relaxed);
            match result {
                Ok(()) => {
                    grafx_done = true;
                    if attempt > 0 {
                        say(&format!(
                            "GRAFX power on: worked on retry {attempt}, {} ms after the first try, uptime {}",
                            start.elapsed().as_millis(),
                            uptime()
                        ));
                        pm_dump(&pm, "after the power on");
                    }
                    break;
                }
                Err(why) => {
                    if attempt == 0 {
                        say(&format!("GRAFX power on: {why} (uptime {})", uptime()));
                        pm_dump(&pm, "after the failed power on");
                    }
                    // Only a missing POWOK is worth waiting for; a wrong
                    // bridge (QEMU, another SoC) or MRDONE is not.
                    let waits = why.starts_with("no POWOK");
                    if !retry || !waits || start.elapsed() > Duration::from_secs(power_wait.into()) {
                        say(&format!(
                            "GRAFX power on: gave up after {attempt} retries, {} ms, uptime {}: {why}",
                            start.elapsed().as_millis(),
                            uptime()
                        ));
                        break;
                    }
                    if attempt == 0 {
                        say(&format!("retrying once a second for up to {power_wait} s, quietly"));
                    }
                    attempt += 1;
                    thread::sleep(Duration::from_secs(1));
                    if watchdog {
                        // bcm2835_wdt_ping()
                        pm.write(PM_WDOG, PM_PASSWORD | ((WATCHDOG_SECS << 16) & PM_WDOG_TIME_SET));
                    }
                    QUIET.store(true, Ordering::Relaxed);
                }
            }
        }
    }
    let i0 = v3d.show(V3D_IDENT0, "V3D_IDENT0");
    let i1 = v3d.show(V3D_IDENT1, "V3D_IDENT1");
    let i2 = v3d.show(V3D_IDENT2, "V3D_IDENT2");
    let magic = [(i0 & 0xff) as u8, ((i0 >> 8) & 0xff) as u8, ((i0 >> 16) & 0xff) as u8];
    say(&format!(
        "ident: \"{}\" version {}, rev {}, slices {}, QPUs per slice {}, TMUs per slice {}, semaphores {}, \
         HDR {}, VPM {} KiB, tile buffer {} (double {}), VRI memory {}",
        String::from_utf8_lossy(&magic),
        i0 >> 24,
        i1 & 0xf,
        (i1 >> 4) & 0xf,
        (i1 >> 8) & 0xf,
        (i1 >> 12) & 0xf,
        (i1 >> 16) & 0xff,
        (i1 >> 24) & 0xf,
        match (i1 >> 28) & 0xf {
            0 => 16,
            n => n,
        },
        (i2 >> 8) & 0xf,
        (i2 >> 12) & 0xf,
        i2 & 0xf,
    ));
    let mut ok = i0 == V3D_EXPECTED_IDENT0;
    say(&format!(
        "{}: V3D_IDENT0 {i0:#010x}, expected {V3D_EXPECTED_IDENT0:#010x} (V3D 2.x on the BCM2837)",
        if ok { "PASS" } else { "FAIL" }
    ));

    if ok && (run_clear || run_triangle || run_gl) {
        say(&format!(
            "V3D after power-up: ERRSTAT {}, VPMBASE {:#x}, VPACNTL {:#x}",
            errstat(v3d.read(V3D_ERRSTAT)),
            v3d.read(V3D_VPMBASE),
            v3d.read(V3D_VPACNTL)
        ));
    }
    if ok && run_clear {
        // vc4_v3d_init_hw()
        v3d.write(V3D_VPMBASE, 0);
        ok = clear_job(&v3d, width, height, colour);
    }
    if ok && run_triangle {
        if !run_clear {
            v3d.write(V3D_VPMBASE, 0);
        }
        ok = triangle_job(&v3d, width, height, colour, false);
    }
    if ok && run_gl {
        if !run_clear && !run_triangle {
            v3d.write(V3D_VPMBASE, 0);
        }
        ok = triangle_job(&v3d, width, height, colour, true);
    }

    if watchdog {
        // bcm2835_wdt_stop()
        pm.write(PM_RSTC, PM_PASSWORD | PM_RSTC_RESET);
        say(&format!("watchdog stopped (PM_RSTC {:#x})", pm.read(PM_RSTC)));
    }
    let _ = grafx_done;
    // --off powers V3D down whatever switched it on (Pi test 965: a call
    // that found V3D on left it on).
    if off && pm_read(&pm, PM_GRAFX) & PM_POWUP != 0 {
        grafx_power_off(&pm, &asb);
    }
    if off && (powered || read_v3d_power() == "on") {
        match fs::write(V3D_POWER, "off") {
            Ok(()) => say(&format!("v3d_power off: {}", read_v3d_power())),
            Err(err) => say(&format!("v3d_power off: {err}")),
        }
    }
    std::process::exit(if ok { 0 } else { 1 });
}

/// The state that `--watch` logs when it changes.
fn watch_state(pm: &Regs, cm: &Regs) -> String {
    let mut parts = vec![format!(
        "PM GRAFX {:#x} IMAGE {:#x} RSTC {:#x}",
        pm_read(pm, PM_GRAFX),
        pm_read(pm, 0x108),
        pm_read(pm, PM_RSTC)
    )];
    for (off, name) in CM_CLOCKS {
        // CTL bit 4 ENAB, bit 7 BUSY, bits 3:0 source; DIV 12.12 fixed point.
        parts.push(format!("CM {name} ctl {:#x} div {:#x}", cm.read(off), cm.read(off + 4)));
    }
    for file in ["clocks", "throttled"] {
        parts.push(format!("{file}: {}", firmware_file(file, |_| true)));
    }
    // rpi-firmwared's governor: mode, target (min/max ARM clock), switches.
    parts.push(format!(
        "governor: {}",
        firmware_file("governor", |l| l.starts_with("mode") || l.starts_with("target") || l.starts_with("switches"))
    ));
    parts.join(" | ")
}

/// A /scheme/rpi-firmware file on one line, only the lines `keep` takes.
fn firmware_file(file: &str, keep: impl Fn(&str) -> bool) -> String {
    let text = fs::read_to_string(format!("/scheme/rpi-firmware/{file}")).unwrap_or_else(|e| format!("({e})"));
    let lines: Vec<&str> = text.lines().map(str::trim).filter(|l| !l.is_empty() && keep(l)).collect();
    lines.join("; ")
}

/// `--watch`: once a second a short POWUP test, and what changed.
fn watch(pm: &Regs, secs: u32) {
    let cm = Regs::map(CM_PHYS, 0x1000, "cm");
    let start = Instant::now();
    let mut last = String::new();
    let mut first_ok: Option<Instant> = None;
    // The whole clock manager block (0x000-0x1fc): every register that
    // changes is logged with its offset (rof: start.elf sets a clock before
    // its own GRAFX power-up).
    let cm_block = |cm: &Regs| -> Vec<u32> { (0..0x200).step_by(4).map(|off| cm.read(off)).collect() };
    let mut cm_last = cm_block(&cm);
    let cm_text: Vec<String> = cm_last
        .iter()
        .enumerate()
        .filter(|(_, v)| **v != 0)
        .map(|(i, v)| format!("{:#05x}={v:#x}", i * 4))
        .collect();
    say(&format!("watch: CM block at start (non-zero): {}", cm_text.join(" ")));
    say(&format!("watch: up to {secs} s, uptime {}", uptime()));
    while start.elapsed() < Duration::from_secs(secs.into()) {
        let state = watch_state(pm, &cm);
        if state != last {
            say(&format!("watch: uptime {} state {state}", uptime()));
            last = state;
        }
        let cm_now = cm_block(&cm);
        let changed: Vec<String> = cm_now
            .iter()
            .zip(&cm_last)
            .enumerate()
            .filter(|(_, (a, b))| a != b)
            .map(|(i, (a, b))| format!("{:#05x} {b:#x}->{a:#x}", i * 4))
            .collect();
        if !changed.is_empty() {
            say(&format!("watch: uptime {} CM changed: {}", uptime(), changed.join(", ")));
            cm_last = cm_now;
        }
        let g = pm_read(pm, PM_GRAFX);
        let result = if g & PM_POWUP != 0 {
            "POWUP already set".to_string()
        } else {
            pm_write(pm, PM_GRAFX, g & !PM_MEMREP & !PM_INRUSH_MASK | PM_POWUP);
            let t = Instant::now();
            let ok = poll(Duration::from_millis(10), || pm_read(pm, PM_GRAFX) & PM_POWOK != 0);
            let us = t.elapsed().as_micros();
            pm_write(pm, PM_GRAFX, pm_read(pm, PM_GRAFX) & !PM_POWUP);
            if ok && first_ok.is_none() {
                first_ok = Some(Instant::now());
            }
            format!("POWOK {ok} after {us} us")
        };
        say(&format!(
            "watch: uptime {} {result}, temperature {}",
            uptime(),
            firmware_file("temperature", |_| true)
        ));
        if first_ok.is_some_and(|t| t.elapsed() > Duration::from_secs(10)) {
            break;
        }
        thread::sleep(Duration::from_secs(1));
    }
    say(&format!("watch: done, uptime {}, final state {}", uptime(), watch_state(pm, &cm)));
}

/// Set while a power-up is retried, so the retries do not flood the log.
static QUIET: AtomicBool = AtomicBool::new(false);


fn say(line: &str) {
    if QUIET.load(Ordering::Relaxed) {
        return;
    }
    println!("v3d21probe: {line}");
    let _ = std::io::stdout().flush();
}

fn fail(why: &str) -> ! {
    QUIET.store(false, Ordering::Relaxed);
    say(&format!("FAIL: {why}"));
    std::process::exit(1);
}
