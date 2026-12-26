// SPDX-License-Identifier: GPL-2.0-only
//
// v3d21client: a small client of v3d21d (redox-rpi#664 step 3b). It draws
// step 3a's triangle (GL shader state: a coordinate, a vertex and a
// fragment shader) through /scheme/v3d with the vc4 ioctls, as Mesa's vc4
// driver would: shaders through CREATE_SHADER_BO, BOs through CREATE_BO
// and fmap, the job through SUBMIT_CL with Linux's three streams, then
// WAIT_SEQNO, and checks the picture through its own mapping.
//
// Then the cases v3d21d must refuse, each with the error it must answer,
// and the triangle once more, to show a refused call left nothing behind:
// a BO handle of another open file, a writable mapping of a shader BO, a
// shader BO as the render target, a shader that fails the check, a branch
// in the bin list, an index past the vertex BO, a closed BO, a render
// target too small, sync objects, a plain BO as a shader, a BO index equal
// to the handle count. A shader BO mapping made writable with mprotect
// (if the kernel allows it) must not change what V3D runs.
//
//   v3d21client [--width W] [--height H] [--loops N] [--check-only]
//
// --check-only: for a v3d21d without V3D (QEMU): the pictures are not
// checked. Without it, a v3d21d without V3D (V3D_IDENT0 0) is a FAIL.

use std::env;
use std::fs::{File, OpenOptions};
use std::io::Write as _;
use std::os::unix::io::AsRawFd;
use std::process;

#[path = "v3d21/cl.rs"]
#[allow(dead_code)]
mod cl;
#[path = "v3d21/qpu.rs"]
#[allow(dead_code)]
mod qpu;
#[path = "v3d21/uapi.rs"]
#[allow(dead_code)]
mod uapi;

use uapi::{u32_at, u64_at};

const PAGE: usize = 4096;
const CLEAR: u32 = 0xff20_2020;
const TRIANGLE: u32 = 0xff00_ff00;
/// Expected V3D_IDENT0 of the BCM2837 ("V3D", version 2).
const IDENT0: u32 = 0x0244_3356;

fn say(line: &str) {
    println!("v3d21client: {line}");
    let _ = std::io::stdout().flush();
}

fn errno_name(errno: i32) -> &'static str {
    match errno {
        syscall::EINVAL => "EINVAL",
        syscall::ENOENT => "ENOENT",
        syscall::EACCES => "EACCES",
        syscall::ENOMEM => "ENOMEM",
        syscall::EIO => "EIO",
        syscall::ENOSYS => "ENOSYS",
        syscall::EBADF => "EBADF",
        _ => "other",
    }
}

struct Dev {
    file: File,
}

struct Map {
    addr: usize,
    len: usize,
}

impl Map {
    fn bytes(&self) -> &mut [u8] {
        unsafe { std::slice::from_raw_parts_mut(self.addr as *mut u8, self.len) }
    }
}

impl Drop for Map {
    fn drop(&mut self) {
        let _ = unsafe { syscall::funmap(self.addr, self.len) };
    }
}

impl Dev {
    fn open() -> Result<Dev, String> {
        OpenOptions::new()
            .read(true)
            .write(true)
            .open("/scheme/v3d")
            .map(|file| Dev { file })
            .map_err(|err| format!("/scheme/v3d: {err} (v3d21d not running?)"))
    }

    fn ioctl(&self, func: u64, payload: &mut [u8]) -> Result<(), i32> {
        syscall::call_rw(self.file.as_raw_fd() as usize, payload, syscall::CallFlags::empty(), &[func]).map(|_| ()).map_err(|err| err.errno)
    }

    fn param(&self, param: u32) -> Result<u64, i32> {
        let mut p = [0u8; 16];
        p[..4].copy_from_slice(&param.to_le_bytes());
        self.ioctl(uapi::GET_PARAM, &mut p)?;
        Ok(u64_at(&p, 8))
    }

    fn create_bo(&self, size: usize) -> Result<u32, i32> {
        let mut p = [0u8; 16];
        p[..4].copy_from_slice(&(size as u32).to_le_bytes());
        self.ioctl(uapi::CREATE_BO, &mut p)?;
        Ok(u32_at(&p, 8))
    }

    fn create_shader_bo(&self, code: &[u8]) -> Result<u32, i32> {
        let mut p = vec![0u8; uapi::CREATE_SHADER_BO_BYTES];
        p[..4].copy_from_slice(&(code.len() as u32).to_le_bytes());
        p.extend_from_slice(code);
        self.ioctl(uapi::CREATE_SHADER_BO, &mut p)?;
        Ok(u32_at(&p, 8))
    }

    fn close_bo(&self, handle: u32) -> Result<(), i32> {
        let mut p = [0u8; 8];
        p[..4].copy_from_slice(&handle.to_le_bytes());
        self.ioctl(uapi::GEM_CLOSE, &mut p)
    }

    /// MMAP_BO, then fmap of `size` bytes.
    fn map(&self, handle: u32, size: usize, write: bool) -> Result<Map, String> {
        let mut p = [0u8; 16];
        p[..4].copy_from_slice(&handle.to_le_bytes());
        self.ioctl(uapi::MMAP_BO, &mut p).map_err(|e| format!("MMAP_BO {handle}: {}", errno_name(e)))?;
        let len = size.div_ceil(PAGE) * PAGE;
        let mut flags = syscall::MapFlags::PROT_READ | syscall::MapFlags::MAP_SHARED;
        if write {
            flags |= syscall::MapFlags::PROT_WRITE;
        }
        let map = syscall::Map { offset: u64_at(&p, 8) as usize, size: len, flags, address: 0 };
        let addr = unsafe { syscall::fmap(self.file.as_raw_fd() as usize, &map) }.map_err(|err| format!("fmap of BO {handle}: {}", errno_name(err.errno)))?;
        Ok(Map { addr, len })
    }

    fn submit(&self, s: &uapi::SubmitCl) -> Result<u64, i32> {
        let mut p = s.to_bytes();
        self.ioctl(uapi::SUBMIT_CL, &mut p)?;
        let seqno = u64_at(&p, uapi::SUBMIT_CL_SEQNO_AT);
        let mut w = [0u8; 16];
        w[..8].copy_from_slice(&seqno.to_le_bytes());
        w[8..].copy_from_slice(&u64::MAX.to_le_bytes());
        self.ioctl(uapi::WAIT_SEQNO, &mut w)?;
        Ok(seqno)
    }
}

/// An error of `what` as text.
fn e(what: &'static str) -> impl Fn(i32) -> String {
    move |errno| format!("{what}: {}", errno_name(errno))
}

/// The triangle's BOs, as the job's handle list orders them: 0 fragment
/// shader, 1 indices, 2 vertices, 3 vertex shader, 4 coordinate shader,
/// 5 render target.
struct Scene {
    handles: Vec<u32>,
    fb: Map,
    width: u32,
    height: u32,
    _data: Vec<Map>,
}

fn scene(dev: &Dev, width: u32, height: u32) -> Result<Scene, String> {
    let fs = dev.create_shader_bo(&qpu::bytes(&qpu::FLAT_COLOUR)).map_err(e("fragment shader"))?;
    let vs = dev.create_shader_bo(&qpu::bytes(&qpu::pass_through(3))).map_err(e("vertex shader"))?;
    let cs = dev.create_shader_bo(&qpu::bytes(&qpu::pass_through(7))).map_err(e("coordinate shader"))?;
    let mut vertices = Vec::new();
    for (x, y) in [(width / 2, height / 8), (width / 8, height * 7 / 8), (width * 7 / 8, height * 7 / 8)] {
        for w in cl::gl_vertex(width, height, x, y) {
            vertices.extend_from_slice(&w.to_le_bytes());
        }
    }
    let ib = dev.create_bo(4).map_err(e("index BO"))?;
    let vb = dev.create_bo(vertices.len()).map_err(e("vertex BO"))?;
    let fb_len = (width * height * 4) as usize;
    let fb = dev.create_bo(fb_len).map_err(e("render target"))?;
    let (im, vm, fm) = (dev.map(ib, 4, true)?, dev.map(vb, vertices.len(), true)?, dev.map(fb, fb_len, true)?);
    im.bytes()[..3].copy_from_slice(&[0, 1, 2]);
    vm.bytes()[..vertices.len()].copy_from_slice(&vertices);
    Ok(Scene { handles: vec![fs, ib, vb, vs, cs, fb], fb: fm, width, height, _data: vec![im, vm] })
}

/// The job as Mesa's vc4 would hand it over: Linux's bin list end
/// (INCREMENT_SEMAPHORE, FLUSH), one GL record.
fn job(sc: &Scene) -> uapi::SubmitCl {
    let (w, h) = (sc.width, sc.height);
    let mut bin_cl = cl::gl_triangle_bcl(w, h, 1, 2, 2);
    let n = bin_cl.len();
    bin_cl[n - 1] = cl::FLUSH;
    bin_cl.insert(n - 1, cl::INCREMENT_SEMAPHORE);
    let (mut shader_rec, mut uniforms) = (Vec::new(), Vec::new());
    uapi::gl_rec_to_streams(&cl::gl_triangle_rec(0, 3, 4, 2, TRIANGLE), &mut shader_rec, &mut uniforms);
    let (tx, ty) = cl::tiles(w, h);
    uapi::SubmitCl {
        bin_cl,
        shader_rec,
        shader_rec_count: 1,
        uniforms,
        bo_handles: sc.handles.clone(),
        width: w as u16,
        height: h as u16,
        max_x_tile: (tx - 1) as u8,
        max_y_tile: (ty - 1) as u8,
        color_write: uapi::Surface { hindex: 5, offset: 0, bits: cl::RENDER_CONFIG_FORMAT_RGBA8888 | cl::RENDER_CONFIG_MEMORY_FORMAT_LINEAR, flags: 0 },
        clear_color: [CLEAR, CLEAR],
        flags: uapi::SUBMIT_USE_CLEAR_COLOR,
        ..Default::default()
    }
}

/// Runs the triangle; checks the picture unless `check_only`.
fn draw(dev: &Dev, sc: &Scene, check_only: bool, what: &str) -> bool {
    draw_job(dev, sc, &job(sc), check_only, what)
}

/// The triangle with a fragment shader that branches and then resets the
/// uniforms address (qpu::branchy_colour): the colour only comes out right
/// if v3d21d put the uniform stream's address into uniform 0. The colour
/// read comes `gap` instructions after the reset.
/// Where the branch sits in the branching fragment shader: first (a),
/// after the scoreboard wait as Mesa's shaders start (b), after three nops (c).
fn branchy_lead(lead: char) -> Vec<u64> {
    use qpu::*;
    match lead {
        'b' => vec![
            nop(SIG_WAIT_FOR_SCOREBOARD),
            branch(0),
            nop(SIG_NONE),
            nop(SIG_NONE),
            nop(SIG_NONE),
            ldi(0, false, 4),
            nop(SIG_NONE),
            unif_reset(0),
            nop(SIG_NONE),
            nop(SIG_NONE),
            alu(SIG_PROG_END, W_TLB_COLOR_ALL, R_UNIF, MUX_A),
            nop(SIG_NONE),
            nop(SIG_SCOREBOARD_UNLOCK),
        ],
        'c' => [nop(SIG_NONE), nop(SIG_NONE), nop(SIG_NONE)].into_iter().chain(branchy_colour(2)).collect(),
        _ => branchy_colour(2),
    }
}

fn draw_lead(dev: &Dev, sc: &Scene, check_only: bool, lead: char) -> Result<bool, String> {
    let fs = dev.create_shader_bo(&qpu::bytes(&branchy_lead(lead))).map_err(e("branching fragment shader"))?;
    let mut s = job(sc);
    s.bo_handles[0] = fs;
    let mut rec = cl::gl_triangle_rec(0, 3, 4, 2, TRIANGLE);
    rec.fs_uniforms = vec![0, TRIANGLE];
    (s.shader_rec, s.uniforms) = (Vec::new(), Vec::new());
    uapi::gl_rec_to_streams(&rec, &mut s.shader_rec, &mut s.uniforms);
    let ok = draw_job(dev, sc, &s, check_only, &format!("triangle with branching fragment shader variant {lead}"));
    let _ = dev.close_bo(fs);
    Ok(ok)
}

fn draw_branchy(dev: &Dev, sc: &Scene, check_only: bool, gap: usize, with_branch: bool) -> Result<bool, String> {
    // Without the branch (and its delay slots): the reset alone.
    let code = qpu::branchy_colour(gap);
    let code = if with_branch { &code[..] } else { &code[4..] }; // from the ldi on
    let fs = dev.create_shader_bo(&qpu::bytes(code)).map_err(e("branching fragment shader"))?;
    let mut s = job(sc);
    s.bo_handles[0] = fs;
    let mut rec = cl::gl_triangle_rec(0, 3, 4, 2, TRIANGLE);
    rec.fs_uniforms = vec![0, TRIANGLE];
    (s.shader_rec, s.uniforms) = (Vec::new(), Vec::new());
    uapi::gl_rec_to_streams(&rec, &mut s.shader_rec, &mut s.uniforms);
    let ok = draw_job(dev, sc, &s, check_only, &format!("triangle with a {} fragment shader, colour read {gap} after the uniforms address reset", if with_branch { "branching" } else { "non-branching" }));
    let _ = dev.close_bo(fs);
    Ok(ok)
}

fn draw_job(dev: &Dev, sc: &Scene, s: &uapi::SubmitCl, check_only: bool, what: &str) -> bool {
    let fb = sc.fb.bytes();
    for p in fb.chunks_exact_mut(4) {
        p.copy_from_slice(&0xdead_beefu32.to_le_bytes());
    }
    let seqno = match dev.submit(s) {
        Ok(seqno) => seqno,
        Err(errno) => {
            say(&format!("FAIL: {what}: SUBMIT_CL: {}", errno_name(errno)));
            return false;
        }
    };
    if check_only {
        say(&format!("{what}: job {seqno} accepted (check only, picture not checked)"));
        return true;
    }
    let (w, h) = (sc.width, sc.height);
    let pixel = |x: u32, y: u32| u32_at(fb, ((y * w + x) * 4) as usize);
    let (mut tri, mut clear, mut other) = (0u64, 0u64, 0u64);
    // The colours that are neither, with their count and first pixel.
    let mut odd: Vec<(u32, u64, u32, u32)> = Vec::new();
    for (i, p) in fb[..(w * h * 4) as usize].chunks_exact(4).enumerate() {
        match u32_at(p, 0) {
            TRIANGLE => tri += 1,
            CLEAR => clear += 1,
            c => {
                other += 1;
                if let Some(k) = odd.iter().position(|o| o.0 == c) {
                    odd[k].1 += 1;
                } else if odd.len() < 6 {
                    odd.push((c, 1, i as u32 % w, i as u32 / w));
                }
            }
        }
    }
    for (c, n, x, y) in &odd {
        say(&format!("{what}: other colour {c:#010x}: {n} pixel(s), first at {x},{y}"));
    }
    let area = u64::from(w * 3 / 4) * u64::from(h * 3 / 4) / 2;
    let ok = tri.abs_diff(area) * 50 <= area && other == 0 && pixel(w / 2, h * 5 / 8) == TRIANGLE && pixel(1, 1) == CLEAR && pixel(w - 2, 1) == CLEAR;
    say(&format!(
        "{}: {what}: job {seqno}, {w}x{h}: {tri} triangle pixels (area {area}), {clear} clear, {other} other",
        if ok { "PASS" } else { "FAIL" }
    ));
    ok
}

/// One case v3d21d must refuse with `want`.
fn refused(what: &str, got: Result<(), i32>, want: i32) -> bool {
    let ok = got == Err(want);
    let answer = match got {
        Ok(()) => "accepted".to_string(),
        Err(e) => errno_name(e).to_string(),
    };
    say(&format!("{}: refused {what}: {answer} (expected {})", if ok { "PASS" } else { "FAIL" }, errno_name(want)));
    ok
}

fn refusals(dev: &Dev, sc: &Scene, check_only: bool) -> Result<bool, String> {
    let mut ok = true;
    let submit = |s: uapi::SubmitCl| dev.submit(&s).map(|_| ());

    // A handle that only another open file has.
    let other = Dev::open()?;
    let mut theirs = 0;
    for _ in 0..sc.handles.len() + 4 {
        theirs = other.create_bo(PAGE).map_err(|e| format!("second file: CREATE_BO: {}", errno_name(e)))?;
    }
    let mut s = job(sc);
    s.bo_handles[2] = theirs;
    ok &= refused(&format!("a BO handle of another open file ({theirs}) in SUBMIT_CL"), submit(s), syscall::ENOENT);
    let mut p = [0u8; 16];
    p[..4].copy_from_slice(&theirs.to_le_bytes());
    ok &= refused("MMAP_BO of another file's BO", dev.ioctl(uapi::MMAP_BO, &mut p), syscall::ENOENT);
    drop(other);

    // Shader BOs: read only, never a render target, checked code only.
    let write_map = dev.map(sc.handles[0], 8, true).map(|_| ()).map_err(|why| if why.ends_with("EACCES") { syscall::EACCES } else { syscall::EIO });
    ok &= refused("a writable mapping of a shader BO", write_map, syscall::EACCES);
    match dev.map(sc.handles[0], 8, false) {
        Ok(m) => {
            let same = m.bytes()[..8] == qpu::bytes(&qpu::FLAT_COLOUR)[..8];
            say(&format!("{}: a shader BO maps for reading, code as created: {same}", if same { "PASS" } else { "FAIL" }));
            ok &= same;
        }
        Err(why) => {
            say(&format!("FAIL: a shader BO for reading: {why}"));
            ok = false;
        }
    }
    // A mapping made writable afterwards (Linux 0c9e63676395): the kernel
    // may allow it, but the client only ever maps a copy, so the code V3D
    // runs stays as checked and the next triangle still draws.
    match dev.map(sc.handles[0], 8, false) {
        Ok(m) => match unsafe { syscall::mprotect(m.addr, m.len, syscall::MapFlags::PROT_READ | syscall::MapFlags::PROT_WRITE) } {
            Err(err) => say(&format!("PASS: mprotect of a shader BO mapping to writable refused: {}", errno_name(err.errno))),
            Ok(_) => {
                m.bytes().fill(0xff);
                say("NOTE: the kernel let mprotect make a shader BO mapping writable; its bytes were overwritten");
                ok &= draw(dev, sc, check_only, "triangle after writing through the mprotect'ed mapping");
            }
        },
        Err(why) => {
            say(&format!("FAIL: a shader BO for reading: {why}"));
            ok = false;
        }
    }
    let mut s = job(sc);
    s.color_write.hindex = 0;
    ok &= refused("a shader BO as the render target", submit(s), syscall::EINVAL);
    // A plain BO where the record wants a shader (Linux 15da41dff1f6), and
    // a BO index one past the handle list (Linux 1fbbd14add40).
    let plain = dev.create_bo(PAGE).map_err(|e| format!("CREATE_BO: {}", errno_name(e)))?;
    let mut s = job(sc);
    s.bo_handles[0] = plain;
    ok &= refused("a plain BO as the fragment shader", submit(s), syscall::EINVAL);
    let mut s = job(sc);
    let (mut rec, mut unif) = (Vec::new(), Vec::new());
    uapi::gl_rec_to_streams(&cl::gl_triangle_rec(0, 3, sc.handles.len() as u32, 2, TRIANGLE), &mut rec, &mut unif);
    (s.shader_rec, s.uniforms) = (rec, unif);
    ok &= refused("a coordinate shader index equal to the handle count", submit(s), syscall::EINVAL);
    let _ = dev.close_bo(plain);
    let mut vpm_dma = qpu::pass_through(3);
    vpm_dma[0] = 0xe002_0ca7_0000_0000; // ldi to VPM_ADDR (DMA): never
    ok &= refused("a shader that writes VPM_ADDR", dev.create_shader_bo(&qpu::bytes(&vpm_dma)).map(|_| ()), syscall::EINVAL);

    // The bin list.
    let mut s = job(sc);
    let n = s.bin_cl.len();
    s.bin_cl.splice(n - 2..n - 2, [cl::BRANCH, 0, 0, 0, 0]);
    ok &= refused("a branch in the bin list", submit(s), syscall::EINVAL);
    let mut s = job(sc);
    // The maximum index of the primitive list: 3 is past the 3 vertices.
    let at = s.bin_cl.len() - 6;
    s.bin_cl[at..at + 4].copy_from_slice(&3u32.to_le_bytes());
    ok &= refused("a maximum index past the vertex BO", submit(s), syscall::EINVAL);

    // The render target and the job.
    let mut s = job(sc);
    s.width = (sc.width + 64) as u16;
    let (tx, _) = cl::tiles(sc.width + 64, sc.height);
    s.max_x_tile = (tx - 1) as u8;
    ok &= refused("a render target smaller than the surface", submit(s), syscall::EINVAL);
    let mut s = job(sc);
    s.out_sync = 1;
    ok &= refused("a sync object", submit(s), syscall::EINVAL);
    let mut s = job(sc);
    s.zs_write = uapi::Surface { hindex: 5, ..Default::default() };
    ok &= refused("a Z/S surface", submit(s), syscall::EINVAL);

    // A closed BO.
    let spare = dev.create_bo(PAGE).map_err(|e| format!("CREATE_BO: {}", errno_name(e)))?;
    dev.close_bo(spare).map_err(|e| format!("GEM_CLOSE: {}", errno_name(e)))?;
    let mut s = job(sc);
    s.bo_handles[1] = spare;
    ok &= refused("a closed BO", submit(s), syscall::ENOENT);
    ok &= refused("GEM_CLOSE of a closed BO", dev.close_bo(spare), syscall::ENOENT);
    Ok(ok)
}

/// Jobs Mesa sends that the triangle does not cover: a part of the surface
/// (min/max tiles, a scissored draw) and a depth-only target without a
/// colour surface (a shadow map). Both as Linux's vc4_get_rcl() allows.
fn partial_and_depth_only(dev: &Dev, sc: &Scene, check_only: bool) -> Result<bool, String> {
    let mut ok = true;
    let (w, h) = (sc.width, sc.height);
    let (tx, ty) = cl::tiles(w, h);
    let fb = sc.fb.bytes();
    let fill = |fb: &mut [u8]| {
        for p in fb.chunks_exact_mut(4) {
            p.copy_from_slice(&0xdead_beefu32.to_le_bytes());
        }
    };
    let pixel = |fb: &[u8], x: u32, y: u32| u32_at(fb, ((y * w + x) * 4) as usize);
    // The top-left tile only (64x64): cleared there, untouched elsewhere.
    fill(fb);
    let mut s = job(sc);
    (s.max_x_tile, s.max_y_tile) = (0, 0);
    match dev.submit(&s) {
        Ok(seqno) if check_only => say(&format!("PASS: tile 0,0 only: job {seqno} accepted (check only)")),
        Ok(seqno) => {
            let (inside, outside) = (pixel(fb, 1, 1), pixel(fb, w - 2, h - 2));
            let good = inside == CLEAR && outside == 0xdead_beef;
            say(&format!("{}: tile 0,0 only: job {seqno}, pixel 1,1 {inside:#010x} (clear), pixel {},{} {outside:#010x} (untouched)", if good { "PASS" } else { "FAIL" }, w - 2, h - 2));
            ok &= good;
        }
        Err(errno) => {
            say(&format!("FAIL: tile 0,0 only: SUBMIT_CL: {}", errno_name(errno)));
            ok = false;
        }
    }
    // Depth only: Z/S (T format) into its own BO, no colour store.
    let zs_bits = 2 | 1 << 4; // VC4_LOADSTORE_TILE_BUFFER_ZS, T format
    let zs_len = cl::loadstore_surface(zs_bits, w, h)? as usize;
    let zs = dev.create_bo(zs_len).map_err(e("Z/S BO"))?;
    fill(fb);
    let mut s = job(sc);
    s.bo_handles.push(zs);
    s.color_write.hindex = uapi::NO_SURFACE;
    s.zs_write = uapi::Surface { hindex: 6, offset: 0, bits: zs_bits, flags: 0 };
    match dev.submit(&s) {
        Ok(seqno) if check_only => say(&format!("PASS: depth only: job {seqno} accepted (check only)")),
        Ok(seqno) => {
            let untouched = fb[..(w * h * 4) as usize].chunks_exact(4).all(|p| u32_at(p, 0) == 0xdead_beef);
            say(&format!("{}: depth only: job {seqno}, the colour BO untouched: {untouched}", if untouched { "PASS" } else { "FAIL" }));
            ok &= untouched;
        }
        Err(errno) => {
            say(&format!("FAIL: depth only: SUBMIT_CL: {}", errno_name(errno)));
            ok = false;
        }
    }
    let submit = |s: uapi::SubmitCl| dev.submit(&s).map(|_| ());
    let mut s = job(sc);
    s.color_write.hindex = uapi::NO_SURFACE;
    ok &= refused("a job with neither a colour nor a Z/S write", submit(s), syscall::EINVAL);
    let mut s = job(sc);
    s.max_x_tile = tx as u8;
    ok &= refused("a tile past the surface", submit(s), syscall::EINVAL);
    let mut s = job(sc);
    (s.min_y_tile, s.max_y_tile) = ((ty - 1) as u8, 0);
    ok &= refused("a tile range that ends before it starts", submit(s), syscall::EINVAL);
    let _ = dev.close_bo(zs);
    Ok(ok)
}

fn main() {
    let (mut width, mut height, mut loops, mut check_only) = (256u32, 256u32, 1u32, false);
    let mut lead: Option<char> = None;
    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        let mut num = |what: &str| args.next().and_then(|v| v.parse().ok()).unwrap_or_else(|| {
            say(&format!("FAIL: {what} needs a number"));
            process::exit(2)
        });
        match arg.as_str() {
            "--width" => width = num("--width"),
            "--height" => height = num("--height"),
            "--loops" => loops = num("--loops"),
            "--check-only" => check_only = true,
            "--lead" => {
                lead = args.next().and_then(|v| v.chars().next()).filter(|c| "abc".contains(*c));
                if lead.is_none() {
                    say("FAIL: --lead needs a, b or c");
                    process::exit(2);
                }
            }
            _ => {
                say(&format!("FAIL: unknown argument {arg}; usage: v3d21client [--width W] [--height H] [--loops N] [--check-only] [--lead a|b|c]"));
                process::exit(2);
            }
        }
    }
    if !(64..=2048).contains(&width) || !(64..=2048).contains(&height) {
        say("FAIL: width and height 64 to 2048");
        process::exit(2);
    }
    let run = || -> Result<bool, String> {
        let dev = Dev::open()?;
        let ident0 = dev.param(uapi::PARAM_V3D_IDENT0).map_err(|e| format!("GET_PARAM: {}", errno_name(e)))? as u32;
        let threaded = dev.param(uapi::PARAM_SUPPORTS_THREADED_FS).map_err(|e| format!("GET_PARAM: {}", errno_name(e)))?;
        say(&format!("V3D_IDENT0 {ident0:#010x}, threaded fragment shaders {threaded}"));
        if ident0 != IDENT0 && !check_only {
            return Err(format!("V3D_IDENT0 {ident0:#010x}: v3d21d has no V3D (use --check-only in QEMU)"));
        }
        let sc = scene(&dev, width, height)?;
        let mut ok = true;
        for n in 1..=loops {
            ok &= draw(&dev, &sc, check_only, &format!("triangle {n} of {loops}"));
        }
        ok &= refusals(&dev, &sc, check_only)?;
        ok &= partial_and_depth_only(&dev, &sc, check_only)?;
        let branches = dev.param(uapi::PARAM_SUPPORTS_BRANCHES).map_err(|e| format!("GET_PARAM: {}", errno_name(e)))?;
        say(&format!("{}: shader branches supported: {branches}", if branches == 1 { "PASS" } else { "FAIL" }));
        ok &= branches == 1;
        // The first branching job of this run (after boot: Tests 1315/1316).
        if let Some(l) = lead {
            ok &= draw_lead(&dev, &sc, check_only, l)?;
        }
        for l in ['a', 'b', 'c'] {
            ok &= draw_lead(&dev, &sc, check_only, l)?;
        }
        for gap in [2, 3, 4, 6] {
            ok &= draw_branchy(&dev, &sc, check_only, gap, true)?;
        }
        ok &= draw_branchy(&dev, &sc, check_only, 2, false)?;
        ok &= draw(&dev, &sc, check_only, "triangle after the refused calls");
        Ok(ok)
    };
    match run() {
        Ok(true) => {
            say("PASS: all");
            process::exit(0);
        }
        Ok(false) => {
            say("FAIL: see above");
            process::exit(1);
        }
        Err(why) => {
            say(&format!("FAIL: {why}"));
            process::exit(1);
        }
    }
}
