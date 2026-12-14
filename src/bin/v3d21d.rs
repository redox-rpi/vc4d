// SPDX-License-Identifier: GPL-2.0-only
//
// v3d21d: the V3D 2.1 daemon of the BCM2837 (Pi 3 family), redox-rpi#664
// step 3b. It powers V3D up as v3d21probe does (hw.rs), then serves
// /scheme/v3d with the vc4 ioctls of Linux (v3d21/uapi.rs): CREATE_BO,
// CREATE_SHADER_BO, MMAP_BO, SUBMIT_CL, WAIT_SEQNO, WAIT_BO, GET_PARAM and
// GEM_CLOSE.
//
// V3D 2.1 has no MMU: a control list or a shader record can make it read
// or write any memory. So, as Linux's vc4 driver does:
// - Only root may open /scheme/v3d. Each open file has its own BOs, named
//   by handles that mean nothing in another file.
// - BOs are physically contiguous memory (common::dma, uncached on
//   aarch64, so neither the CPU nor V3D needs a cache flush). A client
//   maps a BO with fmap on its file at the offset MMAP_BO answers
//   (handle << 32), MAP_SHARED.
// - Shaders come only through CREATE_SHADER_BO: the daemon copies the code
//   into a BO of its own, checks it (qpu.rs) as a fragment and as a
//   vertex/coordinate shader, and refuses it if neither check passes. A
//   shader BO can be mapped only for reading, and it can never be a render
//   target.
// - SUBMIT_CL takes the bin control list, the shader record stream and
//   the uniform stream as Linux does, never addresses: every BO is an
//   index into the job's handle list, and each handle must be a BO of the
//   submitting file. The daemon cuts the streams into records (uapi.rs),
//   checks and copies the bin list and records (cl.rs), with real
//   addresses only in its own copies, and builds the render control list
//   itself from the one render target the job names (RGBA8888, linear,
//   cleared to the clear colour). Every other surface, sync objects,
//   perfmon and multisampling are refused.
// - A job that does not end within a second resets V3D (the GRAFX power
//   domain off and on, as Linux's vc4_reset()) and answers EIO.
//
// Jobs run one at a time and to the end inside SUBMIT_CL, so WAIT_SEQNO
// and WAIT_BO never wait. Each job logs the V3D clock (CM_V3DCTL,
// CM_V3DDIV, the firmware's V3D and core clock), V3D_ERRSTAT with its bits
// named before the job, after bin and after render, and how long bin and
// render took: polls every 100 us, and the longest gap between two polls,
// so a slow job shows whether V3D or the scheduler was slow. ERRSTAT is
// logged, never a reason to fail a job (bit 8 VPMEFNA, Pi test 976).
//
// If V3D does not power up (QEMU has none), v3d21d serves the scheme
// anyway with jobs checked but never run, and GET_PARAM V3D_IDENT0
// answers 0, so a client can tell (v3d21client --check-only).
//
// Started at boot by redox-rpi's experiment v3d21d.

use std::collections::BTreeMap;
use std::fmt::Display;
use std::fs;
use std::io::Write as _;
use std::process;
use std::thread;
use std::time::{Duration, Instant};

use common::dma::Dma;
use redox_scheme::scheme::{SchemeState, SchemeSync};
use redox_scheme::{CallerCtx, OpenResult, RequestKind, Response, SignalBehavior, Socket};
use scheme_utils::{FpathWriter, HandleMap};
use syscall::error::{EACCES, EBADF, EINVAL, EIO, ENOENT, ENOMEM, ENOSYS, Error, Result};
use syscall::flag::{MapFlags, MunmapFlags};
use syscall::schemev2::NewFdFlags;

#[path = "v3d21/cl.rs"]
#[allow(dead_code)]
mod cl;
#[path = "v3d21/hw.rs"]
mod hw;
#[path = "v3d21/qpu.rs"]
#[allow(dead_code)]
mod qpu;
#[path = "v3d21/uapi.rs"]
#[allow(dead_code)]
mod uapi;

use hw::*;
use qpu::{Kind, ShaderInfo};
use uapi::{u32_at, u64_at};

const PAGE: usize = 4096;
/// fmap offsets: the BO handle above bit 32.
const MAP_ID_SHIFT: u32 = 32;
/// The largest BO: a 2048x2048 RGBA8888 surface. Without the kernel's
/// larger contiguous runs (redox-rpi#1091) the allocation stops at 4 MiB.
const MAX_BO: usize = 16 << 20;
/// 4096 instructions, as qpu.rs allows.
const MAX_SHADER: usize = 4096 * 8;
const JOB_TIMEOUT: Duration = Duration::from_secs(1);
/// Tile allocation memory for the binner's further blocks, per job.
const BIN_OVERFLOW: u32 = 256 * 1024;

struct Bo {
    mem: Dma<[u8]>,
    /// Bytes the client asked for; the BO is whole pages.
    size: u32,
    /// Set for a shader BO: what the check found, per stage.
    fragment: Option<ShaderInfo>,
    vertex: Option<ShaderInfo>,
}

impl Bo {
    fn bus(&self) -> u32 {
        RAM_BUS | self.mem.physical() as u32
    }
    fn is_shader(&self) -> bool {
        self.fragment.is_some() || self.vertex.is_some()
    }
}

/// Zeroed, physically contiguous memory, whole pages.
fn alloc(bytes: usize) -> std::result::Result<Dma<[u8]>, String> {
    let len = bytes.div_ceil(PAGE).max(1) * PAGE;
    Dma::<[u8]>::zeroed_slice(len).map(|dma| unsafe { dma.assume_init() }).map_err(|err| format!("no contiguous memory for {len} bytes: {err}"))
}

struct Client {
    bos: BTreeMap<u32, Bo>,
    next: u32,
}

enum Handle {
    Root,
    Client(Client),
}

/// How long V3D took for one half of a job.
struct Waited {
    time: Duration,
    polls: u32,
    longest_gap: Duration,
}

impl Display for Waited {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} us ({} polls, longest gap {} us)", self.time.as_micros(), self.polls, self.longest_gap.as_micros())
    }
}

struct Gpu {
    pm: Regs,
    asb: Regs,
    cm: Regs,
    v3d: Regs,
}

impl Gpu {
    /// Powers V3D up if V3D_IDENT0 does not answer, under the SoC
    /// watchdog (a hung bus access resets the Pi), with the V3D clock on
    /// the crystal during the power-up (vc4d#51); then
    /// vc4_v3d_init_hw().
    fn power_up(&self) -> std::result::Result<(), String> {
        // The async bridge block is always powered: a safe first read. No
        // "brdg" (QEMU, another SoC) means no V3D here, and no watchdog
        // (QEMU resets at once when it is armed).
        let id = self.asb.read(ASB_AXI_BRDG_ID);
        if id != BCM2835_BRDG_ID {
            return Err(format!("bridge id {id:#x}, not \"brdg\" ({BCM2835_BRDG_ID:#x}): no V3D 2.1 here"));
        }
        // bcm2835_wdt_start()
        self.pm.write(PM_WDOG, PM_PASSWORD | ((WATCHDOG_SECS << 16) & PM_WDOG_TIME_SET));
        let cur = self.pm.read(PM_RSTC);
        self.pm.write(PM_RSTC, PM_PASSWORD | (cur & PM_RSTC_WRCFG_CLR) | PM_RSTC_WRCFG_FULL_RESET);
        let result = if self.v3d.read(V3D_IDENT0) == V3D_EXPECTED_IDENT0 {
            Ok(())
        } else {
            let saved = cm_v3d_slow(&self.cm);
            let result = grafx_power_on(&self.pm, &self.asb, 0);
            cm_v3d_restore(&self.cm, saved);
            result
        };
        let result = result.and_then(|()| match self.v3d.read(V3D_IDENT0) {
            V3D_EXPECTED_IDENT0 => Ok(()),
            i0 => Err(format!("V3D_IDENT0 {i0:#010x}, expected {V3D_EXPECTED_IDENT0:#010x}")),
        });
        // bcm2835_wdt_stop()
        self.pm.write(PM_RSTC, PM_PASSWORD | PM_RSTC_RESET);
        if result.is_ok() {
            self.v3d.write(V3D_VPMBASE, 0);
        }
        result
    }

    /// The V3D clock as the clock manager has it, and as the firmware
    /// reports it (its governor may change it).
    fn clock(&self) -> String {
        let (ctl, div) = (self.cm.read(CM_V3DCTL) & 0x00ff_ffff, self.cm.read(CM_V3DDIV) & 0x00ff_ffff);
        let firmware = fs::read_to_string("/scheme/rpi-firmware/clocks")
            .map(|text| text.lines().filter(|l| l.starts_with("v3d ") || l.starts_with("core ")).collect::<Vec<_>>().join(", "))
            .unwrap_or_else(|err| format!("({err})"));
        format!(
            "CM_V3DCTL {ctl:#x} (source {}, {}), CM_V3DDIV {div:#x} (divider {:.3}), firmware {firmware}",
            ctl & CM_SRC_MASK,
            if ctl & CM_ENABLE != 0 { "on" } else { "off" },
            f64::from(div) / 4096.0
        )
    }

    fn state(&self) -> String {
        let v3d = &self.v3d;
        format!(
            "CT0CS {:#x} CT0CA {:#x} CT1CS {:#x} CT1CA {:#x} PCS {:#x} BPCA {:#x} BPCS {:#x} ERRSTAT {}",
            v3d.read(V3D_CT0CS),
            v3d.read(V3D_CT0CA),
            v3d.read(V3D_CT1CS),
            v3d.read(V3D_CT1CA),
            v3d.read(V3D_PCS),
            v3d.read(V3D_BPCA),
            v3d.read(V3D_BPCS),
            errstat(v3d.read(V3D_ERRSTAT))
        )
    }

    /// Waits until the frame counter `reg` leaves `from`.
    fn wait(&self, reg: usize, from: u32) -> Option<Waited> {
        let start = Instant::now();
        let (mut last, mut polls, mut longest_gap) = (start, 0, Duration::ZERO);
        loop {
            let now = Instant::now();
            longest_gap = longest_gap.max(now - last);
            last = now;
            polls += 1;
            if self.v3d.read(reg) & 0xff != from {
                return Some(Waited { time: start.elapsed(), polls, longest_gap });
            }
            if start.elapsed() > JOB_TIMEOUT {
                return None;
            }
            thread::sleep(Duration::from_micros(100));
        }
    }

    /// vc4_flush_caches(), the bin job on thread 0 and, once it flushed,
    /// the render job on thread 1 (polled instead of the FLDONE and FRDONE
    /// interrupts). Err after a timeout.
    fn run(&self, job: u64, bcl: (u32, u32), rcl: (u32, u32)) -> std::result::Result<(), String> {
        let v3d = &self.v3d;
        let clock = self.clock();
        v3d.write(V3D_L2CACTL, V3D_L2CACTL_L2CCLR);
        v3d.write(V3D_SLCACTL, 0x0f0f_0f0f);
        let before = errstat(v3d.read(V3D_ERRSTAT));
        let (bfc, rfc) = (v3d.read(V3D_BFC) & 0xff, v3d.read(V3D_RFC) & 0xff);
        v3d.write(V3D_CT0CA, bcl.0);
        v3d.write(V3D_CT0EA, bcl.0 + bcl.1);
        let Some(bin) = self.wait(V3D_BFC, bfc) else {
            return Err(format!("the bin job did not flush within {} ms: {}", JOB_TIMEOUT.as_millis(), self.state()));
        };
        let after_bin = errstat(v3d.read(V3D_ERRSTAT));
        v3d.write(V3D_CT1CA, rcl.0);
        v3d.write(V3D_CT1EA, rcl.0 + rcl.1);
        let Some(render) = self.wait(V3D_RFC, rfc) else {
            return Err(format!("the render job did not end within {} ms: {}", JOB_TIMEOUT.as_millis(), self.state()));
        };
        say(&format!(
            "job {job}: bin {bin}, render {render}; ERRSTAT before {before}, after bin {after_bin}, after render {}; clock: {clock}",
            errstat(v3d.read(V3D_ERRSTAT))
        ));
        Ok(())
    }

    /// vc4_reset(): GRAFX off and on again.
    fn reset(&self) -> std::result::Result<(), String> {
        grafx_power_off(&self.pm, &self.asb);
        self.power_up()
    }
}

struct V3d21 {
    handles: HandleMap<Handle>,
    /// None: V3D did not power up; jobs are checked, never run.
    gpu: Option<Gpu>,
    idents: [u32; 3],
    seqno: u64,
}

/// Logs why a call was refused and returns the error for it.
fn refuse(id: usize, what: &str, why: impl Display, errno: i32) -> Error {
    say(&format!("client {id}: {what} refused: {why}"));
    Error::new(errno)
}

fn need(id: usize, what: &str, payload: &[u8], bytes: usize) -> Result<()> {
    if payload.len() < bytes {
        return Err(refuse(id, what, format!("{} bytes, needs {bytes}", payload.len()), EINVAL));
    }
    Ok(())
}

impl V3d21 {
    fn client(&mut self, id: usize) -> Result<&mut Client> {
        match self.handles.get_mut(id)? {
            Handle::Client(client) => Ok(client),
            Handle::Root => Err(Error::new(EBADF)),
        }
    }

    fn ioctl(&mut self, id: usize, func: u64, p: &mut [u8]) -> Result<usize> {
        match func {
            uapi::GET_PARAM => {
                need(id, "GET_PARAM", p, 16)?;
                self.client(id)?;
                let value = match u32_at(p, 0) {
                    n @ (uapi::PARAM_V3D_IDENT0 | uapi::PARAM_V3D_IDENT1 | uapi::PARAM_V3D_IDENT2) => self.idents[n as usize],
                    // No branches, ETC1, threaded fragment shaders, fixed
                    // render order, madvise or perfmon.
                    uapi::PARAM_SUPPORTS_BRANCHES..=uapi::PARAM_SUPPORTS_PERFMON => 0,
                    n => return Err(refuse(id, "GET_PARAM", format!("parameter {n}"), EINVAL)),
                };
                p[8..16].copy_from_slice(&u64::from(value).to_le_bytes());
                Ok(0)
            }
            uapi::CREATE_BO => {
                need(id, "CREATE_BO", p, 16)?;
                let (size, flags) = (u32_at(p, 0) as usize, u32_at(p, 4));
                if size == 0 || size > MAX_BO || flags != 0 {
                    return Err(refuse(id, "CREATE_BO", format!("size {size}, flags {flags:#x}"), EINVAL));
                }
                let mem = alloc(size).map_err(|why| refuse(id, "CREATE_BO", why, ENOMEM))?;
                let handle = self.insert(id, Bo { mem, size: size as u32, fragment: None, vertex: None })?;
                p[8..12].copy_from_slice(&handle.to_le_bytes());
                Ok(0)
            }
            uapi::CREATE_SHADER_BO => {
                need(id, "CREATE_SHADER_BO", p, uapi::CREATE_SHADER_BO_BYTES)?;
                let (size, flags) = (u32_at(p, 0) as usize, u32_at(p, 4));
                let code = &p[uapi::CREATE_SHADER_BO_BYTES..];
                if size == 0 || size > MAX_SHADER || flags != 0 || code.len() != size {
                    return Err(refuse(id, "CREATE_SHADER_BO", format!("size {size}, {} bytes of code, flags {flags:#x}", code.len()), EINVAL));
                }
                let fragment = qpu::validate_kind(code, Kind::Fragment);
                let vertex = qpu::validate_kind(code, Kind::Vertex);
                if let (Err(f), Err(v)) = (&fragment, &vertex) {
                    return Err(refuse(id, "CREATE_SHADER_BO", format!("as a fragment shader: {f}; as a vertex shader: {v}"), EINVAL));
                }
                let mut mem = alloc(size).map_err(|why| refuse(id, "CREATE_SHADER_BO", why, ENOMEM))?;
                mem[..size].copy_from_slice(code);
                let info = fragment.as_ref().or(vertex.as_ref()).map(|i| (i.instructions, i.uniforms)).unwrap_or_default();
                let handle = self.insert(id, Bo { mem, size: size as u32, fragment: fragment.as_ref().ok().copied(), vertex: vertex.as_ref().ok().copied() })?;
                say(&format!(
                    "client {id}: shader BO {handle}: {} instructions, {} uniform(s), fragment shader {}, vertex shader {}",
                    info.0,
                    info.1,
                    if fragment.is_ok() { "yes" } else { "no" },
                    if vertex.is_ok() { "yes" } else { "no" },
                ));
                p[8..12].copy_from_slice(&handle.to_le_bytes());
                Ok(0)
            }
            uapi::MMAP_BO => {
                need(id, "MMAP_BO", p, 16)?;
                let handle = u32_at(p, 0);
                if !self.client(id)?.bos.contains_key(&handle) {
                    return Err(refuse(id, "MMAP_BO", format!("handle {handle} is no BO of this file"), ENOENT));
                }
                p[8..16].copy_from_slice(&(u64::from(handle) << MAP_ID_SHIFT).to_le_bytes());
                Ok(0)
            }
            uapi::GEM_CLOSE => {
                need(id, "GEM_CLOSE", p, 4)?;
                let handle = u32_at(p, 0);
                // Jobs run to the end inside SUBMIT_CL: no job uses it now.
                match self.client(id)?.bos.remove(&handle) {
                    Some(_) => Ok(0),
                    None => Err(refuse(id, "GEM_CLOSE", format!("handle {handle} is no BO of this file"), ENOENT)),
                }
            }
            uapi::WAIT_SEQNO => {
                need(id, "WAIT_SEQNO", p, 16)?;
                self.client(id)?;
                let seqno = u64_at(p, 0);
                if seqno > self.seqno {
                    return Err(refuse(id, "WAIT_SEQNO", format!("job {seqno} was never submitted (last {})", self.seqno), EINVAL));
                }
                Ok(0)
            }
            uapi::WAIT_BO => {
                need(id, "WAIT_BO", p, 16)?;
                let handle = u32_at(p, 0);
                if !self.client(id)?.bos.contains_key(&handle) {
                    return Err(refuse(id, "WAIT_BO", format!("handle {handle} is no BO of this file"), ENOENT));
                }
                Ok(0)
            }
            uapi::SUBMIT_CL => self.submit(id, p),
            _ => Err(refuse(id, "ioctl", format!("function {func:#x}"), ENOSYS)),
        }
    }

    fn insert(&mut self, id: usize, bo: Bo) -> Result<u32> {
        let client = self.client(id)?;
        let handle = client.next;
        client.next += 1;
        client.bos.insert(handle, bo);
        Ok(handle)
    }

    fn submit(&mut self, id: usize, p: &mut [u8]) -> Result<usize> {
        let what = "SUBMIT_CL";
        let s = uapi::SubmitCl::parse(p).map_err(|why| refuse(id, what, why, EINVAL))?;
        let bad = |why: String| refuse(id, what, why, EINVAL);
        if s.perfmonid != 0 || s.in_sync != 0 || s.out_sync != 0 {
            return Err(bad(format!("perfmon {}, in sync {}, out sync {}: not supported", s.perfmonid, s.in_sync, s.out_sync)));
        }
        let order = uapi::SUBMIT_FIXED_RCL_ORDER | uapi::SUBMIT_RCL_ORDER_INCREASING_X | uapi::SUBMIT_RCL_ORDER_INCREASING_Y;
        if s.flags & !(uapi::SUBMIT_USE_CLEAR_COLOR | order) != 0 || s.flags & uapi::SUBMIT_USE_CLEAR_COLOR == 0 {
            return Err(bad(format!("flags {:#x}: the render target is always cleared (VC4_SUBMIT_CL_USE_CLEAR_COLOR)", s.flags)));
        }
        let (width, height) = (u32::from(s.width), u32::from(s.height));
        if width == 0 || height == 0 || width > 2048 || height > 2048 {
            return Err(bad(format!("surface {width}x{height}: 1 to 2048 each")));
        }
        let (tx, ty) = cl::tiles(width, height);
        if (s.min_x_tile, s.min_y_tile) != (0, 0) || (u32::from(s.max_x_tile) + 1, u32::from(s.max_y_tile) + 1) != (tx, ty) {
            return Err(bad(format!(
                "tiles {},{} to {},{}: the whole surface, 0,0 to {},{}",
                s.min_x_tile,
                s.min_y_tile,
                s.max_x_tile,
                s.max_y_tile,
                tx - 1,
                ty - 1
            )));
        }
        for (surface, name) in [(&s.color_read, "colour read"), (&s.zs_read, "Z/S read"), (&s.zs_write, "Z/S write"), (&s.msaa_color_write, "MSAA colour"), (&s.msaa_zs_write, "MSAA Z/S")] {
            if surface.hindex != uapi::NO_SURFACE {
                return Err(bad(format!("{name} surface: not supported, only a colour write")));
            }
        }
        let cw = s.color_write;
        if cw.bits != cl::RENDER_CONFIG_FORMAT_RGBA8888 | cl::RENDER_CONFIG_MEMORY_FORMAT_LINEAR || cw.flags != 0 {
            return Err(bad(format!("colour write bits {:#x}, flags {:#x}: only RGBA8888, linear", cw.bits, cw.flags)));
        }
        let states = cl::gl_shader_states(&s.bin_cl);
        if states.len() != s.shader_rec_count as usize {
            return Err(bad(format!("{} shader records, the bin list has {} GL_SHADER_STATE packets", s.shader_rec_count, states.len())));
        }

        let V3d21 { handles, gpu, seqno, .. } = self;
        let Handle::Client(client) = handles.get(id)? else {
            return Err(Error::new(EBADF));
        };
        // Only this file's BOs.
        let mut own = Vec::with_capacity(s.bo_handles.len());
        for (i, h) in s.bo_handles.iter().enumerate() {
            own.push(client.bos.get(h).ok_or_else(|| refuse(id, what, format!("BO index {i}: handle {h} is no BO of this file"), ENOENT))?);
        }
        let fb = own.get(cw.hindex as usize).ok_or_else(|| bad(format!("colour write: BO index {} of {}", cw.hindex, own.len())))?;
        if fb.is_shader() {
            return Err(bad(format!("colour write: BO index {} is a shader BO", cw.hindex)));
        }
        let fb_end = u64::from(cw.offset) + u64::from(width) * u64::from(height) * 4;
        if cw.offset % 16 != 0 || fb_end > u64::from(fb.size) {
            return Err(bad(format!("colour write: {width}x{height} from offset {} ends at {fb_end}, BO {} has {} bytes", cw.offset, cw.hindex, fb.size)));
        }
        let uniforms_of = |i: u32, kind: Kind| -> std::result::Result<u32, String> {
            let bo = own.get(i as usize).ok_or(format!("index {i} of {}", own.len()))?;
            match kind {
                Kind::Fragment => bo.fragment,
                Kind::Vertex => bo.vertex,
            }
            .map(|info| info.uniforms)
            .ok_or(format!("did not pass the {kind:?} check"))
        };
        let mut recs = uapi::gl_recs_from_streams(&states, &s.shader_rec, &s.uniforms, &uniforms_of).map_err(bad)?;
        let mut bos: Vec<cl::Bo> = own
            .iter()
            .map(|b| cl::Bo { bus: b.bus(), size: b.size, data: &b.mem[..b.size as usize], shader: b.fragment.or(b.vertex) })
            .collect();
        // A BO that passed both checks stands as its fragment shader in
        // the list; as a vertex or coordinate shader it gets a second entry.
        for rec in &mut recs {
            for index in [&mut rec.vs_bo, &mut rec.cs_bo] {
                if let Some(b) = own.get(*index as usize)
                    && b.fragment.is_some()
                    && b.vertex.is_some()
                {
                    bos.push(cl::Bo { bus: b.bus(), size: b.size, data: &b.mem[..b.size as usize], shader: b.vertex });
                    *index = bos.len() as u32 - 1;
                }
            }
        }
        let job = cl::BinJob { bcl: &s.bin_cl, recs: &[], gl_recs: &recs, bos: &bos, width, height };
        let (state_len, alloc_len, recs_len, unif_len) = cl::sizes(&job, BIN_OVERFLOW);
        let mem = |len: u32| alloc(len as usize).map_err(|why| refuse(id, what, why, ENOMEM));
        let (tile_state, tile_alloc, mut rec_mem, mut unif_mem) = (mem(state_len)?, mem(alloc_len)?, mem(recs_len)?, mem(unif_len)?);
        let bus = |dma: &Dma<[u8]>| RAM_BUS | dma.physical() as u32;
        let layout = cl::Layout {
            tile_state: bus(&tile_state),
            tile_alloc: bus(&tile_alloc),
            tile_alloc_size: alloc_len,
            recs: bus(&rec_mem),
            uniforms: bus(&unif_mem),
        };
        let v = cl::validate(&job, &layout).map_err(bad)?;
        rec_mem[..v.recs.len()].copy_from_slice(&v.recs);
        for (i, u) in v.uniforms.iter().enumerate() {
            unif_mem[i * 4..i * 4 + 4].copy_from_slice(&u.to_le_bytes());
        }
        let rcl = cl::render_list(fb.bus() + cw.offset, width, height, s.clear_color[0], Some(layout.tile_alloc));
        let (mut bcl_mem, mut rcl_mem) = (mem(v.bcl.len() as u32)?, mem(rcl.len() as u32)?);
        bcl_mem[..v.bcl.len()].copy_from_slice(&v.bcl);
        rcl_mem[..rcl.len()].copy_from_slice(&rcl);

        *seqno += 1;
        let n = *seqno;
        say(&format!(
            "client {id}: job {n}: {width}x{height}, {} BOs, bin list {} -> {} bytes, {} GL record(s), {} primitive(s)",
            own.len(),
            s.bin_cl.len(),
            v.bcl.len(),
            recs.len(),
            v.primitives
        ));
        match gpu {
            None => say(&format!("job {n}: checked, not run (no V3D)")),
            Some(g) => {
                if let Err(why) = g.run(n, (bus(&bcl_mem), v.bcl.len() as u32), (bus(&rcl_mem), rcl.len() as u32)) {
                    say(&format!("job {n}: {why}; V3D reset"));
                    if let Err(why) = g.reset() {
                        say(&format!("V3D reset failed: {why}; jobs are checked, not run, from now on"));
                        *gpu = None;
                    }
                    return Err(Error::new(EIO));
                }
            }
        }
        p[uapi::SUBMIT_CL_SEQNO_AT..uapi::SUBMIT_CL_SEQNO_AT + 8].copy_from_slice(&n.to_le_bytes());
        Ok(0)
    }

    fn release(&mut self, id: usize) {
        if let Some(Handle::Client(client)) = self.handles.remove(id)
            && !client.bos.is_empty()
        {
            say(&format!("client {id}: closed, {} BO(s) freed", client.bos.len()));
        }
    }
}

impl SchemeSync for V3d21 {
    fn scheme_root(&mut self) -> Result<usize> {
        Ok(self.handles.insert(Handle::Root))
    }

    fn openat(&mut self, dirfd: usize, path: &str, _flags: usize, _fcntl_flags: u32, ctx: &CallerCtx) -> Result<OpenResult> {
        if !matches!(self.handles.get(dirfd)?, Handle::Root) {
            return Err(Error::new(EACCES));
        }
        // V3D 2.1 reaches all memory: root only.
        if ctx.uid != 0 || !path.trim_matches('/').is_empty() {
            return Err(Error::new(EACCES));
        }
        let number = self.handles.insert(Handle::Client(Client { bos: BTreeMap::new(), next: 1 }));
        Ok(OpenResult::ThisScheme { number, flags: NewFdFlags::empty() })
    }

    fn call(&mut self, id: usize, payload: &mut [u8], metadata: &[u64], _ctx: &CallerCtx) -> Result<usize> {
        let func = *metadata.first().ok_or(Error::new(EINVAL))?;
        self.ioctl(id, func, payload)
    }

    /// fmap of a BO: where it lies in v3d21d; the kernel maps the same
    /// pages into the client. Shader BOs only for reading.
    fn mmap_prep(&mut self, id: usize, offset: u64, size: usize, flags: MapFlags, _ctx: &CallerCtx) -> Result<usize> {
        let client = self.client(id)?;
        if !flags.contains(MapFlags::MAP_SHARED) {
            return Err(refuse(id, "fmap", "not MAP_SHARED", EINVAL));
        }
        let handle = (offset >> MAP_ID_SHIFT) as u32;
        let bo = client.bos.get(&handle).ok_or_else(|| refuse(id, "fmap", format!("handle {handle} is no BO of this file"), ENOENT))?;
        if bo.is_shader() && flags.contains(MapFlags::PROT_WRITE) {
            return Err(refuse(id, "fmap", format!("shader BO {handle} for writing"), EACCES));
        }
        let at = (offset & ((1 << MAP_ID_SHIFT) - 1)) as usize;
        if at % PAGE != 0 || size == 0 || at.checked_add(size).is_none_or(|end| end > bo.mem.len()) {
            return Err(refuse(id, "fmap", format!("bytes {at}+{size} of BO {handle} ({} bytes)", bo.mem.len()), EINVAL));
        }
        Ok(bo.mem.as_ptr() as usize + at)
    }

    fn munmap(&mut self, _id: usize, _offset: u64, _size: usize, _flags: MunmapFlags, _ctx: &CallerCtx) -> Result<()> {
        Ok(())
    }

    fn fstat(&mut self, id: usize, stat: &mut syscall::Stat, _ctx: &CallerCtx) -> Result<()> {
        self.handles.get(id)?;
        stat.st_mode = syscall::MODE_CHR | 0o600;
        stat.st_nlink = 1;
        Ok(())
    }

    fn fpath(&mut self, id: usize, buf: &mut [u8], _ctx: &CallerCtx) -> Result<usize> {
        self.handles.get(id)?;
        FpathWriter::with(buf, "v3d", |_| Ok(()))
    }
}

pub fn say(line: &str) {
    println!("v3d21d: {line}");
    let _ = std::io::stdout().flush();
}

pub fn fail(why: &str) -> ! {
    say(&format!("FAIL: {why}"));
    process::exit(1);
}

fn main() {
    daemon::SchemeDaemon::new(daemon);
}

fn daemon(daemon: daemon::SchemeDaemon) -> ! {
    common::init();
    let dtb = fs::read("/scheme/kernel.dtb").unwrap_or_default();
    let bcm2837 = fdt::Fdt::new(&dtb).ok().is_some_and(|f| f.root().compatible().all().any(|c| c == "brcm,bcm2837"));
    if !bcm2837 {
        fail("not a BCM2837 (no brcm,bcm2837 in the devicetree): V3D left alone");
    }
    say(&format!("uptime {}", uptime()));
    let gpu = Gpu {
        pm: Regs::map(PM_PHYS, 0x1000, "pm"),
        asb: Regs::map(ASB_PHYS, 0x1000, "asb"),
        cm: Regs::map(CM_PHYS, 0x1000, "cm"),
        v3d: Regs::map(V3D_PHYS, 0x1000, "v3d"),
    };
    let (gpu, idents) = match gpu.power_up() {
        Ok(()) => {
            let idents = [V3D_IDENT0, V3D_IDENT1, V3D_IDENT2].map(|r| gpu.v3d.read(r));
            say(&format!(
                "V3D powered up (uptime {}): IDENT0..2 {:#010x} {:#010x} {:#010x}, ERRSTAT {}, clock: {}",
                uptime(),
                idents[0],
                idents[1],
                idents[2],
                errstat(gpu.v3d.read(V3D_ERRSTAT)),
                gpu.clock()
            ));
            (Some(gpu), idents)
        }
        Err(why) => {
            say(&format!("V3D did not power up: {why}; jobs are checked, not run"));
            (None, [0; 3])
        }
    };
    let socket = Socket::create().unwrap_or_else(|err| fail(&format!("no scheme socket: {err}")));
    let mut scheme = V3d21 { handles: HandleMap::new(), gpu, idents, seqno: 0 };
    let _ = daemon.ready_sync_scheme(&socket, &mut scheme);
    say("ready: /scheme/v3d");
    let mut state = SchemeState::new();
    loop {
        let request = match socket.next_request(SignalBehavior::Restart) {
            Ok(Some(request)) => request,
            Ok(None) => {
                say("scheme socket closed");
                process::exit(0);
            }
            Err(err) => fail(&format!("reading requests: {err}")),
        };
        let response = match request.kind() {
            RequestKind::Call(call) => {
                let caller = call.caller();
                match call.op() {
                    Ok(op) => op.handle_sync(caller, &mut scheme, &mut state),
                    Err(call) => Response::new(Err(Error::new(ENOSYS)), call),
                }
            }
            RequestKind::OnClose { id } => {
                scheme.release(id);
                continue;
            }
            _ => continue,
        };
        if let Err(err) = socket.write_response(response, SignalBehavior::Restart) {
            fail(&format!("writing a response: {err}"));
        }
    }
}
