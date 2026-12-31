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
// - BOs are physically contiguous memory. A client's own BOs
//   (CREATE_BO) are normal cached memory: Mesa reads rendered frames back
//   (a window's copy, glReadPixels), and reading uncached memory took
//   8 ms for an 800x600 frame (redox-rpi#1549, Pi test 1329). V3D does
//   not snoop the CPU caches, so v3d21d cleans and invalidates them over
//   every cached BO of a job before and after the job, as for imported
//   BOs. A client maps a BO with the memory type of v3d21d's mapping.
//   v3d21d's own memory (control lists, shader code, tile state) stays
//   uncached (common::dma). V3D21D_CACHED=0 or /etc/v3d21d-uncached
//   gives clients uncached BOs again. A client
//   maps a BO with fmap on its file at the offset MMAP_BO answers
//   (handle << 32), MAP_SHARED.
// - Shaders come only through CREATE_SHADER_BO: the daemon copies the code
//   into a BO of its own, checks it (qpu.rs) as a fragment and as a
//   vertex/coordinate shader, and refuses it if neither check passes. A
//   shader BO can be mapped only for reading, and it can never be a render
//   target. A client maps a copy of it, never the memory V3D runs: should
//   the kernel let the client make the mapping writable (mprotect), the
//   checked code stays as it is (Linux 0c9e63676395 keeps the mapping from
//   becoming writable).
// - SUBMIT_CL takes the bin control list, the shader record stream and
//   the uniform stream as Linux does, never addresses: every BO is an
//   index into the job's handle list, and each handle must be a BO of the
//   submitting file. The daemon cuts the streams into records (uapi.rs),
//   checks and copies the bin list and records (cl.rs), with real
//   addresses only in its own copies, and builds the render control list
//   itself from the surfaces the job names, as vc4_render_cl.c: the
//   colour render target (RGBA8888 or BGR565; linear, T or LT), colour and
//   Z/S loads and a Z/S store, each checked to lie in its BO, with the
//   clear values when the job asks for a clear. Shaders may sample
//   textures; their BOs and parameters are checked as Linux's reloc_tex().
//   Full-resolution loads, multisampling, sync objects and perfmon are
//   refused.
// - Hangcheck as Linux's vc4_hangcheck_elapsed() since its GFXH-16 fix
//   (Linux af1cf92e8617): every 100 ms the daemon looks whether the job's
//   control list address (CT0CA, CT1CA) moved. The first look without
//   progress clears the slice instruction and uniforms caches, which can
//   break the QPU icache livelock of erratum GFXH-16; a second one resets
//   V3D (the GRAFX power domain off and on, as Linux's vc4_reset()) and
//   answers EIO. A job that keeps moving may run up to 10 s.
// - GFXH-16 (Linux c0e1ed41ad86): each shader's code starts at one of four
//   offsets, 256 bytes apart, in its BO, cycled per client, so the shaders
//   of one slice's four QPUs do not all map to the same icache sets. The
//   shader record gets the code's address; the bytes before it are zero.
//
// Jobs run one at a time and to the end inside SUBMIT_CL, so WAIT_SEQNO
// and WAIT_BO never wait. The daemon waits for the end of the bin and the
// render job on the V3D interrupt (FLDONE, FRDONE; vc4_irq.c) from
// /scheme/irq, with a 5 ms timer in case one is lost; without an
// interrupt it spins on the frame counters (step 3c: a sleep lasts a
// scheduler tick, about 10 ms, Pi test 982). Each job logs the V3D clock
// (CM_V3DCTL, CM_V3DDIV, the firmware's V3D and core clock), V3D_ERRSTAT
// with its bits named before the job, after bin and after render, and how
// long bin and render took with what woke the daemon. ERRSTAT is logged,
// never a reason to fail a job (bit 8 VPMEFNA, Pi test 976).
//
// Logging: a line per job or per refused call costs more than the job
// on a serial console (Pi test 987: renders woke late after the refusal
// lines). So these lines are debug only (`v3d21d --debug`, V3D21D_DEBUG
// set, or /etc/v3d21d.debug present when a client opens); each client
// gets one summary line when its file is closed: jobs, bin and render
// min/median/max, wakeups, jobs over 2 ms with the slowest, ERRSTAT
// values and refusals by errno. Start, reset and failures are always
// logged.
//
// Debug mode also helps to find what a client like Mesa's vc4 driver
// needs (redox-rpi#664, Mesa stage a): refused SUBMIT_CL and
// CREATE_SHADER_BO payloads are logged as hex, and a shader that fails
// the check is kept as a plain BO instead of refused, so the client goes
// on to SUBMIT_CL. Such a BO is never a checked shader, so no job can run
// it: the shader record check refuses the job.
//
// DRM_IOCTL_VERSION answers "vc4", so libdrm and Mesa's loader find the vc4
// driver. GET_CAP: PRIME import, no sync objects (Mesa waits by seqno).
//
// Display buffers (redox-rpi#1113, as v3dd for the Pi 400, #670): a client
// can hand v3d21d a PRIME fd of a vc4d dumb buffer (relibc sends it when
// PRIME_FD_TO_HANDLE names another driver's fd, experiment drm-prime).
// v3d21d checks that it is one by asking /scheme/display.vc4 to import it
// (check_prime_fd()), maps it, and looks up its physical pages. V3D 2.1
// has no MMU, so the pages must be contiguous; the BO then lies at
// RAM_BUS | physical address like any other, and V3D renders straight
// into memory the display shows. Such a BO can be a render target, a
// texture or vertex data; it is never a shader (CREATE_SHADER_BO makes
// BOs of its own). vc4d's buffers are normal cached memory, because the
// CPU draws into them too, so v3d21d cleans and invalidates the CPU caches
// over a job's imported BOs before and after the job. The fd stays open
// while the BO exists, so the buffer outlives the display's handle.
//
// If V3D does not power up (QEMU has none), v3d21d serves the scheme
// anyway with jobs checked but never run, and GET_PARAM V3D_IDENT0
// answers 0, so a client can tell (v3d21client --check-only).
//
// Started at boot by redox-rpi's experiment v3d21d.

use std::collections::BTreeMap;
use std::fmt::Display;
use std::fs::{self, File, OpenOptions};
use std::io::{Read as _, Write as _};
use std::os::unix::fs::OpenOptionsExt;
use std::os::unix::io::AsRawFd;
use std::process;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use common::dma::Dma;
use event::{EventQueue, user_data};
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
/// How often a running job is checked for progress (vc4_queue_hangcheck()).
const HANGCHECK: Duration = Duration::from_millis(100);
/// The longest a job may run while it makes progress.
const JOB_LIMIT: Duration = Duration::from_secs(10);
/// vc4_regs.h V3D_SLCACTL: the ICC and UCC fields, all four slices.
const V3D_SLCACTL_ICC_UCC: u32 = 0x0f0f;
/// GFXH-16: shader code starts at one of SHADER_OFFSETS offsets,
/// SHADER_OFFSET_STEP bytes apart (one per QPU of a slice).
const SHADER_OFFSET_STEP: usize = 256;
const SHADER_OFFSETS: u32 = 4;
/// Tile allocation memory for the binner's further blocks, per job.
const BIN_OVERFLOW: u32 = 256 * 1024;

// vc4_regs.h: the interrupt status (write 1 to clear), enable and disable.
const V3D_INTENA: usize = 0x034;
const V3D_INTDIS: usize = 0x038;
const V3D_INT_FLDONE: u32 = 1 << 1;
const V3D_INT_FRDONE: u32 = 1 << 0;
/// The interrupts the daemon waits on. OUTOMEM stays off: the tile
/// allocation memory is sized for the job.
const V3D_DONE_IRQS: u32 = V3D_INT_FLDONE | V3D_INT_FRDONE;
/// All four V3D interrupt sources (SPILLUSE, OUTOMEM, FLDONE, FRDONE).
const V3D_ALL_IRQS: u32 = 0xf;
/// The fallback timer while waiting on the interrupt.
const IRQ_FALLBACK: Duration = Duration::from_millis(5);
/// bcm283x.dtsi: the v3d node's interrupt on the ARM interrupt
/// controller (bank 1, line 10), if the devicetree has no v3d node.
const V3D_IRQ_DEFAULT: [u32; 2] = [1, 10];

user_data! {
    enum Source {
        Irq,
        Time,
    }
}

/// /scheme/irq/phandle-P/1,10 for the v3d node: its `interrupts`, the
/// controller from the first `interrupt-parent` of the node, /soc or the
/// root (as dwc2d finds the USB interrupt).
fn irq_path(fdt: &fdt::Fdt) -> Option<String> {
    let cells = |raw: &[u8]| -> Vec<u32> { raw.chunks_exact(4).map(|c| u32::from_be_bytes([c[0], c[1], c[2], c[3]])).collect() };
    let node = fdt.find_compatible(&["brcm,bcm2835-v3d", "brcm,vc4-v3d"]);
    let parent = [node, fdt.find_node("/soc"), fdt.find_node("/")]
        .into_iter()
        .flatten()
        .find_map(|n| cells(n.property("interrupt-parent")?.value).first().copied())?;
    let intc = fdt.find_phandle(parent)?;
    let count = *cells(intc.property("#interrupt-cells")?.value).first()? as usize;
    let spec = node.and_then(|n| n.property("interrupts")).map(|p| cells(p.value)).unwrap_or_else(|| V3D_IRQ_DEFAULT.to_vec());
    let spec: Vec<String> = spec.get(..count)?.iter().map(u32::to_string).collect();
    Some(format!("/scheme/irq/phandle-{parent}/{}", spec.join(",")))
}

/// The V3D interrupt and the fallback timer, on one event queue.
struct Irq {
    path: String,
    file: File,
    timer: File,
    queue: EventQueue<Source>,
    /// A fallback timeout is pending (one write to /scheme/time each).
    armed: bool,
}

impl Irq {
    fn open(path: String) -> std::result::Result<Irq, String> {
        // Non-blocking: ack() also looks for a token when no event came.
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .custom_flags(syscall::O_NONBLOCK as i32)
            .open(&path)
            .map_err(|err| format!("{path}: {err}"))?;
        let timer = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(syscall::O_NONBLOCK as i32)
            .open(format!("/scheme/time/{}", syscall::CLOCK_MONOTONIC))
            .map_err(|err| format!("/scheme/time: {err}"))?;
        let queue = EventQueue::<Source>::new().map_err(|err| format!("event queue: {err}"))?;
        queue.subscribe(file.as_raw_fd() as usize, Source::Irq, event::EventFlags::READ).map_err(|err| format!("event queue: {err}"))?;
        queue.subscribe(timer.as_raw_fd() as usize, Source::Time, event::EventFlags::READ).map_err(|err| format!("event queue: {err}"))?;
        Ok(Irq { path, file, timer, queue, armed: false })
    }

    /// The fallback timer fires `after` from now, unless one is pending.
    fn arm(&mut self, after: Duration) {
        if self.armed {
            return;
        }
        self.armed = true;
        let mut time = syscall::TimeSpec::default();
        if self.timer.read(&mut time).is_err() {
            return;
        }
        let nsec = time.tv_nsec as u64 + u64::from(after.subsec_nanos());
        time.tv_sec += after.as_secs() as i64 + (nsec / 1_000_000_000) as i64;
        time.tv_nsec = (nsec % 1_000_000_000) as i32;
        let _ = self.timer.write(&time);
    }
}

/// A BO's memory: v3d21d's own, or another driver's buffer imported
/// through a PRIME fd.
enum Mem {
    Own(Dma<[u8]>),
    Imported(Imported),
    Cached(Cached),
}

/// A client's BO in normal cached memory, physically contiguous.
struct Cached {
    addr: usize,
    bytes: usize,
    physical: usize,
}

impl Drop for Cached {
    fn drop(&mut self) {
        let _ = unsafe { syscall::funmap(self.addr, self.bytes) };
    }
}

/// Client BOs in cached memory (the default), or uncached as before.
static CACHED: AtomicBool = AtomicBool::new(true);

/// Zeroed, physically contiguous, write-back cached memory, whole pages.
fn alloc_cached(bytes: usize) -> std::result::Result<Cached, String> {
    let len = bytes.div_ceil(PAGE).max(1) * PAGE;
    let fd = common::memory_root_fd()
        .openat("zeroed@wb?phys_contiguous", 0, 0) // closed right after the mmap
        .map_err(|err| format!("no contiguous cached memory for {len} bytes: {err}"))?;
    let map = syscall::Map { offset: 0, size: len, flags: MapFlags::PROT_READ | MapFlags::PROT_WRITE | MapFlags::MAP_PRIVATE, ..Default::default() };
    let addr = unsafe { syscall::fmap(fd.raw(), &map) }.map_err(|err| format!("mmap of {len} bytes: {err}"))?;
    let mut cached = Cached { addr, bytes: len, physical: 0 };
    let translate = common::VirtaddrTranslationHandle::new().map_err(|err| format!("translation handle: {err}"))?;
    for page in 0..len / PAGE {
        let phys = translate.translate(addr + page * PAGE).map_err(|err| format!("page {page}: {err}"))?;
        if page == 0 {
            cached.physical = phys;
        } else if phys != cached.physical + page * PAGE {
            return Err(format!("page {page} at {phys:#x}, not contiguous after {:#x}", cached.physical));
        }
    }
    // The zeroes may still sit in the CPU caches: write them out, so V3D
    // never reads older memory under them.
    clean_invalidate(addr, len);
    Ok(cached)
}

/// A vc4d buffer, mapped into v3d21d through its PRIME fd, which stays
/// open: the fd keeps the buffer alive.
struct Imported {
    _file: File,
    addr: usize,
    bytes: usize,
    physical: usize,
}

impl Drop for Imported {
    fn drop(&mut self) {
        let _ = unsafe { syscall::funmap(self.addr, self.bytes) };
    }
}

impl Mem {
    fn physical(&self) -> usize {
        match self {
            Mem::Own(dma) => dma.physical(),
            Mem::Imported(imp) => imp.physical,
            Mem::Cached(c) => c.physical,
        }
    }
}

impl std::ops::Deref for Mem {
    type Target = [u8];
    fn deref(&self) -> &[u8] {
        match self {
            Mem::Own(dma) => dma,
            Mem::Imported(imp) => unsafe { std::slice::from_raw_parts(imp.addr as *const u8, imp.bytes) },
            Mem::Cached(c) => unsafe { std::slice::from_raw_parts(c.addr as *const u8, c.bytes) },
        }
    }
}

/// Cleans and invalidates the CPU's data cache over a range, to the point
/// of coherency, as v3dd does: before a job, so V3D (which reads and
/// writes past the CPU caches) sees what the CPU wrote; after it, so the
/// CPU reads no stale lines. User space may: the bootloader sets
/// SCTLR_EL1.UCI.
fn clean_invalidate(addr: usize, bytes: usize) {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        let ctr: u64;
        core::arch::asm!("mrs {}, ctr_el0", out(reg) ctr);
        let line = 4usize << ((ctr >> 16) & 0xf);
        let mut at = addr & !(line - 1);
        while at < addr + bytes {
            core::arch::asm!("dc civac, {}", in(reg) at);
            at += line;
        }
        core::arch::asm!("dsb sy");
    }
    #[cfg(not(target_arch = "aarch64"))]
    let _ = (addr, bytes);
}

/// The largest buffer v3d21d imports: two 1920x1080 XRGB8888 screens'
/// worth; physically contiguous anyway.
const IMPORT_MAX: usize = 32 << 20;

/// The display scheme whose buffers v3d21d imports.
const IMPORT_SCHEME: &str = "/scheme/display.vc4";

/// The VT v3d21d opens on the display scheme to check a PRIME fd (as
/// v3dd): opening it only creates its state in driver-graphics, and no
/// console has a VT number this high.
const CHECK_VT: usize = 0xFFFF;

/// v3dd's check_prime_fd(): a PRIME fd's own answers (fpath, fstat) come
/// from whichever scheme owns it and prove nothing. v3d21d opens the
/// display scheme itself and asks it to import the fd, with both fds in
/// one call: the kernel allows that only for fds of one scheme (EXDEV
/// otherwise), and driver-graphics refuses an fd that is not one of its
/// exported buffers. Its handle goes when v3d21d's display fd closes.
fn check_prime_fd(file: &File) -> std::result::Result<(), String> {
    let display = OpenOptions::new()
        .read(true)
        .write(true)
        .open(format!("{IMPORT_SCHEME}/{CHECK_VT}"))
        .map_err(|err| format!("{IMPORT_SCHEME}: open: {err}"))?;
    let fds = [display.as_raw_fd() as usize, file.as_raw_fd() as usize];
    match syscall::call_wo(&fds[..], &[], syscall::CallFlags::empty(), &[uapi::PRIME_FD_TO_HANDLE]) {
        Ok(_) => Ok(()),
        Err(err) if err.errno == syscall::error::EXDEV => Err(format!("the fd is not {IMPORT_SCHEME}'s")),
        Err(err) => Err(format!("the fd is {IMPORT_SCHEME}'s but no buffer ({err})")),
    }
}

/// Maps a checked PRIME fd and finds its physical pages: they must be
/// contiguous, as V3D 2.1 has no MMU.
fn import(file: File) -> std::result::Result<Imported, String> {
    use std::io::{Seek as _, SeekFrom};
    let mut file = file;
    let bytes = file.seek(SeekFrom::End(0)).map_err(|err| format!("size: {err}"))? as usize;
    if bytes == 0 || bytes > IMPORT_MAX || bytes % PAGE != 0 {
        return Err(format!("buffer of {bytes} bytes (whole pages, at most {IMPORT_MAX})"));
    }
    let map = syscall::Map { offset: 0, size: bytes, flags: MapFlags::PROT_READ | MapFlags::PROT_WRITE | MapFlags::MAP_SHARED, ..Default::default() };
    let addr = unsafe { syscall::fmap(file.as_raw_fd() as usize, &map) }.map_err(|err| format!("fmap: {err}"))?;
    let mut imported = Imported { _file: file, addr, bytes, physical: 0 };
    let translate = common::VirtaddrTranslationHandle::new().map_err(|err| format!("translation handle: {err}"))?;
    for page in 0..bytes / PAGE {
        let phys = translate.translate(addr + page * PAGE).map_err(|err| format!("page {page}: {err}"))?;
        if page == 0 {
            imported.physical = phys;
        } else if phys != imported.physical + page * PAGE {
            return Err(format!("page {page} at {phys:#x}, not contiguous after {:#x}: V3D 2.1 has no MMU", imported.physical));
        }
    }
    if imported.physical + bytes > 1 << 30 {
        return Err(format!("at {:#x}, above the 1 GiB V3D sees", imported.physical));
    }
    Ok(imported)
}

struct Bo {
    mem: Mem,
    /// Bytes the client asked for; the BO is whole pages.
    size: u32,
    /// Set for a shader BO: what the check found, per stage.
    fragment: Option<ShaderInfo>,
    /// Where a shader BO's code starts (GFXH-16); 0 for other BOs.
    code: usize,
    /// A shader BO's copy for the client's mappings; V3D runs `mem`.
    view: Option<Dma<[u8]>>,
    vertex: Option<ShaderInfo>,
}

impl Bo {
    fn bus(&self) -> u32 {
        RAM_BUS | self.mem.physical() as u32
    }
    fn is_shader(&self) -> bool {
        self.fragment.is_some() || self.vertex.is_some()
    }
    /// The BO as a job sees it: a shader BO from its code on.
    fn job(&self, shader: Option<ShaderInfo>) -> cl::Bo<'_> {
        let at = self.code;
        cl::Bo { bus: self.bus() + at as u32, size: self.size, data: &self.mem[at..at + self.size as usize], shader }
    }
    /// A cached BO's range in v3d21d (imported or a client's own), for
    /// cache maintenance.
    fn imported(&self) -> Option<(usize, usize)> {
        match &self.mem {
            Mem::Imported(imp) => Some((imp.addr, imp.bytes)),
            Mem::Cached(c) => Some((c.addr, c.bytes)),
            Mem::Own(_) => None,
        }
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
    /// Shader BOs created, for the code offset of the next one.
    shaders: u32,
    /// The BO of the last imported PRIME fd, until PRIME_FD_TO_HANDLE
    /// without a payload asks for it.
    prime_import: Option<u32>,
}

enum Handle {
    Root,
    Client(Client),
}

/// How long V3D took for one half of a job.
#[derive(Default)]
struct Waited {
    time: Duration,
    /// Wakeups by the interrupt and by the fallback timer, and events
    /// left from an earlier wait (an interrupt already taken, a timer
    /// armed before this wait).
    irqs: u32,
    timers: u32,
    stale: u32,
    /// Looks at the frame counter without an interrupt.
    spins: u32,
    /// Slice cache clears after a hangcheck without progress (GFXH-16).
    clears: u32,
}

impl Display for Waited {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.spins > 0 {
            write!(f, "{} us (spin, {} looks)", self.time.as_micros(), self.spins)?;
        } else {
            write!(f, "{} us ({} interrupt, {} timer, {} stale wakeups)", self.time.as_micros(), self.irqs, self.timers, self.stale)?;
        }
        if self.clears > 0 {
            write!(f, ", {} slice cache clear(s)", self.clears)?;
        }
        Ok(())
    }
}

struct Gpu {
    pm: Regs,
    asb: Regs,
    cm: Regs,
    v3d: Regs,
    /// None: no interrupt; waits spin.
    irq: Option<Irq>,
}

impl Gpu {
    /// vc4_irq_postinstall(): stale status cleared, FLDONE and FRDONE on,
    /// the rest off. With no interrupt, all off.
    fn irq_enable(&self) {
        self.v3d.write(V3D_INTDIS, V3D_ALL_IRQS);
        self.v3d.write(V3D_INTCTL, V3D_ALL_IRQS);
        if self.irq.is_some() {
            self.v3d.write(V3D_INTENA, V3D_DONE_IRQS);
        }
    }

    /// vc4_irq(): takes the interrupt token, clears the status in V3D (the
    /// line is level triggered), then lets the controller deliver the next
    /// one. Returns whether an interrupt was pending.
    fn ack(&mut self) -> bool {
        let Some(irq) = self.irq.as_mut() else { return false };
        let mut token = [0u8; 8];
        if !matches!(irq.file.read(&mut token), Ok(8)) {
            return false;
        }
        let status = self.v3d.read(V3D_INTCTL) & V3D_DONE_IRQS;
        self.v3d.write(V3D_INTCTL, status);
        let _ = irq.file.write(&token);
        true
    }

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

    /// Waits until the frame counter `reg` leaves `from`: on the
    /// interrupt with the fallback timer, or spinning without one. Every
    /// HANGCHECK it looks whether the control list address `ca` moved;
    /// Err after two looks without progress, or after JOB_LIMIT.
    fn wait(&mut self, job: u64, phase: &str, reg: usize, from: u32, ca: usize) -> std::result::Result<Waited, String> {
        let start = Instant::now();
        let mut w = Waited { time: Duration::ZERO, irqs: 0, timers: 0, stale: 0, spins: 0, clears: 0 };
        let (mut checked, mut last_ca, mut cleared) = (start, self.v3d.read(ca), false);
        loop {
            if self.v3d.read(reg) & 0xff != from {
                w.time = start.elapsed();
                // Done before its event was taken: take the token now, or
                // the controller keeps the line masked for the next phase
                // (Pi test 984).
                self.ack();
                if w.clears > 0 {
                    say(&format!("job {job}: {phase} ended after the slice cache clear (GFXH-16), {} us", w.time.as_micros()));
                }
                return Ok(w);
            }
            if start.elapsed() > JOB_LIMIT {
                return Err(format!("the {phase} job did not end within {} s: {}", JOB_LIMIT.as_secs(), self.state()));
            }
            if checked.elapsed() >= HANGCHECK {
                checked = Instant::now();
                let now = self.v3d.read(ca);
                if now != last_ca {
                    (last_ca, cleared) = (now, false);
                } else if !cleared {
                    // vc4_hangcheck_elapsed(): GFXH-16, then look again.
                    self.v3d.write(V3D_SLCACTL, V3D_SLCACTL_ICC_UCC);
                    cleared = true;
                    w.clears += 1;
                    say(&format!("job {job}: {phase} made no progress for {} ms: slice instruction and uniforms caches cleared (GFXH-16)", HANGCHECK.as_millis()));
                } else {
                    return Err(format!("the {phase} job made no progress for {} ms, also after the slice cache clear: {}", 2 * HANGCHECK.as_millis(), self.state()));
                }
            }
            let Some(irq) = self.irq.as_mut() else {
                w.spins += 1;
                std::hint::spin_loop();
                continue;
            };
            irq.arm(IRQ_FALLBACK);
            let woke = irq.queue.next();
            match woke {
                Some(Ok(event)) => match event.user_data {
                    Source::Irq => {
                        if self.ack() {
                            w.irqs += 1;
                        } else {
                            w.stale += 1;
                        }
                    }
                    Source::Time => {
                        irq.armed = false;
                        let mut time = syscall::TimeSpec::default();
                        let _ = irq.timer.read(&mut time);
                        // Armed in an earlier wait if it fired sooner.
                        if start.elapsed() + Duration::from_micros(500) >= IRQ_FALLBACK {
                            w.timers += 1;
                        } else {
                            w.stale += 1;
                        }
                    }
                },
                Some(Err(err)) if err.is_interrupt() => {}
                Some(Err(err)) => {
                    say(&format!("interrupt: event queue failed ({err}): spinning from now on"));
                    self.irq = None;
                    self.irq_enable();
                }
                None => {
                    say("interrupt: event queue ended: spinning from now on");
                    self.irq = None;
                    self.irq_enable();
                }
            }
        }
    }

    /// vc4_flush_caches(), the bin job on thread 0 and, once it flushed
    /// (FLDONE), the render job on thread 1 (FRDONE). Err after a timeout.
    /// A job without a bin list (Mesa's blits) runs the render list only.
    fn run(&mut self, job: u64, bcl: Option<(u32, u32)>, rcl: (u32, u32)) -> std::result::Result<JobTimes, String> {
        let clock = self.clock();
        self.v3d.write(V3D_L2CACTL, V3D_L2CACTL_L2CCLR);
        self.v3d.write(V3D_SLCACTL, 0x0f0f_0f0f);
        // Status left from an earlier job would end the wait at once; a
        // token not given back keeps the line masked.
        self.v3d.write(V3D_INTCTL, V3D_DONE_IRQS);
        self.ack();
        let before = errstat(self.v3d.read(V3D_ERRSTAT));
        let (bfc, rfc) = (self.v3d.read(V3D_BFC) & 0xff, self.v3d.read(V3D_RFC) & 0xff);
        let bin = match bcl {
            Some((start, len)) => {
                self.v3d.write(V3D_CT0CA, start);
                self.v3d.write(V3D_CT0EA, start + len);
                self.wait(job, "bin", V3D_BFC, bfc, V3D_CT0CA)?
            }
            None => Waited::default(),
        };
        let after_bin = errstat(self.v3d.read(V3D_ERRSTAT));
        // vc4_flush_texture_caches() before the render job, as Linux's
        // vc4_submit_next_render_job(): L2 and the texture caches.
        self.v3d.write(V3D_L2CACTL, V3D_L2CACTL_L2CCLR);
        self.v3d.write(V3D_SLCACTL, 0x0f0f_0000);
        self.v3d.write(V3D_CT1CA, rcl.0);
        self.v3d.write(V3D_CT1EA, rcl.0 + rcl.1);
        let render = self.wait(job, "render", V3D_RFC, rfc, V3D_CT1CA)?;
        let after_render = errstat(self.v3d.read(V3D_ERRSTAT));
        debug(&format!("job {job}: bin {bin}, render {render}; ERRSTAT before {before}, after bin {after_bin}, after render {after_render}; clock: {clock}"));
        Ok(JobTimes { job, bin, render, errstat: after_render, clock })
    }

    /// vc4_reset(): GRAFX off and on again, then the interrupts.
    fn reset(&self) -> std::result::Result<(), String> {
        grafx_power_off(&self.pm, &self.asb);
        self.power_up()?;
        self.irq_enable();
        Ok(())
    }
}

struct V3d21 {
    handles: HandleMap<Handle>,
    /// None: V3D did not power up; jobs are checked, never run.
    gpu: Option<Gpu>,
    idents: [u32; 3],
    seqno: u64,
}

/// Counts a refused call for the client's summary, logs why at debug
/// level, and returns the error for it.
fn refuse(id: usize, what: &str, why: impl Display, errno: i32) -> Error {
    debug(&format!("client {id}: {what} refused: {why}"));
    stats(id, |st| *st.refused.entry(errno).or_insert(0) += 1);
    Error::new(errno)
}

/// One job's times, for the client's summary.
struct JobTimes {
    job: u64,
    bin: Waited,
    render: Waited,
    errstat: String,
    clock: String,
}

/// What a client's file did, logged as one line when it is closed.
#[derive(Default)]
struct Stats {
    jobs: Vec<JobTimes>,
    checked: u32,
    refused: BTreeMap<i32, u32>,
}

/// Jobs kept per client for the summary; later ones only count.
const STATS_JOBS: usize = 4096;
/// A phase at or above this is named in the summary.
const SLOW: Duration = Duration::from_millis(2);

static STATS: Mutex<BTreeMap<usize, Stats>> = Mutex::new(BTreeMap::new());
static DEBUG: AtomicBool = AtomicBool::new(false);

fn stats<T>(id: usize, f: impl FnOnce(&mut Stats) -> T) -> T {
    f(STATS.lock().unwrap_or_else(|e| e.into_inner()).entry(id).or_default())
}

/// Debug only: the payload of a refused call as hex lines, for offline
/// checks against the validators (Mesa stage a, redox-rpi#664).
fn dump(id: usize, what: &str, p: &[u8]) {
    if !DEBUG.load(Ordering::Relaxed) {
        return;
    }
    say(&format!("dump client {id} {what} {} bytes", p.len()));
    for (i, chunk) in p.chunks(64).enumerate() {
        let hex: String = chunk.iter().map(|b| format!("{b:02x}")).collect();
        say(&format!("dump {:05x} {hex}", i * 64));
    }
    say(&format!("dump end client {id} {what}"));
}

/// Debug mode from the start (--debug, V3D21D_DEBUG): the file does not
/// turn it off.
static DEBUG_ALWAYS: AtomicBool = AtomicBool::new(false);

/// The file whose presence turns debug logging on for clients that open
/// /scheme/v3d from then on (a test row needs no new service file); once
/// it is removed, the next client that opens runs without.
const DEBUG_FILE: &str = "/etc/v3d21d.debug";

fn debug(line: &str) {
    if DEBUG.load(Ordering::Relaxed) {
        say(line);
    }
}

fn errno_name(errno: i32) -> String {
    match errno {
        EINVAL => "EINVAL".into(),
        ENOENT => "ENOENT".into(),
        ENOMEM => "ENOMEM".into(),
        EIO => "EIO".into(),
        EACCES => "EACCES".into(),
        EBADF => "EBADF".into(),
        ENOSYS => "ENOSYS".into(),
        n => format!("errno {n}"),
    }
}

/// min/median/max in microseconds.
fn spread(mut us: Vec<u128>) -> String {
    us.sort_unstable();
    match us.len() {
        0 => "-".into(),
        n => format!("{}/{}/{}", us[0], us[n / 2], us[n - 1]),
    }
}

/// The summary line of a client's file.
fn summary(id: usize, st: &Stats, bos: usize) -> String {
    let mut line = format!("client {id}: closed");
    if !st.jobs.is_empty() {
        let (mut irqs, mut timers, mut stale, mut spins) = (0, 0, 0, 0);
        for w in st.jobs.iter().flat_map(|j| [&j.bin, &j.render]) {
            (irqs, timers, stale, spins) = (irqs + w.irqs, timers + w.timers, stale + w.stale, spins + w.spins);
        }
        let slow = st.jobs.iter().filter(|j| j.bin.time >= SLOW || j.render.time >= SLOW).count();
        let worst = st.jobs.iter().max_by_key(|j| j.bin.time + j.render.time).expect("jobs");
        let mut errstats: Vec<&str> = st.jobs.iter().map(|j| j.errstat.as_str()).collect();
        errstats.sort_unstable();
        errstats.dedup();
        line += &format!(
            "; {} job(s) run: bin {} us, render {} us (min/median/max); wakeups {irqs} interrupt, {timers} timer, {stale} stale, {spins} spin looks; {slow} with a phase of {} ms or more; slowest job {}: bin {}, render {}, clock: {}; ERRSTAT after render: {}",
            st.jobs.len(),
            spread(st.jobs.iter().map(|j| j.bin.time.as_micros()).collect()),
            spread(st.jobs.iter().map(|j| j.render.time.as_micros()).collect()),
            SLOW.as_millis(),
            worst.job,
            worst.bin,
            worst.render,
            worst.clock,
            errstats.join(", "),
        );
    }
    if st.checked > 0 {
        line += &format!("; {} job(s) checked, not run (no V3D)", st.checked);
    }
    let refused: u32 = st.refused.values().sum();
    if refused > 0 {
        let by: Vec<String> = st.refused.iter().map(|(e, n)| format!("{n} {}", errno_name(*e))).collect();
        line += &format!("; {refused} call(s) refused ({})", by.join(", "));
    }
    line + &format!("; {bos} BO(s) freed")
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
                    // Branches (qpu.rs, as Linux 4.10); no ETC1, threaded
                    // fragment shaders, fixed render order, madvise or perfmon.
                    uapi::PARAM_SUPPORTS_BRANCHES => 1,
                    uapi::PARAM_SUPPORTS_ETC1..=uapi::PARAM_SUPPORTS_PERFMON => 0,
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
                let mem = if CACHED.load(Ordering::Relaxed) {
                    Mem::Cached(alloc_cached(size).map_err(|why| refuse(id, "CREATE_BO", why, ENOMEM))?)
                } else {
                    Mem::Own(alloc(size).map_err(|why| refuse(id, "CREATE_BO", why, ENOMEM))?)
                };
                let handle = self.insert(id, Bo { mem, size: size as u32, fragment: None, vertex: None, code: 0, view: None })?;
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
                    let why = format!("as a fragment shader: {f}; as a vertex shader: {v}");
                    if !DEBUG.load(Ordering::Relaxed) {
                        return Err(refuse(id, "CREATE_SHADER_BO", why, EINVAL));
                    }
                    // Debug only (Mesa stage a): keep the code as a plain
                    // BO, so the client goes on to SUBMIT_CL and shows
                    // what else it sends. A BO without a checked shader
                    // can never be a job's shader: the record check
                    // refuses it.
                    say(&format!("client {id}: CREATE_SHADER_BO: debug: kept unchecked ({why})"));
                    stats(id, |st| *st.refused.entry(EINVAL).or_insert(0) += 1);
                    dump(id, "CREATE_SHADER_BO", p);
                }
                // GFXH-16: the code at one of four offsets, cycled per client.
                let client = self.client(id)?;
                let at = (client.shaders % SHADER_OFFSETS) as usize * SHADER_OFFSET_STEP;
                client.shaders = client.shaders.wrapping_add(1);
                let mut mem = alloc(at + size).map_err(|why| refuse(id, "CREATE_SHADER_BO", why, ENOMEM))?;
                mem[at..at + size].copy_from_slice(code);
                let mut view = alloc(at + size).map_err(|why| refuse(id, "CREATE_SHADER_BO", why, ENOMEM))?;
                view[at..at + size].copy_from_slice(code);
                let info = fragment.as_ref().or(vertex.as_ref()).map(|i| (i.instructions, i.uniforms)).unwrap_or_default();
                let handle = self.insert(id, Bo { mem: Mem::Own(mem), size: size as u32, fragment: fragment.as_ref().ok().copied(), vertex: vertex.as_ref().ok().copied(), code: at, view: Some(view) })?;
                debug(&format!(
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
            uapi::SUBMIT_CL => {
                let done = self.submit(id, p);
                if done.is_err() {
                    dump(id, "SUBMIT_CL", p);
                }
                done
            }
            uapi::VERSION => {
                self.client(id)?;
                uapi::version(p).ok_or_else(|| refuse(id, "VERSION", format!("{} bytes do not match the lengths", p.len()), EINVAL))?;
                Ok(0)
            }
            uapi::GET_CAP => {
                need(id, "GET_CAP", p, 16)?;
                self.client(id)?;
                let value = match u64_at(p, 0) {
                    // PRIME: import of vc4d's buffers, no export.
                    uapi::CAP_PRIME => uapi::PRIME_CAP_IMPORT,
                    // No sync objects: Mesa waits by seqno.
                    1..=uapi::CAP_SYNCOBJ_TIMELINE => 0u64,
                    n => return Err(refuse(id, "GET_CAP", format!("capability {n:#x}"), EINVAL)),
                };
                p[8..16].copy_from_slice(&value.to_le_bytes());
                Ok(0)
            }
            // After an fd-passing call (on_sendfd): the handle of the BO it
            // imported.
            uapi::PRIME_FD_TO_HANDLE if p.is_empty() => {
                let client = self.client(id)?;
                client.prime_import.take().map(|h| h as usize).ok_or_else(|| refuse(id, "PRIME_FD_TO_HANDLE", "no fd imported", ENOENT))
            }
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
        if s.flags & !(uapi::SUBMIT_USE_CLEAR_COLOR | order) != 0 {
            return Err(bad(format!("flags {:#x}: unknown", s.flags)));
        }
        let (width, height) = (u32::from(s.width), u32::from(s.height));
        if width == 0 || height == 0 || width > 2048 || height > 2048 {
            return Err(bad(format!("surface {width}x{height}: 1 to 2048 each")));
        }
        // Any tile range within the surface, as Linux's vc4_get_rcl(): Mesa
        // renders only the tiles a draw touches.
        let (tx, ty) = cl::tiles(width, height);
        let [x0, y0, x1, y1] = [s.min_x_tile, s.min_y_tile, s.max_x_tile, s.max_y_tile].map(u32::from);
        if x0 > x1 || y0 > y1 || x1 >= tx || y1 >= ty {
            return Err(bad(format!("tiles {x0},{y0} to {x1},{y1}: within the surface, 0,0 to {},{}", tx - 1, ty - 1)));
        }
        for (surface, name) in [(&s.msaa_color_write, "MSAA colour"), (&s.msaa_zs_write, "MSAA Z/S")] {
            if surface.hindex != uapi::NO_SURFACE {
                return Err(bad(format!("{name} surface: not supported")));
            }
        }
        let cw = s.color_write;
        if cw.flags != 0 {
            return Err(bad(format!("colour write flags {:#x}: none supported", cw.flags)));
        }
        // RGBA8888 or BGR565; linear, T (Mesa's render targets) or LT. The
        // bits are checked even without a colour surface, as Linux does.
        let fb_bytes = cl::render_surface(cw.bits, width, height).map_err(|why| bad(format!("colour write: {why}")))?;
        // A depth-only target (a shadow map) has no colour surface; some
        // surface must be written (vc4_get_rcl()).
        let colour = cw.hindex != uapi::NO_SURFACE;
        if !colour && s.zs_write.hindex == uapi::NO_SURFACE {
            return Err(bad("no colour and no Z/S write: one is needed".into()));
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
        let color_write = if colour {
            let fb = own.get(cw.hindex as usize).ok_or_else(|| bad(format!("colour write: BO index {} of {}", cw.hindex, own.len())))?;
            if fb.is_shader() {
                return Err(bad(format!("colour write: BO index {} is a shader BO", cw.hindex)));
            }
            let fb_end = u64::from(cw.offset) + fb_bytes;
            if cw.offset % 16 != 0 || fb_end > u64::from(fb.size) {
                return Err(bad(format!("colour write: {width}x{height} from offset {} ends at {fb_end}, BO {} has {} bytes", cw.offset, cw.hindex, fb.size)));
            }
            Some(cl::RenderSurface { addr: fb.bus() + cw.offset, bits: cw.bits })
        } else {
            None
        };
        // Colour and Z/S loads, the Z/S store: vc4_rcl_surface_setup().
        let mut loadstore = [None; 3];
        for (k, (surface, name)) in [(&s.color_read, "colour read"), (&s.zs_read, "Z/S read"), (&s.zs_write, "Z/S write")].into_iter().enumerate() {
            if surface.hindex == uapi::NO_SURFACE {
                continue;
            }
            if surface.flags != 0 {
                return Err(bad(format!("{name}: flags {:#x}, full-resolution loads are not supported", surface.flags)));
            }
            let bytes = cl::loadstore_surface(surface.bits, width, height).map_err(|why| bad(format!("{name}: {why}")))?;
            let b = own.get(surface.hindex as usize).ok_or_else(|| bad(format!("{name}: BO index {} of {}", surface.hindex, own.len())))?;
            if b.is_shader() {
                return Err(bad(format!("{name}: BO index {} is a shader BO", surface.hindex)));
            }
            let end = u64::from(surface.offset) + bytes;
            if surface.offset % 16 != 0 || end > u64::from(b.size) {
                return Err(bad(format!("{name}: {width}x{height} from offset {} ends at {end}, BO {} has {} bytes", surface.offset, surface.hindex, b.size)));
            }
            loadstore[k] = Some(cl::RenderSurface { addr: b.bus() + surface.offset, bits: surface.bits });
        }
        let shader_of = |i: u32, kind: Kind| -> std::result::Result<ShaderInfo, String> {
            let bo = own.get(i as usize).ok_or(format!("index {i} of {}", own.len()))?;
            match kind {
                Kind::Fragment => bo.fragment,
                Kind::Vertex => bo.vertex,
            }
            .ok_or(format!("did not pass the {kind:?} check"))
        };
        let mut recs = uapi::gl_recs_from_streams(&states, &s.shader_rec, &s.uniforms, &shader_of).map_err(bad)?;
        let mut bos: Vec<cl::Bo> = own
            .iter()
            .map(|b| b.job(b.fragment.or(b.vertex)))
            .collect();
        // A BO that passed both checks stands as its fragment shader in
        // the list; as a vertex or coordinate shader it gets a second entry.
        for rec in &mut recs {
            for index in [&mut rec.vs_bo, &mut rec.cs_bo] {
                if let Some(b) = own.get(*index as usize)
                    && b.fragment.is_some()
                    && b.vertex.is_some()
                {
                    bos.push(b.job(b.vertex));
                    *index = bos.len() as u32 - 1;
                }
            }
        }
        let mem = |len: u32| alloc(len as usize).map_err(|why| refuse(id, what, why, ENOMEM));
        let bus = |dma: &Dma<[u8]>| RAM_BUS | dma.physical() as u32;
        // No bin list (vc4_get_rcl() with has_bin false): loads and stores
        // only, as Mesa's blit for glReadPixels of a linear render target
        // into a tiled buffer (Pi test 1000). Then there is nothing to shade.
        let has_bin = !s.bin_cl.is_empty();
        if !has_bin && (s.shader_rec_count != 0 || !s.shader_rec.is_empty() || !s.uniforms.is_empty()) {
            return Err(bad(format!(
                "no bin list, but {} shader record(s), {} record bytes, {} uniform bytes",
                s.shader_rec_count,
                s.shader_rec.len(),
                s.uniforms.len()
            )));
        }
        // The daemon's memory for the bin job, kept until the job ran.
        let mut keep: Vec<Dma<[u8]>> = Vec::new();
        let (bin, tile_alloc_bus) = if has_bin {
            let job = cl::BinJob { bcl: &s.bin_cl, recs: &[], gl_recs: &recs, bos: &bos, width, height };
            let (state_len, alloc_len, recs_len, unif_len) = cl::sizes(&job, BIN_OVERFLOW);
            let (tile_state, tile_alloc, mut rec_mem, mut unif_mem) = (mem(state_len)?, mem(alloc_len)?, mem(recs_len)?, mem(unif_len)?);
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
            let mut bcl_mem = mem(v.bcl.len() as u32)?;
            bcl_mem[..v.bcl.len()].copy_from_slice(&v.bcl);
            let bin = Some((bus(&bcl_mem), v.bcl.len() as u32, v.primitives));
            keep.extend([tile_state, tile_alloc, rec_mem, unif_mem, bcl_mem]);
            (bin, Some(layout.tile_alloc))
        } else {
            (None, None)
        };
        let fixed = s.flags & uapi::SUBMIT_FIXED_RCL_ORDER != 0;
        let rcl = cl::rcl(&cl::RenderSetup {
            width,
            height,
            color_write,
            color_read: loadstore[0],
            zs_read: loadstore[1],
            zs_write: loadstore[2],
            clear: (s.flags & uapi::SUBMIT_USE_CLEAR_COLOR != 0).then_some((s.clear_color, s.clear_z, s.clear_s)),
            tile_alloc: tile_alloc_bus,
            decreasing_x: fixed && s.flags & uapi::SUBMIT_RCL_ORDER_INCREASING_X == 0,
            decreasing_y: fixed && s.flags & uapi::SUBMIT_RCL_ORDER_INCREASING_Y == 0,
            tiles: Some([x0, y0, x1, y1]),
        });
        let mut rcl_mem = mem(rcl.len() as u32)?;
        rcl_mem[..rcl.len()].copy_from_slice(&rcl);

        *seqno += 1;
        let n = *seqno;
        debug(&format!(
            "client {id}: job {n}: {width}x{height}, {} BOs, bin list {} -> {} bytes, {} GL record(s), {} primitive(s)",
            own.len(),
            s.bin_cl.len(),
            bin.map_or(0, |b| b.1),
            recs.len(),
            bin.map_or(0, |b| b.2)
        ));
        match gpu {
            None => {
                debug(&format!("job {n}: checked, not run (no V3D)"));
                stats(id, |st| st.checked += 1);
            }
            Some(g) => match {
                // Imported and clients' own BOs are cached memory: V3D sees
                // what the CPU wrote, and the CPU then reads what V3D wrote.
                let imported: Vec<(usize, usize)> = own.iter().filter_map(|b| b.imported()).collect();
                imported.iter().for_each(|&(addr, bytes)| clean_invalidate(addr, bytes));
                let ran = g.run(n, bin.map(|b| (b.0, b.1)), (bus(&rcl_mem), rcl.len() as u32));
                imported.iter().for_each(|&(addr, bytes)| clean_invalidate(addr, bytes));
                ran
            } {
                Ok(times) => stats(id, |st| {
                    if st.jobs.len() < STATS_JOBS {
                        st.jobs.push(times);
                    }
                }),
                Err(why) => {
                    say(&format!("client {id}: job {n}: {why}; V3D reset"));
                    if let Err(why) = g.reset() {
                        say(&format!("V3D reset failed: {why}; jobs are checked, not run, from now on"));
                        *gpu = None;
                    }
                    return Err(Error::new(EIO));
                }
            },
        }
        p[uapi::SUBMIT_CL_SEQNO_AT..uapi::SUBMIT_CL_SEQNO_AT + 8].copy_from_slice(&n.to_le_bytes());
        Ok(0)
    }

    /// A client sent a PRIME fd of another driver (relibc's
    /// PRIME_FD_TO_HANDLE when the fd is not v3d21d's): if it is a vc4d
    /// buffer (check_prime_fd) in contiguous memory (import), it becomes a
    /// BO and the answer is its handle; anything else answers EINVAL. The
    /// fd is taken in any case, so a refused import leaves nothing behind.
    fn on_sendfd(&mut self, socket: &Socket, req: &redox_scheme::SendFdRequest) -> Result<usize> {
        let id = req.id();
        if req.num_fds() != 1 {
            return Err(refuse(id, "PRIME import", format!("{} fds", req.num_fds()), EINVAL));
        }
        let mut fds = [usize::MAX];
        req.obtain_fd(socket, syscall::flag::FobtainFdFlags::empty(), &mut fds).map_err(|err| refuse(id, "PRIME import", format!("obtaining the fd: {err}"), err.errno))?;
        let file = unsafe { <File as std::os::unix::io::FromRawFd>::from_raw_fd(fds[0] as i32) };
        self.client(id)?;
        // Rare and the reason matters: logged also without debug mode.
        let refused = |why: String| {
            say(&format!("client {id}: PRIME import refused: {why}"));
            refuse(id, "PRIME import", why, EINVAL)
        };
        check_prime_fd(&file).map_err(refused)?;
        let imported = import(file).map_err(refused)?;
        let (bytes, physical) = (imported.bytes, imported.physical);
        let handle = self.insert(id, Bo { mem: Mem::Imported(imported), size: bytes as u32, fragment: None, vertex: None, code: 0, view: None })?;
        say(&format!("client {id}: PRIME import: BO {handle}, {bytes} bytes at {physical:#x}"));
        self.client(id)?.prime_import = Some(handle);
        Ok(handle as usize)
    }

    fn release(&mut self, id: usize) {
        let st = STATS.lock().unwrap_or_else(|e| e.into_inner()).remove(&id).unwrap_or_default();
        if let Some(Handle::Client(client)) = self.handles.remove(id) {
            say(&summary(id, &st, client.bos.len()));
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
        // Looked at on every open, so removing the file ends debug mode
        // for the next client (redox-rpi#1113, Test 995).
        let wanted = DEBUG_ALWAYS.load(Ordering::Relaxed) || fs::metadata(DEBUG_FILE).is_ok();
        if wanted != DEBUG.swap(wanted, Ordering::Relaxed) {
            say(&format!("{DEBUG_FILE} {}: debug logging {}", if wanted { "found" } else { "gone" }, if wanted { "on" } else { "off" }));
        }
        let number = self.handles.insert(Handle::Client(Client { bos: BTreeMap::new(), next: 1, shaders: 0, prime_import: None }));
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
        let mem: &[u8] = match &bo.view { Some(v) => v, None => &bo.mem };
        if at % PAGE != 0 || size == 0 || at.checked_add(size).is_none_or(|end| end > mem.len()) {
            return Err(refuse(id, "fmap", format!("bytes {at}+{size} of BO {handle} ({} bytes)", mem.len()), EINVAL));
        }
        Ok(mem.as_ptr() as usize + at)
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
    if std::env::args().any(|a| a == "--debug") || std::env::var_os("V3D21D_DEBUG").is_some() {
        DEBUG.store(true, Ordering::Relaxed);
        DEBUG_ALWAYS.store(true, Ordering::Relaxed);
    }
    if std::env::var("V3D21D_CACHED").is_ok_and(|v| v == "0") || std::path::Path::new("/etc/v3d21d-uncached").exists() {
        CACHED.store(false, Ordering::Relaxed);
    }
    say(&format!("client BOs: {}", if CACHED.load(Ordering::Relaxed) { "cached, caches cleaned around each job" } else { "uncached (V3D21D_CACHED=0 or /etc/v3d21d-uncached)" }));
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
        irq: None,
    };
    let mut gpu = gpu;
    let (gpu, idents) = match gpu.power_up() {
        Ok(()) => {
            gpu.irq = match fdt::Fdt::new(&dtb).ok().as_ref().and_then(irq_path) {
                Some(path) => match Irq::open(path) {
                    Ok(irq) => {
                        say(&format!("interrupt: {}", irq.path));
                        Some(irq)
                    }
                    Err(err) => {
                        say(&format!("interrupt: {err}: spinning"));
                        None
                    }
                },
                None => {
                    say("interrupt: none in the devicetree: spinning");
                    None
                }
            };
            gpu.irq_enable();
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
            RequestKind::SendFd(req) => {
                let result = scheme.on_sendfd(&socket, &req);
                Response::new(result, req)
            }
            _ => continue,
        };
        if let Err(err) = socket.write_response(response, SignalBehavior::Restart) {
            fail(&format!("writing a response: {err}"));
        }
    }
}
