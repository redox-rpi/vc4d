// SPDX-License-Identifier: GPL-2.0-only
//
// DDC/CI transfers for user space (redox-rpi#913): /scheme/ddc.
//
// DDC/CI (VESA MCCS over DDC) talks to the monitor at I2C address 0x37 on
// the same HDMI DDC lines as the EDID. vc4d or ddcd owns that bus (bsc.rs,
// stb.rs), so it hands out raw transfers to 0x37 and nothing else: the
// EDID EEPROM at 0x50 cannot be written through it. The MCCS messages
// (checksums, the waits between them, the replies) are the `ddc` tool's
// job (ddcci/ crate, src/bin/ddc.rs).
//
// A client opens /scheme/ddc: root, or a member of the group `display`
// in /etc/group (redox-rpi#917; vc4_ddcci::access). Each write is one I2C write
// transaction to 0x37 (1 to 32 bytes: the bytes after the address byte,
// starting with the source address 0x51). Each read is one I2C read
// transaction of the buffer's length (1 to 64 bytes). A transfer the
// monitor does not acknowledge fails with EIO. The scheme owns the bus,
// so its transfers run one at a time; vc4d reads the EDID before.
//
// ddcd (redox-rpi#958) serves the same scheme next to rpi-fbd, where the
// firmware still reads the EDID on a hot plug: it opens the bus only at
// the first open of /scheme/ddc (serve_lazy), and tries a failed transfer
// again (Options::retries) after a short pause, since a transfer that
// meets the firmware's fails as a missing acknowledge or a timeout. vc4d
// opens its bus at the start and does not retry (start).
//
// VC4D_DDCCI=off leaves the scheme out. On the BCM2711 vc4d opens the bus
// at the start only when it reads the EDID (VC4D_EDID=on or
// /etc/vc4d-edid-on), since that takes it from the firmware's auto-i2c
// engine; without the EDID read it serves the scheme like ddcd, opening the
// bus at the first use (start_lazy, redox-rpi#1648).

use std::collections::BTreeMap;
use std::thread;
use std::time::Duration;

use redox_scheme::scheme::{SchemeState, SchemeSync, register_scheme_inner};
use redox_scheme::{CallerCtx, OpenResult, RequestKind, Response, SignalBehavior, Socket};
use syscall::error::{EACCES, EBADF, EINVAL, EIO, ENODEV, ENOSYS, Error, Result};
use syscall::schemev2::NewFdFlags;

use crate::Bus;

/// The DDC/CI address (8-bit 0x6e/0x6f on the wire).
const DDCCI_ADDR: u32 = 0x37;
const MAX_WRITE: usize = 32;
const MAX_READ: usize = 64;

enum Handle {
    Root,
    Client,
}

/// Opens the bus at the first open of /scheme/ddc (ddcd).
pub type Opener = Box<dyn FnMut() -> std::result::Result<Bus, String> + Send>;

pub struct Options {
    /// How often a failed transfer is tried again.
    pub retries: u32,
    /// The pause before each new try.
    pub pause: Duration,
}

impl Options {
    /// vc4d's: no retries.
    pub const fn once() -> Options {
        Options { retries: 0, pause: Duration::ZERO }
    }

    /// On a bus the firmware also uses (it reads the EDID on a hot plug):
    /// a transfer that meets the firmware's fails as a missing acknowledge
    /// or a timeout, so try it twice more after a short pause (ddcd, and
    /// vc4d on the BCM2711 without its own EDID read).
    pub const fn shared() -> Options {
        Options { retries: 2, pause: Duration::from_millis(30) }
    }
}

struct DdcScheme {
    bus: Option<Bus>,
    opener: Option<Opener>,
    options: Options,
    handles: BTreeMap<usize, Handle>,
    next: usize,
    errors: u64,
    retried: u64,
}

impl DdcScheme {
    fn insert(&mut self, handle: Handle) -> usize {
        let id = self.next;
        self.next += 1;
        self.handles.insert(id, handle);
        id
    }

    fn client(&self, id: usize) -> Result<()> {
        match self.handles.get(&id) {
            Some(Handle::Client) => Ok(()),
            _ => Err(Error::new(EBADF)),
        }
    }

    /// Logs the first errors and then every hundredth, so a tool that polls
    /// a monitor without DDC/CI does not fill the log.
    fn failed(&mut self, what: &str, err: &str) -> Error {
        self.errors += 1;
        if self.errors <= 5 || self.errors % 100 == 0 {
            log!("ddc: {what}: {err} ({} errors)", self.errors);
        }
        Error::new(EIO)
    }

    /// Opens the bus if it is not open yet (ddcd), else nothing.
    fn ensure_bus(&mut self) -> Result<()> {
        if self.bus.is_some() {
            return Ok(());
        }
        let Some(opener) = self.opener.as_mut() else {
            return Err(Error::new(ENODEV));
        };
        match opener() {
            Ok(bus) => {
                bus.log_where();
                self.bus = Some(bus);
                Ok(())
            }
            Err(err) => {
                log!("ddc: {err}");
                Err(Error::new(ENODEV))
            }
        }
    }

    /// Runs one transfer, and again after a pause while it fails and
    /// retries are left. Returns the last error.
    fn transfer(&mut self, mut op: impl FnMut(&Bus) -> std::result::Result<(), String>) -> std::result::Result<(), String> {
        let bus = self.bus.as_ref().ok_or("the bus is not open")?;
        let mut tries = 0;
        loop {
            let locked = crate::lock();
            let result = op(bus);
            drop(locked);
            match result {
                Ok(()) => break,
                Err(err) if tries >= self.options.retries => return Err(err),
                Err(_) => {
                    tries += 1;
                    pause(self.options.pause);
                }
            }
        }
        if tries > 0 {
            self.retried += 1;
            if self.retried <= 5 || self.retried % 100 == 0 {
                log!("ddc: passed on try {} ({} transfers needed a retry)", tries + 1, self.retried);
            }
        }
        Ok(())
    }
}

impl SchemeSync for DdcScheme {
    fn scheme_root(&mut self) -> Result<usize> {
        Ok(self.insert(Handle::Root))
    }

    fn openat(&mut self, dirfd: usize, path: &str, _flags: usize, _fcntl: u32, ctx: &CallerCtx) -> Result<OpenResult> {
        if !matches!(self.handles.get(&dirfd), Some(Handle::Root)) {
            return Err(Error::new(EACCES));
        }
        // It changes the monitor's settings: root and the group display.
        // The files are read at each open, so a group change needs no
        // restart.
        if !path.trim_matches('/').is_empty() {
            return Err(Error::new(EACCES));
        }
        let group = std::fs::read_to_string("/etc/group").unwrap_or_default();
        let passwd = std::fs::read_to_string("/etc/passwd").unwrap_or_default();
        if !vc4_ddcci::access::allowed(ctx.uid, ctx.gid, &group, &passwd) {
            return Err(Error::new(EACCES));
        }
        self.ensure_bus()?;
        Ok(OpenResult::ThisScheme { number: self.insert(Handle::Client), flags: NewFdFlags::empty() })
    }

    fn read(&mut self, id: usize, buf: &mut [u8], _offset: u64, _fcntl: u32, _ctx: &CallerCtx) -> Result<usize> {
        self.client(id)?;
        if buf.is_empty() || buf.len() > MAX_READ {
            return Err(Error::new(EINVAL));
        }
        let result = self.transfer(|bus| bus.read_from(DDCCI_ADDR, buf));
        result.map(|()| buf.len()).map_err(|err| self.failed("read", &err))
    }

    fn write(&mut self, id: usize, buf: &[u8], _offset: u64, _fcntl: u32, _ctx: &CallerCtx) -> Result<usize> {
        self.client(id)?;
        if buf.is_empty() || buf.len() > MAX_WRITE {
            return Err(Error::new(EINVAL));
        }
        let result = self.transfer(|bus| bus.write_to(DDCCI_ADDR, buf));
        result.map(|()| buf.len()).map_err(|err| self.failed("write", &err))
    }

    fn on_close(&mut self, id: usize) {
        self.handles.remove(&id);
    }
}

/// Waits `time` by watching the clock, as the controllers do: in QEMU a
/// thread::sleep in ddcd did not come back (redox-rpi#958).
fn pause(time: Duration) {
    let start = std::time::Instant::now();
    while start.elapsed() < time {
        std::hint::spin_loop();
    }
}

/// Serves /scheme/ddc on a thread of its own, on a bus that is open
/// (vc4d, after its EDID read).
pub fn start(bus: Bus) {
    let spawned = thread::Builder::new().name("ddc".into()).spawn(move || {
        if let Err(err) = serve(Some(bus), None, Options::once()) {
            log!("ddc: {err}, /scheme/ddc gone");
        }
    });
    if let Err(err) = spawned {
        log!("ddc: no thread: {err}");
    }
}

/// Serves /scheme/ddc on a thread of its own and opens the bus at the
/// first open, with retries (Options::shared): vc4d on the BCM2711 when it
/// does not read the EDID, so the bus stays with the firmware's auto-i2c
/// engine until a client such as `ddc` uses it (redox-rpi#1648).
pub fn start_lazy(vc5: bool) {
    let opener: Opener = Box::new(move || {
        let dtb = std::fs::read("/scheme/kernel.dtb").unwrap_or_default();
        let fdt = fdt::Fdt::new(&dtb).map_err(|err| format!("no devicetree: {err:?}"))?;
        Bus::open(Some(&fdt), vc5)
    });
    let spawned = thread::Builder::new().name("ddc".into()).spawn(move || {
        if let Err(err) = serve_lazy(opener, Options::shared()) {
            log!("ddc: {err}, /scheme/ddc gone");
        }
    });
    if let Err(err) = spawned {
        log!("ddc: no thread: {err}");
    }
}

/// Serves /scheme/ddc on this thread and opens the bus with `opener` at
/// the first open (ddcd).
pub fn serve_lazy(opener: Opener, options: Options) -> std::result::Result<(), String> {
    serve(None, Some(opener), options)
}

fn serve(
    bus: Option<Bus>,
    opener: Option<Opener>,
    options: Options,
) -> std::result::Result<(), String> {
    let socket = Socket::create().map_err(|e| format!("no scheme socket: {e}"))?;
    let mut scheme =
        DdcScheme { bus, opener, options, handles: BTreeMap::new(), next: 0, errors: 0, retried: 0 };
    let root = scheme.scheme_root().map_err(|e| format!("no root: {e}"))?;
    register_scheme_inner(&socket, "ddc", root).map_err(|e| format!("cannot register: {e}"))?;
    log!("ddc: DDC/CI at {DDCCI_ADDR:#04x} on /scheme/ddc");
    let mut state = SchemeState::new();
    loop {
        let request = match socket.next_request(SignalBehavior::Restart) {
            Ok(Some(request)) => request,
            Ok(None) => return Err("scheme socket closed".into()),
            Err(err) => return Err(format!("reading requests: {err}")),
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
                scheme.on_close(id);
                continue;
            }
            _ => continue,
        };
        socket
            .write_response(response, SignalBehavior::Restart)
            .map_err(|e| format!("writing a response: {e}"))?;
    }
}
