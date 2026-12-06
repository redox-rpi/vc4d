// SPDX-License-Identifier: GPL-2.0-only
//
// DDC/CI transfers for user space (redox-rpi#913): /scheme/ddc.
//
// DDC/CI (VESA MCCS over DDC) talks to the monitor at I2C address 0x37 on
// the same HDMI DDC lines as the EDID. vc4d owns that bus (ddc.rs,
// ddc_stb.rs), so it hands out raw transfers to 0x37 and nothing else: the
// EDID EEPROM at 0x50 cannot be written through it. The MCCS messages
// (checksums, the waits between them, the replies) are the `ddc` tool's
// job (ddcci/ crate, src/bin/ddc.rs).
//
// A client opens /scheme/ddc: root, or a member of the group `display`
// in /etc/group (redox-rpi#917; vc4_ddcci::access). Each write is one I2C write
// transaction to 0x37 (1 to 32 bytes: the bytes after the address byte,
// starting with the source address 0x51). Each read is one I2C read
// transaction of the buffer's length (1 to 64 bytes). A transfer the
// monitor does not acknowledge fails with EIO. One mutex serialises the
// transfers with vc4d's own EDID reads.
//
// VC4D_DDCCI=off leaves the scheme out. On the BCM2711 the bus is only
// opened when the EDID is read (VC4D_EDID=on or /etc/vc4d-edid-on), since
// that takes it from the firmware's auto-i2c engine.

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use std::thread;

use redox_scheme::scheme::{SchemeState, SchemeSync, register_scheme_inner};
use redox_scheme::{CallerCtx, OpenResult, RequestKind, Response, SignalBehavior, Socket};
use syscall::error::{EACCES, EBADF, EINVAL, EIO, ENOSYS, Error, Result};
use syscall::schemev2::NewFdFlags;

use crate::ddc::Bus;

/// The DDC/CI address (8-bit 0x6e/0x6f on the wire).
const DDCCI_ADDR: u32 = 0x37;
const MAX_WRITE: usize = 32;
const MAX_READ: usize = 64;

enum Handle {
    Root,
    Client,
}

struct DdcScheme {
    bus: Arc<Mutex<Bus>>,
    handles: BTreeMap<usize, Handle>,
    next: usize,
    errors: u64,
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
            println!("vc4d: ddc: {what}: {err} ({} errors)", self.errors);
        }
        Error::new(EIO)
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
        Ok(OpenResult::ThisScheme { number: self.insert(Handle::Client), flags: NewFdFlags::empty() })
    }

    fn read(&mut self, id: usize, buf: &mut [u8], _offset: u64, _fcntl: u32, _ctx: &CallerCtx) -> Result<usize> {
        self.client(id)?;
        if buf.is_empty() || buf.len() > MAX_READ {
            return Err(Error::new(EINVAL));
        }
        let result = self.bus.lock().unwrap_or_else(|e| e.into_inner()).read_from(DDCCI_ADDR, buf);
        result.map(|()| buf.len()).map_err(|err| self.failed("read", &err))
    }

    fn write(&mut self, id: usize, buf: &[u8], _offset: u64, _fcntl: u32, _ctx: &CallerCtx) -> Result<usize> {
        self.client(id)?;
        if buf.is_empty() || buf.len() > MAX_WRITE {
            return Err(Error::new(EINVAL));
        }
        let result = self.bus.lock().unwrap_or_else(|e| e.into_inner()).write_to(DDCCI_ADDR, buf);
        result.map(|()| buf.len()).map_err(|err| self.failed("write", &err))
    }

    fn on_close(&mut self, id: usize) {
        self.handles.remove(&id);
    }
}

/// Serves /scheme/ddc on a thread of its own.
pub fn start(bus: Arc<Mutex<Bus>>) {
    let spawned = thread::Builder::new().name("ddc".into()).spawn(move || {
        if let Err(err) = serve(bus) {
            println!("vc4d: ddc: {err}, /scheme/ddc gone");
        }
    });
    if let Err(err) = spawned {
        println!("vc4d: ddc: no thread: {err}");
    }
}

fn serve(bus: Arc<Mutex<Bus>>) -> std::result::Result<(), String> {
    let socket = Socket::create().map_err(|e| format!("no scheme socket: {e}"))?;
    let mut scheme = DdcScheme { bus, handles: BTreeMap::new(), next: 0, errors: 0 };
    let root = scheme.scheme_root().map_err(|e| format!("no root: {e}"))?;
    register_scheme_inner(&socket, "ddc", root).map_err(|e| format!("cannot register: {e}"))?;
    println!("vc4d: ddc: DDC/CI at {DDCCI_ADDR:#04x} on /scheme/ddc");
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
