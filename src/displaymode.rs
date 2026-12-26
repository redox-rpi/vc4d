// SPDX-License-Identifier: GPL-2.0-only
//
// /scheme/displaymode (redox-rpi#824 step 3): the monitor's modes, and
// changing the mode while programs run. The text protocol is in
// mode/src/menu.rs, the vc4mode tool in src/bin/vc4mode.rs.
//
// A new mode is taken back after CONFIRM_SECS unless someone confirms it:
// vc4d cannot see whether the monitor shows it. The time runs here, not in
// the tool, so it also works when the tool or the keyboard is gone.
//
// Who may open it: as /scheme/ddc, root and the group display.
//
// The scheme only notes a request; the main loop carries it out (take) and
// reports back (done), as it owns the display.

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use redox_scheme::scheme::SchemeSync;
use redox_scheme::{CallerCtx, OpenResult};
use syscall::error::{EACCES, EBADF, EBUSY, EINVAL, Error, Result};
use syscall::schemev2::NewFdFlags;
use vc4_edid::Mode;
use vc4_mode::menu::{Request, State, Status, CONFIRM_SECS};

pub const NAME: &str = "displaymode";

enum Handle {
    Root,
    /// The status as it was when the reader started.
    Client(Vec<u8>),
}

/// A mode on trial: the one before it, and when that comes back.
struct Trial {
    before: Mode,
    until: Instant,
}

/// What the main loop has to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Job {
    /// A mode someone asked for: on trial afterwards.
    Try(Mode),
    /// Back to the mode before the trial.
    Return(Mode),
    /// The mode a new monitor prefers (hotplug.rs): no trial.
    Monitor(Mode),
}

pub struct DisplayMode {
    /// Mode, settable.
    modes: Vec<(Mode, bool)>,
    current: Mode,
    job: Option<Job>,
    trial: Option<Trial>,
    last: std::result::Result<(), String>,
    handles: BTreeMap<usize, Handle>,
    next: usize,
}

impl DisplayMode {
    pub fn new(modes: Vec<(Mode, bool)>, current: Mode) -> DisplayMode {
        DisplayMode { modes, current, job: None, trial: None, last: Ok(()), handles: BTreeMap::new(), next: 0 }
    }

    fn insert(&mut self, handle: Handle) -> usize {
        let id = self.next;
        self.next += 1;
        self.handles.insert(id, handle);
        id
    }

    fn status(&self) -> Status {
        let state = match (&self.job, &self.trial) {
            (Some(_), _) => State::Changing,
            (None, Some(trial)) => {
                State::Confirm(trial.until.saturating_duration_since(Instant::now()).as_secs_f32().ceil() as u64)
            }
            (None, None) => State::Idle,
        };
        let modes = self.modes.iter().map(|&(m, settable)| (m, m == self.current, settable)).collect();
        Status { modes, state, last: self.last.clone() }
    }

    fn request(&mut self, request: Request) -> Result<()> {
        if self.job.is_some() {
            return Err(Error::new(EBUSY));
        }
        match request {
            Request::Set(mode) => {
                if self.trial.is_some() {
                    return Err(Error::new(EBUSY));
                }
                if !self.modes.contains(&(mode, true)) {
                    return Err(Error::new(EINVAL));
                }
                self.last = Ok(());
                if mode != self.current {
                    self.job = Some(Job::Try(mode));
                }
            }
            Request::Confirm => {
                self.trial.take().ok_or(Error::new(EINVAL))?;
                println!("vc4d: displaymode: {} confirmed", self.current);
            }
            Request::Back => {
                let trial = self.trial.take().ok_or(Error::new(EINVAL))?;
                self.job = Some(Job::Return(trial.before));
            }
        }
        Ok(())
    }

    /// The mode on the screen.
    pub fn current(&self) -> Mode {
        self.current
    }

    /// Another monitor (hotplug.rs): its modes, and the mode to set for
    /// it, if any. It ends a trial: the new monitor's mode is wanted.
    pub fn monitor(&mut self, modes: Vec<(Mode, bool)>, wanted: Option<Mode>) {
        self.modes = modes;
        if self.trial.take().is_some() {
            println!("vc4d: displaymode: {} kept: another monitor", self.current);
        }
        if let Some(mode) = wanted.filter(|&m| m != self.current) {
            self.job = Some(Job::Monitor(mode));
        }
    }

    /// The next job, if there is one. Also ends a trial whose time is over.
    pub fn take(&mut self) -> Option<Job> {
        if self.job.is_none() && self.trial.as_ref().is_some_and(|t| Instant::now() >= t.until) {
            let trial = self.trial.take()?;
            println!("vc4d: displaymode: {} not confirmed in {CONFIRM_SECS} s", self.current);
            self.job = Some(Job::Return(trial.before));
        }
        self.job
    }

    /// The job is done; on an error the mode is still the one before it.
    pub fn done(&mut self, result: std::result::Result<(), String>) {
        match (self.job.take(), &result) {
            (Some(Job::Try(mode)), Ok(())) => {
                let until = Instant::now() + Duration::from_secs(CONFIRM_SECS);
                self.trial = Some(Trial { before: self.current, until });
                self.current = mode;
            }
            (Some(Job::Return(mode) | Job::Monitor(mode)), Ok(())) => self.current = mode,
            _ => {}
        }
        self.last = result;
    }

    /// How long until the mode on trial goes back.
    pub fn deadline(&self) -> Option<Duration> {
        self.trial.as_ref().map(|t| t.until.saturating_duration_since(Instant::now()))
    }
}

impl SchemeSync for DisplayMode {
    fn scheme_root(&mut self) -> Result<usize> {
        Ok(self.insert(Handle::Root))
    }

    fn openat(&mut self, dirfd: usize, path: &str, _flags: usize, _fcntl: u32, ctx: &CallerCtx) -> Result<OpenResult> {
        if !matches!(self.handles.get(&dirfd), Some(Handle::Root)) || !path.trim_matches('/').is_empty() {
            return Err(Error::new(EACCES));
        }
        let group = std::fs::read_to_string("/etc/group").unwrap_or_default();
        let passwd = std::fs::read_to_string("/etc/passwd").unwrap_or_default();
        if !vc4_ddcci::access::allowed(ctx.uid, ctx.gid, &group, &passwd) {
            return Err(Error::new(EACCES));
        }
        Ok(OpenResult::ThisScheme { number: self.insert(Handle::Client(Vec::new())), flags: NewFdFlags::POSITIONED })
    }

    fn read(&mut self, id: usize, buf: &mut [u8], offset: u64, _fcntl: u32, _ctx: &CallerCtx) -> Result<usize> {
        let fresh = (offset == 0).then(|| self.status().text().into_bytes());
        let Some(Handle::Client(text)) = self.handles.get_mut(&id) else {
            return Err(Error::new(EBADF));
        };
        if let Some(fresh) = fresh {
            *text = fresh;
        }
        let rest = text.get(offset as usize..).unwrap_or(&[]);
        let n = rest.len().min(buf.len());
        buf[..n].copy_from_slice(&rest[..n]);
        Ok(n)
    }

    fn write(&mut self, id: usize, buf: &[u8], _offset: u64, _fcntl: u32, _ctx: &CallerCtx) -> Result<usize> {
        if !matches!(self.handles.get(&id), Some(Handle::Client(_))) {
            return Err(Error::new(EBADF));
        }
        let request = std::str::from_utf8(buf).ok().and_then(Request::parse).ok_or(Error::new(EINVAL))?;
        self.request(request)?;
        Ok(buf.len())
    }

    fn on_close(&mut self, id: usize) {
        self.handles.remove(&id);
    }
}
