// SPDX-License-Identifier: GPL-2.0-only
//
// The display as Redox's driver-graphics sees it: one connector, one CRTC
// (the HVS channel the firmware enabled), a primary and a cursor plane.
//
// The adapter shape (dumb buffers, connector probing, the set_crtc and
// set_plane hooks) follows redox-rpi's rpi-fbd (MIT). How the planes become
// a display list follows Linux v6.12 drivers/gpu/drm/vc4/vc4_plane.c
// (vc4_plane_atomic_check() clipping to the screen) and vc4_hvs.c
// (vc4_hvs_atomic_flush(): write the list, then point the channel at it).

use std::alloc::{self, Layout};
use std::fmt;
use std::ptr::{self, NonNull};
use std::sync::Arc;

use common::dma::Dma;
use driver_graphics::kms::connector::{modeinfo_for_size, KmsConnectorDriver, KmsConnectorStatus};
use driver_graphics::kms::crtc::{KmsCrtc, KmsCrtcState};
use driver_graphics::kms::framebuffer::KmsFramebuffer;
use driver_graphics::kms::objects::{KmsObjectId, KmsObjects, KmsRect};
use driver_graphics::kms::plane::{KmsPlane, KmsPlaneDriver, KmsPlaneState, KmsPlaneType};
use driver_graphics::{Buffer, Damage, DumbBufferConfig, GraphicsAdapter};
use syscall::PAGE_SIZE;

use crate::hvs::{self, Channel, Chroma, Hvs, Matrix, Plane, Yuv};
use crate::shot::{self, ShotPlane};

/// Two places for our display lists, far above the firmware's. A new list
/// goes into the one the HVS is not using, then the channel is pointed at
/// it, so the HVS never reads a half-written list.
/// Display list slots, used in turn. The HVS keeps reading a list (and
/// writes context words into it) until the frame after it was replaced, so
/// a slot is written again only two lists later, and at most one list is
/// written per frame (update): with two slots and several lists per frame,
/// vc4d overwrote the list the HVS was reading, and the rest of that frame
/// showed garbage (stripes on cursor moves, redox-rpi#563).
// 256 words each: a scaled RGB plane takes up to 17 words, a YUV plane up
// to 33, and there are five planes.
const LIST_SLOTS: [usize; 3] = [0x700, 0x800, 0x900];

/// Orbital draws its pointer into a 64x64 ARGB buffer.
const CURSOR_SIZE: u32 = 64;
/// Overlay planes between the primary plane and the cursor, for windows
/// that a compositor shows by themselves (Orbital: the window being
/// dragged), so a move only changes the display list.
pub const OVERLAYS: usize = 3;

#[derive(Debug)]
pub struct Vc4Adapter {
    pub hvs: Hvs,
    pub channel: Channel,
    /// The mode clients see (/etc/vc4d-mode); the HVS scales it to the
    /// channel's size. Equal to the channel's size without scaling.
    pub screen: (u32, u32),
    /// Bus address minus physical address of RAM.
    pub ram_bus_offset: usize,
    /// The firmware's list (its framebuffer, which vesad draws into): shown
    /// while no client has a picture on the primary plane.
    pub firmware_list: usize,
    pub next_slot: usize,
    /// The frame count when the last list was written (None: none yet).
    pub list_frame: Option<u32>,
    /// The planes changed in a frame that already got a list: flush writes
    /// it in the next frame.
    pub list_pending: bool,
    pub primary: Option<Shown>,
    pub cursor: Option<Shown>,
    /// The overlay planes, bottom to top.
    pub overlays: Vec<Option<Shown>>,
    /// A client set no mode: the screen shows only the background.
    pub blanked: bool,
    /// Log every new display list, not only the first few.
    pub log_lists: bool,
    /// Display lists written so far.
    pub lists: u32,
    /// The planes shown now, for screenshots (shot.rs).
    pub shown: shot::Shown,
    /// `screen` for the watch thread.
    pub shot_screen: shot::Screen,
    /// Two scanout buffers for the primary plane (VC4D_FLIP, on unless
    /// `off`); None: the client's buffer is scanned out directly.
    pub flip: Option<Flip>,
    /// Clients render into the display buffers with the GPU
    /// (VC4D_FLIP=gpu): flip off and no shadow buffers.
    pub gpu_direct: bool,
    /// An HVS in memory (VC4D_FAKE): no frames to wait for.
    pub fake: bool,
}

/// A rectangle of the screen: x, y, width, height.
type Rect = (u32, u32, u32, u32);

fn union(a: Rect, b: Rect) -> Rect {
    if a.2 == 0 || a.3 == 0 {
        return b;
    }
    if b.2 == 0 || b.3 == 0 {
        return a;
    }
    let (x, y) = (a.0.min(b.0), a.1.min(b.1));
    let (right, bottom) = ((a.0 + a.2).max(b.0 + b.2), (a.1 + a.3).max(b.1 + b.3));
    (x, y, right - x, bottom - y)
}

fn clip(r: Rect, width: u32, height: u32) -> Rect {
    let x = r.0.min(width);
    let y = r.1.min(height);
    (x, y, r.2.min(width - x), r.3.min(height - y))
}

/// Whether the top, middle or bottom row of rectangle `r` differs between
/// `a` and `b` (same pitch): a cheap sample, for the log.
///
/// # Safety
/// Both buffers must hold the rectangle with the pitch.
unsafe fn rows_differ(a: *const u8, b: *const u8, pitch: usize, r: Rect) -> bool {
    let (x, y, w, h) = r;
    if w == 0 || h == 0 {
        return false;
    }
    [y, y + h / 2, y + h - 1].iter().any(|&row| {
        let start = row as usize * pitch + x as usize * 4;
        let len = w as usize * 4;
        unsafe { std::slice::from_raw_parts(a.add(start), len) != std::slice::from_raw_parts(b.add(start), len) }
    })
}

/// Copies the rectangle `r` (pixels, 4 bytes each) from `src` to `dst`.
///
/// # Safety
/// Both buffers must hold the rectangle with their pitches.
unsafe fn copy_rect(src: *const u8, src_pitch: usize, dst: *mut u8, dst_pitch: usize, r: Rect) {
    let (x, y, w, h) = r;
    for row in y as usize..(y + h) as usize {
        unsafe {
            ptr::copy_nonoverlapping(
                src.add(row * src_pitch + x as usize * 4),
                dst.add(row * dst_pitch + x as usize * 4),
                w as usize * 4,
            );
        }
    }
}

/// A client frame waiting to be copied: its buffer and what changed.
#[derive(Debug)]
struct Pending {
    src: Arc<Vc4Buffer>,
    pitch: u32,
    width: u32,
    height: u32,
    changed: Rect,
    /// The frame was taken into `Flip::stage` while the client's
    /// dirty_framebuffer call ran: copy from there, not from `src`.
    staged: bool,
}

/// Double buffering for the primary plane. Clients (fbcond, Orbital) draw
/// into their own buffer in normal, cached memory and tell vc4d what
/// changed (dirty framebuffer). vc4d copies that part into the scanout
/// buffer the HVS is not reading, then points the display list at it; the
/// HVS takes the new list at the next frame. So the HVS never scans out a
/// half-copied picture (tearing), and nobody reads uncached memory.
///
/// Like the page flip of Linux's vc4 (vc4_crtc_page_flip()), but inside
/// the driver, because Redox's driver-graphics has no page flip ioctl and
/// Orbital copies into one buffer.
#[derive(Debug)]
pub struct Flip {
    bufs: [Arc<Vc4Buffer>; 2],
    /// The buffer in the display list now.
    front: usize,
    /// Which client buffer each scanout buffer last copied from (its
    /// address); a different one needs a full copy.
    synced: [usize; 2],
    /// What changed in the client's last frame: the buffer behind the
    /// front one lacks it.
    last: Rect,
    /// The frame count when the display list last changed.
    flip_frame: u32,
    /// Damage that came while the HVS still showed the list before: it is
    /// copied once the HVS took that list (flush), together with any newer
    /// damage. So a client never waits, and a burst of damage (console
    /// scrolling) becomes one copy per frame.
    pending: Option<Pending>,
    /// A copy, in normal memory, of what a deferred frame needs, taken
    /// while the client's dirty_framebuffer call runs. The client draws the
    /// next frame into its buffer right after that call (Orbital first fills
    /// the damaged rectangle with the background colour, then draws the
    /// windows), so reading its buffer later, in flush, could catch a half
    /// drawn frame: the picture flickers (redox-rpi#1358).
    stage: Vec<u8>,
    /// Copies done and bytes copied, for the log.
    pub copies: u64,
    pub bytes: u64,
    /// Deferred frames, and those whose client buffer had changed again by
    /// the time flush copied them (sampled rows): without the stage these
    /// would have shown a frame the client was still drawing.
    pub deferred: u64,
    pub raced: u64,
}

impl Flip {
    /// What copy_pending copies for `p` into the buffer behind the shown
    /// one: everything if it last copied from another client buffer, else
    /// what changed now and in the frame before (which it lacks).
    fn region(&self, p: &Pending) -> Rect {
        let back = 1 - self.front;
        let full = (0, 0, p.width, p.height);
        let region = if self.synced[back] != p.src.ptr.as_ptr().cast::<u8>() as usize {
            full
        } else {
            union(p.changed, self.last)
        };
        clip(region, p.width, p.height)
    }

    /// Two buffers of the screen's size in contiguous memory, or None.
    pub fn new(width: u32, height: u32) -> Option<Flip> {
        let a = Vc4Buffer::new(width as usize, height as usize);
        let b = Vc4Buffer::new(width as usize, height as usize);
        if a.dma.is_none() || b.dma.is_none() {
            return None;
        }
        Some(Flip {
            bufs: [Arc::new(a), Arc::new(b)],
            front: 0,
            synced: [0, 0],
            last: (0, 0, 0, 0),
            flip_frame: 0,
            pending: None,
            stage: Vec::new(),
            deferred: 0,
            raced: 0,
            copies: 0,
            bytes: 0,
        })
    }
}

/// The first display lists always go to the log.
const LOGGED_LISTS: u32 = 4;

/// A plane in the current display list, with its buffer, which must live
/// as long as the HVS reads it.
#[derive(Clone, Debug)]
pub struct Shown {
    plane: Plane,
    /// The first visible pixel in our memory.
    pixels: *const u8,
    _buffer: Arc<Vc4Buffer>,
}

impl Vc4Adapter {
    /// After a mode change: the channel's new size, and the list to show
    /// without a client. The clients follow on the hot plug event and draw
    /// again in the new size; until then the primary plane shows its top
    /// left part. Cursor and overlays go, they may lie outside.
    pub fn mode_changed(&mut self, channel: Channel, firmware_list: usize) {
        self.channel = channel;
        self.screen = (channel.width, channel.height);
        *self.shot_screen.lock().unwrap() = self.screen;
        self.firmware_list = firmware_list;
        self.cursor = None;
        self.overlays.iter_mut().for_each(|o| *o = None);
        if let Some(primary) = &mut self.primary {
            primary.plane.width = primary.plane.width.min(channel.width);
            primary.plane.height = primary.plane.height.min(channel.height);
        }
        if let Some(flip) = &mut self.flip {
            // The buffers are the size of the largest mode; a new width
            // changes where the rows lie, so both need a full copy.
            flip.synced = [0, 0];
            flip.last = (0, 0, 0, 0);
            if let Some(p) = &mut flip.pending {
                p.width = p.width.min(channel.width);
                p.height = p.height.min(channel.height);
                p.changed = (0, 0, p.width, p.height);
            }
        }
        self.list_frame = None;
        self.update();
    }

    /// Writes the display list for the current planes and points the
    /// channel at it.
    fn update(&mut self) {
        let index = self.channel.index;
        let frame = self.hvs.frame_count(index);
        if !self.fake && self.list_frame == Some(frame) {
            self.list_pending = true;
            return;
        }
        self.list_pending = false;
        self.list_frame = Some(frame);
        if let Some(flip) = &mut self.flip {
            flip.flip_frame = frame;
        }
        let Some(primary) = &self.primary else {
            println!("vc4d: no primary plane, firmware list again");
            self.hvs.set_list_start(index, self.firmware_list);
            self.shown.lock().unwrap().clear();
            return;
        };
        let planes: Vec<Plane> = if self.blanked {
            Vec::new()
        } else {
            std::iter::once(Some(primary))
                .chain(self.overlays.iter().map(Option::as_ref))
                .chain(std::iter::once(self.cursor.as_ref()))
                .flatten()
                .map(|shown| shown.plane)
                .collect()
        };
        *self.shown.lock().unwrap() = if self.blanked {
            Vec::new()
        } else {
            std::iter::once(Some(primary))
                .chain(self.overlays.iter().map(Option::as_ref))
                .chain(std::iter::once(self.cursor.as_ref()))
                .flatten()
                .map(|s| ShotPlane { plane: s.plane, pixels: s.pixels, _buffer: s._buffer.clone() })
                .collect()
        };
        let planes = self.to_output(planes);
        let list = self.hvs.list(&planes);
        let start = LIST_SLOTS[self.next_slot];
        self.hvs.write_dlist(start, &list);
        self.hvs.set_list_start(index, start);
        crate::trace::event("list", (start as u32, list.len() as u32, 0, 0), 0);
        self.next_slot = (self.next_slot + 1) % LIST_SLOTS.len();
        self.lists += 1;
        if self.log_lists || self.lists <= LOGGED_LISTS {
            println!("vc4d: list {} at {start}: {planes:?} {list:08x?}", self.lists);
        }
    }

    /// Planes in the clients' mode, scaled to the channel's size, each
    /// with its own line buffer. A plane that no longer fits into the line
    /// buffer memory is left out: the HVS would draw garbage.
    fn to_output(&self, planes: Vec<Plane>) -> Vec<Plane> {
        let (sw, sh) = self.screen;
        let (cw, ch) = (self.channel.width, self.channel.height);
        if (sw, sh) == (cw, ch) && planes.iter().all(|p| p.yuv.is_none()) {
            return planes;
        }
        let mut lbm = 0;
        let generation = self.hvs.generation();
        planes
            .into_iter()
            .filter_map(|mut p| {
                if (sw, sh) == (cw, ch) && p.yuv.is_none() {
                    return Some(p);
                }
                let (shown_w, shown_h) = p.shown_size();
                let sx = |v: u32| (u64::from(v) * u64::from(cw) / u64::from(sw)) as u32;
                let sy = |v: u32| (u64::from(v) * u64::from(ch) / u64::from(sh)) as u32;
                let (x, y) = (sx(p.x), sy(p.y));
                let width = (sx(p.x + shown_w) - x).max(1);
                let height = (sy(p.y + shown_h) - y).max(1);
                p.scale = Some(hvs::Scale { width, height, lbm });
                let words = p.lbm_words(generation).next_multiple_of(generation.lbm_align());
                if lbm + words > hvs::lbm_size(generation) {
                    println!("vc4d: no line buffer memory left for a plane of {}x{}", p.width, p.height);
                    return None;
                }
                lbm += words;
                p.x = x;
                p.y = y;
                Some(p)
            })
            .collect()
    }

    /// Takes the client's frame for the primary plane. If the HVS already
    /// took the last display list, the frame is copied into the scanout
    /// buffer behind the shown one, which is returned as the new primary
    /// plane. Otherwise the frame waits in `pending` (flush copies it) and
    /// the shown plane stays.
    fn flip_primary(&mut self, fb: &KmsFramebuffer<Self>, damage: Option<Damage>) -> Option<Shown> {
        let (screen_w, screen_h) = self.screen;
        let (width, height) = (fb.width.min(screen_w), fb.height.min(screen_h));
        let full = (0, 0, width, height);
        let changed = damage.map_or(full, |d| clip((d.x, d.y, d.width, d.height), width, height));
        let flip_frame = self.flip.as_ref()?.flip_frame;
        let defer = !self.fake
            && self.primary.is_some()
            && (self.list_pending || self.hvs.frame_count(self.channel.index) == flip_frame);
        let flip = self.flip.as_mut()?;
        let changed = match &flip.pending {
            Some(p) if Arc::ptr_eq(&p.src, &fb.buffer) => union(p.changed, changed),
            Some(_) => full,
            None => changed,
        };
        let mut pending = Pending { src: fb.buffer.clone(), pitch: fb.pitch, width, height, changed, staged: false };
        if defer {
            // The client's frame is complete only during this call: take
            // what copy_pending will need into the stage now.
            let region = flip.region(&pending);
            let len = pending.pitch as usize * height as usize;
            if flip.stage.len() < len {
                flip.stage.resize(len, 0);
            }
            let pitch = pending.pitch as usize;
            let src = pending.src.ptr.as_ptr().cast::<u8>();
            let copy_start = std::time::Instant::now();
            unsafe { copy_rect(src, pitch, flip.stage.as_mut_ptr(), pitch, region) };
            crate::trace::event("defer", region, copy_start.elapsed().as_micros() as u64);
            pending.staged = true;
            flip.deferred += 1;
            flip.pending = Some(pending);
            return self.primary.clone();
        }
        flip.pending = Some(pending);
        self.copy_pending()
    }

    /// Copies the pending frame into the scanout buffer behind the shown
    /// one and returns that buffer as the primary plane.
    fn copy_pending(&mut self) -> Option<Shown> {
        let screen_w = self.screen.0;
        let flip = self.flip.as_mut()?;
        let p = flip.pending.take()?;
        let back = 1 - flip.front;
        let src = p.src.ptr.as_ptr().cast::<u8>();
        let region = flip.region(&p);
        let from = if p.staged { flip.stage.as_ptr() } else { src.cast_const() };
        if p.staged && unsafe { rows_differ(src, flip.stage.as_ptr(), p.pitch as usize, region) } {
            flip.raced += 1;
            crate::trace::event("raced", region, 0);
        }
        let dst_buf = flip.bufs[back].clone();
        let dst = dst_buf.ptr.as_ptr().cast::<u8>();
        let dst_pitch = screen_w as usize * 4;
        let (x, y, w, h) = region;
        let copy_start = std::time::Instant::now();
        unsafe { copy_rect(from, p.pitch as usize, dst, dst_pitch, region) };
        crate::trace::event("copy", (x, y, w, h), copy_start.elapsed().as_micros() as u64);
        flip.synced[back] = src as usize;
        flip.last = p.changed;
        flip.front = back;
        flip.copies += 1;
        flip.bytes += u64::from(w) * u64::from(h) * 4;
        let mem = dst_buf.dma.as_ref()?;
        Some(Shown {
            plane: Plane {
                bus: (mem.physical() + self.ram_bus_offset) as u32,
                pitch: dst_pitch as u32,
                x: 0,
                y: 0,
                width: p.width,
                height: p.height,
                alpha: false,
                scale: None,
                yuv: None,
            },
            pixels: dst,
            _buffer: dst_buf,
        })
    }

    /// Whether a frame or a display list waits for the next frame.
    pub fn flip_pending(&self) -> bool {
        self.list_pending || self.flip.as_ref().is_some_and(|f| f.pending.is_some())
    }

    /// Copies and shows a waiting frame once the HVS took the last list;
    /// called from the event loop's timer while flip_pending().
    pub fn flush(&mut self) {
        if self.list_pending {
            if self.list_frame == Some(self.hvs.frame_count(self.channel.index)) {
                return;
            }
            self.update();
            return;
        }
        let Some(flip) = &self.flip else { return };
        if flip.pending.is_none() || self.hvs.frame_count(self.channel.index) == flip.flip_frame {
            return;
        }
        if let Some(shown) = self.copy_pending() {
            self.primary = Some(shown);
            self.flipped();
        }
    }

    /// After a new primary plane: the new display list, and the frame it
    /// was written in.
    fn flipped(&mut self) {
        self.update();
        if let Some(flip) = &mut self.flip {
            if self.log_lists && flip.copies % 600 == 1 {
                println!(
                    "vc4d: flip: {} copies, {} MB, {} deferred, {} changed before flush",
                    flip.copies,
                    flip.bytes >> 20,
                    flip.deferred,
                    flip.raced
                );
            }
        }
    }

    /// The part of the framebuffer that is on screen, with the top left
    /// corner at (x, y) on the screen; None if nothing of it is.
    fn place(&self, fb: &KmsFramebuffer<Self>, x: i32, y: i32, alpha: bool) -> Option<Shown> {
        let Some(mem) = &fb.buffer.dma else {
            println!("vc4d: buffer {}x{} not in contiguous memory, not shown", fb.width, fb.height);
            return None;
        };
        let (screen_w, screen_h) = (self.screen.0 as i32, self.screen.1 as i32);
        // Columns and rows cut off at the left and top.
        let (skip_x, skip_y) = ((-x).max(0), (-y).max(0));
        let width = (fb.width as i32 - skip_x).min(screen_w - x.max(0));
        let height = (fb.height as i32 - skip_y).min(screen_h - y.max(0));
        if width <= 0 || height <= 0 {
            return None;
        }
        let offset = skip_y as usize * fb.pitch as usize + skip_x as usize * 4;
        Some(Shown {
            plane: Plane {
                bus: (mem.physical() + self.ram_bus_offset + offset) as u32,
                pitch: fb.pitch,
                x: x.max(0) as u32,
                y: y.max(0) as u32,
                width: width as u32,
                height: height as u32,
                alpha,
                scale: None,
                yuv: None,
            },
            pixels: unsafe { fb.buffer.ptr.as_ptr().cast::<u8>().add(offset) },
            _buffer: fb.buffer.clone(),
        })
    }
}

impl Vc4Adapter {
    /// A YUV 4:2:0 frame (YUV420, YVU420 or NV12) on an overlay plane,
    /// scaled from the client's source to its destination rectangle by the
    /// HVS. Err: the client asked for something the HVS cannot show.
    ///
    /// driver-graphics keeps only the first of a framebuffer's planes, so
    /// all of them must be in one buffer, one behind the other without
    /// gaps: Y with the framebuffer's pitch, then the colour planes of half
    /// the pitch each (YUV420: Cb, Cr; YVU420: Cr, Cb), or one of the same
    /// pitch (NV12). The buffer is a dumb buffer narrower than the screen
    /// in its 32-bit pixels, else it would be in normal memory (see
    /// create_dumb_buffer).
    fn place_yuv(
        &self,
        fb: &KmsFramebuffer<Self>,
        src: &KmsRect<u32>,
        dst: &KmsRect<i32>,
    ) -> Result<Option<Shown>, &'static str> {
        let mem = fb.buffer.dma.as_ref().ok_or("not in contiguous memory")?;
        let (pitch, height) = (fb.pitch, fb.height);
        if fb.width % 2 != 0 || height % 2 != 0 || pitch % 2 != 0 {
            return Err("odd size or pitch");
        }
        if pitch < fb.width || fb.width > 1920 || height > 1920 || pitch > 0xffff {
            return Err("size or pitch out of range");
        }
        let luma = pitch as usize * height as usize;
        if luma / 2 * 3 > fb.buffer.size() {
            return Err("buffer too small for the frame");
        }
        // The source is in 16.16 fixed point.
        let src = (src.x >> 16, src.y >> 16, src.width >> 16, src.height >> 16);
        if src.0.checked_add(src.2).is_none_or(|e| e > fb.width) || src.1.checked_add(src.3).is_none_or(|e| e > height) {
            return Err("source outside the frame");
        }
        if dst.width > 4095 || dst.height > 4095 {
            return Err("destination too large");
        }
        let Some(w) = hvs::window(src, (dst.x, dst.y, dst.width, dst.height), self.screen) else {
            return Ok(None);
        };
        let (sx, sy, sw, sh) = w.src;
        if sw > w.dst.2 * 8 || sh > w.dst.3 * 8 {
            return Err("scaled down too far");
        }
        let base = (mem.physical() + self.ram_bus_offset) as u32;
        let first = |plane: u32, pitch: u32| base + plane + sy / 2 * pitch + sx / 2;
        let luma = luma as u32;
        let chroma = match fb.pixel_format as u32 {
            DRM_FORMAT_YUV420 => Chroma::Planar { cb: first(luma, pitch / 2), cr: first(luma / 4 * 5, pitch / 2), pitch: pitch / 2 },
            DRM_FORMAT_YVU420 => Chroma::Planar { cb: first(luma / 4 * 5, pitch / 2), cr: first(luma, pitch / 2), pitch: pitch / 2 },
            DRM_FORMAT_NV12 => Chroma::Interleaved { cbcr: base + luma + sy / 2 * pitch + sx, pitch },
            _ => return Err("pixel format not supported"),
        };
        // As players assume without other information: HD video is BT.709.
        let matrix = if height >= 720 { Matrix::Bt709 } else { Matrix::Bt601 };
        let offset = sy * pitch + sx;
        Ok(Some(Shown {
            plane: Plane {
                bus: base + offset,
                pitch,
                x: w.dst.0,
                y: w.dst.1,
                width: sw,
                height: sh,
                alpha: false,
                scale: Some(hvs::Scale { width: w.dst.2, height: w.dst.3, lbm: 0 }),
                yuv: Some(Yuv { chroma, matrix }),
            },
            pixels: unsafe { fb.buffer.ptr.as_ptr().cast::<u8>().add(offset as usize) },
            _buffer: fb.buffer.clone(),
        }))
    }
}

/// drm_fourcc.h: the letters, first one lowest.
const fn fourcc(code: &[u8; 4]) -> u32 {
    u32::from_le_bytes(*code)
}
const DRM_FORMAT_YUV420: u32 = fourcc(b"YU12");
const DRM_FORMAT_YVU420: u32 = fourcc(b"YV12");
const DRM_FORMAT_NV12: u32 = fourcc(b"NV12");

fn is_yuv(format: u32) -> bool {
    matches!(format, DRM_FORMAT_YUV420 | DRM_FORMAT_YVU420 | DRM_FORMAT_NV12)
}

#[derive(Debug)]
pub struct Connector;

impl KmsConnectorDriver for Connector {
    type State = ();
}

#[derive(Debug)]
pub struct Vc4Plane {
    cursor: bool,
    /// The overlay plane's index, None for the primary and cursor planes.
    overlay: Option<usize>,
}

impl KmsPlaneDriver for Vc4Plane {
    type State = ();
}

impl GraphicsAdapter for Vc4Adapter {
    type Connector = Connector;
    type Crtc = ();
    type Plane = Vc4Plane;

    type Buffer = Vc4Buffer;
    type Framebuffer = ();

    fn name(&self) -> &'static [u8] {
        b"vc4d"
    }

    fn desc(&self) -> &'static [u8] {
        b"VideoCore IV HVS"
    }

    fn init(&mut self, objects: &mut KmsObjects<Self>) {
        let (crtc, _primary_plane_id) = objects.add_crtc(
            (),
            (),
            Vc4Plane { cursor: false, overlay: None },
            (),
            Some((Vc4Plane { cursor: true, overlay: None }, ())),
        );
        for index in 0..OVERLAYS {
            objects.add_plane(&[crtc], KmsPlaneType::Overlay, false, Vc4Plane { cursor: false, overlay: Some(index) }, ());
        }
        self.overlays = vec![None; OVERLAYS];
        objects.add_connector(Connector, (), &[crtc]);
    }

    fn get_unique(&self) -> String {
        "vc4d".to_owned()
    }

    fn min_max_fb_size(&self) -> (u32, u32, u32, u32) {
        (1, 4096, 1, 4096)
    }

    /// The HVS scans the dumb buffers out directly. They are DMA memory,
    /// uncached, where reading is slow: clients draw into a shadow buffer in
    /// normal memory and copy the changed part over.
    fn dumb_buffer_config(&self) -> Option<DumbBufferConfig> {
        Some(DumbBufferConfig {
            preferred_depth: 24,
            // With flip the clients' buffers are normal memory. For GPU
            // rendering the client draws into the shown buffer itself.
            prefer_shadow: self.flip.is_none() && !self.gpu_direct,
        })
    }

    fn cursor_size(&self) -> Option<(u64, u64)> {
        Some((CURSOR_SIZE.into(), CURSOR_SIZE.into()))
    }

    /// The mode on the screen now; displaymode.rs changes it.
    fn probe_connector(
        &mut self,
        objects: &mut KmsObjects<Self>,
        id: KmsObjectId,
    ) -> syscall::Result<()> {
        let mut connector = objects.get_connector(id)?.lock().unwrap();
        connector.connection = KmsConnectorStatus::Connected;
        connector.connector_type = drm_sys::DRM_MODE_CONNECTOR_HDMIA;
        connector.modes = vec![modeinfo_for_size(self.screen.0, self.screen.1)];
        Ok(())
    }

    fn create_dumb_buffer(&mut self, width: u32, height: u32) -> (Self::Buffer, u32) {
        // With flip a screen-sized buffer (the console's, Orbital's
        // framebuffer) is copied from, so it lives in cached memory; smaller
        // ones (the cursor, overlay windows) are scanned out directly.
        if self.flip.is_some() && width >= self.screen.0 && height >= self.screen.1 {
            return (Vc4Buffer::normal(width as usize, height as usize), width * 4);
        }
        (Vc4Buffer::new(width as usize, height as usize), width * 4)
    }

    fn map_dumb_buffer(&mut self, buffer: &Self::Buffer) -> *mut u8 {
        buffer.ptr.as_ptr().cast::<u8>()
    }

    fn create_framebuffer(&mut self, _buffer: &Self::Buffer) -> Self::Framebuffer {}

    fn set_crtc(
        &mut self,
        _objects: &KmsObjects<Self>,
        crtc: &KmsCrtc<Self>,
        state: KmsCrtcState<Self>,
        _connector_ids: &[KmsObjectId],
    ) -> syscall::Result<()> {
        let blanked = state.mode.is_none();
        if blanked != self.blanked {
            self.blanked = blanked;
            self.update();
        }
        *crtc.state.lock().unwrap() = state;
        Ok(())
    }

    /// Without flip, damage needs nothing: the HVS shows the buffer
    /// itself. With flip, damage on the primary plane is copied and shown
    /// (flip_primary). A new buffer, a moved cursor or a plane turned off
    /// gives a new display list.
    fn set_plane(
        &mut self,
        _objects: &KmsObjects<Self>,
        plane: &KmsPlane<Self>,
        new_plane_state: KmsPlaneState<Self>,
        damage: Option<Damage>,
    ) -> syscall::Result<()> {
        let cursor = plane.driver_data.cursor;
        let overlay = plane.driver_data.overlay;
        if let Some(index) = overlay {
            let rect = &new_plane_state.crtc_rect;
            crate::trace::event("overlay", (rect.x.max(0) as u32, rect.y.max(0) as u32, index as u32, new_plane_state.fb.is_some() as u32), 0);
        } else if cursor {
            let rect = &new_plane_state.crtc_rect;
            crate::trace::event("cursor", (rect.x.max(0) as u32, rect.y.max(0) as u32, 0, 0), 0);
        } else if let Some(d) = damage {
            crate::trace::event("damage", (d.x, d.y, d.width, d.height), 0);
        } else {
            crate::trace::event("damage", (0, 0, 0, 0), 0);
        }
        let shown = match (&new_plane_state.fb, new_plane_state.crtc_id) {
            (Some(fb), Some(_)) if is_yuv(fb.pixel_format as u32) => {
                if overlay.is_none() {
                    println!("vc4d: YUV frames only on overlay planes");
                    return Err(syscall::Error::new(syscall::EINVAL));
                }
                match self.place_yuv(fb, &new_plane_state.src_rect, &new_plane_state.crtc_rect) {
                    Ok(shown) => shown,
                    Err(why) => {
                        println!("vc4d: YUV frame {}x{} refused: {why}", fb.width, fb.height);
                        return Err(syscall::Error::new(syscall::EINVAL));
                    }
                }
            }
            (Some(fb), Some(_)) if cursor => {
                // Orbital gives the pointer's position; the image's top
                // left corner is the hotspot away from it.
                let (hot_x, hot_y) = new_plane_state.hotspot.unwrap_or((0, 0));
                let rect = &new_plane_state.crtc_rect;
                self.place(fb, rect.x - hot_x, rect.y - hot_y, true)
            }
            (Some(fb), Some(_)) if overlay.is_some() => {
                let rect = &new_plane_state.crtc_rect;
                let shown = self.place(fb, rect.x, rect.y, true);
                if self.log_lists {
                    println!(
                        "vc4d: overlay {}: at {},{} fb {}x{} dma {} -> {}",
                        overlay.unwrap_or(0), rect.x, rect.y, fb.width, fb.height,
                        fb.buffer.dma.is_some(), if shown.is_some() { "shown" } else { "refused" }
                    );
                }
                match shown {
                    Some(shown) => Some(shown),
                    // Not in contiguous memory (or off screen): the client
                    // has to draw the window itself.
                    None => return Err(syscall::Error::new(syscall::EINVAL)),
                }
            }
            (Some(fb), Some(_)) if self.flip.is_some() => self.flip_primary(fb, damage),
            (Some(fb), Some(_)) => self.place(fb, 0, 0, false),
            _ => None,
        };
        let old = match overlay {
            Some(index) => &mut self.overlays[index],
            None if cursor => &mut self.cursor,
            None => &mut self.primary,
        };
        let changed = old.as_ref().map(|s| s.plane) != shown.as_ref().map(|s| s.plane);
        let hidden = shown.is_none();
        *old = shown;
        // A compositor hides an overlay after drawing its window into the
        // primary plane; with that primary frame still waiting, the overlay
        // goes with the frame's list, else the window would vanish for a
        // frame.
        if changed && !(overlay.is_some() && hidden && self.flip_pending()) {
            self.flipped();
        }
        *plane.state.lock().unwrap() = new_plane_state;
        Ok(())
    }
}

/// A dumb buffer: in DMA memory (physically contiguous, so the HVS can
/// read it), else in normal memory, which cannot be shown.
pub struct Vc4Buffer {
    width: usize,
    height: usize,
    ptr: NonNull<[u32]>,
    dma: Option<Dma<[u32]>>,
}

// The buffer's memory stays mapped as long as it lives; the watch thread
// only reads it for screenshots.
unsafe impl Send for Vc4Buffer {}
unsafe impl Sync for Vc4Buffer {}

impl fmt::Debug for Vc4Buffer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Vc4Buffer")
            .field("width", &self.width)
            .field("height", &self.height)
            .field("dma", &self.dma.is_some())
            .finish()
    }
}

impl Vc4Buffer {
    fn new(width: usize, height: usize) -> Vc4Buffer {
        match Dma::<[u32]>::zeroed_slice(width * height) {
            Ok(dma) => {
                let mut dma = unsafe { dma.assume_init() };
                // Screen-sized buffers only: where they lie, to compare with
                // what an importer (v3d21d, redox-rpi#1113) finds.
                if width * height * 4 >= 1 << 20 {
                    println!("vc4d: dumb buffer {width}x{height} in contiguous memory at {:#x}", dma.physical());
                }
                let ptr = NonNull::from(&mut *dma);
                Vc4Buffer { width, height, ptr, dma: Some(dma) }
            }
            Err(err) => {
                println!("vc4d: dumb buffer {width}x{height} in normal memory: {err}");
                Self::normal(width, height)
            }
        }
    }

    /// A buffer in normal (cached) memory, which the HVS cannot show.
    fn normal(width: usize, height: usize) -> Vc4Buffer {
        let len = width * height;
        let layout = Self::layout(len);
        let ptr = unsafe { alloc::alloc_zeroed(layout) };
        // Back every page now: the buffer can be shared (a PRIME fd for the
        // V3D, a client's mapping), and pages nobody touched yet could end
        // up as different frames in different mappings (G4, pi-tests Test 642).
        if !ptr.is_null() {
            for page in (0..layout.size()).step_by(PAGE_SIZE) {
                unsafe { ptr.add(page).write_volatile(0) };
            }
        }
        let ptr = ptr::slice_from_raw_parts_mut(ptr.cast(), len);
        let ptr = NonNull::new(ptr).unwrap_or_else(|| alloc::handle_alloc_error(layout));
        Vc4Buffer { width, height, ptr, dma: None }
    }

    fn layout(len: usize) -> Layout {
        Layout::array::<u32>(len).unwrap().align_to(PAGE_SIZE).unwrap()
    }
}

impl Drop for Vc4Buffer {
    fn drop(&mut self) {
        if self.dma.is_none() {
            let layout = Self::layout(self.ptr.len());
            unsafe { alloc::dealloc(self.ptr.as_ptr().cast(), layout) };
        }
    }
}

impl Buffer for Vc4Buffer {
    fn size(&self) -> usize {
        self.width * self.height * 4
    }
}
