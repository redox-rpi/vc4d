// SPDX-License-Identifier: GPL-2.0-only
//
// Screenshots of what vc4d shows, for checks without a person. Redox lets
// no program map RAM by its physical address (vc4shot got "Operation not
// permitted" on the Pi, row 256), so vc4d itself writes the picture from
// the buffers it shows: `vc4shot` (or `touch /tmp/vc4shot.request`) asks,
// and the watch thread writes /tmp/vc4shot.ppm within a few seconds.
//
// Our own code, not translated from Linux.

use std::fs;
use std::io::Write;
use std::sync::{Arc, Mutex};

use crate::adapter::Vc4Buffer;
use crate::hvs::{Chroma, Matrix, Plane, Yuv};

pub const REQUEST: &str = "/tmp/vc4shot.request";
pub const PICTURE: &str = "/tmp/vc4shot.ppm";

/// A plane vc4d shows, with the address of its first visible pixel in
/// vc4d's memory.
#[derive(Clone, Debug)]
pub struct ShotPlane {
    pub plane: Plane,
    pub pixels: *const u8,
    /// Keeps the buffer alive while the picture is written.
    pub _buffer: Arc<Vc4Buffer>,
}

// The pixels belong to the buffer that `_buffer` keeps alive.
unsafe impl Send for ShotPlane {}

/// The planes of the current display list, bottom first.
pub type Shown = Arc<Mutex<Vec<ShotPlane>>>;

/// The clients' screen size; a mode change changes it.
pub type Screen = Arc<Mutex<(u32, u32)>>;

/// A YUV plane's pixels in normal memory. The display buffer is uncached:
/// reading it byte by byte took over a minute for one 720p frame on the 3B+.
struct YuvCopy {
    plane: Plane,
    matrix: Matrix,
    luma: Vec<u8>,
    cb: Vec<u8>,
    cr: Vec<u8>,
}

impl YuvCopy {
    /// # Safety
    /// The plane's colour planes must be in the same buffer as its luma
    /// (Vc4Adapter::place_yuv), which `shot` keeps alive.
    unsafe fn new(shot: &ShotPlane, yuv: Yuv) -> Self {
        let plane = shot.plane;
        let (w, h) = (plane.width as usize, plane.height as usize);
        let rows = |bus: u32, pitch: u32, width: usize, height: usize| {
            let mut out = vec![0u8; width * height];
            let start = unsafe { shot.pixels.offset(bus as isize - plane.bus as isize) };
            for (y, row) in out.chunks_exact_mut(width).enumerate() {
                unsafe { start.add(y * pitch as usize).copy_to_nonoverlapping(row.as_mut_ptr(), width) };
            }
            out
        };
        let luma = rows(plane.bus, plane.pitch, w, h);
        let (cb, cr) = match yuv.chroma {
            Chroma::Planar { cb, cr, pitch } => (rows(cb, pitch, w / 2, h / 2), rows(cr, pitch, w / 2, h / 2)),
            Chroma::Interleaved { cbcr, pitch } => {
                let pairs = rows(cbcr, pitch, w, h / 2);
                (pairs.iter().step_by(2).copied().collect(), pairs.iter().skip(1).step_by(2).copied().collect())
            }
        };
        Self { plane, matrix: yuv.matrix, luma, cb, cr }
    }

    /// One pixel as red, green, blue.
    fn pixel(&self, x: usize, y: usize) -> [u8; 3] {
        let width = self.plane.width as usize;
        let colour = y / 2 * (width / 2) + x / 2;
        let l = 1.164 * (f32::from(self.luma[y * width + x]) - 16.0);
        let cb = f32::from(self.cb[colour]) - 128.0;
        let cr = f32::from(self.cr[colour]) - 128.0;
        let rgb = match self.matrix {
            Matrix::Bt601 => [l + 1.596 * cr, l - 0.392 * cb - 0.813 * cr, l + 2.017 * cb],
            Matrix::Bt709 => [l + 1.793 * cr, l - 0.213 * cb - 0.533 * cr, l + 2.112 * cb],
        };
        rgb.map(|c| (c + 0.5) as u8)
    }
}

/// Writes the planes, composed (per-pixel alpha where the plane has it),
/// as a PPM picture of the screen's size.
pub fn write(path: &str, width: usize, height: usize, planes: &[ShotPlane]) -> std::io::Result<()> {
    let mut rgb = vec![0u8; width * height * 3];
    for shot in planes {
        let p = shot.plane;
        let (shown_w, shown_h) = p.shown_size();
        let yuv = p.yuv.map(|yuv| unsafe { YuvCopy::new(shot, yuv) });
        for row in 0..(shown_h as usize).min(height.saturating_sub(p.y as usize)) {
            let y = p.y as usize + row;
            for col in 0..(shown_w as usize).min(width.saturating_sub(p.x as usize)) {
                let x = p.x as usize + col;
                // The nearest source pixel; the HVS filters a scaled plane.
                let sx = col * p.width as usize / shown_w as usize;
                let sy = row * p.height as usize / shown_h as usize;
                let (src, alpha) = match &yuv {
                    Some(yuv) => (yuv.pixel(sx, sy), 255),
                    None => {
                        let at = sy * p.pitch as usize + sx * 4;
                        let pixel = unsafe { shot.pixels.add(at).cast::<u32>().read_unaligned() };
                        ([(pixel >> 16) as u8, (pixel >> 8) as u8, pixel as u8], if p.alpha { pixel >> 24 } else { 255 })
                    }
                };
                let dst = &mut rgb[(y * width + x) * 3..][..3];
                for c in 0..3 {
                    dst[c] = ((u32::from(src[c]) * alpha + u32::from(dst[c]) * (255 - alpha)) / 255) as u8;
                }
            }
        }
    }
    let mut file = fs::File::create(path)?;
    write!(file, "P6\n{width} {height}\n255\n")?;
    file.write_all(&rgb)
}

/// Answers a request if there is one; called by the watch thread.
pub fn serve(shown: &Shown, screen: &Screen) {
    if fs::remove_file(REQUEST).is_err() {
        return;
    }
    let planes = shown.lock().unwrap().clone();
    let (width, height) = *screen.lock().unwrap();
    let (width, height) = (width as usize, height as usize);
    match write(PICTURE, width, height, &planes) {
        Ok(()) => println!("vc4d: shot: wrote {PICTURE} ({width}x{height}, {} planes)", planes.len()),
        Err(err) => println!("vc4d: shot: cannot write {PICTURE}: {err}"),
    }
}
