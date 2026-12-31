// SPDX-License-Identifier: GPL-2.0-only
//
// The binary interface of v3d21d (redox-rpi#664 step 3b): the vc4 ioctls of
// Linux (include/uapi/drm/vc4_drm.h, v6.12) as Redox carries DRM ioctls,
// the same way v3dd does for the V3D 4.2 of the BCM2711 (v3d/uapi.rs): a
// scheme call with the DRM function number (DRM_COMMAND_BASE 0x40 + the
// vc4 number) in metadata[0], and as payload the struct without its
// pointer fields, followed by the arrays those pointers point to, in the
// order of the pointers.
//
// SUBMIT_CL carries Linux's three streams: the bin control list (BO
// indices, GEM_HANDLES; cl.rs), the shader record stream and the uniform
// stream. For each GL_SHADER_STATE packet of the bin list, in order, the
// shader record stream holds the BO indices of its relocations (fragment,
// vertex, coordinate shader, then one per attribute array), then the
// record as V3D reads it, with offsets into those BOs where V3D wants
// addresses (vc4_validate.c validate_gl_shader_rec()). The uniform stream
// holds each record's fragment, vertex and coordinate shader uniforms, in
// that order, as many as each shader's check counted. Textures are not
// supported, so no texture handles precede them. NV shader state is not
// part of Linux's interface either.
//
// This file turns those streams into cl.rs's records (the daemon) and back
// (the client, v3d21client).

use super::cl::{GL_ATTR_BYTES, GL_REC_BYTES, GlAttr, GlShaderRec};
use super::qpu::{Kind, ShaderInfo};

/// Core DRM: GEM_CLOSE (struct drm_gem_close: handle, pad).
// Core DRM ioctls, so libdrm (drmGetVersion, drmGetCap) and Mesa's
// loader see a "vc4" device (Mesa stage a, redox-rpi#664).
pub const VERSION: u64 = 0x00;
pub const GET_CAP: u64 = 0x0C;
pub const GEM_CLOSE: u64 = 0x09;
/// PRIME_FD_TO_HANDLE: with both fds on the display scheme (the check of
/// a PRIME fd), or with no payload, the handle of the last fd sent.
pub const PRIME_FD_TO_HANDLE: u64 = 0x2E;
pub const SUBMIT_CL: u64 = 0x40;
pub const WAIT_SEQNO: u64 = 0x41;
pub const WAIT_BO: u64 = 0x42;
pub const CREATE_BO: u64 = 0x43;
pub const MMAP_BO: u64 = 0x44;
pub const CREATE_SHADER_BO: u64 = 0x45;
pub const GET_PARAM: u64 = 0x47;

/// enum drm_vc4_param.
pub const PARAM_V3D_IDENT0: u32 = 0;
pub const PARAM_V3D_IDENT1: u32 = 1;
pub const PARAM_V3D_IDENT2: u32 = 2;
pub const PARAM_SUPPORTS_BRANCHES: u32 = 3;
pub const PARAM_SUPPORTS_ETC1: u32 = 4;
pub const PARAM_SUPPORTS_THREADED_FS: u32 = 5;
pub const PARAM_SUPPORTS_FIXED_RCL_ORDER: u32 = 6;
pub const PARAM_SUPPORTS_MADVISE: u32 = 7;
pub const PARAM_SUPPORTS_PERFMON: u32 = 8;

/// VC4_SUBMIT_CL_*.
pub const SUBMIT_USE_CLEAR_COLOR: u32 = 1 << 0;
pub const SUBMIT_FIXED_RCL_ORDER: u32 = 1 << 1;
pub const SUBMIT_RCL_ORDER_INCREASING_X: u32 = 1 << 2;
pub const SUBMIT_RCL_ORDER_INCREASING_Y: u32 = 1 << 3;

/// An unused render surface (struct drm_vc4_submit_rcl_surface hindex).
pub const NO_SURFACE: u32 = !0;

/// Bytes of struct drm_vc4_submit_cl without its four pointers.
pub const SUBMIT_CL_BYTES: usize = 144;
/// Where SUBMIT_CL answers the job's sequence number.
pub const SUBMIT_CL_SEQNO_AT: usize = 120;
/// CREATE_SHADER_BO: size, flags, handle, pad; then the code.
pub const CREATE_SHADER_BO_BYTES: usize = 16;

/// struct drm_vc4_submit_rcl_surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Surface {
    pub hindex: u32,
    pub offset: u32,
    pub bits: u16,
    pub flags: u16,
}

impl Default for Surface {
    fn default() -> Self {
        Surface { hindex: NO_SURFACE, offset: 0, bits: 0, flags: 0 }
    }
}

/// struct drm_vc4_submit_cl, its arrays apart.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SubmitCl {
    pub bin_cl: Vec<u8>,
    pub shader_rec: Vec<u8>,
    pub shader_rec_count: u32,
    pub uniforms: Vec<u8>,
    pub bo_handles: Vec<u32>,
    pub width: u16,
    pub height: u16,
    pub min_x_tile: u8,
    pub min_y_tile: u8,
    pub max_x_tile: u8,
    pub max_y_tile: u8,
    pub color_read: Surface,
    pub color_write: Surface,
    pub zs_read: Surface,
    pub zs_write: Surface,
    pub msaa_color_write: Surface,
    pub msaa_zs_write: Surface,
    pub clear_color: [u32; 2],
    pub clear_z: u32,
    pub clear_s: u8,
    pub flags: u32,
    pub seqno: u64,
    pub perfmonid: u32,
    pub in_sync: u32,
    pub out_sync: u32,
}

fn u16_at(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}
pub fn u32_at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(b[at..at + 4].try_into().unwrap())
}
pub fn u64_at(b: &[u8], at: usize) -> u64 {
    u64::from_le_bytes(b[at..at + 8].try_into().unwrap())
}

impl SubmitCl {
    const SURFACES_AT: usize = 28;

    fn surfaces(&self) -> [&Surface; 6] {
        [&self.color_read, &self.color_write, &self.zs_read, &self.zs_write, &self.msaa_color_write, &self.msaa_zs_write]
    }

    /// The wire form: the fixed part, then bin list, shader records,
    /// uniforms and BO handles.
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut b = Vec::with_capacity(SUBMIT_CL_BYTES + self.bin_cl.len() + self.shader_rec.len() + self.uniforms.len() + 4 * self.bo_handles.len());
        for v in [self.bin_cl.len(), self.shader_rec.len()] {
            b.extend_from_slice(&(v as u32).to_le_bytes());
        }
        b.extend_from_slice(&self.shader_rec_count.to_le_bytes());
        b.extend_from_slice(&(self.uniforms.len() as u32).to_le_bytes());
        b.extend_from_slice(&(self.bo_handles.len() as u32).to_le_bytes());
        b.extend_from_slice(&self.width.to_le_bytes());
        b.extend_from_slice(&self.height.to_le_bytes());
        b.extend_from_slice(&[self.min_x_tile, self.min_y_tile, self.max_x_tile, self.max_y_tile]);
        for s in self.surfaces() {
            b.extend_from_slice(&s.hindex.to_le_bytes());
            b.extend_from_slice(&s.offset.to_le_bytes());
            b.extend_from_slice(&s.bits.to_le_bytes());
            b.extend_from_slice(&s.flags.to_le_bytes());
        }
        for v in [self.clear_color[0], self.clear_color[1], self.clear_z] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        b.extend_from_slice(&[self.clear_s, 0, 0, 0]);
        b.extend_from_slice(&self.flags.to_le_bytes());
        b.extend_from_slice(&self.seqno.to_le_bytes());
        for v in [self.perfmonid, self.in_sync, self.out_sync, 0] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        debug_assert_eq!(b.len(), SUBMIT_CL_BYTES);
        b.extend_from_slice(&self.bin_cl);
        b.extend_from_slice(&self.shader_rec);
        b.extend_from_slice(&self.uniforms);
        for h in &self.bo_handles {
            b.extend_from_slice(&h.to_le_bytes());
        }
        b
    }

    /// Reads the wire form; the payload must hold exactly the fixed part
    /// and the four arrays.
    pub fn parse(b: &[u8]) -> Result<SubmitCl, String> {
        if b.len() < SUBMIT_CL_BYTES {
            return Err(format!("{} bytes, the fixed part is {SUBMIT_CL_BYTES}", b.len()));
        }
        let (bin, recs, unifs, handles) = (u32_at(b, 0) as usize, u32_at(b, 4) as usize, u32_at(b, 12) as usize, u32_at(b, 16) as usize);
        let want = [bin, recs, unifs, handles.saturating_mul(4)].iter().try_fold(SUBMIT_CL_BYTES, |sum, n| sum.checked_add(*n));
        if want != Some(b.len()) {
            return Err(format!(
                "{} bytes, the sizes ask for {SUBMIT_CL_BYTES} + bin list {bin} + shader records {recs} + uniforms {unifs} + {handles} handles",
                b.len()
            ));
        }
        let surface = |n: usize| {
            let at = Self::SURFACES_AT + 12 * n;
            Surface { hindex: u32_at(b, at), offset: u32_at(b, at + 4), bits: u16_at(b, at + 8), flags: u16_at(b, at + 10) }
        };
        let mut at = SUBMIT_CL_BYTES;
        let mut take = |n: usize| {
            at += n;
            b[at - n..at].to_vec()
        };
        let (bin_cl, shader_rec, uniforms, raw) = (take(bin), take(recs), take(unifs), take(handles * 4));
        Ok(SubmitCl {
            bin_cl,
            shader_rec,
            shader_rec_count: u32_at(b, 8),
            uniforms,
            bo_handles: raw.chunks_exact(4).map(|h| u32_at(h, 0)).collect(),
            width: u16_at(b, 20),
            height: u16_at(b, 22),
            min_x_tile: b[24],
            min_y_tile: b[25],
            max_x_tile: b[26],
            max_y_tile: b[27],
            color_read: surface(0),
            color_write: surface(1),
            zs_read: surface(2),
            zs_write: surface(3),
            msaa_color_write: surface(4),
            msaa_zs_write: surface(5),
            clear_color: [u32_at(b, 100), u32_at(b, 104)],
            clear_z: u32_at(b, 108),
            clear_s: b[112],
            flags: u32_at(b, 116),
            seqno: u64_at(b, SUBMIT_CL_SEQNO_AT),
            perfmonid: u32_at(b, 128),
            in_sync: u32_at(b, 132),
            out_sync: u32_at(b, 136),
        })
    }
}

/// Field offsets in a GL shader record (VideoCore IV 3D reference, table
/// 45).
const REC_FS_CODE: usize = 4;
const REC_VS_CODE: usize = 16;
const REC_CS_CODE: usize = 28;

/// Cuts Linux's shader record and uniform streams into GL records, one per
/// GL_SHADER_STATE packet (`states`: their low four bits, from
/// cl::gl_shader_states()). `uniforms_of(bo index, kind)` answers how many
/// uniforms that BO's shader reads when it passed the check for `kind`.
/// Relocations stay BO indices; cl::validate() checks them.
pub fn gl_recs_from_streams(
    states: &[u32],
    stream: &[u8],
    uniforms: &[u8],
    shader_of: &dyn Fn(u32, Kind) -> Result<ShaderInfo, String>,
) -> Result<Vec<GlShaderRec>, String> {
    let mut recs = Vec::with_capacity(states.len());
    let (mut at, mut unif_at) = (0usize, 0usize);
    for (i, &low) in states.iter().enumerate() {
        let err = |what: String| format!("GL shader record {i}: {what}");
        if low & 8 != 0 {
            return Err(err("extended shader records are not supported".into()));
        }
        let attrs = match low & 7 {
            0 => 8,
            n => n as usize,
        };
        let relocs = 3 + attrs;
        let size = GL_REC_BYTES as usize + GL_ATTR_BYTES as usize * attrs;
        let Some(r) = stream.get(at..at + 4 * relocs + size) else {
            return Err(err(format!(
                "{relocs} relocations and {size} bytes from stream byte {at}, the stream has {} bytes",
                stream.len()
            )));
        };
        at += 4 * relocs + size;
        let reloc = |n: usize| u32_at(r, 4 * n);
        let p = &r[4 * relocs..];
        for (o, what) in [(REC_FS_CODE, "fragment"), (REC_VS_CODE, "vertex"), (REC_CS_CODE, "coordinate")] {
            if u32_at(p, o) != 0 {
                return Err(err(format!("the {what} shader is at offset {}, shaders start at 0 of their BO", u32_at(p, o))));
            }
        }
        // Linux's uniform stream: for each shader the texture BO index of
        // each sample, then the uniforms.
        let mut take = |bo: u32, kind: Kind, what: &str| -> Result<(Vec<u32>, Vec<u32>), String> {
            let info = shader_of(bo, kind).map_err(|why| err(format!("{what} shader BO {bo}: {why}")))?;
            let (t, n) = (info.samples().len(), info.uniforms as usize);
            let Some(u) = uniforms.get(unif_at..unif_at + 4 * (t + n)) else {
                return Err(err(format!(
                    "{what} shader samples {t} textures and reads {n} uniforms, the uniform stream has {} bytes left",
                    uniforms.len().saturating_sub(unif_at)
                )));
            };
            unif_at += 4 * (t + n);
            let words: Vec<u32> = u.chunks_exact(4).map(|w| u32_at(w, 0)).collect();
            Ok((words[..t].to_vec(), words[t..].to_vec()))
        };
        let (fs_textures, fs_uniforms) = take(reloc(0), Kind::Fragment, "fragment")?;
        let (vs_textures, vs_uniforms) = take(reloc(1), Kind::Vertex, "vertex")?;
        let (cs_textures, cs_uniforms) = take(reloc(2), Kind::Vertex, "coordinate")?;
        recs.push(GlShaderRec {
            flags: u16_at(p, 0),
            fs_varyings: p[3],
            fs_bo: reloc(0),
            fs_uniforms,
            fs_textures,
            vs_textures,
            cs_textures,
            vs_bo: reloc(1),
            vs_uniforms,
            vs_attrs: p[14],
            cs_bo: reloc(2),
            cs_uniforms,
            cs_attrs: p[26],
            attrs: (0..attrs)
                .map(|k| {
                    let a = &p[GL_REC_BYTES as usize + GL_ATTR_BYTES as usize * k..];
                    GlAttr {
                        bo: reloc(3 + k),
                        offset: u32_at(a, 0),
                        size: a[4].wrapping_add(1),
                        stride: a[5],
                        vs_vpm_offset: a[6],
                        cs_vpm_offset: a[7],
                    }
                })
                .collect(),
        });
    }
    if at != stream.len() {
        return Err(format!("{} bytes of the shader record stream are left over", stream.len() - at));
    }
    Ok(recs)
}

/// The client's side: appends a GL record to Linux's shader record and
/// uniform streams. The totals of the attributes each shader reads are
/// computed as cl.rs's check does.
pub fn gl_rec_to_streams(rec: &GlShaderRec, stream: &mut Vec<u8>, uniforms: &mut Vec<u8>) {
    for bo in [rec.fs_bo, rec.vs_bo, rec.cs_bo].into_iter().chain(rec.attrs.iter().map(|a| a.bo)) {
        stream.extend_from_slice(&bo.to_le_bytes());
    }
    let total = |select: u8| -> u8 {
        rec.attrs.iter().enumerate().filter(|(k, _)| select & (1 << k) != 0).map(|(_, a)| u32::from(a.size).next_multiple_of(4)).sum::<u32>() as u8
    };
    stream.extend_from_slice(&rec.flags.to_le_bytes());
    stream.push(rec.fs_uniforms.len() as u8);
    stream.push(rec.fs_varyings);
    stream.extend_from_slice(&[0; 8]);
    for (count, select) in [(rec.vs_uniforms.len(), rec.vs_attrs), (rec.cs_uniforms.len(), rec.cs_attrs)] {
        stream.extend_from_slice(&(count as u16).to_le_bytes());
        stream.push(select);
        stream.push(total(select));
        stream.extend_from_slice(&[0; 8]);
    }
    for a in &rec.attrs {
        stream.extend_from_slice(&a.offset.to_le_bytes());
        stream.extend_from_slice(&[a.size - 1, a.stride, a.vs_vpm_offset, a.cs_vpm_offset]);
    }
    for (textures, list) in [(&rec.fs_textures, &rec.fs_uniforms), (&rec.vs_textures, &rec.vs_uniforms), (&rec.cs_textures, &rec.cs_uniforms)] {
        for u in textures.iter().chain(list) {
            uniforms.extend_from_slice(&u.to_le_bytes());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cl::gl_triangle_rec;

    fn counts(bo: u32, kind: Kind) -> Result<ShaderInfo, String> {
        // BOs of the step 3a triangle: 0 fs (1 uniform), 3 vs, 4 cs.
        let code = match (bo, kind) {
            (0, Kind::Fragment) => crate::qpu::bytes(&crate::qpu::FLAT_COLOUR),
            (3 | 4, Kind::Vertex) => crate::qpu::bytes(&crate::qpu::pass_through(4)),
            _ => return Err("no checked shader of that kind".into()),
        };
        crate::qpu::validate_kind(&code, kind)
    }

    #[test]
    fn version_answer() {
        // libdrm asks twice: lengths 0 first, then buffers that size.
        let mut p = vec![0u8; VERSION_BYTES];
        assert_eq!(version(&mut p), Some(()));
        assert_eq!(u64_at(&p, 16), 3);
        let mut p = vec![0u8; VERSION_BYTES + 3 + 8 + 21];
        p[16..24].copy_from_slice(&3u64.to_le_bytes());
        p[24..32].copy_from_slice(&8u64.to_le_bytes());
        p[32..40].copy_from_slice(&21u64.to_le_bytes());
        assert_eq!(version(&mut p), Some(()));
        assert_eq!(&p[40..43], b"vc4");
        assert_eq!(&p[43..51], b"20140616");
        // Buffers that do not add up are refused.
        let mut p = vec![0u8; VERSION_BYTES + 2];
        assert_eq!(version(&mut p), None);
    }

    #[test]
    fn gl_record_round_trip() {
        let rec = gl_triangle_rec(0, 3, 4, 2, 0xff00_ff00);
        let (mut stream, mut unifs) = (Vec::new(), Vec::new());
        gl_rec_to_streams(&rec, &mut stream, &mut unifs);
        gl_rec_to_streams(&rec, &mut stream, &mut unifs);
        assert_eq!(stream.len(), 2 * (4 * 5 + 36 + 16));
        assert_eq!(unifs, [0xff00_ff00u32.to_le_bytes(), 0xff00_ff00u32.to_le_bytes()].concat());
        let back = gl_recs_from_streams(&[2, 2], &stream, &unifs, &counts).unwrap();
        assert_eq!(back.len(), 2);
        let b = &back[1];
        assert_eq!((b.flags, b.fs_varyings, b.fs_bo, b.vs_bo, b.cs_bo, b.vs_attrs, b.cs_attrs), (rec.flags, 0, 0, 3, 4, rec.vs_attrs, rec.cs_attrs));
        assert_eq!((&b.fs_uniforms, &b.vs_uniforms, &b.cs_uniforms), (&rec.fs_uniforms, &rec.vs_uniforms, &rec.cs_uniforms));
        for (x, y) in b.attrs.iter().zip(&rec.attrs) {
            assert_eq!((x.bo, x.offset, x.size, x.stride, x.vs_vpm_offset, x.cs_vpm_offset), (y.bo, y.offset, y.size, y.stride, y.vs_vpm_offset, y.cs_vpm_offset));
        }
    }

    #[test]
    fn gl_record_streams_are_checked() {
        let rec = gl_triangle_rec(0, 3, 4, 2, 0xff00_ff00);
        let (mut stream, mut unifs) = (Vec::new(), Vec::new());
        gl_rec_to_streams(&rec, &mut stream, &mut unifs);
        let e = |s: &[u8], u: &[u8], states: &[u32]| gl_recs_from_streams(states, s, u, &counts).unwrap_err();
        assert!(e(&stream[..stream.len() - 1], &unifs, &[2]).contains("the stream has"));
        assert!(e(&stream, &unifs, &[2, 2]).contains("GL shader record 1"));
        assert!(e(&[stream.clone(), vec![0]].concat(), &unifs, &[2]).contains("left over"));
        assert!(e(&stream, &unifs[..3], &[2]).contains("uniform stream"));
        assert!(e(&stream, &unifs, &[2 | 8]).contains("extended"));
        // A shader not at offset 0 of its BO.
        let mut moved = stream.clone();
        moved[20 + REC_VS_CODE] = 8;
        assert!(e(&moved, &unifs, &[2]).contains("offset 8"));
        // The vertex shader BO is the fragment shader: no Vertex check.
        let mut swapped = stream.clone();
        swapped[4] = 0;
        assert!(e(&swapped, &unifs, &[2]).contains("vertex shader BO 0"));
    }

    #[test]
    fn submit_cl_round_trip() {
        let s = SubmitCl {
            bin_cl: vec![1, 2, 3],
            shader_rec: vec![4; 5],
            shader_rec_count: 1,
            uniforms: vec![6; 8],
            bo_handles: vec![7, 8, 9],
            width: 640,
            height: 480,
            max_x_tile: 9,
            max_y_tile: 7,
            color_write: Surface { hindex: 2, offset: 64, bits: 4, flags: 0 },
            clear_color: [0xff00_00ff, 0xff00_00ff],
            flags: SUBMIT_USE_CLEAR_COLOR,
            seqno: 0x1234_5678_9abc,
            ..Default::default()
        };
        let b = s.to_bytes();
        assert_eq!(b.len(), SUBMIT_CL_BYTES + 3 + 5 + 8 + 12);
        assert_eq!(u64_at(&b, SUBMIT_CL_SEQNO_AT), 0x1234_5678_9abc);
        assert_eq!(SubmitCl::parse(&b).unwrap(), s);
        assert!(SubmitCl::parse(&b[..b.len() - 1]).unwrap_err().contains("the sizes ask for"));
        assert!(SubmitCl::parse(&[b.clone(), vec![0]].concat()).is_err());
        assert!(SubmitCl::parse(&b[..100]).is_err());
    }
}

/// The device as Linux's vc4 driver names it (vc4_drv.c).
pub const DRIVER_NAME: &str = "vc4";
pub const DRIVER_DATE: &str = "20140616";
pub const DRIVER_DESC: &str = "Broadcom VC4 graphics";
/// struct drm_version on the wire: three i32 versions and a pad, the
/// three lengths (u64), then the name, date and description buffers,
/// each as long as its length said on the way in.
pub const VERSION_BYTES: usize = 40;
/// DRM_CAP_PRIME, DRM_CAP_SYNCOBJ, DRM_CAP_SYNCOBJ_TIMELINE.
pub const CAP_PRIME: u64 = 0x5;
/// DRM_PRIME_CAP_IMPORT: v3d21d imports vc4d's buffers, exports none.
pub const PRIME_CAP_IMPORT: u64 = 1;
pub const CAP_SYNCOBJ: u64 = 0x13;
pub const CAP_SYNCOBJ_TIMELINE: u64 = 0x14;

/// The answer to DRM_IOCTL_VERSION in `p` (its wire form). None if the
/// buffers do not add up to the payload.
pub fn version(p: &mut [u8]) -> Option<()> {
    let fixed = p.get(..VERSION_BYTES)?;
    let lens = [u64_at(fixed, 16), u64_at(fixed, 24), u64_at(fixed, 32)];
    let texts = [DRIVER_NAME, DRIVER_DATE, DRIVER_DESC];
    let mut at = VERSION_BYTES;
    for (len, text) in lens.iter().zip(texts) {
        let len = usize::try_from(*len).ok()?;
        let buf = p.get_mut(at..at.checked_add(len)?)?;
        let n = len.min(text.len());
        buf[..n].copy_from_slice(&text.as_bytes()[..n]);
        at += len;
    }
    if at != p.len() {
        return None;
    }
    // Version 0.0.0, as Linux's vc4.
    p[..12].fill(0);
    for (i, text) in texts.iter().enumerate() {
        p[16 + i * 8..24 + i * 8].copy_from_slice(&(text.len() as u64).to_le_bytes());
    }
    Some(())
}
