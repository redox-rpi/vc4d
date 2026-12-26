// SPDX-License-Identifier: GPL-2.0-only
//
// Bin control list check for V3D 2.1 (redox-rpi#664 step 2), a subset of
// Linux v6.12 drivers/gpu/drm/vc4/vc4_validate.c, and the render control
// list the daemon builds itself (vc4_render_cl.c).
//
// V3D 2.1 has no MMU: whatever address a control list holds, the GPU
// reads or writes. So a client never writes an address. As in Linux:
// - The client's bin control list holds BO indices instead of addresses:
//   GEM_HANDLES (a pseudo packet, Linux's VC4_PACKET_GEM_HANDLES) names
//   the BO the next primitive list reads its indices from; NV_SHADER_STATE
//   holds the index of a shader record the client hands over separately.
// - The daemon copies the list packet by packet, with a table of allowed
//   packets and their sizes, and writes the real bus addresses into its
//   copy: tile allocation and tile state (its own memory), index BOs,
//   shader records (its own copies) with their shader, uniforms (its own
//   copy) and vertex BOs.
// - Bounds: every index read lies in its BO and is at most the packet's
//   maximum index; the vertices up to that index lie in the vertex BO; a
//   shader record names a shader BO that passed the shader check, with
//   exactly as many uniforms as the shader reads.
// - Branches, a second START_TILE_BINNING and every packet not in the
//   table are rejected; the list must end with a flush. Linux's lists end
//   with INCREMENT_SEMAPHORE and FLUSH, so the render list can wait for
//   the bin job; the daemon starts the render job only after the bin job
//   flushed, so it accepts that semaphore only right before the final
//   flush and drops it from its copy (step 3b).
//
// This subset knows the packets of a flat-shaded triangle with shaded
// vertices (NV_SHADER_STATE, "no vertex shading": the client gives
// screen coordinates, so no coordinate or vertex shader runs), and since
// step 3a GL shader state (validate_gl_shader_state(),
// validate_gl_shader_rec()): a GL shader record names a fragment, a vertex
// and a coordinate shader BO and up to 8 attribute arrays. The client
// hands the records over separately, as for NV; the n-th GL_SHADER_STATE
// packet uses the n-th GL record, and its low four bits (the attribute
// count, the extended-record bit) are the client's. Every attribute array
// is checked against the maximum index of each primitive drawn with it.

use super::qpu::{Kind, NO_PARAM, ShaderInfo};

// vc4_packet.h
pub const NOP: u8 = 1;
pub const FLUSH: u8 = 4;
pub const FLUSH_ALL: u8 = 5;
pub const START_TILE_BINNING: u8 = 6;
pub const INCREMENT_SEMAPHORE: u8 = 7;
pub const BRANCH: u8 = 16;
pub const BRANCH_TO_SUB_LIST: u8 = 17;
pub const STORE_MS_TILE_BUFFER: u8 = 24;
pub const STORE_MS_TILE_BUFFER_AND_EOF: u8 = 25;
pub const STORE_TILE_BUFFER_GENERAL: u8 = 28;
pub const LOAD_TILE_BUFFER_GENERAL: u8 = 29;
pub const INDEXED_PRIMITIVE_LIST: u8 = 32;
pub const GL_ARRAY_PRIMITIVE: u8 = 33;
pub const PRIMITIVE_LIST_FORMAT: u8 = 56;
pub const GL_SHADER_STATE: u8 = 64;
pub const NV_SHADER_STATE: u8 = 65;
pub const CONFIGURATION_BITS: u8 = 96;
pub const CLIP_WINDOW: u8 = 102;
pub const FLAT_SHADE_FLAGS: u8 = 97;
pub const POINT_SIZE: u8 = 98;
pub const LINE_WIDTH: u8 = 99;
pub const RHT_X_BOUNDARY: u8 = 100;
pub const DEPTH_OFFSET: u8 = 101;
pub const VIEWPORT_OFFSET: u8 = 103;
pub const Z_CLIPPING: u8 = 104;
pub const CLIPPER_XY_SCALING: u8 = 105;
pub const CLIPPER_Z_SCALING: u8 = 106;
pub const TILE_BINNING_MODE_CONFIG: u8 = 112;
pub const TILE_RENDERING_MODE_CONFIG: u8 = 113;
pub const CLEAR_COLORS: u8 = 114;
pub const TILE_COORDINATES: u8 = 115;
/// Linux's pseudo packet: the BOs the next packets use. Never reaches V3D.
pub const GEM_HANDLES: u8 = 254;

pub const LOADSTORE_TILE_BUFFER_NONE: u16 = 0;
pub const RENDER_CONFIG_FORMAT_BGR565_DITHERED: u16 = 0;
pub const RENDER_CONFIG_FORMAT_RGBA8888: u16 = 1 << 2;
pub const RENDER_CONFIG_FORMAT_BGR565: u16 = 2 << 2;
const RENDER_CONFIG_FORMAT_MASK: u16 = 3 << 2;
pub const RENDER_CONFIG_MEMORY_FORMAT_LINEAR: u16 = 0;
pub const RENDER_CONFIG_MEMORY_FORMAT_T: u16 = 1 << 6;
pub const RENDER_CONFIG_MEMORY_FORMAT_LT: u16 = 2 << 6;
const RENDER_CONFIG_MEMORY_FORMAT_MASK: u16 = 3 << 6;
// TILE_BINNING_MODE_CONFIG flags
const BIN_CONFIG_MS_MODE_4X: u8 = 1 << 0;
const BIN_CONFIG_TILE_BUFFER_64BIT: u8 = 1 << 1;
const BIN_CONFIG_AUTO_INIT_TSDA: u8 = 1 << 2;
const BIN_CONFIG_ALLOC_INIT_BLOCK_SIZE_32: u8 = 0 << 3;
const BIN_CONFIG_ALLOC_BLOCK_SIZE_128: u8 = 2 << 5;
// NV shader record flags: fragment shader single threaded, and the
// "enable clipping" bit Mesa sets for shaded vertices.
const NV_REC_SINGLE_THREAD: u8 = 1 << 0;
const NV_REC_CLIPPED: u8 = 1 << 2;
// GL shader record flags (the same two bits, 16 bits wide): bit 1, point
// size in the shaded vertex, is not supported.
const GL_REC_SINGLE_THREAD: u16 = 1 << 0;
const GL_REC_CLIPPED: u16 = 1 << 2;
/// GL_SHADER_STATE's low bits: attribute count (0 means 8), extended record.
const GL_STATE_COUNT_MASK: u32 = 0x7;
const GL_STATE_EXTENDED: u32 = 1 << 3;

/// 32-bit colour without multisampling: 64 x 64 pixel tiles.
pub const TILE: u32 = 64;
/// Tile state data per tile (vc4_validate.c).
pub const TILE_STATE_BYTES: u32 = 48;
/// The initial block per tile in the tile allocation memory, where the
/// render list branches to (VC4_BIN_CONFIG_ALLOC_INIT_BLOCK_SIZE_32).
pub const TILE_ALLOC_INIT_BYTES: u32 = 32;
/// The bytes of a shaded vertex before its varyings: X and Y (12.4 fixed
/// point), Z and 1/W.
pub const NV_VERTEX_BYTES: u32 = 12;
/// An NV shader record, as V3D reads it; 16-byte aligned.
pub const NV_REC_BYTES: u32 = 16;
/// A GL shader record without its attribute records, and one attribute
/// record (vc4_validate.c: 36 + 8 per attribute).
pub const GL_REC_BYTES: u32 = 36;
pub const GL_ATTR_BYTES: u32 = 8;

/// The packets this subset knows, with their size, opcode included.
fn packet_size(op: u8) -> Option<usize> {
    Some(match op {
        NOP | FLUSH | FLUSH_ALL | START_TILE_BINNING | INCREMENT_SEMAPHORE => 1,
        INDEXED_PRIMITIVE_LIST => 14,
        GL_ARRAY_PRIMITIVE => 10,
        PRIMITIVE_LIST_FORMAT => 2,
        NV_SHADER_STATE | GL_SHADER_STATE => 5,
        CLIPPER_XY_SCALING | CLIPPER_Z_SCALING => 9,
        CONFIGURATION_BITS => 4,
        // Plain state, copied as Linux's vc4_validate.c does.
        FLAT_SHADE_FLAGS | POINT_SIZE | LINE_WIDTH | DEPTH_OFFSET => 5,
        RHT_X_BOUNDARY => 3,
        Z_CLIPPING => 9,
        CLIP_WINDOW => 9,
        VIEWPORT_OFFSET => 5,
        TILE_BINNING_MODE_CONFIG => 16,
        GEM_HANDLES => 9,
        _ => return None,
    })
}

/// A BO a job uses, as the daemon knows it.
pub struct Bo<'a> {
    pub bus: u32,
    pub size: u32,
    /// Its contents, for the index check.
    pub data: &'a [u8],
    /// Set when the BO passed the shader check (and is read only since).
    pub shader: Option<ShaderInfo>,
}

/// A shader record as the client hands it over: BO indices, not addresses.
pub struct NvShaderRec {
    pub flags: u8,
    pub stride: u8,
    pub varyings: u8,
    pub shader_bo: u32,
    pub vertex_bo: u32,
    pub vertex_offset: u32,
    pub uniforms: Vec<u32>,
}

/// An attribute array of a GL shader record, as the client hands it over.
#[derive(Debug)]
pub struct GlAttr {
    pub bo: u32,
    pub offset: u32,
    /// Bytes per vertex, 1 to 64.
    pub size: u8,
    pub stride: u8,
    /// Where the vertex and the coordinate shader find it in the VPM, in
    /// bytes from the start of their attributes.
    pub vs_vpm_offset: u8,
    pub cs_vpm_offset: u8,
}

/// A GL shader record as the client hands it over: BO indices, not
/// addresses. `vs_attrs` and `cs_attrs` select the attribute arrays each
/// shader reads (bit n for `attrs[n]`).
#[derive(Debug)]
pub struct GlShaderRec {
    pub flags: u16,
    pub fs_varyings: u8,
    pub fs_bo: u32,
    pub fs_uniforms: Vec<u32>,
    /// The texture BO (index) of each texture sample of the shaders, as
    /// Linux's uniform stream has them in front of each shader's uniforms.
    pub fs_textures: Vec<u32>,
    pub vs_textures: Vec<u32>,
    pub cs_textures: Vec<u32>,
    pub vs_bo: u32,
    pub vs_uniforms: Vec<u32>,
    pub vs_attrs: u8,
    pub cs_bo: u32,
    pub cs_uniforms: Vec<u32>,
    pub cs_attrs: u8,
    pub attrs: Vec<GlAttr>,
}

impl GlShaderRec {
    /// Bytes V3D reads, padded to the 16-byte alignment of the next one.
    fn bytes(&self) -> u32 {
        (GL_REC_BYTES + GL_ATTR_BYTES * self.attrs.len() as u32).next_multiple_of(16)
    }
    fn uniforms(&self) -> usize {
        self.fs_uniforms.len() + self.vs_uniforms.len() + self.cs_uniforms.len()
    }
}

/// A bin job from a client.
pub struct BinJob<'a> {
    pub bcl: &'a [u8],
    pub recs: &'a [NvShaderRec],
    pub gl_recs: &'a [GlShaderRec],
    pub bos: &'a [Bo<'a>],
    pub width: u32,
    pub height: u32,
}

/// Where the daemon's own memory for a job is, as bus addresses.
pub struct Layout {
    pub tile_state: u32,
    pub tile_alloc: u32,
    pub tile_alloc_size: u32,
    pub recs: u32,
    pub uniforms: u32,
}

/// What the daemon puts into its own memory and submits.
#[derive(Debug)]
pub struct Validated {
    pub bcl: Vec<u8>,
    pub recs: Vec<u8>,
    pub uniforms: Vec<u32>,
    pub tiles_x: u32,
    pub tiles_y: u32,
    pub primitives: u32,
}

pub fn tiles(width: u32, height: u32) -> (u32, u32) {
    (width.div_ceil(TILE), height.div_ceil(TILE))
}

/// Sizes of the daemon's memory for a job, before the check: tile state,
/// tile allocation (the initial blocks and `extra` for the binner's
/// further blocks), shader records and uniforms.
pub fn sizes(job: &BinJob, extra: u32) -> (u32, u32, u32, u32) {
    let (tx, ty) = tiles(job.width, job.height);
    let n = tx * ty;
    let uniforms: usize = job.recs.iter().map(|r| r.uniforms.len()).sum::<usize>()
        + job.gl_recs.iter().map(GlShaderRec::uniforms).sum::<usize>();
    let recs = job.recs.len() as u32 * NV_REC_BYTES + job.gl_recs.iter().map(GlShaderRec::bytes).sum::<u32>();
    (n * TILE_STATE_BYTES, n * TILE_ALLOC_INIT_BYTES + extra, recs, (uniforms * 4) as u32)
}

/// The shader state the next primitives are drawn with.
#[derive(Clone, Copy)]
enum Shading<'a> {
    Nv(&'a NvShaderRec),
    Gl(&'a GlShaderRec),
}

fn u16_at(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}
fn u32_at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes(b[at..at + 4].try_into().unwrap())
}

/// The low four bits of each GL_SHADER_STATE packet of a bin control
/// list, in order (attribute count, 0 for 8; the extended-record bit): what
/// the daemon needs to cut Linux's shader record stream into records
/// (uapi.rs) before the check. Stops at the first unknown or cut-off
/// packet; validate() rejects that list anyway.
pub fn gl_shader_states(bcl: &[u8]) -> Vec<u32> {
    let mut states = Vec::new();
    let mut at = 0;
    while let Some(&op) = bcl.get(at) {
        let Some(size) = packet_size(op).filter(|size| at + size <= bcl.len()) else {
            break;
        };
        if op == GL_SHADER_STATE {
            states.push(u32_at(bcl, at + 1) & (GL_STATE_COUNT_MASK | GL_STATE_EXTENDED));
        }
        at += size;
    }
    states
}

/// Checks a client's bin job and returns the daemon's copy with real
/// addresses, or why the job may not run.
pub fn validate(job: &BinJob, layout: &Layout) -> Result<Validated, String> {
    if job.width == 0 || job.height == 0 || job.width > 2048 || job.height > 2048 {
        return Err(format!("surface {}x{}: 1 to 2048 each", job.width, job.height));
    }
    let (tiles_x, tiles_y) = tiles(job.width, job.height);
    let bo = |index: u32| job.bos.get(index as usize).ok_or(format!("BO index {index} of {}", job.bos.len()));

    // Shader records: checked and copied first, as Linux does; uniforms go
    // into the daemon's buffer right behind each other.
    let mut recs = Vec::new();
    let mut uniforms = Vec::new();
    for (i, rec) in job.recs.iter().enumerate() {
        let at = |what: String| format!("shader record {i}: {what}");
        if rec.flags & !(NV_REC_SINGLE_THREAD | NV_REC_CLIPPED) != 0 {
            return Err(at(format!("flags {:#x}", rec.flags)));
        }
        if u32::from(rec.stride) < NV_VERTEX_BYTES + 4 * u32::from(rec.varyings) {
            return Err(at(format!("stride {} below {} for {} varyings", rec.stride, NV_VERTEX_BYTES + 4 * u32::from(rec.varyings), rec.varyings)));
        }
        let shader = bo(rec.shader_bo).map_err(at)?;
        let info = shader.shader.ok_or_else(|| at(format!("BO {} did not pass the shader check", rec.shader_bo)))?;
        if info.textures != 0 {
            return Err(at(format!("the shader samples {} textures, NV shader records take none", info.textures)));
        }
        if info.threaded == (rec.flags & NV_REC_SINGLE_THREAD != 0) {
            return Err(at(format!("flags {:#x}: the thread mode does not match the shader's", rec.flags)));
        }
        if rec.uniforms.len() != info.uniforms as usize {
            return Err(at(format!("{} uniforms, the shader reads {}", rec.uniforms.len(), info.uniforms)));
        }
        let vertices = bo(rec.vertex_bo).map_err(at)?;
        if rec.vertex_offset > vertices.size {
            return Err(at(format!("vertex offset {} past BO size {}", rec.vertex_offset, vertices.size)));
        }
        let unif_bus = layout.uniforms + 4 * uniforms.len() as u32;
        let first = uniforms.len();
        uniforms.extend_from_slice(&rec.uniforms);
        for &o in info.unif_addr() {
            uniforms[first + o as usize] = unif_bus;
        }
        recs.push(rec.flags);
        recs.push(rec.stride);
        recs.push(info.uniforms as u8);
        recs.push(rec.varyings);
        recs.extend_from_slice(&shader.bus.to_le_bytes());
        recs.extend_from_slice(&unif_bus.to_le_bytes());
        recs.extend_from_slice(&(vertices.bus + rec.vertex_offset).to_le_bytes());
    }

    // GL shader records, behind the NV ones (each 16-byte aligned):
    // validate_gl_shader_rec() without textures.
    let mut gl_offsets = Vec::new();
    for (i, rec) in job.gl_recs.iter().enumerate() {
        let at = |what: String| format!("GL shader record {i}: {what}");
        gl_offsets.push(recs.len() as u32);
        if rec.flags & !(GL_REC_SINGLE_THREAD | GL_REC_CLIPPED) != 0 {
            return Err(at(format!("flags {:#x}", rec.flags)));
        }
        if rec.attrs.is_empty() || rec.attrs.len() > 8 {
            return Err(at(format!("{} attribute arrays, 1 to 8", rec.attrs.len())));
        }
        let mut addr = |index: u32, kind: Kind, list: &[u32], textures: &[u32], what: &str| -> Result<(u32, u32, bool), String> {
            let b = bo(index).map_err(at)?;
            let info = b.shader.ok_or_else(|| at(format!("{what} BO {index} did not pass the shader check")))?;
            if info.kind != kind {
                return Err(at(format!("{what} BO {index} was checked as a {:?} shader", info.kind)));
            }
            if list.len() != info.uniforms as usize {
                return Err(at(format!("{what}: {} uniforms, the shader reads {}", list.len(), info.uniforms)));
            }
            if textures.len() != info.samples().len() {
                return Err(at(format!("{what}: {} texture BOs, the shader samples {}", textures.len(), info.samples().len())));
            }
            let unif_bus = layout.uniforms + 4 * uniforms.len() as u32;
            let first = uniforms.len();
            uniforms.extend_from_slice(list);
            // reloc_tex(): P0 gets the texture BO's address.
            for (k, (sample, &tex)) in info.samples().iter().zip(textures).enumerate() {
                let p = sample.params.map(|o| (o != NO_PARAM).then(|| list[o as usize]));
                let t = bo(tex).map_err(at)?;
                let p0 = texture_p0(t, p).map_err(|why| at(format!("{what}, texture sample {k} (BO index {tex}): {why}")))?;
                uniforms[first + sample.params[0] as usize] = p0;
            }
            // Uniforms address resets after branches: the address of this
            // shader's uniform stream (vc4_validate_gl_shader_rec()).
            for &o in info.unif_addr() {
                uniforms[first + o as usize] = unif_bus;
            }
            Ok((b.bus, unif_bus, info.threaded))
        };
        let (fs, fs_unif, fs_threaded) = addr(rec.fs_bo, Kind::Fragment, &rec.fs_uniforms, &rec.fs_textures, "fragment shader")?;
        let (vs, vs_unif, _) = addr(rec.vs_bo, Kind::Vertex, &rec.vs_uniforms, &rec.vs_textures, "vertex shader")?;
        let (cs, cs_unif, _) = addr(rec.cs_bo, Kind::Vertex, &rec.cs_uniforms, &rec.cs_textures, "coordinate shader")?;
        // Vertex and coordinate shaders are never threaded (qpu.rs).
        if fs_threaded == (rec.flags & GL_REC_SINGLE_THREAD != 0) {
            return Err(at(format!("flags {:#x}: the thread mode does not match the fragment shader's", rec.flags)));
        }
        let all = (1u16 << rec.attrs.len()) - 1;
        let mut totals = [0u32; 2];
        for (n, select) in [rec.vs_attrs, rec.cs_attrs].into_iter().enumerate() {
            if u16::from(select) & !all != 0 {
                return Err(at(format!("{} shader selects attribute arrays {select:#04x} of {}", ["vertex", "coordinate"][n], rec.attrs.len())));
            }
            totals[n] = rec.attrs.iter().enumerate().filter(|(k, _)| select & (1 << k) != 0).map(|(_, a)| u32::from(a.size).next_multiple_of(4)).sum();
        }
        for (k, a) in rec.attrs.iter().enumerate() {
            let b = bo(a.bo).map_err(at)?;
            if a.size == 0 || a.size > 64 {
                return Err(at(format!("attribute {k}: {} bytes, 1 to 64", a.size)));
            }
            if u64::from(a.offset) + u64::from(a.size) > u64::from(b.size) {
                return Err(at(format!("attribute {k}: bytes {}..{} past BO {} ({} bytes)", a.offset, u64::from(a.offset) + u64::from(a.size), a.bo, b.size)));
            }
            for (select, offset, total, who) in [(rec.vs_attrs, a.vs_vpm_offset, totals[0], "vertex"), (rec.cs_attrs, a.cs_vpm_offset, totals[1], "coordinate")] {
                if select & (1 << k) != 0 && (offset % 4 != 0 || u32::from(offset) + u32::from(a.size).next_multiple_of(4) > total) {
                    return Err(at(format!("attribute {k}: {who} shader VPM offset {offset} for {} bytes, {total} in all", a.size)));
                }
            }
        }
        recs.extend_from_slice(&rec.flags.to_le_bytes());
        recs.push(rec.fs_uniforms.len() as u8);
        recs.push(rec.fs_varyings);
        recs.extend_from_slice(&fs.to_le_bytes());
        recs.extend_from_slice(&fs_unif.to_le_bytes());
        for (select, total, code, unif, count) in [
            (rec.vs_attrs, totals[0], vs, vs_unif, rec.vs_uniforms.len()),
            (rec.cs_attrs, totals[1], cs, cs_unif, rec.cs_uniforms.len()),
        ] {
            recs.extend_from_slice(&(count as u16).to_le_bytes());
            recs.push(select);
            recs.push(total as u8);
            recs.extend_from_slice(&code.to_le_bytes());
            recs.extend_from_slice(&unif.to_le_bytes());
        }
        for a in &rec.attrs {
            let b = bo(a.bo).map_err(at)?;
            recs.extend_from_slice(&(b.bus + a.offset).to_le_bytes());
            recs.push(a.size - 1);
            recs.push(a.stride);
            recs.push(a.vs_vpm_offset);
            recs.push(a.cs_vpm_offset);
        }
        recs.resize(gl_offsets[i] as usize + rec.bytes() as usize, 0);
    }

    let mut out = Vec::with_capacity(job.bcl.len());
    let mut at = 0;
    let mut binning_config = false;
    let mut binning_started = false;
    let mut handles: Option<[u32; 2]> = None;
    let mut shading: Option<Shading> = None;
    let mut gl_states = 0usize;
    let mut last = None;
    let mut primitives = 0;
    let mut packets = 0usize;
    let mut semaphore: Option<usize> = None;
    while at < job.bcl.len() {
        let op = job.bcl[at];
        let size = packet_size(op).ok_or(format!("byte {at}: packet {op} is not allowed"))?;
        if at + size > job.bcl.len() {
            return Err(format!("byte {at}: packet {op} cut off ({size} bytes, {} left)", job.bcl.len() - at));
        }
        let p = &job.bcl[at..at + size];
        let err = |what: String| format!("byte {at}, packet {op}: {what}");
        if !binning_config && op != TILE_BINNING_MODE_CONFIG && op != NOP {
            return Err(err("TILE_BINNING_MODE_CONFIG must come first".into()));
        }
        match op {
            TILE_BINNING_MODE_CONFIG => {
                if binning_config {
                    return Err(err("a second binning configuration".into()));
                }
                binning_config = true;
                let (w, h, flags) = (u32::from(p[13]), u32::from(p[14]), p[15]);
                if (w, h) != (tiles_x, tiles_y) {
                    return Err(err(format!("{w}x{h} tiles, the surface has {tiles_x}x{tiles_y}")));
                }
                if flags & (BIN_CONFIG_MS_MODE_4X | BIN_CONFIG_TILE_BUFFER_64BIT) != 0 {
                    return Err(err(format!("flags {flags:#x}: multisampling and 64-bit tile buffers are not supported")));
                }
                out.push(op);
                out.extend_from_slice(&layout.tile_alloc.to_le_bytes());
                out.extend_from_slice(&layout.tile_alloc_size.to_le_bytes());
                out.extend_from_slice(&layout.tile_state.to_le_bytes());
                out.push(w as u8);
                out.push(h as u8);
                out.push(BIN_CONFIG_AUTO_INIT_TSDA | BIN_CONFIG_ALLOC_INIT_BLOCK_SIZE_32 | BIN_CONFIG_ALLOC_BLOCK_SIZE_128);
            }
            START_TILE_BINNING => {
                if binning_started || last != Some(TILE_BINNING_MODE_CONFIG) {
                    return Err(err("START_TILE_BINNING only once, right after the binning configuration".into()));
                }
                binning_started = true;
                out.push(op);
            }
            INCREMENT_SEMAPHORE => {
                if semaphore.is_some() {
                    return Err(err("a second INCREMENT_SEMAPHORE".into()));
                }
                // Checked after the loop: only right before the final
                // flush. Not copied.
                semaphore = Some(packets);
            }
            GEM_HANDLES => {
                let h = [u32_at(p, 1), u32_at(p, 5)];
                bo(h[0]).map_err(err)?;
                handles = Some(h);
                // Not copied: V3D does not know it.
            }
            NV_SHADER_STATE => {
                let index = u32_at(p, 1);
                shading = Some(Shading::Nv(job.recs.get(index as usize).ok_or_else(|| err(format!("shader record {index} of {}", job.recs.len())))?));
                out.push(op);
                out.extend_from_slice(&(layout.recs + index * NV_REC_BYTES).to_le_bytes());
            }
            GL_SHADER_STATE => {
                let low = u32_at(p, 1);
                let rec = job.gl_recs.get(gl_states).ok_or_else(|| err(format!("GL shader state {gl_states}, {} GL records", job.gl_recs.len())))?;
                if low & !(GL_STATE_COUNT_MASK | GL_STATE_EXTENDED) != 0 {
                    return Err(err(format!("{low:#x}: only the low four bits are the client's")));
                }
                if low & GL_STATE_EXTENDED != 0 {
                    return Err(err("extended shader records are not supported".into()));
                }
                if (low & GL_STATE_COUNT_MASK) as usize != rec.attrs.len() % 8 {
                    return Err(err(format!("{} attribute arrays, GL record {gl_states} has {}", low & GL_STATE_COUNT_MASK, rec.attrs.len())));
                }
                out.push(op);
                out.extend_from_slice(&((layout.recs + gl_offsets[gl_states]) | low).to_le_bytes());
                shading = Some(Shading::Gl(rec));
                gl_states += 1;
            }
            INDEXED_PRIMITIVE_LIST | GL_ARRAY_PRIMITIVE => {
                if !binning_started {
                    return Err(err("a primitive before START_TILE_BINNING".into()));
                }
                let shade = shading.ok_or_else(|| err("a primitive before NV_SHADER_STATE or GL_SHADER_STATE".into()))?;
                let mode = p[1];
                let length = u32_at(p, 2);
                let max_index = if op == INDEXED_PRIMITIVE_LIST {
                    let [index_bo, _] = handles.ok_or_else(|| err("no GEM_HANDLES for the index BO".into()))?;
                    let indices = bo(index_bo).map_err(err)?;
                    let wide = mode & 0x10 != 0;
                    let isize = if wide { 2 } else { 1 };
                    let offset = u32_at(p, 6);
                    let max_index = u32_at(p, 10);
                    let end = u64::from(offset) + u64::from(length) * isize;
                    if end > u64::from(indices.size) || end > indices.data.len() as u64 {
                        return Err(err(format!("indices {offset}..{end} past the index BO ({} bytes)", indices.size)));
                    }
                    for k in 0..length as usize {
                        let o = offset as usize + k * isize as usize;
                        let index = if wide { u32::from(u16_at(indices.data, o)) } else { u32::from(indices.data[o]) };
                        if index > max_index {
                            return Err(err(format!("index {k} is {index}, above the maximum index {max_index}")));
                        }
                    }
                    out.push(op);
                    out.push(mode);
                    out.extend_from_slice(&length.to_le_bytes());
                    out.extend_from_slice(&(indices.bus + offset).to_le_bytes());
                    out.extend_from_slice(&max_index.to_le_bytes());
                    max_index
                } else {
                    let first = u32_at(p, 6);
                    out.extend_from_slice(p);
                    if length == 0 { first } else { first.checked_add(length - 1).ok_or_else(|| err("vertex range overflows".into()))? }
                };
                if mode & 0x0f > 6 {
                    return Err(err(format!("primitive mode {}", mode & 0x0f)));
                }
                match shade {
                    Shading::Nv(r) => {
                        let vertices = bo(r.vertex_bo).map_err(err)?;
                        let end = u64::from(r.vertex_offset) + (u64::from(max_index) + 1) * u64::from(r.stride);
                        if end > u64::from(vertices.size) {
                            return Err(err(format!("vertices up to index {max_index} end at {end}, past the vertex BO ({} bytes)", vertices.size)));
                        }
                    }
                    Shading::Gl(r) => {
                        for (k, a) in r.attrs.iter().enumerate() {
                            let vertices = bo(a.bo).map_err(err)?;
                            let end = u64::from(a.offset) + u64::from(max_index) * u64::from(a.stride) + u64::from(a.size);
                            if end > u64::from(vertices.size) {
                                return Err(err(format!("attribute {k} up to index {max_index} ends at {end}, past BO {} ({} bytes)", a.bo, vertices.size)));
                            }
                        }
                    }
                }
                primitives += 1;
            }
            _ => out.extend_from_slice(p),
        }
        if op != GEM_HANDLES {
            last = Some(op);
        }
        packets += 1;
        at += size;
    }
    if semaphore.is_some_and(|n| n + 2 != packets) {
        return Err("INCREMENT_SEMAPHORE only right before the final flush".into());
    }
    if !binning_started {
        return Err("no START_TILE_BINNING".into());
    }
    if !matches!(last, Some(FLUSH) | Some(FLUSH_ALL)) {
        return Err("the bin control list must end with a flush".into());
    }
    Ok(Validated { bcl: out, recs, uniforms, tiles_x, tiles_y, primitives })
}

/// A control list being written, as vc4_render_cl.c's rcl_u8/u16/u32.
#[derive(Default)]
pub struct Cl(pub Vec<u8>);

impl Cl {
    pub fn u8(&mut self, v: u8) -> &mut Self {
        self.0.push(v);
        self
    }
    pub fn u16(&mut self, v: u16) -> &mut Self {
        self.0.extend_from_slice(&v.to_le_bytes());
        self
    }
    pub fn u32(&mut self, v: u32) -> &mut Self {
        self.0.extend_from_slice(&v.to_le_bytes());
        self
    }
    pub fn f32(&mut self, v: f32) -> &mut Self {
        self.u32(v.to_bits())
    }
}

/// The bytes a render target of `width` x `height` with the render
/// config `bits` (format and memory format) covers, as Linux's
/// vc4_check_tex_size(): RGBA8888 (4 bytes a pixel) or BGR565 (2), linear,
/// T (4 KiB tiles of 8x8 microtiles) or LT (microtiles); a microtile is
/// 4x4 pixels at 4 bytes and 8x4 at 2. Err for anything else.
pub fn render_surface(bits: u16, width: u32, height: u32) -> Result<u64, String> {
    if bits & !(RENDER_CONFIG_FORMAT_MASK | RENDER_CONFIG_MEMORY_FORMAT_MASK) != 0 {
        return Err(format!("render config bits {bits:#x}: only format and memory format"));
    }
    let cpp = match bits & RENDER_CONFIG_FORMAT_MASK {
        RENDER_CONFIG_FORMAT_RGBA8888 => 4,
        RENDER_CONFIG_FORMAT_BGR565 | RENDER_CONFIG_FORMAT_BGR565_DITHERED => 2,
        f => return Err(format!("render format {}: RGBA8888 or BGR565", f >> 2)),
    };
    let tiling = match bits & RENDER_CONFIG_MEMORY_FORMAT_MASK {
        RENDER_CONFIG_MEMORY_FORMAT_LINEAR => Tiling::Linear,
        RENDER_CONFIG_MEMORY_FORMAT_T => Tiling::T,
        RENDER_CONFIG_MEMORY_FORMAT_LT => Tiling::Lt,
        m => return Err(format!("memory format {}: linear, T or LT", m >> 6)),
    };
    Ok(surface_bytes(tiling, width, height, cpp))
}

/// How V3D lays out an image in memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tiling {
    Linear,
    /// 4 KiB tiles of 8x8 microtiles.
    T,
    /// Microtiles only, for small images.
    Lt,
}

/// A microtile's width and height for `cpp` bytes a pixel, as Linux's
/// utile_width() and utile_height(): 64 bytes.
fn utile(cpp: u32) -> (u32, u32) {
    match cpp {
        1 => (8, 8),
        2 => (8, 4),
        8 => (2, 4),
        _ => (4, 4),
    }
}

/// Linux's size_is_lt(): small images are LT instead of T.
fn size_is_lt(width: u32, height: u32, cpp: u32) -> bool {
    let (uw, uh) = utile(cpp);
    width <= 4 * uw || height <= 4 * uh
}

/// The bytes an image covers, as Linux's vc4_check_tex_size().
pub fn surface_bytes(tiling: Tiling, width: u32, height: u32, cpp: u32) -> u64 {
    let (uw, uh) = utile(cpp);
    let (w, h) = (u64::from(width), u64::from(height));
    let (uw, uh) = (u64::from(uw), u64::from(uh));
    let (aligned_w, aligned_h) = match tiling {
        Tiling::Linear => (w.next_multiple_of(uw), h),
        Tiling::T => (w.next_multiple_of(uw * 8), h.next_multiple_of(uh * 8)),
        Tiling::Lt => (w.next_multiple_of(uw), h.next_multiple_of(uh)),
    };
    aligned_w * u64::from(cpp) * aligned_h
}

// Texture parameters (vc4_packet.h).
const TEX_P0_OFFSET_MASK: u32 = 0xffff_f000;
const TEX_P0_CMMODE: u32 = 1 << 9;
const TEX_P2_PTYPE_CUBE_MAP_STRIDE: u32 = 1;
const TEX_P2_CMST_MASK: u32 = 0x3fff_f000;

/// Linux's reloc_tex() for a texture sample with the parameters `p` (P2
/// and P3 when the shader wrote them): checks that the texture, its mip
/// levels (stored below the base level) and its cube map faces lie in the
/// BO, and returns P0 with the BO's address added.
pub fn texture_p0(tex: &Bo, p: [Option<u32>; 4]) -> Result<u32, String> {
    let (p0, p1) = (p[0].unwrap_or(0), p[1].unwrap_or(0));
    if tex.shader.is_some() {
        return Err("the texture BO is a shader BO".into());
    }
    if tex.bus % 4096 != 0 {
        return Err(format!("texture BO at {:#x}, not 4 KiB aligned", tex.bus));
    }
    let offset = p0 & TEX_P0_OFFSET_MASK;
    let miplevels = p0 & 0xf;
    let mut width = (p1 >> 8) & 0x7ff;
    let mut height = (p1 >> 20) & 0x7ff;
    if width == 0 {
        width = 2048;
    }
    if height == 0 {
        height = 2048;
    }
    let mut cube_stride = 0;
    if p0 & TEX_P0_CMMODE != 0 {
        for q in [p[2], p[3]].into_iter().flatten() {
            if q >> 30 == TEX_P2_PTYPE_CUBE_MAP_STRIDE {
                if cube_stride != 0 {
                    return Err("cube map stride set twice".into());
                }
                cube_stride = q & TEX_P2_CMST_MASK;
            }
        }
        if cube_stride == 0 {
            return Err("cube map without a stride".into());
        }
    }
    let kind = ((p0 >> 4) & 0xf) | ((p1 >> 31) << 4);
    let cpp = match kind {
        // RGBA8888, RGBX8888, RGBA32R
        0 | 1 | 16 => 4,
        // RGBA4444, RGBA5551, RGB565, LUMALPHA, S16F, S16
        2 | 3 | 4 | 7 | 9 | 11 => 2,
        // LUMINANCE, ALPHA, S8
        5 | 6 | 10 => 1,
        // ETC1: 64-bit blocks of 4x4 pixels
        8 => {
            width = width.div_ceil(4);
            height = height.div_ceil(4);
            8
        }
        _ => return Err(format!("texture type {kind} is not supported")),
    };
    let mut tiling = if kind == 16 {
        Tiling::Linear
    } else if size_is_lt(width, height, cpp) {
        Tiling::Lt
    } else {
        Tiling::T
    };
    let base = surface_bytes(tiling, width, height, cpp);
    let end = u64::from(offset) + u64::from(cube_stride) * 5 + base;
    if end > u64::from(tex.size) {
        return Err(format!("{width}x{height}, type {kind}, at offset {offset:#x}: ends at {end}, the BO has {} bytes", tex.size));
    }
    // Mip levels lie below the base level, from level 1 down.
    let mut below = u64::from(offset);
    for level in 1..=miplevels {
        let (w, h) = ((width >> level).max(1), (height >> level).max(1));
        if tiling == Tiling::T && size_is_lt(w, h, cpp) {
            tiling = Tiling::Lt;
        }
        let size = surface_bytes(tiling, w, h, cpp);
        below = below.checked_sub(size).ok_or_else(|| format!("mip level {level} ({w}x{h}, {size} bytes) lies below the BO (base at offset {offset:#x})"))?;
    }
    Ok(tex.bus + p0)
}

// Load/store general bits (vc4_packet.h).
const LOADSTORE_BUFFER_MASK: u16 = 7;
const LOADSTORE_BUFFER_COLOR: u16 = 1;
const LOADSTORE_BUFFER_ZS: u16 = 2;
const LOADSTORE_TILING_MASK: u16 = 3 << 4;
const LOADSTORE_FORMAT_MASK: u16 = 3 << 8;
const LOADSTORE_EOF: u32 = 1 << 3;
const STORE_DISABLE_COLOR_CLEAR: u16 = 1 << 13;
const STORE_DISABLE_ZS_CLEAR: u16 = 1 << 14;
const STORE_DISABLE_VG_MASK_CLEAR: u16 = 1 << 15;

/// The bytes a colour or Z/S load or store of `width` x `height` with the
/// load/store general `bits` covers, as Linux's vc4_rcl_surface_setup():
/// the colour buffer as RGBA8888 or BGR565 (dithered or not), or Z/S at 4
/// bytes; linear, T or LT. Err for anything else.
pub fn loadstore_surface(bits: u16, width: u32, height: u32) -> Result<u64, String> {
    if bits & !(LOADSTORE_TILING_MASK | LOADSTORE_BUFFER_MASK | LOADSTORE_FORMAT_MASK) != 0 {
        return Err(format!("load/store bits {bits:#x}: only buffer, format and tiling"));
    }
    let tiling = match (bits & LOADSTORE_TILING_MASK) >> 4 {
        0 => Tiling::Linear,
        1 => Tiling::T,
        2 => Tiling::Lt,
        t => return Err(format!("tiling {t}: linear, T or LT")),
    };
    let format = (bits & LOADSTORE_FORMAT_MASK) >> 8;
    let cpp = match (bits & LOADSTORE_BUFFER_MASK, format) {
        (LOADSTORE_BUFFER_ZS, 0) => 4,
        (LOADSTORE_BUFFER_ZS, f) => return Err(format!("Z/S with colour format {f}")),
        (LOADSTORE_BUFFER_COLOR, 0) => 4,
        (LOADSTORE_BUFFER_COLOR, 1 | 2) => 2,
        (LOADSTORE_BUFFER_COLOR, f) => return Err(format!("colour format {f}")),
        (b, _) => return Err(format!("buffer {b}: colour or Z/S")),
    };
    Ok(surface_bytes(tiling, width, height, cpp))
}

/// A checked surface of the render list: its bus address and bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RenderSurface {
    pub addr: u32,
    pub bits: u16,
}

/// What the render control list does, as vc4_rcl_setup: all surfaces
/// checked by the caller.
#[derive(Clone, Copy, Debug)]
pub struct RenderSetup {
    pub width: u32,
    pub height: u32,
    /// Render config bits in `color_write.bits`.
    pub color_write: Option<RenderSurface>,
    pub color_read: Option<RenderSurface>,
    pub zs_read: Option<RenderSurface>,
    pub zs_write: Option<RenderSurface>,
    /// Clear colours, Z and stencil (VC4_SUBMIT_CL_USE_CLEAR_COLOR).
    pub clear: Option<([u32; 2], u32, u8)>,
    /// The binned lists: BRANCH_TO_SUB_LIST into each tile's block.
    pub tile_alloc: Option<u32>,
    /// Tiles from the right or the bottom (VC4_SUBMIT_CL_FIXED_RCL_ORDER
    /// without INCREASING_X or _Y).
    pub decreasing_x: bool,
    pub decreasing_y: bool,
    /// The tiles rendered, min x, min y, max x, max y (the submit's
    /// min/max_x/y_tile); None for the whole surface. Checked by the
    /// caller to lie within the surface.
    pub tiles: Option<[u32; 4]>,
}

/// The render control list, as Linux's vc4_create_rcl_bo() and
/// emit_tile() without MSAA and full-resolution loads and stores.
pub fn rcl(r: &RenderSetup) -> Vec<u8> {
    let mut cl = Cl::default();
    if let Some((colour, z, stencil)) = r.clear {
        cl.u8(CLEAR_COLORS).u32(colour[0]).u32(colour[1]).u32(z).u8(stencil);
        // "The tile buffer gets cleared when the previous tile is stored. If
        // the clear values changed between frames, then the tile buffer has
        // stale clear values in it, so we have to do a store in None mode
        // (no writes) so that we trigger the tile buffer clear."
        cl.u8(TILE_COORDINATES).u8(0).u8(0);
        cl.u8(STORE_TILE_BUFFER_GENERAL).u16(LOADSTORE_TILE_BUFFER_NONE).u32(0);
    }
    cl.u8(TILE_RENDERING_MODE_CONFIG)
        .u32(r.color_write.map_or(0, |c| c.addr))
        .u16(r.width as u16)
        .u16(r.height as u16)
        .u16(r.color_write.map_or(0, |c| c.bits));
    let (cols, rows) = tiles(r.width, r.height);
    let [x0, y0, x1, y1] = r.tiles.unwrap_or([0, 0, cols - 1, rows - 1]);
    let (nx, ny) = (x1 - x0 + 1, y1 - y0 + 1);
    for yi in 0..ny {
        let y = if r.decreasing_y { y1 - yi } else { y0 + yi };
        for xi in 0..nx {
            let x = if r.decreasing_x { x1 - xi } else { x0 + xi };
            let last = yi == ny - 1 && xi == nx - 1;
            let coords = |cl: &mut Cl| {
                cl.u8(TILE_COORDINATES).u8(x as u8).u8(y as u8);
            };
            // A load happens at the next tile coordinates; one at a time.
            if let Some(c) = r.color_read {
                cl.u8(LOAD_TILE_BUFFER_GENERAL).u16(c.bits).u32(c.addr);
            }
            if let Some(z) = r.zs_read {
                if r.color_read.is_some() {
                    coords(&mut cl);
                    cl.u8(STORE_TILE_BUFFER_GENERAL)
                        .u16(LOADSTORE_TILE_BUFFER_NONE | STORE_DISABLE_COLOR_CLEAR | STORE_DISABLE_ZS_CLEAR | STORE_DISABLE_VG_MASK_CLEAR)
                        .u32(0);
                }
                cl.u8(LOAD_TILE_BUFFER_GENERAL).u16(z.bits).u32(z.addr);
            }
            coords(&mut cl);
            if let Some(alloc) = r.tile_alloc {
                cl.u8(BRANCH_TO_SUB_LIST).u32(alloc + (y * cols + x) * TILE_ALLOC_INIT_BYTES);
            }
            if let Some(z) = r.zs_write {
                let last_write = r.color_write.is_none();
                cl.u8(STORE_TILE_BUFFER_GENERAL)
                    .u16(z.bits | if last_write { 0 } else { STORE_DISABLE_COLOR_CLEAR })
                    .u32(z.addr | if last && last_write { LOADSTORE_EOF } else { 0 });
            }
            if r.color_write.is_some() {
                if r.zs_write.is_some() {
                    coords(&mut cl);
                }
                cl.u8(if last { STORE_MS_TILE_BUFFER_AND_EOF } else { STORE_MS_TILE_BUFFER });
            }
        }
    }
    cl.0
}

/// The render control list of the daemon's own jobs: clear to `colour`,
/// then per tile the binned list (when `tile_alloc` is set) and a store of
/// the tile into the surface at `fb` with the render config `bits`.
pub fn render_list(fb: u32, bits: u16, width: u32, height: u32, colour: u32, tile_alloc: Option<u32>) -> Vec<u8> {
    rcl(&RenderSetup {
        width,
        height,
        color_write: Some(RenderSurface { addr: fb, bits }),
        color_read: None,
        zs_read: None,
        zs_write: None,
        clear: Some(([colour; 2], 0, 0)),
        tile_alloc,
        decreasing_x: false,
        decreasing_y: false,
        tiles: None,
    })
}

/// The client side of step 2: the bin control list of one triangle,
/// drawn with shader record 0 and the 8-bit indices of BO `index_bo`.
pub fn triangle_bcl(width: u32, height: u32, index_bo: u32, max_index: u32) -> Vec<u8> {
    let (tx, ty) = tiles(width, height);
    let mut cl = Cl::default();
    // Addresses and sizes are the daemon's: zero here.
    cl.u8(TILE_BINNING_MODE_CONFIG).u32(0).u32(0).u32(0).u8(tx as u8).u8(ty as u8).u8(0);
    cl.u8(START_TILE_BINNING);
    // Triangles, 32-bit XY in the primitive lists.
    cl.u8(PRIMITIVE_LIST_FORMAT).u8(0x32);
    cl.u8(CLIP_WINDOW).u16(0).u16(0).u16(width as u16).u16(height as u16);
    // Front and back faces, no depth test, early Z writes.
    cl.u8(CONFIGURATION_BITS).u8(0x03).u8(0x00).u8(0x02);
    cl.u8(VIEWPORT_OFFSET).u16(0).u16(0);
    cl.u8(NV_SHADER_STATE).u32(0);
    cl.u8(GEM_HANDLES).u32(index_bo).u32(0);
    // 8-bit indices, triangles; 3 indices from offset 0.
    cl.u8(INDEXED_PRIMITIVE_LIST).u8(0x04).u32(3).u32(0).u32(max_index);
    cl.u8(FLUSH_ALL);
    cl.0
}

/// The client side of step 3a: the bin control list of one triangle with
/// GL shader state (GL record 0, `attrs` attribute arrays) and the 8-bit
/// indices of BO `index_bo`, with Mesa vc4's viewport: the offset at the
/// centre, the clipper's XY scale half the surface in 12.4 fixed point
/// (Y negative: Y up in clip space), Z from -1..1 to 0..1.
pub fn gl_triangle_bcl(width: u32, height: u32, index_bo: u32, max_index: u32, attrs: u32) -> Vec<u8> {
    let (tx, ty) = tiles(width, height);
    let mut cl = Cl::default();
    cl.u8(TILE_BINNING_MODE_CONFIG).u32(0).u32(0).u32(0).u8(tx as u8).u8(ty as u8).u8(0);
    cl.u8(START_TILE_BINNING);
    cl.u8(PRIMITIVE_LIST_FORMAT).u8(0x32);
    cl.u8(CLIP_WINDOW).u16(0).u16(0).u16(width as u16).u16(height as u16);
    cl.u8(CONFIGURATION_BITS).u8(0x03).u8(0x00).u8(0x02);
    cl.u8(VIEWPORT_OFFSET).u16((width * 8) as u16).u16((height * 8) as u16);
    cl.u8(CLIPPER_XY_SCALING).f32(width as f32 * 8.0).f32(-(height as f32) * 8.0);
    cl.u8(CLIPPER_Z_SCALING).f32(0.5).f32(0.5);
    cl.u8(GL_SHADER_STATE).u32(attrs % 8);
    cl.u8(GEM_HANDLES).u32(index_bo).u32(0);
    cl.u8(INDEXED_PRIMITIVE_LIST).u8(0x04).u32(3).u32(0).u32(max_index);
    cl.u8(FLUSH_ALL);
    cl.0
}

/// Shaded coordinates and screen position of a point (x, y) in pixels,
/// as a pass-through coordinate and vertex shader hand them on: the
/// coordinate shader's output Xc Yc Zc Wc, then (both shaders) Xs/Ys
/// packed as 12.4 fixed point relative to the viewport centre, Zs, 1/Wc.
pub fn gl_vertex(width: u32, height: u32, x: u32, y: u32) -> [u32; 7] {
    let xc = 2.0 * x as f32 / width as f32 - 1.0;
    let yc = 1.0 - 2.0 * y as f32 / height as f32;
    let xs = ((x as i32 - (width / 2) as i32) * 16) as i16 as u16;
    let ys = ((y as i32 - (height / 2) as i32) * 16) as i16 as u16;
    [xc.to_bits(), yc.to_bits(), 0.0f32.to_bits(), 1.0f32.to_bits(), u32::from(xs) | (u32::from(ys) << 16), 0.5f32.to_bits(), 1.0f32.to_bits()]
}

/// The GL record of the step 3a triangle: fragment shader BO `fs`, vertex
/// and coordinate shader BOs `vs`, `cs`, one vertex BO with 28-byte
/// vertices (gl_vertex()): attribute 0 is the clip coordinates (16 bytes,
/// coordinate shader only), attribute 1 the screen position (12 bytes,
/// both shaders).
pub fn gl_triangle_rec(fs: u32, vs: u32, cs: u32, vertices: u32, colour: u32) -> GlShaderRec {
    GlShaderRec {
        flags: GL_REC_SINGLE_THREAD | GL_REC_CLIPPED,
        fs_varyings: 0,
        fs_bo: fs,
        fs_uniforms: vec![colour],
        fs_textures: vec![],
        vs_textures: vec![],
        cs_textures: vec![],
        vs_bo: vs,
        vs_uniforms: vec![],
        vs_attrs: 0b10,
        cs_bo: cs,
        cs_uniforms: vec![],
        cs_attrs: 0b11,
        attrs: vec![
            GlAttr { bo: vertices, offset: 0, size: 16, stride: 28, vs_vpm_offset: 0, cs_vpm_offset: 0 },
            GlAttr { bo: vertices, offset: 16, size: 12, stride: 28, vs_vpm_offset: 0, cs_vpm_offset: 16 },
        ],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::qpu;

    #[test]
    fn render_surfaces_as_linux() {
        // Mesa's 64x64 RGBA8888 T-format target (Pi test 991): one 64x64 area.
        assert_eq!(render_surface(RENDER_CONFIG_FORMAT_RGBA8888 | RENDER_CONFIG_MEMORY_FORMAT_T, 64, 64), Ok(64 * 64 * 4));
        // T rounds up to 32x32 pixel tiles at 4 bytes, 64x32 at 2.
        assert_eq!(render_surface(RENDER_CONFIG_FORMAT_RGBA8888 | RENDER_CONFIG_MEMORY_FORMAT_T, 33, 1), Ok(64 * 32 * 4));
        assert_eq!(render_surface(RENDER_CONFIG_FORMAT_BGR565 | RENDER_CONFIG_MEMORY_FORMAT_T, 65, 33), Ok(128 * 64 * 2));
        assert_eq!(render_surface(RENDER_CONFIG_FORMAT_RGBA8888 | RENDER_CONFIG_MEMORY_FORMAT_LT, 5, 5), Ok(8 * 8 * 4));
        assert_eq!(render_surface(RENDER_CONFIG_FORMAT_RGBA8888, 5, 5), Ok(8 * 5 * 4));
        // BGR565 dithered is 2 bytes a pixel; a fourth memory format and
        // other bits are refused.
        assert_eq!(render_surface(RENDER_CONFIG_FORMAT_BGR565_DITHERED, 64, 64), Ok(64 * 64 * 2));
        assert!(render_surface(RENDER_CONFIG_FORMAT_RGBA8888 | 3 << 6, 64, 64).is_err());
        assert!(render_surface(RENDER_CONFIG_FORMAT_RGBA8888 | 1 << 8, 64, 64).is_err());
    }

    struct Fixture {
        shader: Vec<u8>,
        indices: Vec<u8>,
        vertices: Vec<u8>,
    }

    fn fixture() -> Fixture {
        Fixture { shader: qpu::bytes(&qpu::FLAT_COLOUR), indices: vec![0, 1, 2, 0], vertices: vec![0; 36] }
    }

    fn bos(f: &Fixture) -> Vec<Bo<'_>> {
        vec![
            Bo { bus: 0xc100_0000, size: f.shader.len() as u32, data: &f.shader, shader: qpu::validate(&f.shader).ok() },
            Bo { bus: 0xc200_0000, size: f.indices.len() as u32, data: &f.indices, shader: None },
            Bo { bus: 0xc300_0000, size: f.vertices.len() as u32, data: &f.vertices, shader: None },
        ]
    }

    fn rec() -> NvShaderRec {
        NvShaderRec { flags: 1, stride: 12, varyings: 0, shader_bo: 0, vertex_bo: 2, vertex_offset: 0, uniforms: vec![0xff00_ff00] }
    }

    const LAYOUT: Layout = Layout { tile_state: 0xc400_0000, tile_alloc: 0xc500_0000, tile_alloc_size: 0x1_0000, recs: 0xc600_0000, uniforms: 0xc700_0000 };

    fn run(bcl: &[u8], recs: &[NvShaderRec], f: &Fixture) -> Result<Validated, String> {
        let bos = bos(f);
        validate(&BinJob { bcl, recs, gl_recs: &[], bos: &bos, width: 256, height: 256 }, &LAYOUT)
    }

    struct GlFixture {
        fs: Vec<u8>,
        vs: Vec<u8>,
        cs: Vec<u8>,
        indices: Vec<u8>,
        vertices: Vec<u8>,
    }

    fn gl_fixture() -> GlFixture {
        let mut vertices = Vec::new();
        for (x, y) in [(128, 32), (32, 224), (224, 224)] {
            for w in gl_vertex(256, 256, x, y) {
                vertices.extend_from_slice(&w.to_le_bytes());
            }
        }
        GlFixture {
            fs: qpu::bytes(&qpu::FLAT_COLOUR),
            vs: qpu::bytes(&qpu::pass_through(3)),
            cs: qpu::bytes(&qpu::pass_through(7)),
            indices: vec![0, 1, 2, 0],
            vertices,
        }
    }

    // BOs: 0 fs, 1 indices, 2 vertices, 3 vs, 4 cs.
    fn gl_bos(f: &GlFixture) -> Vec<Bo<'_>> {
        let shader = |code: &[u8], kind| qpu::validate_kind(code, kind).ok();
        vec![
            Bo { bus: 0xc100_0000, size: f.fs.len() as u32, data: &f.fs, shader: shader(&f.fs, qpu::Kind::Fragment) },
            Bo { bus: 0xc200_0000, size: f.indices.len() as u32, data: &f.indices, shader: None },
            Bo { bus: 0xc300_0000, size: f.vertices.len() as u32, data: &f.vertices, shader: None },
            Bo { bus: 0xc110_0000, size: f.vs.len() as u32, data: &f.vs, shader: shader(&f.vs, qpu::Kind::Vertex) },
            Bo { bus: 0xc120_0000, size: f.cs.len() as u32, data: &f.cs, shader: shader(&f.cs, qpu::Kind::Vertex) },
        ]
    }

    fn gl_run(bcl: &[u8], gl_recs: &[GlShaderRec], f: &GlFixture) -> Result<Validated, String> {
        let bos = gl_bos(f);
        validate(&BinJob { bcl, recs: &[], gl_recs, bos: &bos, width: 256, height: 256 }, &LAYOUT)
    }

    fn tex_bo(data: &[u8]) -> Bo<'_> {
        Bo { bus: 0xc400_0000, size: data.len() as u32, data, shader: None }
    }
    const RGBA_64: u32 = 64 << 8 | 64 << 20;

    #[test]
    fn loadstore_surfaces_as_linux() {
        // Z/S, T format: 4 bytes a pixel.
        assert_eq!(loadstore_surface(LOADSTORE_BUFFER_ZS | 1 << 4, 64, 64), Ok(64 * 64 * 4));
        // Colour BGR565, linear.
        assert_eq!(loadstore_surface(LOADSTORE_BUFFER_COLOR | 2 << 8, 64, 64), Ok(64 * 64 * 2));
        // Z/S with a colour format, buffers Z and full, tiling 3, clear bits.
        for bits in [LOADSTORE_BUFFER_ZS | 1 << 8, 3, 5, LOADSTORE_BUFFER_COLOR | 3 << 4, LOADSTORE_BUFFER_COLOR | 3 << 8, LOADSTORE_BUFFER_ZS | STORE_DISABLE_COLOR_CLEAR] {
            assert!(loadstore_surface(bits, 64, 64).is_err(), "bits {bits:#x}");
        }
    }

    #[test]
    fn render_lists_as_linux() {
        let zs = RenderSurface { addr: 0xc800_0000, bits: LOADSTORE_BUFFER_ZS | 1 << 4 };
        let colour = RenderSurface { addr: 0xc000_0000, bits: RENDER_CONFIG_FORMAT_RGBA8888 | RENDER_CONFIG_MEMORY_FORMAT_T };
        let setup = RenderSetup {
            // Two 64x64 tiles.
            width: 128,
            height: 32,
            color_write: Some(colour),
            color_read: None,
            zs_read: None,
            zs_write: Some(zs),
            clear: Some(([0xff00_0000; 2], 0x00ff_ffff, 0)),
            tile_alloc: Some(0xc500_0000),
            decreasing_x: false,
            decreasing_y: false,
            tiles: None,
        };
        let r = rcl(&setup);
        // Clear (14), None store (3 + 7), config (11), then per tile:
        // coordinates, branch, Z/S store, coordinates, colour store.
        assert_eq!(&r[..14], &[&[CLEAR_COLORS][..], &0xff00_0000u32.to_le_bytes(), &0xff00_0000u32.to_le_bytes(), &0x00ff_ffffu32.to_le_bytes(), &[0]].concat()[..]);
        let tile = 3 + 5 + 7 + 3 + 1;
        assert_eq!(r.len(), 14 + 10 + 11 + 2 * tile);
        let t0 = &r[35..35 + tile];
        assert_eq!(&t0[..3], &[TILE_COORDINATES, 0, 0]);
        assert_eq!(t0[8], STORE_TILE_BUFFER_GENERAL);
        assert_eq!(u16_at(t0, 9), zs.bits | STORE_DISABLE_COLOR_CLEAR);
        assert_eq!(u32_at(t0, 11), zs.addr);
        assert_eq!(&t0[15..], &[TILE_COORDINATES, 0, 0, STORE_MS_TILE_BUFFER]);
        assert_eq!(r[r.len() - 1], STORE_MS_TILE_BUFFER_AND_EOF);
        // Loads: colour, then (after a store in None mode) Z/S, then the tile.
        let loads = rcl(&RenderSetup { color_read: Some(RenderSurface { addr: 0xc000_0000, bits: LOADSTORE_BUFFER_COLOR | 1 << 4 }), zs_read: Some(zs), clear: None, zs_write: None, tile_alloc: None, ..setup });
        let t0 = &loads[11..];
        assert_eq!(t0[0], LOAD_TILE_BUFFER_GENERAL);
        assert_eq!(&t0[7..10], &[TILE_COORDINATES, 0, 0]);
        assert_eq!(t0[10], STORE_TILE_BUFFER_GENERAL);
        assert_eq!(t0[17], LOAD_TILE_BUFFER_GENERAL);
        assert_eq!(u32_at(t0, 20), zs.addr);
        assert_eq!(&t0[24..28], &[TILE_COORDINATES, 0, 0, STORE_MS_TILE_BUFFER]);
        // Decreasing X: the first tile is the rightmost.
        let back = rcl(&RenderSetup { decreasing_x: true, clear: None, zs_write: None, tile_alloc: None, ..setup });
        assert_eq!(&back[11..14], &[TILE_COORDINATES, 1, 0]);
    }

    #[test]
    fn render_lists_of_part_of_the_surface_and_depth_only() {
        let zs = RenderSurface { addr: 0xc800_0000, bits: LOADSTORE_BUFFER_ZS | 1 << 4 };
        let colour = RenderSurface { addr: 0xc000_0000, bits: RENDER_CONFIG_FORMAT_RGBA8888 | RENDER_CONFIG_MEMORY_FORMAT_T };
        // 4x3 tiles; only tiles 1,1 to 2,2 as Mesa sends for a scissored draw.
        let setup = RenderSetup {
            width: 256,
            height: 192,
            color_write: Some(colour),
            color_read: None,
            zs_read: None,
            zs_write: None,
            clear: None,
            tile_alloc: Some(0xc500_0000),
            decreasing_x: false,
            decreasing_y: false,
            tiles: Some([1, 1, 2, 2]),
        };
        let r = rcl(&setup);
        // Config (11), then per tile coordinates (3), branch (5), store (1).
        let tile = 3 + 5 + 1;
        assert_eq!(r.len(), 11 + 4 * tile);
        let coords: Vec<_> = r[11..].chunks(tile).map(|t| (t[0], t[1], t[2])).collect();
        assert_eq!(coords, [(TILE_COORDINATES, 1, 1), (TILE_COORDINATES, 2, 1), (TILE_COORDINATES, 1, 2), (TILE_COORDINATES, 2, 2)]);
        // The branch of tile 2,1 goes to block 1 * 4 + 2 of the full surface.
        assert_eq!(u32_at(&r[11 + tile..], 4), 0xc500_0000 + 6 * TILE_ALLOC_INIT_BYTES);
        assert_eq!(r[11 + tile - 1], STORE_MS_TILE_BUFFER);
        assert_eq!(r[r.len() - 1], STORE_MS_TILE_BUFFER_AND_EOF);
        // Decreasing: the first tile is 2,2, the last 1,1.
        let back = rcl(&RenderSetup { decreasing_x: true, decreasing_y: true, ..setup });
        assert_eq!(&back[11..14], &[TILE_COORDINATES, 2, 2]);
        assert_eq!(&back[11 + 3 * tile..11 + 3 * tile + 3], &[TILE_COORDINATES, 1, 1]);
        // Depth only (a shadow map): no colour store, the Z/S store ends the list.
        let depth = rcl(&RenderSetup { color_write: None, zs_write: Some(zs), tiles: None, ..setup });
        assert_eq!(u32_at(&depth, 1), 0);
        assert!(!depth.contains(&STORE_MS_TILE_BUFFER_AND_EOF));
        let end = &depth[depth.len() - 7..];
        assert_eq!(end[0], STORE_TILE_BUFFER_GENERAL);
        assert_eq!(u16_at(end, 1), zs.bits);
        assert_eq!(u32_at(end, 3), zs.addr | LOADSTORE_EOF);
    }

    #[test]
    fn textures_as_linux_reloc_tex() {
        let data = vec![0u8; 3 * 4096 + 64 * 64 * 4];
        let t = tex_bo(&data);
        // 64x64 RGBA8888 (T) at offset 0: P0 gets the BO's address.
        assert_eq!(texture_p0(&t, [Some(0x0000_0000), Some(RGBA_64), None, None]), Ok(0xc400_0000));
        // Low P0 bits (type, mip levels, flip) stay.
        assert_eq!(texture_p0(&t, [Some(0x0000_3100), Some(RGBA_64), None, None]), Ok(0xc400_3100));
        // Past the end of the BO.
        assert!(texture_p0(&t, [Some(0x0000_4000), Some(RGBA_64), None, None]).is_err());
        // Mip levels lie below the base: none at offset 0; level 1 (32x32,
        // 4 KiB) and 2 (16x16 LT, 1 KiB) fit below 0x3000.
        assert!(texture_p0(&t, [Some(0x0000_0001), Some(RGBA_64), None, None]).is_err());
        assert!(texture_p0(&t, [Some(0x0000_3002), Some(RGBA_64), None, None]).is_ok());
        assert!(texture_p0(&t, [Some(0x0000_1002), Some(RGBA_64), None, None]).is_err());
        // Unsupported types (BW1 is 12) and cube maps without a stride.
        assert!(texture_p0(&t, [Some(12 << 4), Some(RGBA_64), None, None]).is_err());
        assert!(texture_p0(&t, [Some(1 << 9), Some(RGBA_64), None, None]).is_err());
        // Six 16x16 faces 4 KiB apart: the last ends at 5 * 4096 + 1024.
        let faces = vec![0u8; 5 * 4096 + 16 * 16 * 4];
        let cube = 1 << 30 | 0x1000;
        assert!(texture_p0(&tex_bo(&faces), [Some(1 << 9), Some(16 << 8 | 16 << 20), Some(cube), None]).is_ok());
        assert!(texture_p0(&tex_bo(&faces[..faces.len() - 1]), [Some(1 << 9), Some(16 << 8 | 16 << 20), Some(cube), None]).is_err());
        // A shader BO is no texture.
        let shader = Bo { shader: qpu::validate(&qpu::bytes(&qpu::FLAT_COLOUR)).ok(), ..tex_bo(&data) };
        assert!(texture_p0(&shader, [Some(0), Some(RGBA_64), None, None]).is_err());
    }

    #[test]
    fn a_textured_gl_record_gets_the_texture_address() {
        use qpu::{MUX_A, alu, nop};
        let mut f = gl_fixture();
        f.fs = qpu::bytes(&[
            alu(qpu::SIG_NONE, qpu::W_TMU0_T, 0, MUX_A),
            alu(qpu::SIG_NONE, qpu::W_TMU0_S, 0, MUX_A),
            nop(qpu::SIG_LOAD_TMU0),
            alu(qpu::SIG_NONE, qpu::W_TLB_COLOR_ALL, 0, MUX_A),
            nop(qpu::SIG_PROG_END),
            nop(qpu::SIG_NONE),
            nop(qpu::SIG_NONE),
        ]);
        let data = vec![0u8; 64 * 64 * 4];
        let mut bos = gl_bos(&f);
        bos.push(tex_bo(&data));
        let mut rec = gl_triangle_rec(0, 3, 4, 2, 0);
        rec.fs_uniforms = vec![0, RGBA_64];
        rec.fs_textures = vec![5];
        let bcl = gl_triangle_bcl(256, 256, 1, 2, 2);
        let run = |rec: &GlShaderRec| validate(&BinJob { bcl: &bcl, recs: &[], gl_recs: std::slice::from_ref(rec), bos: &bos, width: 256, height: 256 }, &LAYOUT);
        let v = run(&rec).unwrap();
        assert_eq!(&v.uniforms[..2], &[0xc400_0000, RGBA_64]);
        // No texture BO, a texture too small, a threaded flag.
        let mut none = gl_triangle_rec(0, 3, 4, 2, 0);
        none.fs_uniforms = vec![0, RGBA_64];
        assert!(run(&none).unwrap_err().contains("texture BOs"));
        let mut big = gl_triangle_rec(0, 3, 4, 2, 0);
        big.fs_uniforms = vec![0, 128 << 8 | 64 << 20];
        big.fs_textures = vec![5];
        assert!(run(&big).unwrap_err().contains("texture sample 0"));
        let mut threaded = gl_triangle_rec(0, 3, 4, 2, 0);
        threaded.fs_uniforms = vec![0, RGBA_64];
        threaded.fs_textures = vec![5];
        threaded.flags &= !GL_REC_SINGLE_THREAD;
        assert!(run(&threaded).unwrap_err().contains("thread mode"));
    }

    #[test]
    fn the_gl_triangle_passes_with_real_addresses() {
        let f = gl_fixture();
        let v = gl_run(&gl_triangle_bcl(256, 256, 1, 2, 2), &[gl_triangle_rec(0, 3, 4, 2, 0xff00_ff00)], &f).unwrap();
        assert_eq!(v.primitives, 1);
        let gs = v.bcl.iter().position(|&b| b == GL_SHADER_STATE).unwrap();
        assert_eq!(u32_at(&v.bcl, gs + 1), LAYOUT.recs | 2);
        // 36 + 2 x 8 bytes, padded to 64.
        assert_eq!(v.recs.len(), 64);
        assert_eq!(u16_at(&v.recs, 0), GL_REC_SINGLE_THREAD | GL_REC_CLIPPED);
        assert_eq!(&v.recs[2..4], &[1, 0]);
        assert_eq!(u32_at(&v.recs, 4), 0xc100_0000);
        assert_eq!(u32_at(&v.recs, 8), LAYOUT.uniforms);
        // Vertex shader: attribute 1, 12 bytes; coordinate shader: both, 28.
        assert_eq!(&v.recs[12..16], &[0, 0, 0b10, 12]);
        assert_eq!(u32_at(&v.recs, 16), 0xc110_0000);
        assert_eq!(&v.recs[24..28], &[0, 0, 0b11, 28]);
        assert_eq!(u32_at(&v.recs, 28), 0xc120_0000);
        // Attribute records: address, size - 1, stride, VPM offsets.
        assert_eq!(u32_at(&v.recs, 36), 0xc300_0000);
        assert_eq!(&v.recs[40..44], &[15, 28, 0, 0]);
        assert_eq!(u32_at(&v.recs, 44), 0xc300_0010);
        assert_eq!(&v.recs[48..52], &[11, 28, 0, 16]);
        assert_eq!(v.uniforms, vec![0xff00_ff00]);
    }

    #[test]
    fn gl_records_are_checked() {
        let f = gl_fixture();
        let bcl = gl_triangle_bcl(256, 256, 1, 2, 2);
        let rec = || gl_triangle_rec(0, 3, 4, 2, 0);
        let bad = |change: &dyn Fn(&mut GlShaderRec), why: &str| {
            let mut r = rec();
            change(&mut r);
            let e = gl_run(&bcl, &[r], &f).unwrap_err();
            assert!(e.contains(why), "{e}");
        };
        // A fragment shader where a vertex shader belongs, and back.
        bad(&|r| r.vs_bo = 0, "checked as a Fragment");
        bad(&|r| r.fs_bo = 4, "checked as a Vertex");
        // A BO that is no shader at all.
        bad(&|r| r.cs_bo = 2, "did not pass");
        bad(&|r| r.fs_uniforms.clear(), "uniforms");
        bad(&|r| r.flags |= 1 << 1, "flags");
        bad(&|r| r.cs_attrs = 0b100, "selects");
        bad(&|r| r.attrs[1].cs_vpm_offset = 20, "VPM offset");
        bad(&|r| r.attrs[0].size = 0, "1 to 64");
        bad(&|r| r.attrs[1].offset = 80, "past BO");
        // The third vertex ends at 3 x 28 = 84; an offset of 4 moves
        // attribute 1 of index 2 past it.
        bad(&|r| r.attrs[1].offset = 20, "past BO 2");
        // The attribute count in the packet must match the record.
        let e = gl_run(&gl_triangle_bcl(256, 256, 1, 2, 3), &[rec()], &f).unwrap_err();
        assert!(e.contains("attribute arrays"), "{e}");
        // Extended records and high bits are rejected.
        let mut b = bcl.clone();
        let gs = b.iter().position(|&x| x == GL_SHADER_STATE).unwrap();
        b[gs + 1] |= 1 << 3;
        assert!(gl_run(&b, &[rec()], &f).unwrap_err().contains("extended"));
        b[gs + 1] = 2;
        b[gs + 2] = 1;
        assert!(gl_run(&b, &[rec()], &f).unwrap_err().contains("low four bits"));
        // No GL record for the packet.
        assert!(gl_run(&bcl, &[], &f).unwrap_err().contains("GL records"));
        // A maximum index past the vertices.
        assert!(gl_run(&gl_triangle_bcl(256, 256, 1, 3, 2), &[rec()], &f).unwrap_err().contains("past BO"));
    }

    #[test]
    fn gl_vertex_matches_the_nv_screen_position() {
        // Xs/Ys relative to the centre, which VIEWPORT_OFFSET adds back.
        let v = gl_vertex(256, 256, 32, 224);
        assert_eq!(v[4] & 0xffff, ((32i32 - 128) * 16) as i16 as u16 as u32);
        assert_eq!(v[4] >> 16, ((224i32 - 128) * 16) as i16 as u16 as u32);
        assert_eq!(f32::from_bits(v[0]), -0.75);
        assert_eq!(f32::from_bits(v[1]), -0.75);
    }

    #[test]
    fn the_triangle_passes_with_real_addresses() {
        let f = fixture();
        let v = run(&triangle_bcl(256, 256, 1, 2), &[rec()], &f).unwrap();
        assert_eq!((v.tiles_x, v.tiles_y, v.primitives), (4, 4, 1));
        // Binning config: tile alloc, size, tile state, 4x4, flags.
        assert_eq!(u32_at(&v.bcl, 1), LAYOUT.tile_alloc);
        assert_eq!(u32_at(&v.bcl, 5), LAYOUT.tile_alloc_size);
        assert_eq!(u32_at(&v.bcl, 9), LAYOUT.tile_state);
        assert_eq!(v.bcl[15], 0x44);
        // GEM_HANDLES is gone; the shader state and the indices point to
        // the daemon's record and the index BO.
        assert!(!v.bcl.contains(&GEM_HANDLES));
        let ns = v.bcl.iter().position(|&b| b == NV_SHADER_STATE).unwrap();
        assert_eq!(u32_at(&v.bcl, ns + 1), LAYOUT.recs);
        assert_eq!(*v.bcl.last().unwrap(), FLUSH_ALL);
        // The record: flags, stride, uniforms, varyings, shader, uniforms, vertices.
        assert_eq!(&v.recs[..4], &[1, 12, 1, 0]);
        assert_eq!(u32_at(&v.recs, 4), 0xc100_0000);
        assert_eq!(u32_at(&v.recs, 8), LAYOUT.uniforms);
        assert_eq!(u32_at(&v.recs, 12), 0xc300_0000);
        assert_eq!(v.uniforms, vec![0xff00_ff00]);
    }

    #[test]
    fn branches_and_unknown_packets_are_rejected() {
        let f = fixture();
        let mut bcl = triangle_bcl(256, 256, 1, 2);
        let flush = bcl.pop().unwrap();
        for bad in [[BRANCH, 0, 0, 0, 0], [BRANCH_TO_SUB_LIST, 0, 0, 0, 0], [7, 0, 0, 0, 0], [200, 0, 0, 0, 0]] {
            let mut b = bcl.clone();
            b.extend_from_slice(&bad);
            b.push(flush);
            assert!(run(&b, &[rec()], &f).is_err(), "packet {}", bad[0]);
        }
    }

    #[test]
    fn index_and_vertex_bounds() {
        let f = fixture();
        // An index above the maximum index.
        let mut g = fixture();
        g.indices[2] = 5;
        assert!(run(&triangle_bcl(256, 256, 1, 2), &[rec()], &g).unwrap_err().contains("above the maximum"));
        // A maximum index past the vertex BO (3 vertices of 12 bytes).
        assert!(run(&triangle_bcl(256, 256, 1, 3), &[rec()], &f).unwrap_err().contains("past the vertex BO"));
        // Indices past the index BO.
        let mut bcl = triangle_bcl(256, 256, 1, 2);
        let ip = bcl.iter().position(|&b| b == INDEXED_PRIMITIVE_LIST).unwrap();
        bcl[ip + 2] = 9;
        assert!(run(&bcl, &[rec()], &f).unwrap_err().contains("past the index BO"));
        // A BO index that does not exist.
        assert!(run(&triangle_bcl(256, 256, 7, 2), &[rec()], &f).is_err());
    }

    #[test]
    fn shader_records_are_checked() {
        let f = fixture();
        let bcl = triangle_bcl(256, 256, 1, 2);
        let mut r = rec();
        r.shader_bo = 2; // not a checked shader
        assert!(run(&bcl, &[r], &f).unwrap_err().contains("shader check"));
        let mut r = rec();
        r.uniforms.clear();
        assert!(run(&bcl, &[r], &f).unwrap_err().contains("uniforms"));
        let mut r = rec();
        r.stride = 8;
        assert!(run(&bcl, &[r], &f).is_err());
        let mut r = rec();
        r.flags = 0x80;
        assert!(run(&bcl, &[r], &f).is_err());
        // NV_SHADER_STATE naming a record that does not exist.
        assert!(run(&bcl, &[], &f).is_err());
    }

    #[test]
    fn structure_is_checked() {
        let f = fixture();
        let bcl = triangle_bcl(256, 256, 1, 2);
        // No flush at the end.
        assert!(run(&bcl[..bcl.len() - 1], &[rec()], &f).unwrap_err().contains("flush"));
        // A cut-off packet.
        assert!(run(&bcl[..bcl.len() - 3], &[rec()], &f).is_err());
        // Wrong tile counts, and multisampling.
        let mut b = bcl.clone();
        b[13] = 5;
        assert!(run(&b, &[rec()], &f).is_err());
        let mut b = bcl.clone();
        b[15] = 1;
        assert!(run(&b, &[rec()], &f).is_err());
        // A second START_TILE_BINNING.
        let mut b = bcl.clone();
        b.insert(b.len() - 1, START_TILE_BINNING);
        assert!(run(&b, &[rec()], &f).is_err());
        // Something before the binning configuration.
        let mut b = vec![CLIP_WINDOW, 0, 0, 0, 0, 0, 0, 0, 0];
        b.extend_from_slice(&bcl);
        assert!(run(&b, &[rec()], &f).is_err());
    }

    #[test]
    fn render_list_branches_per_tile() {
        let rcl = render_list(0xc000_1000, RENDER_CONFIG_FORMAT_RGBA8888, 128, 64, 0xff00_0000, Some(0xc500_0000));
        // clear 14 + config 11 + None store 3 + 7 + 2 tiles x (3 + 5 + 1)
        assert_eq!(rcl.len(), 14 + 11 + 3 + 7 + 2 * 9);
        assert_eq!(*rcl.last().unwrap(), STORE_MS_TILE_BUFFER_AND_EOF);
        let b = rcl.iter().rposition(|&x| x == BRANCH_TO_SUB_LIST).unwrap();
        assert_eq!(u32_at(&rcl, b + 1), 0xc500_0000 + TILE_ALLOC_INIT_BYTES);
        // Step 1's list: no branches.
        let clear = render_list(0xc000_1000, RENDER_CONFIG_FORMAT_RGBA8888, 256, 256, 0, None);
        assert_eq!(clear.len(), 14 + 11 + 3 + 7 + 16 * 4);
    }
    #[test]
    fn increment_semaphore_only_before_the_final_flush() {
        let f = gl_fixture();
        let rec = gl_triangle_rec(0, 3, 4, 2, 0xff00_ff00);
        let bcl = gl_triangle_bcl(256, 256, 1, 2, 2);
        let n = bcl.len();
        // Linux's end: INCREMENT_SEMAPHORE, FLUSH. Dropped from the copy.
        let mut linux = bcl.clone();
        linux.insert(n - 1, INCREMENT_SEMAPHORE);
        let v = gl_run(&linux, std::slice::from_ref(&rec), &f).unwrap();
        assert_eq!(v.bcl, gl_run(&bcl, std::slice::from_ref(&rec), &f).unwrap().bcl);
        // Anywhere else, or twice: rejected.
        let mut early = bcl.clone();
        early.insert(n - 15, INCREMENT_SEMAPHORE);
        assert!(gl_run(&early, std::slice::from_ref(&rec), &f).unwrap_err().contains("right before the final flush"));
        let mut twice = linux.clone();
        twice.insert(n - 1, INCREMENT_SEMAPHORE);
        assert!(gl_run(&twice, std::slice::from_ref(&rec), &f).unwrap_err().contains("second INCREMENT_SEMAPHORE"));
        let mut last = bcl.clone();
        last.push(INCREMENT_SEMAPHORE);
        assert!(gl_run(&last, std::slice::from_ref(&rec), &f).is_err());
    }

    #[test]
    fn gl_shader_states_in_order() {
        let mut bcl = gl_triangle_bcl(256, 256, 1, 2, 2);
        assert_eq!(gl_shader_states(&bcl), vec![2]);
        bcl.pop();
        bcl.extend_from_slice(&[GL_SHADER_STATE, 0x08, 0, 0, 0, GL_SHADER_STATE, 0xf3, 0xff, 0, 0, FLUSH]);
        assert_eq!(gl_shader_states(&bcl), vec![2, 8, 3]);
        assert_eq!(gl_shader_states(&[GL_SHADER_STATE, 1, 0]), Vec::<u32>::new());
    }
}
