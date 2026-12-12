// SPDX-License-Identifier: GPL-2.0-only
//
// QPU shader check for V3D 2.1 (redox-rpi#664 step 2), a subset of Linux
// v6.12 drivers/gpu/drm/vc4/vc4_validate_shaders.c. V3D 2.1 has no MMU, so
// a shader that could reach memory on its own must not run. This subset
// allows what a fragment shader without textures needs: the accumulators
// and the register files, uniforms, varyings, the SFU, the tile buffer
// (colour, Z, stencil), and the scoreboard and program-end signals. It
// rejects everything that moves memory: VPM DMA (VPMVCD_SETUP, VPM_ADDR),
// the TMUs, the uniforms address, branches and host interrupts. Texture
// sampling (with Linux's texture parameter checks) comes with step 3.
//
// Step 3a adds vertex and coordinate shaders (`Kind::Vertex`): they also
// read their attributes from the VPM and write the shaded vertex back, so
// they may read and write the VPM and write the VPM read and write setup
// (VPMVCD_RD_SETUP, VPMVCD_WR_SETUP). As Linux says, setup alone cannot
// move memory: only a write to VPM_ADDR starts a VPM DMA, and that stays
// rejected. They may not touch the tile buffer, which they do not own.
//
// Stage b of the Mesa work (redox-rpi#664) adds texturing as Linux has
// it: writes to the TMU parameter registers (TMU0_S..TMU1_B) each take the
// next uniform as a texture parameter; the write to S submits the request,
// and the check records where P0..P3 of that sample sit in the uniforms.
// At submit time cl.rs puts the texture BO's address into P0, after
// Linux's reloc_tex() checks (format, size, mip levels, cube maps). Texture
// results come back with LOAD_TMU0/1. Direct TMU reads (S without
// parameters, Mesa's uniform buffers) stay rejected. Threaded fragment
// shaders (THREAD_SWITCH, LAST_THREAD_SWITCH) are allowed as in Linux: at
// least three instructions between switches, and no reads of registers 16
// to 31, which belong to the other thread. Fragment shaders may also load
// the tile buffer colour (COLOR_LOAD) for blending.
//
// Encoding (vc4_qpu_defines.h, VideoCore IV 3D Architecture Reference
// Guide): one 64-bit instruction, bits 63:60 signal, 51:49 add condition,
// 48:46 mul condition, 44 write swap, 43:38 add write address, 37:32 mul
// write address, 31:29 mul op, 28:24 add op, 23:18 read address A, 17:12
// read address B, 11:0 the four input multiplexers.

pub const SIG_NONE: u64 = 1;
pub const SIG_THREAD_SWITCH: u64 = 2;
pub const SIG_PROG_END: u64 = 3;
pub const SIG_WAIT_FOR_SCOREBOARD: u64 = 4;
pub const SIG_SCOREBOARD_UNLOCK: u64 = 5;
pub const SIG_LAST_THREAD_SWITCH: u64 = 6;
pub const SIG_COLOR_LOAD: u64 = 8;
pub const SIG_LOAD_TMU0: u64 = 10;
pub const SIG_LOAD_TMU1: u64 = 11;
pub const SIG_SMALL_IMM: u64 = 13;
pub const SIG_LOAD_IMM: u64 = 14;

// Write addresses (both register files; 0..31 are registers).
const W_ACC0: u64 = 32; // r0..r3: 32..35
const W_ACC3: u64 = 35;
const W_ACC5: u64 = 37;
const W_NOP: u64 = 39;
const W_TLB_STENCIL_SETUP: u64 = 43;
const W_TLB_Z: u64 = 44;
const W_TLB_COLOR_MS: u64 = 45;
pub const W_TLB_COLOR_ALL: u64 = 46;
const W_TLB_ALPHA_MASK: u64 = 47;
/// VPM write (both register files).
pub const W_VPM: u64 = 48;
/// VPMVCD_RD_SETUP on register file A, VPMVCD_WR_SETUP on file B.
pub const W_VPMVCD_SETUP: u64 = 49;
const W_SFU_RECIP: u64 = 52; // RECIP, RECIPSQRT, EXP, LOG: 52..55
const W_SFU_LOG: u64 = 55;
/// TMU0_S, _T, _R, _B, then the same for TMU1: 56..63.
pub const W_TMU0_S: u64 = 56;
#[cfg(test)]
pub const W_TMU0_T: u64 = 57;
pub const W_TMU1_S: u64 = 60;
const W_TMU1_B: u64 = 63;

// Read addresses.
pub const R_UNIF: u64 = 32;
const R_VARY: u64 = 35;
const R_ELEM_QPU: u64 = 38;
pub const R_NOP: u64 = 39;
const R_XY_PIXEL_COORD: u64 = 41;
const R_MS_REV_FLAGS: u64 = 42;
/// VPM read (both register files).
pub const R_VPM: u64 = 48;
/// VPM_LD_BUSY (file A) and VPM_ST_BUSY (file B).
const R_VPM_BUSY: u64 = 49;
/// VPM_LD_WAIT (file A) and VPM_ST_WAIT (file B).
const R_VPM_WAIT: u64 = 50;

/// Which pipeline stage a shader is checked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Fragment,
    /// A vertex or a coordinate shader: same rules.
    Vertex,
}

/// The add op OR, the usual move.
pub const A_OR: u64 = 21;
/// The input multiplexer for register file A.
pub const MUX_A: u64 = 6;

/// Texture samples one shader may make; Linux has no limit, Mesa's vc4
/// has 16 samplers a stage.
pub const MAX_SAMPLES: usize = 32;
/// No such parameter in a texture sample.
pub const NO_PARAM: u16 = u16::MAX;

/// One texture sample: the uniforms (indices into the shader's uniforms)
/// that hold its parameters P0 to P3; P0 and P1 always, P2 and P3 when
/// the shader wrote R or B.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TexSample {
    pub params: [u16; 4],
}

/// What the check found out about a shader.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ShaderInfo {
    /// Uniforms the shader reads, which a shader record must supply;
    /// texture parameters included.
    pub uniforms: u32,
    /// Instructions, the program end's two delay slots included.
    pub instructions: u32,
    pub kind: Kind,
    /// Uses thread switches: needs a shader record without the single
    /// thread flag, and only as a fragment shader.
    pub threaded: bool,
    /// Texture samples, in the order of their uniforms; the shader record
    /// stream names one texture BO for each, before the uniforms.
    pub textures: u8,
    pub samples: [TexSample; MAX_SAMPLES],
}

impl ShaderInfo {
    pub fn samples(&self) -> &[TexSample] {
        &self.samples[..self.textures as usize]
    }
}

fn field(inst: u64, shift: u32, bits: u32) -> u64 {
    (inst >> shift) & ((1 << bits) - 1)
}

fn write_ok(waddr: u64, kind: Kind) -> bool {
    let common = matches!(waddr, 0..=31 | W_ACC0..=W_ACC3 | W_ACC5 | W_NOP | W_SFU_RECIP..=W_SFU_LOG);
    common
        || match kind {
            Kind::Fragment => matches!(
                waddr,
                W_TLB_STENCIL_SETUP | W_TLB_Z | W_TLB_COLOR_MS | W_TLB_COLOR_ALL | W_TLB_ALPHA_MASK
            ),
            Kind::Vertex => matches!(waddr, W_VPM | W_VPMVCD_SETUP),
        }
}

fn read_ok(raddr: u64, kind: Kind) -> bool {
    let common = matches!(raddr, 0..=31 | R_UNIF | R_ELEM_QPU | R_NOP);
    common
        || match kind {
            Kind::Fragment => matches!(raddr, R_VARY | R_XY_PIXEL_COORD | R_MS_REV_FLAGS),
            Kind::Vertex => matches!(raddr, R_VPM | R_VPM_BUSY | R_VPM_WAIT),
        }
}

/// Checks a fragment shader; `code` is the shader BO's contents, from its
/// first byte. Ok with what the shader reads, or why it may not run.
pub fn validate(code: &[u8]) -> Result<ShaderInfo, String> {
    validate_kind(code, Kind::Fragment)
}

/// Checks a shader for the stage `kind`.
pub fn validate_kind(code: &[u8], kind: Kind) -> Result<ShaderInfo, String> {
    const MAX_INSTRUCTIONS: usize = 4096;
    if code.is_empty() || code.len() % 8 != 0 {
        return Err(format!("shader size {} is not a whole number of instructions", code.len()));
    }
    let count = code.len() / 8;
    if count > MAX_INSTRUCTIONS {
        return Err(format!("{count} instructions, at most {MAX_INSTRUCTIONS}"));
    }
    let mut uniforms = 0u32;
    let mut end = None;
    // Parameters written to each TMU since its last submit.
    let mut tmu_params = [[NO_PARAM; 4]; 2];
    let mut tmu_writes = [0usize; 2];
    let mut samples = [TexSample { params: [NO_PARAM; 4] }; MAX_SAMPLES];
    let mut textures = 0usize;
    let mut last_switch: Option<usize> = None;
    let mut upper_registers = false;
    for i in 0..count {
        let inst = u64::from_le_bytes(code[i * 8..i * 8 + 8].try_into().unwrap());
        let sig = field(inst, 60, 4);
        let at = |what: String| format!("instruction {i} ({inst:#018x}): {what}");
        match sig {
            SIG_NONE | SIG_WAIT_FOR_SCOREBOARD | SIG_SCOREBOARD_UNLOCK | SIG_SMALL_IMM | SIG_LOAD_IMM | SIG_LOAD_TMU0 | SIG_LOAD_TMU1 => {}
            SIG_COLOR_LOAD if kind == Kind::Fragment => {}
            SIG_THREAD_SWITCH | SIG_LAST_THREAD_SWITCH => {
                if kind != Kind::Fragment {
                    return Err(at("thread switch: only fragment shaders may be threaded".into()));
                }
                if last_switch.is_some_and(|l| i < l + 3) {
                    return Err(at("thread switch less than three instructions after the last".into()));
                }
                last_switch = Some(i);
            }
            SIG_PROG_END => {
                if end.is_some() {
                    return Err(at("a second program end".into()));
                }
                end = Some(i);
            }
            _ => return Err(at(format!("signal {sig} is not allowed (branches, coverage and alpha mask loads, breakpoints)"))),
        }
        let (waddr_add, waddr_mul) = (field(inst, 38, 6), field(inst, 32, 6));
        let is_tmu = |w: u64| (W_TMU0_S..=W_TMU1_B).contains(&w);
        if is_tmu(waddr_add) && is_tmu(waddr_mul) {
            return Err(at("both units write texture parameters".into()));
        }
        let (raddr_a, raddr_b) = (field(inst, 18, 6), field(inst, 12, 6));
        // With a small immediate, read address B is the immediate; a load
        // immediate reads nothing.
        let reads_uniform = sig != SIG_LOAD_IMM && (raddr_a == R_UNIF || (sig != SIG_SMALL_IMM && raddr_b == R_UNIF));
        for (unit, waddr) in [("add", waddr_add), ("mul", waddr_mul)] {
            if is_tmu(waddr) {
                // check_tmu_write(): each write takes the next uniform as a
                // parameter, so the instruction may not read one itself.
                let tmu = usize::from(waddr >= W_TMU1_S);
                let submit = waddr == W_TMU0_S || waddr == W_TMU1_S;
                if submit && tmu_writes[tmu] == 0 {
                    return Err(at(format!("{unit} unit: a direct TMU{tmu} read (S without parameters) is not supported")));
                }
                if reads_uniform {
                    return Err(at("a uniform read in the same instruction as a texture parameter".into()));
                }
                if tmu_writes[tmu] == 4 {
                    return Err(at(format!("TMU{tmu} got a fifth parameter before its submit")));
                }
                tmu_params[tmu][tmu_writes[tmu]] = uniforms as u16;
                tmu_writes[tmu] += 1;
                uniforms += 1;
                if submit {
                    if textures == MAX_SAMPLES {
                        return Err(at(format!("more than {MAX_SAMPLES} texture samples")));
                    }
                    samples[textures] = TexSample { params: tmu_params[tmu] };
                    textures += 1;
                    tmu_params[tmu] = [NO_PARAM; 4];
                    tmu_writes[tmu] = 0;
                }
            } else if !write_ok(waddr, kind) {
                return Err(at(format!("{unit} unit writes address {waddr}, which may reach memory or is not allowed")));
            }
        }
        if sig == SIG_LOAD_IMM {
            continue;
        }
        if !read_ok(raddr_a, kind) {
            return Err(at(format!("reads address {raddr_a} from register file A")));
        }
        if sig != SIG_SMALL_IMM && !read_ok(raddr_b, kind) {
            return Err(at(format!("reads address {raddr_b} from register file B")));
        }
        // One uniform per instruction, even when both files name it.
        if reads_uniform {
            uniforms += 1;
        }
        if (16..32).contains(&raddr_a) || (sig != SIG_SMALL_IMM && (16..32).contains(&raddr_b)) {
            upper_registers = true;
        }
        if uniforms > u32::from(u16::MAX - 1) {
            return Err(at("too many uniforms".into()));
        }
    }
    if tmu_writes != [0, 0] {
        return Err("texture parameters without their submit (a write to S)".into());
    }
    let threaded = last_switch.is_some();
    if threaded && upper_registers {
        return Err("threaded, but reads registers 16 to 31, which belong to the other thread".into());
    }
    match end {
        Some(e) if e + 3 == count => Ok(ShaderInfo { uniforms, instructions: count as u32, kind, threaded, textures: textures as u8, samples }),
        Some(e) => Err(format!(
            "the program end is instruction {e}; it must be followed by exactly its two delay slots ({count} instructions)"
        )),
        None => Err("no program end".into()),
    }
}

/// One instruction: add `or waddr, a, a` reading register file A at
/// `raddr_a`, mul nop, with signal `sig`. `nop` with waddr and raddr nop.
pub const fn alu(sig: u64, waddr_add: u64, raddr_a: u64, mux: u64) -> u64 {
    let op = if waddr_add == W_NOP { 0 } else { A_OR };
    let cond_add = if waddr_add == W_NOP { 0 } else { 1 };
    (sig << 60)
        | (cond_add << 49)
        | (waddr_add << 38)
        | (W_NOP << 32)
        | (op << 24)
        | (raddr_a << 18)
        | (R_NOP << 12)
        | (mux << 9)
        | (mux << 6)
}

pub const fn nop(sig: u64) -> u64 {
    alu(sig, W_NOP, R_NOP, 0)
}

/// The fixed fragment shader of step 2: every fragment gets the colour
/// in its one uniform (RGBA8888 as the tile buffer holds it). Single
/// threaded (shader record flag 1); it waits for the scoreboard before
/// it writes the tile buffer and unlocks it in the last delay slot.
pub const FLAT_COLOUR: [u64; 4] = [
    nop(SIG_WAIT_FOR_SCOREBOARD),
    // or tlb_color_all, unif, unif ; thread end
    alu(SIG_PROG_END, W_TLB_COLOR_ALL, R_UNIF, MUX_A),
    nop(SIG_NONE),
    nop(SIG_SCOREBOARD_UNLOCK),
];

/// Load immediate: `imm` to `waddr` (register file B when `file_b`).
pub const fn ldi(waddr: u64, file_b: bool, imm: u32) -> u64 {
    (SIG_LOAD_IMM << 60) | (1 << 49) | ((file_b as u64) << 44) | (waddr << 38) | (W_NOP << 32) | imm as u64
}

/// VPM generic block read and write setup, as Mesa vc4 writes them:
/// horizontal, 32-bit, stride 1, from VPM address 0; a read of `words`
/// rows (1 to 16; 16 is encoded as 0).
pub const fn vpm_read_setup(words: u32) -> u32 {
    0x0000_1a00 | ((words & 0xf) << 20)
}
pub const VPM_WRITE_SETUP: u32 = 0x0000_1a00;

/// A vertex or coordinate shader that copies `words` VPM rows to its
/// output unchanged: the client hands over shaded vertices as attributes
/// (step 3a, no arithmetic yet). Three nops keep the first VPM read well
/// behind the read setup.
pub fn pass_through(words: u32) -> Vec<u64> {
    let mut code = vec![
        ldi(W_VPMVCD_SETUP, false, vpm_read_setup(words)),
        ldi(W_VPMVCD_SETUP, true, VPM_WRITE_SETUP),
        nop(SIG_NONE),
        nop(SIG_NONE),
        nop(SIG_NONE),
    ];
    for _ in 0..words {
        // or vpm, vpm, vpm
        code.push(alu(SIG_NONE, W_VPM, R_VPM, MUX_A));
    }
    code.extend([nop(SIG_PROG_END), nop(SIG_NONE), nop(SIG_NONE)]);
    code
}

pub fn bytes(code: &[u64]) -> Vec<u8> {
    code.iter().flat_map(|i| i.to_le_bytes()).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The shaders of the triangle as C arrays for `c/vc4tri.c`, which
    /// draws it through relibc's ioctl() (redox-rpi#1104).
    fn c_header() -> String {
        let mut h = String::from("/* The triangle's shaders, from src/bin/v3d21/qpu.rs: FLAT_COLOUR,\n * pass_through(3) and pass_through(7). Generated; the test\n * c_header_matches checks it. Do not edit. */\n");
        for (name, code) in [("vc4tri_fs", FLAT_COLOUR.to_vec()), ("vc4tri_vs", pass_through(3)), ("vc4tri_cs", pass_through(7))] {
            h += &format!("static const uint64_t {name}[] = {{\n");
            for i in code {
                h += &format!("    0x{i:016x}ull,\n");
            }
            h += "};\n";
        }
        h
    }

    #[test]
    fn c_header_matches() {
        let want = c_header();
        assert!(include_str!("../../../c/vc4tri_shaders.h") == want, "c/vc4tri_shaders.h is out of date; it should be:\n{want}");
    }

    #[test]
    fn known_encodings() {
        // As in the widely used VideoCore IV hello-triangle shader:
        // "nop ; nop" and "or tlbc, r3, r3 ; thrend".
        assert_eq!(nop(SIG_NONE), 0x1000_09e7_009e_7000);
        assert_eq!(nop(SIG_SCOREBOARD_UNLOCK), 0x5000_09e7_009e_7000);
        let tlbc_r3 = alu(SIG_PROG_END, W_TLB_COLOR_ALL, R_NOP, 3);
        assert_eq!(tlbc_r3 >> 32, 0x3002_0ba7);
        assert_eq!(tlbc_r3 & 0xffff_ffff, 0x159e_76c0);
    }

    #[test]
    fn flat_colour_passes_with_one_uniform() {
        assert_eq!(validate(&bytes(&FLAT_COLOUR)), Ok(ShaderInfo { uniforms: 1, instructions: 4, kind: Kind::Fragment, threaded: false, textures: 0, samples: [TexSample { params: [NO_PARAM; 4] }; MAX_SAMPLES] }));
    }

    #[test]
    fn memory_writes_are_rejected() {
        for waddr in [36, 38, 40, 48, 49, 50, 56, 60] {
            let code = [alu(SIG_NONE, waddr, R_UNIF, MUX_A), nop(SIG_PROG_END), nop(SIG_NONE), nop(SIG_NONE)];
            assert!(validate(&bytes(&code)).is_err(), "waddr {waddr}");
        }
    }

    #[test]
    fn bad_signals_and_ends_are_rejected() {
        let branch = [nop(15), nop(SIG_PROG_END), nop(SIG_NONE), nop(SIG_NONE)];
        assert!(validate(&bytes(&branch)).is_err());
        let coverage_load = [nop(7), nop(SIG_PROG_END), nop(SIG_NONE), nop(SIG_NONE)];
        assert!(validate(&bytes(&coverage_load)).is_err());
        let no_end = [nop(SIG_NONE), nop(SIG_NONE)];
        assert!(validate(&bytes(&no_end)).is_err());
        let code_after_end = [nop(SIG_PROG_END), nop(SIG_NONE), nop(SIG_NONE), nop(SIG_NONE)];
        assert!(validate(&bytes(&code_after_end)).is_err());
        let two_ends = [nop(SIG_PROG_END), nop(SIG_PROG_END), nop(SIG_NONE), nop(SIG_NONE)];
        assert!(validate(&bytes(&two_ends)).is_err());
        assert!(validate(&[0; 12]).is_err());
    }

    #[test]
    fn vpm_reads_are_rejected() {
        let code = [alu(SIG_NONE, W_ACC0, 48, MUX_A), nop(SIG_PROG_END), nop(SIG_NONE), nop(SIG_NONE)];
        assert!(validate(&bytes(&code)).is_err());
    }

    #[test]
    fn uniforms_are_counted_on_both_files() {
        let b_unif = (SIG_NONE << 60) | (1 << 49) | (W_ACC0 << 38) | (W_NOP << 32) | (A_OR << 24) | (R_NOP << 18) | (R_UNIF << 12) | (7 << 9) | (7 << 6);
        let code = [b_unif, nop(SIG_PROG_END), nop(SIG_NONE), nop(SIG_NONE)];
        assert_eq!(validate(&bytes(&code)).unwrap().uniforms, 1);
    }

    #[test]
    fn pass_through_is_a_vertex_shader_only() {
        let code = bytes(&pass_through(7));
        assert_eq!(validate_kind(&code, Kind::Vertex), Ok(ShaderInfo { uniforms: 0, instructions: 15, kind: Kind::Vertex, threaded: false, textures: 0, samples: [TexSample { params: [NO_PARAM; 4] }; MAX_SAMPLES] }));
        // A fragment shader may not touch the VPM.
        assert!(validate(&code).is_err());
        // A vertex shader may not write the tile buffer.
        assert!(validate_kind(&bytes(&FLAT_COLOUR), Kind::Vertex).is_err());
    }

    #[test]
    fn vertex_shaders_may_not_start_a_vpm_dma() {
        // VPM_ADDR (50) starts a DMA on either register file; host
        // interrupts, the uniforms address and the TMUs stay out too.
        for waddr in [50, 38, 40, 56, 60] {
            let code = [alu(SIG_NONE, waddr, R_VPM, MUX_A), nop(SIG_PROG_END), nop(SIG_NONE), nop(SIG_NONE)];
            assert!(validate_kind(&bytes(&code), Kind::Vertex).is_err(), "waddr {waddr}");
            let ldi_b = [ldi(waddr, true, 0), nop(SIG_PROG_END), nop(SIG_NONE), nop(SIG_NONE)];
            assert!(validate_kind(&bytes(&ldi_b), Kind::Vertex).is_err(), "ldi waddr {waddr}");
        }
    }

    /// A fragment shader as Mesa's vc4 writes a texture2D(): T, then S
    /// from registers, the result back with LOAD_TMU0, a uniform colour
    /// before and after.
    fn textured(t_unit: u64) -> Vec<u64> {
        vec![
            alu(SIG_NONE, 0, R_UNIF, MUX_A),        // uniform 0
            alu(SIG_NONE, t_unit, 1, MUX_A),        // P0 = uniform 1
            alu(SIG_NONE, W_TMU0_S, 2, MUX_A),      // P1 = uniform 2, submit
            nop(SIG_LOAD_TMU0),
            alu(SIG_NONE, W_TLB_COLOR_ALL, R_UNIF, MUX_A), // uniform 3
            nop(SIG_PROG_END),
            nop(SIG_NONE),
            nop(SIG_NONE),
        ]
    }

    #[test]
    fn texture_samples_are_recorded() {
        let info = validate(&bytes(&textured(W_TMU0_T))).unwrap();
        assert_eq!(info.uniforms, 4);
        assert_eq!(info.samples(), &[TexSample { params: [1, 2, NO_PARAM, NO_PARAM] }]);
        assert!(!info.threaded);
        // The same in a vertex shader, which has no tile buffer.
        let mut vertex = textured(W_TMU0_T);
        vertex[4] = alu(SIG_NONE, 0, R_UNIF, MUX_A);
        assert_eq!(validate_kind(&bytes(&vertex), Kind::Vertex).unwrap().textures, 1);
        // TMU1 with R and B too: four parameters.
        let four = [
            alu(SIG_NONE, 61, 0, MUX_A),
            alu(SIG_NONE, 62, 0, MUX_A),
            alu(SIG_NONE, 63, 0, MUX_A),
            alu(SIG_NONE, W_TMU1_S, 0, MUX_A),
            nop(SIG_LOAD_TMU1),
            nop(SIG_PROG_END),
            nop(SIG_NONE),
            nop(SIG_NONE),
        ];
        assert_eq!(validate(&bytes(&four)).unwrap().samples(), &[TexSample { params: [0, 1, 2, 3] }]);
    }

    #[test]
    fn bad_texturing_is_rejected() {
        // S alone: a direct read (UBO), with an address from the shader.
        let mut direct = textured(W_TMU0_T);
        direct[1] = nop(SIG_NONE);
        assert!(validate(&bytes(&direct)).is_err());
        // A uniform read in the same instruction as a parameter.
        let mut same = textured(W_TMU0_T);
        same[1] = alu(SIG_NONE, W_TMU0_T, R_UNIF, MUX_A);
        assert!(validate(&bytes(&same)).is_err());
        // Parameters without a submit.
        let mut open = textured(W_TMU0_T);
        open[2] = nop(SIG_NONE);
        assert!(validate(&bytes(&open)).is_err());
        // Five parameters.
        let five = [
            alu(SIG_NONE, 57, 0, MUX_A),
            alu(SIG_NONE, 58, 0, MUX_A),
            alu(SIG_NONE, 59, 0, MUX_A),
            alu(SIG_NONE, 57, 0, MUX_A),
            alu(SIG_NONE, W_TMU0_S, 0, MUX_A),
            nop(SIG_PROG_END),
            nop(SIG_NONE),
            nop(SIG_NONE),
        ];
        assert!(validate(&bytes(&five)).is_err());
        // Colour loads: fragment shaders only.
        let load = [nop(SIG_COLOR_LOAD), nop(SIG_PROG_END), nop(SIG_NONE), nop(SIG_NONE)];
        assert!(validate(&bytes(&load)).is_ok());
        assert!(validate_kind(&bytes(&load), Kind::Vertex).is_err());
    }

    #[test]
    fn threads_as_linux() {
        let mut code = textured(W_TMU0_T);
        code[3] = nop(SIG_THREAD_SWITCH);
        code.insert(4, nop(SIG_LOAD_TMU0));
        code.insert(4, nop(SIG_NONE));
        code.insert(4, nop(SIG_NONE));
        code.insert(7, nop(SIG_LAST_THREAD_SWITCH));
        let info = validate(&bytes(&code)).unwrap();
        assert!(info.threaded);
        // Registers 16..31 belong to the other thread.
        let mut upper = code.clone();
        upper[0] = alu(SIG_NONE, 0, 16, MUX_A);
        assert!(validate(&bytes(&upper)).is_err());
        // Switches less than three instructions apart.
        let mut close = code.clone();
        close[4] = nop(SIG_THREAD_SWITCH);
        assert!(validate(&bytes(&close)).is_err());
        // Vertex shaders are never threaded.
        assert!(validate_kind(&bytes(&code), Kind::Vertex).is_err());
    }

    #[test]
    fn one_uniform_per_instruction() {
        // Both files name the uniform: the QPU reads one.
        let both = (SIG_NONE << 60) | (1 << 49) | (W_TLB_COLOR_ALL << 38) | (W_NOP << 32) | (A_OR << 24) | (R_UNIF << 18) | (R_UNIF << 12) | (MUX_A << 9) | (7 << 6);
        let code = [both, nop(SIG_PROG_END), nop(SIG_NONE), nop(SIG_NONE)];
        assert_eq!(validate(&bytes(&code)).unwrap().uniforms, 1);
    }

    #[test]
    fn known_vpm_encodings() {
        // Mesa vc4: "ldi vr_setup, 0x00701a00" for 7 rows, "ldi vw_setup, 0x00001a00".
        assert_eq!(vpm_read_setup(7), 0x0070_1a00);
        assert_eq!(vpm_read_setup(16), 0x0000_1a00);
        let vr = ldi(W_VPMVCD_SETUP, false, vpm_read_setup(7));
        assert_eq!(vr >> 32, 0xe002_0c67);
        let vw = ldi(W_VPMVCD_SETUP, true, VPM_WRITE_SETUP);
        assert_eq!(vw >> 32, 0xe002_1c67);
        // "mov vpm, vpm": add or, waddr 48 on file A, raddr A 48.
        assert_eq!(alu(SIG_NONE, W_VPM, R_VPM, MUX_A) >> 32, 0x1002_0c27);
    }
}
