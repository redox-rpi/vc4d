// SPDX-License-Identifier: GPL-2.0-only
//
// The parts of v3dd that need no hardware and no Redox: the binary interface
// after Linux's V3D ioctls (`uapi`) and the allocator of V3D addresses in a
// client's address space (`va`). They build and test on any host with
// stable Rust (vc4d#9); v3dd and v3dprobe use them.

pub mod uapi;
pub mod va;
