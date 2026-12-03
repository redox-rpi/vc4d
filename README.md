# vc4d

Display and 3D drivers for the Broadcom VideoCore GPUs of the Raspberry Pi on
[Redox OS](https://www.redox-os.org/), for the
[redox-rpi](https://github.com/redox-rpi/redox-rpi) project.

| Program | What it does | Boards |
|---|---|---|
| `vc4d` | Display driver: HVS planes, modes and flips behind Redox's graphics interface | Pi 3, 3B+, Zero 2 W (HVS4); Pi 4, 400 (HVS5) |
| `vc4shot` | Saves the picture on the screen as a PPM file | the same |
| `v3dprobe` | V3D bring-up and interface probe | Pi 4, 400 (V3D 4.2) |
| `v3dd` | V3D render driver: buffer objects, jobs, sync objects; the `v3d` DRM device for libdrm and Mesa | Pi 4, 400 (V3D 4.2) |

How each part works, and what it does not do yet, is in the header of its
source file and in the plan issues:
[redox-rpi#188](https://github.com/redox-rpi/redox-rpi/issues/188) (overview),
[#668](https://github.com/redox-rpi/redox-rpi/issues/668) (V3D job interface),
[#669](https://github.com/redox-rpi/redox-rpi/issues/669) (libdrm and relibc),
[#671](https://github.com/redox-rpi/redox-rpi/issues/671) (Pi 4 and 400 display).

## In redox-rpi

redox-rpi builds a pinned commit of this repository; each image manifest
names it. The experiments that build it are `vc4d` (display), `v3dd` (V3D
driver) and `v3d-prime` (V3D renders into display buffers). `v3d-power`,
`v3d-ioctl`, `mesa-v3d` and `orbital-gl` build on them. Their READMEs in
`patches/experiments/` say what each one needs and pins.

## Build and test

The drivers build only for Redox (`aarch64-unknown-redox`), through the
redox-rpi cookbook.

The parts without Redox dependencies are crates that build and test on any
host with stable Rust: `hvs/` (HVS registers, display lists, scaler),
`edid/` (EDID parser) and `mode/` (pixel valve and HDMI timing).

```
cd hvs && cargo test
cd edid && cargo test
cd mode && cargo test
```

CI runs the `hvs` and `edid` tests and clippy on every push
(`.github/workflows/host-tests.yml`).

## License

GPL-2.0-only, see [LICENSE](LICENSE). The drivers are ports of the Linux
`vc4` and `v3d` DRM drivers; each source file carries an SPDX header and
names the Linux files it was translated from. They run as their own
programs on Redox; the rest of redox-rpi stays MIT.
