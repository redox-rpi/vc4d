# vc4d

Display and 3D drivers for the Broadcom VideoCore GPUs of the Raspberry Pi on
[Redox OS](https://www.redox-os.org/), for the
[redox-rpi](https://github.com/redox-rpi/redox-rpi) project.

| Program | What it does | Boards |
|---|---|---|
| `vc4d` | Display driver: HVS planes, modes and flips behind Redox's graphics interface | Pi 3, 3B+, Zero 2 W (HVS4); Pi 4, 400 (HVS5) |
| `vc4shot` | Saves the picture on the screen as a PPM file | the same |
| `ddc` | Monitor control over DDC/CI (brightness, contrast, input, volume, power) through vc4d's `/scheme/ddc` | the same |
| `monitor` | Orbital app for the same: input switch, brightness and volume sliders, standby | the same |
| `v3dprobe` | V3D bring-up and interface probe | Pi 4, 400 (V3D 4.2) |
| `v3dd` | V3D render driver: buffer objects, jobs, sync objects; the `v3d` DRM device for libdrm and Mesa | Pi 4, 400 (V3D 4.2) |

`ddc detect`, `ddc get brightness`, `ddc set brightness 30`,
`ddc set power standby` and `ddc caps` talk to the monitor;
`ddc set brightness +10` steps from the current value and
`ddc set input #2` picks the monitor's second input (in ion, where `#`
starts a comment, `'#2'` or `ddc set input pos:2`), so a hot key does the
same on any monitor. The
`monitor` app does the same with buttons and sliders. Its Rename button
names the inputs ("Mac", "Pi 400"); the names are kept per user in
`~/.config/monitor-inputs`. Root and the
members of the group `display` may use them. It
needs DDC/CI switched on in the monitor's menu
([redox-rpi#913](https://github.com/redox-rpi/redox-rpi/issues/913)).

On the Pi 4 and 400 vc4d reads the monitor's EDID at the start and
switches to its preferred mode when the firmware chose another one
([vc4d#66](https://github.com/redox-rpi/vc4d/issues/66)).
`/etc/vc4d-mode-firmware` keeps the firmware's mode;
`/etc/vc4d-edid-off` also skips the EDID read and leaves the DDC bus
to the firmware until the first `ddc` command.

How each part works, and what it does not do yet, is in the header of its
source file and in the plan issues:
[redox-rpi#188](https://github.com/redox-rpi/redox-rpi/issues/188) (overview),
[#668](https://github.com/redox-rpi/redox-rpi/issues/668) (V3D job interface),
[#669](https://github.com/redox-rpi/redox-rpi/issues/669) (libdrm and relibc),
[#671](https://github.com/redox-rpi/redox-rpi/issues/671) (Pi 4 and 400 display).

## Video frames on overlay planes

An overlay plane shows YUV 4:2:0 frames (`YUV420`, `YVU420`, `NV12`). The HVS
converts them to RGB and scales them from the source to the destination
rectangle of `SET_PLANE`. 720 lines and more use BT.709, others BT.601, both
in limited range. RGB overlay planes are not scaled.

`driver-graphics` keeps only the first plane's handle and pitch of
`ADD_FB2`, so all planes of a frame must lie in one dumb buffer without gaps:

| Format | Behind `pitch * height` bytes of Y | Colour pitch |
|---|---|---|
| `YUV420` | Cb, then Cr | `pitch / 2` |
| `YVU420` | Cr, then Cb | `pitch / 2` |
| `NV12` | pairs of Cb and Cr | `pitch` |

Create the buffer with 32 bits per pixel, `pitch / 4` wide and
`height * 3 / 2` high. It must be narrower than the screen: a buffer of the
screen's size is in normal memory, which the HVS cannot read. Sizes are even
and at most 1920. Anything else gets `EINVAL` and a line that says why.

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
`edid/` (EDID parser), `mode/` (pixel valve and HDMI timing), `ddcci/`
(DDC/CI messages for `ddc`) and `v3d/` (v3dd's binary interface and its
V3D address allocator).

```
cd hvs && cargo test
cd edid && cargo test
cd mode && cargo test
cd ddcci && cargo test
cd v3d && cargo test
```

CI runs the tests of all five crates and clippy (report only) on every push
(`.github/workflows/host-tests.yml`).

## License

GPL-2.0-only, see [LICENSE](LICENSE). The drivers are ports of the Linux
`vc4` and `v3d` DRM drivers; each source file carries an SPDX header and
names the Linux files it was translated from. They run as their own
programs on Redox; the rest of redox-rpi stays MIT.
