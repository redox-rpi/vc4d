// SPDX-License-Identifier: GPL-2.0-only
//
// Slider arithmetic for the monitor app: pixel position to VCP value and
// back, kept here so the host tests cover it.

/// The value for a pointer at `x` on a track from `left` that is `width`
/// pixels wide, for a feature with maximum `max`. Outside the track the
/// value sticks to 0 or `max`.
pub fn value_at(x: i32, left: i32, width: u32, max: u16) -> u16 {
    if width == 0 || max == 0 {
        return 0;
    }
    let offset = (x - left).clamp(0, width as i32) as u32;
    ((offset * u32::from(max) + width / 2) / width) as u16
}

/// The pixel offset of `value` on a track `width` pixels wide.
pub fn offset_of(value: u16, width: u32, max: u16) -> u32 {
    if max == 0 {
        return 0;
    }
    (u32::from(value.min(max)) * width + u32::from(max) / 2) / u32::from(max)
}

/// The value after a step of `delta` (keyboard arrows, the scroll wheel),
/// held inside 0..=max.
pub fn step(value: u16, delta: i32, max: u16) -> u16 {
    (i32::from(value) + delta).clamp(0, i32::from(max)) as u16
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ends_and_middle() {
        assert_eq!(value_at(100, 100, 200, 100), 0);
        assert_eq!(value_at(300, 100, 200, 100), 100);
        assert_eq!(value_at(200, 100, 200, 100), 50);
        assert_eq!(value_at(50, 100, 200, 100), 0);
        assert_eq!(value_at(999, 100, 200, 100), 100);
    }

    #[test]
    fn round_trip() {
        for max in [1u16, 7, 100, 255] {
            for value in 0..=max {
                let x = 10 + offset_of(value, 300, max) as i32;
                assert_eq!(value_at(x, 10, 300, max), value, "max {max} value {value}");
            }
        }
    }

    #[test]
    fn degenerate() {
        assert_eq!(value_at(5, 0, 0, 100), 0);
        assert_eq!(value_at(5, 0, 10, 0), 0);
        assert_eq!(offset_of(5, 100, 0), 0);
        assert_eq!(offset_of(500, 100, 100), 100);
    }

    #[test]
    fn steps() {
        assert_eq!(step(50, 5, 100), 55);
        assert_eq!(step(98, 5, 100), 100);
        assert_eq!(step(2, -5, 100), 0);
    }
}
