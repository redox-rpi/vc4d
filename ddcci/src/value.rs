// SPDX-License-Identifier: GPL-2.0-only
//
// The value of `ddc set` (redox-rpi#936): a number or name as before, a
// step from the current value ("+10", "-10"), or for the input the n-th
// input the monitor lists ("#2", or "pos:2" where a shell takes `#` for a
// comment, as ion does), in the order of the monitor app's buttons and
// keys 1 to 9. Steps and list positions let a hot key do the same on any
// monitor.

/// What `ddc set <code> <value>` asks for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Target {
    /// This value.
    Set(u16),
    /// The current value plus this, kept within 0 and the maximum.
    Step(i32),
    /// The n-th input (from 1) of the monitor's capability list.
    Input(usize),
}

/// Parses a `ddc set` value for a VCP code.
pub fn parse(code: u8, s: &str) -> Option<Target> {
    let s = s.trim();
    if let Some(n) = s.strip_prefix('#').or_else(|| s.strip_prefix("pos:")) {
        let n: usize = n.parse().ok()?;
        return (code == 0x60 && n >= 1).then_some(Target::Input(n));
    }
    if let Some(step) = s.strip_prefix('+').or(s.strip_prefix('-').map(|_| s)) {
        let step: i32 = step.parse().ok()?;
        return (step != 0 || s.starts_with('+')).then_some(Target::Step(step));
    }
    crate::parse_value(code, s).map(Target::Set)
}

/// The value to set. `current` and `max` are needed for a step, `inputs`
/// (the capability list's input values) for a list position.
pub fn resolve(target: Target, current: u16, max: u16, inputs: &[u8]) -> Result<u16, String> {
    match target {
        Target::Set(v) => Ok(v),
        Target::Step(step) => Ok((i32::from(current) + step).clamp(0, i32::from(max)) as u16),
        Target::Input(n) => inputs
            .get(n - 1)
            .map(|&v| u16::from(v))
            .ok_or_else(|| format!("the monitor lists {} inputs, no #{n}", inputs.len())),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses() {
        assert_eq!(parse(0x10, "30"), Some(Target::Set(30)));
        assert_eq!(parse(0x10, "+10"), Some(Target::Step(10)));
        assert_eq!(parse(0x10, "-10"), Some(Target::Step(-10)));
        assert_eq!(parse(0x60, "#2"), Some(Target::Input(2)));
        assert_eq!(parse(0x60, "pos:2"), Some(Target::Input(2)));
        assert_eq!(parse(0x60, "15"), Some(Target::Set(15)));
        assert_eq!(parse(0x60, "0x11"), Some(Target::Set(17)));
        assert_eq!(parse(0xd6, "standby"), Some(Target::Set(2)));
        assert_eq!(parse(0x10, "#2"), None, "list positions only for the input");
        assert_eq!(parse(0x60, "#0"), None);
        assert_eq!(parse(0x10, "pos:2"), None);
        assert_eq!(parse(0x60, "pos:"), None);
        assert_eq!(parse(0x10, "+x"), None);
        assert_eq!(parse(0x10, "-"), None);
    }

    #[test]
    fn resolves() {
        assert_eq!(resolve(Target::Step(10), 90, 100, &[]), Ok(100));
        assert_eq!(resolve(Target::Step(-10), 5, 100, &[]), Ok(0));
        assert_eq!(resolve(Target::Step(-10), 50, 100, &[]), Ok(40));
        assert_eq!(resolve(Target::Input(2), 0, 0, &[0x0f, 0x11, 0x13]), Ok(0x11));
        assert!(resolve(Target::Input(4), 0, 0, &[0x0f, 0x11, 0x13]).is_err());
        assert_eq!(resolve(Target::Set(15), 0, 0, &[]), Ok(15));
    }
}
