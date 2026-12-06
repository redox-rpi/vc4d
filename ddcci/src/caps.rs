// SPDX-License-Identifier: GPL-2.0-only
//
// The MCCS capability string, for example
//   (prot(monitor)type(LCD)model(HP 27)cmds(01 02 03 0C E3 F3)
//    vcp(02 10 12 60(0F 11 13) 62 D6(01 04 05) DF)mccs_ver(2.2))
// Only what the monitor app needs: the model, which VCP codes the monitor
// lists, and the values it lists for a code (the inputs of 0x60).

use std::collections::BTreeMap;

#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct Caps {
    pub model: Option<String>,
    /// VCP code to the values listed for it (empty when none are listed).
    pub vcp: BTreeMap<u8, Vec<u8>>,
}

impl Caps {
    pub fn has(&self, code: u8) -> bool {
        self.vcp.contains_key(&code)
    }

    /// The input sources (VCP 0x60) the monitor lists.
    pub fn inputs(&self) -> &[u8] {
        self.vcp.get(&0x60).map_or(&[], Vec::as_slice)
    }
}

/// The text inside the parentheses that follow `key(` at the top level of
/// the string's outer parentheses, nested parentheses included.
fn field<'a>(s: &'a str, key: &str) -> Option<&'a str> {
    let bytes = s.as_bytes();
    let mut depth = 0usize;
    let mut i = 0;
    while i < bytes.len() {
        match bytes[i] {
            b'(' => depth += 1,
            b')' => depth = depth.saturating_sub(1),
            _ if depth <= 1 && s[i..].starts_with(key) && s[i + key.len()..].starts_with('(') => {
                // Only a key that starts a word: not "vcp" inside "xvcp".
                let starts = i == 0 || !bytes[i - 1].is_ascii_alphanumeric() && bytes[i - 1] != b'_';
                if starts {
                    let open = i + key.len();
                    let mut level = 0usize;
                    for (j, &b) in bytes[open..].iter().enumerate() {
                        match b {
                            b'(' => level += 1,
                            b')' => {
                                level -= 1;
                                if level == 0 {
                                    return Some(&s[open + 1..open + j]);
                                }
                            }
                            _ => {}
                        }
                    }
                    return None;
                }
            }
            _ => {}
        }
        i += 1;
    }
    None
}

/// Hex pairs, with or without spaces between them ("0F 11" or "0f11").
fn hex_list(s: &str) -> Vec<u8> {
    s.split_whitespace()
        .flat_map(|t| t.as_bytes().chunks(2).map(|pair| std::str::from_utf8(pair).ok().and_then(|p| u8::from_str_radix(p, 16).ok())).collect::<Vec<_>>())
        .flatten()
        .collect()
}

/// Parses a capability string. Unknown or broken parts are skipped: a
/// monitor's string is often not quite as the standard says.
pub fn parse(s: &str) -> Caps {
    let mut caps = Caps { model: field(s, "model").map(|m| m.trim().to_string()), ..Caps::default() };
    let Some(vcp) = field(s, "vcp") else {
        return caps;
    };
    // Codes are hex pairs, a code may be followed by "(values)". Some
    // monitors leave out the spaces: "1012" is 10 and 12.
    let bytes = vcp.as_bytes();
    let mut i = 0;
    let mut last: Option<u8> = None;
    while i < bytes.len() {
        let b = bytes[i];
        if b == b'(' {
            let mut level = 0usize;
            let mut end = i;
            for (j, &c) in bytes[i..].iter().enumerate() {
                match c {
                    b'(' => level += 1,
                    b')' => {
                        level -= 1;
                        if level == 0 {
                            end = i + j;
                            break;
                        }
                    }
                    _ => {}
                }
            }
            if end == i {
                break;
            }
            if let Some(code) = last {
                caps.vcp.insert(code, hex_list(&vcp[i + 1..end]));
            }
            i = end + 1;
        } else if b.is_ascii_hexdigit() && i + 1 < bytes.len() && bytes[i + 1].is_ascii_hexdigit() {
            if let Ok(code) = u8::from_str_radix(&vcp[i..i + 2], 16) {
                caps.vcp.entry(code).or_default();
                last = Some(code);
            }
            i += 2;
        } else {
            i += 1;
        }
    }
    caps
}

/// MCCS names of input source values (VCP 0x60). Monitors often use their
/// own numbers, so these are only a hint.
pub fn mccs_input_name(value: u8) -> Option<&'static str> {
    Some(match value {
        0x01 => "VGA 1",
        0x02 => "VGA 2",
        0x03 => "DVI 1",
        0x04 => "DVI 2",
        0x05 => "Composite 1",
        0x06 => "Composite 2",
        0x07 => "S-Video 1",
        0x08 => "S-Video 2",
        0x09 => "Tuner 1",
        0x0a => "Tuner 2",
        0x0b => "Tuner 3",
        0x0c => "Component 1",
        0x0d => "Component 2",
        0x0e => "Component 3",
        0x0f => "DisplayPort 1",
        0x10 => "DisplayPort 2",
        0x11 => "HDMI 1",
        0x12 => "HDMI 2",
        _ => return None,
    })
}

/// Input names from a file of "value=name" lines (`/etc/ddc-inputs`, or
/// `~/.config/monitor-inputs` from the monitor app's Rename). Values are
/// decimal or 0x-hex; `#` starts a comment.
pub fn parse_input_names(text: &str) -> BTreeMap<u8, String> {
    let mut names = BTreeMap::new();
    for line in text.lines() {
        let line = line.split('#').next().unwrap_or("").trim();
        let Some((value, name)) = line.split_once('=') else {
            continue;
        };
        let value = value.trim().to_ascii_lowercase();
        let value = match value.strip_prefix("0x") {
            Some(hex) => u8::from_str_radix(hex, 16).ok(),
            None => value.parse().ok(),
        };
        if let (Some(value), name) = (value, name.trim()) {
            if !name.is_empty() {
                names.insert(value, name.to_string());
            }
        }
    }
    names
}

/// The text of an input names file, for the names a person gave in the
/// monitor app. Names are kept to one line; parse_input_names reads it back.
pub fn format_input_names(names: &BTreeMap<u8, String>) -> String {
    let mut text = String::from("# Input names, value=name (monitor app, redox-rpi#917)\n");
    for (value, name) in names {
        let name: String = name.chars().filter(|c| !c.is_control() && *c != '#').collect();
        let name = name.trim();
        if !name.is_empty() {
            text.push_str(&format!("{value}={name}\n"));
        }
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    const HP: &str = "(prot(monitor)type(LCD)model(HP 27 FHD)cmds(01 02 03 07 0C E3 F3)vcp(02 04 05 08 10 12 14(05 08 0B) 16 18 1A 52 60(0F 11 13) 62 6C 6E 70 87 AC AE B6 C0 C6 C8 C9 D6(01 04 05) DC(00 02 03 05) DF)mswhql(1)asset_eep(40)mccs_ver(2.2))";

    #[test]
    fn hp27() {
        let caps = parse(HP);
        assert_eq!(caps.model.as_deref(), Some("HP 27 FHD"));
        assert_eq!(caps.inputs(), &[0x0f, 0x11, 0x13]);
        assert!(caps.has(0x10) && caps.has(0x62) && caps.has(0xdf));
        assert_eq!(caps.vcp[&0xd6], vec![0x01, 0x04, 0x05]);
        assert_eq!(caps.vcp[&0x10], Vec::<u8>::new());
        assert!(!caps.has(0x01), "cmds must not count as VCP codes");
    }

    #[test]
    fn no_spaces() {
        let caps = parse("(vcp(1012 60(0f11)62))");
        assert!(caps.has(0x10) && caps.has(0x12) && caps.has(0x62));
        assert_eq!(caps.inputs(), &[0x0f, 0x11]);
    }

    #[test]
    fn broken_strings() {
        assert_eq!(parse(""), Caps::default());
        assert_eq!(parse("(model(X)"), Caps { model: Some("X".into()), ..Caps::default() });
        let caps = parse("(vcp(10 60(0F 11");
        assert!(!caps.has(0x10), "an unclosed vcp( is skipped");
        assert!(parse("(xvcp(10))").vcp.is_empty());
    }

    #[test]
    fn input_names() {
        let names = parse_input_names("# HP 27\n15 = Mac (DVI)\n0x11=Pi (HDMI)\n19=USB-C\nbad\n300=x\n");
        assert_eq!(names.get(&15).map(String::as_str), Some("Mac (DVI)"));
        assert_eq!(names.get(&17).map(String::as_str), Some("Pi (HDMI)"));
        assert_eq!(names.get(&19).map(String::as_str), Some("USB-C"));
        assert_eq!(names.len(), 3);
        assert_eq!(mccs_input_name(0x11), Some("HDMI 1"));
        assert_eq!(mccs_input_name(0x13), None);
    }

    #[test]
    fn names_round_trip() {
        let mut names = BTreeMap::new();
        names.insert(15u8, "Mac".to_string());
        names.insert(17u8, " Pi 400 # x\n".to_string());
        names.insert(19u8, "   ".to_string());
        let text = format_input_names(&names);
        let back = parse_input_names(&text);
        assert_eq!(back.get(&15).map(String::as_str), Some("Mac"));
        assert_eq!(back.get(&17).map(String::as_str), Some("Pi 400  x"));
        assert_eq!(back.len(), 2);
    }
}
