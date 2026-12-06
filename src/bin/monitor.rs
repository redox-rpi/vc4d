// SPDX-License-Identifier: GPL-2.0-only
//
// monitor: a small Orbital app that controls the monitor over DDC/CI
// (redox-rpi#917), through vc4d's /scheme/ddc and the vc4-ddcci crate.
//
// The main control is the input switch: one button per input the monitor
// lists in its capability string, so a person can move the monitor to the
// Pi and back to another computer without its menu. Below are brightness
// and volume sliders and a standby button. Controls the monitor does not
// list are greyed out.
//
// Input buttons show the MCCS name of the value (15 DisplayPort 1, 17
// HDMI 1, ...) or "Input <n>". Rename gives an input a name of one's own
// ("Mac", "Pi 400"): click Rename, then the input, type, Enter. The names
// go to ~/.config/monitor-inputs, one "value=name" per line; an empty name
// goes back to the MCCS name. /etc/ddc-inputs, in the same format, names
// inputs for all users; a user's own names win.
//
// Keys 1 to 9 press the input buttons, so the way back works blind: when
// the monitor shows another computer, the Pi's keyboard still reaches the
// app, which keeps the focus.
//
// After a switch the app checks that the monitor still answers. If it does
// not, it says so: many monitors take DDC/CI only on the input they show,
// and then the way back is the monitor's buttons or the other computer.
// The input value read back is not trusted: the lab HP 27 once reported
// the old input while it showed the new one, so the app marks the input it
// switched to.
//
// It runs as root or as a member of the group display (vc4d's rule).

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::thread::sleep;
use std::time::Duration;

use orbclient::{Color, EventOption, Renderer, Window};
use vc4_ddcci::caps::{self, Caps};
use vc4_ddcci::monitor::Monitor;
use vc4_ddcci::slider;

const W: u32 = 460;
const H: u32 = 420;
const PAD: i32 = 14;

const BRIGHTNESS: u8 = 0x10;
const INPUT: u8 = 0x60;
const VOLUME: u8 = 0x62;
const POWER: u8 = 0xd6;
const POWER_ON: u16 = 1;
const POWER_STANDBY: u16 = 2;

const BG: Color = Color::rgb(0x26, 0x28, 0x2c);
const FG: Color = Color::rgb(0xee, 0xee, 0xee);
const DIM: Color = Color::rgb(0x80, 0x84, 0x8a);
const BUTTON: Color = Color::rgb(0x3a, 0x3e, 0x45);
const OFF: Color = Color::rgb(0x30, 0x32, 0x36);
const ACCENT: Color = Color::rgb(0x2f, 0x7d, 0xe1);
const WARN: Color = Color::rgb(0xf0, 0xb4, 0x3c);

/// Longest input name, what fits on a button.
const NAME_MAX: usize = 15;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Slider {
    Brightness,
    Volume,
}

impl Slider {
    fn code(self) -> u8 {
        match self {
            Slider::Brightness => BRIGHTNESS,
            Slider::Volume => VOLUME,
        }
    }
}

/// A value the monitor reported: current and maximum.
#[derive(Clone, Copy)]
struct Level {
    current: u16,
    max: u16,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Hit {
    Input(usize),
    Track(Slider),
    Standby,
    Refresh,
    Rename,
}

struct Rect {
    x: i32,
    y: i32,
    w: u32,
    h: u32,
}

impl Rect {
    fn contains(&self, x: i32, y: i32) -> bool {
        x >= self.x && y >= self.y && x < self.x + self.w as i32 && y < self.y + self.h as i32
    }
}

struct App {
    mon: Option<Monitor>,
    model: String,
    caps: Caps,
    /// (value, label) of each input button.
    inputs: Vec<(u8, String)>,
    input: Option<u16>,
    brightness: Option<Level>,
    volume: Option<Level>,
    power: Option<u16>,
    status: String,
    warn: bool,
    drag: Option<(Slider, u16)>,
    /// The user's own input names (~/.config/monitor-inputs).
    own_names: BTreeMap<u8, String>,
    /// Rename clicked: the next input click picks the input.
    picking: bool,
    /// The input being renamed and the name typed so far.
    editing: Option<(usize, String)>,
}

/// The user's input names file, if there is a home directory.
fn own_names_path() -> Option<PathBuf> {
    let home = std::env::var_os("HOME")?;
    Some(PathBuf::from(home).join(".config").join("monitor-inputs"))
}

impl App {
    fn new() -> App {
        App {
            mon: None,
            model: String::new(),
            caps: Caps::default(),
            inputs: Vec::new(),
            input: None,
            brightness: None,
            volume: None,
            power: None,
            status: String::new(),
            warn: false,
            drag: None,
            own_names: BTreeMap::new(),
            picking: false,
            editing: None,
        }
    }

    fn say(&mut self, text: impl Into<String>, warn: bool) {
        self.status = text.into();
        self.warn = warn;
    }

    fn level(mon: &mut Monitor, code: u8) -> Option<Level> {
        mon.get(code).ok().map(|v| Level { current: v.current, max: v.max })
    }

    /// Reads everything the window shows from the monitor.
    fn load(&mut self) {
        if self.mon.is_none() {
            match Monitor::open() {
                Ok(mon) => self.mon = Some(mon),
                Err(err) => {
                    self.say(err, true);
                    return;
                }
            }
        }
        let Some(mon) = self.mon.as_mut() else { return };
        if let Err(err) = mon.get(BRIGHTNESS).or_else(|_| mon.get(INPUT)) {
            self.say(format!("No DDC/CI answer: {err}. Is DDC/CI on in the monitor's menu?"), true);
            return;
        }
        self.caps = mon.caps().unwrap_or_default();
        self.model = self.caps.model.clone().unwrap_or_else(|| "monitor".into());
        self.input = mon.get(INPUT).ok().map(|v| v.current);
        self.brightness = Self::level(mon, BRIGHTNESS);
        self.volume = Self::level(mon, VOLUME);
        self.power = mon.get(POWER).ok().map(|v| v.current);

        let mut names = std::fs::read_to_string("/etc/ddc-inputs").map(|t| caps::parse_input_names(&t)).unwrap_or_default();
        self.own_names = own_names_path()
            .and_then(|p| std::fs::read_to_string(p).ok())
            .map(|t| caps::parse_input_names(&t))
            .unwrap_or_default();
        names.extend(self.own_names.clone());
        let mut values: Vec<u8> = self.caps.inputs().to_vec();
        // Without a capability list, at least the input shown now.
        if let (true, Some(now)) = (values.is_empty(), self.input) {
            values.push(now as u8);
        }
        self.inputs = values
            .into_iter()
            .map(|v| {
                let label = names
                    .get(&v)
                    .cloned()
                    .or_else(|| caps::mccs_input_name(v).map(String::from))
                    .unwrap_or_else(|| format!("Input {v}"));
                (v, label)
            })
            .collect();
        self.say("Ready.", false);
    }

    /// Starts typing a new name for input `index`.
    fn start_rename(&mut self, index: usize) {
        self.picking = false;
        self.editing = Some((index, self.inputs[index].1.clone()));
        self.say("Type the name, Enter saves, Esc cancels. An empty name goes back to the standard name.", false);
    }

    /// Saves the typed name in ~/.config/monitor-inputs and shows it.
    fn finish_rename(&mut self) {
        let Some((index, name)) = self.editing.take() else { return };
        let value = self.inputs[index].0;
        let name = name.trim().to_string();
        if name.is_empty() {
            self.own_names.remove(&value);
        } else {
            self.own_names.insert(value, name.clone());
        }
        let saved = match own_names_path() {
            Some(path) => path
                .parent()
                .map_or(Ok(()), std::fs::create_dir_all)
                .and_then(|()| std::fs::write(&path, caps::format_input_names(&self.own_names)))
                .map_err(|e| format!("cannot save {}: {e}", path.display())),
            None => Err("no home directory, the name is not saved".to_string()),
        };
        let label = if name.is_empty() {
            caps::mccs_input_name(value).map_or(format!("Input {value}"), String::from)
        } else {
            name
        };
        self.inputs[index].1 = label.clone();
        match saved {
            Ok(()) => self.say(format!("Input {value} is now {label}."), false),
            Err(err) => self.say(format!("Input {value} is {label} until the app closes: {err}"), true),
        }
    }

    /// Says so instead of switching when `index` is the input shown now.
    fn shown_already(&mut self, index: usize) -> bool {
        let (value, label) = self.inputs[index].clone();
        let shown = self.input == Some(u16::from(value));
        if shown {
            self.say(format!("{label} is shown already."), false);
        }
        shown
    }

    fn switch_input(&mut self, index: usize) {
        let (value, label) = self.inputs[index].clone();
        let Some(mon) = self.mon.as_mut() else { return };
        if let Err(err) = mon.set(INPUT, u16::from(value)) {
            self.say(format!("Switch to {label} failed: {err}"), true);
            return;
        }
        // Give the monitor time to switch, then check that it still answers.
        // The value read back is not used: monitors do not always report
        // the input they show.
        sleep(Duration::from_millis(1500));
        self.input = Some(u16::from(value));
        match mon.get(INPUT) {
            Ok(_) => self.say(format!("Switched to {label}."), false),
            Err(_) => {
                self.say(
                    format!(
                        "Switched to {label}, but the monitor no longer answers the Pi. Switch back with the monitor's buttons or from the other computer."
                    ),
                    true,
                );
            }
        }
    }

    fn set_level(&mut self, which: Slider, value: u16) {
        let Some(mon) = self.mon.as_mut() else { return };
        let result = mon.set(which.code(), value).and_then(|()| mon.get(which.code()));
        let name = if which == Slider::Brightness { "Brightness" } else { "Volume" };
        match result {
            Ok(v) => {
                let level = Some(Level { current: v.current, max: v.max });
                match which {
                    Slider::Brightness => self.brightness = level,
                    Slider::Volume => self.volume = level,
                }
                self.say(format!("{name} {}.", v.current), false);
            }
            Err(err) => self.say(format!("{name}: {err}"), true),
        }
    }

    fn toggle_standby(&mut self) {
        let Some(mon) = self.mon.as_mut() else { return };
        let to = if self.power == Some(POWER_STANDBY) { POWER_ON } else { POWER_STANDBY };
        if let Err(err) = mon.set(POWER, to) {
            self.say(format!("Power: {err}"), true);
            return;
        }
        sleep(Duration::from_millis(500));
        self.power = mon.get(POWER).ok().map(|v| v.current).or(Some(to));
        if to == POWER_STANDBY {
            self.say("Standby. Press Wake (or a key on the monitor) to turn it on again.", false);
        } else {
            self.say("Monitor on.", false);
        }
    }

    fn level_of(&self, which: Slider) -> Option<Level> {
        match which {
            Slider::Brightness => self.brightness,
            Slider::Volume => self.volume,
        }
    }

    // Layout.

    fn input_rect(i: usize) -> Rect {
        let (cols, w, h, gap) = (3, 136u32, 52u32, 8);
        let col = (i % cols) as i32;
        let row = (i / cols) as i32;
        Rect { x: PAD + col * (w as i32 + gap), y: 66 + row * (h as i32 + gap), w, h }
    }

    fn controls_top(&self) -> i32 {
        let rows = self.inputs.len().max(1).div_ceil(3) as i32;
        66 + rows * 60 + 40
    }

    fn track_rect(&self, which: Slider) -> Rect {
        let y = self.controls_top() + if which == Slider::Brightness { 0 } else { 44 };
        Rect { x: PAD + 100, y: y + 4, w: W - 2 * PAD as u32 - 100 - 50, h: 16 }
    }

    fn standby_rect(&self) -> Rect {
        Rect { x: PAD, y: self.controls_top() + 92, w: 140, h: 36 }
    }

    fn refresh_rect(&self) -> Rect {
        Rect { x: PAD + 150, y: self.controls_top() + 92, w: 100, h: 36 }
    }

    fn rename_rect(&self) -> Rect {
        Rect { x: PAD + 260, y: self.controls_top() + 92, w: 100, h: 36 }
    }

    fn hit(&self, x: i32, y: i32) -> Option<Hit> {
        if let Some(i) = (0..self.inputs.len()).find(|&i| Self::input_rect(i).contains(x, y)) {
            return Some(Hit::Input(i));
        }
        for which in [Slider::Brightness, Slider::Volume] {
            let t = self.track_rect(which);
            let grab = Rect { x: t.x - 8, y: t.y - 8, w: t.w + 16, h: t.h + 16 };
            if self.level_of(which).is_some() && grab.contains(x, y) {
                return Some(Hit::Track(which));
            }
        }
        if self.power.is_some() && self.standby_rect().contains(x, y) {
            return Some(Hit::Standby);
        }
        if self.refresh_rect().contains(x, y) {
            return Some(Hit::Refresh);
        }
        if !self.inputs.is_empty() && self.rename_rect().contains(x, y) {
            return Some(Hit::Rename);
        }
        None
    }

    // Drawing.

    fn draw(&self, win: &mut Window) {
        win.set(BG);
        let title = if self.model.is_empty() { "Monitor".to_string() } else { format!("Monitor: {}", self.model) };
        text(win, PAD, 12, &title, FG);
        text(win, PAD, 44, "Input", DIM);

        if self.inputs.is_empty() {
            text(win, PAD, 74, "No inputs listed.", DIM);
        }
        for (i, (value, label)) in self.inputs.iter().enumerate() {
            let r = Self::input_rect(i);
            if let Some((_, typed)) = self.editing.as_ref().filter(|(e, _)| *e == i) {
                button(win, &r, &format!("{typed}_"), FG, BG);
                text(win, r.x + 8, r.y + r.h as i32 - 18, "Enter / Esc", BG);
                continue;
            }
            let active = self.input == Some(u16::from(*value));
            let fill = if active { ACCENT } else { BUTTON };
            button(win, &r, label, fill, FG);
            let sub = if self.picking {
                "rename".to_string()
            } else if active {
                "shown now".to_string()
            } else {
                format!("{value}")
            };
            text(win, r.x + 8, r.y + r.h as i32 - 18, &sub, if active || self.picking { FG } else { DIM });
        }

        let top = self.controls_top();
        for (which, name) in [(Slider::Brightness, "Brightness"), (Slider::Volume, "Volume")] {
            let t = self.track_rect(which);
            let level = self.level_of(which);
            text(win, PAD, t.y, name, if level.is_some() { FG } else { DIM });
            win.rect(t.x, t.y + 6, t.w, 4, if level.is_some() { BUTTON } else { OFF });
            if let Some(level) = level {
                let value = match self.drag {
                    Some((w, v)) if w == which => v,
                    _ => level.current,
                };
                let off = slider::offset_of(value, t.w, level.max) as i32;
                win.rect(t.x, t.y + 6, off as u32, 4, ACCENT);
                win.rect(t.x + off - 6, t.y - 2, 12, 20, FG);
                text(win, t.x + t.w as i32 + 12, t.y, &value.to_string(), FG);
            } else {
                text(win, t.x + t.w as i32 + 12, t.y, "-", DIM);
            }
        }

        let standby = self.standby_rect();
        match self.power {
            Some(POWER_STANDBY) => button(win, &standby, "Wake", ACCENT, FG),
            Some(_) => button(win, &standby, "Standby", BUTTON, FG),
            None => button(win, &standby, "Standby", OFF, DIM),
        }
        button(win, &self.refresh_rect(), "Refresh", BUTTON, FG);
        let renaming = self.picking || self.editing.is_some();
        match (self.inputs.is_empty(), renaming) {
            (true, _) => button(win, &self.rename_rect(), "Rename", OFF, DIM),
            (false, true) => button(win, &self.rename_rect(), "Rename", ACCENT, FG),
            (false, false) => button(win, &self.rename_rect(), "Rename", BUTTON, FG),
        }

        // Status, wrapped to the window width.
        let mut y = top + 146;
        if !self.inputs.is_empty() {
            let keys = format!("Keys 1-{} switch inputs, also blind.", self.inputs.len().min(9));
            text(win, PAD, y, &keys, DIM);
            y += 22;
        }
        for line in wrap(&self.status, ((W as i32 - 2 * PAD) / 8) as usize) {
            text(win, PAD, y, &line, if self.warn { WARN } else { DIM });
            y += 18;
        }
        win.sync();
    }
}

fn text(win: &mut Window, x: i32, y: i32, s: &str, color: Color) {
    for (i, c) in s.chars().enumerate() {
        win.char(x + 8 * i as i32, y, c, color);
    }
}

fn button(win: &mut Window, r: &Rect, label: &str, fill: Color, fg: Color) {
    win.rect(r.x, r.y, r.w, r.h, fill);
    let max = (r.w as usize).saturating_sub(16) / 8;
    let label: String = label.chars().take(max).collect();
    text(win, r.x + 8, r.y + 8, &label, fg);
}

/// Splits `s` into lines of at most `width` characters at spaces.
fn wrap(s: &str, width: usize) -> Vec<String> {
    let mut lines = Vec::new();
    let mut line = String::new();
    for word in s.split_whitespace() {
        if !line.is_empty() && line.chars().count() + 1 + word.chars().count() > width {
            lines.push(std::mem::take(&mut line));
        }
        if !line.is_empty() {
            line.push(' ');
        }
        line.push_str(word);
    }
    if !line.is_empty() {
        lines.push(line);
    }
    lines
}

fn main() {
    let Some(mut win) = Window::new(-1, -1, W, H, "Monitor") else {
        eprintln!("monitor: no window (is Orbital running?)");
        std::process::exit(1);
    };
    let mut app = App::new();
    app.say("Reading the monitor...", false);
    app.draw(&mut win);
    app.load();
    app.draw(&mut win);

    let (mut mx, mut my) = (0, 0);
    let mut down = false;
    let mut events = win.events().collect::<Vec<_>>().into_iter();
    loop {
        let event = match events.next() {
            Some(event) => event,
            None => {
                events = win.events().collect::<Vec<_>>().into_iter();
                continue;
            }
        };
        match event.to_option() {
            EventOption::Quit(_) => break,
            // Typing a new input name takes all keys, digits included.
            EventOption::Key(k) if k.pressed && app.editing.is_some() => {
                match k.scancode {
                    orbclient::K_ENTER => app.finish_rename(),
                    orbclient::K_ESC => {
                        app.editing = None;
                        app.say("Rename cancelled.", false);
                    }
                    orbclient::K_BKSP => {
                        if let Some((_, typed)) = app.editing.as_mut() {
                            typed.pop();
                        }
                    }
                    _ => {}
                }
                app.draw(&mut win);
            }
            // The letters themselves: Orbital sends them as text input, not
            // in the key event (its character is always zero).
            EventOption::TextInput(t) if app.editing.is_some() => {
                if let Some((_, typed)) = app.editing.as_mut() {
                    let c = t.character;
                    if !c.is_control() && c != '#' && typed.chars().count() < NAME_MAX {
                        typed.push(c);
                    }
                }
                app.draw(&mut win);
            }
            EventOption::Key(k) if k.pressed && k.scancode == orbclient::K_ESC && app.picking => {
                app.picking = false;
                app.say("Rename cancelled.", false);
                app.draw(&mut win);
            }
            // Keys 1 to 9: the input buttons, usable while the monitor
            // shows another computer.
            EventOption::Key(k) if k.pressed && (orbclient::K_1..orbclient::K_1 + 9).contains(&k.scancode) => {
                let i = usize::from(k.scancode - orbclient::K_1);
                if i < app.inputs.len() && app.drag.is_none() && app.picking {
                    app.start_rename(i);
                    app.draw(&mut win);
                } else if i < app.inputs.len() && app.drag.is_none() && app.shown_already(i) {
                    app.draw(&mut win);
                } else if i < app.inputs.len() && app.drag.is_none() {
                    app.say(format!("Switching to {}...", app.inputs[i].1), false);
                    app.draw(&mut win);
                    app.switch_input(i);
                    app.draw(&mut win);
                }
            }
            EventOption::Mouse(m) => {
                (mx, my) = (m.x, m.y);
                if let Some((which, _)) = app.drag {
                    let t = app.track_rect(which);
                    if let Some(level) = app.level_of(which) {
                        app.drag = Some((which, slider::value_at(mx, t.x, t.w, level.max)));
                        app.draw(&mut win);
                    }
                }
            }
            EventOption::Button(b) => {
                if b.left && !down {
                    down = true;
                    // While a name is typed, a click only ends that: Rename
                    // cancels, anywhere else saves.
                    let hit = app.hit(mx, my);
                    if app.editing.is_some() {
                        if hit == Some(Hit::Rename) {
                            app.editing = None;
                            app.say("Rename cancelled.", false);
                        } else {
                            app.finish_rename();
                        }
                        app.draw(&mut win);
                        continue;
                    }
                    match hit {
                        Some(Hit::Input(i)) if app.picking => app.start_rename(i),
                        Some(Hit::Input(i)) if app.shown_already(i) => {}
                        Some(Hit::Input(i)) => {
                            app.say(format!("Switching to {}...", app.inputs[i].1), false);
                            app.draw(&mut win);
                            app.switch_input(i);
                        }
                        Some(Hit::Track(which)) => {
                            let t = app.track_rect(which);
                            if let Some(level) = app.level_of(which) {
                                app.drag = Some((which, slider::value_at(mx, t.x, t.w, level.max)));
                            }
                        }
                        Some(Hit::Standby) => app.toggle_standby(),
                        Some(Hit::Rename) => {
                            if app.picking {
                                app.picking = false;
                                app.say("Rename cancelled.", false);
                            } else {
                                app.picking = true;
                                app.say("Click the input to rename (or press its key).", false);
                            }
                        }
                        Some(Hit::Refresh) => {
                            app.say("Reading the monitor...", false);
                            app.draw(&mut win);
                            app.load();
                        }
                        None => {}
                    }
                    app.draw(&mut win);
                } else if !b.left && down {
                    down = false;
                    // A slider sets the monitor once, on release: DDC/CI is
                    // slow, and a monitor stores each change.
                    if let Some((which, value)) = app.drag.take() {
                        app.set_level(which, value);
                        app.draw(&mut win);
                    }
                }
            }
            _ => {}
        }
    }
}
