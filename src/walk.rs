//! The walk-through: the whole program driven with no window, to find what breaks when it is used.
//!
//! The interface is drawn frame by frame as it is on screen, and each frame says what is on it: every button,
//! tick box, list, number and text box, by kind and by name, with where it is (the tree a screen reader is
//! given). The walk takes them one at a time, newest first, so that a window or a menu a click opens is gone
//! through before it is left. It moves the pointer onto the control and clicks; a control the pointer cannot
//! get at (scrolled out of sight, or under something) is pressed by name instead. Numbers are clicked and
//! typed into, text boxes typed into, tick boxes clicked twice.
//!
//! After every one of them it checks what the click did:
//!
//! - nothing panicked;
//! - the click landed on the control it was meant for, not on something else;
//! - a tick box changed over, and changed back at the second click;
//! - a number box still shows a number after something was typed into it;
//! - if the job changed, it can still be written to a file and read back the same, and the program posted from
//!   it has no number in it that is not a number;
//! - if the job changed, Undo gives back exactly the job as it was before, and Redo the job as it was after;
//! - nothing on screen has a place that is not a place (no size, or not a number).
//!
//! Nothing outside the program is touched: file dialogs are not shown, nothing is saved, no machine is
//! connected to. What was asked for is counted instead.

use crate::app::{App, Layout};
use eframe::egui::{self, accesskit, output::OutputEvent};
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::path::{Path, PathBuf};

/// The size of the window the program is drawn in.
const SIZE: egui::Vec2 = egui::vec2(1500.0, 950.0);

/// What a walk found.
#[derive(Debug, Default, Clone)]
pub struct Report {
    pub file: String,
    pub layout: &'static str,
    pub steps: usize,
    /// Every control met on the way, by kind and name.
    pub met: BTreeSet<String>,
    /// Those acted on, and how many times each.
    pub done: BTreeMap<String, usize>,
    /// How they were got at: with the pointer, by name where the pointer could not get at them, and areas with
    /// no name that were clicked with nothing to say they took it.
    pub by_pointer: usize,
    pub by_name: usize,
    pub unnamed: usize,
    /// Changes to the job that were checked: written and read back, posted, undone and redone.
    pub changes: usize,
    /// Changes to the program's text.
    pub edits: usize,
    /// What was asked for outside the program, and how often.
    pub asked: BTreeMap<String, usize>,
    /// What is wrong.
    pub faults: Vec<String>,
    /// What the program was slow to answer: the window is frozen for as long. Over `FROZEN` seconds it is a fault.
    pub slow: Vec<String>,
}

/// How long the program may take over one click, in seconds, before that is told of; and before it is a fault.
const SLOW: f64 = 4.0;
const FROZEN: f64 = 30.0;

impl Report {
    pub fn line(&self) -> String {
        let asked = if self.asked.is_empty() { "nothing".to_string() } else { self.asked.iter().map(|(k, n)| format!("{k} ×{n}")).collect::<Vec<_>>().join(", ") };
        format!(
            "{}, {} layout: {} steps; {} controls met, {} acted on ({} clicks with the pointer, {} by name, {} on areas with no name); {} changes to the job checked, {} to the text; asked for outside the program: {}; {}",
            self.file,
            self.layout,
            self.steps,
            self.met.len(),
            self.done.len(),
            self.by_pointer,
            self.by_name,
            self.unnamed,
            self.changes,
            self.edits,
            asked,
            match (self.faults.len(), self.slow.len()) {
                (0, 0) => "nothing wrong".to_string(),
                (0, s) => format!("nothing wrong, {s} slow to answer"),
                (f, 0) => format!("{f} FAULTS"),
                (f, s) => format!("{f} FAULTS, {s} slow to answer"),
            }
        )
    }
}

/// A control on screen.
#[derive(Clone, Debug)]
struct Control {
    id: accesskit::NodeId,
    role: accesskit::Role,
    /// Its own name; for one that has none, the words written to its left.
    name: String,
    /// Whether that name is its own (a click on it then says so).
    named: bool,
    value: Option<String>,
    rect: egui::Rect,
    enabled: bool,
    toggled: Option<bool>,
    clicks: bool,
    /// The window it is in, if it is in one.
    window: String,
}

impl Control {
    fn kind(&self) -> &'static str {
        use accesskit::Role;
        match self.role {
            Role::Button => "button",
            Role::CheckBox => "tick box",
            Role::RadioButton => "choice",
            Role::ComboBox => "list",
            Role::SpinButton => "number",
            Role::Slider => "slider",
            Role::TextInput => "text box",
            Role::Link => "link",
            Role::ColorWell => "colour",
            _ => "area",
        }
    }

    /// What a person would call it.
    fn called(&self) -> String {
        let name: String = self.name.chars().take(60).collect();
        let what = if name.is_empty() { format!("{} with no name", self.kind()) } else if self.named { format!("{} “{}”", self.kind(), name) } else { format!("{} by “{}”", self.kind(), name) };
        if self.window.is_empty() { what } else { format!("{what} in “{}”", self.window) }
    }

    /// Whether a click the program reports is a click on this.
    fn is(&self, info: &egui::WidgetInfo) -> bool {
        use accesskit::Role;
        use egui::WidgetType as T;
        let kind = match info.typ {
            T::Link => Role::Link,
            T::TextEdit => Role::TextInput,
            T::Button | T::ImageButton | T::CollapsingHeader | T::SelectableLabel => Role::Button,
            T::Checkbox => Role::CheckBox,
            T::RadioButton => Role::RadioButton,
            T::ComboBox => Role::ComboBox,
            T::Slider => Role::Slider,
            T::DragValue => Role::SpinButton,
            T::ColorButton => Role::ColorWell,
            _ => return false,
        };
        kind == self.role && (!self.named || info.label.as_deref().unwrap_or("") == self.name)
    }
}

/// The program, drawn with no window.
struct Stage {
    ctx: egui::Context,
    app: App,
    time: f64,
    /// What the program last put on the clipboard.
    #[allow(dead_code)]
    copied: String,
    /// How many times it has asked the window system for what is on the clipboard.
    #[allow(dead_code)]
    pastes: usize,
    /// How wide the window is: as wide as `SIZE` unless a test narrows it.
    width: f32,
}

/// What a frame showed, and what the program said was done in it.
#[derive(Default)]
struct Seen {
    controls: Vec<Control>,
    /// What is written on screen that is not a control: each label's words.
    #[cfg_attr(not(test), allow(dead_code))]
    said: Vec<String>,
    events: Vec<OutputEvent>,
}

/// Whether each step is printed as it is taken (`--trace`): for looking into a fault.
pub static TRACE: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Where the job is written before each step, if anywhere (`--keep FILE`): a walk that hangs, or is killed for
/// the memory it takes, leaves behind the job that did it, to be opened and looked into.
pub static KEEP: std::sync::Mutex<Option<PathBuf>> = std::sync::Mutex::new(None);

/// The last panic's own words, for the report: where it was and what it said.
static PANICKED: std::sync::Mutex<String> = std::sync::Mutex::new(String::new());

impl Stage {
    fn new(layout: Layout, file: &Path) -> Self {
        let ctx = egui::Context::default();
        ctx.enable_accesskit();
        let app = App::headless(&ctx, layout, vec![file.to_path_buf()]);
        Self { ctx, app, time: 0.0, copied: String::new(), pastes: 0, width: SIZE.x }
    }

    /// One frame, with what the pointer and the keys do in it. `Err` with the panic's words if it panicked.
    fn frame(&mut self, events: Vec<egui::Event>) -> Result<Seen, String> {
        let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(self.width, SIZE.y))), time: Some(self.time), predicted_dt: 1.0 / 60.0, focused: true, events, ..Default::default() };
        self.time += 1.0 / 60.0;
        let (ctx, app) = (&self.ctx, &mut self.app);
        let out = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| ctx.run(input, |ctx| app.frame(ctx)))).map_err(|e| {
            let said = e.downcast_ref::<String>().cloned().or_else(|| e.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default();
            let at = PANICKED.lock().map(|s| s.clone()).unwrap_or_default();
            if at.is_empty() { said } else { at }
        })?;
        if !out.platform_output.copied_text.is_empty() {
            self.copied = out.platform_output.copied_text.clone();
        }
        self.pastes += out.viewport_output.values().flat_map(|v| v.commands.iter()).filter(|c| matches!(c, egui::ViewportCommand::RequestPaste)).count();
        Ok(Seen { controls: out.platform_output.accesskit_update.as_ref().map(controls).unwrap_or_default(), said: out.platform_output.accesskit_update.as_ref().map(|u| u.nodes.iter().filter(|(_, n)| n.role() == accesskit::Role::Label).filter_map(|(_, n)| n.name().map(|t| t.to_string())).collect()).unwrap_or_default(), events: out.platform_output.events })
    }

    /// Some frames with nothing done in them, a quarter of a second and more going by: long enough for the
    /// program to have taken note of a change to the job.
    fn settle(&mut self) -> Result<Seen, String> {
        let mut events = Vec::new();
        for _ in 0..3 {
            events.extend(self.frame(Vec::new())?.events);
        }
        self.time += 0.3;
        self.frame(Vec::new())?;
        let mut seen = self.frame(Vec::new())?;
        events.append(&mut seen.events);
        seen.events = events;
        Ok(seen)
    }
}

/// The controls in a frame's tree.
fn controls(update: &accesskit::TreeUpdate) -> Vec<Control> {
    use accesskit::Role;
    let nodes: HashMap<accesskit::NodeId, &accesskit::Node> = update.nodes.iter().map(|(id, n)| (*id, n)).collect();
    let mut parent: HashMap<accesskit::NodeId, accesskit::NodeId> = HashMap::new();
    for (id, n) in &update.nodes {
        for c in n.children() {
            parent.insert(*c, *id);
        }
    }
    let rect_of = |n: &accesskit::Node| n.bounds().map(|b| egui::Rect::from_min_max(egui::pos2(b.x0 as f32, b.y0 as f32), egui::pos2(b.x1 as f32, b.y1 as f32)));
    // (what is written on screen, for naming the controls that have no name of their own)
    let labels: Vec<(egui::Rect, &str)> = update.nodes.iter().filter(|(_, n)| n.role() == Role::Label).filter_map(|(_, n)| Some((rect_of(n)?, n.name()?))).filter(|(_, t)| !t.trim().is_empty()).collect();
    let mut out = Vec::new();
    for (id, n) in &update.nodes {
        let role = n.role();
        if matches!(role, Role::Window | Role::Label | Role::ProgressIndicator | Role::RadioGroup) {
            continue;
        }
        let Some(rect) = rect_of(n) else { continue };
        let own = n.name().unwrap_or("").trim().to_string();
        // (the words to its left, on its line: the nearest of them)
        let beside = || labels.iter().filter(|(r, _)| r.center().y >= rect.top() - 2.0 && r.center().y <= rect.bottom() + 2.0 && r.right() <= rect.left() + 2.0).max_by(|a, b| a.0.right().total_cmp(&b.0.right())).map(|(_, t)| t.trim().to_string()).unwrap_or_default();
        let named = !own.is_empty();
        let mut window = String::new();
        let mut up = parent.get(id);
        while let Some(p) = up {
            if let Some(w) = nodes.get(p).filter(|w| w.role() == Role::Window).and_then(|w| w.name()).filter(|t| !t.is_empty()) {
                window = w.to_string();
                break;
            }
            up = parent.get(p);
        }
        out.push(Control {
            id: *id,
            role,
            name: if named { own } else { beside() },
            named,
            value: n.value().map(|v| v.to_string()),
            rect,
            enabled: !n.is_disabled(),
            toggled: n.toggled().map(|t| t == accesskit::Toggled::True),
            clicks: n.default_action_verb().is_some() || matches!(role, Role::TextInput | Role::Slider | Role::SpinButton),
            window,
        });
    }
    out
}

/// A job without its model: what its file says of everything else. (A model is thousands of triangles, the same
/// before and after; what a click changes is in the rest.)
fn light(job: &bicam::cam::Job) -> bicam::cam::Job {
    let mut j = job.clone();
    j.geometry.model = None;
    if let Some(s) = j.source.as_mut() {
        s.model = None;
    }
    j
}

/// Where two jobs differ, as their files would say it: the names of the settings, a few of them.
fn differs(a: &bicam::cam::Job, b: &bicam::cam::Job) -> String {
    fn walk(path: &str, a: &serde_json::Value, b: &serde_json::Value, out: &mut Vec<String>) {
        if a == b || out.len() >= 6 {
            return;
        }
        match (a, b) {
            (serde_json::Value::Object(x), serde_json::Value::Object(y)) => {
                for k in x.keys().chain(y.keys().filter(|k| !x.contains_key(*k))) {
                    walk(&format!("{path}.{k}"), x.get(k).unwrap_or(&serde_json::Value::Null), y.get(k).unwrap_or(&serde_json::Value::Null), out);
                }
            }
            (serde_json::Value::Array(x), serde_json::Value::Array(y)) if x.len() == y.len() => {
                for (i, (p, q)) in x.iter().zip(y).enumerate() {
                    walk(&format!("{path}[{i}]"), p, q, out);
                }
            }
            _ => {
                let short = |v: &serde_json::Value| v.to_string().chars().take(40).collect::<String>();
                out.push(format!("{} ({} / {})", path.trim_start_matches('.'), short(a), short(b)));
            }
        }
    }
    let mut out = Vec::new();
    if let (Ok(x), Ok(y)) = (serde_json::to_value(light(a)), serde_json::to_value(light(b))) {
        walk("", &x, &y, &mut out);
    }
    if out.is_empty() { "in its model".to_string() } else { out.join(", ") }
}

/// What is wrong with a job as it stands: it must go to its file and come back the same, and post a program
/// whose numbers are all numbers.
fn job_faults(job: &bicam::cam::Job) -> Vec<String> {
    let mut out = Vec::new();
    let small = light(job);
    match serde_json::to_string(&small) {
        Err(e) => out.push(format!("the job cannot be written to a file ({e})")),
        Ok(text) => match serde_json::from_str::<bicam::cam::Job>(&text) {
            Err(e) => out.push(format!("the job's file cannot be opened again ({e})")),
            Ok(back) => {
                // (the same as its file would say it again: what a job works out for itself is not in its file)
                if serde_json::to_string(&back).ok().as_deref() != Some(text.as_str()) {
                    out.push(format!("the job comes back from its file changed: {}", differs(&small, &back)));
                }
            }
        },
    }
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| bicam::cam::post(job))) {
        Err(_) => out.push(format!("posting the job panicked ({})", PANICKED.lock().map(|s| s.clone()).unwrap_or_default())),
        Ok(posted) => {
            for (n, line) in posted.text.lines().enumerate() {
                // (outside remarks, which are words)
                let code: String = line.split(';').next().unwrap_or("").split('(').next().unwrap_or("").to_string();
                if code.contains("NaN") || code.contains("inf") {
                    out.push(format!("the program posted has a number that is not a number: line {} “{}”", n + 1, line));
                    break;
                }
            }
        }
    }
    out
}

/// What to type into a number box, in turn: plain numbers, nought, less than nought, very small, very big, and
/// not a number at all.
const TYPED: [&str; 7] = ["7", "0", "-3", "0.001", "999999", "abc", "12.5"];

/// Walk through the program with `file` open in `layout`, for at most `steps` controls.
pub fn walk(file: &Path, layout: Layout, steps: usize) -> Report {
    let mut r = Report { file: file.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default(), layout: if layout == Layout::Cam { "CAM" } else { "Machinist" }, ..Default::default() };
    // (a panic's own words and place are kept for the report, and not printed in the middle of it)
    let before = std::panic::take_hook();
    std::panic::set_hook(Box::new(|info| {
        if let Ok(mut s) = PANICKED.lock() {
            *s = info.to_string();
        }
    }));
    if let Err(fault) = walk_in(file, layout, steps, &mut r) {
        r.faults.push(fault);
    }
    std::panic::set_hook(before);
    r
}

/// The memory the program holds, in megabytes, where that can be asked (Linux).
fn held() -> Option<f64> {
    let s = std::fs::read_to_string("/proc/self/statm").ok()?;
    let pages: f64 = s.split_whitespace().nth(1)?.parse().ok()?;
    Some(pages * 4096.0 / 1048576.0)
}

/// The most memory the program has held at once so far, in megabytes, where that can be asked (Linux). A click
/// that asks for a gigabyte and gives it straight back is seen by this, and not by `held` at the next click.
fn most() -> Option<f64> {
    let s = std::fs::read_to_string("/proc/self/status").ok()?;
    let kb: f64 = s.lines().find(|l| l.starts_with("VmHWM:"))?.split_whitespace().nth(1)?.parse().ok()?;
    Some(kb / 1024.0)
}

/// How much more memory than it began with a walk may come to hold before that is a fault, in megabytes.
/// (A job from the samples takes some tens; hundreds is a setting that ought to have been turned away.)
const GROWTH: f64 = 700.0;

fn walk_in(file: &Path, layout: Layout, steps: usize, r: &mut Report) -> Result<(), String> {
    let none = egui::Modifiers::default();
    let mut stage = Stage::new(layout, file);
    let opened = |e: String| format!("opening the file panicked: {e}");
    for _ in 0..8 {
        stage.frame(Vec::new()).map_err(opened)?;
    }
    let mut seen = stage.settle().map_err(opened)?;
    let had_job = stage.app.walk_job().is_some();
    if let Some(job) = stage.app.walk_job() {
        for f in job_faults(job) {
            r.faults.push(format!("as opened, {f}"));
        }
    }
    // (when each control was first on screen, which have been tried, and how often each name has been)
    let mut first: HashMap<accesskit::NodeId, usize> = HashMap::new();
    let mut tried: HashSet<accesskit::NodeId> = HashSet::new();
    let mut times: HashMap<String, usize> = HashMap::new();
    let mut from_step: HashMap<usize, usize> = HashMap::new();
    let (mut typed, mut reopened) = (0usize, 0usize);
    let began = most().or_else(held);
    let mut last = String::new();
    for step in 0..steps {
        // ---- a run on memory: said, and the walk ended, before it takes the computer down with it ----
        // (the most it has held at once, not what it holds now: what one click asked for and gave back counts)
        if let (Some(was), Some(is)) = (began, most().or_else(held)) {
            if is - was > GROWTH {
                r.faults.push(format!("after the {last} was clicked, the program held {:.1} GB of memory at once, {:.1} GB more than when the walk began: the walk was ended there", is / 1024.0, (is - was) / 1024.0));
                break;
            }
        }
        for c in &seen.controls {
            first.entry(c.id).or_insert(step);
            r.met.insert(c.called());
            if !(c.rect.width().is_finite() && c.rect.height().is_finite()) || c.rect.width() < 0.0 || c.rect.height() < 0.0 {
                let fault = format!("the {} has a place on screen that is not a place ({:?})", c.called(), c.rect);
                if !r.faults.contains(&fault) {
                    r.faults.push(fault);
                }
            }
        }
        // ---- the next control: one not tried yet, whose name has not been tried often; from what has most
        // lately come on screen first, a few at a time from each lot, top to bottom ----
        let next = seen
            .controls
            .iter()
            .filter(|c| c.enabled && c.clicks && c.rect.width() >= 2.0 && c.rect.height() >= 2.0 && !tried.contains(&c.id) && times.get(&c.called()).copied().unwrap_or(0) < if c.name.is_empty() { 6 } else { 2 })
            .min_by(|a, b| {
                let lot = |c: &Control| (from_step.get(&first[&c.id]).copied().unwrap_or(0) / 4, usize::MAX - first[&c.id]);
                lot(a).cmp(&lot(b)).then(a.rect.top().total_cmp(&b.rect.top())).then(a.rect.left().total_cmp(&b.rect.left()))
            })
            .cloned();
        let Some(c) = next else { break };
        r.steps = step + 1;
        tried.insert(c.id);
        *times.entry(c.called()).or_insert(0) += 1;
        *from_step.entry(first[&c.id]).or_insert(0) += 1;
        *r.done.entry(c.called()).or_insert(0) += 1;
        let what = c.called();
        if TRACE.load(std::sync::atomic::Ordering::Relaxed) {
            println!("    {step:4}: the {what}{}", held().map(|m| format!("  [{m:.0} MB]")).unwrap_or_default());
        }
        last = what.clone();
        let began_step = std::time::Instant::now();
        let panicked = |e: String| format!("clicking the {what} panicked: {e}");
        // ---- it acts on it: and what that leaves is kept, where that was asked for, as soon as it is there ----
        let keep = KEEP.lock().ok().and_then(|k| k.clone());
        let mut job_before = stage.app.walk_job().cloned();
        let mut text_before = stage.app.walk_text().to_string();
        let mut doc_before = stage.app.walk_doc();
        // ---- click it: the pointer onto it, down and up ----
        let on_screen = egui::Rect::from_min_size(egui::Pos2::ZERO, SIZE).shrink(1.0);
        let at = c.rect.intersect(on_screen).center();
        let mut events: Vec<OutputEvent> = Vec::new();
        let reachable = c.rect.intersects(on_screen);
        if reachable {
            events.extend(stage.frame(vec![egui::Event::PointerMoved(at)]).map_err(panicked)?.events);
            events.extend(stage.frame(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: true, modifiers: none }]).map_err(panicked)?.events);
            events.extend(stage.frame(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: false, modifiers: none }]).map_err(panicked)?.events);
            events.extend(stage.frame(Vec::new()).map_err(panicked)?.events);
        }
        let clicked = |events: &[OutputEvent]| -> (bool, Option<String>) {
            let mut other = None;
            for e in events {
                if let OutputEvent::Clicked(info) = e {
                    if c.is(info) {
                        return (true, None);
                    }
                    other = Some(format!("{:?} “{}”", info.typ, info.label.clone().unwrap_or_default()));
                }
            }
            (false, other)
        };
        let (took, other) = clicked(&events);
        let plain = c.role == accesskit::Role::Unknown || c.role == accesskit::Role::GenericContainer;
        if took {
            r.by_pointer += 1;
        } else if plain {
            // (an area with no name says nothing of being clicked: the pointer is all there is)
            r.unnamed += 1;
        } else {
            // The pointer did not get at it: it is out of sight, or something is over it (which took the click
            // instead; that is the program's own business, since what is in front is what should take it).
            // Press it by its name. What the control in front did with the click is its own doing, looked at
            // when its turn comes: what this one does is told from how things stand after that.
            if let Some(other) = other {
                if TRACE.load(std::sync::atomic::Ordering::Relaxed) {
                    println!("          (the click was taken by the {other} in front of it)");
                }
                stage.settle().map_err(panicked)?;
                job_before = stage.app.walk_job().cloned();
                text_before = stage.app.walk_text().to_string();
                doc_before = stage.app.walk_doc();
            }
            let ask = egui::Event::AccessKitActionRequest(accesskit::ActionRequest { action: accesskit::Action::Default, target: c.id, data: None });
            events.extend(stage.frame(vec![ask]).map_err(panicked)?.events);
            events.extend(stage.frame(Vec::new()).map_err(panicked)?.events);
            r.by_name += 1;
        }
        // ---- a number or a text box: type into it ----
        if matches!(c.role, accesskit::Role::SpinButton | accesskit::Role::TextInput) {
            let text = TYPED[typed % TYPED.len()];
            typed += 1;
            stage.frame(vec![egui::Event::Text(text.to_string())]).map_err(panicked)?;
            for pressed in [true, false] {
                stage.frame(vec![egui::Event::Key { key: egui::Key::Enter, physical_key: None, pressed, repeat: false, modifiers: none }]).map_err(panicked)?;
            }
            // (a box of several lines keeps the keys after Enter: it is left as a click anywhere else leaves it)
            stage.ctx.memory_mut(|m| {
                if let Some(id) = m.focused() {
                    m.surrender_focus(id);
                }
            });
        }
        if let (Some(path), Some(job)) = (&keep, stage.app.walk_job()) {
            if let Ok(text) = serde_json::to_string(&light(job)) {
                let _ = std::fs::write(path, text);
            }
        }
        seen = stage.settle().map_err(panicked)?;
        // ---- how long it took to answer: the window is frozen for as long ----
        let answered = began_step.elapsed().as_secs_f64();
        if answered > FROZEN {
            r.faults.push(format!("after the {what} was clicked, the program did not answer for {answered:.0} s"));
        } else if answered > SLOW {
            r.slow.push(format!("after the {what} was clicked, the program took {answered:.0} s to answer"));
        }
        if TRACE.load(std::sync::atomic::Ordering::Relaxed) && stage.ctx.memory(|m| m.focused().is_some()) {
            println!("          (something has the keys)");
        }
        // ---- what it did ----
        let now = seen.controls.iter().find(|n| n.id == c.id);
        if c.role == accesskit::Role::SpinButton {
            if let Some(v) = now.and_then(|n| n.value.as_ref()) {
                // (a number, perhaps with what it is a measure of before it and what it is measured in after it)
                let from = v.char_indices().find(|(i, ch)| ch.is_ascii_digit() || (matches!(ch, '-' | '.') && v[*i + 1..].chars().next().is_some_and(|n| n.is_ascii_digit() || n == '.'))).map_or(v.len(), |(i, _)| i);
                let number: String = v[from..].chars().take_while(|ch| ch.is_ascii_digit() || matches!(ch, '-' | '+' | '.' | 'e' | 'E')).collect();
                if !number.parse::<f64>().is_ok_and(|x| x.is_finite()) {
                    r.faults.push(format!("after “{}” was typed into it, the {what} shows “{v}”, which is not a number", TYPED[(typed - 1) % TYPED.len()]));
                }
            }
        }
        if c.role == accesskit::Role::CheckBox && took {
            if let (Some(was), Some(is)) = (c.toggled, now.and_then(|n| n.toggled)) {
                if was == is {
                    r.faults.push(format!("the {what} was clicked and did not change over"));
                } else if let Some(n) = now.filter(|n| n.enabled) {
                    // and back again
                    let at = n.rect.intersect(on_screen).center();
                    stage.frame(vec![egui::Event::PointerMoved(at)]).map_err(panicked)?;
                    stage.frame(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: true, modifiers: none }]).map_err(panicked)?;
                    stage.frame(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: false, modifiers: none }]).map_err(panicked)?;
                    seen = stage.settle().map_err(panicked)?;
                    if seen.controls.iter().find(|n| n.id == c.id).and_then(|n| n.toggled).is_some_and(|back| back != was) {
                        r.faults.push(format!("the {what} was clicked a second time and did not change back"));
                    }
                }
            }
        }
        for a in stage.app.walk_asked() {
            *r.asked.entry(a).or_insert(0) += 1;
        }
        if stage.app.walk_text() != text_before {
            r.edits += 1;
        }
        // ---- the job, if this changed it ----
        let job_after = stage.app.walk_job().cloned();
        // (of the same program: one that another program has come in front of has not changed)
        let same_doc = stage.app.walk_doc() == doc_before;
        if let (Some(before), Some(after), true) = (&job_before, &job_after, same_doc) {
            if before != after && stage.app.walk_text() == text_before {
                r.changes += 1;
                for f in job_faults(after) {
                    let fault = format!("after the {what} was clicked, {f}");
                    if r.faults.len() < 60 {
                        r.faults.push(fault);
                    }
                }
                // Undo is there to be pressed; it gives back the job as it was, and Redo the job as it is
                if c.name == "Undo" {
                    // (the program's own Undo: what takes that back is Redo, and Undo then gives it again)
                    if !stage.app.walk_undo(true) {
                        r.faults.push(format!("the {what} changed the job ({}) and there is nothing to redo", differs(before, after)));
                    } else if stage.app.walk_job() != Some(before) {
                        r.faults.push(format!("Redo after the {what} was clicked does not give back the job as it was: {}", stage.app.walk_job().map(|j| differs(before, j)).unwrap_or_default()));
                    } else if !stage.app.walk_undo(false) || stage.app.walk_job() != Some(after) {
                        r.faults.push(format!("Undo after the {what} was clicked and redone does not give the job as that left it: {}", stage.app.walk_job().map(|j| differs(after, j)).unwrap_or_default()));
                    }
                } else if !stage.app.walk_can_undo() {
                    r.faults.push(format!("the {what} changed the job ({}) and Undo cannot be pressed", differs(before, after)));
                } else if stage.app.walk_undo(false) {
                    if stage.app.walk_job() != Some(before) {
                        r.faults.push(format!("Undo after the {what} was clicked does not give back the job as it was: {}", stage.app.walk_job().map(|j| differs(before, j)).unwrap_or_default()));
                    }
                    if !stage.app.walk_undo(true) {
                        r.faults.push(format!("after the {what} was clicked and undone, there is nothing to redo"));
                    } else if stage.app.walk_job() != Some(after) {
                        r.faults.push(format!("Redo after the {what} was clicked and undone does not give back the job as it was then: {}", stage.app.walk_job().map(|j| differs(after, j)).unwrap_or_default()));
                    }
                } else {
                    r.faults.push(format!("the {what} changed the job ({}) and Undo knows nothing of it", differs(before, after)));
                }
                seen = stage.settle().map_err(|e| format!("after the {what} was clicked, undone and redone, the program panicked: {e}"))?;
            }
        }
        // ---- a change that made the program slow to answer is taken back, or every step after it would be as slow ----
        if answered > SLOW && same_doc && job_before.is_some() && stage.app.walk_job() != job_before.as_ref() && stage.app.walk_undo(false) {
            seen = stage.settle().map_err(|e| format!("taking back what the {what} did panicked: {e}"))?;
        }
        // ---- the file is gone (its tab was closed, or another program is in front): open it again ----
        if !same_doc && doc_before.is_some_and(|d| stage.app.walk_show(d)) && stage.app.walk_layout() == layout {
            // (another program was opened in front: back to the one being walked through)
            seen = stage.settle().map_err(|e| format!("going back to the file after the {what} was clicked panicked: {e}"))?;
        } else if !same_doc || (had_job && stage.app.walk_job().is_none()) || stage.app.walk_docs() == 0 || stage.app.walk_layout() != layout {
            reopened += 1;
            if reopened > 6 {
                break;
            }
            stage.app.walk_set_layout(layout);
            stage.app.walk_open(file);
            seen = stage.settle().map_err(|e| format!("opening the file again after the {what} was clicked panicked: {e}"))?;
        }
    }
    Ok(())
}

/// Every layout, for each file. Prints a line for each walk and each fault; `false` if anything is wrong.
pub fn run(files: &[PathBuf], steps: usize, list: bool) -> bool {
    let mut ok = true;
    let mut all: BTreeMap<String, usize> = BTreeMap::new();
    let (mut walks, mut changes) = (0, 0);
    for f in files {
        for layout in [Layout::Cam, Layout::Machinist] {
            let r = walk(f, layout, steps);
            println!("{}", r.line());
            for fault in &r.faults {
                println!("    FAULT: {fault}");
            }
            for slow in &r.slow {
                println!("    SLOW: {slow}");
            }
            ok &= r.faults.is_empty();
            walks += 1;
            changes += r.changes;
            for (k, n) in r.done {
                *all.entry(k).or_insert(0) += n;
            }
        }
    }
    println!("{walks} walks: {} different controls acted on, {changes} changes to a job checked; {}", all.len(), if ok { "nothing wrong" } else { "FAULTS, listed above" });
    if list {
        for (k, n) in &all {
            println!("    {n:4} × {k}");
        }
    }
    ok
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The walk-through knows what it clicks, clicks a good deal of it in both layouts, checks what the clicks
    /// do to the job, and finds nothing wrong.
    /// Click the control with this name (the lowest on screen, where the menu bar has one of the same name), and
    /// give the program time to take note of it.
    fn click(stage: &mut Stage, seen: &Seen, name: &str) -> Seen {
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, SIZE).shrink(1.0);
        let c = seen.controls.iter().filter(|c| c.name == name && c.rect.intersects(screen)).max_by(|a, b| a.rect.top().total_cmp(&b.rect.top())).unwrap_or_else(|| panic!("no “{name}” on screen among {:?}", seen.controls.iter().filter(|c| !c.name.is_empty()).map(|c| c.name.chars().take(40).collect::<String>()).collect::<Vec<_>>()));
        let at = c.rect.intersect(screen).center();
        let none = egui::Modifiers::default();
        stage.frame(vec![egui::Event::PointerMoved(at)]).unwrap();
        stage.frame(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: true, modifiers: none }]).unwrap();
        stage.frame(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: false, modifiers: none }]).unwrap();
        stage.settle().unwrap()
    }

    /// Press the pointer's button at a place on screen.
    fn press(stage: &mut Stage, at: egui::Pos2) -> Seen {
        let none = egui::Modifiers::default();
        stage.frame(vec![egui::Event::PointerMoved(at)]).unwrap();
        stage.frame(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: true, modifiers: none }]).unwrap();
        stage.frame(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: false, modifiers: none }]).unwrap();
        stage.settle().unwrap()
    }

    /// Turn the wheel until the control with this name is on screen, then click it.
    fn find_and_click(stage: &mut Stage, seen: Seen, name: &str) -> Seen {
        let (mut seen, mut was) = (seen, f32::NAN);
        for _ in 0..60 {
            let Some(c) = seen.controls.iter().filter(|c| c.name == name).max_by(|a, b| a.rect.top().total_cmp(&b.rect.top())) else { panic!("no “{name}” in the window") };
            let y = c.rect.center().y;
            // (the head of a branch's window, which does not scroll, comes as far down as 380 when it has a line
            // to say that the program waits to be posted: a thing higher than that may be under the head, where
            // it cannot be clicked, unless it is as far down as it will come and so at the top of what scrolls)
            if (400.0..880.0).contains(&y) || (y == was && y > 30.0) {
                return click(stage, &seen, name);
            }
            was = y;
            // (over whatever it is in: the tree, or the window a branch of it opens)
            let over = egui::pos2(c.rect.center().x, 500.0);
            stage.frame(vec![egui::Event::PointerMoved(over)]).unwrap();
            stage.frame(vec![egui::Event::MouseWheel { unit: egui::MouseWheelUnit::Point, delta: egui::vec2(0.0, (500.0 - y).clamp(-300.0, 300.0)), modifiers: egui::Modifiers::default() }]).unwrap();
            seen = stage.settle().unwrap();
        }
        panic!("“{name}” could not be brought on screen");
    }

    /// A sliding headstock's settings are in the CAM layout, under Machine in the lathe's tree, and act on the job.
    #[test]
    fn a_sliding_headstocks_settings_are_in_the_cam_layout() {
        let file = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples").join("swiss_pin.nc");
        let mut stage = Stage::new(Layout::Cam, &file);
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        // the sample comes in as a sliding headstock's job that goes round again
        let swiss = |stage: &Stage| stage.app.walk_job().and_then(|j| j.turn.as_ref()).map(|t| t.swiss).expect("a lathe job");
        assert!(swiss(&stage).on && swiss(&stage).again && !swiss(&stage).gang_on, "{:?}", swiss(&stage));
        // (the notes on how the job was made again are put away, to leave room for the tree; its branches have no
        // names of their own, so each is opened in turn until the lathe's Machine is the one that is open)
        let mut seen = click(&mut stage, &seen, "Hide");
        let rows = |seen: &Seen| -> Vec<egui::Pos2> { seen.controls.iter().filter(|c| c.clicks && c.name.is_empty() && c.rect.left() > 1150.0 && c.rect.width() > 250.0 && (c.rect.height() - 24.0).abs() < 1.0).map(|c| c.rect.center()).collect() };
        let has = |seen: &Seen, name: &str| seen.controls.iter().any(|c| c.name == name);
        let branches = rows(&seen).len();
        assert!(branches >= 4, "{branches} branches in the lathe's tree");
        for k in 0..branches {
            let Some(at) = rows(&seen).get(k).copied() else { break };
            seen = press(&mut stage, at);
            if has(&seen, "Sliding headstock (Swiss type)") {
                break;
            }
            // (not this one: shut it again)
            let again = rows(&seen).get(k).copied().unwrap_or(at);
            seen = press(&mut stage, again);
        }
        for name in ["Sliding headstock (Swiss type)", "fitted", "Rough and finish a stretch at a time", "Re-grip the bar for a long part", "Two channels: both spindles cut at once", "Run again for the next part (M99)", "Tools sit on a gang"] {
            assert!(seen.controls.iter().any(|c| c.name == name), "no “{name}” under Machine: {:?}", seen.controls.iter().filter(|c| !c.name.is_empty()).map(|c| c.name.chars().take(40).collect::<String>()).collect::<Vec<_>>());
        }
        // going round again, switched off and on
        let seen = find_and_click(&mut stage, seen, "Run again for the next part (M99)");
        assert!(!swiss(&stage).again);
        let seen = find_and_click(&mut stage, seen, "Run again for the next part (M99)");
        assert!(swiss(&stage).again);
        // the gang: its rows come up, and the tools are numbered for it. The thread tool, T4, is the third turning tool used
        let seen = find_and_click(&mut stage, seen, "Tools sit on a gang");
        assert!(swiss(&stage).gang_on);
        let tools = |stage: &Stage| stage.app.walk_job().and_then(|j| j.turn.as_ref()).map(|t| t.ops.iter().filter(|o| !o.kind.is_support()).map(|o| o.tool).collect::<Vec<_>>()).unwrap_or_default();
        assert_eq!(tools(&stage), [1, 1, 2, 4, 1, 2, 1, 2, 6]);
        let seen = find_and_click(&mut stage, seen, "Number the tools for the gang");
        assert_eq!(tools(&stage), [1, 1, 2, 3, 1, 2, 1, 2, 4]);
        // a new hold of the bar for a long part, and the sub-spindle's work in a channel of its own
        assert!(!swiss(&stage).regrip && !swiss(&stage).channels);
        let seen = find_and_click(&mut stage, seen, "Re-grip the bar for a long part");
        assert!(swiss(&stage).regrip);
        let seen = find_and_click(&mut stage, seen, "Two channels: both spindles cut at once");
        assert!(swiss(&stage).channels);
        let seen = find_and_click(&mut stage, seen, "Two channels: both spindles cut at once");
        assert!(!swiss(&stage).channels);
        // the bushing left out: stretches are no longer offered, and there is nothing to hold the bar for a new grip
        let seen = find_and_click(&mut stage, seen, "fitted");
        assert!(!swiss(&stage).bushing);
        assert!(seen.controls.iter().any(|c| c.name == "Rough and finish a stretch at a time" && !c.enabled));
        assert!(seen.controls.iter().any(|c| c.name == "Re-grip the bar for a long part" && !c.enabled));
        let seen = find_and_click(&mut stage, seen, "fitted");
        assert!(swiss(&stage).bushing);
        // ---- the post for a Citizen Cincom M32: chosen from the list, the job is set up for that lathe ----
        let make = |stage: &Stage| stage.app.walk_job().and_then(|j| j.turn.as_ref()).map(|t| (t.wording.make(), t.wording.proved, t.chuck_open.clone(), t.ch2_head.clone())).expect("a lathe job");
        assert_eq!(make(&stage).0, 0);
        assert!(!has(&seen, "Checked against the machine's manual"));
        // (the list has no name of its own: it goes by the words beside it. It is the first thing in Machine's
        // window, so it is brought down from the top as far as it will come)
        let to_list = |stage: &mut Stage, seen: Seen| -> Seen {
            let (mut seen, mut was) = (seen, f32::NAN);
            for _ in 0..60 {
                let at = seen.controls.iter().find(|c| c.name == "Post for" && c.role == accesskit::Role::ComboBox).map(|c| c.rect.center()).expect("the list of posts");
                if (400.0..880.0).contains(&at.y) || (at.y == was && at.y > 30.0) {
                    return press(stage, at);
                }
                was = at.y;
                stage.frame(vec![egui::Event::PointerMoved(egui::pos2(at.x, 500.0))]).unwrap();
                stage.frame(vec![egui::Event::MouseWheel { unit: egui::MouseWheelUnit::Point, delta: egui::vec2(0.0, (500.0 - at.y).clamp(-300.0, 300.0)), modifiers: egui::Modifiers::default() }]).unwrap();
                seen = stage.settle().unwrap();
            }
            panic!("the list of posts could not be brought on screen");
        };
        let seen = to_list(&mut stage, seen);
        let seen = click(&mut stage, &seen, "Citizen Cincom M32 (type V)");
        assert_eq!(make(&stage), (1, false, "M7".to_string(), "$3".to_string()));
        assert!(swiss(&stage).channels && swiss(&stage).gang_on && swiss(&stage).stroke == 320.0);
        // (its words can be opened and changed, and a program is warned of until they have been checked)
        assert!(has(&seen, "The words of this post"), "{:?}", seen.controls.iter().filter(|c| !c.name.is_empty()).map(|c| c.name.chars().take(40).collect::<String>()).collect::<Vec<_>>());
        let seen = find_and_click(&mut stage, seen, "Checked against the machine's manual");
        assert!(make(&stage).1);
        // and back to a Fanuc or Haas lathe: its own codes again
        let seen = to_list(&mut stage, seen);
        // (the status bar, at the bottom, names the program's dialect in the same words: the entry in the list is the higher)
        let at = seen.controls.iter().filter(|c| c.name == "Fanuc / Haas lathe").map(|c| c.rect.center()).min_by(|a, b| a.y.total_cmp(&b.y)).expect("the list's first entry");
        let seen = press(&mut stage, at);
        assert_eq!(make(&stage), (0, false, "M11".to_string(), "$2".to_string()));
        assert!(!has(&seen, "Checked against the machine's manual"));
    }

    /// The Machinist layout's viewer has its everyday buttons in two groups, the tool and the list of the program's
    /// tools among them, the rest under More, and a cube in its corner that turns the view to the face clicked.
    #[test]
    fn the_viewer_has_its_buttons_in_groups_and_a_cube_that_turns_the_view() {
        use accesskit::Role;
        let file = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples").join("mill.nc");
        let mut stage = Stage::new(Layout::Machinist, &file);
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        let has = |seen: &Seen, name: &str| seen.controls.iter().any(|c| c.name == name);
        let ticked = |seen: &Seen, name: &str| seen.controls.iter().find(|c| c.name == name && c.role == Role::CheckBox).map(|c| c.toggled == Some(true));
        for name in ["3D", "Top", "Front", "Side", "Fit to View", "Path", "Rapids", "Grid", "Tool", "Solid", "Tools (2)", "More"] {
            assert!(has(&seen, name), "no “{}” over the viewer: {:?}", name, names(&seen));
        }
        // (the readout beside the viewer has a "Tool" of its own: the one in the row is the one that is on or off)
        let tool_on = |seen: &Seen| seen.controls.iter().find(|c| c.name == "Tool" && c.toggled.is_some()).map(|c| c.toggled == Some(true));
        let tool_at = |seen: &Seen| seen.controls.iter().find(|c| c.name == "Tool" && c.toggled.is_some()).map(|c| c.rect.center()).unwrap();
        // ---- the tool, and the list of the program's tools, are in the row whether or not Solid is on ----
        assert_eq!(tool_on(&seen), Some(true), "the tool is drawn to begin with: {:?}", names(&seen));
        let seen = press(&mut stage, tool_at(&seen));
        assert_eq!(tool_on(&seen), Some(false), "a click on Tool in the row stops it being drawn");
        let seen = press(&mut stage, tool_at(&seen));
        assert_eq!(tool_on(&seen), Some(true));
        assert!(!has(&seen, "Fit") && !has(&seen, "Stock") && !has(&seen, "Tool colours"), "{:?}", names(&seen));
        assert!(!stage.app.walk_tools_open());
        let seen = click(&mut stage, &seen, "Tools (2)");
        assert!(stage.app.walk_tools_open() && has(&seen, "Tool library..."), "Tools opens the list of the program's tools with Solid off: {:?}", names(&seen));
        let seen = click(&mut stage, &seen, "Tools (2)");
        assert!(!stage.app.walk_tools_open() && !has(&seen, "Tool library..."), "and a second click closes it: {:?}", names(&seen));
        // ---- More has what is wanted only now and then, and no longer the tool or its list ----
        let seen = click(&mut stage, &seen, "More");
        assert!(ticked(&seen, "Tool").is_none() && !has(&seen, "Tools (2)..."), "the tool and its list are in the row, not in More: {:?}", names(&seen));
        assert!(!has(&seen, "Tool colours"), "the solid model's settings are for when Solid is on: {:?}", names(&seen));
        let seen = click(&mut stage, &seen, "More");
        // ---- with Solid on, the row has the stock beside the tools, and More has the solid model's settings ----
        let seen = click(&mut stage, &seen, "Solid");
        assert!(has(&seen, "Stock") && has(&seen, "Tools (2)"), "{:?}", names(&seen));
        let seen = click(&mut stage, &seen, "More");
        assert!(has(&seen, "Tool colours") && !has(&seen, "Stock..."), "{:?}", names(&seen));
        let seen = click(&mut stage, &seen, "More");
        // the list of tools stays open when Solid goes off; the stock's settings close with the solid model
        let seen = click(&mut stage, &seen, "Tools (2)");
        let seen = click(&mut stage, &seen, "Solid");
        assert!(stage.app.walk_tools_open(), "the list of tools does not need the solid model: {:?}", names(&seen));
        let seen = click(&mut stage, &seen, "Tools (2)");
        // ---- the status bar counts the tools, and a click on the count opens the list ----
        assert!(!stage.app.walk_tools_open());
        let seen = click(&mut stage, &seen, "2 tools");
        assert!(stage.app.walk_tools_open(), "a click on the status bar's count of tools opens their list: {:?}", names(&seen));
        click(&mut stage, &seen, "Tools (2)");
        // ---- the cube: a click on a face looks straight at it ----
        let (faces, yaw, tilt) = stage.app.walk_looking();
        assert!((yaw + 0.6).abs() < 1e-9 && (tilt - 0.9).abs() < 1e-9, "the view starts three-quarter on: {} {}", yaw, tilt);
        let face = |faces: &[(&'static str, egui::Pos2)], name: &str| faces.iter().find(|f| f.0 == name).map(|f| f.1).unwrap_or_else(|| panic!("no {} on the cube: {:?}", name, faces));
        assert_eq!(faces.len(), 3, "three faces of a cube are seen from a corner: {:?}", faces);
        press(&mut stage, face(&faces, "FRONT"));
        let (faces, yaw, tilt) = stage.app.walk_looking();
        assert!(yaw.abs() < 1e-9 && tilt.abs() < 1e-9, "a click on FRONT looks at the part from the front: {} {}", yaw, tilt);
        assert_eq!(faces.len(), 1, "straight on, one face is seen: {:?}", faces);
    }

    /// With Follow Tool ticked and the view zoomed in, the view goes with the tool: the tool keeps its place on
    /// screen and the work moves under it. With the whole program in view, or the tick off, the view stays, and
    /// Reset puts the view back where it was.
    #[test]
    fn follow_tool_keeps_the_tool_still_in_a_view_that_is_zoomed_in() {
        let file = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples").join("mill.nc");
        let mut stage = Stage::new(Layout::Machinist, &file);
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        let none = egui::Modifiers::default();
        // (the part's own zero, and a place 10 mm along X from it: where they are on screen says where the view is)
        let zero = |stage: &Stage| stage.app.walk_on_screen([0.0; 3]).unwrap();
        let scale = |stage: &Stage| (stage.app.walk_on_screen([10.0, 0.0, 0.0]).unwrap() - stage.app.walk_on_screen([0.0; 3]).unwrap()).length();
        let tool = |stage: &Stage| stage.app.walk_tool_on_screen();
        let run = |stage: &mut Stage, frames: usize| {
            for _ in 0..frames {
                stage.frame(Vec::new()).unwrap();
            }
        };
        assert!(tool(&stage).is_none(), "nothing is being run to begin with");
        // ---- the whole program in view: the tool moves, and the view does not ----
        let (zero_fitted, scale_fitted) = (zero(&stage), scale(&stage));
        let seen = click(&mut stage, &seen, "Play");
        run(&mut stage, 20);
        let a = tool(&stage).expect("playing, there is a tool");
        run(&mut stage, 40);
        let b = tool(&stage).unwrap();
        assert!((a - b).length() > 3.0, "the tool moves across the view: {:?} {:?}", a, b);
        assert!((zero(&stage) - zero_fitted).length() < 0.01, "with the whole program in view the view stays: {:?} {:?}", zero(&stage), zero_fitted);
        let seen = click(&mut stage, &seen, "Pause");
        // ---- zoomed in, and the run held: the view stays where it is put ----
        let viewer = egui::pos2(500.0, 300.0);
        stage.frame(vec![egui::Event::PointerMoved(viewer)]).unwrap();
        stage.frame(vec![egui::Event::MouseWheel { unit: egui::MouseWheelUnit::Point, delta: egui::vec2(0.0, 300.0), modifiers: none }]).unwrap();
        run(&mut stage, 40);
        assert!(scale(&stage) > scale_fitted * 1.5, "the wheel zooms in: {} {}", scale(&stage), scale_fitted);
        let zero_zoomed = zero(&stage);
        run(&mut stage, 10);
        assert!((zero(&stage) - zero_zoomed).length() < 0.01, "held, the tool is not moving and neither is the view");
        // ---- played: the tool keeps its place, and the work moves under it ----
        let seen = click(&mut stage, &seen, "Play");
        run(&mut stage, 5);
        let (a, za) = (tool(&stage).unwrap(), zero(&stage));
        run(&mut stage, 40);
        let (b, zb) = (tool(&stage).unwrap(), zero(&stage));
        assert!((a - b).length() < 0.6, "the tool keeps its place on screen: {:?} {:?}", a, b);
        assert!((za - zb).length() > 3.0, "and the work moves under it: {:?} {:?}", za, zb);
        let rect = egui::Rect::from_min_size(egui::Pos2::ZERO, SIZE);
        assert!(rect.contains(b), "the tool is in sight: {:?}", b);
        // ---- Reset: the run is over, and the view is back where it was zoomed to ----
        let seen = click(&mut stage, &seen, "Reset");
        assert!(tool(&stage).is_none(), "Reset ends the run");
        assert!((zero(&stage) - zero_zoomed).length() < 0.6, "Reset puts the view back where it was: {:?} {:?}", zero(&stage), zero_zoomed);
        // ---- played again, and the tick taken off: the view stays where it then is, and the tool goes on ----
        let seen = click(&mut stage, &seen, "Play");
        run(&mut stage, 30);
        let seen = click(&mut stage, &seen, "Follow Tool");
        run(&mut stage, 3);
        let (a, za) = (tool(&stage).unwrap(), zero(&stage));
        run(&mut stage, 40);
        let (b, zb) = (tool(&stage).unwrap(), zero(&stage));
        assert!((za - zb).length() < 0.01, "with the tick off the view stays: {:?} {:?}", za, zb);
        assert!((a - b).length() > 3.0, "and the tool moves across it: {:?} {:?}", a, b);
        // ---- ticked again and played on, then Reset: the view goes back to where it was when the tick was put on,
        // since that is where the view was left ----
        let seen = click(&mut stage, &seen, "Follow Tool");
        run(&mut stage, 30);
        assert!((zero(&stage) - zb).length() > 3.0, "ticked again, the view goes with the tool again");
        click(&mut stage, &seen, "Reset");
        assert!((zero(&stage) - zb).length() < 0.6, "Reset takes off only what the view was carried since: {:?} {:?}", zero(&stage), zb);
        // (none of this changes how far in the view is)
        assert!(scale(&stage) > scale_fitted * 1.5);
    }

    /// In the simulation a lathe's tool is drawn as what it is. The sample's drill is a round tool on the centre
    /// line with its body towards +Z, where it used to be a turning tool standing up from the part.
    #[test]
    fn the_simulation_draws_a_lathes_drill_on_the_centre_line() {
        use crate::preview::LatheTool;
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let (mut stage, _) = started(Layout::Machinist, &samples.join("lathe.nc"));
        let at = |stage: &mut Stage, seconds: f64| {
            stage.app.walk_sim_to(seconds);
            for _ in 0..3 {
                stage.frame(Vec::new()).unwrap();
            }
            stage.app.walk_lathe_tool().expect("a lathe tool is drawn while the simulation is part way through")
        };
        // (the sample: T1 roughs from the start, T3 grooves, T4 threads, and T5, a 12 mm drill, ends it)
        assert_eq!(at(&mut stage, 10.0).0, LatheTool::Outside);
        assert_eq!(at(&mut stage, 104.0), (LatheTool::Axial, 1.0));
        let forms: std::collections::HashSet<String> = (0..110).map(|t| format!("{:?}", at(&mut stage, t as f64).0)).collect();
        for form in ["Outside", "Blade", "OutsideThread", "Axial"] {
            assert!(forms.contains(form), "no {form} tool drawn in the whole run: {forms:?}");
        }
    }

    /// A window that scales what is in it to its own width stays the size it opens at. Where what was in it
    /// needed a little more room than the window had, the window grew to fit, its text was scaled up to the new
    /// width, which needed more room again, and so on until the window was wider than the screen.
    #[test]
    fn a_window_that_scales_its_text_does_not_grow_by_itself() {
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let width = |stage: &Stage, title: &str| stage.ctx.memory(|m| m.area_rect(egui::Id::new(title))).map(|r| r.width());
        let (mut stage, seen) = started(Layout::Machinist, &samples.join("mill.nc"));
        click(&mut stage, &seen, "Send to Machine");
        let mut widths = Vec::new();
        for _ in 0..90 {
            stage.frame(Vec::new()).unwrap();
            widths.push(width(&stage, "Machine connection").expect("the Machine connection window is open"));
        }
        let (early, last) = (widths[10], widths[89]);
        assert!(last < 700.0, "the window opens 540 wide and has grown to {last}: {:?}", widths.iter().step_by(10).collect::<Vec<_>>());
        assert!((last - early).abs() < 1.0, "the window is still changing its width: {:?}", widths.iter().step_by(10).collect::<Vec<_>>());
        // ---- the other windows that scale what is in them: each settles near the width it opens at ----
        let settles = |stage: &mut Stage, title: &str, opens_at: f32| {
            let mut widths = Vec::new();
            for _ in 0..90 {
                stage.frame(Vec::new()).unwrap();
                widths.push(width(stage, title).unwrap_or_else(|| panic!("the {title} window is not open")));
            }
            let (early, last) = (widths[10], widths[89]);
            assert!(last < opens_at * 1.3, "{title} opens {opens_at} wide and has grown to {last}: {:?}", widths.iter().step_by(10).collect::<Vec<_>>());
            assert!((last - early).abs() < 1.0, "{title} is still changing its width: {:?}", widths.iter().step_by(10).collect::<Vec<_>>());
        };
        // (each by the name its place and size are remembered under: its title, but for the tool library, which
        // was given one of its own when it became a table)
        for (menu, item, title, opens_at) in [("Machine", "Tool library...", "tool_library_table", 1100.0), ("Machine", "Speeds and feeds...", "Speeds and feeds", 560.0), ("Help", "Quick start guide", "BiCAM quick start", 780.0)] {
            let (mut stage, seen) = started(Layout::Machinist, &samples.join("mill.nc"));
            let seen = click(&mut stage, &seen, menu);
            assert!(seen.controls.iter().any(|c| c.name == item), "no {item} under {menu}: {:?}", names(&seen));
            click(&mut stage, &seen, item);
            settles(&mut stage, title, opens_at);
        }
        let (mut stage, seen) = started(Layout::Cam, &samples.join("mill.nc"));
        click(&mut stage, &seen, "Draw");
        settles(&mut stage, "Draw", 330.0);
    }

    /// The tool library is a table of its tools: a heading puts it in order by that column, a picture of a type
    /// hides the tools of that type, the diameter and the kind of end narrow it further, and Reset all shows every
    /// tool again. Before 2026-12-17 it was a list of names, found only by typing.
    #[test]
    fn the_tool_library_is_a_table_that_is_put_in_order_and_filtered() {
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let (mut stage, seen) = started(Layout::Cam, &samples.join("mill.nc"));
        let library = bicam::stock::LibraryTool::starter_set();
        // the rows of the table, from the top down
        let rows = |seen: &Seen| {
            let mut rows: Vec<(f32, String)> = seen.controls.iter().filter(|c| c.toggled.is_some() && library.iter().any(|t| t.name == c.name)).map(|c| (c.rect.top(), c.name.clone())).collect();
            rows.sort_by(|a, b| a.0.total_cmp(&b.0));
            rows.into_iter().map(|r| r.1).collect::<Vec<_>>()
        };
        let named = |kind: bicam::stock::ToolKind| library.iter().filter(|t| t.shape.kind == kind).map(|t| t.name.clone()).collect::<Vec<_>>();
        let seen = click(&mut stage, &seen, "Machine");
        let seen = click(&mut stage, &seen, "Tool library...");
        let all: Vec<String> = library.iter().map(|t| t.name.clone()).collect();
        assert_eq!(rows(&seen), all, "the table opens with every tool, in the library's order: {:?}", names(&seen));
        assert!(seen.said.iter().any(|s| s == &format!("{} tools, kept between sessions", all.len())), "{:?}", seen.said);

        // ---- a heading puts it in order: up, down, and back to the library's own ----
        let by_size = |up: bool| {
            let mut tools = library.clone();
            tools.sort_by(|a, b| if up { a.shape.diameter.total_cmp(&b.shape.diameter) } else { b.shape.diameter.total_cmp(&a.shape.diameter) });
            tools.into_iter().map(|t| t.name).collect::<Vec<_>>()
        };
        let seen = click(&mut stage, &seen, "Dia");
        assert_eq!(rows(&seen), by_size(true), "{:?}", names(&seen));
        let seen = click(&mut stage, &seen, "Dia, upwards");
        assert_eq!(rows(&seen), by_size(false));
        let seen = click(&mut stage, &seen, "Dia, downwards");
        assert_eq!(rows(&seen), all);
        assert_eq!(stage.app.walk_library(), library, "the library itself stays in its own order");

        // ---- a type's picture hides its tools; None hides all, and one clicked then shows only its own ----
        let seen = click(&mut stage, &seen, "Type: end mill");
        assert!(!rows(&seen).is_empty() && rows(&seen).iter().all(|n| !named(bicam::stock::ToolKind::Flat).contains(n)), "{:?}", rows(&seen));
        assert!(seen.said.iter().any(|s| s == &format!("{} of {} tools shown, kept between sessions", all.len() - named(bicam::stock::ToolKind::Flat).len(), all.len())), "{:?}", seen.said);
        // (the window's own All and None: the ones on the line that Reset all is on)
        let beside = |seen: &Seen, name: &str| {
            let line = seen.controls.iter().find(|c| c.name == "Reset all").expect("no Reset all").rect.center().y;
            seen.controls.iter().find(|c| c.name == name && (c.rect.center().y - line).abs() < 6.0).unwrap_or_else(|| panic!("no {name} beside Reset all")).rect.center()
        };
        let at = beside(&seen, "None");
        let seen = press(&mut stage, at);
        assert!(rows(&seen).is_empty() && seen.said.iter().any(|s| s.starts_with("No tools match")), "{:?}", seen.said);
        let seen = click(&mut stage, &seen, "Type: drill");
        assert_eq!(rows(&seen), named(bicam::stock::ToolKind::Drill));
        let at = beside(&seen, "All");
        let seen = press(&mut stage, at);
        assert_eq!(rows(&seen), all);

        // ---- by the kind of end: without those that have no radius, only the ball mill is left ----
        let seen = click(&mut stage, &seen, "No radius");
        assert_eq!(rows(&seen), named(bicam::stock::ToolKind::Ball));
        // ---- Reset all shows every tool again, and is there to press only when something is held back ----
        let reset = |seen: &Seen| seen.controls.iter().find(|c| c.name == "Reset all").map(|c| c.enabled);
        assert_eq!(reset(&seen), Some(true));
        let seen = click(&mut stage, &seen, "Reset all");
        assert_eq!(rows(&seen), all);
        assert_eq!(reset(&seen), Some(false));

        // ---- a row clicked is the tool whose measurements are beside the table, wherever the table has it ----
        let seen = click(&mut stage, &seen, "Dia");
        let seen = click(&mut stage, &seen, &by_size(true)[0]);
        assert_eq!(stage.app.walk_library_chosen().as_deref(), Some(by_size(true)[0].as_str()), "{:?}", names(&seen));
        // ---- and a tool added is in the table, whatever was held back ----
        let seen = click(&mut stage, &seen, "Full radius");
        let seen = click(&mut stage, &seen, "Add");
        assert!(rows(&seen).len() == all.len() || seen.controls.iter().any(|c| c.name == "New tool"), "{:?}", names(&seen));
        assert_eq!(stage.app.walk_library_chosen().as_deref(), Some("New tool"));
        assert_eq!(reset(&seen), Some(false), "adding a tool lets every tool through again");
    }

    /// Import in the tool library takes a Mastercam tool library (.tooldb) as well as BiCAM's own: its mill tools
    /// are in the table, what was left out is said in the window, a second import adds nothing twice, and the
    /// tools can be taken out again. Before 2026-12-17 only BiCAM's own .json could be read.
    #[test]
    fn a_mastercam_tool_library_is_imported_into_the_tool_library() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let (mut stage, seen) = started(Layout::Cam, &root.join("samples").join("mill.nc"));
        let own = bicam::stock::LibraryTool::starter_set();
        let seen = click(&mut stage, &seen, "Machine");
        click(&mut stage, &seen, "Tool library...");
        let file = root.join("tests/data/mastercam_layout.tooldb");
        stage.app.walk_import_library(&file);
        let seen = stage.settle().unwrap();
        let said = |seen: &Seen, what: &str| seen.said.iter().any(|s| s.contains(what));
        let has = |seen: &Seen, what: &str| seen.controls.iter().any(|c| c.name == what);

        // ---- the tools are in the library after its own, the first of them chosen ----
        let library = stage.app.walk_library();
        assert_eq!(library.len(), own.len() + 147);
        assert_eq!(library[..own.len()], own[..]);
        assert_eq!(stage.app.walk_library_chosen().as_deref(), Some("CENTRE DRILL 3.15"));
        // (and in view, though it is far down a table that was at its top)
        let row = seen.controls.iter().find(|c| c.name == "CENTRE DRILL 3.15" && c.toggled == Some(true)).expect("the chosen row");
        let foot = seen.controls.iter().find(|c| c.name == "Duplicate").expect("the buttons under the table").rect.top();
        assert!(row.rect.bottom() <= foot + 1.0 && row.rect.top() > 0.0, "the chosen tool is out of view: {:?} with the table's foot at {foot}", row.rect);
        let drill = library.iter().find(|t| t.name == "DRILL 6.8").expect("the drill");
        assert_eq!((drill.shape.kind, drill.shape.diameter, drill.shape.point_angle, drill.body.flute_len), (bicam::stock::ToolKind::Drill, 6.8, 135.0, 40.0));
        // ---- and the window says what came and what did not ----
        assert!(said(&seen, "Added 147 tools from Mastercam library"), "{:?}", seen.said);
        for what in ["2 lathe tools left out", "1 tool given in inches is now in millimetres", "Mastercam's slot mill came in as the nearest type here", "Stick-out and holder are not part of a Mastercam tool"] {
            assert!(said(&seen, what), "no “{what}” in {:?}", seen.said);
        }
        assert!(said(&seen, &format!("{} tools, kept between sessions", own.len() + 147)), "{:?}", seen.said);
        assert!(stage.app.walk_said().1.is_empty(), "nothing is said to have gone wrong: {:?}", stage.app.walk_said());

        // ---- the same library again adds nothing twice ----
        stage.app.walk_import_library(&file);
        let seen = stage.settle().unwrap();
        assert_eq!(stage.app.walk_library().len(), own.len() + 147);
        assert!(said(&seen, "Added 0 tools from Mastercam library") && said(&seen, "(147 already in the library)"), "{:?}", seen.said);
        assert!(!has(&seen, "Take them out again"), "there is nothing of this import to take out: {:?}", names(&seen));
        let seen = click(&mut stage, &seen, "Dismiss");
        assert!(!has(&seen, "Dismiss"));

        // ---- taken out again, the library is as it was ----
        let mut mine = stage.app.walk_library();
        mine.truncate(own.len());
        stage.app.walk_set_library(mine);
        stage.app.walk_import_library(&file);
        let seen = stage.settle().unwrap();
        assert_eq!(stage.app.walk_library().len(), own.len() + 147);
        let seen = click(&mut stage, &seen, "Take them out again");
        assert_eq!(stage.app.walk_library(), own);
        assert!(!has(&seen, "Take them out again") && stage.app.walk_said().0.contains("Took out 147 tools"), "{:?}", stage.app.walk_said());

        // ---- a file that is neither kind of library is refused in words, and the library left alone ----
        stage.app.walk_import_library(&root.join("samples").join("mill.nc"));
        stage.settle().unwrap();
        assert!(stage.app.walk_said().1.contains("Could not read") && stage.app.walk_said().1.contains("as a tool library"), "{:?}", stage.app.walk_said());
        assert_eq!(stage.app.walk_library(), own);
    }

    /// Import in the tool library also takes a Fusion 360 library (zipped as a .tools file here) and a table from
    /// a spreadsheet, and Export writes the library as such a table, which reads back as the library it was.
    #[test]
    fn a_fusion_library_and_a_table_are_imported_and_the_library_goes_out_as_a_table() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let dir = scratch("tool_lists");
        let (mut stage, seen) = started(Layout::Cam, &root.join("samples").join("mill.nc"));
        let own = bicam::stock::LibraryTool::starter_set();
        let seen = click(&mut stage, &seen, "Machine");
        click(&mut stage, &seen, "Tool library...");
        let said = |seen: &Seen, what: &str| seen.said.iter().any(|s| s.contains(what));

        // ---- a Fusion 360 library ----
        stage.app.walk_import_library(&root.join("tests/data/fusion_layout.tools"));
        let seen = stage.settle().unwrap();
        assert!(stage.app.walk_said().1.is_empty(), "{:?}", stage.app.walk_said());
        let with_fusion = stage.app.walk_library();
        assert_eq!(with_fusion.len(), own.len() + 30);
        assert_eq!(stage.app.walk_library_chosen().as_deref(), Some("10 FLAT 3FL"));
        assert!(said(&seen, "Added 30 tools from Fusion 360 library"), "{:?}", seen.said);
        for what in ["2 lathe tools left out: a Fusion 360 lathe tool", "3 entries left out that are not a cutting tool", "Holders are not brought in"] {
            assert!(said(&seen, what), "no “{what}” in {:?}", seen.said);
        }

        // ---- the library out as a table for a spreadsheet, by the ending of the name given ----
        let table = dir.join("tool-library.csv");
        stage.app.walk_export_library(&table);
        stage.settle().unwrap();
        assert!(stage.app.walk_said().0.contains("Saved the library to"), "{:?}", stage.app.walk_said());
        let written = std::fs::read_to_string(&table).expect("the table is written");
        assert!(written.starts_with("Name,Type,Diameter (mm),") && written.lines().count() == with_fusion.len() + 1, "{}", written.lines().next().unwrap_or(""));

        // ---- and back in from the table: the tools it had, none of the library's own twice ----
        stage.app.walk_set_library(own.clone());
        stage.app.walk_import_library(&table);
        let seen = stage.settle().unwrap();
        assert!(stage.app.walk_said().1.is_empty(), "{:?}", stage.app.walk_said());
        assert_eq!(stage.app.walk_library(), with_fusion);
        assert!(said(&seen, "Added 30 tools from the table") && said(&seen, &format!("({} already in the library)", own.len())), "{:?}", seen.said);

        // ---- BiCAM's own library is still written and read as it was ----
        let json = dir.join("tool-library.json");
        stage.app.walk_export_library(&json);
        stage.app.walk_set_library(Vec::new());
        stage.app.walk_import_library(&json);
        stage.settle().unwrap();
        assert!(std::fs::read_to_string(&json).unwrap().trim_start().starts_with('['));
        assert_eq!(stage.app.walk_library(), with_fusion);
    }

    /// The dovetail is cut in a setup of the part's own job, added at the head of its setups: no new tab. The
    /// window stays, and the removal is still on offer from it, added to the same job. Before 2026-12-18 the
    /// dovetail was cut in a job of its own in a new tab, where the window closed with no removal to add; and
    /// asked for twice it made two.
    #[test]
    fn the_dovetail_prep_is_a_setup_of_the_part_s_job() {
        use bicam::stock::{LibraryTool, ToolKind};
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let (mut stage, _) = started(Layout::Cam, &root.join("samples").join("plate.dxf"));
        let said = |seen: &Seen, what: &str| seen.said.iter().any(|s| s.contains(what));
        let has = |seen: &Seen, what: &str| seen.controls.iter().any(|c| c.name == what);
        let mut library = stage.app.walk_library();
        let mut cutter = LibraryTool::new("Dovetail cutter 45°", 19.0, ToolKind::Dovetail);
        cutter.shape.taper = 45.0;
        cutter.body.flute_len = 6.0;
        library.push(cutter);
        stage.app.walk_set_library(library);
        stage.app.walk_change_job(|job| {
            job.stock.bottom = 6.0;
            job.place();
        });
        let part = stage.app.walk_doc().unwrap();
        let (drawing, cuts, own) = { let job = stage.app.walk_job().unwrap(); (job.geometry.chains.len(), job.ops.len(), job.setup_name.clone()) };
        let seen = stage.settle().unwrap();
        let seen = click(&mut stage, &seen, "Machine");
        let seen = click(&mut stage, &seen, "Dovetail prep...");
        // ---- with the sizes from the job, the dovetail is a setup of that job: no job of its own is offered ----
        assert!(has(&seen, "Sizes from this job") && said(&seen, "added to this job."), "{:?}", seen.said);
        assert!(has(&seen, "Add the prep setup") && !has(&seen, "Make the prep job"), "{:?}", names(&seen));
        assert!(said(&seen, "in a setup of its own at the head of the part's job"), "{:?}", seen.said);
        // (an offset chosen for it that another setup is on already is said)
        *stage.app.walk_dovetail_offsets().0 = Some(54);
        let seen = stage.settle().unwrap();
        assert!(said(&seen, &format!("G54 is the work offset of the setup {} as well", own)), "{:?}", seen.said);
        // (left alone, the offsets go in the order of cutting: this setup on the job's first, the part's one on)
        *stage.app.walk_dovetail_offsets().0 = None;
        let seen = stage.settle().unwrap();
        assert!(!said(&seen, "G54 is the work offset of the setup") && said(&seen, &format!("cut first, so {} moves to G55", own)), "{:?}", seen.said);
        // ---- added: the same tab, the same job, its first setup, turned over in a vise, and posted ----
        click(&mut stage, &seen, "Add the prep setup");
        let seen = stage.settle().unwrap();
        assert!(stage.app.walk_error().is_none(), "{:?}", stage.app.walk_error());
        assert_eq!((stage.app.walk_docs(), stage.app.walk_doc()), (1, Some(part)));
        {
            let job = stage.app.walk_job().unwrap();
            assert_eq!((job.name.as_str(), job.setups.len(), job.active, job.setup_name.as_str(), job.wcs, job.clamps.len()), ("plate", 2, 0, "Dovetail prep", 54, 2));
            assert_eq!(job.ops.iter().map(|o| o.name.as_str()).collect::<Vec<_>>(), ["Rough the shoulders", "Cut the dovetail"]);
            assert!(job.geometry.chains.len() > drawing && job.geometry.chains.len() == drawing + job.lines.len());
            assert_eq!(job.setups.iter().map(|s| (s.name.as_str(), s.wcs, s.ops.len())).collect::<Vec<_>>(), [("Dovetail prep", 54, 2), (own.as_str(), 55, cuts)]);
        }
        assert_eq!(stage.app.walk_said().0, format!("Added the setup Dovetail prep: the stock turned over in an ordinary vise, zero at the middle of its top face, on G54, the first to be cut. Moved on: {} to G55. The removal setup can still be added, from the window", own));
        let text = stage.app.walk_text();
        assert!(text.contains("( CUT THE DOVETAIL )") && text.contains("G54") && !text.contains("G55"), "{text}");
        assert!(stage.app.walk_layout() == Layout::Cam);
        // ---- the window is still there, about the same job: which has its prep setup, and is offered its removal ----
        assert!(said(&seen, "This job has its Dovetail prep setup already") && has(&seen, "Sizes from this job"), "{:?}", seen.said);
        assert!(said(&seen, "Taking the dovetail off") && said(&seen, "added to this job."), "{:?}", seen.said);
        for what in ["To take off: 6 mm comes off", "Support: The dovetail is under the finished part"] {
            assert!(said(&seen, what), "no “{what}” in {:?}", seen.said);
        }
        // (asked for again, there is still the one)
        click(&mut stage, &seen, "Add the prep setup");
        let seen = stage.settle().unwrap();
        assert_eq!((stage.app.walk_docs(), stage.app.walk_job().unwrap().setups.len()), (1, 2));
        // ---- the removal, added from there: the part's setup turned over, after the others, on the next offset ----
        let seen = click(&mut stage, &seen, "Add the removal setup");
        assert_eq!((stage.app.walk_docs(), stage.app.walk_doc()), (1, Some(part)));
        {
            let job = stage.app.walk_job().unwrap();
            assert_eq!((job.name.as_str(), job.setup_name.as_str(), job.wcs, job.active), ("plate", "Dovetail removal", 56, 2));
            assert_eq!(job.setups.iter().map(|s| (s.name.as_str(), s.wcs)).collect::<Vec<_>>(), [("Dovetail prep", 54), (own.as_str(), 55), ("Dovetail removal", 56)]);
            assert!(job.lines.is_empty() && job.geometry.chains.len() == drawing);
        }
        assert!(!said(&seen, "Taking the dovetail off"), "the window is still open");
        assert!(stage.app.walk_text().contains("( FACE OFF THE DOVETAIL )"), "{}", stage.app.walk_text());
        // ---- opened again, with the removal setup in hand: about the part still, with neither to add ----
        let seen = click(&mut stage, &seen, "Machine");
        let seen = click(&mut stage, &seen, "Dovetail prep...");
        assert!(!said(&seen, "Open the setup the part is cut in from the top") && !has(&seen, "Add the removal setup"), "{:?}", seen.said);
        assert!(said(&seen, "This job has its Dovetail prep setup already") && has(&seen, "Sizes from this job"), "{:?}", seen.said);
    }

    /// Closing the program with unsaved work asks about it in a dialog whose words are of a size to be read:
    /// larger than the plain text of the bars, every line inside the window, and nothing shrunk to fit.
    /// Before 2026-12-18 it was drawn at six tenths of the plain size, in a window kept from another run.
    #[test]
    fn unsaved_changes_is_asked_at_a_size_to_be_read() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let (mut stage, _) = started(Layout::Cam, &root.join("samples").join("plate.dxf"));
        stage.app.walk_change_job(|job| {
            job.stock.bottom = 6.0;
            job.place();
        });
        stage.settle().unwrap();
        stage.app.walk_open(&root.join("samples").join("plate.dxf"));
        stage.settle().unwrap();
        stage.app.walk_change_job(|job| {
            job.name = "DOVETAIL PREP".to_string();
            job.stock.bottom = 5.0;
            job.place();
        });
        stage.settle().unwrap();
        stage.app.walk_quit();
        for _ in 0..12 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        for what in ["Not saved, and lost if you close without saving:", "The job plate: its drawing, setup and toolpaths", "The job DOVETAIL PREP: its drawing, setup and toolpaths"] {
            assert!(seen.said.iter().any(|s| s == what), "no “{what}” in {:?}", seen.said);
        }
        let (natural, window) = stage.app.walk_dialog(&stage.ctx, "unsaved_changes");
        let (natural, window) = (natural.expect("measured"), window.expect("on screen"));
        let button = |name: &str| seen.controls.iter().find(|c| c.name == name && c.role == accesskit::Role::Button).unwrap_or_else(|| panic!("no {name}")).rect;
        let (save, cancel) = (button("Save"), button("Cancel"));
        // (a plain button is 18 high: these are a quarter more, and were 11 when the dialog was brought down)
        assert!(save.height() > 21.5 && save.height() < 23.5, "Save {} tall", save.height());
        assert!(window.contains_rect(save) && window.contains_rect(cancel), "{window:?} {save:?} {cancel:?}");
        // (the window is the size its words were measured at: neither they nor it brought down to the other)
        assert!((window.width() - natural.x).abs() < 20.0 && natural.x > 360.0, "{window:?} for {natural:?}");
        let seen = click(&mut stage, &seen, "Cancel");
        assert!(!seen.controls.iter().any(|c| c.name == "Discard"), "still asked");
        assert_eq!(stage.app.walk_docs(), 2);
    }

    /// The dovetail is taken off at the end: from the Dovetail prep window, with the part's job in front, a
    /// setup is added to that job in which the part is turned over in a vise and faced down to its bottom.
    #[test]
    fn a_dovetail_is_faced_off_in_a_setup_added_to_the_part_s_job() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let (mut stage, _) = started(Layout::Cam, &root.join("samples").join("plate.dxf"));
        let said = |seen: &Seen, what: &str| seen.said.iter().any(|s| s.contains(what));
        // ---- with nothing left under the part there is nothing to take off, and no setup is added ----
        stage.app.walk_change_job(|job| {
            job.stock.bottom = 0.0;
            job.place();
        });
        let seen = stage.settle().unwrap();
        let seen = click(&mut stage, &seen, "Machine");
        let seen = click(&mut stage, &seen, "Dovetail prep...");
        assert!(said(&seen, "Taking the dovetail off") && said(&seen, "To take off: There is nothing under the part"), "{:?}", seen.said);
        click(&mut stage, &seen, "Add the removal setup");
        assert_eq!(stage.app.walk_job().unwrap().setups.len().max(1), 1);
        // ---- with 6 mm under it: what comes off, what the vise has of it, and what it is faced with ----
        stage.app.walk_change_job(|job| {
            job.stock.bottom = 6.0;
            job.place();
        });
        let seen = stage.settle().unwrap();
        for what in ["To take off: 6 mm comes off", "Sides: The part has flat sides", "Held by: The jaws hold the part by", "Facing tool: Faced with"] {
            assert!(said(&seen, what), "no “{what}” in {:?}", seen.said);
        }
        // ---- its work offset is the next one unless another is chosen; one in use is said, and allowed ----
        assert!(said(&seen, "Work offset") && !said(&seen, "Work offset: G"), "{:?}", seen.said);
        *stage.app.walk_dovetail_offsets().1 = Some(54);
        let seen = stage.settle().unwrap();
        assert!(said(&seen, "Work offset: G54 is the work offset of") && said(&seen, "choose another"), "{:?}", seen.said);
        *stage.app.walk_dovetail_offsets().1 = Some(57);
        let seen = stage.settle().unwrap();
        assert!(!said(&seen, "Work offset: G"), "{:?}", seen.said);
        let docs = stage.app.walk_docs();
        let seen = click(&mut stage, &seen, "Add the removal setup");
        // ---- the setup is in the same job, in front, the window put away ----
        let job = stage.app.walk_job().unwrap();
        assert_eq!((stage.app.walk_docs(), job.setups.len(), job.active, job.setup_name.as_str()), (docs, 2, 1, "Dovetail removal"));
        assert_eq!((job.wcs, job.setups[0].wcs), (57, 54));
        assert!(job.placement.up == bicam::cam::Up::Bottom && job.clamps.len() == 2);
        assert_eq!(job.ops.iter().map(|o| o.name.as_str()).collect::<Vec<_>>(), ["Face off the dovetail", "Finish the bottom face"]);
        assert!(!said(&seen, "Taking the dovetail off"), "the window is still open");
        let seen = stage.settle().unwrap();
        // (the rows of the list are drawn, not said: the status line is)
        assert!(said(&seen, "Added the setup Dovetail removal: the part turned over in a vise, and 6 mm faced off its bottom") && said(&seen, ", on G57."), "{:?}", seen.said);
        assert!(stage.app.walk_text().contains("G57"), "{}", stage.app.walk_text());
        assert!(stage.app.walk_text().contains("( FACE OFF THE DOVETAIL )"), "{}", stage.app.walk_text());
        // ---- asked for again, it says the job has one ----
        let seen = click(&mut stage, &seen, "Machine");
        let seen = click(&mut stage, &seen, "Dovetail prep...");
        assert!(!seen.controls.iter().any(|c| c.name == "Add the removal setup"), "offered a second time");
    }

    /// Machine, Dovetail prep: the figures of a dovetail are checked against what makes one hold, said in the
    /// window, and, typed in, made into a job of their own that cuts it.
    #[test]
    fn a_dovetail_is_checked_and_its_prep_job_made() {
        use bicam::stock::{LibraryTool, ToolKind};
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let (mut stage, seen) = started(Layout::Cam, &root.join("samples").join("mill.nc"));
        let said = |seen: &Seen, what: &str| seen.said.iter().any(|s| s.contains(what));
        let docs = stage.app.walk_docs();
        let seen = click(&mut stage, &seen, "Machine");
        let seen = click(&mut stage, &seen, "Dovetail prep...");
        for what in ["Stock", "Dovetail", "Jaws", "Tools", "Figures to start from, and no maker's own"] {
            assert!(said(&seen, what), "no “{what}” in {:?}", seen.said);
        }
        // ---- a piece of stock typed in, not the job's own ----
        let seen = if seen.controls.iter().any(|c| c.name == "Sizes from this job") { click(&mut stage, &seen, "Sizes from this job") } else { seen };
        assert!(!said(&seen, "finished part"), "{:?}", seen.said);
        *stage.app.walk_dovetail() = bicam::cam::dovetail::Dovetail { length: 100.0, width: 50.0, height: 30.0, wide: 36.0, depth: 3.0, angle: 45.0, jaw_step: 4.0, jaw_known: true, ..Default::default() };
        // ---- no dovetail cutter in the library: said, and no job is made ----
        let seen = stage.settle().unwrap();
        assert!(said(&seen, "No dovetail cutter is chosen: add one to the tool library"), "{:?}", seen.said);
        assert!(!said(&seen, "Figures to start from"));
        click(&mut stage, &seen, "Make the prep job");
        assert_eq!(stage.app.walk_docs(), docs, "a job was made with no cutter");
        // ---- Add a cutter to the library begins one of the jaws' angle, and opens the library on it ----
        let had = stage.app.walk_library().len();
        click(&mut stage, &seen, "Add a cutter to the library...");
        let library = stage.app.walk_library();
        assert_eq!(library.len(), had + 1);
        let begun = library.last().unwrap();
        assert_eq!((begun.name.as_str(), begun.shape.kind, begun.shape.taper), ("Dovetail cutter 45° (put in its sizes)", ToolKind::Dovetail, 45.0));
        assert!(*stage.app.walk_library_open(), "the tool library is not open");
        // (put away again: it lies over the window)
        *stage.app.walk_library_open() = false;
        let seen = stage.settle().unwrap();
        assert_eq!(stage.app.walk_library_chosen().as_deref(), Some("Dovetail cutter 45° (put in its sizes)"));
        assert!(!seen.controls.iter().any(|c| c.name == "Add a cutter to the library..."), "offered again with a cutter of the angle there");
        assert!(said(&seen, "Dovetail cutter 45° (put in its sizes): 45 degrees"), "{:?}", seen.said);
        // (and no job is made with it until its own sizes are in: the cut is worked out from them)
        assert!(said(&seen, "is still at the sizes it was begun with, 20 mm across and cutting 6 mm high"), "{:?}", seen.said);
        click(&mut stage, &seen, "Make the prep job");
        assert_eq!(stage.app.walk_docs(), docs, "a job was made with a cutter of no known size");
        // (its sizes are put in beside it, or said to be right as they are: its name then no longer asks for them)
        let seen = stage.settle().unwrap();
        assert!(said(&seen, "Cutter's diameter, height"), "{:?}", seen.said);
        click(&mut stage, &seen, "They are right");
        let seen = stage.settle().unwrap();
        let named = stage.app.walk_library().last().unwrap().clone();
        assert_eq!((named.name.as_str(), named.shape.diameter, named.body.flute_len), ("Dovetail cutter 45°", 20.0, 6.0));
        assert!(!said(&seen, "is still at the sizes it was begun with") && said(&seen, "Cutter: Dovetail cutter 45°: 45 degrees"), "{:?}", seen.said);
        assert!(!seen.controls.iter().any(|c| c.name == "They are right"));
        // ---- a 60 degree cutter, for 45 degree jaws: said, and no job is made with it ----
        let with = |name: &str, taper: f64| {
            let mut library = LibraryTool::starter_set();
            let mut cutter = LibraryTool::new(name, 20.0, ToolKind::Dovetail);
            cutter.shape.taper = taper;
            cutter.body.flute_len = 6.0;
            library.push(cutter);
            library
        };
        stage.app.walk_set_library(with("20 mm dovetail cutter 60°", 30.0));
        let seen = stage.settle().unwrap();
        assert!(said(&seen, "cuts faces at 60 degrees and the jaws are 45 degrees"), "{:?}", seen.said);
        click(&mut stage, &seen, "Make the prep job");
        assert_eq!(stage.app.walk_docs(), docs, "a job was made with the wrong cutter");
        // ---- with a 45 degree cutter in the library: every check passed, each said ----
        stage.app.walk_set_library(with("20 mm dovetail cutter 45°", 45.0));
        let seen = stage.settle().unwrap();
        for what in ["1 mm of clearance under the dovetail", "72% of the stock's width", "20 mm dovetail cutter 45°: 45 degrees", "Neck 30 mm, 3 mm under each edge"] {
            assert!(said(&seen, what), "no “{what}” in {:?}", seen.said);
        }
        // ---- too deep for the jaw's step: said, and nothing made ----
        stage.app.walk_dovetail().depth = 4.5;
        let seen = stage.settle().unwrap();
        assert!(said(&seen, "Too deep: the dovetail is 4.5 mm deep and the jaw's step 4 mm"), "{:?}", seen.said);
        click(&mut stage, &seen, "Make the prep job");
        assert_eq!(stage.app.walk_docs(), docs);
        // ---- a slot for the vise's stop pin, asked for by its box: wider than nothing, and checked ----
        stage.app.walk_dovetail().depth = 3.0;
        let seen = stage.settle().unwrap();
        assert!(!said(&seen, "Pin slot:") && !said(&seen, "From the middle"));
        let seen = click(&mut stage, &seen, "Cut a slot for it");
        assert!(stage.app.walk_dovetail().pin && said(&seen, "From the middle"));
        // (6 mm wide to begin with: cut with the library's 6 mm end mill, the shoulders still with its 10 mm)
        // (of two end mills of a size, the first in the library is the one taken)
        let mut tools = stage.app.walk_library();
        tools.push(LibraryTool::new("New tool", 6.0, ToolKind::Flat));
        stage.app.walk_set_library(tools);
        let seen = stage.settle().unwrap();
        assert!(said(&seen, "Pin slot: A slot 6 mm wide and 3 mm deep across the dovetail") && said(&seen, "Pin slot end mill"), "{:?}", seen.said);
        stage.app.walk_dovetail().pin_wide = 2.0;
        let seen = stage.settle().unwrap();
        assert!(said(&seen, "No end mill in the tool library is as narrow as the slot for the stop pin, 2 mm"), "{:?}", seen.said);
        let _ = seen;
        stage.app.walk_dovetail().pin_wide = 8.0;
        stage.app.walk_dovetail().pin_depth = 2.0;
        // ---- put right, and made: a job in a tab of its own, held in a vise, with its three toolpaths, posted ----
        let seen = stage.settle().unwrap();
        assert!(said(&seen, "Pin slot: A slot 8 mm wide and 2 mm deep across the dovetail, at the middle of the stock"), "{:?}", seen.said);
        // (on the work offset chosen for it: G54 if none is)
        *stage.app.walk_dovetail_offsets().0 = Some(56);
        let seen = stage.settle().unwrap();
        click(&mut stage, &seen, "Make the prep job");
        let seen = stage.settle().unwrap();
        assert!(stage.app.walk_error().is_none());
        assert_eq!(stage.app.walk_docs(), docs + 1);
        assert!(stage.app.walk_said().0.contains("Made the dovetail prep job") && stage.app.walk_said().0.ends_with("on G56"), "{:?}", stage.app.walk_said());
        let job = stage.app.walk_job().expect("the prep job is in front");
        assert_eq!(job.wcs, 56);
        assert!(stage.app.walk_text().contains("G56") && !stage.app.walk_text().contains("G54"), "{}", stage.app.walk_text());
        assert_eq!((job.name.as_str(), job.ops.len(), job.clamps.len()), ("DOVETAIL PREP", 3, 2));
        assert_eq!(job.ops.iter().map(|o| (o.tool, o.diameter)).collect::<Vec<_>>(), [(1, 10.0), (2, 6.0), (3, 20.0)]);
        assert_eq!(job.ops[1].tool_name, "6 mm end mill", "of two end mills of a size, not the first in the library");
        assert_eq!(job.stock_box, Some(([-50.0, -25.0, -30.0], [50.0, 25.0, 0.0])));
        assert!(stage.app.walk_text().contains("( CUT THE DOVETAIL )") && stage.app.walk_text().contains("( CUT THE PIN SLOT )") && stage.app.walk_text().contains("Y-25."), "{}", stage.app.walk_text());
        assert!(!seen.controls.iter().any(|c| c.name == "Make the prep job"), "the window is put away once the job is made");
        assert!(stage.app.walk_layout() == Layout::Cam);
        // ---- opened again with the prep job in front, the window is about the job it was made for: the
        // removal is added to that one, and the prep job is given none ----
        let seen = click(&mut stage, &seen, "Machine");
        let seen = click(&mut stage, &seen, "Dovetail prep...");
        assert!(said(&seen, "Taking the dovetail off") && said(&seen, "added to the job mill (tab mill.nc).") && !said(&seen, "This tab holds a prep job"), "{:?}", seen.said);
        assert_eq!(stage.app.walk_job().unwrap().name, "DOVETAIL PREP");
    }

    /// A program that hands its part to the sub-spindle opens in the CAM layout with nothing found against it:
    /// the hand-over is in the list, and the work on the back of the part is not taken for work at the front.
    /// Before 2026-12-15 the Citizen sample opened with six collisions and two toolpaths said to be out of order.
    #[test]
    fn a_program_that_hands_the_part_over_opens_with_nothing_found() {
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        for name in ["citizen_m32_pin.nc", "swiss_two_channels.nc"] {
            let mut stage = Stage::new(Layout::Cam, &samples.join(name));
            for _ in 0..8 {
                stage.frame(Vec::new()).unwrap();
            }
            let seen = stage.settle().unwrap();
            let has = |what: &str| seen.controls.iter().any(|c| c.name == what);
            assert!(has("0 errors, 0 warnings"), "{name}: {:?}", names(&seen));
            assert!(!seen.controls.iter().any(|c| c.name.contains("COLLISION")), "{name}: {:?}", names(&seen));
            let job = stage.app.walk_job().unwrap_or_else(|| panic!("{name}: no job"));
            let turn = job.turn.as_ref().unwrap_or_else(|| panic!("{name}: not a lathe job"));
            use bicam::cam::turn::TurnKind::{MainSpindle, PartOff, SubPickup, SubReturn};
            let at = |kind| turn.ops.iter().position(|o| o.kind == kind).unwrap_or_else(|| panic!("{name}: no {:?} in the list", kind));
            assert!(at(SubPickup) + 1 == at(PartOff) && at(PartOff) + 1 == at(SubReturn) && at(MainSpindle) + 1 == turn.ops.len(), "{name}: {:?}", turn.ops.iter().map(|o| o.kind).collect::<Vec<_>>());
        }
    }

    /// Help > Check for updates opens a window that says which version this is, what a look found, and what is
    /// done about newer versions when BiCAM starts. A newer version is named in the status bar too; one put in
    /// place says it starts next time; and the first run of a newer version says so once. (A walk-through asks
    /// nothing of the internet: what was found is given to the window here.)
    #[test]
    fn check_for_updates_says_what_was_found_and_what_was_done() {
        use accesskit::Role;
        use bicam::update::{Found, Installed, Release, VERSION};
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let has = |seen: &Seen, name: &str| seen.controls.iter().any(|c| c.name == name);
        let says = |seen: &Seen, what: &str| seen.said.iter().any(|t| t == what);
        let picked = |seen: &Seen, name: &str| seen.controls.iter().find(|c| c.name == name && c.role == Role::RadioButton).map(|c| c.toggled == Some(true));
        for layout in [Layout::Machinist, Layout::Cam] {
            let mut stage = Stage::new(layout, &samples.join("mill.nc"));
            for _ in 0..8 {
                stage.frame(Vec::new()).unwrap();
            }
            let seen = stage.settle().unwrap();
            assert!(!seen.controls.iter().any(|c| c.name.starts_with("BiCAM ")), "nothing is said of updates to begin with: {:?}", names(&seen));
            // ---- from the Help menu: the window, with this copy's version, and installing by itself picked ----
            let seen = click(&mut stage, &seen, "Help");
            let seen = click(&mut stage, &seen, "Check for updates...");
            assert!(says(&seen, &format!("This is BiCAM {VERSION}.")), "{:?}", seen.said);
            assert!(seen.said.iter().any(|t| t.starts_with("Could not look: not asked, in a walk-through")), "{:?}", seen.said);
            assert_eq!(picked(&seen, "Look for a newer version and install it"), Some(true), "{:?}", names(&seen));
            assert_eq!((picked(&seen, "Look, and only tell me"), picked(&seen, "Do not look")), (Some(false), Some(false)));
            assert!(has(&seen, "Look again") && !has(&seen, "Open the download page"), "{:?}", names(&seen));
            let seen = click(&mut stage, &seen, "Do not look");
            assert_eq!((picked(&seen, "Look for a newer version and install it"), picked(&seen, "Do not look")), (Some(false), Some(true)));
            // ---- this is the newest ----
            let release = |tag: &str| Release { tag: tag.to_string(), version: bicam::update::version(tag).unwrap(), title: String::new(), notes: "- Threads are cut in fewer passes".to_string(), page: "https://github.com/dylanroth3/BiCAM/releases/tag/v9.9.9".to_string(), when: "2026-12-15".to_string(), assets: Vec::new() };
            stage.app.walk_update(Ok(Found::Latest(release(&format!("v{VERSION}")))), None, None);
            let seen = stage.settle().unwrap();
            assert!(says(&seen, "This is the newest version.") && !seen.controls.iter().any(|c| c.name.starts_with("BiCAM ")), "{:?}", seen.said);
            // ---- a newer one is out: said in the window with its notes, and in the status bar ----
            stage.app.walk_update(Ok(Found::Newer(release("v9.9.9"))), None, None);
            let seen = stage.settle().unwrap();
            assert!(says(&seen, "BiCAM 9.9.9 is out, published 2026-12-15.") && says(&seen, "- Threads are cut in fewer passes"), "{:?}", seen.said);
            assert!(has(&seen, "Open the download page") && has(&seen, "BiCAM 9.9.9 is out"), "{:?}", names(&seen));
            // (the tests are not run from an AppImage: this copy cannot replace itself, and says so)
            if cfg!(target_os = "linux") {
                assert!(!has(&seen, "Install it now") && seen.said.iter().any(|t| t.starts_with("This copy was not started from an AppImage")), "{:?}", seen.said);
            }
            // ---- it has been put in place: it starts next time, and where the one before is kept ----
            let done = Installed { file: "/apps/bicam.appimage".into(), previous: "/apps/bicam.appimage.previous".into(), version: "9.9.9".to_string() };
            stage.app.walk_update(Ok(Found::Newer(release("v9.9.9"))), Some(Ok(done)), None);
            let seen = stage.settle().unwrap();
            assert!(says(&seen, "It has been fetched and put in place of this one. It starts the next time BiCAM is opened.") && says(&seen, "The version before is kept as /apps/bicam.appimage.previous"), "{:?}", seen.said);
            assert!(has(&seen, "BiCAM 9.9.9 is ready: it starts next time") && !has(&seen, "BiCAM 9.9.9 is out") && !has(&seen, "Install it now"), "{:?}", names(&seen));
            // ---- it could not be: the reason, and the newer one is still named ----
            stage.app.walk_update(Ok(Found::Newer(release("v9.9.9"))), Some(Err("BiCAM cannot write beside itself, in /apps (permission denied)".to_string())), None);
            let seen = stage.settle().unwrap();
            assert!(says(&seen, "It could not be put in place: BiCAM cannot write beside itself, in /apps (permission denied).") && has(&seen, "BiCAM 9.9.9 is out"), "{:?}", seen.said);
            // ---- the first run of a newer version says so, once ----
            stage.app.walk_update(Ok(Found::Latest(release(&format!("v{VERSION}")))), None, Some("0.0.9"));
            let seen = stage.settle().unwrap();
            assert!(says(&seen, &format!("This is BiCAM {VERSION}. The last time it ran, it was 0.0.9.")) && has(&seen, "What changed") && has(&seen, "OK"), "{:?}", seen.said);
            assert!(seen.said.iter().any(|t| t.starts_with("The programs it posts may not be the same")), "{:?}", seen.said);
            let seen = click(&mut stage, &seen, "OK");
            assert!(!has(&seen, "What changed") && !seen.said.iter().any(|t| t.contains("The last time it ran")), "{:?}", seen.said);
        }
    }

    /// The box at the head of a recreated job's list is short: one line, and its two buttons. How the program was
    /// read is behind Notes, which opens and shuts; what there is to set is in view without it.
    #[test]
    fn a_recreated_job_s_notes_are_folded_away() {
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let has = |seen: &Seen, name: &str| seen.controls.iter().any(|c| c.name == name);
        // (the notes are written as a list, each begun with a dash)
        let notes = |seen: &Seen| -> Vec<String> { seen.said.iter().filter(|t| t.starts_with("- ")).cloned().collect() };
        let says = |seen: &Seen, what: &str| seen.said.iter().any(|t| t == what);
        // ---- a lathe job with nothing to act on: seven notes, none of them in view ----
        let mut stage = Stage::new(Layout::Cam, &samples.join("citizen_m32_pin.nc"));
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        assert!(has(&seen, "Notes (7)") && has(&seen, "Post from the job") && has(&seen, "Forget this job"), "{:?}", names(&seen));
        assert!(says(&seen, "RECREATED FROM THE PROGRAM") && says(&seen, "14 toolpaths and the part's profile were made from this program. The program itself is unchanged."), "{:?}", seen.said);
        assert!(notes(&seen).is_empty(), "the notes are shut to begin with: {:?}", notes(&seen));
        let seen = click(&mut stage, &seen, "Notes (7)");
        assert!(has(&seen, "Hide notes") && !has(&seen, "Notes (7)"), "{:?}", names(&seen));
        let open = notes(&seen);
        assert_eq!(open.len(), 7, "{open:?}");
        // (the tree gives them in no set order)
        assert!(open.iter().any(|n| n.starts_with("- The program is worded for a Citizen")) && open.iter().any(|n| n.starts_with("- The program hands the part over to the sub-spindle")), "{open:?}");
        let seen = click(&mut stage, &seen, "Hide notes");
        assert!(has(&seen, "Notes (7)") && notes(&seen).is_empty(), "{:?}", notes(&seen));
        // ---- a sheet job whose thickness is for the user to set: that is in view, the rest is not ----
        let mut stage = Stage::new(Layout::Cam, &samples.join("laser_sheet.nc"));
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        let open = notes(&seen);
        assert!(open.len() == 1 && open[0].starts_with("- How thick the stock is cannot be told"), "{open:?}");
        assert!(has(&seen, "Notes (2)") && seen.said.iter().any(|t| t.ends_with(" and the model were made from this program. The program itself is unchanged.")), "{:?}", seen.said);
        let seen = click(&mut stage, &seen, "Notes (2)");
        assert_eq!(notes(&seen).len(), 3, "{:?}", notes(&seen));
    }

    /// The simulation bar under the Machinist viewer plays and holds the program by one button, its Follow Tool
    /// is a tick box, and the status bar says what the checker found in words and opens the list on a click.
    #[test]
    fn the_simulation_bar_plays_and_the_status_bar_says_what_was_found() {
        use accesskit::Role;
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let has = |seen: &Seen, name: &str| seen.controls.iter().any(|c| c.name == name);
        let ticked = |seen: &Seen, name: &str| seen.controls.iter().find(|c| c.name == name && c.role == Role::CheckBox).map(|c| c.toggled == Some(true));
        // ---- a program with nothing wrong in it ----
        let mut stage = Stage::new(Layout::Machinist, &samples.join("mill.nc"));
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        for name in ["Play", "Reset", "Speed:", "0 errors, 0 warnings"] {
            assert!(has(&seen, name), "no “{}”: {:?}", name, names(&seen));
        }
        assert!(!has(&seen, "Pause") && !has(&seen, "Follow"), "{:?}", names(&seen));
        assert_eq!(ticked(&seen, "Follow Tool"), Some(true), "Follow Tool is a tick box, and on to begin with: {:?}", names(&seen));
        let seen = click(&mut stage, &seen, "Follow Tool");
        assert_eq!(ticked(&seen, "Follow Tool"), Some(false), "a click takes the tick off");
        let seen = click(&mut stage, &seen, "Follow Tool");
        assert_eq!(ticked(&seen, "Follow Tool"), Some(true), "and another puts it back");
        // the one button plays, and then holds
        let seen = click(&mut stage, &seen, "Play");
        assert!(has(&seen, "Pause") && !has(&seen, "Play"), "playing, the button holds: {:?}", names(&seen));
        let seen = click(&mut stage, &seen, "Pause");
        assert!(has(&seen, "Play") && !has(&seen, "Pause"), "held, the button plays: {:?}", names(&seen));
        click(&mut stage, &seen, "Reset");
        // ---- a program with faults in it: the count is in words, and a click on it opens the list ----
        let mut stage = Stage::new(Layout::Machinist, &samples.join("checks_example.nc"));
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        let found = seen.controls.iter().find(|c| c.name.contains(" errors, ") && c.name.contains(" warnings")).map(|c| c.name.clone()).unwrap_or_else(|| panic!("the status bar does not say what was found: {:?}", names(&seen)));
        assert!(found.split(' ').next().and_then(|n| n.parse::<usize>().ok()).is_some_and(|n| n >= 6), "{}", found);
        assert!(!has(&seen, "10 warnings"), "the list of problems is shut to begin with: {:?}", names(&seen));
        // (what is found here by the count's words is the dot that follows it: the count itself is just to its left)
        let count = seen.controls.iter().find(|c| c.name == found).map(|c| c.rect.left_center() - egui::vec2(24.0, 0.0)).unwrap();
        let seen = press(&mut stage, count);
        assert!(has(&seen, "10 warnings") && has(&seen, "5 notes"), "a click on the count opens the list of problems: {:?}", names(&seen));
    }

    /// The Machinist layout's toolbar names its buttons as fully as the window has room for, the wording going
    /// in a set order as the window narrows, and what stands at its right-hand end stays on the buttons' row.
    #[test]
    fn the_toolbar_says_as_much_as_the_window_has_room_for() {
        let file = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples").join("checks_example.nc");
        let mut stage = Stage::new(Layout::Machinist, &file);
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        let has = |seen: &Seen, name: &str| seen.controls.iter().any(|c| c.name == name);
        let row = |seen: &Seen, name: &str| seen.controls.iter().find(|c| c.name == name).map(|c| c.rect.center().y).unwrap_or_else(|| panic!("no “{}” on the toolbar: {:?}", name, names(seen)));
        // ---- in a wide window everything is named in full ----
        for name in ["New", "Open", "Save", "Find & Replace", "Go to Line", "Syntax Check", "Comment", "Renumber", "Transform", "Send to Machine", "Receive", "OFFLINE", "Controller:", "Auto"] {
            assert!(has(&seen, name), "no “{}” on the toolbar: {:?}", name, names(&seen));
        }
        // the two buttons it had for finding and replacing are one
        assert!(!has(&seen, "Replace") && !has(&seen, "Find"), "{:?}", names(&seen));
        // the checker's verdict is on a badge of its own
        let verdict = seen.controls.iter().find(|c| c.name.ends_with(" errors")).map(|c| c.name.clone()).unwrap_or_else(|| panic!("no verdict on the toolbar: {:?}", names(&seen)));
        // ---- as the window narrows the wording goes in its order ----
        let mut before = 0;
        for width in (560..=1500).rev().step_by(20) {
            stage.width = width as f32;
            let seen = stage.settle().unwrap();
            let level = if has(&seen, "Controller:") {
                0
            } else if has(&seen, "Send to Machine") {
                1
            } else if has(&seen, "Find & Replace") {
                2
            } else {
                3
            };
            assert!(level >= before, "at {} wide the toolbar says more than it did in a wider window", width);
            // (what goes first is back last: a longer name is never there without the ones that outlast it)
            assert!(level > 1 || has(&seen, "Find & Replace"), "at {} wide: {:?}", width, names(&seen));
            assert!(level < 2 || has(&seen, "Send"), "at {} wide: {:?}", width, names(&seen));
            assert!(level < 3 || has(&seen, "Find"), "at {} wide: {:?}", width, names(&seen));
            // while the names are the long ones there is room for the right-hand end beside the buttons
            if level < 3 {
                assert!((row(&seen, "Auto") - row(&seen, "New")).abs() < 8.0, "at {} wide what stands at the right has left the buttons' row", width);
            }
            before = level;
        }
        assert_eq!(before, 3, "a narrow window has the short names");
        // ---- the badge steps through what the checker found ----
        stage.width = SIZE.x;
        let seen = stage.settle().unwrap();
        let place = |seen: &Seen| seen.controls.iter().find(|c| c.name.starts_with("Ln ")).map(|c| c.name.clone()).unwrap_or_else(|| panic!("no line and column on the status bar: {:?}", names(seen)));
        let first = place(&seen);
        let seen = click(&mut stage, &seen, &verdict);
        assert_ne!(place(&seen), first, "a click on the verdict goes to the next problem");
    }

    /// The editor, in the Machinist layout, says which units the program is in and converts it; and a right
    /// click in it brings up a menu to cut, copy and paste.
    #[test]
    fn the_editor_tells_units_and_a_right_click_cuts_copies_and_pastes() {
        let has = |seen: &Seen, name: &str| seen.controls.iter().any(|c| c.name == name);
        let names = |seen: &Seen| seen.controls.iter().filter(|c| !c.name.is_empty()).map(|c| c.name.chars().take(40).collect::<String>()).collect::<Vec<_>>();
        // ---- a program in inches that does not say so ----
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("target").join("walk");
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("inch_plate.nc");
        std::fs::write(&file, "%\nO2001 (INCH PLATE)\n(T1 | 1/2 FLAT ENDMILL | H1 | TOOL DIA. - .5)\nG90 G54 G17\nT1 M6\nS3000 M3\nG0 X0.5000 Y0.5000\nG43 H1 Z1.0000\nG1 Z-0.1250 F8.\nG1 X2.5000 F20.\nG1 Y1.7500\nG1 X0.5000\nG1 Y0.5000\nG0 Z1.0000\nM5\nM30\n%\n").unwrap();
        let mut stage = Stage::new(Layout::Machinist, &file);
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        // the status bar says what it looks like, and a click on that offers what can be done about it
        let units = |seen: &Seen| seen.controls.iter().find(|c| c.name.starts_with("Units")).map(|c| (c.name.clone(), c.rect.center())).unwrap_or_else(|| panic!("no units on the status bar: {:?}", names(seen)));
        assert_eq!(units(&seen).0, "Units not stated: looks like inches");
        assert!(stage.app.walk_units().starts_with("The program has no G20 or G21. It looks like inches"), "{}", stage.app.walk_units());
        let seen = press(&mut stage, units(&seen).1);
        for name in ["Convert to millimetres", "Write G20 at the top (it is in inches)", "Write G21 at the top (it is in millimetres)"] {
            assert!(has(&seen, name), "no “{name}” offered: {:?}", names(&seen));
        }
        assert!(!has(&seen, "Convert to inches"));
        // said outright in the program, and nothing else changed
        let seen = click(&mut stage, &seen, "Write G20 at the top (it is in inches)");
        assert!(stage.app.walk_text().contains("TOOL DIA. - .5)\nG20\nG90 G54 G17"), "{}", stage.app.walk_text());
        assert!(stage.app.walk_text().contains("G0 X0.5000 Y0.5000"));
        assert_eq!(units(&seen).0, "Units: inches");
        assert!(!has(&seen, "Convert to millimetres"), "what was offered is put away once one is chosen");
        // and converted: lengths, feeds, the units code and the tool list's size
        let seen = press(&mut stage, units(&seen).1);
        assert!(has(&seen, "Convert to millimetres") && !has(&seen, "Convert to inches") && !has(&seen, "Write G20 at the top (it is in inches)"), "{:?}", names(&seen));
        let seen = click(&mut stage, &seen, "Convert to millimetres");
        let text = stage.app.walk_text().to_string();
        for part in ["\nG21\n", "G0 X12.7 Y12.7", "G1 Z-3.175 F203.2", "G1 X63.5 F508.", "TOOL DIA. - 12.7)", "S3000 M3", "G43 H1 Z25.4"] {
            assert!(text.contains(part), "no {part:?} in\n{text}");
        }
        assert_eq!(units(&seen).0, "Units: millimetres");

        // ---- the right click: some lines selected, and the menu brought up on them ----
        let editor = seen.controls.iter().filter(|c| matches!(c.role, accesskit::Role::TextInput | accesskit::Role::MultilineTextInput) && c.rect.width() > 400.0).max_by(|a, b| a.rect.height().total_cmp(&b.rect.height())).unwrap_or_else(|| panic!("no editor: {:?}", names(&seen))).rect;
        let at = editor.left_top() + egui::vec2(120.0, 28.0);
        press(&mut stage, at);
        let shift = egui::Modifiers { shift: true, ..Default::default() };
        for _ in 0..2 {
            stage.frame(vec![egui::Event::Key { key: egui::Key::ArrowDown, physical_key: None, pressed: true, repeat: false, modifiers: shift }]).unwrap();
            stage.frame(vec![egui::Event::Key { key: egui::Key::ArrowDown, physical_key: None, pressed: false, repeat: false, modifiers: shift }]).unwrap();
        }
        stage.settle().unwrap();
        let sel = stage.app.walk_selection();
        assert!(sel.1 > sel.0 + 10, "{sel:?}");
        let before = stage.app.walk_text().to_string();
        let piece: String = before.chars().skip(sel.0).take(sel.1 - sel.0).collect();
        let right = |stage: &mut Stage, at: egui::Pos2| -> Seen {
            let none = egui::Modifiers::default();
            stage.frame(vec![egui::Event::PointerMoved(at)]).unwrap();
            stage.frame(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Secondary, pressed: true, modifiers: none }]).unwrap();
            stage.frame(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Secondary, pressed: false, modifiers: none }]).unwrap();
            stage.settle().unwrap()
        };
        // (a line further down: inside what is selected)
        let inside = at + egui::vec2(0.0, 17.0);
        let seen = right(&mut stage, inside);
        assert_eq!(stage.app.walk_selection(), sel, "a right click on the selection leaves it selected");
        for name in ["Cut", "Copy", "Paste", "Select all"] {
            assert!(seen.controls.iter().any(|c| c.name == name && c.enabled), "no “{name}” on the menu: {:?}", names(&seen));
        }
        // copied: on the clipboard, and the program and the selection as they were
        let seen = click(&mut stage, &seen, "Copy");
        assert_eq!(stage.copied, piece);
        assert_eq!(stage.app.walk_text(), before);
        assert_eq!(stage.app.walk_selection(), sel);
        assert!(!has(&seen, "Select all"), "the menu is put away once something is chosen");
        // cut: on the clipboard, and gone from the program
        let seen = right(&mut stage, inside);
        stage.copied.clear();
        click(&mut stage, &seen, "Cut");
        assert_eq!(stage.copied, piece);
        let cut: String = before.chars().take(sel.0).chain(before.chars().skip(sel.1)).collect();
        assert_eq!(stage.app.walk_text(), cut);
        assert_eq!(stage.app.walk_selection(), (sel.0, sel.0));
        // a right click somewhere else, with nothing selected: the cursor goes there, and there is nothing to cut or copy
        let below = at + egui::vec2(0.0, 5.0 * 17.0);
        let seen = right(&mut stage, below);
        let here = stage.app.walk_selection();
        assert!(here.0 == here.1 && here.0 > sel.0, "{here:?} after {sel:?}");
        assert!(seen.controls.iter().any(|c| c.name == "Cut" && !c.enabled) && seen.controls.iter().any(|c| c.name == "Copy" && !c.enabled), "{:?}", names(&seen));
        // pasted: the window system is asked for what is on the clipboard, and it goes in where the cursor is
        let asked = stage.pastes;
        click(&mut stage, &seen, "Paste");
        assert_eq!(stage.pastes, asked + 1);
        stage.frame(vec![egui::Event::Paste(piece.clone())]).unwrap();
        stage.settle().unwrap();
        let pasted: String = cut.chars().take(here.0).chain(piece.chars()).chain(cut.chars().skip(here.0)).collect();
        assert_eq!(stage.app.walk_text(), pasted);
        // everything selected, and a right click on it leaves it all selected
        let seen = right(&mut stage, below);
        click(&mut stage, &seen, "Select all");
        let all = (0, pasted.chars().count());
        assert_eq!(stage.app.walk_selection(), all);
        right(&mut stage, inside);
        assert_eq!(stage.app.walk_selection(), all);
    }

    /// Press the pointer's other button at a place on screen: what brings a menu up.
    fn right_click(stage: &mut Stage, at: egui::Pos2) -> Seen {
        let none = egui::Modifiers::default();
        stage.frame(vec![egui::Event::PointerMoved(at)]).unwrap();
        stage.frame(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Secondary, pressed: true, modifiers: none }]).unwrap();
        stage.frame(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Secondary, pressed: false, modifiers: none }]).unwrap();
        stage.settle().unwrap()
    }

    fn names(seen: &Seen) -> Vec<String> {
        seen.controls.iter().filter(|c| !c.name.is_empty()).map(|c| c.name.chars().take(40).collect::<String>()).collect()
    }

    /// A face taken out of a 3D model in the CAM layout is a change to save, and so is putting the model back
    /// with Undo model change; and the Undo at the top, which does not undo the model, keeps a setup that looks
    /// at the model from below on its outlines through either, found again among those traced from the model as
    /// it is: the undo history is brought onto each change to the model. Before 2026-12-19 neither change was
    /// counted, and undoing put a toolpath on the outline its old number named on the model as changed.
    #[test]
    fn a_change_to_the_model_is_one_to_save_and_undoing_keeps_the_outlines_picked() {
        use bicam::cam::fixture::Solid;
        use bicam::cam::{Op, OpKind};
        let dir = scratch("model change");
        // two blocks 20 x 20 x 10, 40 mm apart along X, as an STL file
        let block = |lo: [f32; 3], hi: [f32; 3]| -> Vec<[[f32; 3]; 3]> {
            let p = |i: usize| [if i & 1 == 0 { lo[0] } else { hi[0] }, if i & 2 == 0 { lo[1] } else { hi[1] }, if i & 4 == 0 { lo[2] } else { hi[2] }];
            [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]].iter().flat_map(|q| [[p(q[0]), p(q[1]), p(q[2])], [p(q[0]), p(q[2]), p(q[3])]]).collect()
        };
        let mut tris = block([0.0, 0.0, 0.0], [20.0, 20.0, 10.0]);
        tris.extend(block([40.0, 0.0, 0.0], [60.0, 20.0, 10.0]));
        let file = dir.join("two blocks.stl");
        std::fs::write(&file, Solid::new(bicam::cam::mesh::Mesh { tris, face: Vec::new() }, "two blocks.stl").unwrap().stl()).unwrap();
        let (mut stage, _) = started(Layout::Cam, &file);
        // a second setup, bottom up, with a Contour round each block as seen from below, picked by hand
        stage.app.walk_change_job(|j| {
            j.add_setup();
            j.ops = (0..2).map(|c| Op { chains: vec![c], ..Op::new(OpKind::Contour) }).collect();
        });
        stage.settle().unwrap();
        // where on the model the outline a toolpath has is, as the setup in hand places it, but for its zero
        let on = |stage: &Stage, op: usize| -> Option<[i64; 2]> {
            let j = stage.app.walk_job()?;
            let &[c] = j.ops.get(op)?.chains.as_slice() else { return None };
            let (lo, hi) = j.geometry.chains.get(c)?.bounds()?;
            let (_, t) = j.placed_full?;
            Some([((lo[0] + hi[0]) / 2.0 - t[0]).round() as i64, ((lo[1] + hi[1]) / 2.0 - t[1]).round() as i64])
        };
        let was = [on(&stage, 0), on(&stage, 1)];
        assert!(was[0].is_some() && was[1].is_some() && was[0] != was[1], "{was:?}");
        let saved = dir.join("two blocks.bicam");
        assert!(stage.app.walk_save_job_to(&saved));
        stage.settle().unwrap();
        assert!(!stage.app.walk_tab().0.ends_with(" *"), "{:?}", stage.app.walk_tab());
        // (a step to undo to: the second toolpath renamed)
        stage.app.walk_change_job(|j| j.ops[1].name = "Second".into());
        stage.settle().unwrap();
        assert!(stage.app.walk_save_job_to(&saved));
        stage.settle().unwrap();
        // ---- the first block taken out a face at a time (it is the first twelve triangles) until a toolpath has lost
        // its outline, within the five changes Undo model change keeps: each a change to save ----
        let mut said = Vec::new();
        while stage.app.walk_job().unwrap().ops.iter().all(|o| !o.chains.is_empty()) {
            assert!(said.len() < 5, "{said:?}");
            said.push(stage.app.walk_change_face(0, 2).unwrap());
            stage.settle().unwrap();
            assert!(stage.app.walk_tab().0.ends_with(" *"), "{:?}", stage.app.walk_tab());
        }
        // one toolpath lost its block, and was named; the other is round its own
        let job = stage.app.walk_job().unwrap().clone();
        let gone: Vec<usize> = (0..2).filter(|k| job.ops[*k].chains.is_empty()).collect();
        assert_eq!(gone.len(), 1, "{:?}", job.ops.iter().map(|o| &o.chains).collect::<Vec<_>>());
        let (gone, kept) = (gone[0], 1 - gone[0]);
        assert_eq!(said.iter().filter(|s| s.contains(&format!("Choose the outlines of {} in Setup 2 again", job.ops[gone].name))).count(), 1, "{said:?}");
        assert_eq!(on(&stage, kept), was[kept]);
        // ---- undone at the top: the name, not the model; the toolpath kept is still round its block ----
        assert!(stage.app.walk_undo(false));
        stage.settle().unwrap();
        let job = stage.app.walk_job().unwrap().clone();
        assert_ne!(job.ops[1].name, "Second");
        assert!(job.ops[gone].chains.is_empty(), "{:?}", job.ops[gone].chains);
        // (and named again: it has no outline in the step gone back to either)
        let undone = stage.app.walk_said().0;
        assert!(undone.starts_with(&format!("Undone. Choose the outlines of {} in Setup 2 again", job.ops[gone].name)), "{undone}");
        assert_eq!(on(&stage, kept), was[kept]);
        assert!(stage.app.walk_undo(true));
        stage.settle().unwrap();
        assert_eq!(stage.app.walk_job().unwrap().ops[1].name, "Second");
        // ---- the model put back a step at a time: each a change to save, and both are round their blocks again ----
        assert!(stage.app.walk_save_job_to(&saved));
        stage.settle().unwrap();
        for _ in 0..said.len() {
            let said = stage.app.walk_put_model_back();
            assert_eq!(said.as_deref(), Some("Put the model back"));
            stage.settle().unwrap();
            assert!(stage.app.walk_tab().0.ends_with(" *"), "{:?}", stage.app.walk_tab());
        }
        assert!(stage.app.walk_put_model_back().is_none());
        assert_eq!([on(&stage, 0), on(&stage, 1)], was);
        // and so they are with the name undone
        assert!(stage.app.walk_undo(false));
        stage.settle().unwrap();
        assert_ne!(stage.app.walk_job().unwrap().ops[1].name, "Second");
        assert_eq!([on(&stage, 0), on(&stage, 1)], was);
    }

    /// A folder of a test's own under the build's, empty.
    fn scratch(name: &str) -> PathBuf {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("target").join("walk").join(name);
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// The program of a stage, started and given time to read what it was opened with.
    fn started(layout: Layout, file: &Path) -> (Stage, Seen) {
        let mut stage = Stage::new(layout, file);
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        (stage, seen)
    }

    /// The Draw window, on a setup with another side of the 3D model up, says why there is nothing to draw with
    /// there and offers no tools: the setup's outlines are traced from the model as it lies, not drawn, and are
    /// numbered their own way. With the top up it has its tools. Before 2026-12-19 it had them on both, and on a
    /// setup turned over changed the drawing's outlines by the numbers of the traced ones.
    #[test]
    fn the_draw_window_is_off_on_a_setup_with_another_side_of_the_model_up() {
        let cube = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples").join("cube.step");
        // (its tools by names no other control has)
        let tools = |seen: &Seen| seen.controls.iter().filter(|c| matches!(c.name.as_str(), "Join lines" | "Nest")).count();
        // ---- top up: the window's tools ----
        let (mut stage, seen) = started(Layout::Cam, &cube);
        assert_eq!(stage.app.walk_job().map(|j| j.placement.up), Some(bicam::cam::Up::Top));
        let seen = click(&mut stage, &seen, "Draw");
        assert_eq!(tools(&seen), 2, "top up: {:?}", names(&seen));
        // ---- turned over, in a setup added for the other side: none, and a note saying why ----
        let (mut stage, seen) = started(Layout::Cam, &cube);
        let seen = find_and_click(&mut stage, seen, "Add setup");
        assert_eq!(stage.app.walk_job().map(|j| j.placement.up), Some(bicam::cam::Up::Bottom));
        let seen = click(&mut stage, &seen, "Draw");
        assert_eq!(tools(&seen), 0, "turned over: {:?}", names(&seen));
        assert!(seen.said.iter().any(|s| s.contains("traced from the model as it lies")), "{:?}", seen.said);
    }

    /// With the Draw window open and its Mouse on Places shapes, two clicks in the view draw a rectangle in a setup
    /// with the top up, and nothing in one with another side of the 3D model up, where the window has no tools.
    /// Before 2026-12-19 it drew there too, a shape the setup did not show. (What such a click does instead, pick
    /// an outline as with the window shut, is not looked at here)
    #[test]
    fn clicks_in_the_view_draw_nothing_on_a_setup_with_another_side_of_the_model_up() {
        let cube = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples").join("cube.step");
        let (mut stage, seen) = started(Layout::Cam, &cube);
        let seen = click(&mut stage, &seen, "Draw");
        click(&mut stage, &seen, "Places shapes");
        // (two corners of a rectangle, clear of the window)
        let corners = |stage: &mut Stage| {
            let view = stage.app.walk_view_rect().expect("the view");
            let window = stage.ctx.memory(|m| m.area_rect(egui::Id::new("Draw"))).expect("the Draw window").expand(90.0);
            let middle = [0.25f32, 0.5, 0.75].into_iter().flat_map(|x| [0.35f32, 0.65].map(|y| view.lerp_inside(egui::vec2(x, y)))).find(|p| !window.contains(*p)).expect("a place clear of the window");
            for by in [egui::vec2(-60.0, 40.0), egui::vec2(60.0, -40.0)] {
                press(stage, middle + by);
            }
        };
        let drawn = |stage: &Stage| stage.app.walk_job().unwrap().drawing_len();
        assert_eq!(drawn(&stage), 1);
        corners(&mut stage);
        assert_eq!(drawn(&stage), 2, "top up, two clicks draw a rectangle");
        // the same two clicks in a setup for the other side, the window left as it was
        stage.app.walk_change_job(|j| j.add_setup());
        stage.settle().unwrap();
        assert_eq!(stage.app.walk_job().map(|j| j.placement.up), Some(bicam::cam::Up::Bottom));
        corners(&mut stage);
        assert_eq!(drawn(&stage), 2, "turned over, they draw nothing");
    }

    /// With the solid shown, a job with no toolpaths yet shows the stock it is cut from, whole: nothing has been
    /// taken off it. So it does in a setup with another side of the model up and turned about Z, where this was
    /// met. Before 2026-12-20 the solid was drawn only where the program had a move to cut it with: showing it on
    /// such a job took the model away and put nothing in its place.
    #[test]
    fn the_solid_of_a_job_with_no_toolpaths_is_its_stock_whole() {
        let cube = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples").join("cube.step");
        let (mut stage, _) = started(Layout::Cam, &cube);
        assert_eq!(stage.app.walk_job().map(|j| j.ops.len()), Some(0));
        assert_eq!(stage.app.walk_solid(), None, "no solid before it is shown");
        let whole = |stage: &mut Stage| {
            for _ in 0..6 {
                stage.frame(Vec::new()).unwrap();
            }
            stage.app.walk_solid()
        };
        stage.app.walk_show_solid();
        let solid = whole(&mut stage);
        assert!(solid.is_some_and(|s| s.0 == 0 && s.1 == 0 && s.2.abs() < 1e-9), "top up: {solid:?}");
        // (a setup added, which comes bottom up, and turned 30 degrees)
        stage.app.walk_change_job(|j| {
            j.add_setup();
            j.placement.turn = 30.0;
            j.place();
        });
        stage.settle().unwrap();
        assert_eq!(stage.app.walk_job().map(|j| (j.placement.up, j.ops.len())), Some((bicam::cam::Up::Bottom, 0)));
        let solid = whole(&mut stage);
        assert!(solid.is_some_and(|s| s.0 == 0 && s.1 == 0 && s.2.abs() < 1e-9), "bottom up and turned: {solid:?}");
        assert_eq!(stage.app.walk_view_up().map(|u| u[2] > 0.0), Some(true));
    }

    /// Templates > Find features adds no toolpaths in a setup with another side of the 3D model up: with its window
    /// left open from a setup with the top up, Add toolpaths is off there and a line says why, and back with the
    /// top up it adds them, on the drawing's outlines. Before 2026-12-19 it added them on the turned-over setup,
    /// by the drawing's numbers, which that setup's outlines do not have.
    #[test]
    fn find_features_adds_no_toolpaths_on_a_setup_with_another_side_of_the_model_up() {
        let cube = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples").join("cube.step");
        let (mut stage, seen) = started(Layout::Cam, &cube);
        let seen = click(&mut stage, &seen, "Templates");
        let seen = click(&mut stage, &seen, "Find features...");
        let add = |seen: &Seen| seen.controls.iter().find(|c| c.name == "Add toolpaths").map(|c| c.enabled);
        let why = |seen: &Seen| seen.said.iter().any(|s| s.contains("This setup has another side of the 3D model up"));
        assert!(add(&seen) == Some(true) && !why(&seen), "top up: {:?} {:?}", add(&seen), names(&seen));
        // the window left open, and a setup added for the other side
        stage.app.walk_change_job(|j| j.add_setup());
        let seen = stage.settle().unwrap();
        assert_eq!(stage.app.walk_job().map(|j| j.placement.up), Some(bicam::cam::Up::Bottom));
        assert!(add(&seen) == Some(false) && why(&seen), "turned over: {:?} {:?}", add(&seen), seen.said);
        click(&mut stage, &seen, "Add toolpaths");
        assert_eq!(stage.app.walk_job().map(|j| j.ops.len()), Some(0));
        // back with the top up
        stage.app.walk_change_job(|j| j.activate(0));
        let seen = stage.settle().unwrap();
        assert!(add(&seen) == Some(true) && !why(&seen), "top up again: {:?}", add(&seen));
        click(&mut stage, &seen, "Add toolpaths");
        let j = stage.app.walk_job().unwrap();
        assert!(!j.ops.is_empty() && j.ops.iter().all(|o| o.chains.iter().all(|c| *c < j.drawing_len())), "{:?}", j.ops.iter().map(|o| o.chains.clone()).collect::<Vec<_>>());
    }

    /// The Draw window lists the drawing's own outlines, and not a setup's own lines after them, which its tools
    /// cannot change. Before 2026-12-19 it listed both.
    #[test]
    fn the_draw_window_lists_the_drawings_outlines_only() {
        let cube = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples").join("cube.step");
        let (mut stage, _) = started(Layout::Cam, &cube);
        stage.app.walk_change_job(|j| {
            j.lines = vec![bicam::cam::Chain { pts: vec![[0.0, -10.0], [20.0, -10.0]], closed: false }];
            j.place();
        });
        let seen = stage.settle().unwrap();
        assert_eq!(stage.app.walk_job().map(|j| (j.geometry.chains.len(), j.drawing_len())), Some((2, 1)));
        let seen = click(&mut stage, &seen, "Draw");
        assert!(seen.said.iter().any(|s| s == "Outlines (1)"), "{:?}", seen.said);
    }

    /// The steps of TESTING.md on `samples/two_offsets.nc`, a program for two parts, made again as a job with a
    /// setup for each: the top of the second part, taken out in its own setup, goes from that part and leaves the
    /// first as it was, and Undo model change puts it back; and in a setup added for that part's other side, a
    /// Contour given its outline stays on it when Whole model has the setup work on both parts. Before 2026-12-19
    /// a face of the first part was taken out, and the Contour was on the first part's outline.
    #[test]
    fn each_part_of_a_program_on_two_offsets_is_changed_and_picked_on_its_own() {
        use bicam::cam::{Op, OpKind};
        let (mut stage, _) = started(Layout::Cam, &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples").join("two_offsets.nc"));
        stage.app.walk_change_job(|j| j.activate(1));
        stage.settle().unwrap();
        let only = stage.app.walk_job().unwrap().placement.only.expect("the second setup has its own part, of several");
        // how many triangles of the model are the second part's, and how many are not
        let parts = |stage: &Stage| {
            let j = stage.app.walk_job().unwrap();
            let tris = &j.source.as_ref().unwrap().model.as_ref().unwrap().tris;
            let second = tris.iter().filter(|t| (only.0[0]..=only.1[0]).contains(&(t.iter().map(|p| p[0] as f64).sum::<f64>() / 3.0))).count();
            (second, tris.len() - second)
        };
        let was = parts(&stage);
        assert!(was.0 > 0 && was.1 > 0, "{was:?}");
        // ---- the top of the part shown, taken out ----
        let top = {
            let m = stage.app.walk_job().unwrap().geometry.model.as_ref().unwrap();
            let high = m.bounds().unwrap().1[2];
            (0..m.tris.len()).find(|k| m.tris[*k].iter().all(|p| (p[2] as f64 - high).abs() < 1e-3)).expect("a level top")
        };
        stage.app.walk_change_face(top, 2).unwrap();
        stage.settle().unwrap();
        let now = parts(&stage);
        assert!(now.0 < was.0 && now.1 == was.1, "the second part's top is gone, and the first part is as it was: {was:?} {now:?}");
        assert_eq!(stage.app.walk_put_model_back().as_deref(), Some("Put the model back"));
        stage.settle().unwrap();
        assert_eq!(parts(&stage), was);
        // ---- its other side, with a Contour round it, then the whole model ----
        stage.app.walk_change_job(|j| {
            j.add_setup();
            let round = (0..j.geometry.chains.len()).max_by(|a, b| j.geometry.chains[*a].area().abs().total_cmp(&j.geometry.chains[*b].area().abs())).unwrap();
            j.ops = vec![Op { chains: vec![round], ..Op::new(OpKind::Contour) }];
        });
        // (the button is in the Placement window)
        stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new(("cam_branch", "cam_place")), true));
        let seen = stage.settle().unwrap();
        // where on the model the Contour's outline is, as the setup places it, but for its zero
        let on = |stage: &Stage| {
            let j = stage.app.walk_job().unwrap();
            let &[c] = j.ops[0].chains.as_slice() else { return None };
            let ((lo, hi), (_, t)) = (j.geometry.chains[c].bounds()?, j.placed_full?);
            Some([lo[0] - t[0], lo[1] - t[1], hi[0] - t[0], hi[1] - t[1]].map(|v| v.round() as i64))
        };
        let (at, shown) = (on(&stage), stage.app.walk_job().unwrap().geometry.chains.len());
        assert!(at.is_some());
        find_and_click(&mut stage, seen, "Whole model");
        let j = stage.app.walk_job().unwrap();
        assert!(j.placement.only.is_none() && j.geometry.chains.len() > shown, "both parts' outlines: {} and {shown}", j.geometry.chains.len());
        assert_eq!(on(&stage), at);
    }

    /// A right click on a toolpath in the CAM layout's list brings up a menu that does, for that toolpath, what
    /// the small buttons over the list do for the selected one: on a mill's list and on a lathe's.
    #[test]
    fn a_right_click_on_a_toolpath_brings_up_what_can_be_done_with_it() {
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        // (the toolpaths' rows have no names of their own: they are the wide rows two lines high)
        let rows = |seen: &Seen| -> Vec<egui::Pos2> {
            let mut r: Vec<egui::Pos2> = seen.controls.iter().filter(|c| c.clicks && !c.named && c.rect.width() > 200.0 && (c.rect.height() - 38.0).abs() < 1.0 && (120.0..900.0).contains(&c.rect.center().y)).map(|c| c.rect.center()).collect();
            r.sort_by(|a, b| a.y.total_cmp(&b.y));
            r
        };
        // ---- a mill's list ----
        let (mut stage, seen) = started(Layout::Cam, &samples.join("mill.nc"));
        let ops = |stage: &Stage| -> Vec<(String, bool)> { stage.app.walk_job().map(|j| j.ops.iter().map(|o| (o.name.clone(), o.enabled)).collect()).unwrap_or_default() };
        let seen = if seen.controls.iter().any(|c| c.name == "Hide") { click(&mut stage, &seen, "Hide") } else { seen };
        let was = ops(&stage);
        assert!(was.len() >= 2 && rows(&seen).len() >= 2, "{} toolpaths, {} rows: {:?}", was.len(), rows(&seen).len(), names(&seen));
        assert!(was.iter().all(|o| o.1));
        // the menu, on the second toolpath
        let seen = right_click(&mut stage, rows(&seen)[1]);
        for name in ["Open its settings", "Copy", "Leave out of the program", "Move up", "Move down", "Delete"] {
            assert!(seen.controls.iter().any(|c| c.name == name), "no “{name}” on the menu: {:?}", names(&seen));
        }
        assert!(!seen.controls.iter().any(|c| c.name == "Put back in the program"));
        // left out of the program, and put back
        let seen = click(&mut stage, &seen, "Leave out of the program");
        assert!(!seen.controls.iter().any(|c| c.name == "Move up"), "the menu is put away once something is chosen");
        assert_eq!(ops(&stage).iter().map(|o| o.1).collect::<Vec<_>>(), (0..was.len()).map(|k| k != 1).collect::<Vec<_>>());
        let seen = right_click(&mut stage, rows(&seen)[1]);
        assert!(!seen.controls.iter().any(|c| c.name == "Leave out of the program"), "{:?}", names(&seen));
        let seen = click(&mut stage, &seen, "Put back in the program");
        assert_eq!(ops(&stage), was);
        // the first cannot go up; down, it changes places with the second
        let seen = right_click(&mut stage, rows(&seen)[0]);
        assert!(seen.controls.iter().any(|c| c.name == "Move up" && !c.enabled) && seen.controls.iter().any(|c| c.name == "Move down" && c.enabled), "{:?}", names(&seen));
        let seen = click(&mut stage, &seen, "Move down");
        let mut swapped = was.clone();
        swapped.swap(0, 1);
        assert_eq!(ops(&stage), swapped);
        let seen = right_click(&mut stage, rows(&seen)[1]);
        let seen = click(&mut stage, &seen, "Move up");
        assert_eq!(ops(&stage), was);
        // its settings opened in their window, which is then put away again
        let window = egui::Id::new("cam_op_win");
        let open = |stage: &Stage| stage.ctx.data(|d| d.get_temp::<bool>(window)).unwrap_or(false);
        assert!(!open(&stage));
        let seen = right_click(&mut stage, rows(&seen)[0]);
        click(&mut stage, &seen, "Open its settings");
        assert!(open(&stage));
        stage.ctx.data_mut(|d| d.insert_temp(window, false));
        let seen = stage.settle().unwrap();
        assert!(!open(&stage));
        // copied: the copy is the next one down (and, being new, has its window opened for it)
        let seen = right_click(&mut stage, rows(&seen)[0]);
        let seen = click(&mut stage, &seen, "Copy");
        let now = ops(&stage);
        assert_eq!(now.len(), was.len() + 1);
        assert_eq!(now[1].0, format!("{} copy", was[0].0));
        assert_eq!(now[2..], was[1..]);
        // and the copy deleted
        let seen = right_click(&mut stage, rows(&seen)[1]);
        let seen = click(&mut stage, &seen, "Delete");
        assert_eq!(ops(&stage), was);
        let _ = seen;

        // ---- a lathe's list ----
        let (mut stage, seen) = started(Layout::Cam, &samples.join("lathe.nc"));
        let ops = |stage: &Stage| -> Vec<(String, bool)> { stage.app.walk_job().and_then(|j| j.turn.as_ref()).map(|t| t.ops.iter().map(|o| (o.name.clone(), o.enabled)).collect()).unwrap_or_default() };
        let seen = if seen.controls.iter().any(|c| c.name == "Hide") { click(&mut stage, &seen, "Hide") } else { seen };
        let was = ops(&stage);
        assert!(was.len() >= 2 && rows(&seen).len() >= 2, "{} toolpaths, {} rows: {:?}", was.len(), rows(&seen).len(), names(&seen));
        let seen = right_click(&mut stage, rows(&seen)[0]);
        let seen = click(&mut stage, &seen, "Leave out of the program");
        assert!(!ops(&stage)[0].1 && ops(&stage)[1..].iter().all(|o| o.1));
        let seen = right_click(&mut stage, rows(&seen)[0]);
        let seen = click(&mut stage, &seen, "Put back in the program");
        let seen = right_click(&mut stage, rows(&seen)[0]);
        let seen = click(&mut stage, &seen, "Copy");
        assert_eq!(ops(&stage).len(), was.len() + 1);
        assert_eq!(ops(&stage)[1].0, format!("{} copy", was[0].0));
        let seen = right_click(&mut stage, rows(&seen)[1]);
        click(&mut stage, &seen, "Delete");
        assert_eq!(ops(&stage), was);
    }

    /// Unsaved work is kept against a crash, in a folder of the program's own: a session that ends without
    /// warning leaves it there, the next one offers it, and a session that ends as it should leaves nothing.
    #[test]
    fn unsaved_work_is_kept_against_a_crash_and_offered_when_the_program_next_starts() {
        let dir = scratch("keep");
        let root = dir.join("recovery");
        let file = dir.join("keep_plate.nc");
        let text = "%\nO3001 (KEEP)\nG21 G90 G54\nT1 M6\nS3000 M3\nG0 X0 Y0\nG1 Z-1. F100.\nG1 X50.\nG0 Z5.\nM5\nM30\n%\n";
        std::fs::write(&file, text).unwrap();
        // (every kept program under the folder, whichever session's)
        let kept = |root: &Path| -> Vec<PathBuf> { std::fs::read_dir(root).into_iter().flatten().flatten().flat_map(|d| std::fs::read_dir(d.path()).into_iter().flatten().flatten()).map(|f| f.path()).filter(|f| f.extension().is_some_and(|e| e == "json")).collect() };
        let folders = |root: &Path| std::fs::read_dir(root).unwrap().flatten().filter(|d| d.path().is_dir()).count();
        let editor = |seen: &Seen| seen.controls.iter().filter(|c| matches!(c.role, accesskit::Role::TextInput | accesskit::Role::MultilineTextInput) && c.rect.width() > 400.0).max_by(|a, b| a.rect.height().total_cmp(&b.rect.height())).unwrap_or_else(|| panic!("no editor: {:?}", names(seen))).rect;
        let typed = |stage: &mut Stage, seen: &Seen, what: &str| -> Seen {
            press(stage, editor(seen).left_top() + egui::vec2(120.0, 28.0));
            stage.frame(vec![egui::Event::Text(what.to_string())]).unwrap();
            stage.settle().unwrap()
        };

        // ---- a program is changed, and not saved ----
        let (mut a, seen) = started(Layout::Machinist, &file);
        assert_eq!(a.app.walk_keep_in(&root), 0);
        assert!(!seen.controls.iter().any(|c| c.name == "Restore"));
        a.settle().unwrap();
        assert!(kept(&root).is_empty(), "nothing is kept of a program with nothing unsaved in it");
        typed(&mut a, &seen, "(CHANGED)");
        assert!(a.app.walk_dirty() && a.app.walk_text().contains("(CHANGED)"), "{}", a.app.walk_text());
        let changed = a.app.walk_text().to_string();
        // (kept when the time comes round, with nothing touched meanwhile)
        a.time += 31.0;
        a.frame(Vec::new()).unwrap();
        assert_eq!(kept(&root).len(), 1);
        assert_eq!(std::fs::read_to_string(&file).unwrap(), text, "the file itself is not written to");
        // changed again: kept afresh, in place of what was kept before
        let seen = a.settle().unwrap();
        typed(&mut a, &seen, "(AGAIN)");
        let again = a.app.walk_text().to_string();
        assert_ne!(again, changed);
        a.time += 31.0;
        a.frame(Vec::new()).unwrap();
        assert_eq!(kept(&root).len(), 1);
        // ---- it ends without warning; the program is started again, on the same file ----
        drop(a);
        assert_eq!(kept(&root).len(), 1);
        let (mut b, _) = started(Layout::Machinist, &file);
        assert_eq!(b.app.walk_keep_in(&root), 1);
        let seen = b.settle().unwrap();
        for name in ["Restore", "Discard", "Not now"] {
            assert!(seen.controls.iter().any(|c| c.name == name), "no “{name}” offered: {:?}", names(&seen));
        }
        assert_eq!(b.app.walk_text(), text);
        // restored: into the tab the file is open in, as it was kept, and still unsaved
        let seen = click(&mut b, &seen, "Restore");
        assert!(!seen.controls.iter().any(|c| c.name == "Restore"), "nothing more to offer: {:?}", names(&seen));
        assert_eq!(b.app.walk_text(), again);
        assert!(b.app.walk_dirty());
        assert_eq!(b.app.walk_docs(), 1);
        assert_eq!(b.app.walk_path().as_deref(), Some(file.as_path()));
        // (it is this session's to keep now, and the folder that was left behind is gone)
        assert_eq!((folders(&root), kept(&root).len()), (1, 1));
        // ---- that session ends as it should: nothing is left ----
        b.app.walk_end();
        drop(b);
        assert_eq!(folders(&root), 0);
        let (mut c, _) = started(Layout::Machinist, &file);
        assert_eq!(c.app.walk_keep_in(&root), 0);

        // ---- kept work that is not wanted: put off, and then discarded ----
        let seen = c.settle().unwrap();
        typed(&mut c, &seen, "(NOT WANTED)");
        c.time += 31.0;
        c.frame(Vec::new()).unwrap();
        assert_eq!(kept(&root).len(), 1);
        drop(c);
        let (mut d, _) = started(Layout::Machinist, &file);
        assert_eq!(d.app.walk_keep_in(&root), 1);
        let seen = d.settle().unwrap();
        let seen = click(&mut d, &seen, "Not now");
        assert!(!seen.controls.iter().any(|c| c.name == "Restore"));
        d.app.walk_end();
        drop(d);
        assert_eq!(kept(&root).len(), 1, "what was put off is still there");
        let (mut e, _) = started(Layout::Machinist, &file);
        assert_eq!(e.app.walk_keep_in(&root), 1);
        let seen = e.settle().unwrap();
        let seen = click(&mut e, &seen, "Discard");
        assert!(!seen.controls.iter().any(|c| c.name == "Restore"));
        assert_eq!(e.app.walk_text(), text);
        assert!(kept(&root).is_empty());
        e.app.walk_end();
        drop(e);
        assert_eq!(folders(&root), 0);

        // ---- a CAM job made from a drawing: the job is kept with the program posted from it ----
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let (mut f, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        assert_eq!(f.app.walk_keep_in(&root), 0);
        let seen = f.settle().unwrap();
        f.time += 31.0;
        f.frame(Vec::new()).unwrap();
        assert!(kept(&root).is_empty(), "a drawing just brought in, with nothing done to it, is not kept");
        // (a toolpath is added to it)
        click(&mut f, &seen, "Pocket");
        f.settle().unwrap();
        let job = f.app.walk_job().expect("a job from the drawing").clone();
        assert_eq!(job.ops.len(), 1);
        f.time += 31.0;
        f.frame(Vec::new()).unwrap();
        assert_eq!(kept(&root).len(), 1, "a job with a change that was never saved is kept");
        drop(f);
        let (mut g, _) = started(Layout::Cam, &samples.join("mill.nc"));
        assert_eq!(g.app.walk_keep_in(&root), 1);
        let seen = g.settle().unwrap();
        click(&mut g, &seen, "Restore");
        assert_eq!(g.app.walk_docs(), 2);
        let back = g.app.walk_job().expect("the job, restored");
        assert!(job == *back, "the job comes back as it was kept: it differs {}", differs(&job, back));
        g.app.walk_end();
    }

    /// Two programs are compared side by side in the Machinist layout: what differs is counted, line numbers
    /// can be left out of it, and a click on a line goes to it in the editor.
    #[test]
    fn two_programs_are_compared_side_by_side() {
        let dir = scratch("compare");
        let (first, second, third) = (dir.join("rev_a.nc"), dir.join("rev_b.nc"), dir.join("rev_c.nc"));
        std::fs::write(&first, "%\nO4001 (REV A)\nN10 G21 G90 G54\nN20 T1 M6\nN30 S3000 M3\nN40 G0 X0 Y0\nN50 G1 Z-1. F100.\nN60 G1 X50.\nN70 G0 Z5.\nN80 M5\nN90 M30\n%\n").unwrap();
        // (renumbered, cut deeper, and with a move more)
        std::fs::write(&second, "%\nO4001 (REV A)\nN5 G21 G90 G54\nN10 T1 M6\nN15 S3000 M3\nN20 G0 X0 Y0\nN25 G1 Z-2. F100.\nN30 G1 X50.\nN35 G1 Y20.\nN40 G0 Z5.\nN45 M5\nN50 M30\n%\n").unwrap();
        std::fs::write(&third, "%\nO4001 (REV A)\nN10 G21 G90 G54\nN20 T1 M6\nN30 S3000 M3\nN40 G0 X0 Y0\nN50 G1 Z-1. F100.\nN60 G1 X50.\nN70 G0 Z5.\nN80 M5\n%\n").unwrap();
        let (mut stage, _) = started(Layout::Machinist, &first);
        let one = stage.app.walk_doc().unwrap();
        stage.app.walk_open(&second);
        let two = stage.app.walk_doc().unwrap();
        assert!(one != two && stage.app.walk_docs() == 2);
        assert!(stage.app.walk_show(one));
        let seen = stage.settle().unwrap();
        assert_eq!(stage.app.walk_compared(), None);
        // (the menu bar's Tools: the highest thing of that name on screen)
        let tools = |seen: &Seen| seen.controls.iter().filter(|c| c.name == "Tools").min_by(|a, b| a.rect.top().total_cmp(&b.rect.top())).map(|c| c.rect.center()).unwrap_or_else(|| panic!("no Tools menu: {:?}", names(seen)));
        let seen = press(&mut stage, tools(&seen));
        assert!(seen.controls.iter().any(|c| c.name == "Compare with..." && c.enabled), "{:?}", names(&seen));
        let seen = click(&mut stage, &seen, "Compare with...");
        // the program in front, against the other one that is open: every numbered line differs
        for name in ["Ignore line numbers", "Ignore spacing", "Ignore comments", "Next difference", "Previous difference"] {
            assert!(seen.controls.iter().any(|c| c.name == name), "no “{name}” in the window: {:?}", names(&seen));
        }
        assert_eq!(stage.app.walk_compared(), Some((3, 9, 0, 1)));
        // line numbers left out of it: one line changed and one added
        let seen = click(&mut stage, &seen, "Ignore line numbers");
        assert_eq!(stage.app.walk_compared(), Some((11, 1, 0, 1)));
        // a click on a line goes to it in the editor: on the left, in the first program; on the right, in the second
        let rows = |seen: &Seen| -> Vec<egui::Rect> {
            let top = seen.controls.iter().find(|c| c.name == "Ignore line numbers").map_or(0.0, |c| c.rect.bottom());
            let mut r: Vec<egui::Rect> = seen.controls.iter().filter(|c| c.clicks && !c.named && c.role == accesskit::Role::Unknown && c.rect.width() > 500.0 && c.rect.height() < 30.0 && c.rect.top() > top).map(|c| c.rect).collect();
            r.sort_by(|a, b| a.top().total_cmp(&b.top()));
            // (and nothing that only looks like one, elsewhere on screen)
            let left = r.first().map_or(0.0, |f| f.left());
            r.retain(|x| x.left() == left);
            r
        };
        let all = rows(&seen);
        assert_eq!(all.len(), 13, "a row to a line, and one for the line that was added: {:?}", names(&seen));
        press(&mut stage, all[6].left_center() + egui::vec2(120.0, 0.0));
        assert_eq!((stage.app.walk_doc(), stage.app.walk_line()), (Some(one), 6));
        // (the row of the added line has nothing on the left; the line after it is one further on, on the right)
        let seen = stage.settle().unwrap();
        let all = rows(&seen);
        press(&mut stage, all[9].right_center() - egui::vec2(120.0, 0.0));
        assert_eq!((stage.app.walk_doc(), stage.app.walk_line()), (Some(two), 9));
        // the program now in front is still the one on the left of the window, where it was put
        assert_eq!(stage.app.walk_compared(), Some((11, 1, 0, 1)));
        // ---- against a file that is not open ----
        stage.app.walk_compare_file(&third);
        stage.settle().unwrap();
        assert_eq!(stage.app.walk_compared(), Some((11, 0, 1, 0)), "the file has the same lines but for the M30 it lacks");
        // (the file dialog is asked for from the list of what to compare with)
        let seen = stage.settle().unwrap();
        let list = seen.controls.iter().find(|c| c.name == "with" && c.role == accesskit::Role::ComboBox).map(|c| c.rect.center()).unwrap_or_else(|| panic!("no list to choose from: {:?}", names(&seen)));
        let seen = press(&mut stage, list);
        assert!(seen.controls.iter().any(|c| c.name == "rev_b.nc") && seen.controls.iter().any(|c| c.name == "rev_c.nc (file)"), "{:?}", names(&seen));
        stage.app.walk_asked();
        click(&mut stage, &seen, "A file...");
        assert!(stage.app.walk_asked().iter().any(|a| a == "a file dialog"));
        // ---- the CAM layout has no editor to compare beside: it is not offered there ----
        stage.app.walk_set_layout(Layout::Cam);
        let seen = stage.settle().unwrap();
        assert!(!seen.controls.iter().any(|c| c.name == "Ignore line numbers"), "{:?}", names(&seen));
        let seen = press(&mut stage, tools(&seen));
        assert!(seen.controls.iter().any(|c| c.name == "Compare with..." && !c.enabled), "{:?}", names(&seen));
    }

    /// A contour round the outside of the plate's pocket, and a 5 mm drill in its 6 mm holes: the job is sound in
    /// every other way, and makes the wrong part. Both are said under the list, on the toolpaths' own rows and in
    /// the count on the toolbar, and go when they are put right.
    #[test]
    fn toolpaths_that_do_not_cut_what_is_drawn_are_told_of() {
        use bicam::cam::{Op, OpKind, Side};
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let says = |seen: &Seen, what: &str| seen.said.iter().filter(|t| t.contains(what)).count();
        let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        let pocket = stage.app.walk_job().unwrap().geometry.chains.iter().position(|c| c.bounds().is_some_and(|(a, b)| (b[0] - a[0] - 44.0).abs() < 0.01)).expect("the pocket's outline");
        stage.app.walk_add_toolpath(Op { chains: vec![pocket], ..Op::new(OpKind::Contour) });
        stage.app.walk_add_toolpath(Op::new(OpKind::Pocket));
        stage.app.walk_add_toolpath(Op { tool: 2, ..Op::new(OpKind::Drill) });
        let seen = stage.settle().unwrap();
        assert_eq!(says(&seen, "Drawing: Contour (1) cuts round the outside of an outline that lies inside the part (44 x 24 mm)"), 1, "{:?}", seen.said);
        assert_eq!(says(&seen, "Drawing: Drill (3) is 5 mm and makes 4 holes drawn 6 mm."), 1, "{:?}", seen.said);
        assert_eq!(says(&seen, "2 warnings"), says(&seen, "warnings"), "{:?}", seen.said);
        assert!(says(&seen, "2 warnings") >= 1 && says(&seen, "No problems") == 0, "{:?}", seen.said);
        // ---- one number for two sizes of mill: counted as a warning too ----
        let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        stage.app.walk_add_toolpath(Op { diameter: 8.0, tool_name: "8 mm end mill".into(), ..Op::new(OpKind::Contour) });
        stage.app.walk_add_toolpath(Op::new(OpKind::Pocket));
        let seen = stage.settle().unwrap();
        assert_eq!(says(&seen, "Tools: T1 is 2 different tools: 8 mm (8 mm end mill) in Contour (1); 6 mm (6 mm end mill) in Pocket (2)."), 1, "{:?}", seen.said);
        assert!(says(&seen, "1 warning") >= 1, "{:?}", seen.said);
        // ---- put right ----
        let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        stage.app.walk_add_toolpath(Op::new(OpKind::Contour));
        stage.app.walk_add_toolpath(Op { chains: vec![pocket], side: Side::Inside, name: "Round the pocket".into(), ..Op::new(OpKind::Contour) });
        stage.app.walk_add_toolpath(Op { tool: 2, diameter: 6.0, tool_name: "6 mm drill".into(), ..Op::new(OpKind::Drill) });
        let seen = stage.settle().unwrap();
        assert_eq!(says(&seen, "Drawing: ") + says(&seen, "Tools: "), 0, "{:?}", seen.said);
    }

    /// In the CAM layout Ctrl+S saves the job, not the program posted from it, and closing with a job that is not
    /// saved asks first. Before 2026-12-16 Ctrl+S there saved the program, an empty one if there were no toolpaths
    /// yet, took the star off the tab, and let BiCAM close with the job in no file at all.
    #[test]
    fn ctrl_s_saves_the_job_in_the_cam_layout() {
        use bicam::cam::{Op, OpKind};
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let key = |stage: &mut Stage, key: egui::Key| {
            let modifiers = egui::Modifiers { ctrl: true, command: true, ..Default::default() };
            for pressed in [true, false] {
                stage.frame(vec![egui::Event::Key { key, physical_key: None, pressed, repeat: false, modifiers }]).unwrap();
            }
            stage.settle().unwrap()
        };
        let dir = std::env::temp_dir().join(format!("bicam-save-job-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        // ---- a drawing just imported has nothing to lose; its set-up has, before there is any program ----
        let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        assert!(stage.app.walk_tab().1.is_empty(), "{:?}", stage.app.walk_tab());
        stage.app.walk_change_job(|j| {
            j.stock.side = 2.0;
            j.place();
        });
        for _ in 0..40 {
            stage.frame(Vec::new()).unwrap();
        }
        assert!(stage.app.walk_text().trim().is_empty());
        let (name, lost) = stage.app.walk_tab();
        assert!(name.ends_with(" *") && lost == vec!["The job plate: its drawing, setup and toolpaths".to_string()], "{name} {lost:?}");
        // ---- Ctrl+S asks for a job file; it does not save the program ----
        stage.app.walk_asked();
        key(&mut stage, egui::Key::S);
        assert_eq!(stage.app.walk_asked(), vec!["a file dialog".to_string()]);
        // ---- Ctrl+W asks before it closes, and says what would be lost ----
        let seen = key(&mut stage, egui::Key::W);
        assert!(seen.said.iter().any(|t| t == "The job plate: its drawing, setup and toolpaths") && stage.app.walk_job().is_some(), "{:?}", seen.said);
        // (the window is put in the middle once its size is known)
        let seen = { stage.settle().unwrap(); stage.settle().unwrap() };
        let seen = click(&mut stage, &seen, "Cancel");
        assert!(!seen.controls.iter().any(|c| c.name == "Discard"));
        // ---- a name with no ending gets it, and the tab takes the name and loses its star ----
        stage.app.walk_add_toolpath(Op::new(OpKind::Contour));
        stage.settle().unwrap();
        assert!(stage.app.walk_save_job_to(&dir.join("mine")));
        stage.settle().unwrap();
        assert_eq!((stage.app.walk_job_path(), stage.app.walk_tab()), (Some(dir.join("mine.bicam")), ("mine.bicam".to_string(), Vec::new())));
        let back: bicam::cam::Job = serde_json::from_str(&std::fs::read_to_string(dir.join("mine.bicam")).unwrap()).unwrap();
        assert!(back.ops.len() == 1 && back.stock.side == 2.0);
        // (but not over a file that was never chosen)
        assert!(!stage.app.walk_save_job_to(&dir.join("mine")) && stage.app.walk_error().is_some_and(|e| e.contains("there is already a")));
        // ---- changed again, it has a star, and Ctrl+S goes straight to the file it has ----
        stage.app.walk_change_job(|j| j.ops[0].depth = 4.0);
        for _ in 0..40 {
            stage.frame(Vec::new()).unwrap();
        }
        assert_eq!(stage.app.walk_tab(), ("mine.bicam *".to_string(), vec!["The job mine.bicam: its drawing, setup and toolpaths".to_string()]));
        stage.app.walk_asked();
        let seen = key(&mut stage, egui::Key::S);
        assert_eq!(stage.app.walk_asked(), vec!["a job save".to_string()], "{:?} {:?}", seen.said, stage.app.walk_error());
        assert!(stage.app.walk_save_job_to(&dir.join("mine.bicam")) && stage.app.walk_tab().1.is_empty());
        // ---- in the Machinist layout Ctrl+S is the program's, as ever ----
        stage.app.walk_set_layout(Layout::Machinist);
        stage.settle().unwrap();
        stage.app.walk_asked();
        key(&mut stage, egui::Key::S);
        assert_eq!(stage.app.walk_asked(), vec!["a file dialog".to_string()]);
        std::fs::remove_dir_all(&dir).unwrap();
        // ---- every sample job opens with nothing to lose, though its program is in no file ----
        for e in std::fs::read_dir(&samples).unwrap().flatten().filter(|e| e.path().extension().is_some_and(|x| x == "bicam")) {
            let (mut stage, _) = started(Layout::Cam, &e.path());
            for _ in 0..40 {
                stage.frame(Vec::new()).unwrap();
            }
            let (name, lost) = stage.app.walk_tab();
            assert!(lost.is_empty() && name == e.file_name().to_string_lossy(), "{:?}: {name} {lost:?}", e.path());
        }
        // ---- a job made again from a program is not one to save: there Ctrl+S is still the program's ----
        let (mut stage, _) = started(Layout::Cam, &samples.join("citizen_m32_pin.nc"));
        stage.app.walk_asked();
        key(&mut stage, egui::Key::S);
        assert_eq!(stage.app.walk_asked(), vec!["a save".to_string()]);
    }

    /// Played through, the dovetail's solid is the one that is shown without playing it: the approach the program
    /// begins with, made from nowhere known, is not cut into it on the way. Before 2026-12-18 playing the prep
    /// setup left a groove across the dovetail's face from the zero to where the first tool begins. And the setup
    /// is looked at as it stands on the machine, Z up, as one cut with plain tools is, with the solid shown or not:
    /// before then the solid came up with its vise and its tool underneath, and before 2026-12-19 so did the
    /// setup with the solid not shown.
    #[test]
    fn the_dovetail_s_solid_is_the_same_played_or_not() {
        use bicam::cam::dovetail::{self, Dovetail};
        use bicam::stock::{LibraryTool, ToolKind};
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        stage.app.walk_change_job(|job| {
            job.stock.bottom = 6.0;
            job.place();
            let mill = LibraryTool::new("10 mm end mill", 10.0, ToolKind::Flat);
            let six = LibraryTool::new("6 mm end mill", 6.0, ToolKind::Flat);
            let mut cutter = LibraryTool::new("Dovetail cutter 45°", 19.0, ToolKind::Dovetail);
            cutter.shape.taper = 45.0;
            cutter.body.flute_len = 6.0;
            let d = Dovetail { wide: 37.5, depth: 3.0, pin: true, pin_wide: 6.0, pin_depth: 3.0, pin_at: 0.0, ..Default::default() };
            dovetail::add_prep_on(job, &d, &mill, Some(&six), &cutter, None, None).expect("a prep setup");
        });
        stage.settle().unwrap();
        assert_eq!(stage.app.walk_job().map(|j| (j.setup_name.clone(), j.ops.len())), Some(("Dovetail prep".to_string(), 3)));
        // (the setup is cut from the bottom, and is looked at Z up before the solid is shown as after)
        assert_eq!(stage.app.walk_view_up().map(|u| u[2] > 0.0), Some(true), "the setup is shown upside down");
        stage.app.walk_show_solid();
        // (the solid is cut a little each frame, for as long as a frame may take: so until it is no longer changing,
        // however slowly this machine gets there with the other tests running beside this one)
        let cut = |stage: &mut Stage| {
            stage.app.walk_sim_to(1e9);
            let (mut was, mut still) = (None, 0);
            for _ in 0..6000 {
                stage.frame(Vec::new()).unwrap();
                let now = stage.app.walk_solid();
                still = if now.is_some() && now == was { still + 1 } else { 0 };
                was = now;
                if still >= 60 {
                    break;
                }
            }
            was.expect("nothing is cut")
        };
        for (layout, called) in [(Layout::Cam, "CAM"), (Layout::Machinist, "Machinist")] {
            stage.app.walk_set_layout(layout);
            let whole = cut(&mut stage);
            assert!(whole.0 == 0 && whole.1 == 0 && whole.2 > 7.0, "{whole:?}");
            assert_eq!(stage.app.walk_view_up().map(|u| u[2] > 0.0), Some(true), "the solid is shown upside down");
            stage.app.walk_sim_to(0.0);
            stage.settle().unwrap();
            for k in 1..400 {
                stage.app.walk_sim_to(k as f64 * 0.02);
                stage.frame(Vec::new()).unwrap();
            }
            let played = cut(&mut stage);
            assert!(played.0 == 0 && played.1 == 0 && (played.2 - whole.2).abs() < 0.01, "{called}: {played:?} played, {whole:?} not");
        }
    }

    /// The Machinist layout cuts a job's program out of the stock the job has. Before 2026-12-16 it guessed a far
    /// bigger block from the moves, whose walls the holder then ran into, and took the first move of the program,
    /// made before it has said any height, for a rapid through the stock.
    #[test]
    fn the_machinist_layout_cuts_a_job_out_of_the_stock_it_has() {
        use bicam::cam::{Op, OpKind};
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        stage.app.walk_change_job(|j| {
            (j.stock.side, j.stock.top, j.stock.bottom) = (2.3, 1.0, 8.0);
            j.place();
        });
        stage.app.walk_add_toolpath(Op { tool: 1, depth: 1.0, ..Op::new(OpKind::Face) });
        stage.app.walk_add_toolpath(Op { tool: 2, depth: 10.0, step_down: 3.0, diameter: 12.0, tool_name: "12 mm end mill".into(), ..Op::new(OpKind::Contour) });
        stage.app.walk_show_solid();
        let cut = |stage: &mut Stage| {
            stage.app.walk_sim_to(1e9);
            for _ in 0..200 {
                stage.frame(Vec::new()).unwrap();
            }
            stage.app.walk_solid().expect("nothing is cut")
        };
        let cam = cut(&mut stage);
        stage.app.walk_set_layout(Layout::Machinist);
        let machinist = cut(&mut stage);
        assert!(cam.0 == 0 && cam.1 == 0 && cam.2 > 1.0, "{cam:?}");
        assert!(machinist.0 == 0 && machinist.1 == 0 && (machinist.2 - cam.2).abs() < 0.02 * cam.2, "{machinist:?} against {cam:?}");
        // ---- nor is one found while the first moves are played, a piece at a time ----
        stage.app.walk_sim_to(0.0);
        stage.settle().unwrap();
        for k in 1..60 {
            stage.app.walk_sim_to(k as f64 * 0.02);
            stage.frame(Vec::new()).unwrap();
        }
        assert_eq!(stage.app.walk_solid().map(|s| (s.0, s.1)), Some((0, 0)));
        // ---- a rapid that does go into the stock is still found: the first that says a height, and a later one ----
        let first = stage.app.walk_text().lines().find(|l| l.starts_with("G43 ")).unwrap().to_string();
        let at = stage.app.walk_text().lines().find(|l| l.contains("G54 X")).unwrap().to_string();
        stage.app.walk_edit_text(&first, "G43 H1 Z11. M8\nG0 X20. Y20.\nG0 Z-4.\nG0 Z11.");
        assert!(cut(&mut stage).0 > 0);
        stage.app.walk_edit_text("G43 H1 Z11. M8\nG0 X20. Y20.\nG0 Z-4.\nG0 Z11.", "G43 H1 Z-4. M8");
        stage.app.walk_edit_text(&at, "G0 G90 G54 X20. Y20. S6000 M3");
        assert!(cut(&mut stage).0 > 0);
    }

    /// With every button over the view that a mill job can have, the row goes on to a second line where it does not
    /// fit: before 2026-12-16 it ran on behind the list of toolpaths and took the view with it, its key, its cube
    /// and the timeline.
    #[test]
    fn the_view_stays_clear_of_the_list_of_toolpaths() {
        use bicam::cam::{Clamp, Op, OpKind};
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        for width in [2000.0, 1600.0, 1400.0, 1200.0, 1000.0] {
            let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
            stage.width = width;
            stage.app.walk_add_toolpath(Op { stickout: 45.0, holder_dia: 50.0, holder_len: 65.0, ..Op::new(OpKind::Contour) });
            stage.app.walk_add_toolpath(Op { tool: 2, diameter: 6.0, tool_name: "6 mm drill".into(), ..Op::new(OpKind::Drill) });
            stage.app.walk_change_job(|j| {
                j.clamps = vec![Clamp { name: "Clamp 1".into(), at: [110.0, 14.2], size: [36.6, 18.8], height: 35.0, ..Default::default() }];
                j.machine.on = true;
                j.machine.head_on = true;
            });
            stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new("cam_op_win"), false));
            let mut seen = stage.settle().unwrap();
            if !seen.controls.iter().any(|c| c.name == "Tool colours") {
                seen = click(&mut stage, &seen, "Solid");
            }
            let list = egui::containers::panel::PanelState::load(&stage.ctx, egui::Id::new("cam")).expect("the list of toolpaths").rect;
            for name in ["Machine", "Tool colours", "Stock", "Tools (2)", "Follow Tool"] {
                let c = seen.controls.iter().find(|c| c.name == name && c.rect.top() > 60.0).unwrap_or_else(|| panic!("{name} at {width}: {:?}", names(&seen)));
                assert!(c.rect.right() <= list.left() + 0.5, "{name} at {width} wide: {:?}, and the list begins at {}", c.rect, list.left());
            }
            let view = stage.app.walk_view_rect().expect("the view");
            assert!(view.right() <= list.left() + 0.5 && view.width() > 200.0, "the view at {width} wide: {view:?}, and the list begins at {}", list.left());
            // ---- and with what opens over it: the solid model's settings, and the list of tools ----
            seen = click(&mut stage, &seen, "Stock");
            let view = stage.app.walk_view_rect().expect("the view");
            assert!(view.right() <= list.left() + 0.5, "the view with Stock open at {width} wide: {view:?}, and the list begins at {}", list.left());
            if !stage.app.walk_tools_open() {
                click(&mut stage, &seen, "Tools (2)");
            }
            let view = stage.app.walk_view_rect().expect("the view");
            assert!(stage.app.walk_tools_open() && view.right() <= list.left() + 0.5, "the view with the tools open at {width} wide: {view:?}, and the list begins at {}", list.left());
        }
        // ---- a lathe, with what kind of program it is at the end of the row ----
        for width in [2000.0, 1400.0, 1000.0] {
            let (mut stage, _) = started(Layout::Cam, &samples.join("citizen_m32_pin.nc"));
            stage.width = width;
            let seen = stage.settle().unwrap();
            let list = egui::containers::panel::PanelState::load(&stage.ctx, egui::Id::new("cam")).expect("the list of toolpaths").rect;
            let view = stage.app.walk_view_rect().expect("the view");
            assert!(view.right() <= list.left() + 0.5, "the lathe's view at {width} wide: {view:?}, and the list begins at {}", list.left());
            assert!(seen.said.iter().any(|t| t.starts_with("Lathe") || t.starts_with("Mill-turn")), "{:?}", seen.said);
        }
    }

    /// A tool holder that runs into a clamp, found by the machine's check and by following the moves: one error on
    /// the toolbar and in the report, and no note beside it saying the same.
    #[test]
    fn one_crash_is_one_error() {
        use bicam::cam::{Clamp, Op, OpKind};
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let says = |seen: &Seen, what: &str| seen.said.iter().filter(|t| t.contains(what)).count();
        let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        stage.app.walk_add_toolpath(Op { stickout: 25.0, holder_dia: 50.0, holder_len: 65.0, ..Op::new(OpKind::Contour) });
        stage.app.walk_change_job(|j| {
            j.clamps = vec![Clamp { name: "Clamp 1".into(), at: [110.0, 14.2], size: [36.6, 18.8], height: 35.0, ..Default::default() }];
            j.machine.on = true;
            j.machine.head_on = true;
        });
        let seen = stage.settle().unwrap();
        assert!(seen.said.iter().any(|t| t == "1 error") && seen.said.iter().any(|t| t == "1 error, 0 warnings"), "{:?}", seen.said);
        stage.app.walk_change_job(|j| j.ops[0].stickout = 45.0);
        let seen = stage.settle().unwrap();
        assert!(says(&seen, "No problems") >= 1, "{:?}", seen.said);
    }

    /// A clamp over the plate's edge and one of its holes: what is left uncut is said on each toolpath's own row
    /// and counted on the toolbar, and goes when the clamp does. Only the toolpath it is so of is marked, though
    /// another has the same name.
    #[test]
    fn what_a_clamp_leaves_uncut_is_a_warning() {
        use bicam::cam::{Clamp, Op, OpKind};
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let says = |seen: &Seen, what: &str| seen.said.iter().filter(|t| t.contains(what)).count();
        let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        stage.app.walk_add_toolpath(Op::new(OpKind::Contour));
        stage.app.walk_add_toolpath(Op { tool: 2, diameter: 6.0, tool_name: "6 mm drill".into(), ..Op::new(OpKind::Drill) });
        let (first, at) = { let j = stage.app.walk_job().unwrap(); let h = j.geometry.holes.iter().find(|h| h.at[0] < 50.0).unwrap(); (h.chain.unwrap(), h.at) };
        assert!(at[0] < 50.0);
        stage.app.walk_add_toolpath(Op { tool: 2, diameter: 6.0, tool_name: "6 mm drill".into(), chains: vec![first], ..Op::new(OpKind::Drill) });
        let seen = stage.settle().unwrap();
        assert!(says(&seen, "No problems") >= 1 && says(&seen, "Not cut: ") == 0, "{:?}", seen.said);
        stage.app.walk_change_job(|j| j.clamps = vec![Clamp { name: "Clamp 1".into(), at: [79.936, 14.198], size: [36.602, 18.779], height: 20.0, ..Default::default() }]);
        let seen = stage.settle().unwrap();
        assert_eq!(says(&seen, "Not cut: Drill (2): 1 hole is not drilled, at X88 Y12, to keep clear of Clamp 1."), 1, "{:?}", seen.said);
        assert_eq!(stage.app.walk_left_uncut(), vec![Some("STOCK LEFT UNCUT".to_string()), Some("1 HOLE IS NOT DRILLED".to_string()), None]);
        assert!(says(&seen, "2 warnings") >= 1 && says(&seen, "No problems") == 0, "{:?}", seen.said);
        stage.app.walk_change_job(|j| j.clamps.clear());
        let seen = stage.settle().unwrap();
        assert!(says(&seen, "No problems") >= 1 && says(&seen, "Not cut: ") == 0, "{:?}", seen.said);
        assert_eq!(stage.app.walk_left_uncut(), vec![None, None, None]);
    }

    /// In the CAM layout the viewer's list of tools is the job's: a size typed there goes to every toolpath with
    /// that tool number, to the program and to the picture, and a size changed in a toolpath shows there. In the
    /// Machinist layout it is the viewer's own, and changes nothing but the picture.
    #[test]
    fn the_list_of_tools_changes_the_job_in_the_cam_layout() {
        use bicam::cam::{Op, OpKind};
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let type_into = |stage: &mut Stage, at: egui::Pos2, what: &str| {
            press(stage, at);
            stage.frame(vec![egui::Event::Text(what.into())]).unwrap();
            for pressed in [true, false] {
                stage.frame(vec![egui::Event::Key { key: egui::Key::Enter, physical_key: None, pressed, repeat: false, modifiers: egui::Modifiers::default() }]).unwrap();
            }
            stage.settle().unwrap()
        };
        // (the sizes are the first numbers in the list's rows, one under the other)
        let sizes = |seen: &Seen| -> Vec<egui::Pos2> {
            let head = seen.controls.iter().filter(|c| c.name.starts_with("Tools (")).map(|c| c.rect.bottom()).fold(0.0, f32::max);
            let kinds: Vec<egui::Rect> = seen.controls.iter().filter(|c| c.role == accesskit::Role::ComboBox && c.rect.top() > head && c.rect.top() < head + 160.0).map(|c| c.rect).collect();
            let mut at: Vec<egui::Pos2> = Vec::new();
            for c in seen.controls.iter().filter(|c| c.role == accesskit::Role::SpinButton) {
                let row: Vec<&egui::Rect> = kinds.iter().filter(|k| (k.center().y - c.rect.center().y).abs() < 4.0).collect();
                if row.iter().any(|k| k.right() < c.rect.left()) && row.iter().any(|k| k.left() > c.rect.right()) {
                    at.push(c.rect.center());
                }
            }
            at.sort_by(|a, b| a.y.total_cmp(&b.y));
            at
        };
        let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        stage.app.walk_add_toolpath(Op::new(OpKind::Contour));
        stage.app.walk_add_toolpath(Op::new(OpKind::Pocket));
        stage.app.walk_add_toolpath(Op { tool: 2, ..Op::new(OpKind::Drill) });
        stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new("cam_op_win"), false));
        let mut seen = stage.settle().unwrap();
        if !stage.app.walk_tools_open() {
            seen = click(&mut stage, &seen, "Tools (2)");
        }
        let tools = |stage: &Stage| -> Vec<(u32, f64, String)> { stage.app.walk_job().unwrap().ops.iter().map(|o| (o.tool, o.diameter, o.tool_name.clone())).collect() };
        assert!(seen.said.iter().any(|t| t.starts_with("The job's tools.")), "{:?}", seen.said);
        let at = sizes(&seen);
        assert_eq!(at.len(), 2, "{at:?}");
        // ---- T1 made 8 mm: both toolpaths that use it, and T2 made 6 ----
        let seen = type_into(&mut stage, at[0], "8");
        assert_eq!(tools(&stage), vec![(1, 8.0, "8 mm end mill".into()), (1, 8.0, "8 mm end mill".into()), (2, 5.0, "5 mm drill".into())]);
        type_into(&mut stage, sizes(&seen)[1], "6");
        assert_eq!(tools(&stage)[2], (2, 6.0, "6 mm drill".into()));
        let text = stage.app.walk_text().to_string();
        assert!(text.contains("( T1 | 8 MM END MILL | H1 | TOOL DIA. - 8. )") && text.contains("( T2 | 6 MM DRILL | H2 | TOOL DIA. - 6. )"), "{text}");
        let drawn = |stage: &Stage, t: u32| stage.app.walk_drawn_tool(t).map(|s| (s.diameter, s.kind)).unwrap();
        assert_eq!((drawn(&stage, 1), drawn(&stage, 2)), ((8.0, bicam::stock::ToolKind::Flat), (6.0, bicam::stock::ToolKind::Drill)));
        // ---- undone in the job, it is undone in the picture: nothing of it is kept in the list ----
        while stage.app.walk_undo(false) && tools(&stage)[0].1 != 6.0 {}
        stage.settle().unwrap();
        assert_eq!((tools(&stage)[0].1, drawn(&stage, 1).0), (6.0, 6.0));
        // ---- a plain program in the Machinist layout: the picture's size, and the program left alone ----
        let (mut stage, mut seen) = started(Layout::Machinist, &samples.join("mill.nc"));
        let text = stage.app.walk_text().to_string();
        if !stage.app.walk_tools_open() {
            let n = names(&seen).into_iter().find(|n| n.starts_with("Tools (")).expect("the Tools button");
            seen = click(&mut stage, &seen, &n);
        }
        let used = sizes(&seen);
        type_into(&mut stage, used[0], "7.3");
        assert!((1..100).any(|t| stage.app.walk_drawn_tool(t).is_some_and(|s| s.diameter == 7.3)));
        assert_eq!(stage.app.walk_text(), text);
    }

    /// The drill made 6 mm by typing it is called a 6 mm drill, in the job and in the program's tool list.
    #[test]
    fn a_tools_name_follows_the_diameter_typed_in() {
        use bicam::cam::{Op, OpKind};
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        stage.app.walk_add_toolpath(Op::new(OpKind::Drill));
        let seen = stage.settle().unwrap();
        assert!(stage.app.walk_text().contains("5 MM DRILL"), "{}", stage.app.walk_text());
        let seen = if seen.controls.iter().any(|c| c.name == "Diameter" && c.role == accesskit::Role::SpinButton) { seen } else {
            stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new("cam_op_win"), true));
            stage.settle().unwrap()
        };
        let at = seen.controls.iter().find(|c| c.name == "Diameter" && c.role == accesskit::Role::SpinButton).map(|c| c.rect.center()).unwrap_or_else(|| panic!("no Diameter: {:?}", names(&seen)));
        press(&mut stage, at);
        stage.frame(vec![egui::Event::Text("6".into())]).unwrap();
        let enter = |pressed| egui::Event::Key { key: egui::Key::Enter, physical_key: None, pressed, repeat: false, modifiers: egui::Modifiers::default() };
        stage.frame(vec![enter(true)]).unwrap();
        stage.frame(vec![enter(false)]).unwrap();
        stage.settle().unwrap();
        let op = stage.app.walk_job().unwrap().ops[0].clone();
        assert_eq!((op.diameter, op.tool_name.as_str()), (6.0, "6 mm drill"));
        assert!(stage.app.walk_text().contains("6 MM DRILL") && !stage.app.walk_text().contains("5 MM DRILL"), "{}", stage.app.walk_text());
    }

    #[test]
    fn the_walk_through_finds_nothing_wrong() {
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        for (file, layout, least) in [("mill.nc", Layout::Cam, 60), ("mill.nc", Layout::Machinist, 30), ("lathe.nc", Layout::Cam, 60), ("plate.dxf", Layout::Cam, 60)] {
            let r = walk(&samples.join(file), layout, 160);
            assert!(r.faults.is_empty(), "{}\n{:#?}", r.line(), r.faults);
            assert!(r.done.len() >= least && r.by_pointer >= least / 2, "{}", r.line());
            if layout == Layout::Cam {
                assert!(r.changes >= 5, "{}", r.line());
            }
        }
    }

    /// A fixture read from a model file in the CAM layout: asked for with the button on the Fixtures tab, stood
    /// under the stock with the stock sitting on it, given to the viewer in its true shape, turned, kept in the
    /// library with its model, taken off the job and put back from the library.
    #[test]
    fn a_fixture_is_read_from_a_model_file_placed_turned_and_kept() {
        use bicam::cam::fixture::Solid;
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let dir = scratch("fixture");
        // a plate 300 x 200 x 12 with a rail 10 wide standing 12 mm up along its left side, as an STL file
        let block = |lo: [f32; 3], hi: [f32; 3]| -> Vec<[[f32; 3]; 3]> {
            let p = |i: usize| [if i & 1 == 0 { lo[0] } else { hi[0] }, if i & 2 == 0 { lo[1] } else { hi[1] }, if i & 4 == 0 { lo[2] } else { hi[2] }];
            [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]].iter().flat_map(|q| [[p(q[0]), p(q[1]), p(q[2])], [p(q[0]), p(q[2]), p(q[3])]]).collect()
        };
        let mut tris = block([0.0, 0.0, 0.0], [300.0, 200.0, 12.0]);
        tris.extend(block([0.0, 0.0, 12.0], [10.0, 200.0, 24.0]));
        let file = dir.join("railed plate.stl");
        std::fs::write(&file, Solid::new(bicam::cam::mesh::Mesh { tris, face: Vec::new() }, "railed plate.stl").unwrap().stl()).unwrap();
        std::fs::write(dir.join("not a model.stl"), "this is a note, not a model").unwrap();

        let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        stage.app.walk_fixtures_in(&dir.join("library"));
        let fixtures = |stage: &Stage| -> Vec<bicam::cam::Clamp> { stage.app.walk_job().map(|j| j.clamps.iter().filter(|c| c.fixture).cloned().collect()).unwrap_or_default() };
        assert!(fixtures(&stage).is_empty());
        // ---- the Holding devices window, on its Fixtures tab ----
        stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new(("cam_branch", "cam_clamps")), true));
        let seen = stage.settle().unwrap();
        let seen = click(&mut stage, &seen, "Fixtures  0");
        assert!(names(&seen).iter().any(|n| n == "Add fixture from a file..."), "{:?}", names(&seen));
        // the button asks for a file
        stage.app.walk_asked();
        let seen = click(&mut stage, &seen, "Add fixture from a file...");
        assert_eq!(stage.app.walk_asked(), vec!["a file dialog".to_string()]);
        assert!(fixtures(&stage).is_empty());
        let _ = seen;
        // ---- a file that is no model is refused, and says why; nothing is put on the job ----
        stage.app.walk_fixture_file(&dir.join("not a model.stl"));
        let said = stage.app.walk_said().1;
        assert!(said.contains("Could not read") && said.contains("as a fixture") && said.contains("This is not an STL file"), "{said}");
        assert!(fixtures(&stage).is_empty());
        stage.app.walk_never_mind();
        stage.settle().unwrap();
        // ---- the file chosen: the fixture stands centred under the stock, with the stock sitting on it ----
        stage.app.walk_fixture_file(&file);
        let seen = stage.settle().unwrap();
        let said = stage.app.walk_said();
        assert!(said.1.is_empty() && said.0.starts_with("Read railed plate.stl as a fixture: 300.0 x 200.0 x 24.0 mm, 24 triangles"), "{:?}", said);
        let job = stage.app.walk_job().unwrap().clone();
        let on = fixtures(&stage);
        assert_eq!(on.len(), 1);
        let c = &on[0];
        assert!(c.name == "railed plate" && c.shape.is_some() && c.size == [300.0, 200.0], "{:?}", c);
        let (slo, shi) = job.stock_box.expect("the stock");
        let (lo, hi) = c.span(job.top);
        assert!((lo[0] + hi[0] - slo[0] - shi[0]).abs() < 1e-6 && (lo[1] + hi[1] - slo[1] - shi[1]).abs() < 1e-6, "{:?} {:?} under {:?} {:?}", lo, hi, slo, shi);
        assert!((job.fixture_under_stock(c).expect("under the stock") - slo[2]).abs() < 1e-6 && !job.clamp_in_stock(c));
        // the viewer has its shape to draw, and the tab counts it
        assert_eq!(stage.app.walk_fixture_shapes(), 1);
        assert!(names(&seen).iter().any(|n| n == "Fixtures  1") && names(&seen).iter().any(|n| n == "Turn"), "{:?}", names(&seen));
        // ---- a quarter turn: about its middle, and the stock still sits on it ----
        let seen = click(&mut stage, &seen, "Turn");
        let job = stage.app.walk_job().unwrap().clone();
        let turned = fixtures(&stage).remove(0);
        let (tlo, thi) = turned.span(job.top);
        assert!(turned.size == [200.0, 300.0] && turned.shape.as_ref().is_some_and(|s| s.turn == 1), "{:?}", turned);
        assert!((tlo[0] + thi[0] - lo[0] - hi[0]).abs() < 1e-6 && (tlo[1] + thi[1] - lo[1] - hi[1]).abs() < 1e-6);
        assert!(!job.clamp_in_stock(&turned) && stage.app.walk_fixture_shapes() == 1);
        // (a step that can be taken back, and put back)
        assert!(stage.app.walk_undo(false));
        assert_eq!(fixtures(&stage).remove(0).shape.map(|s| s.turn), Some(0));
        assert!(stage.app.walk_undo(true));
        assert_eq!(fixtures(&stage).remove(0).shape.map(|s| s.turn), Some(1));
        let seen = { let _ = seen; stage.settle().unwrap() };
        // ---- kept in the library: with its model, as a file in the folder given for them ----
        assert!(stage.app.walk_held().is_empty(), "{:?}", stage.app.walk_held());
        let seen = click(&mut stage, &seen, "Keep");
        assert_eq!(stage.app.walk_held(), vec!["railed plate | 200 x 300 x 24 mm | from a model file".to_string()]);
        let kept: Vec<PathBuf> = std::fs::read_dir(dir.join("library")).map(|d| d.flatten().map(|e| e.path()).collect()).unwrap_or_default();
        assert!(kept.len() == 1 && kept[0].extension().is_some_and(|e| e == "stl") && std::fs::metadata(&kept[0]).unwrap().len() == 84 + 24 * 50, "{:?}", kept);
        // ---- taken off the job, and put back from the library: the same shape, turned as it was kept ----
        let seen = click(&mut stage, &seen, "Delete");
        assert!(fixtures(&stage).is_empty() && stage.app.walk_fixture_shapes() == 0);
        let seen = click(&mut stage, &seen, "From library");
        let seen = click(&mut stage, &seen, "Your own");
        click(&mut stage, &seen, "railed plate");
        let back = fixtures(&stage);
        assert_eq!(back.len(), 1, "{:?}", stage.app.walk_said());
        assert!(back[0].shape.is_some() && back[0].size == [200.0, 300.0] && back[0].shape.as_ref().is_some_and(|s| s.turn == 1 && s.triangles() == 24), "{:?}", back[0]);
        let job = stage.app.walk_job().unwrap().clone();
        assert!((job.fixture_under_stock(&back[0]).unwrap() - slo[2]).abs() < 1e-6);
        assert_eq!(stage.app.walk_fixture_shapes(), 1);
        // ---- and its model gone from the folder: the program says so, and puts nothing on the job ----
        std::fs::remove_file(&kept[0]).unwrap();
        let seen = stage.settle().unwrap();
        let seen = click(&mut stage, &seen, "From library");
        let seen = click(&mut stage, &seen, "Your own");
        click(&mut stage, &seen, "railed plate");
        assert_eq!(fixtures(&stage).len(), 1);
        assert!(stage.app.walk_said().1.contains("Its model is no longer in BiCAM's own folder"), "{:?}", stage.app.walk_said());
    }

    /// The zero put on a fixture read from a model file, by a click on the fixture in the viewer: it is then the
    /// fixture's own. It stays on the fixture when the fixture is turned, is kept with the fixture in the
    /// library, and comes back with it onto the job.
    #[test]
    fn the_zero_is_put_on_a_fixture_by_a_click_and_stays_on_it() {
        use bicam::cam::fixture::Solid;
        use bicam::cam::{OriginXY, ZeroZ};
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let dir = scratch("fixture-zero");
        let block = |lo: [f32; 3], hi: [f32; 3]| -> Vec<[[f32; 3]; 3]> {
            let p = |i: usize| [if i & 1 == 0 { lo[0] } else { hi[0] }, if i & 2 == 0 { lo[1] } else { hi[1] }, if i & 4 == 0 { lo[2] } else { hi[2] }];
            [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]].iter().flat_map(|q| [[p(q[0]), p(q[1]), p(q[2])], [p(q[0]), p(q[2]), p(q[3])]]).collect()
        };
        // a plate 300 x 200 x 12 with a rail 10 wide standing 12 mm up along its left side
        let mut tris = block([0.0, 0.0, 0.0], [300.0, 200.0, 12.0]);
        tris.extend(block([0.0, 0.0, 12.0], [10.0, 200.0, 24.0]));
        let file = dir.join("railed plate.stl");
        std::fs::write(&file, Solid::new(bicam::cam::mesh::Mesh { tris, face: Vec::new() }, "railed plate.stl").unwrap().stl()).unwrap();

        let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        stage.app.walk_fixtures_in(&dir.join("library"));
        stage.app.walk_fixture_file(&file);
        stage.settle().unwrap();
        let fixture = |stage: &Stage| -> (bicam::cam::Job, usize) {
            let job = stage.app.walk_job().unwrap().clone();
            let k = job.clamps.iter().position(|c| c.shape.is_some()).expect("the fixture");
            (job, k)
        };
        let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-6);
        let (job, k) = fixture(&stage);
        assert!(job.fixture_zero().is_none() && job.placement.origin != OriginXY::Fixture);
        let (lo, hi) = job.clamps[k].span(job.top);
        let stock_was = job.stock_box.unwrap();

        // ---- Placement: Click a face or feature, then a click on the top front left corner of the fixture's rail ----
        let pick = |stage: &mut Stage, at: [f64; 3]| {
            stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new(("cam_branch", "cam_place")), true));
            let seen = stage.settle().unwrap();
            click(stage, &seen, "Click a face or feature");
            // (the window out of the way of the viewer)
            stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new(("cam_branch", "cam_place")), false));
            stage.settle().unwrap();
            let on_screen = stage.app.walk_on_screen(at).expect("the viewer has drawn");
            assert!(egui::Rect::from_min_size(egui::Pos2::ZERO, SIZE).shrink(4.0).contains(on_screen), "{:?} is off the window", on_screen);
            // (the pointer rests there a moment first, as a hand does: what a click would take lights up)
            stage.frame(vec![egui::Event::PointerMoved(on_screen)]).unwrap();
            stage.frame(vec![egui::Event::PointerMoved(on_screen)]).unwrap();
            press(stage, on_screen);
            stage.settle().unwrap();
        };
        pick(&mut stage, [lo[0], lo[1], hi[2]]);
        let said = stage.app.walk_said().0;
        assert!(said.starts_with("X0 Y0 Z0 is now on the fixture railed plate, at the corner you clicked"), "{said}");
        let (job, k) = fixture(&stage);
        assert_eq!((job.placement.origin, job.placement.zero), (OriginXY::Fixture, ZeroZ::Fixture));
        // the part has been placed from it: that corner of the fixture is the zero, and the stock is as far from the
        // fixture as it was
        let (flo, fhi) = job.clamps[k].span(job.top);
        assert!(near(job.fixture_zero().unwrap().1, [0.0; 3]) && near([flo[0], flo[1], fhi[2]], [0.0; 3]), "{:?} {:?}", flo, fhi);
        let stock = job.stock_box.unwrap();
        assert!(near([stock.0[0] - flo[0], stock.0[1] - flo[1], stock.0[2] - flo[2]], [stock_was.0[0] - lo[0], stock_was.0[1] - lo[1], stock_was.0[2] - lo[2]]), "{:?}", stock);
        assert_eq!(job.zero_says(), ("On the fixture railed plate".to_string(), "On the fixture railed plate".to_string()));
        assert_eq!(job.clamps[k].shape.as_ref().unwrap().zero, Some([0.0, 0.0, 24.0]));

        // ---- the fixture turned a quarter turn, with its button: the zero is still on that corner of the rail,
        // and still the zero; the stock has moved instead ----
        stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new(("cam_branch", "cam_clamps")), true));
        let seen = stage.settle().unwrap();
        let seen = click(&mut stage, &seen, "Fixtures  1");
        click(&mut stage, &seen, "Turn");
        let seen = stage.settle().unwrap();
        let (job, k) = fixture(&stage);
        assert!(job.clamps[k].shape.as_ref().is_some_and(|s| s.turn == 1) && near(job.fixture_zero().unwrap().1, [0.0; 3]), "{:?}", job.fixture_zero());
        assert!(!near(job.stock_box.unwrap().0, stock.0));
        // (taken back: as it was)
        assert!(stage.app.walk_undo(false));
        let seen = { let _ = seen; stage.settle().unwrap() };
        let (job, _) = fixture(&stage);
        assert!(near(job.fixture_zero().unwrap().1, [0.0; 3]) && near(job.stock_box.unwrap().0, stock.0), "{:?}", job.stock_box);

        // ---- kept in the library with its zero; taken off the job, the zero stays where it is; put back from the
        // library, the zero is the fixture's again and the part is where it was from it ----
        let seen = click(&mut stage, &seen, "Keep");
        assert_eq!(stage.app.walk_held(), vec!["railed plate | 300 x 200 x 24 mm | from a model file, with X0 Y0 Z0 on it".to_string()]);
        let seen = click(&mut stage, &seen, "Delete");
        let job = stage.app.walk_job().unwrap().clone();
        assert!(job.clamps.iter().all(|c| c.shape.is_none()) && job.placement.origin == OriginXY::Picked && job.placement.zero == ZeroZ::Picked);
        assert!(near(job.stock_box.unwrap().0, stock.0), "{:?}", job.stock_box);
        let seen = click(&mut stage, &seen, "From library");
        let seen = click(&mut stage, &seen, "Your own");
        click(&mut stage, &seen, "railed plate");
        stage.settle().unwrap();
        let said = stage.app.walk_said();
        assert!(said.1.is_empty() && said.0.starts_with("Put \"railed plate\" on the job, and X0 Y0 Z0 on it as it was kept"), "{:?}", said);
        let (job, _) = fixture(&stage);
        assert_eq!((job.placement.origin, job.placement.zero), (OriginXY::Fixture, ZeroZ::Fixture));
        assert!(near(job.fixture_zero().unwrap().1, [0.0; 3]) && near(job.stock_box.unwrap().0, stock.0), "{:?} {:?}", job.fixture_zero(), job.stock_box);

        // ---- a click on a face of the fixture: the zero goes to the middle of that face, at its top ----
        stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new(("cam_branch", "cam_clamps")), false));
        stage.settle().unwrap();
        let (job, k) = fixture(&stage);
        let (flo, fhi) = job.clamps[k].span(job.top);
        // (on the plate's top face, near its front right corner, clear of the stock and of the rail)
        pick(&mut stage, [fhi[0] - 12.0, flo[1] + 12.0, flo[2] + 12.0]);
        let said = stage.app.walk_said().0;
        assert!(said.starts_with("X0 Y0 Z0 is now on the fixture railed plate, at the middle of the face you clicked"), "{said}");
        let (job, k) = fixture(&stage);
        assert_eq!(job.clamps[k].shape.as_ref().unwrap().zero, Some([150.0, 100.0, 12.0]));
        assert!(near(job.fixture_zero().unwrap().1, [0.0; 3]));
    }

    /// The same part at more than one station of a fixture: stations added in the Holding devices window, set out
    /// in rows, added by a click on the fixture, shown in the viewer, kept with the fixture, and in the program.
    #[test]
    fn a_fixture_is_given_stations_and_the_part_is_made_at_each() {
        use bicam::cam::fixture::Solid;
        use bicam::cam::{StationsBy, StationsOrder};
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let dir = scratch("fixture-stations");
        let block = |lo: [f32; 3], hi: [f32; 3]| -> Vec<[[f32; 3]; 3]> {
            let p = |i: usize| [if i & 1 == 0 { lo[0] } else { hi[0] }, if i & 2 == 0 { lo[1] } else { hi[1] }, if i & 4 == 0 { lo[2] } else { hi[2] }];
            [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]].iter().flat_map(|q| [[p(q[0]), p(q[1]), p(q[2])], [p(q[0]), p(q[2]), p(q[3])]]).collect()
        };
        // a long plate, 900 x 200 x 12
        let file = dir.join("long plate.stl");
        std::fs::write(&file, Solid::new(bicam::cam::mesh::Mesh { tris: block([0.0, 0.0, 0.0], [900.0, 200.0, 12.0]), face: Vec::new() }, "long plate.stl").unwrap().stl()).unwrap();

        let (mut stage, _) = started(Layout::Cam, &samples.join("plate.dxf"));
        stage.app.walk_fixtures_in(&dir.join("library"));
        stage.app.walk_fixture_file(&file);
        stage.settle().unwrap();
        let job = |stage: &Stage| stage.app.walk_job().unwrap().clone();
        let near = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6;
        assert_eq!((job(&stage).stations().len(), stage.app.walk_stations_shown()), (1, 0));
        let stock = job(&stage).stock_box.unwrap();
        let step = (stock.1[0] - stock.0[0] + 20.0).round();

        // ---- Holding devices > Fixtures: Add station, twice ----
        stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new(("cam_branch", "cam_clamps")), true));
        let seen = stage.settle().unwrap();
        let seen = click(&mut stage, &seen, "Fixtures  1");
        assert!(seen.controls.iter().any(|c| c.name == "Stations: 1"), "{:?}", names(&seen));
        // (with one station there is nothing to choose about how the others are reached)
        assert!(!seen.controls.iter().any(|c| c.name == "Tool by tool"));
        let seen = click(&mut stage, &seen, "Add station");
        let seen = click(&mut stage, &seen, "Add station");
        let across = job(&stage).stations();
        assert!(across.len() == 3 && near(across[1], [step, 0.0]) && near(across[2], [2.0 * step, 0.0]), "{:?}", across);
        for name in ["Stations: 3", "Station 2", "Station 3", "A work offset each", "One work offset, coordinates moved", "Tool by tool", "Part by part"] {
            assert!(seen.controls.iter().any(|c| c.name == name), "no “{name}”: {:?}", names(&seen));
        }
        // the viewer is given all three to draw the stock and its number at
        let seen = stage.settle().unwrap();
        assert_eq!(stage.app.walk_stations_shown(), 3);

        // ---- a toolpath: the program makes it at all three, each in its own work offset, and the viewer shows
        // the moves made in each offset where that station is on the table ----
        assert_eq!((job(&stage).stations_by, job(&stage).stations_order), (StationsBy::Offsets, StationsOrder::ByTool));
        assert_eq!(job(&stage).stations_posted().0.iter().map(|s| s.0).collect::<Vec<_>>(), [54, 55, 56]);
        let _ = seen;
        stage.app.walk_add_toolpath(bicam::cam::Op { chains: vec![0], depth: 2.0, ..bicam::cam::Op::new(bicam::cam::OpKind::Contour) });
        let seen = stage.settle().unwrap();
        let text = stage.app.walk_text().to_string();
        assert!(text.contains("( STATION 3 OF 3 - G56 )") && text.matches("( CONTOUR )").count() == 3 && text.contains("G55"), "{}", text);
        let wide = |stage: &Stage| stage.app.walk_cut_span().map_or(0.0, |(lo, hi)| hi[0] - lo[0]);
        let one = stock.1[0] - stock.0[0];
        assert!(wide(&stage) > 2.0 * step && wide(&stage) < 2.0 * step + one + 20.0, "the cuts are {} wide", wide(&stage));

        // ---- how they are reached, and in what order ----
        let seen = click(&mut stage, &seen, "One work offset, coordinates moved");
        click(&mut stage, &seen, "Part by part");
        assert_eq!((job(&stage).stations_by, job(&stage).stations_order), (StationsBy::Moved, StationsOrder::ByPart));
        assert_eq!(job(&stage).stations_posted().0.iter().map(|s| s.0).collect::<Vec<_>>(), [54, 54, 54]);
        let seen = stage.settle().unwrap();
        let text = stage.app.walk_text().to_string();
        assert!(text.contains("( STATION 3 OF 3 )") && text.matches("( CONTOUR )").count() == 3 && !text.contains("G55"), "{}", text);
        assert!(wide(&stage) > 2.0 * step && wide(&stage) < 2.0 * step + one + 20.0, "the cuts are {} wide", wide(&stage));

        // ---- In rows, Set out: two along X as the window first has it ----
        let seen = click(&mut stage, &seen, "Set out");
        assert_eq!(job(&stage).stations().len(), 2);
        let _ = seen;
        assert!(stage.app.walk_undo(false));
        let seen = stage.settle().unwrap();
        assert_eq!(job(&stage).stations().len(), 3);

        // ---- Only the first takes the others away, and Undo brings them back ----
        let seen = click(&mut stage, &seen, "Only the first");
        assert_eq!(job(&stage).stations().len(), 1);
        let _ = seen;
        assert!(stage.app.walk_undo(false));
        let seen = stage.settle().unwrap();
        assert_eq!(job(&stage).stations().len(), 3);

        // ---- Click on the fixture, then a click on a corner of the plate: a fourth station, its zero there ----
        let seen = click(&mut stage, &seen, "Click on the fixture");
        let _ = seen;
        // (the window out of the way of the viewer)
        stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new(("cam_branch", "cam_clamps")), false));
        stage.settle().unwrap();
        let j = job(&stage);
        let k = j.clamps.iter().position(|c| c.shape.is_some()).unwrap();
        let (_, hi) = j.clamps[k].span(j.top);
        let corner = [hi[0], hi[1], hi[2]];
        let on_screen = stage.app.walk_on_screen(corner).expect("the viewer has drawn");
        assert!(egui::Rect::from_min_size(egui::Pos2::ZERO, SIZE).shrink(4.0).contains(on_screen), "{:?} is off the window", on_screen);
        stage.frame(vec![egui::Event::PointerMoved(on_screen)]).unwrap();
        stage.frame(vec![egui::Event::PointerMoved(on_screen)]).unwrap();
        press(&mut stage, on_screen);
        stage.settle().unwrap();
        let across = job(&stage).stations();
        assert!(across.len() == 4 && near(across[3], [hi[0], hi[1]]), "{:?} {:?}", across, stage.app.walk_said());
        assert!(stage.app.walk_said().0.starts_with("Station 4 is X"), "{:?}", stage.app.walk_said());
        // one click, one station: another click on the fixture adds nothing
        press(&mut stage, on_screen);
        stage.settle().unwrap();
        assert_eq!(job(&stage).stations().len(), 4);

        // ---- the program: the toolpath is made at all four ----
        let text = stage.app.walk_text().to_string();
        assert!(text.contains("( STATION 4 OF 4 )") && text.matches("( CONTOUR )").count() == 4, "{}", text);

        // ---- kept with the fixture, and back with it from the library ----
        stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new(("cam_branch", "cam_clamps")), true));
        let seen = stage.settle().unwrap();
        let seen = click(&mut stage, &seen, "Keep");
        assert_eq!(stage.app.walk_held(), vec!["long plate | 900 x 200 x 12 mm | from a model file, 4 stations".to_string()]);
        let seen = click(&mut stage, &seen, "Delete");
        assert_eq!((job(&stage).stations().len(), job(&stage).clamps.iter().filter(|c| c.shape.is_some()).count()), (1, 0));
        let seen = click(&mut stage, &seen, "From library");
        let seen = click(&mut stage, &seen, "Your own");
        click(&mut stage, &seen, "long plate");
        stage.settle().unwrap();
        let back = job(&stage).stations();
        assert!(back.len() == 4 && (0..4).all(|n| near(back[n], across[n])), "{:?}", back);
    }

    /// The playback under the viewer runs for as long as the program does: the times it stands still (a dwell) are
    /// on its timeline, and the tool stands where it is through each. Before 2026-12-17 it counted the moves alone,
    /// and a program with three half-second dwells read 25.4 s on the toolbar and 23.9 s under the view. And the
    /// status bar of the CAM layout names the post the job's program is written by, not how the text is read.
    #[test]
    fn the_playback_counts_the_waits_and_the_status_bar_names_the_job_s_post() {
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let says = |seen: &Seen, what: &str| seen.said.iter().any(|t| t == what);
        let mut stage = Stage::new(Layout::Cam, &samples.join("citizen_m32_pin.nc"));
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        // ---- the post, by name: the one Machine in the list gives ----
        assert!(says(&seen, "Post: Citizen Cincom M32 (type V)") && !says(&seen, "Fanuc / Haas lathe"), "{:?}", seen.said);
        // ---- one time, on the toolbar and under the view ----
        let (total, waits, longest) = stage.app.walk_timeline();
        assert!(waits.len() == 3 && waits.iter().all(|w| (w.1 - 0.5).abs() < 1e-9) && (total - 25.4).abs() < 0.06, "{total} {waits:?}");
        assert!(says(&seen, "25.4s") && says(&seen, "0.0s / 25.4s"), "{:?}", seen.said);
        // ---- through a wait the tool stands still; through a move it moves ----
        let mut tool_at = |seconds: f64| {
            stage.app.walk_sim_to(seconds);
            stage.frame(Vec::new()).unwrap();
            stage.frame(Vec::new()).unwrap();
            stage.app.walk_tool_on_screen().expect("a run under way")
        };
        for (begins, lasts) in &waits {
            let (a, b) = (tool_at(begins + lasts * 0.1), tool_at(begins + lasts * 0.9));
            assert!((a - b).length() < 0.01, "the tool moved through the wait at {begins}: {a:?} {b:?}");
        }
        let (a, b) = (tool_at(longest.0 + longest.1 * 0.2), tool_at(longest.0 + longest.1 * 0.8));
        assert!((a - b).length() > 2.0, "the tool stood still through a move {longest:?}: {a:?} {b:?}");
        // (and the last moment of the program is the end of the timeline)
        let _ = tool_at(total - 0.01);

        // ---- the Machinist layout has no job to post: there the bar says how the text is read ----
        let mut stage = Stage::new(Layout::Machinist, &samples.join("citizen_m32_pin.nc"));
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        assert!(says(&seen, "Fanuc / Haas lathe") && !seen.said.iter().any(|t| t.starts_with("Post: ")), "{:?}", seen.said);
        // ---- and a mill job says its control ----
        let mut stage = Stage::new(Layout::Cam, &samples.join("avoid_example.bicam"));
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        assert!(says(&seen, "Post: Fanuc / Haas"), "{:?}", seen.said);
    }

    /// A job made again from a program leaves the program as it was opened until Post from the job is pressed, and
    /// says so where it is changed: in the box the button is in, once the job is no longer what the program says, and
    /// where the words of the post are chosen. Before 2026-12-17 a code changed there changed nothing to be seen and
    /// nothing said why: the note of it was among the checks, and a changed code did not count as a change at all.
    #[test]
    fn a_recreated_job_says_that_its_program_waits_to_be_posted() {
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let says = |seen: &Seen, what: &str| seen.said.iter().any(|t| t.starts_with(what));
        let count = |stage: &Stage, word: &str| stage.app.walk_text().matches(word).count();
        let (changed, words) = ("The job has been changed since. The program is still as it was opened", "The program in this tab is still the one that was opened.");
        let mut stage = Stage::new(Layout::Cam, &samples.join("citizen_m32_pin.nc"));
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        assert!(!says(&seen, changed), "as it was opened, nothing has changed: {:?}", seen.said);
        assert_eq!((count(&stage, "M52"), count(&stage, "M51")), (10, 0));
        // ---- a code changed: the program is as it was, and the box says what to press ----
        stage.app.walk_change_job(|j| j.turn.as_mut().unwrap().wording.coolant[0] = "M51".into());
        for _ in 0..6 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        assert!(says(&seen, changed), "{:?}", seen.said);
        assert_eq!((count(&stage, "M52"), count(&stage, "M51")), (10, 0), "the program that was opened is kept");
        // ---- where the words are chosen says so too ----
        stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new(("cam_branch", "turn_lathe")), true));
        for _ in 0..4 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        assert!(says(&seen, words), "{:?}", seen.said);
        // ---- changed back, it is as it was opened again ----
        stage.app.walk_change_job(|j| j.turn.as_mut().unwrap().wording.coolant[0] = "M52".into());
        for _ in 0..6 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        assert!(!says(&seen, changed) && says(&seen, words), "{:?}", seen.said);
        // ---- posted from the job, the program is the job's: neither is said, and a code changed is changed in it ----
        click(&mut stage, &seen, "Post from the job");
        for _ in 0..6 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        assert!(!says(&seen, changed) && !says(&seen, words), "{:?}", seen.said);
        let had = count(&stage, "M52");
        assert!(had > 0 && count(&stage, "M51") == 0);
        stage.app.walk_change_job(|j| j.turn.as_mut().unwrap().wording.coolant[0] = "M51".into());
        for _ in 0..6 {
            stage.frame(Vec::new()).unwrap();
        }
        stage.settle().unwrap();
        assert_eq!((count(&stage, "M52"), count(&stage, "M51")), (0, had));
    }

    /// A code typed into the words of the post, as it is typed in the window: before Post from the job the program
    /// that was opened is kept and the job has the new code; pressed after, the program is written with it. And
    /// typed after Post from the job, the program follows at once.
    #[test]
    fn a_code_typed_into_the_words_of_the_post_reaches_the_program() {
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let count = |stage: &Stage, word: &str| stage.app.walk_text().matches(word).count();
        let job_says = |stage: &Stage| stage.app.walk_job().and_then(|j| j.turn.as_ref()).map(|t| t.wording.coolant[0].clone()).expect("a lathe job");
        let field = |seen: &Seen| seen.controls.iter().find(|c| c.name == "Coolant on" && c.role == accesskit::Role::TextInput).map(|c| c.rect).expect("the field for the coolant's code");
        // (the field is brought clear of the head of the window, clicked at its end, and a figure typed after M52)
        let type_a_9 = |stage: &mut Stage| -> Seen {
            stage.ctx.data_mut(|d| d.insert_temp(egui::Id::new(("cam_branch", "turn_lathe")), true));
            for _ in 0..4 {
                stage.frame(Vec::new()).unwrap();
            }
            let seen = stage.settle().unwrap();
            let mut seen = find_and_click(stage, seen, "The words of this post");
            for _ in 0..40 {
                let at = field(&seen).center();
                if (420.0..860.0).contains(&at.y) {
                    break;
                }
                stage.frame(vec![egui::Event::PointerMoved(egui::pos2(at.x, 600.0))]).unwrap();
                stage.frame(vec![egui::Event::MouseWheel { unit: egui::MouseWheelUnit::Point, delta: egui::vec2(0.0, (600.0 - at.y).clamp(-200.0, 200.0)), modifiers: egui::Modifiers::default() }]).unwrap();
                seen = stage.settle().unwrap();
            }
            press(stage, field(&seen).right_center() - egui::vec2(8.0, 0.0));
            stage.frame(vec![egui::Event::Text("9".into())]).unwrap();
            for _ in 0..6 {
                stage.frame(Vec::new()).unwrap();
            }
            stage.settle().unwrap()
        };
        let open = || {
            let mut stage = Stage::new(Layout::Cam, &samples.join("citizen_m32_pin.nc"));
            for _ in 0..8 {
                stage.frame(Vec::new()).unwrap();
            }
            let seen = stage.settle().unwrap();
            (stage, seen)
        };
        // ---- typed first, posted after ----
        let (mut stage, _) = open();
        let seen = type_a_9(&mut stage);
        assert_eq!((job_says(&stage).as_str(), count(&stage, "M52"), count(&stage, "M529")), ("M529", 10, 0), "the job has it, the program that was opened is kept");
        // (the button for it is at the head of the window the code was typed in, as well as over the toolpaths,
        // where that window may be lying over it: this is the one pressed)
        // (the list of toolpaths is down the right of the screen, from 1150 across; the window is to the left of it)
        let buttons: Vec<egui::Pos2> = seen.controls.iter().filter(|c| c.name == "Post from the job").map(|c| c.rect.center()).collect();
        assert!(buttons.len() == 2 && buttons.iter().filter(|b| b.x < 1150.0).count() == 1, "{buttons:?}");
        let at = *buttons.iter().find(|b| b.x < 1150.0).unwrap();
        press(&mut stage, at);
        for _ in 0..6 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        assert!(count(&stage, "M529") > 0 && count(&stage, "M529") == count(&stage, "M52"), "posted, every one is the code typed: {} of {}", count(&stage, "M529"), count(&stage, "M52"));
        assert!(!seen.controls.iter().any(|c| c.name == "Post from the job"), "and both buttons are gone, with the box and the line");
        // ---- posted first, typed after ----
        let (mut stage, seen) = open();
        click(&mut stage, &seen, "Post from the job");
        for _ in 0..6 {
            stage.frame(Vec::new()).unwrap();
        }
        stage.settle().unwrap();
        let had = count(&stage, "M52");
        assert!(had > 0 && count(&stage, "M529") == 0);
        type_a_9(&mut stage);
        assert_eq!((job_says(&stage).as_str(), count(&stage, "M529")), ("M529", had), "the program follows the job at once");
    }

    /// The solid of a program that hands its part to the back spindle says nothing of rapid moves cutting into
    /// the bar: the tools at the back draw away behind the part, where there is nothing. Before 2026-12-17 it
    /// said three did, on the Citizen sample, as opened and as posted from its job.
    #[test]
    fn the_solid_of_a_part_handed_over_has_no_rapid_moves_in_the_bar() {
        let samples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples");
        let mut stage = Stage::new(Layout::Machinist, &samples.join("citizen_m32_pin.nc"));
        for _ in 0..8 {
            stage.frame(Vec::new()).unwrap();
        }
        stage.app.walk_show_solid();
        for _ in 0..400 {
            stage.frame(Vec::new()).unwrap();
        }
        let seen = stage.settle().unwrap();
        let (rapids, _, removed) = stage.app.walk_solid().expect("a solid of the bar");
        assert_eq!(rapids, 0, "{:?}", seen.said.iter().filter(|t| t.contains("rapid")).collect::<Vec<_>>());
        // (what is cut off the 80 mm of the part, the 4 mm hole 12 deep in its back with it: about 2.5 cm3)
        assert!((2.0..3.2).contains(&removed), "{removed} cm3");
    }
}
