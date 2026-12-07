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
}

/// What a frame showed, and what the program said was done in it.
#[derive(Default)]
struct Seen {
    controls: Vec<Control>,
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
        Self { ctx, app, time: 0.0 }
    }

    /// One frame, with what the pointer and the keys do in it. `Err` with the panic's words if it panicked.
    fn frame(&mut self, events: Vec<egui::Event>) -> Result<Seen, String> {
        let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, SIZE)), time: Some(self.time), predicted_dt: 1.0 / 60.0, focused: true, events, ..Default::default() };
        self.time += 1.0 / 60.0;
        let (ctx, app) = (&self.ctx, &mut self.app);
        let out = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| ctx.run(input, |ctx| app.frame(ctx)))).map_err(|e| {
            let said = e.downcast_ref::<String>().cloned().or_else(|| e.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default();
            let at = PANICKED.lock().map(|s| s.clone()).unwrap_or_default();
            if at.is_empty() { said } else { at }
        })?;
        Ok(Seen { controls: out.platform_output.accesskit_update.as_ref().map(controls).unwrap_or_default(), events: out.platform_output.events })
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
}
