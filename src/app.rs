//! Application shell: documents, menus, panels, dialogs and file handling.

use crate::editor::{self, EditorParams, EditorState, Palette};
use crate::gcode::interp::Options;
use crate::gcode::reference::{Dialect, CODES};
use crate::gcode::transform::{self, Geometry};
use crate::gcode::{analyze_with, Analysis, Checks, Severity};
use crate::icons::{Icon, IconButton, Pill};
use crate::preview::{format_duration, Preview};
use bicam::sender::{self, Flow, LogKind, Parity, PortConfig, Protocol, Sender, State};
use eframe::egui;
use egui::{Key, KeyboardShortcut, Modifiers, RichText};
use serde::{Deserialize, Serialize};
use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};
use std::path::{Path, PathBuf};

pub const MILL_SAMPLE: &str = include_str!("../samples/mill.nc");
pub const PRINT_SAMPLE: &str = include_str!("../samples/print.gcode");

const EXTENSIONS: &[&str] = &[
    "nc", "ngc", "gcode", "gco", "gc", "g", "tap", "cnc", "mpf", "eia", "min", "ncc", "txt",
];

#[derive(Serialize, Deserialize, Clone, Copy, PartialEq, Eq)]
pub enum Layout {
    /// CAM: operations on the left, viewer and code beside them.
    #[serde(alias = "Workbench")]
    Cam,
    /// Icon rail, large preview with position readout on top, code below.
    Machinist,
}

#[derive(Serialize, Deserialize, Clone)]
#[serde(default)]
pub struct Settings {
    pub port: PortConfig,
    pub layout: Layout,
    /// Whether the rail's side panel is open (Machinist layout).
    pub rail_open: bool,
    pub dialect: Dialect,
    pub rapid_rate: f64,
    pub font_size: f32,
    pub dark: bool,
    pub show_preview: bool,
    /// How fast a 3D mouse moves the view (1 is as it comes), and which of pan, zoom and turn go the other way.
    pub mouse3d_speed: f32,
    pub mouse3d_flip: [bool; 3],
    pub show_bottom: bool,
    /// Pick mill, lathe or printer from the program itself.
    pub auto_detect: bool,
    /// The milling controller to go back to when a milling program is detected.
    pub mill_dialect: Dialect,
    /// Leave a comment in the program for each transformation made to it.
    pub note_transforms: bool,
    /// The quick start guide has been shown once already.
    pub guide_seen: bool,
    /// Offer completions for codes as they are typed.
    pub predict: bool,
    /// Check that codes come in the right order and company.
    pub check_sequence: bool,
    /// Check the program against good machining practice.
    pub check_practice: bool,
    /// The user's tools, kept between sessions.
    pub library: Vec<bicam::stock::LibraryTool>,
    /// Codes the user has described themselves.
    pub custom_codes: Vec<bicam::gcode::reference::CustomCode>,
    pub recent: Vec<PathBuf>,
    /// The user's own speeds and feeds, used before the built-in rule.
    #[serde(default)]
    pub feed_rules: Vec<bicam::cam::output::FeedRule>,
    /// Posts the user has set up and named, to use on any job.
    #[serde(default)]
    pub posts: Vec<(String, bicam::cam::output::PostConfig, bicam::cam::output::PostEdit)>,
    /// Clamps, vises and fixtures kept by name, to put on any job.
    #[serde(default = "bicam::cam::HoldItem::starters")]
    pub holds: Vec<bicam::cam::HoldItem>,
    /// Which standard set the library of holding devices has been brought up to.
    #[serde(default)]
    pub holds_version: u32,
    /// Unsaved work is kept against a crash, and how many seconds go by between one keeping and the next.
    pub autosave: bool,
    pub autosave_secs: u32,
    /// What is done about newer versions of BiCAM when it starts (see `bicam::update`).
    pub updates: bicam::update::Mode,
    /// When BiCAM last looked for a newer version by itself, in seconds since 1970.
    pub update_checked: u64,
    /// The version of BiCAM that ran last, to say so once when it has changed.
    pub ran_version: String,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            dialect: Dialect::Generic,
            rapid_rate: 5000.0,
            font_size: 14.0,
            dark: true,
            show_preview: true,
            mouse3d_speed: 1.0,
            mouse3d_flip: [false; 3],
            show_bottom: true,
            auto_detect: true,
            mill_dialect: Dialect::Fanuc,
            note_transforms: true,
            guide_seen: false,
            predict: true,
            check_sequence: true,
            check_practice: true,
            library: bicam::stock::LibraryTool::starter_set(),
            custom_codes: Vec::new(),
            posts: Vec::new(),
            holds: bicam::cam::HoldItem::starters(),
            holds_version: 2,
            autosave: true,
            autosave_secs: 30,
            updates: bicam::update::Mode::Install,
            update_checked: 0,
            ran_version: String::new(),
            feed_rules: Vec::new(),
            recent: Vec::new(),
            port: PortConfig::default(),
            layout: Layout::Machinist,
            rail_open: false,
        }
    }
}

fn hash_str(s: &str) -> u64 {
    let mut h = DefaultHasher::new();
    s.hash(&mut h);
    h.finish()
}

/// Facts about a model: each a name ("Model", "Shape", "Holes") and the things said of it.
type ModelFacts = Vec<(String, Vec<String>)>;

/// Work out afresh what is known of the job's model, if the job has changed since it was last worked out:
/// its size, shape, volume and weight, its holes, how much is cut away, and the features found in it.
fn model_info_update(state: &mut CamState) {
    let job = &state.job;
    let key = hash_str(&format!(
        "{}|{}|{}|{:?}|{:?}|{}|{}|{}|{}|{:?}",
        job.source_mark,
        job.scale,
        job.material,
        job.stock,
        job.placement,
        job.geometry.chains.len(),
        job.geometry.holes.len(),
        job.clamps.len(),
        job.name,
        job.turn.as_ref().map(|t| (t.bar.to_bits(), t.face_stock.to_bits(), t.profile.len(), t.machine.stick_out.to_bits()))
    ));
    if state.model_info.as_ref().map(|m| m.0) == Some(key) {
        return;
    }
    let facts = bicam::cam::output::info_facts(job);
    // the features: found on a copy, since finding them in a 3D model adds their outlines to the drawing
    // (not for a model made again from a program: it is as fine as a grid, and every step of it would be found)
    let features = if job.turn.is_none() && !state.from_program && !(job.geometry.chains.is_empty() && job.geometry.model.is_none()) {
        let mut copy = job.clone();
        let (found, _) = bicam::cam::features::find(&mut copy);
        found.iter().map(|f| f.says()).collect()
    } else {
        Vec::new()
    };
    state.model_info = Some((key, facts, features));
}

/// What the Model window shows: the facts, each under its name, and the features found.
fn model_body(ui: &mut egui::Ui, info: Option<&(u64, ModelFacts, Vec<String>)>, model_only: bool) {
    let weak = ui.visuals().weak_text_color();
    let Some((_, facts, features)) = info else {
        ui.weak("Nothing is known of the model yet.");
        return;
    };
    egui::Grid::new("model_facts").num_columns(2).spacing([12.0, 4.0]).show(ui, |ui| {
        for (what, parts) in facts.iter().filter(|f| !model_only || matches!(f.0.as_str(), "Model" | "Shape" | "Holes" | "To cut away")) {
            ui.label(RichText::new(what).color(weak));
            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing.y = 1.0;
                for part in parts {
                    ui.add(egui::Label::new(part).wrap());
                }
            });
            ui.end_row();
        }
    });
    if !features.is_empty() {
        ui.add_space(6.0);
        ui.label(RichText::new(format!("FEATURES FOUND  ({})", features.len())).small().strong().color(weak));
        for f in features {
            ui.horizontal(|ui| {
                let (r, _) = ui.allocate_exact_size(egui::vec2(10.0, 14.0), egui::Sense::hover());
                ui.painter().circle_filled(r.center(), 3.0, weak);
                ui.add(egui::Label::new(f).wrap());
            });
        }
    }
}

struct Doc {
    id: u64,
    path: Option<PathBuf>,
    /// A job has been made, or tried for, from this program as it was opened.
    recreate_tried: bool,
    untitled: usize,
    text: String,
    crlf: bool,
    saved_hash: u64,
    dirty: bool,
    /// Bumped on every text change.
    rev: u64,
    analysis: Analysis,
    /// `(rev, dialect, rapid rate)` the analysis was computed for.
    analyzed: Option<(u64, Dialect, u64, u64, Checks, Option<[u64; 3]>, u64)>,
    analysis_rev: u64,
    /// The toolpaths found in the program, and the analysis they were found in.
    toolpaths: Option<(u64, bicam::gcode::detect::Detected)>,
    editor: EditorState,
    preview: Preview,
    matches: Vec<(usize, usize)>,
    matches_key: Option<(u64, String, bool)>,
    /// What kind of machine the text looks written for, and the revision that was judged.
    detected: Option<bicam::gcode::MachineKind>,
    detected_rev: u64,
    /// What the CAM job's own warnings were when they were last put into the Problems report.
    job_marked: Option<u64>,
    /// Text before each tool operation, newest last.
    tool_undo: Vec<String>,
    /// The program's units, and the text and kind of machine they were read for.
    units: Option<((u64, u8), bicam::gcode::units::Units)>,
    /// The CAM job this program is posted from, if it has one.
    cam: Option<Box<CamState>>,
    /// What was last kept of it against a crash: the text's revision and the job's. `None` with nothing kept.
    kept: Option<(u64, u64)>,
}

/// A CAM job open in a tab.
struct CamState {
    job: bicam::cam::Job,
    /// The operation whose settings are shown.
    sel: usize,
    /// What the job looked like when the program was last posted.
    posted: Option<u64>,
    notes: Vec<String>,
    /// Cut length and program lines of each operation, from the last post.
    summary: Vec<Option<(f64, usize)>>,
    /// What is shown under the tree for the chosen operation: 0 its parameters, 1 its geometry.
    tab: usize,
    /// The job's 3D model, shared with the viewer.
    model: Option<std::rc::Rc<bicam::cam::mesh::Mesh>>,
    /// The model's creases and rims, found once.
    model_edges: Option<std::rc::Rc<Vec<bicam::cam::mesh::Edge>>>,
    /// The drawing as a wireframe at the top of the stock, and the height it was made for.
    wires: Option<(u64, std::rc::Rc<Vec<(Vec<[f64; 3]>, bool)>>)>,
    /// A new file scale chosen but not yet applied (a value still being dragged).
    pending_scale: Option<f64>,
    /// The part changed size: fit the view to it again.
    refit: bool,
    /// The stock or placement was changed: place the part again once the value is settled.
    replace: bool,
    /// Something asked of the kept posts: 0 keep this job's under a name, 1 use one, 2 forget one.
    post_cmd: Option<(u8, String)>,
    post_name: String,
    /// The file the drawing came from: when it was last looked at, the time it then
    /// carried, the mark of its contents if they have changed since it was read,
    /// and what has been asked about it (1 reload it, 2 choose another, 3 never mind).
    file_checked: f64,
    file_time: Option<std::time::SystemTime>,
    file_changed: Option<u64>,
    file_cmd: Option<u8>,
    /// Clicks on the model pick faces for the selected toolpath; and the edges of those picked, for showing.
    pick_face: bool,
    /// Clicks on the model or the drawing set this setup's zero. What a click sets: 0 X Y and Z, 1 X and Y, 2 Z.
    /// And where on the face or outline clicked: 0 its middle, 1 its front left corner.
    pick_zero: bool,
    /// The fixture (by its place among the holding devices) that the next click on it gives a station to.
    pick_station: Option<usize>,
    /// Stations set out in rows: how many along X and along Y, and how far apart each way, mm.
    station_grid: (u32, u32, f64, f64),
    /// A click on a straight edge of the model turns the part so that the edge runs along X (1) or Y (2).
    pick_axis: u8,
    /// What came of the last turning of the axes, when it could not be done.
    axis_said: String,
    /// What became of a clamp that was typed into the stock.
    clamp_said: String,
    /// Something asked of the library of holding devices: 0 keep the job's device at this place in its list
    /// under this name, 1 put the library's item of this name on the job, 2 forget it.
    hold_cmd: Option<(u8, usize, String)>,
    /// The library's own window: whether it is open, which of vises, clamps and fixtures it shows, and what is being looked for.
    hold_lib_open: bool,
    /// Which of vises (1), clamps (0) and fixtures (2) the Holding devices window is showing.
    hold_tab: u8,
    hold_lib_tab: u8,
    hold_lib_find: String,
    zero_sets: u8,
    zero_where: u8,
    /// What a click on a face does: 0 gives it to the toolpath, 1 closes its holes, 2 takes it out of the model.
    face_action: u8,
    /// The model as it was before each change made to it here, newest last: the general Undo does not keep models.
    model_before: Vec<bicam::cam::mesh::Mesh>,
    face_marks: Vec<Vec<[f64; 3]>>,
    /// The steps the job has been through, for undo and redo, and when it was last looked at.
    history: bicam::cam::History,
    history_checked: f64,
    /// How many times the job has been changed since it was made or opened, and how many it had been when it
    /// was last saved as a job: for keeping it against a crash.
    changes: u64,
    changes_saved: u64,
    /// The .bicam file the job was last saved to or opened from. `None` until then: saving asks for one.
    job_path: Option<PathBuf>,
    /// The program as it was last posted, to tell one that has been changed by hand since.
    posted_text: u64,
    /// What optimising the feeds did, the last time the program was posted.
    feed_gain: Option<bicam::cam::feeds::Gain>,
    /// The job was made again from a program that was opened: the program is kept exactly as it was, and is
    /// not written afresh from the job, until that is asked for. With what there was to say of how it was made.
    from_program: bool,
    recreate_notes: Vec<String>,
    /// For a job made again from a program that works on more than one work offset or pallet: which of them
    /// each setup was made from (pallet, work offset, as the program's moves have them), and what the program
    /// cuts in each of its toolpaths. Empty otherwise.
    stations: Vec<(u8, u8)>,
    station_summaries: Vec<Vec<Option<(f64, usize)>>>,
    /// What each setup's toolpaths were when it was first looked at, as the program was opened.
    opened: Vec<Option<u64>>,
    /// The setup whose moves the viewer was last set to show.
    station_shown: Option<usize>,
    /// The job is to be let go of, leaving the program as it is.
    forget: bool,
    /// What was set up for a machine the job has been switched away from: its toolpaths and settings are kept,
    /// and come back when the job is switched to that machine again.
    kept_turn: Option<bicam::cam::turn::TurnJob>,
    kept_wire: Option<bicam::cam::wire::WireJob>,
    kept_torch: Vec<bicam::cam::torch::TorchJob>,
    /// What is known of the model or drawing the job is made from: the job it was worked out for, the
    /// facts (a name and what is said of it), and the features found in it.
    model_info: Option<(u64, ModelFacts, Vec<String>)>,
    /// Every collision found in the job and its program, from the last post; and the one being shown in the view.
    scan: bicam::cam::collide::Scan,
    show_hit: Option<usize>,
    /// The view is to be brought to this place.
    look_at: Option<[f64; 3]>,
}

/// What is typed into the Draw window.
struct DrawState {
    shape: usize,
    at: [f64; 2],
    size: [f64; 2],
    to: [f64; 2],
    corner: f64,
    diameter: f64,
    width: f64,
    sides: usize,
    turned: f64,
    count: usize,
    circle: f64,
    points: String,
    closed: bool,
    /// The outline chosen to change, and by how much.
    sel: usize,
    shift: [f64; 2],
    turn: f64,
    scale: f64,
    grow: f64,
    /// Drawing with the mouse: 0 off, 1 clicks place the shape, 2 clicks choose an outline.
    mouse: usize,
    /// The places clicked so far for the shape being drawn, and where the pointer is, as drawn.
    clicks: Vec<[f64; 2]>,
    hover: Option<[f64; 2]>,
    /// Clicks land on multiples of this. 0 for anywhere.
    snap: f64,
    /// Rounding and cutting off corners: the radius, or how far along each side.
    round: f64,
    cut_off: f64,
    /// How near two ends must be to be joined.
    join_within: f64,
    /// Nesting: the sheet, the spacing and how many of each part.
    nest: bicam::cam::nest::Nest,
    /// What the last change did, to say under the buttons.
    said: String,
    /// Lettering: what it says, how high, and whether a toolpath to engrave it is added with it
    /// (0 none, 1 flat, 2 onto the model), and how deep.
    text: String,
    text_height: f64,
    engrave: usize,
    engrave_depth: f64,
}

/// The tools of a mill job by number, for the viewer's list of tools and its picture. None for a lathe, a wire or
/// a torch; and none for a job made again from a program, which is kept as it was opened and has its own tools.
fn job_tools(c: &CamState) -> Option<std::collections::HashMap<u32, crate::preview::JobTool>> {
    use bicam::cam::OpKind;
    if c.from_program || c.job.turn.is_some() || c.job.wire.is_some() || c.job.torch.is_some() {
        return None;
    }
    let mut tools = std::collections::HashMap::new();
    for o in c.job.ops.iter().filter(|o| o.enabled && !matches!(o.kind, OpKind::Probe | OpKind::ToolSet)) {
        // (a number given to two tools: the first, as in the program's own list)
        tools.entry(o.tool).or_insert_with(|| crate::preview::JobTool {
            name: o.tool_name.clone(),
            shape: bicam::stock::ToolShape { corner: o.corner_radius, taper: o.taper, ..bicam::stock::ToolShape::new(o.diameter, o.tool_kind) },
            flute_len: o.flute_len,
            stickout: o.stickout,
            holder_dia: o.holder_dia,
            holder_len: o.holder_len,
        });
    }
    Some(tools)
}

/// A tool changed in the viewer's list of tools: changed in every toolpath of the job that has its number.
fn change_job_tool(job: &mut bicam::cam::Job, t: u32, change: &crate::preview::ToolChange) {
    use crate::preview::ToolChange;
    use bicam::cam::OpKind;
    for o in job.ops.iter_mut().filter(|o| o.tool == t && !matches!(o.kind, OpKind::Probe | OpKind::ToolSet)) {
        match change {
            ToolChange::Tool(tool) => o.take_tool(tool),
            ToolChange::Diameter(mm) => o.set_diameter(*mm),
            ToolChange::Kind(kind) => o.set_tool_kind(*kind),
            ToolChange::Flute(mm) => {
                o.flute_len = *mm;
                if o.stickout > 0.0 {
                    o.stickout = o.stickout.max(*mm);
                }
            }
            ToolChange::Stickout(mm) => o.stickout = mm.max(o.flute_len),
        }
    }
}

/// What the post says a toolpath leaves uncut to keep clear of a holding device, in short for its row: the
/// toolpath by its name and its place in the list.
/// (Before it: the post a job's program is written by, by name; none for a machine that has no choice of one.)
fn post_named(job: &bicam::cam::Job) -> Option<String> {
    match (&job.turn, &job.wire, &job.torch) {
        (Some(t), _, _) => Some(bicam::cam::turn::Wording::MAKES[t.wording.make()].to_string()),
        (None, None, None) => Some(job.post.control.name().to_string()),
        _ => None,
    }
}

fn left_uncut(notes: &[String], name: &str, k: usize) -> Option<String> {
    notes.iter().filter(|n| n.contains("to keep clear of")).find_map(|n| {
        // (a lathe, a wire or a torch says it in its own words)
        if n.starts_with(&format!("{}: ", name)) {
            return Some("PART LEFT UNCUT".to_string());
        }
        let rest = n.strip_prefix(&format!("Not cut: {} ({}): ", name, k + 1))?;
        Some(if rest.starts_with("lifts over") || rest.starts_with("goes round") { "STOCK LEFT UNCUT".to_string() } else { rest.split(", at ").next().unwrap_or(rest).to_uppercase() })
    })
}

/// What of a job's toolpaths does not agree with the drawing, or with each other's tools, as notes for the job.
fn against_drawing(job: &bicam::cam::Job) -> impl Iterator<Item = String> {
    let tools = bicam::cam::drawing::shared_numbers(job).into_iter().map(|n| format!("Tools: {}", n));
    bicam::cam::drawing::check(job).into_iter().map(|(_, n)| format!("Drawing: {}", n)).chain(tools)
}

/// Add the Draw window's shape to a job; lettering can bring the toolpath that engraves it.
fn draw_into(job: &mut bicam::cam::Job, d: &DrawState) {
    use bicam::cam::{Op, OpKind, Pattern, Side};
    let before = job.geometry.chains.len();
    job.draw(|g| draw_shape(g, d));
    let after = job.geometry.chains.len();
    if d.shape == 7 && d.engrave > 0 && after > before {
        let chains: Vec<usize> = (before..after).collect();
        let depth = d.engrave_depth.max(0.01);
        let said: String = d.text.lines().next().unwrap_or("").chars().take(18).collect();
        let tool = job.ops.iter().map(|o| o.tool).max().unwrap_or(0) + 1;
        let mut op = if d.engrave == 2 {
            Op { pattern: Pattern::Project, engrave: depth, diameter: 1.0, tool_name: "1 mm ball mill".into(), ..Op::new(OpKind::Surface) }
        } else {
            Op { side: Side::On, depth, step_down: depth, diameter: 0.5, tool_kind: bicam::stock::ToolKind::Engraver, tool_name: "60° engraving cutter".into(), feed: 300.0, plunge: 100.0, rpm: 10000.0, ..Op::new(OpKind::Contour) }
        };
        op.chains = chains;
        op.tool = tool;
        op.name = format!("Engrave {said}");
        job.ops.push(op);
    }
}

/// Add the shape the Draw window describes to a drawing.
fn draw_shape(g: &mut bicam::cam::Geometry, d: &DrawState) {
    match d.shape {
        0 => {
            g.add_rect(d.at, d.size, d.corner);
        }
        1 => {
            g.add_circle(d.at, d.diameter);
        }
        2 => {
            g.add_slot(d.at, d.to, d.width);
        }
        3 => {
            g.add_polygon(d.at, d.sides, d.diameter, d.turned);
        }
        4 => {
            let pts: Vec<[f64; 2]> = d
                .points
                .split(';')
                .filter_map(|p| {
                    let mut n = p.split(|c: char| c.is_whitespace() || c == ',').filter(|w| !w.is_empty()).filter_map(|w| w.parse::<f64>().ok());
                    Some([n.next()?, n.next()?])
                })
                .collect();
            g.add_line(pts, d.closed);
        }
        5 => g.add_point(d.at),
        6 => g.add_bolt_circle(d.at, d.circle, d.count, d.diameter, d.turned),
        _ => {
            g.add_text(&d.text, d.at, d.text_height, d.turned);
        }
    }
}

/// Fill in the shape's numbers from places clicked. Says whether there are enough of them to draw it.
fn draw_from_clicks(d: &mut DrawState, pts: &[[f64; 2]]) -> bool {
    let Some(a) = pts.first().copied() else { return false };
    let b = pts.get(1).copied();
    let far = b.map_or(0.0, |b| (b[0] - a[0]).hypot(b[1] - a[1]));
    let angle = b.map_or(0.0, |b| (b[1] - a[1]).atan2(b[0] - a[0]).to_degrees());
    let round = |v: f64| (v * 1000.0).round() / 1000.0;
    match d.shape {
        // corner to opposite corner
        0 => {
            let Some(b) = b else { return false };
            d.at = [a[0].min(b[0]), a[1].min(b[1])];
            d.size = [(b[0] - a[0]).abs(), (b[1] - a[1]).abs()];
            d.size[0] > 1e-6 && d.size[1] > 1e-6
        }
        // centre, then a place on the rim
        1 => {
            d.at = a;
            d.diameter = round(2.0 * far);
            b.is_some() && far > 1e-6
        }
        // the middle of one end, then of the other
        2 => {
            d.at = a;
            if let Some(b) = b {
                d.to = b;
            }
            b.is_some() && far > 1e-6
        }
        // centre, then the middle of a flat
        3 => {
            d.at = a;
            d.diameter = round(2.0 * far);
            d.turned = round(angle);
            b.is_some() && far > 1e-6
        }
        // every click a point: ended from the window
        4 => {
            d.points = pts.iter().map(|q| format!("{} {}", round(q[0]), round(q[1]))).collect::<Vec<_>>().join("; ");
            false
        }
        5 => {
            d.at = a;
            true
        }
        // lettering: where it starts
        7 => {
            d.at = a;
            true
        }
        // centre, then where the first hole goes
        _ => {
            d.at = a;
            d.circle = round(2.0 * far);
            d.turned = round(angle);
            b.is_some() && far > 1e-6
        }
    }
}

impl Default for DrawState {
    fn default() -> Self {
        Self { shape: 0, at: [0.0, 0.0], size: [100.0, 60.0], to: [30.0, 0.0], corner: 0.0, diameter: 10.0, width: 8.0, sides: 6, turned: 0.0, count: 6, circle: 40.0, points: "0 0; 50 0; 50 30".into(), closed: false, sel: 0, shift: [10.0, 0.0], turn: 90.0, scale: 2.0, grow: 2.0, mouse: 0, clicks: Vec::new(), hover: None, snap: 1.0, round: 3.0, cut_off: 2.0, join_within: 0.01, said: String::new(), text: "PART 1".into(), text_height: 6.0, engrave: 1, engrave_depth: 0.2, nest: Default::default() }
    }
}

impl CamState {
    /// A job made again from a program that was opened, and changed since: the program in the tab is no
    /// longer what the job would post, and stays as it was opened until Post from the job is pressed.
    fn changed_since(&self) -> bool {
        match (self.from_program, self.opened.get(self.job.active).copied().flatten(), self.posted) {
            (true, Some(opened), Some(now)) => opened != now,
            _ => false,
        }
    }

    /// Turns the job into one for another machine, putting away what was set up for the one it is leaving and
    /// bringing back what was set up for the one it is going to, if it has been on it before. Says whether
    /// anything changed (the machine it is on already changes nothing).
    fn switch_to(&mut self, to: Machine) -> bool {
        let now = match (&self.job.turn, &self.job.wire, &self.job.torch) {
            (Some(_), _, _) => Machine::Lathe,
            (_, Some(_), _) => Machine::Wire,
            (_, _, Some(t)) => Machine::Torch(t.kind),
            _ => Machine::Mill,
        };
        if now == to {
            return false;
        }
        self.put_away();
        match to {
            Machine::Mill => {}
            Machine::Lathe => {
                let job = &self.job;
                // the lathe work as it was left, if the job has been a lathe job before
                let turn = self.kept_turn.take().unwrap_or_else(|| {
                    let mut t = bicam::cam::turn::TurnJob::default();
                    // from the drawing or model as it came in, not as placed for milling
                    let source = job.lathe_source();
                    // (a model that is round about Y or Z lies along that axis: it is not spun about X)
                    if let Some(axis) = source.model.as_ref().and_then(bicam::cam::turn::round_about) {
                        t.axis = axis;
                    }
                    t.rebuild(&source);
                    t
                });
                self.job.turn = Some(turn);
            }
            Machine::Wire => self.job.wire = Some(self.kept_wire.take().unwrap_or_default()),
            Machine::Torch(kind) => {
                let kept = self.kept_torch.iter().position(|t| t.kind == kind).map(|k| self.kept_torch.remove(k));
                self.job.torch = Some(kept.unwrap_or_else(|| bicam::cam::torch::TorchJob::new(kind)));
            }
        }
        true
    }

    /// Puts away what is set up for the machine the job is on now (a lathe's toolpaths, a wire's or a cutting
    /// head's settings), so that switching machines loses nothing: it comes back when the job is switched to
    /// that machine again. What is left is a milling job.
    fn put_away(&mut self) {
        if let Some(t) = self.job.turn.take() {
            self.kept_turn = Some(t);
        }
        if let Some(w) = self.job.wire.take() {
            self.kept_wire = Some(w);
        }
        if let Some(t) = self.job.torch.take() {
            self.kept_torch.retain(|k| k.kind != t.kind);
            self.kept_torch.push(t);
        }
    }

    fn new(job: bicam::cam::Job) -> Box<Self> {
        let mut job = job;
        // where the part sits and what it is cut from, worked out from the job's own settings
        job.place();
        job.store_setup();
        let mut state = Box::new(Self { job, sel: 0, from_program: false, recreate_notes: Vec::new(), stations: Vec::new(), station_summaries: Vec::new(), opened: Vec::new(), station_shown: None, forget: false, kept_turn: None, kept_wire: None, kept_torch: Vec::new(), model_info: None, scan: Default::default(), show_hit: None, look_at: None, pick_zero: false, pick_station: None, station_grid: (2, 1, 0.0, 0.0), pick_axis: 0, axis_said: String::new(), clamp_said: String::new(), hold_cmd: None, hold_lib_open: false, hold_tab: 1, hold_lib_tab: 1, hold_lib_find: String::new(), zero_sets: 0, zero_where: 0, posted: None, notes: Vec::new(), summary: Vec::new(), tab: 0, model: None, model_edges: None, wires: None, pending_scale: None, refit: false, replace: false, post_cmd: None, post_name: String::new(), feed_gain: None, history: Default::default(), history_checked: 0.0, changes: 0, changes_saved: 0, job_path: None, posted_text: 0, file_checked: -10.0, file_time: None, file_changed: None, file_cmd: None, pick_face: false, face_action: 0, model_before: Vec::new(), face_marks: Vec::new() });
        state.placed();
        state
    }

    /// Back one change to the job, or forward again. The view stays where it is.
    fn undo(&mut self, forward: bool) -> bool {
        let done = if forward { self.history.redo(&mut self.job) } else { self.history.undo(&mut self.job) };
        if done {
            self.changes += 1;
            self.placed();
            self.refit = false;
        }
        done
    }

    /// The part has been placed afresh: everything worked out from where it was is stale.
    fn placed(&mut self) {
        self.model = self.job.geometry.model.clone().map(std::rc::Rc::new);
        self.model_edges = self.model.as_ref().map(|m| std::rc::Rc::new(m.feature_edges(28.0)));
        self.wires = None;
        self.posted = None;
        self.refit = true;
        self.sel = self.sel.min(self.job.ops.len().saturating_sub(1));
    }
}

impl Doc {
    fn new(id: u64, untitled: usize, text: String, path: Option<PathBuf>) -> Self {
        let crlf = text.contains("\r\n");
        let text = if crlf { text.replace("\r\n", "\n") } else { text };
        Self {
            id,
            path,
            untitled,
            saved_hash: hash_str(&text),
            text,
            crlf,
            dirty: false,
            rev: 0,
            analysis: Analysis::default(),
            analyzed: None,
            analysis_rev: 0,
            recreate_tried: false,
            toolpaths: None,
            editor: EditorState::default(),
            preview: Preview::default(),
            matches: Vec::new(),
            matches_key: None,
            tool_undo: Vec::new(),
            units: None,
            cam: None,
            kept: None,
            detected: None,
            detected_rev: u64::MAX,
            job_marked: None,
        }
    }

    fn name(&self) -> String {
        match &self.path {
            Some(p) => p.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default(),
            None => format!("untitled-{}", self.untitled),
        }
    }

    fn touch(&mut self) {
        self.rev += 1;
        self.dirty = hash_str(&self.text) != self.saved_hash;
    }

    /// The job the program is posted from. (A job made again from a program that was opened is not one: the
    /// program stands as it was opened, and the job can be made from it again.)
    fn posting_job(&self) -> Option<&CamState> {
        self.cam.as_deref().filter(|c| !c.from_program)
    }

    /// The job has changes that were never saved as a job.
    fn job_unsaved(&self) -> bool {
        self.posting_job().is_some_and(|c| c.changes != c.changes_saved || (c.job_path.is_none() && self.dirty))
    }

    /// The program has changes that are in no file, and that its job would not bring back: there is no job, the
    /// program has been changed by hand since it was posted, or it was saved and the file is now out of date.
    fn program_unsaved(&self) -> bool {
        self.dirty && self.posting_job().is_none_or(|c| self.path.is_some() || (!self.text.is_empty() && hash_str(&self.text) != c.posted_text))
    }

    /// Closing it would lose something.
    fn unsaved(&self) -> bool {
        self.job_unsaved() || self.program_unsaved()
    }

    /// What would be lost by closing it, a line for each thing.
    fn would_lose(&self) -> Vec<String> {
        let mut out = Vec::new();
        if let (true, Some(c)) = (self.job_unsaved(), self.posting_job()) {
            let name = c.job_path.as_ref().and_then(|p| p.file_name()).map_or_else(|| c.job.name.clone(), |n| n.to_string_lossy().into_owned());
            out.push(format!("The job {}: its drawing, setup and toolpaths", name));
        }
        if self.program_unsaved() {
            out.push(if self.posting_job().is_some() && self.path.is_some() { format!("The program {}: the file is not the program as the job now has it", self.name()) } else { format!("The program {}", self.name()) });
        }
        out
    }

    /// Its name on its tab, with a star while what the layout saves with Ctrl+S is not saved: the job in the CAM
    /// layout, the program in the Machinist one.
    fn tab_name(&self, layout: Layout) -> String {
        let job = self.posting_job().filter(|_| layout == Layout::Cam);
        let name = job.and_then(|c| c.job_path.as_ref()).and_then(|p| p.file_name()).map_or_else(|| self.name(), |n| n.to_string_lossy().into_owned());
        let star = if job.is_some() { self.job_unsaved() } else { self.dirty };
        format!("{}{}", name, if star { " *" } else { "" })
    }

    /// What there is to keep against a crash: the text's revision and the job's, if either has changes that
    /// were never saved. `None` if there is nothing to lose.
    fn keep_key(&self) -> Option<(u64, u64)> {
        let job = self.posting_job();
        (self.dirty || job.is_some_and(|c| c.changes != c.changes_saved)).then(|| (self.rev, job.map_or(0, |c| c.changes)))
    }

    /// The program as it stands, with the job it is posted from, to be kept against a crash.
    fn to_keep(&self) -> bicam::recover::Kept {
        bicam::recover::Kept { name: self.name(), path: self.path.clone(), text: self.text.clone(), crlf: self.crlf, text_changed: self.dirty, job: self.posting_job().map(|c| c.job.clone()), when: bicam::recover::now() }
    }

    /// Replace the whole text as one undoable tool operation.
    fn apply(&mut self, new: String) -> bool {
        if new == self.text {
            return false;
        }
        self.tool_undo.push(std::mem::replace(&mut self.text, new));
        if self.tool_undo.len() > 30 {
            self.tool_undo.remove(0);
        }
        self.touch();
        true
    }

    /// The units the program is written in: read from it afresh when it has changed.
    fn units_now(&mut self, kind: bicam::gcode::units::Kind) -> &bicam::gcode::units::Units {
        let key = (self.rev, kind as u8);
        if self.units.as_ref().map(|u| u.0) != Some(key) {
            self.units = None;
        }
        &self.units.get_or_insert_with(|| (key, bicam::gcode::units::detect(&self.text, kind))).1
    }

    fn jump_to_line(&mut self, line: usize) {
        let c = editor::line_start_char(&self.text, line);
        self.editor.pending_cursor = Some((c, c));
        self.editor.scroll_to_line = Some(line);
    }

    fn ensure_analysis(&mut self, s: &Settings) {
        // the user's own codes change what the checker accepts
        let checks = Checks { sequence: s.check_sequence, practice: s.check_practice };
        // a CAM job is timed the way its own machine moves, when that is given
        let motion = self.cam.as_ref().map(|c| c.job.motion()).filter(|m| m.on);
        // (and with the same part at several stations, a work offset each, the moves made in each offset are
        // shown where that station is on the table: the program itself does not say where)
        let offsets: Vec<(u8, [f64; 2])> = self.cam.as_ref().filter(|c| c.job.stations_by == bicam::cam::StationsBy::Offsets && c.job.stations_on().is_some()).map_or(Vec::new(), |c| {
            c.job.stations_posted().0.iter().skip(1).map(|(wcs, at)| (((*wcs).clamp(54, 59) - 54) as u8, *at)).collect()
        });
        let key = (self.rev, s.dialect, s.rapid_rate.to_bits(), bicam::gcode::reference::custom_rev(), checks, motion.map(|m| [m.accel.to_bits(), m.rapid.to_bits(), m.corner.to_bits()]), if offsets.is_empty() { 0 } else { hash_str(&format!("{:?}", offsets)) });
        if self.analyzed != Some(key) {
            let had_motion = !self.analysis.segments.is_empty();
            self.analysis = analyze_with(&self.text, &Options { dialect: s.dialect, rapid_rate: s.rapid_rate }, checks);
            if let Some(m) = motion {
                bicam::gcode::timing::apply(&mut self.analysis, &m);
            }
            if !offsets.is_empty() {
                for s in self.analysis.segments.iter_mut() {
                    if let Some((_, at)) = offsets.iter().find(|o| o.0 == s.wcs) {
                        s.from = [s.from[0] + at[0], s.from[1] + at[1], s.from[2]];
                        s.to = [s.to[0] + at[0], s.to[1] + at[1], s.to[2]];
                    }
                }
                // (what is fitted in the view takes the other stations in)
                let (least, most) = ([0, 1].map(|a| offsets.iter().map(|o| o.1[a]).fold(0.0, f64::min)), [0, 1].map(|a| offsets.iter().map(|o| o.1[a]).fold(0.0, f64::max)));
                for bounds in [&mut self.analysis.stats.bounds, &mut self.analysis.stats.cut_bounds] {
                    if let Some((lo, hi)) = bounds.as_mut() {
                        for a in 0..2 {
                            lo[a] += least[a];
                            hi[a] += most[a];
                        }
                    }
                }
            }
            self.analyzed = Some(key);
            self.analysis_rev += 1;
            self.preview.bar_hint = bicam::stock::guess_bar_diameter(&self.analysis.lines, &self.text);
            self.preview.tool_notes = bicam::stock::tool_descriptions(&self.analysis.lines, &self.text, s.dialect.is_lathe());
            self.preview.tool_hints = if s.dialect.is_lathe() {
                bicam::stock::guess_lathe_tools(&self.analysis.lines, &self.text)
            } else {
                bicam::stock::guess_tools(&self.analysis.lines, &self.text)
            };
            if !had_motion && !self.analysis.segments.is_empty() {
                self.preview.request_fit();
            }
            // (the job's warnings were in the old list: they are put into the new one below)
            self.job_marked = None;
        }
        // ---- what the CAM job has to say goes into the same report as what the checker found in the program:
        // collisions as errors, toolpaths in the wrong order as warnings, the rest as notes ----
        const FROM_JOB: [&str; 6] = ["Collision: ", "Order: ", "Not cut: ", "Drawing: ", "Tools: ", "Job: "];
        let said: Vec<bicam::gcode::Diagnostic> = match &self.cam {
            Some(c) => {
                let mut out = Vec::new();
                for h in &c.scan.hits {
                    out.push(bicam::gcode::Diagnostic { line: h.line.unwrap_or(0), start: 0, end: if h.line.is_some() { usize::MAX } else { 0 }, severity: Severity::Error, message: format!("Collision: {}", h.says()) });
                }
                // (what the machine's check found and is an error above is not said again as a note)
                for n in c.notes.iter().filter(|n| !n.strip_prefix("Machine: ").is_some_and(|rest| bicam::cam::collide::machine_told(rest, &c.scan.hits))) {
                    let (severity, message) = if n.starts_with("Order: ") {
                        // (a tool fetched twice is a saving to be had, not a fault)
                        (if n.contains("save the tool changes") { Severity::Info } else { Severity::Warning }, n.clone())
                    } else if n.starts_with("Drawing: ") || n.starts_with("Tools: ") {
                        // (a toolpath that does not cut what is drawn, or one tool number for two tools)
                        (Severity::Warning, n.clone())
                    } else if n.starts_with("Not cut: ") {
                        // (a hole or some stock left for a holding device that is in the way)
                        (Severity::Warning, n.clone())
                    } else if n.contains("to keep clear of") || n.contains("left out") || n.contains("would hit") || n.contains("cannot") || n.contains("not in the program") {
                        (Severity::Warning, format!("Job: {}", n))
                    } else {
                        (Severity::Info, format!("Job: {}", n))
                    };
                    out.push(bicam::gcode::Diagnostic { line: 0, start: 0, end: 0, severity, message });
                }
                out
            }
            None => Vec::new(),
        };
        let mark = hash_str(&said.iter().map(|d| format!("{}|{}|{:?}\n", d.line, d.message, d.severity)).collect::<String>());
        if self.job_marked != Some(mark) {
            self.job_marked = Some(mark);
            self.analysis.diagnostics.retain(|d| !FROM_JOB.iter().any(|p| d.message.starts_with(p)));
            self.analysis.diagnostics.extend(said);
            self.analysis.diagnostics.sort_by(|a, b| (a.line, a.severity, a.start).cmp(&(b.line, b.severity, b.start)));
            self.analysis_rev += 1;
        }
    }

    fn ensure_matches(&mut self, query: &str, case: bool) {
        let key = (self.rev, query.to_string(), case);
        if self.matches_key.as_ref() == Some(&key) {
            return;
        }
        self.matches = find_chars(&self.text, query, case);
        self.matches_key = Some(key);
    }
}

/// Byte ranges of all matches.
fn find_bytes(text: &str, query: &str, case: bool) -> Vec<(usize, usize)> {
    if query.is_empty() {
        return Vec::new();
    }
    if case {
        text.match_indices(query).map(|(i, m)| (i, i + m.len())).collect()
    } else {
        // ASCII lower-casing keeps byte offsets identical
        let (t, q) = (text.to_ascii_lowercase(), query.to_ascii_lowercase());
        t.match_indices(&q).map(|(i, m)| (i, i + m.len())).collect()
    }
}

/// Char ranges of all matches.
fn find_chars(text: &str, query: &str, case: bool) -> Vec<(usize, usize)> {
    let bytes = find_bytes(text, query, case);
    if text.is_ascii() {
        return bytes;
    }
    let mut out = Vec::with_capacity(bytes.len());
    let mut it = text.char_indices().enumerate().peekable();
    let mut to_char = |b: usize| -> usize {
        while let Some((ci, (bi, _))) = it.peek() {
            if *bi >= b {
                return *ci;
            }
            it.next();
        }
        text.chars().count()
    };
    for (a, b) in bytes {
        let ca = to_char(a);
        out.push((ca, ca + text[a..b].chars().count()));
    }
    out
}

#[derive(Default)]
struct FindState {
    open: bool,
    replace: bool,
    query: String,
    replacement: String,
    case: bool,
    focus: bool,
}

#[derive(Clone, Copy, PartialEq)]
enum BottomTab {
    Problems,
    /// The toolpaths found in the program, and what each does.
    Paths,
    Stats,
    State,
    Reference,
}

#[derive(Clone, PartialEq)]
enum Prompt {
    CloseTab(usize),
    Quit,
}

/// What the program on the left of the Compare window is compared with.
#[derive(Clone)]
enum CompareWith {
    /// Another program that is open: its tab.
    Tab(u64),
    /// A file read for the purpose, and its text as it was read.
    File(PathBuf, std::rc::Rc<str>),
}

/// The Compare window: two programs side by side, with the lines that differ marked.
#[derive(Default)]
struct CompareUi {
    open: bool,
    /// The program on the left: its tab.
    a: u64,
    with: Option<CompareWith>,
    ignore: bicam::gcode::compare::Ignore,
    /// What was last worked out, and what for: each program and its revision, and what was not counted.
    done: Option<((u64, u64, u64, u64, bicam::gcode::compare::Ignore), std::rc::Rc<bicam::gcode::compare::Compared>)>,
    /// The run of differences last gone to, and the row to bring into view.
    at: Option<usize>,
    scroll_to: Option<usize>,
}

#[derive(Clone)]
enum Action {
    New,
    Open,
    ImportDrawing,
    OpenJob,
    SaveJob,
    SaveJobAs,
    /// The program, whichever layout is up (in the CAM layout Save is the job).
    SaveProgram,
    SaveProgramAs,
    SetupSheet,
    CamDraw,
    CamFeatures,
    TemplateSave,
    TemplateLoad,
    /// Add a toolpath of this kind to the job.
    CamAdd(bicam::cam::OpKind),
    CamWire,
    CamTorch(bicam::cam::torch::TorchKind),
    /// Make the job lathe work, or milling again.
    CamLathe(bool),
    TurnAdd(bicam::cam::turn::TurnKind),
    OpenPath(PathBuf),
    Save,
    SaveAs,
    Close(usize),
    Quit,
    Find(bool),
    FindNext(bool),
    ReplaceOne,
    ReplaceAll,
    Goto,
    /// Open the Compare window on the program in front; and ask for a file to compare it with.
    Compare,
    CompareFile,
    ToggleComment,
    UndoTool,
    /// Attempt to fix one of the checker's messages (by its place in the list), or all that can be fixed.
    Fix(Option<usize>),
    Jump(usize),
    NextProblem,
    Guide,
    Insert(String),
    Sample(bool),
    Tool(Tool),
    Zoom(f32),
    SendWindow,
}

#[derive(Clone)]
enum Tool {
    Renumber(u32, u32),
    RemoveNumbers,
    StripComments,
    RemoveBlank,
    Uppercase,
    Spacing,
    Pad(bool),
    /// A coordinate change, optionally only within one work offset.
    Geometry(Geometry, Option<u8>),
    ScaleFeed(f64, Option<u8>),
    /// Call the right pallet after every tool change (true), or take those calls out again.
    RestatePallets(bool),
    /// Rewrite the work offset codes: from (or all), to.
    ChangeWcs(Option<u8>, u8),
    Units(bool),
    /// Write the units code at the top of a program that states neither: G21 (true) or G20.
    StateUnits(bool),
    /// Plane axes, angle in degrees, centre, work offset limit.
    Rotate((usize, usize), f64, [f64; 2], Option<u8>),
}

struct ToolDialog {
    renumber_open: bool,
    start: u32,
    step: u32,
    transform_open: bool,
    translate: [f64; 3],
    scale: f64,
    feed_pct: f64,
    rot_plane: usize,
    rot_angle: f64,
    /// Turn clockwise instead of counter-clockwise.
    rot_cw: bool,
    rot_center: [f64; 2],
    /// Which operation the Transform window is showing.
    op: usize,
    /// Limit the operation to one work offset.
    scope: Option<u8>,
    mirror_axis: usize,
    wcs_to: u8,
}

impl Default for ToolDialog {
    fn default() -> Self {
        Self {
            renumber_open: false,
            start: 10,
            step: 10,
            transform_open: false,
            translate: [0.0; 3],
            scale: 1.0,
            feed_pct: 100.0,
            rot_plane: 0,
            rot_angle: 90.0,
            rot_cw: false,
            rot_center: [0.0; 2],
            op: 0,
            scope: None,
            mirror_axis: 0,
            wcs_to: 1,
        }
    }
}

#[derive(Default)]
struct SendUi {
    open: bool,
    ports: Vec<String>,
    link: Option<Sender>,
    /// Document the running job came from, to highlight its lines.
    doc_id: Option<u64>,
    last_line: Option<usize>,
    confirm: bool,
    allow_errors: bool,
    manual: String,
    error: Option<String>,
}

/// What a file dialog came back with.
enum Picked {
    Open(Vec<PathBuf>),
    /// A file to compare the program in front with.
    CompareFile(PathBuf),
    /// Where to save the document at this tab.
    SaveAs(usize, PathBuf),
    ImportLibrary(PathBuf),
    ExportLibrary(PathBuf),
    Relink(PathBuf),
    /// A file of tool offsets written out by the machine.
    Offsets(PathBuf),
    LatheOffsets(PathBuf),
    SaveTemplate(PathBuf),
    LoadTemplate(PathBuf),
    /// A drawing to start a CAM job from.
    ImportDrawing(PathBuf),
    /// A model file to read a fixture from.
    FixtureFile(PathBuf),
    OpenJob(PathBuf),
    SaveJob(usize, PathBuf),
    /// Where to write the setup sheet of the job at this tab.
    SaveSheet(usize, PathBuf),
}

pub struct App {
    /// Set while the walk-through drives the program: nothing outside it is touched then. File dialogs are
    /// not shown, nothing is written to a file, and no machine is connected to; what was asked for is noted
    /// in `walk_asked` instead.
    walking: bool,
    walk_asked: Vec<String>,
    /// A file dialog that is open. It runs on its own thread: the window has
    /// to keep answering the desktop while it is up, or the desktop reports
    /// the program as not responding.
    picking: Option<std::sync::mpsc::Receiver<Option<Picked>>>,
    send: SendUi,
    settings: Settings,
    docs: Vec<Doc>,
    active: usize,
    next_id: u64,
    untitled: usize,
    find: FindState,
    goto: Option<String>,
    tools: ToolDialog,
    bottom_tab: BottomTab,
    ref_query: String,
    ref_all: bool,
    prompt: Option<Prompt>,
    allow_close: bool,
    error: Option<String>,
    status: Option<(String, f64)>,
    about: bool,
    library_open: bool,
    /// The speeds and feeds table: whether it is up, and the material it is showing.
    feeds_open: bool,
    feeds_material: usize,
    /// The Features window: whether it is up, what was found, and what there is to say about it.
    features_open: bool,
    features: Vec<bicam::cam::features::Feature>,
    features_notes: Vec<String>,
    /// The Draw window: whether it is up, and what is typed into it.
    draw_open: bool,
    draw: DrawState,
    /// The custom code being added or changed: which one (None for a new one) and its fields.
    custom_form: Option<(Option<usize>, bicam::gcode::reference::CustomCode)>,
    /// Save was pressed with something wrong, so the reason is shown.
    custom_form_tried: bool,
    /// Which kinds of problem the Problems panel lists: errors, warnings, notes.
    problem_filter: [bool; 3],
    /// The 3D mouse, if there is one: it is looked for all the time the program runs.
    mouse3d: crate::spacemouse::SpaceMouse,
    /// What the last attempt to fix everything did, for the Problems report.
    fix_report: Vec<String>,
    /// The Problems button flashes until this time, and the count that set it off.
    flash_until: f64,
    last_problem_count: Option<usize>,
    lib_selected: usize,
    lib_search: String,
    /// Which of the library's tools its table shows, and in what order.
    lib_filter: bicam::stock::ToolFilter,
    /// What the last import into the library brought: said in the library's window until it is dismissed.
    lib_imported: Option<Imported>,
    /// The last tool deleted from the library and where it was, for one undo.
    lib_deleted: Option<(usize, bicam::stock::LibraryTool)>,
    shortcuts: bool,
    guide_open: bool,
    guide_chapter: usize,
    guide_search: String,
    last_title: String,
    applied_dark: Option<bool>,
    /// Where unsaved work is kept against a crash. Not while the walk-through drives the program, unless it
    /// gives a folder for it.
    recovery: Option<bicam::recover::Store>,
    /// Where the models of fixtures kept in the library are: a folder of BiCAM's own, beside its settings.
    /// Not while the walk-through drives the program, unless it gives a folder for it.
    fixture_dir: Option<PathBuf>,
    /// What a session that ended without warning left behind and has not been restored or discarded, and
    /// whether the window that offers it is up.
    recovered: Vec<bicam::recover::Found>,
    recovered_open: bool,
    /// When unsaved work was last kept.
    kept_checked: f64,
    /// The Compare window: whether it is up, and what it is showing.
    compare: CompareUi,
    /// The picture of the window this run was started to take (`--shot`), if it was.
    shot: Option<Shot>,
    /// Looking for a newer version of BiCAM, and putting it in place.
    update: UpdateUi,
}

/// Updates: what a look for a newer version found, and what was done about it (see `bicam::update`).
#[derive(Default)]
struct UpdateUi {
    /// The window is up.
    open: bool,
    /// A look or a fetch going on in the background: what it will send when it is done.
    rx: Option<std::sync::mpsc::Receiver<UpdateMsg>>,
    /// What is going on: 0 nothing, 1 looking, 2 fetching.
    busy: u8,
    /// How much of the new version's file has come, and of how much.
    progress: std::sync::Arc<(std::sync::atomic::AtomicU64, std::sync::atomic::AtomicU64)>,
    /// What the last look found.
    found: Option<Result<bicam::update::Found, String>>,
    /// What came of putting a newer version in place.
    installed: Option<Result<bicam::update::Installed, String>>,
    /// Whether the start of this run has been seen to: the version noted, and a look begun if one is due.
    started: bool,
    /// The version that ran before this one, on the first run of a newer one.
    updated_from: Option<String>,
}

enum UpdateMsg {
    Found(Result<bicam::update::Found, String>),
    Installed(Result<bicam::update::Installed, String>),
}

/// What an import into the tool library brought, to say in its window and to take out again.
struct Imported {
    /// How many tools, and from where.
    said: String,
    /// What else is worth knowing: what was left out, and what to check.
    notes: Vec<String>,
    tools: Vec<bicam::stock::LibraryTool>,
}

/// A picture of the window, asked for with `--shot`: the program opens, draws itself, saves the picture and
/// closes. It is how the look of the window is checked where no one is at the screen to look.
pub struct Shot {
    /// Where the picture goes: a PNG.
    to: PathBuf,
    /// The layout to picture, where one is asked for: the one last used otherwise.
    layout: Option<Layout>,
    /// How far on the simulation is moved, in seconds, where that is asked for.
    sim: Option<f64>,
    /// The cut stock is shown as a solid.
    solid: bool,
    /// The Tool library window is open in the picture.
    library: bool,
    /// The Check for updates window is open in the picture, on a made-up newer version: a picture asks
    /// nothing of the internet.
    updates: bool,
    /// When the first frame was drawn, and whether the picture has been asked for.
    since: Option<f64>,
    asked: bool,
}

impl Shot {
    /// How long the window is given to draw itself before its picture is taken, in seconds: the program is
    /// checked and the cut stock worked out over its first frames.
    const WAIT: f64 = 1.5;

    pub fn new(to: PathBuf, layout: Option<Layout>, sim: Option<f64>, solid: bool, library: bool, updates: bool) -> Self {
        Self { to, layout, sim, solid, library, updates, since: None, asked: false }
    }
}

impl App {
    /// The program as it opens to have its picture taken (`--shot`). The settings are the user's own, so it
    /// looks as theirs does, but nothing of this run is kept: no settings, and no copies of unsaved work.
    pub fn for_a_picture(cc: &eframe::CreationContext<'_>, files: Vec<PathBuf>, shot: Shot) -> Self {
        let mut settings: Settings = cc.storage.and_then(|s| eframe::get_value(s, eframe::APP_KEY)).unwrap_or_default();
        if let Some(layout) = shot.layout {
            settings.layout = layout;
        }
        // (the guide does not open by itself: it would be in front of everything)
        settings.guide_seen = true;
        let mut app = Self::build(&cc.egui_ctx, settings, files, false);
        app.shot = Some(shot);
        app
    }

    /// One frame of having the window's picture taken: wait until the window has drawn itself, ask for the
    /// picture, and when it comes write it and close.
    fn take_shot(&mut self, ctx: &egui::Context) {
        let Some(shot) = self.shot.as_mut() else { return };
        ctx.request_repaint();
        let now = ctx.input(|i| i.time);
        let since = *shot.since.get_or_insert(now);
        let came = ctx.input(|i| {
            i.events.iter().find_map(|e| match e {
                egui::Event::Screenshot { image, .. } => Some(image.clone()),
                _ => None,
            })
        });
        if let Some(picture) = came {
            let [w, h] = picture.size;
            // (what is on the screen is what the colours are: nothing shows through a window)
            let bytes: Vec<u8> = picture.pixels.iter().flat_map(|p| [p.r(), p.g(), p.b(), 255]).collect();
            match image::save_buffer(&shot.to, &bytes, w as u32, h as u32, image::ColorType::Rgba8) {
                Ok(()) => println!("Saved a picture of the window, {} x {}, in {}", w, h, shot.to.display()),
                Err(e) => {
                    eprintln!("Could not save the picture in {}: {}", shot.to.display(), e);
                    std::process::exit(1);
                }
            }
            self.allow_close = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            return;
        }
        if shot.asked {
            return;
        }
        if let (true, Some(doc)) = (shot.solid, self.docs.get_mut(self.active)) {
            doc.preview.solid = true;
        }
        if shot.library {
            self.library_open = true;
        }
        if shot.updates && !self.update.open {
            self.update.open = true;
            self.update.found = Some(Ok(bicam::update::Found::Newer(bicam::update::Release {
                tag: "v9.9.9".to_string(),
                version: [9, 9, 9],
                title: "BiCAM 9.9.9".to_string(),
                notes: "(A made-up version, for the picture.)\n- Threads are cut in fewer passes\n- The post for the lathe writes its tool list first".to_string(),
                page: format!("{}/latest", bicam::update::Source::github().page),
                when: "2026-12-15".to_string(),
                assets: Vec::new(),
            })));
        }
        if let (Some(t), Some(doc)) = (shot.sim, self.docs.get_mut(self.active)) {
            doc.preview.sim_t = t;
        }
        if now - since > Shot::WAIT {
            shot.asked = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot);
        }
    }

    pub fn new(cc: &eframe::CreationContext<'_>, files: Vec<PathBuf>) -> Self {
        let settings: Settings = cc
            .storage
            .and_then(|s| eframe::get_value(s, eframe::APP_KEY))
            .unwrap_or_default();
        let mut app = Self::build(&cc.egui_ctx, settings, files, false);
        // unsaved work is kept in a folder of BiCAM's own, beside its settings: and what the last session left
        // there, if it ended without warning, is offered
        if let Some(dir) = eframe::storage_dir("bicam") {
            app.keep_in(&dir.join("recovery"), true);
            app.fixture_dir = Some(dir.join("fixtures"));
        }
        app
    }

    /// Read a fixture from a model file and stand it under the stock of the job in front.
    fn add_fixture_file(&mut self, path: &Path) {
        let ext = path.extension().map(|e| e.to_string_lossy().to_ascii_lowercase()).unwrap_or_default();
        let file = path.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
        let bytes = match std::fs::read(path) {
            Ok(bytes) => bytes,
            Err(e) => {
                self.error = Some(format!("Could not open {}:\n{}", path.display(), e));
                return;
            }
        };
        let shape = match bicam::cam::fixture::Solid::read(&ext, &bytes, &file) {
            Ok(shape) => shape,
            Err(why) => {
                self.error = Some(format!("Could not read {} as a fixture:\n{}", path.display(), why));
                return;
            }
        };
        let i = self.active.min(self.docs.len() - 1);
        let Some(cam) = self.docs[i].cam.as_mut() else { return };
        let (size, triangles) = (shape.size(), shape.triangles());
        let name = path.file_stem().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
        cam.job.add_fixture_model(&name, shape);
        cam.hold_tab = 2;
        cam.refit = true;
        cam.posted = None;
        self.status = Some((format!("Read {} as a fixture: {:.1} x {:.1} x {:.1} mm, {} triangles. It stands under the stock, with the stock sitting on it", file, size[0], size[1], size[2], triangles), 0.0));
    }

    /// Where in the library's folder a fixture's model is, by the name the library has for it. Only a name
    /// such as BiCAM gives these files is gone by: sixteen hex digits and .stl, and nothing that leads elsewhere.
    fn fixture_file(&self, name: &str) -> Option<PathBuf> {
        let stem = name.strip_suffix(".stl")?;
        if stem.len() != 16 || !stem.bytes().all(|b| b.is_ascii_hexdigit()) {
            return None;
        }
        self.fixture_dir.as_ref().map(|d| d.join(name))
    }

    /// Put the model of a fixture in the library's folder.
    fn keep_fixture_model(&self, name: &str, bytes: &[u8]) -> Result<(), String> {
        let path = self.fixture_file(name).ok_or("BiCAM has no folder of its own to keep it in")?;
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir).map_err(|e| format!("{}: {}", dir.display(), e))?;
        }
        // (the same model is the same file: there is nothing to write a second time)
        if std::fs::metadata(&path).is_ok_and(|m| m.len() == bytes.len() as u64) {
            return Ok(());
        }
        std::fs::write(&path, bytes).map_err(|e| format!("{}: {}", path.display(), e))
    }

    /// The shape of a fixture the library kept with its model.
    fn kept_fixture_model(&self, item: &bicam::cam::HoldItem) -> Result<bicam::cam::fixture::Solid, String> {
        let path = self.fixture_file(&item.model).ok_or("Its model is not one BiCAM kept")?;
        let bytes = std::fs::read(&path).map_err(|e| format!("Its model is no longer in BiCAM's own folder.\n{}: {}", path.display(), e))?;
        let mut shape = bicam::cam::fixture::Solid::kept(&bytes, &item.name)?;
        shape.turn = item.turn % 4;
        shape.stations = item.stations.iter().copied().filter(|s| s.iter().all(|v| v.is_finite())).take(bicam::cam::fixture::MOST_STATIONS - 1).collect();
        Ok(shape)
    }

    /// Unsaved work is kept under this folder from now on, and what was left in it is offered.
    fn keep_in(&mut self, root: &Path, background: bool) {
        if let Ok(store) = bicam::recover::Store::open(root, background) {
            self.recovered = store.left_behind();
            self.recovered_open = !self.recovered.is_empty();
            self.recovery = Some(store);
        }
    }

    /// Read a file to compare the program on the left of the Compare window with.
    fn compare_file(&mut self, path: &Path) {
        match std::fs::read(path) {
            Ok(bytes) => {
                let text = String::from_utf8_lossy(&bytes).replace("\r\n", "\n");
                self.compare.with = Some(CompareWith::File(path.to_path_buf(), text.into()));
                self.compare.open = true;
            }
            Err(e) => self.error = Some(format!("Could not open {}:\n{}", path.display(), e)),
        }
    }

    /// The Compare window: the program of one tab beside another's, or beside a file, line against line, with
    /// what was changed, added and removed marked. A click on a line goes to it in the editor.
    fn compare_window(&mut self, ctx: &egui::Context, actions: &mut Vec<Action>) {
        use bicam::gcode::compare::{self, Kind};
        if !self.compare.open || self.settings.layout != Layout::Machinist || self.docs.is_empty() {
            return;
        }
        // ---- what is compared: tabs that are still open, and not a program with itself ----
        if !self.docs.iter().any(|d| d.id == self.compare.a) {
            self.compare.a = self.docs[self.active.min(self.docs.len() - 1)].id;
        }
        let a_id = self.compare.a;
        if matches!(&self.compare.with, Some(CompareWith::Tab(id)) if *id == a_id || !self.docs.iter().any(|d| d.id == *id)) {
            self.compare.with = None;
        }
        if self.compare.with.is_none() {
            self.compare.with = self.docs.iter().find(|d| d.id != a_id).map(|d| CompareWith::Tab(d.id));
        }
        let tabs: Vec<(u64, String)> = self.docs.iter().map(|d| (d.id, d.name())).collect();
        let name_of = |id: u64| tabs.iter().find(|t| t.0 == id).map_or(String::new(), |t| t.1.clone());
        let a_name = name_of(a_id);
        let b_name = match &self.compare.with {
            Some(CompareWith::Tab(id)) => name_of(*id),
            Some(CompareWith::File(p, _)) => format!("{} (file)", p.file_name().map_or_else(|| p.display().to_string(), |n| n.to_string_lossy().into_owned())),
            None => String::new(),
        };
        // ---- worked out afresh when either program, or what is not counted, has changed ----
        {
            let a = self.docs.iter().find(|d| d.id == a_id);
            let b: Option<(u64, u64, &str)> = match &self.compare.with {
                Some(CompareWith::Tab(id)) => self.docs.iter().find(|d| d.id == *id).map(|d| (d.id, d.rev, d.text.as_str())),
                Some(CompareWith::File(_, text)) => Some((u64::MAX, hash_str(text), &**text)),
                None => None,
            };
            match (a, b) {
                (Some(a), Some((b_id, b_rev, b_text))) => {
                    let key = (a.id, a.rev, b_id, b_rev, self.compare.ignore);
                    if self.compare.done.as_ref().map(|d| d.0) != Some(key) {
                        self.compare.done = Some((key, std::rc::Rc::new(compare::compare(&a.text, b_text, self.compare.ignore))));
                        self.compare.at = None;
                    }
                }
                _ => self.compare.done = None,
            }
        }
        let done = self.compare.done.as_ref().map(|d| d.1.clone());
        let pal = Palette::new(self.settings.dark);
        let font = egui::FontId::monospace(self.settings.font_size);
        let mut open = true;
        let mut go: Option<(bool, usize)> = None;
        let (mut pick_file, mut reread) = (false, false);
        egui::Window::new("Compare programs").id(egui::Id::new("compare_win")).open(&mut open).default_size([1000.0, 620.0]).min_width(620.0).min_height(240.0).resizable(true).show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label("Compare");
                egui::ComboBox::from_id_salt("compare_a").width(230.0).selected_text(a_name.clone()).show_ui(ui, |ui| {
                    for (id, name) in &tabs {
                        if ui.selectable_label(*id == a_id, name).clicked() {
                            self.compare.a = *id;
                        }
                    }
                });
                ui.label("with");
                egui::ComboBox::from_id_salt("compare_b").width(230.0).selected_text(b_name.clone()).show_ui(ui, |ui| {
                    for (id, name) in tabs.iter().filter(|t| t.0 != a_id) {
                        if ui.selectable_label(matches!(&self.compare.with, Some(CompareWith::Tab(w)) if w == id), name).clicked() {
                            self.compare.with = Some(CompareWith::Tab(*id));
                        }
                    }
                    if matches!(&self.compare.with, Some(CompareWith::File(..))) {
                        let _ = ui.selectable_label(true, &b_name);
                    }
                    ui.separator();
                    if ui.selectable_label(false, "A file...").on_hover_text("Compare with a program that is not open: it is read from its file, and is not opened in a tab").clicked() {
                        pick_file = true;
                    }
                });
                if matches!(&self.compare.with, Some(CompareWith::File(..))) && ui.button("Read it again").on_hover_text("The file was read when it was chosen. Read it again, if it has been saved since").clicked() {
                    reread = true;
                }
            });
            ui.horizontal(|ui| {
                ui.label("Do not count");
                ui.checkbox(&mut self.compare.ignore.numbers, "Ignore line numbers").on_hover_text("The N word a line starts with. Tick this for a program that has been renumbered, or every line shows as changed");
                ui.checkbox(&mut self.compare.ignore.spacing, "Ignore spacing").on_hover_text("Spaces and tabs, and lines with nothing on them");
                ui.checkbox(&mut self.compare.ignore.comments, "Ignore comments").on_hover_text("Comments in brackets or after a semicolon, and lines that are nothing else");
            });
            let Some(c) = &done else {
                ui.add_space(8.0);
                ui.weak("There is nothing to compare this program with. Open another program in a tab, or choose A file... from the list above.");
                return;
            };
            let starts = c.starts();
            ui.horizontal(|ui| {
                ui.label(RichText::new(c.says()).strong().color(if c.alike() { TREE_GOOD } else { ui.visuals().strong_text_color() }));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let any = !starts.is_empty();
                    if ui.add_enabled(any, egui::Button::new("Next difference")).clicked() {
                        let k = self.compare.at.map_or(0, |k| (k + 1) % starts.len());
                        self.compare.at = Some(k);
                        self.compare.scroll_to = Some(starts[k]);
                    }
                    if ui.add_enabled(any, egui::Button::new("Previous difference")).clicked() {
                        let k = self.compare.at.map_or(starts.len() - 1, |k| (k + starts.len() - 1) % starts.len());
                        self.compare.at = Some(k);
                        self.compare.scroll_to = Some(starts[k]);
                    }
                    match self.compare.at {
                        Some(k) if any => ui.weak(format!("{} of {}", k + 1, starts.len())),
                        _ => ui.weak("Click a line to go to it in the editor"),
                    };
                });
            });
            ui.separator();
            // ---- the two programs, a row to a line ----
            let vis = ui.visuals().clone();
            let row_h = ui.fonts(|f| f.row_height(&font)) + 3.0;
            let digits = c.a.len().max(c.b.len()).max(1).to_string().len() as f32;
            let gutter = digits * ui.fonts(|f| f.glyph_width(&font, '0')) + 16.0;
            let small = egui::FontId::monospace((self.settings.font_size - 2.0).max(8.0));
            let tint = |c: egui::Color32| c.gamma_multiply(if vis.dark_mode { 0.22 } else { 0.28 });
            let (changed, removed, added) = (tint(pal.warning), tint(pal.error), tint(egui::Color32::from_rgb(70, 190, 110)));
            let width = ui.available_width();
            // (which program each side is)
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 0.0;
                ui.allocate_ui(egui::vec2(width / 2.0, row_h), |ui| ui.add(egui::Label::new(RichText::new(&a_name).small().strong()).truncate()));
                ui.add(egui::Label::new(RichText::new(&b_name).small().strong()).truncate());
            });
            ui.spacing_mut().item_spacing.y = 0.0;
            let mut area = egui::ScrollArea::vertical().id_salt("compare_rows").auto_shrink(false);
            if let Some(k) = self.compare.scroll_to.take() {
                area = area.vertical_scroll_offset((k as f32 - 3.0).max(0.0) * row_h);
            }
            let current = self.compare.at.and_then(|k| starts.get(k)).copied();
            area.show_rows(ui, row_h, c.rows.len(), |ui, range| {
                let width = ui.available_width();
                for k in range {
                    let row = c.rows[k];
                    let (rect, resp) = ui.allocate_exact_size(egui::vec2(width, row_h), egui::Sense::click());
                    if !ui.is_rect_visible(rect) {
                        continue;
                    }
                    let mid = rect.center().x;
                    let left = egui::Rect::from_min_max(rect.min, egui::pos2(mid - 1.0, rect.max.y));
                    let right = egui::Rect::from_min_max(egui::pos2(mid + 1.0, rect.min.y), rect.max);
                    let p = ui.painter();
                    let side = |r: egui::Rect, line: Option<usize>, lines: &[String], fill: Option<egui::Color32>| match line {
                        Some(n) => {
                            if let Some(fill) = fill {
                                p.rect_filled(r, 0.0, fill);
                            }
                            p.text(egui::pos2(r.left() + gutter - 8.0, r.center().y), egui::Align2::RIGHT_CENTER, (n + 1).to_string(), small.clone(), vis.weak_text_color());
                            let ink = if row.kind == Kind::Passed { vis.weak_text_color() } else { vis.text_color() };
                            p.with_clip_rect(egui::Rect::from_min_max(egui::pos2(r.left() + gutter, r.top()), r.max)).text(egui::pos2(r.left() + gutter, r.center().y), egui::Align2::LEFT_CENTER, lines.get(n).map_or("", |l| l.as_str()), font.clone(), ink);
                        }
                        // (no line on this side: greyed, to say so)
                        None => {
                            p.rect_filled(r, 0.0, vis.faint_bg_color);
                        }
                    };
                    let (fill_a, fill_b) = match row.kind {
                        Kind::Changed => (Some(changed), Some(changed)),
                        Kind::Removed => (Some(removed), None),
                        Kind::Added => (None, Some(added)),
                        Kind::Same | Kind::Passed => (None, None),
                    };
                    side(left, row.a, &c.a, fill_a);
                    side(right, row.b, &c.b, fill_b);
                    if current == Some(k) {
                        p.rect_filled(egui::Rect::from_min_size(rect.min, egui::vec2(3.0, rect.height())), 0.0, vis.selection.bg_fill);
                    }
                    if resp.hovered() {
                        p.rect_stroke(rect.shrink(0.5), 0.0, egui::Stroke::new(1.0_f32, vis.widgets.hovered.bg_stroke.color));
                    }
                    if resp.clicked() {
                        let on_right = resp.interact_pointer_pos().is_some_and(|at| at.x > mid);
                        if let Some(line) = if on_right { row.b } else { row.a } {
                            go = Some((on_right, line));
                        }
                    }
                }
            });
        });
        if !open {
            self.compare.open = false;
        }
        if pick_file {
            actions.push(Action::CompareFile);
        }
        if reread {
            if let Some(CompareWith::File(path, _)) = self.compare.with.clone() {
                self.compare_file(&path);
            }
        }
        // ---- a line was clicked: its program is brought in front, with the cursor on that line ----
        if let Some((on_right, line)) = go {
            let id = if on_right {
                match &self.compare.with {
                    Some(CompareWith::Tab(id)) => Some(*id),
                    _ => None,
                }
            } else {
                Some(self.compare.a)
            };
            match id.and_then(|id| self.docs.iter().position(|d| d.id == id)) {
                Some(i) => {
                    self.active = i;
                    self.docs[i].jump_to_line(line);
                }
                None => self.status = Some(("That program was read from a file and is not open in a tab. Open it to go to its lines".into(), 0.0)),
            }
        }
    }

    /// Keeps unsaved work against a crash: every program with changes that were never saved, and the job it
    /// is posted from, written every so often to BiCAM's own folder. What has since been saved is let go of.
    fn keep_work(&mut self, ctx: &egui::Context) {
        let Some(store) = &self.recovery else { return };
        if let Some(e) = store.fault() {
            self.status = Some((format!("Unsaved work could not be kept against a crash: {}", e), 0.0));
        }
        let now = ctx.input(|i| i.time);
        let on = self.settings.autosave;
        let every = f64::from(self.settings.autosave_secs.clamp(5, 3600));
        let due = now - self.kept_checked >= every;
        let mut waiting = false;
        for doc in &mut self.docs {
            match doc.keep_key().filter(|_| on) {
                Some(key) if doc.kept != Some(key) => {
                    if due {
                        store.keep(doc.id, doc.to_keep());
                        doc.kept = Some(key);
                    } else {
                        waiting = true;
                    }
                }
                Some(_) => {}
                None => {
                    if doc.kept.take().is_some() {
                        store.forget(doc.id);
                    }
                }
            }
        }
        if due {
            self.kept_checked = now;
        } else if waiting {
            // (the window is drawn again when the time comes, with nobody touching it)
            ctx.request_repaint_after(std::time::Duration::from_secs_f64((every - (now - self.kept_checked)).max(0.1)));
        }
    }

    /// Open something a session that ended without warning left behind, in a tab, as it was kept: still unsaved.
    fn restore_kept(&mut self, found: &bicam::recover::Found) {
        let k = found.kept.clone();
        // (the file it came from is open already and untouched: the kept work goes into that tab)
        let open = k.path.as_ref().and_then(|p| self.docs.iter().position(|d| d.path.as_ref() == Some(p) && !d.dirty && d.posting_job().is_none()));
        // (nothing open but the sample, untouched: it is replaced, as it is by a file that is opened)
        if open.is_none() && self.docs.len() == 1 && self.docs[0].path.is_none() && !self.docs[0].dirty && self.docs[0].cam.is_none() {
            self.docs.clear();
        }
        let id = match open {
            Some(i) => self.docs[i].id,
            None => {
                self.next_id += 1;
                self.next_id - 1
            }
        };
        let untitled = if k.path.is_some() {
            0
        } else {
            self.untitled += 1;
            self.untitled
        };
        let on_disk = k.path.as_ref().and_then(|p| std::fs::read(p).ok()).map(|b| hash_str(&String::from_utf8_lossy(&b).replace("\r\n", "\n")));
        let mut doc = Doc::new(id, untitled, k.text, k.path);
        doc.crlf = k.crlf;
        // (unsaved still: unless the file, since, says the very same)
        doc.saved_hash = match on_disk {
            Some(h) => h,
            None if k.text_changed => 0,
            None => doc.saved_hash,
        };
        doc.dirty = hash_str(&doc.text) != doc.saved_hash;
        if let Some(job) = k.job {
            let mut cam = CamState::new(job);
            cam.changes = 1;
            doc.cam = Some(cam);
            doc.recreate_tried = true;
        }
        // (it is this session's to keep from now on: written afresh at the next keeping, or let go of if there
        // turns out to be nothing unsaved in it)
        doc.kept = Some((u64::MAX, u64::MAX));
        if let Some(store) = &self.recovery {
            store.adopt(found, id);
        }
        match open {
            Some(i) => {
                self.docs[i] = doc;
                self.active = i;
            }
            None => {
                self.docs.push(doc);
                self.active = self.docs.len() - 1;
            }
        }
    }

    /// The window that offers what a session that ended without warning left behind.
    fn recovered_window(&mut self, ctx: &egui::Context) {
        if !self.recovered_open || self.recovered.is_empty() {
            return;
        }
        let now = bicam::recover::now();
        let many = self.recovered.len();
        let (mut restore, mut discard): (Vec<usize>, Vec<usize>) = (Vec::new(), Vec::new());
        let mut later = false;
        egui::Window::new("Unsaved work recovered").collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0]).show(ctx, |ui| {
            ui.set_width(600.0);
            ui.add(egui::Label::new("BiCAM closed without warning while this work was not saved. Restore opens it in a tab as it was last kept, still not saved to its file. Discard throws the kept copy away, and that cannot be undone.").wrap());
            ui.add_space(6.0);
            egui::ScrollArea::vertical().max_height(330.0).show(ui, |ui| {
                for (k, found) in self.recovered.iter().enumerate() {
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.vertical(|ui| {
                                ui.set_width(410.0);
                                ui.label(RichText::new(&found.kept.name).strong());
                                ui.add(egui::Label::new(RichText::new(match &found.kept.path {
                                    Some(p) => p.display().to_string(),
                                    None => "Never saved to a file".to_string(),
                                }).weak()).truncate());
                                ui.weak(format!("A {}, kept {}", found.kept.what(), bicam::recover::ago(found.kept.when, now)));
                            });
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ui.button("Discard").on_hover_text("Throw this kept copy away. It cannot be got back").clicked() {
                                    discard.push(k);
                                }
                                if ui.button("Restore").on_hover_text("Open it in a tab as it was kept. It is still unsaved: save it to keep it").clicked() {
                                    restore.push(k);
                                }
                            });
                        });
                    });
                }
            });
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                if many > 1 {
                    if ui.button("Restore all").clicked() {
                        restore = (0..many).collect();
                    }
                    if ui.button("Discard all").on_hover_text("Throw every kept copy away. They cannot be got back").clicked() {
                        discard = (0..many).collect();
                    }
                }
                if ui.button("Not now").on_hover_text("Leave them where they are. They are offered again the next time BiCAM starts, and until then under File, Unsaved work").clicked() {
                    later = true;
                }
            });
        });
        for &k in &restore {
            let found = self.recovered[k].clone();
            self.restore_kept(&found);
        }
        if let Some(store) = &self.recovery {
            for &k in discard.iter().filter(|k| !restore.contains(k)) {
                store.discard(&self.recovered[k]);
            }
        }
        if !restore.is_empty() || !discard.is_empty() {
            let mut k = 0;
            self.recovered.retain(|_| {
                k += 1;
                !restore.contains(&(k - 1)) && !discard.contains(&(k - 1))
            });
            let n = restore.len();
            self.status = Some((if n > 0 { format!("Restored {} program{}. {} still unsaved", n, if n == 1 { "" } else { "s" }, if n == 1 { "It is" } else { "They are" }) } else { "Discarded the kept work".to_string() }, 0.0));
        }
        if later {
            self.recovered_open = false;
        }
    }

    /// The program with no window and nothing kept from before: for the walk-through (see `walk`), which draws
    /// it frame by frame itself. It has no file dialogs, saves nothing and connects to no machine.
    #[cfg_attr(not(feature = "walk"), allow(dead_code))]
    pub fn headless(ctx: &egui::Context, layout: Layout, files: Vec<PathBuf>) -> Self {
        // (the guide does not open by itself: it would be in front of everything)
        Self::build(ctx, Settings { layout, guide_seen: true, ..Default::default() }, files, true)
    }

    fn build(ctx: &egui::Context, settings: Settings, files: Vec<PathBuf>, walking: bool) -> Self {
        let mut app = Self {
            walking,
            walk_asked: Vec::new(),
            settings,
            docs: Vec::new(),
            active: 0,
            next_id: 1,
            untitled: 0,
            send: SendUi::default(),
            find: FindState::default(),
            goto: None,
            tools: ToolDialog::default(),
            bottom_tab: BottomTab::Problems,
            ref_query: String::new(),
            ref_all: false,
            prompt: None,
            allow_close: false,
            error: None,
            picking: None,
            status: None,
            about: false,
            library_open: false,
            feeds_open: false,
            feeds_material: 0,
            features_open: false,
            features: Vec::new(),
            features_notes: Vec::new(),
            draw_open: false,
            draw: DrawState::default(),
            custom_form: None,
            custom_form_tried: false,
            problem_filter: [true; 3],
            mouse3d: if walking { crate::spacemouse::SpaceMouse::idle() } else { let ctx = ctx.clone(); crate::spacemouse::SpaceMouse::start(move || ctx.request_repaint()) },
            fix_report: Vec::new(),
            flash_until: 0.0,
            last_problem_count: None,
            lib_selected: 0,
            lib_search: String::new(),
            lib_filter: Default::default(),
            lib_imported: None,
            lib_deleted: None,
            shortcuts: false,
            guide_open: false,
            guide_chapter: 0,
            guide_search: String::new(),
            last_title: String::new(),
            applied_dark: None,
            recovery: None,
            fixture_dir: None,
            recovered: Vec::new(),
            recovered_open: false,
            kept_checked: 0.0,
            compare: CompareUi::default(),
            shot: None,
            update: UpdateUi::default(),
        };
        bicam::gcode::reference::set_custom(&app.settings.custom_codes);
        // a library of holding devices from before the standard set grew is brought up to it, once
        if app.settings.holds_version < 2 {
            bicam::cam::HoldItem::restore(&mut app.settings.holds);
            app.settings.holds_version = 2;
        }
        // the first time BiCAM runs, start with the guide
        if !app.settings.guide_seen {
            app.settings.guide_seen = true;
            app.guide_open = true;
        }
        for f in files {
            app.open_path(&f);
        }
        if app.docs.is_empty() {
            let sample = if app.settings.dialect.is_printer() { PRINT_SAMPLE } else { MILL_SAMPLE };
            app.new_doc(sample.to_string());
        }
        app
    }

    fn new_doc(&mut self, text: String) {
        self.untitled += 1;
        let d = Doc::new(self.next_id, self.untitled, text, None);
        self.next_id += 1;
        self.docs.push(d);
        self.active = self.docs.len() - 1;
    }

    fn open_path(&mut self, path: &Path) {
        // a drawing, or another CAM system's file, goes to the CAM side
        let ext = path.extension().map(|e| e.to_string_lossy().to_ascii_lowercase()).unwrap_or_default();
        if DRAWINGS.contains(&ext.as_str()) || MODELS.contains(&ext.as_str()) || CLOSED_FORMATS.contains(&ext.as_str()) || matches!(ext.as_str(), "3mf") {
            self.import_drawing(path);
            return;
        }
        // a saved CAM job opens as a job, in the CAM layout
        if ext == "bicam" {
            // (open already: that tab, with whatever has been changed in it)
            if let Some(i) = self.docs.iter().position(|d| d.posting_job().is_some_and(|c| c.job_path.as_deref() == Some(path))) {
                self.active = i;
                self.settings.layout = Layout::Cam;
                return;
            }
            match std::fs::read_to_string(path).map_err(|e| e.to_string()).and_then(|t| serde_json::from_str::<bicam::cam::Job>(&t).map_err(|e| e.to_string())) {
                Ok(job) => {
                    self.new_doc(String::new());
                    let i = self.active;
                    let mut cam = CamState::new(job);
                    // (one opened from the temporary folder asks where to go when it is saved: what is there is cleared away)
                    cam.job_path = Some(path.to_path_buf()).filter(|p| !p.starts_with(std::env::temp_dir()));
                    if cam.job_path.is_some() {
                        self.note_recent(path);
                    }
                    self.docs[i].cam = Some(cam);
                    self.settings.layout = Layout::Cam;
                }
                Err(e) => self.error = Some(format!("Could not read {} as a CAM job:\n{}", path.display(), e)),
            }
            return;
        }
        if let Some(i) = self.docs.iter().position(|d| d.path.as_deref() == Some(path)) {
            self.active = i;
            return;
        }
        match std::fs::read(path) {
            Ok(bytes) => {
                let text = String::from_utf8_lossy(&bytes).into_owned();
                // an untouched sample / empty tab is replaced rather than kept around
                if self.docs.len() == 1 && self.docs[0].path.is_none() && !self.docs[0].dirty {
                    self.docs.clear();
                }
                let d = Doc::new(self.next_id, 0, text, Some(path.to_path_buf()));
                self.next_id += 1;
                self.docs.push(d);
                self.active = self.docs.len() - 1;
                self.settings.recent.retain(|p| p != path);
                self.settings.recent.insert(0, path.to_path_buf());
                self.settings.recent.truncate(10);
            }
            Err(e) => self.error = Some(format!("Could not open {}:\n{}", path.display(), e)),
        }
    }

    /// Put a file at the head of those opened and saved lately.
    fn note_recent(&mut self, path: &Path) {
        self.settings.recent.retain(|p| p != path);
        self.settings.recent.insert(0, path.to_path_buf());
        self.settings.recent.truncate(10);
    }

    /// Look at every job for a change made since it was last looked at, so that none is missed as it is saved or closed.
    fn note_changes(&mut self) {
        for cam in self.docs.iter_mut().filter_map(|d| d.cam.as_mut()) {
            if cam.history.note(&mut cam.job) {
                cam.changes += 1;
            }
        }
    }

    fn job_dialog(&self, idx: usize) -> rfd::FileDialog {
        let mut d = rfd::FileDialog::new().add_filter("BiCAM job", &["bicam"]);
        let Some(cam) = self.docs.get(idx).and_then(|d| d.cam.as_ref()) else { return d };
        // (beside where it was saved last, or else beside the drawing it was made from)
        let near = cam.job_path.clone().or_else(|| Some(PathBuf::from(&cam.job.source_file)));
        if let Some(dir) = near.as_ref().and_then(|p| p.parent()).filter(|p| p.is_dir()) {
            d = d.set_directory(dir);
        }
        d.set_file_name(cam.job_path.as_ref().and_then(|p| p.file_name()).map_or_else(|| format!("{}.bicam", cam.job.name), |n| n.to_string_lossy().into_owned()))
    }

    /// Save the job: to the file it has, or to one that is asked for.
    fn save_job_from_menu(&mut self, idx: usize, save_as: bool, ctx: &egui::Context) {
        let Some(cam) = self.docs.get(idx).and_then(|d| d.cam.as_ref()) else { return };
        match cam.job_path.clone().filter(|_| !save_as) {
            Some(path) => {
                self.write_job(idx, path);
            }
            None => {
                let dialog = self.job_dialog(idx);
                self.pick(ctx, move || dialog.save_file().map(|p| Picked::SaveJob(idx, p)));
            }
        }
    }

    /// Write the job to a file. `true` when it is saved.
    fn write_job(&mut self, idx: usize, path: PathBuf) -> bool {
        if self.walking {
            self.walk_asked.push("a job save".into());
            return false;
        }
        self.put_job(idx, path)
    }

    fn put_job(&mut self, idx: usize, path: PathBuf) -> bool {
        // (a name typed without its ending gets it: Open job looks for .bicam files, and nothing else opens as a job)
        let named = path.extension().is_some_and(|e| e.eq_ignore_ascii_case("bicam"));
        let path = if named { path } else { PathBuf::from(format!("{}.bicam", path.display())) };
        if !named && path.exists() {
            self.error = Some(format!("The job was not saved: there is already a {}.\nSave it again and choose that file if it is to be replaced, or give another name.", path.display()));
            return false;
        }
        self.note_changes();
        let Some(cam) = self.docs.get_mut(idx).and_then(|d| d.cam.as_mut()) else { return false };
        match serde_json::to_string(&cam.job).map_err(|e| e.to_string()).and_then(|text| std::fs::write(&path, text).map_err(|e| e.to_string())) {
            Ok(()) => {
                cam.changes_saved = cam.changes;
                cam.job_path = Some(path.clone());
                self.note_recent(&path);
                self.status = Some((format!("Saved the job to {}", path.display()), 0.0));
                true
            }
            Err(e) => {
                self.error = Some(format!("Could not save {}:\n{}", path.display(), e));
                false
            }
        }
    }

    /// Why the program of a job is held back: it has collisions, and is not to be saved or sent with them.
    fn held_back(&self, idx: usize) -> Option<String> {
        let c = self.docs.get(idx).and_then(|d| d.cam.as_ref())?;
        let n = c.scan.hits.len();
        (n > 0 && c.job.collide.on && c.job.collide.hold).then(|| HELD.replace("{}", &format!("{} collision{}", n, if n == 1 { "" } else { "s" })))
    }

    /// Save everything closing a tab would lose. `false` if any of it was not saved.
    fn save_all_of(&mut self, idx: usize) -> bool {
        let Some(doc) = self.docs.get(idx) else { return true };
        let (job, program) = (doc.job_unsaved(), doc.program_unsaved());
        if job {
            if self.walking {
                self.walk_asked.push("a job save".into());
                return false;
            }
            let known = self.docs[idx].cam.as_ref().and_then(|c| c.job_path.clone());
            let Some(path) = known.or_else(|| self.job_dialog(idx).save_file()) else { return false };
            if !self.write_job(idx, path) {
                return false;
            }
        }
        if program {
            if let Some(why) = self.held_back(idx).filter(|_| self.docs[idx].posting_job().is_some()) {
                self.error = Some(why);
                return false;
            }
            return self.save_doc(idx, false);
        }
        true
    }

    fn file_dialog(&self) -> rfd::FileDialog {
        let mut d = rfd::FileDialog::new()
            .add_filter("G-code", EXTENSIONS)
            .add_filter("All files", &["*"]);
        if let Some(dir) = self.docs.get(self.active).and_then(|d| d.path.as_ref()).and_then(|p| p.parent()) {
            d = d.set_directory(dir);
        }
        d
    }

    /// Returns true when the document ended up saved.
    fn save_doc(&mut self, idx: usize, save_as: bool) -> bool {
        if self.walking {
            self.walk_asked.push("a save".into());
            return false;
        }
        let Some(doc) = self.docs.get(idx) else { return false };
        let path = match (&doc.path, save_as) {
            (Some(p), false) => p.clone(),
            _ => {
                let name = match &doc.path {
                    Some(_) => doc.name(),
                    None => match &doc.cam {
                        Some(c) => format!("{}.{}", c.job.name, if c.job.post_edit.extension.trim().is_empty() { c.job.post.control.extension() } else { c.job.post_edit.extension.trim().trim_start_matches('.') }),
                        None => format!("{}.nc", doc.name()),
                    },
                };
                match self.file_dialog().set_file_name(name).save_file() {
                    Some(p) => p,
                    None => return false,
                }
            }
        };
        self.write_doc(idx, path)
    }

    /// Save from the menu or toolbar: when a name has to be asked for, the
    /// dialog is shown without holding the window up.
    fn save_from_menu(&mut self, idx: usize, save_as: bool, ctx: &egui::Context) {
        let Some(doc) = self.docs.get(idx) else { return };
        if let (Some(_), false) = (&doc.path, save_as) {
            self.save_doc(idx, false);
            return;
        }
        let name = match &doc.path {
            Some(_) => doc.name(),
            None => match &doc.cam {
                        Some(c) => format!("{}.{}", c.job.name, if c.job.post_edit.extension.trim().is_empty() { c.job.post.control.extension() } else { c.job.post_edit.extension.trim().trim_start_matches('.') }),
                        None => format!("{}.nc", doc.name()),
                    },
        };
        let dialog = self.file_dialog().set_file_name(name);
        self.pick(ctx, move || dialog.save_file().map(|p| Picked::SaveAs(idx, p)));
    }

    /// Show a file dialog on a thread of its own; `picked` gets the answer.
    fn pick(&mut self, ctx: &egui::Context, ask: impl FnOnce() -> Option<Picked> + Send + 'static) {
        if self.walking {
            self.walk_asked.push("a file dialog".into());
            return;
        }
        if self.picking.is_some() {
            return;
        }
        let (tx, rx) = std::sync::mpsc::channel();
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let _ = tx.send(ask());
            ctx.request_repaint();
        });
        self.picking = Some(rx);
    }

    fn picked(&mut self, what: Picked) {
        match what {
            Picked::Open(files) => {
                for f in files {
                    self.open_path(&f);
                }
            }
            Picked::SaveAs(idx, path) => {
                self.write_doc(idx, path);
            }
            Picked::ImportLibrary(path) => {
                // BiCAM's own library, or another program's tool list: a Mastercam library (.tooldb), a Fusion 360 one
                // (.json or .tools), or a table from a spreadsheet (.csv). Which it is, is told by what is in the
                // file, whatever it is called. (Before 2026-12-17 only BiCAM's own could be read.)
                // (nothing of any kind comes near this size: a file that does is not read into memory)
                let small = std::fs::metadata(&path).map_err(|e| e.to_string()).and_then(|m| if m.len() > 512 * 1024 * 1024 { Err("The file is too big to be a tool library.".to_string()) } else { Ok(()) });
                let read = small.and_then(|_| std::fs::read(&path).map_err(|e| e.to_string())).and_then(|bytes| bicam::toolimport::read(&bytes)).map(|read| match read {
                    bicam::toolimport::Read::Own(tools) => (Vec::new(), tools, String::new()),
                    bicam::toolimport::Read::Other(got) => (got.notes(), got.tools, if got.from.is_empty() { "the table ".to_string() } else { format!("{} library ", got.from) }),
                });
                match read {
                    Ok((notes, tools, whose)) => {
                        let (found, mut added) = (tools.len(), Vec::new());
                        for t in tools {
                            if !self.settings.library.contains(&t) {
                                self.settings.library.push(t.clone());
                                added.push(t);
                            }
                        }
                        let s = |n: usize| if n == 1 { "" } else { "s" };
                        let mut said = format!("Added {} tool{} from {}{}", added.len(), s(added.len()), whose, path.display());
                        if added.len() < found {
                            said.push_str(&format!(" ({} already in the library)", found - added.len()));
                        }
                        if !added.is_empty() {
                            // the first of them chosen, and nothing held back, so that they are there to see
                            self.lib_selected = self.settings.library.len() - added.len();
                            self.lib_filter.reset();
                            self.lib_search.clear();
                        }
                        self.status = Some((said.clone(), 0.0));
                        self.lib_imported = (!added.is_empty() || !notes.is_empty()).then_some(Imported { said, notes, tools: added });
                    }
                    Err(e) => self.error = Some(format!("Could not read {} as a tool library:\n{}", path.display(), e)),
                }
            }
            Picked::ImportDrawing(path) => self.import_drawing(&path),
            Picked::CompareFile(path) => self.compare_file(&path),
            Picked::FixtureFile(path) => self.add_fixture_file(&path),
            Picked::OpenJob(path) => {
                match std::fs::read_to_string(&path).map_err(|e| e.to_string()).and_then(|t| serde_json::from_str::<bicam::cam::Job>(&t).map_err(|e| e.to_string())) {
                    Ok(job) => {
                        self.new_doc(String::new());
                        let i = self.active;
                        self.docs[i].cam = Some(CamState::new(job));
                        self.settings.layout = Layout::Cam;
                    }
                    Err(e) => self.error = Some(format!("Could not read {} as a CAM job:\n{}", path.display(), e)),
                }
            }
            Picked::SaveSheet(idx, path) => {
                if let Some(cam) = self.docs.get(idx).and_then(|d| d.cam.as_ref()) {
                    match std::fs::write(&path, bicam::cam::output::setup_sheet(&cam.job)) {
                        Ok(()) => self.status = Some((format!("Saved the setup sheet to {}. Open it in a web browser to read or print it", path.display()), 0.0)),
                        Err(e) => self.error = Some(format!("Could not save {}:\n{}", path.display(), e)),
                    }
                }
            }
            Picked::SaveJob(idx, path) => {
                self.write_job(idx, path);
            }
            Picked::LatheOffsets(path) => {
                let i = self.active;
                match (std::fs::read_to_string(&path), self.docs[i].cam.as_mut().and_then(|c| c.job.turn.as_mut())) {
                    (Ok(text), Some(t)) => {
                        let found = bicam::cam::offsets::read_lathe(&text);
                        if found.is_empty() {
                            self.error = Some(format!("No lathe offsets were found in {}.\nIt should be the offsets as the control writes them out (G10 P.. X.. Z.. R.. Q..) or a LinuxCNC lathe tool table.", path.display()));
                        } else {
                            let n = found.len();
                            t.measured = found;
                            self.status = Some((format!("Read the offsets of {} station{} from {}", n, if n == 1 { "" } else { "s" }, path.display()), 0.0));
                        }
                    }
                    (Err(e), _) => self.error = Some(format!("Could not read {}:\n{}", path.display(), e)),
                    _ => {}
                }
            }
            Picked::Offsets(path) => {
                let i = self.active;
                match (std::fs::read_to_string(&path), self.docs[i].cam.as_mut()) {
                    (Ok(text), Some(c)) => {
                        let found = bicam::cam::offsets::read(&text);
                        if found.is_empty() {
                            self.error = Some(format!("No tool offsets were found in {}.\nIt should be the offsets as the control writes them out (G10 L10 P.. R..) or a LinuxCNC tool table.", path.display()));
                        } else {
                            let n = found.len();
                            c.job.measured = found;
                            self.status = Some((format!("Read the offsets of {} tool{} from {}", n, if n == 1 { "" } else { "s" }, path.display()), 0.0));
                        }
                    }
                    (Err(e), _) => self.error = Some(format!("Could not read {}:\n{}", path.display(), e)),
                    _ => {}
                }
            }
            Picked::Relink(path) => {
                let i = self.active;
                self.cam_reload(i, path);
            }
            Picked::SaveTemplate(path) => {
                // the toolpaths and their settings, without the outlines they were given: those belong to this part
                let i = self.active;
                let ops: Vec<bicam::cam::Op> = self.docs[i].cam.as_ref().map_or(Vec::new(), |c| c.job.ops.iter().map(|o| bicam::cam::Op { chains: Vec::new(), ..o.clone() }).collect());
                match std::fs::write(&path, serde_json::to_string_pretty(&ops).unwrap_or_default()) {
                    Ok(()) => self.status = Some((format!("Saved {} toolpaths as a template to {}", ops.len(), path.display()), 0.0)),
                    Err(e) => self.error = Some(format!("Could not save {}:\n{}", path.display(), e)),
                }
            }
            Picked::LoadTemplate(path) => {
                let i = self.active;
                match std::fs::read_to_string(&path).map_err(|e| e.to_string()).and_then(|t| serde_json::from_str::<Vec<bicam::cam::Op>>(&t).map_err(|e| e.to_string())) {
                    Ok(ops) => {
                        if let Some(cam) = self.docs[i].cam.as_mut() {
                            let n = ops.len();
                            cam.job.ops.extend(ops);
                            cam.sel = cam.job.ops.len().saturating_sub(1);
                            cam.posted = None;
                            self.status = Some((format!("Added {} toolpaths from {}: check each one's Geometry", n, path.display()), 0.0));
                        }
                    }
                    Err(e) => self.error = Some(format!("Could not read {} as a toolpath template:\n{}", path.display(), e)),
                }
            }
            Picked::ExportLibrary(path) => {
                // (a table for a spreadsheet if the name asks for one; otherwise BiCAM's own library)
                let as_table = path.extension().is_some_and(|e| e.eq_ignore_ascii_case("csv"));
                let text = if as_table { bicam::toolimport::to_table(&self.settings.library) } else { serde_json::to_string_pretty(&self.settings.library).unwrap_or_default() };
                match std::fs::write(&path, text) {
                    Ok(()) => self.status = Some((format!("Saved the library to {}", path.display()), 0.0)),
                    Err(e) => self.error = Some(format!("Could not save {}:\n{}", path.display(), e)),
                }
            }
        }
    }

    fn write_doc(&mut self, idx: usize, path: PathBuf) -> bool {
        if self.walking {
            self.walk_asked.push("a save".into());
            return false;
        }
        if idx >= self.docs.len() {
            return false;
        }
        let doc = &mut self.docs[idx];
        let out = if doc.crlf { doc.text.replace('\n', "\r\n") } else { doc.text.clone() };
        match std::fs::write(&path, out) {
            Ok(()) => {
                doc.saved_hash = hash_str(&doc.text);
                doc.dirty = false;
                doc.path = Some(path.clone());
                self.settings.recent.retain(|p| *p != path);
                self.settings.recent.insert(0, path.clone());
                self.settings.recent.truncate(10);
                self.status = Some((format!("Saved {}", path.display()), 0.0));
                true
            }
            Err(e) => {
                self.error = Some(format!("Could not save {}:\n{}", path.display(), e));
                false
            }
        }
    }

    fn close_doc(&mut self, idx: usize) {
        if idx < self.docs.len() {
            if let (Some(store), Some(_)) = (&self.recovery, self.docs[idx].kept) {
                store.forget(self.docs[idx].id);
            }
            self.docs.remove(idx);
            if self.active >= idx && self.active > 0 {
                self.active -= 1;
            }
        }
        if self.docs.is_empty() {
            self.new_doc(String::new());
        }
    }

    fn doc(&mut self) -> &mut Doc {
        let i = self.active.min(self.docs.len() - 1);
        self.active = i;
        &mut self.docs[i]
    }

    /// What a transformation did, in words fit for a comment in the program.
    /// `None` for tidying operations, which are not worth recording.
    fn tool_note(tool: &Tool) -> Option<String> {
        use bicam::gcode::interp::wcs_name;
        let only = |scope: &Option<u8>| scope.map(|w| format!(", {} only", wcs_name(w))).unwrap_or_default();
        let what = match tool {
            Tool::Geometry(Geometry::Translate(d), scope) => {
                let parts: Vec<String> = ["X", "Y", "Z"].iter().zip(d).filter(|(_, v)| **v != 0.0).map(|(n, v)| format!("{}{}", n, v)).collect();
                format!("moved {}{}", parts.join(" "), only(scope))
            }
            Tool::Geometry(Geometry::Scale(f), scope) => format!("scaled by {}{}", f, only(scope)),
            Tool::Geometry(Geometry::Mirror(axis), scope) => format!("mirrored in {}{}", ["X", "Y", "Z"][(*axis).min(2)], only(scope)),
            Tool::Rotate(axes, angle, center, scope) => {
                let n = ["X", "Y", "Z"];
                format!("rotated {} deg in {}{} about {}{} {}{}{}", angle, n[axes.0], n[axes.1], n[axes.0], center[0], n[axes.1], center[1], only(scope))
            }
            Tool::ScaleFeed(f, scope) => format!("feed rates set to {} percent{}", f * 100.0, only(scope)),
            Tool::ChangeWcs(Some(from), to) => format!("work offset {} changed to {}", wcs_name(*from), wcs_name(*to)),
            Tool::ChangeWcs(None, to) => format!("all work offsets changed to {}", wcs_name(*to)),
            Tool::Units(true) => "converted from inch to mm".to_string(),
            Tool::Units(false) => "converted from mm to inch".to_string(),
            // worded where it is applied, once the count is known
            Tool::RestatePallets(true) => "pallet restated".to_string(),
            _ => return None,
        };
        Some(format!("Edit {}: {}", transform::today(), what))
    }

    /// The kind of machine the program is for, which decides what some of its words mean when its units are
    /// read and converted.
    fn units_kind(&self) -> bicam::gcode::units::Kind {
        use bicam::gcode::units::Kind;
        if self.settings.dialect.is_printer() { Kind::Printer } else if self.settings.dialect.is_lathe() { Kind::Lathe } else { Kind::Mill }
    }

    fn run_tool(&mut self, tool: Tool) {
        let printer = self.settings.dialect.is_printer();
        let kind = self.units_kind();
        // what a tool has to say about what it did
        let mut said: Vec<String> = Vec::new();
        // the record of this change that will be left in the program
        let note = if self.settings.note_transforms { Self::tool_note(&tool) } else { None };
        if let Tool::Rotate(axes, angle, center, scope) = tool {
            let result = transform::rotate_in(&self.doc().text, axes, angle, center, printer, scope);
            match result {
                Ok(r) => {
                    let doc = self.doc();
                    // only note a change that actually changed something
                    let text = match &note {
                        Some(n) if r.text != doc.text => transform::add_note(&r.text, n, printer),
                        _ => r.text,
                    };
                    let changed = doc.apply(text);
                    doc.preview.request_fit();
                    let mut msg = if changed { format!("Rotated {} degrees", angle) } else { "Nothing to change".to_string() };
                    if changed && !r.notes.is_empty() {
                        msg = format!("{}. Note: {}", msg, r.notes.join("; "));
                    }
                    self.status = Some((msg, 0.0));
                }
                Err(e) => self.error = Some(format!("Could not rotate the program.\n{}", e)),
            }
            return;
        }
        if let Tool::RestatePallets(on) = tool {
            let doc = self.doc();
            let (text, n) = if on { transform::restate_pallets(&doc.text) } else { transform::remove_restated_pallets(&doc.text) };
            let plural = if n == 1 { "" } else { "s" };
            let msg = match (on, n) {
                (true, 0) => "Every tool already calls its pallet, or the program has no tool changes".to_string(),
                (true, _) => format!("Added a pallet call after {} tool change{}, so a restart at any tool brings in the right pallet", n, plural),
                (false, 0) => "There were no restated pallet calls to remove".to_string(),
                (false, _) => format!("Removed {} restated pallet call{}", n, plural),
            };
            let text = match (&note, on, n) {
                (Some(_), true, n) if n > 0 => {
                    transform::add_note(&text, &format!("Edit {}: pallet restated after {} tool change{}", transform::today(), n, plural), printer)
                }
                _ => text,
            };
            doc.apply(text);
            self.status = Some((msg, 0.0));
            return;
        }
        let doc = self.doc();
        let t = &doc.text;
        // (a program that does not say its units is read differently once it does: a job made again from it
        // was made from the old reading, and is made again from the new)
        let reread = matches!(tool, Tool::Units(_) | Tool::StateUnits(_)) && doc.cam.as_ref().is_some_and(|c| c.from_program) && bicam::gcode::units::detect(t, kind).stated.is_none();
        let (new, what) = match tool {
            Tool::Rotate(..) | Tool::RestatePallets(..) => unreachable!(),
            Tool::Renumber(start, step) => (transform::renumber(t, start, step), "Renumbered lines"),
            Tool::RemoveNumbers => (transform::remove_line_numbers(t), "Removed line numbers"),
            Tool::StripComments => (transform::strip_comments(t), "Removed comments"),
            Tool::RemoveBlank => (transform::remove_blank_lines(t), "Removed blank lines"),
            Tool::Uppercase => (transform::uppercase(t), "Converted to upper case"),
            Tool::Spacing => (transform::normalize_spacing(t), "Normalised spacing"),
            Tool::Pad(p) => (transform::pad_codes(t, p), "Reformatted G/M codes"),
            Tool::Geometry(g, scope) => (transform::geometry_in(t, g, printer, scope), "Transformed coordinates"),
            Tool::ScaleFeed(f, scope) => (transform::scale_feed_in(t, f, printer, scope), "Scaled feed rates"),
            Tool::ChangeWcs(from, to) => (transform::change_wcs(t, from, to), "Changed the work offset"),
            Tool::Units(m) => {
                // (the program's own units are read first: only what is in the other units is rewritten)
                let c = bicam::gcode::units::convert(t, m, kind);
                said = c.notes;
                (c.text, "Converted units")
            }
            Tool::StateUnits(m) => (bicam::gcode::units::state(t, m), if m { "Wrote G21 at the top" } else { "Wrote G20 at the top" }),
        };
        let new = match &note {
            Some(n) if new != doc.text => transform::add_note(&new, n, printer),
            _ => new,
        };
        let msg = if doc.apply(new) {
            if matches!(tool_kind_refits(&what), true) || reread {
                doc.preview.request_fit();
            }
            if reread {
                doc.cam = None;
                doc.recreate_tried = false;
                said.push("the job was made again from the program as it is now read".to_string());
            }
            if said.is_empty() { format!("{} (Edit > Undo tool operation to revert)", what) } else { format!("{}: {} (Edit > Undo tool operation to revert)", what, said.join("; ")) }
        } else {
            said.first().cloned().unwrap_or("Nothing to change".to_string())
        };
        self.status = Some((msg, 0.0));
    }

    fn find_step(&mut self, forward: bool) {
        let (q, case) = (self.find.query.clone(), self.find.case);
        let doc = self.doc();
        doc.ensure_matches(&q, case);
        if doc.matches.is_empty() {
            return;
        }
        let sel = doc.editor.selection;
        let idx = if forward {
            let from = if sel.0 == sel.1 { sel.0 } else { sel.0 + 1 };
            doc.matches.iter().position(|m| m.0 >= from).unwrap_or(0)
        } else {
            doc.matches.iter().rposition(|m| m.0 < sel.0).unwrap_or(doc.matches.len() - 1)
        };
        let m = doc.matches[idx];
        doc.editor.pending_cursor = Some(m);
        doc.editor.scroll_to_line = Some(editor::line_of_char(&doc.text, m.0));
    }

    fn replace_one(&mut self) {
        let (q, case, rep) = (self.find.query.clone(), self.find.case, self.find.replacement.clone());
        let doc = self.doc();
        doc.ensure_matches(&q, case);
        let sel = doc.editor.selection;
        if doc.matches.contains(&sel) {
            let (a, b) = (editor::char_to_byte(&doc.text, sel.0), editor::char_to_byte(&doc.text, sel.1));
            doc.text.replace_range(a..b, &rep);
            doc.touch();
            let end = sel.0 + rep.chars().count();
            doc.editor.selection = (end, end);
        }
        self.find_step(true);
    }

    fn replace_all(&mut self) {
        let (q, case, rep) = (self.find.query.clone(), self.find.case, self.find.replacement.clone());
        let doc = self.doc();
        let hits = find_bytes(&doc.text, &q, case);
        let n = hits.len();
        if n > 0 {
            let mut new = doc.text.clone();
            for (a, b) in hits.into_iter().rev() {
                new.replace_range(a..b, &rep);
            }
            doc.apply(new);
        }
        self.status = Some((format!("Replaced {} occurrence{}", n, if n == 1 { "" } else { "s" }), 0.0));
    }

    fn toggle_comment(&mut self) {
        let fanuc = self.settings.dialect == Dialect::Fanuc;
        let doc = self.doc();
        let sel = doc.editor.selection;
        let first = editor::line_of_char(&doc.text, sel.0);
        let mut last = editor::line_of_char(&doc.text, sel.1);
        // a selection ending at the start of a line does not include that line
        if last > first && editor::line_start_char(&doc.text, last) == sel.1 {
            last -= 1;
        }
        let is_commented = |l: &str| {
            let t = l.trim();
            t.starts_with(';') || (t.starts_with('(') && t.ends_with(')'))
        };
        let lines: Vec<&str> = doc.text.split('\n').collect();
        let all = lines[first..=last.min(lines.len() - 1)]
            .iter()
            .filter(|l| !l.trim().is_empty())
            .all(|l| is_commented(l));
        let mut out: Vec<String> = Vec::with_capacity(lines.len());
        for (i, l) in lines.iter().enumerate() {
            if i < first || i > last || l.trim().is_empty() {
                out.push(l.to_string());
                continue;
            }
            let indent_len = l.len() - l.trim_start().len();
            let (indent, body) = l.split_at(indent_len);
            let body_t = body.trim_end();
            out.push(if all {
                if let Some(rest) = body_t.strip_prefix(';') {
                    format!("{}{}", indent, rest.strip_prefix(' ').unwrap_or(rest))
                } else {
                    format!("{}{}", indent, &body_t[1..body_t.len() - 1])
                }
            } else if fanuc {
                format!("{}({})", indent, body_t.replace(['(', ')'], ""))
            } else {
                format!("{}; {}", indent, body)
            });
        }
        let new = out.join("\n");
        let start = editor::line_start_char(&new, first);
        doc.apply(new);
        doc.editor.pending_cursor = Some((start, start));
    }

    fn insert_text(&mut self, s: &str) {
        let doc = self.doc();
        let at = doc.editor.selection.1;
        let b = editor::char_to_byte(&doc.text, at);
        // keep words separated
        let before = doc.text[..b].chars().next_back();
        let sep = if matches!(before, Some(c) if !c.is_whitespace()) { " " } else { "" };
        let ins = format!("{}{} ", sep, s);
        doc.text.insert_str(b, &ins);
        doc.touch();
        let end = at + ins.chars().count();
        doc.editor.pending_cursor = Some((end, end));
    }

    fn perform(&mut self, action: Action, ctx: &egui::Context) {
        // in the CAM layout it is the job that is worked on, and the job that is saved: the program is posted from it
        // (a job made again from a program that was opened is not one: there the program is what there is to save)
        let of_job = self.settings.layout == Layout::Cam && self.docs.get(self.active).is_some_and(|d| d.posting_job().is_some());
        let action = match action {
            Action::Save if of_job => Action::SaveJob,
            Action::SaveAs if of_job => Action::SaveJobAs,
            a => a,
        };
        // while the job has collisions, its program is not saved or sent (unless that is switched off)
        if matches!(action, Action::Save | Action::SaveProgram | Action::SaveProgramAs | Action::SendWindow) && self.settings.layout == Layout::Cam {
            if let Some(why) = self.held_back(self.active) {
                self.error = Some(why);
                return;
            }
        }
        match action {
            Action::New => self.new_doc(String::new()),
            Action::Open => {
                let dialog = self.file_dialog();
                self.pick(ctx, move || dialog.pick_files().map(Picked::Open));
            }
            Action::ImportDrawing => self.pick(ctx, || {
                let mut ours: Vec<&str> = DRAWINGS.to_vec();
                ours.extend(MODELS);
                let mut all = ours.clone();
                all.extend(CLOSED_FORMATS);
                rfd::FileDialog::new().add_filter("Drawings and 3D models", &ours).add_filter("CAM and CAD files", &all).add_filter("All files", &["*"]).pick_file().map(Picked::ImportDrawing)
            }),
            Action::OpenJob => self.pick(ctx, || rfd::FileDialog::new().add_filter("BiCAM job", &["bicam"]).pick_file().map(Picked::OpenJob)),
            Action::CamFeatures => {
                let i = self.active;
                if let Some(cam) = self.docs[i].cam.as_mut() {
                    if cam.job.turn.is_some() {
                        self.status = Some(("Features are found for milling: switch the job to Mill".into(), 0.0));
                    } else {
                        // (on a 3D model this adds the outlines of what it finds to the drawing)
                        let (found, notes) = bicam::cam::features::find(&mut cam.job);
                        cam.placed();
                        cam.refit = false;
                        self.features = found;
                        self.features_notes = notes;
                        self.features_open = true;
                    }
                }
            }
            Action::CamDraw => {
                // with no job to draw in, a new one with nothing in it
                let i = self.active;
                if self.docs[i].cam.is_none() {
                    let job = bicam::cam::Job { name: "DRAWN PART".into(), ..Default::default() };
                    if !self.docs[i].text.trim().is_empty() {
                        self.new_doc(String::new());
                    }
                    let i = self.active;
                    self.docs[i].cam = Some(CamState::new(job));
                    self.settings.layout = Layout::Cam;
                }
                self.draw_open = true;
            }
            Action::TemplateSave => {
                self.pick(ctx, || rfd::FileDialog::new().add_filter("Toolpath template", &["json"]).set_file_name("toolpaths.template.json").save_file().map(Picked::SaveTemplate));
            }
            Action::TemplateLoad => {
                self.pick(ctx, || rfd::FileDialog::new().add_filter("Toolpath template", &["json"]).pick_file().map(Picked::LoadTemplate));
            }
            Action::SetupSheet => {
                let i = self.active;
                if let Some(cam) = self.docs[i].cam.as_ref() {
                    let name = format!("{} setup sheet.html", cam.job.name);
                    self.pick(ctx, move || rfd::FileDialog::new().add_filter("Web page", &["html"]).set_file_name(name).save_file().map(|p| Picked::SaveSheet(i, p)));
                }
            }
            Action::SaveJob => self.save_job_from_menu(self.active, false, ctx),
            Action::SaveJobAs => self.save_job_from_menu(self.active, true, ctx),
            Action::SaveProgram => self.save_from_menu(self.active, false, ctx),
            Action::SaveProgramAs => self.save_from_menu(self.active, true, ctx),
            Action::CamLathe(on) => {
                let i = self.active;
                if let Some(state) = self.docs[i].cam.as_mut() {
                    state.switch_to(if on { Machine::Lathe } else { Machine::Mill });
                    state.sel = 0;
                    state.placed();
                    self.docs[i].preview.solid = false;
                    self.docs[i].preview.show_path = true;
                }
            }
            Action::TurnAdd(kind) => {
                use bicam::cam::turn::TurnOp;
                let i = self.active;
                if let Some(state) = self.docs[i].cam.as_mut() {
                    if let Some(t) = state.job.turn.as_mut() {
                        let mut op = TurnOp::new(kind);
                        let n = t.ops.iter().filter(|o| o.kind == kind).count();
                        if n > 0 {
                            op.name = format!("{} {}", kind.name(), n + 1);
                        }
                        use bicam::cam::turn::TurnKind;
                        // boring starts from the hole the drill before it left
                        if matches!(kind, TurnKind::BoreRough | TurnKind::BoreFinish) {
                            if let Some(d) = t.ops.iter().rev().find(|o| o.kind == TurnKind::Drill) {
                                op.hole = d.width;
                            }
                        }
                        // a steady goes two thirds of the way along a part, to begin with
                        if kind == TurnKind::SteadyOn {
                            op.at_z = -(t.length() * 0.66).round();
                        }
                        // driven tools: sized and placed to suit the part
                        let face = t.radius(-0.01);
                        match kind {
                            TurnKind::EndDrill => op.circle = (face * 1.2).round().max(2.0),
                            TurnKind::Flats => {
                                // a hexagon that just cleans up: 0.86 of the diameter across flats, to the whole millimetre below
                                op.across = (face * 2.0 * 0.866).floor().max(1.0);
                                op.depth = op.depth.min((t.length() * 0.3).max(1.0));
                            }
                            TurnKind::CrossDrill => op.at_z = -(t.length() * 0.5).min(15.0),
                            TurnKind::Keyway => {
                                op.at_z = -3.0f64.min(t.length() * 0.1);
                                op.to_z = -(t.length() * 0.4).min(20.0);
                            }
                            TurnKind::SideFlat | TurnKind::SidePocket => {
                                // on the biggest diameter of the part, in the middle of its length
                                let big = t.profile.iter().copied().fold(0.0f32, f32::max);
                                let on: Vec<usize> = (0..t.profile.len()).filter(|k| t.profile[*k] >= big - 0.01).collect();
                                let (a, b) = (*on.first().unwrap_or(&0) as f64 * 0.05, (*on.last().unwrap_or(&0) + 1) as f64 * 0.05);
                                let run = (b - a).max(op.width + 2.0);
                                let long = (run * 0.6).max(op.width + 2.0).min(run);
                                op.at_z = -(a + (run - long) / 2.0);
                                op.to_z = op.at_z - long;
                                // spanner flats at four fifths of the diameter; a pocket half as wide as it
                                op.across = (big as f64 * 2.0 * 0.8).floor().max(1.0);
                                op.span = (big as f64).floor().max(op.width + 1.0);
                            }
                            _ => {}
                        }
                        // an inside thread goes in the front of the bore, three quarters of the way down it
                        if kind == TurnKind::ThreadIn {
                            let first = t.bore_radius(-0.5);
                            let run = (0..4000).map(|k| k as f64 * 0.05).find(|z| (t.bore_radius(-z) - first).abs() > 0.05).unwrap_or(t.length());
                            op.thread_to = -(run * 0.75).max(op.pitch * 2.0);
                        }
                        // a thread goes on the front diameter, three quarters of the way along it
                        if kind == bicam::cam::turn::TurnKind::Thread {
                            let first = t.radius(-0.5);
                            let run = (0..4000).map(|k| k as f64 * 0.05).find(|z| (t.radius(-z) - first).abs() > 0.05).unwrap_or(t.length());
                            op.thread_to = -(run * 0.75).max(op.pitch * 2.0);
                        }
                        t.ops.push(op);
                        state.sel = t.ops.len() - 1;
                    }
                }
            }
            Action::CamWire => {
                let i = self.active;
                if let Some(state) = self.docs[i].cam.as_mut() {
                    if state.switch_to(Machine::Wire) {
                        state.sel = 0;
                        state.placed();
                        self.docs[i].preview.solid = false;
                    }
                }
            }
            Action::CamTorch(kind) => {
                let i = self.active;
                if let Some(state) = self.docs[i].cam.as_mut() {
                    // a different process brings its own settings; the same one keeps what was set
                    if state.switch_to(Machine::Torch(kind)) {
                        state.sel = 0;
                        state.placed();
                        self.docs[i].preview.solid = false;
                    }
                }
            }
            Action::CamAdd(kind) => {
                use bicam::cam;
                let i = self.active;
                match self.docs[i].cam.as_mut() {
                    Some(state) => {
                        let mut op = cam::Op::new(kind);
                        // the same tool keeps its number; a new one takes the next
                        op.tool = match state.job.ops.iter().find(|o| o.tool_name == op.tool_name && o.diameter == op.diameter) {
                            Some(o) => o.tool,
                            None => state.job.ops.iter().map(|o| o.tool).max().unwrap_or(0) + 1,
                        };
                        let n = state.job.ops.iter().filter(|o| o.kind == kind).count();
                        if n > 0 {
                            op.name = format!("{} {}", kind.name(), n + 1);
                        }
                        if state.job.torch.is_some() {
                            op.name = if n > 0 { format!("Cut {}", n + 1) } else { "Cut".into() };
                            op.tool_name = "Torch".into();
                        }
                        if state.job.wire.is_some() {
                            // a wire cut: named as one, and the outline's own side to begin with
                            op.name = if n > 0 { format!("Wire cut {}", n + 1) } else { "Wire cut".into() };
                            op.tool_name = "Wire".into();
                        }
                        state.job.ops.push(op);
                        state.sel = state.job.ops.len() - 1;
                    }
                    None => self.status = Some(("Import a drawing first: toolpaths are made from its outlines".into(), 0.0)),
                }
            }
            Action::OpenPath(p) => self.open_path(&p),
            Action::Save => self.save_from_menu(self.active, false, ctx),
            Action::SaveAs => self.save_from_menu(self.active, true, ctx),
            Action::Close(i) => {
                self.note_changes();
                if self.docs.get(i).is_some_and(|d| d.unsaved()) {
                    self.active = i;
                    self.prompt = Some(Prompt::CloseTab(i));
                } else {
                    self.close_doc(i);
                }
            }
            Action::Quit => {
                if self.sending() {
                    self.error = Some("A program is being sent to the machine. Stop it before quitting.".into());
                } else if { self.note_changes(); self.docs.iter().any(|d| d.unsaved()) } {
                    self.prompt = Some(Prompt::Quit);
                } else {
                    self.allow_close = true;
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
            }
            Action::Find(replace) => {
                self.find.open = true;
                self.find.replace = replace;
                self.find.focus = true;
                // seed the query with a single-line selection
                let doc = self.doc();
                let (a, b) = doc.editor.selection;
                if b > a && b - a < 200 {
                    let (ba, bb) = (editor::char_to_byte(&doc.text, a), editor::char_to_byte(&doc.text, b));
                    let sel = doc.text[ba..bb].to_string();
                    if !sel.contains('\n') {
                        self.find.query = sel;
                    }
                }
            }
            Action::FindNext(fwd) => self.find_step(fwd),
            Action::ReplaceOne => self.replace_one(),
            Action::ReplaceAll => self.replace_all(),
            Action::Goto => self.goto = Some(String::new()),
            Action::Compare => {
                self.compare.open = true;
                self.compare.a = self.docs[self.active].id;
                self.compare.at = None;
            }
            Action::CompareFile => {
                let dialog = self.file_dialog();
                self.pick(ctx, move || dialog.pick_file().map(Picked::CompareFile));
            }
            Action::ToggleComment => self.toggle_comment(),
            Action::UndoTool => {
                let doc = self.doc();
                if let Some(prev) = doc.tool_undo.pop() {
                    doc.text = prev;
                    doc.touch();
                    self.status = Some(("Reverted last tool operation".into(), 0.0));
                }
            }
            Action::Fix(which) => {
                let (dialect, rapid_rate) = (self.settings.dialect, self.settings.rapid_rate);
                let checks = Checks { sequence: self.settings.check_sequence, practice: self.settings.check_practice };
                let check = move |text: &str| analyze_with(text, &Options { dialect, rapid_rate }, checks).diagnostics;
                let doc = self.doc();
                if doc.cam.as_ref().is_some_and(|c| !c.from_program) {
                    self.status = Some(("This program is written by its CAM job: put it right in the job, and the program follows".into(), 0.0));
                    return;
                }
                match which {
                    Some(k) => {
                        let fixed = doc.analysis.diagnostics.get(k).cloned().and_then(|d| bicam::gcode::fix::fix(&doc.text, &d).map(|f| (d.line, f)));
                        match fixed {
                            Some((line, (text, what))) => {
                                doc.apply(text);
                                doc.jump_to_line(line);
                                self.status = Some((format!("{}. Undo fix puts it back", what), 0.0));
                            }
                            None => self.status = Some(("Could not fix that one: it needs a decision only you can make".into(), 0.0)),
                        }
                    }
                    None => {
                        let a = bicam::gcode::fix::fix_all(&doc.text, &check);
                        if a.done.is_empty() {
                            self.status = Some(("Nothing here can be fixed automatically".into(), 0.0));
                        } else {
                            doc.apply(a.text);
                            self.fix_report = a.done.clone();
                            self.status = Some((format!("{} fix{} made: {} message{} before, {} now. Undo fix puts them all back", a.done.len(), if a.done.len() == 1 { "" } else { "es" }, a.before, if a.before == 1 { "" } else { "s" }, a.after), 0.0));
                        }
                    }
                }
            }
            Action::Jump(line) => self.doc().jump_to_line(line),
            Action::Guide => self.guide_open = true,
            Action::NextProblem => {
                let doc = self.doc();
                let cur = doc.editor.cursor_line;
                let next = doc
                    .analysis
                    .diagnostics
                    .iter()
                    .find(|d| d.line > cur)
                    .or(doc.analysis.diagnostics.first())
                    .map(|d| d.line);
                if let Some(l) = next {
                    doc.jump_to_line(l);
                }
            }
            Action::Insert(s) => self.insert_text(&s),
            Action::Sample(printer) => {
                self.new_doc(if printer { PRINT_SAMPLE } else { MILL_SAMPLE }.to_string());
                if printer != self.settings.dialect.is_printer() {
                    self.settings.dialect = if printer { Dialect::Marlin } else { Dialect::Generic };
                }
            }
            Action::Tool(t) => self.run_tool(t),
            Action::SendWindow => {
                self.send.open = true;
                self.send.ports = sender::list_ports();
                if self.settings.port.path.is_empty() {
                    self.settings.port.path = self.send.ports.first().cloned().unwrap_or(sender::SIM_PORT.to_string());
                }
            }
            Action::Zoom(d) => self.settings.font_size = (self.settings.font_size + d).clamp(8.0, 40.0),
        }
    }

    fn shortcuts(&mut self, ctx: &egui::Context, actions: &mut Vec<Action>) {
        let cmd = Modifiers::COMMAND;
        let cmd_shift = Modifiers::COMMAND | Modifiers::SHIFT;
        // more specific chords first: consume_shortcut ignores extra shift
        let table: [(Modifiers, Key, Action); 17] = [
            (cmd_shift, Key::S, Action::SaveAs),
            (cmd, Key::S, Action::Save),
            (cmd, Key::N, Action::New),
            (cmd, Key::O, Action::Open),
            (cmd, Key::W, Action::Close(self.active)),
            (cmd, Key::Q, Action::Quit),
            (cmd, Key::F, Action::Find(false)),
            (cmd, Key::H, Action::Find(true)),
            (cmd, Key::G, Action::Goto),
            (cmd, Key::Slash, Action::ToggleComment),
            (cmd, Key::Equals, Action::Zoom(1.0)),
            (cmd, Key::Plus, Action::Zoom(1.0)),
            (cmd, Key::Minus, Action::Zoom(-1.0)),
            (Modifiers::SHIFT, Key::F3, Action::FindNext(false)),
            (Modifiers::NONE, Key::F3, Action::FindNext(true)),
            (Modifiers::NONE, Key::F8, Action::NextProblem),
            (Modifiers::NONE, Key::F1, Action::Guide),
        ];
        ctx.input_mut(|i| {
            for (m, k, a) in table {
                if i.consume_shortcut(&KeyboardShortcut::new(m, k)) {
                    actions.push(a);
                }
            }
        });
        if self.find.open && ctx.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Escape)) {
            self.find.open = false;
            let id = egui::Id::new(("editor", self.doc().id));
            ctx.memory_mut(|m| m.request_focus(id));
        }
    }

    fn menu_bar(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        let item = |ui: &mut egui::Ui, label: &str, shortcut: &str| -> bool {
            let clicked = ui.add(egui::Button::new(label).shortcut_text(shortcut)).clicked();
            if clicked {
                ui.close_menu();
            }
            clicked
        };
        egui::menu::bar(ui, |ui| {
            ui.menu_button("File", |ui| {
                if item(ui, "New", "Ctrl+N") {
                    actions.push(Action::New);
                }
                if item(ui, "Open...", "Ctrl+O") {
                    actions.push(Action::Open);
                }
                if item(ui, "Import drawing for CAM...", "") {
                    actions.push(Action::ImportDrawing);
                }
                ui.menu_button("Open recent", |ui| {
                    if self.settings.recent.is_empty() {
                        ui.weak("No recent files");
                    }
                    for p in &self.settings.recent {
                        if ui.button(p.display().to_string()).clicked() {
                            actions.push(Action::OpenPath(p.clone()));
                            ui.close_menu();
                        }
                    }
                });
                ui.separator();
                if self.settings.layout == Layout::Cam && self.docs.get(self.active).is_some_and(|d| d.posting_job().is_some()) {
                    if item(ui, "Save job", "Ctrl+S") {
                        actions.push(Action::SaveJob);
                    }
                    if item(ui, "Save job as...", "Ctrl+Shift+S") {
                        actions.push(Action::SaveJobAs);
                    }
                    let program = self.docs.get(self.active).is_some_and(|d| !d.text.trim().is_empty());
                    ui.add_enabled_ui(program, |ui| {
                        if item(ui, "Save NC", "") {
                            actions.push(Action::SaveProgram);
                        }
                        if item(ui, "Save NC as...", "") {
                            actions.push(Action::SaveProgramAs);
                        }
                    });
                } else {
                    if item(ui, "Save", "Ctrl+S") {
                        actions.push(Action::Save);
                    }
                    if item(ui, "Save as...", "Ctrl+Shift+S") {
                        actions.push(Action::SaveAs);
                    }
                }
                ui.menu_button("Unsaved work", |ui| {
                    ui.checkbox(&mut self.settings.autosave, "Keep unsaved work against a crash")
                        .on_hover_text("Every program with changes that have not been saved, and the CAM job it is posted from, is written every so often to a folder of BiCAM's own, never over your file. If BiCAM closes without warning, the next time it starts it offers what was kept. Saving, or closing BiCAM as usual, clears the kept copy away");
                    ui.horizontal(|ui| {
                        ui.label("Keep it every");
                        ui.add_enabled(self.settings.autosave, egui::DragValue::new(&mut self.settings.autosave_secs).range(5..=600).suffix(" s")).on_hover_text("How many seconds go by between one keeping and the next, while there are changes to keep");
                    });
                    let n = self.recovered.len();
                    if ui.add_enabled(n > 0, egui::Button::new(if n > 0 { format!("Recovered work ({})...", n) } else { "Recovered work...".to_string() })).on_hover_text("What BiCAM kept before it last closed without warning, to restore or discard").clicked() {
                        self.recovered_open = true;
                        ui.close_menu();
                    }
                });
                ui.separator();
                if item(ui, "Close tab", "Ctrl+W") {
                    actions.push(Action::Close(self.active));
                }
                if item(ui, "Quit", "Ctrl+Q") {
                    actions.push(Action::Quit);
                }
            });
            ui.menu_button("Edit", |ui| {
                ui.weak("Undo / redo: Ctrl+Z / Ctrl+Y");
                ui.separator();
                if item(ui, "Find...", "Ctrl+F") {
                    actions.push(Action::Find(false));
                }
                if item(ui, "Replace...", "Ctrl+H") {
                    actions.push(Action::Find(true));
                }
                if item(ui, "Go to line...", "Ctrl+G") {
                    actions.push(Action::Goto);
                }
                if item(ui, "Next problem", "F8") {
                    actions.push(Action::NextProblem);
                }
                ui.separator();
                ui.checkbox(&mut self.settings.predict, "Predictive text")
                    .on_hover_text("Suggest G and M codes, and the next line number, as you type");
                ui.checkbox(&mut self.settings.check_sequence, "Check sequence")
                    .on_hover_text("Codes in the wrong order or company: an M code other than M6 beside a T word, a spindle started with no speed, a tool change with cutter compensation on, a missing or wrong G43 H");
                ui.checkbox(&mut self.settings.check_practice, "Check best practice")
                    .on_hover_text("Things that run but should not: a tap, reamer, boring bar or thread mill going into solid material or past the drilled depth, a tap fed without a tapping cycle or at the wrong feed, deep holes drilled without pecking");
                if item(ui, "Toggle comment", "Ctrl+/") {
                    actions.push(Action::ToggleComment);
                }
                let can_undo = !self.docs[self.active].tool_undo.is_empty();
                if ui.add_enabled(can_undo, egui::Button::new("Undo tool operation")).clicked() {
                    actions.push(Action::UndoTool);
                    ui.close_menu();
                }
            });
            ui.menu_button("Tools", |ui| {
                if item(ui, "Renumber lines...", "") {
                    self.tools.renumber_open = true;
                }
                if item(ui, "Remove line numbers", "") {
                    actions.push(Action::Tool(Tool::RemoveNumbers));
                }
                ui.separator();
                if item(ui, "Remove comments", "") {
                    actions.push(Action::Tool(Tool::StripComments));
                }
                if item(ui, "Remove blank lines", "") {
                    actions.push(Action::Tool(Tool::RemoveBlank));
                }
                if item(ui, "Upper case", "") {
                    actions.push(Action::Tool(Tool::Uppercase));
                }
                if item(ui, "Normalise spacing", "") {
                    actions.push(Action::Tool(Tool::Spacing));
                }
                if item(ui, "Pad codes (G1 -> G01)", "") {
                    actions.push(Action::Tool(Tool::Pad(true)));
                }
                if item(ui, "Unpad codes (G01 -> G1)", "") {
                    actions.push(Action::Tool(Tool::Pad(false)));
                }
                ui.separator();
                if item(ui, "Transform (move, rotate, scale, mirror, feed)...", "") {
                    self.tools.transform_open = true;
                }
                // a switch: on when the program carries the restated calls
                let mut restated = transform::has_restated_pallets(&self.docs[self.active].text);
                if ui
                    .checkbox(&mut restated, "Call the pallet at every tool change")
                    .on_hover_text("After each tool change, call the pallet that tool works on (M71 / M72). Then restarting the program at any tool brings in the right pallet first. Untick to take the calls out again")
                    .changed()
                {
                    actions.push(Action::Tool(Tool::RestatePallets(restated)));
                    ui.close_menu();
                }
                ui.separator();
                // the units the program is in, and its conversion to the other
                let kind = self.units_kind();
                let units = self.docs[self.active].units_now(kind).clone();
                ui.weak(units_label(&units)).on_hover_text(units.says());
                if units_items(ui, &units, actions) {
                    ui.close_menu();
                }
                ui.separator();
                // (the two programs are shown beside the editor, which the CAM layout does not have)
                let editing = self.settings.layout == Layout::Machinist;
                if ui.add_enabled(editing, egui::Button::new("Compare with...")).on_hover_text("Show this program side by side with another that is open, or with a file, and mark the lines that were changed, added or removed").on_disabled_hover_text("Programs are compared in the Machinist layout, beside the editor").clicked() {
                    actions.push(Action::Compare);
                    ui.close_menu();
                }
            });
            ui.menu_button("View", |ui| {
                ui.checkbox(&mut self.settings.show_preview, "Toolpath preview");
                ui.separator();
                ui.label("Layout");
                ui.radio_value(&mut self.settings.layout, Layout::Machinist, "Machinist (preview on top, icon rail)");
                ui.radio_value(&mut self.settings.layout, Layout::Cam, "CAM (operations, viewer and code)");
                ui.separator();
                ui.checkbox(&mut self.settings.dark, "Dark theme");
                ui.menu_button("3D mouse", |ui| {
                    match self.mouse3d.name() {
                        Some(name) => ui.label(RichText::new(format!("\u{2714} {}", name)).color(ui.visuals().strong_text_color())),
                        None => ui.label(RichText::new("None found. Plug one in: it is looked for every 2 seconds").color(ui.visuals().weak_text_color())),
                    };
                    ui.separator();
                    ui.label("Push it sideways to pan, towards you to zoom, twist and tilt to turn the 3D view. First button: fit. Second: top view.");
                    ui.add(egui::Slider::new(&mut self.settings.mouse3d_speed, 0.2..=3.0).text("speed"));
                    ui.checkbox(&mut self.settings.mouse3d_flip[0], "Pan the other way");
                    ui.checkbox(&mut self.settings.mouse3d_flip[1], "Zoom the other way");
                    ui.checkbox(&mut self.settings.mouse3d_flip[2], "Turn the other way");
                });
                if item(ui, "Larger text", "Ctrl+=") {
                    actions.push(Action::Zoom(1.0));
                }
                if item(ui, "Smaller text", "Ctrl+-") {
                    actions.push(Action::Zoom(-1.0));
                }
            });
            ui.menu_button("Machine", |ui| {
                if item(ui, "Tool library...", "") {
                    self.library_open = true;
                }
                if item(ui, "Speeds and feeds...", "") {
                    // showing the material of the job in hand, if there is one
                    let i = self.active.min(self.docs.len() - 1);
                    if let Some(c) = self.docs[i].cam.as_ref() {
                        self.feeds_material = c.job.material;
                    }
                    self.feeds_open = true;
                }
                ui.separator();
                if item(ui, "Send to machine...", "") {
                    actions.push(Action::SendWindow);
                }
                if item(ui, "Receive from machine...", "") {
                    actions.push(Action::SendWindow);
                }
                ui.separator();
                ui.checkbox(&mut self.settings.auto_detect, "Detect mill / lathe / printer automatically")
                    .on_hover_text("Choose the kind of controller from the program itself, each time it changes or you switch tabs");
                ui.separator();
                ui.label("Controller");
                for d in Dialect::ALL {
                    ui.radio_value(&mut self.settings.dialect, d, d.name());
                }
                ui.separator();
                ui.horizontal(|ui| {
                    ui.label("Rapid rate");
                    ui.add(
                        egui::DragValue::new(&mut self.settings.rapid_rate)
                            .range(100.0..=200_000.0)
                            .speed(50.0)
                            .suffix(" mm/min"),
                    );
                })
                .response
                .on_hover_text("Traverse speed used to estimate the time of G0 moves");
            });
            ui.menu_button("Help", |ui| {
                if item(ui, "Open mill sample", "") {
                    actions.push(Action::Sample(false));
                }
                if item(ui, "Open 3D-printer sample", "") {
                    actions.push(Action::Sample(true));
                }
                ui.separator();
                if item(ui, "Quick start guide", "F1") {
                    self.guide_open = true;
                }
                if item(ui, "Keyboard shortcuts", "") {
                    self.shortcuts = true;
                }
                if item(ui, "Check for updates...", "") {
                    self.update.open = true;
                    let ctx = ui.ctx().clone();
                    self.update_look(&ctx);
                }
                if item(ui, "About", "") {
                    self.about = true;
                }
            });
        });
    }

    fn toolbar(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        if self.settings.layout == Layout::Cam {
            self.cam_toolbar(ui, actions);
            return;
        }
        let pal = Palette::new(self.settings.dark);
        let theme = crate::theme::Theme::new(self.settings.dark);
        let doc = &self.docs[self.active];
        let can_undo_tool = !doc.tool_undo.is_empty();
        let dirty = doc.dirty;
        let errors = doc.analysis.count(Severity::Error);
        let warnings = doc.analysis.count(Severity::Warning);
        // the checker's verdict, as its badge says it
        let (verdict, verdict_colour) = if errors > 0 {
            (format!("{} error{}", errors, if errors == 1 { "" } else { "s" }), pal.error)
        } else if warnings > 0 {
            (format!("{} warning{}", warnings, if warnings == 1 { "" } else { "s" }), pal.warning)
        } else {
            ("No problems".to_string(), theme.ok)
        };
        // whether a machine is on the other end of the link
        let connected = self.send.link.is_some();
        let link = if connected { "CONNECTED" } else { "OFFLINE" };
        // ---- how much of the wording there is room for -------------------------------------------------------
        // Every button is a picture with its name beside it, and the names are as full as the window has room
        // for. As it narrows the word "Controller" goes first, then "Send to Machine" is "Send", then "Find &
        // Replace" is "Find", and at the last the pictures stand alone, with their tooltips to say what they are.
        const WORDS: f32 = 12.5;
        const GAP: f32 = 6.0;
        let find_name = |level: usize| if level < 3 { "Find & Replace" } else { "Find" };
        let send_name = |level: usize| if level < 2 { "Send to Machine" } else { "Send" };
        let dialect_name = self.settings.dialect.name();
        let (level, right_needs) = {
            let body = egui::TextStyle::Body.resolve(ui.style());
            let wide = |s: &str| ui.fonts(|f| f.layout_no_wrap(s.to_string(), body.clone(), egui::Color32::WHITE).size().x);
            let right = |level: usize| -> f32 {
                let mut w = Pill::width(ui, link, level < 4) + GAP;
                if level < 1 {
                    w += wide("Controller:") + GAP;
                }
                // (the Auto switch, and the list of controllers with its arrow)
                w + wide("Auto") + 8.0 + GAP + wide(dialect_name) + 30.0
            };
            let left = |level: usize| -> f32 {
                let named = level < 4;
                let mut w = 0.0;
                for name in ["New", "Open", "Save", find_name(level), "Go to Line", "Syntax Check", "Comment", "Renumber", "Transform", send_name(level), "Receive"] {
                    w += IconButton::width(ui, name, WORDS, named) + GAP;
                }
                if can_undo_tool {
                    w += IconButton::width(ui, "Undo tool", WORDS, named) + GAP;
                }
                // (the verdict's badge, and the three lines between the groups)
                w + Pill::width(ui, &verdict, named) + GAP + 3.0 * (1.0 + GAP)
            };
            let room = ui.available_width() - 6.0;
            let level = (0..4).find(|l| left(*l) + right(*l) <= room).unwrap_or(4);
            (level, right(level))
        };
        let named = level < 4;
        let btn = |ui: &mut egui::Ui, icon: Icon, label: &str, tip: &str, color: Option<egui::Color32>| -> bool {
            ui.add(IconButton::new(icon, label).named(named).size(WORDS).colour(color)).on_hover_text(tip).clicked()
        };
        // (the buttons flow onto another row when the window is too narrow for one: nothing is cut off)
        ui.horizontal_wrapped(|ui| {
            // (a button that does not fit goes to the next row whole: its name is never folded to fit)
            ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
            ui.spacing_mut().item_spacing.x = if named { GAP } else { 2.0 };
            // ---- file ---------------------------------------------------------
            if btn(ui, Icon::New, "New", "New file (Ctrl+N)", None) {
                actions.push(Action::New);
            }
            if btn(ui, Icon::Open, "Open", "Open a file (Ctrl+O)", None) {
                actions.push(Action::Open);
            }
            // bright while there is something to save
            let save_color = if dirty { Some(ui.visuals().strong_text_color()) } else { Some(ui.visuals().weak_text_color()) };
            if btn(ui, Icon::Save, "Save", if dirty { "Save (Ctrl+S)" } else { "Save (Ctrl+S). Nothing has changed since the last save" }, save_color) {
                actions.push(Action::Save);
            }
            ui.add(egui::Separator::default().spacing(1.0));
            // ---- find your way around --------------------------------------------
            if btn(ui, Icon::Find, find_name(level), "Find, and replace (Ctrl+H). Ctrl+F opens it to find only", None) {
                actions.push(Action::Find(true));
            }
            if btn(ui, Icon::GoTo, "Go to Line", "Go to a line number (Ctrl+G)", None) {
                actions.push(Action::Goto);
            }
            // the checker: what it found, and a badge with its verdict that steps through the problems
            if btn(ui, Icon::Check, "Syntax Check", "The program is checked as you type. Click for the list of what the checker found", None) {
                self.bottom_tab = BottomTab::Problems;
                self.settings.rail_open = true;
                self.settings.show_bottom = true;
            }
            if ui.add(Pill::new(&verdict, verdict_colour).named(named)).on_hover_text("Jump to the next problem (F8)").clicked() {
                actions.push(Action::NextProblem);
            }
            ui.add(egui::Separator::default().spacing(1.0));
            // ---- change the program ------------------------------------------------
            if btn(ui, Icon::Comment, "Comment", "Comment or uncomment the selected lines (Ctrl+/)", None) {
                actions.push(Action::ToggleComment);
            }
            if btn(ui, Icon::Renumber, "Renumber", "Renumber the N words...", None) {
                self.tools.renumber_open = true;
            }
            if btn(ui, Icon::Transform, "Transform", "Move, rotate, scale or mirror the program, or scale its feeds...", None) {
                self.tools.transform_open = true;
            }
            // only there when there is something to take back
            if can_undo_tool && btn(ui, Icon::Undo, "Undo tool", "Undo the last Tools operation", None) {
                actions.push(Action::UndoTool);
            }
            ui.add(egui::Separator::default().spacing(1.0));
            // ---- the machine -------------------------------------------------------
            if btn(ui, Icon::Send, send_name(level), "Send this program to the machine...", None) {
                actions.push(Action::SendWindow);
            }
            if btn(ui, Icon::Receive, "Receive", "Receive a program from the machine...", None) {
                actions.push(Action::SendWindow);
            }
            // (what stands at the right has a row of its own when there is not room left for it on this one)
            if ui.available_size_before_wrap().x < right_needs {
                ui.end_row();
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = GAP;
                egui::ComboBox::from_id_salt("toolbar_dialect")
                    .selected_text(self.settings.dialect.name())
                    .show_ui(ui, |ui| {
                        for d in Dialect::ALL {
                            ui.selectable_value(&mut self.settings.dialect, d, d.name());
                        }
                    })
                    .response
                    .on_hover_text("The machine this program is checked and previewed for");
                ui.toggle_value(&mut self.settings.auto_detect, "Auto")
                    .on_hover_text("Choose mill, lathe or 3D printer from the program itself, each time it changes or you switch tabs");
                if level < 1 {
                    ui.label("Controller:");
                }
                // ---- the link to the machine ------------------------------------------
                let (colour, tip) = if connected {
                    (theme.ok, format!("Connected to {}. Click for the link to the machine", if self.settings.port.path == sender::SIM_PORT { "the simulated machine" } else { self.settings.port.path.as_str() }))
                } else {
                    (ui.visuals().weak_text_color(), "Not connected to a machine. Click to set up the link and connect".to_string())
                };
                if ui.add(Pill::new(link, colour).named(named)).on_hover_text(tip).clicked() {
                    actions.push(Action::SendWindow);
                }
            });
        });
    }

    /// The program at a glance, as a tip shows it: what kind it is, how long it runs, its tools and its size.
    fn overview_tip(ui: &mut egui::Ui, a: &Analysis, dialect: Dialect) {
        let st = &a.stats;
        let (errors, warnings) = (a.count(Severity::Error), a.count(Severity::Warning));
        let (k, unit) = if st.metric { (1.0, "mm") } else { (1.0 / 25.4, "in") };
        let kind = if st.lathe && st.live_tooling {
            "Mill-turn"
        } else if st.lathe {
            "Lathe"
        } else if dialect.is_printer() {
            "3D print"
        } else {
            match st.rotary_used.iter().filter(|u| **u).count() {
                0 => "3-axis mill",
                1 => "4-axis mill",
                _ => "5-axis mill",
            }
        };
        // lathe moves are stored as [z, 0, radius]
        let size = st.cut_bounds.or(st.bounds).map(|(lo, hi)| {
            if st.lathe {
                format!("{:.1} dia x {:.1} {}", hi[2].abs().max(lo[2].abs()) * 2.0 * k, (hi[0] - lo[0]) * k, unit)
            } else {
                format!("{:.1} x {:.1} x {:.1} {}", (hi[0] - lo[0]) * k, (hi[1] - lo[1]) * k, (hi[2] - lo[2]) * k, unit)
            }
        });
        let tools = st.tools.len();
        ui.label(RichText::new("Program overview").strong());
        egui::Grid::new("overview_tip").num_columns(2).spacing([14.0, 4.0]).show(ui, |ui| {
            let weak = ui.visuals().weak_text_color();
            let mut row = |a: &str, b: String| {
                ui.label(RichText::new(a).color(weak));
                ui.label(RichText::new(b).monospace());
                ui.end_row();
            };
            row("Kind", kind.to_string());
            row("Run time", format!("about {}", format_duration(st.time)));
            row("Lines", a.lines.len().to_string());
            row("Tools", if tools == 0 { "none".to_string() } else { format!("{} ({} changes)", st.tools.iter().map(|t| format!("T{}", t)).collect::<Vec<_>>().join(" "), st.tool_changes) });
            row("Cutting", format!("{:.1} {}", st.feed_len * k, unit));
            row("Rapid", format!("{:.1} {}", st.rapid_len * k, unit));
            if let Some(sz) = &size {
                row("Cut size", sz.clone());
            }
            if st.wcs_used.len() > 1 {
                row("Work offsets", st.wcs_used.iter().map(|w| bicam::gcode::interp::wcs_name(*w)).collect::<Vec<_>>().join(" "));
            }
            if st.pallet_changes > 0 {
                row("Pallets", format!("{} ({} changes)", st.pallets_used.iter().map(|p| p.to_string()).collect::<Vec<_>>().join(", "), st.pallet_changes));
            }
            row("Problems", if errors + warnings == 0 { "none".to_string() } else { format!("{} errors, {} warnings", errors, warnings) });
        });
        ui.label(RichText::new("Click for the full statistics").size(11.0).color(ui.visuals().weak_text_color()));
    }

    fn tab_bar(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        let accent = crate::theme::Theme::new(self.settings.dark).accent;
        egui::ScrollArea::horizontal().show(ui, |ui| {
            ui.horizontal(|ui| {
                for (i, d) in self.docs.iter().enumerate() {
                    let label = d.tab_name(self.settings.layout);
                    let r = ui
                        .scope(|ui| {
                            // (the tab in front is a shade lighter than the strip, not a block of colour)
                            ui.visuals_mut().selection.bg_fill = ui.visuals().window_fill;
                            ui.spacing_mut().button_padding = egui::vec2(8.0, 4.0);
                            ui.selectable_label(i == self.active, label)
                        })
                        .inner;
                    if i == self.active {
                        let under = r.rect.bottom() + 1.0;
                        ui.painter().hline(r.rect.x_range(), under, egui::Stroke::new(2.0_f32, accent));
                    }
                    let job = d.posting_job().filter(|_| self.settings.layout == Layout::Cam);
                    let r = match (job, &d.path) {
                        (Some(c), _) if d.job_unsaved() => r.on_hover_text(match &c.job_path {
                            Some(p) => format!("{}\nThe job has changes that are not saved: Save job, or Ctrl+S", p.display()),
                            None => "The job has not been saved: Save job, or Ctrl+S. (Save NC saves its program only)".to_string(),
                        }),
                        (Some(c), _) if c.job_path.is_some() => r.on_hover_text(c.job_path.as_ref().map_or(String::new(), |p| p.display().to_string())),
                        (_, Some(p)) => r.on_hover_text(p.display().to_string()),
                        _ => r,
                    };
                    if r.clicked() {
                        self.active = i;
                    }
                    if r.middle_clicked() {
                        actions.push(Action::Close(i));
                    }
                    if ui.add(egui::Button::new("\u{00D7}").small().frame(false)).on_hover_text("Close").clicked() {
                        actions.push(Action::Close(i));
                    }
                    ui.separator();
                }
                if ui.small_button("+").on_hover_text("New file").clicked() {
                    actions.push(Action::New);
                }
            });
        });
    }

    fn status_bar(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        let update_says = self.update_says();
        let pal = Palette::new(self.settings.dark);
        // the units the program in the editor is written in (the Machinist layout is where the editor is)
        let kind = self.units_kind();
        let units = (self.settings.layout == Layout::Machinist).then(|| self.docs[self.active].units_now(kind).clone());
        let doc = &self.docs[self.active];
        let (e, w, n) = (
            doc.analysis.count(Severity::Error),
            doc.analysis.count(Severity::Warning),
            doc.analysis.count(Severity::Info),
        );
        let theme = crate::theme::Theme::new(self.settings.dark);
        let mut open_tools = false;
        ui.horizontal(|ui| {
            // the bar is small and quiet: it is there to be glanced at
            ui.spacing_mut().item_spacing.x = 7.0;
            for style in [egui::TextStyle::Body, egui::TextStyle::Button] {
                ui.style_mut().text_styles.insert(style, egui::FontId::proportional(12.5));
            }
            let quiet = ui.visuals().text_color().gamma_multiply(0.82);
            ui.visuals_mut().override_text_color = Some(quiet);
            let weak = ui.visuals().weak_text_color();
            // (a dot between one thing and the next)
            let dot = |ui: &mut egui::Ui| {
                ui.label(RichText::new("\u{2022}").size(9.5).color(weak));
            };
            ui.label(format!("Ln {}, Col {}", doc.editor.cursor_line + 1, doc.editor.cursor_col + 1));
            dot(ui);
            ui.label(format!("{} lines", doc.analysis.lines.len()));
            dot(ui);
            // what the checker found: a green tick where there is nothing, and the worst of it in its colour
            let count = |n: usize, what: &str| format!("{} {}{}", n, what, if n == 1 { "" } else { "s" });
            let mut found = format!("{}, {}", count(e, "error"), count(w, "warning"));
            if n > 0 {
                found += &format!(", {}", count(n, "note"));
            }
            let (sign, colour) = if e > 0 { (Icon::Alert, Some(pal.error)) } else if w > 0 { (Icon::Alert, Some(pal.warning)) } else { (Icon::Check, None) };
            let problems = ui
                .horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    crate::icons::mark(ui, sign, colour.unwrap_or(theme.ok));
                    let found = RichText::new(found);
                    ui.add(egui::Label::new(match colour { Some(c) => found.color(c), None => found }).sense(egui::Sense::click()))
                })
                .inner
                .on_hover_text("Show problems");
            if problems.clicked() {
                // (the list is on the rail's panel, which may be shut)
                self.settings.rail_open = true;
                self.settings.show_bottom = true;
                self.bottom_tab = BottomTab::Problems;
            }
            dot(ui);
            let run_time = format!("Run time ~{}", format_duration(doc.analysis.stats.time));
            if self.settings.layout == Layout::Machinist {
                // (the program at a glance on hover, and the full statistics on a click)
                let dialect = self.settings.dialect;
                let run = ui.add(egui::Label::new(run_time).sense(egui::Sense::click())).on_hover_ui(|ui| Self::overview_tip(ui, &doc.analysis, dialect));
                if run.clicked() {
                    self.bottom_tab = BottomTab::Stats;
                    self.settings.rail_open = true;
                    self.settings.show_bottom = true;
                }
            } else {
                ui.label(run_time);
            }
            // the program's tools: how many there are, and a click for the list of them over the viewer
            let n_tools = doc.analysis.stats.tools.len();
            if n_tools > 0 {
                dot(ui);
                let dialect = self.settings.dialect;
                let colour = ui.visuals().text_color();
                let said = ui
                    .add(egui::Button::new(RichText::new(format!("{} tool{}", n_tools, if n_tools == 1 { "" } else { "s" })).color(colour)).frame(false))
                    .on_hover_ui(|ui| {
                        Self::overview_tip(ui, &doc.analysis, dialect);
                        ui.weak("Click for the list of tools");
                    });
                if said.clicked() {
                    open_tools = true;
                }
            }
            dot(ui);
            // In the CAM layout what matters is the post the job's program is written by. The name of how the
            // text is read, which is a setting of the window, would pass for it there: "Fanuc / Haas lathe"
            // under a job posted for a Citizen.
            match doc.cam.as_deref().filter(|_| self.settings.layout == Layout::Cam).and_then(|c| post_named(&c.job)) {
                Some(post) => ui.label(format!("Post: {post}")).on_hover_text("The post this job's program is written by: Post in the list of toolpaths, or Machine on a lathe"),
                None => ui.label(self.settings.dialect.name()),
            };
            if let Some(units) = &units {
                dot(ui);
                // amber when the program does not say, or says one thing and looks like the other
                let doubt = units.stated.is_none() || units.doubtful();
                let said = ui
                    .add(egui::Button::new(RichText::new(units_label(units)).color(if doubt { pal.warning } else { quiet })).frame(false))
                    .on_hover_text(format!("{}.\nClick to convert the program, or to write its units at the top", units.says()));
                let id = ui.make_persistent_id("units_menu");
                if said.clicked() {
                    ui.memory_mut(|m| m.toggle_popup(id));
                }
                egui::popup_above_or_below_widget(ui, id, &said, egui::AboveOrBelow::Above, egui::PopupCloseBehavior::CloseOnClick, |ui| {
                    ui.set_min_width(300.0);
                    ui.add(egui::Label::new(units.says()).wrap());
                    ui.separator();
                    units_items(ui, units, actions);
                });
            }
            if let Some((msg, _)) = &self.status {
                dot(ui);
                ui.weak(msg);
            }
            // a newer version of BiCAM: out, on its way, or in place for the next start
            if let Some(says) = update_says {
                dot(ui);
                if ui.add(egui::Button::new(RichText::new(says).color(theme.ok)).frame(false)).on_hover_text("Click for what is new in it").clicked() {
                    self.update.open = true;
                }
            }
        });
        if open_tools {
            // (the list opens under the viewer's row of buttons, so the viewer has to be showing)
            self.settings.show_preview = true;
            self.docs[self.active].preview.open_tools();
        }
    }

    fn bottom_panel(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>, show_tabs: bool) {
        let pal = Palette::new(self.settings.dark);
        let dialect = self.settings.dialect;
        // the toolpaths in the program are found afresh whenever it has changed
        {
            let d = &mut self.docs[self.active];
            if d.toolpaths.as_ref().map(|x| x.0) != Some(d.analysis_rev) {
                d.toolpaths = Some((d.analysis_rev, bicam::gcode::detect::detect(&d.text, &d.analysis)));
            }
        }
        let doc = &self.docs[self.active];
        let weak = ui.visuals().weak_text_color();
        // ---- which report, and a way to put it away ---------------------------------
        if show_tabs {
            ui.horizontal(|ui| {
                let n = doc.analysis.diagnostics.len();
                for (tab, label) in [
                    (BottomTab::Problems, format!("Problems ({})", n)),
                    (BottomTab::Paths, "Toolpaths".to_string()),
                    (BottomTab::Stats, "Statistics".to_string()),
                    (BottomTab::State, "Machine state".to_string()),
                    (BottomTab::Reference, "Code reference".to_string()),
                ] {
                    ui.selectable_value(&mut self.bottom_tab, tab, label);
                }
            });
        } else {
            ui.add_space(2.0);
            ui.horizontal(|ui| {
                let title = match self.bottom_tab {
                    BottomTab::Problems => "Problems",
                    BottomTab::Paths => "Toolpaths in this program",
                    BottomTab::Stats => "Statistics",
                    BottomTab::State => "Machine state",
                    BottomTab::Reference => "Code reference",
                };
                ui.label(RichText::new(title).size(15.0).strong());
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.small_button("Close").on_hover_text("Put this panel away").clicked() {
                        self.settings.rail_open = false;
                    }
                });
            });
        }
        ui.separator();
        // a small grey heading over each group of facts
        let heading = |ui: &mut egui::Ui, text: &str| {
            ui.add_space(6.0);
            ui.label(RichText::new(text).size(11.5).color(weak));
        };
        // one fact: a dim label and its value
        let fact = |ui: &mut egui::Ui, label: &str, value: String| {
            ui.label(RichText::new(label).color(weak));
            ui.label(RichText::new(value).monospace());
            ui.end_row();
        };
        match self.bottom_tab {
            BottomTab::Paths => {
                let Some((_, found)) = doc.toolpaths.as_ref() else { return };
                let job_model = doc.cam.as_ref().and_then(|c| c.model_info.as_ref());
                let n = |v: f64| format!("{:.3}", v).trim_end_matches('0').trim_end_matches('.').to_string();
                let clock = |s: f64| if s >= 3600.0 { format!("{} h {:02} min", (s / 3600.0) as u64, ((s % 3600.0) / 60.0) as u64) } else if s >= 60.0 { format!("{} min {:02} s", (s / 60.0) as u64, (s % 60.0) as u64) } else { format!("{:.0} s", s) };
                egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    // ---- a CAM job's own model, known whether or not there is a program yet ----
                    if job_model.is_some() {
                        heading(ui, "THE MODEL");
                        model_body(ui, job_model, true);
                        ui.add_space(4.0);
                    }
                    if found.paths.is_empty() {
                        ui.add_space(18.0);
                        ui.vertical_centered(|ui| {
                            ui.label("No toolpaths found");
                            ui.label(RichText::new("A toolpath is found where a tool cuts: this program has no cutting moves yet.").color(weak));
                        });
                        return;
                    }
                    // ---- how they were found, and what the program says of what it was made from ----
                    ui.label(RichText::new(if found.declared { "Read from the program's own remarks, and checked against its moves." } else { "Worked out from the program's moves: it does not say what its toolpaths are." }).color(weak));
                    // (the model first, then how it is held, then the program itself: each under its own heading)
                    for (title, keys) in [("THE MODEL", &["Model", "Shape", "Holes", "To cut away"][..]), ("STOCK AND SETUP", &["Stock", "Setup", "Held by"][..]), ("THE PROGRAM", &["Cuts within", "Units", "Toolpaths"][..])] {
                        // (the model was shown above from the job itself, where there is one)
                        if title == "THE MODEL" && job_model.is_some() {
                            continue;
                        }
                        let rows: Vec<&(String, String)> = found.info.iter().filter(|i| keys.contains(&i.0.as_str())).collect();
                        if rows.is_empty() {
                            if title == "THE MODEL" {
                                heading(ui, title);
                                ui.add(egui::Label::new(RichText::new("This program does not say what it was made from. A program posted by BiCAM does, with Information ticked under Post.").color(weak)).wrap());
                            }
                            continue;
                        }
                        heading(ui, title);
                        egui::Grid::new(("found_info", title)).num_columns(2).spacing([12.0, 3.0]).show(ui, |ui| {
                            for (what, says) in rows {
                                ui.label(RichText::new(what).color(weak));
                                // (each part of what is said on a line of its own: they are easier to find)
                                ui.vertical(|ui| {
                                    ui.spacing_mut().item_spacing.y = 1.0;
                                    for part in says.split('|').map(str::trim).filter(|p| !p.is_empty()) {
                                        ui.add(egui::Label::new(part).wrap());
                                    }
                                });
                                ui.end_row();
                            }
                        });
                    }
                    // ---- each toolpath: a heading that goes to it in the program, then what it does ----
                    for (k, p) in found.paths.iter().enumerate() {
                        ui.add_space(8.0);
                        ui.separator();
                        let on_it = doc.editor.cursor_line >= p.from_line && doc.editor.cursor_line <= p.to_line;
                        ui.horizontal(|ui| {
                            let title = RichText::new(format!("{}  {}", k + 1, p.name)).strong().size(14.0);
                            if ui.selectable_label(on_it, title).on_hover_text("Go to this toolpath in the program").clicked() {
                                actions.push(Action::Jump(p.from_line));
                            }
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                ui.label(RichText::new(format!("lines {} to {}", p.from_line + 1, p.to_line + 1)).color(weak).small());
                            });
                        });
                        egui::Grid::new(("found_path", k)).num_columns(2).spacing([12.0, 3.0]).show(ui, |ui| {
                            fact(ui, "Kind", p.kind.clone());
                            let tool = match (&p.tool_name, p.diameter) {
                                (name, Some(d)) if !name.is_empty() => format!("T{}  {}  ({} mm)", p.tool, name, n(d)),
                                (name, None) if !name.is_empty() => format!("T{}  {}", p.tool, name),
                                (_, Some(d)) => format!("T{}  ({} mm)", p.tool, n(d)),
                                _ => format!("T{}", p.tool),
                            };
                            fact(ui, "Tool", tool);
                            if let Some(v) = p.rpm {
                                fact(ui, "Spindle", format!("S{}", n(v)));
                            }
                            if let Some(v) = p.feed {
                                fact(ui, "Feed", format!("F{}", n(v)));
                            }
                            if let Some(v) = p.plunge {
                                fact(ui, "Plunge feed", format!("F{}", n(v)));
                            }
                            if let (Some(low), Some(high)) = (p.deepest, p.highest) {
                                fact(ui, "Cuts from", format!("Z{} down to Z{}", n(high), n(low)));
                            }
                            match (p.levels, p.step_down) {
                                (l, Some(step)) if l >= 2 => fact(ui, "Levels", format!("{}, {} mm apart", l, n(step))),
                                (l, None) if l >= 2 => fact(ui, "Levels", format!("{}", l)),
                                _ => {}
                            }
                            fact(ui, "Cutting", if p.cut >= 1000.0 { format!("{:.2} m", p.cut / 1000.0) } else { format!("{:.0} mm", p.cut) });
                            fact(ui, "Rapid travel", if p.rapid >= 1000.0 { format!("{:.2} m", p.rapid / 1000.0) } else { format!("{:.0} mm", p.rapid) });
                            fact(ui, "Time", clock(p.time));
                            if p.kind != "Turning" {
                                fact(ui, "Reach", format!("X{} to {}  Y{} to {}", n(p.lo[0]), n(p.hi[0]), n(p.lo[1]), n(p.hi[1])));
                            }
                        });
                        if !p.declared.is_empty() {
                            ui.add(egui::Label::new(RichText::new(format!("The program says: {}", p.declared.join(", "))).color(weak).small()).wrap());
                        }
                    }
                });
            }
            BottomTab::Problems => {
                let counts = [Severity::Error, Severity::Warning, Severity::Info].map(|s| doc.analysis.count(s));
                // the three kinds, each a switch for showing or hiding it
                ui.horizontal_wrapped(|ui| {
                    for (i, (sev, one, many)) in [(Severity::Error, "error", "errors"), (Severity::Warning, "warning", "warnings"), (Severity::Info, "note", "notes")].iter().enumerate() {
                        let text = format!("{} {}", counts[i], if counts[i] == 1 { one } else { many });
                        let color = if counts[i] > 0 { pal.severity(*sev) } else { weak };
                        ui.toggle_value(&mut self.problem_filter[i], RichText::new(text).color(color))
                            .on_hover_text(format!("Show or hide the {}", many));
                    }
                });
                // ---- attempting to fix what can be fixed ----
                let can_fix = doc.analysis.diagnostics.iter().filter(|d| bicam::gcode::fix::fixable(d)).count();
                // (a program a CAM job writes is written again whenever the job changes: a fix made in it would be
                // lost, so none is offered. What is wrong is put right in the job, and the program follows)
                let written = doc.cam.as_ref().is_some_and(|c| !c.from_program);
                if written && can_fix > 0 {
                    ui.add(egui::Label::new(RichText::new("This program is written by its CAM job, and written again whenever the job changes, so a fix made here would be lost. Put it right in the job instead (the toolpath, or Post in the tree), and the program follows.").color(weak).small()).wrap());
                }
                ui.horizontal_wrapped(|ui| {
                    if ui.add_enabled(can_fix > 0 && !written, egui::Button::new(format!("\u{1F527} Attempt to fix all ({})", can_fix))).on_disabled_hover_text(if written { "This program is written by its CAM job: a fix made here would be lost the next time the job writes it. Put it right in the job instead" } else { "Nothing here can be fixed automatically" }).on_hover_text("Tries every fix there is, then checks the program again. Each fix is the least change that clears its message: a character put right, an offset number supplied from the tool in the spindle, a cancel code added. Read what it did, and undo it if it is not what you meant").clicked() {
                        actions.push(Action::Fix(None));
                    }
                    if ui.add_enabled(!doc.tool_undo.is_empty(), egui::Button::new("Undo fix")).on_hover_text("Puts the program back as it was before the last fix or tool operation").clicked() {
                        actions.push(Action::UndoTool);
                    }
                });
                if !self.fix_report.is_empty() {
                    egui::CollapsingHeader::new(RichText::new(format!("What the last attempt did ({})", self.fix_report.len())).color(weak)).id_salt("fix_report").show(ui, |ui| {
                        for line in &self.fix_report {
                            ui.label(RichText::new(format!("\u{2022} {}", line)).small());
                        }
                    });
                }
                ui.add_space(4.0);
                egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    if doc.analysis.diagnostics.is_empty() {
                        ui.add_space(18.0);
                        ui.vertical_centered(|ui| {
                            ui.label(RichText::new("\u{2714}").size(26.0).color(pal.comment));
                            ui.label("No problems found");
                            ui.label(RichText::new("The program passed every check for this controller.").color(weak));
                        });
                        return;
                    }
                    let mut shown = 0;
                    for (k, d) in doc.analysis.diagnostics.iter().enumerate() {
                        let kind = match d.severity {
                            Severity::Error => 0,
                            Severity::Warning => 1,
                            Severity::Info => 2,
                        };
                        if !self.problem_filter[kind] {
                            continue;
                        }
                        shown += 1;
                        // the whole row is the button: dot, line number, what is wrong
                        let row = ui
                            .horizontal_top(|ui| {
                                let (dot, _) = ui.allocate_exact_size(egui::vec2(12.0, 18.0), egui::Sense::hover());
                                ui.painter().circle_filled(dot.center(), 4.0, pal.severity(d.severity));
                                ui.add_sized([40.0, 18.0], egui::Label::new(RichText::new(format!("{}", d.line + 1)).monospace().color(weak)).halign(egui::Align::RIGHT));
                                // (what can be fixed has its own button, before the message so that it stays in reach)
                                if bicam::gcode::fix::fixable(d) && ui.add_enabled(!written, egui::Button::new("Fix").small()).on_hover_text("Attempt to fix this one. The program is checked again afterwards, and Undo fix puts it back").on_disabled_hover_text("This program is written by its CAM job: a fix made here would be lost the next time the job writes it. Put it right in the job instead").clicked() {
                                    actions.push(Action::Fix(Some(k)));
                                }
                                ui.add(egui::Label::new(&d.message).wrap().sense(egui::Sense::click()))
                            })
                            .inner;
                        let row = row.on_hover_text(format!("{} on line {}. Click to go there", d.severity.label(), d.line + 1));
                        if row.clicked() {
                            actions.push(Action::Jump(d.line));
                        }
                        ui.add_space(1.0);
                    }
                    if shown == 0 {
                        ui.add_space(10.0);
                        ui.label(RichText::new("Everything is hidden by the switches above.").color(weak));
                    }
                });
            }
            BottomTab::Stats => {
                let s = &doc.analysis.stats;
                let (k, unit) = if s.metric { (1.0, "mm") } else { (1.0 / 25.4, "in") };
                egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    let wide = ui.available_width() > 620.0;
                    let grid = |ui: &mut egui::Ui, id: &str, add: &mut dyn FnMut(&mut egui::Ui)| {
                        egui::Grid::new(id).num_columns(2).spacing([16.0, 5.0]).show(ui, |ui| add(ui));
                    };
                    let general = |ui: &mut egui::Ui| {
                        heading(ui, "Time");
                        grid(ui, "st_time", &mut |ui| {
                            fact(ui, "Estimated run time", format_duration(s.time));
                            if s.dwell_time > 0.0 {
                                fact(ui, "of which dwelling", format_duration(s.dwell_time));
                            }
                        });
                        heading(ui, "Distance");
                        grid(ui, "st_dist", &mut |ui| {
                            fact(ui, "Cutting", format!("{:.2} {}", s.feed_len * k, unit));
                            fact(ui, "Rapid", format!("{:.2} {}", s.rapid_len * k, unit));
                            fact(ui, "Feed moves", s.feed_moves.to_string());
                            fact(ui, "Rapid moves", s.rapid_moves.to_string());
                            fact(ui, "Arcs", s.arc_moves.to_string());
                        });
                        heading(ui, "Feeds and speeds");
                        grid(ui, "st_feed", &mut |ui| {
                            fact(ui, "Feed rate", s.feed_range.map(|(a, b)| format!("{:.1} to {:.1} {}/min", a * k, b * k, unit)).unwrap_or("none set".into()));
                            fact(ui, "Spindle speed", s.spindle_range.map(|(a, b)| format!("{:.0} to {:.0} rpm", a, b)).unwrap_or("none set".into()));
                        });
                    };
                    let extents = |ui: &mut egui::Ui| {
                        heading(ui, "Tools");
                        grid(ui, "st_tools", &mut |ui| {
                            let tools = s.tools.iter().map(|t| format!("T{}", t)).collect::<Vec<_>>().join(" ");
                            fact(ui, "Used", if tools.is_empty() { "none".into() } else { tools });
                            fact(ui, "Tool changes", s.tool_changes.to_string());
                            if s.pallet_changes > 0 {
                                let pallets = s.pallets_used.iter().map(|p| p.to_string()).collect::<Vec<_>>().join(", ");
                                fact(ui, "Pallets", pallets);
                                fact(
                                    ui,
                                    "Pallet changes",
                                    format!("{} ({} allowed)", s.pallet_changes, format_duration(s.pallet_changes as f64 * bicam::gcode::interp::PALLET_CHANGE_SECS)),
                                );
                            }
                            if dialect.is_printer() {
                                fact(ui, "Filament", format!("{:.1} mm", s.filament));
                            }
                        });
                        if s.rotary_used.iter().any(|u| *u) || s.tcp {
                            heading(ui, "Rotary axes");
                            grid(ui, "st_rot", &mut |ui| {
                                let rot_names: [&str; 3] = if s.lathe { ["C", "", ""] } else { ["A", "B", "C"] };
                                for (i, name) in rot_names.iter().enumerate() {
                                    if s.rotary_used[i] {
                                        let (lo, hi) = s.rotary_range[i];
                                        fact(ui, name, format!("{:.3} to {:.3} deg", lo, hi));
                                    }
                                }
                                if s.tcp {
                                    fact(ui, "Tool centre point", "on".to_string());
                                }
                            });
                        }
                        heading(ui, &format!("Extents, {}", unit));
                        egui::Grid::new("st_ext").num_columns(4).spacing([14.0, 5.0]).show(ui, |ui| {
                            for head in ["", "from", "to", "size"] {
                                ui.label(RichText::new(head).size(11.5).color(weak));
                            }
                            ui.end_row();
                            // lathe moves are stored as [z, 0, radius]
                            let axes: [&str; 3] = if s.lathe { ["Z", "", "X radius"] } else { ["X", "Y", "Z"] };
                            for (what, b) in [("all moves", s.bounds), ("cutting", s.cut_bounds)] {
                                for (i, name) in axes.iter().enumerate().filter(|(_, n)| !n.is_empty()) {
                                    ui.label(RichText::new(format!("{} {}", name, what)).color(weak));
                                    match b {
                                        Some((lo, hi)) => {
                                            ui.label(RichText::new(format!("{:.3}", lo[i] * k)).monospace());
                                            ui.label(RichText::new(format!("{:.3}", hi[i] * k)).monospace());
                                            ui.label(RichText::new(format!("{:.3}", (hi[i] - lo[i]) * k)).monospace());
                                        }
                                        None => {
                                            ui.label(RichText::new("no moves").color(weak));
                                        }
                                    }
                                    ui.end_row();
                                }
                            }
                        });
                    };
                    if wide {
                        ui.columns(2, |cols| {
                            general(&mut cols[0]);
                            extents(&mut cols[1]);
                        });
                    } else {
                        general(ui);
                        extents(ui);
                    }
                    ui.add_space(8.0);
                    ui.label(RichText::new("Times ignore acceleration, so real runs take somewhat longer. Rapids use the rate set under Machine.").size(11.5).color(weak));
                });
            }
            BottomTab::State => {
                let line = doc.editor.cursor_line;
                match doc.analysis.snapshots.get(line) {
                    None => {
                        ui.label(RichText::new("Put the cursor on a line to see the machine's state there.").color(weak));
                    }
                    Some(s) => {
                        let unit = if s.metric { "mm" } else { "in" };
                        let lathe = doc.analysis.stats.lathe;
                        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                            ui.label(format!("After line {} has run", line + 1));
                            let wide = ui.available_width() > 620.0;
                            let position = |ui: &mut egui::Ui| {
                                heading(ui, &format!("Position, {}", unit));
                                egui::Grid::new("state_pos").num_columns(2).spacing([16.0, 5.0]).show(ui, |ui| {
                                    for (i, name) in ["X", "Y", "Z"].iter().enumerate() {
                                        if lathe && i == 1 && !doc.analysis.stats.y_axis {
                                            continue;
                                        }
                                        fact(ui, if lathe && i == 0 { "X diameter" } else { name }, format!("{:.4}", s.pos[i]));
                                    }
                                    let used = doc.analysis.stats.rotary_used;
                                    let rot_names: [&str; 3] = if lathe { ["C", "", ""] } else { ["A", "B", "C"] };
                                    for (i, name) in rot_names.iter().enumerate() {
                                        if used[i] {
                                            fact(ui, name, format!("{:.3} deg", s.rot[i]));
                                        }
                                    }
                                });
                                heading(ui, "Spindle and tool");
                                egui::Grid::new("state_tool").num_columns(2).spacing([16.0, 5.0]).show(ui, |ui| {
                                    fact(ui, "Feed rate", format!("{:.1} {}/min", s.feed, unit));
                                    fact(
                                        ui,
                                        "Spindle",
                                        match s.spindle_dir {
                                            0 => format!("stopped (S{:.0})", s.spindle),
                                            1 => format!("{:.0} rpm clockwise", s.spindle),
                                            _ => format!("{:.0} rpm counter-clockwise", s.spindle),
                                        },
                                    );
                                    fact(ui, "Tool", format!("T{}", s.tool));
                                    fact(ui, "Coolant", if s.coolant { "on" } else { "off" }.to_string());
                                    fact(ui, "Elapsed", format_duration(s.time));
                                });
                            };
                            let modes = |ui: &mut egui::Ui| {
                                heading(ui, "Modes in force");
                                egui::Grid::new("state_modes").num_columns(2).spacing([16.0, 5.0]).show(ui, |ui| {
                                    let motion = if s.motion < 0 {
                                        "none".to_string()
                                    } else if s.motion % 10 == 0 {
                                        format!("G{}", s.motion / 10)
                                    } else {
                                        format!("G{}.{}", s.motion / 10, s.motion % 10)
                                    };
                                    fact(ui, "Motion", motion);
                                    if !lathe {
                                        fact(ui, "Distances", if s.absolute { "G90 absolute" } else { "G91 incremental" }.to_string());
                                    }
                                    fact(ui, "Units", if s.metric { "G21 millimetres" } else { "G20 inches" }.to_string());
                                    fact(ui, "Plane", ["G17 XY", "G18 ZX", "G19 YZ"][(s.plane as usize).min(2)].to_string());
                                    fact(ui, "Work offset", bicam::gcode::interp::wcs_name(s.wcs));
                                    if doc.analysis.stats.pallets_used.len() > 1 {
                                        fact(ui, "Pallet", s.pallet.to_string());
                                    }
                                });
                            };
                            if wide {
                                ui.columns(2, |cols| {
                                    position(&mut cols[0]);
                                    modes(&mut cols[1]);
                                });
                            } else {
                                position(ui);
                                modes(ui);
                            }
                        });
                    }
                }
            }
            BottomTab::Reference => {
                use bicam::gcode::reference::{all_codes, is_custom, set_custom, CustomCode};
                ui.horizontal(|ui| {
                    // the button first, so the search box can take whatever is left
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui
                            .add_enabled(self.custom_form.is_none(), egui::Button::new("Add custom code"))
                            .on_hover_text("Describe a code of your own: a machine builder's M code, a macro call, an option not in the list")
                            .clicked()
                        {
                            self.custom_form = Some((None, CustomCode::default()));
                        }
                        ui.add(egui::TextEdit::singleline(&mut self.ref_query).desired_width(f32::INFINITY).hint_text("Search a code, name or description"));
                    });
                });
                // ---- adding or changing one of your own codes ---------------------------
                let mut custom_changed = false;
                if let Some((editing, mut form)) = self.custom_form.take() {
                    let mut keep = true;
                    egui::Frame::group(ui.style()).inner_margin(egui::Margin::symmetric(8.0, 6.0)).show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.label(RichText::new(if editing.is_some() { "Change custom code" } else { "New custom code" }).strong());
                        egui::Grid::new("custom_code_form").num_columns(2).spacing([10.0, 6.0]).show(ui, |ui| {
                            ui.label(RichText::new("Code").color(weak));
                            ui.add(egui::TextEdit::singleline(&mut form.code).desired_width(90.0).hint_text("M88").font(egui::TextStyle::Monospace));
                            ui.end_row();
                            ui.label(RichText::new("Name").color(weak));
                            ui.add(egui::TextEdit::singleline(&mut form.name).desired_width(f32::INFINITY).hint_text("Chip conveyor on"));
                            ui.end_row();
                            ui.label(RichText::new("Words").color(weak));
                            ui.add(egui::TextEdit::singleline(&mut form.params).desired_width(f32::INFINITY).hint_text("P Q  (the words it takes, if any)").font(egui::TextStyle::Monospace));
                            ui.end_row();
                            ui.label(RichText::new("What it does").color(weak));
                            ui.add(egui::TextEdit::multiline(&mut form.desc).desired_width(f32::INFINITY).desired_rows(2).hint_text("Starts the conveyor; P is the run time in seconds."));
                            ui.end_row();
                        });
                        // say why it cannot be saved, rather than greying the button out
                        let key = form.key();
                        let clash = key.as_ref().and_then(|k| self.settings.custom_codes.iter().position(|c| c.key().as_deref() == Some(k.as_str()))).filter(|at| Some(*at) != editing);
                        let problem = if form.code.trim().is_empty() {
                            Some("Type the code, for example M88 or G101.".to_string())
                        } else if key.is_none() {
                            Some("A code is G or M followed by a number.".to_string())
                        } else if clash.is_some() {
                            Some(format!("{} is already one of your custom codes.", key.clone().unwrap_or_default()))
                        } else {
                            None
                        };
                        // a built-in code may be redefined; just say so
                        if let (None, Some(k)) = (&problem, &key) {
                            if let Some(built_in) = CODES.iter().find(|c| c.code == k.as_str() && c.supports(dialect)) {
                                ui.label(RichText::new(format!("{} is already known as \"{}\". Your description will replace it.", k, built_in.name)).size(11.5).color(pal.warning));
                            }
                        }
                        ui.horizontal(|ui| {
                            if ui.button(if editing.is_some() { "Save" } else { "Add" }).clicked() {
                                match &problem {
                                    Some(_) => self.custom_form_tried = true,
                                    None => {
                                        match editing {
                                            Some(at) if at < self.settings.custom_codes.len() => self.settings.custom_codes[at] = form.clone(),
                                            _ => self.settings.custom_codes.push(form.clone()),
                                        }
                                        custom_changed = true;
                                        keep = false;
                                    }
                                }
                            }
                            if ui.button("Cancel").clicked() {
                                keep = false;
                            }
                            if let (true, Some(p)) = (self.custom_form_tried, &problem) {
                                ui.colored_label(pal.error, p);
                            }
                        });
                    });
                    if keep {
                        self.custom_form = Some((editing, form));
                    } else {
                        self.custom_form_tried = false;
                    }
                }
                let q = self.ref_query.trim().to_lowercase();
                let q_code = q.to_uppercase();
                let matches: Vec<&bicam::gcode::reference::CodeInfo> = all_codes()
                    .into_iter()
                    .filter(|c| self.ref_all || c.supports(dialect))
                    .filter(|c| q.is_empty() || c.code == q_code || c.code.starts_with(&q_code) || c.name.to_lowercase().contains(&q) || c.desc.to_lowercase().contains(&q))
                    .collect();
                ui.horizontal(|ui| {
                    ui.checkbox(&mut self.ref_all, "Every controller").on_hover_text("Include codes this controller does not have");
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let mine = self.settings.custom_codes.len();
                        let text = if mine > 0 { format!("{} codes, {} of them yours", matches.len(), mine) } else { format!("{} code{}", matches.len(), if matches.len() == 1 { "" } else { "s" }) };
                        ui.label(RichText::new(text).size(11.5).color(weak));
                    });
                });
                ui.add_space(2.0);
                let mut remove: Option<String> = None;
                let mut edit: Option<String> = None;
                egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    if matches.is_empty() {
                        ui.add_space(10.0);
                        ui.label(RichText::new("No code matches that search.").color(weak));
                    }
                    for c in matches {
                        let yours = is_custom(c);
                        // the code at the left, what it is and does beside it
                        ui.horizontal_top(|ui| {
                            let color = if c.code.starts_with('G') { pal.g_code } else { pal.m_code };
                            ui.add_sized([56.0, 18.0], egui::Label::new(RichText::new(c.code).monospace().strong().color(color)).halign(egui::Align::LEFT));
                            ui.vertical(|ui| {
                                ui.horizontal(|ui| {
                                    ui.label(RichText::new(c.name).strong()).on_hover_text(if yours { "One of your custom codes".to_string() } else { format!("Group: {}", c.group.name()) });
                                    if yours {
                                        ui.label(RichText::new("custom").size(11.0).color(pal.info));
                                    }
                                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                        if ui.small_button("Insert").on_hover_text("Put this code in the program at the cursor").clicked() {
                                            actions.push(Action::Insert(c.code.to_string()));
                                        }
                                        if yours {
                                            if ui.small_button("Remove").on_hover_text("Take this code out of your list").clicked() {
                                                remove = Some(c.code.to_string());
                                            }
                                            if ui.small_button("Edit").clicked() {
                                                edit = Some(c.code.to_string());
                                            }
                                        }
                                    });
                                });
                                if !c.desc.is_empty() {
                                    ui.add(egui::Label::new(RichText::new(c.desc).color(weak)).wrap());
                                }
                                if !c.params.is_empty() {
                                    ui.label(RichText::new(c.params).monospace().size(12.0));
                                }
                            });
                        });
                        ui.add_space(5.0);
                    }
                });
                let find = |codes: &[CustomCode], key: &str| codes.iter().position(|c| c.key().as_deref() == Some(key));
                if let Some(at) = edit.and_then(|k| find(&self.settings.custom_codes, &k)) {
                    self.custom_form = Some((Some(at), self.settings.custom_codes[at].clone()));
                }
                if let Some(at) = remove.and_then(|k| find(&self.settings.custom_codes, &k)) {
                    let gone = self.settings.custom_codes.remove(at);
                    self.status = Some((format!("Removed your code {}", gone.code.trim().to_uppercase()), 0.0));
                    self.custom_form = None;
                    custom_changed = true;
                }
                if custom_changed {
                    // checking, hover help and predictive text all follow
                    set_custom(&self.settings.custom_codes);
                }
            }
        }
    }

    fn find_bar(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        let (q, case) = (self.find.query.clone(), self.find.case);
        let n = {
            let doc = self.doc();
            doc.ensure_matches(&q, case);
            doc.matches.len()
        };
        ui.horizontal(|ui| {
            ui.label("Find");
            let r = ui.add(egui::TextEdit::singleline(&mut self.find.query).desired_width(180.0));
            if self.find.focus {
                self.find.focus = false;
                r.request_focus();
            }
            if r.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter)) {
                actions.push(Action::FindNext(!ui.input(|i| i.modifiers.shift)));
                r.request_focus();
            }
            if ui.button("Prev").clicked() {
                actions.push(Action::FindNext(false));
            }
            if ui.button("Next").clicked() {
                actions.push(Action::FindNext(true));
            }
            ui.checkbox(&mut self.find.case, "Match case");
            ui.weak(if self.find.query.is_empty() { String::new() } else { format!("{} found", n) });
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button("x").on_hover_text("Close (Esc)").clicked() {
                    self.find.open = false;
                }
            });
        });
        if self.find.replace {
            ui.horizontal(|ui| {
                ui.label("Replace");
                ui.add(egui::TextEdit::singleline(&mut self.find.replacement).desired_width(165.0));
                if ui.button("Replace").clicked() {
                    actions.push(Action::ReplaceOne);
                }
                if ui.button("Replace all").clicked() {
                    actions.push(Action::ReplaceAll);
                }
            });
        }
        ui.separator();
    }

    fn dialogs(&mut self, ctx: &egui::Context, actions: &mut Vec<Action>) {
        // go to line
        if let Some(mut input) = self.goto.take() {
            let mut keep = true;
            let max = self.doc().analysis.lines.len().max(1);
            egui::Window::new("Go to line")
                .collapsible(false)
                .resizable(scalable_known(ctx.clone(), "go_to_line")).id(scalable_id(ctx.clone(), "go_to_line")).default_size(scalable_size(ctx.clone(), "go_to_line"))
                .anchor(egui::Align2::CENTER_TOP, [0.0, 80.0])
                .show(ctx, |ui| { scalable(ui, "go_to_line", |ui| {
                    ui.label(format!("Line number (1 - {})", max));
                    let r = ui.text_edit_singleline(&mut input);
                    r.request_focus();
                    let enter = ui.input(|i| i.key_pressed(Key::Enter));
                    ui.horizontal(|ui| {
                        if ui.button("Go").clicked() || enter {
                            if let Ok(n) = input.trim().parse::<usize>() {
                                actions.push(Action::Jump(n.clamp(1, max) - 1));
                            }
                            keep = false;
                        }
                        if ui.button("Cancel").clicked() || ui.input(|i| i.key_pressed(Key::Escape)) {
                            keep = false;
                        }
                    });
                }); });
            if keep {
                self.goto = Some(input);
            }
        }

        // renumber
        let mut open = self.tools.renumber_open;
        if open {
            let mut close = false;
            egui::Window::new("Renumber lines").open(&mut open).collapsible(false).resizable(scalable_known(ctx.clone(), "renumber_lines")).id(scalable_id(ctx.clone(), "renumber_lines")).default_size(scalable_size(ctx.clone(), "renumber_lines")).show(ctx, |ui| { scalable(ui, "renumber_lines", |ui| {
                egui::Grid::new("renum").num_columns(2).show(ui, |ui| {
                    ui.label("Start at");
                    ui.add(egui::DragValue::new(&mut self.tools.start).range(0..=999_999));
                    ui.end_row();
                    ui.label("Step");
                    ui.add(egui::DragValue::new(&mut self.tools.step).range(1..=10_000));
                    ui.end_row();
                });
                ui.weak("Adds an N word to every executable line and\nrewrites the ones already there.");
                if ui.button("Renumber").clicked() {
                    actions.push(Action::Tool(Tool::Renumber(self.tools.start, self.tools.step)));
                    close = true;
                }
            }); });
            self.tools.renumber_open = open && !close;
        }

        // transform
        let mut open = self.tools.transform_open;
        if open {
            use bicam::gcode::interp::wcs_name;
            const OPS: [(&str, &str); 6] = [
                ("Move", "Shift the program by a distance"),
                ("Rotate", "Turn the program about a point"),
                ("Scale", "Make the program larger or smaller"),
                ("Mirror", "Flip the program about an axis"),
                ("Feed rate", "Speed up or slow down every feed"),
                ("Work offset", "Move work to a different work offset"),
            ];
            const PLANES: [(&str, (usize, usize), [&str; 2]); 3] =
                [("XY", (0, 1), ["X", "Y"]), ("XZ", (0, 2), ["X", "Z"]), ("YZ", (1, 2), ["Y", "Z"])];
            let used = self.docs[self.active].analysis.stats.wcs_used.clone();
            let can_undo = !self.docs[self.active].tool_undo.is_empty();
            // a limit left over from another program does not apply here
            if matches!(self.tools.scope, Some(w) if !used.contains(&w)) {
                self.tools.scope = None;
            }
            egui::Window::new("Transform").open(&mut open).collapsible(false).resizable(scalable_known(ctx.clone(), "transform")).id(scalable_id(ctx.clone(), "transform")).default_size(scalable_size(ctx.clone(), "transform")).default_width(520.0).show(ctx, |ui| { scalable(ui, "transform", |ui| {
                ui.set_width(520.0);
                // ---- what to do ----------------------------------------------------
                ui.horizontal(|ui| {
                    for (i, (name, tip)) in OPS.iter().enumerate() {
                        ui.selectable_value(&mut self.tools.op, i, *name).on_hover_text(*tip);
                    }
                });
                ui.separator();
                let op = self.tools.op.min(OPS.len() - 1);
                // ---- its settings, and what it will do --------------------------------
                let mut note = String::new();
                egui::Grid::new("transform_form").num_columns(2).spacing([14.0, 8.0]).min_row_height(24.0).show(ui, |ui| {
                    match op {
                        0 => {
                            ui.label("Distance");
                            ui.horizontal(|ui| {
                                for (i, name) in ["X", "Y", "Z"].iter().enumerate() {
                                    ui.label(*name);
                                    ui.add(egui::DragValue::new(&mut self.tools.translate[i]).speed(0.1).max_decimals(4));
                                }
                            });
                            ui.end_row();
                            note = "Shifts absolute (G90) positions. Incremental (G91) moves are distances already, so they are left alone.".into();
                        }
                        1 => {
                            ui.label("Plane");
                            ui.horizontal(|ui| {
                                for (i, (name, _, _)) in PLANES.iter().enumerate() {
                                    ui.selectable_value(&mut self.tools.rot_plane, i, *name);
                                }
                            });
                            ui.end_row();
                            let (name, _, labels) = PLANES[self.tools.rot_plane.min(2)];
                            ui.label("Direction");
                            ui.horizontal(|ui| {
                                ui.selectable_value(&mut self.tools.rot_cw, false, "\u{21BA} Counter-clockwise").on_hover_text(format!("Turns {} towards {}: counter-clockwise, seen looking down on the {} plane", labels[0], labels[1], name));
                                ui.selectable_value(&mut self.tools.rot_cw, true, "\u{21BB} Clockwise").on_hover_text(format!("Turns {} towards {}: clockwise, seen looking down on the {} plane", labels[1], labels[0], name));
                            });
                            ui.end_row();
                            ui.label("Angle");
                            ui.horizontal(|ui| {
                                // (a minus angle typed here means the other way: it is turned into the direction)
                                if self.tools.rot_angle < 0.0 {
                                    self.tools.rot_angle = -self.tools.rot_angle;
                                    self.tools.rot_cw = !self.tools.rot_cw;
                                }
                                ui.add(egui::DragValue::new(&mut self.tools.rot_angle).speed(1.0).range(-360.0..=360.0).max_decimals(3).suffix("°"));
                                for quick in [90.0, 180.0, 270.0] {
                                    if ui.small_button(format!("{quick:.0}°")).clicked() {
                                        self.tools.rot_angle = quick;
                                    }
                                }
                            });
                            ui.end_row();
                            ui.label("About");
                            ui.horizontal(|ui| {
                                for i in 0..2 {
                                    ui.label(labels[i]);
                                    ui.add(egui::DragValue::new(&mut self.tools.rot_center[i]).speed(0.1).max_decimals(4));
                                }
                            });
                            ui.end_row();
                            note = format!(
                                "Turns the program {:.3}\u{00B0} {}, seen looking down on the {} plane ({} towards {}). Arcs outside the {} plane become short straight moves; drilling cycles rotate in XY only.",
                                self.tools.rot_angle.abs(),
                                if self.tools.rot_cw { "clockwise" } else { "counter-clockwise" },
                                name,
                                if self.tools.rot_cw { labels[1] } else { labels[0] },
                                if self.tools.rot_cw { labels[0] } else { labels[1] },
                                name
                            );
                        }
                        2 => {
                            ui.label("Factor");
                            ui.add(egui::DragValue::new(&mut self.tools.scale).speed(0.01).range(0.0001..=10_000.0).max_decimals(5));
                            ui.end_row();
                            note = "Multiplies every position, arc centre and radius, about the origin. Feed rates are not changed.".into();
                        }
                        3 => {
                            ui.label("Flip");
                            ui.horizontal(|ui| {
                                ui.selectable_value(&mut self.tools.mirror_axis, 0, "X").on_hover_text("Negate X and I");
                                ui.selectable_value(&mut self.tools.mirror_axis, 1, "Y").on_hover_text("Negate Y and J");
                            });
                            ui.end_row();
                            note = "Negates that axis and swaps G2 with G3. Mirroring turns climb cuts into conventional cuts.".into();
                        }
                        4 => {
                            ui.label("Feed rates to");
                            ui.add(egui::DragValue::new(&mut self.tools.feed_pct).speed(1.0).range(1.0..=1000.0).suffix(" %"));
                            ui.end_row();
                            note = "Multiplies every F word. 100 % leaves them as they are.".into();
                        }
                        _ => {
                            ui.label("Change to");
                            egui::ComboBox::from_id_salt("wcs_to").selected_text(wcs_name(self.tools.wcs_to)).show_ui(ui, |ui| {
                                for w in 0..9u8 {
                                    ui.selectable_value(&mut self.tools.wcs_to, w, wcs_name(w));
                                }
                            });
                            ui.end_row();
                            note = "Rewrites the code that selects the work offset, so the same cuts are made at a different fixture. Positions are not changed.".into();
                        }
                    }
                    // ---- which part of the program -----------------------------------
                    ui.label(if op == 5 { "Change from" } else { "Apply to" });
                    ui.horizontal(|ui| {
                        if used.len() > 1 || op == 5 {
                            ui.selectable_value(&mut self.tools.scope, None, if op == 5 { "Every work offset" } else { "Whole program" });
                            for w in &used {
                                ui.selectable_value(&mut self.tools.scope, Some(*w), wcs_name(*w))
                                    .on_hover_text(format!("Only the moves programmed in {}", wcs_name(*w)));
                            }
                        } else {
                            ui.weak("Whole program (it uses one work offset)");
                        }
                    });
                    ui.end_row();
                });
                ui.add_space(4.0);
                ui.weak(format!("{} Values are in the program's own units.", note));
                ui.separator();
                // ---- do it -------------------------------------------------------------
                ui.horizontal(|ui| {
                    let scope = self.tools.scope;
                    // the button says what it will do
                    let verb = ["Move", "Rotate", "Scale", "Mirror", "Change feed rates", "Change work offset"][op];
                    if ui.button(verb).clicked() {
                        let tool = match op {
                            0 => Tool::Geometry(Geometry::Translate(self.tools.translate), scope),
                            1 => Tool::Rotate(PLANES[self.tools.rot_plane.min(2)].1, if self.tools.rot_cw { -self.tools.rot_angle } else { self.tools.rot_angle }, self.tools.rot_center, scope),
                            2 => Tool::Geometry(Geometry::Scale(self.tools.scale), scope),
                            3 => Tool::Geometry(Geometry::Mirror(self.tools.mirror_axis), scope),
                            4 => Tool::ScaleFeed(self.tools.feed_pct / 100.0, scope),
                            _ => Tool::ChangeWcs(scope, self.tools.wcs_to),
                        };
                        actions.push(Action::Tool(tool));
                    }
                    if ui.add_enabled(can_undo, egui::Button::new("Undo")).on_hover_text("Take back the last operation").clicked() {
                        actions.push(Action::UndoTool);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.checkbox(&mut self.settings.note_transforms, "Note it in the program")
                            .on_hover_text("Leave a dated comment at the top of the program saying what was done, for example (EDIT 2026-01-05: ROTATED 90 DEG IN XY ABOUT X0 Y0)");
                    });
                });
            }); });
            self.tools.transform_open = open;
        }

        // unsaved changes
        if let Some(prompt) = self.prompt.clone() {
            let names: Vec<String> = match &prompt {
                Prompt::CloseTab(i) => self.docs.get(*i).map(|d| d.would_lose()).unwrap_or_default(),
                Prompt::Quit => self.docs.iter().flat_map(|d| d.would_lose()).collect(),
            };
            egui::Window::new("Unsaved changes")
                .collapsible(false)
                .resizable(scalable_known(ctx.clone(), "unsaved_changes")).id(scalable_id(ctx.clone(), "unsaved_changes")).default_size(scalable_size(ctx.clone(), "unsaved_changes"))
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| { scalable(ui, "unsaved_changes", |ui| {
                    ui.label("Not saved, and lost if you close without saving:");
                    for name in &names {
                        ui.strong(name);
                    }
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        if ui.button("Save").clicked() {
                            let ok = match &prompt {
                                Prompt::CloseTab(i) => self.save_all_of(*i),
                                Prompt::Quit => {
                                    let unsaved: Vec<usize> = (0..self.docs.len()).filter(|i| self.docs[*i].unsaved()).collect();
                                    unsaved.into_iter().all(|i| self.save_all_of(i))
                                }
                            };
                            self.prompt = None;
                            if ok {
                                self.finish_prompt(&prompt, ctx);
                            }
                        }
                        if ui.button("Discard").clicked() {
                            self.prompt = None;
                            self.finish_prompt(&prompt, ctx);
                        }
                        if ui.button("Cancel").clicked() {
                            self.prompt = None;
                        }
                    });
                }); });
        }

        if let Some(msg) = self.error.clone() {
            egui::Window::new("Error")
                .collapsible(false)
                .resizable(scalable_known(ctx.clone(), "error")).id(scalable_id(ctx.clone(), "error")).default_size(scalable_size(ctx.clone(), "error"))
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| { scalable(ui, "error", |ui| {
                    ui.label(msg);
                    if ui.button("OK").clicked() {
                        self.error = None;
                    }
                }); });
        }

        self.update_window(ctx);
        egui::Window::new("About").open(&mut self.about).collapsible(false).resizable(scalable_known(ctx.clone(), "about")).id(scalable_id(ctx.clone(), "about")).default_size(scalable_size(ctx.clone(), "about")).show(ctx, |ui| { scalable(ui, "about", |ui| {
            ui.heading("BiCAM");
            ui.label(format!("Version {}", env!("CARGO_PKG_VERSION")));
            ui.label("An editor for CNC and 3D-printer programs with syntax\nhighlighting, checking, toolpath preview and simulation.");
            ui.add_space(4.0);
            ui.weak("The preview and the checks are aids, not a substitute for\nproving a program out on the machine.");
        }); });
        egui::Window::new("Keyboard shortcuts").open(&mut self.shortcuts).collapsible(false).resizable(scalable_known(ctx.clone(), "keyboard_shortcuts")).id(scalable_id(ctx.clone(), "keyboard_shortcuts")).default_size(scalable_size(ctx.clone(), "keyboard_shortcuts")).show(ctx, |ui| { scalable(ui, "keyboard_shortcuts", |ui| {
            egui::Grid::new("keys").num_columns(2).striped(true).show(ui, |ui| {
                for (k, what) in [
                    ("Ctrl+N / O / S", "New / open / save"),
                    ("Ctrl+Shift+S", "Save as"),
                    ("Ctrl+S, CAM layout", "Save the job (Save NC saves its program)"),
                    ("Ctrl+W", "Close tab"),
                    ("Ctrl+Z / Ctrl+Y", "Undo / redo"),
                    ("Ctrl+F / Ctrl+H", "Find / replace"),
                    ("F3 / Shift+F3", "Next / previous match"),
                    ("Ctrl+G", "Go to line"),
                    ("F8", "Next problem"),
                    ("Ctrl+/", "Toggle comment"),
                    ("Ctrl+= / Ctrl+-", "Text size"),
                ] {
                    ui.monospace(k);
                    ui.label(what);
                    ui.end_row();
                }
            });
        }); });
    }

    /// The icon rail down the left edge, with the panel that slides out of it.
    /// Both layouts have it.
    fn rail(&mut self, ctx: &egui::Context, actions: &mut Vec<Action>) {
        let pal = Palette::new(self.settings.dark);
        let errors = self.docs[self.active].analysis.count(Severity::Error);
        let warnings = self.docs[self.active].analysis.count(Severity::Warning);

        // ---- left rail: one labelled button per panel, view switches at the foot -----
        let problems = errors + warnings;
        // ---- make the Problems button flash when there is news ---------------------
        let now = ctx.input(|i| i.time);
        if self.last_problem_count != Some(problems) {
            // a burst when the count changes, unless it just dropped to nothing
            if self.last_problem_count.is_some() && problems > 0 {
                self.flash_until = now + 3.0;
            }
            self.last_problem_count = Some(problems);
        }
        let looking = self.settings.rail_open && self.bottom_tab == BottomTab::Problems;
        // errors keep it pulsing gently until the panel is opened
        let flash = if now < self.flash_until {
            Some(0.5 + 0.5 * (now * std::f64::consts::TAU * 2.5).sin())
        } else if errors > 0 && !looking {
            Some(0.5 + 0.5 * (now * std::f64::consts::TAU * 0.8).sin())
        } else {
            None
        };
        if flash.is_some() {
            ctx.request_repaint_after(std::time::Duration::from_millis(40));
        }
        egui::SidePanel::left("rail").exact_width(64.0).resizable(false).show(ctx, |ui| {
            ui.spacing_mut().item_spacing.y = 2.0;
            ui.add_space(6.0);
            // an icon with its name underneath; lit when its panel is open
            let item = |ui: &mut egui::Ui, icon: &str, caption: &str, tip: &str, active: bool, tint: Option<egui::Color32>, badge: usize| -> bool {
                let (rect, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 48.0), egui::Sense::click());
                let resp = resp.on_hover_text(tip);
                let painter = ui.painter();
                let inner = rect.shrink2(egui::vec2(4.0, 1.0));
                if active {
                    painter.rect_filled(inner, 6.0, ui.visuals().selection.bg_fill.gamma_multiply(0.35));
                    painter.rect_filled(egui::Rect::from_min_max(rect.left_top() + egui::vec2(0.0, 8.0), egui::pos2(rect.left() + 3.0, rect.bottom() - 8.0)), 1.5, ui.visuals().selection.bg_fill);
                } else if resp.hovered() {
                    painter.rect_filled(inner, 6.0, ui.visuals().widgets.hovered.weak_bg_fill);
                }
                let strong = active || resp.hovered();
                let color = tint.unwrap_or(if strong { ui.visuals().strong_text_color() } else { ui.visuals().text_color() });
                painter.text(egui::pos2(rect.center().x, rect.top() + 17.0), egui::Align2::CENTER_CENTER, icon, egui::FontId::proportional(18.0), color);
                let caption_color = if strong { ui.visuals().strong_text_color() } else { ui.visuals().weak_text_color() };
                painter.text(egui::pos2(rect.center().x, rect.bottom() - 10.0), egui::Align2::CENTER_CENTER, caption, egui::FontId::proportional(10.5), caption_color);
                if badge > 0 {
                    // how many, at the icon's shoulder
                    let c = egui::pos2(rect.center().x + 13.0, rect.top() + 10.0);
                    let text = if badge > 99 { "99+".to_string() } else { badge.to_string() };
                    painter.circle_filled(c, 8.0, tint.unwrap_or(ui.visuals().selection.bg_fill));
                    painter.text(c, egui::Align2::CENTER_CENTER, text, egui::FontId::proportional(9.5), egui::Color32::from_gray(15));
                }
                resp.clicked()
            };
            let problem_tint = if errors > 0 {
                Some(pal.error)
            } else if warnings > 0 {
                Some(pal.warning)
            } else {
                None
            };
            // flashing: the colour swings between dim and full
            let problem_tint = match (problem_tint, flash) {
                (Some(c), Some(f)) => Some(c.gamma_multiply(0.3 + 0.7 * f as f32)),
                (c, _) => c,
            };
            // (how many toolpaths were found, once they have been looked for)
            let found_paths = self.docs.get(self.active).and_then(|d| d.toolpaths.as_ref()).map_or(0, |d| d.1.paths.len());
            for (tab, icon, caption, tip, tint, badge) in [
                (BottomTab::Problems, "\u{26A0}", "Problems", "What the checker found in this program", problem_tint, problems),
                (BottomTab::Paths, "\u{1F527}", "Toolpaths", "The toolpaths found in this program, with each one's tool, speed, feeds, depths, length and time: read from its remarks, or worked out from its moves", None, found_paths),
                (BottomTab::Stats, "\u{1F4CA}", "Statistics", "Run time, distances, extents and tools", None, 0),
                (BottomTab::State, "\u{1F4CD}", "State", "The machine's state after the cursor's line", None, 0),
                (BottomTab::Reference, "\u{1F4D6}", "Codes", "Look up G and M codes", None, 0),
            ] {
                let active = self.settings.rail_open && self.bottom_tab == tab;
                if item(ui, icon, caption, tip, active, tint, badge) {
                    // clicking the open panel's button closes it
                    self.settings.rail_open = !active;
                    self.bottom_tab = tab;
                }
            }
            // view switches, kept apart at the bottom
            ui.with_layout(egui::Layout::bottom_up(egui::Align::Center), |ui| {
                ui.spacing_mut().item_spacing.y = 2.0;
                ui.add_space(4.0);
                let (icon, tip) = if self.settings.dark { ("\u{2600}", "Switch to the light theme") } else { ("\u{1F319}", "Switch to the dark theme") };
                if item(ui, icon, "Theme", tip, false, None, 0) {
                    self.settings.dark = !self.settings.dark;
                }
                let cam = self.settings.layout == Layout::Cam;
                let tip = if cam { "Switch to the Machinist layout: the code editor, with the viewer and playback above it" } else { "Switch to the CAM layout: import a drawing, add toolpaths, get a program" };
                if item(ui, "\u{1F5D4}", "Layout", tip, false, None, 0) {
                    self.settings.layout = if cam { Layout::Machinist } else { Layout::Cam };
                }
                // in the CAM layout the viewer is the workspace, so there is nothing to hide
                if !cam && item(ui, "\u{1F441}", "Preview", "Show or hide the toolpath preview", self.settings.show_preview, None, 0) {
                    self.settings.show_preview = !self.settings.show_preview;
                }
            });
        });
        if self.settings.rail_open {
            egui::SidePanel::left("rail_panel")
                .resizable(true)
                .default_width(340.0)
                .min_width(240.0)
                // never so wide that it squeezes out the preview and the program
                .max_width((ctx.screen_rect().width() * 0.4).max(260.0))
                .show(ctx, |ui| {
                    self.bottom_panel(ui, actions, false);
                });
        }
    }

    /// Icon rail with its slide-out panel, and the preview with position
    /// readout across the top. The editor fills what is left.
    fn machinist_panels(&mut self, ctx: &egui::Context, actions: &mut Vec<Action>, sim_line: &mut Option<usize>) {
        self.rail(ctx, actions);
        let dark = self.settings.dark;
        if !self.settings.show_preview {
            return;
        }
        let mut open_lib = false;
        egui::TopBottomPanel::top("preview_top")
            .resizable(true)
            .default_height(ctx.screen_rect().height() * 0.5)
            .min_height(160.0)
            .show(ctx, |ui| {
                let i = self.active.min(self.docs.len() - 1);
                let (doc, library) = (&mut self.docs[i], &mut self.settings.library);
                let open_library = &mut open_lib;
                egui::SidePanel::right("readout")
                    .resizable(false)
                    .exact_width(200.0)
                    .frame(egui::Frame::side_top_panel(&ctx.style()).inner_margin(egui::Margin::symmetric(8.0, 8.0)))
                    .show_inside(ui, |ui| {
                        // follow the simulation while it runs, otherwise the cursor
                        let line = doc.preview.sim_src_line.unwrap_or(doc.editor.cursor_line);
                        let snap = doc.analysis.snapshots.get(line).copied().unwrap_or_default();
                        let unit = if snap.metric { "mm" } else { "in" };
                        let lathe = doc.analysis.stats.lathe;
                        let simulating = doc.preview.sim_pos.is_some();
                        // while simulating, follow the tool; otherwise show the cursor line
                        let (pos, pos_unit) = match (lathe, doc.preview.sim_pos) {
                            // turned onto the part, the picture no longer holds the machine's
                            // own X and Y: show where the block being run ends instead
                            (true, Some(_)) if doc.preview.part_frame => (snap.pos, unit),
                            // a lathe program has X (a diameter) and Z, kept as [z, 0, radius]
                            (true, Some(p)) => ([p[2] * 2.0, p[1], p[0]], "mm"),
                            (false, Some(p)) => (p, "mm"),
                            (_, None) => (snap.pos, unit),
                        };
                        // ---- which line this is about: at the foot, whatever else there is room for ----
                        egui::TopBottomPanel::bottom("readout_about").frame(egui::Frame::none()).show_separator_line(false).show_inside(ui, |ui| {
                            let about = if simulating { format!("Simulating line {}", line + 1) } else { format!("After line {}", line + 1) };
                            ui.label(RichText::new(about).size(11.5).color(ui.visuals().weak_text_color()));
                        });
                        // (a short window scrolls the cards: none is cut off)
                        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                            ui.spacing_mut().item_spacing.y = 5.0;
                            /// A card: a rounded box a shade lighter than the panel it stands on, and as wide.
                            fn card(ui: &mut egui::Ui, inside: impl FnOnce(&mut egui::Ui)) {
                                let (fill, rim) = (ui.visuals().window_fill, ui.visuals().window_stroke);
                                egui::Frame::none().fill(fill).stroke(rim).rounding(7.0).inner_margin(egui::Margin::symmetric(10.0, 5.0)).show(ui, |ui| {
                                    ui.set_width(ui.available_width());
                                    ui.spacing_mut().item_spacing.y = 2.0;
                                    inside(ui);
                                });
                            }
                            let (weak, bright) = (ui.visuals().weak_text_color(), ui.visuals().strong_text_color());
                            // what a card is about, small, with its unit at the far end
                            let title = |ui: &mut egui::Ui, name: &str, note: &str| {
                                ui.horizontal(|ui| {
                                    ui.label(RichText::new(name).size(11.0).color(weak));
                                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                        ui.label(RichText::new(note).size(11.0).color(weak));
                                    });
                                });
                            };
                            // an axis and where it stands, large
                            let big = |ui: &mut egui::Ui, name: &str, value: f64| {
                                ui.horizontal(|ui| {
                                    ui.label(RichText::new(name).size(14.0));
                                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                        ui.label(RichText::new(format!("{:.3}", value)).monospace().size(18.0).color(bright));
                                    });
                                });
                            };
                            // a card of axes, with a thin line between one and the next
                            let axes = |ui: &mut egui::Ui, name: &str, unit: &str, rows: &[(&str, f64)]| {
                                card(ui, |ui| {
                                    title(ui, name, unit);
                                    for (k, (axis, value)) in rows.iter().enumerate() {
                                        if k > 0 {
                                            ui.add(egui::Separator::default().spacing(1.0));
                                        }
                                        big(ui, axis, *value);
                                    }
                                });
                            };
                            // a card that says one thing, with a smaller line under it where there is more to say
                            let fact = |ui: &mut egui::Ui, name: &str, value: String, more: Option<String>| {
                                card(ui, |ui| {
                                    title(ui, name, "");
                                    ui.label(RichText::new(value).size(13.0).color(bright));
                                    if let Some(more) = more {
                                        ui.label(RichText::new(more).size(11.0).color(weak));
                                    }
                                });
                            };
                            // ---- where the tool is ------------------------------------------
                            let mut rows: Vec<(&str, f64)> = Vec::new();
                            for (i, name) in ["X", "Y", "Z"].iter().enumerate() {
                                if lathe && i == 1 && !doc.analysis.stats.y_axis {
                                    continue;
                                }
                                rows.push((if lathe && i == 0 { "X dia" } else { name }, pos[i]));
                            }
                            axes(ui, "Position", pos_unit, &rows);
                            // rotary axes, when the program has any; a lathe's is its spindle, called C
                            let rot = doc.preview.sim_rot.unwrap_or(snap.rot);
                            let rot_names: [&str; 3] = if lathe { ["C", "", ""] } else { ["A", "B", "C"] };
                            if doc.analysis.stats.rotary_used.iter().any(|u| *u) {
                                let rows: Vec<(&str, f64)> = (0..3).filter(|i| doc.analysis.stats.rotary_used[*i]).map(|i| (rot_names[i], rot[i])).collect();
                                axes(ui, "Rotary", "deg", &rows);
                            }
                            // ---- what the machine is doing ------------------------------------
                            fact(ui, "Feed Rate", format!("{:.0} {}/min", snap.feed, unit), None);
                            let spindle = match snap.spindle_dir {
                                0 => "Off".to_string(),
                                1 => format!("{:.0} CW", snap.spindle),
                                _ => format!("{:.0} CCW", snap.spindle),
                            };
                            fact(ui, "Spindle", spindle, None);
                            // the tool in the spindle, by what the program says of it, and the one it calls next
                            let named = |t: u32| match doc.preview.tool_notes.get(&t).map(|n| n.trim()).filter(|n| !n.is_empty()) {
                                Some(note) => format!("T{} ({})", t, note),
                                None => format!("T{}", t),
                            };
                            let next = doc.analysis.snapshots.get(line + 1..).and_then(|rest| rest.iter().find(|s| s.tool != snap.tool)).map(|s| s.tool);
                            fact(ui, "Tool", if snap.tool == 0 { "None".to_string() } else { named(snap.tool) }, next.map(|t| format!("Next: {}", named(t))));
                            fact(ui, "Coolant", if snap.coolant { "On" } else { "Off" }.to_string(), None);
                            // how far through the program this is, of how long it runs
                            let elapsed = if simulating { doc.preview.sim_t } else { snap.time };
                            fact(ui, "Elapsed", format!("{} / {}", format_duration(elapsed), format_duration(doc.analysis.stats.time)), None);
                            fact(ui, "Work Offset", bicam::gcode::interp::wcs_name(snap.wcs), None);
                            if doc.analysis.stats.pallets_used.len() > 1 {
                                fact(ui, "Pallet", snap.pallet.to_string(), None);
                            }
                        });
                    });
                // (here the program is what there is to go by: the sizes set in the list of tools are the viewer's own)
                doc.preview.job_tools = None;
                let r = doc.preview.ui(ui, &doc.analysis, doc.analysis_rev, doc.editor.cursor_line, dark, library, transform::has_restated_pallets(&doc.text));
                if let Some(l) = r.clicked_line {
                    actions.push(Action::Jump(l));
                }
                *open_library |= r.open_library;
                if let Some(on) = r.restate_pallets {
                    actions.push(Action::Tool(Tool::RestatePallets(on)));
                }
                *sim_line = r.sim_line;
            });

        self.library_open |= open_lib;
    }

    /// Match the controller to the program in the active tab: lathe, mill or
    /// printer. Runs whenever the text changes or another tab is chosen.
    fn auto_detect(&mut self) {
        use bicam::gcode::{detect_machine, MachineKind};
        // remember which milling controller the user works with
        let d = self.settings.dialect;
        if !d.is_lathe() && !d.is_printer() {
            self.settings.mill_dialect = d;
        }
        if !self.settings.auto_detect {
            return;
        }
        let doc = self.doc();
        if doc.detected_rev != doc.rev {
            doc.detected_rev = doc.rev;
            doc.detected = detect_machine(&doc.analysis.lines);
        }
        let wanted = match doc.detected {
            Some(MachineKind::Lathe) if !d.is_lathe() => Some((Dialect::Lathe, "a lathe program")),
            Some(MachineKind::Printer) if !d.is_printer() => Some((Dialect::Marlin, "a 3D-printer program")),
            Some(MachineKind::Mill) if d.is_lathe() || d.is_printer() => Some((self.settings.mill_dialect, "a milling program")),
            _ => None,
        };
        if let Some((dialect, what)) = wanted {
            self.settings.dialect = dialect;
            self.status = Some((format!("Detected {}: controller set to {}", what, dialect.name()), 0.0));
            // read it again as what it is
            let settings = self.settings.clone();
            self.doc().ensure_analysis(&settings);
        }
    }

    /// The speeds and feeds table: what Suggest gives for common tools in a
    /// material, and the user's own figures, which are used first.
    fn feeds_window(&mut self, ctx: &egui::Context) {
        if !self.feeds_open {
            return;
        }
        use bicam::cam::output::{suggest_with, FeedRule, ToolGroup, MATERIALS};
        use bicam::cam::{Op, OpKind};
        use bicam::stock::ToolKind;
        let i = self.active.min(self.docs.len() - 1);
        let max_rpm = self.docs[i].cam.as_ref().map_or(10000.0, |c| c.job.max_rpm);
        let mut open = true;
        let which = &mut self.feeds_material;
        let rules = &mut self.settings.feed_rules;
        egui::Window::new("Speeds and feeds").open(&mut open).default_width(560.0).resizable(true).show(ctx, |ui| { scale_to(ui, [560.0, 0.0]);
            *which = (*which).min(MATERIALS.len() - 1);
            ui.horizontal(|ui| {
                ui.label("Material");
                egui::ComboBox::from_id_salt("feeds_material").width(170.0).selected_text(MATERIALS[*which].name).show_ui(ui, |ui| {
                    for (k, m) in MATERIALS.iter().enumerate() {
                        ui.selectable_value(which, k, m.name);
                    }
                });
                ui.weak(format!("spindle up to {:.0} rpm", max_rpm));
            });
            let material = &MATERIALS[*which];
            ui.add_space(4.0);
            ui.strong("What Suggest gives");
            ui.weak("Spindle speed and feed for carbide tools: a 2-flute end mill, a 2-flute ball mill and a drill. A star marks figures from your own table below.");
            egui::Grid::new("feeds_grid").num_columns(4).striped(true).spacing([18.0, 4.0]).show(ui, |ui| {
                ui.weak("Diameter");
                ui.weak("End mill");
                ui.weak("Ball mill");
                ui.weak("Drill");
                ui.end_row();
                for d in [2.0, 3.0, 4.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0] {
                    ui.label(format!("{d:.0} mm"));
                    for (kind, tool) in [(OpKind::Pocket, ToolKind::Flat), (OpKind::Surface, ToolKind::Ball), (OpKind::Drill, ToolKind::Drill)] {
                        let op = Op { diameter: d, tool_kind: tool, flutes: 2, carbide: true, ..Op::new(kind) };
                        let (rpm, feed, _, own) = suggest_with(&op, material, max_rpm, rules);
                        ui.label(format!("{:.0} rpm  {:.0} mm/min{}", rpm, feed, if own.is_some() { "  *" } else { "" }));
                    }
                    ui.end_row();
                }
            });
            ui.separator();
            ui.strong("Your own figures");
            ui.weak("A line here is used instead of the built-in rule for that kind of tool in that material, within its sizes. Where two fit, the one covering the narrower band of sizes wins. Surface speed in metres a minute; feed for each tooth of a mill, or for each turn of a drill or reamer.");
            let mut gone = None;
            egui::ScrollArea::vertical().max_height(220.0).show(ui, |ui| {
                egui::Grid::new("feeds_rules").num_columns(8).spacing([8.0, 4.0]).show(ui, |ui| {
                    if !rules.is_empty() {
                        for h in ["Material", "Tool", "", "Sizes, mm", "Speed", "Feed", "Note", ""] {
                            ui.weak(h);
                        }
                        ui.end_row();
                    }
                    for (k, r) in rules.iter_mut().enumerate() {
                        egui::ComboBox::from_id_salt(("rule_material", k)).width(120.0).selected_text(r.material.clone()).show_ui(ui, |ui| {
                            for m in MATERIALS {
                                ui.selectable_value(&mut r.material, m.name.to_string(), m.name);
                            }
                        });
                        egui::ComboBox::from_id_salt(("rule_tool", k)).width(80.0).selected_text(r.tool.name()).show_ui(ui, |ui| {
                            for g in ToolGroup::ALL {
                                ui.selectable_value(&mut r.tool, g, g.name());
                            }
                        });
                        ui.checkbox(&mut r.carbide, "Carbide").on_hover_text("Unticked, the line is for high-speed steel tools");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut r.dia_from).range(0.0..=500.0).speed(0.1).max_decimals(2)).on_hover_text("The smallest diameter this line is for");
                            ui.label("to");
                            ui.add(egui::DragValue::new(&mut r.dia_to).range(0.0..=500.0).speed(0.1).max_decimals(2)).on_hover_text("The biggest. 0 for any size from the smallest up");
                        });
                        ui.add(egui::DragValue::new(&mut r.speed).range(1.0..=2000.0).speed(1.0).max_decimals(0).suffix(" m/min")).on_hover_text("Surface speed: how fast the edge of the tool goes through the material");
                        let per = if r.tool.by_the_turn() { " mm/rev" } else { " mm/tooth" };
                        ui.add_enabled(r.tool != ToolGroup::Tap, egui::DragValue::new(&mut r.chip).range(0.0005..=5.0).speed(0.001).max_decimals(4).suffix(per)).on_hover_text("How much each tooth takes (each turn, for a drill or reamer). A tap is fed by its pitch, so this is not used for one");
                        ui.add(egui::TextEdit::singleline(&mut r.note).desired_width(110.0).hint_text("which tools, why"));
                        if ui.small_button("x").on_hover_text("Remove this line").clicked() {
                            gone = Some(k);
                        }
                        ui.end_row();
                    }
                });
            });
            if let Some(k) = gone {
                rules.remove(k);
            }
            if ui.button("Add a line").on_hover_text("Add a line for end mills in the material shown, starting from the built-in figures for it: change the tool, sizes, speed and feed to what you run").clicked() {
                rules.push(FeedRule { material: material.name.to_string(), tool: ToolGroup::EndMill, carbide: true, dia_from: 0.0, dia_to: 0.0, speed: material.speed, chip: (material.chip * 0.6 * 1000.0).round() / 1000.0, note: String::new() });
            }
            ui.weak("Kept between sessions, for every job. Suggest and Set all, in the CAM layout, use it.");
        });
        self.feeds_open &= open;
    }

    /// Read the drawing or model again, from its own file or another, into
    /// the job in tab `i`: the toolpaths and settings stay, each toolpath on
    /// the outlines it had where they can be found again.
    fn cam_reload(&mut self, i: usize, path: PathBuf) {
        let ext = path.extension().map(|e| e.to_string_lossy().to_ascii_lowercase()).unwrap_or_default();
        let name = path.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
        let read = std::fs::read(&path).map_err(|e| e.to_string()).and_then(|bytes| bicam::cam::read_file(&ext, &bytes).map(|g| (g, bytes)));
        let Some(cam) = self.docs.get_mut(i).and_then(|d| d.cam.as_mut()) else { return };
        match read {
            Ok(((geometry, top), bytes)) => {
                let was_model = cam.job.source.as_ref().unwrap_or(&cam.job.geometry).model.is_some();
                if was_model != geometry.model.is_some() {
                    self.error = Some(format!("{name} is a {} and this job was made from a {}: import it as a new job instead.", if geometry.model.is_some() { "3D model" } else { "drawing" }, if was_model { "3D model" } else { "drawing" }));
                    return;
                }
                let report = cam.job.reload(geometry, top);
                cam.job.source_file = path.to_string_lossy().to_string();
                cam.job.source_mark = bicam::cam::mark_of(&bytes);
                cam.file_changed = None;
                cam.file_time = std::fs::metadata(&path).and_then(|m| m.modified()).ok();
                cam.placed();
                cam.refit = false;
                let lost = if report.lost.is_empty() { String::new() } else { format!(". Check the Geometry of: {}", report.lost.join(", ")) };
                self.status = Some((format!("Read {name} again: {} outlines, was {}{}", report.outlines.1, report.outlines.0, lost), 0.0));
                if !report.lost.is_empty() {
                    self.error = Some(format!("{name} was read again, but these toolpaths were on outlines that are no longer in it:\n\n{}\n\nChoose their outlines again under Geometry. Undo puts the old drawing back.", report.lost.join("\n")));
                }
            }
            Err(e) => self.error = Some(format!("Could not read {}:\n{}", path.display(), e)),
        }
    }

    /// One line saying which file the job's drawing came from, with a way to read it
    /// again; and, when the file has changed since, a notice that it has.
    fn file_row(ui: &mut egui::Ui, state: &mut CamState) {
        if state.job.source_file.is_empty() {
            return;
        }
        let name = Path::new(&state.job.source_file).file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
        if state.file_changed.is_some() {
            egui::Frame::none().fill(ui.visuals().warn_fg_color.gamma_multiply(0.18)).rounding(4.0).inner_margin(6.0).show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new(format!("{name} has changed since it was read.")).strong());
                    if ui.button("Reload").on_hover_text("Read the file again. The toolpaths and all their settings stay; each is put on the outlines it had, found again by where they are and how big, even if they have moved or changed a little. Undo puts the old drawing back").clicked() {
                        state.file_cmd = Some(1);
                    }
                    if ui.button("Ignore").on_hover_text("Carry on with the drawing as it was read. You are not asked again until the file changes again").clicked() {
                        state.file_cmd = Some(3);
                    }
                });
            });
        } else {
            ui.horizontal(|ui| {
                ui.weak(format!("From {name}")).on_hover_text(state.job.source_file.clone());
                if ui.small_button("Reload").on_hover_text("Read the file again and carry the toolpaths over to it. Done for you to choose when the file is seen to have changed").clicked() {
                    state.file_cmd = Some(1);
                }
                if ui.small_button("Replace...").on_hover_text("Take the drawing or model from another file instead, keeping the toolpaths: for a new revision of the part saved under another name").clicked() {
                    state.file_cmd = Some(2);
                }
            });
        }
        ui.separator();
    }

    /// What feature recognition found, to choose from and make toolpaths for.
    fn features_window(&mut self, ctx: &egui::Context) {
        if !self.features_open {
            return;
        }
        use bicam::cam::features::{self, Kind};
        let i = self.active.min(self.docs.len() - 1);
        let mut open = true;
        let (found, notes) = (&mut self.features, &self.features_notes);
        let Some(state) = self.docs[i].cam.as_mut() else {
            self.features_open = false;
            return;
        };
        let from_model = state.job.source.as_ref().unwrap_or(&state.job.geometry).model.is_some();
        let mut made = None;
        egui::Window::new("Features").open(&mut open).default_width(430.0).resizable(true).show(ctx, |ui| { scale_to(ui, [430.0, 0.0]);
            ui.weak(if from_model {
                "Found in the 3D model, looking down on it as drawn. Depths are measured from the top of the part; outlines are taken from the model and added to the drawing."
            } else {
                "Found in the drawing, by which outline lies inside which. A drawing does not say how deep anything is: holes and the outside are taken as going through the stock, pockets half way. Change any depth here."
            });
            for n in notes {
                ui.colored_label(ui.visuals().warn_fg_color, n);
            }
            ui.add_space(4.0);
            egui::ScrollArea::vertical().max_height(320.0).show(ui, |ui| {
                egui::Grid::new("features_grid").num_columns(3).striped(true).spacing([10.0, 5.0]).show(ui, |ui| {
                    for f in found.iter_mut() {
                        ui.checkbox(&mut f.on, "").on_hover_text("Make a toolpath for this");
                        ui.label(f.says()).on_hover_text(match f.kind {
                            Kind::Hole if f.flat || f.diameter > 13.0 => "Opened to size with an end mill (Drill, Circle mill): it is flat at the bottom, or too big to drill",
                            Kind::Hole => "Drilled with a drill of its own size, pecking",
                            Kind::Pocket => "A Pocket, with whatever stands in it left as islands, and an end mill small enough to work in it",
                            Kind::OpenFace => "A Pocket cut out past the edge of the part where the face is open, round anything that stands above it",
                            Kind::Outside => "A Contour round the outside, cut last",
                            Kind::Lines => "A Contour on the line, shallow, with an engraving cutter",
                        });
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut f.depth).range(0.01..=1000.0).speed(0.05).max_decimals(3).suffix(" mm")).on_hover_text("How deep, below the top of the part");
                            ui.checkbox(&mut f.through, "through").on_hover_text("Goes right through: cut half a millimetre past the depth so nothing is left hanging on");
                        });
                        ui.end_row();
                    }
                });
            });
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                let any = found.iter().any(|f| f.on);
                if ui.add_enabled(any, egui::Button::new("Add toolpaths")).on_hover_text("Add a toolpath for each one ticked, in the order shown: faces and pockets, then holes, then the outside. Each gets a tool to suit, which you can change like any other. Undo takes them away again").clicked() {
                    made = Some(features::toolpaths(&mut state.job, found));
                }
                if ui.button("All").clicked() {
                    found.iter_mut().for_each(|f| f.on = true);
                }
                if ui.button("None").clicked() {
                    found.iter_mut().for_each(|f| f.on = false);
                }
            });
        });
        if let Some(n) = made {
            state.sel = state.job.ops.len().saturating_sub(1);
            state.placed();
            state.refit = false;
            self.status = Some((format!("Added {n} toolpath{}: look each one over before cutting", if n == 1 { "" } else { "s" }), 0.0));
            open = false;
        }
        self.features_open &= open;
    }

    /// Draw a part, or add to one: shapes by their size and place, and
    /// changes to the outlines already there.
    fn draw_window(&mut self, ctx: &egui::Context) {
        if !self.draw_open {
            return;
        }
        let i = self.active.min(self.docs.len() - 1);
        let mut open = true;
        let d = &mut self.draw;
        let Some(state) = self.docs[i].cam.as_mut() else {
            self.draw_open = false;
            return;
        };
        egui::Window::new("Draw").open(&mut open).default_width(330.0).resizable(true).show(ctx, |ui| { scale_to(ui, [330.0, 0.0]);
            if state.job.turn.is_some() {
                ui.label("A lathe job is made from its profile. Switch the job to Mill to draw, then back to Lathe.");
                return;
            }
            let num = |ui: &mut egui::Ui, v: &mut f64, prefix: &str, tip: &str| {
                ui.add(egui::DragValue::new(v).range(-100000.0..=100000.0).speed(0.1).max_decimals(3).prefix(prefix)).on_hover_text(tip);
            };
            let mut changed = false;
            // ---- with the mouse ---------------------------------------------------------------
            ui.horizontal_wrapped(|ui| {
                ui.label("Mouse");
                let was = d.mouse;
                ui.selectable_value(&mut d.mouse, 0, "Off").on_hover_text("Clicks in the view do what they usually do: pick outlines for the selected toolpath");
                ui.selectable_value(&mut d.mouse, 1, "Places shapes").on_hover_text("Click in the view to draw the shape chosen below. Dragging still turns the view; look from Top to draw square on");
                ui.selectable_value(&mut d.mouse, 2, "Picks outline").on_hover_text("Click an outline in the view to choose it in the list below, to move, turn or delete it");
                ui.selectable_value(&mut d.mouse, 3, "Trims").on_hover_text("Click a stretch of a line to cut it away, back to where other lines cross it on either side. Trim what you do not want of shapes that overlap, then Join lines to make one outline of what is left");
                ui.selectable_value(&mut d.mouse, 4, "Rounds corner").on_hover_text("Click near a corner to round it to the Fillet radius below");
                if d.mouse != was {
                    d.clicks.clear();
                }
            });
            if d.mouse == 1 {
                ui.horizontal(|ui| {
                    ui.label("Snap to");
                    ui.add(egui::DragValue::new(&mut d.snap).range(0.0..=100.0).speed(0.05).max_decimals(3).suffix(" mm")).on_hover_text("Clicks land on whole multiples of this, so sizes come out as round numbers. 0 lets them land anywhere");
                    if let Some(h) = d.hover {
                        ui.weak(format!("X{:.3} Y{:.3}", h[0], h[1]));
                    }
                });
                let hint = match (d.shape, d.clicks.len()) {
                    (0, 0) => "Click one corner of the rectangle.",
                    (0, _) => "Click the opposite corner.",
                    (1, 0) => "Click the middle of the circle.",
                    (1, _) => "Click a place on its rim.",
                    (2, 0) => "Click the middle of one round end. The width is the number below.",
                    (2, _) => "Click the middle of the other end.",
                    (3, 0) => "Click the middle of the polygon. Sides is the number below.",
                    (3, _) => "Click the middle of a flat.",
                    (4, 0) => "Click each point of the line in turn, then Finish.",
                    (4, _) => "Click the next point, or Finish below.",
                    (5, _) => "Click where each point goes.",
                    (7, _) => "Click where the lettering starts: the foot of its first letter.",
                    (_, 0) => "Click the middle of the bolt circle. The number and size of the holes are below.",
                    _ => "Click where the first hole goes.",
                };
                ui.weak(hint);
                if !d.clicks.is_empty() {
                    ui.horizontal(|ui| {
                        if d.shape == 4 && d.clicks.len() >= 2 {
                            if ui.button("Finish").on_hover_text("End the line here, open").clicked() {
                                d.closed = false;
                                state.job.draw(|g| draw_shape(g, d));
                                d.clicks.clear();
                                changed = true;
                            }
                            if d.clicks.len() >= 3 && ui.button("Close and finish").on_hover_text("Join the last point back to the first: an outline").clicked() {
                                d.closed = true;
                                state.job.draw(|g| draw_shape(g, d));
                                d.clicks.clear();
                                changed = true;
                            }
                        }
                        if ui.button("Undo click").clicked() {
                            d.clicks.pop();
                            let pts = d.clicks.clone();
                            draw_from_clicks(d, &pts);
                        }
                        if ui.button("Cancel").clicked() {
                            d.clicks.clear();
                        }
                    });
                }
            }
            ui.separator();
            ui.strong("Add a shape");
            const SHAPES: [&str; 8] = ["Rectangle", "Circle", "Slot", "Polygon", "Line", "Point", "Bolt circle", "Text"];
            egui::ComboBox::from_id_salt("draw_shape").width(140.0).selected_text(SHAPES[d.shape.min(7)]).show_ui(ui, |ui| {
                for (k, name) in SHAPES.iter().enumerate() {
                    ui.selectable_value(&mut d.shape, k, *name);
                }
            });
            egui::Grid::new("draw_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                let place = |ui: &mut egui::Ui, label: &str, p: &mut [f64; 2], tip: &str| {
                    ui.label(label);
                    ui.horizontal(|ui| {
                        num(ui, &mut p[0], "X ", tip);
                        num(ui, &mut p[1], "Y ", tip);
                    });
                    ui.end_row();
                };
                match d.shape {
                    0 => {
                        place(ui, "Lower left corner", &mut d.at, "Where the rectangle's lower left corner is, mm");
                        place(ui, "Size", &mut d.size, "How long it is along X and along Y");
                        ui.label("Corner radius");
                        num(ui, &mut d.corner, "", "Round the corners by this radius. 0 for square corners");
                        ui.end_row();
                    }
                    1 => {
                        place(ui, "Centre", &mut d.at, "The middle of the circle");
                        ui.label("Diameter");
                        num(ui, &mut d.diameter, "", "A circle is also a hole: Drill, Circle mill and Thread mill find it");
                        ui.end_row();
                    }
                    2 => {
                        place(ui, "From", &mut d.at, "The middle of one round end");
                        place(ui, "To", &mut d.to, "The middle of the other round end");
                        ui.label("Width");
                        num(ui, &mut d.width, "", "How wide the slot is: its ends are half circles of this diameter");
                        ui.end_row();
                    }
                    3 => {
                        place(ui, "Centre", &mut d.at, "The middle of the polygon");
                        ui.label("Sides");
                        ui.add(egui::DragValue::new(&mut d.sides).range(3..=360));
                        ui.end_row();
                        ui.label("Across flats");
                        num(ui, &mut d.diameter, "", "From one flat to the one opposite: the spanner size of a hexagon");
                        ui.end_row();
                        ui.label("Turned");
                        ui.add(egui::DragValue::new(&mut d.turned).range(-360.0..=360.0).speed(1.0).suffix("°")).on_hover_text("0 puts a corner on the X axis side; turn it to suit");
                        ui.end_row();
                    }
                    4 => {
                        ui.label("Through");
                        ui.add(egui::TextEdit::singleline(&mut d.points).desired_width(190.0).font(egui::TextStyle::Monospace)).on_hover_text("The points the line goes through, in order: X and Y of each, with a semicolon between points. For example 0 0; 50 0; 50 30");
                        ui.end_row();
                        ui.label("");
                        ui.checkbox(&mut d.closed, "Closed back to its start").on_hover_text("A closed line is an outline that can be pocketed or cut round; an open one can be followed (Contour, On the line), engraved or projected");
                        ui.end_row();
                    }
                    5 => place(ui, "At", &mut d.at, "A point to drill"),
                    7 => {
                        ui.label("Says");
                        ui.add(egui::TextEdit::singleline(&mut d.text).desired_width(190.0)).on_hover_text("What to engrave. Capitals, figures and the usual marks; small letters are drawn as capitals. The letters are single strokes: the line a pointed cutter follows");
                        ui.end_row();
                        place(ui, "Starts at", &mut d.at, "The foot of the first letter, at its left");
                        ui.label("Height");
                        num(ui, &mut d.text_height, "", "How tall the letters are, mm. Each takes a width of this height, including the gap after it");
                        ui.end_row();
                        ui.label("Turned");
                        ui.add(egui::DragValue::new(&mut d.turned).range(-360.0..=360.0).speed(1.0).suffix("°")).on_hover_text("0 reads along X; 90 reads up the part");
                        ui.end_row();
                        ui.label("Engrave it");
                        egui::ComboBox::from_id_salt("draw_engrave").width(170.0).selected_text(["Just draw it", "Flat, on top of the stock", "Onto the 3D model"][d.engrave.min(2)]).show_ui(ui, |ui| {
                            ui.selectable_value(&mut d.engrave, 0, "Just draw it").on_hover_text("Add the letters to the drawing only, to give to a toolpath yourself");
                            ui.selectable_value(&mut d.engrave, 1, "Flat, on top of the stock").on_hover_text("Also add a Contour that follows every stroke on the line, this deep, with an engraving cutter");
                            ui.selectable_value(&mut d.engrave, 2, "Onto the 3D model").on_hover_text("Also add a Surface toolpath that projects the strokes onto the model and cuts them this deep into it. Needs a 3D model");
                        });
                        ui.end_row();
                        if d.engrave > 0 {
                            ui.label("Depth");
                            num(ui, &mut d.engrave_depth, "", "How deep the letters are cut, mm");
                            ui.end_row();
                        }
                        let unknown: String = d.text.chars().filter(|c| !bicam::cam::text::known(*c)).collect();
                        if !unknown.is_empty() {
                            ui.label("");
                            ui.colored_label(ui.visuals().warn_fg_color, format!("No letter for: {unknown}  (left as spaces)"));
                            ui.end_row();
                        }
                    }
                    _ => {
                        place(ui, "Centre", &mut d.at, "The middle of the circle the holes are on");
                        ui.label("Circle diameter");
                        num(ui, &mut d.circle, "", "The diameter of the circle through the middles of the holes");
                        ui.end_row();
                        ui.label("Holes");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut d.count).range(1..=360));
                            num(ui, &mut d.diameter, "dia ", "The size of each hole. 0 makes them bare points to drill");
                        });
                        ui.end_row();
                        ui.label("First at");
                        ui.add(egui::DragValue::new(&mut d.turned).range(-360.0..=360.0).speed(1.0).suffix("°")).on_hover_text("The angle of the first hole, from the X axis");
                        ui.end_row();
                    }
                }
            });
            if ui.button("Add").on_hover_text("Add this shape to the drawing. It is drawn where the numbers say, in the part's own coordinates as drawn").clicked() {
                let d = &*d;
                draw_into(&mut state.job, d);
                changed = true;
            }
            ui.separator();
            // ---- what is there, and changing it ---------------------------------------------
            let g = &state.job.geometry;
            let (count, points) = (g.chains.len(), g.holes.iter().filter(|h| h.chain.is_none()).count());
            ui.strong(format!("Outlines ({count}){}", if points > 0 { format!(", and {points} point{}", if points == 1 { "" } else { "s" }) } else { String::new() }));
            if count == 0 {
                ui.weak("Nothing drawn yet.");
            }
            d.sel = d.sel.min(count.saturating_sub(1));
            egui::ScrollArea::vertical().max_height(150.0).show(ui, |ui| {
                for k in 0..count {
                    let c = &g.chains[k];
                    let says = match g.chain_box(k) {
                        Some((lo, size)) => {
                            let hole = g.holes.iter().find(|h| h.chain == Some(k));
                            match hole {
                                Some(h) => format!("{}  circle {:.2} dia at X{:.2} Y{:.2}", k + 1, h.diameter, h.at[0], h.at[1]),
                                None => format!("{}  {} {:.2} x {:.2} at X{:.2} Y{:.2}", k + 1, if c.closed { "outline" } else { "line" }, size[0], size[1], lo[0], lo[1]),
                            }
                        }
                        None => format!("{}  (empty)", k + 1),
                    };
                    ui.selectable_value(&mut d.sel, k, says);
                }
            });
            if count > 0 {
                let k = d.sel;
                let mid = g.chain_box(k).map_or([0.0, 0.0], |(lo, size)| [lo[0] + size[0] / 2.0, lo[1] + size[1] / 2.0]);
                let closed = g.chains[k].closed;
                // (changes are made to the drawing as it was drawn, which the placed part is worked out from)
                egui::Grid::new("draw_change").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                    if ui.button("Move").on_hover_text("Move the chosen outline by this much").clicked() {
                        let by = d.shift;
                        state.job.draw(|g| g.transform_chain(k, |q| [q[0] + by[0], q[1] + by[1]], 1.0, false));
                        changed = true;
                    }
                    ui.horizontal(|ui| {
                        num(ui, &mut d.shift[0], "X ", "How far along X");
                        num(ui, &mut d.shift[1], "Y ", "How far along Y");
                    });
                    ui.end_row();
                    if ui.button("Turn").on_hover_text("Turn the chosen outline about its own middle, counter-clockwise").clicked() {
                        let (sin, cos) = d.turn.to_radians().sin_cos();
                        state.job.draw(|g| g.transform_chain(k, |q| [mid[0] + (q[0] - mid[0]) * cos - (q[1] - mid[1]) * sin, mid[1] + (q[0] - mid[0]) * sin + (q[1] - mid[1]) * cos], 1.0, false));
                        changed = true;
                    }
                    ui.add(egui::DragValue::new(&mut d.turn).range(-360.0..=360.0).speed(1.0).suffix("°"));
                    ui.end_row();
                    if ui.button("Scale").on_hover_text("Make the chosen outline this many times its size, about its own middle").clicked() && d.scale.abs() > 1e-6 {
                        let by = d.scale;
                        state.job.draw(|g| g.transform_chain(k, |q| [mid[0] + (q[0] - mid[0]) * by, mid[1] + (q[1] - mid[1]) * by], by, false));
                        changed = true;
                    }
                    ui.add(egui::DragValue::new(&mut d.scale).range(0.001..=1000.0).speed(0.01).max_decimals(4).prefix("x "));
                    ui.end_row();
                    if ui.button("Fillet").on_hover_text("Round every corner of the chosen outline to this radius. A corner whose sides are too short for it is left sharp. To round just one, set Mouse to Rounds corner and click it").clicked() {
                        let (by, mut did) = (d.round, (0, 0));
                        state.job.draw(|g| did = g.fillet_chain(k, by, false, None));
                        d.said = format!("{} corner{} rounded{}", did.0, if did.0 == 1 { "" } else { "s" }, if did.1 > 0 { format!(", {} had no room", did.1) } else { String::new() });
                        changed = did.0 > 0;
                    }
                    num(ui, &mut d.round, "R ", "The radius corners are rounded to");
                    ui.end_row();
                    if ui.button("Chamfer").on_hover_text("Cut every corner of the chosen outline off straight, beginning this far along each side").clicked() {
                        let (by, mut did) = (d.cut_off, (0, 0));
                        state.job.draw(|g| did = g.fillet_chain(k, by, true, None));
                        d.said = format!("{} corner{} cut off{}", did.0, if did.0 == 1 { "" } else { "s" }, if did.1 > 0 { format!(", {} had no room", did.1) } else { String::new() });
                        changed = did.0 > 0;
                    }
                    num(ui, &mut d.cut_off, "", "How far along each side from the corner the cut begins");
                    ui.end_row();
                    if ui.add_enabled(closed, egui::Button::new("Offset")).on_hover_text("Add a new outline this much bigger all round than the chosen one (negative for smaller). Closed outlines only").clicked() {
                        let by = d.grow;
                        state.job.draw(|g| {
                            g.offset_chain(k, by);
                        });
                        changed = true;
                    }
                    num(ui, &mut d.grow, "by ", "How much bigger all round, mm");
                    ui.end_row();
                });
                ui.horizontal(|ui| {
                    if ui.button("Mirror left-right").on_hover_text("Flip the chosen outline about its own middle, left for right").clicked() {
                        state.job.draw(|g| g.transform_chain(k, |q| [2.0 * mid[0] - q[0], q[1]], 1.0, true));
                        changed = true;
                    }
                    if ui.button("Mirror up-down").clicked() {
                        state.job.draw(|g| g.transform_chain(k, |q| [q[0], 2.0 * mid[1] - q[1]], 1.0, true));
                        changed = true;
                    }
                    if ui.button(RichText::new("Delete").color(ui.visuals().error_fg_color)).on_hover_text("Take the chosen outline out of the drawing. Toolpaths that were given it lose it").clicked() {
                        state.job.erase_chain(k);
                        changed = true;
                    }
                });
            }
            ui.horizontal(|ui| {
                if ui.button("Join lines").on_hover_text("Join the open lines whose ends meet into longer ones, and close any that come back to where they began: what makes an outline of separate lines, or of what is left after trimming. Toolpaths stay on the outlines they were given").clicked() {
                    let joined = state.job.join_lines(d.join_within.max(1e-6));
                    d.said = if joined > 0 { format!("{joined} join{} made", if joined == 1 { "" } else { "s" }) } else { "No open lines with ends that meet".to_string() };
                    changed = joined > 0;
                }
                ui.add(egui::DragValue::new(&mut d.join_within).range(0.0001..=10.0).speed(0.001).max_decimals(4).prefix("within ").suffix(" mm")).on_hover_text("How near two ends must be to count as meeting");
            });
            // ---- copies of the parts laid out on a sheet -----------------------------------------
            ui.separator();
            ui.label(RichText::new("Nest on a sheet").strong());
            egui::Grid::new("draw_nest").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                ui.label("Sheet");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut d.nest.sheet[0]).range(1.0..=100000.0).speed(1.0).max_decimals(1).prefix("X ")).on_hover_text("The sheet's length, mm");
                    ui.add(egui::DragValue::new(&mut d.nest.sheet[1]).range(1.0..=100000.0).speed(1.0).max_decimals(1).prefix("Y ")).on_hover_text("The sheet's width, mm");
                });
                ui.end_row();
                ui.label("Spacing");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut d.nest.gap).range(0.0..=1000.0).speed(0.1).max_decimals(2).prefix("between ")).on_hover_text("Kept between one part and the next, mm: room for the cut and its lead-in, or for the cutter");
                    ui.add(egui::DragValue::new(&mut d.nest.margin).range(0.0..=1000.0).speed(0.1).max_decimals(2).prefix("edge ")).on_hover_text("Kept clear at the edges of the sheet, mm");
                });
                ui.end_row();
                ui.label("Of each part");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut d.nest.copies).range(1..=10000)).on_hover_text("How many of every part in the drawing");
                    ui.checkbox(&mut d.nest.turn, "May be turned").on_hover_text("A part may be laid on its side, a quarter turn, where that fits more on the sheet. Untick for material with a grain");
                });
                ui.end_row();
            });
            if ui.button("Nest").on_hover_text("Lay that many of each part out on the sheet in rows, from the lower left corner of the drawing. A part is an outline with whatever is inside it. Every toolpath that was given an outline is given its copies as well. Undo takes it back").clicked() {
                let out = state.job.nest(&d.nest);
                d.said = if out.parts == 0 {
                    "Nothing in the drawing to nest".to_string()
                } else if out.placed == 0 {
                    "The sheet is too small for even one part: nothing was moved".to_string()
                } else if out.placed < out.asked {
                    format!("Only {} of {} fitted on the sheet. They reach {:.0} x {:.0} mm of it", out.placed, out.asked, out.used[0], out.used[1])
                } else {
                    format!("{} parts nested, reaching {:.0} x {:.0} mm of the sheet", out.placed, out.used[0], out.used[1])
                };
                changed = out.placed > 0;
            }
            if !d.said.is_empty() {
                ui.weak(&d.said);
            }
            if points > 0 && ui.button("Remove the last point").on_hover_text("Take away the point added most recently").clicked() {
                state.job.draw(|g| {
                    if let Some(k) = g.holes.iter().rposition(|h| h.chain.is_none()) {
                        g.holes.remove(k);
                    }
                });
                changed = true;
            }
            if changed {
                // the stock, the wireframe and the program all follow the drawing; the view stays where it is
                state.placed();
                state.refit = state.job.geometry.chains.len() + state.job.geometry.holes.len() <= 1;
            }
        });
        self.draw_open &= open;
        if !self.draw_open {
            self.draw.mouse = 0;
            self.draw.clicks.clear();
        }
    }

    /// The tool library: a list of the user's tools on the left, and the
    /// chosen tool's measurements with a drawing of it on the right.
    fn library_window(&mut self, ctx: &egui::Context) {
        if !self.library_open {
            return;
        }
        use bicam::stock::{LibraryTool, ToolColumn, ToolKind};
        let pal = Palette::new(self.settings.dark);
        let mut open = true;
        let mut message: Option<String> = None;
        // (how many of the library's tools the table shows, for the foot of the window)
        let mut shown = 0;
        if self.lib_selected >= self.settings.library.len() {
            self.lib_selected = self.settings.library.len().saturating_sub(1);
        }
        egui::Window::new("Tool library")
            .open(&mut open)
            .collapsible(true)
            .resizable(true)
            // (a name of its own, so that it opens at the size the table wants and not the one remembered for the
            // list it was; and over the panels at the sides, where the screen is no wider than it needs)
            .id(egui::Id::new("tool_library_table"))
            .constrain_to(ctx.screen_rect())
            .default_width(1100.0)
            .default_height(600.0)
            .min_width(760.0)
            .show(ctx, |ui| { scale_to(ui, [1100.0, 600.0]);
                // ---- what the table shows: the types let through, by a picture of each, and the sizes and ends.
                // (Before 2026-12-17 the library was a list of names with a line under each, found only by typing.)
                let (steel, gold) = (egui::Color32::from_rgb(170, 174, 184), egui::Color32::from_rgb(226, 190, 88));
                let mut have: std::collections::HashMap<ToolKind, usize> = std::collections::HashMap::new();
                for t in &self.settings.library {
                    *have.entry(t.shape.kind).or_default() += 1;
                }
                egui::TopBottomPanel::top("library_filter").show_inside(ui, |ui| {
                    ui.add_space(2.0);
                    let side = (ui.text_style_height(&egui::TextStyle::Body) * 2.1).round();
                    ui.horizontal_wrapped(|ui| {
                        ui.spacing_mut().item_spacing = egui::vec2(3.0, 3.0);
                        let mut group = "";
                        for k in ToolKind::ALL.into_iter().chain(ToolKind::LATHE) {
                            if k.group() != group {
                                if !group.is_empty() {
                                    ui.add_space(side * 0.3);
                                }
                                group = k.group();
                            }
                            let on = !self.lib_filter.off.contains(&k);
                            let n = have.get(&k).copied().unwrap_or(0);
                            let (rect, resp) = ui.allocate_exact_size(egui::vec2(side, side), egui::Sense::click());
                            resp.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::Checkbox, true, on, format!("Type: {}", k.name())));
                            if ui.is_rect_visible(rect) {
                                let v = ui.visuals();
                                let fill = if on { v.selection.bg_fill.gamma_multiply(if resp.hovered() { 0.6 } else { 0.4 }) } else if resp.hovered() { v.widgets.hovered.weak_bg_fill } else { v.extreme_bg_color };
                                ui.painter().rect(rect, 4.0, fill, egui::Stroke::new(1.0_f32, if on { v.selection.bg_fill } else { v.widgets.noninteractive.bg_stroke.color }));
                                // (a type the library has none of is drawn faint: there is nothing of it to show or hide)
                                let fade = if n == 0 { 0.35 } else if on { 1.0 } else { 0.6 };
                                tool_glyph(ui.painter(), rect.shrink(side * 0.14), k, steel.gamma_multiply(fade), gold.gamma_multiply(fade));
                            }
                            let says = format!("{}{}: {} in the library. Click to {} tools of this type", k.name()[..1].to_uppercase(), &k.name()[1..], n, if on { "hide" } else { "show" });
                            if resp.on_hover_text(says).clicked() {
                                if on {
                                    self.lib_filter.off.push(k);
                                } else {
                                    self.lib_filter.off.retain(|x| *x != k);
                                }
                            }
                        }
                    });
                    ui.add_space(2.0);
                    ui.horizontal(|ui| {
                        if ui.button("All").on_hover_text("Show tools of every type").clicked() {
                            self.lib_filter.off.clear();
                        }
                        if ui.button("None").on_hover_text("Hide every type, to then click the ones wanted").clicked() {
                            self.lib_filter.off = ToolKind::ALL.into_iter().chain(ToolKind::LATHE).collect();
                        }
                        ui.separator();
                        ui.label("Diameter");
                        const HOW: [&str; 4] = ["any", "equal to", "less than", "greater than"];
                        egui::ComboBox::from_id_salt("lib_dia_how").selected_text(HOW[self.lib_filter.dia_how.min(3) as usize]).width(96.0).show_ui(ui, |ui| {
                            for (n, name) in HOW.iter().enumerate() {
                                ui.selectable_value(&mut self.lib_filter.dia_how, n as u8, *name);
                            }
                        }).response.on_hover_text("Show only tools of a diameter: equal to the size beside this, less than it, or greater");
                        ui.add_enabled(self.lib_filter.dia_how != 0, egui::DragValue::new(&mut self.lib_filter.dia).range(0.0..=1000.0).speed(0.1).max_decimals(3).suffix(" mm"));
                        ui.separator();
                        ui.checkbox(&mut self.lib_filter.radius[0], "No radius").on_hover_text("Tools with a square or pointed end: end mills, drills, chamfer mills and the like");
                        ui.checkbox(&mut self.lib_filter.radius[1], "Corner radius").on_hover_text("Tools with a radius on the corner: bull nose, high feed, turning inserts");
                        ui.checkbox(&mut self.lib_filter.radius[2], "Full radius").on_hover_text("Tools with a ball end");
                        ui.separator();
                        const WHOSE: [&str; 3] = ["Mill and lathe", "Mill", "Lathe"];
                        egui::ComboBox::from_id_salt("lib_machine").selected_text(WHOSE[self.lib_filter.machine.min(2) as usize]).width(110.0).show_ui(ui, |ui| {
                            for (n, name) in WHOSE.iter().enumerate() {
                                ui.selectable_value(&mut self.lib_filter.machine, n as u8, *name);
                            }
                        }).response.on_hover_text("Show a mill's tools, a lathe's, or both");
                        ui.separator();
                        if ui.add_enabled(!self.lib_filter.shows_all() || !self.lib_search.is_empty(), egui::Button::new("Reset all")).on_hover_text("Show every tool again").clicked() {
                            self.lib_filter.reset();
                            self.lib_search.clear();
                        }
                    });
                    ui.add_space(4.0);
                });

                // ---- what the last import brought, until it is dismissed ----------------
                if let Some(imported) = &self.lib_imported {
                    let mut then = None;
                    egui::TopBottomPanel::top("library_imported").show_inside(ui, |ui| {
                        ui.add_space(2.0);
                        ui.horizontal(|ui| {
                            ui.strong(&imported.said);
                            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                if ui.small_button("Dismiss").on_hover_text("Put this message away").clicked() {
                                    then = Some(false);
                                }
                                if !imported.tools.is_empty() && ui.small_button("Take them out again").on_hover_text("Remove the tools this import added, leaving the library as it was before").clicked() {
                                    then = Some(true);
                                }
                            });
                        });
                        for note in &imported.notes {
                            ui.add(egui::Label::new(RichText::new(note).small().weak()).wrap());
                        }
                        ui.add_space(4.0);
                    });
                    if let Some(remove) = then {
                        if let Some(imported) = self.lib_imported.take().filter(|_| remove) {
                            let before = self.settings.library.len();
                            self.settings.library.retain(|t| !imported.tools.contains(t));
                            let gone = before - self.settings.library.len();
                            self.lib_selected = self.lib_selected.min(self.settings.library.len().saturating_sub(1));
                            message = Some(format!("Took out {} tool{} that the import added", gone, if gone == 1 { "" } else { "s" }));
                        }
                    }
                }

                // ---- the table ---------------------------------------------------
                let rows = self.lib_filter.view(&self.settings.library, &self.lib_search);
                shown = rows.len();
                egui::SidePanel::left("library_table").resizable(true).default_width(630.0).min_width(380.0).show_inside(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.add(egui::TextEdit::singleline(&mut self.lib_search).hint_text("Search name, type or size").desired_width(f32::INFINITY));
                    });
                    ui.add_space(2.0);
                    egui::TopBottomPanel::bottom("library_list_buttons").show_inside(ui, |ui| {
                        ui.add_space(4.0);
                        ui.horizontal(|ui| {
                            if ui.button("Add").on_hover_text("Add a new tool to the library").clicked() {
                                self.settings.library.push(LibraryTool::new("New tool", 6.0, ToolKind::Flat));
                                self.lib_selected = self.settings.library.len() - 1;
                                self.lib_search.clear();
                                // (so that the new tool is in the table, whatever was held back)
                                self.lib_filter.reset();
                            }
                            if ui.button("Examples").on_hover_text("Add one tool of every type the library does not start with: bull nose, tapered, spot drill, countersink, T-slot, probe, turning inserts and the rest, each in an ordinary size to correct to your own. Those already in the library by name are not added again").clicked() {
                                let mut added = 0;
                                for t in LibraryTool::examples() {
                                    if !self.settings.library.iter().any(|have| have.name == t.name) {
                                        self.settings.library.push(t);
                                        added += 1;
                                    }
                                }
                                if added > 0 {
                                    self.lib_selected = self.settings.library.len() - added;
                                    self.lib_search.clear();
                                    self.lib_filter.reset();
                                }
                            }
                            let any = !self.settings.library.is_empty();
                            if ui.add_enabled(any, egui::Button::new("Duplicate")).on_hover_text("Make another tool like the chosen one").clicked() {
                                let mut t = self.settings.library[self.lib_selected].clone();
                                t.name.push_str(" (copy)");
                                self.settings.library.insert(self.lib_selected + 1, t);
                                self.lib_selected += 1;
                            }
                            if ui.add_enabled(any, egui::Button::new(RichText::new("Delete").color(pal.error))).clicked() {
                                let gone = self.settings.library.remove(self.lib_selected);
                                message = Some(format!("Removed \"{}\" from the library", gone.name));
                                self.lib_deleted = Some((self.lib_selected, gone));
                                self.lib_selected = self.lib_selected.min(self.settings.library.len().saturating_sub(1));
                            }
                        });
                        // one step back from a slip of the mouse
                        if let Some((_, gone)) = &self.lib_deleted {
                            let label = format!("Undo delete of \"{}\"", gone.name);
                            if ui.small_button(label).clicked() {
                                let (at, tool) = self.lib_deleted.take().unwrap();
                                let at = at.min(self.settings.library.len());
                                self.settings.library.insert(at, tool);
                                self.lib_selected = at;
                            }
                        }
                    });
                    // (a column for the picture, the name in what room is left, and the rest as wide as their figures)
                    let font = egui::TextStyle::Body.resolve(ui.style());
                    let em = font.size;
                    let high = (em * 1.75).round();
                    let all = (ui.available_width() - ui.spacing().scroll.bar_width - ui.spacing().scroll.bar_inner_margin - 2.0).max(em * 20.0);
                    let mut wide = [em * 2.1, 0.0, em * 8.2, em * 4.0, em * 4.4, em * 4.0, em * 5.2];
                    wide[1] = (all - wide.iter().sum::<f32>()).max(em * 6.0);
                    let pad = em * 0.45;
                    const HEADS: [(&str, ToolColumn, &str); 6] = [
                        ("Name", ToolColumn::Name, "The tool's name"),
                        ("Type", ToolColumn::Type, "What kind of tool it is"),
                        ("Dia", ToolColumn::Diameter, "Cutting diameter, mm (the blade's width for a groove tool)"),
                        ("Radius", ToolColumn::Corner, "The radius on its end, mm: the corner radius, or half the diameter of a ball"),
                        ("Flute", ToolColumn::Flute, "Length of the cutting part, mm"),
                        ("Stick-out", ToolColumn::StickOut, "From the tip to the face of the holder, mm"),
                    ];
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 0.0;
                        ui.add_space(wide[0]);
                        for (n, (title, column, tip)) in HEADS.into_iter().enumerate() {
                            let by = self.lib_filter.sort.filter(|s| s.0 == column).map(|s| s.1);
                            let (rect, resp) = ui.allocate_exact_size(egui::vec2(wide[n + 1], high), egui::Sense::click());
                            resp.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, true, match by {
                                Some(true) => format!("{title}, upwards"),
                                Some(false) => format!("{title}, downwards"),
                                None => title.to_string(),
                            }));
                            if ui.is_rect_visible(rect) {
                                let ink = if by.is_some() || resp.hovered() { ui.visuals().strong_text_color() } else { ui.visuals().weak_text_color() };
                                let figures = n >= 2;
                                let at = if figures { egui::pos2(rect.right() - pad - if by.is_some() { em * 0.8 } else { 0.0 }, rect.center().y) } else { egui::pos2(rect.left() + pad, rect.center().y) };
                                let drawn = ui.painter().with_clip_rect(rect).text(at, if figures { egui::Align2::RIGHT_CENTER } else { egui::Align2::LEFT_CENTER }, title, font.clone(), ink);
                                // (which way it is in order: a small arrow after the title)
                                if let Some(up) = by {
                                    let c = egui::pos2(drawn.right() + em * 0.5, rect.center().y);
                                    let (h, w) = (em * 0.22 * if up { -1.0 } else { 1.0 }, em * 0.26);
                                    ui.painter().add(egui::Shape::convex_polygon(vec![egui::pos2(c.x - w, c.y - h), egui::pos2(c.x + w, c.y - h), egui::pos2(c.x, c.y + h)], ink, egui::Stroke::NONE));
                                }
                            }
                            if resp.on_hover_text(format!("{tip}. Click to put the table in order by it; again for the other way; a third time for the order the library is in")).clicked() {
                                self.lib_filter.sort = match by {
                                    None => Some((column, true)),
                                    Some(true) => Some((column, false)),
                                    Some(false) => None,
                                };
                            }
                        }
                    });
                    let line = ui.available_rect_before_wrap();
                    ui.painter().hline(line.x_range(), line.top(), ui.visuals().widgets.noninteractive.bg_stroke);
                    ui.add_space(1.0);
                    let mut picked_now = None;
                    // (a tool newly chosen is brought into view: one just added or imported is at the foot of a long table)
                    let chosen_id = egui::Id::new("library_table_chosen");
                    let reveal = ui.ctx().data(|d| d.get_temp::<usize>(chosen_id)) != Some(self.lib_selected);
                    ui.ctx().data_mut(|d| d.insert_temp(chosen_id, self.lib_selected));
                    egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                        ui.spacing_mut().item_spacing.y = 0.0;
                        for (n, &i) in rows.iter().enumerate() {
                            let t = &self.settings.library[i];
                            let picked = i == self.lib_selected;
                            let (rect, resp) = ui.allocate_exact_size(egui::vec2(wide.iter().sum(), high), egui::Sense::click());
                            resp.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::SelectableLabel, true, picked, &t.name));
                            if picked && reveal {
                                resp.scroll_to_me(None);
                            }
                            if ui.is_rect_visible(rect) {
                                let v = ui.visuals();
                                if picked {
                                    ui.painter().rect_filled(rect, 3.0, v.selection.bg_fill);
                                } else if resp.hovered() {
                                    ui.painter().rect_filled(rect, 3.0, v.widgets.hovered.weak_bg_fill);
                                } else if n % 2 == 1 {
                                    ui.painter().rect_filled(rect, 0.0, v.faint_bg_color);
                                }
                                let ink = if picked { v.selection.stroke.color } else { v.text_color() };
                                let figure = |x: f64| {
                                    let text = format!("{x:.3}");
                                    text.trim_end_matches('0').trim_end_matches('.').to_string()
                                };
                                let cells = [
                                    t.name.clone(),
                                    t.shape.kind.name().to_string(),
                                    figure(t.shape.diameter),
                                    t.corner_radius().map_or("-".to_string(), figure),
                                    figure(t.body.flute_len),
                                    figure(t.body.stickout),
                                ];
                                let mut x = rect.left();
                                tool_glyph(ui.painter(), egui::Rect::from_center_size(egui::pos2(x + wide[0] / 2.0, rect.center().y), egui::vec2(high * 0.74, high * 0.74)), t.shape.kind, steel, gold);
                                x += wide[0];
                                for (c, text) in cells.into_iter().enumerate() {
                                    let cell = egui::Rect::from_min_max(egui::pos2(x, rect.top()), egui::pos2(x + wide[c + 1], rect.bottom()));
                                    let figures = c >= 2;
                                    let at = if figures { egui::pos2(cell.right() - pad, cell.center().y) } else { egui::pos2(cell.left() + pad, cell.center().y) };
                                    ui.painter().with_clip_rect(cell.shrink2(egui::vec2(2.0, 0.0)).intersect(ui.clip_rect())).text(at, if figures { egui::Align2::RIGHT_CENTER } else { egui::Align2::LEFT_CENTER }, text, font.clone(), if c == 1 && !picked { v.weak_text_color() } else { ink });
                                    x += wide[c + 1];
                                }
                            }
                            // (the whole of a name too long for its column: said only then, since the note lies over
                            // the row below)
                            let cut_short = resp.hovered() && ui.painter().layout_no_wrap(t.name.clone(), font.clone(), egui::Color32::WHITE).size().x > wide[1] - pad - 2.0;
                            let resp = if cut_short { resp.on_hover_text(&t.name) } else { resp };
                            if resp.clicked() {
                                picked_now = Some(i);
                            }
                        }
                        if rows.is_empty() {
                            ui.add_space(6.0);
                            ui.weak(if self.settings.library.is_empty() { "The library is empty. Press Add to start it." } else { "No tools match: press Reset all to see every tool." });
                        }
                    });
                    if let Some(i) = picked_now {
                        self.lib_selected = i;
                    }
                });

                // ---- file actions along the bottom ---------------------------------
                egui::TopBottomPanel::bottom("library_file_buttons").show_inside(ui, |ui| {
                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        if ui.button("Import...").on_hover_text("Add the tools from a file: one of BiCAM's own libraries (.json), a Mastercam tool library (.tooldb), a Fusion 360 one (.json or .tools), or a table of tools from a spreadsheet (.csv)").clicked() {
                            let ctx = ui.ctx().clone();
                            self.pick(&ctx, || rfd::FileDialog::new().add_filter("Tool lists (.json, .tooldb, .tools, .csv)", &["json", "tooldb", "tools", "csv", "tsv", "txt", "JSON", "TOOLDB", "TOOLS", "CSV"]).add_filter("All files", &["*"]).pick_file().map(Picked::ImportLibrary));
                        }
                        if ui.button("Export...").on_hover_text("Save the whole library to a file, to back it up or share it: as a BiCAM library (.json), or, by ending its name in .csv, as a table to open in a spreadsheet").clicked() {
                            let ctx = ui.ctx().clone();
                            self.pick(&ctx, || rfd::FileDialog::new().add_filter("BiCAM tool library (.json)", &["json"]).add_filter("Table for a spreadsheet (.csv)", &["csv"]).set_file_name("tool-library.json").save_file().map(Picked::ExportLibrary));
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            let n = self.settings.library.len();
                            ui.weak(if shown == n { format!("{} tool{}, kept between sessions", n, if n == 1 { "" } else { "s" }) } else { format!("{shown} of {n} tools shown, kept between sessions") });
                        });
                    });
                });

                // ---- the chosen tool -----------------------------------------------
                egui::CentralPanel::default().show_inside(ui, |ui| {
                    let Some(t) = self.settings.library.get_mut(self.lib_selected) else {
                        ui.centered_and_justified(|ui| {
                            ui.weak("Add a tool to begin.");
                        });
                        return;
                    };
                    ui.horizontal(|ui| {
                        ui.label("Name");
                        ui.add(egui::TextEdit::singleline(&mut t.name).desired_width(f32::INFINITY));
                    });
                    ui.add_space(6.0);
                    // (the measurements in the width they need, and the drawing in what is left beside them)
                    let whole = ui.available_rect_before_wrap();
                    let split = whole.left() + (ui.text_style_height(&egui::TextStyle::Body) * 16.5).min(whole.width() * 0.66);
                    ui.allocate_new_ui(egui::UiBuilder::new().max_rect(egui::Rect::from_min_max(whole.min, egui::pos2(split, whole.max.y))), |ui| {
                        let mm = |ui: &mut egui::Ui, label: &str, v: &mut f64, lo: f64, tip: &str| {
                            ui.label(label);
                            ui.add(egui::DragValue::new(v).range(lo..=1000.0).speed(0.1).max_decimals(3).suffix(" mm")).on_hover_text(tip);
                            ui.end_row();
                        };
                        ui.strong("Cutting end");
                        egui::Grid::new("lib_cut").num_columns(2).spacing([12.0, 6.0]).show(ui, |ui| {
                            ui.label("Type");
                            egui::ComboBox::from_id_salt("lib_kind").selected_text(t.shape.kind.name()).width(130.0).show_ui(ui, |ui| {
                                let mut group = "";
                                for k in ToolKind::ALL.into_iter().chain(ToolKind::LATHE) {
                                    if k.group() != group {
                                        group = k.group();
                                        ui.label(RichText::new(group.to_uppercase()).small().weak());
                                    }
                                    if ui.selectable_value(&mut t.shape.kind, k, k.name()).clicked() {
                                        // the tip angle such a tool usually has
                                        t.shape.point_angle = k.usual_angle();
                                    }
                                }
                            });
                            ui.end_row();
                            mm(ui, "Diameter", &mut t.shape.diameter, 0.05, "Cutting diameter (blade width for a groove tool)");
                            if t.shape.kind.pointed() {
                                ui.label("Tip angle");
                                ui.add(egui::DragValue::new(&mut t.shape.point_angle).range(40.0..=180.0).speed(1.0).suffix("°"))
                                    .on_hover_text("Angle across the tip (a 45 degree chamfer mill is 90)");
                                ui.end_row();
                            }
                            if t.shape.kind.cornered() {
                                mm(ui, if t.shape.kind == ToolKind::TurnTool { "Nose radius" } else { "Corner radius" }, &mut t.shape.corner, 0.0, "The radius on the corner of a bull nose or high-feed mill, the nose of a turning insert, the radius a corner-rounding cutter leaves, or the side of a barrel cutter. Toolpaths that use a bull nose take this as their corner radius");
                            }
                            if t.shape.kind.tapered() {
                                ui.label("Taper");
                                ui.add(egui::DragValue::new(&mut t.shape.taper).range(0.0..=60.0).speed(0.1).max_decimals(2).suffix("° a side")).on_hover_text("How far each side leans from upright. The diameter is then the diameter at the tip");
                                ui.end_row();
                            }
                            if t.shape.kind == ToolKind::TurnTool {
                                ui.label("Insert");
                                egui::ComboBox::from_id_salt("lib_insert").selected_text(t.shape.insert.name()).width(130.0).show_ui(ui, |ui| {
                                    for i in bicam::stock::Insert::ALL {
                                        ui.selectable_value(&mut t.shape.insert, i, i.name());
                                    }
                                });
                                ui.end_row();
                            }
                            mm(ui, "Flute length", &mut t.body.flute_len, 0.5, "Length of the cutting part, from the tip");
                        });
                        if t.shape.kind.undercuts() {
                            ui.weak("This tool cuts under an overhang. A program that uses it is simulated on the solid 3D stock model, which keeps the overhang: coarser than the usual one, with its own Detail setting. Flute length is the height of its head.");
                        }
                        if t.shape.kind == ToolKind::Probe {
                            ui.weak("A probe cuts nothing: the simulation leaves the stock alone where it goes.");
                        }
                        ui.add_space(10.0);
                        ui.strong("Shank and holder");
                        egui::Grid::new("lib_body").num_columns(2).spacing([12.0, 6.0]).show(ui, |ui| {
                            ui.label("Holder");
                            egui::ComboBox::from_id_salt("lib_holder").selected_text(bicam::stock::HOLDERS.iter().find(|h| h.1 == t.body.holder_dia && h.2 == t.body.holder_len).map_or("Choose...", |h| h.0)).width(130.0).show_ui(ui, |ui| {
                                for (name, dia, len) in bicam::stock::HOLDERS {
                                    if ui.selectable_label(dia == t.body.holder_dia && len == t.body.holder_len, name).on_hover_text(format!("{dia} mm at the nose, {len} mm long")).clicked() {
                                        t.body.holder_dia = dia;
                                        t.body.holder_len = len;
                                    }
                                }
                            })
                            .response
                            .on_hover_text("A holder in a common size: choosing one fills in its diameter and length below, which you can then correct to your own");
                            ui.end_row();
                            mm(ui, "Shank diameter", &mut t.body.shank_dia, 0.5, "Diameter of the plain shank above the flutes");
                            mm(ui, "Stick-out", &mut t.body.stickout, 1.0, "From the tip to the face of the holder");
                            mm(ui, "Holder diameter", &mut t.body.holder_dia, 1.0, "Diameter of the holder at its nose");
                            mm(ui, "Holder length", &mut t.body.holder_len, 0.0, "How much of the holder to draw and check against the part");
                            ui.label("Tool life");
                            ui.add(egui::DragValue::new(&mut t.body.life).range(0.0..=100000.0).speed(1.0).max_decimals(0).suffix(" min")).on_hover_text("Minutes of cutting this tool is good for before it is changed. A CAM toolpath given this tool brings it along, and the setup sheet counts it for this tool in place of the job's own figure. 0 when not given");
                            ui.end_row();
                        });
                        // a tool cannot stick out less than its flutes are long
                        t.body.stickout = t.body.stickout.max(t.body.flute_len);
                        t.body.measured = true;
                        ui.add_space(8.0);
                        ui.weak("These measurements are used to draw the tool and to check its shank and holder against the part.");

                    });
                    // ---- a side view, to scale ---------------------------------
                    ui.allocate_new_ui(egui::UiBuilder::new().max_rect(egui::Rect::from_min_max(egui::pos2(split + 8.0, whole.min.y), whole.max)), |ui| {
                        let (resp, painter) = ui.allocate_painter(egui::vec2(ui.available_width(), ui.available_height().max(240.0)), egui::Sense::hover());
                        let rect = resp.rect.shrink(10.0);
                        painter.rect_filled(resp.rect, 6.0, ui.visuals().extreme_bg_color);
                        let total_h = (t.body.stickout.max(t.body.flute_len) + t.body.holder_len).max(1.0);
                        let widest = t.shape.diameter.max(t.body.shank_dia).max(t.body.holder_dia).max(1.0);
                        // the left of the picture is kept clear for the length marks
                        let margin = 92.0f32;
                        // (and a line at the foot for its diameter, under its tip: at the corner it lay over a small tool)
                        let foot = 16.0f32;
                        let scale = ((rect.height() - foot) as f64 - 14.0).max(20.0) / total_h;
                        let scale = scale.min((rect.width() - margin).max(20.0) as f64 / widest);
                        let base = egui::pos2(rect.left() + margin + (rect.width() - margin) / 2.0, rect.bottom() - 4.0 - foot);
                        // (height above the tip, half width) to the screen
                        let at = |h: f64, half: f64| egui::pos2(base.x + (half * scale) as f32, base.y - (h * scale) as f32);
                        let (gold, steel, dark_steel) = (egui::Color32::from_rgb(226, 190, 88), egui::Color32::from_rgb(170, 174, 184), egui::Color32::from_rgb(98, 102, 112));
                        let outline = egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(50, 52, 58));
                        let r = t.shape.diameter / 2.0;
                        let flute = t.body.flute_len;
                        // where the straight part of the cutting end begins, above the tip shape
                        let tip_h = match t.shape.kind.like() {
                            ToolKind::Ball => r.min(flute),
                            k if k.pointed() => (r / (t.shape.point_angle.clamp(40.0, 179.0) / 2.0).to_radians().tan()).min(flute),
                            _ => 0.0,
                        };
                        let mut tip: Vec<egui::Pos2> = Vec::new();
                        if t.shape.kind.like() == ToolKind::Ball {
                            for k in 0..=16 {
                                let a = -std::f64::consts::FRAC_PI_2 + k as f64 / 16.0 * std::f64::consts::PI;
                                tip.push(at(tip_h - tip_h * a.cos(), r * a.sin()));
                            }
                        } else if tip_h > 0.0 {
                            tip = vec![at(tip_h, -r), at(0.0, 0.0), at(tip_h, r)];
                        }
                        if tip.len() >= 3 {
                            painter.add(egui::Shape::convex_polygon(tip, gold, outline));
                        }
                        let block = |h0: f64, h1: f64, half: f64, fill: egui::Color32| {
                            if h1 > h0 {
                                painter.add(egui::Shape::convex_polygon(vec![at(h0, -half), at(h0, half), at(h1, half), at(h1, -half)], fill, outline));
                            }
                        };
                        block(tip_h, flute, r, gold);
                        block(flute, t.body.stickout, t.body.shank_dia / 2.0, steel);
                        block(t.body.stickout.max(flute), t.body.stickout.max(flute) + t.body.holder_len, t.body.holder_dia / 2.0, dark_steel);
                        // the two lengths that matter most, marked at the side
                        let mark = |h: f64, text: String| {
                            let y = at(h, 0.0).y;
                            painter.line_segment([egui::pos2(rect.left() + margin - 14.0, y), egui::pos2(rect.left() + margin - 2.0, y)], egui::Stroke::new(1.0_f32, pal.gutter_text));
                            painter.text(egui::pos2(rect.left() + margin - 18.0, y), egui::Align2::RIGHT_CENTER, text, egui::FontId::proportional(11.0), pal.gutter_text);
                        };
                        mark(flute, format!("flute {:.1}", flute));
                        if t.body.stickout > flute + 1e-6 {
                            mark(t.body.stickout, format!("stick-out {:.1}", t.body.stickout));
                        }
                        painter.text(
                            egui::pos2(base.x, rect.bottom()),
                            egui::Align2::CENTER_BOTTOM,
                            format!("Ø {} mm", t.shape.diameter),
                            egui::FontId::proportional(11.0),
                            pal.gutter_text,
                        );
                    });
                });
            });
        if let Some(m) = message {
            self.status = Some((m, 0.0));
        }
        self.library_open = open;
    }

    /// The quick start guide: chapters down the left, the chosen one on the right.
    fn guide_window(&mut self, ctx: &egui::Context) {
        if !self.guide_open {
            return;
        }
        use crate::guide::GUIDE;
        let mut open = true;
        egui::Window::new("BiCAM quick start")
            .open(&mut open)
            .collapsible(true)
            .resizable(true)
            .default_width(780.0)
            .default_height(500.0)
            .min_width(560.0)
            .show(ctx, |ui| { scale_to(ui, [780.0, 500.0]);
                let weak = ui.visuals().weak_text_color();
                let query = self.guide_search.trim().to_lowercase();
                // a chapter matches if its title or anything in it mentions the search
                let matches = |c: &crate::guide::Chapter| {
                    query.is_empty()
                        || c.title.to_lowercase().contains(&query)
                        || c.intro.to_lowercase().contains(&query)
                        || c.steps.iter().any(|(a, b)| a.to_lowercase().contains(&query) || b.to_lowercase().contains(&query))
                };
                egui::SidePanel::left("guide_chapters").resizable(false).exact_width(220.0).show_inside(ui, |ui| {
                    ui.add(egui::TextEdit::singleline(&mut self.guide_search).hint_text("Search the guide").desired_width(f32::INFINITY));
                    ui.add_space(4.0);
                    egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                        let mut any = false;
                        for (i, c) in GUIDE.iter().enumerate() {
                            if !matches(c) {
                                continue;
                            }
                            any = true;
                            let row = ui
                                .with_layout(egui::Layout::top_down_justified(egui::Align::LEFT), |ui| ui.selectable_label(i == self.guide_chapter, format!("{}  {}", i + 1, c.title)))
                                .inner;
                            if row.clicked() {
                                self.guide_chapter = i;
                            }
                        }
                        if !any {
                            ui.label(RichText::new("Nothing in the guide mentions that.").color(weak));
                        }
                    });
                });
                // with a search on, show the first chapter that matches if the chosen one does not
                let mut at = self.guide_chapter.min(GUIDE.len() - 1);
                if !matches(&GUIDE[at]) {
                    if let Some(first) = GUIDE.iter().position(matches) {
                        at = first;
                    }
                }
                egui::TopBottomPanel::bottom("guide_nav").show_inside(ui, |ui| {
                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        if ui.add_enabled(at > 0, egui::Button::new("Previous")).clicked() {
                            self.guide_chapter = at - 1;
                            self.guide_search.clear();
                        }
                        if ui.add_enabled(at + 1 < GUIDE.len(), egui::Button::new("Next")).clicked() {
                            self.guide_chapter = at + 1;
                            self.guide_search.clear();
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            ui.label(RichText::new("Press F1 at any time to open this guide").size(11.5).color(weak));
                        });
                    });
                });
                egui::CentralPanel::default().show_inside(ui, |ui| {
                    let c = &GUIDE[at];
                    egui::ScrollArea::vertical().id_salt(("guide_body", at)).auto_shrink([false, false]).show(ui, |ui| {
                        ui.label(RichText::new(c.title).size(20.0).strong());
                        ui.add_space(2.0);
                        ui.add(egui::Label::new(RichText::new(c.intro).color(weak)).wrap());
                        ui.add_space(8.0);
                        for (what, how) in c.steps {
                            let hit = !query.is_empty() && (what.to_lowercase().contains(&query) || how.to_lowercase().contains(&query));
                            // what you want to do, then how; a search lights up the steps that mention it
                            let title = RichText::new(*what).strong();
                            ui.label(if hit { title.color(ui.visuals().selection.stroke.color).background_color(ui.visuals().selection.bg_fill.gamma_multiply(0.5)) } else { title });
                            ui.add(egui::Label::new(*how).wrap());
                            ui.add_space(8.0);
                        }
                    });
                });
            });
        self.guide_open = open;
    }

    fn sending(&self) -> bool {
        self.send.link.as_ref().map_or(false, |l| l.with_status(|s| s.busy()))
    }

    fn send_window(&mut self, ctx: &egui::Context) {
        if !self.send.open {
            return;
        }
        let pal = Palette::new(self.settings.dark);
        let mut open = true;
        let status = self.send.link.as_ref().map(|l| l.status());
        // a dropped link (cable pulled, port closed) ends the session
        if matches!(&status, Some(s) if !s.connected) {
            self.send.link = None;
        }
        if let Some(text) = self.send.link.as_ref().and_then(|l| l.take_received()) {
            let lines = text.lines().count();
            self.new_doc(text);
            let doc = self.doc();
            // it has never been saved, so closing it should ask
            doc.saved_hash = 0;
            doc.dirty = true;
            self.status = Some((format!("Received {} lines from the machine into a new tab", lines), 0.0));
        }
        let connected = self.send.link.is_some();
        let busy = status.as_ref().map_or(false, |s| s.busy());
        let doc_name = self.docs[self.active].name();
        let errors = self.docs[self.active].analysis.count(Severity::Error);

        let raw = self.settings.port.protocol == Protocol::Raw;
        let state = status.as_ref().map(|s| s.state).unwrap_or(State::Idle);
        let port_label = |path: &str| -> String {
            if path.is_empty() {
                "choose a port".to_string()
            } else if path == sender::SIM_PORT {
                "Simulator (no machine needed)".to_string()
            } else {
                path.to_string()
            }
        };
        let section = |ui: &mut egui::Ui, title: &str| {
            ui.add_space(6.0);
            ui.label(RichText::new(title).strong());
            ui.add_space(2.0);
        };

        egui::Window::new("Machine connection")
            .open(&mut open)
            .collapsible(true)
            .resizable(true)
            .default_width(540.0)
            .default_height(560.0)
            .min_width(460.0)
            .show(ctx, |ui| { scale_to(ui, [540.0, 560.0]);
                // ---- where things stand, in one line --------------------------------
                ui.horizontal(|ui| {
                    let (dot, text) = if connected {
                        (pal.comment, format!("Connected to {}", port_label(&self.settings.port.path)))
                    } else {
                        (pal.gutter_text, "Not connected".to_string())
                    };
                    let (r, _) = ui.allocate_exact_size(egui::vec2(12.0, 12.0), egui::Sense::hover());
                    ui.painter().circle_filled(r.center(), 5.0, dot);
                    ui.label(RichText::new(text).strong());
                    if connected {
                        ui.weak(format!("{}, {} baud", self.settings.port.protocol.name(), self.settings.port.baud));
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if connected {
                            if ui
                                .add_enabled(!busy, egui::Button::new("Disconnect"))
                                .on_disabled_hover_text("Stop the transfer first")
                                .clicked()
                            {
                                self.send.link = None;
                            }
                        } else if ui.button("Connect").clicked() {
                            if self.walking {
                                self.walk_asked.push("a connection to a machine".into());
                            } else {
                                let repaint = ctx.clone();
                                match Sender::open(&self.settings.port, Box::new(move || repaint.request_repaint())) {
                                    Ok(l) => {
                                        self.send.link = Some(l);
                                        self.send.error = None;
                                    }
                                    Err(e) => self.send.error = Some(e),
                                }
                            }
                        }
                    });
                });
                if let Some(e) = &self.send.error {
                    ui.colored_label(pal.error, e);
                }
                ui.separator();

                // ---- connection settings: only while there is something to set ---------
                if !connected {
                    section(ui, "Connection");
                    egui::Grid::new("port_grid").num_columns(2).spacing([14.0, 7.0]).show(ui, |ui| {
                        ui.label("Port");
                        ui.horizontal(|ui| {
                            egui::ComboBox::from_id_salt("port")
                                .width(230.0)
                                .selected_text(port_label(&self.settings.port.path))
                                .show_ui(ui, |ui| {
                                    for p in &self.send.ports {
                                        ui.selectable_value(&mut self.settings.port.path, p.clone(), p);
                                    }
                                    ui.selectable_value(&mut self.settings.port.path, sender::SIM_PORT.to_string(), "Simulator (no machine needed)");
                                });
                            if ui.button("Refresh").on_hover_text("Look again for connected ports").clicked() {
                                self.send.ports = sender::list_ports();
                            }
                        });
                        ui.end_row();
                        ui.label("Protocol");
                        let before = self.settings.port.protocol;
                        let mut proto = before;
                        egui::ComboBox::from_id_salt("proto").width(230.0).selected_text(proto.name()).show_ui(ui, |ui| {
                            for p in Protocol::ALL {
                                ui.selectable_value(&mut proto, p, p.name());
                            }
                        });
                        if proto != before {
                            // switching protocol loads its usual serial settings
                            self.settings.port.preset(proto);
                        }
                        ui.end_row();
                        ui.label("Baud rate");
                        egui::ComboBox::from_id_salt("baud").width(100.0).selected_text(self.settings.port.baud.to_string()).show_ui(ui, |ui| {
                            for b in [1200u32, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 250000] {
                                ui.selectable_value(&mut self.settings.port.baud, b, b.to_string());
                            }
                        });
                        ui.end_row();
                    });
                    ui.collapsing("More serial settings", |ui| {
                        let c = &mut self.settings.port;
                        egui::Grid::new("serial_grid").num_columns(2).spacing([14.0, 6.0]).show(ui, |ui| {
                            ui.label("Port path");
                            ui.add(egui::TextEdit::singleline(&mut c.path).desired_width(230.0).hint_text("/dev/ttyUSB0"))
                                .on_hover_text("Type a port here if it is not in the list");
                            ui.end_row();
                            ui.label("Data bits");
                            ui.horizontal(|ui| {
                                ui.selectable_value(&mut c.data_bits, 7, "7");
                                ui.selectable_value(&mut c.data_bits, 8, "8");
                            });
                            ui.end_row();
                            ui.label("Parity");
                            ui.horizontal(|ui| {
                                ui.selectable_value(&mut c.parity, Parity::None, "None");
                                ui.selectable_value(&mut c.parity, Parity::Even, "Even");
                                ui.selectable_value(&mut c.parity, Parity::Odd, "Odd");
                            });
                            ui.end_row();
                            ui.label("Stop bits");
                            ui.horizontal(|ui| {
                                ui.selectable_value(&mut c.stop_bits, 1, "1");
                                ui.selectable_value(&mut c.stop_bits, 2, "2");
                            });
                            ui.end_row();
                            ui.label("Flow control");
                            ui.horizontal(|ui| {
                                ui.selectable_value(&mut c.flow, Flow::None, "None");
                                ui.selectable_value(&mut c.flow, Flow::Software, "XON/XOFF");
                                ui.selectable_value(&mut c.flow, Flow::Hardware, "RTS/CTS");
                            });
                            ui.end_row();
                        });
                    });
                    ui.separator();
                }

                // ---- the program ---------------------------------------------------------
                section(ui, "Program");
                ui.horizontal(|ui| {
                    ui.label(RichText::new(&doc_name).monospace());
                    let lines = self.docs[self.active].analysis.lines.len();
                    ui.weak(format!("{} lines", lines));
                    if errors > 0 {
                        ui.colored_label(pal.error, format!("{} error{}", errors, if errors == 1 { "" } else { "s" }));
                        ui.checkbox(&mut self.send.allow_errors, "Send anyway")
                            .on_hover_text("The check found errors in this program. Tick to send it regardless");
                    } else {
                        ui.colored_label(pal.comment, "checked, no errors");
                    }
                });
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    let can_start = connected && !busy && (errors == 0 || self.send.allow_errors);
                    let big = |text: RichText| egui::Button::new(text.size(15.0)).min_size(egui::vec2(96.0, 30.0));
                    if ui
                        .add_enabled(can_start, big(RichText::new("Send")))
                        .on_hover_text("Send this program to the machine. You will be asked to confirm")
                        .on_disabled_hover_text(if !connected { "Connect first" } else if busy { "A transfer is already running" } else { "Fix the errors first, or tick \"Send anyway\"" })
                        .clicked()
                    {
                        self.send.confirm = true;
                    }
                    if state == State::Paused {
                        if ui.add(big(RichText::new("Resume"))).clicked() {
                            if let Some(l) = &self.send.link {
                                l.resume();
                            }
                        }
                    } else if ui.add_enabled(state == State::Sending, big(RichText::new("Pause"))).clicked() {
                        if let Some(l) = &self.send.link {
                            l.pause();
                        }
                    }
                    if ui
                        .add_enabled(busy && state != State::Receiving, big(RichText::new("Stop").color(pal.error)))
                        .on_hover_text("Stop sending. On Grbl this also holds and resets the machine")
                        .clicked()
                    {
                        if let Some(l) = &self.send.link {
                            l.stop();
                        }
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        // reading a program back only exists for controls that store them
                        if state == State::Receiving {
                            if ui.add(big(RichText::new("Finish"))).on_hover_text("Stop listening and keep what has arrived").clicked() {
                                if let Some(l) = &self.send.link {
                                    l.stop();
                                }
                            }
                        } else if raw
                            && ui
                                .add_enabled(connected && !busy, big(RichText::new("Receive")))
                                .on_hover_text("Listen, then start the output (PUNCH / SEND) on the control. The program opens in a new tab")
                                .on_disabled_hover_text(if !connected { "Connect first" } else { "A transfer is already running" })
                                .clicked()
                        {
                            if let Some(l) = &self.send.link {
                                l.receive();
                            }
                        }
                    });
                });
                ui.add_space(4.0);
                let (frac, label) = match &status {
                    None => (0.0, "Connect to a machine to send".to_string()),
                    Some(s) => {
                        let frac = if s.total > 0 { s.acked as f32 / s.total as f32 } else { 0.0 };
                        let label = match s.state {
                            State::Idle => "Ready".to_string(),
                            State::Sending => format!("Sending  {} / {}  ({})", s.acked, s.total, format_duration(s.elapsed)),
                            State::Receiving if s.received_bytes == 0 => "Waiting for the machine to send...".to_string(),
                            State::Receiving => format!("Receiving: {} bytes", s.received_bytes),
                            State::Paused => format!("Paused at {} / {}", s.acked, s.total),
                            State::Done if s.total == 0 => "Done".to_string(),
                            State::Done => format!("Done: {} lines in {}", s.total, format_duration(s.elapsed)),
                            State::Stopped => format!("Stopped at {} / {}", s.acked, s.total),
                            State::Failed => "Failed".to_string(),
                        };
                        (frac, label)
                    }
                };
                ui.add(egui::ProgressBar::new(frac).text(label));
                if let Some(e) = status.as_ref().and_then(|s| s.error.as_ref()) {
                    ui.colored_label(pal.error, e);
                }
                if raw {
                    ui.weak("RS-232 transfer: put the control in its receive mode before sending. The file goes exactly as written.");
                }
                ui.separator();

                // ---- console: what was said, and a line to say more ----------------------
                section(ui, "Console");
                egui::TopBottomPanel::bottom("console_input").frame(egui::Frame::none()).show_inside(ui, |ui| {
                    ui.add_space(4.0);
                    // (the button first, at the right, and the line to type on takes what room is left. Giving the
                    // line "the width less 64" left the row a little wider than the window whenever the button
                    // was wider than that, and the window grew by the difference every frame, across the screen)
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let can_type = connected && state != State::Sending;
                        let send = ui.add_enabled(can_type, egui::Button::new("Send line"));
                        let r = ui.add_enabled(
                            can_type,
                            egui::TextEdit::singleline(&mut self.send.manual)
                                .desired_width(ui.available_width())
                                .hint_text(if connected { "Type a command, for example $$ or M114" } else { "Connect to type commands" })
                                .font(egui::TextStyle::Monospace),
                        );
                        let enter = r.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter));
                        if (send.clicked() || enter) && !self.send.manual.trim().is_empty() {
                            if let Some(l) = &self.send.link {
                                l.command(std::mem::take(&mut self.send.manual));
                            }
                            r.request_focus();
                        }
                    });
                });
                egui::Frame::none().fill(ui.visuals().extreme_bg_color).rounding(4.0).inner_margin(egui::Margin::same(6.0)).show(ui, |ui| {
                    egui::ScrollArea::vertical().auto_shrink([false, false]).stick_to_bottom(true).show(ui, |ui| {
                        match &status {
                            None => {
                                ui.weak("Messages to and from the machine appear here.");
                            }
                            Some(s) => {
                                // the tail is enough; long jobs log thousands of lines
                                let skip = s.log.len().saturating_sub(400);
                                for (kind, line) in s.log.iter().skip(skip) {
                                    let (prefix, color) = match kind {
                                        LogKind::Sent => ("> ", ui.visuals().weak_text_color()),
                                        LogKind::Received => ("< ", ui.visuals().text_color()),
                                        LogKind::Info => ("  ", pal.info),
                                        LogKind::Error => ("! ", pal.error),
                                    };
                                    ui.label(RichText::new(format!("{}{}", prefix, line)).monospace().color(color));
                                }
                            }
                        }
                    });
                });
            });
        if !open {
            // closing the window keeps a running job going; reopen it from the Machine menu
            self.send.open = false;
        }

        // ---- confirmation before anything moves ----------------------------------
        if self.send.confirm {
            let protocol = self.settings.port.protocol;
            let blocks = sender::prepare(&self.docs[self.active].text, protocol);
            egui::Window::new("Start sending?")
                .collapsible(false)
                .resizable(scalable_known(ctx.clone(), "start_sending_")).id(scalable_id(ctx.clone(), "start_sending_")).default_size(scalable_size(ctx.clone(), "start_sending_"))
                .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| { scalable(ui, "start_sending_", |ui| {
                    ui.label(format!("Send {} ({} lines) to {}?", doc_name, blocks.len(), self.settings.port.path));
                    if protocol == Protocol::Raw {
                        ui.label("Put the control in its receive / read mode first.");
                    } else {
                        ui.label(RichText::new("The machine will start moving as soon as the first lines arrive.").strong());
                        ui.label("Check the work is clamped, the tool is clear and the zero is set.");
                    }
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        if ui.button("Start").clicked() {
                            if let Some(l) = &self.send.link {
                                l.start(blocks);
                                self.send.doc_id = Some(self.docs[self.active].id);
                                self.send.last_line = None;
                            }
                            self.send.confirm = false;
                        }
                        if ui.button("Cancel").clicked() || ui.input(|i| i.key_pressed(Key::Escape)) {
                            self.send.confirm = false;
                        }
                    });
                }); });
        }
    }

    fn finish_prompt(&mut self, prompt: &Prompt, ctx: &egui::Context) {
        match prompt {
            Prompt::CloseTab(i) => self.close_doc(*i),
            Prompt::Quit => {
                self.allow_close = true;
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
    }
}

/// Tool operations that change the toolpath extents enough to deserve a re-fit.
/// A program's units in a few words, for the status bar and the Tools menu.
fn units_label(units: &bicam::gcode::units::Units) -> String {
    match (units.stated, &units.guess) {
        (Some(_), _) => format!("Units: {}", units.short().to_lowercase()),
        (None, Some(g)) => format!("Units not stated: looks like {}", if g.metric { "millimetres" } else { "inches" }),
        (None, None) => "Units not stated".to_string(),
    }
}

/// What can be done about a program's units: its conversion to the other units, and for a program that says
/// neither G20 nor G21, the code written at its top. True if one was clicked.
fn units_items(ui: &mut egui::Ui, units: &bicam::gcode::units::Units, actions: &mut Vec<Action>) -> bool {
    let mut clicked = false;
    let convert = "Rewrite the program in the other units: its lengths, feeds, surface speeds and the units code. Block numbers, counts, angles, times and spindle speeds are left as they are. Edit > Undo tool operation puts it back";
    // (a program that says nothing, and whose numbers do not tell, can be taken either way)
    for to_metric in [true, false] {
        if units.metric() != Some(to_metric) && ui.button(if to_metric { "Convert to millimetres" } else { "Convert to inches" }).on_hover_text(convert).clicked() {
            actions.push(Action::Tool(Tool::Units(to_metric)));
            clicked = true;
        }
    }
    if units.stated.is_none() {
        // what it looks like is offered first
        let first = units.metric().unwrap_or(true);
        for metric in [first, !first] {
            let name = if metric { "Write G21 at the top (it is in millimetres)" } else { "Write G20 at the top (it is in inches)" };
            if ui.button(name).on_hover_text("Say in the program which units it is in, on a line of its own before its first working line. Nothing else is changed").clicked() {
                actions.push(Action::Tool(Tool::StateUnits(metric)));
                clicked = true;
            }
        }
    }
    clicked
}

fn tool_kind_refits(what: &str) -> bool {
    matches!(what, "Transformed coordinates" | "Converted units")
}

impl eframe::App for App {
    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        // (a run that only takes the window's picture leaves the settings as they were)
        if self.shot.is_some() {
            return;
        }
        eframe::set_value(storage, eframe::APP_KEY, &self.settings);
    }

    fn persist_egui_memory(&self) -> bool {
        self.shot.is_none()
    }

    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.frame(ctx);
        self.take_shot(ctx);
    }

    /// The window is closing as it should: what was asked about unsaved work has been answered, so nothing
    /// is kept of it.
    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        self.end_keeping();
    }
}

/// What the walk-through looks at and does besides clicking (see `walk`), and what its tests do.
impl App {
    /// Look for a newer version of BiCAM, in the background.
    fn update_look(&mut self, ctx: &egui::Context) {
        if self.update.busy != 0 {
            return;
        }
        if self.walking {
            // (a walk-through asks nothing of the internet)
            self.update.found = Some(Err("not asked, in a walk-through, which stays off the internet".to_string()));
            return;
        }
        let (tx, rx) = std::sync::mpsc::channel();
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let found = bicam::update::check(&bicam::update::Source::github(), bicam::update::VERSION);
            let _ = tx.send(UpdateMsg::Found(found));
            ctx.request_repaint();
        });
        self.update.rx = Some(rx);
        self.update.busy = 1;
    }

    /// Fetch a newer version and put it in place of this copy, in the background.
    fn update_fetch(&mut self, ctx: &egui::Context, release: bicam::update::Release) {
        use std::sync::atomic::Ordering::Relaxed;
        if self.update.busy != 0 || self.walking {
            return;
        }
        let (tx, rx) = std::sync::mpsc::channel();
        let progress = self.update.progress.clone();
        progress.0.store(0, Relaxed);
        progress.1.store(0, Relaxed);
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let told = |got: u64, of: u64| {
                progress.0.store(got, Relaxed);
                progress.1.store(of, Relaxed);
                ctx.request_repaint();
            };
            let done = bicam::update::install(&bicam::update::Source::github(), &release, &bicam::update::running(), &told);
            let _ = tx.send(UpdateMsg::Installed(done));
            ctx.request_repaint();
        });
        self.update.rx = Some(rx);
        self.update.busy = 2;
        self.update.installed = None;
    }

    /// Each frame: the start of the run seen to, once, and whatever the background has sent taken in.
    fn update_tick(&mut self, ctx: &egui::Context) {
        use bicam::update::{Found, Mode, VERSION};
        if !self.update.started {
            self.update.started = true;
            // (not in a walk-through, and not for a picture: neither is a run of the program by its user)
            if !self.walking && self.shot.is_none() {
                // the first run of a newer version says so, once
                let ran = std::mem::replace(&mut self.settings.ran_version, VERSION.to_string());
                if bicam::update::newer(VERSION, &ran) {
                    self.update.updated_from = Some(ran);
                }
                // a look by itself, once a day at most
                let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
                if self.settings.updates != Mode::Off && now.saturating_sub(self.settings.update_checked) > 20 * 3600 {
                    self.settings.update_checked = now;
                    self.update_look(ctx);
                }
            }
        }
        match self.update.rx.as_ref().and_then(|rx| rx.try_recv().ok()) {
            Some(UpdateMsg::Found(found)) => {
                self.update.busy = 0;
                self.update.rx = None;
                let newer = match &found {
                    Ok(Found::Newer(release)) => Some(release.clone()),
                    _ => None,
                };
                self.update.found = Some(found);
                // put in place by itself, where that is asked for and this copy can be replaced
                if let Some(release) = newer.filter(|_| self.settings.updates == Mode::Install && bicam::update::running().file().is_some()) {
                    self.update_fetch(ctx, release);
                }
            }
            Some(UpdateMsg::Installed(done)) => {
                self.update.busy = 0;
                self.update.rx = None;
                self.update.installed = Some(done);
            }
            None => {}
        }
    }

    /// What the status bar says of a newer version, where there is one.
    fn update_says(&self) -> Option<String> {
        if let Some(Ok(done)) = &self.update.installed {
            return Some(format!("BiCAM {} is ready: it starts next time", done.version));
        }
        match &self.update.found {
            Some(Ok(bicam::update::Found::Newer(_))) if self.update.busy == 2 => Some("Fetching the new BiCAM...".to_string()),
            Some(Ok(bicam::update::Found::Newer(release))) => Some(format!("BiCAM {} is out", release.number())),
            _ => None,
        }
    }

    /// The Check for updates window, and the word that is said once on the first run of a newer version.
    fn update_window(&mut self, ctx: &egui::Context) {
        use bicam::update::{Found, Mode, VERSION};
        let pal = Palette::new(self.settings.dark);
        let theme = crate::theme::Theme::new(self.settings.dark);
        if let Some(from) = self.update.updated_from.clone() {
            let (mut open, mut ok) = (true, false);
            egui::Window::new("BiCAM was updated").open(&mut open).collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0]).show(ctx, |ui| {
                ui.set_width(400.0);
                ui.label(format!("This is BiCAM {VERSION}. The last time it ran, it was {from}."));
                ui.add(egui::Label::new("The programs it posts may not be the same as that version's: read the first one through before it is run.").wrap());
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    if ui.button("What changed").clicked() {
                        ctx.open_url(egui::OpenUrl::new_tab(format!("{}/tag/v{VERSION}", bicam::update::Source::github().page)));
                    }
                    if ui.button("OK").clicked() {
                        ok = true;
                    }
                });
            });
            if ok || !open {
                self.update.updated_from = None;
            }
        }
        if !self.update.open {
            return;
        }
        let mut open = true;
        let mut look = false;
        let mut fetch: Option<bicam::update::Release> = None;
        let running = bicam::update::running();
        egui::Window::new("Check for updates").open(&mut open).collapsible(false).resizable(false).pivot(egui::Align2::CENTER_CENTER).default_pos(ctx.screen_rect().center()).show(ctx, |ui| {
            ui.set_width(430.0);
            ui.label(format!("This is BiCAM {VERSION}."));
            ui.add_space(4.0);
            match (self.update.busy, &self.update.found) {
                (1, _) => {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label("Asking GitHub for the newest version...");
                    });
                }
                (_, None) => {
                    ui.weak("Not looked for yet.");
                }
                (_, Some(Err(why))) => {
                    ui.add(egui::Label::new(RichText::new(format!("Could not look: {why}.")).color(pal.warning)).wrap());
                }
                (_, Some(Ok(Found::Nothing))) => {
                    ui.label("No version has been published yet.");
                }
                (_, Some(Ok(Found::Latest(_)))) => {
                    ui.label(RichText::new("This is the newest version.").color(theme.ok));
                }
                (_, Some(Ok(Found::Newer(release)))) => {
                    ui.label(RichText::new(format!("BiCAM {} is out{}.", release.number(), if release.when.is_empty() { String::new() } else { format!(", published {}", release.when) })).strong());
                    if !release.notes.trim().is_empty() {
                        egui::ScrollArea::vertical().max_height(160.0).show(ui, |ui| {
                            ui.add(egui::Label::new(RichText::new(release.notes.trim()).small()).wrap());
                        });
                    }
                    ui.add_space(4.0);
                    // ---- what has been done about it ----
                    match (self.update.busy, &self.update.installed) {
                        (2, _) => {
                            use std::sync::atomic::Ordering::Relaxed;
                            let (got, of) = (self.update.progress.0.load(Relaxed), self.update.progress.1.load(Relaxed));
                            let part = if of > 0 { got as f32 / of as f32 } else { 0.0 };
                            ui.add(egui::ProgressBar::new(part).text(format!("Fetching it: {:.1} of {:.1} MB", got as f64 / 1e6, of as f64 / 1e6)));
                        }
                        (_, Some(Ok(done))) => {
                            ui.add(egui::Label::new(RichText::new("It has been fetched and put in place of this one. It starts the next time BiCAM is opened.").color(theme.ok)).wrap());
                            ui.add(egui::Label::new(RichText::new(format!("The version before is kept as {}", done.previous.display())).weak().small()).wrap());
                        }
                        (_, Some(Err(why))) => {
                            ui.add(egui::Label::new(RichText::new(format!("It could not be put in place: {why}.")).color(pal.error)).wrap());
                        }
                        (_, None) => {}
                    }
                    ui.horizontal(|ui| {
                        let can = running.file().is_some() && self.update.busy == 0 && !matches!(self.update.installed, Some(Ok(_)));
                        if can && ui.button("Install it now").on_hover_text("Fetch it, check it against what GitHub says it published, and put it in place of this copy. This copy goes on running: the new one starts the next time BiCAM is opened").clicked() {
                            fetch = Some(release.clone());
                        }
                        if ui.button("Open the download page").clicked() {
                            ctx.open_url(egui::OpenUrl::new_tab(release.page.clone()));
                        }
                    });
                    if let Some(why) = running.why_not() {
                        ui.add(egui::Label::new(RichText::new(why).weak().small()).wrap());
                    }
                }
            }
            ui.separator();
            ui.label("When BiCAM starts:");
            ui.radio_value(&mut self.settings.updates, Mode::Install, "Look for a newer version and install it").on_hover_text("The new version is fetched in the background, checked, and put in place of this copy. It starts the next time BiCAM is opened, and says then that it was updated. The version before is kept beside it");
            ui.radio_value(&mut self.settings.updates, Mode::Tell, "Look, and only tell me").on_hover_text("The status bar says when a newer version is out. Nothing is fetched until you ask");
            ui.radio_value(&mut self.settings.updates, Mode::Off, "Do not look").on_hover_text("BiCAM asks nothing of the internet by itself. Help > Check for updates still looks when you ask");
            ui.add(egui::Label::new(RichText::new("It looks once a day at most. GitHub is asked for the newest release and nothing else: nothing about you, this computer or your work is sent.").weak().small()).wrap());
            ui.add_space(4.0);
            if ui.add_enabled(self.update.busy == 0, egui::Button::new("Look again")).clicked() {
                look = true;
            }
        });
        if !open {
            self.update.open = false;
        }
        if look {
            self.update_look(ctx);
        }
        if let Some(release) = fetch {
            self.update_fetch(ctx, release);
        }
    }
}

#[allow(dead_code)]
impl App {
    /// What a look for a newer version found, as a test gives it: the Check for updates window is opened on it.
    pub(crate) fn walk_update(&mut self, found: Result<bicam::update::Found, String>, installed: Option<Result<bicam::update::Installed, String>>, updated_from: Option<&str>) {
        self.update.found = Some(found);
        self.update.installed = installed;
        self.update.updated_from = updated_from.map(|v| v.to_string());
        self.update.open = true;
    }

    /// The CAM job of the program in front, if it has one.
    pub(crate) fn walk_job(&self) -> Option<&bicam::cam::Job> {
        self.docs.get(self.active).and_then(|d| d.cam.as_ref()).map(|c| &c.job)
    }

    /// What the editor's status bar says of the units of the program in front.
    pub(crate) fn walk_units(&self) -> String {
        self.docs.get(self.active).and_then(|d| d.units.as_ref()).map_or(String::new(), |u| u.1.says())
    }

    /// What is selected in the editor of the program in front: from which character to which.
    pub(crate) fn walk_selection(&self) -> (usize, usize) {
        self.docs.get(self.active).map_or((0, 0), |d| d.editor.selection)
    }

    /// The text of the program in front.
    pub(crate) fn walk_text(&self) -> &str {
        self.docs.get(self.active).map_or("", |d| d.text.as_str())
    }

    /// How many programs are open.
    pub(crate) fn walk_docs(&self) -> usize {
        self.docs.len()
    }

    /// Which program is in front, and a way to bring one back in front. `false` if it is no longer open.
    pub(crate) fn walk_doc(&self) -> Option<u64> {
        self.docs.get(self.active).map(|d| d.id as u64)
    }

    pub(crate) fn walk_show(&mut self, id: u64) -> bool {
        match self.docs.iter().position(|d| d.id as u64 == id) {
            Some(k) => {
                self.active = k;
                true
            }
            None => false,
        }
    }

    /// Whether the Undo button can be pressed.
    pub(crate) fn walk_can_undo(&self) -> bool {
        self.docs.get(self.active).and_then(|d| d.cam.as_ref()).is_some_and(|c| c.history.can_undo())
    }

    /// Back one change to the job, or forward again: what the Undo and Redo buttons do.
    pub(crate) fn walk_undo(&mut self, forward: bool) -> bool {
        self.docs.get_mut(self.active).and_then(|d| d.cam.as_mut()).is_some_and(|c| c.undo(forward))
    }

    /// What was asked for outside the program since this was last asked: a file dialog, a save, a connection.
    pub(crate) fn walk_asked(&mut self) -> Vec<String> {
        std::mem::take(&mut self.walk_asked)
    }

    /// Open a file, as dropping it on the window does.
    pub(crate) fn walk_open(&mut self, path: &Path) {
        self.open_path(path);
    }

    /// The layout in use, and a way to go back to the one being walked through.
    pub(crate) fn walk_layout(&self) -> Layout {
        self.settings.layout
    }

    pub(crate) fn walk_set_layout(&mut self, layout: Layout) {
        self.settings.layout = layout;
    }

    /// Keep unsaved work under this folder, as the program does under its own when it is run: and say how
    /// much was found there, left behind.
    pub(crate) fn walk_keep_in(&mut self, root: &Path) -> usize {
        self.keep_in(root, false);
        self.recovered.len()
    }

    /// What the Compare window has found: how many lines are the same, changed, removed and added.
    pub(crate) fn walk_compared(&self) -> Option<(usize, usize, usize, usize)> {
        self.compare.done.as_ref().filter(|_| self.compare.open).map(|d| (d.1.same, d.1.changed, d.1.removed, d.1.added))
    }

    /// Read a fixture from a model file, as choosing it in the file dialog does.
    pub(crate) fn walk_fixture_file(&mut self, path: &Path) {
        self.add_fixture_file(path);
    }

    /// The faces of the viewer's cube and where each is on the screen, and how the view is turned and tilted.
    pub(crate) fn walk_looking(&self) -> (Vec<(&'static str, egui::Pos2)>, f64, f64) {
        self.docs[self.active].preview.looking()
    }

    /// Where the simulated tool is on screen, as the viewer last drew it: nowhere when no run is under way.
    pub(crate) fn walk_tool_on_screen(&self) -> Option<egui::Pos2> {
        self.docs[self.active].preview.tool_on_screen()
    }

    /// The program in front, worked out from its moves and not from the viewer: how long it runs, when each of
    /// its waits (a dwell) begins and how long it lasts, and when its longest move begins and how long that takes.
    pub(crate) fn walk_timeline(&self) -> (f64, Vec<(f64, f64)>, (f64, f64)) {
        let Some(doc) = self.docs.get(self.active) else { return Default::default() };
        let a = &doc.analysis;
        let (mut t, mut waits, mut longest) = (0.0, Vec::new(), (0.0, 0.0));
        for (k, s) in a.segments.iter().enumerate() {
            for w in a.stats.waits.iter().filter(|w| w.0 == k) {
                waits.push((t, w.1));
                t += w.1;
            }
            if s.time > longest.1 {
                longest = (t, s.time);
            }
            t += s.time;
        }
        // (and those after the last move)
        for w in a.stats.waits.iter().filter(|w| w.0 >= a.segments.len()) {
            waits.push((t, w.1));
            t += w.1;
        }
        (a.stats.time, waits, longest)
    }

    /// The simulation of the program in front moved to this many seconds in.
    pub(crate) fn walk_sim_to(&mut self, seconds: f64) {
        if let Some(doc) = self.docs.get_mut(self.active) {
            doc.preview.sim_t = seconds;
        }
    }

    /// Save the job to a file as its window would, once that has given the name.
    pub(crate) fn walk_save_job_to(&mut self, path: &Path) -> bool {
        self.put_job(self.active, path.to_path_buf())
    }

    /// What the tab in front is called, star and all; and what closing it would lose.
    pub(crate) fn walk_tab(&self) -> (String, Vec<String>) {
        self.docs.get(self.active).map_or_else(Default::default, |d| (d.tab_name(self.settings.layout), d.would_lose()))
    }

    /// The file the job in front is saved in.
    pub(crate) fn walk_job_path(&self) -> Option<PathBuf> {
        self.docs.get(self.active).and_then(|d| d.cam.as_ref()).and_then(|c| c.job_path.clone())
    }

    /// The error on show, taken away.
    pub(crate) fn walk_error(&mut self) -> Option<String> {
        self.error.take()
    }

    /// The solid cut as far as the simulation has got: the rapids and the holders that went into it, and how
    /// much has been taken off, cm3.
    pub(crate) fn walk_solid(&self) -> Option<(usize, usize, f64)> {
        self.docs.get(self.active).and_then(|d| d.preview.solid_says())
    }

    /// Change the program by hand.
    pub(crate) fn walk_edit_text(&mut self, from: &str, to: &str) {
        let i = self.active;
        assert!(self.docs[i].text.contains(from), "no {from} in the program");
        self.docs[i].text = self.docs[i].text.replacen(from, to, 1);
        self.docs[i].touch();
    }

    /// Show the solid in the viewer.
    pub(crate) fn walk_show_solid(&mut self) {
        let i = self.active;
        self.docs[i].preview.solid = true;
    }

    /// Where in the window the viewer's picture was last drawn.
    pub(crate) fn walk_view_rect(&self) -> Option<egui::Rect> {
        self.docs.get(self.active).map(|d| d.preview.drawn_in)
    }

    /// What each toolpath's row says is left uncut.
    pub(crate) fn walk_left_uncut(&self) -> Vec<Option<String>> {
        let Some(c) = self.docs.get(self.active).and_then(|d| d.cam.as_ref()) else { return Vec::new() };
        c.job.ops.iter().enumerate().map(|(k, o)| left_uncut(&c.notes, &o.name, k)).collect()
    }

    /// Change the job as its windows would.
    pub(crate) fn walk_change_job(&mut self, change: impl FnOnce(&mut bicam::cam::Job)) {
        if let Some(c) = self.docs.get_mut(self.active).and_then(|d| d.cam.as_mut()) {
            change(&mut c.job);
        }
    }

    /// The size and kind the viewer draws and cuts with for a tool number.
    pub(crate) fn walk_drawn_tool(&self, t: u32) -> Option<bicam::stock::ToolShape> {
        self.docs.get(self.active).map(|d| d.preview.tool_for(t))
    }

    /// Import a library file into the tool library, as if it had been picked in the file dialog.
    pub(crate) fn walk_import_library(&mut self, path: &std::path::Path) {
        self.picked(Picked::ImportLibrary(path.to_path_buf()));
    }

    /// Export the tool library to a file, as if its name had been given in the file dialog.
    pub(crate) fn walk_export_library(&mut self, path: &std::path::Path) {
        self.picked(Picked::ExportLibrary(path.to_path_buf()));
    }

    /// Put these tools in place of the tool library's.
    pub(crate) fn walk_set_library(&mut self, tools: Vec<bicam::stock::LibraryTool>) {
        self.settings.library = tools;
    }

    /// The tool library, in its own order.
    pub(crate) fn walk_library(&self) -> Vec<bicam::stock::LibraryTool> {
        self.settings.library.clone()
    }

    /// The name of the tool chosen in the tool library's window.
    pub(crate) fn walk_library_chosen(&self) -> Option<String> {
        self.settings.library.get(self.lib_selected).map(|t| t.name.clone())
    }

    /// Whether the viewer's list of the program's tools is open.
    pub(crate) fn walk_tools_open(&self) -> bool {
        self.docs.get(self.active).is_some_and(|d| d.preview.tools_open())
    }

    /// The lathe tool the viewer last drew, and which way along the spindle it pointed.
    pub(crate) fn walk_lathe_tool(&self) -> Option<(crate::preview::LatheTool, f64)> {
        self.docs.get(self.active).and_then(|d| d.preview.lathe_drawn)
    }

    /// Where a point of the job in front is on screen, as the viewer last drew it.
    pub(crate) fn walk_on_screen(&self, p: [f64; 3]) -> Option<egui::Pos2> {
        self.docs.get(self.active).and_then(|d| d.preview.on_screen(p))
    }

    /// Add a toolpath to the job in front, as it is given.
    pub(crate) fn walk_add_toolpath(&mut self, op: bicam::cam::Op) {
        if let Some(c) = self.docs.get_mut(self.active).and_then(|d| d.cam.as_mut()) {
            c.job.ops.push(op);
        }
    }

    /// From where to where the cutting moves of the program in front go, as the viewer shows them.
    pub(crate) fn walk_cut_span(&self) -> Option<([f64; 3], [f64; 3])> {
        self.docs.get(self.active).and_then(|d| d.analysis.stats.cut_bounds)
    }

    /// How many stations the viewer has been given to draw the part at (none when there is only the one).
    pub(crate) fn walk_stations_shown(&self) -> usize {
        self.docs.get(self.active).map_or(0, |d| d.preview.stations.len())
    }

    /// How many fixtures the viewer has been given to draw in their true shape.
    pub(crate) fn walk_fixture_shapes(&self) -> usize {
        self.docs.get(self.active).map_or(0, |d| d.preview.fixtures.len())
    }

    /// Let go of what the program last objected, as its OK does.
    pub(crate) fn walk_never_mind(&mut self) {
        self.error = None;
    }

    /// Keep the models of the library's fixtures under this folder from now on.
    pub(crate) fn walk_fixtures_in(&mut self, dir: &Path) {
        self.fixture_dir = Some(dir.to_path_buf());
    }

    /// The holding devices in the library, by name; and what the program last said or objected.
    pub(crate) fn walk_held(&self) -> Vec<String> {
        self.settings.holds.iter().filter(|h| h.group == bicam::cam::HoldItem::OWN).map(|h| format!("{} | {} | {}", h.name, h.says(), h.more())).collect()
    }

    pub(crate) fn walk_said(&self) -> (String, String) {
        (self.status.as_ref().map(|s| s.0.clone()).unwrap_or_default(), self.error.clone().unwrap_or_default())
    }

    /// Compare the program in front with a file, as choosing it in the file dialog does.
    pub(crate) fn walk_compare_file(&mut self, path: &Path) {
        self.compare_file(path);
    }

    /// The line the cursor is on in the editor of the program in front, counted from 0.
    pub(crate) fn walk_line(&self) -> usize {
        self.docs.get(self.active).map_or(0, |d| d.editor.cursor_line)
    }

    /// The window closes as it should.
    pub(crate) fn walk_end(&mut self) {
        self.end_keeping();
    }

    /// Whether the text of the program in front has changes that were never saved.
    pub(crate) fn walk_dirty(&self) -> bool {
        self.docs.get(self.active).is_some_and(|d| d.dirty)
    }

    /// The file the program in front came from.
    pub(crate) fn walk_path(&self) -> Option<PathBuf> {
        self.docs.get(self.active).and_then(|d| d.path.clone())
    }
}

impl App {
    /// The session is ending as it should: the folder its unsaved work was kept in is cleared away.
    fn end_keeping(&mut self) {
        if let Some(store) = self.recovery.take() {
            store.close();
        }
    }
}

impl App {
    /// One frame of the whole program: every panel and window, and what follows from what was done in them.
    /// The window calls this each time it draws; the walk-through calls it with no window at all.
    pub fn frame(&mut self, ctx: &egui::Context) {
        if self.applied_dark != Some(self.settings.dark) {
            crate::theme::apply(ctx, self.settings.dark);
            self.applied_dark = Some(self.settings.dark);
        }
        let mut actions: Vec<Action> = Vec::new();
        self.update_tick(ctx);
        // ---- the 3D mouse moves the view of the program in front, whatever else is going on ----
        {
            let motion = self.mouse3d.take();
            let i = self.active.min(self.docs.len().saturating_sub(1));
            if let Some(doc) = self.docs.get_mut(i) {
                if motion.axes.iter().any(|a| *a != 0.0) {
                    let dt = (ctx.input(|i| i.stable_dt) as f64).min(0.1);
                    doc.preview.nudge(motion.axes, dt, self.settings.mouse3d_speed as f64, self.settings.mouse3d_flip);
                    // (it goes on moving for as long as the puck is held over)
                    ctx.request_repaint();
                }
                // its buttons: the first fits the view, the second goes between the top view and the 3D view
                for b in motion.pressed {
                    match b {
                        0 => doc.preview.request_fit(),
                        1 => doc.preview.toggle_top(),
                        _ => {}
                    }
                }
            }
        }

        // ---- a file dialog is open, or has just been answered ---------------------
        if let Some(rx) = &self.picking {
            match rx.try_recv() {
                Ok(answer) => {
                    self.picking = None;
                    if let Some(what) = answer {
                        self.picked(what);
                    }
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => self.picking = None,
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    // the dialog has the floor: nothing typed or clicked reaches the editor,
                    // so the tabs it was opened for cannot change under it
                    ctx.input_mut(|i| i.events.retain(|e| !matches!(e, egui::Event::Key { .. } | egui::Event::Text(_) | egui::Event::Paste(_) | egui::Event::Cut | egui::Event::Copy)));
                    egui::Area::new(egui::Id::new("file_dialog_open")).order(egui::Order::Foreground).fixed_pos(egui::Pos2::ZERO).show(ctx, |ui| {
                        let screen = ctx.screen_rect();
                        ui.allocate_response(screen.size(), egui::Sense::click_and_drag());
                        ui.painter().rect_filled(screen, 0.0, egui::Color32::from_black_alpha(90));
                    });
                    ctx.request_repaint_after(std::time::Duration::from_millis(150));
                }
            }
        }

        // never drop the link in the middle of a job
        if ctx.input(|i| i.viewport().close_requested()) && self.sending() {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            self.error = Some("A program is being sent to the machine. Stop it before quitting.".into());
        }
        // window close with unsaved work
        if ctx.input(|i| i.viewport().close_requested()) && !self.allow_close {
            self.note_changes();
            if self.docs.iter().any(|d| d.unsaved()) {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                self.prompt = Some(Prompt::Quit);
            }
        }
        // dropped files
        let dropped: Vec<PathBuf> = ctx.input(|i| i.raw.dropped_files.iter().filter_map(|f| f.path.clone()).collect());
        for p in dropped {
            actions.push(Action::OpenPath(p));
        }
        // status messages fade after a few seconds
        let now = ctx.input(|i| i.time);
        if let Some((_, t)) = &mut self.status {
            if *t == 0.0 {
                *t = now;
            } else if now - *t > 6.0 {
                self.status = None;
            }
        }

        self.keep_work(ctx);
        self.recovered_window(ctx);
        self.compare_window(ctx, &mut actions);

        if self.prompt.is_none() && self.goto.is_none() {
            self.shortcuts(ctx, &mut actions);
        }
        let settings = self.settings.clone();
        self.doc().ensure_analysis(&settings);
        self.auto_detect();
        // a CAM job says outright whether its program is for a lathe or a mill
        if self.settings.layout == Layout::Cam {
            let i = self.active.min(self.docs.len() - 1);
            match self.docs[i].cam.as_ref().map(|c| c.job.turn.is_some()) {
                Some(true) if !self.settings.dialect.is_lathe() => self.settings.dialect = Dialect::Lathe,
                Some(false) if self.settings.dialect.is_lathe() => self.settings.dialect = self.settings.mill_dialect,
                _ => {}
            }
        }
        let dialect_before_ui = self.settings.dialect;

        egui::TopBottomPanel::top("menu").show(ctx, |ui| {
            self.menu_bar(ui, &mut actions);
        });
        egui::TopBottomPanel::top("toolbar").show(ctx, |ui| {
            self.toolbar(ui, &mut actions);
        });
        // (the strip the tabs stand on is a shade lighter than the bars above it)
        let strip = egui::Frame::side_top_panel(&ctx.style()).fill(ctx.style().visuals.faint_bg_color);
        egui::TopBottomPanel::top("tabs").frame(strip).show(ctx, |ui| {
            self.tab_bar(ui, &mut actions);
        });
        egui::TopBottomPanel::bottom("status").show(ctx, |ui| {
            self.status_bar(ui, &mut actions);
        });
        let dark = self.settings.dark;
        let mut sim_line = None;
        let machinist = self.settings.layout == Layout::Machinist;
        if machinist {
            self.machinist_panels(ctx, &mut actions, &mut sim_line);
        } else {
        self.cam_post(ctx);
        self.rail(ctx, &mut actions);
        egui::SidePanel::right("cam")
            .resizable(true)
            .default_width(318.0)
            .width_range(270.0..=460.0)
            .show(ctx, |ui| {
                self.cam_panel(ui);
            });
        egui::CentralPanel::default().show(ctx, |ui| {
            let i = self.active.min(self.docs.len() - 1);
            let (doc, library) = (&mut self.docs[i], &mut self.settings.library);
            // the finished job is shown whole, unless the machine's head is modelled: then it can be played through
            doc.preview.hide_playback = !doc.cam.as_ref().is_some_and(|c| match &c.job.turn { Some(t) => t.machine.on || t.swiss.on, None => c.job.machine.on && c.job.machine.head_on });
            doc.preview.cad_grid = true;
            doc.preview.model = doc.cam.as_ref().and_then(|c| c.model.clone());
            // (one thing is picked in the view at a time: a zero or an edge being picked gives up a station)
            if let Some(c) = doc.cam.as_mut().filter(|c| c.pick_zero || c.pick_axis != 0 || c.pick_face) {
                c.pick_station = None;
            }
            doc.preview.pick_faces = doc.cam.as_ref().is_some_and(|c| (c.pick_face || c.pick_zero || c.pick_axis != 0) && c.job.turn.is_none());
            doc.preview.face_marks = doc.cam.as_ref().map_or(Vec::new(), |c| c.face_marks.clone());
            // what a click in the view will do while something is being picked, and where the work zero is
            doc.preview.pick_hint = doc.cam.as_ref().filter(|c| c.job.turn.is_none()).and_then(|c| {
                let model = c.job.geometry.model.is_some();
                if c.pick_axis != 0 {
                    Some(format!("Click a straight edge of the part: {} will run along it", if c.pick_axis == 2 { "Y" } else { "X" }))
                } else if c.pick_station.is_some() {
                    Some("Click a corner, an edge, a hole or a face of the fixture: the next station's zero is put there".to_string())
                } else if c.pick_zero {
                    Some(if model { "Click a corner, an edge or a face of the part to put the zero there".to_string() } else { "Click a hole or an outline to put X0 Y0 there".to_string() })
                } else if c.pick_face && model {
                    Some(match c.face_action { 1 => "Click a face to close its holes", 2 => "Click a face to take it out of the model", _ => "Click a face to give it to the toolpath" }.to_string())
                } else {
                    None
                }
            });
            doc.preview.pick_points = doc.cam.as_ref().is_some_and(|c| c.pick_zero || c.pick_axis != 0);
            doc.preview.pick_fixtures = doc.cam.as_ref().is_some_and(|c| (c.pick_zero || c.pick_station.is_some()) && c.job.turn.is_none());
            // (the same part at more than one station of a fixture: each station's stock, outline and number)
            let stations: Vec<[f64; 2]> = doc.cam.as_ref().filter(|c| c.job.stations_on().is_some()).map_or(Vec::new(), |c| c.job.stations_posted().0.iter().map(|s| s.1).collect());
            doc.preview.station_outlines = match doc.cam.as_ref().filter(|_| stations.len() > 1) {
                Some(c) => c.job.geometry.chains.iter().map(|ch| (ch.pts.iter().map(|p| [p[0], p[1], c.job.top]).collect(), ch.closed)).collect(),
                None => Vec::new(),
            };
            doc.preview.stations = if stations.len() > 1 { stations } else { Vec::new() };
            doc.preview.pick_edges_only = doc.cam.as_ref().is_some_and(|c| c.pick_axis != 0);
            doc.preview.scene = doc.cam.as_ref().filter(|c| c.job.turn.is_none()).and_then(|c| c.job.placed_full);
            doc.preview.clamp_edit = doc.cam.as_ref().is_some_and(|c| c.job.turn.is_none()) && ctx.data(|d| d.get_temp::<bool>(egui::Id::new(("cam_branch", "cam_clamps"))).unwrap_or(false));
            doc.preview.hit_marks = doc.cam.as_ref().map_or(Vec::new(), |c| c.scan.hits.iter().enumerate().filter_map(|(k, h)| h.at.map(|p| (p, c.show_hit == Some(k)))).collect());
            if let Some(p) = doc.cam.as_mut().and_then(|c| c.look_at.take()) {
                doc.preview.look_at(p);
            }
            doc.preview.zero_name = doc.cam.as_ref().filter(|c| c.job.turn.is_none()).map(|c| format!("G{}", c.job.wcs));
            doc.preview.model_edges = doc.cam.as_ref().and_then(|c| c.model_edges.clone());
            // the drawing, as a wireframe lying at the top of the stock
            match doc.cam.as_mut() {
                Some(c) => {
                    if std::mem::take(&mut c.refit) {
                        doc.preview.request_fit();
                    }
                    doc.preview.stock_box = c.job.stock_box;
                    doc.preview.machine = c.job.envelope();
                    doc.preview.table = c.job.table_box();
                    doc.preview.wire_kerf = c.job.wire.as_ref().map(|w| w.wire_dia + 2.0 * w.gap).or(c.job.torch.as_ref().map(|t| t.kerf));
                    doc.preview.kerf_name = if c.job.wire.is_some() { "Wire" } else { c.job.torch.as_ref().map_or("Cut", |t| t.kind.name()) };
                    doc.preview.head = c.job.envelope().filter(|_| c.job.machine.head_on && c.job.turn.is_none()).map(|(low, _)| {
                        let mut held = std::collections::HashMap::new();
                        for o in c.job.ops.iter().filter(|o| o.enabled) {
                            held.entry(o.tool).or_insert_with(|| c.job.held(o.tool));
                        }
                        crate::preview::HeadView { machine: c.job.machine, things: c.job.obstacles(), held, table: low[2] }
                    });
                    // the tools drawn as long as the head check takes them to be
                    doc.preview.cam_bodies.clear();
                    if doc.preview.head.is_some() {
                        for o in c.job.ops.iter().filter(|o| o.enabled) {
                            let held = c.job.held(o.tool);
                            let d = o.diameter.max(0.1);
                            let stick = if held.known { o.stickout } else { (d * 5.0).clamp(12.0, 0.6 * held.gauge) };
                            let flute = if o.flute_len > 0.0 { o.flute_len.min(stick) } else { (d * 3.0).min(stick) };
                            doc.preview.cam_bodies.entry(o.tool).or_insert(bicam::stock::ToolBody { flute_len: flute, shank_dia: d, stickout: stick, holder_dia: if held.known && o.holder_dia > 0.0 { o.holder_dia } else { (d + 22.0).max(32.0) }, holder_len: (held.gauge - stick).max(1.0), measured: false, life: 0.0 });
                        }
                    }
                    doc.preview.stock_round = c.job.round_stock();
                    let top = c.job.top;
                    doc.preview.clamps = c.job.clamps.iter().map(|k| k.span(top)).collect();
                    // (fixtures read from model files, in their true shape: turned and moved afresh only when one has changed)
                    let mut shapes = Vec::new();
                    for (k, clamp) in c.job.clamps.iter().enumerate() {
                        if let Some(placed) = clamp.placed(top) {
                            let key = hash_str(&format!("{:?} {:?}", clamp.shape, clamp.span(top).0));
                            // (with its edges while a zero is being picked, which may be put on it)
                            let picking = c.pick_zero || c.pick_station.is_some();
                            let key = key ^ picking as u64;
                            let (mesh, edges) = doc.preview.fixtures.iter().find(|f| f.1 == key).map(|f| (f.2.clone(), f.3.clone())).unwrap_or_else(|| {
                                let mesh = placed.mesh();
                                let edges = if picking { mesh.feature_edges(28.0) } else { Vec::new() };
                                (std::rc::Rc::new(mesh), std::rc::Rc::new(edges))
                            });
                            shapes.push((k, key, mesh, edges));
                        }
                    }
                    doc.preview.fixtures = shapes;
                    (doc.preview.clamp_steps, doc.preview.clamp_teeth) = c.job.jaw_marks();
                    let key = c.job.top.to_bits();
                    if c.wires.as_ref().map(|w| w.0) != Some(key) {
                        let top = c.job.top;
                        // (in a drawing that holds more than one part, the outlines of the setup's own part: the
                        // others are kept in the list, so each keeps its number, but with nothing to draw)
                        let g = &c.job.geometry;
                        let set: Vec<(Vec<[f64; 3]>, bool)> = g.chains.iter().enumerate().map(|(k, ch)| (if g.owns(k) { ch.pts.iter().map(|p| [p[0], p[1], top]).collect() } else { Vec::new() }, ch.closed)).collect();
                        c.wires = Some((key, std::rc::Rc::new(set)));
                    }
                    doc.preview.wires = c.wires.as_ref().map(|w| w.1.clone());
                    // which outlines the selected toolpath uses
                    let mut state = vec![0u8; c.job.geometry.chains.len()];
                    if let Some(op) = c.job.ops.get(c.sel) {
                        let (list, mark) = if op.chains.is_empty() { (bicam::cam::auto_chains(op, &c.job.geometry), 1) } else { (op.chains.clone(), 2) };
                        for k in list {
                            if let Some(v) = state.get_mut(k) {
                                *v = mark;
                            }
                        }
                    }
                    doc.preview.wire_state = state;
                }
                None => {
                    doc.preview.wires = None;
                    doc.preview.machine = None;
                    doc.preview.head = None;
                    doc.preview.wire_kerf = None;
                    doc.preview.stock_box = None;
                    doc.preview.stock_round = None;
                    doc.preview.clamps.clear();
                    doc.preview.fixtures.clear();
                }
            }
            // the stock the job is cut from starts at the job's own top
            if let Some(c) = doc.cam.as_ref() {
                doc.preview.stock_top = c.job.top;
            }
            // ---- lathe work: the bar and the part's profile, in the lathe viewer's own layout ----
            let mut turning = false;
            doc.preview.props.clear();
            doc.preview.swiss = None;
            if let Some(c) = doc.cam.as_mut() {
                if let Some(t) = &c.job.turn {
                    turning = true;
                    doc.preview.model = None;
                    doc.preview.model_edges = None;
                    doc.preview.stock_box = None;
                    doc.preview.stock_round = None;
                    doc.preview.machine = None;
                    doc.preview.head = None;
                    doc.preview.wire_kerf = None;
                    doc.preview.clamps.clear();
                    doc.preview.fixtures.clear();
                    doc.preview.lathe_dia = t.bar_radius() * 2.0;
                    // the profile above and below the centre line: the lathe view has Z across and X up
                    let key = 0x1a7e_0000_0000_0000 ^ (t.profile.len() as u64) << 8 ^ (t.axis as u64) << 1 ^ u64::from(t.flip) ^ (t.bore.iter().filter(|r| **r > 0.0).count() as u64) << 32;
                    if c.wires.as_ref().map(|w| w.0) != Some(key) {
                        let line = t.outline();
                        let mut set = vec![(line.iter().map(|p| [p[0], 0.0, p[1]]).collect(), false), (line.iter().map(|p| [p[0], 0.0, -p[1]]).collect(), false)];
                        // and the bore, where there is one
                        let inside = t.bore_outline();
                        if !inside.is_empty() {
                            set.push((inside.iter().map(|p| [p[0], 0.0, p[1]]).collect(), false));
                            set.push((inside.iter().map(|p| [p[0], 0.0, -p[1]]).collect(), false));
                        }
                        c.wires = Some((key, std::rc::Rc::new(set)));
                    }
                    doc.preview.wires = c.wires.as_ref().map(|w| w.1.clone());
                    doc.preview.wire_state = vec![0; 4];
                    // what is supporting the part when the selected toolpath runs (or once the
                    // selected entry has brought it up), as blocks: Z across, the other two up and out
                    let sel = c.sel.min(t.ops.len().saturating_sub(1));
                    let held = t.support_at(if t.ops.get(sel).is_some_and(|o| o.kind.is_support()) { sel + 1 } else { sel });
                    doc.preview.props.clear();
                    if held.tail.is_some() {
                        let r = t.tail_body / 2.0;
                        doc.preview.props.push(([0.0, -r, -r], [r * 3.0, r, r]));
                    }
                    if let Some((z, w)) = held.steady {
                        let r = t.radius(z) + 12.0;
                        doc.preview.props.push(([z - w / 2.0, -r, -r], [z + w / 2.0, r, r]));
                    }
                    // a sliding headstock: its guide bushing and its collet, which the view puts where they are on the bar
                    if t.swiss.on {
                        doc.preview.swiss = Some(crate::preview::SwissView { bar: t.bar_radius(), stroke: t.swiss.stroke, bushing: t.swiss.bushing, collet_at: t.face_stock.max(0.0) - t.least_out() - 5.0 });
                    }
                    // the chuck: its body, and a jaw above and below the bar
                    if t.machine.on && !t.swiss.on {
                        let (jaws, face) = t.chuck_z();
                        let (bar, reach, body) = (t.bar_radius(), t.jaw_radius(), t.machine.chuck_dia / 2.0);
                        let wide = (t.machine.chuck_dia * 0.12).max(8.0);
                        doc.preview.props.push(([face - 0.4 * t.machine.chuck_dia.max(20.0), -body, -body], [face, body, body]));
                        doc.preview.props.push(([face, -wide, bar], [jaws, wide, reach]));
                        doc.preview.props.push(([face, -wide, -reach], [jaws, wide, -bar]));
                    }
                }
            }
            // ---- the vice a milling job's stock is held in, as blocks ---------------------------------
            if let Some(c) = doc.cam.as_ref().filter(|c| c.job.turn.is_none()) {
                for (_, lo, hi) in c.job.vice_boxes() {
                    doc.preview.props.push((lo, hi));
                }
            }
            // ---- drawing with the mouse: what is being drawn so far, shown over the part -------
            let d = &mut self.draw;
            let drawing = self.draw_open && d.mouse != 0 && !turning && doc.cam.is_some();
            doc.preview.draw_plane = None;
            doc.preview.ghost.clear();
            if let (true, Some(c)) = (drawing, doc.cam.as_ref()) {
                let top = c.job.top;
                doc.preview.draw_plane = Some(top);
                if d.mouse == 1 {
                    let mut pts = d.clicks.clone();
                    pts.extend(d.hover);
                    let lift = |p: [f64; 2]| { let q = c.job.to_placed(p); [q[0], q[1], top] };
                    if d.shape == 4 {
                        doc.preview.ghost.push((pts.iter().map(|p| lift(*p)).collect(), false));
                    } else if !d.clicks.is_empty() || d.shape == 5 || d.shape == 7 {
                        // the shape as it would be if the pointer were clicked where it is
                        let mut trial = DrawState { clicks: Vec::new(), points: String::new(), said: String::new(), text: d.text.clone(), ..*d };
                        if draw_from_clicks(&mut trial, &pts) {
                            let mut g = bicam::cam::Geometry::default();
                            draw_shape(&mut g, &trial);
                            doc.preview.ghost.extend(g.chains.iter().map(|ch| (ch.pts.iter().map(|p| lift(*p)).collect(), ch.closed)));
                            doc.preview.ghost.extend(g.holes.iter().filter(|h| h.chain.is_none()).map(|h| (vec![lift(h.at), lift(h.at)], false)));
                        }
                        doc.preview.ghost.push((pts.iter().map(|p| lift(*p)).collect(), false));
                    }
                }
            }
            doc.preview.job_tools = doc.cam.as_ref().and_then(|c| job_tools(c));
            let r = doc.preview.ui(ui, &doc.analysis, doc.analysis_rev, 0, dark, library, transform::has_restated_pallets(&doc.text));
            if let (Some((t, change)), Some(c)) = (&r.tool_change, doc.cam.as_mut()) {
                change_job_tool(&mut c.job, *t, change);
            }
            if let (true, Some(c)) = (drawing, doc.cam.as_mut()) {
                let snap = d.snap;
                let land = |q: [f64; 2]| {
                    let p = c.job.to_drawn(q);
                    if snap > 1e-9 { [(p[0] / snap).round() * snap, (p[1] / snap).round() * snap] } else { p }
                };
                d.hover = r.hover_at.map(&land);
                if d.mouse == 2 {
                    if let Some(k) = r.clicked_wire {
                        d.sel = k;
                    }
                } else if d.mouse == 3 {
                    // the stretch of line clicked is cut away, back to what crosses it
                    if let (Some(k), Some(q)) = (r.clicked_wire, r.clicked_at) {
                        let (p, mut cut) = (c.job.to_drawn(q), false);
                        c.job.draw(|g| cut = g.trim_chain(k, p));
                        d.said = if cut { "Trimmed".to_string() } else { "Nothing crosses that line to trim it back to".to_string() };
                        if cut {
                            c.placed();
                            c.refit = false;
                        }
                    }
                } else if d.mouse == 4 {
                    // the corner nearest the click is rounded
                    if let Some(q) = r.clicked_at {
                        let (p, by, mut did) = (c.job.to_drawn(q), d.round, (0, 0));
                        c.job.draw(|g| {
                            if let Some((k, v)) = g.nearest_corner(p) {
                                did = g.fillet_chain(k, by, false, Some(v));
                            }
                        });
                        d.said = if did.0 > 0 { "Corner rounded".to_string() } else if did.1 > 0 { "That corner's sides are too short for the radius".to_string() } else { "No corner there".to_string() };
                        if did.0 > 0 {
                            c.placed();
                            c.refit = false;
                        }
                    }
                } else if let Some(q) = r.clicked_at {
                    let p = land(q);
                    d.clicks.push(p);
                    let pts = d.clicks.clone();
                    if draw_from_clicks(d, &pts) {
                        let first = c.job.geometry.chains.is_empty() && c.job.geometry.holes.is_empty();
                        draw_into(&mut c.job, d);
                        c.placed();
                        c.refit = first;
                        d.clicks.clear();
                    } else if d.shape != 4 && d.clicks.len() >= 2 {
                        // two clicks in the same place make nothing: begin again from the second
                        d.clicks.remove(0);
                    }
                }
            }
            // a click on the model, when faces are being picked: that face's edge becomes outlines of the
            // drawing, given to the selected toolpath
            // a handle of a clamp dragged in the view: that side, its top, or the whole of it, as far as the stock lets it go
            if let (Some((k, handle, by)), Some(c)) = (r.clamp_drag, doc.cam.as_mut()) {
                if let Some(was) = c.job.clamps.get(k).cloned() {
                    let stretch = |c: &mut bicam::cam::Clamp, handle: u8, by: [f64; 2]| match handle {
                        // (a fixture read from a model file keeps its size: its arrow raises and lowers the whole of it)
                        4 | 6 if c.shape.is_some() => {
                            c.height += by[0];
                            c.fit_shape();
                        }
                        0..=3 if c.shape.is_some() => {}
                        0 | 2 => {
                            let a = if handle == 0 { 0 } else { 1 };
                            let d = by[0].min(c.size[a] - 1.0);
                            c.at[a] += d;
                            c.size[a] -= d;
                        }
                        1 | 3 => {
                            let a = if handle == 1 { 0 } else { 1 };
                            c.size[a] = (c.size[a] + by[0]).max(1.0);
                        }
                        4 => c.height = (c.height + by[0]).max(1.0 - c.drop),
                        6 => c.drop = (c.drop - by[0]).clamp(0.0, 500.0).max(1.0 - c.height),
                        _ => {
                            c.at[0] += by[0];
                            c.at[1] += by[1];
                        }
                    };
                    // the whole move if the stock allows it, else as much of it as slides along the stock
                    for part in [by, [by[0], 0.0], [0.0, by[1]]] {
                        let mut now = was.clone();
                        stretch(&mut now, handle, part);
                        if !c.job.clamp_in_stock(&now) {
                            c.job.clamps[k] = now;
                            // (a vise jaw takes the other jaw with it: the same size, opposite, both on the stock)
                            c.job.sync_vise(k);
                            break;
                        }
                        if handle != 5 {
                            break;
                        }
                    }
                }
            }
            let editing_model = doc.cam.as_ref().is_some_and(|c| c.face_action != 0);
            // a click that sets the setup's zero comes before every other use of a click on the part
            let zeroing = doc.cam.as_ref().is_some_and(|c| c.pick_zero && c.job.turn.is_none());
            // a click on a fixture that gives it another station, where the same part is held again
            if let Some(c) = doc.cam.as_mut().filter(|c| c.pick_station.is_some() && !c.pick_zero) {
                if let (Some(on), Some((k, at, _, _))) = (c.pick_station, r.clicked_fixture) {
                    if on == k {
                        // (the job's zero is the first station: the new one is as far from it as the click is)
                        let mut across = c.job.clamps[k].shape.as_ref().map_or(Vec::new(), |s| s.stations_across());
                        across.push([at[0], at[1]]);
                        let number = across.len() + 1;
                        if c.job.set_stations(k, &across) {
                            let n = |v: f64| bicam::cam::num(v).trim_end_matches('.').to_string();
                            self.status = Some((format!("Station {} is X{} Y{} from the first: the same part is made there too. Undo takes it away", number, n(at[0]), n(at[1])), 0.0));
                        }
                        c.pick_station = None;
                    }
                }
            }
            // and so does a click that lines an axis up with an edge
            let aligning = doc.cam.as_ref().is_some_and(|c| c.pick_axis != 0 && c.job.turn.is_none());
            if aligning {
                if let Some(c) = doc.cam.as_mut() {
                    match (r.clicked_edge, r.clicked_face.is_some() || r.clicked_point.is_some()) {
                        (Some((a, b, true)), _) => {
                            let along_y = c.pick_axis == 2;
                            match c.job.align_axis(a, b, along_y) {
                                Ok(by) => {
                                    c.pick_axis = 0;
                                    c.replace = true;
                                    c.face_marks.clear();
                                    c.axis_said.clear();
                                    self.status = Some((format!("{} now runs along the edge you clicked: the part was turned {:.2} degrees. Undo takes it back", if along_y { "Y" } else { "X" }, by), 0.0));
                                }
                                Err(why) => self.status = Some((why, 0.0)),
                            }
                        }
                        (Some(_), _) => self.status = Some(("That edge is curved: click a straight one".into(), 0.0)),
                        (None, true) => self.status = Some(("Click on an edge of the part, where it lights up, not on a face".into(), 0.0)),
                        _ => {}
                    }
                }
            } else if zeroing {
                if let (Some((k, at, kind, face)), Some(c)) = (r.clicked_fixture, doc.cam.as_mut()) {
                    // a fixture read from a model file: the zero is put on it, and is the fixture's own from then on
                    let (xy, z) = (c.zero_sets != 2, c.zero_sets != 1);
                    // (a face: its middle or its front left corner, as chosen, at its top)
                    let corner = c.zero_where == 1;
                    let at = match face {
                        Some((lo, hi)) if corner => [lo[0], lo[1], hi[2]],
                        _ => at,
                    };
                    if c.job.set_zero_on_fixture(k, at, xy, z) {
                        c.face_marks.clear();
                        c.pick_zero = false;
                        c.replace = true;
                        let what = match (xy, z) {
                            (true, true) => "X0 Y0 Z0",
                            (true, false) => "X0 Y0",
                            _ => "Z0",
                        };
                        let name = c.job.clamps.get(k).map(|c| c.name.clone()).unwrap_or_default();
                        self.status = Some((format!("{} is now on the fixture {}, at the {} you clicked. It stays on that point of the fixture wherever the fixture is moved. Undo takes it back", what, name, ["corner", "middle of the edge", "centre of the rim", if corner { "front left corner of the face" } else { "middle of the face" }][kind.min(3) as usize]), 0.0));
                    }
                } else if let (Some((at, kind)), Some(c)) = (r.clicked_point, doc.cam.as_mut()) {
                    // a corner or an edge: the zero goes to that very point
                    let (xy, z) = (c.zero_sets != 2, c.zero_sets != 1);
                    c.job.zero_at(at, xy, z);
                    c.face_marks.clear();
                    c.pick_zero = false;
                    c.replace = true;
                    let what = match (xy, z) {
                        (true, true) => "X0 Y0 Z0",
                        (true, false) => "X0 Y0",
                        _ => "Z0",
                    };
                    self.status = Some((format!("{} is now at the {} you clicked: see the zero mark in the view. Undo takes it back", what, ["corner", "middle of the edge", "centre of the rim"][kind.min(2) as usize]), 0.0));
                } else if let Some(c) = doc.cam.as_mut() {
                    // the box round what was clicked, as the part now stands, and what it was
                    let hit: Option<(([f64; 3], [f64; 3]), bool, Vec<Vec<[f64; 3]>>)> = match (r.clicked_face, c.job.geometry.model.as_ref()) {
                        (Some(tri), Some(m)) => {
                            let tris = m.face_tris(tri);
                            let edge = m.outline_of(&tris).into_iter().map(|l| l.into_iter().map(|p| [p[0] as f64, p[1] as f64, p[2] as f64]).collect()).collect();
                            m.bounds_of(&tris).map(|b| (b, true, edge))
                        }
                        _ => r.clicked_wire.and_then(|k| c.job.geometry.box_round(k)).map(|(lo, hi)| (([lo[0], lo[1], c.job.top], [hi[0], hi[1], c.job.top]), false, Vec::new())),
                    };
                    if let Some(((lo, hi), face, edge)) = hit {
                        let (xy, z) = (c.zero_sets != 2, c.zero_sets != 1);
                        if !face && !xy {
                            self.status = Some(("An outline of a drawing has no height of its own: click a face of a 3D model to set Z0, or choose Z0 at in the Placement window".into(), 0.0));
                        } else {
                            // the middle of it or its front left corner, at its top
                            let at = if c.zero_where == 1 { [lo[0], lo[1], hi[2]] } else { [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, hi[2]] };
                            c.job.zero_at(at, xy, z && face);
                            // (the part is about to move: an edge marked where it stood would be left behind)
                            let _ = edge;
                            c.face_marks.clear();
                            c.pick_zero = false;
                            c.replace = true;
                            let what = match (xy, z && face) {
                                (true, true) => "X0 Y0 Z0",
                                (true, false) => "X0 Y0",
                                _ => "Z0",
                            };
                            self.status = Some((format!("{} is now at the {} of the {} you clicked: see the zero mark in the view. Undo takes it back", what, if c.zero_where == 1 { "front left corner" } else { "middle" }, if face { "face" } else { "outline" }), 0.0));
                        }
                    }
                }
            } else if let (Some(tri), Some(c), true) = (r.clicked_face, doc.cam.as_mut(), editing_model) {
                // ---- changing the model itself: its holes closed, or the face taken out ---------
                let was = c.job.source.as_ref().unwrap_or(&c.job.geometry).model.clone();
                let done = if c.face_action == 1 {
                    c.job.fill_face_holes(tri).map(|n| format!("Closed {} hole{} in that face: 3D toolpaths now pass over {}. Undo model change, under Geometry, takes it back", n, if n == 1 { "" } else { "s" }, if n == 1 { "it" } else { "them" }))
                } else {
                    c.job.delete_face(tri).map(|n| format!("Took that face out of the model ({} triangle{}). Undo model change, under Geometry, takes it back", n, if n == 1 { "" } else { "s" }))
                };
                match done {
                    Ok(said) => {
                        // kept to go back to: a few steps, since a model is a big thing to keep many of
                        if let Some(m) = was {
                            c.model_before.push(m);
                            if c.model_before.len() > 5 {
                                c.model_before.remove(0);
                            }
                        }
                        // the view's own copy of the model is made again, where it stands
                        c.model = c.job.geometry.model.clone().map(std::rc::Rc::new);
                        c.model_edges = c.model.as_ref().map(|m| std::rc::Rc::new(m.feature_edges(28.0)));
                        c.face_marks.clear();
                        c.wires = None;
                        c.posted = None;
                        self.status = Some((said, 0.0));
                    }
                    Err(why) => self.status = Some((why, 0.0)),
                }
            } else if let (Some(tri), Some(c)) = (r.clicked_face, doc.cam.as_mut()) {
                let sel = c.sel;
                if c.job.ops.get(sel).is_none() {
                    self.status = Some(("Add a toolpath first, then pick faces for it".into(), 0.0));
                } else {
                    match c.job.outline_face(tri) {
                        Ok((made, level, edge)) => {
                            let top = c.job.top;
                            let op = &mut c.job.ops[sel];
                            op.chains.extend(made.iter().copied());
                            // a level face says how deep a flat toolpath goes to reach it
                            let said = match level {
                                Some(z) if !op.kind.is_3d() && top - z > 1e-6 => {
                                    op.depth = top - z;
                                    format!(", and {} set to cut down to it, {:.2} mm deep", op.name, top - z)
                                }
                                _ => String::new(),
                            };
                            c.face_marks.extend(edge);
                            c.tab = 1;
                            // (the drawing has new outlines: the view's copy of it is made again)
                            c.wires = None;
                            c.posted = None;
                            self.status = Some((format!("Picked a face: {} outline{} added to the drawing and given to {}{}", made.len(), if made.len() == 1 { "" } else { "s" }, c.job.ops[sel].name, said), 0.0));
                        }
                        Err(why) => self.status = Some((why, 0.0)),
                    }
                }
            }
            // a click on an outline in the view picks it for the selected toolpath
            if let (Some(k), Some(c), false) = (r.clicked_wire.filter(|_| !drawing && !zeroing && !aligning), doc.cam.as_mut(), turning) {
                let sel = c.sel;
                match c.job.ops.get_mut(sel) {
                    Some(op) => {
                        match op.chains.iter().position(|v| *v == k) {
                            Some(at) => {
                                op.chains.remove(at);
                            }
                            None => op.chains.push(k),
                        }
                        c.tab = 1;
                    }
                    None => self.status = Some(("Add a toolpath first, then click outlines to pick them for it".into(), 0.0)),
                }
            }
            self.library_open |= r.open_library;
            if let Some(on) = r.restate_pallets {
                actions.push(Action::Tool(Tool::RestatePallets(on)));
            }
        });

        }
        if machinist {
            let i = self.active.min(self.docs.len() - 1);
            self.docs[i].preview.hide_playback = false;
            self.docs[i].preview.cad_grid = false;
            self.docs[i].preview.model = None;
            self.docs[i].preview.model_edges = None;
            self.docs[i].preview.wires = None;
            self.docs[i].preview.props.clear();
            self.docs[i].preview.swiss = None;
            self.docs[i].preview.machine = None;
            // a program posted from a mill job is cut out of the stock the job has, not one guessed from its moves
            let stock = self.docs[i].posting_job().map(|c| &c.job).filter(|j| j.turn.is_none() && j.wire.is_none() && j.torch.is_none() && !j.ops.is_empty());
            let (stock_box, stock_round) = stock.map_or((None, None), |j| (j.stock_box, j.round_stock()));
            self.docs[i].preview.stock_box = stock_box;
            self.docs[i].preview.stock_round = stock_round;
            self.docs[i].preview.clamps.clear();
            self.docs[i].preview.fixtures.clear();
        egui::CentralPanel::default()
            .frame(egui::Frame::central_panel(&ctx.style()).inner_margin(egui::Margin::same(0.0)))
            .show(ctx, |ui| {
                if self.find.open {
                    egui::Frame::none().inner_margin(egui::Margin::symmetric(8.0, 4.0)).show(ui, |ui| {
                        self.find_bar(ui, &mut actions);
                    });
                }
                let find_open = self.find.open;
                let predict = self.settings.predict;
                let font_size = self.settings.font_size;
                let dialect = self.settings.dialect;
                // while a program is streaming, the line at the machine takes over the highlight
                let sending_line = self.send.link.as_ref().and_then(|l| {
                    l.with_status(|s| if s.busy() { s.current_line } else { None })
                });
                let send_doc = self.send.doc_id;
                let mut follow_send = None;
                if let (Some(l), true) = (sending_line, send_doc == Some(self.doc().id)) {
                    sim_line = Some(l);
                    if self.send.last_line != Some(l) {
                        self.send.last_line = Some(l);
                        follow_send = Some(l);
                    }
                }
                let doc = self.doc();
                if let Some(l) = follow_send {
                    doc.editor.scroll_to_line = Some(l);
                }
                let playing = doc.preview.playing;
                // while the simulation plays, keep the executing line in view
                if let (Some(l), true) = (sim_line, playing) {
                    doc.editor.scroll_to_line = Some(l);
                }
                let out = editor::show(
                    ui,
                    &mut doc.text,
                    &mut doc.editor,
                    EditorParams {
                        id: egui::Id::new(("editor", doc.id)),
                        font_size,
                        dark,
                        dialect,
                        analysis: &doc.analysis,
                        analysis_rev: doc.analysis_rev,
                        matches: if find_open { &doc.matches } else { &[] },
                        sim_line,
                        predict,
                    },
                );
                if out.changed {
                    doc.touch();
                }
            });
        }

        // picking a controller by hand means the user knows better than the guess
        if self.settings.dialect != dialect_before_ui && self.settings.auto_detect {
            self.settings.auto_detect = false;
            self.status = Some(("Auto-detect turned off because you chose a controller. Turn it back on with the Auto button".into(), 0.0));
        }
        self.dialogs(ctx, &mut actions);
        self.guide_window(ctx);
        self.send_window(ctx);
        self.library_window(ctx);
        self.draw_window(ctx);
        self.feeds_window(ctx);
        self.features_window(ctx);
        for a in actions {
            self.perform(a, ctx);
        }

        let d = &self.docs[self.active.min(self.docs.len() - 1)];
        let title = format!("{} - BiCAM", d.tab_name(self.settings.layout));
        if title != self.last_title {
            ctx.send_viewport_cmd(egui::ViewportCommand::Title(title.clone()));
            self.last_title = title;
        }
    }
}


// ---- the CAM layout ---------------------------------------------------------------------

/// Drawings a CAM job can be started from.
const DRAWINGS: &[&str] = bicam::cam::import::FORMATS;
/// 3D models a CAM job can be started from.
const MODELS: &[&str] = &["stl", "obj", "step", "stp"];
/// Part files of other CAM systems, which keep their contents to themselves.
const CLOSED_FORMATS: &[&str] = &["mcam", "emcam", "mcx", "mcx-5", "mcx-6", "mcx-7", "mcx-8", "mcx-9", "mc9", "mc8", "f3d", "f3z", "sldprt", "prt", "ipt", "dwg"];

impl App {
    fn import_drawing(&mut self, path: &Path) {
        use bicam::cam;
        let ext = path.extension().map(|e| e.to_string_lossy().to_ascii_lowercase()).unwrap_or_default();
        if EXTENSIONS.contains(&ext.as_str()) {
            // a posted program is not a drawing, but it opens as what it is
            self.open_path(path);
            return;
        }
        if CLOSED_FORMATS.contains(&ext.as_str()) {
            let what = if ext.starts_with("mc") || ext.ends_with("mcam") { "Mastercam part files" } else { "Files of this kind" };
            self.error = Some(format!(
                "{} cannot be opened: {} are in a closed format that only their own program can read, so the geometry and toolpaths in them are out of reach.\n\nTwo ways to bring the work across:\n  - Save the geometry from that program as DXF and import it here.\n  - Post the toolpaths to an NC file and open that: BiCAM reads the tool list, shows the paths and simulates the cut.",
                path.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default(),
                what
            ));
            return;
        }
        let bytes = match std::fs::read(path) {
            Ok(bytes) => bytes,
            Err(e) => {
                self.error = Some(format!("Could not open {}:\n{}", path.display(), e));
                return;
            }
        };
        if matches!(ext.as_str(), "3mf" | "x_t" | "sat" | "iges3d") {
            self.error = Some(format!(
                "{} is a kind of 3D model BiCAM cannot read yet.\n\nSave it as STEP, STL or OBJ from your CAD program and import that.",
                path.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default()
            ));
            return;
        }
        let name = path.file_stem().map(|n| n.to_string_lossy().to_string()).unwrap_or_else(|| "PART".into());
        let mut job = match cam::read_file(&ext, &bytes) {
            Ok((geometry, top)) => cam::Job { name, geometry, top, ..Default::default() },
            Err(e) => {
                self.error = Some(format!("Could not read {}:\n{}", path.display(), e));
                return;
            }
        };
        // which file it is and what was in it, so a change to the file can be noticed
        job.came_from(&path.to_string_lossy(), &bytes);
        self.new_doc(String::new());
        let i = self.active;
        self.docs[i].cam = Some(CamState::new(job));
        self.settings.layout = Layout::Cam;
    }

    /// Post the active job again when it has changed. Not while a value is
    /// being dragged: the paths are worked out afresh each time.
    fn cam_post(&mut self, ctx: &egui::Context) {
        let i = self.active.min(self.docs.len() - 1);
        let doc = &mut self.docs[i];
        let Some(cam) = doc.cam.as_mut() else { return };
        // ---- undo and redo: the keys, when nothing is being typed into; and a look at the job
        // now and then, once whatever is being dragged or typed has been let go, to keep its steps
        // (typing is a text or number box holding the keys: a button or a tick box that the Tab key has
        // brought the keys to takes no text, and neither stops Ctrl+Z nor holds up the steps kept for it)
        let typing = ctx.memory(|m| m.focused()).is_some_and(|id| egui::TextEdit::load_state(ctx, id).is_some());
        if self.settings.layout == Layout::Cam && !typing {
            let (back, forward) = ctx.input_mut(|i| {
                let forward = i.consume_key(egui::Modifiers::COMMAND | egui::Modifiers::SHIFT, egui::Key::Z) || i.consume_key(egui::Modifiers::COMMAND, egui::Key::Y);
                (!forward && i.consume_key(egui::Modifiers::COMMAND, egui::Key::Z), forward)
            });
            if back || forward {
                self.status = Some((if !cam.undo(forward) { if forward { "Nothing to redo" } else { "Nothing to undo" } } else if forward { "Redone" } else { "Undone" }.into(), 0.0));
            }
        }
        // (for every job, one made again from a program too: this comes before anything that is done for
        // one kind of job only)
        let now = ctx.input(|i| i.time);
        if !typing && !ctx.input(|i| i.pointer.any_down()) && (now - cam.history_checked).abs() > 0.25 {
            cam.history_checked = now;
            if cam.history.note(&mut cam.job) {
                cam.changes += 1;
            }
        }
        // a job made again from a program that was opened: the program stays as it was opened. It is looked
        // through for collisions all the same, once, as it stands
        if cam.from_program {
            // A program that works on more than one work offset or pallet came back as a setup for each: the
            // setup in hand is one part, and only the moves made on it are its own. The viewer is set to show
            // those when the setup is taken up (its tabs still show the others, if asked), and the toolpaths
            // say what the program cuts in them.
            let active = cam.job.active;
            let station = cam.stations.get(active).copied();
            if cam.stations.len() > 1 && cam.station_shown != Some(active) {
                cam.station_shown = Some(active);
                if let Some((pallet, wcs)) = station {
                    let (pallets, offsets) = (cam.stations.iter().any(|s| s.0 != pallet), cam.stations.iter().any(|s| s.1 != wcs));
                    doc.preview.pallet_filter = pallets.then_some(pallet);
                    doc.preview.wcs_filter = offsets.then_some(wcs);
                    doc.preview.request_fit();
                }
            }
            // (what the job is now: its toolpaths in their order, and what holds the stock)
            // (and the words its program would be written in: a code changed is a job changed, though no
            // toolpath is. Before 2026-12-17 it was not, and nothing said why the program kept the old code)
            let key = hash_str(&format!(
                "{}|{}|{}|{:?}|{}",
                active,
                match &cam.job.turn {
                    Some(t) => serde_json::to_string(&t.ops).unwrap_or_default(),
                    None => serde_json::to_string(&cam.job.ops).unwrap_or_default(),
                },
                format!("{:?}", cam.job.clamps),
                (cam.job.hold_clear, cam.job.collide, cam.job.stations_by, cam.job.stations_order),
                match &cam.job.turn {
                    Some(t) => format!("{:?}", t.wording),
                    None => format!("{:?}{:?}", cam.job.post, cam.job.post_edit),
                }
            ));
            if cam.posted == Some(key) || ctx.input(|i| i.pointer.any_down()) {
                return;
            }
            cam.posted = Some(key);
            cam.show_hit = None;
            // (a setup is as it was opened the first time it is looked at, and whenever it is that again)
            if cam.opened.len() <= active {
                cam.opened.resize(active + 1, None);
            }
            let as_opened = *cam.opened[active].get_or_insert(key) == key;
            if as_opened {
                // as it was opened: the program itself is what is looked through
                cam.scan = bicam::cam::collide::scan_station(&cam.job, &bicam::cam::Posted { text: doc.text.clone(), notes: Vec::new(), summary: Vec::new(), gain: None }, station.filter(|_| cam.stations.len() > 1));
                cam.notes = bicam::cam::order::check(&cam.job).into_iter().map(|n| format!("Order: {}", n)).collect();
                if let Some(summary) = cam.station_summaries.get(active) {
                    cam.summary = summary.clone();
                }
            } else {
                // changed since: a toolpath moved, altered, added or taken out. The program that was opened
                // is still kept as it was, but the checks are of the job as it would now be posted
                let posted = bicam::cam::post(&cam.job);
                cam.scan = bicam::cam::collide::scan(&cam.job, &posted);
                cam.notes = bicam::cam::order::check(&cam.job).into_iter().map(|n| format!("Order: {}", n)).collect();
                cam.notes.extend(against_drawing(&cam.job));
                cam.notes.extend(posted.notes);
                cam.notes.push("The job has been changed since the program was opened. These checks are of the job as it is now; the program itself is as it was opened until you press Post from the job".into());
            }
            return;
        }
        // ---- has the file the drawing came from been changed? A look every couple of seconds:
        // its time first, which is cheap, and its contents only when that has moved
        if !cam.job.source_file.is_empty() && (now - cam.file_checked).abs() > 2.0 {
            cam.file_checked = now;
            let time = std::fs::metadata(&cam.job.source_file).and_then(|m| m.modified()).ok();
            if time.is_some() && time != cam.file_time {
                let first = cam.file_time.is_none();
                cam.file_time = time;
                if let Ok(bytes) = std::fs::read(&cam.job.source_file) {
                    let mark = bicam::cam::mark_of(&bytes);
                    cam.file_changed = (mark != cam.job.source_mark).then_some(mark);
                    if cam.file_changed.is_some() && !first {
                        ctx.request_repaint();
                    }
                }
            }
        }
        if !cam.job.source_file.is_empty() {
            // (so the next look happens even when nothing else is going on)
            ctx.request_repaint_after(std::time::Duration::from_secs(2));
        }
        let job = &cam.job;
        let key = hash_str(&format!(
            "{}|{}|{}|{}|{}|{}|{}|{}|{}|{}|{:?}|{:?}",
            match &job.turn {
                // (the profile itself is long: its size, and what it was made from, stand for it)
                Some(t) => format!("{}|{}|{}|{}|{}|{}|{}", serde_json::to_string(&t.ops).unwrap_or_default(), t.profile.len(), t.axis, t.flip, t.bar, t.face_stock, t.max_rpm + if t.coolant { 0.5 } else { 0.0 }),
                None => serde_json::to_string(&job.ops).unwrap_or_default(),
            },
            format!("{:?}", job.clamps),
            job.name,
            job.program,
            job.top,
            job.clearance,
            job.retract,
            job.wcs,
            format!("{}{:?}", job.coolant, (job.hold_clear, job.collide, job.stations_by, job.stations_order)),
            job.geometry.chains.len() as f64 + job.scale,
            job.placement,
            (job.stock_box, job.arcs, job.machine, job.post, job.rotary, job.feed_opt, serde_json::to_string(&job.post_edit).unwrap_or_default(), job.turn.as_ref().map(|t| [&t.chuck_open, &t.chuck_close, &t.catcher_out, &t.catcher_in, &t.sub_open, &t.sub_close, &t.sub_on, &t.sub_off, &t.sub_sync, &t.sub_unsync, &t.sub_eject, &t.regrip_hold, &t.regrip_free, &t.ch1_head, &t.ch2_head, &t.ch1_wait, &t.ch2_wait, &t.ch2_slide, &t.tail_in, &t.tail_out, &t.steady_on, &t.steady_off].map(|c| c.clone())), job.geometry.chains.iter().map(|c| c.pts.len()).sum::<usize>(), job.geometry.holes.len(), job.turn.as_ref().map(|t| (t.back_stock, t.machine, t.setter_down.clone(), t.setter_up.clone(), t.setter_call.clone(), t.measured.clone(), t.swiss, t.wording.clone())), (job.wire.clone(), job.setter.clone(), job.measured.clone(), job.torch.clone()))
        ));
        if cam.posted == Some(key) || ctx.input(|i| i.pointer.any_down()) {
            return;
        }
        cam.posted = Some(key);
        if job.turn.as_ref().map_or(job.ops.is_empty(), |t| t.ops.is_empty()) {
            cam.notes.clear();
            cam.summary.clear();
            cam.scan = bicam::cam::collide::scan(job, &bicam::cam::Posted { text: String::new(), notes: Vec::new(), summary: Vec::new(), gain: None });
            // nothing to cut: no program
            if !doc.text.is_empty() {
                doc.text.clear();
                doc.touch();
            }
            return;
        }
        let posted = bicam::cam::post(job);
        cam.scan = bicam::cam::collide::scan(job, &posted);
        cam.show_hit = None;
        // (the order the toolpaths run in is looked over every time the job is posted, which is every time it changes)
        cam.notes = bicam::cam::order::check(job).into_iter().map(|n| format!("Order: {}", n)).collect();
        cam.notes.extend(against_drawing(job));
        cam.notes.extend(posted.notes);
        cam.summary = posted.summary;
        cam.feed_gain = posted.gain;
        cam.posted_text = hash_str(&posted.text);
        if posted.text != doc.text {
            doc.text = posted.text;
            doc.touch();
        }
    }

    fn cam_panel(&mut self, ui: &mut egui::Ui) {
        use bicam::cam::{self, OpKind, Side};
        let i = self.active.min(self.docs.len() - 1);
        let accent = ui.visuals().selection.bg_fill;
        // the tools on offer, copied out so the job can be edited while they are listed
        let library: Vec<(String, f64, bicam::stock::ToolKind, bicam::stock::ToolBody)> = self.settings.library.iter().map(|t| (t.name.clone(), t.shape.diameter, t.shape.kind, t.body)).collect();
        let library_shapes: std::collections::HashMap<String, bicam::stock::ToolShape> = self.settings.library.iter().map(|t| (t.name.clone(), t.shape)).collect();
        // what was asked about the drawing's file last time round
        if let Some(cmd) = self.docs[i].cam.as_mut().and_then(|c| c.file_cmd.take()) {
            match cmd {
                1 => {
                    let path = PathBuf::from(self.docs[i].cam.as_ref().map(|c| c.job.source_file.clone()).unwrap_or_default());
                    self.cam_reload(i, path);
                }
                2 => {
                    let ctx = ui.ctx().clone();
                    self.pick(&ctx, || rfd::FileDialog::new().add_filter("Drawings and models", &["dxf", "svg", "igs", "iges", "plt", "hpgl", "csv", "stl", "obj", "step", "stp"]).pick_file().map(Picked::Relink));
                }
                6 => {
                    let ctx = ui.ctx().clone();
                    self.pick(&ctx, || rfd::FileDialog::new().add_filter("3D models", &["step", "stp", "stl", "obj"]).pick_file().map(Picked::FixtureFile));
                }
                5 => {
                    let ctx = ui.ctx().clone();
                    self.pick(&ctx, || rfd::FileDialog::new().add_filter("Tool offsets", &["nc", "txt", "tbl", "tap", "ofs", "cnc", "prg"]).add_filter("Any file", &["*"]).pick_file().map(Picked::LatheOffsets));
                }
                4 => {
                    let ctx = ui.ctx().clone();
                    self.pick(&ctx, || rfd::FileDialog::new().add_filter("Tool offsets", &["nc", "txt", "tbl", "tap", "ofs", "cnc", "prg"]).add_filter("Any file", &["*"]).pick_file().map(Picked::Offsets));
                }
                _ => {
                    // never mind: the file as it now is counts as seen
                    if let Some(c) = self.docs[i].cam.as_mut() {
                        if let Some(mark) = c.file_changed.take() {
                            c.job.source_mark = mark;
                        }
                    }
                }
            }
        }
        // what was asked of the kept posts last time round
        if let Some((what, name)) = self.docs[i].cam.as_mut().and_then(|c| c.post_cmd.take()) {
            let at = self.settings.posts.iter().position(|p| p.0 == name);
            match (what, at) {
                (0, _) if !name.trim().is_empty() => {
                    let job = &self.docs[i].cam.as_ref().unwrap().job;
                    let kept = (name.trim().to_string(), job.post, job.post_edit.clone());
                    match self.settings.posts.iter().position(|p| p.0 == kept.0) {
                        Some(k) => self.settings.posts[k] = kept,
                        None => self.settings.posts.push(kept),
                    }
                    self.status = Some((format!("Kept this post as \"{}\"", name.trim()), 0.0));
                }
                (1, Some(k)) => {
                    let (_, post, edit) = self.settings.posts[k].clone();
                    let cam = self.docs[i].cam.as_mut().unwrap();
                    cam.job.post = post;
                    cam.job.post_edit = edit;
                    cam.posted = None;
                }
                (2, Some(k)) => {
                    self.settings.posts.remove(k);
                }
                _ => {}
            }
        }
        // and of the library of holding devices
        if let Some((what, index, name)) = self.docs[i].cam.as_mut().and_then(|c| c.hold_cmd.take()) {
            let at = self.settings.holds.iter().position(|h| h.name == name);
            match (what, at) {
                (0, _) if !name.trim().is_empty() => {
                    if let Some(item) = self.docs[i].cam.as_ref().and_then(|c| c.job.held_item(index, name.trim())) {
                        // (a fixture read from a model file: its model goes into the library's folder first)
                        let model = self.docs[i].cam.as_ref().and_then(|c| c.job.clamps.get(index)).and_then(|c| c.shape.as_ref()).map(|s| s.stl());
                        let kept = match model {
                            Some(bytes) if !item.model.is_empty() => self.keep_fixture_model(&item.model, &bytes),
                            _ => Ok(()),
                        };
                        match kept {
                            Ok(()) => {
                                match at {
                                    Some(k) => self.settings.holds[k] = item,
                                    None => self.settings.holds.push(item),
                                }
                                self.status = Some((format!("Kept \"{}\" in the library of holding devices", name.trim()), 0.0));
                            }
                            Err(why) => self.error = Some(format!("Could not keep the model of \"{}\" in the library:\n{}", name.trim(), why)),
                        }
                    }
                }
                (1, Some(k)) => {
                    let item = self.settings.holds[k].clone();
                    // (a fixture kept with its model: the model is read back from the library's folder)
                    let shape = if item.model.is_empty() { None } else { Some(self.kept_fixture_model(&item)) };
                    match shape {
                        Some(Err(why)) => self.error = Some(format!("Could not put \"{}\" on the job:\n{}", item.name, why)),
                        shape => {
                            if let Some(cam) = self.docs[i].cam.as_mut() {
                                cam.hold_tab = item.kind.min(2);
                                match shape {
                                    Some(Ok(shape)) => {
                                        let k = cam.job.add_fixture_model(&item.name, shape);
                                        // (kept with a zero of its own: the job's zero is on it at once)
                                        if let (Some(zero), true) = (item.zero, item.zero_axes & 3 != 0) {
                                            if cam.job.give_fixture_zero(k, zero, item.zero_axes & 1 != 0, item.zero_axes & 2 != 0) {
                                                cam.replace = true;
                                                self.status = Some((format!("Put \"{}\" on the job, and {} on it as it was kept: the part is placed from the fixture's zero. Undo takes it back", item.name, ["", "X0 Y0", "Z0", "X0 Y0 Z0"][(item.zero_axes & 3) as usize]), 0.0));
                                            }
                                        }
                                    }
                                    _ => cam.job.add_held(&item),
                                }
                                cam.refit = true;
                                cam.posted = None;
                            }
                        }
                    }
                }
                (2, Some(k)) => {
                    let gone = self.settings.holds.remove(k);
                    // (its model goes with it, unless something else in the library is the same model)
                    if !gone.model.is_empty() && !self.settings.holds.iter().any(|h| h.model == gone.model) {
                        if let Some(path) = self.fixture_file(&gone.model) {
                            let _ = std::fs::remove_file(path);
                        }
                    }
                }
                (3, _) => {
                    let added = bicam::cam::HoldItem::restore(&mut self.settings.holds);
                    self.status = Some((if added == 0 { "The library already has every standard holding device".to_string() } else { format!("Put {} standard holding device{} back in the library", added, if added == 1 { "" } else { "s" }) }, 0.0));
                }
                _ => {}
            }
        }
        let held_library: Vec<bicam::cam::HoldItem> = self.settings.holds.clone();
        let kept_posts: Vec<String> = self.settings.posts.iter().map(|p| p.0.clone()).collect();
        let feed_rules = self.settings.feed_rules.clone();
        ui.add_space(4.0);
        // ---- a program that was opened, with no job: its toolpaths and its model are found in it and a job is
        // made of them again, once, as soon as the program has been read ----
        if self.docs[i].cam.as_ref().is_some_and(|c| c.forget) {
            self.docs[i].cam = None;
        }
        {
            let doc = &mut self.docs[i];
            // (a lathe program is read as one only once the controller has been set for it: wait for that)
            let not_yet = matches!(doc.detected, Some(bicam::gcode::MachineKind::Lathe)) && !doc.analysis.stats.lathe;
            if doc.cam.is_none() && !doc.recreate_tried && doc.analyzed.is_some() && !doc.text.trim().is_empty() && !not_yet {
                doc.recreate_tried = true;
                let name = doc.path.as_ref().and_then(|p| p.file_stem()).map_or("Part".to_string(), |n| n.to_string_lossy().into_owned());
                if let Some(made) = bicam::cam::recreate::from_program(&doc.text, &doc.analysis, &name) {
                    let n = made.job.turn.as_ref().map_or(made.job.ops.len(), |t| t.ops.len());
                    let mut state = CamState::new(made.job);
                    state.from_program = true;
                    state.summary = made.summary;
                    state.recreate_notes = made.notes;
                    state.stations = made.stations.iter().map(|s| (s.pallet, s.wcs)).collect();
                    state.station_summaries = made.stations.into_iter().map(|s| s.summary).collect();
                    doc.cam = Some(state);
                    doc.preview.request_fit();
                    self.status = Some((format!("Recreated {} toolpath{} and the model from this program", n, if n == 1 { "" } else { "s" }), 0.0));
                }
            }
        }
        let Some(state) = self.docs[i].cam.as_mut() else {
            ui.label(RichText::new("Toolpaths").strong().size(15.0));
            ui.separator();
            ui.add_space(6.0);
            ui.label("Program a part from its drawing.");
            ui.add_space(4.0);
            for (n, line) in ["Import a drawing (DXF, SVG, IGES, HPGL, CSV of holes) or a 3D model (STL, OBJ) from the toolbar.", "Add toolpaths from the toolbar: face, contour, pocket, drill, and rough and surface for a 3D model.", "Pick the outlines and a tool for each.", "The program is written as you go: see the paths and the cut part in the viewer, then save or send it."].iter().enumerate() {
                ui.horizontal_wrapped(|ui| {
                    ui.weak(format!("{}.", n + 1));
                    ui.label(*line);
                });
            }
            ui.add_space(8.0);
            ui.weak("Mastercam and other CAM part files are closed formats and cannot be read. Save their geometry as DXF, or open the NC program they post.");
            ui.add_space(4.0);
            ui.weak("Open a milling NC program and its toolpaths and its model are recreated here from its moves, as a job you can look through and change. Lathe programs are recreated too, as a turning job with the part's profile, and programs for a wire EDM, plasma, laser or waterjet machine as a drawing of the outlines they cut.");
            ui.add_space(4.0);
            ui.weak("Try samples/plate.dxf or samples/bracket.svg.");
            return;
        };
        let state: &mut CamState = state;
        model_info_update(state);
        if state.job.turn.is_some() {
            Self::turn_panel(ui, state, &library_shapes);
            return;
        }
        state.sel = state.sel.min(state.job.ops.len().saturating_sub(1));

        // ---- title, and the manager's own small toolbar ---------------------------------
        let count = state.job.ops.len();
        let sel = state.sel;
        ui.horizontal(|ui| {
            ui.label(RichText::new("Toolpaths").strong().size(15.0));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                let any = count > 0;
                if ui.add_enabled(any, egui::Button::new("Delete").small()).on_hover_text("Delete the selected toolpath").clicked() {
                    state.job.ops.remove(sel);
                    state.sel = sel.min(state.job.ops.len().saturating_sub(1));
                }
                if ui.add_enabled(any, egui::Button::new("Copy").small()).on_hover_text("Make a copy of the selected toolpath, below it").clicked() {
                    let mut copy = state.job.ops[sel].clone();
                    copy.name = format!("{} copy", copy.name);
                    state.job.ops.insert(sel + 1, copy);
                    state.sel = sel + 1;
                }
                if ui.add_enabled(any && sel + 1 < count, egui::Button::new("Dn").small()).on_hover_text("Run the selected toolpath later").clicked() {
                    state.job.ops.swap(sel, sel + 1);
                    state.sel = sel + 1;
                }
                if ui.add_enabled(any && sel > 0, egui::Button::new("Up").small()).on_hover_text("Run the selected toolpath earlier").clicked() {
                    state.job.ops.swap(sel, sel - 1);
                    state.sel = sel - 1;
                }
                if ui.add_enabled(state.history.can_redo(), egui::Button::new("Redo").small()).on_hover_text("Put back the change that was undone (Ctrl+Y)").clicked() {
                    state.undo(true);
                }
                if ui.add_enabled(state.history.can_undo(), egui::Button::new("Undo").small()).on_hover_text("Take back the last change to the job: a toolpath added, deleted or changed, a setting, the drawing, the stock, the post (Ctrl+Z). A hundred steps are kept").clicked() {
                    state.undo(false);
                }
            });
        });
        ui.separator();
        Self::file_row(ui, state);

        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 3.0;
            let weak = ui.visuals().weak_text_color();
            // ---- the tree: machine group, properties, toolpath group, toolpaths ----------
            let g_summary = {
                let g = &state.job.geometry;
                let closed = g.chains.iter().filter(|c| c.closed).count();
                let size = g.bounds().map(|(lo, hi)| format!("{:.1} x {:.1} mm", hi[0] - lo[0], hi[1] - lo[1])).unwrap_or_default();
                format!("{}, {} outline{}, {} hole{}", size, closed, if closed == 1 { "" } else { "s" }, g.holes.len(), if g.holes.len() == 1 { "" } else { "s" })
            };
            let ctx = ui.ctx().clone();
            ctx.data_mut(|d| d.insert_temp(egui::Id::new("cam_waits_for_post"), state.from_program));
            // (the same button at the head of the window the post is chosen in, pressed last time round)
            let post_now = ctx.data_mut(|d| d.remove_temp::<bool>(egui::Id::new("cam_post_now"))).unwrap_or(false);
            if state.from_program {
                // (Some(true): post from the job from here on; Some(false): let the job go)
                let pressed = recreated_box(ui, &state.recreate_notes, state.job.ops.len(), "model", state.changed_since());
                match if post_now { Some(true) } else { pressed } {
                    Some(true) => {
                        state.from_program = false;
                        state.posted = None;
                    }
                    Some(false) => state.forget = true,
                    None => {}
                }
            }
            tree_help(ui);
            let model_info = state.model_info.clone();
            PARAM_MACHINE.store(match (&state.job.wire, &state.job.torch) { (Some(_), _) => 1, (_, Some(_)) => 2, _ => 0 }, std::sync::atomic::Ordering::Relaxed);
            tree_section(ui, &match (&state.job.wire, &state.job.torch) { (Some(_), _) => "Job - Wire EDM".to_string(), (_, Some(t)) => format!("Job - {}", t.kind.name()), _ => "Job - Mill".to_string() });
            ui.scope(|ui| {
                    // ---- the model or drawing the job is made from: what is known of it, found as soon as it is opened ----
                    { let branch_says: String = model_info.as_ref().and_then(|m| m.1.first()).map_or("none".to_string(), |f| f.1.iter().filter(|p| !matches!(p.as_str(), "DRAWING" | "3D MODEL")).cloned().collect::<Vec<_>>().join(", ").to_lowercase()); let branch_title: &str = "Model"; tree_branch(ui, "cam_model", 0.0, Glyph::Cube, branch_title, &branch_says, "What the job is made from, worked out as soon as it is opened: its size, how it is made up, its surface, volume and weight, its holes by size, how much of the stock is cut away, and the features found in it to machine.", |ui| {
                            model_body(ui, model_info.as_ref(), false);
                            ui.add_space(4.0);
                            ui.weak("Weight is for the material under Properties. Templates > Find features, on the toolbar, makes toolpaths for the features found. The same facts are written at the head of the program.");
                        }); }
                    { let branch_says: String = state.job.name.clone(); let branch_title: &str = "Properties"; tree_branch(ui, "cam_props", 0.0, Glyph::Sheet, branch_title, &branch_says, "Settings for the whole job: its name, the safe heights the tool travels at, the material and the units.", |ui| {
                            // (a scale still being dragged is shown, and applied when let go)
                            let was = state.pending_scale.unwrap_or(state.job.scale);
                            let mut new_scale = was;
                            let job = &mut state.job;
                            let dragging = ui.ctx().input(|i| i.pointer.any_down());
                            egui::Grid::new("cam_job").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                param_label(ui, "Name");
                                ui.add(egui::TextEdit::singleline(&mut job.name).desired_width(140.0));
                                ui.end_row();
                                param_label(ui, "Clearance");
                                ui.add(egui::DragValue::new(&mut job.clearance).range(0.5..=500.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("Height above the stock the tool travels at between cuts");
                                ui.end_row();
                                param_label(ui, "Retract");
                                ui.add(egui::DragValue::new(&mut job.retract).range(0.2..=100.0).speed(0.05).max_decimals(2).suffix(" mm")).on_hover_text("Height above the stock where feeding starts");
                                ui.end_row();
                                param_label(ui, "Coolant");
                                ui.checkbox(&mut job.coolant, "M8 / M9");
                                ui.end_row();
                                param_label(ui, "Material");
                                ui.horizontal(|ui| {
                                    let all = bicam::cam::output::MATERIALS;
                                    egui::ComboBox::from_id_salt("cam_material").width(118.0).selected_text(all[job.material.min(all.len() - 1)].name).show_ui(ui, |ui| {
                                        for (k, m) in all.iter().enumerate() {
                                            ui.selectable_value(&mut job.material, k, m.name);
                                        }
                                    })
                                    .response
                                    .on_hover_text("What the part is made of. Suggest, beside each toolpath's spindle speed, works its feeds and speeds out from this");
                                    if ui.small_button("Set all").on_hover_text("Fill in the suggested spindle speed and feeds on every toolpath of this setup").clicked() {
                                        let m = &all[job.material.min(all.len() - 1)];
                                        let top = job.max_rpm;
                                        for op in &mut job.ops {
                                            (op.rpm, op.feed, op.plunge, _) = bicam::cam::output::suggest_with(op, m, top, &feed_rules);
                                        }
                                    }
                                });
                                ui.end_row();
                                param_label(ui, "Spindle limit");
                                ui.add(egui::DragValue::new(&mut job.max_rpm).range(100.0..=100000.0).speed(100.0).max_decimals(0).suffix(" rpm")).on_hover_text("As fast as the machine's spindle turns. Suggested speeds are kept to this");
                                ui.end_row();
                                param_label(ui, "Tool life");
                                ui.horizontal(|ui| {
                                    ui.add(egui::DragValue::new(&mut job.tool_life).range(0.0..=10000.0).speed(1.0).max_decimals(0).suffix(" min")).on_hover_text("How many minutes of cutting you expect from a tool in this material. The setup sheet then says how much of that each tool uses on one part, how many parts it lasts, and flags a tool that would be worn out before the part is done. 0 leaves it out");
                                    if job.tool_life <= 0.0 {
                                        ui.weak("not counted");
                                    }
                                });
                                ui.end_row();
                                param_label(ui, "Curves");
                                ui.checkbox(&mut job.arcs, "As arcs (G2 / G3)").on_hover_text("Where a path is an arc of a circle, write it as one arc instead of many short lines. Programs are shorter and run more smoothly. Turn off for a control that does not take arcs");
                                ui.end_row();
                                param_label(ui, "File units");
                                ui.horizontal(|ui| {
                                    let units = [("mm", 1.0), ("inch", 25.4), ("cm", 10.0), ("m", 1000.0)];
                                    let name = units.iter().find(|u| (u.1 - new_scale).abs() < 1e-9).map_or("custom", |u| u.0);
                                    egui::ComboBox::from_id_salt("cam_units").width(64.0).selected_text(name).show_ui(ui, |ui| {
                                        for (n, k) in units {
                                            ui.selectable_value(&mut new_scale, k, n);
                                        }
                                    })
                                    .response
                                    .on_hover_text("The units the file was drawn in. The drawing and model are resized to millimetres; toolpath depths and feeds are left as they are");
                                    ui.add(egui::DragValue::new(&mut new_scale).range(0.0001..=100000.0).speed(0.01).max_decimals(4).prefix("x ")).on_hover_text("Scale applied to the file's own sizes");
                                });
                                ui.end_row();
                            });
                            // resize once the value is settled, not at every step of a drag
                            if new_scale > 0.0 && (new_scale - was).abs() > 1e-12 {
                                state.pending_scale = Some(new_scale);
                            }
                            if let (Some(to), false) = (state.pending_scale, dragging) {
                                let k = to / state.job.scale;
                                // the drawing as it came in is resized, then placed again
                                if state.job.source.is_none() {
                                    state.job.place();
                                }
                                if let Some(src) = state.job.source.as_mut() {
                                    src.scale(k);
                                }
                                state.job.scale = to;
                                state.pending_scale = None;
                                state.job.place();
                                state.placed();
                            }
                            ui.weak(format!("Drawing: {}", g_summary));
                            for note in &state.job.geometry.notes {
                                ui.weak(note);
                            }
                        }); }
                    // ---- the stock the part is cut from --------------------------------------
                    let dragging = ui.ctx().input(|i| i.pointer.any_down());
                    let before = (state.job.stock, state.job.placement);
                    let has_model = state.job.geometry.model.is_some();
                    let stock_says = match state.job.stock_box {
                        Some((lo, hi)) if state.job.round_stock().is_some() => format!("bar {:.1} dia x {:.1} mm", hi[0] - lo[0], hi[2] - lo[2]),
                        Some((lo, hi)) => format!("{:.1} x {:.1} x {:.1} mm", hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]),
                        None => String::new(),
                    };
                    { let branch_says: String = stock_says.clone(); let branch_title: &str = "Stock"; tree_branch(ui, "cam_stock", 0.0, Glyph::Block, branch_title, &branch_says, "The block or bar the part is cut from. If your stock is bigger than the part, say how much extra there is on each side.", |ui| {
                            let st = &mut state.job.stock;
                            let mm = |ui: &mut egui::Ui, v: &mut f64, tip: &str| {
                                ui.add(egui::DragValue::new(v).range(0.0..=1000.0).speed(0.05).max_decimals(3).suffix(" mm")).on_hover_text(tip);
                            };
                            egui::Grid::new("cam_stock_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                param_label(ui, "Shape");
                                egui::ComboBox::from_id_salt("cam_stock_shape").selected_text(if st.shape == cam::StockShape::Round { "Round bar" } else { "Block" }).show_ui(ui, |ui| {
                                    ui.selectable_value(&mut st.shape, cam::StockShape::Block, "Block");
                                    ui.selectable_value(&mut st.shape, cam::StockShape::Round, "Round bar").on_hover_text("A bar standing upright, big enough to hold the part");
                                });
                                ui.end_row();
                                if !has_model {
                                    param_label(ui, "Part thickness");
                                    mm(ui, &mut st.thickness, "How thick the finished part is. A flat drawing does not say");
                                    ui.end_row();
                                }
                                param_label(ui, "Extra on sides");
                                mm(ui, &mut st.side, "Material beyond the part all round its sides");
                                ui.end_row();
                                param_label(ui, "Extra on top");
                                mm(ui, &mut st.top, "Material above the top of the part, to be faced off");
                                ui.end_row();
                                param_label(ui, "Extra underneath");
                                mm(ui, &mut st.bottom, "Material below the part, to hold it by or cut off later");
                                ui.end_row();
                            });
                        }); }

                    // ---- how the program is written, for the control it runs on -----------------------
                    let post_says = format!("{}{}", state.job.post.control.name(), if state.job.post.inch { ", inches" } else { "" });
                    { let branch_says: String = post_says.clone(); let branch_title: &str = "Post"; tree_branch(ui, "cam_post", 0.0, Glyph::Page, branch_title, &branch_says, "How the program is written for your machine's control. Pick the control first. Change the rest only where your machine differs.", |ui| {
                            use bicam::cam::output::{Control, Home, PostConfig};
                            let p = &mut state.job.post;
                            egui::Grid::new("cam_post_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                param_label(ui, "Control");
                                egui::ComboBox::from_id_salt("cam_control").width(140.0).selected_text(p.control.name()).show_ui(ui, |ui| {
                                    for c in Control::ALL {
                                        if ui.selectable_label(p.control == c, c.name()).clicked() {
                                            // choosing a control sets everything below to what it usually wants
                                            let inch = p.inch;
                                            *p = PostConfig::preset(c);
                                            p.inch = inch;
                                        }
                                    }
                                })
                                .response
                                .on_hover_text("The kind of control the program is for. Choosing one sets the options below to what it usually wants; change any that your machine differs in");
                                ui.end_row();
                                param_label(ui, "Units");
                                ui.horizontal(|ui| {
                                    ui.selectable_value(&mut p.inch, false, "mm");
                                    ui.selectable_value(&mut p.inch, true, "inch").on_hover_text("Write the program in inches (G20). The job itself is still set up in millimetres");
                                });
                                ui.end_row();
                                param_label(ui, "Program number");
                                ui.checkbox(&mut p.program_number, "% and O number").on_hover_text("Begin and end with % and head the program with its O number. Off for LinuxCNC, where O words mean something else, and for Grbl");
                                ui.end_row();
                                param_label(ui, "Line numbers");
                                ui.checkbox(&mut p.line_numbers, "N10, N20 ...");
                                ui.end_row();
                                param_label(ui, "Sub-programs");
                                ui.checkbox(&mut p.subs, "Repeated passes (M98)").on_hover_text("Where the same moves are cut more than once, as a contour or a pocket is at each depth, write them once as a sub-program after the end of the main program and call it each time with M98. A much shorter program for a control short of memory, and one place to edit. For Fanuc, Haas and Mach controls; the viewer and simulation follow the calls");
                                ui.end_row();
                                param_label(ui, "Information");
                                ui.checkbox(&mut p.info, "Model and toolpath remarks").on_hover_text("Write remarks into the program that say what it was made from: the model or drawing and its size, the stock and its material, the setup, what holds the stock, and above each toolpath its tool, depth, steps, speed and feeds. Anyone reading the program can see them, and the Toolpaths panel reads them back when the program is opened. The control takes no notice of them. They go with Comments: with that off, no remarks are written at all");
                                ui.end_row();
                                param_label(ui, "Comments");
                                ui.checkbox(&mut p.comments, "Tool list and names").on_hover_text("Keep the tool list and the name of each toolpath as comments. Without the tool list, the viewer has to guess the tools' sizes");
                                ui.end_row();
                                param_label(ui, "Drilling");
                                ui.checkbox(&mut p.cycles, "Use cycles (G81, G83, G84)").on_hover_text("Off, every hole is written out move by move, for a control with no drilling cycles");
                                ui.end_row();
                                param_label(ui, "Tool change");
                                ui.checkbox(&mut p.tool_changer, "Automatic (T.. M6)").on_hover_text("Off, the program stops the spindle and waits (M0) at each change, for you to change the tool by hand");
                                ui.end_row();
                                param_label(ui, "Next tool");
                                ui.add_enabled(p.tool_changer, egui::Checkbox::new(&mut p.next_tool, "Call it up after each change")).on_hover_text("After each tool change the program calls the next tool by its T number alone, with no M6: the changer brings it to the ready position while this tool cuts, so the next change takes no waiting. After the last tool, the first tool of the program is made ready for the next part. For a machine with a side-mount or arm changer; leave off for a carousel that changes straight to the tool, or a control that changes tools on T alone").on_disabled_hover_text("Needs an automatic tool change");
                                ui.end_row();
                                param_label(ui, "Tool length");
                                ui.checkbox(&mut p.length_offset, "Call offsets (G43 H..)").on_hover_text("Off for a control that does not store tool lengths: touch each tool off at its change");
                                ui.end_row();
                                param_label(ui, "Going home");
                                egui::ComboBox::from_id_salt("cam_home")
                                    .width(140.0)
                                    .selected_text(match p.home {
                                        Home::G28 => "G91 G28 Z0",
                                        Home::G53 => "G53 G0 Z0",
                                        Home::Stay => "Stay at clearance",
                                    })
                                    .show_ui(ui, |ui| {
                                        ui.selectable_value(&mut p.home, Home::G28, "G91 G28 Z0").on_hover_text("Through the reference point");
                                        ui.selectable_value(&mut p.home, Home::G53, "G53 G0 Z0").on_hover_text("Straight to machine zero");
                                        ui.selectable_value(&mut p.home, Home::Stay, "Stay at clearance").on_hover_text("Do not send Z home at tool changes or the end");
                                    });
                                ui.end_row();
                            });
                            // ---- the post as the user writes it themselves ----------------------------
                            use bicam::cam::output::{NumberStyle, PostEdit};
                            let e = &mut state.job.post_edit;
                            let edited = *e != PostEdit::default();
                            egui::CollapsingHeader::new(if edited { "Customise  (changed)" } else { "Customise" }).id_salt("cam_post_edit").show(ui, |ui| {
                                let lines = |ui: &mut egui::Ui, label: &str, text: &mut String, rows: usize, hint: &str, tip: &str| {
                                    ui.label(label);
                                    ui.add(egui::TextEdit::multiline(text).desired_rows(rows).desired_width(f32::INFINITY).font(egui::TextStyle::Monospace).hint_text(hint)).on_hover_text(tip);
                                };
                                lines(ui, "At the start", &mut e.start, 2, "G17 G40 G49 G80", "Lines put at the top of the program, before its first move: a safety line, a work offset, whatever your machine wants there");
                                lines(ui, "At the end", &mut e.end, 2, "G53 G0 Y0.", "Lines put at the end, just before the code that ends the program: parking the table, switching things off");
                                lines(ui, "Tool change", &mut e.tool_change, 2, "T{t} M6", "What a tool change is written as, on as many lines as it needs. {t} is the tool's number. Left empty, the control's own (T.. M6, or a stop for a change by hand)");
                                egui::Grid::new("cam_post_edit_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                    let code = |ui: &mut egui::Ui, label: &str, text: &mut String, tip: &str| {
                                        ui.label(label);
                                        ui.add(egui::TextEdit::singleline(text).desired_width(70.0).font(egui::TextStyle::Monospace).hint_text("none")).on_hover_text(tip);
                                        ui.end_row();
                                    };
                                    code(ui, "Coolant on", &mut e.coolant_on, "The code for coolant on: M8 for flood, M7 for mist. Empty leaves it out");
                                    code(ui, "Coolant off", &mut e.coolant_off, "The code for coolant off. Empty leaves it out");
                                    code(ui, "Program end", &mut e.end_code, "The code that ends the program: M30, or M2 on some controls");
                                    param_label(ui, "Numbers");
                                    ui.horizontal(|ui| {
                                        egui::ComboBox::from_id_salt("cam_post_number").width(60.0).selected_text(match e.number { NumberStyle::Point => "1.", NumberStyle::Zero => "1.0", NumberStyle::Bare => "1" }).show_ui(ui, |ui| {
                                            ui.selectable_value(&mut e.number, NumberStyle::Point, "1.").on_hover_text("A point always, no zeros after it");
                                            ui.selectable_value(&mut e.number, NumberStyle::Zero, "1.0").on_hover_text("At least one figure after the point");
                                            ui.selectable_value(&mut e.number, NumberStyle::Bare, "1").on_hover_text("No point on a whole number. Take care: some controls read 1 as a thousandth");
                                        });
                                        ui.add(egui::DragValue::new(&mut e.decimals).range(1..=6).suffix(" places")).on_hover_text("How many figures after the point, at most");
                                    });
                                    ui.end_row();
                                    param_label(ui, "Codes");
                                    ui.checkbox(&mut e.two_digit, "G00, G01, M03").on_hover_text("Write the single-figure codes with a leading nought");
                                    ui.end_row();
                                    param_label(ui, "Spaces");
                                    ui.checkbox(&mut e.no_spaces, "None between words").on_hover_text("G1X10.Y5. instead of G1 X10. Y5.: for a control short of memory");
                                    ui.end_row();
                                    param_label(ui, "Comments");
                                    ui.checkbox(&mut e.semicolons, "; instead of ( )").on_hover_text("Write comments after a semicolon, as Grbl and most 3D printer firmware want them");
                                    ui.end_row();
                                    param_label(ui, "Arcs");
                                    ui.checkbox(&mut e.arcs_as_r, "By radius (R)").on_hover_text("Give an arc its radius instead of its centre (I, J). A full circle keeps its centre, since a radius cannot say which circle");
                                    ui.end_row();
                                    param_label(ui, "Line numbers");
                                    ui.horizontal(|ui| {
                                        ui.add(egui::DragValue::new(&mut e.n_start).range(1..=99999).prefix("from N")).on_hover_text("The first line number, when Line numbers is ticked above");
                                        ui.add(egui::DragValue::new(&mut e.n_step).range(1..=1000).prefix("by ")).on_hover_text("The step from one to the next");
                                    });
                                    ui.end_row();
                                    param_label(ui, "File ending");
                                    ui.add(egui::TextEdit::singleline(&mut e.extension).desired_width(70.0).hint_text("as usual")).on_hover_text("The ending Save NC gives the file: nc, tap, mpf... Empty for the control's usual one");
                                    ui.end_row();
                                });
                                param_label(ui, "Find and replace");
                                let mut gone = None;
                                for (k, (find, with)) in e.replace.iter_mut().enumerate() {
                                    ui.horizontal(|ui| {
                                        ui.add(egui::TextEdit::singleline(find).desired_width(110.0).font(egui::TextStyle::Monospace).hint_text("find"));
                                        ui.label("->");
                                        ui.add(egui::TextEdit::singleline(with).desired_width(110.0).font(egui::TextStyle::Monospace).hint_text("put"));
                                        if ui.small_button("x").on_hover_text("Remove this rule").clicked() {
                                            gone = Some(k);
                                        }
                                    });
                                }
                                if let Some(k) = gone {
                                    e.replace.remove(k);
                                }
                                ui.horizontal(|ui| {
                                    if ui.small_button("Add a rule").on_hover_text("Wherever the text on the left is found in a finished line of the program, the text on the right is put in its place. For anything the settings above do not reach").clicked() {
                                        e.replace.push((String::new(), String::new()));
                                    }
                                    if edited && ui.small_button("Undo all of this").on_hover_text("Put everything under Customise back as it started").clicked() {
                                        *e = PostEdit::default();
                                    }
                                });
                                ui.separator();
                                // ---- posts kept by name, for other jobs ---------------------------------
                                ui.horizontal(|ui| {
                                    ui.add(egui::TextEdit::singleline(&mut state.post_name).desired_width(120.0).hint_text("name this post"));
                                    if ui.add_enabled(!state.post_name.trim().is_empty(), egui::Button::new("Keep").small()).on_hover_text("Keep this post, with every setting above and under Customise, under this name, to use on other jobs. A name already used is replaced").clicked() {
                                        state.post_cmd = Some((0, state.post_name.clone()));
                                    }
                                });
                                for name in &kept_posts {
                                    ui.horizontal(|ui| {
                                        if ui.small_button("Use").on_hover_text("Set this job's post to this one").clicked() {
                                            state.post_cmd = Some((1, name.clone()));
                                        }
                                        if ui.small_button("x").on_hover_text("Forget this post").clicked() {
                                            state.post_cmd = Some((2, name.clone()));
                                        }
                                        ui.label(name);
                                    });
                                }
                                if kept_posts.is_empty() {
                                    ui.weak("No posts kept yet. A kept post is there for every job, between sessions.");
                                }
                            });
                        }); }

                    // ---- feeds set from what each move cuts ------------------------------------------
                    let secs = |s: f64| if s >= 60.0 { format!("{} min {:02} s", (s / 60.0) as u64, (s % 60.0) as u64) } else { format!("{:.0} s", s) };
                    let feeds_say = match (state.job.feed_opt.on, state.feed_gain) {
                        (false, _) => "off".to_string(),
                        (true, Some(g)) if g.before > 0.0 => format!("cutting {} instead of {}", secs(g.after), secs(g.before)),
                        (true, _) => "on".to_string(),
                    };
                    if let Some(t) = state.job.torch.as_mut() {
                        { let branch_says: String = format!("kerf {} mm, {:.0} mm/min", cam::num(t.kerf).trim_end_matches('.'), t.feed); let branch_title: &str = t.kind.name(); tree_branch(ui, "cam_torch_def", 0.0, Glyph::Beam, branch_title, &branch_says, "The cutting head: how wide its cut is, how fast it travels, and how it starts and stops.", |ui| {
                                egui::Grid::new("cam_torch_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                    param_label(ui, "Kerf");
                                    ui.add(egui::DragValue::new(&mut t.kerf).range(0.0..=20.0).speed(0.01).max_decimals(3).suffix(" mm")).on_hover_text("The width of the cut. Half of it is allowed for, so the part comes out to size: cut a test square and measure it");
                                    ui.end_row();
                                    param_label(ui, "Allowed for");
                                    ui.horizontal(|ui| {
                                        ui.selectable_value(&mut t.comp_control, false, "In the program").on_hover_text("The path is moved half the kerf into the scrap. Works on every control. Good to a few hundredths of a millimetre");
                                        ui.selectable_value(&mut t.comp_control, true, "By the control").on_hover_text("The outline itself is programmed, with G41 and offset D1, which you set to half the kerf at the machine. Not for Grbl, which has no such thing");
                                    });
                                    ui.end_row();
                                    param_label(ui, "Feed");
                                    ui.add(egui::DragValue::new(&mut t.feed).range(1.0..=100000.0).speed(10.0).max_decimals(0).suffix(" mm/min"));
                                    ui.end_row();
                                    param_label(ui, "Start / stop");
                                    ui.horizontal(|ui| {
                                        ui.add(egui::TextEdit::singleline(&mut t.on).desired_width(75.0)).on_hover_text("The code that starts the cut: M3 on most plasma and waterjet tables, M3 or M4 with a power (S) for a laser");
                                        ui.add(egui::TextEdit::singleline(&mut t.off).desired_width(45.0)).on_hover_text("The code that stops it");
                                    });
                                    ui.end_row();
                                    param_label(ui, "Pierce wait");
                                    ui.add(egui::DragValue::new(&mut t.pierce).range(0.0..=60.0).speed(0.05).max_decimals(2).suffix(" s")).on_hover_text("How long to wait after starting, for the cut to break through, before moving off");
                                    ui.end_row();
                                    param_label(ui, "Height");
                                    ui.checkbox(&mut t.use_z, "Set by the program").on_hover_text("Move Z to a height above the sheet to pierce and another to cut. Leave off for a machine with its own height control, or with none");
                                    ui.end_row();
                                    if t.use_z {
                                        ui.label("");
                                        ui.horizontal(|ui| {
                                            ui.add(egui::DragValue::new(&mut t.pierce_height).range(0.0..=100.0).speed(0.05).max_decimals(2).prefix("pierce ").suffix(" mm"));
                                            ui.add(egui::DragValue::new(&mut t.cut_height).range(0.0..=100.0).speed(0.05).max_decimals(2).prefix("cut ").suffix(" mm"));
                                        });
                                        ui.end_row();
                                    }
                                    param_label(ui, "Lead-in");
                                    ui.add(egui::DragValue::new(&mut t.lead).range(0.0..=200.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("How far from the outline, in the scrap, each cut is pierced, where the toolpath does not give its own");
                                    ui.end_row();
                                    param_label(ui, "Overcut");
                                    ui.add(egui::DragValue::new(&mut t.overcut).range(0.0..=50.0).speed(0.05).max_decimals(2).suffix(" mm")).on_hover_text("How far past its start a closed cut carries on, so the piece parts cleanly");
                                    ui.end_row();
                                });
                                ui.weak("Holes and slits are cut before parts. Power, gas, pressure and abrasive are set at the machine.");
                            }); }
                    }
                    if let Some(w) = state.job.wire.as_mut() {
                        { let branch_says: String = format!("{} mm, gap {} mm", cam::num(w.wire_dia).trim_end_matches('.'), cam::num(w.gap).trim_end_matches('.')); let branch_title: &str = "Wire"; tree_branch(ui, "cam_wire_def", 0.0, Glyph::Beam, branch_title, &branch_says, "The wire: its diameter, the spark gap, and how its offset is allowed for.", |ui| {
                                egui::Grid::new("cam_wire_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                    param_label(ui, "Wire diameter");
                                    ui.add(egui::DragValue::new(&mut w.wire_dia).range(0.02..=0.5).speed(0.005).max_decimals(3).suffix(" mm"));
                                    ui.end_row();
                                    param_label(ui, "Spark gap");
                                    ui.add(egui::DragValue::new(&mut w.gap).range(0.0..=0.5).speed(0.001).max_decimals(3).suffix(" mm")).on_hover_text("How far the cut stands off the wire on the last pass, each side. With half the wire it makes the last pass's offset");
                                    ui.end_row();
                                    param_label(ui, "Feed");
                                    ui.horizontal(|ui| {
                                        ui.add(egui::DragValue::new(&mut w.feed).range(0.01..=1000.0).speed(0.1).max_decimals(2).prefix("rough ").suffix(" mm/min")).on_hover_text("The feed written on the rough cut. Most machines take it as a limit and let the generator set the real speed");
                                        ui.add(egui::DragValue::new(&mut w.skim_feed).range(0.01..=1000.0).speed(0.1).max_decimals(2).prefix("skim ")).on_hover_text("The feed written on skim cuts, mm/min");
                                    });
                                    ui.end_row();
                                    param_label(ui, "First offset");
                                    ui.add(egui::DragValue::new(&mut w.first_offset).range(1..=900).prefix("D")).on_hover_text("The offset number the first pass uses. Each pass after takes the next");
                                    ui.end_row();
                                    param_label(ui, "Thread / cut");
                                    ui.horizontal(|ui| {
                                        ui.add(egui::TextEdit::singleline(&mut w.thread).desired_width(55.0)).on_hover_text("The code that threads the wire. M20 on many machines, M60 on a Fanuc");
                                        ui.add(egui::TextEdit::singleline(&mut w.cut).desired_width(55.0)).on_hover_text("The code that cuts the wire. M21 on many machines, M50 on a Fanuc");
                                    });
                                    ui.end_row();
                                    param_label(ui, "Stop for the slug");
                                    ui.add(egui::TextEdit::singleline(&mut w.stop).desired_width(55.0)).on_hover_text("The code that stops the program before a tab is cut, for the slug to be secured");
                                    ui.end_row();
                                    param_label(ui, "Taper angle word");
                                    ui.add(egui::TextEdit::singleline(&mut w.taper_word).desired_width(30.0)).on_hover_text("The letter a taper's angle is written with, after G51 (wire leans left of the way it goes) or G52 (right). A on most machines, T on a Fanuc");
                                    ui.end_row();
                                    ui.label("4-axis U V");
                                    ui.horizontal(|ui| {
                                        ui.selectable_value(&mut w.uv_absolute, false, "From X Y").on_hover_text("U and V say how far the top of the wire is from the bottom: what most machines want");
                                        ui.selectable_value(&mut w.uv_absolute, true, "Where the top is").on_hover_text("U and V are the place of the top of the wire, in the same coordinates as X and Y");
                                    });
                                    ui.end_row();
                                    param_label(ui, "Step aside");
                                    ui.add(egui::DragValue::new(&mut w.nick).range(0.05..=10.0).speed(0.01).max_decimals(2).suffix(" mm")).on_hover_text("At the end of a pass that stops at a tab the wire steps this far into the scrap to cancel its offset, before it comes back the other way");
                                    ui.end_row();
                                });
                                ui.weak("The program follows the true outline: set the offsets written at its top in the control. Generator settings are not written.");
                            }); }
                    }
                    { let branch_says: String = feeds_say.clone(); let branch_title: &str = "Feed optimisation"; tree_branch(ui, "cam_feed_opt", 0.0, Glyph::Gauge, branch_title, &branch_says, "Lets BiCAM slow down heavy cuts and speed up light ones. Nothing changes unless you tick the box.", |ui| {
                            let f = &mut state.job.feed_opt;
                            egui::Grid::new("cam_feed_opt_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                param_label(ui, "Feeds");
                                ui.checkbox(&mut f.on, "Set from what each move cuts").on_hover_text("The program is run against the stock and the material every move takes off is measured. Each cutting move is then fed to suit: slower where the cut is heavier than that tool's usual, faster where it is lighter, and fastest where the tool is in the air. The moves themselves are not changed, and plunges keep their own feed");
                                ui.end_row();
                                if f.on {
                                    let mut pct = (f.slowest * 100.0, f.fastest * 100.0);
                                    param_label(ui, "No slower than");
                                    if ui.add(egui::DragValue::new(&mut pct.0).range(10.0..=100.0).speed(1.0).max_decimals(0).suffix(" %")).on_hover_text("The least a feed may become, as a share of what the toolpath asks for: for the heaviest cuts, such as the full-width first pass of a pocket").changed() {
                                        f.slowest = pct.0 / 100.0;
                                    }
                                    ui.end_row();
                                    param_label(ui, "No faster than");
                                    if ui.add(egui::DragValue::new(&mut pct.1).range(100.0..=500.0).speed(1.0).max_decimals(0).suffix(" %")).on_hover_text("The most a feed may become: for light cuts, and for moves through air. Keep it within what the machine follows accurately").changed() {
                                        f.fastest = pct.1 / 100.0;
                                    }
                                    ui.end_row();
                                }
                            });
                            if let (true, Some(g)) = (f.on, state.feed_gain) {
                                ui.weak(format!("{} lines given a feed of their own. Time is for the cutting moves across only, without plunges and rapids.", g.changed));
                            }
                            ui.weak("For 3-axis toolpaths cut from above. It needs the stock to be set truly: the cuts are measured against it.");
                        }); }

                    // ---- collisions: everything found, in one place ---------------------------------
                    let n_hits = state.scan.hits.len();
                    let collide_says = if !state.job.collide.on { "not looked for".to_string() } else if n_hits == 0 && !state.scan.avoided.is_empty() { format!("none found, {} avoided", state.scan.avoided.len()) } else if n_hits == 0 { "none found".to_string() } else { format!("{} FOUND", n_hits) };
                    { let branch_says: String = collide_says.clone(); let branch_title: &str = "Collisions"; tree_branch(ui, "cam_collide", 0.0, if n_hits > 0 { Glyph::Alert } else { Glyph::Shield }, branch_title, &branch_says, "Everything that would run into something, found by following the program move by move: the cutter, its shank and its holder against the stock, the part and whatever holds it, and the machine itself.", |ui| {
                            collisions_body(ui, &mut state.job.collide, &state.scan, &mut state.show_hit, &mut state.look_at);
                        }); }

                    // ---- the machine the job runs on ------------------------------------------------
                    let machine_says = if state.job.machine.on { format!("{:.0} x {:.0} x {:.0} mm travel", state.job.machine.travel[0], state.job.machine.travel[1], state.job.machine.travel[2]) } else { "not checked".to_string() };
                    { let branch_says: String = machine_says.clone(); let branch_title: &str = "Machine"; tree_branch(ui, "cam_machine_def", 0.0, Glyph::Machine, branch_title, &branch_says, "The size and shape of your machine. Turn the checks on to be warned when a move goes past its travel or something would collide.", |ui| {
                            let stock = state.job.stock_box;
                            let mut rotary_now = state.job.rotary;
                            let m = &mut state.job.machine;
                            ui.horizontal(|ui| {
                                use bicam::cam::RotaryAxes;
                                param_label(ui, "Rotary axes");
                                let name = |r: RotaryAxes| match r {
                                    RotaryAxes::None => "None (3-axis)",
                                    RotaryAxes::Four => "4-axis: A",
                                    RotaryAxes::Five => "5-axis: A and C",
                                };
                                egui::ComboBox::from_id_salt("cam_rotary").width(130.0).selected_text(name(rotary_now)).show_ui(ui, |ui| {
                                    ui.selectable_value(&mut rotary_now, RotaryAxes::None, name(RotaryAxes::None));
                                    ui.selectable_value(&mut rotary_now, RotaryAxes::Four, name(RotaryAxes::Four)).on_hover_text("A rotary table or indexer turning the part about X. The axis must run through Y0 Z0: place the part with Z0 at its middle. The program's coordinates turn with the part");
                                    ui.selectable_value(&mut rotary_now, RotaryAxes::Five, name(RotaryAxes::Five)).on_hover_text("A machine with A and C and tool centre point control (G43.4). Coordinates stay on the part and the control does the rest, so it does not matter where on the table the part is");
                                });
                            });
                            ui.checkbox(&mut m.on, "Check the job against this machine").on_hover_text("Draw the machine's table and travel in the viewer, and report any toolpath that goes beyond them");
                            ui.add_enabled_ui(m.on, |ui| {
                                egui::Grid::new("cam_machine_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                    param_label(ui, "Size");
                                    egui::ComboBox::from_id_salt("cam_machine_size").width(150.0).selected_text("Choose a size").show_ui(ui, |ui| {
                                        for (name, t) in [("Small: 300 x 200 x 200", [300.0, 200.0, 200.0]), ("Medium: 760 x 400 x 500", [760.0, 400.0, 500.0]), ("Large: 1270 x 660 x 630", [1270.0, 660.0, 630.0])] {
                                            if ui.selectable_label(m.travel == t, name).clicked() {
                                                m.travel = t;
                                            }
                                        }
                                    });
                                    ui.end_row();
                                    param_label(ui, "Travel");
                                    ui.horizontal(|ui| {
                                        for (k, p) in ["X ", "Y ", "Z "].iter().enumerate() {
                                            ui.add(egui::DragValue::new(&mut m.travel[k]).range(10.0..=20000.0).speed(1.0).max_decimals(0).prefix(*p)).on_hover_text("How far this axis moves, mm");
                                        }
                                    });
                                    ui.end_row();
                                    param_label(ui, "Stock corner at");
                                    ui.horizontal(|ui| {
                                        ui.add(egui::DragValue::new(&mut m.stock_at[0]).speed(1.0).max_decimals(1).prefix("X ")).on_hover_text("Where the stock's front left corner is, measured from the front left of the travel");
                                        ui.add(egui::DragValue::new(&mut m.stock_at[1]).speed(1.0).max_decimals(1).prefix("Y "));
                                        if ui.small_button("Centre").on_hover_text("Put the stock in the middle of the table").clicked() {
                                            if let Some((lo, hi)) = stock {
                                                m.stock_at = [(m.travel[0] - (hi[0] - lo[0])) / 2.0, (m.travel[1] - (hi[1] - lo[1])) / 2.0];
                                            }
                                        }
                                    });
                                    ui.end_row();
                                    param_label(ui, "Raised by");
                                    ui.add(egui::DragValue::new(&mut m.raise).range(0.0..=2000.0).speed(0.5).max_decimals(1).suffix(" mm")).on_hover_text("How far the underside of the stock is above the table: the height of the vice or parallels it sits on");
                                    ui.end_row();
                                });
                            });
                            ui.add_enabled_ui(m.on, |ui| {
                                egui::Grid::new("cam_fixture_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                    param_label(ui, "Table");
                                    ui.horizontal(|ui| {
                                        ui.add(egui::DragValue::new(&mut m.table[0]).range(0.0..=20000.0).speed(1.0).max_decimals(0).prefix("X ")).on_hover_text("The table's own length, where it is longer than the X travel. 0 draws it the size of the travel");
                                        ui.add(egui::DragValue::new(&mut m.table[1]).range(0.0..=20000.0).speed(1.0).max_decimals(0).prefix("Y ")).on_hover_text("The table's own width. 0 draws it the size of the travel");
                                        if m.table == [0.0, 0.0] {
                                            ui.weak("as the travel");
                                        }
                                    });
                                    ui.end_row();
                                    param_label(ui, "Held in");
                                    ui.checkbox(&mut m.vice, "A vice").on_hover_text("The stock is held in a vice, a jaw in front of it and one behind, clamping across Y. The jaws are drawn, and the tool, its holder and the spindle head are kept out of them");
                                    ui.end_row();
                                    if m.vice {
                                        param_label(ui, "Jaws");
                                        ui.horizontal(|ui| {
                                            ui.add(egui::DragValue::new(&mut m.jaw[0]).range(10.0..=2000.0).speed(1.0).max_decimals(0).prefix("wide ")).on_hover_text("Width of the jaws, along X, mm. They are centred on the stock");
                                            ui.add(egui::DragValue::new(&mut m.jaw[1]).range(5.0..=500.0).speed(0.5).max_decimals(1).prefix("high ")).on_hover_text("Height of the jaws, mm");
                                            ui.add(egui::DragValue::new(&mut m.jaw[2]).range(5.0..=500.0).speed(0.5).max_decimals(1).prefix("thick ")).on_hover_text("Thickness of each jaw, across Y, mm");
                                        });
                                        ui.end_row();
                                        param_label(ui, "Grips");
                                        ui.add(egui::DragValue::new(&mut m.grip).range(0.0..=1000.0).speed(0.5).max_decimals(1).suffix(" mm")).on_hover_text("How far up the sides of the stock the jaws stand, from its underside. A cut round the outside that goes lower than this runs into them");
                                        ui.end_row();
                                    }
                                    param_label(ui, "Tool change");
                                    ui.add(egui::DragValue::new(&mut m.change_gap).range(0.0..=1000.0).speed(1.0).max_decimals(0).prefix("room ").suffix(" mm")).on_hover_text("How far above the work, the vice and the clamps a tool's tip must be with Z at the top of its travel, for the changer to swing. Checked for every tool when the spindle head is modelled");
                                    ui.end_row();
                                });
                                ui.checkbox(&mut m.head_on, "Spindle head").on_hover_text("Model the machine's spindle head. It is drawn above the tool as the simulation runs, and the program is checked for the holder, the spindle nose or the head running into a clamp or the stock, and for tools too short to reach or too long to lift clear. Upright tools only: moves with the part or tool tilted are not checked");
                                if m.head_on {
                                    egui::Grid::new("cam_head_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                        param_label(ui, "Spindle nose");
                                        ui.horizontal(|ui| {
                                            ui.add(egui::DragValue::new(&mut m.nose_dia).range(10.0..=600.0).speed(0.5).max_decimals(1).prefix("dia ").suffix(" mm")).on_hover_text("Diameter of the spindle nose, the round part the holder goes up into");
                                            ui.add(egui::DragValue::new(&mut m.nose_len).range(0.0..=600.0).speed(0.5).max_decimals(1).prefix("long ").suffix(" mm")).on_hover_text("How far the nose stands below the head casting");
                                        });
                                        ui.end_row();
                                        param_label(ui, "Head");
                                        ui.horizontal(|ui| {
                                            ui.add(egui::DragValue::new(&mut m.head[0]).range(20.0..=3000.0).speed(1.0).max_decimals(0).prefix("wide ").suffix(" mm")).on_hover_text("Width of the head casting, left to right");
                                            ui.add(egui::DragValue::new(&mut m.head[1]).range(20.0..=3000.0).speed(1.0).max_decimals(0).prefix("deep ").suffix(" mm")).on_hover_text("How far the head casting goes back towards the column, from 20 mm in front of the nose");
                                        });
                                        ui.end_row();
                                        param_label(ui, "Nose to table");
                                        ui.add(egui::DragValue::new(&mut m.nose_min).range(0.0..=2000.0).speed(0.5).max_decimals(1).suffix(" mm")).on_hover_text("The gap between the spindle nose and the table with Z at the bottom of its travel. It is in the machine's handbook. The Z travel is then measured at the nose, so each tool's length counts");
                                        ui.end_row();
                                        param_label(ui, "Tool length");
                                        ui.add(egui::DragValue::new(&mut m.tool_len).range(1.0..=1000.0).speed(0.5).max_decimals(1).suffix(" mm")).on_hover_text("From the tip to the spindle nose, for a tool whose own length is not given. A tool's length is its Sticks out plus its Holder length, in the toolpath's Tool settings or from the library");
                                        ui.end_row();
                                    });
                                }
                            });
                            {
                                let mo = &mut m.motion;
                                ui.checkbox(&mut mo.on, "Time with acceleration").on_hover_text("Work the run time out the way the machine really moves: every move speeds up and slows down, corners are slowed for, and rapids go at this machine's rate. Without it each move is timed at its full feed from end to end, which is too quick for work made of many short moves. It changes the times shown, the playback and the setup sheet, not the program");
                                if mo.on {
                                    egui::Grid::new("cam_motion_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                        param_label(ui, "Acceleration");
                                        ui.horizontal(|ui| {
                                            ui.add(egui::DragValue::new(&mut mo.accel).range(10.0..=100000.0).speed(10.0).max_decimals(0).suffix(" mm/s²")).on_hover_text("How hard the axes accelerate. About 500 for a small router or hobby mill, 2000 to 5000 for a machining centre (9810 is 1 g)");
                                            ui.weak(format!("{:.2} g", mo.accel / 9810.0));
                                        });
                                        ui.end_row();
                                        param_label(ui, "Rapid rate");
                                        ui.add(egui::DragValue::new(&mut mo.rapid).range(100.0..=200000.0).speed(100.0).max_decimals(0).suffix(" mm/min")).on_hover_text("How fast the machine moves at G0");
                                        ui.end_row();
                                        param_label(ui, "Corner rounding");
                                        ui.add(egui::DragValue::new(&mut mo.corner).range(0.001..=5.0).speed(0.005).max_decimals(3).suffix(" mm")).on_hover_text("How far the control lets the path cut a corner so as not to stop at it. Bigger is quicker through corners and curves. 0.01 to 0.05 for finishing, more for roughing modes");
                                        ui.end_row();
                                    });
                                }
                            }
                            ui.weak(if m.head_on { "The Z travel is measured at the spindle nose, with each tool's length. X and Y are where the tool's tip can go." } else { "The travel is taken as where the tip of the tool can go: tool length is not taken off the Z travel." });
                            ui.add_space(4.0);
                            // ---- what the machine measured, read back --------------------------------
                            ui.horizontal(|ui| {
                                param_label(ui, "Tool offsets");
                                if ui.small_button("Read from a file...").on_hover_text("Read the tools' offsets as the machine has them, from a file it has written out: the program a Fanuc or Haas punches (G10 L10 P.. R..), or a LinuxCNC tool table. Each tool's measured length is then used by the spindle head check, and each cutter's measured diameter is shown against the job's").clicked() {
                                    state.file_cmd = Some(4);
                                }
                                if !state.job.measured.is_empty() && ui.small_button("Forget").on_hover_text("Drop the measurements: the job goes back to the lengths given with its tools").clicked() {
                                    state.job.measured.clear();
                                }
                            });
                            if !state.job.measured.is_empty() {
                                let said = state.job.measured_report();
                                for line in &said {
                                    ui.weak(line);
                                }
                                if said.iter().any(|l| l.contains("against")) && ui.small_button("Use the measured diameters").on_hover_text("Give each toolpath the diameter its cutter really measures, so the paths are worked out for the tool as it is. A toolpath that leaves the tool's radius to the control (G41) should not be changed this way as well").clicked() {
                                    state.job.use_measured_diameters();
                                }
                            }
                            egui::Grid::new("cam_setter_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                let st = &mut state.job.setter;
                                param_label(ui, "Tool setter: length");
                                ui.add(egui::TextEdit::singleline(&mut st.length).desired_width(160.0)).on_hover_text("The line that measures a tool's length on the table's tool setter and sets its offset, from the setter's handbook. {t} is replaced by the tool's number");
                                ui.end_row();
                                ui.label("diameter");
                                ui.add(egui::TextEdit::singleline(&mut st.diameter).desired_width(160.0)).on_hover_text("The line that measures a milling cutter's diameter. {t} is replaced by the tool's number and {d} by its diameter");
                                ui.end_row();
                                ui.label("broken tool");
                                ui.add(egui::TextEdit::singleline(&mut st.broken).desired_width(160.0)).on_hover_text("The line that checks a tool against its offset and stops if it is broken. {t} is replaced by the tool's number and {h} by how far out it may be");
                                ui.end_row();
                            });
                            state.job.rotary = rotary_now;
                        }); }

                    // ---- setups: each a way the part sits, with its own toolpaths ---------------
                    enum SetupAct {
                        Take(usize),
                        /// A new setup on this work offset.
                        Add(u32),
                        Remove(usize),
                    }
                    let mut act: Option<SetupAct> = None;
                    state.job.store_setup();
                    ui.add_space(6.0);
                    // ---- one tab for each work offset in use, side by side, then All, then a new one ----
                    let show_id = egui::Id::new("cam_offsets_tab_all");
                    let mut show_all = ctx.data_mut(|d| d.get_persisted::<bool>(show_id).unwrap_or(false));
                    let wcs_now = state.job.wcs;
                    let free = state.job.free_offset();
                    ui.label(RichText::new("WORK OFFSETS").small().strong().color(weak));
                    let in_use: Vec<(u32, usize)> = (54..=59).filter_map(|w| state.job.setups.iter().position(|s| s.wcs == w).map(|k| (w, k))).collect();
                    ui.horizontal_wrapped(|ui| {
                        ui.spacing_mut().item_spacing = egui::vec2(3.0, 3.0);
                        for (w, first) in &in_use {
                            let colour = offset_colour(*w);
                            let on = !show_all && *w == wcs_now;
                            let text = RichText::new(format!("G{}", w)).strong().color(if on { egui::Color32::from_rgb(16, 22, 32) } else { colour });
                            let n = state.job.setups.iter().filter(|s| s.wcs == *w).count();
                            if ui.add(egui::Button::new(text).fill(if on { colour } else { colour.gamma_multiply(0.14) }).min_size(egui::vec2(46.0, 24.0))).on_hover_text(format!("Work offset G{}: {} setup{}. Click to show it and work on it", w, n, if n == 1 { "" } else { "s" })).clicked() {
                                show_all = false;
                                if *w != wcs_now {
                                    act = Some(SetupAct::Take(*first));
                                }
                            }
                        }
                        let text = RichText::new("All").strong();
                        if ui.add(egui::Button::new(if show_all { text.color(ui.visuals().strong_text_color()) } else { text }).selected(show_all).min_size(egui::vec2(40.0, 24.0))).on_hover_text("Show every work offset in one list, one under the other").clicked() {
                            show_all = true;
                        }
                        if ui.add_enabled(free.is_some(), egui::Button::new("+ Add offset").min_size(egui::vec2(0.0, 24.0))).on_hover_text(match free { Some(w) => format!("Start a new work offset, G{}, with one empty setup in it: for a second vice, a fixture, or the other side of the part", w), None => "All six work offsets, G54 to G59, are in use".to_string() }).clicked() {
                            act = free.map(SetupAct::Add);
                            show_all = false;
                        }
                    });
                    ctx.data_mut(|d| d.insert_persisted(show_id, show_all));
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        if ui.small_button("Add setup").on_hover_text(format!("Add another setup inside the offset you are working on, G{}: the part turned over, with its own toolpaths and program", wcs_now)).clicked() {
                            act = Some(SetupAct::Add(wcs_now));
                        }
                        if ui.add_enabled(state.job.setups.len() > 1, egui::Button::new("Remove setup").small()).on_hover_text("Remove the setup you are working on (the highlighted one), with its toolpaths. An offset goes when its last setup does").clicked() {
                            act = Some(SetupAct::Remove(state.job.active));
                        }
                    });
                    // what there is to list, copied out so the job can be edited while it is shown
                    let listed: Vec<(String, String, u32, Vec<(OpKind, String, bool)>)> = state.job.setups.iter().map(|s| (s.name.clone(), s.placement.up.name().split(' ').next().unwrap_or("").to_string(), s.wcs, s.ops.iter().map(|o| (o.kind, o.name.clone(), o.enabled)).collect())).collect();
                    let mut order: Vec<usize> = (0..listed.len()).collect();
                    order.sort_by_key(|&k| (listed[k].2, k));
                    let active_now = state.job.active;
                    let mut band = 0;
                    if !show_all {
                        order.retain(|&k| listed[k].2 == wcs_now);
                    }
                    for &setup_k in &order {
                        let (setup_name, side, setup_wcs, setup_ops) = &listed[setup_k];
                        let colour = offset_colour(*setup_wcs);
                        if *setup_wcs != band {
                            band = *setup_wcs;
                            let (n_setups, n_ops) = listed.iter().filter(|l| l.2 == band).fold((0, 0), |a, l| (a.0 + 1, a.1 + l.3.len()));
                            ui.add_space(3.0);
                            offset_band(ui, band, &format!("{} setup{}, {} toolpath{}", n_setups, if n_setups == 1 { "" } else { "s" }, n_ops, if n_ops == 1 { "" } else { "s" }), &format!("Everything under this band is cut with work offset G{}: the zero point you set at the machine for this way of holding the part.", band));
                        }
                        let is_active = setup_k == active_now;
                        let says = format!("{} up{}", side, if is_active { ", working on this" } else { "" });
                        let w = ui.available_width();
                        if tree_row(ui, w, 8.0, Glyph::Setup, colour, setup_name, &says, None, is_active, Mark::None).on_hover_text("A setup is one way the part sits on the table. Click it to work on it: the viewer, its toolpaths and the program change to it").clicked() && !is_active {
                            act = Some(SetupAct::Take(setup_k));
                        }
                        if !is_active {
                            for (n, (kind, name, enabled)) in setup_ops.iter().enumerate() {
                                let w = ui.available_width();
                                if tree_row(ui, w, 30.0, glyph_of(*kind), weak, &format!("{}  {}", n + 1, name), if *enabled { "" } else { "left out" }, None, false, Mark::None).on_hover_text("This toolpath belongs to another setup. Click to work on that setup").clicked() {
                                    act = Some(SetupAct::Take(setup_k));
                                }
                            }
                            continue;
                        }
                    let placed_says = format!("{}, Z0 {}", state.job.placement.up.name().split(' ').next().unwrap_or(""), state.job.placement.zero.name().to_lowercase());
                    { let branch_says: String = placed_says.clone(); let branch_title: &str = "Placement"; tree_branch(ui, "cam_place", 22.0, Glyph::Axes, branch_title, &branch_says, "How the part sits on the table in this setup: which side is up, where X0 Y0 Z0 is, and which work offset (G54 to G59) it uses.", |ui| {
                            let job = &mut state.job;
                            egui::Grid::new("cam_place_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                param_label(ui, "Setup name");
                                ui.add(egui::TextEdit::singleline(&mut job.setup_name).desired_width(140.0));
                                ui.end_row();
                                if job.placement.only.is_some() {
                                    param_label(ui, "Part");
                                    ui.horizontal(|ui| {
                                        ui.label("Its own, of several").on_hover_text("The job's model holds more than one part, side by side, and this setup has one of them: its stock goes round that part alone, only that part is shown and worked on, and a toolpath left to choose its own outlines chooses among that part's");
                                        if ui.small_button("Whole model").on_hover_text("Have this setup work on the whole model again, every part in it, with one stock round them all").clicked() {
                                            job.placement.only = None;
                                        }
                                    });
                                    ui.end_row();
                                }
                                param_label(ui, "Side up");
                                egui::ComboBox::from_id_salt("cam_up").width(150.0).selected_text(job.placement.up.name()).show_ui(ui, |ui| {
                                    for up in cam::Up::ALL {
                                        // a flat drawing has a top and a bottom and no other sides
                                        if has_model || matches!(up, cam::Up::Top | cam::Up::Bottom) {
                                            ui.selectable_value(&mut job.placement.up, up, up.name());
                                        }
                                    }
                                })
                                .response
                                .on_hover_text("Which side of the part faces the spindle in this setup");
                                ui.end_row();
                                param_label(ui, "Turned");
                                ui.horizontal(|ui| {
                                    ui.add(egui::DragValue::new(&mut job.placement.turn).range(-360.0..=360.0).speed(1.0).max_decimals(2).suffix("°")).on_hover_text("Turned on the table, counter-clockwise seen from above");
                                    for a in [0.0, 90.0, 180.0, 270.0] {
                                        if ui.small_button(format!("{:.0}", a)).clicked() {
                                            job.placement.turn = a;
                                        }
                                    }
                                });
                                ui.end_row();
                                param_label(ui, "X0 Y0 at");
                                egui::ComboBox::from_id_salt("cam_origin").width(150.0).selected_text(job.placement.origin.name()).show_ui(ui, |ui| {
                                    for o in cam::OriginXY::ALL {
                                        ui.selectable_value(&mut job.placement.origin, o, o.name());
                                    }
                                });
                                ui.end_row();
                                param_label(ui, "Z0 at");
                                egui::ComboBox::from_id_salt("cam_zero").width(150.0).selected_text(job.placement.zero.name()).show_ui(ui, |ui| {
                                    for z in cam::ZeroZ::ALL {
                                        ui.selectable_value(&mut job.placement.zero, z, z.name());
                                    }
                                });
                                ui.end_row();
                                param_label(ui, "Work offset");
                                egui::ComboBox::from_id_salt("cam_wcs").selected_text(format!("G{}", job.wcs)).show_ui(ui, |ui| {
                                    for w in 54..=59 {
                                        ui.selectable_value(&mut job.wcs, w, format!("G{}", w));
                                    }
                                });
                                ui.end_row();
                                param_label(ui, "Program");
                                ui.add(egui::DragValue::new(&mut job.program).range(1..=9999).prefix("O"));
                                ui.end_row();
                            });
                            ui.weak(format!("Top of the stock is at Z{}", cam::num(job.top).trim_end_matches('.')));
                            ui.add_space(6.0);
                            ui.separator();
                            // ---- the axes turned about themselves, or lined up with an edge ----
                            ui.label(RichText::new("TURN THE AXES").small().strong().color(weak));
                            let mut turned: Option<(usize, i32)> = None;
                            egui::Grid::new("cam_axes_grid").num_columns(2).spacing([10.0, 4.0]).show(ui, |ui| {
                                for (axis, name, colour, tip) in [
                                    (0usize, "About X", egui::Color32::from_rgb(235, 80, 80), "Turns the axes about X: Y and Z change places, so another side of the part comes up. Needs a 3D model for a quarter turn; a flat drawing can only be turned right over, by 180"),
                                    (1, "About Y", egui::Color32::from_rgb(80, 200, 80), "Turns the axes about Y: X and Z change places, so another side of the part comes up. Needs a 3D model for a quarter turn; a flat drawing can only be turned right over, by 180"),
                                    (2, "About Z", egui::Color32::from_rgb(90, 140, 255), "Turns the axes about Z, as seen from above: X and Y change places. The same as Turned, a quarter at a time"),
                                ] {
                                    ui.label(RichText::new(name).color(colour).strong()).on_hover_text(tip);
                                    ui.horizontal(|ui| {
                                        ui.spacing_mut().item_spacing.x = 4.0;
                                        let quarter = has_model || axis == 2;
                                        if ui.add_enabled(quarter, egui::Button::new("-90").small()).on_hover_text("A quarter turn clockwise, looking down the axis at the zero").clicked() {
                                            turned = Some((axis, -1));
                                        }
                                        if ui.add_enabled(quarter, egui::Button::new("+90").small()).on_hover_text("A quarter turn counter-clockwise, looking down the axis at the zero").clicked() {
                                            turned = Some((axis, 1));
                                        }
                                        if ui.small_button("180").on_hover_text("A half turn").clicked() {
                                            turned = Some((axis, 2));
                                        }
                                    });
                                    ui.end_row();
                                }
                            });
                            if let Some((axis, quarters)) = turned {
                                state.axis_said = state.job.rotate_axes(axis, quarters).err().unwrap_or_default();
                            }
                            ui.horizontal(|ui| {
                                param_label(ui, "Along an edge");
                                let (mut x, mut y) = (state.pick_axis == 1, state.pick_axis == 2);
                                let tip = "Press this, then click a straight edge of the 3D model in the viewer. The part is turned about Z, by the smaller way round, until that edge runs along the axis. For a part that sits skew in its file";
                                if ui.add_enabled(has_model, egui::SelectableLabel::new(x, "Point X")).on_hover_text(tip).on_disabled_hover_text("Needs a 3D model: use Turned for a flat drawing").clicked() {
                                    x = !x;
                                    state.pick_axis = if x { 1 } else { 0 };
                                }
                                if ui.add_enabled(has_model, egui::SelectableLabel::new(y, "Point Y")).on_hover_text(tip).on_disabled_hover_text("Needs a 3D model: use Turned for a flat drawing").clicked() {
                                    y = !y;
                                    state.pick_axis = if y { 2 } else { 0 };
                                }
                            });
                            if state.pick_axis != 0 {
                                state.pick_zero = false;
                                state.pick_face = false;
                                ui.colored_label(accent, "1. Point at a straight edge in the viewer: it lights up.  2. Click it.  The axes turn so that one lies along the edge.");
                            }
                            if !state.axis_said.is_empty() {
                                ui.colored_label(ui.visuals().warn_fg_color, &state.axis_said);
                            }
                            ui.add_space(6.0);
                            ui.separator();
                            ui.label(RichText::new("SET THE ZERO BY CLICKING").small().strong().color(weak));
                            ui.horizontal(|ui| {
                                param_label(ui, "A click sets");
                                egui::ComboBox::from_id_salt("cam_zero_sets").width(120.0).selected_text(["X0 Y0 and Z0", "X0 Y0 only", "Z0 only"][state.zero_sets.min(2) as usize]).show_ui(ui, |ui| {
                                    ui.selectable_value(&mut state.zero_sets, 0, "X0 Y0 and Z0");
                                    ui.selectable_value(&mut state.zero_sets, 1, "X0 Y0 only");
                                    ui.selectable_value(&mut state.zero_sets, 2, "Z0 only").on_hover_text("Needs a 3D model: an outline of a flat drawing has no height");
                                });
                            });
                            ui.horizontal(|ui| {
                                param_label(ui, "To its");
                                ui.selectable_value(&mut state.zero_where, 0, "Middle").on_hover_text("For a face or an outline (a corner or an edge needs no choice). The middle of the face or outline: the centre of a hole or a boss, the middle of a pocket or of the part's top");
                                ui.selectable_value(&mut state.zero_where, 1, "Front left corner").on_hover_text("The front left corner of the box round the face or outline: for a part set against a fixed jaw and a stop");
                            });
                            let zero_label = if state.pick_zero { "Now click on the part..." } else { "Click a face or feature" };
                            ui.toggle_value(&mut state.pick_zero, zero_label).on_hover_text("Press this, then click in the viewer. On a 3D model: a corner puts the zero on that corner, an edge at its middle, the rim of a hole at its centre, and a face at its middle or front left corner, as chosen above, at its top. On a drawing: an outline such as a hole or the part's edge. The point is kept on the part, so it stays the zero if you turn the setup afterwards");
                            if state.pick_zero {
                                state.pick_face = false;
                                state.pick_axis = 0;
                                ui.colored_label(accent, if has_model { "1. Point at a corner, an edge or a face in the viewer: it lights up.  2. Click it.  The zero mark moves to that point." } else { "1. Find the hole or outline in the viewer.  2. Click it.  The zero mark moves to that point." });
                            } else if state.job.placement.origin == cam::OriginXY::Picked || state.job.placement.zero == cam::ZeroZ::Picked {
                                ui.weak("The zero is at a point you picked. Choose another under X0 Y0 at or Z0 at to let go of it.");
                            }
                            if state.pick_zero && state.job.clamps.iter().any(|c| c.shape.is_some()) {
                                ui.colored_label(accent, "Or click a corner, an edge, a hole or a face of the fixture: the zero is then the fixture's own, and stays on it.");
                            }
                            let (on_xy, on_z) = state.job.zero_on_fixture();
                            if !state.pick_zero && (on_xy || on_z) {
                                let (says_xy, says_z) = state.job.zero_says();
                                let says = if on_xy { says_xy } else { says_z };
                                ui.weak(format!("{} is {}{}. It stays on that point of the fixture wherever the fixture is moved, and the part is placed from it. Choose another under X0 Y0 at or Z0 at to take it off the fixture.", match (on_xy, on_z) { (true, true) => "The zero", (true, false) => "X0 Y0", _ => "Z0" }, says[..1].to_lowercase(), &says[1..]));
                            }
                        }); }
                    let n_clamps = state.job.clamps.len();
                    { let branch_says: String = if n_clamps == 0 { "none".to_string() } else { format!("{}", n_clamps) }; let branch_title: &str = "Holding devices"; tree_branch(ui, "cam_clamps", 22.0, Glyph::Clamp, branch_title, &branch_says, "What holds the stock: clamps and vises. A cutter that would hit one is lifted over it, or with Avoid collisions unticked its toolpath is left out of the program. A holder or a spindle head is not steered round them: if it would hit one that is a collision, and Save NC and Send hold the program back.", |ui| {
                            // ---- how far the tool keeps away from all of them ----
                            ui.horizontal(|ui| {
                                param_label(ui, "Tools stay away by");
                                ui.add(egui::DragValue::new(&mut state.job.hold_clear).range(0.0..=100.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("How far the cutter keeps from every holding device, to the side and above. A cutter that would come nearer than this is lifted over, or with Avoid collisions unticked its toolpath is left out of the program. 0: it may pass as close as you like, but not touch. A fixture plate the stock sits on is the one exception from above: a cut right through the stock may come down to its surface");
                            });
                            ui.add_space(4.0);
                            // ---- the three kinds of holding device, each on a tab of its own ----
                            let kind_of = |c: &cam::Clamp| if c.vise != 0 { 1u8 } else if c.fixture { 2 } else { 0 };
                            ui.horizontal(|ui| {
                                for (tab, title) in [(1u8, "Vises"), (0, "Clamps"), (2, "Fixtures")] {
                                    // (a vise is one thing, though it has two jaws)
                                    let n = state.job.clamps.iter().filter(|c| kind_of(c) == tab && !(c.vise != 0 && c.far)).count();
                                    if ui.selectable_label(state.hold_tab == tab, RichText::new(format!("{}  {}", title, n)).size(14.0)).on_hover_text(match tab { 1 => "The vises on this job, and adding one", 2 => "The fixtures on this job: plates under the stock, blocks beside it", _ => "The clamps on this job, and adding one" }).clicked() {
                                        state.hold_tab = tab;
                                    }
                                }
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if ui.add(egui::SelectableLabel::new(state.hold_lib_open, "Library...")).on_hover_text("Open the library of holding devices on this tab's kind: everything kept, to look through, add to the job or forget").clicked() {
                                        state.hold_lib_open = !state.hold_lib_open;
                                        state.hold_lib_tab = state.hold_tab;
                                    }
                                });
                            });
                            ui.separator();
                            let tab = state.hold_tab;
                            let on_tab = state.job.clamps.iter().filter(|c| kind_of(c) == tab).count();
                            if on_tab == 0 {
                                ui.weak(match tab { 1 => "No vise on this job yet. Add one below, or take one from the library.", 2 => "No fixture on this job yet. Add one below, or take one from the library.", _ => "No clamp on this job yet. Add one below, or take one from the library." });
                            }
                            let mut gone = None;
                            let mut keep: Option<(usize, String)> = None;
                            // what is asked of a vise as a whole: another kind of jaw, or what it holds the stock by
                            let mut jaws: Option<(u32, cam::Jaw)> = None;
                            let mut held: Option<(u32, f64, f64)> = None;
                            let before = state.job.clamps.clone();
                            let grips: Vec<f64> = before.iter().map(|c| state.job.vise_grip(c.vise)).collect();
                            // (the fixture the zero is on, where that zero is just now, and the stock's front left corner)
                            let zero_fixture = state.job.fixture_zero().filter(|_| state.job.zero_on_fixture() != (false, false));
                            let stock_corner = state.job.stock_box.map(|b| b.0);
                            // (the same part held at more than one station of a fixture read from a file)
                            let stock_size = state.job.stock_box.map_or([100.0, 100.0], |b| [b.1[0] - b.0[0], b.1[1] - b.0[1]]);
                            let first_offset = state.job.wcs.clamp(54, 59);
                            let mut pick_station = state.pick_station;
                            let mut grid = state.station_grid;
                            if grid.2 == 0.0 && grid.3 == 0.0 {
                                (grid.2, grid.3) = ((stock_size[0] + 20.0).round(), (stock_size[1] + 20.0).round());
                            }
                            let (mut reach, mut order) = (state.job.stations_by, state.job.stations_order);
                            let mut stations_set: Option<(usize, Vec<[f64; 2]>)> = None;
                            let v = |ui: &mut egui::Ui, v: &mut f64, p: &str, tip: &str| {
                                ui.add(egui::DragValue::new(v).speed(0.25).max_decimals(2).prefix(p)).on_hover_text(tip);
                            };
                            for (k, c) in state.job.clamps.iter_mut().enumerate() {
                                if kind_of(c) != tab {
                                    continue;
                                }
                                if c.vise != 0 {
                                    // ---- a vise: shown once, as one thing, by its fixed jaw; the moving jaw follows it ----
                                    if c.far {
                                        continue;
                                    }
                                    ui.horizontal(|ui| {
                                        ui.label(RichText::new(format!("Vise {}", c.vise)).strong());
                                        ui.weak(if c.left_right { "jaws left and right" } else { "jaws front and back" });
                                        if ui.small_button("Delete").on_hover_text("Take this vise away, both jaws").clicked() {
                                            gone = Some(k);
                                        }
                                        if ui.small_button("Keep").on_hover_text("Keep this vise in the library, with its jaws as they are, to put on other jobs").clicked() {
                                            let long = c.size[if c.left_right { 1 } else { 0 }];
                                            keep = Some((k, format!("{} mm vise, {} jaws", cam::num(long).trim_end_matches('.'), c.jaw.name().to_lowercase())));
                                        }
                                    });
                                    ui.horizontal(|ui| {
                                        ui.add_space(8.0);
                                        param_label(ui, "Jaws");
                                        for kind in cam::Jaw::ALL {
                                            let tip = match kind {
                                                cam::Jaw::Plain => "Flat jaws: the stock sits on parallels and is held by a good part of its height, 12 mm to begin with",
                                                cam::Jaw::Step => "Step jaws: a step is cut along the top of each jaw. The model sits in the steps, 3 mm deep to begin with, so nearly all of it stands clear to be cut. Step says how much of the model is in the jaws",
                                                cam::Jaw::Grip => "Grip jaws: hardened teeth bite into the bottom 1.5 mm of the model, which sits on a narrow ledge. For taking heavy cuts on a model held by almost nothing. Step says how much of the model is in the jaws. Shown with a toothed edge",
                                            };
                                            if ui.selectable_label(c.jaw == kind, kind.name()).on_hover_text(tip).clicked() && c.jaw != kind {
                                                jaws = Some((c.vise, kind));
                                            }
                                        }
                                    });
                                    ui.horizontal(|ui| {
                                        ui.add_space(8.0);
                                        let (mut grip, mut ledge) = (grips[k], c.ledge);
                                        // (the step is how much of the model is in the jaws: on step and grip jaws, the height of the step itself)
                                        ui.label(if c.jaw == cam::Jaw::Plain { "In the jaws" } else { "Step" });
                                        let a = ui.add(egui::DragValue::new(&mut grip).range(0.5..=500.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("How much of the model is in the jaws: from its underside up to the tops of the jaws. The rest stands clear above them, to be cut");
                                        let mut b = false;
                                        if c.jaw != cam::Jaw::Plain {
                                            param_label(ui, "Ledge");
                                            b = ui.add(egui::DragValue::new(&mut ledge).range(0.0..=100.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("How wide the ledge is that the model sits on: how far each jaw reaches in under it").changed();
                                        }
                                        if a.changed() || b {
                                            held = Some((c.vise, grip, ledge));
                                        }
                                    });
                                    ui.horizontal(|ui| {
                                        ui.add_space(8.0);
                                        // (across the jaws they are closed on the stock: only how thick they are is to be said)
                                        let (along, thick) = if c.left_right { (1, 0) } else { (0, 1) };
                                        v(ui, &mut c.at[along], if c.left_right { "Y " } else { "X " }, "Where the jaws begin, along their length. Both jaws move together");
                                        v(ui, &mut c.size[along], "Long ", "How long the jaws are, mm. Both jaws are kept the same");
                                        v(ui, &mut c.size[thick], "Thick ", "How thick each jaw is, mm. Both jaws are kept the same, and closed on the stock");
                                        v(ui, &mut c.drop, "Down ", "How far the jaws reach down below the top of the stock, mm");
                                        c.size = [c.size[0].max(1.0), c.size[1].max(1.0)];
                                    });
                                    continue;
                                }
                                ui.horizontal(|ui| {
                                    ui.add(egui::TextEdit::singleline(&mut c.name).desired_width(190.0));
                                    if c.shape.is_none() && c.fixture {
                                        ui.weak("fixture");
                                    }
                                    if ui.small_button("Delete").clicked() {
                                        gone = Some(k);
                                    }
                                    if ui.small_button("Keep").on_hover_text("Keep this in the library under the name it has here, to put on other jobs. A name already in the library is replaced. A fixture read from a file is kept with its model, and with the zero if the zero is on it").clicked() {
                                        keep = Some((k, c.name.clone()));
                                    }
                                    // (said after the buttons, which a long line would push out of the window)
                                    if c.shape.is_some() {
                                        ui.weak(if zero_fixture.is_some_and(|z| z.0 == k) { "from a file, with the zero on it" } else { "from a file" });
                                    }
                                });
                                if c.shape.is_some() {
                                    // ---- a fixture read from a model file: placed and turned, never stretched ----
                                    ui.horizontal(|ui| {
                                        ui.add_space(8.0);
                                        match (zero_fixture.filter(|z| z.0 == k), stock_corner) {
                                            (Some((_, zero)), Some(stock)) => {
                                                // (the zero is on this fixture: what can be moved on it is the stock)
                                                let was = [stock[0] - zero[0], stock[1] - zero[1]];
                                                let mut now = was;
                                                v(ui, &mut now[0], "Stock X ", "Where the front left corner of the stock is from the zero on this fixture. Change it to move the stock, and the part in it, on the fixture: the zero stays where it is");
                                                v(ui, &mut now[1], "Stock Y ", "Where the front left corner of the stock is from the zero on this fixture. Change it to move the stock, and the part in it, on the fixture: the zero stays where it is");
                                                c.at = [c.at[0] - (now[0] - was[0]), c.at[1] - (now[1] - was[1])];
                                            }
                                            _ => {
                                                v(ui, &mut c.at[0], "X ", "The front left corner of the fixture, seen from above");
                                                v(ui, &mut c.at[1], "Y ", "The front left corner of the fixture, seen from above");
                                            }
                                        }
                                        v(ui, &mut c.height, "Z ", "How far its highest point stands above the top of the stock, mm: less than nothing when it is below. A fixture raised into the stock is let down again until the stock sits on it");
                                        if ui.small_button("Turn").on_hover_text("Turn the fixture a quarter turn anticlockwise, seen from above, about its middle").clicked() {
                                            c.turn_shape();
                                        }
                                        c.fit_shape();
                                        if let Some(shape) = &c.shape {
                                            let size = shape.size();
                                            ui.weak(format!("{:.1} x {:.1} x {:.1} mm", size[0], size[1], size[2])).on_hover_text(format!("Read from {}: {} triangles. Tools are kept out of its true shape as it is seen from above, to within about {:.1} mm", shape.file, shape.triangles(), shape.cell()));
                                        }
                                    });
                                    // ---- the same part held again at more places on it ----
                                    let mut across = c.shape.as_ref().map_or(Vec::new(), |s| s.stations_across());
                                    let was = across.clone();
                                    ui.horizontal(|ui| {
                                        ui.add_space(8.0);
                                        ui.label(format!("Stations: {}", across.len() + 1)).on_hover_text("The same part held at more than one place on this fixture. The first station is where the job's zero is, and each of the others is so far from it, across. The toolpaths are made once, and the program makes them at every station");
                                        if ui.small_button("Add station").on_hover_text("Another station, as far on from the last as the last is from the one before it. How far it is from the first can then be typed").clicked() {
                                            let last = across.last().copied().unwrap_or([0.0, 0.0]);
                                            let one_back = if across.len() >= 2 { across[across.len() - 2] } else { [0.0, 0.0] };
                                            let step = if across.is_empty() { [(stock_size[0] + 20.0).round(), 0.0] } else { [last[0] - one_back[0], last[1] - one_back[1]] };
                                            across.push([last[0] + step[0], last[1] + step[1]]);
                                        }
                                        if ui.add(egui::SelectableLabel::new(pick_station == Some(k), "Click on the fixture")).on_hover_text("Then click a corner, an edge, a hole or a face of this fixture in the view: another station is added with its zero there, across. Press again to give it up").clicked() {
                                            pick_station = if pick_station == Some(k) { None } else { Some(k) };
                                        }
                                        if !across.is_empty() && ui.small_button("Only the first").on_hover_text("Take every station but the first away").clicked() {
                                            across.clear();
                                        }
                                    });
                                    ui.horizontal(|ui| {
                                        ui.add_space(8.0);
                                        ui.label("In rows:").on_hover_text("Set the stations out in rows: so many along X and so many along Y, so far apart, the first where the job's zero is");
                                        ui.add(egui::DragValue::new(&mut grid.0).range(1..=32).prefix("along X ")).on_hover_text("How many stations along X");
                                        v(ui, &mut grid.2, "every ", "How far apart the stations are along X, mm");
                                        ui.add(egui::DragValue::new(&mut grid.1).range(1..=32).prefix("along Y ")).on_hover_text("How many rows of them along Y");
                                        v(ui, &mut grid.3, "every ", "How far apart the rows are along Y, mm");
                                        if ui.small_button("Set out").on_hover_text(format!("Replace this fixture's stations with these rows. A fixture has {} stations at most", bicam::cam::fixture::MOST_STATIONS)).clicked() {
                                            across.clear();
                                            for row in 0..grid.1 {
                                                for col in 0..grid.0 {
                                                    if row + col > 0 {
                                                        across.push([col as f64 * grid.2, row as f64 * grid.3]);
                                                    }
                                                }
                                            }
                                        }
                                    });
                                    let mut away = None;
                                    for n in 0..across.len() {
                                        ui.horizontal(|ui| {
                                            ui.add_space(20.0);
                                            ui.label(format!("Station {}", n + 2));
                                            v(ui, &mut across[n][0], "X ", "How far this station is from the first along X, mm");
                                            v(ui, &mut across[n][1], "Y ", "How far this station is from the first along Y, mm");
                                            let offset = first_offset + n as u32 + 1;
                                            ui.weak(if reach == bicam::cam::StationsBy::Moved { format!("in G{}", first_offset) } else if offset <= 59 { format!("G{}", offset) } else { "not in the program: no work offset after G59".to_string() });
                                            if ui.small_button("x").on_hover_text("Take this station away").clicked() {
                                                away = Some(n);
                                            }
                                        });
                                    }
                                    if let Some(n) = away {
                                        across.remove(n);
                                    }
                                    if !across.is_empty() {
                                        ui.horizontal(|ui| {
                                            ui.add_space(8.0);
                                            ui.label("Reached by");
                                            for by in bicam::cam::StationsBy::ALL {
                                                let tip = match by {
                                                    bicam::cam::StationsBy::Offsets => "Each station has a work offset of its own, from the job's on: G54, G55 and so on to G59. Each is set at the machine, so each part can be put right by itself. The setup sheet lists how far each is from the first",
                                                    bicam::cam::StationsBy::Moved => "Every station is in the job's one work offset, and the program adds how far each is from the first to its X and Y. Any number of stations; only the first is set at the machine",
                                                };
                                                if ui.selectable_label(reach == by, by.name()).on_hover_text(tip).clicked() {
                                                    reach = by;
                                                }
                                            }
                                        });
                                        ui.horizontal(|ui| {
                                            ui.add_space(8.0);
                                            ui.label("Order");
                                            for o in bicam::cam::StationsOrder::ALL {
                                                let tip = match o {
                                                    bicam::cam::StationsOrder::ByTool => "Each tool does every part before the next tool is called: the fewest tool changes",
                                                    bicam::cam::StationsOrder::ByPart => "Each part is finished before the next is started: the tools are changed again for every part",
                                                };
                                                if ui.selectable_label(order == o, o.name()).on_hover_text(tip).clicked() {
                                                    order = o;
                                                }
                                            }
                                        });
                                    }
                                    if across != was {
                                        stations_set = Some((k, across));
                                    }
                                    continue;
                                }
                                ui.horizontal(|ui| {
                                    ui.add_space(8.0);
                                    v(ui, &mut c.at[0], "X ", "Front left corner of the clamp");
                                    v(ui, &mut c.at[1], "Y ", "Front left corner of the clamp");
                                    v(ui, &mut c.size[0], "W ", "Width along X, mm");
                                    v(ui, &mut c.size[1], "D ", "Depth along Y, mm");
                                    v(ui, &mut c.height, "H ", "How far its top stands above the top of the stock, mm");
                                    v(ui, &mut c.drop, "Down ", "How far it reaches down below the top of the stock, mm: 0 for a strap that sits on the stock, more for a clamp that holds the stock by its side");
                                    c.drop = c.drop.max(0.0);
                                    c.size = [c.size[0].max(1.0), c.size[1].max(1.0)];
                                });
                            }
                            // a jaw that was changed takes the other jaw of its vise with it
                            for k in 0..state.job.clamps.len() {
                                if state.job.clamps[k].vise != 0 && before.get(k) != Some(&state.job.clamps[k]) {
                                    state.job.sync_vise(k);
                                }
                            }
                            if let Some((id, kind)) = jaws {
                                state.job.set_jaws(id, kind);
                            }
                            if let Some((id, grip, ledge)) = held {
                                state.job.set_vise_grip(id, grip, ledge);
                            }
                            if let Some((k, name)) = keep {
                                state.hold_cmd = Some((0, k, name));
                            }
                            // the stations of a fixture, as they were set here
                            if let Some((k, across)) = stations_set {
                                state.job.set_stations(k, &across);
                            }
                            (state.job.stations_by, state.job.stations_order) = (reach, order);
                            state.station_grid = grid;
                            if pick_station.is_some() && state.pick_station != pick_station {
                                // (one thing is picked in the view at a time)
                                state.pick_zero = false;
                                state.pick_axis = 0;
                                state.pick_face = false;
                            }
                            state.pick_station = pick_station;
                            if let Some(k) = gone {
                                state.job.remove_clamp(k);
                                state.pick_station = None;
                            }
                            // (and the jaws follow the stock, if that has changed size)
                            if !dragging {
                                state.job.close_vises();
                            }
                            // a clamp typed into the stock is moved out of it, the short way
                            if !dragging {
                                for k in 0..state.job.clamps.len() {
                                    if state.job.settle_clamp(k) {
                                        state.clamp_said = format!("{} was inside the stock: it was moved out until it touches.", state.job.clamps[k].name);
                                    }
                                }
                            }
                            ui.add_space(2.0);
                            ui.horizontal(|ui| {
                                if tab == 0 {
                                if ui.small_button("Add clamp").on_hover_text("A box the tool must keep away from. Travel between cuts is raised over it, and a toolpath that would run into it is reported").clicked() {
                                    // put it on the right-hand edge of the stock, half on
                                    let (lo, hi) = state.job.stock_box.map_or(([0.0; 2], [50.0; 2]), |(lo, hi)| ([lo[0], lo[1]], [hi[0], hi[1]]));
                                    let n = state.job.clamps.len() + 1;
                                    state.job.clamps.push(cam::Clamp { name: format!("Clamp {}", n), at: [hi[0] - 10.0, (lo[1] + hi[1]) / 2.0 - 7.5], ..Default::default() });
                                }
                                }
                                if tab == 1 {
                                ui.menu_button("Add vise", |ui| {
                                    for (left_right, label, tip) in [(false, "Jaws front and back", "The fixed jaw against the front of the stock, the moving jaw against the back: the usual way a vise sits on a mill"), (true, "Jaws left and right", "The vise turned a quarter: jaws against the left and right of the stock")] {
                                        if ui.button(label).on_hover_text(tip).clicked() {
                                            state.job.add_vise(left_right, cam::Jaw::Plain);
                                            // (the jaws stand out beyond the stock: bring them into view)
                                            state.refit = true;
                                            ui.close_menu();
                                        }
                                    }
                                })
                                .response
                                .on_hover_text("Two jaws that bear on opposite sides of the stock, from below it up to part of its height, so the rest stands clear to be cut. The two jaws are kept the same size and closed on the stock: change one, here or by dragging it in the viewer, and the other follows. Choose Plain, Step or Grip jaws once it is there");
                                }
                                if tab == 2 {
                                ui.menu_button("Add fixture", |ui| {
                                    if ui.button("Plate under the stock").on_hover_text("A plate the stock is bolted or stuck down to, 20 mm bigger than it all round and 20 mm thick. The tool may cut through the stock down to the plate's surface, but not into it").clicked() {
                                        state.job.add_fixture_plate(None, 20.0);
                                        state.refit = true;
                                        ui.close_menu();
                                    }
                                    if ui.button("Block beside the stock").on_hover_text("A stop or a rail the stock is pushed up against: a block along its left side, half as tall as the stock").clicked() {
                                        state.job.add_fixture_block();
                                        state.refit = true;
                                        ui.close_menu();
                                    }
                                })
                                .response
                                .on_hover_text("Something the stock is mounted on or located against. It is a box like a clamp after that: stretch or move it as you like");
                                // (the fixture itself, from the file it was drawn in: on a mill, where the tool comes down past it)
                                if state.job.turn.is_none() && state.job.wire.is_none() && state.job.torch.is_none()
                                    && ui.small_button("Add fixture from a file...").on_hover_text("Read the fixture itself from a STEP, STL or OBJ file. It is stood under the stock with the stock sitting on it and drawn in its true shape, and tools are kept out of that shape, not out of a box round it").clicked()
                                {
                                    state.file_cmd = Some(6);
                                }
                                }
                                ui.menu_button("From library", |ui| {
                                    // this tab's kind, by heading, so no one list is long
                                    let mut groups: Vec<&str> = Vec::new();
                                    for item in held_library.iter().filter(|h| h.kind == tab) {
                                        if !groups.contains(&item.group.as_str()) {
                                            groups.push(&item.group);
                                        }
                                    }
                                    for group in groups {
                                        ui.menu_button(group, |ui| {
                                            for item in held_library.iter().filter(|h| h.kind == tab && h.group == group) {
                                                if ui.button(&item.name).on_hover_text(format!("{}, {}", item.says(), item.more())).clicked() {
                                                    state.hold_cmd = Some((1, 0, item.name.clone()));
                                                    ui.close_menu();
                                                }
                                            }
                                        });
                                    }
                                })
                                .response
                                .on_hover_text(match tab { 1 => "Put a vise from the library on this job", 2 => "Put a fixture from the library on this job", _ => "Put a clamp from the library on this job" });
                            });
                            ui.add_space(4.0);
                            ui.weak("Shown in orange in the viewer. While this window is open, drag the squares on a clamp to stretch its sides, the round dot to move it, and the arrows at its corner to raise its top or lower its underside. A clamp cannot be pushed into the stock: it stops when it touches.");
                            if !state.clamp_said.is_empty() {
                                ui.colored_label(ui.visuals().warn_fg_color, &state.clamp_said);
                            }
                        }); }
                        if state.job.ops.is_empty() {
                            ui.horizontal(|ui| {
                                ui.add_space(30.0);
                                ui.weak("No toolpaths yet. Add one with the toolpath buttons on the toolbar.");
                            });
                        }
                        let mut choose: Option<(usize, bool)> = None;
                        let mut picked: Option<(usize, RowDo)> = None;
                        let mut pointed: Option<usize> = None;
                        let mut rows: Vec<(usize, egui::Response)> = Vec::new();
                        let holes = state.job.geometry.holes.len();
                        let many = state.job.ops.len();
                        for k in 0..state.job.ops.len() {
                            let summary = state.summary.get(k).copied().flatten();
                            let auto = if state.job.ops[k].chains.is_empty() { cam::auto_chains(&state.job.ops[k], &state.job.geometry).len() } else { 0 };
                            let chosen = k == state.sel;
                            let op = &mut state.job.ops[k];
                            let geometry = match (op.kind, op.chains.len()) {
                                (OpKind::Probe | OpKind::ToolSet, _) => String::new(),
                                (k3, 0) if k3.is_3d() => "the whole 3D model".to_string(),
                                (k3, n) if k3.is_3d() => format!("the 3D model, inside {} boundar{}", n, if n == 1 { "y" } else { "ies" }),
                                (OpKind::Drill, 0) => format!("all {} hole{}", holes, if holes == 1 { "" } else { "s" }),
                                (_, 0) => format!("{} outline{}, found automatically", auto, if auto == 1 { "" } else { "s" }),
                                (_, n) => format!("{} outline{}", n, if n == 1 { "" } else { "s" }),
                            };
                            let blocked: Option<String> = state.notes.iter().find_map(|n| n.strip_prefix(&format!("{}: left out of the program, because the tool would ", op.name)).map(|rest| { let what = rest.split(". Move").next().unwrap_or(""); what.strip_prefix("run into ").or_else(|| what.split_once(" mm of ").map(|w| w.1)).unwrap_or(what).to_string() }));
                            // (a toolpath that is posted but has a collision in it: red, with how many)
                            let collides = state.scan.hits.iter().filter(|h| h.toolpath == op.name && h.at.is_some()).count();
                            // (something of it left uncut, to keep clear of what holds the part)
                            let uncut = left_uncut(&state.notes, &op.name, k);
                            let (dot, toolpath) = match summary {
                                Some(_) if collides > 0 => (egui::Color32::from_rgb(232, 72, 72), format!("{} COLLISION{}: see Collisions", collides, if collides == 1 { "" } else { "S" })),
                                // (its tool's number is also another tool's: the machine would cut with the wrong one)
                                Some(_) if state.notes.iter().any(|n| n.starts_with(&format!("Tools: T{} is ", op.tool)) && n.contains(&format!("{} ({})", op.name, k + 1))) => (ui.visuals().warn_fg_color, format!("T{} IS TWO TOOLS: see below the list", op.tool)),
                                // (posted, but not cutting what is drawn: amber, with the reason under the list)
                                Some(_) if state.notes.iter().any(|n| n.strip_prefix("Drawing: ").is_some_and(|n| n.starts_with(&format!("{} ({}) ", op.name, k + 1)))) => (ui.visuals().warn_fg_color, "NOT AS DRAWN: see below the list".to_string()),
                                _ if op.enabled && uncut.is_some() => (ui.visuals().warn_fg_color, format!("{}: see below the list", uncut.unwrap_or_default())),
                                Some((mm, lines)) if mm >= 1000.0 => (TREE_GOOD, format!("{:.2} m of cut, {} lines", mm / 1000.0, lines)),
                                Some((mm, lines)) => (TREE_GOOD, format!("{:.0} mm of cut, {} lines", mm, lines)),
                                None if !op.enabled => (weak, "left out of the program".to_string()),
                                // (left out because it would hit what holds the part: said in red, with what it would hit)
                                None if blocked.is_some() => (egui::Color32::from_rgb(232, 72, 72), format!("LEFT OUT: too near {}", blocked.unwrap_or_default())),
                                None => (ui.visuals().warn_fg_color, "nothing to cut: check its geometry".to_string()),
                            };
                            let tool = format!("T{}  {} mm  {}", op.tool, cam::num(op.diameter).trim_end_matches('.'), op.tool_name);
                            let tip = format!("{}\n{}{}{}\n\nClick to open this toolpath's settings in a window. Click it again to close them.\nDrag it up or down to run it earlier or later.", tool, geometry, if geometry.is_empty() { "" } else { "\n" }, toolpath);
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 3.0;
                                ui.add_space(26.0);
                                ui.checkbox(&mut op.enabled, "").on_hover_text("Ticked: this toolpath is in the program. Unticked: it stays in the job but is left out");
                                // (the row is the button: a click opens the toolpath's window)
                                let w = (ui.available_width() - 2.0).max(60.0);
                                let r = tree_row(ui, w, 0.0, glyph_of(op.kind), colour, &format!("{}  {}", k + 1, op.name), "", Some(&format!("{}  -  {}", tool, toolpath)), chosen, Mark::Dot(dot));
                                // (a right click selects the row and brings up what can be done with it)
                                if r.secondary_clicked() {
                                    pointed = Some(k);
                                }
                                row_menu(&r, k, many, op.enabled, &mut picked);
                                let r = if r.context_menu_opened() { r } else { r.on_hover_text(tip) };
                                if r.clicked() {
                                    choose = Some((k, true));
                                }
                                rows.push((k, r));
                            });
                        }
                        // ---- a toolpath dragged up or down: put where it was let go ----
                        if let Some((from, to)) = drag_rows(ui, "cam_ops", &rows) {
                            // (what is said of each toolpath goes with it, until the program is posted again)
                            if state.summary.len() == state.job.ops.len() {
                                move_in_list(&mut state.summary, from, to);
                            }
                            state.sel = move_in_list(&mut state.job.ops, from, to);
                        }
                        if let Some((k, _)) = choose {
                            // (a click on the toolpath whose window is open closes it)
                            let id = egui::Id::new("cam_op_win");
                            let was = state.sel == k && ctx.data(|d| d.get_temp::<bool>(id).unwrap_or(false));
                            state.sel = k;
                            ctx.data_mut(|d| d.insert_temp(id, !was));
                        }
                        if let Some(k) = pointed {
                            state.sel = k;
                        }
                        if let Some((k, what)) = picked {
                            let (sel, open) = row_do(&mut state.job.ops, &mut state.summary, k, what, |op| &mut op.name, |op| &mut op.enabled);
                            state.sel = sel;
                            if open {
                                ctx.data_mut(|d| d.insert_temp(egui::Id::new("cam_op_win"), true));
                            }
                        }
                    }
                    // ---- the library of holding devices, in a window of its own ----
                    if state.hold_lib_open {
                        let mut open = true;
                        let at = egui::pos2(beside_tree(ui, 560.0) - 20.0, ui.max_rect().top() + 40.0);
                        egui::Window::new("Holding device library").id(egui::Id::new("cam_hold_library_win")).open(&mut open).default_pos(at).default_width(560.0).resizable(scalable_known(ctx.clone(), "holding_device_library")).id(scalable_id(ctx.clone(), "holding_device_library")).default_size(scalable_size(ctx.clone(), "holding_device_library")).show(&ctx, |ui| { scalable(ui, "holding_device_library", |ui| {
                            ui.set_width(560.0);
                            // ---- the three kinds, as tabs, and a box to look for one by name ----
                            ui.horizontal(|ui| {
                                for (tab, title) in [(1u8, "Vises"), (0, "Clamps"), (2, "Fixtures")] {
                                    let n = held_library.iter().filter(|h| h.kind == tab).count();
                                    if ui.selectable_label(state.hold_lib_tab == tab, RichText::new(format!("{}  {}", title, n)).size(14.0)).clicked() {
                                        state.hold_lib_tab = tab;
                                    }
                                }
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if !state.hold_lib_find.is_empty() && ui.small_button("x").on_hover_text("Clear").clicked() {
                                        state.hold_lib_find.clear();
                                    }
                                    ui.add(egui::TextEdit::singleline(&mut state.hold_lib_find).desired_width(150.0).hint_text("find by name or size"));
                                });
                            });
                            ui.separator();
                            let find = state.hold_lib_find.trim().to_lowercase();
                            let shown: Vec<&bicam::cam::HoldItem> = held_library.iter().filter(|h| h.kind == state.hold_lib_tab && (find.is_empty() || format!("{} {} {} {}", h.name, h.group, h.says(), h.more()).to_lowercase().contains(&find))).collect();
                            // (what the user kept first, then the standard headings in the order they come)
                            let mut groups: Vec<&str> = Vec::new();
                            for item in shown.iter().filter(|h| h.group == bicam::cam::HoldItem::OWN).chain(shown.iter().filter(|h| h.group != bicam::cam::HoldItem::OWN)) {
                                if !groups.contains(&item.group.as_str()) {
                                    groups.push(&item.group);
                                }
                            }
                            // (every column the same width down the whole list, its text against the left of it)
                            let cell = |ui: &mut egui::Ui, width: f32, text: RichText| {
                                ui.allocate_ui_with_layout(egui::vec2(width, 18.0), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                                    ui.set_min_width(width);
                                    ui.add(egui::Label::new(text).truncate());
                                });
                            };
                            egui::ScrollArea::vertical().max_height((ctx.screen_rect().height() - 260.0).max(220.0)).min_scrolled_height((ctx.screen_rect().height() - 260.0).max(220.0)).show(ui, |ui| {
                                ui.set_min_width(540.0);
                                if shown.is_empty() {
                                    ui.add_space(12.0);
                                    ui.weak(if find.is_empty() { "Nothing of this kind is kept. Keep, beside a holding device on the job, adds it here; Standard set, below, puts the usual ones back." } else { "Nothing kept matches that." });
                                    ui.add_space(12.0);
                                }
                                for group in groups {
                                    ui.add_space(6.0);
                                    ui.label(RichText::new(group.to_uppercase()).small().strong().color(weak));
                                    egui::Grid::new(("cam_hold_grid", group)).num_columns(4).striped(true).spacing([14.0, 5.0]).min_col_width(40.0).show(ui, |ui| {
                                        for item in shown.iter().filter(|h| h.group == group) {
                                            // a small picture of what it is, then its name, its size, how it holds, and what can be done with it
                                            ui.horizontal(|ui| {
                                                let (r, _) = ui.allocate_exact_size(egui::vec2(18.0, 16.0), egui::Sense::hover());
                                                let glyph = match item.kind { 1 => Glyph::Vise, 2 => Glyph::Block, _ => Glyph::Clamp };
                                                paint_glyph(ui.painter(), egui::Rect::from_center_size(r.center(), egui::vec2(15.0, 15.0)), glyph, egui::Color32::from_rgb(232, 150, 60));
                                                cell(ui, 200.0, RichText::new(&item.name));
                                            });
                                            cell(ui, 112.0, RichText::new(item.says()));
                                            cell(ui, 150.0, RichText::new(item.more()).weak());
                                            ui.horizontal(|ui| {
                                                ui.spacing_mut().item_spacing.x = 4.0;
                                                if ui.small_button("Add").on_hover_text("Put this on the job, in its usual place: a vise closed on the stock, a strap on its edge, a plate under it").clicked() {
                                                    state.hold_cmd = Some((1, 0, item.name.clone()));
                                                }
                                                if ui.small_button("x").on_hover_text("Forget this: take it out of the library. Standard set, below, brings a standard one back").clicked() {
                                                    state.hold_cmd = Some((2, 0, item.name.clone()));
                                                }
                                            });
                                            ui.end_row();
                                        }
                                    });
                                }
                            });
                            ui.separator();
                            ui.horizontal(|ui| {
                                if ui.small_button("Standard set").on_hover_text("Put back every standard holding device that is not in the library. Those you have kept or changed are left as they are").clicked() {
                                    state.hold_cmd = Some((3, 0, String::new()));
                                }
                                ui.weak(format!("{} kept in all", held_library.len()));
                            });
                            ui.add(egui::Label::new(RichText::new("Keep, beside a holding device on the job, adds it here under Your own. The standard sizes are typical figures and no one maker's: measure yours and keep those.").weak().small()).wrap());
                        }); });
                        state.hold_lib_open = open;
                    }
                    // ---- act on what was changed, once any value being dragged is let go -------
                    if (state.job.stock, state.job.placement) != before {
                        state.replace = true;
                    }
                    // (the view stays on the part through all of these: the axes are what is seen to move)
                    let refit_was = state.refit;
                    let mut same_part = true;
                    match act {
                        Some(SetupAct::Take(k)) => {
                            state.job.activate(k);
                            state.sel = 0;
                            state.placed();
                        }
                        Some(SetupAct::Add(wcs)) => {
                            state.job.add_setup_on(wcs);
                            state.sel = 0;
                            state.placed();
                        }
                        Some(SetupAct::Remove(k)) => {
                            state.job.remove_setup(k);
                            state.sel = 0;
                            state.placed();
                        }
                        None => {
                            // (a zero that is a fixture's own: once that fixture has been moved, turned, raised or
                            // lowered, the part is placed again from the zero)
                            let (on_xy, on_z) = state.job.zero_on_fixture();
                            if let (true, Some((_, p))) = (on_xy || on_z, state.job.fixture_zero()) {
                                if (on_xy && (p[0].abs() > 1e-6 || p[1].abs() > 1e-6)) || (on_z && p[2].abs() > 1e-6) {
                                    state.replace = true;
                                }
                            }
                            if state.replace && !dragging {
                                state.replace = false;
                                state.job.place();
                                state.placed();
                            } else {
                                same_part = false;
                            }
                        }
                    }
                    if same_part {
                        state.refit = refit_was;
                    }
                });
            for note in &state.notes {
                ui.colored_label(ui.visuals().warn_fg_color, note);
            }

            // ---- the chosen toolpath: its parameters, or its geometry, in a window of its own ----
            let sel = state.sel;
            if state.job.ops.is_empty() {
                return;
            }
            // a toolpath just added opens its window, so its settings are there to fill in
            let op_win = egui::Id::new("cam_op_win");
            let seen = egui::Id::new("cam_op_seen");
            let now = (i, state.job.active, state.job.ops.len());
            let was = ctx.data(|d| d.get_temp::<(usize, usize, usize)>(seen));
            ctx.data_mut(|d| d.insert_temp(seen, now));
            let mut op_open = ctx.data(|d| d.get_temp::<bool>(op_win).unwrap_or(false));
            if matches!(was, Some(w) if w.0 == now.0 && w.1 == now.1 && now.2 > w.2) {
                op_open = true;
            }
            let op_title = format!("Toolpath {} - {}", sel + 1, state.job.ops[sel].name);
            let mut still = op_open;
            let at = egui::pos2(beside_tree(ui, 1090.0), ui.max_rect().top());
            egui::Window::new(op_title).id(op_win).open(&mut still).default_pos(at).default_size(popup_size(&ctx)).min_size([520.0, 300.0]).resizable(true).show(&ctx.clone(), |ui| {
            if !op_open {
                return;
            }
            {
                let op = &state.job.ops[sel];
                let quick = [("Tool", format!("T{} {}", op.tool, op.tool_name)), ("Diameter", format!("{} mm", cam::num(op.diameter).trim_end_matches('.'))), ("Spindle", format!("{:.0} rpm", op.rpm)), ("Feed", format!("{:.0} mm/min", op.feed)), ("Plunge", format!("{:.0} mm/min", op.plunge)), ("Depth", format!("{} mm", cam::num(op.depth).trim_end_matches('.'))), ("Step down", format!("{} mm", cam::num(op.step_down).trim_end_matches('.')))];
                let quick: Vec<(&str, String)> = match (&state.job.wire, &state.job.torch) {
                    (Some(w), _) => vec![("Machine", "Wire EDM".to_string()), ("Wire", format!("{} mm", cam::num(w.wire_dia).trim_end_matches('.'))), ("Spark gap", format!("{} mm", cam::num(w.gap).trim_end_matches('.'))), ("Feed", format!("{} mm/min", w.feed)), ("Passes", format!("{}", op.wire_passes))],
                    (_, Some(t)) => vec![("Machine", t.kind.name().to_string()), ("Kerf", format!("{} mm", cam::num(t.kerf).trim_end_matches('.'))), ("Feed", format!("{:.0} mm/min", t.feed)), ("Lead-in", format!("{} mm", cam::num(t.lead).trim_end_matches('.'))), ("Overcut", format!("{} mm", cam::num(t.overcut).trim_end_matches('.')))],
                    _ => quick.to_vec(),
                };
                let plain = state.job.torch.is_none() && state.job.wire.is_none() && !matches!(op.kind, OpKind::Probe | OpKind::ToolSet);
                param_frame(ui, false, Some(&mut state.tab), &quick, if plain { &["Tool", "Speeds and feeds", "Cut"] } else { &["Cut"] }, if state.job.wire.is_some() { Some(Scene::Wire) } else if state.job.torch.is_some() { Some(Scene::Torch) } else { None });
            }
            let frame_high = ui.available_height();
            egui::ScrollArea::both().auto_shrink(false).max_height(frame_high).show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.weak("Pick a page on the left: the tool, its speeds and feeds, the cut, or the geometry it cuts. The program updates as you change things.");
            });
            ui.add_space(4.0);
            if state.tab == 1 {
                // ---- the drawing, where outlines are picked -----------------------------
                let g = &state.job.geometry;
                let (picked, auto): (Vec<usize>, Vec<usize>) = match state.job.ops.get(sel) {
                    Some(op) if op.chains.is_empty() => (Vec::new(), cam::auto_chains(op, g)),
                    Some(op) => (op.chains.clone(), Vec::new()),
                    None => (Vec::new(), Vec::new()),
                };
                let (rect, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 210.0), egui::Sense::click());
                let painter = ui.painter_at(rect);
                painter.rect_filled(rect, 4.0, ui.visuals().extreme_bg_color);
                let mut toggled = None;
                if let Some((lo, hi)) = g.bounds() {
                    let (w, h) = ((hi[0] - lo[0]).max(1e-6), (hi[1] - lo[1]).max(1e-6));
                    let scale = ((rect.width() - 20.0) as f64 / w).min((rect.height() - 20.0) as f64 / h);
                    let mid = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
                    let to_screen = |p: [f64; 2]| egui::pos2(rect.center().x + ((p[0] - mid[0]) * scale) as f32, rect.center().y - ((p[1] - mid[1]) * scale) as f32);
                    // the outline under the pointer
                    let hover = resp.hover_pos().and_then(|m| {
                        let p = [mid[0] + (m.x - rect.center().x) as f64 / scale, mid[1] - (m.y - rect.center().y) as f64 / scale];
                        (0..g.chains.len()).map(|k| (k, g.chains[k].distance(p))).filter(|(_, d)| *d * scale < 7.0).min_by(|a, b| a.1.total_cmp(&b.1)).map(|(k, _)| k)
                    });
                    for (k, c) in g.chains.iter().enumerate() {
                        let mut pts: Vec<egui::Pos2> = c.pts.iter().map(|p| to_screen(*p)).collect();
                        if c.closed {
                            pts.push(pts[0]);
                        }
                        let stroke = if picked.contains(&k) {
                            egui::Stroke::new(2.2_f32, accent)
                        } else if auto.contains(&k) {
                            egui::Stroke::new(1.6_f32, accent.gamma_multiply(0.6))
                        } else {
                            egui::Stroke::new(1.0_f32, weak)
                        };
                        let stroke = if hover == Some(k) { egui::Stroke::new(stroke.width + 1.0, ui.visuals().strong_text_color()) } else { stroke };
                        painter.add(egui::Shape::line(pts, stroke));
                    }
                    for hole in g.holes.iter().filter(|h| h.chain.is_none()) {
                        let c = to_screen(hole.at);
                        let s = egui::Stroke::new(1.0_f32, weak);
                        painter.line_segment([c - egui::vec2(4.0, 0.0), c + egui::vec2(4.0, 0.0)], s);
                        painter.line_segment([c - egui::vec2(0.0, 4.0), c + egui::vec2(0.0, 4.0)], s);
                    }
                    if resp.clicked() {
                        toggled = hover;
                    }
                }
                if let (Some(k), Some(op)) = (toggled, state.job.ops.get_mut(sel)) {
                    match op.chains.iter().position(|c| *c == k) {
                        Some(at) => {
                            op.chains.remove(at);
                        }
                        None => op.chains.push(k),
                    }
                }
                if state.job.geometry.model.is_some() {
                    ui.horizontal(|ui| {
                        ui.toggle_value(&mut state.pick_face, "Pick faces on the model").on_hover_text("While this is on, a click on the model in the view picks the face under the pointer: its edge, seen from above, is added to the drawing as outlines and given to this toolpath. A 3D toolpath is then kept to that face; a flat one is set to cut down to it. Turn the view to get at a face that is hidden");
                        if state.pick_face {
                            egui::ComboBox::from_id_salt("cam_face_action").width(118.0)
                                .selected_text(match state.face_action { 1 => "closes its holes", 2 => "deletes it", _ => "for this toolpath" })
                                .show_ui(ui, |ui| {
                                    ui.selectable_value(&mut state.face_action, 0, "for this toolpath").on_hover_text("The face's edge becomes outlines of the drawing, given to this toolpath");
                                    ui.selectable_value(&mut state.face_action, 1, "closes its holes").on_hover_text("Changes the model: every hole in the face clicked is covered over, level with the face, so that 3D toolpaths pass over it instead of going down into it. For drilled holes and small openings that are to be made later, or not by milling");
                                    ui.selectable_value(&mut state.face_action, 2, "deletes it").on_hover_text("Changes the model: the face clicked is taken out of it. For a stray surface that came with the file, or something the toolpaths should not see. What was behind it shows through");
                                });
                        }
                        if !state.model_before.is_empty() && ui.small_button("Undo model change").on_hover_text("Put the model back as it was before the last hole was closed or face deleted. Up to five steps are kept; the Undo at the top does not cover the model").clicked() {
                            if let Some(m) = state.model_before.pop() {
                                state.job.draw(|g| g.model = Some(m));
                                state.model = state.job.geometry.model.clone().map(std::rc::Rc::new);
                                state.model_edges = state.model.as_ref().map(|m| std::rc::Rc::new(m.feature_edges(28.0)));
                                state.face_marks.clear();
                                state.wires = None;
                                state.posted = None;
                            }
                        }
                        if !state.face_marks.is_empty() && ui.small_button("Clear marks").on_hover_text("Stop showing the edges of the faces picked. The outlines made from them stay").clicked() {
                            state.face_marks.clear();
                        }
                    });
                }
                ui.horizontal_wrapped(|ui| {
                    let op = &mut state.job.ops[sel];
                    if op.chains.is_empty() {
                        ui.weak(match op.kind {
                            OpKind::Drill => "Automatic: every hole is drilled. Click circles to choose.",
                            OpKind::Contour => "Automatic: the largest outline. Click outlines to choose.",
                            OpKind::Pocket => "Automatic: the inner outlines. Click outlines to choose.",
                            OpKind::Face => "Automatic: the whole drawing. Click outlines to choose.",
                            OpKind::Surface | OpKind::Rough | OpKind::Waterline | OpKind::Flats => "Works on the whole 3D model. Click closed outlines to keep the toolpath inside them.",
                            OpKind::Rotary => "A rotary toolpath goes right round the whole 3D model; there is nothing to pick.",
                            OpKind::Probe => "A probing toolpath takes its place from the numbers under Parameters; there is nothing to pick.",
                            OpKind::ToolSet => "Setting tools needs no outline; there is nothing to pick.",
                        });
                    } else {
                        if op.kind.is_3d() {
                            ui.weak(format!("Kept inside {} picked outline{}. Click an outline to add or remove it.", op.chains.len(), if op.chains.len() == 1 { "" } else { "s" }));
                        } else {
                            ui.weak(format!("{} picked. Click an outline to add or remove it.", op.chains.len()));
                        }
                        if ui.small_button("Automatic").on_hover_text("Forget the picks and let the toolpath choose").clicked() {
                            op.chains.clear();
                        }
                    }
                });
            } else if let Some(t) = state.job.torch.clone() {
                // ---- a cut with a torch or a jet ------------------------------------------
                let op = &mut state.job.ops[sel];
                if op.kind != OpKind::Contour {
                    ui.weak("A milling toolpath: it is kept, but this machine cannot cut it and it is left out of the program. Use Cut.");
                } else {
                    egui::Grid::new("torch_op").num_columns(2).spacing([16.0, 11.0]).show(ui, |ui| {
                        param_label(ui, "Name");
                        ui.add(egui::TextEdit::singleline(&mut op.name).desired_width(150.0));
                        ui.end_row();
                        param_label(ui, "Keep");
                        egui::ComboBox::from_id_salt("torch_side").width(170.0)
                            .selected_text(match op.side { Side::Outside => "The inside (a part)", Side::Inside => "The outside (a hole)", Side::On => "Neither: on the line" })
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut op.side, Side::Outside, "The inside (a part)").on_hover_text("What is inside the outline is the part: the cut runs round the outside of it, clockwise, pierced in the scrap outside");
                                ui.selectable_value(&mut op.side, Side::Inside, "The outside (a hole)").on_hover_text("What is inside the outline is thrown away: the cut runs round the inside of it, anticlockwise, pierced inside. Holes are cut before parts");
                                ui.selectable_value(&mut op.side, Side::On, "Neither: on the line").on_hover_text("The middle of the cut follows the line, with no lead-in and nothing allowed for the kerf: a slit, or a line to mark");
                            });
                        ui.end_row();
                        if op.side != Side::On {
                            param_label(ui, "Lead-in");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut op.lead).range(0.0..=500.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("How far from the outline this cut is pierced. 0 takes the machine's own. Inside a small hole it is shortened to fit");
                                if op.lead <= 0.0 {
                                    ui.weak(format!("{} mm", cam::num(t.lead).trim_end_matches('.')));
                                }
                            });
                            ui.end_row();
                            param_label(ui, "Start");
                            egui::ComboBox::from_id_salt("cam_torch_start")
                                .selected_text(if op.start_first { "Where the outline begins" } else { "Middle of the longest side" })
                                .show_ui(ui, |ui| {
                                    ui.selectable_value(&mut op.start_first, false, "Middle of the longest side").on_hover_text("Each cut is begun half way along its outline's longest straight side, away from the corners, and pierced a lead-in's length out from there");
                                    ui.selectable_value(&mut op.start_first, true, "Where the outline begins").on_hover_text("Each cut is begun at its outline's first point: where it was drawn from, or where the program it was made again from begins its cut. At a corner, the lead-in comes straight out of the corner");
                                })
                                .response
                                .on_hover_text("Where on its outline each cut is begun. It is pierced a lead-in's length from there, in the scrap");
                            ui.end_row();
                            param_label(ui, "Joint");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut op.wire_tab).range(0.0..=100.0).speed(0.05).max_decimals(2).suffix(" mm")).on_hover_text("Stop this far short of closing the cut, leaving a small joint that holds the piece in the sheet until it is broken out. 0 cuts it free");
                                if op.wire_tab <= 0.0 {
                                    ui.weak("none: cut free");
                                }
                            });
                            ui.end_row();
                        }
                    });
                    ui.weak("The outline is chosen under Geometry. The cut starts in the middle of the longest straight side.");
                }
            } else if let Some(w) = state.job.wire.clone() {
                // ---- a wire cut ------------------------------------------------------------
                let op = &mut state.job.ops[sel];
                if op.kind != OpKind::Contour {
                    ui.weak("A milling toolpath: it is kept, but a wire machine cannot cut it and it is left out of the program. Use Wire cut.");
                } else {
                    egui::Grid::new("wire_op").num_columns(2).spacing([16.0, 11.0]).show(ui, |ui| {
                        param_label(ui, "Name");
                        ui.add(egui::TextEdit::singleline(&mut op.name).desired_width(150.0));
                        ui.end_row();
                        param_label(ui, "Keep");
                        egui::ComboBox::from_id_salt("wire_side").width(170.0)
                            .selected_text(match op.side { Side::Outside => "The inside (a punch)", Side::Inside => "The outside (a die)", Side::On => "Neither: on the line" })
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut op.side, Side::Outside, "The inside (a punch)").on_hover_text("The part is what is inside the outline: the wire runs round the outside of it, starting from off the outline by the lead-in");
                                ui.selectable_value(&mut op.side, Side::Inside, "The outside (a die)").on_hover_text("The part is what is outside the outline: the wire runs round the inside of it and the middle drops out. It needs a start hole: a point or hole drawn inside the outline");
                                ui.selectable_value(&mut op.side, Side::On, "Neither: on the line").on_hover_text("The middle of the wire follows the line, with no offset: a slit");
                            });
                        ui.end_row();
                        if op.side != Side::On {
                            param_label(ui, "Passes");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut op.wire_passes).range(1..=9)).on_hover_text("A rough cut and then skim cuts. Each has its own offset number in the control. Skims run back and forth: the wire is not cut between them");
                                ui.weak(if op.wire_passes <= 1 { "rough cut only".to_string() } else { format!("1 rough, {} skim{}", op.wire_passes - 1, if op.wire_passes == 2 { "" } else { "s" }) });
                            });
                            ui.end_row();
                            if op.wire_passes > 1 {
                                param_label(ui, "Each skim takes");
                                ui.add(egui::DragValue::new(&mut op.wire_skim).range(0.0..=1.0).speed(0.001).max_decimals(3).suffix(" mm")).on_hover_text("How much each skim cut takes off the wall. The offsets written at the top of the program allow for it");
                                ui.end_row();
                            }
                            if op.side == Side::Inside && !op.wire_four {
                                param_label(ui, "No-core");
                                ui.horizontal(|ui| {
                                    ui.checkbox(&mut op.wire_nocore, "Erode it all away").on_hover_text("Cut the whole inside of the opening away in rings, from the start hole outwards, before the passes round the wall: nothing is left to drop out and jam. For small openings: it takes far longer than cutting a slug out");
                                    if op.wire_nocore {
                                        ui.add(egui::DragValue::new(&mut op.wire_step).range(0.02..=2.0).speed(0.005).max_decimals(3).prefix("rings ").suffix(" mm")).on_hover_text("How far apart the rings are. It must be less than the width of the wire's slot, or slivers are left between them");
                                    }
                                });
                                ui.end_row();
                            }
                            if op.wire_nocore && op.side == Side::Inside && !op.wire_four {
                                param_label(ui, "Tab");
                                ui.weak("none needed");
                                ui.end_row();
                            } else {
                            param_label(ui, "Tab");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut op.wire_tab).range(0.0..=500.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("A length of the outline left uncut to hold the slug (or the part) while the rest is cut and skimmed. The program then stops for you to secure it, and cuts and skims the tab. 0 leaves none: the piece drops free at the end of the first pass");
                                if op.wire_tab <= 0.0 {
                                    ui.weak("none");
                                }
                            });
                            ui.end_row();
                            }
                        }
                        if op.side != Side::On {
                            param_label(ui, "4-axis");
                            ui.checkbox(&mut op.wire_four, "Different top and bottom").on_hover_text("The wire leans between two outlines: one is the bottom of the part and the other its top. Pick both under Geometry, the bottom's first. They are matched corner for corner when they have the same number of corners, and otherwise by how far round each has gone");
                            ui.end_row();
                            if op.wire_four {
                                ui.label("");
                                ui.horizontal(|ui| {
                                    ui.weak(match op.chains.len() {
                                        2 => "Bottom, then top, as picked".to_string(),
                                        n => format!("Pick two outlines ({} picked)", n),
                                    });
                                    if op.chains.len() == 2 && ui.small_button("Swap").on_hover_text("Make the other outline the bottom").clicked() {
                                        op.chains.swap(0, 1);
                                    }
                                });
                                ui.end_row();
                            }
                        }
                        if op.side != Side::On && !op.wire_four {
                            param_label(ui, "Taper");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut op.wire_taper).range(0.0..=45.0).speed(0.05).max_decimals(3).suffix("° a side")).on_hover_text("Lean the wire for a sloping wall: clearance behind a die's cutting edge, or draft on a punch. 0 cuts upright. The outline as drawn holds true at the height your machine is set to keep it (its programme plane, usually the bottom or the top of the part)");
                                if op.wire_taper <= 0.0 {
                                    ui.weak("upright");
                                }
                            });
                            ui.end_row();
                            if op.wire_taper > 0.0 {
                                param_label(ui, "Wire's top leans");
                                ui.horizontal(|ui| {
                                    ui.selectable_value(&mut op.wire_lean_scrap, true, "To the scrap");
                                    ui.selectable_value(&mut op.wire_lean_scrap, false, "To the part");
                                });
                                ui.end_row();
                                ui.label("");
                                let wider_up = (op.side == Side::Inside) != op.wire_lean_scrap;
                                ui.weak(format!("The {} is wider at the {}", if op.side == Side::Inside { "opening" } else { "part" }, if wider_up { "top" } else { "bottom" }));
                                ui.end_row();
                            }
                        }
                        if op.side != Side::On && !op.wire_four {
                            use bicam::cam::wire::Corner;
                            param_label(ui, "At corners");
                            egui::ComboBox::from_id_salt("wire_corner").width(150.0).selected_text(op.wire_corner.name()).show_ui(ui, |ui| {
                                for c in Corner::ALL {
                                    ui.selectable_value(&mut op.wire_corner, c, c.name()).on_hover_text(match c {
                                        Corner::Plain => "Corners are cut at the feed of the rest. The wire lags behind its guides, so a sharp corner comes out a little rounded",
                                        Corner::Slow => "Bring the feed down for a little way before and after each sharp corner, so the wire has straightened up by the time it turns",
                                        Corner::Dwell => "Stop at each sharp corner for the wire to straighten up before going on",
                                        Corner::Loop => "Where the scrap is on the outside of the turn, run on past the corner and come back to it round a small loop in the scrap, which leaves it sharp. Corners that turn into the scrap are slowed for",
                                    });
                                }
                            });
                            ui.end_row();
                            if op.wire_corner != Corner::Plain {
                                if op.wire_corner == Corner::Dwell {
                                    param_label(ui, "Waits for");
                                    ui.add(egui::DragValue::new(&mut op.wire_corner_dwell).range(0.0..=60.0).speed(0.05).max_decimals(2).suffix(" s"));
                                    ui.end_row();
                                } else {
                                    param_label(ui, if op.wire_corner == Corner::Loop { "Loop size" } else { "Slow for" });
                                    ui.horizontal(|ui| {
                                        ui.add(egui::DragValue::new(&mut op.wire_corner_len).range(0.05..=50.0).speed(0.05).max_decimals(2).suffix(" mm")).on_hover_text("How far before and after a corner the feed is brought down, and how far past a corner a loop runs. A loop must be bigger than twice the wire's offset");
                                        ui.add(egui::DragValue::new(&mut op.wire_corner_pct).range(5.0..=100.0).speed(1.0).max_decimals(0).prefix("to ").suffix("%")).on_hover_text("What the feed is brought down to near a corner that is slowed for");
                                    });
                                    ui.end_row();
                                }
                                param_label(ui, "A corner is");
                                ui.add(egui::DragValue::new(&mut op.wire_corner_angle).range(5.0..=170.0).speed(1.0).max_decimals(0).prefix("a turn over ").suffix("°")).on_hover_text("How sharply the outline must turn to count as a corner. Curves, drawn as many short lines, turn only a little at each");
                                ui.end_row();
                            }
                        }
                        if op.side != Side::On && !op.wire_four {
                            param_label(ui, "Inside corners");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut op.wire_round_in).range(0.0..=50.0).speed(0.01).max_decimals(3).prefix("radius ").suffix(" mm")).on_hover_text("Put this radius on the part's sharp inside corners: the ones the wire sits in. It must be bigger than the wire's offset, or the control cannot follow the corner and stops. 0 leaves them as drawn");
                                ui.add(egui::DragValue::new(&mut op.wire_relief).range(0.0..=50.0).speed(0.01).max_decimals(3).prefix("relief ").suffix(" mm")).on_hover_text("Cut a round relief of this radius about each sharp inside corner, on the part's side of it, so that a sharp corner on the piece that fits there has somewhere to go. It takes the place of a radius. 0 for none");
                            });
                            ui.end_row();
                            param_label(ui, "Outside corners");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut op.wire_round_out).range(0.0..=50.0).speed(0.01).max_decimals(3).prefix("radius ").suffix(" mm")).on_hover_text("Put this radius on the part's sharp outside corners: the ones the wire goes round. 0 leaves them sharp");
                                if op.wire_round_in > 0.0 || op.wire_round_out > 0.0 || op.wire_relief > 0.0 {
                                    ui.add(egui::DragValue::new(&mut op.wire_corner_angle).range(5.0..=170.0).speed(1.0).max_decimals(0).prefix("over ").suffix("°")).on_hover_text("How sharply the outline must turn to count as a corner");
                                }
                            });
                            ui.end_row();
                        }
                        if op.side != Side::Inside {
                            param_label(ui, "Lead-in");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut op.lead).range(0.0..=500.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("How far off the outline the wire is threaded. It must be clear of the stock there, or in a start hole. 0 takes 5 mm");
                                if op.lead <= 0.0 {
                                    ui.weak("5 mm");
                                }
                            });
                            ui.end_row();
                        }
                    });
                    if op.side != Side::On {
                        let passes = op.wire_passes.clamp(1, 9);
                        let list: Vec<String> = (1..=passes).map(|k| format!("D{} = {:.3}", w.first_offset + k - 1, w.offset(k, passes, op.wire_skim))).collect();
                        ui.add_space(4.0);
                        ui.weak(format!("Set in the control: {}", list.join(",  ")));
                    }
                    ui.weak("The outline is chosen under Geometry. The wire starts in the middle of the longest straight side.");
                }
            } else if state.job.ops.get(sel).is_some_and(|o| o.kind == OpKind::ToolSet) {
                // ---- sending tools to the tool setter --------------------------------------
                let op = &mut state.job.ops[sel];
                egui::Grid::new("toolset_op").num_columns(2).spacing([16.0, 11.0]).show(ui, |ui| {
                    param_label(ui, "Name");
                    ui.add(egui::TextEdit::singleline(&mut op.name).desired_width(150.0));
                    ui.end_row();
                    param_label(ui, "Tool");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.tool).range(0..=999).prefix("T")).on_hover_text("The tool to measure. 0 measures every tool the job's toolpaths use, in the order they are first used");
                        if op.tool == 0 {
                            ui.weak("all the job's tools");
                        }
                    });
                    ui.end_row();
                    param_label(ui, "Broken beyond");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.probe_tol).range(0.0..=50.0).speed(0.01).max_decimals(3).suffix(" mm")).on_hover_text("Check the tools in place of setting them: a tool found this far or more from what its offset says is taken as broken and the machine stopped. 0 sets the offsets from what is measured");
                        ui.weak(if op.probe_tol <= 0.0 { "sets the offsets" } else { "checks only" });
                    });
                    ui.end_row();
                    if op.probe_tol <= 0.0 {
                        param_label(ui, "Diameter");
                        ui.checkbox(&mut op.set_dia, "Measure milling cutters' too").on_hover_text("Measure the diameter of each milling cutter as well as every tool's length. Drills, taps, reamers and the like are measured for length only");
                        ui.end_row();
                    }
                });
                ui.add_space(4.0);
                ui.weak("Put it first to set every tool before the job, or after a toolpath to check the tool that has just cut. The lines it writes are under Machine: they come from your tool setter's handbook.");
            } else if state.job.ops.get(sel).is_some_and(|o| o.kind == OpKind::Probe) {
                // ---- a probing toolpath ----------------------------------------------------
                use bicam::cam::probe::ProbeKind;
                let fanuc = state.job.post.control == bicam::cam::output::Control::Fanuc;
                let wcs = state.job.wcs;
                let top = state.job.top;
                let holes: Vec<([f64; 2], f64)> = state.job.geometry.holes.iter().filter(|h| h.diameter > 0.0).map(|h| (h.at, h.diameter)).collect();
                let stock = state.job.stock_box;
                let op = &mut state.job.ops[sel];
                egui::Grid::new("probe_op").num_columns(2).spacing([16.0, 11.0]).show(ui, |ui| {
                    param_label(ui, "Name");
                    ui.add(egui::TextEdit::singleline(&mut op.name).desired_width(150.0));
                    ui.end_row();
                    param_label(ui, "Probe");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.tool).range(1..=999).prefix("T")).on_hover_text("The tool number the probe is kept under. Its length offset of the same number is called");
                        ui.add(egui::DragValue::new(&mut op.diameter).range(0.5..=50.0).speed(0.05).max_decimals(3).prefix("ball ").suffix(" mm")).on_hover_text("Diameter of the stylus ball");
                    });
                    ui.end_row();
                    param_label(ui, "Measure");
                    egui::ComboBox::from_id_salt("probe_kind").width(160.0).selected_text(op.probe.name()).show_ui(ui, |ui| {
                        for k in ProbeKind::ALL {
                            let tip = match k {
                                ProbeKind::SurfaceZ => "Touch a level face from above: for Z",
                                ProbeKind::EdgeX => "Touch a wall square to X: for X",
                                ProbeKind::EdgeY => "Touch a wall square to Y: for Y",
                                ProbeKind::Bore => "Four touches inside a round hole: for the X and Y of its middle",
                                ProbeKind::Boss => "Four touches round the outside of a round boss: for the X and Y of its middle",
                                ProbeKind::PocketX => "Two touches inside a slot or pocket, across X: for the X of its middle",
                                ProbeKind::PocketY => "Two touches inside a slot or pocket, across Y: for the Y of its middle",
                                ProbeKind::WebX => "Two touches on the outside of a web, or of the whole part, across X: for the X of its middle",
                                ProbeKind::WebY => "Two touches on the outside of a web, or of the whole part, across Y: for the Y of its middle",
                                ProbeKind::Corner => "A touch on each wall of an outside corner: for X and Y together",
                            };
                            let label = if k.single() || fanuc { k.name().to_string() } else { format!("{} (Fanuc / Haas)", k.name()) };
                            ui.selectable_value(&mut op.probe, k, label).on_hover_text(tip);
                        }
                    });
                    ui.end_row();
                    ui.label(match op.probe {
                        ProbeKind::SurfaceZ => "Over",
                        ProbeKind::EdgeX | ProbeKind::EdgeY => "Edge at",
                        ProbeKind::Corner => "Corner at",
                        _ => "Middle at",
                    });
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.probe_at[0]).speed(0.1).max_decimals(3).prefix("X ")).on_hover_text("Where it is expected to be, in the job's coordinates. The probe is sent from this, so it must be near enough right for the probe to find the face");
                        ui.add(egui::DragValue::new(&mut op.probe_at[1]).speed(0.1).max_decimals(3).prefix("Y "));
                    });
                    ui.end_row();
                    if matches!(op.probe, ProbeKind::Bore | ProbeKind::Boss) && !holes.is_empty() {
                        ui.label("");
                        egui::ComboBox::from_id_salt("probe_hole").width(160.0).selected_text("From a drawn hole").show_ui(ui, |ui| {
                            for (at, dia) in &holes {
                                if ui.selectable_label(false, format!("{} mm at X{:.2} Y{:.2}", cam::num(*dia).trim_end_matches('.'), at[0], at[1])).clicked() {
                                    op.probe_at = *at;
                                    op.probe_size = *dia;
                                }
                            }
                        });
                        ui.end_row();
                    }
                    if matches!(op.probe, ProbeKind::WebX | ProbeKind::WebY) {
                        if let Some((lo, hi)) = stock {
                            ui.label("");
                            if ui.small_button("The whole stock").on_hover_text("Measure across the stock itself: its middle and width are filled in").clicked() {
                                let k = if op.probe == ProbeKind::WebX { 0 } else { 1 };
                                op.probe_at = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
                                op.probe_size = hi[k] - lo[k];
                            }
                            ui.end_row();
                        }
                    }
                    if op.probe.sized() {
                        param_label(ui, if matches!(op.probe, ProbeKind::Bore | ProbeKind::Boss) { "Diameter" } else { "Width" });
                        ui.add(egui::DragValue::new(&mut op.probe_size).range(0.0..=5000.0).speed(0.1).max_decimals(3).suffix(" mm")).on_hover_text("The size it is expected to be");
                        ui.end_row();
                    }
                    if matches!(op.probe, ProbeKind::EdgeX | ProbeKind::Corner) {
                        param_label(ui, "Material in X");
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut op.probe_plus[0], true, "Towards X+").on_hover_text("The part is on the plus side of the edge: the probe comes at it from the minus side");
                            ui.selectable_value(&mut op.probe_plus[0], false, "Towards X-");
                        });
                        ui.end_row();
                    }
                    if matches!(op.probe, ProbeKind::EdgeY | ProbeKind::Corner) {
                        param_label(ui, "Material in Y");
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut op.probe_plus[1], true, "Towards Y+").on_hover_text("The part is on the plus side of the edge: the probe comes at it from the minus side");
                            ui.selectable_value(&mut op.probe_plus[1], false, "Towards Y-");
                        });
                        ui.end_row();
                    }
                    if op.probe != ProbeKind::SurfaceZ {
                        param_label(ui, "Depth");
                        ui.add(egui::DragValue::new(&mut op.depth).range(0.5..=500.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("How far below the top of the stock the stylus touches the walls");
                        ui.end_row();
                    }
                    if !op.probe.sized() {
                        param_label(ui, "Starts off by");
                        ui.add(egui::DragValue::new(&mut op.probe_off).range(1.0..=500.0).speed(0.1).max_decimals(1).suffix(" mm")).on_hover_text("How far from the face the probe stands before it measures, and how far past where the face should be it looks before giving up");
                        ui.end_row();
                    }
                    param_label(ui, "Feed");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.feed).range(1.0..=50000.0).speed(10.0).max_decimals(0).prefix("move ").suffix(" mm/min")).on_hover_text("The feed the probe is positioned at, watching for a knock");
                        if !fanuc {
                            ui.add(egui::DragValue::new(&mut op.plunge).range(1.0..=5000.0).speed(1.0).max_decimals(0).prefix("touch ")).on_hover_text("The feed of the probing move itself, mm/min. With macros the control's own settings decide this");
                        }
                    });
                    ui.end_row();
                    param_label(ui, "Result");
                    ui.checkbox(&mut op.probe_set, format!("Set work offset G{}", wcs)).on_hover_text("Update the job's work offset from what is found, so the toolpaths after this one are placed from the real part. Unticked, it only measures");
                    ui.end_row();
                    if op.probe.toleranced() {
                        param_label(ui, if op.probe.sized() { "Size within" } else { "Position within" });
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.probe_tol).range(0.0..=100.0).speed(0.005).max_decimals(3).prefix("± ").suffix(" mm")).on_hover_text("Hold what is measured to this much either side of what it should be. Outside it, the probing macro stops the machine with its out-of-tolerance alarm. 0 for no check");
                            if op.probe_tol <= 0.0 {
                                ui.weak("not checked");
                            }
                        });
                        ui.end_row();
                    }
                    if op.probe.sized() {
                        param_label(ui, "Middle within");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.probe_pos).range(0.0..=100.0).speed(0.005).max_decimals(3).suffix(" mm")).on_hover_text("Hold the middle of the feature to within this of where it should be: a true position tolerance. 0 for no check");
                            if op.probe_pos <= 0.0 {
                                ui.weak("not checked");
                            }
                        });
                        ui.end_row();
                    }
                    if op.probe.toleranced() {
                        param_label(ui, "Correct tool");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.probe_tool).range(0..=999).prefix("T")).on_hover_text("The tool that cut what is measured. Its offset is corrected from the error found: its radius for a size, its length for a face in Z. 0 corrects none");
                            if op.probe_tool == 0 {
                                ui.weak("none");
                            } else {
                                ui.add(egui::DragValue::new(&mut op.probe_feedback).range(1.0..=100.0).speed(1.0).max_decimals(0).prefix("by ").suffix("%")).on_hover_text("How much of the error is taken up each time. Less than all of it settles more gently from part to part");
                            }
                        });
                        ui.end_row();
                    }
                    param_label(ui, "Print");
                    ui.checkbox(&mut op.probe_print, "Send the result out").on_hover_text("Have the probing macro print what it measured, to the port or file the machine is set up to print to");
                    ui.end_row();
                });
                ui.add_space(4.0);
                ui.weak(if fanuc { "Written as Renishaw Inspection Plus macro calls (G65 P9810 to P9816). The spindle is not started." } else { "Written as a probing move, with the stylus radius allowed for. The spindle is not started." });
                let _ = top;
            } else {
                // ---- parameters ----------------------------------------------------------
                // numbers other toolpaths already use for their tools
                let others: Vec<(String, f64, u32)> = state.job.ops.iter().enumerate().filter(|(k, _)| *k != sel).map(|(_, o)| (o.tool_name.clone(), o.diameter, o.tool)).collect();
                let next_tool = state.job.ops.iter().map(|o| o.tool).max().unwrap_or(0) + 1;
                let material = &bicam::cam::output::MATERIALS[state.job.material.min(bicam::cam::output::MATERIALS.len() - 1)];
                let max_rpm = state.job.max_rpm;
                let rotary = state.job.rotary;
                // the roughing tool that went before this toolpath, if it was a bigger one
                let bigger_before = state.job.ops[..sel].iter().rev().find(|o| o.kind == OpKind::Rough && o.enabled).map(|o| o.diameter).filter(|d| *d > state.job.ops[sel].diameter + 1e-6);
                let op = &mut state.job.ops[sel];
                let mm = |ui: &mut egui::Ui, v: &mut f64, lo: f64, hi: f64, tip: &str| {
                    ui.add(egui::DragValue::new(v).range(lo..=hi).speed(0.05).max_decimals(3).suffix(" mm")).on_hover_text(tip);
                };
                let page = param_page(ui);
                egui::Grid::new("cam_op").num_columns(2).spacing([16.0, 11.0]).show(ui, |ui| {
                    param_label(ui, "Name");
                    ui.add(egui::TextEdit::singleline(&mut op.name).desired_width(150.0));
                    ui.end_row();
                    if page == 0 {
                    param_label(ui, "Tool");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.tool).range(1..=99).prefix("T")).on_hover_text("Tool number in the machine");
                        egui::ComboBox::from_id_salt("cam_tool").width(128.0).selected_text(op.tool_name.clone()).show_ui(ui, |ui| {
                            for (name, dia, kind, body) in &library {
                                if ui.selectable_label(*name == op.tool_name, name).clicked() {
                                    // (the library knows how long the tool is and what holds it)
                                    let shape = library_shapes.get(name).copied().unwrap_or_else(|| bicam::stock::ToolShape::new(*dia, *kind));
                                    op.take_tool(&bicam::stock::LibraryTool { name: name.clone(), shape, body: *body });
                                    op.tool = others.iter().find(|(n, d, _)| n == name && d == dia).map(|(_, _, t)| *t).unwrap_or_else(|| if others.iter().any(|(_, _, t)| *t == op.tool) { next_tool } else { op.tool });
                                }
                            }
                        })
                        .response
                        .on_hover_text("Tools come from the tool library (Tools menu)");
                    });
                    ui.end_row();
                    param_label(ui, if op.kind.is_3d() && op.taper > 0.0 { "Tip diameter" } else { "Diameter" });
                    let mut size = op.diameter;
                    mm(ui, &mut size, 0.1, 200.0, "Cutting diameter. For a tapered tool, the diameter of its ball tip. A size in the tool's name follows it");
                    if size != op.diameter {
                        op.set_diameter(size);
                    }
                    ui.end_row();
                    if op.kind.is_3d() {
                        let flat = op.tool_kind.like() != bicam::stock::ToolKind::Ball;
                        if flat && op.taper <= 0.0 {
                            param_label(ui, "Corner radius");
                            let half = op.diameter / 2.0;
                            mm(ui, &mut op.corner_radius, 0.0, half, "The radius on the corner of the end mill: 0 for a sharp corner, more for a bull-nose. A ball mill is chosen as the tool itself");
                            ui.end_row();
                        }
                        param_label(ui, "Taper");
                        ui.add(egui::DragValue::new(&mut op.taper).range(0.0..=45.0).speed(0.1).max_decimals(2).suffix("° a side"))
                            .on_hover_text("For a tapered ball tool: how far its sides lean out from straight. 0 is a straight tool. The toolpath keeps the leaning sides off the model; the solid simulation draws the tool as straight");
                        ui.end_row();
                    }
                    param_label(ui, "Cutting length");
                    mm(ui, &mut op.flute_len, 0.0, 500.0, "How much of the tool cuts, from its tip. A toolpath that goes deeper than this below the top of the stock is reported. 0 when not known: nothing is checked");
                    ui.end_row();
                    param_label(ui, "Sticks out");
                    mm(ui, &mut op.stickout, 0.0, 500.0, "From the tip of the tool to the face of its holder. With the holder's diameter this lets 3D toolpaths keep the holder off the model. 0 when not known");
                    ui.end_row();
                    param_label(ui, "Holder diameter");
                    mm(ui, &mut op.holder_dia, 0.0, 500.0, "How wide the holder is. Where it would touch the model, a 3D toolpath holds the tool up or leaves that part, and says so. 0 when not known");
                    ui.end_row();
                    param_label(ui, "Holder length");
                    mm(ui, &mut op.holder_len, 0.0, 500.0, "From the face of the holder up to the spindle nose. With Sticks out it gives the tool's whole length, which the machine's spindle head check uses (Setup > Machine). 0 when not known");
                    ui.end_row();
                    param_label(ui, "Tool life");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.tool_life).range(0.0..=100000.0).speed(1.0).max_decimals(0).suffix(" min")).on_hover_text("Minutes of cutting this tool is good for. The setup sheet counts it for this tool: how much of it one part uses and how many parts it lasts. 0 uses the job's own Tool life, under Properties. One figure a tool: the first toolpath that gives one for this tool number counts");
                        if op.tool_life <= 0.0 {
                            ui.weak("the job's");
                        }
                    });
                    ui.end_row();
                    param_label(ui, "Cutting edges");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.flutes).range(1..=12).speed(0.05)).on_hover_text("How many flutes the tool has. With the material, this sets the suggested feed");
                        ui.checkbox(&mut op.carbide, "Carbide").on_hover_text("Unticked, the tool is taken as high-speed steel and runs at a third of the speed");
                    });
                    ui.end_row();
                    }
                    if page == 1 {
                    param_label(ui, "Spindle");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.rpm).range(1.0..=60000.0).speed(50.0).max_decimals(0).suffix(" rpm"));
                        if ui.small_button("Suggest").on_hover_text(format!("Work out the spindle speed and feeds for this tool in {}, the job's material, and fill them in. A starting point, on the cautious side: listen to the cut", material.name)).clicked() {
                            let (rpm, feed, plunge, _) = bicam::cam::output::suggest_with(op, material, max_rpm, &feed_rules);
                            op.rpm = rpm;
                            op.feed = feed;
                            op.plunge = plunge;
                        }
                    });
                    ui.end_row();
                    param_label(ui, "Feed");
                    ui.add(egui::DragValue::new(&mut op.feed).range(1.0..=20000.0).speed(5.0).max_decimals(0).suffix(" mm/min"));
                    ui.end_row();
                    if op.kind != OpKind::Drill {
                        param_label(ui, "Plunge feed");
                        ui.add(egui::DragValue::new(&mut op.plunge).range(1.0..=20000.0).speed(5.0).max_decimals(0).suffix(" mm/min"));
                        ui.end_row();
                    }
                    }
                    if page == 2 {
                    if op.kind.is_3d() && op.kind != OpKind::Rotary && rotary != bicam::cam::RotaryAxes::None {
                        // ---- which side the tool comes from, on a machine that can turn the part or the tool
                        param_label(ui, "Tool from");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.tilt_a).range(-360.0..=360.0).speed(1.0).max_decimals(2).prefix("A ").suffix("°")).on_hover_text("Lean the tool over about X by this much (the A axis): 90 comes from the front, -90 from the back, 180 from underneath. The toolpath is worked out for the part as seen from there");
                            if rotary == bicam::cam::RotaryAxes::Five {
                                ui.add(egui::DragValue::new(&mut op.turn_c).range(-360.0..=360.0).speed(1.0).max_decimals(2).prefix("C ").suffix("°")).on_hover_text("Then swing it about Z by this much (the C axis): with A at 90, C 90 comes from the right, 180 from the back, 270 from the left");
                            }
                            for a in [0.0, 90.0, 180.0, -90.0] {
                                if ui.small_button(format!("{:.0}", a)).clicked() {
                                    op.tilt_a = a;
                                }
                            }
                        });
                        ui.end_row();
                    }
                    if op.kind == OpKind::Rough && rotary == bicam::cam::RotaryAxes::Five {
                        param_label(ui, "Lean from walls");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.lean).range(0.0..=45.0).speed(0.5).max_decimals(0).prefix("up to ").suffix("°")).on_hover_text("5-axis roughing: lean the tool away from whatever of the model stands above its tip close by, by no more than this. Beside a tall wall the holder swings out over the open side, so a shorter, stiffer tool reaches the bottom. Where walls stand all round, the tool stays upright. A ball mill cuts just what it did upright; any other tool is lifted a little so it never cuts deeper, and leaves a little more. 0 roughs upright. Not with Tilt");
                            if op.lean <= 0.0 {
                                ui.weak("upright");
                            }
                        });
                        ui.end_row();
                    }
                    if op.kind == OpKind::Surface && rotary == bicam::cam::RotaryAxes::Five {
                        param_label(ui, "Lean to surface");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.lean).range(0.0..=60.0).speed(0.5).max_decimals(0).prefix("up to ").suffix("°")).on_hover_text("5-axis finishing with a ball mill: lean the tool towards square to the surface, by no more than this. The ball stays exactly where it was, so the cut is the same; what changes is that the shank keeps away from walls and the slow middle of the ball is kept off the work. 0 keeps the tool upright");
                            if op.lean <= 0.0 {
                                ui.weak("upright");
                            }
                        });
                        ui.end_row();
                    }
                    if op.kind == OpKind::Surface {
                        use bicam::cam::Pattern;
                        let name = |p: Pattern| match p {
                            Pattern::Passes => "Passes",
                            Pattern::Spiral => "Spiral",
                            Pattern::Radial => "Radial",
                            Pattern::Scallop => "Scallop",
                            Pattern::Pencil => "Pencil",
                            Pattern::Morph => "Morph",
                            Pattern::Project => "Project",
                            Pattern::Flow => "Flow",
                        };
                        param_label(ui, "Pattern");
                        egui::ComboBox::from_id_salt("cam_surface_pattern").width(118.0).selected_text(name(op.pattern)).show_ui(ui, |ui| {
                            for (p, tip) in [
                                (Pattern::Passes, "Straight passes side by side"),
                                (Pattern::Spiral, "One spiral out from the middle of the part, a stepover further each turn: no lifts, good for round shapes"),
                                (Pattern::Radial, "Spokes out from the middle, a stepover apart at the rim: for round, domed shapes. Much is cut twice near the middle"),
                                (Pattern::Scallop, "Passes in from the edge that are the same distance apart measured on the surface itself, so steep sides are finished as finely as level ones"),
                                (Pattern::Pencil, "Only along the model's inside corners, there and back: cleans out what a bigger ball left in them. Stepover is not used"),
                                (Pattern::Morph, "Passes that change gradually from one line of the drawing into another. Choose exactly two lines under Geometry"),
                                (Pattern::Flow, "Passes that follow one line of the drawing over the surface, each a stepover further from it measured on the surface itself: the cut runs the way that edge runs. Or passes that cross it. Choose the line under Geometry"),
                                (Pattern::Project, "The lines of the drawing chosen under Geometry (or all of them), dropped onto the model: for lettering and marks, with a depth to engrave. On a 5-axis machine with Lean to surface it follows them with the tool leaned to the surface"),
                            ] {
                                ui.selectable_value(&mut op.pattern, p, name(p)).on_hover_text(tip);
                            }
                        });
                        ui.end_row();
                        if op.pattern == Pattern::Flow {
                            param_label(ui, "Passes run");
                            ui.horizontal(|ui| {
                                ui.selectable_value(&mut op.flow_across, false, "Along the line").on_hover_text("Each pass keeps the same distance from the chosen line, measured over the surface");
                                ui.selectable_value(&mut op.flow_across, true, "Across it").on_hover_text("Each pass starts on the chosen line and runs away from it both ways, the shortest way over the surface, a stepover apart along the line");
                            });
                            ui.end_row();
                        }
                        if op.pattern == Pattern::Project {
                            param_label(ui, "Engrave depth");
                            mm(ui, &mut op.engrave, 0.0, 50.0, "How far below the surface the lines are cut. 0 runs the tool on the surface");
                            ui.end_row();
                        }
                    }
                    if op.kind == OpKind::Surface && op.pattern == bicam::cam::Pattern::Passes {
                        param_label(ui, "Clearing");
                        let was = op.trochoidal;
                        egui::ComboBox::from_id_salt("cam_surface_clearing").width(118.0).selected_text(if op.trochoidal { "Trochoidal" } else { "Passes" }).show_ui(ui, |ui| {
                            ui.selectable_value(&mut op.trochoidal, false, "Passes");
                            ui.selectable_value(&mut op.trochoidal, true, "Trochoidal").on_hover_text("Follow the surface in circles that step along each pass instead of straight along it, so the ball only ever takes a thin crescent: for finishing straight from rough stock, or a hard material, where a straight pass would bury the ball. The passes are a circle's width apart and Stepover becomes how far each circle moves on, which sets the finish (10 to 20 % is usual). On a 5-axis machine the tool still leans to the surface, all the way round each circle. It takes several times the travel and a much longer program");
                        });
                        if op.trochoidal != was {
                            // a circle's bite is a different thing from a pass's stepover
                            op.step_over = if op.trochoidal { 0.15 } else { bicam::cam::Op::new(OpKind::Surface).step_over };
                        }
                        ui.end_row();
                    }
                    if matches!(op.kind, OpKind::Pocket | OpKind::Rough) {
                        param_label(ui, "Clearing");
                        let usual = if op.kind == OpKind::Pocket { "Offset passes" } else { "Straight passes" };
                        let mut style = if op.trochoidal { 2 } else if op.adaptive { 1 } else { 0 };
                        let was = style;
                        egui::ComboBox::from_id_salt("cam_clearing").width(118.0).selected_text(["", "Adaptive", "Trochoidal"].get(style).copied().filter(|n| !n.is_empty()).unwrap_or(usual)).show_ui(ui, |ui| {
                            ui.selectable_value(&mut style, 0, usual);
                            ui.selectable_value(&mut style, 1, "Adaptive").on_hover_text("Work outwards a stepover at a time from where the tool gets in, so it is never asked to take much more than the stepover sideways: no full-width cut on the first pass, no burying the tool in corners. A pocket is entered down a spiral; roughing comes in from the open ground round the stock. The tool stays down between passes where the way is already clear. About half as much travel again, which a deeper cut and a higher feed more than win back. Slots narrower than two tool widths are still cut full width. In rest roughing it starts from the ground the bigger tool cleared");
                            ui.selectable_value(&mut style, 2, "Trochoidal").on_hover_text("Work outwards the same way, but in circles that step along each pass (Stepover, 10 to 20 % of the tool is usual), so every cut is a thin crescent and the tool is out of the cut for half of each circle. The lightest, steadiest load of the three: for hard materials, long thin tools and cutting the full depth in one go. It takes many times the travel of the others, so it only pays when you use the depth and feed it allows. In rest roughing it starts from the ground the bigger tool cleared");
                        });
                        if style != was {
                            op.adaptive = style == 1;
                            op.trochoidal = style == 2;
                            // a circle's bite is a different thing from a pass's stepover
                            if style == 2 {
                                op.step_over = 0.15;
                            } else if was == 2 {
                                op.step_over = 0.5;
                            }
                        }
                        ui.end_row();
                    }
                    let trochoidal = op.kind == OpKind::Contour && op.side == Side::On && op.slot_width > op.diameter + 0.01 && !op.undercut;
                    if matches!(op.kind, OpKind::Pocket | OpKind::Rough) && (op.adaptive || op.trochoidal) || trochoidal {
                        param_label(ui, "Going in");
                        ui.horizontal(|ui| {
                            ui.weak(if op.kind == OpKind::Rough { "From the side, or spiral" } else { "Spiral down" });
                            ui.add(egui::DragValue::new(&mut op.ramp_angle).range(0.5..=30.0).speed(0.1).max_decimals(1).suffix("°")).on_hover_text("How steeply the spiral goes down where the tool has to enter from above");
                        });
                        ui.end_row();
                    } else if matches!(op.kind, OpKind::Contour | OpKind::Pocket) {
                        param_label(ui, "Going in");
                        ui.horizontal(|ui| {
                            egui::ComboBox::from_id_salt("cam_entry").width(118.0).selected_text(if op.ramp { "Ramp along path" } else { "Straight down" }).show_ui(ui, |ui| {
                                ui.selectable_value(&mut op.ramp, false, "Straight down");
                                ui.selectable_value(&mut op.ramp, true, "Ramp along path").on_hover_text("Go down gradually while following the path, instead of plunging. Kinder to the tool, and the only way in for one that cannot cut straight down");
                            });
                            if op.ramp {
                                ui.add(egui::DragValue::new(&mut op.ramp_angle).range(0.5..=30.0).speed(0.1).max_decimals(1).suffix("°")).on_hover_text("How steeply the ramp goes down");
                            }
                        });
                        ui.end_row();
                    }
                    if op.kind == OpKind::Contour && op.side != Side::On {
                        param_label(ui, "Lead arcs");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.lead).range(0.0..=100.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("Come onto a closed outline, and leave it, on a quarter circle of this radius from off the part, so the tool does not dwell on the finished wall. 0 for none. Where there is no room the radius is made smaller, or the lead left out with a note");
                            if op.lead <= 0.0 {
                                ui.weak("none");
                            }
                        });
                        ui.end_row();
                    }
                    if matches!(op.kind, OpKind::Surface | OpKind::Waterline | OpKind::Flats) {
                        param_label(ui, "Between passes");
                        ui.checkbox(&mut op.low_links, "Stay low").on_hover_text("Hop from one pass to the next 3 mm above the model instead of going up to the retract height. Much quicker, and safe once the stock has been roughed to within 3 mm of the model. Leave it off when finishing straight from solid stock");
                        ui.end_row();
                    }
                    if op.kind == OpKind::Contour {
                        param_label(ui, "Side");
                        egui::ComboBox::from_id_salt("cam_side")
                            .selected_text(match op.side {
                                Side::Outside => "Outside",
                                Side::Inside => "Inside",
                                Side::On => "On the line",
                            })
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut op.side, Side::Outside, "Outside");
                                ui.selectable_value(&mut op.side, Side::Inside, "Inside");
                                ui.selectable_value(&mut op.side, Side::On, "On the line");
                            });
                        ui.end_row();
                        if op.side == Side::On {
                            param_label(ui, "Undercut");
                            ui.horizontal(|ui| {
                                ui.checkbox(&mut op.undercut, "T-slot / dovetail").on_hover_text("For a tool whose head is wider than what is above it: a T-slot, dovetail or keyseat cutter, or a slitting saw. It cannot go straight down into the work or come straight up out of it, so it comes down off the edge of the stock, runs along the line at Depth in one pass, and goes back out the way it came before lifting. The line should start off the stock; if it does not, it is carried on to the edge. Cut the neck of a T-slot first, with an ordinary Contour on the same line. Depth is to the bottom of the cutter");
                                if op.undercut {
                                    ui.checkbox(&mut op.undercut_hole, "Starts in a hole").on_hover_text("The slot reaches no edge: the line starts in a hole already made, big enough for the tool's head to go down. The tool goes down there, along the line and back, and comes up in the same hole");
                                }
                            });
                            ui.end_row();
                            param_label(ui, "Slot width");
                            ui.horizontal(|ui| {
                                let was = trochoidal;
                                ui.add(egui::DragValue::new(&mut op.slot_width).range(0.0..=(1.9 * op.diameter)).speed(0.05).max_decimals(2).suffix(" mm")).on_hover_text("Trochoidal milling: set a slot wider than the tool, up to 1.9 times its diameter, and the tool cuts it by going round in circles that move along the line a little at a time (Stepover), instead of ploughing along at its full width. Each circle takes only a thin crescent, so the slot can be cut much deeper in one go and fed faster, and the chips get out. It spirals down at the start and runs once round the walls at the end. 0 cuts a plain slot the width of the tool");
                                let now = op.slot_width > op.diameter + 0.01;
                                if now && !was {
                                    // a sensible bite for each circle to start from
                                    op.step_over = 0.15;
                                }
                                ui.weak(if now && op.undercut { "along each wall" } else if now { "trochoidal" } else { "the tool's width" });
                            });
                            ui.end_row();
                        }
                    }
                    if op.kind == OpKind::Contour && op.side != Side::On && op.chamfer <= 0.0 {
                        use bicam::cam::CutComp;
                        let name = |c: CutComp| match c {
                            CutComp::Computed => "In the program",
                            CutComp::Wear => "Program, wear in control",
                            CutComp::Control => "By the control (G41)",
                        };
                        param_label(ui, "Tool radius");
                        egui::ComboBox::from_id_salt("cam_cutcomp").width(170.0).selected_text(name(op.comp)).show_ui(ui, |ui| {
                            ui.selectable_value(&mut op.comp, CutComp::Computed, name(CutComp::Computed)).on_hover_text("The program is the path of the middle of the tool, already moved off the outline by its radius. Nothing to set at the machine, and it works on every control");
                            ui.selectable_value(&mut op.comp, CutComp::Wear, name(CutComp::Wear)).on_hover_text("The same path, with the control's cutter compensation switched on as well (G41 D..). Keep that offset at zero and nudge it by a few hundredths at the machine to bring a wall to size as the tool wears, without posting again");
                            ui.selectable_value(&mut op.comp, CutComp::Control, name(CutComp::Control)).on_hover_text("The program is the outline itself, and the control moves the tool off it by the radius stored in its offset (G41 D..). Any tool of about the size can then be used: store its real radius. The viewer and simulation show the path as programmed, on the outline");
                        });
                        ui.end_row();
                        if op.comp != CutComp::Computed {
                            ui.label("");
                            ui.weak(format!("G41 D{}: on along a straight move from {:.0} mm off the part, off along another. Give it that much room", op.tool, op.lead.max(op.diameter).max(1.0)));
                            ui.end_row();
                        }
                    }
                    if op.kind == OpKind::Contour && op.side != Side::On {
                        param_label(ui, "Chamfer");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.chamfer).range(0.0..=20.0).speed(0.02).max_decimals(2).suffix(" mm")).on_hover_text("Break the top edge of the outline instead of cutting its wall: one pass with a 90 degree chamfer mill, its point half a millimetre outside the edge, leaving a chamfer this wide. Depth and Step down are not used. 0 for a plain contour");
                            if op.chamfer > 0.0 {
                                ui.add(egui::DragValue::new(&mut op.chamfer_angle).range(20.0..=160.0).speed(1.0).max_decimals(0).suffix("° cutter")).on_hover_text("The included angle of the chamfer mill: 90 for the usual 45 degree chamfer, 60 or 120 for others. The chamfer is this wide across the top whatever the angle; a sharper cutter goes deeper to make it");
                            } else {
                                ui.weak("none");
                            }
                        });
                        ui.end_row();
                        if op.chamfer <= 0.0 {
                            param_label(ui, "Tabs");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut op.tabs).range(0..=40)).on_hover_text("Leave this many bridges of material, evenly spaced round each closed outline, to hold the part in the sheet until it is broken out. The tool lifts over each one on the passes that would cut through it. 0 for none");
                                if op.tabs > 0 {
                                    ui.add(egui::DragValue::new(&mut op.tab_width).range(0.5..=100.0).speed(0.1).max_decimals(1).suffix(" wide")).on_hover_text("How wide each tab is, mm");
                                    ui.add(egui::DragValue::new(&mut op.tab_height).range(0.1..=100.0).speed(0.05).max_decimals(2).suffix(" high")).on_hover_text("How thick each tab is left, up from the bottom of the cut, mm");
                                } else {
                                    ui.weak("none");
                                }
                            });
                            ui.end_row();
                        }
                        if rotary == bicam::cam::RotaryAxes::Five && op.chamfer <= 0.0 {
                            param_label(ui, "Wall leans");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut op.draft).range(0.0..=45.0).speed(0.1).max_decimals(1).suffix("°")).on_hover_text("Swarf cutting, 5-axis: cut a wall that leans this far off upright with the side of the tool, the tool leaned to match all the way round. The drawing is the foot of the wall; the wall leans in over the part as it goes up, so an outside gets narrower and a pocket wider. 0 for an upright wall");
                                if op.draft <= 0.0 {
                                    ui.weak("upright");
                                }
                            });
                            ui.end_row();
                        }
                    }
                    if !op.kind.is_3d() {
                        if matches!(op.kind, OpKind::Contour | OpKind::Pocket) {
                            param_label(ui, "Corners");
                            ui.checkbox(&mut op.dogbone, "Dog-bone").on_hover_text("A round tool leaves a radius in every sharp inside corner. With this the tool steps into each one until its edge reaches the corner's point, and back, so a square-cornered piece fits right in: for slots and joints cut in sheet on a router");
                            ui.end_row();
                        }
                        param_label(ui, "Repeat");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.rep_x).range(1..=200)).on_hover_text("How many across (along X). The toolpath is cut this many times, each a step further along: several parts from one drawing, or a row of the same feature");
                            ui.label("x");
                            ui.add(egui::DragValue::new(&mut op.rep_y).range(1..=200)).on_hover_text("How many up (along Y)");
                            if op.rep_x > 1 {
                                ui.add(egui::DragValue::new(&mut op.rep_dx).range(-5000.0..=5000.0).speed(0.5).max_decimals(2).prefix("X ").suffix(" mm")).on_hover_text("How far apart the copies are along X");
                            }
                            if op.rep_y > 1 {
                                ui.add(egui::DragValue::new(&mut op.rep_dy).range(-5000.0..=5000.0).speed(0.5).max_decimals(2).prefix("Y ").suffix(" mm")).on_hover_text("How far apart the copies are along Y");
                            }
                        });
                        ui.end_row();
                        param_label(ui, "Round a point");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.rep_round).range(1..=360)).on_hover_text("Cut the toolpath this many times, evenly spaced round a point: a ring of the same feature. 1 for once");
                            if op.rep_round > 1 {
                                ui.add(egui::DragValue::new(&mut op.rep_cx).range(-5000.0..=5000.0).speed(0.5).max_decimals(2).prefix("X ")).on_hover_text("The point they go round");
                                ui.add(egui::DragValue::new(&mut op.rep_cy).range(-5000.0..=5000.0).speed(0.5).max_decimals(2).prefix("Y "));
                            } else {
                                ui.weak("once");
                            }
                        });
                        ui.end_row();
                        param_label(ui, "Mirror");
                        ui.horizontal(|ui| {
                            egui::ComboBox::from_id_salt("cam_mirror").width(104.0).selected_text(["Not mirrored", "Left for right", "Top for bottom"][op.mirror.min(2) as usize]).show_ui(ui, |ui| {
                                ui.selectable_value(&mut op.mirror, 0, "Not mirrored");
                                ui.selectable_value(&mut op.mirror, 1, "Left for right").on_hover_text("Cut the mirror image of the toolpath, flipped about an upright line at the X given: a left-hand part from a right-hand drawing. Each pass is also run backwards, so it still climb mills and its lead arcs still come in from off the part");
                                ui.selectable_value(&mut op.mirror, 2, "Top for bottom").on_hover_text("The same, flipped about a level line at the Y given");
                            });
                            if op.mirror > 0 {
                                ui.add(egui::DragValue::new(&mut op.mirror_at).range(-5000.0..=5000.0).speed(0.5).max_decimals(2).prefix(if op.mirror == 1 { "about X " } else { "about Y " })).on_hover_text("Where the mirror line is");
                                ui.checkbox(&mut op.mirror_keep, "and as drawn").on_hover_text("Cut the toolpath as drawn as well as its mirror image: a matched pair, or a part that is the same both sides of the line from a drawing of one half");
                            }
                        });
                        ui.end_row();
                    }
                    if matches!(op.kind, OpKind::Contour | OpKind::Pocket | OpKind::Drill) && rotary != bicam::cam::RotaryAxes::None {
                        param_label(ui, "Wrap round");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.wrap).range(0.0..=5000.0).speed(0.1).max_decimals(2).suffix(" mm dia")).on_hover_text("Wrap the drawing round a cylinder of this diameter lying along X, turning on the A axis: Y on the drawing becomes the distance round it, and Depth is measured in from its surface. Holes are then drilled pointing at the axis, each at its own angle. 0 leaves the toolpath flat");
                            if op.wrap <= 0.0 {
                                ui.weak("flat");
                            }
                        });
                        ui.end_row();
                    }
                    if op.kind == OpKind::Rotary {
                        param_label(ui, "Pattern");
                        egui::ComboBox::from_id_salt("cam_rotary_pattern").width(150.0).selected_text(if op.along_axis { "Lines along the axis" } else { "Rings round the part" }).show_ui(ui, |ui| {
                            ui.selectable_value(&mut op.along_axis, false, "Rings round the part").on_hover_text("The part turns a full turn at one place along the axis, then the tool steps along: like turning");
                            ui.selectable_value(&mut op.along_axis, true, "Lines along the axis").on_hover_text("The tool runs the length of the part, then the part turns a step: good for long parts with features along them");
                        });
                        ui.end_row();
                        param_label(ui, "Clearing");
                        let was = op.trochoidal;
                        egui::ComboBox::from_id_salt("cam_rotary_clearing").width(150.0).selected_text(if op.trochoidal { "Trochoidal" } else { "Passes" }).show_ui(ui, |ui| {
                            ui.selectable_value(&mut op.trochoidal, false, "Passes");
                            ui.selectable_value(&mut op.trochoidal, true, "Trochoidal").on_hover_text("Follow the shape in circles that step along each pass instead of straight along it, the part turning to and fro as the tool moves along. The ball then only ever takes a thin crescent, where the first straight pass is a slot. The passes are a circle's width apart and Stepover becomes how far each circle moves on, which sets the finish (10 to 20 % is usual). It takes several times the travel and a much longer program, all of it short straight moves");
                        });
                        if op.trochoidal != was {
                            // a circle's bite is a different thing from a pass's stepover
                            op.step_over = if op.trochoidal { 0.15 } else { bicam::cam::Op::new(OpKind::Rotary).step_over };
                        }
                        ui.end_row();
                        param_label(ui, "Core radius");
                        mm(ui, &mut op.depth, 0.0, 500.0, "The nearest the tool's tip goes to the axis. Where there is no model under the tool it stops here instead of cutting through to the middle");
                    } else if op.kind.is_3d() {
                        param_label(ui, "Depth limit");
                        mm(ui, &mut op.depth, 0.0, 500.0, "How far below the top the tool may go; 0 goes all the way down to the foot of the model");
                    } else {
                        param_label(ui, "Depth");
                        mm(ui, &mut op.depth, 0.0, 500.0, "How far below the top of the stock");
                    }
                    ui.end_row();
                    if !matches!(op.kind, OpKind::Drill | OpKind::Surface | OpKind::Flats | OpKind::Rotary) {
                        param_label(ui, "Step down");
                        mm(ui, &mut op.step_down, 0.0, 100.0, "Depth of each pass; 0 goes to full depth at once");
                        ui.end_row();
                    }
                    if matches!(op.kind, OpKind::Face | OpKind::Pocket | OpKind::Surface | OpKind::Rough | OpKind::Flats | OpKind::Rotary) || trochoidal || op.kind == OpKind::Drill && op.cycle == bicam::cam::HoleCycle::CircleMill {
                        param_label(ui, "Stepover");
                        let mut pct = op.step_over * 100.0;
                        if ui.add(egui::DragValue::new(&mut pct).range(if op.kind == OpKind::Surface { 1.0 } else { 5.0 }..=95.0).speed(0.5).max_decimals(0).suffix(" %")).on_hover_text(if trochoidal || op.trochoidal && matches!(op.kind, OpKind::Pocket | OpKind::Rough | OpKind::Rotary | OpKind::Surface) { "How far each circle moves along, as a share of the tool diameter: the most the tool ever cuts sideways. 10 to 20 % is usual" } else { "Sideways step, as a share of the tool diameter" }).changed() {
                            op.step_over = pct / 100.0;
                        }
                        ui.end_row();
                    }
                    if matches!(op.kind, OpKind::Contour | OpKind::Pocket) && op.side != Side::On {
                        param_label(ui, "Leave on walls");
                        mm(ui, &mut op.leave, 0.0, 20.0, "Material left on the walls for a finishing pass");
                        ui.end_row();
                    }
                    if matches!(op.kind, OpKind::Rough | OpKind::Surface) {
                        param_label(ui, "Rest machining");
                        ui.checkbox(&mut op.rest_stock, "Only what is left").on_hover_text("Cut only where the toolpaths before this one have left material, worked out by running them against the stock. For a smaller tool following a bigger one, whatever kind of toolpath the bigger one ran");
                        ui.end_row();
                    }
                    if op.kind == OpKind::Rough {
                        param_label(ui, "Leave on model");
                        mm(ui, &mut op.leave, 0.0, 20.0, "Material left on the model, sides and floors, for the finishing passes");
                        ui.end_row();
                        param_label(ui, "Rest: after a");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.rest_tool).range(0.0..=200.0).speed(0.1).max_decimals(2).suffix(" mm tool"))
                                .on_hover_text("Rest roughing. Give the diameter of the bigger tool that roughed before this one, and this toolpath cuts only what that tool could not reach. 0 cuts everything");
                            if let Some(d) = bigger_before {
                                if ui.small_button(format!("{} mm", bicam::cam::num(d).trim_end_matches('.'))).on_hover_text("The tool of the roughing toolpath before this one").clicked() {
                                    op.rest_tool = d;
                                }
                            }
                            if op.rest_tool > 0.0 && ui.small_button("Off").clicked() {
                                op.rest_tool = 0.0;
                            }
                        });
                        ui.end_row();
                    }
                    if matches!(op.kind, OpKind::Surface | OpKind::Waterline | OpKind::Flats | OpKind::Rotary) {
                        param_label(ui, "Leave on surface");
                        mm(ui, &mut op.leave, 0.0, 20.0, "Material left on the model for a finer pass later");
                        ui.end_row();
                    }
                    if matches!(op.kind, OpKind::Surface | OpKind::Waterline) {
                        let surface = op.kind == OpKind::Surface;
                        param_label(ui, if surface { "Only flatter than" } else { "Only steeper than" });
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.slope).range(0.0..=90.0).speed(0.5).max_decimals(0).suffix("°")).on_hover_text(if surface {
                                "Cut only where the model slopes less than this, and leave the steeper walls to a Waterline toolpath. 0 cuts everywhere"
                            } else {
                                "Cut only walls steeper than this, and leave the flatter areas to a Surface toolpath. 0 cuts at every height"
                            });
                            if op.slope <= 0.0 {
                                ui.weak("everywhere");
                            }
                        });
                        ui.end_row();
                    }
                    if op.kind == OpKind::Surface {
                        param_label(ui, "Corners: after a");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.rest_tool).range(0.0..=200.0).speed(0.1).max_decimals(2).suffix(" mm ball"))
                                .on_hover_text("Corner cleanup. Give the diameter of the bigger ball mill that finished before this one, and this toolpath cuts only the corners and grooves that ball could not get into. 0 cuts everywhere");
                            if op.rest_tool > 0.0 && ui.small_button("Off").clicked() {
                                op.rest_tool = 0.0;
                            }
                        });
                        ui.end_row();
                    }
                    if op.kind == OpKind::Pocket {
                        param_label(ui, "Rest: after a");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.rest_tool).range(0.0..=200.0).speed(0.1).max_decimals(2).suffix(" mm tool"))
                                .on_hover_text("Rest machining. Give the diameter of the bigger tool that cut this pocket before, and this toolpath cuts only the corners and narrow places that tool could not reach, working in from the ground it cleared and then along the walls there. 0 cuts the whole pocket");
                            if op.rest_tool > 0.0 && ui.small_button("Off").clicked() {
                                op.rest_tool = 0.0;
                            }
                        });
                        ui.end_row();
                    }
                    if op.kind == OpKind::Drill {
                        use bicam::cam::HoleCycle;
                        let name = |c: HoleCycle| match c {
                            HoleCycle::Auto => "Drill / peck / tap",
                            HoleCycle::Spot => "Spot drill",
                            HoleCycle::Counterbore => "Counterbore",
                            HoleCycle::Ream => "Ream",
                            HoleCycle::Bore => "Bore",
                            HoleCycle::CircleMill => "Circle mill",
                            HoleCycle::ThreadMill => "Thread mill",
                        };
                        param_label(ui, "Cycle");
                        egui::ComboBox::from_id_salt("cam_hole_cycle").width(140.0).selected_text(name(op.cycle)).show_ui(ui, |ui| {
                            for (c, tip) in [
                                (HoleCycle::Auto, "Drill in one push (G81), in pecks if a peck is set (G83), or tap if the tool is a tap (G84)"),
                                (HoleCycle::Spot, "A shallow start for the drill to follow, with a moment's dwell at the bottom (G82). Set Depth to a millimetre or two"),
                                (HoleCycle::Counterbore, "A flat-bottomed seat for a screw head, with a dwell to clean the bottom (G82). Use a flat tool the size of the seat"),
                                (HoleCycle::Ream, "Feed in and feed out again (G85), for a reamer"),
                                (HoleCycle::Bore, "Feed in, stop the spindle, and come out at rapid (G86), for a boring bar"),
                                (HoleCycle::CircleMill, "Open each circle to size with an end mill smaller than the hole: down a spiral, then round at depth, in steps outwards if the hole is much bigger than the tool. Needs circles in the drawing, or a Diameter"),
                                (HoleCycle::ThreadMill, "Cut a thread in each hole with a thread mill: down the middle, out to the wall, then round and up a pitch a turn. The hole must already be drilled to the thread's tapping size"),
                            ] {
                                ui.selectable_value(&mut op.cycle, c, name(c)).on_hover_text(tip);
                            }
                        });
                        ui.end_row();
                        match op.cycle {
                            HoleCycle::Auto => {
                                param_label(ui, "Peck");
                                mm(ui, &mut op.peck, 0.0, 100.0, "Depth of each peck (G83); 0 drills in one push (G81). A tap always uses G84");
                                ui.end_row();
                            }
                            HoleCycle::Spot | HoleCycle::Counterbore => {
                                param_label(ui, "Dwell");
                                ui.add(egui::DragValue::new(&mut op.dwell).range(0.0..=60.0).speed(0.05).max_decimals(2).suffix(" s")).on_hover_text("How long the tool stays at the bottom, so it cuts all the way round");
                                ui.end_row();
                            }
                            HoleCycle::CircleMill | HoleCycle::ThreadMill => {
                                param_label(ui, "Diameter");
                                ui.horizontal(|ui| {
                                    ui.add(egui::DragValue::new(&mut op.hole_dia).range(0.0..=2000.0).speed(0.05).max_decimals(3).suffix(" mm")).on_hover_text("The size to make every hole: for a thread, its major diameter (10 for M10). 0 takes each circle's own size from the drawing");
                                    if op.hole_dia <= 0.0 {
                                        ui.weak("as drawn");
                                    }
                                });
                                ui.end_row();
                                if op.cycle == HoleCycle::ThreadMill {
                                    param_label(ui, "Pitch");
                                    ui.add(egui::DragValue::new(&mut op.pitch).range(0.05..=20.0).speed(0.01).max_decimals(3).suffix(" mm")).on_hover_text("How far the thread advances a turn: 1.5 for M10, 1.25 for M8, 1 for M6");
                                    ui.end_row();
                                    param_label(ui, "Thread");
                                    ui.horizontal(|ui| {
                                        ui.selectable_value(&mut op.thread_out, false, "In a hole").on_hover_text("An inside thread: the cutter goes down the middle of the hole and works round its wall, out to the thread's major diameter");
                                        ui.selectable_value(&mut op.thread_out, true, "On a boss").on_hover_text("An outside thread on a round boss, the circle being its major diameter: the cutter comes down outside it and works round it, in to the thread's minor diameter");
                                    });
                                    ui.end_row();
                                    param_label(ui, "Hand");
                                    ui.horizontal(|ui| {
                                        ui.selectable_value(&mut op.thread_left, false, "Right");
                                        ui.selectable_value(&mut op.thread_left, true, "Left");
                                        // which way that makes the cut run, climb milling with the spindle turning forwards
                                        let up = op.thread_out == op.thread_left;
                                        ui.weak(format!("cut {} {}", if op.thread_out { "clockwise," } else { "anticlockwise," }, if up { "up from the bottom" } else { "down from the top" }));
                                    });
                                    ui.end_row();
                                    param_label(ui, "On and off");
                                    ui.checkbox(&mut op.thread_arc, "Round half circles").on_hover_text("Come onto the thread and leave it round a half circle that meets it going the way the cut goes, in place of straight in and straight out: no mark is left where the cutter arrives");
                                    ui.end_row();
                                } else {
                                    param_label(ui, "Leave on wall");
                                    mm(ui, &mut op.leave, 0.0, 20.0, "Material left on the hole's wall for a finishing pass");
                                    ui.end_row();
                                }
                            }
                            _ => {}
                        }
                    }
                    }
                });
            }
            });
            });
            ctx.data_mut(|d| d.insert_temp(op_win, still && op_open));
            ui.add_space(8.0);
        });
    }
}

/// In a row that flows onto more rows: starts the next row now if less than this much room is left on this
/// one. For a menu button, which does not move to the next row by itself as a plain button does.
fn wrap_before(ui: &mut egui::Ui, room: f32) {
    if ui.available_size_before_wrap().x < room {
        ui.end_row();
    }
}

/// The machine a CAM job is for.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Machine {
    Mill,
    Lathe,
    Wire,
    Torch(bicam::cam::torch::TorchKind),
}

/// The small pictures in the CAM tree.
#[derive(Clone, Copy, PartialEq)]
enum Glyph {
    Sheet,
    Block,
    Page,
    Gauge,
    Machine,
    Axes,
    Clamp,
    Vise,
    /// A solid: the model.
    Cube,
    /// A warning: something is wrong.
    Alert,
    /// A shield: all is well.
    Shield,
    Beam,
    Setup,
    Face,
    Contour,
    Pocket,
    Drill,
    Surface,
    Rough,
    Probe,
    Setter,
}

/// What is drawn at the right-hand end of a row of the tree.
#[derive(Clone, Copy, PartialEq)]
enum Mark {
    None,
    /// The row opens a window.
    Window,
    /// A dot saying how the toolpath stands.
    Dot(egui::Color32),
}

const TREE_GOOD: egui::Color32 = egui::Color32::from_rgb(86, 190, 120);
/// Something in the tree that is for the user to set.
const TREE_WARN: egui::Color32 = egui::Color32::from_rgb(226, 170, 70);

// ---- pictures of parameters ---------------------------------------------------------------------------------
// Every parameter in a toolpath's window has a small picture beside its name, and the one the pointer is on
// is drawn large at the head of the window with a sentence saying what it sets. The pictures are drawn, not
// stored: grey for the stock and the tool, the accent colour for the very thing the parameter sets.

/// What a parameter's picture shows.
#[derive(Clone, Copy, PartialEq)]
enum Pic {
    Name, Tool, Dia, CornerR, Taper, Flute, StickOut, HolderDia, HolderLen, Life, Edges, Spin, Feed, Plunge, Depth, StepDown, Stepover, Leave,
    Side, Zigzag, Spiral, GoingIn, Lead, Link, Tabs, Corner, Rest, Repeat, Polar, Mirror, Wrap, Lean, Chamfer, TSlot, Peck, Dwell, Drill,
    Thread, Pitch, Probe, Keep, Passes, Comp, LBar, LDia, LZ, LCut, LLeave, LNose, LGroove, LStation, LHex, LSpin, LLength, Book, Own, Stock, Heights, Bar, Kerf, Wire,
}

/// The picture for a parameter, by its name in the window, and what the parameter sets.
fn param_pic(label: &str, lathe: bool) -> (Pic, &'static str) {
    use Pic::*;
    if lathe {
        let l = match label {
            "Depth of cut" | "Each pass" | "Each layer" | "Each slice" => Some((LCut, "How much each pass takes off: the passes are this far apart, one inside the next, until the profile is reached.")),
            "Leave on diameters" => Some((LLeave, "Stock left on the diameters for a finishing pass to take.")),
            "Leave on faces" => Some((LLeave, "Stock left on the faces and shoulders for a finishing pass to take.")),
            "Leave on surface" => Some((LLeave, "Stock left all over the surface for a later pass to take.")),
            "Nose radius" => Some((LNose, "The radius on the tip of the insert. The path allows for it, so corners and tapers come out to size.")),
            "Blade width" | "Width" => Some((LGroove, "How wide the grooving or parting blade is. Each plunge cuts this width.")),
            "Station" => Some((LStation, "The turret station the tool sits in: the T number the program calls.")),
            "Across flats" => Some((LHex, "The size of the flats milled on the part, measured from one flat to the one opposite.")),
            "Point faces" => Some((LHex, "How many flats are milled round the part: 6 for a hexagon, 4 for a square.")),
            "Surface speed" => Some((LSpin, "The cutting speed at the surface. The spindle speeds up as the tool nears the centre to keep it.")),
            "Spindle" => Some((LSpin, "How fast the spindle turns the part.")),
            "From Z" | "At Z" | "First at" => Some((LZ, "Where along the part this starts, measured in Z from the zero.")),
            "To Z" | "Stop at Z" => Some((LZ, "Where along the part this ends, measured in Z from the zero.")),
            "Depth" => Some((LZ, "How deep the tool goes into the part.")),
            "Length" | "Along the part" => Some((LLength, "How far along the part this reaches.")),
            "Hole diameter" | "Inner diameter" | "Hole already there" => Some((LDia, "The diameter of the hole in the part: the tool starts from it and does not cut air inside it.")),
            "Stands out" | "Holder leads by" => Some((StickOut, "How far the tool reaches out of its holder. Collision checks use it.")),
            "Name" => Some((Name, "What the toolpath is called in the list and in the program.")),
            "Feed" => Some((Feed, "How fast the tool moves along the part while cutting.")),
            "Taper" => Some((Taper, "The angle of the taper cut.")),
            "Off centre (Y)" => Some((Polar, "How far off the centre line the tool works, on a lathe with a Y axis.")),
            "On a circle of" => Some((Polar, "The diameter of the circle the holes or features sit on.")),
            "How many" => Some((Polar, "How many there are, spaced evenly round the part.")),
            "Tool diameter" => Some((Dia, "The diameter of the driven tool.")),
            "Tool speed" => Some((Spin, "How fast the driven tool turns.")),
            "Grip at B" | "Press in" | "Round by" | "Allow for it" => Some((LBar, "How the part is held and supported while this is done.")),
            _ => None,
        };
        if let Some(l) = l {
            return l;
        }
    }
    match (PARAM_MACHINE.load(std::sync::atomic::Ordering::Relaxed), label) {
        (2, "Lead-in") => return (Lead, "How far off the part the cut is started, so that the pierce mark is left in the scrap."),
        (2, "Feed") => return (Feed, "How fast the head moves along the cut."),
        (1, "Lead-in") => return (Lead, "The way the wire comes onto the outline from its start hole."),
        (1, "Feed") => return (Feed, "How fast the wire moves along the cut on the first pass."),
        _ => {}
    }
    match label {
        "Kerf" => (Kerf, "How wide a slot the cut leaves. The path is set half of it off the outline, so the part comes out to size."),
        "Allowed for" => (Kerf, "Whether the program allows for the kerf itself, or leaves it to the control."),
        "Overcut" => (Kerf, "How far the cut runs on past where it began, so the part drops free."),
        "Pierce wait" => (Dwell, "How long the head waits after it is switched on, to pierce through before it moves."),
        "Wire diameter" => (Wire, "How thick the wire is."),
        "Spark gap" => (Wire, "The gap the spark jumps between the wire and the work. The wire runs this much further off the outline."),
        "First offset" => (Passes, "The first of the control's offset numbers the passes use, one for each pass."),
        "Name" => (Name, "What the toolpath is called in the list and in the program."),
        "Description" | "From library" => (Book, "The tool as it is described, or taken ready-made from the tool library."),
        "Tool" | "Probe" => (Tool, "Which tool cuts this toolpath: its number in the machine, its kind and its size."),
        "Diameter" | "Tool diameter" | "Hole diameter" | "Inner diameter" | "Tip diameter" | "Width" => (Dia, "The diameter, measured across."),
        "Corner radius" | "Nose radius" => (CornerR, "The radius on the corner of the cutter. Floors come out with this radius where they meet a wall."),
        "Taper" => (Taper, "The angle of a tapered cutter's side, or of the cut."),
        "Cutting length" => (Flute, "How much of the tool has cutting edges. A cut deeper than this would rub on the shank."),
        "Sticks out" | "Stands out" => (StickOut, "How far the tool reaches out of its holder. Collision checks use it."),
        "Holder diameter" | "Shank width" => (HolderDia, "How wide the holder is. Collision checks keep it off the part and the holding devices."),
        "Holder length" => (HolderLen, "How long the holder is, up to the spindle nose."),
        "Tool life" => (Life, "How long the tool may cut before it is worn out. The job says when a tool will not last."),
        "Cutting edges" => (Edges, "How many flutes the cutter has. Feed per tooth is worked out from it."),
        "Spindle" | "Tool speed" | "Surface speed" => (Spin, "How fast the tool turns."),
        "Feed" => (Feed, "How fast the tool moves sideways while cutting."),
        "Plunge feed" => (Plunge, "How fast the tool goes down into the material."),
        "Depth" | "Engrave depth" | "Depth limit" | "At Z" | "From Z" | "To Z" | "Stop at Z" => (Depth, "How deep the tool cuts, measured down from the top of the stock."),
        "Step down" | "Each layer" | "Each pass" | "Each slice" | "Depth of cut" => (StepDown, "How much deeper each layer goes. The depth is reached in steps of this size."),
        "Stepover" | "Each circle" => (Stepover, "How far apart neighbouring passes are. Smaller is smoother and slower."),
        "Leave on walls" | "Leave on wall" | "Leave on surface" | "Leave on model" | "Leave on diameters" | "Leave on faces" | "Each skim takes" => (Leave, "Stock left on for a later finishing pass to take."),
        "Side" => (Side, "Which side of the outline the tool runs on: outside it, inside it, or with its middle on the line."),
        "Pattern" | "Passes run" => (Zigzag, "The pattern the passes are laid in over the area."),
        "Clearing" => (Spiral, "How the area is cleared: in rings following the outline, or back and forth."),
        "Going in" => (GoingIn, "How the tool gets down into the material: straight down, down a ramp, or round a helix."),
        "Lead-in" | "Lead arcs" => (Lead, "The move that brings the cut onto the outline, so that no mark is left where it starts."),
        "Between passes" => (Link, "How the tool gets from the end of one pass to the start of the next."),
        "Tabs" | "Tab" | "Joint" => (Tabs, "Small bridges left uncut so the part stays held in the stock until it is broken out."),
        "Corners" | "At corners" | "Inside corners" | "Outside corners" | "A corner is" | "Waits for" | "Loop size" | "Slow for" => (Corner, "What the path does at a corner: goes sharp to the point, or rolls round it."),
        "Rest machining" | "Rest: after a" | "Corners: after a" => (Rest, "Cuts only what a bigger tool before it could not reach, in corners and narrow places."),
        "Repeat" | "How many" => (Repeat, "The toolpath repeated in rows and columns, this many times, this far apart."),
        "Round a point" | "On a circle of" | "First at" | "Off centre (Y)" => (Polar, "The toolpath repeated round a point, evenly spaced on a circle."),
        "Mirror" => (Mirror, "The toolpath made again as its mirror image across a line."),
        "Wrap round" | "Winds round" => (Wrap, "The flat toolpath wrapped round a cylinder on a rotary axis."),
        "Lean from walls" | "Lean to surface" | "Tool from" | "Wall leans" | "Wire's top leans" | "4-axis" | "Only flatter than" | "Only steeper than" => (Lean, "The tool, wire or wall leaned over at an angle from upright."),
        "Chamfer" => (Chamfer, "A bevel cut along the edge of the outline, this wide."),
        "Undercut" | "Slot width" => (TSlot, "A slot wider below than at the top, cut with a T-slot or keyseat cutter."),
        "Peck" => (Peck, "How far the drill goes down before it draws back to clear the chips."),
        "Dwell" => (Dwell, "How long the tool waits at the bottom of the hole before it comes out."),
        "Cycle" => (Drill, "The kind of hole cycle: drill, peck, tap, bore or mill the hole."),
        "Thread" | "Hand" | "Starts" | "On and off" => (Thread, "The thread that is cut: its size, its hand and how the cutter comes on and off it."),
        "Pitch" => (Pitch, "The distance from one thread crest to the next."),
        "Measure" | "Material in X" | "Material in Y" | "Starts off by" | "Result" | "Middle within" | "Correct tool" | "Print" | "Broken beyond" | "Size within" | "Position within" => (Probe, "What the probe touches and measures, and what is done with the measurement."),
        "Keep" => (Keep, "Which side of the cut is the part you keep: what is inside the outline, or what is outside it."),
        "Passes" | "No-core" => (Passes, "How many times the outline is gone round: a first cut and skim passes, each a little nearer."),
        "Tool radius" => (Comp, "Whether the program allows for the tool's radius itself, or leaves it to the control (G41, G42)."),
        "Core radius" => (Spiral, "The middle left uncut, or already open, that the passes need not cover."),
        "Extra on sides" => (Stock, "How much bigger than the part the stock is on each side."),
        "Extra on top" => (Stock, "How much stock stands above the top of the part, to be faced off."),
        "Extra underneath" => (Stock, "How much stock is left under the part."),
        "Part thickness" => (Stock, "How thick the part is, from its top face to its underside."),
        "Clearance" => (Heights, "The height the tool travels at between cuts, clear of the part and whatever holds it."),
        "Retract" => (Heights, "The height the tool draws back to between moves close together, just above the stock."),
        "Bar diameter" => (Bar, "How thick the bar is before anything is turned off it."),
        "Bar stands out" => (Bar, "How far the bar stands out of the chuck."),
        "Extra on the face" => (Bar, "Stock left on the end of the bar for the facing cut to take."),
        "Left on the back" => (Bar, "Stock left at the chuck end, behind the part."),
        _ => (Own, "One of the settings in this window. Point at its value to read what it does."),
    }
}

/// Draws one picture into a rectangle.
fn paint_pic(p: &egui::Painter, r: egui::Rect, pic: Pic, ink: egui::Color32, hi: egui::Color32) {
    let big = r.height() > 40.0;
    let w: f32 = if big { 1.6 } else { 1.0 };
    let metal = ink.gamma_multiply(0.22);
    let at = |x: f32, y: f32| egui::pos2(r.left() + x * r.width(), r.top() + y * r.height());
    let line = |pts: &[(f32, f32)], on: bool| {
        p.add(egui::Shape::line(pts.iter().map(|q| at(q.0, q.1)).collect(), egui::Stroke::new(if on { w * 1.5 } else { w }, if on { hi } else { ink })));
    };
    let block = |x0: f32, y0: f32, x1: f32, y1: f32| {
        p.rect_filled(egui::Rect::from_two_pos(at(x0, y0), at(x1, y1)), 0.0, metal);
    };
    let frame = |x0: f32, y0: f32, x1: f32, y1: f32, on: bool| line(&[(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)], on);
    let ring = |x: f32, y: f32, rad: f32, on: bool| {
        p.circle_stroke(at(x, y), rad * r.height(), egui::Stroke::new(if on { w * 1.5 } else { w }, if on { hi } else { ink }));
    };
    let dot = |x: f32, y: f32, rad: f32| {
        p.circle_filled(at(x, y), rad * r.height(), hi);
    };
    // an arrow, its head at the far end
    let arrow = |a: (f32, f32), b: (f32, f32)| {
        let (pa, pb) = (at(a.0, a.1), at(b.0, b.1));
        let d = (pb - pa).normalized();
        let n = egui::vec2(-d.y, d.x);
        let h = if big { 6.0 } else { 3.0 };
        let s = egui::Stroke::new(w * 1.5, hi);
        p.line_segment([pa, pb], s);
        p.line_segment([pb, pb - d * h + n * h * 0.6], s);
        p.line_segment([pb, pb - d * h - n * h * 0.6], s);
    };
    // a dimension: an arrow at both ends
    let dim = |a: (f32, f32), b: (f32, f32)| {
        arrow(a, b);
        arrow(b, a);
    };
    // an end mill, standing, its tip at `tip`
    let tool = |x: f32, half: f32, top: f32, tip: f32, on: bool| {
        block(x - half, top, x + half, tip);
        frame(x - half, top, x + half, tip, on);
    };
    let arc = |x: f32, y: f32, rx: f32, ry: f32, from: f32, to: f32, on: bool| {
        let pts: Vec<(f32, f32)> = (0..=12).map(|k| { let a = (from + (to - from) * k as f32 / 12.0).to_radians(); (x + rx * a.cos(), y + ry * a.sin()) }).collect();
        line(&pts, on);
    };
    // the stock, seen from the side, with a pocket cut in it down to `floor`
    let pocket = |floor: f32| {
        block(0.05, 0.4, 0.3, 0.95);
        block(0.7, 0.4, 0.95, 0.95);
        block(0.3, floor, 0.7, 0.95);
        line(&[(0.05, 0.4), (0.3, 0.4), (0.3, floor), (0.7, floor), (0.7, 0.4), (0.95, 0.4)], false);
    };
    // a turned part in its chuck, seen from the side
    let bar = || {
        block(0.04, 0.2, 0.2, 0.8);
        frame(0.04, 0.2, 0.2, 0.8, false);
        block(0.2, 0.3, 0.6, 0.7);
        block(0.6, 0.4, 0.9, 0.6);
        line(&[(0.2, 0.3), (0.6, 0.3), (0.6, 0.4), (0.9, 0.4), (0.9, 0.6), (0.6, 0.6), (0.6, 0.7), (0.2, 0.7)], false);
    };
    match pic {
        Pic::Own => {
            // (what has no drawing of its own: the picture of the branch it is in)
            let g = p.ctx().data(|d| d.get_temp::<Glyph>(egui::Id::new("param_glyph")));
            if let Some(g) = g {
                let side = r.height().min(r.width()) * 0.9;
                paint_glyph(p, egui::Rect::from_center_size(r.center(), egui::vec2(side, side)), g, ink);
            }
        }
        Pic::Stock => {
            block(0.1, 0.15, 0.9, 0.85);
            frame(0.1, 0.15, 0.9, 0.85, false);
            frame(0.25, 0.32, 0.75, 0.68, true);
        }
        Pic::Heights => {
            block(0.05, 0.75, 0.95, 0.95);
            line(&[(0.05, 0.75), (0.95, 0.75)], false);
            line(&[(0.1, 0.25), (0.9, 0.25)], true);
            dim((0.5, 0.75), (0.5, 0.25));
        }
        Pic::Bar => {
            bar();
            dim((0.4, 0.3), (0.4, 0.7));
        }
        Pic::Kerf => {
            block(0.05, 0.1, 0.4, 0.9);
            block(0.6, 0.1, 0.95, 0.9);
            line(&[(0.4, 0.1), (0.4, 0.9)], false);
            line(&[(0.6, 0.1), (0.6, 0.9)], false);
            dim((0.4, 0.5), (0.6, 0.5));
        }
        Pic::Wire => {
            block(0.6, 0.1, 0.95, 0.9);
            line(&[(0.6, 0.1), (0.6, 0.9)], false);
            ring(0.35, 0.5, 0.26, true);
        }
        Pic::Name => {
            line(&[(0.1, 0.3), (0.65, 0.3), (0.9, 0.5), (0.65, 0.7), (0.1, 0.7), (0.1, 0.3)], false);
            line(&[(0.2, 0.44), (0.55, 0.44)], true);
            line(&[(0.2, 0.57), (0.45, 0.57)], true);
        }
        Pic::Book => {
            frame(0.15, 0.2, 0.85, 0.8, false);
            line(&[(0.5, 0.2), (0.5, 0.8)], false);
            line(&[(0.22, 0.38), (0.43, 0.38)], true);
            line(&[(0.22, 0.52), (0.43, 0.52)], true);
            line(&[(0.57, 0.38), (0.78, 0.38)], true);
        }
        Pic::Tool => {
            block(0.05, 0.7, 0.95, 0.95);
            line(&[(0.05, 0.7), (0.95, 0.7)], false);
            tool(0.5, 0.2, 0.05, 0.3, false);
            tool(0.5, 0.12, 0.3, 0.7, true);
        }
        Pic::Dia => {
            tool(0.5, 0.2, 0.05, 0.6, false);
            line(&[(0.3, 0.66), (0.3, 0.9)], false);
            line(&[(0.7, 0.66), (0.7, 0.9)], false);
            dim((0.3, 0.8), (0.7, 0.8));
        }
        Pic::CornerR => {
            block(0.3, 0.05, 0.7, 0.6);
            line(&[(0.3, 0.05), (0.3, 0.6)], false);
            line(&[(0.7, 0.05), (0.7, 0.6)], false);
            line(&[(0.45, 0.8), (0.55, 0.8)], false);
            arc(0.45, 0.6, 0.15, 0.2, 90.0, 180.0, true);
            arc(0.55, 0.6, 0.15, 0.2, 0.0, 90.0, true);
        }
        Pic::Taper => {
            line(&[(0.3, 0.05), (0.7, 0.05)], false);
            line(&[(0.44, 0.85), (0.56, 0.85)], false);
            line(&[(0.3, 0.05), (0.44, 0.85)], true);
            line(&[(0.7, 0.05), (0.56, 0.85)], true);
            line(&[(0.7, 0.05), (0.7, 0.85)], false);
        }
        Pic::Flute => {
            tool(0.4, 0.14, 0.05, 0.9, false);
            for k in 0..4 {
                let y = 0.5 + k as f32 * 0.1;
                line(&[(0.26, y + 0.08), (0.54, y)], false);
            }
            dim((0.75, 0.45), (0.75, 0.9));
        }
        Pic::StickOut => {
            tool(0.4, 0.26, 0.05, 0.35, false);
            tool(0.4, 0.1, 0.35, 0.9, false);
            dim((0.8, 0.35), (0.8, 0.9));
        }
        Pic::HolderDia => {
            tool(0.5, 0.3, 0.1, 0.5, true);
            tool(0.5, 0.1, 0.5, 0.75, false);
            dim((0.2, 0.9), (0.8, 0.9));
        }
        Pic::HolderLen => {
            tool(0.4, 0.26, 0.08, 0.6, true);
            tool(0.4, 0.1, 0.6, 0.92, false);
            dim((0.8, 0.08), (0.8, 0.6));
        }
        Pic::Life => {
            ring(0.5, 0.5, 0.38, false);
            line(&[(0.5, 0.5), (0.5, 0.24)], true);
            line(&[(0.5, 0.5), (0.62, 0.58)], true);
        }
        Pic::Edges => {
            ring(0.5, 0.5, 0.4, false);
            for k in 0..4 {
                let a = (k as f32 * 90.0 + 20.0).to_radians();
                let q = r.height() / r.width();
                line(&[(0.5, 0.5), (0.5 + 0.4 * q * a.cos(), 0.5 + 0.4 * a.sin())], true);
            }
        }
        Pic::Spin => {
            tool(0.5, 0.13, 0.3, 0.92, false);
            arc(0.5, 0.2, 0.3, 0.12, 20.0, 330.0, true);
            arrow((0.76, 0.12), (0.79, 0.2));
        }
        Pic::Feed => {
            block(0.05, 0.6, 0.95, 0.95);
            line(&[(0.05, 0.6), (0.95, 0.6)], false);
            tool(0.3, 0.1, 0.05, 0.75, false);
            arrow((0.5, 0.4), (0.9, 0.4));
        }
        Pic::Plunge => {
            block(0.05, 0.65, 0.95, 0.95);
            line(&[(0.05, 0.65), (0.95, 0.65)], false);
            tool(0.35, 0.1, 0.05, 0.5, false);
            arrow((0.65, 0.15), (0.65, 0.6));
        }
        Pic::Depth => {
            pocket(0.8);
            dim((0.5, 0.4), (0.5, 0.8));
        }
        Pic::StepDown => {
            pocket(0.9);
            line(&[(0.3, 0.52), (0.7, 0.52)], false);
            line(&[(0.3, 0.78), (0.7, 0.78)], false);
            dim((0.5, 0.52), (0.5, 0.78));
        }
        Pic::Stepover => {
            frame(0.08, 0.1, 0.92, 0.9, false);
            for k in 0..3 {
                let y = 0.22 + k as f32 * 0.28;
                line(&[(0.16, y), (0.84, y)], false);
            }
            dim((0.5, 0.22), (0.5, 0.5));
        }
        Pic::Leave => {
            block(0.05, 0.15, 0.35, 0.9);
            block(0.35, 0.7, 0.95, 0.9);
            line(&[(0.35, 0.15), (0.35, 0.7), (0.95, 0.7)], false);
            line(&[(0.47, 0.15), (0.47, 0.56), (0.95, 0.56)], true);
        }
        Pic::Side => {
            frame(0.25, 0.25, 0.75, 0.75, false);
            block(0.25, 0.25, 0.75, 0.75);
            ring(0.86, 0.5, 0.14, true);
            ring(0.5, 0.5, 0.1, false);
        }
        Pic::Zigzag => {
            frame(0.08, 0.1, 0.92, 0.9, false);
            line(&[(0.18, 0.24), (0.82, 0.24), (0.82, 0.42), (0.18, 0.42), (0.18, 0.6), (0.82, 0.6), (0.82, 0.78), (0.18, 0.78)], true);
        }
        Pic::Spiral => {
            frame(0.08, 0.1, 0.92, 0.9, false);
            line(&[(0.2, 0.25), (0.8, 0.25), (0.8, 0.75), (0.2, 0.75), (0.2, 0.4), (0.66, 0.4), (0.66, 0.6), (0.34, 0.6), (0.34, 0.5), (0.5, 0.5)], true);
        }
        Pic::GoingIn => {
            block(0.05, 0.4, 0.95, 0.95);
            line(&[(0.05, 0.4), (0.95, 0.4)], false);
            line(&[(0.2, 0.3), (0.8, 0.5), (0.2, 0.65), (0.8, 0.8)], true);
            arrow((0.6, 0.75), (0.8, 0.8));
        }
        Pic::Lead => {
            block(0.05, 0.1, 0.95, 0.5);
            line(&[(0.05, 0.5), (0.95, 0.5)], false);
            arc(0.5, 0.5, 0.22, 0.35, 90.0, 0.0, true);
            dot(0.5, 0.85, 0.05);
            arrow((0.72, 0.56), (0.72, 0.5));
        }
        Pic::Link => {
            line(&[(0.1, 0.75), (0.4, 0.75)], false);
            line(&[(0.6, 0.75), (0.9, 0.75)], false);
            arc(0.5, 0.75, 0.1, 0.45, 180.0, 360.0, true);
        }
        Pic::Tabs => {
            block(0.05, 0.25, 0.95, 0.7);
            line(&[(0.05, 0.25), (0.95, 0.25)], false);
            line(&[(0.05, 0.7), (0.25, 0.7)], false);
            line(&[(0.45, 0.7), (0.6, 0.7)], false);
            line(&[(0.8, 0.7), (0.95, 0.7)], false);
            frame(0.25, 0.7, 0.45, 0.9, true);
            frame(0.6, 0.7, 0.8, 0.9, true);
        }
        Pic::Corner => {
            line(&[(0.15, 0.85), (0.15, 0.2), (0.85, 0.2)], false);
            line(&[(0.32, 0.85), (0.32, 0.55)], true);
            arc(0.52, 0.55, 0.2, 0.2, 180.0, 270.0, true);
            line(&[(0.52, 0.35), (0.85, 0.35)], true);
        }
        Pic::Rest => {
            block(0.1, 0.1, 0.9, 0.22);
            block(0.1, 0.22, 0.2, 0.9);
            line(&[(0.9, 0.22), (0.2, 0.22), (0.2, 0.9)], false);
            ring(0.5, 0.6, 0.36, false);
            line(&[(0.2, 0.22), (0.36, 0.22)], true);
            line(&[(0.2, 0.22), (0.2, 0.42)], true);
            arc(0.5, 0.6, 0.36 * r.height() / r.width(), 0.36, 210.0, 250.0, true);
        }
        Pic::Repeat => {
            for j in 0..2 {
                for i in 0..3 {
                    let (x, y) = (0.12 + i as f32 * 0.28, 0.16 + j as f32 * 0.4);
                    frame(x, y, x + 0.2, y + 0.28, i + j > 0);
                }
            }
        }
        Pic::Polar => {
            let q = r.height() / r.width();
            ring(0.5, 0.5, 0.34, false);
            for k in 0..6 {
                let a = (k as f32 * 60.0).to_radians();
                dot(0.5 + 0.34 * q * a.cos(), 0.5 + 0.34 * a.sin(), 0.07);
            }
        }
        Pic::Mirror => {
            line(&[(0.12, 0.75), (0.12, 0.25), (0.38, 0.75), (0.12, 0.75)], false);
            for k in 0..5 {
                let y = 0.1 + k as f32 * 0.18;
                line(&[(0.5, y), (0.5, y + 0.09)], false);
            }
            line(&[(0.88, 0.75), (0.88, 0.25), (0.62, 0.75), (0.88, 0.75)], true);
        }
        Pic::Wrap => {
            block(0.15, 0.3, 0.85, 0.7);
            line(&[(0.15, 0.3), (0.85, 0.3)], false);
            line(&[(0.15, 0.7), (0.85, 0.7)], false);
            arc(0.15, 0.5, 0.06, 0.2, 0.0, 360.0, false);
            arc(0.85, 0.5, 0.06, 0.2, -90.0, 90.0, false);
            line(&[(0.3, 0.7), (0.42, 0.3)], true);
            line(&[(0.48, 0.7), (0.6, 0.3)], true);
            line(&[(0.66, 0.7), (0.78, 0.3)], true);
        }
        Pic::Lean => {
            block(0.05, 0.75, 0.95, 0.95);
            line(&[(0.05, 0.75), (0.95, 0.75)], false);
            line(&[(0.5, 0.75), (0.5, 0.1)], false);
            line(&[(0.45, 0.75), (0.7, 0.12), (0.82, 0.18), (0.57, 0.75)], true);
            arc(0.5, 0.75, 0.2, 0.42, -90.0, -62.0, true);
        }
        Pic::Chamfer => {
            block(0.05, 0.6, 0.95, 0.95);
            block(0.05, 0.4, 0.5, 0.6);
            line(&[(0.05, 0.4), (0.5, 0.4)], false);
            line(&[(0.66, 0.6), (0.95, 0.6)], false);
            line(&[(0.5, 0.4), (0.66, 0.6)], true);
            line(&[(0.58, 0.5), (0.72, 0.1), (0.92, 0.1), (0.74, 0.6)], false);
        }
        Pic::TSlot => {
            block(0.05, 0.2, 0.95, 0.95);
            p.rect_filled(egui::Rect::from_two_pos(at(0.42, 0.2), at(0.58, 0.55)), 0.0, p.ctx().style().visuals.window_fill);
            p.rect_filled(egui::Rect::from_two_pos(at(0.25, 0.55), at(0.75, 0.78)), 0.0, p.ctx().style().visuals.window_fill);
            line(&[(0.05, 0.2), (0.42, 0.2), (0.42, 0.55), (0.25, 0.55), (0.25, 0.78), (0.75, 0.78), (0.75, 0.55), (0.58, 0.55), (0.58, 0.2), (0.95, 0.2)], true);
        }
        Pic::Peck | Pic::Dwell | Pic::Drill => {
            block(0.05, 0.35, 0.38, 0.95);
            block(0.62, 0.35, 0.95, 0.95);
            line(&[(0.05, 0.35), (0.38, 0.35), (0.38, 0.95)], false);
            line(&[(0.95, 0.35), (0.62, 0.35), (0.62, 0.95)], false);
            line(&[(0.4, 0.05), (0.4, 0.6), (0.5, 0.72), (0.6, 0.6), (0.6, 0.05)], pic == Pic::Drill);
            if pic == Pic::Peck {
                for k in 0..3 {
                    let y = 0.45 + k as f32 * 0.14;
                    line(&[(0.7, y), (0.82, y)], true);
                }
                dim((0.88, 0.45), (0.88, 0.59));
            }
            if pic == Pic::Dwell {
                ring(0.8, 0.2, 0.14, true);
                line(&[(0.8, 0.2), (0.8, 0.11)], true);
                line(&[(0.8, 0.2), (0.85, 0.23)], true);
            }
        }
        Pic::Thread | Pic::Pitch => {
            block(0.05, 0.6, 0.95, 0.95);
            let mut pts = vec![(0.05, 0.6)];
            for k in 0..5 {
                let x = 0.05 + k as f32 * 0.18;
                pts.push((x + 0.09, 0.3));
                pts.push((x + 0.18, 0.6));
            }
            line(&pts, pic == Pic::Thread);
            if pic == Pic::Pitch {
                dim((0.32, 0.15), (0.5, 0.15));
            }
        }
        Pic::Probe => {
            block(0.6, 0.3, 0.95, 0.95);
            line(&[(0.6, 0.95), (0.6, 0.3), (0.95, 0.3)], false);
            tool(0.3, 0.12, 0.05, 0.3, false);
            line(&[(0.3, 0.3), (0.3, 0.6)], false);
            dot(0.3, 0.66, 0.08);
            arrow((0.38, 0.66), (0.58, 0.66));
        }
        Pic::Keep => {
            frame(0.08, 0.1, 0.92, 0.9, false);
            frame(0.3, 0.3, 0.7, 0.7, true);
            for k in 0..3 {
                let d = k as f32 * 0.13;
                line(&[(0.32 + d, 0.68), (0.42 + d, 0.32)], true);
            }
        }
        Pic::Passes => {
            frame(0.1, 0.12, 0.9, 0.88, false);
            frame(0.2, 0.24, 0.8, 0.76, true);
            frame(0.3, 0.36, 0.7, 0.64, true);
        }
        Pic::Comp => {
            block(0.05, 0.6, 0.95, 0.95);
            line(&[(0.05, 0.6), (0.95, 0.6)], false);
            ring(0.5, 0.4, 0.2, false);
            line(&[(0.05, 0.4), (0.95, 0.4)], true);
            dim((0.5, 0.4), (0.5, 0.6));
        }
        Pic::LBar => {
            bar();
            line(&[(0.04, 0.5), (0.96, 0.5)], true);
        }
        Pic::LDia => {
            bar();
            dim((0.75, 0.4), (0.75, 0.6));
        }
        Pic::LZ => {
            bar();
            line(&[(0.6, 0.12), (0.6, 0.88)], true);
            arrow((0.92, 0.88), (0.62, 0.88));
        }
        Pic::LLength => {
            bar();
            dim((0.6, 0.86), (0.9, 0.86));
        }
        Pic::LCut => {
            bar();
            line(&[(0.6, 0.12), (0.96, 0.12)], false);
            line(&[(0.6, 0.26), (0.96, 0.26)], false);
            dim((0.78, 0.12), (0.78, 0.4));
        }
        Pic::LLeave => {
            bar();
            line(&[(0.2, 0.22), (0.66, 0.22), (0.66, 0.32), (0.96, 0.32)], true);
        }
        Pic::LNose => {
            line(&[(0.3, 0.15), (0.75, 0.3), (0.6, 0.75)], false);
            line(&[(0.3, 0.15), (0.2, 0.6), (0.48, 0.8)], false);
            arc(0.52, 0.72, 0.09, 0.1, 20.0, 150.0, true);
            ring(0.52, 0.72, 0.1, true);
        }
        Pic::LGroove => {
            block(0.05, 0.55, 0.38, 0.95);
            block(0.62, 0.55, 0.95, 0.95);
            block(0.38, 0.8, 0.62, 0.95);
            line(&[(0.05, 0.55), (0.38, 0.55), (0.38, 0.8), (0.62, 0.8), (0.62, 0.55), (0.95, 0.55)], false);
            tool(0.5, 0.1, 0.05, 0.75, false);
            dim((0.4, 0.3), (0.6, 0.3));
        }
        Pic::LStation => {
            let q = r.height() / r.width();
            let pts: Vec<(f32, f32)> = (0..=8).map(|k| { let a = (k as f32 * 45.0 + 22.5).to_radians(); (0.5 + 0.4 * q * a.cos(), 0.5 + 0.4 * a.sin()) }).collect();
            line(&pts, false);
            ring(0.5, 0.5, 0.1, false);
            line(&[pts[7], pts[8]], true);
            dot(0.5 + 0.3 * q, 0.5, 0.06);
        }
        Pic::LHex => {
            let q = r.height() / r.width();
            let pts: Vec<(f32, f32)> = (0..=6).map(|k| { let a = (k as f32 * 60.0 + 30.0).to_radians(); (0.5 + 0.42 * q * a.cos(), 0.5 + 0.42 * a.sin()) }).collect();
            line(&pts, false);
            dim((0.5 - 0.364 * q, 0.5), (0.5 + 0.364 * q, 0.5));
        }
        Pic::LSpin => {
            bar();
            arc(0.75, 0.5, 0.07, 0.34, 40.0, 320.0, true);
            arrow((0.8, 0.26), (0.81, 0.3));
        }
    }
}

/// A parameter's name with its small picture before it. Pointing at either shows the picture large at the
/// head of the window (see [`param_panel`]).
fn param_label(ui: &mut egui::Ui, label: &'static str) -> egui::Response {
    let lathe = ui.ctx().data(|d| d.get_temp::<bool>(egui::Id::new("param_lathe")).unwrap_or(false));
    let (pic, says) = param_pic(label, lathe);
    let (ink, hi) = (ui.visuals().weak_text_color(), scene_of(label, lathe).map_or(SCENE_COLOURS[0], |(_, k)| SCENE_COLOURS[k % SCENE_COLOURS.len()]));
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 5.0;
        let (rect, icon) = ui.allocate_exact_size(egui::vec2(40.0, 28.0) * ps(), egui::Sense::hover());
        paint_pic(ui.painter(), rect, pic, ink, hi);
        let text = ui.label(label);
        if icon.hovered() || text.hovered() {
            ui.ctx().data_mut(|d| d.insert_temp(pid("param_shown"), label));
        }
        // where this row is, for the leader line that joins it to the diagram
        if scene_of(label, lathe).is_some() && ui.clip_rect().contains(text.rect.center()) {
            let y = text.rect.center().y;
            ui.ctx().data_mut(|d| d.get_temp_mut_or_default::<Vec<(&'static str, f32)>>(pid("param_rows")).push((label, y)));
        }
        icon.on_hover_text(says).union(text)
    })
    .inner
}

/// A diagram that shows several parameters at once, each in its own colour: the tool and its holder, the
/// cut in the stock, or how the tool moves. The colour of a parameter here is the colour of its small
/// picture in the list.
#[derive(Clone, Copy, PartialEq)]
enum Scene {
    Tool,
    Cut,
    Move,
    TurnCut,
    TurnMove,
    Stock,
    Heights,
    Bar,
    Torch,
    Wire,
}

const SCENE_COLOURS: [egui::Color32; 6] = [
    egui::Color32::from_rgb(77, 163, 255),
    egui::Color32::from_rgb(255, 159, 67),
    egui::Color32::from_rgb(62, 207, 142),
    egui::Color32::from_rgb(255, 92, 92),
    egui::Color32::from_rgb(179, 136, 255),
    egui::Color32::from_rgb(242, 201, 76),
];

/// The names a scene's colours stand for, in order.
fn scene_names(scene: Scene) -> &'static [&'static str] {
    match scene {
        Scene::Tool => &["Diameter", "Cutting length", "Sticks out", "Holder diameter", "Holder length", "Corner radius"],
        Scene::Cut => &["Depth", "Step down", "Stepover", "Leave on walls"],
        Scene::Move => &["Spindle", "Feed", "Plunge feed"],
        Scene::TurnCut => &["Depth of cut", "Leave on diameters", "Leave on faces", "From Z", "To Z"],
        Scene::TurnMove => &["Surface speed", "Feed"],
        Scene::Stock => &["Extra on sides", "Extra on top", "Extra underneath", "Part thickness"],
        Scene::Heights => &["Clearance", "Retract"],
        Scene::Bar => &["Bar diameter", "Bar stands out", "Extra on the face", "Left on the back"],
        Scene::Torch => &["Kerf", "Lead-in", "Overcut", "Joint"],
        Scene::Wire => &["Wire diameter", "Spark gap", "Each skim takes", "Lead-in"],
    }
}

/// The scene a parameter is drawn in, and which of its colours it has.
fn scene_of(label: &str, lathe: bool) -> Option<(Scene, usize)> {
    let found = |scene: Scene, label: &str| scene_names(scene).iter().position(|n| *n == label).map(|k| (scene, k));
    if lathe {
        let label = match label {
            "Each pass" | "Each slice" | "Each layer" => "Depth of cut",
            "Leave on surface" => "Leave on diameters",
            "Stop at Z" => "To Z",
            "Spindle" => "Surface speed",
            l => l,
        };
        return found(Scene::TurnCut, label).or_else(|| found(Scene::TurnMove, label)).or_else(|| found(Scene::Bar, label));
    }
    // (a wire or a torch: its own diagram first, for the names it shares with a mill)
    match PARAM_MACHINE.load(std::sync::atomic::Ordering::Relaxed) {
        1 => {
            if let Some(f) = found(Scene::Wire, label) {
                return Some(f);
            }
        }
        2 => {
            if let Some(f) = found(Scene::Torch, label) {
                return Some(f);
            }
        }
        _ => {}
    }
    let label = match label {
        "Tip diameter" => "Diameter",
        "Leave on wall" => "Leave on walls",
        l => l,
    };
    found(Scene::Tool, label).or_else(|| found(Scene::Cut, label)).or_else(|| found(Scene::Move, label)).or_else(|| found(Scene::Stock, label)).or_else(|| found(Scene::Heights, label))
}

/// Where in a scene a parameter's leader line ends: on its dimension or its mark, as a part of the scene's
/// width and height.
fn scene_anchor(scene: Scene, k: usize) -> (f32, f32) {
    let all: &[(f32, f32)] = match scene {
        Scene::Tool => &[(0.4, 0.94), (0.66, 0.73), (0.8, 0.6), (0.3, 0.04), (0.16, 0.23), (0.41, 0.85)],
        Scene::Cut => &[(0.12, 0.67), (0.72, 0.75), (0.32, 0.2), (0.2, 0.68)],
        Scene::Move => &[(0.17, 0.14), (0.52, 0.55), (0.18, 0.48)],
        Scene::TurnCut => &[(0.74, 0.345), (0.3, 0.33), (0.53, 0.37), (0.92, 0.15), (0.5, 0.15)],
        Scene::TurnMove => &[(0.54, 0.5), (0.66, 0.2)],
        Scene::Stock => &[(0.1, 0.55), (0.5, 0.3), (0.5, 0.8), (0.7, 0.55)],
        Scene::Heights => &[(0.15, 0.2), (0.15, 0.55)],
        Scene::Bar => &[(0.55, 0.5), (0.3, 0.8), (0.875, 0.42), (0.23, 0.42)],
        Scene::Torch => &[(0.7, 0.27), (0.4, 0.16), (0.48, 0.27), (0.9, 0.58)],
        Scene::Wire => &[(0.3, 0.26), (0.46, 0.5), (0.53, 0.75), (0.12, 0.78)],
    };
    all.get(k).copied().unwrap_or((0.5, 0.5))
}

/// Draws a scene: every parameter in its colour, the one being looked at heavier than the rest.
fn paint_scene(p: &egui::Painter, r: egui::Rect, scene: Scene, active: Option<usize>, ink: egui::Color32) {
    let metal = ink.gamma_multiply(0.2);
    let at = |x: f32, y: f32| egui::pos2(r.left() + x * r.width(), r.top() + y * r.height());
    let col = |k: usize| SCENE_COLOURS[k % SCENE_COLOURS.len()];
    let wide = |k: usize| if active == Some(k) { 3.2_f32 } else { 1.7_f32 };
    let line = |pts: &[(f32, f32)]| {
        p.add(egui::Shape::line(pts.iter().map(|q| at(q.0, q.1)).collect(), egui::Stroke::new(1.4_f32, ink)));
    };
    let faint = |pts: &[(f32, f32)]| {
        p.add(egui::Shape::dashed_line(&pts.iter().map(|q| at(q.0, q.1)).collect::<Vec<_>>(), egui::Stroke::new(1.0_f32, ink.gamma_multiply(0.6)), 4.0, 3.0));
    };
    let block = |x0: f32, y0: f32, x1: f32, y1: f32, c: egui::Color32| {
        p.rect_filled(egui::Rect::from_two_pos(at(x0, y0), at(x1, y1)), 0.0, c);
    };
    let arrow = |a: (f32, f32), b: (f32, f32), k: usize| {
        let (pa, pb) = (at(a.0, a.1), at(b.0, b.1));
        let d = (pb - pa).normalized();
        let n = egui::vec2(-d.y, d.x);
        let s = egui::Stroke::new(wide(k), col(k));
        p.line_segment([pa, pb], s);
        p.line_segment([pb, pb - d * 7.0 + n * 4.0], s);
        p.line_segment([pb, pb - d * 7.0 - n * 4.0], s);
    };
    // a dimension in a parameter's colour: arrows both ways, and a bar across each end
    let dim = |a: (f32, f32), b: (f32, f32), k: usize| {
        arrow(a, b, k);
        arrow(b, a, k);
        let (pa, pb) = (at(a.0, a.1), at(b.0, b.1));
        let n = { let d = (pb - pa).normalized(); egui::vec2(-d.y, d.x) * 6.0 };
        let s = egui::Stroke::new(1.2_f32, col(k));
        p.line_segment([pa - n, pa + n], s);
        p.line_segment([pb - n, pb + n], s);
    };
    let coloured = |pts: &[(f32, f32)], k: usize| {
        p.add(egui::Shape::line(pts.iter().map(|q| at(q.0, q.1)).collect(), egui::Stroke::new(wide(k), col(k))));
    };
    let arc = |x: f32, y: f32, rx: f32, ry: f32, from: f32, to: f32, k: usize| {
        let pts: Vec<(f32, f32)> = (0..=16).map(|i| { let a = (from + (to - from) * i as f32 / 16.0).to_radians(); (x + rx * a.cos(), y + ry * a.sin()) }).collect();
        coloured(&pts, k);
    };
    match scene {
        Scene::Tool => {
            // the holder, the tool in it, its flutes
            block(0.3, 0.1, 0.62, 0.36, metal);
            line(&[(0.3, 0.1), (0.62, 0.1), (0.62, 0.36), (0.3, 0.36), (0.3, 0.1)]);
            block(0.4, 0.36, 0.52, 0.86, metal);
            line(&[(0.4, 0.36), (0.4, 0.83)]);
            line(&[(0.52, 0.36), (0.52, 0.83)]);
            line(&[(0.43, 0.86), (0.49, 0.86)]);
            for k in 0..5 {
                let y = 0.6 + k as f32 * 0.05;
                line(&[(0.4, y + 0.04), (0.52, y)]);
            }
            dim((0.4, 0.94), (0.52, 0.94), 0);
            dim((0.66, 0.6), (0.66, 0.86), 1);
            dim((0.8, 0.36), (0.8, 0.86), 2);
            dim((0.3, 0.04), (0.62, 0.04), 3);
            dim((0.16, 0.1), (0.16, 0.36), 4);
            arc(0.43, 0.83, 0.03, 0.03, 90.0, 180.0, 5);
            arc(0.49, 0.83, 0.03, 0.03, 0.0, 90.0, 5);
        }
        Scene::Cut => {
            // the stock with a pocket being cut, the tool in it, and where it was a pass ago
            block(0.04, 0.5, 0.2, 0.96, metal);
            block(0.84, 0.5, 0.96, 0.96, metal);
            block(0.2, 0.84, 0.84, 0.96, metal);
            line(&[(0.04, 0.5), (0.2, 0.5), (0.2, 0.84), (0.84, 0.84), (0.84, 0.5), (0.96, 0.5)]);
            faint(&[(0.2, 0.67), (0.84, 0.67)]);
            block(0.26, 0.08, 0.38, 0.84, metal);
            line(&[(0.26, 0.08), (0.26, 0.84), (0.38, 0.84), (0.38, 0.08)]);
            faint(&[(0.46, 0.08), (0.46, 0.84), (0.58, 0.84), (0.58, 0.08)]);
            dim((0.12, 0.5), (0.12, 0.84), 0);
            dim((0.72, 0.67), (0.72, 0.84), 1);
            faint(&[(0.32, 0.04), (0.32, 0.3)]);
            faint(&[(0.52, 0.04), (0.52, 0.3)]);
            dim((0.32, 0.2), (0.52, 0.2), 2);
            block(0.2, 0.52, 0.26, 0.84, col(3).gamma_multiply(if active == Some(3) { 0.9 } else { 0.45 }));
        }
        Scene::Move => {
            block(0.04, 0.7, 0.96, 0.96, metal);
            line(&[(0.04, 0.7), (0.96, 0.7)]);
            block(0.3, 0.2, 0.44, 0.78, metal);
            line(&[(0.3, 0.2), (0.3, 0.78), (0.44, 0.78), (0.44, 0.2)]);
            arc(0.37, 0.14, 0.2, 0.07, 30.0, 330.0, 0);
            arrow((0.54, 0.1), (0.56, 0.13), 0);
            arrow((0.52, 0.55), (0.9, 0.55), 1);
            arrow((0.18, 0.3), (0.18, 0.66), 2);
        }
        Scene::TurnCut => {
            // the chuck, the bar, the profile being turned, and the passes that take it there
            block(0.04, 0.2, 0.16, 0.8, metal);
            line(&[(0.04, 0.2), (0.16, 0.2), (0.16, 0.8), (0.04, 0.8), (0.04, 0.2)]);
            block(0.16, 0.36, 0.5, 0.64, metal);
            block(0.5, 0.44, 0.92, 0.56, metal);
            line(&[(0.16, 0.36), (0.5, 0.36), (0.5, 0.44), (0.92, 0.44), (0.92, 0.56), (0.5, 0.56), (0.5, 0.64), (0.16, 0.64)]);
            faint(&[(0.02, 0.5), (0.98, 0.5)]);
            faint(&[(0.16, 0.24), (0.92, 0.24), (0.92, 0.44)]);
            faint(&[(0.56, 0.31), (0.92, 0.31)]);
            faint(&[(0.56, 0.38), (0.92, 0.38)]);
            dim((0.74, 0.31), (0.74, 0.38), 0);
            coloured(&[(0.16, 0.33), (0.53, 0.33), (0.53, 0.41), (0.92, 0.41)], 1);
            coloured(&[(0.53, 0.33), (0.53, 0.41)], 2);
            coloured(&[(0.92, 0.12), (0.92, 0.9)], 3);
            coloured(&[(0.5, 0.12), (0.5, 0.9)], 4);
        }
        Scene::TurnMove => {
            block(0.04, 0.25, 0.16, 0.75, metal);
            line(&[(0.04, 0.25), (0.16, 0.25), (0.16, 0.75), (0.04, 0.75), (0.04, 0.25)]);
            block(0.16, 0.38, 0.9, 0.62, metal);
            line(&[(0.16, 0.38), (0.9, 0.38), (0.9, 0.62), (0.16, 0.62)]);
            arc(0.6, 0.5, 0.06, 0.2, 40.0, 320.0, 0);
            arrow((0.64, 0.36), (0.65, 0.39), 0);
            line(&[(0.7, 0.1), (0.8, 0.1), (0.78, 0.3), (0.72, 0.3), (0.7, 0.1)]);
            arrow((0.66, 0.2), (0.3, 0.2), 1);
        }
        Scene::Stock => {
            // the block of stock, from the side, with the part inside it
            block(0.1, 0.25, 0.9, 0.85, metal);
            line(&[(0.1, 0.25), (0.9, 0.25), (0.9, 0.85), (0.1, 0.85), (0.1, 0.25)]);
            block(0.2, 0.35, 0.8, 0.75, ink.gamma_multiply(0.35));
            faint(&[(0.2, 0.35), (0.8, 0.35), (0.8, 0.75), (0.2, 0.75), (0.2, 0.35)]);
            dim((0.1, 0.55), (0.2, 0.55), 0);
            dim((0.5, 0.25), (0.5, 0.35), 1);
            dim((0.5, 0.75), (0.5, 0.85), 2);
            dim((0.7, 0.35), (0.7, 0.75), 3);
        }
        Scene::Heights => {
            // the stock, the tool above it, and the two heights it travels at
            block(0.04, 0.7, 0.96, 0.96, metal);
            line(&[(0.04, 0.7), (0.96, 0.7)]);
            block(0.6, 0.02, 0.74, 0.55, metal);
            line(&[(0.6, 0.02), (0.6, 0.55), (0.74, 0.55), (0.74, 0.02)]);
            coloured(&[(0.15, 0.2), (0.94, 0.2)], 0);
            coloured(&[(0.15, 0.55), (0.94, 0.55)], 1);
            dim((0.3, 0.7), (0.3, 0.2), 0);
            dim((0.45, 0.7), (0.45, 0.55), 1);
        }
        Scene::Bar => {
            // the bar in the chuck: how thick, how far out, and what is faced off and left behind
            block(0.04, 0.18, 0.2, 0.72, metal);
            line(&[(0.04, 0.18), (0.2, 0.18), (0.2, 0.72), (0.04, 0.72), (0.04, 0.18)]);
            block(0.2, 0.32, 0.9, 0.58, metal);
            line(&[(0.2, 0.32), (0.9, 0.32), (0.9, 0.58), (0.2, 0.58)]);
            faint(&[(0.02, 0.45), (0.98, 0.45)]);
            dim((0.55, 0.32), (0.55, 0.58), 0);
            dim((0.2, 0.8), (0.9, 0.8), 1);
            block(0.85, 0.32, 0.9, 0.58, col(2).gamma_multiply(if active == Some(2) { 0.9 } else { 0.5 }));
            block(0.2, 0.32, 0.26, 0.58, col(3).gamma_multiply(if active == Some(3) { 0.9 } else { 0.5 }));
        }
        Scene::Torch => {
            // from above: the part, the cut round it as wide as the kerf, the way onto it and the run past its start
            block(0.25, 0.32, 0.85, 0.88, metal);
            line(&[(0.25, 0.32), (0.85, 0.32), (0.85, 0.88), (0.25, 0.88), (0.25, 0.32)]);
            let band = col(0).gamma_multiply(if active == Some(0) { 0.75 } else { 0.4 });
            block(0.2, 0.22, 0.9, 0.32, band);
            block(0.2, 0.88, 0.9, 0.98, band);
            block(0.2, 0.32, 0.25, 0.88, band);
            block(0.85, 0.32, 0.9, 0.52, band);
            block(0.85, 0.64, 0.9, 0.88, band);
            dim((0.7, 0.22), (0.7, 0.32), 0);
            coloured(&[(0.4, 0.06), (0.4, 0.27)], 1);
            p.circle_filled(at(0.4, 0.06), 4.0, col(1));
            coloured(&[(0.4, 0.27), (0.56, 0.27)], 2);
            coloured(&[(0.83, 0.52), (0.92, 0.52)], 3);
            coloured(&[(0.83, 0.64), (0.92, 0.64)], 3);
            dim((0.95, 0.52), (0.95, 0.64), 3);
        }
        Scene::Wire => {
            // from above, much enlarged: the wire beside the wall it is cutting, the gap the spark jumps, and
            // what a skim pass takes off
            block(0.5, 0.06, 0.96, 0.94, metal);
            line(&[(0.5, 0.06), (0.5, 0.94)]);
            arc(0.3, 0.5, 0.12, 0.12, 0.0, 360.0, 0);
            dim((0.18, 0.26), (0.42, 0.26), 0);
            dim((0.42, 0.5), (0.5, 0.5), 1);
            block(0.5, 0.06, 0.56, 0.94, col(2).gamma_multiply(if active == Some(2) { 0.85 } else { 0.45 }));
            arrow((0.04, 0.92), (0.24, 0.62), 3);
        }
    }
}

/// The frame of a toolpath's window, after the fashion of the big CAM systems: on the left the pages of the
/// window and a quick view of the toolpath's main numbers, on the right a large diagram of whatever
/// parameter the pointer is on, each parameter in its own colour. What is drawn after this goes between.
fn param_frame(ui: &mut egui::Ui, lathe: bool, tab: Option<&mut usize>, quick: &[(&str, String)], pages: &[&str], opens_with: Option<Scene>) {
    let ctx = ui.ctx().clone();
    ctx.data_mut(|d| d.insert_temp(egui::Id::new("param_lathe"), lathe));
    PARAM_SCOPE.store(if lathe { 2 } else { 1 }, std::sync::atomic::Ordering::Relaxed);
    popup_style(ui);
    let weak = ui.visuals().weak_text_color();
    let on_geometry = tab.as_ref().is_some_and(|t| **t == 1);
    // ---- left: the pages, and the quick view ----
    egui::SidePanel::left(ui.id().with("param_left")).exact_width(200.0 * ps()).resizable(false).show_inside(ui, |ui| {
        egui::ScrollArea::vertical().id_salt("param_left").auto_shrink(false).show(ui, |ui| {
        ui.label(RichText::new("PAGES").small().color(weak));
        let mut tab = tab;
        let page = param_page(ui).min(pages.len() - 1);
        let mut picked = None;
        for (n, name) in pages.iter().enumerate() {
            if ui.add_sized([(ui.available_width() - 2.0).max(20.0), 36.0 * ps()], egui::SelectableLabel::new(!on_geometry && page == n, *name)).clicked() {
                picked = Some(n);
                if let Some(t) = tab.as_mut() {
                    **t = 0;
                }
            }
        }
        if tab.is_some() && ui.add_sized([(ui.available_width() - 2.0).max(20.0), 36.0 * ps()], egui::SelectableLabel::new(on_geometry, "Geometry")).clicked() {
            if let Some(t) = tab.as_mut() {
                **t = 1;
            }
        }
        // (a page newly picked starts with its own diagram, not the last parameter pointed at on another)
        ctx.data_mut(|d| {
            if let Some(n) = picked {
                d.insert_temp(egui::Id::new("param_page"), n);
                d.remove::<&'static str>(pid("param_shown"));
            } else if page != param_page_of(d) {
                d.insert_temp(egui::Id::new("param_page"), page);
            }
        });
        ui.add_space(8.0);
        ui.separator();
        ui.label(RichText::new("QUICK VIEW").small().color(weak));
        egui::Grid::new("param_quick").num_columns(2).spacing([10.0, 6.0]).show(ui, |ui| {
            for (name, value) in quick {
                ui.label(RichText::new(*name).small().color(weak));
                ui.add(egui::Label::new(RichText::new(value).small()).truncate());
                ui.end_row();
            }
        });
        });
    });
    // ---- right: the diagram ----
    // (with nothing pointed at yet: the diagram of the page that is open)
    let of_page = match (lathe, if pages.len() > 1 { param_page(ui) } else { 2 }) {
        (false, 0) => Some(Scene::Tool),
        (false, 1) => Some(Scene::Move),
        (false, _) => Some(Scene::Cut),
        (true, 0) => None,
        (true, 1) => Some(Scene::TurnMove),
        (true, _) => Some(Scene::TurnCut),
    };
    diagram_panel(ui, lathe, opens_with.or(of_page), None, ("The diagram", "Point at a parameter to see it here. Each parameter has its own colour, the same in the list and in the diagram."));
}

/// The diagram down the right of a window: the scene the parameter under the pointer belongs to, with a
/// leader line from each row to its place in it; or that parameter's own picture; or, with nothing pointed
/// at, the scene or the picture the window opens with.
fn diagram_panel(ui: &mut egui::Ui, lathe: bool, of_page: Option<Scene>, glyph: Option<Glyph>, intro: (&str, &str)) {
    let ctx = ui.ctx().clone();
    let weak = ui.visuals().weak_text_color();
    egui::SidePanel::right(ui.id().with("param_right")).exact_width(350.0 * ps()).resizable(false).show_inside(ui, |ui| {
        egui::ScrollArea::vertical().id_salt("param_right").auto_shrink(false).show(ui, |ui| {
        let edge = ui.max_rect().left() - 6.0;
        let rows = ctx.data_mut(|d| std::mem::take(d.get_temp_mut_or_default::<Vec<(&'static str, f32)>>(pid("param_rows"))));
        ui.horizontal_top(|ui| {
        // (a gutter down the left, for the leader lines to run in)
        ui.add_space(26.0 * ps());
        ui.vertical(|ui| {
        let shown = ctx.data(|d| d.get_temp::<&'static str>(pid("param_shown")));
        let ink = ui.visuals().text_color();
        let scene = shown.and_then(|l| scene_of(l, lathe)).or(if shown.is_none() { of_page.map(|s| (s, usize::MAX)) } else { None });
        let (rect, _) = { let side = (ui.available_width() - 2.0).clamp(40.0, 318.0 * ps()); ui.allocate_exact_size(egui::vec2(side, side), egui::Sense::hover()) };
        ui.painter().rect_filled(rect, 5.0, ui.visuals().extreme_bg_color);
        let inner = rect.shrink(12.0 * ps());
        match (scene, shown) {
            (Some((scene, k)), _) => {
                paint_scene(ui.painter(), inner, scene, (k != usize::MAX).then_some(k), ink);
                // ---- the leader lines: from each parameter's row in the list to its place in the diagram.
                // Each leaves its row at the edge of the list, runs in its own lane of the gutter to the
                // height of its mark, and goes across to it ----
                let mut lane = 0;
                for (label, y) in &rows {
                    let Some((its, n)) = scene_of(label, lathe) else { continue };
                    if its != scene {
                        continue;
                    }
                    let colour = SCENE_COLOURS[n % SCENE_COLOURS.len()];
                    let a = scene_anchor(scene, n);
                    let end = egui::pos2(inner.left() + a.0 * inner.width(), inner.top() + a.1 * inner.height());
                    let x = edge + (8.0 + lane as f32 * 4.0) * ps();
                    lane += 1;
                    let stroke = egui::Stroke::new(if n == k { 2.4_f32 } else { 1.1_f32 }, if n == k { colour } else { colour.gamma_multiply(0.75) });
                    let painter = ui.painter().with_clip_rect(ui.ctx().screen_rect());
                    painter.add(egui::Shape::line(vec![egui::pos2(edge, *y), egui::pos2(x, *y), egui::pos2(x, end.y), end], stroke));
                    painter.circle_filled(egui::pos2(edge, *y), if n == k { 4.0 } else { 3.0 }, colour);
                    painter.circle_filled(end, if n == k { 4.0 } else { 2.5 }, colour);
                }
            }
            (None, Some(label)) => paint_pic(ui.painter(), inner.shrink2(egui::vec2(10.0, 40.0) * ps()), param_pic(label, lathe).0, ink, SCENE_COLOURS[0]),
            // (nothing to draw to scale: the branch's own picture, or the tool in its holder)
            _ => match glyph {
                Some(g) => paint_glyph(ui.painter(), egui::Rect::from_center_size(inner.center(), egui::vec2(150.0, 150.0) * ps()), g, ink),
                None => paint_pic(ui.painter(), inner.shrink2(egui::vec2(10.0, 40.0) * ps()), Pic::StickOut, ink, SCENE_COLOURS[0]),
            },
        }
        ui.add_space(6.0);
        match shown {
            Some(label) => {
                ui.label(RichText::new(label).strong().size(21.0 * ps()));
                ui.label(param_pic(label, lathe).1);
            }
            None => {
                ui.label(RichText::new(intro.0).strong().size(21.0 * ps()));
                ui.label(intro.1);
            }
        }
        if let Some((scene, k)) = scene {
            ui.add_space(6.0);
            for (n, name) in scene_names(scene).iter().enumerate() {
                ui.horizontal(|ui| {
                    let (dot, _) = ui.allocate_exact_size(egui::vec2(18.0, 12.0) * ps(), egui::Sense::hover());
                    ui.painter().line_segment([dot.left_center(), dot.right_center()], egui::Stroke::new(if n == k { 4.0_f32 } else { 2.0_f32 }, SCENE_COLOURS[n % SCENE_COLOURS.len()]));
                    ui.label(if n == k { RichText::new(*name).small().strong() } else { RichText::new(*name).small().color(weak) });
                });
            }
        }
        });
        });
        });
    });
}

/// Which window the parameters now being drawn are in, so that what is pointed at in one window does not
/// change the diagram of another that is open beside it.
static PARAM_SCOPE: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// The machine the job in the CAM tree is for: 0 a mill, 1 a wire EDM, 2 a plasma, laser or waterjet. The
/// same name can mean a different thing on each (Feed, Lead-in), and has its picture drawn to suit.
static PARAM_MACHINE: std::sync::atomic::AtomicU8 = std::sync::atomic::AtomicU8::new(0);

fn pid(what: &'static str) -> egui::Id {
    egui::Id::new((what, PARAM_SCOPE.load(std::sync::atomic::Ordering::Relaxed)))
}

/// How much the window now being drawn is scaled, as bits of an f32: 1 at the size it opens at.
static PARAM_SCALE: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0x3f80_0000);

/// The scale of the window now being drawn: a length at the size the window opens at, times this.
fn ps() -> f32 {
    f32::from_bits(PARAM_SCALE.load(std::sync::atomic::Ordering::Relaxed))
}

/// A small picture of a kind of tool, for the tool library's table and its filter: the shank and holder in
/// `steel`, the cutting part in `gold`, the tip at the bottom of `rect`.
fn tool_glyph(painter: &egui::Painter, rect: egui::Rect, kind: bicam::stock::ToolKind, steel: egui::Color32, gold: egui::Color32) {
    use bicam::stock::ToolKind::*;
    let (half, high) = (rect.width() / 2.0, rect.height());
    // (across from -1 to 1 about the middle, down from 0 at the top to 1 at the tip)
    let at = |u: f32, v: f32| egui::pos2(rect.center().x + u * half, rect.top() + v * high);
    let poly = |pts: &[(f32, f32)], fill: egui::Color32| {
        painter.add(egui::Shape::convex_polygon(pts.iter().map(|p| at(p.0, p.1)).collect(), fill, egui::Stroke::NONE));
    };
    let bar = |u0: f32, u1: f32, v0: f32, v1: f32, fill: egui::Color32| poly(&[(u0, v0), (u1, v0), (u1, v1), (u0, v1)], fill);
    // (a round, by its middle and its radius across)
    let ball = |u: f32, v: f32, r: f32, fill: egui::Color32| {
        painter.circle_filled(at(u, v), r * half, fill);
    };
    // (how far up a round of that radius reaches, in the measure that runs down)
    let up = |r: f32| r * half / high.max(1.0);
    let score = |u0: f32, v0: f32, u1: f32, v1: f32| {
        painter.line_segment([at(u0, v0), at(u1, v1)], egui::Stroke::new(1.0_f32, egui::Color32::from_black_alpha(110)));
    };
    let shank = |to: f32| bar(-0.3, 0.3, 0.0, to, steel);
    match kind {
        Flat | HighFeed | LiveRadial => {
            shank(0.4);
            bar(-0.45, 0.45, 0.4, 1.0, gold);
        }
        Roughing => {
            shank(0.4);
            bar(-0.45, 0.45, 0.4, 1.0, gold);
            for v in [0.55, 0.7, 0.85] {
                score(-0.45, v, 0.45, v);
            }
        }
        Ball => {
            shank(0.4);
            bar(-0.45, 0.45, 0.4, 1.0 - up(0.45), gold);
            ball(0.0, 1.0 - up(0.45), 0.45, gold);
        }
        BullNose => {
            shank(0.4);
            poly(&[(-0.45, 0.4), (0.45, 0.4), (0.45, 0.84), (0.3, 1.0), (-0.3, 1.0), (-0.45, 0.84)], gold);
        }
        Tapered => {
            shank(0.4);
            poly(&[(-0.45, 0.4), (0.45, 0.4), (0.2, 1.0), (-0.2, 1.0)], gold);
        }
        TaperedBall => {
            shank(0.4);
            poly(&[(-0.45, 0.4), (0.45, 0.4), (0.2, 1.0 - up(0.2)), (-0.2, 1.0 - up(0.2))], gold);
            ball(0.0, 1.0 - up(0.2), 0.2, gold);
        }
        Drill | InsertDrill => {
            shank(0.35);
            bar(-0.36, 0.36, 0.35, 0.78, gold);
            poly(&[(-0.36, 0.78), (0.36, 0.78), (0.0, 1.0)], gold);
            if kind == Drill {
                score(-0.36, 0.5, 0.36, 0.68);
            }
        }
        SpotDrill => {
            bar(-0.45, 0.45, 0.0, 0.55, steel);
            poly(&[(-0.45, 0.55), (0.45, 0.55), (0.0, 1.0)], gold);
        }
        CentreDrill => {
            bar(-0.45, 0.45, 0.0, 0.5, steel);
            poly(&[(-0.45, 0.5), (0.45, 0.5), (0.16, 0.72), (-0.16, 0.72)], gold);
            bar(-0.16, 0.16, 0.72, 0.88, gold);
            poly(&[(-0.16, 0.88), (0.16, 0.88), (0.0, 1.0)], gold);
        }
        StepDrill => {
            shank(0.3);
            bar(-0.45, 0.45, 0.3, 0.55, gold);
            poly(&[(-0.45, 0.55), (0.45, 0.55), (0.24, 0.66), (-0.24, 0.66)], gold);
            bar(-0.24, 0.24, 0.66, 0.86, gold);
            poly(&[(-0.24, 0.86), (0.24, 0.86), (0.0, 1.0)], gold);
        }
        Tap | FormTap => {
            shank(0.4);
            bar(-0.36, 0.36, 0.4, 0.92, gold);
            poly(&[(-0.36, 0.92), (0.36, 0.92), (0.22, 1.0), (-0.22, 1.0)], gold);
            for v in [0.48, 0.6, 0.72, 0.84] {
                score(-0.36, v, 0.36, v + 0.06);
            }
        }
        ThreadMill => {
            bar(-0.2, 0.2, 0.0, 0.6, steel);
            bar(-0.4, 0.4, 0.6, 1.0, gold);
            for v in [0.68, 0.8, 0.92] {
                score(-0.4, v, 0.4, v);
            }
        }
        Reamer => {
            shank(0.35);
            bar(-0.32, 0.32, 0.35, 0.93, gold);
            poly(&[(-0.32, 0.93), (0.32, 0.93), (0.22, 1.0), (-0.22, 1.0)], gold);
            score(-0.1, 0.38, -0.1, 0.98);
            score(0.12, 0.38, 0.12, 0.98);
        }
        ChamferMill => {
            shank(0.45);
            bar(-0.5, 0.5, 0.45, 0.6, gold);
            poly(&[(-0.5, 0.6), (0.5, 0.6), (0.0, 1.0)], gold);
        }
        Countersink => {
            shank(0.45);
            bar(-0.5, 0.5, 0.45, 0.55, gold);
            poly(&[(-0.5, 0.55), (0.5, 0.55), (0.12, 1.0), (-0.12, 1.0)], gold);
        }
        Engraver => {
            shank(0.5);
            poly(&[(-0.3, 0.5), (0.3, 0.5), (0.0, 1.0)], gold);
        }
        FaceMill => {
            bar(-0.25, 0.25, 0.0, 0.5, steel);
            poly(&[(-0.7, 0.5), (0.7, 0.5), (0.95, 0.82), (-0.95, 0.82)], steel);
            bar(-0.95, -0.55, 0.82, 1.0, gold);
            bar(0.55, 0.95, 0.82, 1.0, gold);
        }
        Counterbore => {
            shank(0.4);
            bar(-0.45, 0.45, 0.4, 0.82, gold);
            bar(-0.18, 0.18, 0.82, 1.0, gold);
        }
        BoringBar | FineBore => {
            bar(-0.3, 0.1, 0.0, 0.94, steel);
            poly(&[(0.1, 0.68), (0.62, 0.86), (0.1, 0.98)], gold);
        }
        BackBore => {
            bar(-0.3, 0.1, 0.0, 0.94, steel);
            poly(&[(0.1, 0.6), (0.58, 0.92), (0.1, 0.92)], gold);
        }
        Lollipop => {
            shank(0.3);
            bar(-0.12, 0.12, 0.3, 0.8, steel);
            ball(0.0, 1.0 - up(0.42), 0.42, gold);
        }
        TSlot | Keyseat => {
            shank(0.35);
            bar(-0.13, 0.13, 0.35, 0.8, steel);
            bar(-0.72, 0.72, if kind == TSlot { 0.74 } else { 0.84 }, 1.0, gold);
        }
        Saw => {
            bar(-0.14, 0.14, 0.0, 0.84, steel);
            bar(-0.95, 0.95, 0.84, 0.96, gold);
        }
        Dovetail => {
            shank(0.35);
            bar(-0.13, 0.13, 0.35, 0.68, steel);
            poly(&[(-0.28, 0.68), (0.28, 0.68), (0.62, 1.0), (-0.62, 1.0)], gold);
        }
        CornerRound => {
            shank(0.4);
            bar(-0.48, 0.48, 0.4, 0.72, gold);
            bar(-0.2, 0.2, 0.72, 1.0, gold);
            poly(&[(-0.48, 0.72), (-0.2, 0.72), (-0.2, 0.86)], gold);
            poly(&[(0.2, 0.72), (0.48, 0.72), (0.2, 0.86)], gold);
        }
        Barrel => {
            shank(0.4);
            poly(&[(-0.3, 0.4), (0.3, 0.4), (0.48, 0.7), (0.3, 1.0), (-0.3, 1.0), (-0.48, 0.7)], gold);
        }
        // ---- a lathe's: the holder lies across, the insert at its end ----
        TurnTool => {
            bar(-0.95, 0.25, 0.08, 0.5, steel);
            poly(&[(0.25, 0.3), (0.85, 0.62), (0.32, 1.0), (-0.2, 0.66)], gold);
        }
        Groove => {
            bar(-0.95, 0.5, 0.08, 0.5, steel);
            bar(0.12, 0.38, 0.5, 1.0, gold);
        }
        FaceGroove => {
            bar(-0.95, 0.3, 0.25, 0.75, steel);
            bar(0.3, 0.95, 0.42, 0.58, gold);
        }
        ThreadTool => {
            bar(-0.95, 0.5, 0.08, 0.5, steel);
            poly(&[(-0.1, 0.5), (0.5, 0.5), (0.2, 1.0)], gold);
        }
        Knurl => {
            bar(-0.95, 0.2, 0.2, 0.6, steel);
            ball(0.4, 0.62, 0.45, gold);
            score(0.15, 0.5, 0.65, 0.74);
            score(0.15, 0.74, 0.65, 0.5);
        }
        LiveAxial => {
            bar(-0.95, -0.1, 0.38, 0.62, steel);
            bar(-0.1, 0.95, 0.3, 0.7, gold);
        }
        Probe => {
            bar(-0.4, 0.4, 0.0, 0.35, steel);
            bar(-0.06, 0.06, 0.35, 0.8, steel);
            ball(0.0, 1.0 - up(0.22), 0.22, egui::Color32::from_rgba_unmultiplied(222, 84, 96, gold.a()));
        }
    }
}

/// Scales the text and the spacing of what is drawn after this, in this window only.
fn scale_style(ui: &mut egui::Ui, k: f32) {
    let style = ui.style_mut();
    for (_, font) in style.text_styles.iter_mut() {
        font.size *= k;
    }
    let sp = &mut style.spacing;
    sp.item_spacing *= k;
    sp.interact_size *= k;
    sp.button_padding *= k;
    sp.indent *= k;
    sp.icon_width *= k;
    sp.icon_width_inner *= k;
    sp.icon_spacing *= k;
    sp.combo_width *= k;
    sp.slider_width *= k;
    sp.text_edit_width *= k;
}

/// For a window laid out to the room it is given: scales its text to the size it has been dragged to,
/// against the size it opens at (a height of 0: by its width alone).
///
/// What is in the window may need more width than the window opens at. The window then grows to fit, and were
/// the text scaled to that new width it would need more again, and the window would go on growing until it
/// filled the screen. So the width the contents need at their plain size is learned: when the window is found
/// wider than it was with nobody dragging it, it grew to fit what is in it, and that width, taken back to the
/// plain size, is what the scale is worked out against from then on.
fn scale_to(ui: &mut egui::Ui, base: [f32; 2]) {
    /// How wide the window was when last drawn, the scale it was drawn at, and the width its contents have
    /// been found to need at the plain size (0: no more than the window opens at).
    #[derive(Clone, Copy)]
    struct Last {
        room: f32,
        k: f32,
        need: f32,
    }
    let room = ui.available_size();
    let id = ui.id().with("scale_to");
    let last = ui.ctx().data(|d| d.get_temp::<Last>(id));
    let dragging = ui.input(|i| i.pointer.any_down());
    let mut need = last.map_or(0.0, |l| l.need);
    if let Some(l) = last.filter(|l| !dragging && room.x > l.room + 0.5) {
        need = need.max(room.x / l.k.max(0.1));
    }
    let mut k = room.x / base[0].max(need);
    if base[1] > 0.0 {
        k = k.min(room.y / base[1]);
    }
    let k = k.clamp(0.6, 2.2);
    let used = if (k - 1.0).abs() > 0.04 { k } else { 1.0 };
    ui.ctx().data_mut(|d| d.insert_temp(id, Last { room: room.x, k: used, need }));
    if used != 1.0 {
        scale_style(ui, used);
    }
}

/// For a window that takes its size from what is in it: lets it be dragged to any size, and scales what is
/// in it to fit. The first time it is drawn it is measured as it is; after that everything is scaled by how
/// the window's size compares with that, and scrolls if it still does not fit.
fn scalable(ui: &mut egui::Ui, key: &'static str, body: impl FnOnce(&mut egui::Ui)) {
    let id = egui::Id::new(("scalable", key));
    match ui.ctx().data(|d| d.get_temp::<egui::Vec2>(id)) {
        None => {
            // (a window that sizes itself takes a few frames to settle, a table's columns widening as it goes:
            // it is measured once its size has stopped changing)
            body(ui);
            let size = ui.min_rect().size();
            let settle = egui::Id::new(("scalable_settle", key));
            let (last, same) = ui.ctx().data(|d| d.get_temp::<(egui::Vec2, u8)>(settle)).unwrap_or((egui::Vec2::ZERO, 0));
            let same = if (size - last).length() < 0.5 { same + 1 } else { 0 };
            ui.ctx().data_mut(|d| d.insert_temp(settle, (size, same)));
            if same >= 4 && size.x > 8.0 && size.y > 8.0 {
                // (a little over, so that it opens with nothing to scroll)
                ui.ctx().data_mut(|d| d.insert_temp(id, size + egui::vec2(8.0, 8.0)));
            }
            ui.ctx().request_repaint();
        }
        Some(natural) => {
            let room = ui.available_size();
            let k = (room.x / natural.x).min(room.y / natural.y).clamp(0.6, 2.2);
            if (k - 1.0).abs() > 0.04 {
                scale_style(ui, k);
            }
            egui::ScrollArea::both().auto_shrink(false).show(ui, body);
        }
    }
}

/// Whether a window that takes its size from what is in it has been measured yet. Until it has, it is left
/// to size itself; after that its edges can be dragged (see [`scalable`]).
fn scalable_known(ctx: egui::Context, key: &'static str) -> bool {
    ctx.data(|d| d.get_temp::<egui::Vec2>(egui::Id::new(("scalable", key))).is_some())
}

/// The window such a dialog is drawn in: one that sizes itself until it has been measured, and after that
/// another, which opens at the measured size and can be dragged bigger or smaller.
fn scalable_id(ctx: egui::Context, key: &'static str) -> egui::Id {
    egui::Id::new(("scalable_window", key, scalable_known(ctx, key)))
}

fn scalable_size(ctx: egui::Context, key: &'static str) -> egui::Vec2 {
    ctx.data(|d| d.get_temp::<egui::Vec2>(egui::Id::new(("scalable", key)))).unwrap_or(egui::vec2(340.0, 200.0))
}

/// The size one of the tree's windows opens at.
fn popup_size(ctx: &egui::Context) -> [f32; 2] {
    let screen = ctx.screen_rect();
    [1080.0_f32.min(screen.width() - 40.0), (screen.height() - 150.0).clamp(380.0, 700.0)]
}

/// The look of the tree's windows: larger text than the rest of the program, and rows spaced to fill the
/// page. The windows can be dragged bigger or smaller by their edges, and everything in them, text, pictures
/// and diagram, is scaled to the width they are given.
fn popup_style(ui: &mut egui::Ui) {
    let room = ui.available_size();
    // (by its width, and by its height too, so that a page still fits a window made wide and low)
    let k = (room.x / 1080.0).min(room.y / 690.0).clamp(0.45, 2.2);
    PARAM_SCALE.store(k.to_bits(), std::sync::atomic::Ordering::Relaxed);
    let style = ui.style_mut();
    for (which, font) in style.text_styles.iter_mut() {
        font.size = k * match which {
            egui::TextStyle::Small => 14.0,
            egui::TextStyle::Heading => 22.0,
            _ => 18.0,
        };
    }
    style.spacing.interact_size = egui::vec2(40.0, 32.0) * k;
    style.spacing.item_spacing = egui::vec2(8.0, 8.0) * k;
    style.spacing.button_padding = egui::vec2(8.0, 4.0) * k;
    style.spacing.icon_width = 14.0 * k;
    style.spacing.combo_width = 100.0 * k;
    // (what is in the window takes the room the window has, no more: the window is the size it is dragged to)
    ui.set_width(room.x);
    ui.set_height(room.y);
}

/// Which page of a toolpath's window is open: 0 the tool, 1 its speeds and feeds, 2 the cut.
fn param_page(ui: &egui::Ui) -> usize {
    ui.ctx().data(|d| d.get_temp::<usize>(egui::Id::new("param_page")).unwrap_or(0))
}

fn param_page_of(d: &egui::util::IdTypeMap) -> usize {
    d.get_temp::<usize>(egui::Id::new("param_page")).unwrap_or(0)
}

fn glyph_of(kind: bicam::cam::OpKind) -> Glyph {
    use bicam::cam::OpKind;
    match kind {
        OpKind::Face => Glyph::Face,
        OpKind::Contour => Glyph::Contour,
        OpKind::Pocket => Glyph::Pocket,
        OpKind::Drill => Glyph::Drill,
        OpKind::Rough => Glyph::Rough,
        OpKind::Surface | OpKind::Waterline | OpKind::Flats | OpKind::Rotary => Glyph::Surface,
        OpKind::Probe => Glyph::Probe,
        OpKind::ToolSet => Glyph::Setter,
    }
}

/// Each work offset has a colour of its own, used wherever it is shown in the tree.
fn offset_colour(wcs: u32) -> egui::Color32 {
    match wcs {
        54 => egui::Color32::from_rgb(77, 163, 255),
        55 => egui::Color32::from_rgb(64, 200, 170),
        56 => egui::Color32::from_rgb(240, 150, 60),
        57 => egui::Color32::from_rgb(214, 130, 200),
        58 => egui::Color32::from_rgb(150, 200, 80),
        _ => egui::Color32::from_rgb(230, 200, 70),
    }
}

fn paint_glyph(p: &egui::Painter, r: egui::Rect, g: Glyph, c: egui::Color32) {
    let s = egui::Stroke::new(1.5_f32, c);
    let at = |x: f32, y: f32| egui::pos2(r.left() + r.width() * x, r.top() + r.height() * y);
    let line = |pts: &[(f32, f32)]| p.add(egui::Shape::line(pts.iter().map(|q| at(q.0, q.1)).collect(), s));
    let boxed = |x0: f32, y0: f32, x1: f32, y1: f32| p.rect_stroke(egui::Rect::from_min_max(at(x0, y0), at(x1, y1)), 1.5, s);
    match g {
        Glyph::Sheet => {
            boxed(0.2, 0.08, 0.8, 0.92);
            for y in [0.32, 0.5, 0.68] {
                line(&[(0.34, y), (0.66, y)]);
            }
        }
        Glyph::Block => {
            boxed(0.08, 0.38, 0.68, 0.92);
            line(&[(0.08, 0.38), (0.32, 0.12), (0.92, 0.12), (0.68, 0.38)]);
            line(&[(0.92, 0.12), (0.92, 0.66), (0.68, 0.92)]);
        }
        Glyph::Page => {
            line(&[(0.2, 0.08), (0.62, 0.08), (0.82, 0.28), (0.82, 0.92), (0.2, 0.92), (0.2, 0.08)]);
            line(&[(0.34, 0.46), (0.5, 0.46)]);
            line(&[(0.34, 0.62), (0.68, 0.62)]);
            line(&[(0.34, 0.78), (0.58, 0.78)]);
        }
        Glyph::Gauge => {
            let n = 14;
            let arc: Vec<(f32, f32)> = (0..=n).map(|k| {
                let a = std::f32::consts::PI * (1.0 + k as f32 / n as f32);
                (0.5 + 0.42 * a.cos(), 0.72 + 0.42 * a.sin() * 1.1)
            }).collect();
            line(&arc);
            line(&[(0.5, 0.72), (0.74, 0.4)]);
            line(&[(0.08, 0.72), (0.92, 0.72)]);
        }
        Glyph::Machine => {
            line(&[(0.72, 0.9), (0.72, 0.1), (0.3, 0.1), (0.3, 0.4)]);
            line(&[(0.3, 0.4), (0.3, 0.58)]);
            boxed(0.18, 0.2, 0.44, 0.4);
            line(&[(0.06, 0.74), (0.6, 0.74)]);
            line(&[(0.06, 0.9), (0.94, 0.9)]);
        }
        Glyph::Axes => {
            line(&[(0.2, 0.1), (0.2, 0.8), (0.92, 0.8)]);
            line(&[(0.08, 0.26), (0.2, 0.1), (0.32, 0.26)]);
            line(&[(0.76, 0.68), (0.92, 0.8), (0.76, 0.92)]);
            p.circle_filled(at(0.2, 0.8), r.width() * 0.11, c);
        }
        Glyph::Clamp => {
            line(&[(0.78, 0.2), (0.22, 0.2), (0.22, 0.82), (0.78, 0.82)]);
            line(&[(0.78, 0.82), (0.78, 0.6)]);
            line(&[(0.62, 0.6), (0.94, 0.6)]);
            line(&[(0.78, 0.2), (0.78, 0.34)]);
        }
        Glyph::Cube => {
            // a box seen from a corner: three faces
            line(&[(0.5, 0.06), (0.92, 0.28), (0.92, 0.72), (0.5, 0.94), (0.08, 0.72), (0.08, 0.28), (0.5, 0.06)]);
            line(&[(0.08, 0.28), (0.5, 0.5), (0.92, 0.28)]);
            line(&[(0.5, 0.5), (0.5, 0.94)]);
        }
        Glyph::Alert => {
            let red = egui::Color32::from_rgb(232, 72, 72);
            let rs = egui::Stroke::new(1.8_f32, red);
            p.add(egui::Shape::closed_line(vec![at(0.5, 0.06), at(0.96, 0.9), at(0.04, 0.9)], rs));
            p.line_segment([at(0.5, 0.36), at(0.5, 0.62)], rs);
            p.circle_filled(at(0.5, 0.76), r.width() * 0.07, red);
        }
        Glyph::Shield => {
            line(&[(0.5, 0.06), (0.9, 0.2), (0.9, 0.5), (0.5, 0.94), (0.1, 0.5), (0.1, 0.2), (0.5, 0.06)]);
            p.add(egui::Shape::line(vec![at(0.32, 0.48), at(0.46, 0.62), at(0.7, 0.34)], egui::Stroke::new(1.6_f32, TREE_GOOD)));
        }
        Glyph::Vise => {
            // two jaws on a bed, with what they hold between them
            boxed(0.06, 0.3, 0.3, 0.78);
            boxed(0.7, 0.3, 0.94, 0.78);
            p.rect_filled(egui::Rect::from_min_max(at(0.36, 0.16), at(0.64, 0.66)), 1.0, c.gamma_multiply(0.55));
            line(&[(0.02, 0.9), (0.98, 0.9)]);
        }
        Glyph::Beam => {
            line(&[(0.5, 0.06), (0.5, 0.62)]);
            line(&[(0.08, 0.84), (0.92, 0.84)]);
            for (x, y) in [(0.26, 0.56), (0.74, 0.56), (0.34, 0.7), (0.66, 0.7)] {
                line(&[(0.5, 0.78), (x, y)]);
            }
        }
        Glyph::Setup => {
            boxed(0.14, 0.3, 0.86, 0.78);
            line(&[(0.04, 0.9), (0.96, 0.9)]);
            p.circle_filled(at(0.14, 0.3), r.width() * 0.13, c);
        }
        Glyph::Face => {
            line(&[(0.1, 0.22), (0.9, 0.22), (0.9, 0.5), (0.1, 0.5), (0.1, 0.78), (0.9, 0.78)]);
        }
        Glyph::Contour => {
            p.rect_stroke(egui::Rect::from_min_max(at(0.12, 0.16), at(0.88, 0.84)), r.width() * 0.22, s);
        }
        Glyph::Pocket => {
            boxed(0.1, 0.14, 0.9, 0.86);
            p.rect_filled(egui::Rect::from_min_max(at(0.28, 0.32), at(0.72, 0.68)), 1.5, c);
        }
        Glyph::Drill => {
            p.circle_stroke(at(0.5, 0.5), r.width() * 0.34, s);
            line(&[(0.5, 0.04), (0.5, 0.96)]);
            line(&[(0.04, 0.5), (0.96, 0.5)]);
        }
        Glyph::Surface => {
            for dy in [0.0, 0.28] {
                let wave: Vec<(f32, f32)> = (0..=12).map(|k| {
                    let x = k as f32 / 12.0;
                    (0.06 + 0.88 * x, 0.36 + dy + 0.16 * (x * std::f32::consts::TAU).sin())
                }).collect();
                line(&wave);
            }
        }
        Glyph::Rough => {
            line(&[(0.08, 0.2), (0.34, 0.2), (0.34, 0.5), (0.62, 0.5), (0.62, 0.8), (0.92, 0.8)]);
            line(&[(0.08, 0.92), (0.92, 0.92)]);
        }
        Glyph::Probe => {
            line(&[(0.5, 0.06), (0.5, 0.6)]);
            boxed(0.34, 0.06, 0.66, 0.3);
            p.circle_filled(at(0.5, 0.74), r.width() * 0.16, c);
        }
        Glyph::Setter => {
            line(&[(0.5, 0.04), (0.5, 0.46)]);
            line(&[(0.36, 0.32), (0.5, 0.46), (0.64, 0.32)]);
            boxed(0.24, 0.6, 0.76, 0.92);
        }
    }
}

/// One row of the CAM tree: a picture, a name, what it says, and a mark at its right-hand end.
/// `sub` is a second, smaller line under the name.
#[allow(clippy::too_many_arguments)]
fn tree_row(ui: &mut egui::Ui, width: f32, indent: f32, glyph: Glyph, colour: egui::Color32, title: &str, says: &str, sub: Option<&str>, on: bool, mark: Mark) -> egui::Response {
    let height = if sub.is_some() { 38.0 } else { 24.0 };
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(width, height), egui::Sense::click_and_drag());
    if !ui.is_rect_visible(rect) {
        return resp;
    }
    let vis = ui.visuals().clone();
    let p = ui.painter_at(rect);
    if on {
        p.rect_filled(rect, 4.0, vis.selection.bg_fill.gamma_multiply(0.45));
        p.rect_filled(egui::Rect::from_min_size(rect.left_top(), egui::vec2(3.0, rect.height())), 1.5, colour);
    } else if resp.hovered() {
        p.rect_filled(rect, 4.0, vis.widgets.hovered.weak_bg_fill);
    }
    let x = rect.left() + indent + 8.0;
    let line_y = if sub.is_some() { rect.top() + 12.0 } else { rect.center().y };
    paint_glyph(&p, egui::Rect::from_center_size(egui::pos2(x + 8.0, line_y), egui::vec2(15.0, 15.0)), glyph, colour);
    let right = match mark {
        Mark::None => rect.right() - 4.0,
        _ => rect.right() - 22.0,
    };
    let text = ui.painter_at(egui::Rect::from_min_max(rect.left_top(), egui::pos2(right, rect.bottom())));
    let font = egui::TextStyle::Body.resolve(ui.style());
    let name = text.text(egui::pos2(x + 24.0, line_y), egui::Align2::LEFT_CENTER, title, font.clone(), if on { vis.strong_text_color() } else { vis.text_color() });
    if !says.is_empty() {
        text.text(egui::pos2(name.right() + 8.0, line_y), egui::Align2::LEFT_CENTER, says, font, vis.weak_text_color());
    }
    if let Some(sub) = sub {
        text.text(egui::pos2(x + 24.0, rect.top() + 28.0), egui::Align2::LEFT_CENTER, sub, egui::TextStyle::Small.resolve(ui.style()), vis.weak_text_color());
    }
    match mark {
        Mark::None => {}
        Mark::Window => {
            // a small window, to say this row opens one
            let c = if on { vis.strong_text_color() } else { vis.weak_text_color() };
            let s = egui::Stroke::new(1.2_f32, c);
            let w = egui::Rect::from_center_size(egui::pos2(rect.right() - 12.0, rect.center().y), egui::vec2(12.0, 10.0));
            p.rect_stroke(w, 1.5, s);
            p.line_segment([w.left_top() + egui::vec2(0.0, 3.0), w.right_top() + egui::vec2(0.0, 3.0)], s);
        }
        Mark::Dot(c) => {
            p.circle_filled(egui::pos2(rect.right() - 11.0, line_y), 4.5, c);
        }
    }
    resp
}

/// A row of the tree that opens a window holding its settings. Click again, or close the window, to put it away.
#[allow(clippy::too_many_arguments)]
fn tree_branch(ui: &mut egui::Ui, key: &'static str, indent: f32, glyph: Glyph, title: &str, says: &str, help: &str, body: impl FnOnce(&mut egui::Ui)) {
    let ctx = ui.ctx().clone();
    let id = egui::Id::new(("cam_branch", key));
    let mut open = ctx.data(|d| d.get_temp::<bool>(id).unwrap_or(false));
    let colour = if open { ui.visuals().strong_text_color() } else { ui.visuals().text_color() };
    let width = ui.available_width();
    let resp = tree_row(ui, width, indent, glyph, colour, title, says, None, open, Mark::Window);
    // each window has a place of its own, stepped down and across, so that two open at once do not hide each other
    let slot = match key {
        "cam_model" | "turn_model" => 0.5,
        "cam_props" | "turn_props" => 1.0,
        "cam_stock" | "turn_stock" => 2.0,
        "cam_post" | "turn_lathe" => 3.0,
        "cam_torch_def" | "cam_wire_def" | "turn_support" => 4.0,
        "cam_feed_opt" => 5.0,
        "cam_collide" | "turn_collide" => 5.5,
        "cam_machine_def" => 6.0,
        "cam_place" => 7.0,
        _ => 8.0,
    };
    let _ = slot;
    let at = egui::pos2(beside_tree(ui, 1090.0), ui.max_rect().top());
    if resp.on_hover_text(format!("{}\n\nClick to open this in a window. Click again to close it.", help)).clicked() {
        open = !open;
    }
    if open {
        let mut still = true;
        let lathe = key.starts_with("turn_");
        let mut go = None;
        egui::Window::new(title).id(id).open(&mut still).default_pos(at).default_size(popup_size(&ctx)).min_size([520.0, 300.0]).resizable(true).show(&ctx, |ui| {
            // ---- the same frame as a toolpath's window: the branches down the left, what this one holds in
            // the middle, and a diagram of it on the right ----
            PARAM_SCOPE.store(egui::Id::new(key).value(), std::sync::atomic::Ordering::Relaxed);
            ctx.data_mut(|d| {
                d.insert_temp(egui::Id::new("param_lathe"), lathe);
                d.insert_temp(egui::Id::new("param_glyph"), glyph);
            });
            popup_style(ui);
            let weak = ui.visuals().weak_text_color();
            egui::SidePanel::left(ui.id().with("branch_left")).exact_width(200.0 * ps()).resizable(false).show_inside(ui, |ui| {
        egui::ScrollArea::vertical().id_salt("branch_left").auto_shrink(false).show(ui, |ui| {
                ui.label(RichText::new("BRANCHES").small().color(weak));
                let all: &[(&'static str, &str)] = if lathe {
                    &[("turn_model", "Model"), ("turn_props", "Properties"), ("turn_stock", "Stock"), ("turn_collide", "Collisions"), ("turn_lathe", "Lathe"), ("turn_support", "Support")]
                } else {
                    &[("cam_model", "Model"), ("cam_props", "Properties"), ("cam_stock", "Stock"), ("cam_post", "Post"), ("cam_feed_opt", "Feed optimisation"), ("cam_collide", "Collisions"), ("cam_machine_def", "Machine"), ("cam_place", "Placement"), ("cam_clamps", "Holding devices")]
                };
                // (a wire, plasma, laser or waterjet job has a branch for the machine's own settings, after Post)
                let mut all: Vec<(&'static str, &str)> = all.to_vec();
                match PARAM_MACHINE.load(std::sync::atomic::Ordering::Relaxed) {
                    1 if !lathe => all.insert(4, ("cam_wire_def", "Wire")),
                    2 if !lathe => all.insert(4, ("cam_torch_def", "Cutting head")),
                    _ => {}
                }
                for (k, name) in &all {
                    let name = if *k == key { title } else { *name };
                    if ui.add_sized([(ui.available_width() - 2.0).max(20.0), 34.0 * ps()], egui::SelectableLabel::new(*k == key, name)).clicked() && *k != key {
                        go = Some(*k);
                    }
                }
                });
            });
            let scene = match key {
                "cam_stock" => Some(Scene::Stock),
                "turn_stock" => Some(Scene::Bar),
                "cam_torch_def" => Some(Scene::Torch),
                "cam_wire_def" => Some(Scene::Wire),
                _ => None,
            };
            diagram_panel(ui, lathe, scene, Some(glyph), (title, help));
            ui.horizontal_wrapped(|ui| {
                ui.weak(help);
            });
            // (where the words of the program are chosen, of a job made again from a program: said at the head of
            // the window, which stays put, since the codes are a long way down it)
            if matches!(key, "cam_post" | "turn_lathe" | "turn_support") && ctx.data(|d| d.get_temp::<bool>(egui::Id::new("cam_waits_for_post")).unwrap_or(false)) {
                // (with the button for it beside the words: the one over the list of toolpaths is under this window
                // as often as not. Before 2026-12-17 it was the only one, and was not found)
                ui.horizontal_wrapped(|ui| {
                    ui.add(egui::Label::new(RichText::new(WAITS_WORDS).small().color(TREE_WARN)).wrap());
                    if ui.small_button("Post from the job").on_hover_text("Write the program afresh from this job, in place of the one that was opened, and keep it up to date as you change the job. Save the original under another name first if you want to keep it").clicked() {
                        ctx.data_mut(|d| d.insert_temp(egui::Id::new("cam_post_now"), true));
                    }
                });
            }
            ui.separator();
            let high = ui.available_height();
            egui::ScrollArea::both().auto_shrink(false).max_height(high).show(ui, body);
        });
        // (another branch picked on the left: this one closes and that one opens in its place)
        if let Some(k) = go {
            still = false;
            ctx.data_mut(|d| d.insert_temp(egui::Id::new(("cam_branch", k)), true));
        }
        open = still;
    }
    ctx.data_mut(|d| d.insert_temp(id, open));
}

/// What was chosen from the menu a right click on a toolpath's row brings up.
#[derive(Clone, Copy, PartialEq)]
enum RowDo {
    Open,
    Copy,
    InOrOut,
    Up,
    Down,
    Delete,
}

/// The menu a right click on a toolpath's row brings up: what the small buttons over the list do, for the row
/// under the pointer and not the selected one. `k` is the row, `count` how many there are, and `enabled`
/// whether the toolpath is in the program.
fn row_menu(r: &egui::Response, k: usize, count: usize, enabled: bool, picked: &mut Option<(usize, RowDo)>) {
    r.context_menu(|ui| {
        ui.set_min_width(200.0);
        let mut item = |ui: &mut egui::Ui, on: bool, name: &str, tip: &str, what: RowDo| {
            if ui.add_enabled(on, egui::Button::new(name)).on_hover_text(tip).clicked() {
                *picked = Some((k, what));
                ui.close_menu();
            }
        };
        item(ui, true, "Open its settings", "Open this toolpath's settings in a window", RowDo::Open);
        item(ui, true, "Copy", "Make a copy of this toolpath, below it", RowDo::Copy);
        if enabled {
            item(ui, true, "Leave out of the program", "Keep this toolpath in the job, but leave it out of the program", RowDo::InOrOut);
        } else {
            item(ui, true, "Put back in the program", "This toolpath is left out of the program: put it back in", RowDo::InOrOut);
        }
        ui.separator();
        item(ui, k > 0, "Move up", "Run this toolpath earlier", RowDo::Up);
        item(ui, k + 1 < count, "Move down", "Run this toolpath later", RowDo::Down);
        ui.separator();
        item(ui, true, "Delete", "Delete this toolpath", RowDo::Delete);
    });
}

/// Does to a list of toolpaths what was chosen from a row's menu, what is said of each toolpath going with it.
/// Gives the row to select afterwards, and whether its window is to be opened.
fn row_do<T: Clone>(ops: &mut Vec<T>, summary: &mut Vec<Option<(f64, usize)>>, k: usize, what: RowDo, name: impl Fn(&mut T) -> &mut String, enabled: impl Fn(&mut T) -> &mut bool) -> (usize, bool) {
    let n = ops.len();
    if k >= n {
        return (k.min(n.saturating_sub(1)), false);
    }
    let told = summary.len() == n;
    match what {
        RowDo::Open => (k, true),
        RowDo::Copy => {
            let mut copy = ops[k].clone();
            let called = name(&mut copy);
            *called = format!("{} copy", called);
            ops.insert(k + 1, copy);
            // (a copy cuts what the toolpath it was made from cuts)
            if told {
                summary.insert(k + 1, summary[k]);
            }
            (k + 1, false)
        }
        RowDo::InOrOut => {
            let on = enabled(&mut ops[k]);
            *on = !*on;
            (k, false)
        }
        RowDo::Up if k > 0 => {
            ops.swap(k, k - 1);
            if told {
                summary.swap(k, k - 1);
            }
            (k - 1, false)
        }
        RowDo::Down if k + 1 < n => {
            ops.swap(k, k + 1);
            if told {
                summary.swap(k, k + 1);
            }
            (k + 1, false)
        }
        RowDo::Up | RowDo::Down => (k, false),
        RowDo::Delete => {
            ops.remove(k);
            if told {
                summary.remove(k);
            }
            (k.min(ops.len().saturating_sub(1)), false)
        }
    }
}

/// Lets the rows of a list be dragged up and down to put them in another order. `rows` is every row drawn,
/// with its place in the list it stands for. While one is dragged, a line shows where it would go; when it
/// is let go, this gives the place it came from and the place to put it (as the list is before it is taken out).
fn drag_rows(ui: &egui::Ui, key: &'static str, rows: &[(usize, egui::Response)]) -> Option<(usize, usize)> {
    let id = egui::Id::new(("row_drag", key));
    let ctx = ui.ctx();
    if let Some((k, _)) = rows.iter().find(|(_, r)| r.drag_started_by(egui::PointerButton::Primary)) {
        ctx.data_mut(|d| d.insert_temp(id, *k));
    }
    let from = ctx.data(|d| d.get_temp::<usize>(id))?;
    let let_go = rows.iter().any(|(_, r)| r.drag_stopped()) || !ctx.input(|i| i.pointer.any_down());
    let Some(pointer) = ctx.pointer_interact_pos().or_else(|| ctx.input(|i| i.pointer.latest_pos())) else {
        ctx.data_mut(|d| d.remove::<usize>(id));
        return None;
    };
    // the gap the pointer is nearest: before the first row whose middle is below it, or after the last
    let slot = rows.iter().position(|(_, r)| pointer.y < r.rect.center().y).unwrap_or(rows.len());
    let (first, last) = (rows.first()?, rows.last()?);
    let to = if slot < rows.len() { rows[slot].0 } else { last.0 + 1 };
    // (dropping a row just above or just below itself leaves it where it is)
    let moves = to != from && to != from + 1;
    ctx.set_cursor_icon(egui::CursorIcon::Grabbing);
    let y = if slot < rows.len() { rows[slot].1.rect.top() - 1.0 } else { last.1.rect.bottom() + 1.0 };
    let painter = ctx.layer_painter(egui::LayerId::new(egui::Order::Tooltip, id));
    let accent = ui.visuals().selection.bg_fill;
    if let Some((_, r)) = rows.iter().find(|(k, _)| *k == from) {
        painter.rect_stroke(r.rect, 4.0, egui::Stroke::new(1.5_f32, accent));
    }
    if moves {
        painter.line_segment([egui::pos2(first.1.rect.left(), y), egui::pos2(first.1.rect.right(), y)], egui::Stroke::new(3.0_f32, accent));
        painter.circle_filled(egui::pos2(first.1.rect.left(), y), 4.0, accent);
    }
    if let_go {
        ctx.data_mut(|d| d.remove::<usize>(id));
        return moves.then_some((from, to));
    }
    ctx.request_repaint();
    None
}

/// Takes one thing out of a list and puts it back at another place, `to` being a place in the list as it was
/// before. Gives where it ended up.
fn move_in_list<T>(list: &mut Vec<T>, from: usize, to: usize) -> usize {
    if from >= list.len() {
        return from;
    }
    let item = list.remove(from);
    let at = if to > from { to - 1 } else { to }.min(list.len());
    list.insert(at, item);
    at
}

/// Where a window of this width goes so that it stands beside the tree and not on it: on whichever side has the room.
fn beside_tree(ui: &egui::Ui, width: f32) -> f32 {
    let (tree, screen) = (ui.max_rect(), ui.ctx().screen_rect());
    if tree.center().x > screen.center().x {
        (tree.left() - width - 34.0).max(screen.left() + 8.0)
    } else {
        tree.right() + 14.0
    }
}

/// What the Collisions window shows, for any kind of job: the two switches, every collision found, under the
/// toolpath it happens in, and what was and was not checked.
fn collisions_body(ui: &mut egui::Ui, collide: &mut bicam::cam::collide::Collide, scan: &bicam::cam::collide::Scan, show_hit: &mut Option<usize>, look_at: &mut Option<[f64; 3]>) {
    let weak = ui.visuals().weak_text_color();
    let n_hits = scan.hits.len();
    let red = egui::Color32::from_rgb(232, 72, 72);
    ui.checkbox(&mut collide.on, "Look for collisions").on_hover_text("The program is followed every time it is written, rapids and all, with the stock cut away as it goes");
    ui.add_enabled(collide.on, egui::Checkbox::new(&mut collide.hold, "Hold the program back while there are any")).on_hover_text("Save NC and Send refuse while the job has a collision. Untick to save or send it all the same, when you know better than the check does");
    ui.add_enabled(collide.on, egui::Checkbox::new(&mut collide.avoid, "Avoid collisions where it can")).on_hover_text("Toolpaths are changed so that they keep clear of what holds the stock, instead of being left out or running into it. A mill goes round a clamp or a jaw at the depth it is cutting at, without lifting, where it can do so over the stock: it never goes behind one, off the stock, where its heel stands. Where there is no way round it lifts over, and comes back down on a ramp. A plasma, laser or waterjet head parts its cut there and leaves a bridge. A wire, which cannot lift over, leaves that outline uncut. A lathe stops its roughing and finishing short of the chuck's jaws. What was done is listed below. Unticked, such a toolpath is left out or reported as a collision");
    ui.add_space(4.0);
    if collide.on {
        if n_hits == 0 {
            ui.label(RichText::new(format!("No collisions found in {} moves.", scan.moves)).color(TREE_GOOD).strong());
        } else {
            ui.label(RichText::new(format!("{} collision{} found.{}", n_hits, if n_hits == 1 { "" } else { "s" }, if collide.hold { "  The program is held back." } else { "" })).color(red).strong());
        }
        // ---- by toolpath, in the order they come ----
        let mut groups: Vec<String> = Vec::new();
        for h in &scan.hits {
            if !groups.contains(&h.toolpath) {
                groups.push(h.toolpath.clone());
            }
        }
        let mut show: Option<usize> = None;
        for group in &groups {
            ui.add_space(6.0);
            ui.label(RichText::new(if group.is_empty() { "BEFORE ANYTHING MOVES".to_string() } else { group.to_uppercase() }).small().strong().color(weak));
            for (k, h) in scan.hits.iter().enumerate().filter(|(_, h)| &h.toolpath == group) {
                ui.horizontal(|ui| {
                    let (r, _) = ui.allocate_exact_size(egui::vec2(12.0, 16.0), egui::Sense::hover());
                    ui.painter().circle_filled(r.center(), 4.5, red);
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            // (a wire or a cutting head is not a tool with a number: said without the word)
                            ui.label(RichText::new(if !h.mover.is_empty() && h.kind == bicam::cam::collide::HitKind::ToolInHolding { "Runs into a holding device" } else { h.kind.name() }).strong());
                            if h.at.is_some() && ui.add(egui::SelectableLabel::new(*show_hit == Some(k), "Show")).on_hover_text("Bring the view to where this first happens, and ring it there. The line of the program is in the status bar").clicked() {
                                show = Some(k);
                            }
                            if let Some(line) = h.line {
                                ui.weak(format!("line {}", line + 1));
                            }
                        });
                        ui.add(egui::Label::new(h.says()).wrap());
                    });
                });
            }
        }
        if let Some(k) = show {
            *show_hit = if *show_hit == Some(k) { None } else { Some(k) };
            *look_at = (*show_hit).and_then(|k| scan.hits.get(k)).and_then(|h| h.at);
        }
        ui.add_space(8.0);
        ui.separator();
        if !scan.avoided.is_empty() {
            ui.label(RichText::new(format!("AVOIDED  ({})", scan.avoided.len())).small().strong().color(TREE_GOOD));
            for line in &scan.avoided {
                ui.horizontal(|ui| {
                    let (r, _) = ui.allocate_exact_size(egui::vec2(12.0, 16.0), egui::Sense::hover());
                    ui.painter().circle_filled(r.center(), 4.5, TREE_GOOD);
                    ui.add(egui::Label::new(line).wrap());
                });
            }
            ui.add_space(6.0);
        }
        ui.label(RichText::new("WHAT IS CHECKED").small().strong().color(weak));
        for line in &scan.checked {
            ui.add(egui::Label::new(RichText::new(format!("- {}", line)).weak()).wrap());
        }
        if !scan.skipped.is_empty() {
            ui.add_space(4.0);
            ui.label(RichText::new("NOT CHECKED").small().strong().color(weak));
            for line in &scan.skipped {
                ui.add(egui::Label::new(RichText::new(format!("- {}", line)).color(ui.visuals().warn_fg_color)).wrap());
            }
        }
    } else {
        ui.weak("Collisions are not being looked for.");
    }
}

/// A small heading in the tree.
fn tree_section(ui: &mut egui::Ui, text: &str) {
    ui.add_space(4.0);
    ui.label(RichText::new(text.to_uppercase()).small().strong().color(ui.visuals().weak_text_color()));
}

/// The coloured band that heads the setups of one work offset.
fn offset_band(ui: &mut egui::Ui, wcs: u32, says: &str, tip: &str) {
    let colour = offset_colour(wcs);
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 26.0), egui::Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 5.0, colour.gamma_multiply(0.16));
    let badge = egui::Rect::from_min_size(rect.left_top() + egui::vec2(4.0, 4.0), egui::vec2(44.0, 18.0));
    p.rect_filled(badge, 4.0, colour);
    p.text(badge.center(), egui::Align2::CENTER_CENTER, format!("G{}", wcs), egui::FontId::proportional(13.0), egui::Color32::from_rgb(16, 22, 32));
    p.text(egui::pos2(badge.right() + 8.0, rect.center().y), egui::Align2::LEFT_CENTER, format!("Work offset {}", wcs - 53), egui::TextStyle::Body.resolve(ui.style()), ui.visuals().strong_text_color());
    p.text(egui::pos2(rect.right() - 6.0, rect.center().y), egui::Align2::RIGHT_CENTER, says, egui::TextStyle::Small.resolve(ui.style()), ui.visuals().weak_text_color());
    resp.on_hover_text(tip);
}

/// The box at the head of the list of a job recreated from the program that was opened: one line saying so,
/// whatever there is to set or was not made again, and what can be done with the job. How the program was
/// read (the stock, the machine, what stands for what) is behind Notes, shut to begin with. Gives back what
/// was pressed: Some(true) for Post from the job, Some(false) for Forget this job.
/// (Before it: what is said of a recreated job that is no longer what its program says, and what is said where
/// the words of the program are chosen, since choosing them there changes nothing in the program as it stands.)
const WAITS_CHANGED: &str = "The job has been changed since. The program is still as it was opened: press Post from the job to have it written from the job.";
const WAITS_WORDS: &str = "The program in this tab is still the one that was opened. Nothing changed here is written into it until you press Post from the job.";

fn recreated_box(ui: &mut egui::Ui, notes: &[String], count: usize, shape: &str, changed: bool) -> Option<bool> {
    let id = egui::Id::new("cam_recreated_notes");
    let mut shown = ui.ctx().data_mut(|d| d.get_persisted::<bool>(id).unwrap_or(false));
    let before = shown;
    let (look, rest): (Vec<&String>, Vec<&String>) = notes.iter().partition(|n| bicam::cam::recreate::needs_a_look(n));
    let mut pressed = None;
    egui::Frame::group(ui.style()).inner_margin(6.0).show(ui, |ui| {
        ui.horizontal(|ui| {
            ui.label(RichText::new("RECREATED FROM THE PROGRAM").small().strong().color(TREE_GOOD));
            if !rest.is_empty() {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let label = if shown { "Hide notes".to_string() } else { format!("Notes ({})", rest.len()) };
                    if ui.small_button(label).on_hover_text("How the program was read to make this job: the stock, the machine it is set up for, and what stands for what").clicked() {
                        shown = !shown;
                    }
                });
            }
        });
        ui.add(egui::Label::new(format!("{} toolpath{} and the {} were made from this program. The program itself is unchanged.", count, if count == 1 { "" } else { "s" }, if shape == "profile" { "part's profile" } else { shape })).wrap());
        // (a job changed since is not what the program says: said here, where the button for it is)
        if changed {
            ui.add(egui::Label::new(RichText::new(WAITS_CHANGED).small().color(TREE_WARN)).wrap());
        }
        // (what there is to set, or what was not made again, is always in view)
        for note in &look {
            ui.add(egui::Label::new(RichText::new(format!("- {}", note)).small().color(TREE_WARN)).wrap());
        }
        if shown {
            for note in &rest {
                ui.add(egui::Label::new(RichText::new(format!("- {}", note)).weak().small()).wrap());
            }
        }
        ui.horizontal(|ui| {
            let more = if shape == "profile" { "The new program is BiCAM's own and will not be the same as the old" } else { "The new program will not be the same as the old: flat toolpaths follow the same lines, but the moves between them, the drilling and any 3D passes are BiCAM's own" };
            if ui.small_button("Post from the job").on_hover_text(format!("Write the program afresh from this job, in place of the one that was opened, and keep it up to date as you change the toolpaths. {more}. Save the original under another name first if you want to keep it")).clicked() {
                pressed = Some(true);
            }
            if ui.small_button("Forget this job").on_hover_text(format!("Let go of the recreated toolpaths and {shape}, and leave the program as a plain program")).clicked() {
                pressed = Some(false);
            }
        });
    });
    if shown != before {
        ui.ctx().data_mut(|d| d.insert_persisted(id, shown));
    }
    ui.add_space(4.0);
    pressed
}

/// How to read the tree, in four short steps. Hidden and shown with the button at its top.
fn tree_help(ui: &mut egui::Ui) {
    let id = egui::Id::new("cam_tree_help");
    let mut shown = ui.ctx().data_mut(|d| d.get_persisted::<bool>(id).unwrap_or(true));
    let before = shown;
    ui.horizontal(|ui| {
        ui.label(RichText::new("HOW THIS LIST WORKS").small().strong().color(ui.visuals().weak_text_color()));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui.small_button(if shown { "Hide" } else { "Show" }).clicked() {
                shown = !shown;
            }
        });
    });
    if shown {
        egui::Frame::group(ui.style()).inner_margin(6.0).show(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 4.0;
            let c = ui.visuals().text_color();
            let step = |ui: &mut egui::Ui, n: &str, draw: &dyn Fn(&egui::Painter, egui::Rect), text: &str| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new(n).strong());
                    let (r, _) = ui.allocate_exact_size(egui::vec2(18.0, 16.0), egui::Sense::hover());
                    draw(ui.painter(), egui::Rect::from_center_size(r.center(), egui::vec2(15.0, 15.0)));
                    ui.add(egui::Label::new(text).wrap());
                });
            };
            step(ui, "1", &|p, r| paint_glyph(p, r, Glyph::Sheet, c), "Job: click a line to open its settings in a window. Click it again to close.");
            step(ui, "2", &|p, r| {
                p.rect_filled(r.shrink2(egui::vec2(0.0, 2.5)), 3.0, offset_colour(54));
            }, "Each coloured tab is one work offset (G54, G55 ...). Click a tab to see its setups; All lists every offset. Click a setup to work on it.");
            step(ui, "3", &|p, r| paint_glyph(p, r, Glyph::Contour, c), "Toolpaths run from top to bottom. Tick = in the program. Click one to open its settings in a window; click it again to close them.");
            step(ui, "4", &|p, r| {
                p.circle_filled(r.center() - egui::vec2(5.0, 0.0), 3.5, TREE_GOOD);
                p.circle_filled(r.center() + egui::vec2(5.0, 0.0), 3.5, ui_warn());
            }, "Green dot: it cuts. Amber: nothing to cut yet, or not all as it should be: its row says what. Grey: left out. Red: it would hit a holding device, so it is not in the program.");
        });
    }
    if shown != before {
        ui.ctx().data_mut(|d| d.insert_persisted(id, shown));
    }
}

fn ui_warn() -> egui::Color32 {
    egui::Color32::from_rgb(255, 143, 0)
}


impl App {
    /// The toolbar of the CAM layout: the job, the toolpaths, and what becomes of the program.
    fn cam_toolbar(&mut self, ui: &mut egui::Ui, actions: &mut Vec<Action>) {
        use bicam::cam::OpKind;
        let pal = Palette::new(self.settings.dark);
        let doc = &self.docs[self.active];
        let has_job = doc.cam.is_some();
        let has_program = !doc.text.trim().is_empty();
        let dirty = doc.dirty;
        let job_unsaved = doc.job_unsaved();
        let roomy = ui.available_width() > 1050.0;
        let btn = |ui: &mut egui::Ui, on: bool, icon: Icon, label: &str, tip: &str, color: Option<egui::Color32>| -> bool {
            ui.add_enabled(on, IconButton::new(icon, label).named(roomy).colour(color)).on_hover_text(tip).on_disabled_hover_text(tip).clicked()
        };
        // (the buttons flow onto another row when the window is too narrow for one: nothing is cut off)
        ui.horizontal_wrapped(|ui| {
            // (a button that does not fit goes to the next row whole: its name is never folded to fit)
            ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
            ui.spacing_mut().item_spacing.x = if roomy { 6.0 } else { 2.0 };
            // ---- the job ----------------------------------------------------------
            if btn(ui, true, Icon::Pencil, "Draw", "Draw a part, or add to the drawing: rectangles, circles, slots, polygons, lines, points and bolt circles by their size and place, and move, turn, mirror, scale, offset or delete the outlines already there. With no job open it starts a new one", None) {
                actions.push(Action::CamDraw);
            }
            if btn(ui, true, Icon::Import, "Import", "Start a job from a drawing (DXF, SVG, IGES wireframe, HPGL plot, CSV of holes) or a 3D model (STL, OBJ)", None) {
                actions.push(Action::ImportDrawing);
            }
            if btn(ui, true, Icon::Open, "Open job", "Open a job saved from here (.bicam)", None) {
                actions.push(Action::OpenJob);
            }
            if btn(ui, has_job, Icon::Save, "Save job", "Save the job: the drawing, its setup and its toolpaths, to carry on later (Ctrl+S). File > Save job as... gives it another name", if job_unsaved { Some(ui.visuals().strong_text_color()) } else { None }) {
                actions.push(Action::SaveJob);
            }
            ui.separator();
            // ---- mill or lathe ---------------------------------------------------------
            let turning = self.docs[self.active].cam.as_ref().is_some_and(|c| c.job.turn.is_some());
            let wiring = self.docs[self.active].cam.as_ref().is_some_and(|c| c.job.wire.is_some());
            let torch = self.docs[self.active].cam.as_ref().and_then(|c| c.job.torch.as_ref().map(|t| t.kind));
            let torching = torch.is_some();
            ui.add_enabled_ui(has_job, |ui| {
                if ui.selectable_label(!turning && !wiring && !torching, "Mill").on_hover_text("Milling toolpaths: the part is held still and the tool turns").clicked() && (turning || wiring || torching) {
                    actions.push(Action::CamLathe(false));
                }
                if ui.selectable_label(turning, "Lathe").on_hover_text("Turning toolpaths: the part turns. Its profile is taken from the drawing (X along the spindle, Y the radius) or from the 3D model, spun about an axis").clicked() && !turning {
                    actions.push(Action::CamLathe(true));
                }
                // the machines that cut a sheet or a block right through
                let other = if wiring { "Wire" } else { torch.map_or("More", |k| k.name()) };
                let mut text = RichText::new(other);
                if wiring || torching {
                    text = text.strong().color(ui.visuals().selection.stroke.color).background_color(ui.visuals().selection.bg_fill);
                }
                wrap_before(ui, 80.0);
                ui.menu_button(text, |ui| {
                    if ui.selectable_label(wiring, "Wire EDM").on_hover_text("Outlines cut right through the stock by a wire, with the wire's offset left to the control").clicked() {
                        actions.push(Action::CamWire);
                        ui.close_menu();
                    }
                    for k in bicam::cam::torch::TorchKind::ALL {
                        let tip = match k {
                            bicam::cam::torch::TorchKind::Plasma => "A plasma table: outlines cut from sheet with a torch, pierced in the scrap, with the torch's height set for piercing and for cutting",
                            bicam::cam::torch::TorchKind::Laser => "A laser: outlines cut or marked with a narrow beam, switched on only while it cuts",
                            bicam::cam::torch::TorchKind::Waterjet => "A waterjet: outlines cut with a jet, with a wait at each pierce for it to break through",
                        };
                        if ui.selectable_label(torch == Some(k), k.name()).on_hover_text(tip).clicked() {
                            actions.push(Action::CamTorch(k));
                            ui.close_menu();
                        }
                    }
                })
                .response
                .on_hover_text("Other machines: wire EDM, plasma, laser and waterjet. The milling toolpaths are kept but not posted while one is chosen; Mill goes back to them");
            });
            ui.separator();
            // ---- toolpaths ----------------------------------------------------------
            if turning {
                use bicam::cam::turn::TurnKind;
                for (kind, label, tip) in [
                    (TurnKind::Face, "Face", "Face: square off the front of the bar, down to Z0"),
                    (TurnKind::Rough, "Rough", "Rough turn: take the bar down to the profile in passes along it, leaving a little for the finish cut"),
                    (TurnKind::Finish, "Finish", "Finish turn: one pass along the profile, from the centre of the front face to the back"),
                    (TurnKind::Groove, "Groove", "Groove: plunge a grooving blade into the grooves and undercuts a turning tool cannot reach"),
                    (TurnKind::Thread, "Thread", "Thread: cut an outside thread in passes (G92)"),
                    (TurnKind::Drill, "Drill", "Drill: a hole down the centre of the part, in pecks"),
                    (TurnKind::BoreRough, "Bore", "Rough bore: open the hole down the middle out towards the bore, a pass at a time, leaving a little for the finish cut (drill first)"),
                    (TurnKind::BoreFinish, "Fin bore", "Finish bore: one pass along the bore and down its shoulders"),
                    (TurnKind::ThreadIn, "ID thread", "Inside thread: cut a thread in the bore, in passes outwards from it (G92)"),
                    (TurnKind::PartOff, "Part off", "Part off: cut the finished part from the bar"),
                ] {
                    if ui.add(egui::Button::new(RichText::new(label).size(14.0)).min_size(egui::vec2(if roomy { 48.0 } else { 44.0 }, 26.0))).on_hover_text(tip).clicked() {
                        actions.push(Action::TurnAdd(kind));
                    }
                }
                // driven tools, for a lathe that has them and a C axis
                wrap_before(ui, 80.0);
                ui.menu_button(RichText::new("Live").size(14.0), |ui| {
                    for (kind, label, tip) in [
                        (TurnKind::CrossDrill, "Cross drill", "Holes drilled into the side of the part, towards its centre, evenly spaced round it"),
                        (TurnKind::EndDrill, "End drill", "Holes drilled into the front face, off centre, on a circle"),
                        (TurnKind::Flats, "Mill flats", "Flats milled on the end of the part: one, two opposite, a square, a hexagon or more"),
                        (TurnKind::Keyway, "Keyway", "A slot the width of the cutter milled along the part"),
                        (TurnKind::SideFlat, "Side flats (Y axis)", "Flats milled in the side of the part, anywhere along it: one, a pair for a spanner, or more. Needs a Y axis"),
                        (TurnKind::SidePocket, "Side pocket (Y axis)", "A rectangular pocket milled in the side of the part. Needs a Y axis"),
                        (TurnKind::FaceSlot, "Face slot", "A slot round a circle on the face of the part, through any angle up to a full ring"),
                        (TurnKind::FreeForm, "Free-form (from the model)", "Wherever the 3D model is not round, such as cams, lobes, flats and sculpted shapes, a ball mill follows its surface while the spindle turns as an axis. Needs a job made from a 3D model"),
                    ] {
                        if ui.button(label).on_hover_text(tip).clicked() {
                            actions.push(Action::TurnAdd(kind));
                            ui.close_menu();
                        }
                    }
                })
                .response
                .on_hover_text("Live tooling: drilling and milling with a driven tool while the spindle is held and turned as a C axis");
                wrap_before(ui, 80.0);
                ui.menu_button(RichText::new("More").size(14.0), |ui| {
                    for (kind, label, tip) in [
                        (TurnKind::GrooveIn, "Inside groove", "A groove cut outwards in the wall of a bore: for a circlip or an O-ring"),
                        (TurnKind::GrooveFace, "Face groove", "A ring groove cut into the face of the part"),
                        (TurnKind::Tap, "Tap", "Tap a hole on the centre line (G84). Drill it to tapping size first"),
                        (TurnKind::Ream, "Ream", "Ream a hole on the centre line: feed in, feed out"),
                        (TurnKind::Knurl, "Knurl", "Press a knurl into a stretch of the diameter"),
                        (TurnKind::Probe, "Probe", "A touch probe in the turret measures a face or a diameter, and can set the work offset or correct a tool's offset from it"),
                        (TurnKind::ToolSet, "Set tools", "The tool setter measures the job's tools and sets their offsets, or checks that one is not broken"),
                    ] {
                        if ui.button(label).on_hover_text(tip).clicked() {
                            actions.push(Action::TurnAdd(kind));
                            ui.close_menu();
                        }
                    }
                })
                .response
                .on_hover_text("More turning toolpaths: inside and face grooves, tapping, reaming and knurling");
                // what else holds a long or thin part
                wrap_before(ui, 80.0);
                ui.menu_button(RichText::new("Support").size(14.0), |ui| {
                    for (kind, label, tip) in [
                        (TurnKind::Centre, "Centre drill", "A short hole in the middle of the face for the tailstock's centre to sit in"),
                        (TurnKind::TailIn, "Tailstock in", "Bring the tailstock up. The toolpaths after this keep clear of it, and work on the end of the part is refused"),
                        (TurnKind::TailOut, "Tailstock out", "Take the tailstock back, before drilling, boring or parting off"),
                        (TurnKind::SteadyOn, "Steady on", "Fit a steady part way along the part. The toolpaths after this stop short of it"),
                        (TurnKind::SteadyOff, "Steady off", "Take the steady off again"),
                        (TurnKind::BarFeed, "Bar feed", "Open the chuck and let the bar come forward to a stop in the turret, then close it: the start of the next part. On a sliding headstock the stop is the cut-off blade, and the headstock goes back along the bar"),
                        (TurnKind::CatcherOut, "Parts catcher out", "Swing the parts catcher under the part, before parting off (M36)"),
                        (TurnKind::CatcherIn, "Parts catcher in", "Take the parts catcher back (M37)"),
                        (TurnKind::SubPickup, "Sub-spindle pick up", "The sub-spindle comes up and takes hold of the front of the part. Put Part off after it"),
                        (TurnKind::SubReturn, "Sub-spindle take over", "The sub-spindle goes home with the part and the program carries on there (G14), to work on the end that was in the chuck"),
                        (TurnKind::MainSpindle, "Back to main spindle", "The toolpaths after this are for the main spindle again (G15)"),
                    ] {
                        if ui.button(label).on_hover_text(tip).clicked() {
                            actions.push(Action::TurnAdd(kind));
                            ui.close_menu();
                        }
                    }
                })
                .response
                .on_hover_text("Tailstock and steady: entries in the toolpath list that take effect from where they are put");
            }
            for (kind, tip) in [
                (OpKind::Face, "Face: skim the top of the stock flat"),
                (OpKind::Contour, "Contour: follow an outline, outside, inside or on the line"),
                (OpKind::Pocket, "Pocket: clear out the inside of an outline, leaving any islands"),
                (OpKind::Drill, "Drill: drill, peck or tap the holes"),
                (OpKind::Rough, "Rough: clear the stock away from round a 3D model, layer by layer, leaving a little on it (needs a 3D model)"),
                (OpKind::Surface, "Surface: follow the top of a 3D model with passes side by side (needs a 3D model)"),
                (OpKind::Waterline, "Waterline: go round a 3D model at one height after another, for steep walls (needs a 3D model)"),
                (OpKind::Flats, "Flats: find the flat, level areas of a 3D model and finish each at its own height (needs a 3D model)"),
                (OpKind::Rotary, "Rotary: 4-axis. The part turns under the tool, which follows the model all the way round (needs a 3D model and rotary axes, set under Machine)"),
            ]
            .into_iter()
            .filter(|_| !turning && !wiring && !torching)
            {
                let tip = if has_job { tip.to_string() } else { format!("{}. Import a drawing first", tip) };
                if ui.add_enabled(has_job, egui::Button::new(RichText::new(kind.name()).size(14.0)).min_size(egui::vec2(if roomy { 52.0 } else { 44.0 }, 26.0))).on_hover_text(&tip).on_disabled_hover_text(&tip).clicked() {
                    actions.push(Action::CamAdd(kind));
                }
            }
            if torching && ui.add_enabled(has_job, egui::Button::new(RichText::new("Cut").size(14.0)).min_size(egui::vec2(62.0, 26.0))).on_hover_text("Cut: follow an outline right through the sheet, outside it for a part or inside it for a hole, from a pierce point in the scrap").clicked() {
                actions.push(Action::CamAdd(OpKind::Contour));
            }
            if !turning && !wiring && !torching {
                // measuring, with a probe in the spindle or the setter on the table
                wrap_before(ui, 80.0);
                ui.add_enabled_ui(has_job, |ui| {
                    ui.menu_button(RichText::new("Probe").size(14.0), |ui| {
                        if ui.button("Probe the part").on_hover_text("A touch probe finds a face, an edge, the middle of a bore, boss, pocket or web, or a corner, and can set the work offset from it").clicked() {
                            actions.push(Action::CamAdd(OpKind::Probe));
                            ui.close_menu();
                        }
                        if ui.button("Set tools").on_hover_text("The table's tool setter measures the job's tools and sets their offsets, or checks that one is not broken").clicked() {
                            actions.push(Action::CamAdd(OpKind::ToolSet));
                            ui.close_menu();
                        }
                    })
                    .response
                    .on_hover_text("Probing the part, and setting tools on the tool setter");
                });
            }
            if wiring && ui.add_enabled(has_job, egui::Button::new(RichText::new("Wire cut").size(14.0)).min_size(egui::vec2(62.0, 26.0))).on_hover_text("Wire cut: the wire follows an outline right through the stock, outside it for a punch or inside it for a die opening, in a rough cut and skims").clicked() {
                actions.push(Action::CamAdd(OpKind::Contour));
            }
            ui.separator();
            // ---- the program ----------------------------------------------------------
            let save_color = if dirty && has_program { Some(ui.visuals().strong_text_color()) } else { None };
            if btn(ui, has_program, Icon::Program, "Save NC", "Save the posted program as an NC file, for the machine. It does not save the job it is posted from: Save job does", save_color) {
                actions.push(Action::SaveProgram);
            }
            if btn(ui, has_program, Icon::Send, "Send", "Send the posted program to the machine...", None) {
                actions.push(Action::SendWindow);
            }
            if !turning && has_job {
                wrap_before(ui, 80.0);
                ui.menu_button(RichText::new("Templates").size(14.0), |ui| {
                    if ui.button("Find features...").on_hover_text("Look at the drawing or the 3D model for what there is to machine: holes by size, pockets with their islands, open faces and steps, the outside of the part. Then choose which to make toolpaths for. On a 3D model the depths are measured and the outlines are taken from the model itself").clicked() {
                        actions.push(Action::CamFeatures);
                        ui.close_menu();
                    }
                    ui.separator();
                    if ui.button("Save these toolpaths...").on_hover_text("Save this setup's toolpaths, with their tools and settings, to a file to use on another part").clicked() {
                        actions.push(Action::TemplateSave);
                        ui.close_menu();
                    }
                    if ui.button("Add from a template...").on_hover_text("Add the toolpaths of a saved template to this job. Their outlines are not carried over: each takes what suits it until you choose under Geometry").clicked() {
                        actions.push(Action::TemplateLoad);
                        ui.close_menu();
                    }
                })
                .response
                .on_hover_text("Toolpath templates: a set of toolpaths and settings kept in a file and used again");
            }
            if !torching && btn(ui, has_job, Icon::Sheet, "Setup sheet", if wiring { "Save a page for the machinist: the stock and the wire, the offsets to put in the control, a picture with every start hole and tab, and the cuts in order. It opens and prints from a web browser" } else if turning { "Save a page for the machinist: the bar and how far it stands out, a picture of the part in the chuck, the turret stations to load and the toolpaths in order. It opens and prints from a web browser" } else { "Save a page for the machinist: each setup's stock, zero, clamps, tools to load and toolpaths. It opens and prints from a web browser" }, None) {
                actions.push(Action::SetupSheet);
            }
            // (what stands at the right has a row of its own when there is not room left for it on this one)
            if ui.available_size_before_wrap().x < 360.0 {
                ui.end_row();
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = 10.0;
                let a = &self.docs[self.active].analysis;
                // (only as much of the readout as there is room left for)
                let room = ui.available_width();
                if has_program && room > 120.0 {
                    // the checker's verdict, with what it found on hover
                    let (errors, warnings) = (a.count(Severity::Error), a.count(Severity::Warning));
                    let (sign, text, color) = if errors > 0 {
                        (Icon::Alert, format!("{} error{}", errors, if errors == 1 { "" } else { "s" }), pal.error)
                    } else if warnings > 0 {
                        (Icon::Alert, format!("{} warning{}", warnings, if warnings == 1 { "" } else { "s" }), pal.warning)
                    } else {
                        (Icon::Check, "No problems".to_string(), pal.comment)
                    };
                    // (this row is filled from the right: the sign comes after its words to stand before them)
                    let shown = ui.label(RichText::new(text).color(color));
                    ui.spacing_mut().item_spacing.x = 5.0;
                    crate::icons::mark(ui, sign, color);
                    ui.spacing_mut().item_spacing.x = 14.0;
                    if !a.diagnostics.is_empty() {
                        let list: Vec<String> = a.diagnostics.iter().take(8).map(|d| format!("Line {}: {}", d.line + 1, d.message)).collect();
                        shown.on_hover_text(list.join("\n"));
                    }
                    let st = &a.stats;
                    let n = st.tools.len();
                    if room > 300.0 {
                        ui.label(format!("{} tool{}", n, if n == 1 { "" } else { "s" }));
                        ui.spacing_mut().item_spacing.x = 10.0;
                        ui.label(format_duration(st.time)).on_hover_text("Estimated run time of the posted program");
                        ui.spacing_mut().item_spacing.x = 5.0;
                        crate::icons::mark(ui, Icon::Clock, ui.visuals().text_color());
                    }
                }
            });
        });
    }
}


impl App {
    /// The Toolpaths panel for lathe work.
    fn turn_panel(ui: &mut egui::Ui, state: &mut CamState, library: &std::collections::HashMap<String, bicam::stock::ToolShape>) {
        use bicam::cam::{self, turn::TurnKind};
        Self::file_row(ui, state);
        let model_info = state.model_info.clone();
        let has_model = state.job.source.as_ref().unwrap_or(&state.job.geometry).model.is_some();
        let changed_since = state.changed_since();
        ui.ctx().data_mut(|d| d.insert_temp(egui::Id::new("cam_waits_for_post"), state.from_program));
        // (the same button at the head of the Machine window, pressed last time round)
        let post_now = ui.ctx().data_mut(|d| d.remove_temp::<bool>(egui::Id::new("cam_post_now"))).unwrap_or(false);
        let Some(t) = state.job.turn.as_mut() else { return };
        state.sel = state.sel.min(t.ops.len().saturating_sub(1));
        let (sel, count) = (state.sel, t.ops.len());
        let (can_undo, can_redo) = (state.history.can_undo(), state.history.can_redo());
        let mut step: Option<bool> = None;
        ui.horizontal(|ui| {
            ui.label(RichText::new("Toolpaths").strong().size(15.0));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                let any = count > 0;
                if ui.add_enabled(any, egui::Button::new("Delete").small()).on_hover_text("Delete the selected toolpath").clicked() {
                    t.ops.remove(sel);
                    state.sel = sel.min(t.ops.len().saturating_sub(1));
                }
                if ui.add_enabled(any, egui::Button::new("Copy").small()).on_hover_text("Make a copy of the selected toolpath, below it").clicked() {
                    let mut copy = t.ops[sel].clone();
                    copy.name = format!("{} copy", copy.name);
                    t.ops.insert(sel + 1, copy);
                    state.sel = sel + 1;
                }
                if ui.add_enabled(any && sel + 1 < count, egui::Button::new("Dn").small()).on_hover_text("Run the selected toolpath later").clicked() {
                    t.ops.swap(sel, sel + 1);
                    state.sel = sel + 1;
                }
                if ui.add_enabled(any && sel > 0, egui::Button::new("Up").small()).on_hover_text("Run the selected toolpath earlier").clicked() {
                    t.ops.swap(sel, sel - 1);
                    state.sel = sel - 1;
                }
                if ui.add_enabled(can_redo, egui::Button::new("Redo").small()).on_hover_text("Put back the change that was undone (Ctrl+Y)").clicked() {
                    step = Some(true);
                }
                if ui.add_enabled(can_undo, egui::Button::new("Undo").small()).on_hover_text("Take back the last change to the job (Ctrl+Z). A hundred steps are kept").clicked() {
                    step = Some(false);
                }
            });
        });
        if let Some(forward) = step {
            // (the rest of the panel is drawn from the job as it now is, next time round)
            state.undo(forward);
            return;
        }
        ui.separator();
        let ctx = ui.ctx().clone();
        let weak = ui.visuals().weak_text_color();
        let dragging = ctx.input(|i| i.pointer.any_down());
        let mut rebuild = false;
        // (the job's setups, to list: a job from before lathes had setups has the one it is)
        let setups_listed: Vec<(String, u32)> = if state.job.setups.is_empty() { vec![(state.job.setup_name.clone(), state.job.wcs)] } else { state.job.setups.iter().enumerate().map(|(k, su)| if k == state.job.active { (state.job.setup_name.clone(), state.job.wcs) } else { (su.name.clone(), su.wcs) }).collect() };
        let setup_active = state.job.active.min(setups_listed.len().saturating_sub(1));
        // (what was asked of them: 0 take up, 1 add, 2 remove; and which)
        let mut setup_act: Option<(u8, usize)> = None;
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 3.0;
            if state.from_program {
                // (Some(true): post from the job from here on; Some(false): let the job go)
                let pressed = recreated_box(ui, &state.recreate_notes, count, "profile", changed_since);
                match if post_now { Some(true) } else { pressed } {
                    Some(true) => {
                        state.from_program = false;
                        state.posted = None;
                    }
                    Some(false) => state.forget = true,
                    None => {}
                }
            }
            tree_help(ui);
            // ---- setups: each a holding of the part, with its own profile and turning work, on its own work offset ----
            if setups_listed.len() > 1 {
                tree_section(ui, "Setups");
            }
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                if setups_listed.len() > 1 {
                    for (k, (setup, wcs)) in setups_listed.iter().enumerate() {
                        let shown = if setup.starts_with('G') && setup.len() == 3 { setup.clone() } else { format!("{} (G{})", setup, wcs) };
                        if ui.selectable_label(k == setup_active, shown).on_hover_text("A setup is one holding of the part: its own profile and toolpaths, on its own work offset, posted as its own program. Click it to work on it: the viewer, the toolpaths and the program change to it").clicked() && k != setup_active {
                            setup_act = Some((0, k));
                        }
                    }
                }
                if ui.small_button("Add setup").on_hover_text("A new setup after the others, for the other end of the part: the same bar, turned end for end, on the next work offset and with the next program number. It starts with no toolpaths").clicked() {
                    setup_act = Some((1, 0));
                }
                if ui.add_enabled(setups_listed.len() > 1, egui::Button::new("Remove setup").small()).on_hover_text("Remove the setup you are working on (the highlighted one), with its toolpaths").clicked() {
                    setup_act = Some((2, setup_active));
                }
            });
            tree_section(ui, "Job - Lathe");
            ui.scope(|ui| {
                    { let branch_says: String = model_info.as_ref().and_then(|m| m.1.first()).map_or("none".to_string(), |f| f.1.iter().filter(|p| !matches!(p.as_str(), "DRAWING" | "3D MODEL")).cloned().collect::<Vec<_>>().join(", ").to_lowercase()); let branch_title: &str = "Model"; tree_branch(ui, "turn_model", 0.0, Glyph::Cube, branch_title, &branch_says, "What the job is made from, worked out as soon as it is opened: the turned part's length and diameter, its volume and weight, and how much of the bar is cut away.", |ui| {
                            model_body(ui, model_info.as_ref(), false);
                            ui.add_space(4.0);
                            ui.weak("Weight is for the material under Properties. The same facts are written at the head of the program.");
                        }); }
                    { let branch_says: String = state.job.name.clone(); let branch_title: &str = "Properties"; tree_branch(ui, "turn_props", 0.0, Glyph::Sheet, branch_title, &branch_says, "Settings for the whole job: its name, program number, the fastest the spindle may turn, and coolant.", |ui| {
                            egui::Grid::new("turn_job").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                param_label(ui, "Name");
                                ui.add(egui::TextEdit::singleline(&mut state.job.name).desired_width(140.0));
                                ui.end_row();
                                param_label(ui, "Program");
                                ui.add(egui::DragValue::new(&mut state.job.program).range(1..=9999).prefix("O"));
                                ui.end_row();
                                param_label(ui, "Spindle limit");
                                ui.add(egui::DragValue::new(&mut t.max_rpm).range(100.0..=20000.0).speed(50.0).max_decimals(0).suffix(" rpm")).on_hover_text("As fast as the spindle may turn (G50). At constant surface speed the spindle speeds up as the tool nears the centre, up to this");
                                ui.end_row();
                                param_label(ui, "Coolant");
                                let codes = if t.wording.on() { format!("{} / {}", t.wording.coolant[0], t.wording.coolant[1]) } else { "M8 / M9".to_string() };
                                ui.checkbox(&mut t.coolant, codes);
                                ui.end_row();
                            });
                        }); }
                    let bar = t.bar_radius() * 2.0;
                    { let branch_says: String = format!("{} mm bar, part {:.1} mm long", cam::num(bar).trim_end_matches('.'), t.length()); let branch_title: &str = "Stock"; tree_branch(ui, "turn_stock", 0.0, Glyph::Block, branch_title, &branch_says, "The bar the part is turned from, which end is the front, and how much is left to face off and part off.", |ui| {
                            egui::Grid::new("turn_stock_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                param_label(ui, "Bar diameter");
                                ui.horizontal(|ui| {
                                    ui.add(egui::DragValue::new(&mut t.bar).range(0.0..=2000.0).speed(0.25).max_decimals(2).suffix(" mm")).on_hover_text("Diameter of the bar the part is turned from. 0 takes the next millimetre above the part");
                                    if t.bar <= 0.0 {
                                        ui.weak("automatic");
                                    }
                                });
                                ui.end_row();
                                param_label(ui, "Extra on the face");
                                ui.add(egui::DragValue::new(&mut t.face_stock).range(0.0..=50.0).speed(0.05).max_decimals(2).suffix(" mm")).on_hover_text("How far the bar sticks out past the finished front face, to be faced off");
                                ui.end_row();
                                if has_model {
                                    param_label(ui, "Turns about");
                                    ui.horizontal(|ui| {
                                        for (k, name) in ["X", "Y", "Z"].iter().enumerate() {
                                            if ui.selectable_label(t.axis == k, *name).on_hover_text("The axis of the model that lies along the spindle").clicked() && t.axis != k {
                                                t.axis = k;
                                                rebuild = true;
                                            }
                                        }
                                    });
                                    ui.end_row();
                                }
                                param_label(ui, "Front face");
                                if ui.checkbox(&mut t.flip, "Other end to the front").on_hover_text("Which end of the part faces the tailstock, where Z0 is").changed() {
                                    rebuild = true;
                                }
                                ui.end_row();
                            });
                            ui.weak(if has_model { "The profile is the model's outline spun about that axis, through its middle." } else { "The profile is the drawing: X along the spindle, the distance from Y0 the radius." });
                            let deepest = t.bore.iter().copied().fold(0.0f32, f32::max);
                            ui.weak(if deepest > 0.0 { format!("Bore found: up to {} mm diameter.", cam::num(deepest as f64 * 2.0).trim_end_matches('.')) } else if has_model { "No bore found in the model.".to_string() } else { "No bore: draw the part in section, with its inside line, to have one.".to_string() });
                        }); }
                    // ---- collisions: everything found, in one place ----
                    let n_hits = state.scan.hits.len();
                    { let branch_says: String = if !state.job.collide.on { "not looked for".to_string() } else if n_hits == 0 && !state.scan.avoided.is_empty() { format!("none found, {} avoided", state.scan.avoided.len()) } else if n_hits == 0 { "none found".to_string() } else { format!("{} FOUND", n_hits) }; let branch_title: &str = "Collisions"; tree_branch(ui, "turn_collide", 0.0, if n_hits > 0 { Glyph::Alert } else { Glyph::Shield }, branch_title, &branch_says, "Everything that would run into something, found by following the turning program move by move: the tool against the bar as it is turned away, the chuck's jaws and the tailstock, and the lathe itself.", |ui| {
                            collisions_body(ui, &mut state.job.collide, &state.scan, &mut state.show_hit, &mut state.look_at);
                        }); }
                    let lathe_says = if t.wording.on() { cam::turn::Wording::MAKES[t.wording.make()].to_string() } else if t.machine.on { format!("{:.0} mm chuck, bar {:.1} mm out", t.machine.chuck_dia, t.stick_out()) } else { "not checked".to_string() };
                    { let branch_says: String = lathe_says.clone(); let branch_title: &str = "Machine"; tree_branch(ui, "turn_lathe", 0.0, Glyph::Machine, branch_title, &branch_says, "The size and shape of your lathe: chuck, jaws, turret and travel. Turn the checks on to be warned when a tool or its holder would hit something.", |ui| {
                            // ---- whose words the program is written in ------------------------------------
                            ui.horizontal(|ui| {
                                ui.label("Post for");
                                let mut make = t.wording.make();
                                let was = make;
                                egui::ComboBox::from_id_salt("turn_make").selected_text(cam::turn::Wording::MAKES[make]).show_ui(ui, |ui| {
                                    for (k, name) in cam::turn::Wording::MAKES.iter().enumerate() {
                                        ui.selectable_value(&mut make, k, *name);
                                    }
                                }).response.on_hover_text("Which make of lathe the program is worded for. A Fanuc or Haas lathe has it as BiCAM writes it. Citizen Cincom M32 (type V) sets the job up for that sliding-headstock lathe and its Mitsubishi control: the gang tool post's work in $1, the turret's channel $2 with no work, the back spindle's in $3, tools called T0100 with the offset on the first move, spindles as M3 S1= and M23 S2=, and Citizen's codes for the collets, coolant and the end of the program. Every code can be changed below and under Support");
                                if make != was {
                                    t.set_make(make);
                                }
                            });
                            if t.wording.on() {
                                let w = &mut t.wording;
                                ui.checkbox(&mut w.proved, "Checked against the machine's manual").on_hover_text("Until this is ticked every program is posted with a warning that its codes have not been proved on the machine. Tick it once a program has been read through against the lathe's own programming manual and every code below, and under Support, is right for it");
                                egui::CollapsingHeader::new("The words of this post").id_salt("turn_wording").show(ui, |ui| {
                                    egui::Grid::new("turn_wording_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                        let [rpm_main, rpm_sub] = &mut w.rpm;
                                        let [css_main, css_sub] = &mut w.css;
                                        let [clamp_main, clamp_sub] = &mut w.clamp;
                                        let [stop_main, stop_sub] = &mut w.stop;
                                        let [cool_on, cool_off] = &mut w.coolant;
                                        let [end_main, end_sub] = &mut w.end;
                                        for (label, code, hint, tip) in [
                                            ("A channel begins", &mut w.begin, "left out", "What is written at the top of each channel, in place of G21 G18 G40 G97 G99"),
                                            ("Tools sent home", &mut w.home, "left out", "What sends the tools home at the start and the end, in place of G28 U0. W0. Left empty, nothing is written"),
                                            ("Tool called", &mut w.tool, "T{t}{t}", "How a tool is called: {t} is its station as two figures. T{t}00 gives T0100 for station 1"),
                                            ("Tool's offset", &mut w.offset, "none", "The word that puts the tool's offset on, written on the first move after the tool is called: T{t} gives G0 X14. Z0. T01. Left empty, none is written"),
                                            ("Spindle on", rpm_main, "G97 S{s} M3", "The main spindle set turning: {s} is the turns a minute"),
                                            ("Back spindle on", rpm_sub, "G97 S{s} M3", "The back spindle set turning: {s} is the turns a minute"),
                                            ("At surface speed", css_main, "by rpm", "The main spindle at a constant surface speed: {s} is the speed in m/min. Left empty, a toolpath set to a surface speed is run at the turns a minute that give it at the bar's diameter"),
                                            ("Back, at surface speed", css_sub, "by rpm", "The back spindle at a constant surface speed. Left empty, it is run at the turns a minute that give the speed at the bar's diameter"),
                                            ("Speed limit", clamp_main, "left out", "The fastest the main spindle may go at a constant surface speed: {s} is the limit. Left empty, nothing is written"),
                                            ("Back speed limit", clamp_sub, "left out", "The same for the back spindle"),
                                            ("Spindle stop", stop_main, "M5", "The main spindle stopped"),
                                            ("Back spindle stop", stop_sub, "M5", "The back spindle stopped"),
                                            ("Coolant on", cool_on, "left out", "Coolant on. Left empty, nothing is written"),
                                            ("Coolant off", cool_off, "left out", "Coolant off"),
                                            ("Wait", &mut w.dwell, "G4 P{s}", "A wait: {s} is the time in seconds"),
                                            ("Program ends", end_main, "M99 or M30", "What ends the main spindle's channel. A semicolon begins a new line: M56;G999;N999;M2;M99 counts the part and goes round again on a Citizen"),
                                            ("Back channel ends", end_sub, "M99 or M30", "What ends the back spindle's channel"),
                                            ("All channels", &mut w.channels, "none", "The line that begins each channel the lathe's program has to have, with spaces between: $1 $2 $3. One the job gives no work is written with what is under A channel with no work"),
                                            ("A channel with no work", &mut w.idle, "nothing", "What is written under the head of a channel the job gives no work"),
                                        ] {
                                            ui.label(label);
                                            ui.add(egui::TextEdit::singleline(code).desired_width(150.0).hint_text(hint)).on_hover_text(tip);
                                            ui.end_row();
                                        }
                                        ui.label("Not programmed");
                                        ui.horizontal(|ui| {
                                            ui.add(egui::DragValue::new(&mut w.unused.0).range(0..=99).prefix("from T")).on_hover_text("Stations on a tool post this post does not write a program for: the first of them. On the Citizen M32 these are the turret's, T21 to T30. A toolpath given one of them is warned of");
                                            ui.add(egui::DragValue::new(&mut w.unused.1).range(0..=99).prefix("count ")).on_hover_text("How many stations, counted from the first. 0 for none");
                                        });
                                        ui.end_row();
                                    });
                                    ui.weak("A semicolon in any of these begins a new line. The codes for the collets, the back spindle, the channels and their waits are under Support.");
                                });
                            }
                            let least = t.least_out();
                            let m = &mut t.machine;
                            ui.checkbox(&mut m.on, "Check the job against this lathe").on_hover_text("Draw the chuck and its jaws in the view, let the program be played through, and report a tool that comes too near the jaws or the chuck, goes past the turret's travel, or a bar that stands out too far or is too big");
                            ui.add_enabled_ui(m.on, |ui| {
                                egui::Grid::new("turn_lathe_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                    param_label(ui, "Chuck");
                                    ui.add(egui::DragValue::new(&mut m.chuck_dia).range(20.0..=3000.0).speed(1.0).max_decimals(0).suffix(" mm dia")).on_hover_text("Diameter of the chuck's body");
                                    ui.end_row();
                                    param_label(ui, "Jaws");
                                    ui.horizontal(|ui| {
                                        ui.add(egui::DragValue::new(&mut m.jaw_len).range(0.0..=500.0).speed(0.5).max_decimals(1).prefix("long ").suffix(" mm")).on_hover_text("How far the jaws stand out from the face of the chuck");
                                        ui.add(egui::DragValue::new(&mut m.jaw_height).range(0.0..=500.0).speed(0.5).max_decimals(1).prefix("high ").suffix(" mm")).on_hover_text("How far the jaws reach out from the bar they grip");
                                    });
                                    ui.end_row();
                                    param_label(ui, "Bar stands out");
                                    ui.horizontal(|ui| {
                                        ui.add(egui::DragValue::new(&mut m.stick_out).range(0.0..=5000.0).speed(0.5).max_decimals(1).suffix(" mm")).on_hover_text("From the front of the jaws to the end of the bar. 0 takes the least the job needs and 5 mm more");
                                        ui.weak(if m.stick_out <= 0.0 { format!("automatic: {:.1}", least + 5.0) } else { format!("least {:.1}", least) });
                                    });
                                    ui.end_row();
                                    param_label(ui, "Keep clear by");
                                    ui.add(egui::DragValue::new(&mut m.gap).range(0.0..=100.0).speed(0.1).max_decimals(1).suffix(" mm")).on_hover_text("How near the point of a tool may come to the jaws or the chuck before it is reported");
                                    ui.end_row();
                                    param_label(ui, "Travel");
                                    ui.horizontal(|ui| {
                                        ui.add(egui::DragValue::new(&mut m.travel_x).range(10.0..=5000.0).speed(1.0).max_decimals(0).prefix("X ").suffix(" dia")).on_hover_text("The largest diameter the turret can stand a tool at");
                                        ui.add(egui::DragValue::new(&mut m.travel_z).range(10.0..=20000.0).speed(1.0).max_decimals(0).prefix("Z ").suffix(" mm")).on_hover_text("How far a tool's point can be from the face of the chuck");
                                    });
                                    ui.end_row();
                                    param_label(ui, "Turret block");
                                    ui.add(egui::DragValue::new(&mut m.block).range(0.0..=1000.0).speed(1.0).max_decimals(0).suffix(" mm wide")).on_hover_text("How wide the turret's tool block is along the part, behind a tool that stands out across it. It is checked against the jaws, the chuck and the bar for every toolpath that says how far its tool Stands out");
                                    ui.end_row();
                                    param_label(ui, "Turret");
                                    ui.horizontal(|ui| {
                                        ui.checkbox(&mut m.turret, "Its other tools").on_hover_text("Model the turret as a disc with every tool the job uses on it. While one tool cuts, the others are carried round with it, and a warning says when one would run into the chuck, its jaws or the bar. Only tools whose toolpaths say how far they Stand out are judged");
                                        if m.turret {
                                            ui.add(egui::DragValue::new(&mut m.stations).range(2..=60).suffix(" stations")).on_hover_text("How many stations the turret has. Station numbers give the angle between tools");
                                            ui.add(egui::DragValue::new(&mut m.turret_r).range(20.0..=2000.0).speed(1.0).max_decimals(0).prefix("radius ").suffix(" mm")).on_hover_text("The radius of the turret at its tool blocks: from its middle to where a tool standing across the part comes out of its block");
                                        }
                                    });
                                    ui.end_row();
                                    param_label(ui, "Spindle bore");
                                    ui.add(egui::DragValue::new(&mut m.spindle_bore).range(1.0..=1000.0).speed(0.5).max_decimals(1).suffix(" mm")).on_hover_text("The largest bar that goes through the spindle. Checked when the job has a Bar feed");
                                    ui.end_row();
                                });
                            });
                            ui.weak("The point of each tool is checked, and its holder and the turret's block where a toolpath says how far its tool Stands out. Work at the sub-spindle is not checked.");
                            ui.add_space(4.0);
                            // ---- a sliding headstock ------------------------------------------------------
                            ui.checkbox(&mut t.swiss.on, "Sliding headstock (Swiss type)").on_hover_text("The bar is fed out through a guide bushing past tools that stay put along it. The program is written with Z moving the bar: Z+ feeds it out, so a place 30 mm along the part is Z30. No tool stands off in front of the bar, and the toolpaths are checked for drawing turned bar back into the bushing");
                            if t.swiss.on {
                                egui::Grid::new("turn_swiss_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                    param_label(ui, "Bar drawn back");
                                    ui.horizontal(|ui| {
                                        ui.add(egui::DragValue::new(&mut t.swiss.front).range(0.0..=50.0).speed(0.1).max_decimals(1).prefix("start ").suffix(" mm")).on_hover_text("How far the end of the bar may be drawn back behind the tools, for a tool to start clear of it or a thread to get up to speed");
                                        ui.add(egui::DragValue::new(&mut t.swiss.back_max).range(0.0..=500.0).speed(0.5).max_decimals(1).prefix("turned ").suffix(" mm")).on_hover_text("How much bar that has already been fed out and turned may be drawn back into the guide bushing. Turned bar is smaller than the bushing, so it is no longer held there, and a burr can jam in it");
                                    });
                                    ui.end_row();
                                    param_label(ui, "Headstock travel");
                                    ui.add(egui::DragValue::new(&mut t.swiss.stroke).range(1.0..=2000.0).speed(1.0).max_decimals(0).suffix(" mm")).on_hover_text("How far the headstock travels: the longest part it can feed out in one go");
                                    ui.end_row();
                                    param_label(ui, "Guide bushing");
                                    ui.horizontal(|ui| {
                                        ui.checkbox(&mut t.swiss.bushing, "fitted").on_hover_text("Unticked, the bushing has been left out and the collet alone holds the bar, as a chuck would: for a short part, or bar that is not round and true enough to run in a bushing. Turned bar may then be drawn back as far as you like, but the bar is held only at the collet, so how far out of it a tool cuts is checked instead");
                                        if !t.swiss.bushing {
                                            ui.add(egui::DragValue::new(&mut t.swiss.out_max).range(0.5..=20.0).speed(0.1).max_decimals(1).prefix("cut within ").suffix(" diameters")).on_hover_text("With no bushing: the furthest from the collet a tool may cut, as so many times the bar's diameter. Three is usual");
                                        }
                                    });
                                    ui.end_row();
                                });
                                ui.add_enabled(t.swiss.bushing, egui::Checkbox::new(&mut t.swiss.stretches, "Rough and finish a stretch at a time")).on_hover_text("Roughing works along the part in stretches no longer than turned bar may be drawn back, and a Finish turn that comes straight after a Rough turn takes its turn at each stretch: the stretch is roughed, finished, and only then is the bar fed on. Nothing goes back over bar that has left the bushing. Unticked, each toolpath runs the whole length on its own, as on a fixed headstock, and is checked for what it draws back");
                                ui.checkbox(&mut t.swiss.again, "Run again for the next part (M99)").on_hover_text("The program ends M99 instead of M30, with the cut-off blade left across the end of the bar, and starts without sending the tools home: it goes round for one part after another. Put a Bar feed first in the list, which feeds the bar on against the blade, and a Part off last");
                                ui.add_enabled(t.swiss.bushing, egui::Checkbox::new(&mut t.swiss.regrip, "Re-grip the bar for a long part")).on_hover_text("For a part longer than the headstock travels. Where the next toolpath, or the next stretch of roughing and finishing, would take the headstock past its travel, the tools go clear, the collet lets go of the bar, the headstock goes back along it and the collet takes a new hold. From there on the program's Z is that much less than the length along the part, and a remark in the program says by how much. While the collet is open only the guide bushing holds the bar, unless the lathe's codes say what else does. Needs the guide bushing, and Rough and finish a stretch at a time for a toolpath that is itself longer than the travel");
                                ui.checkbox(&mut t.swiss.channels, "Two channels: both spindles cut at once").on_hover_text("The program is written in two parts, one for each channel of the control: the main spindle's work in the first, the sub-spindle's in the second. Each waits for the other where the part is handed over, and otherwise they run together, so the back of one part is cut while the front of the next is. Unticked, it is one program that does the work at each spindle in turn. How the channels begin, how they wait and the letter of the sub-spindle's slide are set with the lathe's codes below");
                                ui.checkbox(&mut t.swiss.gang_on, "Tools sit on a gang").on_hover_text("The tools stand side by side in rows, each row for one kind of tool, and are numbered by where they sit. Ticked, every toolpath's station is checked against the row for its kind");
                                if t.swiss.gang_on {
                                    egui::Grid::new("turn_gang_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                        for (g, (label, tip)) in [
                                            ("Turning tools", "The tools that cut the outside of the bar: turning, grooving, threading and the cut-off blade"),
                                            ("End tools", "The tools that work on the end of the bar: drills, taps, reamers and boring bars"),
                                            ("Driven tools", "The driven tools: cross drills, mills and the like"),
                                            ("Sub-spindle tools", "The tools that work on the part once the sub-spindle holds it"),
                                        ].into_iter().enumerate() {
                                            param_label(ui, label);
                                            ui.horizontal(|ui| {
                                                ui.add(egui::DragValue::new(&mut t.swiss.gang[g].0).range(1..=99).prefix("from T")).on_hover_text(format!("{tip}. The number of the first position in the row"));
                                                ui.add(egui::DragValue::new(&mut t.swiss.gang[g].1).range(0..=30).suffix(" positions")).on_hover_text("How many positions the row has");
                                            });
                                            ui.end_row();
                                        }
                                    });
                                    if ui.small_button("Number the tools for the gang").on_hover_text("Give every tool a position in the row for its kind, in the order the tools are first used. Toolpaths that shared a tool still share it").clicked() {
                                        bicam::cam::turn::gang_renumber(t);
                                    }
                                }
                                ui.weak(if t.swiss.bushing { "The chuck's checks do not apply: the guide bushing holds the bar at the tools." } else { "The chuck's checks do not apply: the collet holds the bar, and how far out of it a tool cuts is checked." });
                            }
                            // ---- what the lathe has for each station, read back ---------------------
                            ui.horizontal(|ui| {
                                param_label(ui, "Tool offsets");
                                if ui.small_button("Read from a file...").on_hover_text("Read the stations' offsets as the lathe has them, from a file it has written out: the program a Fanuc lathe punches (G10 P.. X.. Z.. R.. Q..), or a LinuxCNC lathe tool table. Each station's nose radius and the way its point faces are then held against what the job expects").clicked() {
                                    state.file_cmd = Some(5);
                                }
                                if !t.measured.is_empty() && ui.small_button("Forget").on_hover_text("Drop what was read").clicked() {
                                    t.measured.clear();
                                }
                            });
                            if !t.measured.is_empty() {
                                let said = t.measured_report();
                                for (line, bad) in &said {
                                    if *bad {
                                        ui.colored_label(ui.visuals().warn_fg_color, line);
                                    } else {
                                        ui.weak(line);
                                    }
                                }
                                if said.iter().any(|l| l.0.contains("against")) && ui.small_button("Use the control's nose radii").on_hover_text("Give each finishing toolpath the nose radius the control has for its tool, so a path worked out in the program allows for the insert that is really fitted").clicked() {
                                    t.use_measured_noses();
                                }
                            }
                            egui::Grid::new("turn_setter_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                param_label(ui, "Tool setter");
                                ui.horizontal(|ui| {
                                    ui.add(egui::TextEdit::singleline(&mut t.setter_down).desired_width(55.0).hint_text("by hand")).on_hover_text("The code that brings the tool setter's arm down. Empty for one swung down by hand: the program then stops and says so");
                                    ui.add(egui::TextEdit::singleline(&mut t.setter_up).desired_width(55.0).hint_text("by hand")).on_hover_text("The code that takes the arm back");
                                });
                                ui.end_row();
                                param_label(ui, "Measures with");
                                ui.add(egui::TextEdit::singleline(&mut t.setter_call).desired_width(170.0)).on_hover_text("The line that measures one tool, from your tool setter's handbook. {t} is replaced by the station, {b} by the way the tool's point faces (1 to 8), and {h} by a tolerance word when tools are being checked for breakage");
                                ui.end_row();
                            });
                            {
                                let mo = &mut t.machine.motion;
                                ui.checkbox(&mut mo.on, "Time with acceleration").on_hover_text("Work the run time out the way the machine really moves: every move speeds up and slows down, corners are slowed for, and rapids go at this machine's rate. Without it each move is timed at its full feed from end to end, which is too quick for work made of many short moves. It changes the times shown, the playback and the setup sheet, not the program");
                                if mo.on {
                                    egui::Grid::new("turn_motion_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                        param_label(ui, "Acceleration");
                                        ui.horizontal(|ui| {
                                            ui.add(egui::DragValue::new(&mut mo.accel).range(10.0..=100000.0).speed(10.0).max_decimals(0).suffix(" mm/s²")).on_hover_text("How hard the axes accelerate. About 500 for a small router or hobby mill, 2000 to 5000 for a machining centre (9810 is 1 g)");
                                            ui.weak(format!("{:.2} g", mo.accel / 9810.0));
                                        });
                                        ui.end_row();
                                        param_label(ui, "Rapid rate");
                                        ui.add(egui::DragValue::new(&mut mo.rapid).range(100.0..=200000.0).speed(100.0).max_decimals(0).suffix(" mm/min")).on_hover_text("How fast the machine moves at G0");
                                        ui.end_row();
                                        param_label(ui, "Corner rounding");
                                        ui.add(egui::DragValue::new(&mut mo.corner).range(0.001..=5.0).speed(0.005).max_decimals(3).suffix(" mm")).on_hover_text("How far the control lets the path cut a corner so as not to stop at it. Bigger is quicker through corners and curves. 0.01 to 0.05 for finishing, more for roughing modes");
                                        ui.end_row();
                                    });
                                }
                            }

                        }); }
                    { let branch_says: String = "tailstock and steady".to_string(); let branch_title: &str = "Support"; tree_branch(ui, "turn_support", 0.0, Glyph::Clamp, branch_title, &branch_says, "The tailstock and steady rest: the size of the centre and the codes your lathe uses to move them.", |ui| {
                            egui::Grid::new("turn_support_grid").num_columns(2).spacing([10.0, 5.0]).show(ui, |ui| {
                                param_label(ui, "Tailstock centre");
                                ui.add(egui::DragValue::new(&mut t.tail_body).range(5.0..=500.0).speed(0.5).max_decimals(1).suffix(" mm dia")).on_hover_text("Diameter of the body of the live centre. Tools keep outside it on their way to and from the part");
                                ui.end_row();
                                param_label(ui, "Tailstock in");
                                ui.add(egui::TextEdit::singleline(&mut t.tail_in).desired_width(70.0).hint_text("by hand")).on_hover_text("The code that brings the tailstock up: M21 on a Haas. Leave empty for a tailstock moved by hand: the program then stops and says what to do");
                                ui.end_row();
                                param_label(ui, "Tailstock out");
                                ui.add(egui::TextEdit::singleline(&mut t.tail_out).desired_width(70.0).hint_text("by hand")).on_hover_text("The code that takes the tailstock back: M22 on a Haas");
                                ui.end_row();
                                param_label(ui, "Steady on");
                                ui.add(egui::TextEdit::singleline(&mut t.steady_on).desired_width(70.0).hint_text("by hand")).on_hover_text("The code that closes the steady, for one the machine works itself. Left empty, the program stops (M0) with a note saying where to fit it");
                                ui.end_row();
                                param_label(ui, "Steady off");
                                ui.add(egui::TextEdit::singleline(&mut t.steady_off).desired_width(70.0).hint_text("by hand"));
                                ui.end_row();
                                param_label(ui, "Left on the back");
                                ui.add(egui::DragValue::new(&mut t.back_stock).range(0.0..=20.0).speed(0.05).max_decimals(2).suffix(" mm")).on_hover_text("When the part is handed to the sub-spindle, it is parted off this much too long, for the back face to be faced true there. Toolpaths after Sub-spindle take over are planned from the part turned end for end, its finished back face at Z0");
                                ui.end_row();
                                for (label, code, tip) in [
                                    ("Chuck open", &mut t.chuck_open, "The code that opens the main chuck for the bar feed: M11 on a Haas. Left empty, the program stops and asks for it to be done by hand"),
                                    ("Chuck close", &mut t.chuck_close, "The code that closes the main chuck: M10 on a Haas"),
                                    ("Catcher out", &mut t.catcher_out, "The code that swings the parts catcher out: M36 on a Haas"),
                                    ("Catcher in", &mut t.catcher_in, "The code that takes it back: M37 on a Haas"),
                                    ("Sub chuck open", &mut t.sub_open, "The code that opens the sub-spindle's chuck: M111 on a Haas"),
                                    ("Sub chuck close", &mut t.sub_close, "The code that closes it on the part: M110 on a Haas"),
                                    ("Sub-spindle on", &mut t.sub_on, "The code after which the program runs at the sub-spindle: G14 on a Haas"),
                                    ("Sub-spindle off", &mut t.sub_off, "The code that goes back to the main spindle: G15 on a Haas"),
                                ] {
                                    ui.label(label);
                                    ui.add(egui::TextEdit::singleline(code).desired_width(70.0).hint_text("by hand")).on_hover_text(tip);
                                    ui.end_row();
                                }
                                if t.swiss.on {
                                    // (a sliding headstock's sub-spindle takes hold of a part that is still turning)
                                    for (label, code, tip) in [
                                        ("Spindles in step", &mut t.sub_sync, "Sliding headstock: the code that sets the sub-spindle turning in step with the main spindle, for it to take hold of a part that is still turning: G199 on a Haas"),
                                        ("Spindles apart", &mut t.sub_unsync, "Sliding headstock: the code that lets each spindle turn on its own again: G198 on a Haas"),
                                        ("Part out", &mut t.sub_eject, "Sliding headstock: the code that puts the finished part out of the sub-spindle's collet. Left empty, the program stops for it to be taken out by hand"),
                                    ] {
                                        ui.label(label);
                                        ui.add(egui::TextEdit::singleline(code).desired_width(70.0).hint_text("by hand")).on_hover_text(tip);
                                        ui.end_row();
                                    }
                                    if t.swiss.regrip {
                                        // (what else holds the bar still while the collet is open to take a new hold of it)
                                        for (label, code, tip) in [
                                            ("Hold the bar", &mut t.regrip_hold, "Re-gripping the bar: what is written before the collet opens, to have something other than the guide bushing hold the bar still while the headstock goes back along it. Left empty, nothing is written and the bushing alone holds it"),
                                            ("Let the bar go", &mut t.regrip_free, "Re-gripping the bar: what is written once the collet has closed on the bar again, to let go of whatever held it"),
                                        ] {
                                            ui.label(label);
                                            ui.add(egui::TextEdit::singleline(code).desired_width(70.0).hint_text("bushing")).on_hover_text(tip);
                                            ui.end_row();
                                        }
                                    }
                                    if t.swiss.channels {
                                        for (label, code, hint, tip) in [
                                            ("Channel 1 begins", &mut t.ch1_head, "$1", "Two channels: the line that begins the main spindle's part of the program. $1 on a Citizen or other Mitsubishi control"),
                                            ("Channel 2 begins", &mut t.ch2_head, "$2", "Two channels: the line that begins the sub-spindle's part of the program"),
                                            ("Channel 1 waits", &mut t.ch1_wait, "by hand", "Two channels: the line the first channel waits for the second with. {n} is the number of the wait, the same in both channels: !2L{n} on a Mitsubishi control, an M code such as M{n} on a Fanuc. Left empty, the program stops there"),
                                            ("Channel 2 waits", &mut t.ch2_wait, "by hand", "Two channels: the line the second channel waits for the first with: !1L{n} on a Mitsubishi control"),
                                            ("Sub-spindle slide", &mut t.ch2_slide, "B", "Two channels: the letter the second channel has for the sub-spindle's own slide, which it comes up on to take hold of the part. Z on most controls, where each channel has its own Z"),
                                        ] {
                                            ui.label(label);
                                            ui.add(egui::TextEdit::singleline(code).desired_width(70.0).hint_text(hint)).on_hover_text(tip);
                                            ui.end_row();
                                        }
                                        ui.label("First wait");
                                        ui.add(egui::DragValue::new(&mut t.swiss.wait_from).range(0..=9999)).on_hover_text("Two channels: the number the first wait of the program is given. Each wait after it is one more: 1 for !2L1, or 500 where the waits are M500 and up");
                                        ui.end_row();
                                    }
                                }
                            });
                            ui.weak("Add Centre drill, Tailstock in and out, and Steady on and off from Support on the toolbar. They take effect from their place in the list.");
                        }); }
                    ui.add_space(6.0);
                    ui.label(RichText::new("WORK OFFSETS").small().strong().color(weak));
                    let wcs = state.job.wcs.clamp(54, 59);
                    let colour = offset_colour(wcs);
                    offset_band(ui, wcs, &format!("O{:04}, {} toolpath{}", state.job.program, count, if count == 1 { "" } else { "s" }), "A lathe job is held one way, so all its toolpaths are in one group. The offset shown is the one probing sets; the program itself does not call one.");
                    if t.ops.is_empty() {
                        ui.horizontal(|ui| {
                            ui.add_space(30.0);
                            ui.weak("No toolpaths yet. Add one with the toolpath buttons on the toolbar.");
                        });
                    }
                    let mut choose: Option<(usize, bool)> = None;
                    let mut picked: Option<(usize, RowDo)> = None;
                    let mut pointed: Option<usize> = None;
                    let mut rows: Vec<(usize, egui::Response)> = Vec::new();
                    let many = t.ops.len();
                    for k in 0..t.ops.len() {
                        let summary = state.summary.get(k).copied().flatten();
                        let op = &mut t.ops[k];
                        let chosen = k == state.sel;
                        let (dot, sub) = if op.kind.is_support() {
                            (weak, match op.kind {
                                TurnKind::TailIn => "from here on, the tailstock holds the front of the part".to_string(),
                                TurnKind::TailOut => "from here on, the front of the part is free".to_string(),
                                TurnKind::SteadyOn => format!("from here on, a steady at Z{}", cam::num(op.at_z).trim_end_matches('.')),
                                TurnKind::ToolSet => if op.tool == 0 { "every tool the job uses, on the tool setter".to_string() } else { format!("T{:02} on the tool setter", op.tool) },
                                _ => "from here on, no steady".to_string(),
                            })
                        } else {
                            let collides = state.scan.hits.iter().filter(|h| h.op.map_or(h.toolpath == op.name, |at| at == k)).count();
                            let (dot, says) = match summary {
                                Some(_) if collides > 0 => (egui::Color32::from_rgb(232, 72, 72), format!("{} COLLISION{}: see Collisions", collides, if collides == 1 { "" } else { "S" })),
                                Some((mm, lines)) if mm >= 1000.0 => (TREE_GOOD, format!("{:.2} m of cut, {} lines", mm / 1000.0, lines)),
                                Some((mm, lines)) => (TREE_GOOD, format!("{:.0} mm of cut, {} lines", mm, lines)),
                                None if !op.enabled => (weak, "left out of the program".to_string()),
                                None => (ui.visuals().warn_fg_color, "nothing to cut".to_string()),
                            };
                            (dot, format!("T{:02}{:02}  {}  -  {}", op.tool, op.tool, op.tool_name.to_lowercase(), says))
                        };
                        let glyph = match op.kind {
                            TurnKind::Face => Glyph::Face,
                            TurnKind::Rough | TurnKind::BoreRough => Glyph::Rough,
                            TurnKind::Drill | TurnKind::Centre | TurnKind::Tap | TurnKind::Ream | TurnKind::CrossDrill | TurnKind::EndDrill => Glyph::Drill,
                            TurnKind::Thread | TurnKind::ThreadIn | TurnKind::Knurl | TurnKind::FreeForm => Glyph::Surface,
                            TurnKind::Groove | TurnKind::GrooveIn | TurnKind::GrooveFace | TurnKind::PartOff | TurnKind::Keyway | TurnKind::SidePocket | TurnKind::FaceSlot => Glyph::Pocket,
                            TurnKind::Probe => Glyph::Probe,
                            TurnKind::ToolSet => Glyph::Setter,
                            k if k.is_support() => Glyph::Clamp,
                            _ => Glyph::Contour,
                        };
                        let tip = format!("{}\n\nClick to open this toolpath's settings in a window. Click it again to close them.\nDrag it up or down to run it earlier or later.", sub);
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 3.0;
                            ui.add_space(8.0);
                            ui.checkbox(&mut op.enabled, "").on_hover_text("Ticked: this toolpath is in the program. Unticked: it stays in the job but is left out");
                            // (the row is the button: a click opens the toolpath's window)
                            let w = (ui.available_width() - 2.0).max(60.0);
                            let r = tree_row(ui, w, 0.0, glyph, colour, &format!("{}  {}", k + 1, op.name), "", Some(&sub), chosen, Mark::Dot(dot));
                            // (a right click selects the row and brings up what can be done with it)
                            if r.secondary_clicked() {
                                pointed = Some(k);
                            }
                            row_menu(&r, k, many, op.enabled, &mut picked);
                            let r = if r.context_menu_opened() { r } else { r.on_hover_text(tip) };
                            if r.clicked() {
                                choose = Some((k, true));
                            }
                            rows.push((k, r));
                        });
                    }
                    // ---- a toolpath dragged up or down: put where it was let go ----
                    if let Some((from, to)) = drag_rows(ui, "turn_ops", &rows) {
                        // (what is said of each toolpath goes with it, until the program is posted again)
                        if state.summary.len() == t.ops.len() {
                            move_in_list(&mut state.summary, from, to);
                        }
                        state.sel = move_in_list(&mut t.ops, from, to);
                    }
                    if let Some((k, _)) = choose {
                        let id = egui::Id::new("turn_op_win");
                        let was = state.sel == k && ctx.data(|d| d.get_temp::<bool>(id).unwrap_or(false));
                        state.sel = k;
                        ctx.data_mut(|d| d.insert_temp(id, !was));
                    }
                    if let Some(k) = pointed {
                        state.sel = k;
                    }
                    if let Some((k, what)) = picked {
                        let (sel, open) = row_do(&mut t.ops, &mut state.summary, k, what, |op| &mut op.name, |op| &mut op.enabled);
                        state.sel = sel;
                        if open {
                            ctx.data_mut(|d| d.insert_temp(egui::Id::new("turn_op_win"), true));
                        }
                    }
                });
            for note in &state.notes {
                ui.colored_label(ui.visuals().warn_fg_color, note);
            }
            let sel = state.sel;
            let len = t.length();
            let sliding = t.swiss.on;
            // a toolpath just added opens its window, so its settings are there to fill in
            let op_win = egui::Id::new("turn_op_win");
            let seen = egui::Id::new("turn_op_seen");
            let was = ctx.data(|d| d.get_temp::<usize>(seen));
            ctx.data_mut(|d| d.insert_temp(seen, t.ops.len()));
            let mut op_open = ctx.data(|d| d.get_temp::<bool>(op_win).unwrap_or(false));
            if matches!(was, Some(w) if t.ops.len() == w + 1) {
                op_open = true;
            }
            let Some(op) = t.ops.get_mut(sel) else { return };
            let op_title = format!("Toolpath {} - {}", sel + 1, op.name);
            let mut still = op_open;
            let at = egui::pos2(beside_tree(ui, 1090.0), ui.max_rect().top());
            egui::Window::new(op_title).id(op_win).open(&mut still).default_pos(at).default_size(popup_size(&ctx)).min_size([520.0, 300.0]).resizable(true).show(&ctx.clone(), |ui| {
            if !op_open {
                return;
            }
            {
                let quick = [("Station", format!("T{}", op.tool)), ("Tool", op.tool_name.clone()), ("Speed", format!("{:.0} m/min", op.speed)), ("Feed", format!("{} mm/rev", op.feed)), ("Depth of cut", format!("{} mm", op.cut_depth))];
                param_frame(ui, true, None, &quick, if op.kind.is_support() || op.kind == TurnKind::Probe { &["Parameters"] } else { &["Tool", "Speeds and feeds", "Cut"] }, None);
            }
            ui.horizontal_wrapped(|ui| {
                ui.weak("The tool, how deep and how far it cuts, and its feeds and speeds. The program updates as you change things.");
            });
            ui.add_space(4.0);
            let frame_high = ui.available_height();
            egui::ScrollArea::both().auto_shrink(false).max_height(frame_high).show(ui, |ui| {
            let mm = |ui: &mut egui::Ui, v: &mut f64, lo: f64, hi: f64, tip: &str| {
                ui.add(egui::DragValue::new(v).range(lo..=hi).speed(0.02).max_decimals(3).suffix(" mm")).on_hover_text(tip);
            };
            let page = param_page(ui);
            egui::Grid::new("turn_op").num_columns(2).spacing([16.0, 11.0]).show(ui, |ui| {
                param_label(ui, "Name");
                ui.add(egui::TextEdit::singleline(&mut op.name).desired_width(150.0));
                ui.end_row();
                if op.kind.is_support() {
                    // nothing is cut: only where a steady goes needs saying
                    if op.kind == TurnKind::ToolSet {
                        param_label(ui, "Station");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.tool).range(0..=24).prefix("T")).on_hover_text("The station to measure. 0 measures every station the job's toolpaths use, in the order they are first used");
                            if op.tool == 0 {
                                ui.weak("all the job's tools");
                            }
                        });
                        ui.end_row();
                        if op.tool != 0 {
                            param_label(ui, "Point faces");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut op.tip).range(0..=8)).on_hover_text("Which way the point of the tool faces, as the control's tip direction, 1 to 8: 3 for an ordinary outside turning tool, 2 for a boring bar, 8 for a grooving or threading tool, 7 for a drill. 0 takes it from the toolpath that uses the station");
                                if op.tip == 0 {
                                    ui.weak("from its toolpath");
                                }
                            });
                            ui.end_row();
                        }
                        param_label(ui, "Broken beyond");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.probe_tol).range(0.0..=50.0).speed(0.01).max_decimals(3).suffix(" mm")).on_hover_text("Check the tools in place of setting them: a tool found this far or more from where its offset says it is, is taken as broken and the machine stopped. 0 sets the offsets from what is measured");
                            ui.weak(if op.probe_tol <= 0.0 { "sets the offsets" } else { "checks only" });
                        });
                        ui.end_row();
                    }
                    if op.kind == TurnKind::SteadyOn {
                        param_label(ui, "At Z");
                        ui.add(egui::DragValue::new(&mut op.at_z).range(-len..=0.0).speed(0.5).max_decimals(2).suffix(" mm")).on_hover_text("Where the steady's rollers bear on the part; 0 is the front face. Put it on a diameter that has already been turned");
                        ui.end_row();
                        param_label(ui, "Width");
                        mm(ui, &mut op.width, 1.0, 500.0, "How much of the part's length the steady takes up. Tools stay 2 mm in front of it");
                        ui.end_row();
                    }
                    if op.kind == TurnKind::SubPickup {
                        param_label(ui, "Grip at B");
                        ui.add(egui::DragValue::new(&mut op.at_z).range(-5000.0..=5000.0).speed(0.5).max_decimals(2).suffix(" mm")).on_hover_text("Where on its own B axis the sub-spindle's chuck has hold of the part. It comes to 10 mm short of this at rapid with its chuck open, the rest of the way at a feed, and clamps. Put Part off after this, then Sub-spindle take over");
                        ui.end_row();
                    }
                    if op.kind == TurnKind::BarFeed && sliding {
                        // (a sliding headstock has no stop of its own)
                        param_label(ui, "Stop");
                        ui.label("The cut-off blade").on_hover_text("On a sliding headstock the Part off blade is the bar's stop. It is put across the end of the bar, the collet opens, the headstock goes back along the bar to where the next part begins, and the collet closes. The end of the bar is left in front of the finished face by what the job has On the face");
                        ui.end_row();
                    } else if op.kind == TurnKind::BarFeed {
                        param_label(ui, "Station");
                        ui.add(egui::DragValue::new(&mut op.tool).range(1..=24).prefix("T")).on_hover_text("The turret station the bar stop is in");
                        ui.end_row();
                        param_label(ui, "Stop at Z");
                        ui.add(egui::DragValue::new(&mut op.at_z).range(0.0..=500.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("How far in front of the finished face the stop waits for the bar: what is left on the face to clean up. The chuck opens, the bar comes up to the stop, and the chuck closes");
                        ui.end_row();
                    }
                    return;
                }
                if op.kind == TurnKind::Probe {
                    use bicam::cam::turn::TurnProbe;
                    param_label(ui, "Probe");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.tool).range(1..=24).prefix("T")).on_hover_text("The turret station the probe is in");
                        ui.add(egui::DragValue::new(&mut op.width).range(0.5..=50.0).speed(0.05).max_decimals(3).prefix("ball ").suffix(" mm")).on_hover_text("Diameter of the stylus ball");
                    });
                    ui.end_row();
                    param_label(ui, "Measure");
                    egui::ComboBox::from_id_salt("turn_probe_kind").width(150.0).selected_text(op.probe.name()).show_ui(ui, |ui| {
                        for k in TurnProbe::ALL {
                            ui.selectable_value(&mut op.probe, k, k.name()).on_hover_text(match k {
                                TurnProbe::Face => "Touch a face square to the spindle, coming at it from the front: for Z",
                                TurnProbe::Outside => "Touch a diameter from outside",
                                TurnProbe::Bore => "Touch a bore from inside",
                            });
                        }
                    });
                    ui.end_row();
                    param_label(ui, if op.probe == TurnProbe::Face { "Face at Z" } else { "At Z" });
                    ui.add(egui::DragValue::new(&mut op.at_z).range(-5000.0..=500.0).speed(0.1).max_decimals(3).suffix(" mm")).on_hover_text(if op.probe == TurnProbe::Face { "Where the face is expected to be: 0 for the finished front face" } else { "How far along the part the diameter is measured (negative towards the chuck)" });
                    ui.end_row();
                    param_label(ui, if op.probe == TurnProbe::Face { "Touch at" } else { "Diameter" });
                    ui.add(egui::DragValue::new(&mut op.probe_dia).range(0.0..=5000.0).speed(0.1).max_decimals(3).suffix(" mm dia")).on_hover_text(if op.probe == TurnProbe::Face { "The diameter at which the stylus touches the face" } else { "The diameter it is expected to be" });
                    ui.end_row();
                    param_label(ui, "Starts off by");
                    mm(ui, &mut op.probe_off, 1.0, 200.0, "How far from the surface the probe stands before it measures");
                    ui.end_row();
                    param_label(ui, "Feed");
                    ui.add(egui::DragValue::new(&mut op.feed_min).range(1.0..=50000.0).speed(10.0).max_decimals(0).prefix("move ").suffix(" mm/min")).on_hover_text("The feed the probe is positioned at, watching for a knock");
                    ui.end_row();
                    if op.probe == TurnProbe::Face {
                        param_label(ui, "Result");
                        ui.checkbox(&mut op.probe_set, "Set the work offset's Z").on_hover_text("Update the work offset from where the face is found, so the toolpaths after this one are placed from the real part");
                        ui.end_row();
                    }
                    param_label(ui, if op.probe == TurnProbe::Face { "Position within" } else { "Size within" });
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.probe_tol).range(0.0..=100.0).speed(0.005).max_decimals(3).prefix("± ").suffix(" mm")).on_hover_text("Hold what is measured to this much either side of what it should be. Outside it, the probing macro stops the machine with its out-of-tolerance alarm. 0 for no check");
                        if op.probe_tol <= 0.0 {
                            ui.weak("not checked");
                        }
                    });
                    ui.end_row();
                    param_label(ui, "Correct tool");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.probe_tool).range(0..=24).prefix("T")).on_hover_text("The station of the tool that cut what is measured. Its offset is corrected from the error found: X for a diameter, Z for a face. 0 corrects none");
                        if op.probe_tool == 0 {
                            ui.weak("none");
                        }
                    });
                    ui.end_row();
                    param_label(ui, "Print");
                    ui.checkbox(&mut op.probe_print, "Send the result out").on_hover_text("Have the probing macro print what it measured, to wherever the machine is set up to print");
                    ui.end_row();
                    ui.label("");
                    ui.weak("Renishaw macro calls (G65 P9810, P9811).\nThe spindle is stopped.");
                    ui.end_row();
                    return;
                }
                if page == 0 {
                param_label(ui, "Station");
                ui.add(egui::DragValue::new(&mut op.tool).range(1..=24).prefix("T")).on_hover_text("Turret station; the offset of the same number is called with it");
                ui.end_row();
                param_label(ui, "Description");
                ui.add(egui::TextEdit::singleline(&mut op.tool_name).desired_width(150.0)).on_hover_text("Written at the top of the program. The viewer reads it to tell a drill or a grooving blade, and its size, from a turning tool");
                ui.end_row();
                param_label(ui, "Tool life");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut op.tool_life).range(0.0..=100000.0).speed(1.0).max_decimals(0).suffix(" min")).on_hover_text("Minutes of cutting this insert or tool is good for. The setup sheet counts it for this station. 0 uses the job's own Tool life. The first toolpath that gives one for this station counts");
                    if op.tool_life <= 0.0 {
                        ui.weak("the job's");
                    }
                });
                ui.end_row();
                if !op.kind.is_live() {
                    let axial = op.kind.is_axial();
                    let bar = matches!(op.kind, TurnKind::BoreRough | TurnKind::BoreFinish | TurnKind::ThreadIn | TurnKind::GrooveIn);
                    param_label(ui, "Stands out");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.holder_reach).range(0.0..=1000.0).speed(0.5).max_decimals(1).suffix(" mm")).on_hover_text(if axial { "How far the tool's point stands out of its holder, along the part. With the lathe checked under Machine, a tool that goes further into the bar than this is reported. 0 when not known" } else { "How far the tool's point stands out of the turret's block, across the part. With the lathe checked under Machine, the block is then kept clear of the jaws, the chuck and the bar. 0 when not known" });
                        if op.holder_reach <= 0.0 {
                            ui.weak("not checked");
                        }
                    });
                    ui.end_row();
                    if bar || !axial {
                        param_label(ui, if bar { "Bar diameter" } else { "Shank width" });
                        ui.add(egui::DragValue::new(&mut op.holder_w).range(0.0..=500.0).speed(0.5).max_decimals(1).suffix(" mm")).on_hover_text(if bar { "Diameter of the boring bar. With the lathe checked under Machine, a bar too big for the hole it works in is reported. 0 when not known" } else { "Width of the tool's shank along the part. The turret's block is taken as centred on it. 0 when not known" });
                        ui.end_row();
                    }
                    if !axial {
                        param_label(ui, "Holder leads by");
                        ui.add(egui::DragValue::new(&mut op.holder_lead).range(0.0..=200.0).speed(0.1).max_decimals(1).suffix(" mm")).on_hover_text("How far the holder comes towards the chuck past the point of the insert. Most turning tools: 0, the point leads. It is added to how near the tool is taken to come to the jaws");
                        ui.end_row();
                    }
                }
                param_label(ui, "From library");
                egui::ComboBox::from_id_salt("turn_library").width(150.0).selected_text("Choose...").show_ui(ui, |ui| {
                    use bicam::stock::ToolKind;
                    let mut names: Vec<&String> = library.keys().collect();
                    names.sort();
                    // the tools that suit this toolpath: lathe tools for turning, drills and mills for the rest
                    let suits = |k: ToolKind| {
                        if op.kind.is_live() {
                            !ToolKind::LATHE.contains(&k) || matches!(k, ToolKind::LiveAxial | ToolKind::LiveRadial)
                        } else if matches!(op.kind, TurnKind::Drill | TurnKind::Centre | TurnKind::Tap | TurnKind::Ream) {
                            matches!(k.like(), ToolKind::Drill | ToolKind::Tap | ToolKind::Reamer)
                        } else {
                            ToolKind::LATHE.contains(&k) || k.like() == ToolKind::BoringBar
                        }
                    };
                    let mut any = false;
                    for name in names {
                        let shape = library[name];
                        if !suits(shape.kind) {
                            continue;
                        }
                        any = true;
                        if ui.selectable_label(false, name).clicked() {
                            // written the way programs carry it, and with what the toolpath needs to know of it
                            op.tool_name = name.to_uppercase().replace('°', " DEG");
                            if matches!(shape.kind, ToolKind::Groove | ToolKind::FaceGroove) || shape.kind.like() != ToolKind::Flat || op.kind.is_live() {
                                op.width = shape.diameter;
                            }
                            if shape.kind == ToolKind::TurnTool && shape.corner > 0.0 {
                                op.nose = shape.corner;
                            }
                        }
                    }
                    if !any {
                        ui.weak("No tools of this kind in the library:\nadd some under Machine > Tool library (Examples)");
                    }
                })
                .response
                .on_hover_text("Take the tool from the tool library: its name becomes the description, and its size, blade width or nose radius is filled in");
                ui.end_row();
                if matches!(op.kind, TurnKind::Groove | TurnKind::PartOff | TurnKind::GrooveIn | TurnKind::GrooveFace) {
                    param_label(ui, "Blade width");
                    mm(ui, &mut op.width, 0.2, 20.0, "Width of the blade. Its left-hand edge is the tool's Z");
                    ui.end_row();
                }
                if matches!(op.kind, TurnKind::Drill | TurnKind::Tap | TurnKind::Ream) {
                    param_label(ui, if op.kind == TurnKind::Drill { "Drill diameter" } else { "Tool diameter" });
                    mm(ui, &mut op.width, 0.2, 200.0, "For the description at the top of the program: give the same size there");
                    ui.end_row();
                }
                if op.kind.is_live() {
                    param_label(ui, "Tool diameter");
                    mm(ui, &mut op.width, 0.2, 100.0, "Diameter of the driven drill or end mill. Give the same size in the description, which is what the viewer reads");
                    ui.end_row();
                }
                }
                if page == 1 {
                if op.kind.is_live() {
                    param_label(ui, "Tool speed");
                    ui.add(egui::DragValue::new(&mut op.rpm).range(10.0..=20000.0).speed(10.0).max_decimals(0).suffix(" rpm")).on_hover_text("Speed of the driven tool (M133). The main spindle is stopped and held as the C axis");
                    ui.end_row();
                    param_label(ui, "Feed");
                    ui.add(egui::DragValue::new(&mut op.feed_min).range(1.0..=5000.0).speed(1.0).max_decimals(0).suffix(" mm/min")).on_hover_text("Feed by the minute (G98), since the spindle is not turning. Plunges are at half this");
                    ui.end_row();
                } else if matches!(op.kind, TurnKind::Drill | TurnKind::Centre | TurnKind::Thread | TurnKind::ThreadIn | TurnKind::Tap | TurnKind::Ream | TurnKind::Knurl) {
                    param_label(ui, "Spindle");
                    ui.add(egui::DragValue::new(&mut op.rpm).range(10.0..=20000.0).speed(10.0).max_decimals(0).suffix(" rpm"));
                } else {
                    param_label(ui, "Surface speed");
                    ui.add(egui::DragValue::new(&mut op.speed).range(1.0..=2000.0).speed(1.0).max_decimals(0).suffix(" m/min")).on_hover_text("Constant surface speed (G96): the spindle changes speed with the diameter being cut");
                }
                ui.end_row();
                if !matches!(op.kind, TurnKind::Thread | TurnKind::ThreadIn | TurnKind::Tap) && !op.kind.is_live() {
                    param_label(ui, "Feed");
                    ui.add(egui::DragValue::new(&mut op.feed).range(0.005..=5.0).speed(0.005).max_decimals(3).suffix(" mm/rev"));
                    ui.end_row();
                }
                }
                if page == 2 {
                match op.kind {
                    TurnKind::Face => {
                        param_label(ui, "Each slice");
                        mm(ui, &mut op.cut_depth, 0.05, 20.0, "How much comes off the face each pass");
                        ui.end_row();
                    }
                    TurnKind::Rough => {
                        param_label(ui, "Depth of cut");
                        mm(ui, &mut op.cut_depth, 0.05, 20.0, "How much comes off the radius each pass");
                        ui.end_row();
                        param_label(ui, "Leave on diameters");
                        mm(ui, &mut op.leave_x, 0.0, 5.0, "Left on the radius for the finish cut");
                        ui.end_row();
                        param_label(ui, "Leave on faces");
                        mm(ui, &mut op.leave_z, 0.0, 5.0, "Left on shoulders for the finish cut");
                        ui.end_row();
                        param_label(ui, "Last pass");
                        ui.checkbox(&mut op.tidy, "Along the shape of the part").on_hover_text("Each pass along the bar stops at the first shoulder or slope in its way, so the passes leave a step standing at each one, up to a depth of cut high. Ticked, a last pass follows the shape of the part and takes those steps down, so the finishing cut is the same all the way. Unticked, the steps are left for the finishing tool");
                        ui.end_row();
                    }
                    TurnKind::BoreRough | TurnKind::BoreFinish => {
                        param_label(ui, "Hole already there");
                        mm(ui, &mut op.hole, 0.0, 2000.0, "Diameter of the drilled or cored hole the bar goes into. Boring starts from it, and nothing smaller than it is bored");
                        ui.end_row();
                        if op.kind == TurnKind::BoreRough {
                            param_label(ui, "Depth of cut");
                            mm(ui, &mut op.cut_depth, 0.05, 20.0, "How much comes off the radius each pass");
                            ui.end_row();
                            param_label(ui, "Leave on diameters");
                            mm(ui, &mut op.leave_x, 0.0, 5.0, "Left on the radius for the finish cut");
                            ui.end_row();
                            param_label(ui, "Leave on faces");
                            mm(ui, &mut op.leave_z, 0.0, 5.0, "Left on shoulders for the finish cut");
                            ui.end_row();
                        }
                    }
                    TurnKind::Thread | TurnKind::ThreadIn => {
                        param_label(ui, "Pitch");
                        mm(ui, &mut op.pitch, 0.05, 20.0, "Distance from one thread to the next. A 60 degree thread is cut 0.613 of this deep");
                        ui.end_row();
                        param_label(ui, "From Z");
                        ui.add(egui::DragValue::new(&mut op.thread_from).range(-len..=0.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("Where the thread starts; 0 is the front face. The tool starts two pitches in front of this to get in step");
                        ui.end_row();
                        param_label(ui, "To Z");
                        ui.add(egui::DragValue::new(&mut op.thread_to).range(-len..=0.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("Where the thread ends, negative towards the chuck. Leave a relief groove for the tool to run out into");
                        ui.end_row();
                        param_label(ui, "Starts");
                        ui.add(egui::DragValue::new(&mut op.starts).range(1..=12)).on_hover_text("Starts: how many separate threads wind round together. The thread then advances this many pitches a turn, and is cut once for each start, a pitch apart. 1 for an ordinary thread");
                        ui.end_row();
                        param_label(ui, "Taper");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.taper).range(0.0..=30.0).speed(0.01).max_decimals(3).suffix("° a side")).on_hover_text("A tapered thread: how far it leans, each side. A pipe thread (NPT, BSPT) is 1.79. Outside it is smaller at the front, inside bigger. Posted as the R word of G92. 0 for a parallel thread");
                            if op.taper <= 0.0 {
                                ui.weak("parallel");
                            }
                        });
                        ui.end_row();
                        param_label(ui, "Passes");
                        ui.add(egui::DragValue::new(&mut op.passes).range(1..=40)).on_hover_text("Each pass takes about the same amount of metal, so they get shallower as the thread gets deeper");
                        ui.end_row();
                    }
                    TurnKind::Centre | TurnKind::TailIn | TurnKind::TailOut | TurnKind::SteadyOn | TurnKind::SteadyOff => {
                        param_label(ui, "Depth");
                        mm(ui, &mut op.depth, 0.1, 50.0, "How deep the centre hole is, from the finished front face");
                        ui.end_row();
                        param_label(ui, "Hole diameter");
                        mm(ui, &mut op.width, 0.5, 50.0, "Diameter of the centre hole at the face. Tools keep outside it while the tailstock is in");
                        ui.end_row();
                    }
                    TurnKind::Drill => {
                        param_label(ui, "Depth");
                        mm(ui, &mut op.depth, 0.1, 2000.0, "How deep, from the finished front face");
                        ui.end_row();
                        param_label(ui, "Peck");
                        mm(ui, &mut op.peck, 0.0, 500.0, "How far each peck goes before the drill comes out to clear; 0 drills in one push");
                        ui.end_row();
                    }
                    TurnKind::Finish | TurnKind::Groove | TurnKind::PartOff => {}
                    TurnKind::GrooveIn => {
                        param_label(ui, "From Z");
                        ui.add(egui::DragValue::new(&mut op.at_z).range(-len..=0.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("One side of the groove; 0 is the front face");
                        ui.end_row();
                        param_label(ui, "To Z");
                        ui.add(egui::DragValue::new(&mut op.to_z).range(-len..=0.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("The other side. These are the groove's walls: it is as wide as they are apart, and no narrower than the blade");
                        ui.end_row();
                        param_label(ui, "Depth");
                        mm(ui, &mut op.depth, 0.05, 100.0, "How far the groove goes outwards from the wall of the bore");
                        ui.end_row();
                    }
                    TurnKind::GrooveFace => {
                        param_label(ui, "Inner diameter");
                        mm(ui, &mut op.circle, 0.0, 2000.0, "The diameter of the groove's inner wall");
                        ui.end_row();
                        param_label(ui, "Width");
                        mm(ui, &mut op.span, 0.2, 500.0, "How wide the groove is, measured out from its inner wall: no narrower than the blade");
                        ui.end_row();
                        param_label(ui, "Depth");
                        mm(ui, &mut op.depth, 0.05, 100.0, "How deep it goes into the face");
                        ui.end_row();
                    }
                    TurnKind::Tap => {
                        param_label(ui, "Pitch");
                        mm(ui, &mut op.pitch, 0.05, 20.0, "The thread's pitch: the tap goes in this far for every turn of the spindle (G84), and the control reverses it out");
                        ui.end_row();
                        param_label(ui, "Depth");
                        mm(ui, &mut op.depth, 0.1, 500.0, "How deep the thread goes from the front face. Drill the hole to tapping size, and deeper than this, first");
                        ui.end_row();
                    }
                    TurnKind::Ream => {
                        param_label(ui, "Depth");
                        mm(ui, &mut op.depth, 0.1, 500.0, "How deep the reamer goes from the front face. It feeds in and feeds out again");
                        ui.end_row();
                    }
                    TurnKind::Knurl => {
                        param_label(ui, "From Z");
                        ui.add(egui::DragValue::new(&mut op.at_z).range(-len..=0.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("Where the knurl begins: the tool is pressed in here");
                        ui.end_row();
                        param_label(ui, "To Z");
                        ui.add(egui::DragValue::new(&mut op.to_z).range(-len..=0.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("Where it ends");
                        ui.end_row();
                        param_label(ui, "Press in");
                        mm(ui, &mut op.depth, 0.02, 3.0, "How far the wheels are pressed into the diameter: about a third of the knurl's pitch. Run slowly, with plenty of oil");
                        ui.end_row();
                    }
                    // (entries that cut nothing are dealt with above)
                    TurnKind::SubPickup | TurnKind::SubReturn | TurnKind::MainSpindle | TurnKind::BarFeed | TurnKind::CatcherOut | TurnKind::CatcherIn | TurnKind::Probe | TurnKind::ToolSet => {}
                    TurnKind::CrossDrill | TurnKind::EndDrill | TurnKind::Flats | TurnKind::Keyway | TurnKind::SideFlat | TurnKind::SidePocket | TurnKind::FreeForm | TurnKind::FaceSlot => {
                        let round = |ui: &mut egui::Ui, op: &mut bicam::cam::turn::TurnOp, what: &str| {
                            param_label(ui, "How many");
                            ui.add(egui::DragValue::new(&mut op.count).range(1..=72)).on_hover_text(format!("How many {}, spaced evenly round the part", what));
                            ui.end_row();
                            param_label(ui, "First at");
                            ui.add(egui::DragValue::new(&mut op.angle).range(-360.0..=360.0).speed(1.0).max_decimals(2).prefix("C ").suffix("°")).on_hover_text("The spindle angle of the first one");
                            ui.end_row();
                        };
                        match op.kind {
                            TurnKind::FreeForm => {
                                param_label(ui, "Pattern");
                                egui::ComboBox::from_id_salt("turn_freeform").width(150.0).selected_text(if op.along { "Lines along the part" } else { "Rings round the part" }).show_ui(ui, |ui| {
                                    ui.selectable_value(&mut op.along, false, "Rings round the part").on_hover_text("The spindle turns under the tool at one place along the part, then the tool steps along. Good for cams and lobes");
                                    ui.selectable_value(&mut op.along, true, "Lines along the part").on_hover_text("The tool runs along the part at one spindle angle, then the spindle turns a step. Good for flutes and long flats");
                                });
                                ui.end_row();
                                param_label(ui, "Clearing");
                                egui::ComboBox::from_id_salt("turn_freeform_clearing").width(150.0).selected_text(if op.trochoidal { "Trochoidal" } else { "Passes" }).show_ui(ui, |ui| {
                                    ui.selectable_value(&mut op.trochoidal, false, "Passes");
                                    ui.selectable_value(&mut op.trochoidal, true, "Trochoidal").on_hover_text("Follow the shape in circles that step along each pass instead of straight along it, so the ball only ever takes a thin crescent, even on the first pass of a layer, which is otherwise a slot. The passes are then a circle's width apart and Each circle sets the finish. Lets Each layer be much deeper; it takes several times the travel and a much longer program, all of it short straight moves");
                                });
                                ui.end_row();
                                if op.trochoidal {
                                    param_label(ui, "Each circle");
                                    let mut pct = op.loop_step * 100.0;
                                    if ui.add(egui::DragValue::new(&mut pct).range(2.0..=90.0).speed(0.5).max_decimals(0).suffix(" %")).on_hover_text("How far each circle moves on from the last, as a share of the tool's diameter. It is the most the ball takes sideways, and it sets the finish the way Stepover does for passes: smaller is smoother and slower").changed() {
                                        op.loop_step = pct / 100.0;
                                    }
                                    ui.end_row();
                                } else {
                                    param_label(ui, "Stepover");
                                    let mut pct = op.stepover * 100.0;
                                    if ui.add(egui::DragValue::new(&mut pct).range(2.0..=100.0).speed(0.5).max_decimals(0).suffix(" %")).on_hover_text("How far apart the passes are, as a share of the tool's diameter. Smaller is smoother and slower").changed() {
                                        op.stepover = pct / 100.0;
                                    }
                                    ui.end_row();
                                }
                                param_label(ui, "Each layer");
                                ui.horizontal(|ui| {
                                    mm(ui, &mut op.cut_depth, 0.0, 100.0, "The shape is reached in layers this deep below the turned surface, the last one the shape itself. 0 goes to the shape in one pass");
                                    if op.cut_depth <= 0.05 {
                                        ui.weak("one pass");
                                    }
                                });
                                ui.end_row();
                                param_label(ui, "Leave on surface");
                                mm(ui, &mut op.leave_x, 0.0, 20.0, "Material left on the model for a finer pass later");
                                ui.end_row();
                            }
                            TurnKind::SideFlat | TurnKind::SidePocket => {
                                param_label(ui, "From Z");
                                ui.add(egui::DragValue::new(&mut op.at_z).range(-len..=0.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("Where it starts along the part; 0 is the front face. A flat that starts at 0 runs off the end of the part");
                                ui.end_row();
                                param_label(ui, "To Z");
                                ui.add(egui::DragValue::new(&mut op.to_z).range(-len..=0.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("Where it ends. These are its edges, not the middle of the cutter: the ends come out square");
                                ui.end_row();
                                if op.kind == TurnKind::SideFlat {
                                    param_label(ui, "Across flats");
                                    mm(ui, &mut op.across, 0.2, 2000.0, "Distance between opposite flats. For a single flat, twice its distance from the centre");
                                    ui.end_row();
                                    param_label(ui, "Each pass");
                                    mm(ui, &mut op.cut_depth, 0.05, 100.0, "How much deeper each level goes towards the centre");
                                    ui.end_row();
                                    param_label(ui, "Clearing");
                                    egui::ComboBox::from_id_salt("turn_sideflat_clearing").width(118.0).selected_text(if op.trochoidal { "Trochoidal" } else { "Straight passes" }).show_ui(ui, |ui| {
                                        ui.selectable_value(&mut op.trochoidal, false, "Straight passes");
                                        ui.selectable_value(&mut op.trochoidal, true, "Trochoidal").on_hover_text("Cut each flat in lanes of circles that cross the part, coming in from the open at one side, instead of straight passes that begin with a full-width cut. Each circle takes a thin crescent, so Each pass can be the whole depth. Both ends are then squared up with a straight pass. It takes several times the travel");
                                    });
                                    ui.end_row();
                                    if op.trochoidal {
                                        param_label(ui, "Each circle");
                                        let mut pct = op.loop_step * 100.0;
                                        if ui.add(egui::DragValue::new(&mut pct).range(2.0..=90.0).speed(0.5).max_decimals(0).suffix(" %")).on_hover_text("How far each circle moves on from the last, as a share of the cutter's diameter: the most the cutter ever takes sideways. 10 to 20 % is usual").changed() {
                                            op.loop_step = pct / 100.0;
                                        }
                                        ui.end_row();
                                    }
                                    round(ui, op, "flats: 1, or 2 opposite for a spanner");
                                } else {
                                    param_label(ui, "Width");
                                    mm(ui, &mut op.span, 0.2, 2000.0, "How wide the pocket is across the part (along Y). Its corners have the cutter's radius");
                                    ui.end_row();
                                    param_label(ui, "Clearing");
                                    egui::ComboBox::from_id_salt("turn_pocket_clearing").width(118.0).selected_text(if op.trochoidal { "Trochoidal" } else { "To and fro" }).show_ui(ui, |ui| {
                                        ui.selectable_value(&mut op.trochoidal, false, "To and fro");
                                        ui.selectable_value(&mut op.trochoidal, true, "Trochoidal").on_hover_text("Clear the pocket in lanes of circles that step along it, so the cutter only ever takes a thin crescent and is out of the cut for half of each circle. It spirals down instead of plunging, and still ends with a pass round the walls. Kind to a small driven tool, and lets Each pass be the whole depth; it takes several times the travel");
                                    });
                                    ui.end_row();
                                    if op.trochoidal {
                                    param_label(ui, "Each circle");
                                    let mut pct = op.loop_step * 100.0;
                                    if ui.add(egui::DragValue::new(&mut pct).range(2.0..=90.0).speed(0.5).max_decimals(0).suffix(" %")).on_hover_text("How far each circle moves on from the last, as a share of the cutter's diameter: the most the cutter ever takes sideways. 10 to 20 % is usual").changed() {
                                        op.loop_step = pct / 100.0;
                                    }
                                    ui.end_row();
                                    }
                                    param_label(ui, "Depth");
                                    mm(ui, &mut op.depth, 0.05, 500.0, "How deep the floor is below the top of the diameter. The floor is flat, so the pocket is shallower towards its sides");
                                    ui.end_row();
                                    param_label(ui, "Each pass");
                                    mm(ui, &mut op.cut_depth, 0.05, 100.0, "How much deeper each level goes");
                                    ui.end_row();
                                    round(ui, op, "pockets");
                                }
                            }
                            TurnKind::CrossDrill => {
                                param_label(ui, "At Z");
                                ui.add(egui::DragValue::new(&mut op.at_z).range(-len..=0.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("Where along the part the holes are; 0 is the front face");
                                ui.end_row();
                                param_label(ui, "Off centre (Y)");
                                ui.horizontal(|ui| {
                                    ui.add(egui::DragValue::new(&mut op.y_off).range(-1000.0..=1000.0).speed(0.05).max_decimals(3).suffix(" mm")).on_hover_text("How far to one side of the centre line the hole is. Anything but 0 needs a Y axis. The depth is then measured from the surface where the hole starts");
                                    if op.y_off == 0.0 {
                                        ui.weak("on centre");
                                    }
                                });
                                ui.end_row();
                                param_label(ui, "Depth");
                                mm(ui, &mut op.depth, 0.1, 2000.0, "How deep, from the surface of the part there. More than the radius goes through the centre");
                                ui.end_row();
                                param_label(ui, "Peck");
                                mm(ui, &mut op.peck, 0.0, 500.0, "How far each peck goes; 0 drills in one push");
                                ui.end_row();
                                param_label(ui, "Thread");
                                ui.horizontal(|ui| {
                                    ui.checkbox(&mut op.tap, "Tap").on_hover_text("Tap the holes instead of drilling them: the driven tool turns in step with the feed and reverses out (G84 in the end, G88 across). Drill them to tapping size first, with another toolpath");
                                    if op.tap {
                                        ui.add(egui::DragValue::new(&mut op.pitch).range(0.05..=10.0).speed(0.01).max_decimals(3).suffix(" mm pitch")).on_hover_text("The thread's pitch. The feed is this for every turn of the tool, whatever Feed says");
                                    }
                                });
                                ui.end_row();
                                round(ui, op, "holes");
                            }
                            TurnKind::EndDrill => {
                                param_label(ui, "On a circle of");
                                mm(ui, &mut op.circle, 0.0, 2000.0, "Diameter of the circle the holes are on, centred on the spindle");
                                ui.end_row();
                                param_label(ui, "Depth");
                                mm(ui, &mut op.depth, 0.1, 2000.0, "How deep, from the finished front face");
                                ui.end_row();
                                param_label(ui, "Peck");
                                mm(ui, &mut op.peck, 0.0, 500.0, "How far each peck goes; 0 drills in one push");
                                ui.end_row();
                                param_label(ui, "Thread");
                                ui.horizontal(|ui| {
                                    ui.checkbox(&mut op.tap, "Tap").on_hover_text("Tap the holes instead of drilling them: the driven tool turns in step with the feed and reverses out (G84 in the end, G88 across). Drill them to tapping size first, with another toolpath");
                                    if op.tap {
                                        ui.add(egui::DragValue::new(&mut op.pitch).range(0.05..=10.0).speed(0.01).max_decimals(3).suffix(" mm pitch")).on_hover_text("The thread's pitch. The feed is this for every turn of the tool, whatever Feed says");
                                    }
                                });
                                ui.end_row();
                                round(ui, op, "holes");
                            }
                            TurnKind::Flats => {
                                param_label(ui, "Across flats");
                                mm(ui, &mut op.across, 0.2, 2000.0, "Distance between opposite flats. For a single flat, twice its distance from the centre");
                                ui.end_row();
                                param_label(ui, "Length");
                                mm(ui, &mut op.depth, 0.1, len, "How far back from the front face the flats run");
                                ui.end_row();
                                param_label(ui, "Each pass");
                                mm(ui, &mut op.cut_depth, 0.1, 100.0, "How much of that length is taken each time round");
                                ui.end_row();
                                param_label(ui, "Clearing");
                                egui::ComboBox::from_id_salt("turn_flats_clearing").width(118.0).selected_text(if op.trochoidal { "Trochoidal" } else { "Straight passes" }).show_ui(ui, |ui| {
                                    ui.selectable_value(&mut op.trochoidal, false, "Straight passes");
                                    ui.selectable_value(&mut op.trochoidal, true, "Trochoidal").on_hover_text("Cut each flat in circles that step along just outside it, each taking a thin crescent, then run straight along the flat to finish it. Much lighter on a small driven tool than one pass taking everything, so Each pass can be the whole depth. It takes several times the travel");
                                });
                                ui.end_row();
                                if op.trochoidal {
                                    param_label(ui, "Each circle");
                                    let mut pct = op.loop_step * 100.0;
                                    if ui.add(egui::DragValue::new(&mut pct).range(2.0..=90.0).speed(0.5).max_decimals(0).suffix(" %")).on_hover_text("How far each circle moves on from the last, as a share of the cutter's diameter: the most the cutter ever takes sideways. 10 to 20 % is usual").changed() {
                                        op.loop_step = pct / 100.0;
                                    }
                                    ui.end_row();
                                }
                                round(ui, op, "flats: 1, 2 opposite, 4 for a square, 6 for a hexagon");
                            }
                            TurnKind::FaceSlot => {
                                param_label(ui, "On a circle of");
                                mm(ui, &mut op.circle, 0.1, 2000.0, "Diameter of the circle the middle of the cutter follows on the face");
                                ui.end_row();
                                param_label(ui, "Round by");
                                ui.add(egui::DragValue::new(&mut op.sweep).range(-360.0..=360.0).speed(1.0).max_decimals(2).suffix("°")).on_hover_text("How far round the circle the slot goes from where it starts. 360 is a ring all the way round");
                                ui.end_row();
                                param_label(ui, "Depth");
                                mm(ui, &mut op.depth, 0.05, 500.0, "How deep the slot is, from the front face");
                                ui.end_row();
                                param_label(ui, "Each pass");
                                mm(ui, &mut op.cut_depth, 0.05, 100.0, "How much deeper each pass round the slot goes");
                                ui.end_row();
                                round(ui, op, "slots");
                            }
                            _ => {
                                param_label(ui, "From Z");
                                ui.add(egui::DragValue::new(&mut op.at_z).range(-len..=0.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("Where the middle of the cutter starts; 0 is the front face");
                                ui.end_row();
                                param_label(ui, "To Z");
                                ui.add(egui::DragValue::new(&mut op.to_z).range(-len..=0.0).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("Where the middle of the cutter ends. The slot is longer than this by the cutter's diameter");
                                ui.end_row();
                                param_label(ui, "Slot width");
                                ui.horizontal(|ui| {
                                    ui.add(egui::DragValue::new(&mut op.slot).range(0.0..=(1.9 * op.width)).speed(0.05).max_decimals(2).suffix(" mm")).on_hover_text("Trochoidal milling: set a slot wider than the cutter, up to 1.9 times its diameter, and it is cut in circles that step along the slot instead of ploughing along at full width. Each circle takes a thin crescent, so Each pass can be the whole depth. It spirals down at the start and runs once round the walls at the end. The circles need a Y axis. 0 cuts a plain slot the width of the cutter, which does not");
                                    ui.weak(if op.slot > op.width + 0.1 { "trochoidal (Y axis)" } else { "the cutter's width" });
                                });
                                ui.end_row();
                                if op.slot > op.width + 0.1 {
                                    param_label(ui, "Each circle");
                                    let mut pct = op.loop_step * 100.0;
                                    if ui.add(egui::DragValue::new(&mut pct).range(2.0..=90.0).speed(0.5).max_decimals(0).suffix(" %")).on_hover_text("How far each circle moves on from the last, as a share of the cutter's diameter: the most the cutter ever takes sideways. 10 to 20 % is usual").changed() {
                                        op.loop_step = pct / 100.0;
                                    }
                                    ui.end_row();
                                }
                                param_label(ui, "Depth");
                                mm(ui, &mut op.depth, 0.05, 500.0, "How deep the slot is, from the surface of the part");
                                ui.end_row();
                                param_label(ui, "Each pass");
                                mm(ui, &mut op.cut_depth, 0.05, 100.0, "How much deeper each pass along the slot goes");
                                ui.end_row();
                                param_label(ui, "Winds round");
                                ui.horizontal(|ui| {
                                    ui.add(egui::DragValue::new(&mut op.sweep).range(-3600.0..=3600.0).speed(1.0).max_decimals(2).suffix("°")).on_hover_text("Turn the spindle through this angle as the cutter goes along, so the slot winds round the part: an oil groove or a cam track. 0 for a straight keyway. Not used with a wider, trochoidal slot");
                                    if op.sweep == 0.0 {
                                        ui.weak("straight");
                                    }
                                });
                                ui.end_row();
                                round(ui, op, "slots");
                            }
                        }
                    }
                }
                if matches!(op.kind, TurnKind::Finish | TurnKind::BoreFinish) {
                    use bicam::cam::turn::NoseComp;
                    param_label(ui, "Nose radius");
                    mm(ui, &mut op.nose, 0.0, 10.0, "The radius on the tip of the insert: 0.2, 0.4, 0.8 and 1.2 are the usual ones");
                    ui.end_row();
                    param_label(ui, "Allow for it");
                    let name = |c: NoseComp| match c {
                        NoseComp::Computed => "In the program",
                        NoseComp::Control => "At the control (G41 / G42)",
                        NoseComp::Off => "Not at all",
                    };
                    egui::ComboBox::from_id_salt("turn_comp").width(160.0).selected_text(name(op.comp)).show_ui(ui, |ui| {
                        ui.selectable_value(&mut op.comp, NoseComp::Computed, name(NoseComp::Computed)).on_hover_text("The path is worked out for this nose radius, so the tool leaves the true shape on tapers and radii. Touch the tool off on its two edges as usual, and leave the control's own compensation alone. A different insert radius needs the program posted again");
                        ui.selectable_value(&mut op.comp, NoseComp::Control, name(NoseComp::Control)).on_hover_text("The true profile is programmed with G42 (outside) or G41 (in a bore) and G40 after it. The control shifts the path itself, from the nose radius and tip direction in its tool offset table: 3 for an outside turning tool, 2 for a boring bar");
                        ui.selectable_value(&mut op.comp, NoseComp::Off, name(NoseComp::Off)).on_hover_text("The program follows the profile as if the tool were sharp. Diameters and faces come out right; tapers and radii are left slightly oversize outside and undersize in a bore");
                    });
                    ui.end_row();
                }
                if matches!(op.kind, TurnKind::Rough | TurnKind::Finish | TurnKind::Groove | TurnKind::BoreRough | TurnKind::BoreFinish) {
                    param_label(ui, "Along the part");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut op.length).range(0.0..=len).speed(0.1).max_decimals(2).suffix(" mm")).on_hover_text("How far back from the front face to work; 0 goes the whole length of the part. Keep it short of the chuck");
                        if op.length <= 0.0 {
                            ui.weak("all of it");
                        }
                    });
                    ui.end_row();
                    if sliding && matches!(op.kind, TurnKind::Rough | TurnKind::Finish) {
                        param_label(ui, "Begins");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut op.start).range(0.0..=len).speed(0.1).max_decimals(2).suffix(" mm along")).on_hover_text("Sliding headstock: begin this far back from the front face, where toolpaths before this one have finished what is in front. With it the front of a part can be turned, threaded or grooved while it is still close to the guide bushing, and the rest turned afterwards");
                            if op.start <= 0.0 {
                                ui.weak("at the front face");
                            }
                        });
                        ui.end_row();
                    }
                }
                }
            });
            });
            });
            ctx.data_mut(|d| d.insert_temp(op_win, still && op_open));
            ui.add_space(8.0);
        });
        // which end is the front, or which axis is the spindle's: work the profile out again
        if rebuild && !dragging {
            let g = state.job.lathe_source();
            if let Some(t) = state.job.turn.as_mut() {
                t.rebuild(&g);
            }
            state.wires = None;
            state.posted = None;
            state.refit = true;
        }
        match setup_act {
            Some((0, k)) => {
                state.job.activate(k);
                state.sel = 0;
                state.placed();
            }
            Some((1, _)) => {
                state.job.add_setup();
                state.sel = 0;
                state.placed();
            }
            Some((2, k)) => {
                state.job.remove_setup(k);
                state.sel = 0;
                state.placed();
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod draw_tests {
    use super::*;

    /// Switching a job from any machine to any other and back loses nothing: a lathe's toolpaths, a wire's
    /// settings, each cutting head's settings and the milling toolpaths are all as they were left.
    #[test]
    fn switching_machines_keeps_what_each_was_set_to() {
        use bicam::cam::torch::TorchKind;
        use bicam::cam::turn::{TurnKind, TurnOp};
        let mut job = bicam::cam::Job::default();
        job.geometry.chains.push(bicam::cam::Chain { pts: vec![[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [0.0, 40.0]], closed: true, ..Default::default() });
        job.place();
        job.ops.push(bicam::cam::Op::new(bicam::cam::OpKind::Contour));
        job.ops.push(bicam::cam::Op::new(bicam::cam::OpKind::Pocket));
        let mut s = CamState::new(job);
        let all = [Machine::Mill, Machine::Lathe, Machine::Wire, Machine::Torch(TorchKind::Plasma), Machine::Torch(TorchKind::Laser), Machine::Torch(TorchKind::Waterjet)];
        // ---- set each machine up in a way that can be told again ----
        assert!(s.switch_to(Machine::Lathe));
        let t = s.job.turn.as_mut().expect("a lathe job");
        t.ops.push(TurnOp::new(TurnKind::Face));
        t.ops.push(TurnOp::new(TurnKind::Rough));
        t.ops.push(TurnOp::new(TurnKind::Finish));
        assert!(s.switch_to(Machine::Wire));
        s.job.wire.as_mut().expect("a wire job").wire_dia = 0.15;
        for (k, kind) in [TorchKind::Plasma, TorchKind::Laser, TorchKind::Waterjet].into_iter().enumerate() {
            assert!(s.switch_to(Machine::Torch(kind)));
            s.job.torch.as_mut().expect("a torch job").kerf = 0.5 + k as f64;
        }
        assert!(s.switch_to(Machine::Mill));
        // ---- what each should still be, whichever machine the job comes to it from ----
        let check = |s: &CamState, on: Machine, said: &str| {
            assert_eq!(s.job.ops.len(), 2, "the milling toolpaths, {said}");
            match on {
                Machine::Mill => assert!(s.job.turn.is_none() && s.job.wire.is_none() && s.job.torch.is_none(), "{said}"),
                Machine::Lathe => {
                    assert!(s.job.wire.is_none() && s.job.torch.is_none(), "{said}");
                    let kinds: Vec<TurnKind> = s.job.turn.as_ref().unwrap_or_else(|| panic!("no lathe job, {said}")).ops.iter().map(|o| o.kind).collect();
                    assert_eq!(kinds, vec![TurnKind::Face, TurnKind::Rough, TurnKind::Finish], "{said}");
                }
                Machine::Wire => {
                    assert!(s.job.turn.is_none() && s.job.torch.is_none(), "{said}");
                    assert_eq!(s.job.wire.as_ref().unwrap_or_else(|| panic!("no wire job, {said}")).wire_dia, 0.15, "{said}");
                }
                Machine::Torch(kind) => {
                    assert!(s.job.turn.is_none() && s.job.wire.is_none(), "{said}");
                    let t = s.job.torch.as_ref().unwrap_or_else(|| panic!("no torch job, {said}"));
                    let want = match kind { TorchKind::Plasma => 0.5, TorchKind::Laser => 1.5, TorchKind::Waterjet => 2.5 };
                    assert_eq!((t.kind, t.kerf), (kind, want), "{said}");
                }
            }
        };
        // ---- from every machine to every other, and back ----
        for from in all {
            for to in all {
                s.switch_to(from);
                check(&s, from, &format!("on {from:?} before going to {to:?}"));
                assert_eq!(s.switch_to(to), from != to);
                check(&s, to, &format!("on {to:?}, come from {from:?}"));
                s.switch_to(from);
                check(&s, from, &format!("back on {from:?} from {to:?}"));
            }
        }
        // the machine it is on already changes nothing
        s.switch_to(Machine::Lathe);
        assert!(!s.switch_to(Machine::Lathe));
    }

    #[test]
    fn clicks_become_shapes() {
        let mut g = bicam::cam::Geometry::default();
        let mut d = DrawState::default();
        // a rectangle from two opposite corners, clicked in either order
        d.shape = 0;
        assert!(!draw_from_clicks(&mut d, &[[50.0, 30.0]]));
        assert!(draw_from_clicks(&mut d, &[[50.0, 30.0], [10.0, 5.0]]));
        assert_eq!((d.at, d.size), ([10.0, 5.0], [40.0, 25.0]));
        draw_shape(&mut g, &d);
        assert_eq!(g.chain_box(0).unwrap(), ([10.0, 5.0], [40.0, 25.0]));
        // two clicks in one place are no rectangle
        assert!(!draw_from_clicks(&mut d, &[[1.0, 1.0], [1.0, 1.0]]));
        // a circle from its middle and a place on its rim
        d.shape = 1;
        assert!(draw_from_clicks(&mut d, &[[20.0, 20.0], [23.0, 24.0]]));
        assert_eq!((d.at, d.diameter), ([20.0, 20.0], 10.0));
        draw_shape(&mut g, &d);
        assert!(g.holes.len() == 1 && g.holes[0].diameter == 10.0);
        // a slot between two clicks, as wide as the number says
        d.shape = 2;
        d.width = 6.0;
        assert!(draw_from_clicks(&mut d, &[[0.0, 50.0], [30.0, 50.0]]));
        draw_shape(&mut g, &d);
        let (lo, size) = g.chain_box(2).unwrap();
        assert!((lo[0] + 3.0).abs() < 1e-6 && (size[0] - 36.0).abs() < 1e-6 && (size[1] - 6.0).abs() < 1e-6);
        // a hexagon: its middle, then the middle of a flat, which is where a flat then is
        d.shape = 3;
        d.sides = 6;
        assert!(draw_from_clicks(&mut d, &[[100.0, 0.0], [100.0, 8.0]]));
        assert_eq!((d.diameter, d.turned), (16.0, 90.0));
        draw_shape(&mut g, &d);
        let top = g.chains[3].pts.iter().map(|q| q[1]).fold(f64::MIN, f64::max);
        assert!((top - 8.0).abs() < 1e-6 && g.chains[3].pts.iter().filter(|q| (q[1] - 8.0).abs() < 1e-6).count() == 2);
        // a line is as many points as are clicked, and is ended from the window
        d.shape = 4;
        assert!(!draw_from_clicks(&mut d, &[[0.0, 0.0], [10.0, 0.0], [10.0, 7.5]]));
        assert_eq!(d.points, "0 0; 10 0; 10 7.5");
        d.closed = true;
        draw_shape(&mut g, &d);
        assert!(g.chains[4].closed && g.chains[4].pts.len() == 3);
        // a point takes one click; a bolt circle its middle and where the first hole goes
        d.shape = 5;
        assert!(draw_from_clicks(&mut d, &[[7.0, 9.0]]));
        draw_shape(&mut g, &d);
        d.shape = 6;
        d.count = 4;
        d.diameter = 5.0;
        assert!(draw_from_clicks(&mut d, &[[0.0, 0.0], [0.0, 20.0]]));
        assert_eq!((d.circle, d.turned), (40.0, 90.0));
        draw_shape(&mut g, &d);
        assert!(g.holes.iter().any(|h| h.at[0].abs() < 1e-9 && (h.at[1] - 20.0).abs() < 1e-9 && h.diameter == 5.0) && g.holes.len() == 6);
    }
}

/// Said in place of saving or sending a program whose job has collisions.
const HELD: &str = "This job has {}, so its program is held back.\n\nOpen Collisions in the toolpaths list to see what runs into what and put it right. To save or send it all the same, untick \"Hold the program back\" there.";
