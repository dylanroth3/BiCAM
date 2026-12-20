//! Toolpath preview: orthographic 2D / 3D view of the interpreted program
//! with pan, zoom, rotate, click-to-select and simulation playback.

use crate::gcode::interp::{rot_apply, wcs_name, MoveKind, Segment, MODE_LIVE_AXIAL, MODE_TURN};
use crate::gcode::Analysis;
use bicam::stock::{paint_of, LatheCut, LatheStock, LibraryTool, Stock, ToolBody, ToolKind, ToolShape, VoxelStock, CUT, EMPTY, SOLID};
use std::collections::HashMap;
use crate::icons::{Icon, IconButton, TickBox};
use eframe::egui;
use egui::{Align2, Color32, FontId, Pos2, Rect, Sense, Shape, Stroke, Ui, Vec2};

/// How programs with rotary axes are drawn.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub enum RotaryView {
    /// Onto the part for table machines; as written for tool-centre-point programs.
    Auto,
    /// Carry every position round with the rotary axes, onto the part.
    Part,
    /// Plain X/Y/Z as the linear axes move.
    Machine,
}

/// What the Tools button says it opens.
const TOOLS_TIP: &str = "The program's tools: the size and type of each, as drawn in the simulation and used by the solid model. Pick a tool from your library for any of them";

/// The settings panel open under the toolbar.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Panel {
    None,
    Stock,
    Tools,
    Rotary,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum ViewMode {
    Top,
    Front,
    Side,
    Iso,
}

type V3 = [f64; 3];

/// What the view needs to draw a sliding headstock's guide bushing and collet on the bar.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SwissView {
    /// The bar's radius.
    pub bar: f64,
    /// How far the headstock travels.
    pub stroke: f64,
    /// The guide bushing is fitted. Left out, only the collet is drawn, where it holds the bar.
    pub bushing: bool,
    /// With no bushing: where the front of the collet is on the part's Z.
    pub collet_at: f64,
}

/// A sliding headstock's program as the view reads it: from which line Z is how much less than the
/// length along the part (a new hold of the bar), and the lines that are the sub-spindle's work.
#[derive(Debug, Clone, Default, PartialEq)]
struct SwissMarks {
    holds: Vec<(usize, f64)>,
    sub: Vec<(usize, usize)>,
}

impl SwissMarks {
    fn read(a: &Analysis) -> Self {
        let mut m = SwissMarks::default();
        let mut channel = 1u8;
        let mut from: Option<usize> = None;
        for (n, l) in a.lines.iter().enumerate() {
            if let Some(c) = l.channel {
                if let Some(f) = from.take() {
                    m.sub.push((f, n));
                }
                channel = c;
                continue;
            }
            if let Some(less) = l.regrip.filter(|_| from.is_none()) {
                m.holds.push((n, less));
            }
            if l.has_code('G', 14.0) || (channel > 1 && l.back_face.is_some()) {
                from.get_or_insert(n);
            } else if l.has_code('G', 15.0) {
                if let Some(f) = from.take() {
                    m.sub.push((f, n));
                }
            }
        }
        if let Some(f) = from {
            m.sub.push((f, a.lines.len()));
        }
        m
    }

    fn at_sub(&self, line: usize) -> bool {
        self.sub.iter().any(|(a, b)| line >= *a && line < *b)
    }
}

impl SwissView {
    /// The blocks to draw, with what each is, when the tools at the main spindle are at `z` on the part
    /// and the headstock's hold of the bar makes its Z `less` than the length along the part: the two
    /// halves of the bushing just behind the tools, and the collet's jaws and the nose of the headstock
    /// where they hold the bar.
    fn blocks(&self, z: f64, less: f64) -> Vec<(V3, V3, &'static str)> {
        let bar = self.bar.max(0.5);
        let thick = (bar * 0.8).clamp(3.0, 15.0);
        let out = bar + thick;
        let mut all = Vec::new();
        let nose = if self.bushing {
            let long = (bar * 3.0).clamp(8.0, 40.0);
            let (back, face) = (z - 1.0 - long, z - 1.0);
            all.push(([back, -out, bar], [face, out, out], "guide bushing"));
            all.push(([back, -out, -out], [face, out, -bar], ""));
            // (the collet is on the bar as far behind the bushing as the headstock has travel left, and that much
            // further back for every new hold it has taken)
            (-(3.0 + long + self.stroke.max(0.0)) - less).min(back - 2.0)
        } else {
            self.collet_at
        };
        let long = (bar * 2.0).clamp(6.0, 30.0);
        let body = out + 6.0;
        all.push(([nose - long, -out, bar], [nose, out, out], "collet"));
        all.push(([nose - long, -out, -out], [nose, out, -bar], ""));
        all.push(([nose - long - body * 1.2, -body, -body], [nose - long, body, body], ""));
        all
    }
}

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub struct Preview {
    pub mode: ViewMode,
    yaw: f64,
    elev: f64,
    /// Pixels per millimetre.
    zoom: f64,
    /// World point shown at the centre of the canvas.
    target: V3,
    pub show_rapids: bool,
    panel: Panel,
    pub show_grid: bool,
    fit_pending: bool,
    // simulation
    pub playing: bool,
    /// Program time reached, in seconds of weighted segment time.
    pub sim_t: f64,
    pub speed: f64,
    pub follow: bool,
    /// Cumulative segment weights, rebuilt when the analysis changes.
    cum: Vec<f64>,
    cum_rev: u64,
    /// For each move: when it begins, and how long the move itself takes (a wait after it is not in this).
    moving: Vec<(f64, f64)>,
    /// For each move of the program, the piece of the drawn path it begins at (see `build_display`).
    disp_at: Vec<usize>,
    /// Stretches of the timeline cut by one tool: (tool, start, end) in seconds.
    tool_spans: Vec<(u32, f64, f64)>,
    /// 0..1, how fine the solid model is.
    smooth: f32,
    /// Tool position in machine millimetres while the simulation is mid-program.
    pub sim_pos: Option<[f64; 3]>,
    /// Source line the simulation is executing.
    pub sim_src_line: Option<usize>,
    /// Keep re-fitting to the canvas until the user moves the view.
    auto_fit: bool,
    fit_size: Vec2,
    /// The zoom the view was last fitted at: closer than this is zoomed in, as Follow Tool sees it.
    fit_zoom: f64,
    /// Where the simulated tool last was, while a run is under way.
    follow_last: Option<V3>,
    /// How far Follow Tool has carried the view along with the tool: taken off again when the run is over.
    follow_shift: V3,
    /// The lathe tool last drawn, and which way along the spindle it pointed: for the walk-through's tests.
    pub lathe_drawn: Option<(LatheTool, f64)>,
    /// Show only the moves made in this work offset; `None` shows them all.
    pub wcs_filter: Option<u8>,
    /// Show only the moves made on this pallet; `None` shows them all.
    pub pallet_filter: Option<u8>,
    /// When each pallet comes into the machine: (seconds, pallet).
    pallet_marks: Vec<(f64, u8)>,
    view_bounds: Option<(V3, V3)>,
    view_cut_bounds: Option<(V3, V3)>,
    view_key: (u64, Option<u8>, Option<u8>),
    // 4 / 5 axis
    pub rotary_view: RotaryView,
    /// Point the rotary axes turn about, in program coordinates (mm).
    pub pivot: V3,
    pub show_axis: bool,
    /// The toolpath carried onto the part, when that view is active.
    disp: Vec<Segment>,
    disp_key: u64,
    /// Rotary positions at the simulated instant.
    pub sim_rot: Option<[f64; 3]>,
    /// `sim_pos` is in the part's frame rather than as programmed.
    pub part_frame: bool,
    // solid for lathe programs: a turned bar
    lathe: Option<LatheStock>,
    lathe_key: u64,
    lathe_applied: usize,
    /// Bar diameter, mm; 0 means work it out from the program.
    pub lathe_dia: f64,
    /// Bar diameter stated in the program's comments, if any.
    pub bar_hint: Option<f64>,
    /// Cut a quarter out of the picture to show the bore.
    lathe_cutaway: bool,
    // solid for rotary programs: a voxel block
    vox: Option<VoxelStock>,
    vox_key: u64,
    vox_applied: usize,
    /// Source line of the last rapid crash, so a move split into many pieces counts once.
    vox_hit_line: Option<usize>,
    /// 0 = auto, 1 = block, 2..=4 = round bar along X, Y, Z.
    vox_shape: usize,
    /// Material left around the cutting moves, mm.
    vox_allowance: f64,
    vox_detail: usize,
    /// The voxel solid is the one on screen (it can be seen from any side).
    voxel_mode: bool,
    // solid (material removal) view
    pub solid: bool,
    pub show_path: bool,
    stock: Option<Stock>,
    stock_key: u64,
    /// Segments already cut into `stock`.
    applied: usize,
    /// Tool sizes the user set by hand, by tool number.
    tools: HashMap<u32, ToolShape>,
    /// Tool sizes read from the program's comments.
    pub tool_hints: HashMap<u32, ToolShape>,
    /// Flute length, shank and holder of each tool, where known.
    bodies: HashMap<u32, ToolBody>,
    /// Name of the library tool assigned to each tool number.
    lib_pick: HashMap<u32, String>,
    /// Revision for which library tools were last matched to the program's tools.
    matched_rev: u64,
    /// The tools of the CAM job the program is written from, by number: what the list of tools shows and the
    /// picture is cut with. What is changed in the list is then handed back to be changed in the job (see
    /// `PreviewResponse::tool_change`), so that the job, the program and the picture cannot disagree. `None`
    /// where the program is all there is to go by: the sizes set in the list are then the viewer's own.
    pub job_tools: Option<HashMap<u32, JobTool>>,
    /// Where in the window the picture was last drawn.
    pub(crate) drawn_in: Rect,
    /// The viewer's own sizes, bodies and library names, put aside while a job's tools are shown.
    own_tools: Option<(HashMap<u32, ToolShape>, HashMap<u32, ToolBody>, HashMap<u32, String>)>,
    /// Draw the tool itself at the simulated position.
    /// Leave out the play controls and timeline (the CAM layout shows the finished job).
    pub hide_playback: bool,
    /// A 3D model to draw (the CAM layout's job), and whether it is shown.
    pub model: Option<std::rc::Rc<bicam::cam::mesh::Mesh>>,
    pub show_model: bool,
    /// The model's creases and rims, and how the model is drawn: 0 shaded,
    /// 1 shaded with its edges, 2 as a wireframe of its edges only.
    pub model_edges: Option<std::rc::Rc<Vec<bicam::cam::mesh::Edge>>>,
    pub model_style: u8,
    /// The drawing's wireframe: each outline as points in space and whether it
    /// closes; `wire_state` says how each is drawn (0 plain, 1 chosen
    /// automatically, 2 picked).
    pub wires: Option<std::rc::Rc<Vec<(Vec<V3>, bool)>>>,
    pub wire_state: Vec<u8>,
    pub show_wires: bool,
    /// Drawing with the mouse: the height of the plane being drawn on. While
    /// set, the view reports where on it the pointer is and where it clicks.
    pub draw_plane: Option<f64>,
    /// What is being drawn, shown over the part before it is added.
    pub ghost: Vec<(Vec<V3>, bool)>,
    /// Colour the cut stock by how far it is from the model, and how close counts as right.
    pub compare: bool,
    pub compare_tol: f32,
    /// The model's heights on the stock's own grid, and what they were worked out for.
    model_heights: Option<(u64, Vec<f32>)>,
    /// The stock a CAM job is cut from: its box as placed, the round bar it
    /// is if it is one (centre, radius), and whether its outline is drawn.
    pub stock_box: Option<(V3, V3)>,
    pub stock_round: Option<([f64; 2], f64)>,
    pub show_stock: bool,
    /// The machine: the space its travel covers, with the table at its foot.
    pub machine: Option<(V3, V3)>,
    pub show_machine: bool,
    /// The table as it really is, where that is bigger than the travel: its corners seen from above.
    pub table: Option<([f64; 2], [f64; 2])>,
    /// The machine's spindle head, drawn above the tool as the simulation runs.
    pub head: Option<HeadView>,
    /// The tools as the CAM job has them, drawn in place of the viewer's own guesses while the head is shown.
    pub cam_bodies: HashMap<u32, ToolBody>,
    /// A wire EDM job: the width of the slot the wire leaves. Cutting moves then go right through the stock.
    /// A click on the model picks the face under it, instead of a line of the program.
    pub pick_faces: bool,
    /// While something is being picked in the view: what a click will do, shown in a banner over the view.
    pub pick_hint: Option<String>,
    /// The name of the work zero (G54 ...), to mark it on top of the part where it can always be seen.
    pub zero_name: Option<String>,
    /// The face of the model under the pointer while faces are picked, and its edge, kept from frame to frame.
    hover_face: Option<(usize, Vec<Vec<[f32; 3]>>)>,
    /// Edges and corners of the model can be clicked too, and come before the face behind them.
    pub pick_points: bool,
    /// The clamps can be stretched and moved by dragging the handles drawn on them.
    pub clamp_edit: bool,
    /// Where collisions were found, to ring in red; and whether each is the one being shown.
    pub hit_marks: Vec<(V3, bool)>,
    /// The steps of vise jaws that reach in under the stock, and the toothed edges of grip jaws.
    pub clamp_steps: Vec<(V3, V3)>,
    pub clamp_teeth: Vec<(V3, V3)>,
    /// Where each handle was drawn last: (clamp, which handle, where on the screen).
    clamp_handles: Vec<(usize, u8, Pos2)>,
    /// The handle being dragged.
    clamp_grab: Option<(usize, u8)>,
    /// How the CAM job has placed the part: where it stands is this matrix times where it was drawn, plus
    /// this shift. The 3D view looks at the setup as it stands on the machine, Z up and the tool above the
    /// part: a setup that brings another side of the part up shows it turned over. It goes round with the
    /// part as the setup turns it about the vertical (`view_turn`), and what it looks at stays the same place
    /// on the part as the part is placed afresh, so that a turn about Z or a change to the setup's zero moves
    /// the axes over a part that stays still, and not the part under axes that stay still. It is the same view
    /// with the solid shown as without. (Before 2026-12-19 the view was held to the part as it was drawn every
    /// way round while the solid was not shown, and a setup cut from the bottom came up with its vise above it
    /// and its tool underneath; and with the solid shown it was square to the axes, so that showing the solid
    /// swung the view round on a setup turned about Z)
    pub scene: Option<([[f64; 3]; 3], [f64; 3])>,
    scene_seen: Option<([[f64; 3]; 3], [f64; 3])>,
    /// Only edges are wanted: pointing near the end of one does not take its corner.
    pub pick_edges_only: bool,
    /// The edge of the model under the pointer: which piece of it, the whole edge it belongs to, and whether that is a ring.
    hover_edge: Option<(usize, Vec<[f32; 3]>, bool)>,
    /// The edges of the faces picked, drawn over the model.
    pub face_marks: Vec<Vec<V3>>,
    pub wire_kerf: Option<f64>,
    /// What makes that slot, for the legend.
    pub kerf_name: &'static str,
    /// Things supporting a turned part (tailstock, steady), drawn as blocks whatever else is shown.
    pub props: Vec<(V3, V3)>,
    /// A sliding headstock: its guide bushing and collet are drawn where they are on the bar.
    pub swiss: Option<SwissView>,
    /// Where a sliding headstock's program takes a new hold of its bar, and which of its lines are the
    /// sub-spindle's: read from the program once for each change to it.
    swiss_marks: Option<(u64, SwissMarks)>,
    /// The same part held at more than one station of a fixture: how far each station is from the first,
    /// across, the first (0 0) among them; and the part's outlines at the first, to draw at the others.
    pub stations: Vec<[f64; 2]>,
    pub station_outlines: Vec<(Vec<V3>, bool)>,
    /// Things holding the part: boxes the tool must keep clear of.
    pub clamps: Vec<(V3, V3)>,
    /// Fixtures read from model files, to draw in their true shape: which of `clamps` each is, what
    /// stands for where it is now, and its triangles standing there.
    /// Last, its edges, for a zero to be picked on: worked out only while one is being picked.
    pub fixtures: Vec<(usize, u64, std::rc::Rc<bicam::cam::mesh::Mesh>, std::rc::Rc<Vec<bicam::cam::mesh::Edge>>)>,
    /// A click takes a corner, an edge, a rim or a face of a fixture too: the zero may be put on one.
    pub pick_fixtures: bool,
    /// The edge of a fixture the pointer is near (which fixture, by what stands for where it is, and which
    /// edge), and the face of one it is over (its triangles, its outline, its box).
    hover_fixture: Option<(u64, usize, Vec<[f32; 3]>, bool)>,
    /// How the picture was last drawn: what it looks at, the directions across and up the screen, how many
    /// pixels a millimetre is, and the middle of the picture on screen.
    seen_from: Option<(V3, V3, V3, f64, Pos2)>,
    /// The faces of the view cube that are towards the viewer, by name, and where each is on the screen: as
    /// last drawn, and empty where there is no cube.
    cube_faces: Vec<(&'static str, Pos2)>,
    hover_fixture_face: Option<(u64, Vec<usize>, Vec<Vec<[f32; 3]>>, (V3, V3))>,
    /// A CAD-style ground grid: it fills the whole view on a slate background,
    /// fine lines with a brighter one every fifth (the CAM layout).
    pub cad_grid: bool,
    pub show_tool: bool,
    /// Tint each cut surface with the colour of the tool that left it.
    pub tool_colors: bool,
    holder_hit_line: Option<usize>,
    /// What the program calls each tool, for the tools table.
    pub tool_notes: HashMap<u32, String>,
    pub stock_top: f64,
    detail: usize,
}

impl Default for Preview {
    fn default() -> Self {
        Self {
            mode: ViewMode::Iso,
            yaw: -0.6,
            elev: 0.9,
            zoom: 4.0,
            target: [0.0; 3],
            show_rapids: true,
            panel: Panel::None,
            show_grid: true,
            fit_pending: true,
            playing: false,
            sim_t: 0.0,
            speed: 10.0,
            follow: true,
            cum: Vec::new(),
            cum_rev: u64::MAX,
            moving: Vec::new(),
            disp_at: Vec::new(),
            tool_spans: Vec::new(),
            smooth: 0.15,
            sim_pos: None,
            sim_src_line: None,
            auto_fit: true,
            fit_size: Vec2::ZERO,
            fit_zoom: f64::INFINITY,
            follow_last: None,
            follow_shift: [0.0; 3],
            lathe_drawn: None,
            wcs_filter: None,
            pallet_filter: None,
            pallet_marks: Vec::new(),
            view_bounds: None,
            view_cut_bounds: None,
            view_key: (u64::MAX, None, None),
            rotary_view: RotaryView::Auto,
            pivot: [0.0; 3],
            show_axis: true,
            disp: Vec::new(),
            disp_key: 0,
            sim_rot: None,
            part_frame: false,
            lathe: None,
            lathe_key: 0,
            lathe_applied: 0,
            lathe_dia: 0.0,
            bar_hint: None,
            lathe_cutaway: true,
            vox: None,
            vox_key: 0,
            vox_applied: 0,
            vox_hit_line: None,
            vox_shape: 0,
            vox_allowance: 1.0,
            vox_detail: 164,
            voxel_mode: false,
            solid: false,
            show_path: true,
            stock: None,
            stock_key: 0,
            applied: 0,
            tools: HashMap::new(),
            tool_hints: HashMap::new(),
            bodies: HashMap::new(),
            lib_pick: HashMap::new(),
            matched_rev: u64::MAX,
            job_tools: None,
            drawn_in: Rect::NOTHING,
            own_tools: None,
            hide_playback: false,
            cad_grid: false,
            compare: false,
            compare_tol: 0.1,
            model_heights: None,
            stock_box: None,
            stock_round: None,
            show_stock: true,
            machine: None,
            show_machine: true,
            table: None,
            head: None,
            cam_bodies: HashMap::new(),
            pick_faces: false,
            pick_hint: None,
            zero_name: None,
            hover_face: None,
            pick_points: false,
            clamp_edit: false,
            hit_marks: Vec::new(),
            clamp_steps: Vec::new(),
            clamp_teeth: Vec::new(),
            clamp_handles: Vec::new(),
            clamp_grab: None,
            scene: None,
            scene_seen: None,
            pick_edges_only: false,
            hover_edge: None,
            face_marks: Vec::new(),
            wire_kerf: None,
            kerf_name: "Wire",
            props: Vec::new(),
            swiss: None,
            swiss_marks: None,
            stations: Vec::new(),
            station_outlines: Vec::new(),
            clamps: Vec::new(),
            fixtures: Vec::new(),
            pick_fixtures: false,
            hover_fixture: None,
            seen_from: None,
            cube_faces: Vec::new(),
            hover_fixture_face: None,
            model: None,
            show_model: true,
            model_edges: None,
            model_style: 1,
            wires: None,
            wire_state: Vec::new(),
            draw_plane: None,
            ghost: Vec::new(),
            show_wires: true,
            show_tool: true,
            tool_colors: true,
            holder_hit_line: None,
            tool_notes: HashMap::new(),
            stock_top: 0.0,
            detail: 490,
        }
    }
}

/// A steady colour per pallet, shared by its tab and its stretch of the timeline.
fn pallet_color(pallet: u8) -> Color32 {
    const PALETTE: [(u8, u8, u8); 4] = [(72, 176, 196), (176, 132, 222), (214, 164, 78), (120, 190, 120)];
    let (r, g, b) = PALETTE[(pallet.max(1) as usize - 1) % PALETTE.len()];
    Color32::from_rgb(r, g, b)
}

/// The colour of a cut surface: plain bright metal, or tinted with the colour
/// of the tool that left it (`by` is the model's mark for that tool).
fn tinted(by: u8, fresh: [f32; 3], on: bool) -> [f32; 3] {
    if !on || by == 0 {
        return fresh;
    }
    let c = tool_color(by as u32 - 1);
    let c = [c.r() as f32, c.g() as f32, c.b() as f32];
    // a little of the metal stays in, so the shading still reads
    [0, 1, 2].map(|q| c[q] * 0.74 + fresh[q] * 0.26)
}

/// A steady colour per tool number, for the timeline.
fn tool_color(tool: u32) -> Color32 {
    const PALETTE: [(u8, u8, u8); 8] = [
        (86, 156, 214),
        (240, 160, 70),
        (110, 200, 130),
        (220, 110, 140),
        (170, 140, 230),
        (90, 200, 200),
        (225, 205, 95),
        (200, 130, 90),
    ];
    let (r, g, b) = PALETTE[tool as usize % PALETTE.len()];
    Color32::from_rgb(r, g, b)
}

/// "Smooth" slider: how strongly the stair-stepped edges of the solid model
/// are rounded off when it is drawn. It changes the picture only; the model
/// underneath keeps its exact shape.
/// How many times closer than the fitted view counts as zoomed in, for Follow Tool to carry the view with the tool.
const FOLLOW_ZOOM: f64 = 1.15;

/// A row of buttons that belong together, in one rounded frame.
fn segmented(ui: &mut Ui, inside: impl FnOnce(&mut Ui)) {
    let (fill, rim) = (ui.visuals().faint_bg_color, ui.visuals().widgets.noninteractive.bg_stroke);
    egui::Frame::none().fill(fill).stroke(rim).rounding(6.0).inner_margin(egui::Margin::same(2.0)).show(ui, |ui| {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            ui.spacing_mut().button_padding = Vec2::new(8.0, 3.0);
            inside(ui);
        });
    });
}

fn smooth_slider(ui: &mut Ui, value: &mut f32) {
    ui.spacing_mut().slider_width = 110.0;
    ui.add(egui::Slider::new(value, 0.0..=1.0).show_value(false)).on_hover_text(
        "Smooths the edges of the model. Far left: every grid step shown. Just above that, radii and angled walls are drawn round and crisp; further right they are rounded off more, at the cost of soft corners",
    );
    ui.weak(format!("{:.0}%", *value * 100.0));
}

/// The height-map stock drawn as one continuous, smooth-shaded surface.
///
/// Drawing each cell as a flat-topped box shows every grid step along a
/// slanted or curved wall. Here the heights are lightly blurred first, which
/// turns those steps into an even slope a cell or two wide, and the surface
/// is one mesh shaded from vertex to vertex.
/// The colour for a spot of the cut stock that is `d` mm above the model
/// (below, when negative), where within `tol` either way counts as right.
fn compare_color(d: f32, tol: f32) -> [f32; 3] {
    const RIGHT: [f32; 3] = [96.0, 196.0, 118.0];
    let mix = |a: [f32; 3], b: [f32; 3], t: f32| [0, 1, 2].map(|q| a[q] + (b[q] - a[q]) * t.clamp(0.0, 1.0));
    if d.abs() <= tol {
        RIGHT
    } else if d > 0.0 {
        // material left: pale blue just over, deep blue at 2 mm and more
        mix([150.0, 196.0, 240.0], [44.0, 84.0, 204.0], (d - tol) / 2.0)
    } else {
        // cut too deep: orange just under, red at half a millimetre and more
        mix([244.0, 150.0, 60.0], [222.0, 44.0, 44.0], (-d - tol) / 0.5)
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_solid_smooth(painter: &egui::Painter, st: &Stock, project: impl Fn(V3) -> Pos2, w: V3, dark: bool, light: [f32; 3], smooth: f32, tint: bool, compare: Option<(&[f32], f32)>) {
    let uncut: [f32; 3] = if dark { [112.0, 126.0, 146.0] } else { [150.0, 164.0, 184.0] };
    let fresh: [f32; 3] = [214.0, 219.0, 226.0];
    let crash: [f32; 3] = [228.0, 62.0, 52.0];
    let (nx, ny, cell) = (st.nx, st.ny, st.cell as f32);
    if nx < 2 || ny < 2 {
        return;
    }
    let top = st.top as f32;
    // repeated [1 2 1] / 4 passes approach a Gaussian; more passes, wider blur
    // 40% is a blur about two cells wide; 100% about four, enough for long shallow steps
    let passes = ((smooth * 16.0).round() as usize).min(16);
    let blur = |v: &mut Vec<f32>| {
        let mut tmp = vec![0.0f32; v.len()];
        for _ in 0..passes {
            for j in 0..ny {
                let row = j * nx;
                for i in 0..nx {
                    let (l, r) = (v[row + i.saturating_sub(1)], v[row + (i + 1).min(nx - 1)]);
                    tmp[row + i] = (l + 2.0 * v[row + i] + r) * 0.25;
                }
            }
            for j in 0..ny {
                let (up, dn) = (j.saturating_sub(1) * nx, (j + 1).min(ny - 1) * nx);
                let row = j * nx;
                for i in 0..nx {
                    v[row + i] = (tmp[up + i] + 2.0 * tmp[row + i] + tmp[dn + i]) * 0.25;
                }
            }
        }
    };
    // heights that know where each wall is within its cell, so radii come out round
    let mut hs = st.soft.clone();
    // how "cut" and how "crashed" each spot is, blurred too so colours blend at edges
    let mut cut: Vec<f32> = st.soft.iter().map(|h| ((top - *h) / (cell * 0.5)).clamp(0.0, 1.0)).collect();
    let mut red: Vec<f32> = st.gouged.iter().map(|g| if *g { 1.0 } else { 0.0 }).collect();
    let any_red = red.iter().any(|r| *r > 0.0);
    blur(&mut hs);
    blur(&mut cut);
    if any_red {
        blur(&mut red);
    }

    let mut mesh = egui::Mesh::default();
    mesh.vertices.reserve(nx * ny);
    for j in 0..ny {
        for i in 0..nx {
            let k = j * nx + i;
            let (il, ir) = (i.saturating_sub(1), (i + 1).min(nx - 1));
            let (jl, jr) = (j.saturating_sub(1), (j + 1).min(ny - 1));
            let gx = (hs[j * nx + ir] - hs[j * nx + il]) / ((ir - il).max(1) as f32 * cell);
            let gy = (hs[jr * nx + i] - hs[jl * nx + i]) / ((jr - jl).max(1) as f32 * cell);
            let len = (gx * gx + gy * gy + 1.0).sqrt();
            let lit = 0.42 + 0.58 * ((-gx * light[0] - gy * light[1] + light[2]) / len).max(0.0);
            let (c, r) = (cut[k].clamp(0.0, 1.0), red[k].clamp(0.0, 1.0));
            // a spot softened into a wall takes the colour of the cut beside it
            let mut by = st.by[k];
            if tint && by == 0 && c > 0.0 {
                'near: for jj in jl..=jr {
                    for ii in il..=ir {
                        if st.by[jj * nx + ii] != 0 {
                            by = st.by[jj * nx + ii];
                            break 'near;
                        }
                    }
                }
            }
            let fresh = tinted(by, fresh, tint);
            let mut col = [0.0f32; 3];
            for a in 0..3 {
                let base = uncut[a] * 0.9 + (fresh[a] - uncut[a] * 0.9) * c;
                col[a] = base + (crash[a] - base) * r;
            }
            // compared with the model, the colour says how close this spot is to it instead
            if let Some((dev, tol)) = compare {
                if dev[k].is_finite() {
                    col = compare_color(dev[k], tol);
                }
            }
            // an untouched flat top keeps its even tone
            let k_light = if c < 1e-3 { 1.0 } else { lit / 0.884 * (1.0 - c) + lit * c };
            let pos = project([
                st.origin[0] + (i as f64 + 0.5) * st.cell,
                st.origin[1] + (j as f64 + 0.5) * st.cell,
                hs[k] as f64,
            ]);
            mesh.colored_vertex(pos, shade(col, k_light.min(1.0)));
        }
    }
    // far to near, so nearer parts of the surface cover those behind
    let (near_x, near_y) = (w[0] > 1e-6, w[1] > 1e-6);
    mesh.indices.reserve((nx - 1) * (ny - 1) * 6);
    for a in 0..nx - 1 {
        let i = if near_x { a } else { nx - 2 - a };
        for b in 0..ny - 1 {
            let j = if near_y { b } else { ny - 2 - b };
            let v = (j * nx + i) as u32;
            let (v10, v01, v11) = (v + 1, v + nx as u32, v + nx as u32 + 1);
            mesh.add_triangle(v, v10, v11);
            mesh.add_triangle(v, v11, v01);
        }
    }
    // the two sides of the block that face the viewer
    let bottom = st.bottom;
    let wall = [fresh[0] * 0.86, fresh[1] * 0.86, fresh[2] * 0.88];
    let lit_side = |n: [f32; 2]| 0.42 + 0.58 * (n[0] * light[0] + n[1] * light[1]).max(0.0);
    let xy = |i: usize, j: usize| [st.origin[0] + (i as f64 + 0.5) * st.cell, st.origin[1] + (j as f64 + 0.5) * st.cell];
    if w[0].abs() > 1e-6 {
        let i = if near_x { nx - 1 } else { 0 };
        let c = shade(wall, lit_side([if near_x { 1.0 } else { -1.0 }, 0.0]));
        for j in 0..ny - 1 {
            let (p0, p1) = (xy(i, j), xy(i, j + 1));
            let (h0, h1) = (hs[j * nx + i] as f64, hs[(j + 1) * nx + i] as f64);
            quad(&mut mesh, [project([p0[0], p0[1], h0]), project([p1[0], p1[1], h1]), project([p1[0], p1[1], bottom]), project([p0[0], p0[1], bottom])], c);
        }
    }
    if w[1].abs() > 1e-6 {
        let j = if near_y { ny - 1 } else { 0 };
        let c = shade(wall, lit_side([0.0, if near_y { 1.0 } else { -1.0 }]));
        for i in 0..nx - 1 {
            let (p0, p1) = (xy(i, j), xy(i + 1, j));
            let (h0, h1) = (hs[j * nx + i] as f64, hs[j * nx + i + 1] as f64);
            quad(&mut mesh, [project([p0[0], p0[1], h0]), project([p1[0], p1[1], h1]), project([p1[0], p1[1], bottom]), project([p0[0], p0[1], bottom])], c);
        }
    }
    painter.add(Shape::mesh(mesh));
}

/// Cut one move into the voxel stock in the way its mode calls for: a ring
/// for turning, or the body of a rotating tool along its axis.
#[allow(clippy::too_many_arguments)]
fn cut_voxels(vx: &mut VoxelStock, from: V3, to: V3, axis_from: V3, axis_to: V3, mode: u8, tool: ToolShape, body: &ToolBody, rapid: bool, back: Option<f64>) {
    // (a part at the sub-spindle has left the bar it was cut from behind, whatever kind of tool works on it)
    if let Some(back_face) = back {
        vx.hand_over(back_face);
    }
    match mode {
        MODE_TURN => {
            // the bar lies along X; how far out the tool is does not depend on the spindle angle
            let rad = |p: V3| (p[1] * p[1] + p[2] * p[2]).sqrt();
            vx.turn_at((rad(from), from[0]), (rad(to), to[0]), LatheCut::for_tool(tool), rapid, back);
        }
        MODE_LIVE_AXIAL => {
            // a driven tool lying along the spindle axis, working on the end of the part
            let along = [1.0, 0.0, 0.0];
            // (the head of an undercutting tool is short, measured or not: taken as tall as its shank it would cut no overhang)
            let len = if body.measured || tool.kind.undercuts() { body.flute_len } else { (tool.diameter * 4.0).max(30.0) };
            vx.cut_move_len(from, to, along, along, tool, len, rapid);
            vx.cut_body(from, to, along, along, body);
        }
        _ => {
            // only the fluted part cuts; the shank and holder must stay clear
            // (the head of an undercutting tool is short, measured or not: taken as tall as its shank it would cut no overhang)
            let len = if body.measured || tool.kind.undercuts() { body.flute_len } else { (tool.diameter * 4.0).max(30.0) };
            vx.cut_move_len(from, to, axis_from, axis_to, tool, len, rapid);
            vx.cut_body(from, to, axis_from, axis_to, body);
        }
    }
}

fn tool_lookup(user: &HashMap<u32, ToolShape>, hints: &HashMap<u32, ToolShape>, t: u32) -> ToolShape {
    user.get(&t).or(hints.get(&t)).copied().unwrap_or_default()
}

fn quad(mesh: &mut egui::Mesh, p: [Pos2; 4], c: Color32) {
    let i = mesh.vertices.len() as u32;
    for q in p {
        mesh.colored_vertex(q, c);
    }
    mesh.add_triangle(i, i + 1, i + 2);
    mesh.add_triangle(i, i + 2, i + 3);
}

fn shade(c: [f32; 3], k: f32) -> Color32 {
    Color32::from_rgb((c[0] * k) as u8, (c[1] * k) as u8, (c[2] * k) as u8)
}

/// Paint the stock as a shaded height field. Cells are drawn far to near
/// (painter's algorithm), which is exact for a height field seen from above.
/// `w` points from the scene towards the viewer, and `light` to where the light comes from.
fn draw_solid(painter: &egui::Painter, st: &Stock, project: impl Fn(V3) -> Pos2, w: V3, dark: bool, light: [f32; 3], tint: bool) {
    let uncut: [f32; 3] = if dark { [112.0, 126.0, 146.0] } else { [150.0, 164.0, 184.0] };
    let fresh: [f32; 3] = [214.0, 219.0, 226.0];
    let crash: [f32; 3] = [228.0, 62.0, 52.0];
    let lit = |n: [f32; 3]| 0.42 + 0.58 * (n[0] * light[0] + n[1] * light[1] + n[2] * light[2]).max(0.0);
    let (nx, ny, cell) = (st.nx, st.ny, st.cell);
    let (ox, oy) = (st.origin[0], st.origin[1]);
    let bottom = st.bottom as f32;
    let top = st.top as f32;
    let h = |i: usize, j: usize| st.h[j * nx + i];
    let near_x = w[0] > 1e-6;
    let near_y = w[1] > 1e-6;
    let x_walls = w[0].abs() > 1e-6;
    let y_walls = w[1].abs() > 1e-6;
    // A slanted or curved wall is a staircase of grid-aligned faces. Shading
    // each face by its own axis would stripe it, so every face takes the
    // direction of the wall as a whole, read from the heights around it.
    let wall_col = |c: [f32; 3], i: usize, j: usize, fallback: [f32; 2]| {
        let here = h(i, j);
        let (mut gx, mut gy) = (0.0f32, 0.0f32);
        for dj in -3i32..=3 {
            for di in -3i32..=3 {
                let (ii, jj) = (i as i32 + di, j as i32 + dj);
                // outside the block the material is gone
                let v = if ii < 0 || jj < 0 || ii >= nx as i32 || jj >= ny as i32 { bottom } else { h(ii as usize, jj as usize) };
                let lower = (here - v).clamp(0.0, 1.0);
                gx += lower * di as f32;
                gy += lower * dj as f32;
            }
        }
        let len = (gx * gx + gy * gy).sqrt();
        let n = if len > 1e-3 { [gx / len, gy / len] } else { fallback };
        shade(c, lit([n[0], n[1], 0.0]))
    };
    // a wall is the work of the tool that cut the lower cell in front of it
    let wall_base = |by: u8| {
        let f = tinted(by, fresh, tint);
        [f[0] * 0.86, f[1] * 0.86, f[2] * 0.88]
    };
    let pt = |x: f64, y: f64, z: f32| project([x, y, z as f64]);
    let small_step = (cell * 3.0) as f32;

    let mut mesh = egui::Mesh::default();
    for a in 0..nx {
        let i = if near_x { a } else { nx - 1 - a };
        let (x0, x1) = (ox + i as f64 * cell, ox + (i + 1) as f64 * cell);
        // neighbour column on the viewer's side
        let ni = if near_x { (i + 1 < nx).then_some(i + 1) } else { i.checked_sub(1) };
        let xe = if near_x { x1 } else { x0 };
        // run of equal cells along the column: (first b, height, colour)
        let mut run: Option<(usize, f32, Color32)> = None;
        for b in 0..=ny {
            let cur = (b < ny).then(|| {
                let j = if near_y { b } else { ny - 1 - b };
                let hc = h(i, j);
                let color = if st.gouged[j * nx + i] {
                    shade(crash, 0.95)
                } else if hc >= top - 1e-4 {
                    shade(uncut, 0.9)
                } else {
                    // slope of the floor itself; a step taller than a cell or two is a
                    // wall, not a slope, and must not darken the flat floor beside it
                    let slope = |a: f32, b: f32| {
                        let d = (b - a) / cell as f32;
                        // steep but continuous surfaces (the flank of a ball-nose groove) still count
                        if d.abs() > 6.0 { None } else { Some(d.clamp(-2.5, 2.5)) }
                    };
                    let one_axis = |lo: Option<f32>, hi: Option<f32>| match (lo, hi) {
                        (Some(a), Some(b)) => (a + b) / 2.0,
                        (Some(a), None) | (None, Some(a)) => a,
                        (None, None) => 0.0,
                    };
                    let gx = one_axis(
                        (i > 0).then(|| slope(h(i - 1, j), hc)).flatten(),
                        (i + 1 < nx).then(|| slope(hc, h(i + 1, j))).flatten(),
                    );
                    let gy = one_axis(
                        (j > 0).then(|| slope(h(i, j - 1), hc)).flatten(),
                        (j + 1 < ny).then(|| slope(hc, h(i, j + 1))).flatten(),
                    );
                    let len = (gx * gx + gy * gy + 1.0).sqrt();
                    shade(tinted(st.by[j * nx + i], fresh, tint), lit([-gx / len, -gy / len, 1.0 / len]))
                };
                (j, hc, color)
            });
            // close the current run when the cell differs or the column ends
            let same = matches!((run, cur), (Some((_, rh, rc)), Some((_, hc, c))) if rh == hc && rc == c);
            if !same {
                if let Some((b0, rh, rc)) = run.take() {
                    let (ja, jb) = if near_y { (b0, b) } else { (ny - b, ny - b0) };
                    let (y0, y1) = (oy + ja as f64 * cell, oy + jb as f64 * cell);
                    quad(&mut mesh, [pt(x0, y0, rh), pt(x1, y0, rh), pt(x1, y1, rh), pt(x0, y1, rh)], rc);
                    if y_walls {
                        // wall facing the viewer at the near end of the run
                        let hn = cur.map(|c| c.1).unwrap_or(bottom);
                        if rh > hn {
                            let ye = if near_y { y1 } else { y0 };
                            // the run's last cell is the one this wall belongs to
                            let jw = if near_y { jb - 1 } else { ja };
                            // a small step is part of a slope: blend it into the surface
                            let c = if rh - hn < small_step { rc } else { wall_col(wall_base(cur.map_or(0, |c| st.by[c.0 * nx + i])), i, jw, [0.0, if near_y { 1.0 } else { -1.0 }]) };
                            quad(&mut mesh, [pt(x0, ye, rh), pt(x1, ye, rh), pt(x1, ye, hn), pt(x0, ye, hn)], c);
                        }
                    }
                }
                if let Some((_, hc, c)) = cur {
                    run = Some((b, hc, c));
                }
            }
            if let (Some((j, hc, top_col)), true) = (cur, x_walls) {
                let hn = ni.map(|n| h(n, j)).unwrap_or(bottom);
                if hc > hn {
                    let (y0, y1) = (oy + j as f64 * cell, oy + (j + 1) as f64 * cell);
                    let c = if hc - hn < small_step { top_col } else { wall_col(wall_base(ni.map_or(0, |n| st.by[j * nx + n])), i, j, [if near_x { 1.0 } else { -1.0 }, 0.0]) };
                    quad(&mut mesh, [pt(xe, y0, hc), pt(xe, y1, hc), pt(xe, y1, hn), pt(xe, y0, hn)], c);
                }
            }
        }
    }
    painter.add(Shape::mesh(mesh));
}

/// What the viewer needs to draw the spindle head and say whether it is touching anything.
#[derive(Clone, PartialEq)]
pub struct HeadView {
    pub machine: bicam::cam::Machine,
    pub things: Vec<bicam::cam::machine::Obstacle>,
    pub held: HashMap<u32, bicam::cam::machine::Held>,
    /// Z of the table.
    pub table: f64,
}

/// Draw the spindle nose and the head casting above a tool whose tip is at
/// `tip`, pointing straight up. Red where it is touching something or lower
/// than the Z axis goes. Returns what is wrong, to say beside it.
fn draw_head(painter: &egui::Painter, project: impl Fn(V3) -> Pos2, tip: V3, head: &HeadView, tool: u32, dark: bool) -> Option<String> {
    let m = &head.machine;
    let held = head.held.get(&tool).copied().unwrap_or(bicam::cam::machine::Held { gauge: m.tool_len.max(1.0), holder: None, known: false, tool_r: 0.0 });
    let nose = tip[2] + held.gauge;
    let touching = m.touching(tip, &held, &head.things);
    let too_low = nose < m.nose_range(head.table).0 - 1e-6;
    let wrong = touching.map(|(part, k)| format!("{} touching {}", part.name(), head.things[k].name)).or_else(|| too_low.then(|| "spindle below the bottom of its travel".to_string()));
    let steel = if wrong.is_some() { Color32::from_rgb(226, 62, 52) } else if dark { Color32::from_rgb(150, 158, 174) } else { Color32::from_rgb(96, 104, 122) };
    let line = Stroke::new(1.3_f32, steel);
    // the tool's own length up to the nose, in case the body drawn is shorter
    painter.line_segment([project(tip), project([tip[0], tip[1], nose])], Stroke::new(1.0_f32, steel.gamma_multiply(0.5)));
    // the nose: a short cylinder
    let r = m.nose_dia / 2.0;
    let ring = |z: f64| -> Vec<Pos2> { (0..=36).map(|k| k as f64 / 36.0 * std::f64::consts::TAU).map(|a| project([tip[0] + r * a.cos(), tip[1] + r * a.sin(), z])).collect() };
    let (low, high) = (ring(nose), ring(nose + m.nose_len));
    painter.add(Shape::convex_polygon(low[..36].to_vec(), steel.gamma_multiply(0.22), Stroke::NONE));
    for k in (0..36).step_by(6) {
        painter.line_segment([low[k], high[k]], line);
    }
    painter.add(Shape::line(low, line));
    painter.add(Shape::line(high, line));
    // the head casting above it
    let (lo, hi) = m.head_box(tip[0..2].try_into().unwrap_or([0.0, 0.0]));
    let (z0, z1) = (nose + m.nose_len, nose + m.nose_len + 0.8 * m.head[1].max(50.0));
    let c = |k: usize| project([if k & 1 == 0 { lo[0] } else { hi[0] }, if k & 2 == 0 { lo[1] } else { hi[1] }, if k & 4 == 0 { z0 } else { z1 }]);
    for f in [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]] {
        painter.add(Shape::convex_polygon(f.iter().map(|k| c(*k)).collect(), steel.gamma_multiply(0.07), Stroke::NONE));
    }
    for (a, b) in [(0, 1), (1, 3), (3, 2), (2, 0), (4, 5), (5, 7), (7, 6), (6, 4), (0, 4), (1, 5), (2, 6), (3, 7)] {
        painter.line_segment([c(a), c(b)], line);
    }
    // the column the head rides on, behind it, from the table up: faint, to place the head by
    let back = hi[1];
    let (c0, c1) = ([lo[0] + 0.1 * (hi[0] - lo[0]), back, head.table], [hi[0] - 0.1 * (hi[0] - lo[0]), back + 0.6 * m.head[1], z1.max(m.nose_range(head.table).1 + m.nose_len)]);
    let cc = |k: usize| project([if k & 1 == 0 { c0[0] } else { c1[0] }, if k & 2 == 0 { c0[1] } else { c1[1] }, if k & 4 == 0 { c0[2] } else { c1[2] }]);
    let faint = Stroke::new(1.0_f32, steel.gamma_multiply(0.45));
    for (a, b) in [(0, 1), (1, 3), (3, 2), (2, 0), (4, 5), (5, 7), (7, 6), (6, 4), (0, 4), (1, 5), (2, 6), (3, 7)] {
        painter.line_segment([cc(a), cc(b)], faint);
    }
    wrong
}

/// The same for a leaning tool: the nose and the head drawn round about the tool's axis,
/// which is how the check takes them when the tool is not upright.
fn draw_head_leaning(painter: &egui::Painter, project: impl Fn(V3) -> Pos2, tip: V3, axis: V3, head: &HeadView, tool: u32, dark: bool) -> Option<String> {
    let m = &head.machine;
    let held = head.held.get(&tool).copied().unwrap_or(bicam::cam::machine::Held { gauge: m.tool_len.max(1.0), holder: None, known: false, tool_r: 0.0 });
    let wrong = m.touching_tilted(tip, axis, &held, &head.things, None).map(|(part, k)| format!("{} touching {}", part.name(), k.map_or("the part".to_string(), |k| head.things[k].name.clone())));
    let steel = if wrong.is_some() { Color32::from_rgb(226, 62, 52) } else if dark { Color32::from_rgb(150, 158, 174) } else { Color32::from_rgb(96, 104, 122) };
    let line = Stroke::new(1.3_f32, steel);
    let helper = if axis[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
    let cross = |a: V3, b: V3| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let n = cross(axis, helper);
    let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-12);
    let e1 = [n[0] / l, n[1] / l, n[2] / l];
    let e2 = cross(axis, e1);
    let ring = |d: f64, r: f64| -> Vec<Pos2> {
        (0..=36).map(|k| k as f64 / 36.0 * std::f64::consts::TAU).map(|a| project([0, 1, 2].map(|i| tip[i] + axis[i] * d + r * (e1[i] * a.cos() + e2[i] * a.sin())))).collect()
    };
    painter.line_segment([project(tip), project([0, 1, 2].map(|i| tip[i] + axis[i] * held.gauge))], Stroke::new(1.0_f32, steel.gamma_multiply(0.5)));
    for (from, to, r) in [(held.gauge, held.gauge + m.nose_len, m.nose_dia / 2.0), (held.gauge + m.nose_len, held.gauge + m.nose_len + 0.8 * m.head[1].max(50.0), m.head[0] / 2.0)] {
        let (a, b) = (ring(from, r), ring(to, r));
        painter.add(Shape::convex_polygon(a[..36].to_vec(), steel.gamma_multiply(0.12), Stroke::NONE));
        for k in (0..36).step_by(6) {
            painter.line_segment([a[k], b[k]], line);
        }
        painter.add(Shape::line(a, line));
        painter.add(Shape::line(b, line));
    }
    wrong
}

/// Draw a rotating tool to scale: cutting end, shank and holder, as a shaded
/// solid standing on `tip` and pointing along the unit vector `axis`.
#[allow(clippy::too_many_arguments)]
fn draw_tool(painter: &egui::Painter, project: impl Fn(V3) -> Pos2, w: V3, light: [f32; 3], tip: V3, axis: V3, shape: ToolShape, body: &ToolBody) {
    const FLUTE: [f32; 3] = [226.0, 190.0, 88.0];
    const SHANK: [f32; 3] = [182.0, 186.0, 194.0];
    const HOLDER: [f32; 3] = [98.0, 102.0, 112.0];
    let r = (shape.diameter / 2.0).max(0.05);
    let flute = body.flute_len.max(0.5);
    // outline of the tool as (height above the tip, radius), with what each stretch is made of
    let mut outline: Vec<(f64, f64, [f32; 3])> = vec![(0.0, 0.0, FLUTE)];
    match shape.kind.like() {
        ToolKind::Ball => {
            for k in 1..=6 {
                let a = k as f64 / 6.0 * std::f64::consts::FRAC_PI_2;
                outline.push((r - r * a.cos(), r * a.sin(), FLUTE));
            }
        }
        k if k.pointed() => {
            let half = (shape.point_angle.clamp(40.0, 179.0) / 2.0).to_radians();
            outline.push(((r / half.tan()).min(flute), r, FLUTE));
        }
        _ => outline.push((0.0, r, FLUTE)),
    }
    // (a dovetail cutter narrows upwards from its foot, by its angle: 60 degrees where none is given. Before
    // 2026-12-18 it was drawn as a disc, like a T-slot cutter)
    let top = if shape.kind == ToolKind::Dovetail { (r - flute * (if shape.taper > 0.0 { shape.taper } else { 30.0 }).clamp(1.0, 80.0).to_radians().tan()).max(r * 0.15) } else { r };
    outline.push((flute, top, FLUTE));
    let [(shank_r, shank_at, shank_len), (holder_r, holder_at, holder_len)] = body.upper_parts();
    if shank_len > 0.0 {
        outline.push((shank_at, shank_r, SHANK));
        outline.push((shank_at + shank_len, shank_r, SHANK));
    }
    if holder_len > 0.0 {
        outline.push((holder_at, holder_r, HOLDER));
        outline.push((holder_at + holder_len, holder_r, HOLDER));
        outline.push((holder_at + holder_len, 0.0, HOLDER));
    } else {
        let top = outline.last().map(|o| o.0).unwrap_or(flute);
        outline.push((top, 0.0, SHANK));
    }
    // two directions square to the tool
    let helper = if axis[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
    let cross = |a: V3, b: V3| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let unit = |v: V3| {
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-12);
        [v[0] / n, v[1] / n, v[2] / n]
    };
    let e1 = unit(cross(axis, helper));
    let e2 = cross(axis, e1);
    const SIDES: usize = 24;
    let point = |h: f64, rad: f64, k: usize| -> (V3, V3) {
        let a = k as f64 / SIDES as f64 * std::f64::consts::TAU;
        let out = [e1[0] * a.cos() + e2[0] * a.sin(), e1[1] * a.cos() + e2[1] * a.sin(), e1[2] * a.cos() + e2[2] * a.sin()];
        ([tip[0] + axis[0] * h + out[0] * rad, tip[1] + axis[1] * h + out[1] * rad, tip[2] + axis[2] * h + out[2] * rad], out)
    };
    let mut faces: Vec<(f64, [Pos2; 4], Color32)> = Vec::new();
    for pair in outline.windows(2) {
        let ((h0, r0, _), (h1, r1, base)) = (pair[0], pair[1]);
        let (dh, dr) = (h1 - h0, r1 - r0);
        let len = (dh * dh + dr * dr).sqrt();
        if len < 1e-9 {
            continue;
        }
        // facing outwards along a wall, down under a step, up on a top
        let (n_axis, n_out) = (-dr / len, dh / len);
        for k in 0..SIDES {
            let (a0, o0) = point(h0, r0, k);
            let (a1, _) = point(h0, r0, k + 1);
            let (b0, _) = point(h1, r1, k);
            let (b1, o1) = point(h1, r1, k + 1);
            let out = unit([o0[0] + o1[0], o0[1] + o1[1], o0[2] + o1[2]]);
            let n = [axis[0] * n_axis + out[0] * n_out, axis[1] * n_axis + out[1] * n_out, axis[2] * n_axis + out[2] * n_out];
            if n[0] * w[0] + n[1] * w[1] + n[2] * w[2] <= 1e-6 {
                continue;
            }
            let depth = (a0[0] + b1[0]) * w[0] + (a0[1] + b1[1]) * w[1] + (a0[2] + b1[2]) * w[2];
            let lit = 0.45 + 0.55 * (n[0] as f32 * light[0] + n[1] as f32 * light[1] + n[2] as f32 * light[2]).max(0.0);
            faces.push((depth, [project(a0), project(a1), project(b1), project(b0)], shade(base, lit)));
        }
    }
    faces.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut mesh = egui::Mesh::default();
    for (_, pts, c) in faces {
        quad(&mut mesh, pts, c);
    }
    painter.add(Shape::mesh(mesh));
}

/// How a lathe's tool stands to the part, which is how it is drawn. A turning tool comes at the bar from the
/// side; a drill lies on the centre line; a boring bar lies along the spindle and reaches into the bore with its
/// insert turned outwards.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LatheTool {
    /// An outside turning or facing tool: an insert on a square bar standing away from the axis.
    Outside,
    /// An outside threading tool: the same bar with a pointed insert.
    OutsideThread,
    /// A grooving or parting blade, as wide as its cut.
    Blade,
    /// A drill, reamer or tap: a round tool on the centre line.
    Axial,
    /// A boring bar.
    Bar,
    /// A grooving tool for inside a bore: a blade on the side of a bar.
    BarBlade,
    /// A threading tool for inside a bore: a pointed insert on the side of a bar.
    BarThread,
}

impl LatheTool {
    /// Which of them a tool is, from its kind and from what the program calls it.
    pub fn of(shape: ToolShape, note: Option<&str>) -> Self {
        let note = note.unwrap_or("").to_ascii_uppercase();
        let words: Vec<&str> = note.split(|c: char| !c.is_ascii_alphanumeric()).filter(|w| !w.is_empty()).collect();
        let has = |p: &str| words.iter().any(|w| w.starts_with(p));
        let thread = (has("THREAD") || has("THD") || has("THRD")) && !has("MILL");
        match shape.kind.like() {
            ToolKind::Drill | ToolKind::Reamer | ToolKind::Tap => Self::Axial,
            ToolKind::BoringBar if has("GROOV") => Self::BarBlade,
            ToolKind::BoringBar if thread => Self::BarThread,
            ToolKind::BoringBar => Self::Bar,
            ToolKind::Groove => Self::Blade,
            _ if thread => Self::OutsideThread,
            _ => Self::Outside,
        }
    }

    /// The tool lies along the spindle, not across it.
    pub fn along_the_spindle(self) -> bool {
        matches!(self, Self::Axial | Self::Bar | Self::BarBlade | Self::BarThread)
    }
}

/// Which way a tool that lies along the spindle points, and how small a bore it works in, read from the run of
/// moves it makes about move `i`. A tool goes into the stock point first, so its body is on the side its first
/// cut along the spindle comes from. A tool that only cuts across (a groove in a bore) has its body on the side
/// it comes in from and goes back out to, which is where its moves reach past its cuts. Gives +1 where the body
/// is towards +Z (the usual: a tool in the turret, working on the front of the part), -1 where it is towards
/// the chuck (work on the back of the part), and +1 where nothing says; and the smallest radius it cuts at,
/// 0 where it cuts on the centre line or not at all.
pub fn lathe_run(segs: &[Segment], i: usize) -> (f64, f64) {
    const FAR: usize = 4000;
    const MOVED: f64 = 0.05;
    let Some(here) = segs.get(i) else { return (1.0, 0.0) };
    let same = |s: &Segment| s.tool == here.tool && s.mode == MODE_TURN;
    let mut first = i;
    while first > 0 && i - first < FAR && same(&segs[first - 1]) {
        first -= 1;
    }
    let mut last = i;
    while last + 1 < segs.len() && last - i < FAR && same(&segs[last + 1]) {
        last += 1;
    }
    let run = &segs[first..=last];
    let cuts = || run.iter().filter(|s| s.kind != MoveKind::Rapid);
    let bore = cuts().flat_map(|s| [s.from, s.to]).map(|p| (p[1] * p[1] + p[2] * p[2]).sqrt()).fold(f64::MAX, f64::min);
    let bore = if bore == f64::MAX { 0.0 } else { bore };
    if let Some(s) = cuts().find(|s| (s.to[0] - s.from[0]).abs() > MOVED) {
        return (if s.to[0] < s.from[0] { 1.0 } else { -1.0 }, bore);
    }
    // (no cut along the spindle: the moves between the cuts say where it came from. The first move of the run
    // is left out, since it comes from wherever the tool was changed)
    let (lo, hi) = cuts().fold((f64::MAX, f64::MIN), |(lo, hi), s| (lo.min(s.from[0]).min(s.to[0]), hi.max(s.from[0]).max(s.to[0])));
    let reach = |want: fn(f64, f64) -> f64, start: f64| run.iter().skip(1).filter(|s| s.kind == MoveKind::Rapid).flat_map(|s| [s.from[0], s.to[0]]).fold(start, want);
    let (below, above) = (reach(f64::min, f64::MAX), reach(f64::max, f64::MIN));
    let toward = if lo > hi || above > hi + MOVED { 1.0 } else if below < lo - MOVED { -1.0 } else { 1.0 };
    (toward, bore)
}

/// Draw a lathe's tool where its tip is. `out` points away from the spindle's axis on the tool's side of it,
/// `toward` is which way along the spindle a tool that lies along it has its body (see [`lathe_run`]), and
/// `bore` the smallest radius it cuts at, which a boring bar has to fit inside.
#[allow(clippy::too_many_arguments)]
fn draw_lathe_tool(painter: &egui::Painter, project: impl Fn(V3) -> Pos2, view: V3, tip: V3, out: V3, shape: ToolShape, body: &ToolBody, form: LatheTool, toward: f64, bore: f64) {
    let (insert, bar) = (Color32::from_rgb(226, 190, 88), Color32::from_rgb(120, 124, 134));
    let edge = Stroke::new(1.0_f32, Color32::from_rgb(60, 62, 70));
    if form == LatheTool::Axial {
        // round, on its own axis, which is the spindle's: drawn as the solid it is, from whichever side it is seen
        draw_tool(painter, &project, view, model_light(0.0), tip, [toward, 0.0, 0.0], shape, body);
        return;
    }
    if form.along_the_spindle() {
        // ---- a bar lying along the spindle, its insert reaching outwards at the front ----
        // (the size the program gives is the bar's; with none given, or one too big for the bore it works in,
        // a bar that fits three quarters of the bore)
        let mut dia = if shape.diameter > 3.01 { shape.diameter } else { 8.0 };
        if bore > 1.0 {
            dia = dia.min(bore * 1.5);
        }
        let dia = dia.clamp(1.5, 80.0);
        let at = |along: f64, away: f64| project([tip[0] + along * toward, tip[1] + out[1] * away, tip[2] + out[2] * away]);
        // the insert's point stands a little proud of the bar's side
        let centre = -(dia * 0.62);
        let front = if form == LatheTool::Bar { dia * 0.1 } else { -dia * 0.2 };
        let length = (dia * 5.0).clamp(25.0, 120.0);
        let round = ToolBody { flute_len: 0.5, shank_dia: dia, stickout: length, holder_dia: dia + 16.0, holder_len: 28.0, ..ToolBody::guess(ToolShape::new(dia, ToolKind::Flat)) };
        let start = [tip[0] + front * toward, tip[1] + out[1] * centre, tip[2] + out[2] * centre];
        draw_tool(painter, &project, view, model_light(0.0), start, [toward, 0.0, 0.0], ToolShape::new(dia, ToolKind::Flat), &round);
        let size = (dia * 0.45).clamp(2.0, 9.0);
        let points = match form {
            LatheTool::BarBlade => {
                let wide = 2.5_f64.min(dia * 0.5);
                vec![at(0.0, 0.0), at(wide, 0.0), at(wide, centre), at(0.0, centre)]
            }
            LatheTool::BarThread => vec![at(0.0, 0.0), at(size * 0.58, -size), at(-size * 0.58, -size)],
            _ => vec![at(0.0, 0.0), at(size * 0.95, -size * 0.3), at(size * 1.25, -size * 1.2), at(size * 0.3, -size * 0.9)],
        };
        painter.add(Shape::convex_polygon(points, insert, edge));
        return;
    }
    // ---- a tool that comes at the bar from the side: flat, in the plane through the spindle's axis ----
    // along the spindle (world X) and away from it
    let at = |along: f64, away: f64| project([tip[0] + along, tip[1] + out[1] * away, tip[2] + out[2] * away]);
    match form {
        LatheTool::Blade => {
            // a blade as wide as the groove it cuts
            let wdt = shape.diameter.max(0.5);
            painter.add(Shape::convex_polygon(vec![at(0.0, 0.0), at(wdt, 0.0), at(wdt, 22.0), at(0.0, 22.0)], insert, edge));
            painter.add(Shape::convex_polygon(vec![at(-2.0, 22.0), at(wdt + 10.0, 22.0), at(wdt + 10.0, 60.0), at(-2.0, 60.0)], bar, edge));
        }
        LatheTool::OutsideThread => {
            // the thread's own sixty degrees, point first
            painter.add(Shape::convex_polygon(vec![at(0.0, 0.0), at(5.2, 9.0), at(-5.2, 9.0)], insert, edge));
            painter.add(Shape::convex_polygon(vec![at(-6.5, 9.0), at(6.5, 9.0), at(6.5, 60.0), at(-6.5, 60.0)], bar, edge));
        }
        _ => {
            painter.add(Shape::convex_polygon(vec![at(0.0, 0.0), at(7.0, 3.0), at(9.0, 12.0), at(2.0, 9.0)], insert, edge));
            painter.add(Shape::convex_polygon(vec![at(1.0, 9.0), at(14.0, 9.0), at(14.0, 60.0), at(1.0, 60.0)], bar, edge));
        }
    }
}

/// Paint a turned bar as a solid of revolution about world X, optionally with
/// a quarter removed so holes can be seen. The faces are collected, sorted far
/// to near, and drawn in that order.
fn draw_lathe(painter: &egui::Painter, st: &LatheStock, project: impl Fn(V3) -> Pos2, w: V3, dark: bool, cutaway: bool, tint: bool) {
    use std::f64::consts::PI;
    const LIGHT: [f32; 3] = [-0.37, -0.48, 0.80];
    let uncut: [f32; 3] = if dark { [112.0, 126.0, 146.0] } else { [150.0, 164.0, 184.0] };
    let fresh: [f32; 3] = [214.0, 219.0, 226.0];
    let section: [f32; 3] = if dark { [150.0, 132.0, 96.0] } else { [196.0, 170.0, 120.0] };
    // angle 0 is straight up (world +Z), where the tool works; the cutaway
    // removes the quarter between there and the viewer's side
    let (phi_end, steps) = if cutaway { (1.5 * PI, 42) } else { (2.0 * PI, 56) };
    let at = |z: f64, r: f64, phi: f64| -> V3 { [z, r * phi.sin(), r * phi.cos()] };
    let wf = [w[0] as f32, w[1] as f32, w[2] as f32];
    let mut faces: Vec<(f32, [Pos2; 4], Color32)> = Vec::new();
    let mut face = |pts: [V3; 4], normal: [f32; 3], lit_normal: [f32; 3], base: [f32; 3]| {
        // faces turned away from the viewer are hidden by the solid itself
        if normal[0] * wf[0] + normal[1] * wf[1] + normal[2] * wf[2] <= 1e-4 {
            return;
        }
        let mut depth = 0.0;
        for p in &pts {
            depth += (p[0] * w[0] + p[1] * w[1] + p[2] * w[2]) as f32;
        }
        let k = 0.42 + 0.58 * (lit_normal[0] * LIGHT[0] + lit_normal[1] * LIGHT[1] + lit_normal[2] * LIGHT[2]).max(0.0);
        faces.push((depth, pts.map(&project), shade(base, k)));
    };
    let ring = |k: usize| k as f64 / steps as f64 * phi_end;
    let nz = st.nz;
    let cell = st.cell;
    // outer and inner radius of slice i; (0, 0) where nothing is left
    let slice = |i: usize| -> (f64, f64) {
        let (ro, ri) = (st.outer[i] as f64, (st.inner[i] as f64).min(st.outer[i] as f64));
        if ro - ri > 1e-6 { (ro, ri) } else { (0.0, 0.0) }
    };
    let small = cell * 2.5;

    // ---- surfaces of each run of identical slices -----------------------------
    let mut i = 0;
    while i < nz {
        let (ro, ri) = slice(i);
        let mut j = i + 1;
        while j < nz && slice(j) == (ro, ri) && (!tint || (st.by_outer[j], st.by_inner[j]) == (st.by_outer[i], st.by_inner[i])) {
            j += 1;
        }
        let (za, zb) = (st.z0 + i as f64 * cell, st.z0 + j as f64 * cell);
        if ro > 0.0 {
            // on a taper or radius each slice is its own run; lean the lighting with the slope
            let slope = {
                let prev = if i > 0 { slice(i - 1).0 } else { ro };
                let next = if j < nz { slice(j).0 } else { ro };
                if j - i == 1 && prev > 0.0 && next > 0.0 && (prev - ro).abs() < small && (next - ro).abs() < small {
                    (next - prev) / (2.0 * cell)
                } else {
                    0.0
                }
            };
            let len = (slope * slope + 1.0).sqrt();
            let base = if ro >= st.radius - 1e-4 { uncut } else { tinted(st.by_outer[i], fresh, tint) };
            let bore = tinted(st.by_inner[i], fresh, tint);
            for k in 0..steps {
                let (p1, p2) = (ring(k), ring(k + 1));
                let pm = (p1 + p2) / 2.0;
                let radial = [0.0, pm.sin() as f32, pm.cos() as f32];
                let lit = [(-slope / len) as f32, radial[1] / len as f32, radial[2] / len as f32];
                face([at(za, ro, p1), at(zb, ro, p1), at(zb, ro, p2), at(za, ro, p2)], radial, lit, base);
                if ri > 0.0 {
                    let inward = [0.0, -radial[1], -radial[2]];
                    face([at(za, ri, p1), at(zb, ri, p1), at(zb, ri, p2), at(za, ri, p2)], inward, inward, bore);
                }
            }
            if cutaway {
                // the two cut faces: one upright through the axis, one level with it
                face([at(za, ri, 0.0), at(zb, ri, 0.0), at(zb, ro, 0.0), at(za, ro, 0.0)], [0.0, -1.0, 0.0], [0.0, -1.0, 0.0], section);
                face([at(za, ri, phi_end), at(zb, ri, phi_end), at(zb, ro, phi_end), at(za, ro, phi_end)], [0.0, 0.0, 1.0], [0.0, 0.0, 1.0], section);
            }
        }
        i = j;
    }

    // ---- flat faces where neighbouring slices differ: shoulders, hole bottoms, ends
    for b in 0..=nz {
        let left = if b > 0 { slice(b - 1) } else { (0.0, 0.0) };
        let right = if b < nz { slice(b) } else { (0.0, 0.0) };
        if left == right {
            continue;
        }
        let z = st.z0 + b as f64 * cell;
        // material present on one side of the boundary and not on the other
        // each piece comes with the mark of the tool that cut the other side away
        let exposed = |a: (f64, f64), other: (f64, f64), o: Option<usize>| -> Vec<(f64, f64, u8)> {
            let (by_out, by_in) = o.map_or((0, 0), |o| (st.by_outer[o], st.by_inner[o]));
            let mut v = Vec::new();
            if a.0 <= 0.0 {
                return v;
            }
            if other.0 <= 0.0 {
                v.push((a.1, a.0, by_out));
                return v;
            }
            if other.1 > a.1 + 1e-9 {
                v.push((a.1, other.1.min(a.0), by_in));
            }
            if other.0 < a.0 - 1e-9 {
                v.push((other.0.max(a.1), a.0, by_out));
            }
            v
        };
        let (li, ri_) = (b.checked_sub(1), (b < nz).then_some(b));
        for (side, normal_x) in [(exposed(left, right, ri_), 1.0f32), (exposed(right, left, li), -1.0f32)] {
            for (lo, hi, by) in side {
                if hi - lo < 1e-9 {
                    continue;
                }
                let end_of_bar = b == 0 || (b == nz && hi >= st.radius - 1e-4 && lo <= 1e-9);
                let base = if end_of_bar { uncut } else { tinted(by, fresh, tint) };
                for k in 0..steps {
                    let (p1, p2) = (ring(k), ring(k + 1));
                    let pm = (p1 + p2) / 2.0;
                    // a step of a slice or two is part of a taper: shade it like the surface around it
                    let lit = if hi - lo < small { [0.0, pm.sin() as f32, pm.cos() as f32] } else { [normal_x, 0.0, 0.0] };
                    face([at(z, lo, p1), at(z, hi, p1), at(z, hi, p2), at(z, lo, p2)], [normal_x, 0.0, 0.0], lit, base);
                }
            }
        }
    }

    faces.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut mesh = egui::Mesh::default();
    for (_, pts, color) in faces {
        quad(&mut mesh, pts, color);
    }
    painter.add(Shape::mesh(mesh));
}

/// Paint a voxel stock. Cells are visited far to near along each axis, which
/// is an exact back-to-front order for a grid of cubes in a parallel view.
/// Each visible face is shaded by the direction of the surface around it
/// rather than its own axis, so curved shapes do not look faceted.
#[allow(clippy::too_many_arguments)]
fn draw_voxels(painter: &egui::Painter, vx: &VoxelStock, project: impl Fn(V3) -> Pos2, w: V3, dark: bool, light: [f32; 3], smooth: f32, tint: bool) {
    let uncut: [f32; 3] = if dark { [112.0, 126.0, 146.0] } else { [150.0, 164.0, 184.0] };
    let fresh: [f32; 3] = [214.0, 219.0, 226.0];
    let [nx, ny, nz] = vx.n;
    let cell = vx.cell;
    let o = vx.origin;
    let at = |i: i32, j: i32, k: i32| -> u8 {
        if i < 0 || j < 0 || k < 0 || i >= nx as i32 || j >= ny as i32 || k >= nz as i32 {
            EMPTY
        } else {
            vx.v[(k as usize * ny + j as usize) * nx + i as usize]
        }
    };
    // which side of each axis faces the viewer; 0 means edge-on
    let dir = [0, 1, 2].map(|a| if w[a] > 1e-6 { 1i32 } else if w[a] < -1e-6 { -1 } else { 0 });
    let order = |n: usize, d: i32| -> Vec<usize> {
        if d >= 0 { (0..n).collect() } else { (0..n).rev().collect() }
    };
    let (xs, ys, zs) = (order(nx, dir[0]), order(ny, dir[1]), order(nz, dir[2]));
    // the 8 corners of a cell, projected once per cell that has a face to draw
    // Edge smoothing: a slanted or curved surface is a staircase of cube
    // corners. Each corner is nudged towards where the surface really runs,
    // judged from how much of the eight cells meeting there is solid: a corner
    // sticking out moves in, a corner in a notch moves out, and the steps
    // flatten into the slope.
    let pull = smooth as f64 * 1.4 * cell;
    // returns the corner's screen position and how much of the open space around it was cut away
    let corner = |i: usize, j: usize, k: usize, c: usize| -> (Pos2, f32) {
        let (li, lj, lk) = ((i + (c & 1)) as i32, (j + ((c >> 1) & 1)) as i32, (k + ((c >> 2) & 1)) as i32);
        let mut p = [o[0] + li as f64 * cell, o[1] + lj as f64 * cell, o[2] + lk as f64 * cell];
        let mut cut_frac = -1.0f32;
        if pull > 0.0 {
            let (mut solid, mut g) = (0.0f64, [0.0f64; 3]);
            let (mut n_cut, mut n_open) = (0.0f32, 0.0f32);
            for dz in [-1i32, 0] {
                for dy in [-1i32, 0] {
                    for dx in [-1i32, 0] {
                        let state = at(li + dx, lj + dy, lk + dz);
                        if state != SOLID {
                            n_open += 1.0;
                            if state == CUT {
                                n_cut += 1.0;
                            }
                        }
                        if state == SOLID {
                            solid += 1.0;
                            g[0] += dx as f64 + 0.5;
                            g[1] += dy as f64 + 0.5;
                            g[2] += dz as f64 + 0.5;
                        }
                    }
                }
            }
            let len = (g[0] * g[0] + g[1] * g[1] + g[2] * g[2]).sqrt();
            if len > 1e-6 {
                // g points into the material; half solid means already on the surface
                let move_by = (0.5 - solid / 8.0) * pull / len;
                for a in 0..3 {
                    p[a] += g[a] * move_by;
                }
            }
            if n_open > 0.0 {
                cut_frac = n_cut / n_open;
            }
        }
        (project(p), cut_frac)
    };
    // corner numbers of the face on the high / low side of each axis
    const FACES: [[[usize; 4]; 2]; 3] = [
        [[1, 3, 7, 5], [0, 2, 6, 4]],
        [[2, 3, 7, 6], [0, 1, 5, 4]],
        [[4, 5, 7, 6], [0, 1, 3, 2]],
    ];
    let mut mesh = egui::Mesh::default();
    for &k in &zs {
        for &j in &ys {
            for &i in &xs {
                let (ii, jj, kk) = (i as i32, j as i32, k as i32);
                if at(ii, jj, kk) != SOLID {
                    continue;
                }
                let mut shade_k: Option<f32> = None;
                for a in 0..3 {
                    if dir[a] == 0 {
                        continue;
                    }
                    let mut nb = [ii, jj, kk];
                    nb[a] += dir[a];
                    let beyond = at(nb[0], nb[1], nb[2]);
                    if beyond == SOLID {
                        continue;
                    }
                    // one surface direction per cell, from the empty space around it
                    let k_light = *shade_k.get_or_insert_with(|| {
                        let (mut gx, mut gy, mut gz) = (0.0f32, 0.0f32, 0.0f32);
                        for dz in -2i32..=2 {
                            for dy in -2i32..=2 {
                                for dx in -2i32..=2 {
                                    if at(ii + dx, jj + dy, kk + dz) != SOLID {
                                        gx += dx as f32;
                                        gy += dy as f32;
                                        gz += dz as f32;
                                    }
                                }
                            }
                        }
                        let len = (gx * gx + gy * gy + gz * gz).sqrt();
                        if len < 1e-3 {
                            0.8
                        } else {
                            0.42 + 0.58 * ((gx * light[0] + gy * light[1] + gz * light[2]) / len).max(0.0)
                        }
                    });
                    // the colour of cut metal here: that of the tool that took the cell
                    // in front of this face, or failing that any cut cell beside it
                    let fresh = if !tint {
                        fresh
                    } else {
                        let mark = |p: [i32; 3]| if at(p[0], p[1], p[2]) == CUT { vx.by[(p[2] as usize * ny + p[1] as usize) * nx + p[0] as usize] } else { 0 };
                        let mut by = mark(nb);
                        if by == 0 {
                            for (dx, dy, dz) in [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)] {
                                by = mark([ii + dx, jj + dy, kk + dz]);
                                if by != 0 {
                                    break;
                                }
                            }
                        }
                        tinted(by, fresh, tint)
                    };
                    let base = if beyond == CUT { fresh } else { uncut };
                    let f = FACES[a][if dir[a] > 0 { 0 } else { 1 }];
                    let first = mesh.vertices.len() as u32;
                    for c in f {
                        let (pos, cut_frac) = corner(i, j, k, c);
                        // with smoothing on, colour blends from corner to corner
                        // instead of switching at cube faces
                        let col = if cut_frac < 0.0 {
                            base
                        } else {
                            [0, 1, 2].map(|q| uncut[q] + (fresh[q] - uncut[q]) * cut_frac)
                        };
                        mesh.colored_vertex(pos, shade(col, k_light));
                    }
                    mesh.add_triangle(first, first + 1, first + 2);
                    mesh.add_triangle(first, first + 2, first + 3);
                }
            }
        }
    }
    painter.add(Shape::mesh(mesh));
}

/// Where the light comes from on a model, the fixtures, the solid cut from the stock and the tool: up and to the
/// left, towards the viewer of the usual view. (A lathe's solid keeps a light of its own, the same: no setup turns
/// the view there)
const MODEL_LIGHT: [f64; 3] = [-0.37, -0.48, 0.80];

/// The light in a view turned about the vertical by `turn` radians to stay on the part (see
/// `Preview::view_turn`): it goes round with the view, so that the part keeps its shading as a setup turns it
/// about Z, with the solid shown or not, and it stays above, so that a part turned over is lit from above as it
/// lies.
fn model_light(turn: f64) -> [f32; 3] {
    let ((sin, cos), l) = (turn.sin_cos(), MODEL_LIGHT);
    [(cos * l[0] - sin * l[1]) as f32, (sin * l[0] + cos * l[1]) as f32, l[2] as f32]
}

/// How far a setup has turned the part about the vertical, in radians, counter-clockwise seen from above: its
/// Turned, read from how the part stands, `m` times where it was drawn. A line across the part as drawn that
/// still lies flat says it by where it points now: the part's own Y, or its X where its Y stands upright, as
/// it does with the front or the back of the part up. (`cam::Job::place` turns the part about the vertical
/// after bringing its side up, and each side is brought up about X or about Y, which leaves that line flat)
fn turned_about_z(m: &[[f64; 3]; 3]) -> f64 {
    let (x, y) = ([m[0][0], m[1][0]], [m[0][1], m[1][1]]);
    if y[0].hypot(y[1]) > 0.5 {
        (-y[0]).atan2(y[1])
    } else {
        x[1].atan2(x[0])
    }
}

/// Paint a triangle model as a shaded solid: faces turned away are left out,
/// the rest are drawn far to near. `w` points from the scene towards the viewer.
fn draw_model(painter: &egui::Painter, model: &bicam::cam::mesh::Mesh, project: impl Fn(V3) -> Pos2, w: V3, dark: bool, light: [f32; 3], tint: Option<[f32; 3]>) {
    // (the part in its grey; anything else, such as a fixture, in the colour it is given)
    let base: [f32; 3] = tint.unwrap_or(if dark { [203.0, 208.0, 217.0] } else { [176.0, 183.0, 196.0] });
    let wf = [w[0] as f32, w[1] as f32, w[2] as f32];
    // (depth, triangle, brightness)
    let mut faces: Vec<(f32, u32, f32)> = Vec::with_capacity(model.tris.len() / 2);
    for (k, t) in model.tris.iter().enumerate() {
        let (a, b) = ([t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]], [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]]);
        let mut n = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
        let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        if len < 1e-12 {
            continue;
        }
        n = [n[0] / len, n[1] / len, n[2] / len];
        // files do not always wind their triangles the same way round: shade either face
        let facing = n[0] * wf[0] + n[1] * wf[1] + n[2] * wf[2];
        if facing < 0.0 {
            n = [-n[0], -n[1], -n[2]];
        }
        let depth = (t[0][0] + t[1][0] + t[2][0]) * wf[0] + (t[0][1] + t[1][1] + t[2][1]) * wf[1] + (t[0][2] + t[1][2] + t[2][2]) * wf[2];
        let lit = 0.46 + 0.54 * (n[0] * light[0] + n[1] * light[1] + n[2] * light[2]).max(0.0);
        faces.push((depth, k as u32, lit));
    }
    faces.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut mesh = egui::Mesh::default();
    mesh.vertices.reserve(faces.len() * 3);
    mesh.indices.reserve(faces.len() * 3);
    for (_, k, lit) in faces {
        let t = &model.tris[k as usize];
        let c = shade(base, lit);
        let i = mesh.vertices.len() as u32;
        for p in t {
            mesh.colored_vertex(project([p[0] as f64, p[1] as f64, p[2] as f64]), c);
        }
        mesh.add_triangle(i, i + 1, i + 2);
    }
    painter.add(Shape::mesh(mesh));
}

impl Preview {
    /// Where a point of the job was on screen when the picture was last drawn.
    pub fn on_screen(&self, p: V3) -> Option<Pos2> {
        let (target, r, u, zoom, center) = self.seen_from?;
        let d = [p[0] - target[0], p[1] - target[1], p[2] - target[2]];
        let dot = |a: V3, b: V3| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        Some(Pos2::new(center.x + (dot(d, r) * zoom) as f32, center.y - (dot(d, u) * zoom) as f32))
    }
}

/// A tool of the CAM job, as the toolpaths with its number have it. A length or a holder of 0 is not known.
#[derive(Debug, Clone, PartialEq)]
pub struct JobTool {
    pub name: String,
    pub shape: ToolShape,
    pub flute_len: f64,
    pub stickout: f64,
    pub holder_dia: f64,
    pub holder_len: f64,
}

/// What was changed about one of the job's tools in the list of tools.
#[derive(Debug, Clone, PartialEq)]
pub enum ToolChange {
    /// Another tool altogether, from the library.
    Tool(LibraryTool),
    Diameter(f64),
    Kind(ToolKind),
    Flute(f64),
    Stickout(f64),
}

pub struct PreviewResponse {
    /// With a job's tools in the list: the number of the tool that was changed there, and how.
    pub tool_change: Option<(u32, ToolChange)>,
    /// Line of the segment the user clicked.
    pub clicked_line: Option<usize>,
    /// Line being executed by the simulation, when it is active.
    pub sim_line: Option<usize>,
    /// The outline of the drawing's wireframe the user clicked.
    pub clicked_wire: Option<usize>,
    /// While drawing with the mouse: where on the drawing's plane the pointer is, and where it clicked.
    pub hover_at: Option<[f64; 2]>,
    pub clicked_at: Option<[f64; 2]>,
    /// The triangle of the model that was clicked, when faces are being picked.
    pub clicked_face: Option<usize>,
    /// A corner (0), an edge (1) or the rim of a hole (2) of the model that was clicked, and the point it stands for.
    pub clicked_point: Option<([f64; 3], u8)>,
    /// A fixture read from a model file was clicked, while a zero may be put on one: which holding device it
    /// is, the point (a corner, 0; the middle of an edge, 1; the centre of a rim, 2; the middle of a face at
    /// its top, 3), and for a face the box round it.
    pub clicked_fixture: Option<(usize, [f64; 3], u8, Option<(V3, V3)>)>,
    /// A handle of a clamp was dragged: which clamp, which handle (0 its left side, 1 right, 2 front, 3 back,
    /// 4 its top, 5 the whole of it, 6 its underside), and how far in mm (along X and Y for the whole of it,
    /// otherwise the first number, along that handle's own direction).
    pub clamp_drag: Option<(usize, u8, [f64; 2])>,
    /// The two ends of the edge that was clicked, and whether it is straight.
    pub clicked_edge: Option<([f64; 3], [f64; 3], bool)>,
    /// The user asked for the tool library window.
    pub open_library: bool,
    /// The user switched "call the pallet at every tool" on or off.
    pub restate_pallets: Option<bool>,
}

struct Colors {
    bg: Color32,
    grid: Color32,
    grid_major: Color32,
    rapid: Color32,
    feed: Color32,
    arc: Color32,
    extrude: Color32,
    pending: Color32,
    selected: Color32,
    tool: Color32,
    text: Color32,
}

impl Colors {
    fn new(dark: bool) -> Self {
        if dark {
            Self {
                bg: Color32::from_rgb(15, 21, 26),
                grid: Color32::from_rgb(31, 40, 49),
                grid_major: Color32::from_rgb(50, 62, 75),
                rapid: Color32::from_rgb(198, 146, 72),
                feed: Color32::from_rgb(56, 204, 236),
                arc: Color32::from_rgb(64, 224, 200),
                extrude: Color32::from_rgb(255, 150, 60),
                pending: Color32::from_rgb(70, 74, 84),
                selected: Color32::from_rgb(255, 235, 90),
                tool: Color32::from_rgb(255, 80, 80),
                text: Color32::from_rgb(170, 175, 185),
            }
        } else {
            Self {
                bg: Color32::from_rgb(250, 250, 252),
                grid: Color32::from_rgb(230, 232, 236),
                grid_major: Color32::from_rgb(205, 208, 214),
                rapid: Color32::from_rgb(200, 150, 90),
                feed: Color32::from_rgb(20, 100, 220),
                arc: Color32::from_rgb(0, 150, 130),
                extrude: Color32::from_rgb(230, 110, 20),
                pending: Color32::from_rgb(200, 203, 210),
                selected: Color32::from_rgb(220, 30, 160),
                tool: Color32::from_rgb(220, 40, 40),
                text: Color32::from_rgb(80, 85, 95),
            }
        }
    }

    fn kind(&self, k: MoveKind) -> Color32 {
        match k {
            MoveKind::Rapid => self.rapid,
            MoveKind::Feed => self.feed,
            MoveKind::Arc => self.arc,
            MoveKind::Extrude => self.extrude,
        }
    }
}

/// Round up to 1, 2 or 5 times a power of ten.
fn nice_step(raw: f64) -> f64 {
    let raw = raw.max(1e-9);
    let mag = 10f64.powf(raw.log10().floor());
    let n = raw / mag;
    mag * if n <= 1.0 { 1.0 } else if n <= 2.0 { 2.0 } else if n <= 5.0 { 5.0 } else { 10.0 }
}

pub fn format_duration(secs: f64) -> String {
    let s = secs.round() as u64;
    if s >= 3600 {
        format!("{}h {:02}m {:02}s", s / 3600, s % 3600 / 60, s % 60)
    } else if s >= 60 {
        format!("{}m {:02}s", s / 60, s % 60)
    } else {
        format!("{:.1}s", secs)
    }
}

impl Preview {
    /// Moves the view as a 3D mouse pushes it, for `dt` seconds. `axes` are each from -1 to 1: right, back
    /// (towards you), down; tilt, roll, twist. The part is moved as if it were held: pushed right it goes right,
    /// pulled towards you it comes nearer, twisted it turns.
    pub fn nudge(&mut self, axes: [f64; 6], dt: f64, speed: f64, flip: [bool; 3]) {
        if axes.iter().all(|a| *a == 0.0) {
            return;
        }
        self.auto_fit = false;
        let sign = |on: bool| if on { -1.0 } else { 1.0 };
        let (r, u) = self.basis();
        // ---- across and up: 480 points a second at a full push ----
        let pan = 480.0 * speed * dt * sign(flip[0]);
        for i in 0..3 {
            self.target[i] += (-axes[0] * r[i] - axes[2] * u[i]) * pan / self.zoom;
        }
        // ---- nearer and further: doubling or halving about twice a second ----
        self.zoom = (self.zoom * (axes[1] * 1.6 * speed * dt * sign(flip[1])).exp()).clamp(1e-4, 1e5);
        // ---- turning: about two radians a second, in the 3D view ----
        if self.mode == ViewMode::Iso {
            let turn = 2.2 * speed * dt * sign(flip[2]);
            self.yaw -= axes[5] * turn;
            // the solid is a height field: it can only be looked at from above
            let lowest = if self.solid && !self.voxel_mode { 0.03 } else { -1.5708 };
            self.elev = (self.elev + axes[3] * turn).clamp(lowest, 1.5708);
        }
    }

    /// The view from above, or the 3D view if it is from above already.
    pub fn toggle_top(&mut self) {
        self.mode = if self.mode == ViewMode::Top { ViewMode::Iso } else { ViewMode::Top };
        self.fit_pending = true;
    }

    pub fn request_fit(&mut self) {
        self.fit_pending = true;
    }

    /// Bring a place to the middle of the view, as near or far as it now is.
    /// Opens the list of the program's tools under the viewer's row of buttons.
    pub fn open_tools(&mut self) {
        self.panel = Panel::Tools;
    }

    /// Whether the list of the program's tools is open.
    pub fn tools_open(&self) -> bool {
        self.panel == Panel::Tools
    }

    pub fn look_at(&mut self, p: V3) {
        self.target = p;
        self.auto_fit = false;
        self.fit_pending = false;
    }

    /// Screen-right and screen-up unit vectors in world space.
    /// The viewer's row of buttons as the Machinist layout has it: the views in one group, what is drawn in
    /// another, and whatever is wanted only now and then under More.
    fn viewer_bar(&mut self, ui: &mut Ui, a: &Analysis, rotary: bool) {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 8.0;
            segmented(ui, |ui| {
                for (m, label, tip) in [
                    (ViewMode::Iso, "3D", "Rotatable 3D view"),
                    (ViewMode::Top, "Top", "Looking down the Z axis"),
                    (ViewMode::Front, "Front", "Looking along the Y axis"),
                    (ViewMode::Side, "Side", "Looking along the X axis"),
                ] {
                    if ui.selectable_label(self.mode == m, label).on_hover_text(tip).clicked() && self.mode != m {
                        self.mode = m;
                        self.fit_pending = true;
                    }
                }
                if ui.selectable_label(false, "Fit to View").on_hover_text("Zoom to show everything (or double-click the view)").clicked() {
                    self.fit_pending = true;
                }
            });
            segmented(ui, |ui| {
                ui.toggle_value(&mut self.show_path, "Path").on_hover_text("Show the toolpath lines");
                ui.toggle_value(&mut self.show_rapids, "Rapids").on_hover_text("Include rapid moves in the toolpath");
                ui.toggle_value(&mut self.show_grid, "Grid").on_hover_text("Show the grid");
                ui.toggle_value(&mut self.show_tool, "Tool").on_hover_text("Draw the tool, shank and holder to scale during the simulation");
                if ui.toggle_value(&mut self.solid, "Solid").on_hover_text("Show the stock with the material the tool removes").changed() {
                    // the wireframe path shows through the solid, so start with it off
                    self.show_path = !self.solid;
                }
            });
            // ---- the program's list of tools, always in the row; the solid model's stock beside it ----
            let n = a.stats.tools.len().max(1);
            let mut panel_button = |ui: &mut Ui, panel: Panel, label: String, tip: &str| {
                let open = self.panel == panel;
                if ui.selectable_label(open, label).on_hover_text(tip).clicked() {
                    self.panel = if open { Panel::None } else { panel };
                }
            };
            panel_button(ui, Panel::Tools, format!("Tools ({})", n), TOOLS_TIP);
            if self.solid {
                panel_button(ui, Panel::Stock, "Stock".into(), "Size and quality of the solid model");
            }
            // ---- what is wanted only now and then ----
            let panel_name = match self.panel {
                Panel::Rotary => Some("Rotary"),
                _ => None,
            };
            ui.menu_button("More", |ui| {
                ui.set_min_width(210.0);
                let accent = crate::theme::Theme::new(ui.visuals().dark_mode).accent;
                if rotary {
                    ui.add(TickBox::new(&mut self.show_axis, "Axis", accent)).on_hover_text("Draw the tool's direction along the path");
                }
                if self.machine.is_some() {
                    ui.add(TickBox::new(&mut self.show_machine, "Machine", accent)).on_hover_text("Show the machine's table and the space its travel covers, and its spindle head above the tool while the simulation runs");
                }
                if self.stock_box.is_some() {
                    ui.add(TickBox::new(&mut self.show_stock, "Stock outline", accent)).on_hover_text("Show the outline of the stock the job is cut from, and whatever is holding it");
                }
                if self.wires.is_some() {
                    ui.add(TickBox::new(&mut self.show_wires, "Wireframe", accent)).on_hover_text("Show the drawing's lines, arcs and circles in the view");
                }
                if self.model.is_some() {
                    ui.add(TickBox::new(&mut self.show_model, "Model", accent)).on_hover_text("Show the 3D model the job was made from. With Solid on, the cut stock is shown in its place");
                    if self.show_model {
                        let name = ["Shaded", "Edges", "Wire"][self.model_style.min(2) as usize];
                        if ui.button(format!("Model drawn: {}", name)).on_hover_text("How the model is drawn. Click to change: Shaded, Edges (shaded with its edges drawn), Wire (its edges only, seen through)").clicked() {
                            self.model_style = (self.model_style + 1) % 3;
                        }
                    }
                }
                if self.solid {
                    ui.separator();
                    ui.weak("The solid model");
                    ui.add(TickBox::new(&mut self.tool_colors, "Tool colours", accent))
                        .on_hover_text("Colour each cut surface by the tool that made it, in the tool's colour on the timeline below. Off: all cut metal is the same bright grey");
                    if self.model.is_some() {
                        ui.add(TickBox::new(&mut self.compare, "Compare", accent)).on_hover_text("Colour the cut stock by how far it is from the model: green where it is right, blue where material is left, red where it is cut too deep");
                        if self.compare {
                            ui.add(egui::DragValue::new(&mut self.compare_tol).range(0.01..=2.0).speed(0.01).max_decimals(2).prefix("within ").suffix(" mm")).on_hover_text("How close to the model counts as right");
                        }
                    }
                    // the turned bar is drawn as a true revolved shape and has no steps to smooth
                    if !a.stats.lathe || a.stats.live_tooling {
                        ui.horizontal(|ui| {
                            ui.label("Smooth");
                            smooth_slider(ui, &mut self.smooth);
                        });
                    }
                }
                if rotary {
                    ui.separator();
                    let open = self.panel == Panel::Rotary;
                    if ui.selectable_label(open, "Rotary...").on_hover_text("How moves with rotary axes are drawn").clicked() {
                        self.panel = if open { Panel::None } else { Panel::Rotary };
                        ui.close_menu();
                    }
                }
            })
            .response
            .on_hover_text("The machine, the stock's outline, the solid model's settings, and whatever else is wanted only now and then");
            // (a panel opened from More is closed from here, without going back into the menu)
            if let Some(name) = panel_name {
                if ui.selectable_label(true, format!("{} \u{00D7}", name)).on_hover_text("Close this panel").clicked() {
                    self.panel = Panel::None;
                }
            }
            // what kind of program this is, at the far end
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let axes: Vec<&str> = ["A", "B", "C"].into_iter().zip(a.stats.rotary_used).filter(|(_, u)| *u).map(|(n, _)| n).collect();
                let kind = if a.stats.lathe && a.stats.live_tooling {
                    if a.stats.y_axis { "Mill-turn, C and Y".to_string() } else { "Mill-turn, C axis".to_string() }
                } else if a.stats.lathe {
                    if a.stats.sliding { "Lathe, sliding headstock (Z+ feeds the bar out)".to_string() } else { "Lathe".to_string() }
                } else if rotary {
                    format!("{}-axis ({}){}", 3 + axes.len(), axes.join(" "), if a.stats.tcp { ", TCP" } else { "" })
                } else {
                    String::new()
                };
                ui.weak(kind);
            });
        });
    }

    /// The view cube's faces that are towards the viewer and where each is on the screen, and how the view is
    /// turned and tilted, in radians: for the walk-through's tests.
    #[allow(dead_code)]
    pub fn looking(&self) -> (Vec<(&'static str, Pos2)>, f64, f64) {
        (self.cube_faces.clone(), self.yaw, self.elev)
    }

    /// The rapids and the holders that went into the solid, and the cm3 taken off it, as far as it is cut: for
    /// the walk-through's tests.
    pub fn solid_says(&self) -> Option<(usize, usize, f64)> {
        // (cut by a tool that reaches under an overhang, it is kept as a true solid: see `voxel_mode`)
        if let Some(v) = self.vox.as_ref().filter(|_| self.solid && self.voxel_mode && self.lathe.is_none()) {
            return Some((v.rapid_hits, v.holder_hits, v.removed_volume() / 1000.0));
        }
        // (a turned bar has a solid of its own, which has no holder to run into anything)
        self.stock.as_ref().map(|s| (s.rapid_hits, s.holder_hits, s.removed_volume() / 1000.0)).or_else(|| self.lathe.as_ref().filter(|_| self.solid).map(|s| (s.rapid_hits, 0, s.removed_volume() / 1000.0)))
    }

    /// Which way is up on the screen, in the axes of what is shown: for the walk-through's tests.
    #[allow(dead_code)]
    pub fn up_on_screen(&self) -> V3 {
        self.basis().1
    }

    /// Where the simulated tool is on the screen, as last drawn: for the walk-through's tests.
    #[allow(dead_code)]
    pub fn tool_on_screen(&self) -> Option<Pos2> {
        self.sim_pos.and_then(|p| self.on_screen(p))
    }

    fn basis(&self) -> (V3, V3) {
        match self.mode {
            ViewMode::Top => ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            ViewMode::Front => ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            ViewMode::Side => ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
            ViewMode::Iso => {
                // the setup is looked at as it stands on the machine, Z up and the tool above it, whichever side
                // of the part it has up; and the view goes round with the part as the setup turns it about the
                // vertical: see `scene`. (The solid kept as a height field can be looked at no other way up, and
                // any way round; and two setups cut from the bottom do not come up one the right way up and the
                // other with its vise and tool underneath)
                let (sy, cy) = (self.yaw + self.view_turn()).sin_cos();
                let (se, ce) = self.elev.sin_cos();
                ([cy, sy, 0.0], [-sy * se, cy * se, ce])
            }
        }
    }

    /// How far the 3D view is turned about the vertical, in radians, to stay on the part as the setup turns it
    /// about Z: the part stays still on the screen, and the axes are what is seen to move. With the solid shown
    /// as without, so that showing it leaves the view where it is.
    fn view_turn(&self) -> f64 {
        self.scene.map_or(0.0, |s| turned_about_z(&s.0))
    }

    /// Where the light comes from on all that is drawn, in the view as it is: see `model_light`. (The views from
    /// above, the front and the side look along the axes, and the light stays over them)
    fn light(&self) -> [f32; 3] {
        model_light(if self.mode == ViewMode::Iso { self.view_turn() } else { 0.0 })
    }

    fn fit(&mut self, bounds: Option<(V3, V3)>, rect: Rect) {
        let (lo, hi) = bounds.unwrap_or(([-50.0; 3], [50.0; 3]));
        self.target = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0];
        let (r, u) = self.basis();
        let (mut w, mut h) = (0.0f64, 0.0f64);
        for i in 0..8 {
            let c = [
                if i & 1 == 0 { lo[0] } else { hi[0] },
                if i & 2 == 0 { lo[1] } else { hi[1] },
                if i & 4 == 0 { lo[2] } else { hi[2] },
            ];
            let d = [c[0] - self.target[0], c[1] - self.target[1], c[2] - self.target[2]];
            w = w.max(dot(d, r).abs());
            h = h.max(dot(d, u).abs());
        }
        let zx = rect.width() as f64 * 0.45 / w.max(1e-6);
        let zy = rect.height() as f64 * 0.45 / h.max(1e-6);
        self.zoom = zx.min(zy).clamp(1e-4, 1e5);
        if w < 1e-6 && h < 1e-6 {
            self.zoom = 4.0;
        }
        self.fit_zoom = self.zoom;
    }

    /// The program's timeline: when each move begins and how long it takes, and when it and whatever wait
    /// follows it are over. `waits` are the times the program stands still (a dwell, a pallet exchange): how
    /// many moves had been made when each began, and for how long. They are part of the run time, so they
    /// are part of the timeline: the tool stands where it is until one is over.
    fn rebuild_cum(&mut self, segs: &[Segment], rev: u64, waits: &[(usize, f64)]) {
        if self.cum_rev == rev && self.cum.len() == segs.len() {
            return;
        }
        self.cum_rev = rev;
        self.cum.clear();
        self.cum.reserve(segs.len());
        self.moving.clear();
        self.moving.reserve(segs.len());
        self.tool_spans.clear();
        self.pallet_marks.clear();
        let mut t = 0.0;
        let mut next_wait = 0;
        for (k, s) in segs.iter().enumerate() {
            // (a wait before this move is the end of the one before it: before the first, the start of it)
            let mut held = 0.0;
            while next_wait < waits.len() && waits[next_wait].0 <= k {
                held += waits[next_wait].1.max(0.0);
                next_wait += 1;
            }
            if let Some(end) = self.cum.last_mut() {
                *end += held;
            }
            if let Some(span) = self.tool_spans.last_mut().filter(|_| k > 0) {
                span.2 += held;
            }
            t += held;
            let start = t;
            if self.pallet_marks.last().map_or(true, |m| m.1 != s.pallet) {
                self.pallet_marks.push((start, s.pallet));
            }
            // moves with no usable feed still need to take *some* time to animate
            let takes = if s.time > 0.0 { s.time } else { s.length() / 1000.0 * 60.0 + 1e-6 };
            t += takes;
            self.moving.push((start, takes));
            self.cum.push(t);
            match self.tool_spans.last_mut() {
                Some(span) if span.0 == s.tool => span.2 = t,
                _ => self.tool_spans.push((s.tool, start, t)),
            }
        }
        // (and those after the last move)
        let after: f64 = waits[next_wait..].iter().map(|w| w.1.max(0.0)).sum();
        if let (Some(end), true) = (self.cum.last_mut(), after > 0.0) {
            *end += after;
            t += after;
            if let Some(span) = self.tool_spans.last_mut() {
                span.2 = t;
            }
        }
        self.sim_t = self.sim_t.min(t);
    }

    /// Carry the toolpath onto the part: every position is turned by the
    /// rotary angles in force there, about the rotary centre. Moves that
    /// rotate are split into short pieces, because they are curves on the part.
    fn build_display(&mut self, a: &Analysis, key: u64, wrap: bool) {
        if !wrap {
            self.disp.clear();
            self.disp_key = 0;
            return;
        }
        if self.disp_key == key && !self.disp.is_empty() {
            return;
        }
        self.disp_key = key;
        self.disp.clear();
        self.disp_at.clear();
        let pv = self.pivot;
        let carry = |p: V3, r: [f64; 3]| -> V3 {
            let q = rot_apply(r, [p[0] - pv[0], p[1] - pv[1], p[2] - pv[2]]);
            [q[0] + pv[0], q[1] + pv[1], q[2] + pv[2]]
        };
        for s in &a.segments {
            self.disp_at.push(self.disp.len());
            let (r0, r1) = (s.rot_from.map(f64::from), s.rot_to.map(f64::from));
            let swing = (0..3).map(|i| (r1[i] - r0[i]).abs()).fold(0.0, f64::max);
            let n = ((swing / 3.0).ceil() as usize).clamp(1, 240);
            let mut prev_p = carry(s.from, r0);
            let mut prev_r = r0;
            for k in 1..=n {
                let t = k as f64 / n as f64;
                let mut p = [0.0; 3];
                let mut r = [0.0; 3];
                for i in 0..3 {
                    p[i] = s.from[i] + (s.to[i] - s.from[i]) * t;
                    r[i] = r0[i] + (r1[i] - r0[i]) * t;
                }
                let q = carry(p, r);
                self.disp.push(Segment {
                    from: prev_p,
                    to: q,
                    time: s.time / n as f64,
                    rot_from: prev_r.map(|v| v as f32),
                    rot_to: r.map(|v| v as f32),
                    ..*s
                });
                prev_p = q;
                prev_r = r;
            }
        }
    }

    /// Bring the turned bar up to `desired` segments cut, within a time budget.
    /// Returns false while there is still cutting to do.
    fn update_lathe(&mut self, segs: &[Segment], rev: u64, desired: usize, back_face: Option<f64>) -> bool {
        use std::hash::{Hash, Hasher};
        let mut hsh = std::collections::hash_map::DefaultHasher::new();
        rev.hash(&mut hsh);
        self.lathe_dia.to_bits().hash(&mut hsh);
        self.bar_hint.map(f64::to_bits).hash(&mut hsh);
        self.detail.hash(&mut hsh);
        let mut seen: Vec<u32> = Vec::new();
        for s in segs {
            if !seen.contains(&s.tool) {
                seen.push(s.tool);
                let t = self.tool_for(s.tool);
                t.diameter.to_bits().hash(&mut hsh);
                t.kind.hash(&mut hsh);
            }
        }
        let key = hsh.finish();
        if self.lathe.is_none() || self.lathe_key != key || desired < self.lathe_applied {
            // segments are laid out as [z, 0, radius]
            let cutting = || segs.iter().filter(|s| s.kind != MoveKind::Rapid);
            let z_min = cutting().map(|s| s.to[0].min(s.from[0])).fold(f64::MAX, f64::min);
            let z_max = cutting().map(|s| s.to[0]).fold(f64::MIN, f64::max);
            let r_max = cutting().map(|s| s.to[2].abs()).fold(0.0, f64::max);
            let (z_min, z_max) = if z_min > z_max { (-50.0, 0.0) } else { (z_min, z_max) };
            let radius = if self.lathe_dia > 0.0 {
                self.lathe_dia / 2.0
            } else {
                // what the program says the bar is, else the largest radius it cuts at
                self.bar_hint.map(|d| d / 2.0).unwrap_or(r_max).max(1.0)
            };
            // some bar left in the chuck, and a little to face off the front
            let grip = ((z_max - z_min) * 0.15).max(5.0);
            self.lathe = Some(LatheStock::new(z_min - grip, z_max + 0.5, radius, self.detail.max(100)));
            self.lathe_key = key;
            self.lathe_applied = 0;
        }
        let first_cut = segs.iter().position(|s| s.kind != MoveKind::Rapid).unwrap_or(segs.len());
        let st = self.lathe.as_mut().unwrap();
        let started = std::time::Instant::now();
        let desired = desired.min(segs.len());
        while self.lathe_applied < desired {
            let sg = &segs[self.lathe_applied];
            // the start position is unknown, so the first approach is not a crash
            let from_unknown = sg.kind == MoveKind::Rapid && self.lathe_applied < first_cut;
            if !from_unknown {
                let how = LatheCut::for_tool(tool_lookup(&self.tools, &self.tool_hints, sg.tool));
                st.paint = paint_of(sg.tool);
                // (a move made with the part at the sub-spindle is cut from behind the part)
                st.cut_at((sg.from[2], sg.from[0]), (sg.to[2], sg.to[0]), how, sg.kind == MoveKind::Rapid, back_face.filter(|_| sg.back));
            }
            self.lathe_applied += 1;
            if self.lathe_applied % 32 == 0 && started.elapsed().as_millis() > 12 {
                break;
            }
        }
        self.lathe_applied >= desired
    }

    /// Bring the voxel stock up to `desired` display segments cut, within a
    /// time budget. Returns false while there is still cutting to do.
    fn update_voxels(&mut self, segs: &[Segment], rev: u64, desired: usize, axis_of: impl Fn([f32; 3]) -> V3, lathe: bool, back_face: Option<f64>) -> bool {
        use std::hash::{Hash, Hasher};
        let mut hsh = std::collections::hash_map::DefaultHasher::new();
        rev.hash(&mut hsh);
        self.wcs_filter.hash(&mut hsh);
        self.pallet_filter.hash(&mut hsh);
        self.vox_shape.hash(&mut hsh);
        self.vox_allowance.to_bits().hash(&mut hsh);
        if lathe {
            self.lathe_dia.to_bits().hash(&mut hsh);
            self.bar_hint.map(f64::to_bits).hash(&mut hsh);
        }
        self.vox_detail.hash(&mut hsh);
        if let Some((lo, hi)) = self.stock_box {
            for v in lo.iter().chain(hi.iter()) {
                v.to_bits().hash(&mut hsh);
            }
        }
        if let Some((c, r)) = self.stock_round {
            for v in [c[0], c[1], r] {
                v.to_bits().hash(&mut hsh);
            }
        }
        let mut seen: Vec<u32> = Vec::new();
        let mut max_r: f64 = 0.5;
        for s in segs {
            if !seen.contains(&s.tool) {
                seen.push(s.tool);
                let t = self.tool_for(s.tool);
                t.diameter.to_bits().hash(&mut hsh);
                t.kind.hash(&mut hsh);
                t.point_angle.to_bits().hash(&mut hsh);
                if let Some(b) = self.bodies.get(&s.tool) {
                    for v in [b.flute_len, b.shank_dia, b.stickout, b.holder_dia, b.holder_len] {
                        v.to_bits().hash(&mut hsh);
                    }
                    b.measured.hash(&mut hsh);
                }
                max_r = max_r.max(t.diameter / 2.0);
            }
        }
        let key = hsh.finish();
        if self.vox.is_none() || self.vox_key != key || desired < self.vox_applied {
            let shown = |s: &&Segment| {
                !matches!(self.wcs_filter, Some(w) if s.wcs != w) && !matches!(self.pallet_filter, Some(p) if s.pallet != p) && s.kind != MoveKind::Rapid
            };
            // where the tool tip ends up while cutting
            let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
            for s in segs.iter().filter(shown) {
                for i in 0..3 {
                    lo[i] = lo[i].min(s.to[i]);
                    hi[i] = hi[i].max(s.to[i]);
                }
            }
            if lo[0] > hi[0] {
                (lo, hi) = ([-25.0; 3], [25.0; 3]);
            }
            let allow = self.vox_allowance;
            let rotaries: Vec<usize> = (0..3).filter(|i| segs.iter().any(|s| s.rot_to[*i] != s.rot_from[*i] || s.rot_to[*i] != 0.0)).collect();
            let shape = match self.vox_shape {
                0 if rotaries.len() == 1 => 2 + rotaries[0],
                // a tilting table with a C platter usually carries a round part
                0 if rotaries.contains(&2) => 4,
                0 => 1,
                k => k,
            };
            let pv = self.pivot;
            let bar = (shape >= 2).then(|| {
                let axis = shape - 2;
                let (p, q) = [(1, 2), (0, 2), (0, 1)][axis];
                // the bar is as big as the furthest cutting position from its axis
                let radius = segs
                    .iter()
                    .filter(shown)
                    .map(|s| ((s.to[p] - pv[p]).powi(2) + (s.to[q] - pv[q]).powi(2)).sqrt())
                    .fold(0.0, f64::max)
                    + allow;
                (axis, [pv[p], pv[q]], radius.max(1.0))
            });
            // on a lathe the stock is the bar itself, lying along X
            let bar = if lathe {
                let turned = segs
                    .iter()
                    .filter(|s| s.kind != MoveKind::Rapid && s.mode == MODE_TURN)
                    .map(|s| (s.to[1] * s.to[1] + s.to[2] * s.to[2]).sqrt())
                    .fold(0.0, f64::max);
                let radius = if self.lathe_dia > 0.0 { self.lathe_dia / 2.0 } else { self.bar_hint.map(|d| d / 2.0).unwrap_or(turned) };
                Some((0, [0.0, 0.0], radius.max(1.0)))
            } else {
                bar
            };
            let (mut min, mut max) = (lo, hi);
            match bar {
                Some((_, _, radius)) if lathe => {
                    // some bar left in the chuck, and a little to face off the front
                    let grip = ((hi[0] - lo[0]) * 0.15).max(5.0);
                    (min, max) = ([lo[0] - grip, -radius, -radius], [hi[0] + 0.5, radius, radius]);
                }
                Some((axis, c, radius)) => {
                    let (p, q) = [(1, 2), (0, 2), (0, 1)][axis];
                    min[axis] -= max_r + allow;
                    max[axis] += max_r + allow;
                    (min[p], max[p]) = (c[0] - radius, c[0] + radius);
                    (min[q], max[q]) = (c[1] - radius, c[1] + radius);
                }
                None => {
                    for i in 0..3 {
                        min[i] -= max_r + allow;
                        max[i] += allow + if i < 2 { max_r } else { 0.0 };
                    }
                }
            }
            // a CAM job says what it is cut from: use that, not a stock guessed from the path
            let (min, max, bar) = match self.stock_box {
                Some((slo, shi)) if !lathe => (slo, shi, self.stock_round.map(|(c, r)| (2, c, r))),
                _ => (min, max, bar),
            };
            self.vox = Some(VoxelStock::new(min, max, self.vox_detail, bar));
            self.vox_key = key;
            self.vox_applied = 0;
            self.vox_hit_line = None;
            self.holder_hit_line = None;
        }
        let first_cut = segs.iter().position(|s| s.kind != MoveKind::Rapid).unwrap_or(segs.len());
        let vx = self.vox.as_mut().unwrap();
        let started = std::time::Instant::now();
        let desired = desired.min(segs.len());
        while self.vox_applied < desired {
            let sg = &segs[self.vox_applied];
            let shown = !matches!(self.wcs_filter, Some(w) if sg.wcs != w) && !matches!(self.pallet_filter, Some(p) if sg.pallet != p);
            // where the tool starts is unknown (taken as the origin, which is often
            // inside the stock), so the approach before the first cut is not a crash
            let from_unknown = sg.kind == MoveKind::Rapid && self.vox_applied < first_cut;
            if shown && sg.kind != MoveKind::Extrude && !from_unknown {
                let tool = tool_lookup(&self.tools, &self.tool_hints, sg.tool);
                let body = self.bodies.get(&sg.tool).copied().unwrap_or_else(|| ToolBody::guess(tool));
                let (before, before_holder) = (vx.rapid_hits, vx.holder_hits);
                vx.paint = paint_of(sg.tool);
                cut_voxels(vx, sg.from, sg.to, axis_of(sg.rot_from), axis_of(sg.rot_to), sg.mode, tool, &body, sg.kind == MoveKind::Rapid, back_face.filter(|_| sg.back));
                // a move drawn in many pieces is one collision, not many
                if vx.holder_hits > before_holder {
                    if self.holder_hit_line == Some(sg.line) {
                        vx.holder_hits = before_holder;
                    } else {
                        self.holder_hit_line = Some(sg.line);
                    }
                }
                if vx.rapid_hits > before {
                    if self.vox_hit_line == Some(sg.line) {
                        vx.rapid_hits = before;
                    } else {
                        self.vox_hit_line = Some(sg.line);
                    }
                }
            }
            self.vox_applied += 1;
            if started.elapsed().as_millis() > 14 {
                break;
            }
        }
        self.vox_applied >= desired
    }

    /// Take the tools from the job, when there is one to take them from, and go back to the viewer's own when
    /// there no longer is.
    fn take_job_tools(&mut self, library: &[LibraryTool]) {
        let Some(job) = &self.job_tools else {
            if let Some(own) = self.own_tools.take() {
                (self.tools, self.bodies, self.lib_pick) = own;
                self.matched_rev = u64::MAX;
            }
            return;
        };
        if self.own_tools.is_none() {
            self.own_tools = Some((std::mem::take(&mut self.tools), std::mem::take(&mut self.bodies), std::mem::take(&mut self.lib_pick)));
        }
        self.tools.clear();
        self.bodies.clear();
        self.lib_pick.clear();
        for (t, tool) in job {
            let mut shape = tool.shape;
            // the library's tool it is: by name if it still has that tool's size and kind, else one like it
            let lib = library.iter().find(|l| l.name == tool.name && l.matches(shape)).or_else(|| library.iter().find(|l| l.matches(shape)));
            // (the angle of the tip is not kept in the job: it is the library tool's, or what the name says)
            if let Some(angle) = lib.map(|l| l.shape).or(self.tool_hints.get(t).copied()).filter(|s| s.kind == shape.kind).map(|s| s.point_angle) {
                shape.point_angle = angle;
            }
            let known = [tool.flute_len, tool.stickout, tool.holder_dia, tool.holder_len];
            if lib.is_some() || known.iter().any(|v| *v > 0.0) {
                let mut body = lib.map_or_else(|| ToolBody::guess(shape), |l| l.body);
                for (to, v) in [&mut body.flute_len, &mut body.stickout, &mut body.holder_dia, &mut body.holder_len].into_iter().zip(known) {
                    if v > 0.0 {
                        *to = v;
                    }
                }
                body.stickout = body.stickout.max(body.flute_len);
                body.measured |= tool.stickout > 0.0;
                self.bodies.insert(*t, body);
            }
            if let Some(l) = lib {
                self.lib_pick.insert(*t, l.name.clone());
            }
            self.tools.insert(*t, shape);
        }
    }

    pub(crate) fn tool_for(&self, t: u32) -> ToolShape {
        tool_lookup(&self.tools, &self.tool_hints, t)
    }

    /// How many of the moves a program begins with are made before it is known how high the tool is. In a CAM job
    /// the stock stands above Z0, where the first rapid starts from in this picture, and the machine really comes
    /// from above, so those are no crash. In the CAM layout that is the approach as far as the first cut; where
    /// the program is gone through with the job's stock, it is as far as the rapid that first says a height, which
    /// is looked at only where it ends.
    fn unsure_until(&self, segs: &[Segment]) -> usize {
        if self.cad_grid {
            // (one more: the move before the count's end is the one looked at where it ends, and that is the cut)
            segs.iter().position(|s| s.kind != MoveKind::Rapid).map_or(segs.len(), |k| k + 1)
        } else if self.stock_box.is_some() {
            segs.iter().position(|s| s.kind != MoveKind::Rapid || (s.to[2] - s.from[2]).abs() > 1e-9).map_or(segs.len(), |k| k + 1)
        } else {
            0
        }
    }

    /// Bring the stock up to `desired` segments cut, within a time budget.
    /// Returns false while there is still cutting to do.
    fn update_stock(&mut self, a: &Analysis, rev: u64, desired: usize) -> bool {
        use std::hash::{Hash, Hasher};
        let segs = &a.segments;
        let mut used: Vec<u32> = a.stats.tools.clone();
        if used.is_empty() {
            used.push(0);
        }
        let mut hsh = std::collections::hash_map::DefaultHasher::new();
        rev.hash(&mut hsh);
        self.wcs_filter.hash(&mut hsh);
        self.pallet_filter.hash(&mut hsh);
        self.stock_top.to_bits().hash(&mut hsh);
        self.detail.hash(&mut hsh);
        if let Some((lo, hi)) = self.stock_box {
            for v in lo.iter().chain(hi.iter()) {
                v.to_bits().hash(&mut hsh);
            }
        }
        if let Some((c, r)) = self.stock_round {
            for v in [c[0], c[1], r] {
                v.to_bits().hash(&mut hsh);
            }
        }
        let mut max_d: f64 = 1.0;
        for t in &used {
            let s = self.tool_for(*t);
            s.diameter.to_bits().hash(&mut hsh);
            s.kind.hash(&mut hsh);
            s.point_angle.to_bits().hash(&mut hsh);
            if let Some(b) = self.bodies.get(t) {
                for v in [b.flute_len, b.shank_dia, b.stickout, b.holder_dia, b.holder_len] {
                    v.to_bits().hash(&mut hsh);
                }
                b.measured.hash(&mut hsh);
            }
            max_d = max_d.max(s.diameter);
        }
        let key = hsh.finish();
        if self.stock.is_none() || self.stock_key != key || desired < self.applied {
            let (lo, hi) = self.view_cut_bounds.or(self.view_bounds).unwrap_or(([0.0; 3], [50.0; 3]));
            let m = max_d / 2.0 + 2.0;
            let top = self.stock_top;
            let bottom = lo[2].min(top - 1.0) - 1.0;
            self.stock = Some(match self.stock_box {
                // the stock the job says it is cut from, not one guessed from the path
                Some((slo, shi)) => {
                    let mut st = Stock::new([slo[0], slo[1]], [shi[0], shi[1]], shi[2], slo[2].min(shi[2] - 0.01), self.detail);
                    if let Some((c, r)) = self.stock_round {
                        st.make_round(c, r);
                    }
                    st
                }
                None => Stock::new([lo[0] - m, lo[1] - m], [hi[0] + m, hi[1] + m], top, bottom, self.detail),
            });
            self.stock_key = key;
            self.applied = 0;
            self.holder_hit_line = None;
            if self.auto_fit {
                self.fit_pending = true;
            }
        }
        let unsure = self.unsure_until(segs);
        let st = self.stock.as_mut().unwrap();
        let started = std::time::Instant::now();
        let desired = desired.min(segs.len());
        while self.applied < desired {
            let sg = &segs[self.applied];
            let shown = !matches!(self.wcs_filter, Some(w) if sg.wcs != w) && !matches!(self.pallet_filter, Some(p) if sg.pallet != p);
            let from_unknown = sg.kind == MoveKind::Rapid && self.applied + 1 < unsure;
            let from = if self.applied + 1 == unsure && sg.kind == MoveKind::Rapid { sg.to } else { sg.from };
            if let Some(kerf) = self.wire_kerf {
                // a wire cuts from top to bottom wherever it is fed; between cuts it is not there at all.
                // The slot is drawn at least a cell and a half wide, or it would not show
                if sg.kind != MoveKind::Rapid && shown {
                    let tool = ToolShape::new(kerf.max(1.6 * st.cell), ToolKind::Flat);
                    st.paint = paint_of(sg.tool);
                    let low = st.bottom;
                    st.cut([sg.from[0], sg.from[1], low], [sg.to[0], sg.to[1], low], tool, false);
                }
            } else if sg.kind != MoveKind::Extrude && shown && !from_unknown {
                let tool = tool_lookup(&self.tools, &self.tool_hints, sg.tool);
                st.paint = paint_of(sg.tool);
                st.cut(from, sg.to, tool, sg.kind == MoveKind::Rapid);
                let body = self.bodies.get(&sg.tool).copied().unwrap_or_else(|| ToolBody::guess(tool));
                let before_holder = st.holder_hits;
                st.cut_body(from, sg.to, &body);
                if st.holder_hits > before_holder {
                    if self.holder_hit_line == Some(sg.line) {
                        st.holder_hits = before_holder;
                    } else {
                        self.holder_hit_line = Some(sg.line);
                    }
                }
            }
            self.applied += 1;
            // keep the interface responsive on long programs
            if self.applied % 64 == 0 && started.elapsed().as_millis() > 12 {
                break;
            }
        }
        self.applied >= desired
    }

    fn total(&self) -> f64 {
        self.cum.last().copied().unwrap_or(0.0)
    }

    pub fn ui(&mut self, ui: &mut Ui, a: &Analysis, rev: u64, cursor_line: usize, dark: bool, library: &mut Vec<LibraryTool>, pallets_restated: bool) -> PreviewResponse {
        let mut col = Colors::new(dark);
        if self.cad_grid {
            // the slate of a CAD modelling view, with a grid that barely shows on it
            if dark {
                col.bg = Color32::from_rgb(46, 52, 64);
                col.grid = Color32::from_rgb(53, 59, 71);
                col.grid_major = Color32::from_rgb(76, 83, 96);
            } else {
                col.bg = Color32::from_rgb(232, 235, 240);
                col.grid = Color32::from_rgb(221, 225, 232);
                col.grid_major = Color32::from_rgb(198, 203, 213);
            }
        }
        // ---- rotary axes: decide the frame the path is drawn in ---------------------
        let rotary = a.stats.rotary_used.iter().any(|b| *b);
        let wrap = rotary
            && match self.rotary_view {
                RotaryView::Auto => !a.stats.tcp,
                RotaryView::Part => true,
                RotaryView::Machine => false,
            };
        // the tool leans with the rotary axes whenever the path is in the part's frame
        let tilt = rotary && (wrap || (a.stats.tcp && self.rotary_view != RotaryView::Machine));
        self.part_frame = wrap;
        let rev = {
            use std::hash::{Hash, Hasher};
            let mut h = std::collections::hash_map::DefaultHasher::new();
            rev.hash(&mut h);
            wrap.hash(&mut h);
            if wrap {
                for v in self.pivot {
                    v.to_bits().hash(&mut h);
                }
            }
            h.finish()
        };
        self.build_display(a, rev, wrap);
        // taken out so the rest of this function can borrow it alongside `self`
        let disp = std::mem::take(&mut self.disp);
        let segs: &[Segment] = if wrap { &disp } else { &a.segments };
        let axis_of = move |rot: [f32; 3]| -> V3 {
            if tilt {
                rot_apply(rot.map(f64::from), [0.0, 0.0, 1.0])
            } else {
                [0.0, 0.0, 1.0]
            }
        };
        // (a program carried onto a turning part is drawn in more pieces than it has moves: each wait is put
        // where the piece its move begins at is)
        let waits: Vec<(usize, f64)> = if wrap { a.stats.waits.iter().map(|w| (self.disp_at.get(w.0).copied().unwrap_or(disp.len()), w.1)).collect() } else { a.stats.waits.clone() };
        self.rebuild_cum(segs, rev, &waits);
        let mut resp = PreviewResponse { tool_change: None, clicked_line: None, clicked_wire: None, hover_at: None, clicked_at: None, clicked_face: None, clicked_point: None, clicked_fixture: None, clamp_drag: None, clicked_edge: None, sim_line: None, open_library: false, restate_pallets: None };
        // tools the program describes that are in the library take their measurements from it
        self.take_job_tools(library);
        if self.matched_rev != rev && self.job_tools.is_none() {
            self.matched_rev = rev;
            for t in &a.stats.tools {
                if self.tools.contains_key(t) || self.lib_pick.contains_key(t) {
                    continue;
                }
                if let Some(hint) = self.tool_hints.get(t) {
                    if let Some(lib) = library.iter().find(|l| l.matches(*hint)) {
                        self.bodies.insert(*t, lib.body);
                        self.lib_pick.insert(*t, lib.name.clone());
                    }
                }
            }
        }

        // ---- work offsets: one tab each, found from the program ------------------
        let used = &a.stats.wcs_used;
        if matches!(self.wcs_filter, Some(w) if !used.contains(&w)) {
            self.wcs_filter = None;
        }
        // (the tabs themselves are drawn just above the picture, further down)
        if matches!(self.pallet_filter, Some(p) if !a.stats.pallets_used.contains(&p)) {
            self.pallet_filter = None;
        }
        let filter = self.wcs_filter;
        let pallet = self.pallet_filter;
        let hidden = move |s: &Segment| matches!(filter, Some(w) if s.wcs != w) || matches!(pallet, Some(p) if s.pallet != p);
        // extents of what is being shown
        if self.view_key != (rev, filter, pallet) {
            self.view_key = (rev, filter, pallet);
            // one filter or the other means working the extents out from the moves
            let filter = filter.or(pallet);
            match filter {
                None if !wrap => {
                    self.view_bounds = a.stats.bounds;
                    self.view_cut_bounds = a.stats.cut_bounds;
                }
                _ => {
                    let (mut all, mut cut): (Option<(V3, V3)>, Option<(V3, V3)>) = (None, None);
                    let grow = |b: &mut Option<(V3, V3)>, p: V3| match b {
                        None => *b = Some((p, p)),
                        Some((lo, hi)) => {
                            for i in 0..3 {
                                lo[i] = lo[i].min(p[i]);
                                hi[i] = hi[i].max(p[i]);
                            }
                        }
                    };
                    for sg in segs.iter().filter(|s| !hidden(s)) {
                        grow(&mut all, sg.from);
                        grow(&mut all, sg.to);
                        if sg.kind != MoveKind::Rapid {
                            grow(&mut cut, sg.from);
                            grow(&mut cut, sg.to);
                        }
                    }
                    self.view_bounds = all;
                    self.view_cut_bounds = cut;
                }
            }
        }

        // ---- toolbar ---------------------------------------------------------
        // One row of everyday controls. Settings that are only needed now and
        // then live in panels that open underneath, one at a time.
        // (the list of tools stays open without the solid model: the tool drawn in the simulation is taken from it too)
        if !self.solid && self.panel == Panel::Stock {
            self.panel = Panel::None;
        }
        if !rotary && self.panel == Panel::Rotary {
            self.panel = Panel::None;
        }
        if !self.cad_grid {
            self.viewer_bar(ui, a, rotary);
        } else {
        // (on to a second line where it does not fit: a row that is too long would push the whole view out with it,
        // in behind the panel beside it)
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            for (m, label, tip) in [
                (ViewMode::Iso, "3D", "Rotatable 3D view"),
                (ViewMode::Top, "Top", "Looking down the Z axis"),
                (ViewMode::Front, "Front", "Looking along the Y axis"),
                (ViewMode::Side, "Side", "Looking along the X axis"),
            ] {
                if ui.selectable_label(self.mode == m, label).on_hover_text(tip).clicked() && self.mode != m {
                    self.mode = m;
                    self.fit_pending = true;
                }
            }
            if ui.button("Fit").on_hover_text("Zoom to show everything (or double-click the view)").clicked() {
                self.fit_pending = true;
            }
            ui.separator();
            ui.toggle_value(&mut self.show_path, "Path").on_hover_text("Show the toolpath lines");
            ui.toggle_value(&mut self.show_rapids, "Rapids").on_hover_text("Include rapid moves in the toolpath");
            ui.toggle_value(&mut self.show_grid, "Grid").on_hover_text("Show the grid");
            if rotary {
                ui.toggle_value(&mut self.show_axis, "Axis").on_hover_text("Draw the tool's direction along the path");
            }
            ui.toggle_value(&mut self.show_tool, "Tool").on_hover_text("Draw the tool, shank and holder to scale during the simulation");
            if self.machine.is_some() {
                ui.toggle_value(&mut self.show_machine, "Machine").on_hover_text("Show the machine's table and the space its travel covers, and its spindle head above the tool while the simulation runs");
            }
            if self.stock_box.is_some() {
                ui.toggle_value(&mut self.show_stock, "Stock outline").on_hover_text("Show the outline of the stock the job is cut from, and whatever is holding it");
            }
            if self.wires.is_some() {
                ui.toggle_value(&mut self.show_wires, "Wireframe").on_hover_text("Show the drawing's lines, arcs and circles in the view. Click one to pick it for the selected toolpath");
            }
            if self.model.is_some() {
                ui.toggle_value(&mut self.show_model, "Model").on_hover_text("Show the 3D model the job was made from. With Solid on, the cut stock is shown in its place");
                if self.show_model {
                    let name = ["Shaded", "Edges", "Wire"][self.model_style.min(2) as usize];
                    if ui.button(name).on_hover_text("How the model is drawn. Click to change: Shaded, Edges (shaded with its edges drawn), Wire (its edges only, seen through)").clicked() {
                        self.model_style = (self.model_style + 1) % 3;
                    }
                }
            }
            ui.separator();
            if ui
                .toggle_value(&mut self.solid, "Solid")
                .on_hover_text("Show the stock with the material the tool removes")
                .changed()
            {
                // the wireframe path shows through the solid, so start with it off
                self.show_path = !self.solid;
            }
            let mut panel_button = |ui: &mut Ui, panel: Panel, label: String, tip: &str| {
                let open = self.panel == panel;
                if ui.selectable_label(open, label).on_hover_text(tip).clicked() {
                    self.panel = if open { Panel::None } else { panel };
                }
            };
            // the turned bar is drawn as a true revolved shape and has no steps to smooth
            if self.solid {
                ui.toggle_value(&mut self.tool_colors, "Tool colours")
                    .on_hover_text("Colour each cut surface by the tool that made it, in the tool's colour on the timeline below. Off: all cut metal is the same bright grey");
            }
            if self.solid && self.model.is_some() {
                ui.toggle_value(&mut self.compare, "Compare").on_hover_text("Colour the cut stock by how far it is from the model: green where it is right, blue where material is left, red where it is cut too deep");
                if self.compare {
                    ui.add(egui::DragValue::new(&mut self.compare_tol).range(0.01..=2.0).speed(0.01).max_decimals(2).prefix("within ").suffix(" mm")).on_hover_text("How close to the model counts as right");
                }
            }
            if self.solid && (!a.stats.lathe || a.stats.live_tooling) {
                // (the slider stays beside its name)
                if ui.available_width() < 210.0 {
                    ui.end_row();
                }
                ui.label("Smooth");
                smooth_slider(ui, &mut self.smooth);
            }
            if self.solid {
                panel_button(ui, Panel::Stock, "Stock".into(), "Size and quality of the solid model");
            }
            // the program's list of tools is always in the row, with or without the solid model
            let n = a.stats.tools.len().max(1);
            panel_button(ui, Panel::Tools, format!("Tools ({})", n), TOOLS_TIP);
            if rotary {
                panel_button(ui, Panel::Rotary, "Rotary".into(), "How moves with rotary axes are drawn");
            }
            // what kind of program this is, at the far end
            let axes: Vec<&str> = ["A", "B", "C"].into_iter().zip(a.stats.rotary_used).filter(|(_, u)| *u).map(|(n, _)| n).collect();
            let kind = if a.stats.lathe && a.stats.live_tooling {
                if a.stats.y_axis { "Mill-turn, C and Y".to_string() } else { "Mill-turn, C axis".to_string() }
            } else if a.stats.lathe {
                if a.stats.sliding { "Lathe, sliding headstock (Z+ feeds the bar out)".to_string() } else { "Lathe".to_string() }
            } else if rotary {
                format!("{}-axis ({}){}", 3 + axes.len(), axes.join(" "), if a.stats.tcp { ", TCP" } else { "" })
            } else {
                String::new()
            };
            if !kind.is_empty() {
                let font = egui::TextStyle::Body.resolve(ui.style());
                let wide = ui.fonts(|f| f.layout_no_wrap(kind.clone(), font, egui::Color32::WHITE).size().x);
                // (no room for it at the end of this line: it has the next)
                if ui.available_width() < wide + 8.0 {
                    ui.end_row();
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.weak(kind));
            }
        });
        }

        // ---- the open panel ------------------------------------------------------
        let panel_frame = egui::Frame::group(ui.style()).inner_margin(egui::Margin::symmetric(8.0, 6.0));
        match self.panel {
            Panel::None => {}
            Panel::Stock => {
                panel_frame.show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    egui::Grid::new("stock_panel").num_columns(6).spacing([10.0, 6.0]).show(ui, |ui| {
                        let live = a.stats.lathe && a.stats.live_tooling;
                        if a.stats.lathe {
                            ui.label("Bar diameter");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut self.lathe_dia).range(0.0..=2000.0).speed(0.2).max_decimals(2).suffix(" mm"))
                                    .on_hover_text("Diameter of the uncut bar. 0 takes it from a comment such as (50MM DIA BAR), or else the largest diameter the program cuts at");
                                if self.lathe_dia == 0.0 {
                                    ui.weak("auto");
                                }
                            });
                            if !live {
                                ui.label("Cutaway");
                                ui.checkbox(&mut self.lathe_cutaway, "").on_hover_text("Remove a quarter of the picture to show drilled and bored holes");
                            }
                        } else if rotary {
                            ui.label("Shape");
                            egui::ComboBox::from_id_salt("vox_shape")
                                .selected_text(["Auto", "Block", "Bar along X", "Bar along Y", "Bar along Z"][self.vox_shape.min(4)])
                                .show_ui(ui, |ui| {
                                    for (k, name) in ["Auto", "Block", "Bar along X", "Bar along Y", "Bar along Z"].iter().enumerate() {
                                        ui.selectable_value(&mut self.vox_shape, k, *name);
                                    }
                                })
                                .response
                                .on_hover_text("Shape of the uncut stock. Auto picks a round bar along the rotary axis (along Z when there is a C axis), otherwise a block");
                            ui.label("Allowance");
                            ui.add(egui::DragValue::new(&mut self.vox_allowance).range(0.0..=100.0).speed(0.05).max_decimals(2).suffix(" mm"))
                                .on_hover_text("Material left outside the deepest cutting moves. The program does not say how big the stock is, so set this to match");
                        } else if self.stock_box.is_some() && !self.cad_grid {
                            ui.weak("The stock of the CAM job").on_hover_text("This program is posted from a CAM job, so it is cut out of the stock the job has. Change it under Stock in the CAM layout");
                        } else {
                            ui.label("Top at Z");
                            ui.add(egui::DragValue::new(&mut self.stock_top).speed(0.1).max_decimals(3).suffix(" mm"))
                                .on_hover_text("Height of the uncut stock surface");
                        }
                        // the turned-bar model has its own, cheap, detail; the cube model its own, costly, one
                        let cubes = live || (rotary && !a.stats.lathe) || (self.voxel_mode && !a.stats.lathe);
                        ui.label("Detail");
                        if cubes {
                            ui.add(egui::DragValue::new(&mut self.vox_detail).range(40..=320).speed(1.0))
                                .on_hover_text("Cells along the longest side of the stock. Higher is sharper and much slower");
                        } else {
                            ui.add(egui::DragValue::new(&mut self.detail).range(40..=1000).speed(4.0))
                                .on_hover_text("Cells along the longer side of the stock. Higher is sharper and slower");
                        }
                        ui.end_row();
                    });
                });
            }
            Panel::Tools => {
                panel_frame.show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    let lathe = a.stats.lathe;
                    let live = a.stats.live_tooling;
                    let list: Vec<u32> = if a.stats.tools.is_empty() { vec![0] } else { a.stats.tools.clone() };
                    let total = self.total();
                    ui.horizontal(|ui| {
                        ui.weak(if self.job_tools.is_some() {
                            "The job's tools. A change made here is made in every toolpath with that tool number."
                        } else {
                            "Pick a library tool for a tool number to use its real measurements, including the holder."
                        });
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.button("Tool library...").on_hover_text("See, edit and add to the tools you keep").clicked() {
                                resp.open_library = true;
                            }
                        });
                    });
                    // room for the heading and nine tools before the table scrolls (and sideways where it is wider than the view)
                    let row_h = ui.spacing().interact_size.y + 4.0;
                    egui::ScrollArea::both().max_height(row_h * 10.6).auto_shrink([false, true]).show(ui, |ui| {
                        egui::Grid::new("tools_panel").num_columns(11).striped(true).spacing([14.0, 4.0]).show(ui, |ui| {
                            for head in ["Tool", "Description", "Library tool", "Size", "Type", "Tip angle", "Flute", "Stick-out", "In use", "", ""] {
                                ui.weak(head);
                            }
                            ui.end_row();
                            for t in list {
                                let mut shape = self.tool_for(t);
                                let before = shape;
                                // (one of the job's tools: what is changed is handed back for the job to change)
                                let of_job = self.job_tools.as_ref().is_some_and(|j| j.contains_key(&t));
                                // the tool's colour on the timeline; clicking goes to where it starts work
                                let start = self.tool_spans.iter().find(|s| s.0 == t).map(|s| s.1);
                                let used: f64 = self.tool_spans.iter().filter(|s| s.0 == t).map(|s| s.2 - s.1).sum();
                                ui.horizontal(|ui| {
                                    let (dot, _) = ui.allocate_exact_size(Vec2::splat(10.0), Sense::hover());
                                    ui.painter().rect_filled(dot, 2.0, tool_color(t));
                                    let name = ui
                                        .add(egui::Button::new(egui::RichText::new(format!("T{}", t)).strong()).frame(false))
                                        .on_hover_text("Jump the simulation to where this tool starts");
                                    if let (true, Some(at)) = (name.clicked(), start) {
                                        self.sim_t = (at + total * 1e-6).min(total);
                                        self.playing = false;
                                    }
                                });
                                match self.tool_notes.get(&t) {
                                    Some(note) => {
                                        // long CAM descriptions are cut short, with the whole text on hover
                                        let short: String = if note.chars().count() > 34 { note.chars().take(33).chain("…".chars()).collect() } else { note.clone() };
                                        ui.label(short).on_hover_text(note);
                                    }
                                    None => {
                                        ui.weak("not described");
                                    }
                                }
                                // take everything about this tool from a library entry
                                let picked = self.lib_pick.get(&t).cloned();
                                let mut choose: Option<Option<usize>> = None;
                                egui::ComboBox::from_id_salt(("tool_lib", t))
                                    .selected_text(picked.clone().unwrap_or_else(|| "-".into()))
                                    .width(150.0)
                                    .show_ui(ui, |ui| {
                                        if !of_job && ui.selectable_label(picked.is_none(), "- (not from the library)").clicked() {
                                            choose = Some(None);
                                        }
                                        for (k, lib) in library.iter().enumerate() {
                                            if ui.selectable_label(picked.as_deref() == Some(lib.name.as_str()), &lib.name).clicked() {
                                                choose = Some(Some(k));
                                            }
                                        }
                                    })
                                    .response
                                    .on_hover_text("Use a tool from the library: its size, type, flute length, shank and holder");
                                match choose {
                                    Some(Some(k)) if of_job => resp.tool_change = Some((t, ToolChange::Tool(library[k].clone()))),
                                    Some(Some(k)) => {
                                        shape = library[k].shape;
                                        self.bodies.insert(t, library[k].body);
                                        self.lib_pick.insert(t, library[k].name.clone());
                                    }
                                    Some(None) => {
                                        self.lib_pick.remove(&t);
                                        self.bodies.remove(&t);
                                    }
                                    None => {}
                                }
                                let mut body = self.bodies.get(&t).copied().unwrap_or_else(|| ToolBody::guess(shape));
                                let body_before = body;
                                // a fixed turning tool has no size that matters here
                                let sized = !lathe || live || matches!(shape.kind, ToolKind::Drill | ToolKind::Reamer | ToolKind::Tap | ToolKind::Groove);
                                if sized {
                                    ui.add(egui::DragValue::new(&mut shape.diameter).range(0.1..=200.0).speed(0.1).max_decimals(3).suffix(" mm"))
                                        .on_hover_text(if lathe { "Drill or mill diameter, or the width of a groove blade" } else { "Tool diameter" });
                                } else {
                                    ui.label("");
                                }
                                let label = |k: ToolKind| match k {
                                    ToolKind::Flat if lathe && live => "turning / mill",
                                    ToolKind::Flat if lathe => "turning tool",
                                    other => other.name(),
                                };
                                let kinds: &[ToolKind] = if lathe { &[ToolKind::Flat, ToolKind::Groove, ToolKind::BoringBar, ToolKind::Drill, ToolKind::TurnTool, ToolKind::FaceGroove, ToolKind::ThreadTool, ToolKind::Knurl, ToolKind::LiveAxial, ToolKind::LiveRadial] } else { &ToolKind::ALL };
                                egui::ComboBox::from_id_salt(("tool_kind", t))
                                    .selected_text(label(shape.kind))
                                    .width(110.0)
                                    .show_ui(ui, |ui| {
                                        for k in kinds {
                                            ui.selectable_value(&mut shape.kind, *k, label(*k));
                                        }
                                    })
                                    .response
                                    .on_hover_text(if lathe {
                                        "Turning and groove tools cut the outside, boring bars the inside, drills open a hole on the centre line"
                                    } else {
                                        "Drills and chamfer mills cut with a pointed tip; the others cut a plain cylinder of this diameter"
                                    });
                                if shape.kind.pointed() && of_job {
                                    ui.label(format!("{}°", shape.point_angle)).on_hover_text("Angle across the tip: the library tool's. Change it in the tool library");
                                } else if shape.kind.pointed() && !lathe {
                                    ui.add(egui::DragValue::new(&mut shape.point_angle).range(60.0..=180.0).speed(1.0).suffix("°"))
                                        .on_hover_text("Angle across the tip (a 45 degree chamfer mill is 90)");
                                } else {
                                    ui.label("");
                                }
                                // how far the flutes go, and how far the tool hangs out of its holder
                                if sized {
                                    ui.add(egui::DragValue::new(&mut body.flute_len).range(0.5..=400.0).speed(0.2).max_decimals(1).suffix(" mm"))
                                        .on_hover_text("Length of the cutting part. Deeper than this and the shank is in the cut");
                                    ui.add(egui::DragValue::new(&mut body.stickout).range(1.0..=600.0).speed(0.2).max_decimals(1).suffix(" mm"))
                                        .on_hover_text("From the tip to the face of the holder. Typing a value here turns on the shank and holder collision check for this tool");
                                } else {
                                    ui.label("");
                                    ui.label("");
                                }
                                if body != body_before && of_job {
                                    resp.tool_change = Some((t, if body.flute_len != body_before.flute_len { ToolChange::Flute(body.flute_len) } else { ToolChange::Stickout(body.stickout) }));
                                } else if body != body_before {
                                    body.stickout = body.stickout.max(body.flute_len);
                                    // typed in, so trusted for collision checking
                                    body.measured = true;
                                    self.bodies.insert(t, body);
                                }
                                ui.monospace(if used > 0.0 { format_duration(used) } else { String::new() });
                                // where the values came from, a way back, and a way to keep them
                                ui.horizontal(|ui| {
                                    if !self.lib_pick.contains_key(&t)
                                        && ui.small_button("+ Library").on_hover_text("Add this tool, as set here, to the tool library").clicked()
                                    {
                                        let name = self.job_tools.as_ref().and_then(|j| j.get(&t)).map(|j| j.name.clone()).or_else(|| self.tool_notes.get(&t).cloned()).unwrap_or_else(|| format!("{} mm {}", shape.diameter, shape.kind.name()));
                                        let mut kept = body;
                                        kept.measured = true;
                                        library.push(LibraryTool { name: name.clone(), shape, body: kept });
                                        self.bodies.insert(t, kept);
                                        self.lib_pick.insert(t, name);
                                    }
                                });
                                if of_job {
                                    ui.weak("from the job").on_hover_text("The size and kind set in the toolpaths with this tool number");
                                } else if self.tools.contains_key(&t) || self.bodies.contains_key(&t) {
                                    if ui.small_button("Reset").on_hover_text("Go back to what the program says about this tool").clicked() {
                                        self.tools.remove(&t);
                                        self.bodies.remove(&t);
                                        self.lib_pick.remove(&t);
                                        ui.end_row();
                                        continue;
                                    }
                                } else if self.tool_hints.contains_key(&t) {
                                    ui.weak("from program").on_hover_text("Read from the tool list in the program's comments");
                                } else {
                                    ui.label(egui::RichText::new("assumed").color(col.tool))
                                        .on_hover_text("Nothing about this tool was found in the program's comments, so a default is used. Set its size and type here");
                                }
                                ui.end_row();
                                if of_job {
                                    if shape.kind != before.kind {
                                        resp.tool_change = Some((t, ToolChange::Kind(shape.kind)));
                                    } else if shape.diameter != before.diameter {
                                        resp.tool_change = Some((t, ToolChange::Diameter(shape.diameter)));
                                    }
                                } else if shape != before {
                                    self.tools.insert(t, shape);
                                }
                            }
                        });
                    });
                });
            }
            Panel::Rotary => {
                panel_frame.show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.horizontal_wrapped(|ui| {
                        ui.label("Draw the path");
                        egui::ComboBox::from_id_salt("rotary_view")
                            .selected_text(match self.rotary_view {
                                RotaryView::Auto => "Auto",
                                RotaryView::Part => "On the part",
                                RotaryView::Machine => "As programmed",
                            })
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut self.rotary_view, RotaryView::Auto, "Auto")
                                    .on_hover_text("On the part for table machines; as programmed when the program uses tool-centre-point control");
                                ui.selectable_value(&mut self.rotary_view, RotaryView::Part, "On the part")
                                    .on_hover_text("Turn every position with the rotary axes, so the path wraps round the part");
                                ui.selectable_value(&mut self.rotary_view, RotaryView::Machine, "As programmed")
                                    .on_hover_text("Plain X/Y/Z, as the linear axes move");
                            });
                        if a.stats.tcp {
                            ui.weak("tool-centre-point program")
                                .on_hover_text("The program uses G43.4 / G234: X/Y/Z are already on the part");
                        }
                        if wrap && !a.stats.lathe {
                            ui.separator();
                            ui.label("Rotary centre");
                            let before = self.pivot;
                            for (i, n) in ["X", "Y", "Z"].iter().enumerate() {
                                ui.label(*n);
                                ui.add(egui::DragValue::new(&mut self.pivot[i]).speed(0.1).max_decimals(3))
                                    .on_hover_text("The point the rotary axes turn about, in program coordinates");
                            }
                            if self.pivot != before {
                                self.fit_pending = true;
                            }
                        }
                    });
                });
            }
        }

        // ---- pallet and work offset tabs, sitting on top of the picture they switch --
        let (many_pallets, many_offsets) = (a.stats.pallets_used.len() > 1, a.stats.wcs_used.len() > 1);
        if many_pallets || many_offsets {
            let before = (self.pallet_filter, self.wcs_filter);
            // One group: a caption, then a pill for "All" and one for each value. A
            // pill can carry a colour square and a quiet second label.
            struct Tab {
                value: Option<u8>,
                label: String,
                extra: String,
                tip: String,
                color: Option<Color32>,
            }
            let group = |ui: &mut Ui, caption: &str, current: &mut Option<u8>, tabs: Vec<Tab>| {
                // drawn to the pills' height, so it sits on their centre line
                let cap = ui.painter().layout_no_wrap(caption.to_string(), FontId::proportional(11.5), ui.visuals().weak_text_color());
                let (cap_rect, _) = ui.allocate_exact_size(Vec2::new(cap.size().x + 4.0, 24.0), Sense::hover());
                ui.painter().galley(Pos2::new(cap_rect.left(), cap_rect.center().y - cap.size().y / 2.0), cap, ui.visuals().weak_text_color());
                for tab in tabs {
                    let picked = *current == tab.value;
                    let font = FontId::proportional(13.0);
                    let small = FontId::proportional(11.0);
                    let text_color = if picked { ui.visuals().strong_text_color() } else { ui.visuals().text_color() };
                    let label = ui.painter().layout_no_wrap(tab.label.clone(), font, text_color);
                    let extra = ui.painter().layout_no_wrap(tab.extra.clone(), small, ui.visuals().weak_text_color());
                    let square = if tab.color.is_some() { 14.0 } else { 0.0 };
                    let gap = if tab.extra.is_empty() { 0.0 } else { 6.0 };
                    let width = 10.0 + square + label.size().x + gap + extra.size().x + 10.0;
                    let (rect, r) = ui.allocate_exact_size(Vec2::new(width, 24.0), Sense::click());
                    let r = r.on_hover_text(tab.tip);
                    // filled when chosen, outlined on hover, bare otherwise
                    if picked {
                        ui.painter().rect_filled(rect, 12.0, ui.visuals().selection.bg_fill.gamma_multiply(0.55));
                    } else if r.hovered() {
                        ui.painter().rect_filled(rect, 12.0, ui.visuals().widgets.hovered.weak_bg_fill);
                    }
                    let mut x = rect.left() + 10.0;
                    if let Some(c) = tab.color {
                        ui.painter().rect_filled(Rect::from_center_size(Pos2::new(x + 4.0, rect.center().y), Vec2::splat(8.0)), 2.0, c);
                        x += square;
                    }
                    ui.painter().galley(Pos2::new(x, rect.center().y - label.size().y / 2.0), label.clone(), text_color);
                    x += label.size().x + gap;
                    ui.painter().galley(Pos2::new(x, rect.center().y - extra.size().y / 2.0), extra, ui.visuals().weak_text_color());
                    if r.clicked() {
                        *current = tab.value;
                    }
                }
            };
            let row = ui
                .horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    if many_pallets {
                        // how long each pallet is in the machine
                        let total = self.total();
                        let time_on = |p: u8| -> f64 {
                            self.pallet_marks
                                .iter()
                                .enumerate()
                                .filter(|(_, m)| m.1 == p)
                                .map(|(k, m)| self.pallet_marks.get(k + 1).map(|n| n.0).unwrap_or(total) - m.0)
                                .sum()
                        };
                        let mut tabs = vec![Tab { value: None, label: "All".into(), extra: String::new(), tip: "Every pallet, overlaid".into(), color: None }];
                        for p in &a.stats.pallets_used {
                            let moves = segs.iter().filter(|s| s.pallet == *p).count();
                            tabs.push(Tab {
                                value: Some(*p),
                                label: format!("Pallet {}", p),
                                extra: format_duration(time_on(*p)),
                                tip: format!("Only the {} moves made on pallet {}. It is in the machine for {}", moves, p, format_duration(time_on(*p))),
                                color: Some(pallet_color(*p)),
                            });
                        }
                        let mut current = self.pallet_filter;
                        group(ui, "Pallet", &mut current, tabs);
                        self.pallet_filter = current;
                    }
                    if many_pallets && many_offsets {
                        ui.add_space(8.0);
                        ui.separator();
                        ui.add_space(8.0);
                    }
                    if many_offsets {
                        let mut tabs = vec![Tab { value: None, label: "All".into(), extra: String::new(), tip: "Every work offset, overlaid at one origin".into(), color: None }];
                        for w in &a.stats.wcs_used {
                            let moves = segs.iter().filter(|s| s.wcs == *w).count();
                            tabs.push(Tab { value: Some(*w), label: wcs_name(*w), extra: String::new(), tip: format!("Only the {} moves programmed in {}", moves, wcs_name(*w)), color: None });
                        }
                        group(ui, "Offset", &mut self.wcs_filter, tabs);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.add_space(8.0);
                        if many_pallets {
                            // changes the program, not the picture
                            let mut on = pallets_restated;
                            let label = if on { "Pallet called at every tool: on" } else { "Call pallet at every tool" };
                            if ui
                                .toggle_value(&mut on, label)
                                .on_hover_text("After each tool change, call the pallet that tool works on (M71 / M72), so that restarting at any tool brings in the right pallet. Click again to take the calls out")
                                .changed()
                            {
                                resp.restate_pallets = Some(on);
                            }
                            ui.add_space(6.0);
                        }
                        // only worth saying when something is hidden
                        let mut showing: Vec<String> = Vec::new();
                        if let Some(p) = self.pallet_filter {
                            showing.push(format!("pallet {}", p));
                        }
                        if let Some(w) = self.wcs_filter {
                            showing.push(wcs_name(w));
                        }
                        if !showing.is_empty() {
                            ui.weak(format!("showing {} only", showing.join(", ")));
                        }
                    });
                })
                .response;
            // a hairline under the strip, so the tabs read as attached to the view
            let y = row.rect.bottom() + 3.0;
            ui.painter().line_segment([Pos2::new(row.rect.left(), y), Pos2::new(ui.max_rect().right(), y)], Stroke::new(1.0_f32, ui.visuals().widgets.noninteractive.bg_stroke.color));
            ui.add_space(4.0);
            if (self.pallet_filter, self.wcs_filter) != before {
                self.fit_pending = true;
            }
        }

        // ---- simulation controls (laid out first so the canvas gets the rest) -
        let total = self.total();
        if self.hide_playback {
            // the finished job is shown whole
            self.playing = false;
            self.sim_t = 0.0;
        } else {
        egui::TopBottomPanel::bottom(ui.id().with("sim"))
            .frame(egui::Frame::none().inner_margin(egui::Margin::symmetric(0.0, 4.0)))
            .show_inside(ui, |ui| {
                let theme = crate::theme::Theme::new(ui.visuals().dark_mode);
                // (a slider is filled in up to its handle, in the accent colour: how far through, how fast)
                ui.visuals_mut().selection.bg_fill = theme.accent.gamma_multiply(0.6);
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 8.0;
                    ui.spacing_mut().button_padding = Vec2::new(8.0, 3.0);
                    let (name, icon, tip) = if self.playing { ("Pause", Icon::Pause, "Hold the simulation where it is") } else { ("Play", Icon::Play, "Run the program through from here") };
                    if ui.add_enabled(total > 0.0, IconButton::new(icon, name).named(false).framed(true).height(24.0)).on_hover_text(tip).clicked() {
                        if !self.playing && self.sim_t >= total {
                            self.sim_t = 0.0;
                        }
                        self.playing = !self.playing;
                    }
                    if ui.add(egui::Button::new("Reset").min_size(Vec2::new(0.0, 24.0))).on_hover_text("Back to the start of the program").clicked() {
                        self.playing = false;
                        self.sim_t = 0.0;
                    }
                    ui.add_space(4.0);
                    ui.label("Speed:");
                    ui.add(
                        egui::DragValue::new(&mut self.speed)
                            .range(0.1..=5000.0)
                            .speed(0.5)
                            .suffix("x"),
                    )
                    .on_hover_text("How many times faster than the machine the simulation runs. Drag it, or double-click to type");
                    // (slow and fast are both within reach: each step along the slider is so many times faster)
                    ui.spacing_mut().slider_width = 110.0;
                    ui.add(egui::Slider::new(&mut self.speed, 0.1..=5000.0).logarithmic(true).show_value(false).trailing_fill(true)).on_hover_text("Slower to the left, faster to the right");
                    ui.add_space(4.0);
                    let follows = if self.cad_grid {
                        "Zoomed in closer than the whole job, the tool stays still in the view and the work moves under it, as on a machine whose table moves"
                    } else {
                        "Keep the line the tool is on highlighted and in view in the editor. Zoomed in closer than the whole program, the tool also stays still in the picture and the work moves under it"
                    };
                    ui.add(TickBox::new(&mut self.follow, "Follow Tool", theme.accent)).on_hover_text(follows);
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.add_space(8.0);
                        ui.label(format!("{} / {}", format_duration(self.sim_t), format_duration(total)));
                    });
                });
                ui.add_space(2.0);
                // ---- which tool is cutting when: one band per tool along the timeline
                if total > 0.0 && !self.tool_spans.is_empty() {
                    let width = (ui.available_width() - 8.0).max(50.0);
                    // with more than one pallet, a slim band on top says which is in the machine
                    let pallets_shown = self.pallet_marks.len() > 1;
                    let band_h = if pallets_shown { 9.0 } else { 0.0 };
                    let (whole, resp) = ui.allocate_exact_size(Vec2::new(width, 24.0 + band_h), Sense::click());
                    let painter = ui.painter_at(whole);
                    let strip = Rect::from_min_max(Pos2::new(whole.left(), whole.top() + band_h), whole.right_bottom());
                    let x_of = |t: f64| strip.left() + (t / total) as f32 * strip.width();
                    if pallets_shown {
                        for (k, (at, pallet)) in self.pallet_marks.iter().enumerate() {
                            let until = self.pallet_marks.get(k + 1).map(|m| m.0).unwrap_or(total);
                            let r = Rect::from_min_max(Pos2::new(x_of(*at), whole.top()), Pos2::new(x_of(until), whole.top() + band_h - 2.0));
                            painter.rect_filled(r.shrink2(Vec2::new(0.5, 0.0)), 2.0, pallet_color(*pallet));
                            if r.width() > 60.0 {
                                painter.text(r.left_center() + Vec2::new(5.0, 0.0), Align2::LEFT_CENTER, format!("Pallet {}", pallet), FontId::proportional(8.5), Color32::from_gray(15));
                            }
                        }
                    }
                    let hover_x = resp.hover_pos().map(|p| p.x);
                    let mut jump = None;
                    let mut tip = None;
                    for (tool, a, b) in &self.tool_spans {
                        let r = Rect::from_min_max(Pos2::new(x_of(*a), strip.top()), Pos2::new(x_of(*b).max(x_of(*a) + 1.0), strip.bottom()));
                        let c = tool_color(*tool);
                        let hovered = matches!(hover_x, Some(x) if x >= r.left() && x < r.right());
                        painter.rect_filled(r.shrink2(Vec2::new(0.5, 0.0)), 4.0, if hovered { c } else { c.gamma_multiply(0.75) });
                        let label = format!("T{}", tool);
                        if r.width() > 26.0 {
                            painter.text(r.center(), Align2::CENTER_CENTER, &label, FontId::proportional(12.0), Color32::from_gray(15));
                        }
                        if hovered {
                            let shape = tool_lookup(&self.tools, &self.tool_hints, *tool);
                            tip = Some(format!(
                                "{}: {:.3} mm {}\n{} to {}  ({} cutting and moving)\nClick to jump to where this tool starts",
                                label,
                                shape.diameter,
                                shape.kind.name(),
                                format_duration(*a),
                                format_duration(*b),
                                format_duration(*b - *a)
                            ));
                            if resp.clicked() {
                                jump = Some(*a);
                            }
                        }
                    }
                    // a fine line through the tool bands at each exchange
                    for (at, _) in self.pallet_marks.iter().skip(1) {
                        let x = x_of(*at);
                        painter.line_segment([Pos2::new(x, whole.top()), Pos2::new(x, strip.bottom())], Stroke::new(1.5_f32, Color32::from_gray(20)));
                    }
                    // where the simulation is now
                    let x = x_of(self.sim_t);
                    painter.line_segment([Pos2::new(x, whole.top()), Pos2::new(x, strip.bottom())], Stroke::new(2.0_f32, ui.visuals().strong_text_color()));
                    if let Some(t) = tip {
                        resp.on_hover_text_at_pointer(t);
                    }
                    if let Some(t) = jump {
                        // a hair past the boundary, so the new tool is the one shown
                        self.sim_t = (t + total * 1e-6).min(total);
                        self.playing = false;
                    }
                }
                ui.spacing_mut().slider_width = (ui.available_width() - 8.0).max(50.0);
                let mut t = self.sim_t;
                if ui
                    .add(egui::Slider::new(&mut t, 0.0..=total.max(1e-9)).show_value(false).trailing_fill(true))
                    .changed()
                {
                    self.sim_t = t;
                    self.playing = false;
                }
            });
        }

        if self.playing {
            let dt = ui.input(|i| i.stable_dt).min(0.1) as f64;
            self.sim_t += dt * self.speed;
            if self.sim_t >= total {
                self.sim_t = total;
                self.playing = false;
            }
            ui.ctx().request_repaint();
        }
        let sim_active = self.sim_t > 0.0 && self.sim_t < total;
        // index of the segment being executed, and progress within it
        let (sim_idx, sim_frac) = if sim_active {
            let i = self.cum.partition_point(|c| *c < self.sim_t).min(segs.len() - 1);
            // (through a wait the tool stands at the end of the move before it)
            let (start, takes) = self.moving.get(i).copied().unwrap_or((if i == 0 { 0.0 } else { self.cum[i - 1] }, 1e-12));
            (i, ((self.sim_t - start) / takes.max(1e-12)).clamp(0.0, 1.0))
        } else {
            (segs.len(), 0.0)
        };
        self.sim_rot = (sim_active && rotary).then(|| {
            let sg = &segs[sim_idx];
            let mut r = [0.0; 3];
            for k in 0..3 {
                r[k] = sg.rot_from[k] as f64 + (sg.rot_to[k] - sg.rot_from[k]) as f64 * sim_frac;
            }
            r
        });
        self.sim_pos = sim_active.then(|| {
            let sg = &segs[sim_idx];
            let mut p = [0.0; 3];
            for k in 0..3 {
                p[k] = sg.from[k] + (sg.to[k] - sg.from[k]) * sim_frac;
            }
            p
        });
        self.sim_src_line = sim_active.then(|| segs[sim_idx].line);
        if sim_active && self.follow {
            resp.sim_line = Some(segs[sim_idx].line);
        }

        // ---- canvas ----------------------------------------------------------
        let (response, painter) = ui.allocate_painter(ui.available_size(), Sense::click_and_drag());
        self.drawn_in = response.rect;
        let rect = response.rect;
        painter.rect_filled(rect, 4.0, col.bg);
        let painter = painter.with_clip_rect(rect);

        // the part was placed afresh: what the view was looking at is carried to where that place on the part now is
        if self.scene != self.scene_seen {
            if let (Some((r0, t0)), Some((r1, t1))) = (self.scene_seen, self.scene) {
                let d = [self.target[0] - t0[0], self.target[1] - t0[1], self.target[2] - t0[2]];
                let drawn = [0, 1, 2].map(|k| r0[0][k] * d[0] + r0[1][k] * d[1] + r0[2][k] * d[2]);
                self.target = [0, 1, 2].map(|k| r1[k][0] * drawn[0] + r1[k][1] * drawn[1] + r1[k][2] * drawn[2] + t1[k]);
            }
            self.scene_seen = self.scene;
        }
        // the window may still be settling to its final size when the first fit runs
        if self.auto_fit && (rect.size() - self.fit_size).length() > 2.0 {
            self.fit_pending = true;
        }
        if a.stats.lathe && self.fit_pending {
            if let Some((lo, hi)) = self.view_cut_bounds.or(self.view_bounds) {
                let rad = hi[2].abs().max(lo[2].abs()).max(1.0);
                let grip = ((hi[0] - lo[0]) * 0.15).max(5.0);
                self.view_bounds = Some(([lo[0] - grip, -rad, -rad], [hi[0] + 2.0, rad, rad]));
                // recomputed from the program next time the view key changes
            }
        }
        if self.fit_pending && rect.width() > 10.0 {
            self.fit_pending = false;
            self.auto_fit = true;
            self.fit_size = rect.size();
            let mut bounds = self.view_bounds;
            // so is the stock the job is cut from
            if let Some((slo, shi)) = self.stock_box {
                bounds = Some(match bounds {
                    Some((lo, hi)) => ([lo[0].min(slo[0]), lo[1].min(slo[1]), lo[2].min(slo[2])], [hi[0].max(shi[0]), hi[1].max(shi[1]), hi[2].max(shi[2])]),
                    None => (slo, shi),
                });
            }
            // the model is part of the scene even before anything is cut
            if let Some((mlo, mhi)) = self.model.as_ref().and_then(|m| m.bounds()) {
                bounds = Some(match bounds {
                    Some((lo, hi)) => ([lo[0].min(mlo[0]), lo[1].min(mlo[1]), lo[2].min(mlo[2])], [hi[0].max(mhi[0]), hi[1].max(mhi[1]), hi[2].max(mhi[2])]),
                    None => (mlo, mhi),
                });
            }
            // and so is whatever holds it: clamps and vise jaws stand out beyond the stock
            for (clo, chi) in &self.clamps {
                bounds = Some(match bounds {
                    Some((lo, hi)) => ([lo[0].min(clo[0]), lo[1].min(clo[1]), lo[2].min(clo[2])], [hi[0].max(chi[0]), hi[1].max(chi[1]), hi[2].max(chi[2])]),
                    None => (*clo, *chi),
                });
            }
            if let (true, false, Some(st), Some((lo, hi))) = (self.solid, self.voxel_mode, &self.stock, bounds.as_mut()) {
                // the block is wider than the path by the tool's radius
                lo[0] = lo[0].min(st.origin[0]);
                lo[1] = lo[1].min(st.origin[1]);
                hi[0] = hi[0].max(st.origin[0] + st.nx as f64 * st.cell);
                hi[1] = hi[1].max(st.origin[1] + st.ny as f64 * st.cell);
                lo[2] = lo[2].min(st.bottom);
            }
            self.fit(bounds, rect);
        }

        // navigation
        let (r, u) = self.basis();
        // a drag that begins on a clamp's handle stretches the clamp, and does not turn the view
        if response.drag_started() {
            let from = ui.input(|i| i.pointer.press_origin());
            self.clamp_grab = from.filter(|_| self.clamp_edit).and_then(|m| self.clamp_handles.iter().map(|h| ((h.2 - m).length(), h)).filter(|h| h.0 < 11.0).min_by(|a, b| a.0.total_cmp(&b.0)).map(|h| (h.1 .0, h.1 .1)));
        }
        if !self.clamp_edit || !(response.dragged() || response.drag_stopped()) {
            self.clamp_grab = None;
        }
        if response.dragged() && self.clamp_grab.is_none() {
            self.auto_fit = false;
            let d = response.drag_delta();
            let rotate = self.mode == ViewMode::Iso
                && response.dragged_by(egui::PointerButton::Primary)
                && !ui.input(|i| i.modifiers.shift);
            if rotate {
                self.yaw -= d.x as f64 * 0.01;
                // the solid is a height field: it can only be looked at from above
                let lowest = if self.solid && !self.voxel_mode { 0.03 } else { -1.5708 };
                self.elev = (self.elev + d.y as f64 * 0.01).clamp(lowest, 1.5708);
            } else {
                for i in 0..3 {
                    self.target[i] += (-(d.x as f64) * r[i] + d.y as f64 * u[i]) / self.zoom;
                }
            }
        }
        if let Some(p) = response.hover_pos() {
            let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta.y, i.zoom_delta()));
            let factor = (scroll as f64 * 0.004).exp() * pinch as f64;
            if (factor - 1.0).abs() > 1e-6 {
                self.auto_fit = false;
                let new_zoom = (self.zoom * factor).clamp(1e-4, 1e5);
                let s = p - rect.center();
                let k = 1.0 - self.zoom / new_zoom;
                for i in 0..3 {
                    self.target[i] += (s.x as f64 / self.zoom * r[i] - s.y as f64 / self.zoom * u[i]) * k;
                }
                self.zoom = new_zoom;
            }
        }
        if response.double_clicked() {
            self.fit_pending = true;
        }

        // ---- Follow Tool: zoomed in, the view goes with the tool, so the tool is still and the work moves under it ----
        // (with the whole job in view there is nothing to follow: the view stays as it is)
        {
            let (r, u) = self.basis();
            let (zoom, middle) = (self.zoom, rect.center());
            let following = self.follow && !self.auto_fit && self.zoom > self.fit_zoom * FOLLOW_ZOOM;
            match self.sim_pos {
                Some(p) => {
                    let last = self.follow_last.replace(p);
                    if !following {
                        // (the tick taken off, or the view fitted or zoomed out again: the view is left where it is)
                        self.follow_shift = [0.0; 3];
                    } else if last != Some(p) {
                        let target = self.target;
                        let in_sight = |q: V3| {
                            let d = [q[0] - target[0], q[1] - target[1], q[2] - target[2]];
                            rect.shrink(10.0).contains(Pos2::new(middle.x + (dot(d, r) * zoom) as f32, middle.y - (dot(d, u) * zoom) as f32))
                        };
                        let by = match last.filter(|q| in_sight(*q)) {
                            // the tool keeps its place in the view
                            Some(q) => [p[0] - q[0], p[1] - q[1], p[2] - q[2]],
                            // it was out of sight, or the run has only now begun: it is brought to the middle, unless
                            // it is in sight where it stands
                            None if in_sight(p) => [0.0; 3],
                            None => [p[0] - target[0], p[1] - target[1], p[2] - target[2]],
                        };
                        for k in 0..3 {
                            self.target[k] += by[k];
                            self.follow_shift[k] += by[k];
                        }
                    }
                }
                None => {
                    // the run is over, or back at its start: the view goes back to where it was had
                    if self.follow_last.take().is_some() {
                        for k in 0..3 {
                            self.target[k] -= self.follow_shift[k];
                        }
                    }
                    self.follow_shift = [0.0; 3];
                }
            }
        }

        let (r, u) = self.basis();
        // (one light on all that is drawn: the model, the fixtures, the cut solid and the tool)
        let light = self.light();
        let (target, zoom, center) = (self.target, self.zoom, rect.center());
        let project = move |p: V3| -> Pos2 {
            let d = [p[0] - target[0], p[1] - target[1], p[2] - target[2]];
            Pos2::new(
                center.x + (dot(d, r) * zoom) as f32,
                center.y - (dot(d, u) * zoom) as f32,
            )
        };
        self.seen_from = Some((target, r, u, zoom, center));

        // ---- grid and axes ---------------------------------------------------
        // (how far apart the grid's lines are, for the Machinist layout's legend)
        let mut grid_step: Option<f64> = None;
        if self.show_grid {
            // the plane the grid lies in: (axis a, axis b)
            let (ga, gb) = match self.mode {
                ViewMode::Top | ViewMode::Iso => (0, 1),
                ViewMode::Front => (0, 2),
                ViewMode::Side => (1, 2),
            };
            let (mut lo, mut hi) = self.view_bounds.unwrap_or(([0.0; 3], [100.0; 3]));
            let mut step = nice_step(40.0 / zoom);
            if self.cad_grid {
                // not a mat under the part but a floor: it runs past every edge of the view
                let reach = (rect.width() + rect.height()) as f64 / zoom * 1.3;
                for a in 0..3 {
                    lo[a] = self.target[a] - reach;
                    hi[a] = self.target[a] + reach;
                }
            }
            let span = (hi[ga] - lo[ga]).max(hi[gb] - lo[gb]).max(step);
            while span / step > if self.cad_grid { 500.0 } else { 200.0 } {
                step = nice_step(step * 2.1);
            }
            let snap_lo = |v: f64| (v.min(0.0) / step).floor() * step - step;
            let snap_hi = |v: f64| (v.max(0.0) / step).ceil() * step + step;
            let (a0, a1, b0, b1) = (snap_lo(lo[ga]), snap_hi(hi[ga]), snap_lo(lo[gb]), snap_hi(hi[gb]));
            let mk = |va: f64, vb: f64| {
                let mut p = [0.0; 3];
                p[ga] = va;
                p[gb] = vb;
                p
            };
            let n_a = ((a1 - a0) / step).round() as i64;
            let n_b = ((b1 - b0) / step).round() as i64;
            for i in 0..=n_a {
                let v = a0 + i as f64 * step;
                let major = ((v / step).round() as i64) % 5 == 0;
                let c = if major { col.grid_major } else { col.grid };
                painter.line_segment([project(mk(v, b0)), project(mk(v, b1))], Stroke::new(1.0_f32, c));
            }
            for i in 0..=n_b {
                let v = b0 + i as f64 * step;
                let major = ((v / step).round() as i64) % 5 == 0;
                let c = if major { col.grid_major } else { col.grid };
                painter.line_segment([project(mk(a0, v)), project(mk(a1, v))], Stroke::new(1.0_f32, c));
            }
            if self.cad_grid {
                painter.text(
                    rect.left_bottom() + Vec2::new(8.0, -6.0),
                    Align2::LEFT_BOTTOM,
                    format!("grid {} mm", step),
                    FontId::proportional(11.0),
                    col.text,
                );
            } else {
                grid_step = Some(step);
            }
        }
        // origin axes
        let o = project([0.0; 3]);
        let len = 45.0 / zoom;
        for (axis, c, name) in [
            ([len, 0.0, 0.0], Color32::from_rgb(230, 70, 70), "X"),
            ([0.0, len, 0.0], Color32::from_rgb(70, 190, 70), "Y"),
            ([0.0, 0.0, len], Color32::from_rgb(80, 130, 255), "Z"),
        ] {
            let tip = project(axis);
            if (tip - o).length() > 4.0 {
                painter.line_segment([o, tip], Stroke::new(2.0_f32, c));
                painter.text(tip + (tip - o).normalized() * 8.0, Align2::CENTER_CENTER, name, FontId::proportional(12.0), c);
            }
        }

        // ---- fixtures read from model files, in their true shape. They are under the part and the stock,
        // so they are painted first and whatever stands on them is painted over them ----
        if !self.fixtures.is_empty() {
            let wv = {
                let (r, u) = self.basis();
                [r[1] * u[2] - r[2] * u[1], r[2] * u[0] - r[0] * u[2], r[0] * u[1] - r[1] * u[0]]
            };
            for (_, _, shape, _) in &self.fixtures {
                draw_model(&painter, shape, &project, wv, dark, light, Some(if dark { [226.0, 150.0, 70.0] } else { [214.0, 138.0, 58.0] }));
            }
        }

        // ---- the 3D model the job is cut from -----------------------------------
        if let (Some(model), true) = (&self.model, self.show_model && !self.solid) {
            let wv = {
                let (r, u) = self.basis();
                [r[1] * u[2] - r[2] * u[1], r[2] * u[0] - r[0] * u[2], r[0] * u[1] - r[1] * u[0]]
            };
            if self.model_style < 2 {
                draw_model(&painter, model, &project, wv, dark, light, None);
            }
            if let (Some(edges), true) = (&self.model_edges, self.model_style > 0) {
                let wf = [wv[0] as f32, wv[1] as f32, wv[2] as f32];
                let see_through = self.model_style == 2;
                let (near, far) = if see_through {
                    (if dark { Color32::from_rgb(214, 220, 230) } else { Color32::from_rgb(40, 46, 58) }, if dark { Color32::from_rgb(104, 112, 128) } else { Color32::from_rgb(150, 156, 168) })
                } else {
                    (Color32::from_rgb(28, 32, 40), Color32::TRANSPARENT)
                };
                let pt = |p: [f32; 3]| project([p[0] as f64, p[1] as f64, p[2] as f64]);
                // edges on the far side first, so the near ones lie over them
                for pass in 0..2 {
                    for e in edges.iter() {
                        let faces = |n: [f32; 3]| n[0] * wf[0] + n[1] * wf[1] + n[2] * wf[2] > 1e-4;
                        let front = faces(e.n[0]) || faces(e.n[1]);
                        if front != (pass == 1) || (!front && !see_through) {
                            continue;
                        }
                        painter.line_segment([pt(e.a), pt(e.b)], Stroke::new(if front { 1.3_f32 } else { 1.0_f32 }, if front { near } else { far }));
                    }
                }
            }
        }

        // ---- solid stock ------------------------------------------------------
        let mut solid_note: Option<(String, bool)> = None;
        // most material left, deepest cut below the model, and the share of the model that is right
        let mut compare_stats: Option<[f32; 3]> = None;
        // a tool that cuts under an overhang (a T-slot or dovetail cutter, a saw, a lollipop) needs the
        // stock kept as a true solid: kept as heights seen from above, the overhang would be lost
        let undercut = !rotary && !a.stats.lathe && {
            let mut seen: Vec<u32> = Vec::new();
            segs.iter().any(|s| {
                if seen.contains(&s.tool) {
                    return false;
                }
                seen.push(s.tool);
                tool_lookup(&self.tools, &self.tool_hints, s.tool).kind.undercuts()
            })
        };
        self.voxel_mode = self.solid && ((rotary && tilt) || a.stats.lathe || undercut);
        if self.solid {
            if !self.voxel_mode {
                self.elev = self.elev.max(0.03);
            }
            let live = a.stats.lathe && a.stats.live_tooling;
            if a.stats.lathe && !live && !segs.is_empty() {
                let desired = if sim_active { sim_idx } else { segs.len() };
                let caught_up = self.update_lathe(segs, rev, desired, a.stats.back_face);
                if let Some(st) = &mut self.lathe {
                    if caught_up && sim_active {
                        if let Some(p) = self.sim_pos {
                            let sg = &segs[sim_idx];
                            let how = LatheCut::for_tool(tool_lookup(&self.tools, &self.tool_hints, sg.tool));
                            st.paint = paint_of(sg.tool);
                            st.cut_at((sg.from[2], sg.from[0]), (p[2], p[0]), how, false, a.stats.back_face.filter(|_| sg.back));
                        }
                    }
                    let w = [
                        r[1] * u[2] - r[2] * u[1],
                        r[2] * u[0] - r[0] * u[2],
                        r[0] * u[1] - r[1] * u[0],
                    ];
                    draw_lathe(&painter, st, project, w, dark, self.lathe_cutaway, self.tool_colors);
                    let mut note = format!("Removed {:.1} cm3   bar {:.1} mm dia", st.removed_volume() / 1000.0, st.radius * 2.0);
                    if !caught_up {
                        note.push_str("   cutting...");
                        ui.ctx().request_repaint();
                    }
                    let crashed = st.rapid_hits > 0;
                    if crashed {
                        note = format!("{} rapid move{} cut into the bar   {}", st.rapid_hits, if st.rapid_hits == 1 { "" } else { "s" }, note);
                    }
                    solid_note = Some((note, crashed));
                }
            } else if rotary && !tilt {
                solid_note = Some(("The solid needs the path on the part: set the rotary view to \"On the part\"".into(), false));
            } else if (rotary || live || undercut) && !segs.is_empty() {
                let desired = if sim_active { sim_idx } else { segs.len() };
                let caught_up = self.update_voxels(segs, rev, desired, axis_of, a.stats.lathe, a.stats.back_face);
                if let Some(vx) = &mut self.vox {
                    if caught_up && sim_active {
                        if let Some(p) = self.sim_pos {
                            let sg = &segs[sim_idx];
                            // (the approach before the first cut starts from nowhere known, taken as the origin:
                            // it is not cut while it is under way either, see `update_voxels`. What is cut here
                            // stays cut, so played through it left a groove from the zero to where the tool begins)
                            let from_unknown = sg.kind == MoveKind::Rapid && segs[..sim_idx].iter().all(|s| s.kind == MoveKind::Rapid);
                            if !hidden(sg) && !from_unknown {
                                let tool = tool_lookup(&self.tools, &self.tool_hints, sg.tool);
                                let now = self.sim_rot.map(|r| r.map(|v| v as f32)).unwrap_or(sg.rot_from);
                                let body = self.bodies.get(&sg.tool).copied().unwrap_or_else(|| ToolBody::guess(tool));
                                let held = vx.holder_hits;
                                vx.paint = paint_of(sg.tool);
                                cut_voxels(vx, sg.from, p, axis_of(sg.rot_from), axis_of(now), sg.mode, tool, &body, false, a.stats.back_face.filter(|_| sg.back));
                                // the finished move is counted when it is applied for good
                                vx.holder_hits = held;
                            }
                        }
                    }
                    let w = [
                        r[1] * u[2] - r[2] * u[1],
                        r[2] * u[0] - r[0] * u[2],
                        r[0] * u[1] - r[1] * u[0],
                    ];
                    draw_voxels(&painter, vx, project, w, dark, light, self.smooth, self.tool_colors);
                    let mut note = format!("Removed {:.1} cm3", vx.removed_volume() / 1000.0);
                    if !caught_up {
                        note.push_str("   cutting...");
                        ui.ctx().request_repaint();
                    }
                    let crashed = vx.rapid_hits > 0 || vx.holder_hits > 0;
                    if vx.rapid_hits > 0 {
                        note = format!("{} rapid move{} cut into the stock   {}", vx.rapid_hits, if vx.rapid_hits == 1 { "" } else { "s" }, note);
                    }
                    if vx.holder_hits > 0 {
                        note = format!("holder or shank hits the part on {} move{}   {}", vx.holder_hits, if vx.holder_hits == 1 { "" } else { "s" }, note);
                    }
                    solid_note = Some((note, crashed));
                }
            } else if segs.iter().any(|s| s.kind == MoveKind::Extrude) {
                solid_note = Some(("Solid view shows material removal; it does not apply to 3D-printing programs".into(), false));
            } else if !segs.is_empty() || self.stock_box.is_some() {
                // nothing playing: show the finished part. (And with nothing to cut yet, a job with no toolpaths
                // say, the stock the job is cut from, whole: until 2026-12-20 the solid was drawn only where there
                // was a move to cut it with, and showing it on such a job took the model away and put nothing in
                // its place)
                let desired = if sim_active { sim_idx } else { segs.len() };
                let caught_up = self.update_stock(a, rev, desired);
                let unsure = self.unsure_until(segs);
                if let Some(st) = &mut self.stock {
                    if caught_up && sim_active {
                        // cutting is idempotent, so the part-done move can be re-cut every frame
                        if let Some(p) = self.sim_pos {
                            let sg = &segs[sim_idx];
                            // (a rapid made before the program has said where the tool is up and down is not looked
                            // at while it is under way either: see `update_stock`)
                            if sg.kind != MoveKind::Extrude && !hidden(sg) && (sg.kind != MoveKind::Rapid || sim_idx >= unsure) {
                                let tool = tool_lookup(&self.tools, &self.tool_hints, sg.tool);
                                st.paint = paint_of(sg.tool);
                                st.cut(sg.from, p, tool, sg.kind == MoveKind::Rapid);
                            }
                        }
                    }
                    let w = [
                        r[1] * u[2] - r[2] * u[1],
                        r[2] * u[0] - r[0] * u[2],
                        r[0] * u[1] - r[1] * u[0],
                    ];
                    // ---- how far the cut stock is from the model, spot by spot ----------------
                    let mut compared: Option<(Vec<f32>, [f32; 3])> = None;
                    if let (true, Some(model)) = (self.compare, &self.model) {
                        use std::hash::{Hash, Hasher};
                        let mut h = std::collections::hash_map::DefaultHasher::new();
                        (st.nx, st.ny, st.cell.to_bits(), st.origin[0].to_bits(), st.origin[1].to_bits(), std::rc::Rc::as_ptr(model) as usize, model.tris.len()).hash(&mut h);
                        let key = h.finish();
                        if self.model_heights.as_ref().map(|m| m.0) != Some(key) {
                            let map = bicam::cam::mesh::HeightMap::on_grid(model, st.origin, st.cell, st.nx, st.ny);
                            self.model_heights = Some((key, map.z));
                        }
                        let mh = &self.model_heights.as_ref().unwrap().1;
                        let (nx, ny) = (st.nx, st.ny);
                        let mut dev = vec![f32::NAN; nx * ny];
                        let (mut left, mut deep, mut right, mut all) = (0.0f32, 0.0f32, 0usize, 0usize);
                        for j in 0..ny {
                            for i in 0..nx {
                                let k = j * nx + i;
                                if mh[k] == f32::NEG_INFINITY {
                                    continue;
                                }
                                // against the model here or a cell to any side, whichever is nearest in height:
                                // at an upright wall the two never line up to better than a cell
                                let mut d = st.h[k] - mh[k];
                                for (di, dj) in [(-1i32, 0i32), (1, 0), (0, -1), (0, 1), (-1, -1), (1, -1), (-1, 1), (1, 1)] {
                                    let (a, b) = (i as i32 + di, j as i32 + dj);
                                    if a < 0 || b < 0 || a >= nx as i32 || b >= ny as i32 {
                                        continue;
                                    }
                                    let m = mh[b as usize * nx + a as usize];
                                    if m != f32::NEG_INFINITY && (st.h[k] - m).abs() < d.abs() {
                                        d = st.h[k] - m;
                                    }
                                }
                                // measured square to the surface, not straight up: on a steep face a
                                // hair sideways is a long way up, and it is the hair that matters
                                let at = |a: usize, b: usize| {
                                    let m = mh[b.min(ny - 1) * nx + a.min(nx - 1)];
                                    if m == f32::NEG_INFINITY { mh[k] } else { m }
                                };
                                let gx = (at(i + 1, j) - mh[k]).abs().max((mh[k] - at(i.saturating_sub(1), j)).abs()) / st.cell as f32;
                                let gy = (at(i, j + 1) - mh[k]).abs().max((mh[k] - at(i, j.saturating_sub(1))).abs()) / st.cell as f32;
                                d /= (1.0 + gx * gx + gy * gy).sqrt();
                                dev[k] = d;
                                all += 1;
                                left = left.max(d);
                                deep = deep.max(-d);
                                if d.abs() <= self.compare_tol {
                                    right += 1;
                                }
                            }
                        }
                        compared = Some((dev, [left, deep, if all > 0 { right as f32 / all as f32 * 100.0 } else { 0.0 }]));
                    }
                    if self.smooth > 0.02 || compared.is_some() {
                        draw_solid_smooth(&painter, st, project, w, dark, light, self.smooth.max(0.03), self.tool_colors && compared.is_none(), compared.as_ref().map(|c| (c.0.as_slice(), self.compare_tol)));
                    } else {
                        draw_solid(&painter, st, project, w, dark, light, self.tool_colors);
                    }
                    compare_stats = compared.map(|c| c.1);
                    let mut note = if segs.is_empty() { "Nothing is cut yet: this is the stock as it starts".to_string() } else { format!("Removed {:.1} cm3", st.removed_volume() / 1000.0) };
                    if !caught_up {
                        note.push_str("   cutting...");
                        ui.ctx().request_repaint();
                    }
                    let crashed = st.rapid_hits > 0 || st.holder_hits > 0;
                    if st.holder_hits > 0 {
                        note = format!("holder or shank hits the part on {} move{} (shown red)   {}", st.holder_hits, if st.holder_hits == 1 { "" } else { "s" }, note);
                    }
                    if st.rapid_hits > 0 {
                        note = format!(
                            "{} rapid move{} cut into the stock (shown red)   {}",
                            st.rapid_hits,
                            if st.rapid_hits == 1 { "" } else { "s" },
                            note
                        );
                    }
                    solid_note = Some((note, crashed));
                }
            }
        }

        // ---- the machine: its table, and the box the tool's tip can move in --------------------
        if let (Some((lo, hi)), true) = (self.machine, self.show_machine) {
            let slab = if dark { Color32::from_rgb(88, 94, 108) } else { Color32::from_rgb(150, 156, 170) };
            // the table itself, which may reach past the travel
            let (tlo, thi) = self.table.unwrap_or(([lo[0], lo[1]], [hi[0], hi[1]]));
            let top: Vec<Pos2> = [[tlo[0], tlo[1]], [thi[0], tlo[1]], [thi[0], thi[1]], [tlo[0], thi[1]]].iter().map(|p| project([p[0], p[1], lo[2]])).collect();
            painter.add(Shape::convex_polygon(top, slab.gamma_multiply(0.45), Stroke::new(1.2_f32, slab)));
            // T-slots along the table
            let slots = 5;
            for k in 1..slots {
                let y = tlo[1] + (thi[1] - tlo[1]) * k as f64 / slots as f64;
                painter.line_segment([project([tlo[0], y, lo[2]]), project([thi[0], y, lo[2]])], Stroke::new(1.0_f32, slab.gamma_multiply(0.8)));
            }
            // the travel, as a faint box standing on it
            let edge = Stroke::new(1.0_f32, slab.gamma_multiply(0.55));
            let c = |k: usize| project([if k & 1 == 0 { lo[0] } else { hi[0] }, if k & 2 == 0 { lo[1] } else { hi[1] }, if k & 4 == 0 { lo[2] } else { hi[2] }]);
            for (a, b) in [(4, 5), (5, 7), (7, 6), (6, 4), (0, 4), (1, 5), (2, 6), (3, 7)] {
                painter.line_segment([c(a), c(b)], edge);
            }
        }

        // ---- a sliding headstock: its guide bushing just behind the tools, wherever along the part they are, and
        // its collet where it has hold of the bar ----
        let mut blocks: Vec<(V3, V3, &'static str)> = self.props.iter().map(|(lo, hi)| (*lo, *hi, "")).collect();
        if let (Some(sw), false) = (self.swiss, wrap) {
            if self.swiss_marks.as_ref().map(|m| m.0) != Some(rev) {
                self.swiss_marks = Some((rev, SwissMarks::read(a)));
            }
            let marks = self.swiss_marks.as_ref().map(|m| &m.1);
            let at_sub = |line: usize| marks.is_some_and(|m| m.at_sub(line));
            // (where the tools at the main spindle are: as the simulation has them, or as the program left them. While
            // the sub-spindle works, where they were when it took the part)
            let done = !sim_active && self.sim_t >= total && total > 0.0;
            let upto = if segs.is_empty() { None } else if sim_active { Some(sim_idx.min(segs.len() - 1)) } else if done { Some(segs.len() - 1) } else { None };
            let (z, line) = match upto {
                Some(i) if !at_sub(segs[i].line) => (if sim_active { self.sim_pos.map_or(segs[i].to[0], |p| p[0]) } else { segs[i].to[0] }, segs[i].line),
                Some(i) => segs[..i].iter().rev().find(|s| !at_sub(s.line)).map_or((0.0, 0), |s| (s.to[0], s.line)),
                None => (0.0, 0),
            };
            let less = marks.and_then(|m| m.holds.iter().rev().find(|h| h.0 <= line)).map_or(0.0, |h| h.1);
            blocks.extend(sw.blocks(z, less));
        }
        // ---- what supports a turned part: the tailstock's centre, a steady ------------------
        if !blocks.is_empty() {
            let hold = Color32::from_rgb(232, 150, 60);
            for (lo, hi, what) in &blocks {
                if !what.is_empty() {
                    painter.text(project([(lo[0] + hi[0]) / 2.0, 0.0, hi[2]]) + Vec2::new(0.0, -5.0), Align2::CENTER_BOTTOM, *what, FontId::proportional(11.0), hold);
                }
                let c = |k: usize| project([if k & 1 == 0 { lo[0] } else { hi[0] }, if k & 2 == 0 { lo[1] } else { hi[1] }, if k & 4 == 0 { lo[2] } else { hi[2] }]);
                // the side towards the viewer filled faintly, so it reads as a solid thing
                for f in [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]] {
                    painter.add(Shape::convex_polygon(f.iter().map(|k| c(*k)).collect(), hold.gamma_multiply(0.08), Stroke::NONE));
                }
                for (a, b) in [(0, 1), (1, 3), (3, 2), (2, 0), (4, 5), (5, 7), (7, 6), (6, 4), (0, 4), (1, 5), (2, 6), (3, 7)] {
                    painter.line_segment([c(a), c(b)], Stroke::new(1.5_f32, hold));
                }
            }
        }

        // ---- the stock's outline, and what holds the part ----------------------------------
        if let (Some((lo, hi)), true) = (self.stock_box, self.show_stock) {
            let line = Stroke::new(1.2_f32, if dark { Color32::from_rgb(126, 138, 160) } else { Color32::from_rgb(110, 120, 140) });
            let boxed = |lo: V3, hi: V3, stroke: Stroke| {
                let c = |k: usize| project([if k & 1 == 0 { lo[0] } else { hi[0] }, if k & 2 == 0 { lo[1] } else { hi[1] }, if k & 4 == 0 { lo[2] } else { hi[2] }]);
                for (a, b) in [(0, 1), (1, 3), (3, 2), (2, 0), (4, 5), (5, 7), (7, 6), (6, 4), (0, 4), (1, 5), (2, 6), (3, 7)] {
                    painter.line_segment([c(a), c(b)], stroke);
                }
            };
            match self.stock_round {
                Some((c, r)) => {
                    // a bar: its two rims, and four lines down its sides
                    for z in [lo[2], hi[2]] {
                        let ring: Vec<Pos2> = (0..=72).map(|k| k as f64 / 72.0 * std::f64::consts::TAU).map(|a| project([c[0] + r * a.cos(), c[1] + r * a.sin(), z])).collect();
                        painter.add(Shape::line(ring, line));
                    }
                    for k in 0..4 {
                        let a = k as f64 * std::f64::consts::FRAC_PI_2 + std::f64::consts::FRAC_PI_4;
                        painter.line_segment([project([c[0] + r * a.cos(), c[1] + r * a.sin(), lo[2]]), project([c[0] + r * a.cos(), c[1] + r * a.sin(), hi[2]])], line);
                    }
                }
                None => boxed(lo, hi, line),
            }
            // ---- the same part at the other stations of a fixture: its stock and outline, fainter, and
            // every station's number ----
            if self.stations.len() > 1 {
                let faint = Stroke::new(1.0_f32, line.color.gamma_multiply(0.6));
                let ink = if dark { Color32::from_rgb(170, 200, 255) } else { Color32::from_rgb(30, 80, 170) };
                for (k, at) in self.stations.iter().enumerate() {
                    let by = |p: V3| [p[0] + at[0], p[1] + at[1], p[2]];
                    if k > 0 {
                        boxed(by(lo), by(hi), faint);
                        for (pts, closed) in &self.station_outlines {
                            let mut run: Vec<Pos2> = pts.iter().map(|p| project(by(*p))).collect();
                            if *closed && !run.is_empty() {
                                run.push(run[0]);
                            }
                            painter.add(Shape::line(run, faint));
                        }
                    }
                    let at = project(by([(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, hi[2]]));
                    painter.circle_filled(at, 9.0, if dark { Color32::from_black_alpha(170) } else { Color32::from_white_alpha(210) });
                    painter.circle_stroke(at, 9.0, Stroke::new(1.0_f32, ink));
                    painter.text(at, egui::Align2::CENTER_CENTER, format!("{}", k + 1), FontId::proportional(12.0), ink);
                }
            }
            let hold = Color32::from_rgb(232, 150, 60);
            for (k, (clo, chi)) in self.clamps.iter().enumerate() {
                if self.fixtures.iter().any(|f| f.0 == k) {
                    // (drawn in its true shape already: its box is shown only faintly, and only while it can be moved)
                    if self.clamp_edit {
                        boxed(*clo, *chi, Stroke::new(1.0_f32, hold.gamma_multiply(0.4)));
                    }
                    continue;
                }
                let top: Vec<Pos2> = [[clo[0], clo[1]], [chi[0], clo[1]], [chi[0], chi[1]], [clo[0], chi[1]]].iter().map(|p| project([p[0], p[1], chi[2]])).collect();
                // (a wireframe, with only a breath of colour on its top: a filled box would hide the part behind it
                // and look as if it stood in the part when it only stands in front of it)
                painter.add(Shape::convex_polygon(top, hold.gamma_multiply(0.07), Stroke::NONE));
                boxed(*clo, *chi, Stroke::new(1.8_f32, hold));
            }
            // the step each jaw has in under the stock, and the teeth of grip jaws along the edge that bites
            for (slo, shi) in &self.clamp_steps {
                boxed(*slo, *shi, Stroke::new(1.2_f32, hold.gamma_multiply(0.8)));
            }
            for (a, b) in &self.clamp_teeth {
                let (p, q) = (project(*a), project(*b));
                let along = q - p;
                let n = ((along.length() / 7.0) as usize).clamp(4, 80);
                let up = Vec2::new(0.0, -4.5);
                let zig: Vec<Pos2> = (0..=n).map(|k| p + along * (k as f32 / n as f32) + if k % 2 == 1 { up } else { Vec2::ZERO }).collect();
                painter.add(Shape::line(zig, Stroke::new(1.6_f32, Color32::from_rgb(255, 214, 120))));
            }
            // ---- handles to stretch and move the clamps by ---------------------------------------
            self.clamp_handles.clear();
            if self.clamp_edit {
                let pointer = response.hover_pos();
                let mut said: Option<(Pos2, &str)> = None;
                for (k, (clo, chi)) in self.clamps.iter().enumerate() {
                    let (mx, my) = ((clo[0] + chi[0]) / 2.0, (clo[1] + chi[1]) / 2.0);
                    for (h, at, tip) in [
                        (0u8, [clo[0], my, chi[2]], "drag: this side"),
                        (1, [chi[0], my, chi[2]], "drag: this side"),
                        (2, [mx, clo[1], chi[2]], "drag: this side"),
                        (3, [mx, chi[1], chi[2]], "drag: this side"),
                        (5, [mx, my, chi[2]], "drag: move the whole clamp"),
                        (4, [chi[0], chi[1], chi[2]], "drag up or down: its top"),
                        (6, [chi[0], chi[1], clo[2]], "drag up or down: how far down it reaches"),
                    ] {
                        // (a fixture read from a model file keeps its size: it is moved, and raised or lowered)
                        let shaped = self.fixtures.iter().any(|f| f.0 == k);
                        if shaped && !matches!(h, 4 | 5) {
                            continue;
                        }
                        let tip = match (shaped, h) {
                            (true, 5) => "drag: move the whole fixture",
                            (true, _) => "drag up or down: raise or lower it",
                            _ => tip,
                        };
                        let q = project(at);
                        self.clamp_handles.push((k, h, q));
                        let held = self.clamp_grab == Some((k, h));
                        let near = held || (self.clamp_grab.is_none() && pointer.is_some_and(|m| (m - q).length() < 11.0));
                        let size = if near { 7.0 } else { 5.0 };
                        let fill = if near { Color32::WHITE } else { hold };
                        let rim = Stroke::new(1.5_f32, Color32::from_rgb(40, 24, 8));
                        match h {
                            5 => {
                                painter.circle(q, size + 1.0, fill, rim);
                            }
                            4 | 6 => {
                                let s = if h == 4 { -1.0 } else { 1.0 };
                                painter.add(Shape::convex_polygon(vec![q + Vec2::new(0.0, s * (size + 3.0)), q + Vec2::new(-size - 1.0, -s * size * 0.6), q + Vec2::new(size + 1.0, -s * size * 0.6)], fill, rim));
                            }
                            _ => {
                                painter.rect(egui::Rect::from_center_size(q, Vec2::splat(size * 2.0)), 2.0, fill, rim);
                            }
                        }
                        if near {
                            said = Some((q, tip));
                        }
                    }
                }
                if let Some((q, tip)) = said {
                    let at = q + Vec2::new(14.0, -24.0);
                    let size = painter.layout_no_wrap(tip.to_string(), FontId::proportional(12.0), Color32::WHITE).size();
                    painter.rect_filled(egui::Rect::from_min_size(at - Vec2::new(4.0, 2.0), size + Vec2::new(8.0, 4.0)), 4.0, Color32::from_black_alpha(190));
                    painter.text(at, Align2::LEFT_TOP, tip, FontId::proportional(12.0), Color32::WHITE);
                    ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
                }
                // the handle in hand: how far the pointer has taken it, in mm along the way it goes
                if let (Some((k, h)), true) = (self.clamp_grab, response.dragged()) {
                    let d = response.drag_delta();
                    let o = project([0.0; 3]);
                    let per_mm = |axis: V3| project(axis) - o;
                    let along = |axis: V3| {
                        let s = per_mm(axis);
                        if s.length_sq() > 0.0025 { (d.dot(s) / s.length_sq()) as f64 } else { 0.0 }
                    };
                    let by = match h {
                        0 | 1 => [along([1.0, 0.0, 0.0]), 0.0],
                        2 | 3 => [along([0.0, 1.0, 0.0]), 0.0],
                        4 | 6 => [along([0.0, 0.0, 1.0]), 0.0],
                        _ => {
                            // across the top of the stock: the two directions worked out together
                            let (sx, sy) = (per_mm([1.0, 0.0, 0.0]), per_mm([0.0, 1.0, 0.0]));
                            let det = sx.x * sy.y - sy.x * sx.y;
                            if det.abs() > 1e-4 { [((d.x * sy.y - sy.x * d.y) / det) as f64, ((sx.x * d.y - d.x * sx.y) / det) as f64] } else { [0.0, 0.0] }
                        }
                    };
                    if by != [0.0, 0.0] {
                        resp.clamp_drag = Some((k, h, by));
                    }
                    ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                }
            }
        }

        // ---- the drawing's wireframe: lines, arcs and circles, in place over the part ----
        let mut wire_under_pointer: Option<usize> = None;
        if let (Some(wires), true) = (&self.wires, self.show_wires) {
            let shown: Vec<Vec<Pos2>> = wires
                .iter()
                .map(|(pts, closed)| {
                    let mut line: Vec<Pos2> = pts.iter().map(|p| project(*p)).collect();
                    if *closed && !line.is_empty() {
                        line.push(line[0]);
                    }
                    line
                })
                .collect();
            if let Some(m) = response.hover_pos() {
                let mut best = 7.0f32 * 7.0;
                for (k, line) in shown.iter().enumerate() {
                    for seg in line.windows(2) {
                        let ab = seg[1] - seg[0];
                        let t = if ab.length_sq() > 0.0 { ((m - seg[0]).dot(ab) / ab.length_sq()).clamp(0.0, 1.0) } else { 0.0 };
                        let d = (seg[0] + ab * t - m).length_sq();
                        if d < best {
                            best = d;
                            wire_under_pointer = Some(k);
                        }
                    }
                }
            }
            let plain = if dark { Color32::from_rgb(196, 204, 218) } else { Color32::from_rgb(52, 60, 76) };
            let chosen = ui.visuals().selection.bg_fill;
            let picked = if dark { Color32::from_rgb(120, 200, 255) } else { Color32::from_rgb(0, 110, 200) };
            for (k, line) in shown.into_iter().enumerate() {
                let stroke = match self.wire_state.get(k).copied().unwrap_or(0) {
                    2 => Stroke::new(2.6_f32, picked),
                    1 => Stroke::new(2.0_f32, chosen),
                    _ => Stroke::new(1.3_f32, plain),
                };
                let stroke = if wire_under_pointer == Some(k) { Stroke::new(stroke.width + 1.2, Color32::WHITE) } else { stroke };
                painter.add(Shape::line(line, stroke));
            }
        }

        // ---- toolpath --------------------------------------------------------
        let mut shapes: Vec<Shape> = Vec::new();
        let mut run: Vec<Pos2> = Vec::new();
        let mut run_color = Color32::TRANSPARENT;
        let mut run_width = 1.0f32;
        let mut selected: Vec<[Pos2; 2]> = Vec::new();
        let flush = |run: &mut Vec<Pos2>, shapes: &mut Vec<Shape>, color: Color32, width: f32| {
            if run.len() >= 2 {
                shapes.push(Shape::line(std::mem::take(run), Stroke::new(width, color)));
            } else {
                run.clear();
            }
        };
        let mut tool_pos: Option<Pos2> = None;
        for (i, s) in segs.iter().enumerate() {
            if !self.show_path {
                break;
            }
            if (s.kind == MoveKind::Rapid && !self.show_rapids) || hidden(s) {
                flush(&mut run, &mut shapes, run_color, run_width);
                continue;
            }
            let a_px = project(s.from);
            let b_px = project(s.to);
            let done = !sim_active || i < sim_idx;
            let (mut color, width) = match s.kind {
                MoveKind::Rapid => (col.rapid, 1.0),
                k => (col.kind(k), 1.6),
            };
            if !done {
                if i == sim_idx {
                    // draw the finished part of the current move, then the rest as pending
                    let mid = a_px + (b_px - a_px) * sim_frac as f32;
                    flush(&mut run, &mut shapes, run_color, run_width);
                    shapes.push(Shape::line_segment([a_px, mid], Stroke::new(width, color)));
                    shapes.push(Shape::line_segment([mid, b_px], Stroke::new(1.0_f32, col.pending)));
                    tool_pos = Some(mid);
                    continue;
                }
                color = col.pending;
            }
            if s.line == cursor_line {
                selected.push([a_px, b_px]);
            }
            let contiguous = run.last().map_or(false, |l| (*l - a_px).length_sq() < 0.25);
            if !contiguous || color != run_color || width != run_width {
                flush(&mut run, &mut shapes, run_color, run_width);
                run_color = color;
                run_width = width;
                run.push(a_px);
            }
            // drop points that would land on the same pixel
            if run.len() < 2 || (run[run.len() - 1] - b_px).length_sq() >= 0.09 {
                run.push(b_px);
            }
        }
        flush(&mut run, &mut shapes, run_color, run_width);
        painter.extend(shapes);
        for seg in &selected {
            painter.line_segment(*seg, Stroke::new(3.0_f32, col.selected));
        }
        if let Some(last) = selected.last() {
            painter.circle_filled(last[1], 3.5, col.selected);
        }

        // tool direction along the path, thinned out so long programs stay readable
        if rotary && tilt && self.show_axis && self.show_path {
            let cutting: usize = segs.iter().filter(|s| s.kind != MoveKind::Rapid && !hidden(s)).count();
            let stride = (cutting / 1500).max(1);
            let len = 16.0 / zoom;
            let c = Color32::from_rgba_unmultiplied(col.selected.r(), col.selected.g(), col.selected.b(), 150);
            let mut k = 0;
            for sg in segs.iter().filter(|s| s.kind != MoveKind::Rapid && !hidden(s)) {
                k += 1;
                if k % stride != 0 {
                    continue;
                }
                let ax = if sg.mode == MODE_LIVE_AXIAL { [1.0, 0.0, 0.0] } else { axis_of(sg.rot_to) };
                let tip = sg.to;
                painter.line_segment(
                    [project(tip), project([tip[0] + ax[0] * len, tip[1] + ax[1] * len, tip[2] + ax[2] * len])],
                    Stroke::new(1.0_f32, c),
                );
            }
        }
        // ---- the tool itself, to scale, where the simulation has it ---------------
        let at_end = !sim_active && self.sim_t >= total && total > 0.0;
        let tool_at = self.sim_pos.or_else(|| at_end.then(|| segs.last().map(|s| s.to)).flatten());
        if let (true, Some(p), false) = (self.show_tool, tool_at, segs.is_empty()) {
            let sg = &segs[sim_idx.min(segs.len() - 1)];
            let shape = tool_lookup(&self.tools, &self.tool_hints, sg.tool);
            let body = self.cam_bodies.get(&sg.tool).filter(|_| self.head.is_some()).or(self.bodies.get(&sg.tool)).copied().unwrap_or_else(|| ToolBody::guess(shape));
            let rot_now = self.sim_rot.map(|r| r.map(|v| v as f32)).unwrap_or(sg.rot_to);
            let ax = if sg.mode == MODE_LIVE_AXIAL { [1.0, 0.0, 0.0] } else { axis_of(rot_now) };
            let view = [
                r[1] * u[2] - r[2] * u[1],
                r[2] * u[0] - r[0] * u[2],
                r[0] * u[1] - r[1] * u[0],
            ];
            if sg.mode == MODE_TURN {
                let form = LatheTool::of(shape, self.tool_notes.get(&sg.tool).map(|n| n.as_str()));
                let (toward, bore) = if form.along_the_spindle() { lathe_run(segs, sim_idx.min(segs.len() - 1)) } else { (1.0, 0.0) };
                self.lathe_drawn = Some((form, toward));
                draw_lathe_tool(&painter, project, view, p, ax, shape, &body, form, toward, bore);
            } else {
                draw_tool(&painter, project, view, light, p, ax, shape, &body);
                // the machine's head above it, where the tool stands upright
                if let (Some(head), true, true) = (&self.head, self.show_machine, ax[2] > 0.9999 && sg.mode != MODE_LIVE_AXIAL) {
                    if let Some(wrong) = draw_head(&painter, project, p, head, sg.tool, dark) {
                        painter.text(project([p[0], p[1], p[2]]) + Vec2::new(12.0, -4.0), Align2::LEFT_BOTTOM, wrong, FontId::proportional(13.0), Color32::from_rgb(226, 62, 52));
                    }
                }
                // leaning: the nose and the head as the round bodies the check takes them for
                if let (Some(head), true, true) = (&self.head, self.show_machine, ax[2] <= 0.9999 && sg.mode != MODE_LIVE_AXIAL) {
                    if let Some(wrong) = draw_head_leaning(&painter, project, p, ax, head, sg.tool, dark) {
                        painter.text(project([p[0], p[1], p[2]]) + Vec2::new(12.0, -4.0), Align2::LEFT_BOTTOM, wrong, FontId::proportional(13.0), Color32::from_rgb(226, 62, 52));
                    }
                }
            }
        } else if let Some(p) = tool_at {
            // tool hidden: a small marker so the position is still visible
            let t = project(p);
            painter.add(Shape::convex_polygon(vec![t, t + Vec2::new(-6.0, -16.0), t + Vec2::new(6.0, -16.0)], col.tool, Stroke::NONE));
        }
        let _ = tool_pos;

        // ---- drawing with the mouse: where the pointer is on the drawing's plane -----------
        if let Some(h) = self.draw_plane {
            // the view is a flat projection, so a place on the screen is a place on the plane
            // unless the plane is seen edge on
            let (o, ex, ey) = (project([0.0, 0.0, h]), project([1.0, 0.0, h]), project([0.0, 1.0, h]));
            let (a, b, c, d) = ((ex.x - o.x) as f64, (ey.x - o.x) as f64, (ex.y - o.y) as f64, (ey.y - o.y) as f64);
            let det = a * d - b * c;
            let on_plane = |m: Pos2| -> Option<[f64; 2]> {
                let (u, v) = ((m.x - o.x) as f64, (m.y - o.y) as f64);
                (det.abs() > 1e-3).then(|| [(u * d - b * v) / det, (a * v - c * u) / det])
            };
            resp.hover_at = response.hover_pos().and_then(on_plane);
            let ink = if dark { Color32::from_rgb(255, 196, 64) } else { Color32::from_rgb(200, 120, 0) };
            for (pts, closed) in &self.ghost {
                let mut line: Vec<Pos2> = pts.iter().map(|p| project(*p)).collect();
                if *closed && !line.is_empty() {
                    line.push(line[0]);
                }
                for q in &line {
                    painter.circle_filled(*q, 2.5, ink);
                }
                painter.add(Shape::line(line, Stroke::new(1.8_f32, ink)));
            }
            if let Some(q) = resp.hover_at {
                // a small cross where the next click would land, and its place in numbers
                let m = project([q[0], q[1], h]);
                painter.line_segment([m + Vec2::new(-7.0, 0.0), m + Vec2::new(7.0, 0.0)], Stroke::new(1.0_f32, ink));
                painter.line_segment([m + Vec2::new(0.0, -7.0), m + Vec2::new(0.0, 7.0)], Stroke::new(1.0_f32, ink));
            }
            if response.clicked() {
                resp.clicked_at = response.interact_pointer_pos().and_then(on_plane);
                resp.clicked_wire = wire_under_pointer;
            }
        }

        // ---- the faces picked so far, edged in the highlight colour ---------------------------
        for l in &self.face_marks {
            let mut line: Vec<Pos2> = l.iter().map(|p| project(*p)).collect();
            if let Some(first) = line.first().copied() {
                line.push(first);
            }
            painter.add(Shape::line(line, Stroke::new(2.6_f32, col.selected)));
        }
        // ---- while faces are picked: the face under the pointer is edged, so it is plain what a click takes ----
        let eye = [r[1] * u[2] - r[2] * u[1], r[2] * u[0] - r[0] * u[2], r[0] * u[1] - r[1] * u[0]];
        // an edge or a corner near the pointer comes first: the point it stands for, what it is, and its line
        let mut snap: Option<([f64; 3], u8)> = None;
        let mut snap_edge: Option<([f64; 3], [f64; 3], bool)> = None;
        if let (true, Some(edges), Some(m)) = (self.pick_faces && self.pick_points && self.draw_plane.is_none(), self.model_edges.clone(), response.hover_pos()) {
            let flat = |p: [f32; 3]| project([p[0] as f64, p[1] as f64, p[2] as f64]);
            let mut best: Option<(f32, usize)> = None;
            for (k, e) in edges.iter().enumerate() {
                // (an edge both of whose faces look away is on the far side of the part)
                let faces_eye = e.n.iter().any(|n| n[0] as f64 * eye[0] + n[1] as f64 * eye[1] + n[2] as f64 * eye[2] > 0.02);
                if !faces_eye {
                    continue;
                }
                let (a, b) = (flat(e.a), flat(e.b));
                let ab = b - a;
                let t = if ab.length_sq() > 0.0 { ((m - a).dot(ab) / ab.length_sq()).clamp(0.0, 1.0) } else { 0.0 };
                let d = (a + ab * t - m).length();
                if d < 11.0 && best.is_none_or(|b| d < b.0) {
                    best = Some((d, k));
                }
            }
            match best {
                Some((_, k)) => {
                    if self.hover_edge.as_ref().is_none_or(|h| h.0 != k) {
                        let (run, closed) = bicam::cam::mesh::edge_run(&edges, k);
                        self.hover_edge = Some((k, run, closed));
                    }
                    if let Some((_, run, closed)) = &self.hover_edge {
                        let line: Vec<Pos2> = run.iter().map(|p| flat(*p)).chain(closed.then(|| flat(run[0]))).collect();
                        // near an end of an open edge, it is the corner that is meant
                        let ends = if *closed || self.pick_edges_only { Vec::new() } else { vec![run[0], run[run.len() - 1]] };
                        // (straight: as long from end to end as it is along its pieces)
                        let f = |p: [f32; 3]| [p[0] as f64, p[1] as f64, p[2] as f64];
                        let far = |a: [f64; 3], b: [f64; 3]| ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
                        let (first, last) = (f(run[0]), f(run[run.len() - 1]));
                        let along: f64 = run.windows(2).map(|w| far(f(w[0]), f(w[1]))).sum();
                        snap_edge = Some((first, last, !*closed && (along - far(first, last)).abs() < 1e-3 * along.max(1.0)));
                        let corner = ends.into_iter().map(|p| ((flat(p) - m).length(), p)).filter(|c| c.0 < 13.0).min_by(|a, b| a.0.total_cmp(&b.0));
                        let point = match corner {
                            Some((_, p)) => Some(([p[0] as f64, p[1] as f64, p[2] as f64], 0)),
                            None => bicam::cam::mesh::edge_point(run, *closed).map(|p| (p, if *closed { 2 } else { 1 })),
                        };
                        if let Some((p, kind)) = point {
                            if kind != 0 {
                                painter.add(Shape::line(line.clone(), Stroke::new(6.0_f32, Color32::from_black_alpha(140))));
                                painter.add(Shape::line(line, Stroke::new(3.5_f32, col.selected)));
                            }
                            let q = project(p);
                            painter.circle_filled(q, 8.0, Color32::from_black_alpha(170));
                            painter.circle_filled(q, 5.5, col.selected);
                            painter.circle_stroke(q, 11.0, Stroke::new(1.5_f32, col.selected));
                            let label = if self.pick_edges_only { "this edge" } else { ["corner", "middle of this edge", "centre of this rim"][kind as usize] };
                            let at = q + Vec2::new(14.0, -22.0);
                            let size = painter.layout_no_wrap(label.to_string(), FontId::proportional(12.0), col.selected).size();
                            painter.rect_filled(egui::Rect::from_min_size(at - Vec2::new(4.0, 2.0), size + Vec2::new(8.0, 4.0)), 4.0, Color32::from_black_alpha(170));
                            painter.text(at, Align2::LEFT_TOP, label, FontId::proportional(12.0), col.selected);
                            ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
                            snap = Some((p, kind));
                        }
                    }
                }
                None => self.hover_edge = None,
            }
        } else {
            self.hover_edge = None;
        }
        if snap.is_some() {
            self.hover_face = None;
        } else if let (true, Some(model)) = (self.pick_faces && self.draw_plane.is_none(), self.model.clone()) {
            let under = response.hover_pos().and_then(|m| model.pick([m.x, m.y], eye, |p| { let q = project([p[0] as f64, p[1] as f64, p[2] as f64]); [q.x, q.y] }));
            match under {
                Some(tri) => {
                    // (the edge is worked out again only when the pointer moves on to another face)
                    let same = self.hover_face.as_ref().is_some_and(|(_, edge)| !edge.is_empty()) && self.hover_face.as_ref().is_some_and(|(t, _)| model.face_tris(*t).contains(&tri));
                    if !same {
                        let tris = model.face_tris(tri);
                        self.hover_face = Some((tri, model.outline_of(&tris)));
                    }
                }
                None => self.hover_face = None,
            }
            if let Some((_, edge)) = &self.hover_face {
                for l in edge {
                    let mut line: Vec<Pos2> = l.iter().map(|p| project([p[0] as f64, p[1] as f64, p[2] as f64])).collect();
                    if let Some(first) = line.first().copied() {
                        line.push(first);
                    }
                    painter.add(Shape::line(line.clone(), Stroke::new(5.0_f32, Color32::from_black_alpha(140))));
                    painter.add(Shape::line(line, Stroke::new(3.0_f32, col.selected)));
                }
                ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
            }
        } else {
            self.hover_face = None;
        }
        // ---- the same on a fixture read from a model file, when the zero may be put on one: a corner, an edge or
        // a rim of it near the pointer, or else the face of it under the pointer. What is on the part, and an
        // outline of the drawing, come first: the fixture is under them ----
        let mut on_fixture: Option<(usize, [f64; 3], u8, Option<(V3, V3)>)> = None;
        if let (true, None, true, true, Some(m)) = (self.pick_fixtures && self.draw_plane.is_none(), snap, self.hover_face.is_none(), wire_under_pointer.is_none(), response.hover_pos()) {
            let flat = |p: [f32; 3]| project([p[0] as f64, p[1] as f64, p[2] as f64]);
            let mut best: Option<(f32, usize, usize)> = None;
            for (f, fixture) in self.fixtures.iter().enumerate() {
                for (k, e) in fixture.3.iter().enumerate() {
                    // (an edge both of whose faces look away is on the far side of the fixture)
                    if !e.n.iter().any(|n| n[0] as f64 * eye[0] + n[1] as f64 * eye[1] + n[2] as f64 * eye[2] > 0.02) {
                        continue;
                    }
                    let (a, b) = (flat(e.a), flat(e.b));
                    let ab = b - a;
                    let t = if ab.length_sq() > 0.0 { ((m - a).dot(ab) / ab.length_sq()).clamp(0.0, 1.0) } else { 0.0 };
                    let d = (a + ab * t - m).length();
                    if d < 11.0 && best.is_none_or(|b| d < b.0) {
                        best = Some((d, f, k));
                    }
                }
            }
            // what is lit up: lines, a dot, and what it is
            let mut lit: Option<(Vec<Vec<Pos2>>, Option<V3>, &str)> = None;
            if let Some((_, f, k)) = best {
                self.hover_fixture_face = None;
                let key = self.fixtures[f].1;
                if self.hover_fixture.as_ref().is_none_or(|h| (h.0, h.1) != (key, k)) {
                    let (run, closed) = bicam::cam::mesh::edge_run(&self.fixtures[f].3, k);
                    self.hover_fixture = Some((key, k, run, closed));
                }
                if let Some((_, _, run, closed)) = &self.hover_fixture {
                    // near an end of an open edge, it is the corner that is meant
                    let ends = if *closed || run.is_empty() { Vec::new() } else { vec![run[0], run[run.len() - 1]] };
                    let corner = ends.into_iter().map(|p| ((flat(p) - m).length(), p)).filter(|c| c.0 < 13.0).min_by(|a, b| a.0.total_cmp(&b.0));
                    let point = match corner {
                        Some((_, p)) => Some(([p[0] as f64, p[1] as f64, p[2] as f64], 0u8)),
                        None => bicam::cam::mesh::edge_point(run, *closed).map(|p| (p, if *closed { 2 } else { 1 })),
                    };
                    if let Some((p, kind)) = point {
                        let line: Vec<Pos2> = run.iter().map(|q| flat(*q)).chain(closed.then(|| flat(run[0]))).collect();
                        lit = Some((if kind != 0 { vec![line] } else { Vec::new() }, Some(p), ["corner of the fixture", "middle of this edge of the fixture", "centre of this rim of the fixture"][kind as usize]));
                        on_fixture = Some((self.fixtures[f].0, p, kind, None));
                    }
                }
            } else {
                self.hover_fixture = None;
                let mut over = None;
                for fixture in &self.fixtures {
                    if let Some(tri) = fixture.2.pick([m.x, m.y], eye, |p| { let q = project([p[0] as f64, p[1] as f64, p[2] as f64]); [q.x, q.y] }) {
                        over = Some((fixture.0, fixture.1, fixture.2.clone(), tri));
                        break;
                    }
                }
                match over {
                    Some((clamp, key, mesh, tri)) => {
                        // (the face is worked out again only when the pointer moves on to another)
                        if self.hover_fixture_face.as_ref().is_none_or(|h| h.0 != key || !h.1.contains(&tri)) {
                            let tris = mesh.face_tris(tri);
                            self.hover_fixture_face = mesh.bounds_of(&tris).map(|b| (key, tris.clone(), mesh.outline_of(&tris), b));
                        }
                        if let Some((_, _, edge, (lo, hi))) = &self.hover_fixture_face {
                            let lines = edge.iter().map(|l| l.iter().map(|p| flat(*p)).chain(l.first().map(|p| flat(*p))).collect()).collect();
                            lit = Some((lines, None, "this face of the fixture"));
                            on_fixture = Some((clamp, [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, hi[2]], 3, Some((*lo, *hi))));
                        }
                    }
                    None => self.hover_fixture_face = None,
                }
            }
            if let Some((lines, dot, label)) = lit {
                for line in lines {
                    painter.add(Shape::line(line.clone(), Stroke::new(6.0_f32, Color32::from_black_alpha(140))));
                    painter.add(Shape::line(line, Stroke::new(3.5_f32, col.selected)));
                }
                let q = match dot {
                    Some(p) => {
                        let q = project(p);
                        painter.circle_filled(q, 8.0, Color32::from_black_alpha(170));
                        painter.circle_filled(q, 5.5, col.selected);
                        painter.circle_stroke(q, 11.0, Stroke::new(1.5_f32, col.selected));
                        q
                    }
                    None => m,
                };
                let at = q + Vec2::new(14.0, -22.0);
                let size = painter.layout_no_wrap(label.to_string(), FontId::proportional(12.0), col.selected).size();
                painter.rect_filled(egui::Rect::from_min_size(at - Vec2::new(4.0, 2.0), size + Vec2::new(8.0, 4.0)), 4.0, Color32::from_black_alpha(170));
                painter.text(at, Align2::LEFT_TOP, label, FontId::proportional(12.0), col.selected);
                ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
            }
        } else {
            self.hover_fixture = None;
            self.hover_fixture_face = None;
        }
        // ---- the work zero, marked on top of everything so that it is seen even inside the part ----
        if let Some(name) = &self.zero_name {
            let o = project([0.0; 3]);
            let len = 34.0 / zoom;
            for (axis, c, letter) in [([len, 0.0, 0.0], Color32::from_rgb(235, 80, 80), "X"), ([0.0, len, 0.0], Color32::from_rgb(80, 200, 80), "Y"), ([0.0, 0.0, len], Color32::from_rgb(90, 140, 255), "Z")] {
                let tip = project(axis);
                if (tip - o).length() > 4.0 {
                    painter.line_segment([o, tip], Stroke::new(4.5_f32, Color32::from_black_alpha(150)));
                    painter.line_segment([o, tip], Stroke::new(2.5_f32, c));
                    painter.text(tip + (tip - o).normalized() * 8.0, Align2::CENTER_CENTER, letter, FontId::proportional(12.0), c);
                }
            }
            painter.circle_filled(o, 6.5, Color32::from_black_alpha(170));
            painter.circle_filled(o, 4.5, col.selected);
            let label = format!("{} zero", name);
            let at = o + Vec2::new(10.0, 12.0);
            let size = painter.layout_no_wrap(label.clone(), FontId::proportional(12.0), col.selected).size();
            painter.rect_filled(egui::Rect::from_min_size(at - Vec2::new(4.0, 2.0), size + Vec2::new(8.0, 4.0)), 4.0, Color32::from_black_alpha(170));
            painter.text(at, Align2::LEFT_TOP, label, FontId::proportional(12.0), col.selected);
        }
        // ---- collisions: each ringed in red where it first happens, over everything else -----------
        for (n, (p, shown)) in self.hit_marks.iter().enumerate() {
            let q = project(*p);
            let red = Color32::from_rgb(240, 70, 70);
            let size = if *shown { 13.0 } else { 8.0 };
            painter.circle_filled(q, size + 2.0, Color32::from_black_alpha(150));
            painter.circle_stroke(q, size, Stroke::new(if *shown { 3.0_f32 } else { 2.0_f32 }, red));
            let k = size * 0.5;
            painter.line_segment([q + Vec2::new(-k, -k), q + Vec2::new(k, k)], Stroke::new(2.0_f32, red));
            painter.line_segment([q + Vec2::new(-k, k), q + Vec2::new(k, -k)], Stroke::new(2.0_f32, red));
            if *shown {
                let label = format!("collision {}", n + 1);
                let at = q + Vec2::new(16.0, -24.0);
                let size = painter.layout_no_wrap(label.clone(), FontId::proportional(12.0), red).size();
                painter.rect_filled(egui::Rect::from_min_size(at - Vec2::new(4.0, 2.0), size + Vec2::new(8.0, 4.0)), 4.0, Color32::from_black_alpha(190));
                painter.text(at, Align2::LEFT_TOP, label, FontId::proportional(12.0), Color32::WHITE);
            }
        }
        // ---- what a click will do, while something is being picked ---------------------------
        if let Some(hint) = &self.pick_hint {
            let font = FontId::proportional(15.0);
            let size = painter.layout_no_wrap(hint.clone(), font.clone(), Color32::WHITE).size();
            let at = egui::pos2(rect.center().x - size.x / 2.0, rect.top() + 34.0);
            painter.rect_filled(egui::Rect::from_min_size(at - Vec2::new(12.0, 7.0), size + Vec2::new(24.0, 14.0)), 8.0, Color32::from_rgb(20, 36, 64));
            painter.rect_stroke(egui::Rect::from_min_size(at - Vec2::new(12.0, 7.0), size + Vec2::new(24.0, 14.0)), 8.0, Stroke::new(1.5_f32, col.selected));
            painter.text(at, Align2::LEFT_TOP, hint, font, Color32::WHITE);
        }
        // ---- click to select -------------------------------------------------
        if self.draw_plane.is_some() {
            // (clicks are for drawing: none of them picks a line of the program)
        } else if let (Some(point), true) = (snap, response.clicked()) {
            // an edge or a corner was under the pointer: that, and not the face behind it
            resp.clicked_point = Some(point);
            resp.clicked_edge = snap_edge.filter(|_| point.1 != 0);
        } else if let (Some(hit), true) = (on_fixture, response.clicked()) {
            // a fixture, where nothing of the part or the drawing was under the pointer
            resp.clicked_fixture = Some(hit);
        } else if let (true, Some(model), true) = (self.pick_faces, self.model.as_ref(), response.clicked()) {
            // the face of the model under the pointer: of the triangles drawn there, the one nearest the eye
            if let Some(m) = response.interact_pointer_pos() {
                resp.clicked_face = model.pick([m.x, m.y], eye, |p| { let q = project([p[0] as f64, p[1] as f64, p[2] as f64]); [q.x, q.y] });
            }
        } else if response.clicked() && wire_under_pointer.is_some() {
            // a click on the drawing picks that outline; it is not a click on the path
            resp.clicked_wire = wire_under_pointer;
        } else if response.clicked() {
            if let Some(p) = response.interact_pointer_pos() {
                let mut best = (12.0f32 * 12.0, None);
                for s in segs {
                    if (s.kind == MoveKind::Rapid && !self.show_rapids) || hidden(s) {
                        continue;
                    }
                    let (a, b) = (project(s.from), project(s.to));
                    let ab = b - a;
                    let t = if ab.length_sq() > 0.0 { ((p - a).dot(ab) / ab.length_sq()).clamp(0.0, 1.0) } else { 0.0 };
                    let d = (a + ab * t - p).length_sq();
                    if d < best.0 {
                        best = (d, Some(s.line));
                    }
                }
                resp.clicked_line = best.1;
            }
        }

        // ---- overlays --------------------------------------------------------
        if let Some((note, bad)) = &solid_note {
            let color = if *bad { col.tool } else { col.text };
            painter.text(rect.left_top() + Vec2::new(8.0, if self.cad_grid { 24.0 } else { 8.0 }), Align2::LEFT_TOP, note, FontId::proportional(12.0), color);
        }
        // ---- the view gizmo: which way the axes point, and a click to look along one ----
        if self.cad_grid && rect.width() > 260.0 && rect.height() > 220.0 {
            let (r, u) = self.basis();
            // towards the viewer
            let w = [r[1] * u[2] - r[2] * u[1], r[2] * u[0] - r[0] * u[2], r[0] * u[1] - r[1] * u[0]];
            let c = rect.right_top() + Vec2::new(-66.0, 66.0);
            let (disc, arm, ball) = (54.0f32, 31.0f32, 11.5f32);
            let dark_bg = col.bg.r() < 128;
            let rim = if dark_bg { Color32::from_rgb(64, 70, 83) } else { Color32::from_rgb(190, 195, 205) };
            painter.circle(c, disc, col.bg.gamma_multiply(0.92).linear_multiply(0.86), Stroke::new(1.5_f32, rim));
            const AXES: [(V3, Color32, &str); 3] = [
                ([1.0, 0.0, 0.0], Color32::from_rgb(222, 62, 62), "X"),
                ([0.0, 1.0, 0.0], Color32::from_rgb(58, 168, 62), "Y"),
                ([0.0, 0.0, 1.0], Color32::from_rgb(62, 104, 232), "Z"),
            ];
            // the six ends, farthest first so nearer ones lie over them
            let mut ends: Vec<(f64, usize, bool, Pos2)> = Vec::new();
            for (k, (d, _, _)) in AXES.iter().enumerate() {
                for positive in [true, false] {
                    let sgn = if positive { 1.0 } else { -1.0 };
                    let dot = |v: V3| (d[0] * v[0] + d[1] * v[1] + d[2] * v[2]) * sgn;
                    ends.push((dot(w), k, positive, c + Vec2::new(dot(r) as f32, -dot(u) as f32) * arm));
                }
            }
            ends.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut look: Option<(f64, f64)> = None;
            let mut centre_drawn = false;
            for (depth, k, positive, at) in ends {
                if depth >= 0.0 && !centre_drawn {
                    painter.circle_filled(c, 4.5, Color32::from_gray(225));
                    centre_drawn = true;
                }
                let (_, color, name) = AXES[k];
                let hit = ui.interact(Rect::from_center_size(at, Vec2::splat(ball * 2.0)), ui.id().with(("view_gizmo", k, positive)), egui::Sense::click());
                let lit = hit.hovered();
                if positive {
                    painter.line_segment([c, at], Stroke::new(5.0_f32, color));
                    painter.circle_filled(at, if lit { ball + 1.5 } else { ball }, color);
                    painter.text(at, Align2::CENTER_CENTER, name, FontId::proportional(13.0), Color32::WHITE);
                } else {
                    let dim = color.gamma_multiply(if lit { 1.0 } else { 0.7 });
                    let tip = at - (at - c).normalized() * 6.0;
                    if (at - c).length() > 7.0 {
                        painter.line_segment([c, tip], Stroke::new(4.0_f32, dim));
                    }
                    painter.circle(at, 6.5, col.bg, Stroke::new(3.0_f32, dim));
                }
                let side = format!("{}{}", if positive { "+" } else { "-" }, name);
                if hit.on_hover_text(format!("Look at the part from {}", side)).clicked() {
                    use std::f64::consts::{FRAC_PI_2, PI};
                    look = Some(match (k, positive) {
                        (0, true) => (FRAC_PI_2, 0.0),
                        (0, false) => (-FRAC_PI_2, 0.0),
                        (1, true) => (PI, 0.0),
                        (1, false) => (0.0, 0.0),
                        (_, true) => (0.0, FRAC_PI_2),
                        (_, false) => (0.0, -FRAC_PI_2),
                    })
                    // (along the axis as it is shown: the view is turned by this much more, to stay on the part)
                    .map(|(yaw, elev)| (yaw - self.view_turn(), elev));
                }
            }
            if !centre_drawn {
                painter.circle_filled(c, 4.5, Color32::from_gray(225));
            }
            // home: back to the three-quarter view
            let hc = c + Vec2::new(-disc * 0.72, -disc * 0.72);
            let home = ui.interact(Rect::from_center_size(hc, Vec2::splat(26.0)), ui.id().with("view_gizmo_home"), egui::Sense::click());
            painter.circle(hc, 13.0, col.bg.linear_multiply(0.86), Stroke::new(1.5_f32, rim));
            let ink = if home.hovered() { Color32::WHITE } else { Color32::from_gray(215) };
            painter.add(Shape::convex_polygon(vec![hc + Vec2::new(-7.0, -1.0), hc + Vec2::new(0.0, -7.5), hc + Vec2::new(7.0, -1.0)], ink, Stroke::NONE));
            painter.rect_filled(Rect::from_min_max(hc + Vec2::new(-5.0, -1.5), hc + Vec2::new(5.0, 6.0)), 1.0, ink);
            painter.rect_filled(Rect::from_min_max(hc + Vec2::new(-1.5, 1.5), hc + Vec2::new(1.5, 6.0)), 0.5, col.bg.linear_multiply(0.86));
            if home.on_hover_text("Home: the three-quarter view, fitted to the part").clicked() {
                look = Some((-0.6, f64::NAN));
            }
            if let Some((yaw, elev)) = look {
                self.mode = ViewMode::Iso;
                self.yaw = yaw;
                self.elev = if elev.is_nan() { Preview::default().elev } else { elev };
                self.auto_fit = true;
                self.fit_pending = true;
                ui.ctx().request_repaint();
            }
        }
        // ---- which colour is which tool ----------------------------------------------
        if let (Some([left, deep, right]), true) = (compare_stats, self.solid && self.compare) {
            let tol = self.compare_tol;
            let rows: [([f32; 3], String); 3] = [
                (compare_color(0.0, tol), format!("Within {} mm of the model: {:.0}%", tol, right)),
                (compare_color(tol + 1.0, tol), if left > tol { format!("Material left: up to {:.2} mm", left) } else { "Material left: none".to_string() }),
                (compare_color(-tol - 0.4, tol), if deep > tol { format!("Cut too deep: up to {:.2} mm", deep) } else { "Cut too deep: nowhere".to_string() }),
            ];
            let font = FontId::proportional(12.0);
            let galleys: Vec<_> = rows.iter().map(|(_, text)| painter.layout_no_wrap(text.clone(), font.clone(), col.text)).collect();
            let (row_h, pad, swatch) = (17.0f32, 7.0f32, 11.0f32);
            let width = galleys.iter().map(|g| g.size().x).fold(60.0f32, f32::max) + swatch + 7.0 + pad * 2.0;
            let panel = egui::Rect::from_min_size(rect.right_top() + Vec2::new(-width - 8.0, if self.cad_grid { 136.0 } else { 104.0 }), Vec2::new(width, rows.len() as f32 * row_h + pad * 2.0));
            painter.rect(panel, 5.0, col.bg.gamma_multiply(0.86), Stroke::new(1.0_f32, col.grid_major));
            let mut y = panel.top() + pad;
            for ((c, _), galley) in rows.iter().zip(galleys) {
                let sw = egui::Rect::from_min_size(egui::pos2(panel.left() + pad, y + (row_h - swatch) / 2.0), Vec2::splat(swatch));
                painter.rect_filled(sw, 2.0, shade(*c, 0.95));
                painter.galley(egui::pos2(sw.right() + 7.0, y + (row_h - galley.size().y) / 2.0), galley, col.text);
                y += row_h;
            }
        } else if self.solid && self.tool_colors && !segs.is_empty() {
            let mut seen: Vec<u32> = Vec::new();
            for s in segs.iter().filter(|s| s.kind != MoveKind::Rapid) {
                if !seen.contains(&s.tool) {
                    seen.push(s.tool);
                }
            }
            const MOST: usize = 14;
            let font = FontId::proportional(12.0);
            let rows: Vec<(u32, String)> = seen
                .iter()
                .take(MOST)
                .map(|&t| {
                    let what = match self.tool_notes.get(&t) {
                        Some(n) if n.chars().count() > 30 => n.chars().take(29).chain("…".chars()).collect(),
                        Some(n) => n.clone(),
                        None if a.stats.lathe => String::new(),
                        None => {
                            let shape = tool_lookup(&self.tools, &self.tool_hints, t);
                            format!("{} mm {}", shape.diameter, shape.kind.name())
                        }
                    };
                    match self.wire_kerf {
                        Some(k) => (t, format!("{}, {:.2} mm slot", self.kerf_name, k)),
                        None => (t, if what.is_empty() { format!("T{}", t) } else { format!("T{}  {}", t, what) }),
                    }
                })
                .collect();
            let more = seen.len().saturating_sub(MOST);
            let galleys: Vec<_> = rows.iter().map(|(_, text)| painter.layout_no_wrap(text.clone(), font.clone(), col.text)).collect();
            let (row_h, pad, swatch) = (17.0f32, 7.0f32, 11.0f32);
            let width = galleys.iter().map(|g| g.size().x).fold(60.0f32, f32::max) + swatch + 7.0 + pad * 2.0;
            let height = (rows.len() + usize::from(more > 0)) as f32 * row_h + pad * 2.0;
            // only when there is room beside the model's notes
            if !rows.is_empty() && rect.width() > width + 260.0 && rect.height() > height + 30.0 {
                // under the view gizmo, where there is one
                let panel = egui::Rect::from_min_size(rect.right_top() + Vec2::new(-width - 8.0, if self.cad_grid { 136.0 } else { 104.0 }), Vec2::new(width, height));
                painter.rect(panel, 5.0, col.bg.gamma_multiply(0.86), Stroke::new(1.0_f32, col.grid_major));
                let mut y = panel.top() + pad;
                for ((t, _), galley) in rows.iter().zip(galleys) {
                    let sw = egui::Rect::from_min_size(egui::pos2(panel.left() + pad, y + (row_h - swatch) / 2.0), Vec2::splat(swatch));
                    // the tint used on the model, not the stronger timeline colour
                    painter.rect_filled(sw, 2.0, shade(tinted(paint_of(*t), [214.0, 219.0, 226.0], true), 0.9));
                    painter.galley(egui::pos2(sw.right() + 7.0, y + (row_h - galley.size().y) / 2.0), galley, col.text);
                    y += row_h;
                }
                if more > 0 {
                    painter.text(egui::pos2(panel.left() + pad, y + row_h / 2.0), Align2::LEFT_CENTER, format!("and {} more", more), font, col.text);
                }
            }
        }
        if segs.is_empty() && self.model.is_none() {
            painter.text(
                rect.center(),
                Align2::CENTER_CENTER,
                "No motion to preview",
                FontId::proportional(15.0),
                col.text,
            );
        }
        if let (Some(p), true) = (response.hover_pos(), self.mode != ViewMode::Iso) {
            let s = p - center;
            let (wr, wu) = (s.x as f64 / zoom, -(s.y as f64) / zoom);
            let mut w = [0.0; 3];
            for i in 0..3 {
                w[i] = target[i] + wr * r[i] + wu * u[i];
            }
            let txt = match self.mode {
                ViewMode::Top => format!("X {:.3}  Y {:.3} mm", w[0], w[1]),
                ViewMode::Front => format!("X {:.3}  Z {:.3} mm", w[0], w[2]),
                _ => format!("Y {:.3}  Z {:.3} mm", w[1], w[2]),
            };
            painter.text(rect.right_bottom() + Vec2::new(-8.0, -6.0), Align2::RIGHT_BOTTOM, txt, FontId::monospace(11.0), col.text);
        }
        // ---- the view cube (Machinist layout): how the part is seen, and a click on a face to look straight at it ----
        self.cube_faces.clear();
        if !self.cad_grid && rect.width() > 260.0 && rect.height() > 200.0 {
            use std::f64::consts::{FRAC_PI_2, PI};
            let (r, u) = self.basis();
            // towards the viewer
            let w = [r[1] * u[2] - r[2] * u[1], r[2] * u[0] - r[0] * u[2], r[0] * u[1] - r[1] * u[0]];
            let c = rect.right_top() + Vec2::new(-52.0, 52.0);
            let half = 22.0f32;
            let at = |p: V3| c + Vec2::new(dot(p, r) as f32, -dot(p, u) as f32) * half;
            // the six faces: which way each looks, its name, and how the view is turned to look straight at it
            const FACES: [(V3, &str, (f64, f64)); 6] = [
                ([0.0, 0.0, 1.0], "TOP", (0.0, FRAC_PI_2)),
                ([0.0, 0.0, -1.0], "BOTTOM", (0.0, -FRAC_PI_2)),
                ([0.0, -1.0, 0.0], "FRONT", (0.0, 0.0)),
                ([0.0, 1.0, 0.0], "BACK", (PI, 0.0)),
                ([1.0, 0.0, 0.0], "RIGHT", (FRAC_PI_2, 0.0)),
                ([-1.0, 0.0, 0.0], "LEFT", (-FRAC_PI_2, 0.0)),
            ];
            let hit = ui.interact(Rect::from_center_size(c, Vec2::splat(half * 3.6)), ui.id().with("view_cube"), egui::Sense::click());
            let pointer = hit.hover_pos();
            // (a point is on a face when it is on the same side of all four of its edges)
            let on_face = |quad: &[Pos2; 4], p: Pos2| {
                let turns: Vec<f32> = (0..4).map(|k| {
                    let (a, b) = (quad[k], quad[(k + 1) % 4]);
                    (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x)
                }).collect();
                turns.iter().all(|t| *t >= 0.0) || turns.iter().all(|t| *t <= 0.0)
            };
            let mut over: Option<usize> = None;
            let mut seen: Vec<(usize, [Pos2; 4], f32)> = Vec::new();
            for (k, (n, _, _)) in FACES.iter().enumerate() {
                let facing = dot(*n, w) as f32;
                if facing <= 0.02 {
                    continue;
                }
                let axis = (0..3).find(|a| n[*a] != 0.0).unwrap_or(0);
                let (i, j) = ((axis + 1) % 3, (axis + 2) % 3);
                let corner = |si: f64, sj: f64| {
                    let mut p = *n;
                    p[i] = si;
                    p[j] = sj;
                    at(p)
                };
                let quad = [corner(1.0, 1.0), corner(-1.0, 1.0), corner(-1.0, -1.0), corner(1.0, -1.0)];
                if pointer.is_some_and(|p| on_face(&quad, p)) {
                    over = Some(k);
                }
                seen.push((k, quad, facing));
            }
            let dark_bg = col.bg.r() < 128;
            let (face, rim, ink, lit) = if dark_bg {
                (Color32::from_rgb(58, 71, 86), Color32::from_rgb(104, 122, 142), Color32::from_rgb(214, 223, 232), Color32::from_rgb(40, 104, 136))
            } else {
                (Color32::from_rgb(226, 231, 238), Color32::from_rgb(140, 150, 164), Color32::from_rgb(50, 60, 74), Color32::from_rgb(150, 204, 232))
            };
            for (k, quad, facing) in &seen {
                // (the face turned most towards the viewer is the lightest)
                let fill = if over == Some(*k) { lit } else { face.linear_multiply(0.62 + 0.38 * facing) };
                painter.add(Shape::convex_polygon(quad.to_vec(), fill, Stroke::new(1.0_f32, rim)));
                if *facing > 0.42 {
                    let mid = Pos2::new(quad.iter().map(|q| q.x).sum::<f32>() / 4.0, quad.iter().map(|q| q.y).sum::<f32>() / 4.0);
                    painter.text(mid, Align2::CENTER_CENTER, FACES[*k].1, FontId::proportional(7.5), ink);
                }
            }
            self.cube_faces = seen.iter().map(|(k, quad, _)| (FACES[*k].1, Pos2::new(quad.iter().map(|q| q.x).sum::<f32>() / 4.0, quad.iter().map(|q| q.y).sum::<f32>() / 4.0))).collect();
            if let Some(k) = over {
                let (_, name, (yaw, elev)) = FACES[k];
                if hit.on_hover_text(format!("Look at the part from the {}", name.to_lowercase())).clicked() {
                    self.mode = ViewMode::Iso;
                    // (at the face as it is shown: the view is turned by this much more, to stay on the part)
                    self.yaw = yaw - self.view_turn();
                    self.elev = elev;
                    self.auto_fit = true;
                    self.fit_pending = true;
                    ui.ctx().request_repaint();
                }
            }
        }
        if self.cad_grid {
            let hint = if self.mode == ViewMode::Iso {
                "drag: rotate   shift/right-drag: pan   scroll: zoom   click: select line"
            } else {
                "drag: pan   scroll: zoom   click: select line"
            };
            painter.text(rect.left_top() + Vec2::new(8.0, 6.0), Align2::LEFT_TOP, hint, FontId::proportional(11.0), col.text);
        } else {
            // ---- the legend (Machinist layout): the grid's spacing, and what the mouse does, on a card ----
            let hint = if self.mode == ViewMode::Iso {
                "drag: rotate  \u{00B7}  shift+drag: pan  \u{00B7}  scroll: zoom  \u{00B7}  click: select line"
            } else {
                "drag: pan  \u{00B7}  scroll: zoom  \u{00B7}  click: select line"
            };
            let dark_bg = col.bg.r() < 128;
            let bright = if dark_bg { Color32::from_rgb(214, 223, 232) } else { Color32::from_rgb(40, 48, 60) };
            let mut lines = Vec::new();
            if let Some(step) = grid_step {
                lines.push(painter.layout_no_wrap(format!("Grid: {} mm", step), FontId::proportional(12.0), bright));
            }
            lines.push(painter.layout_no_wrap(hint.to_string(), FontId::proportional(11.0), col.text));
            let (pad, gap) = (Vec2::new(9.0, 6.0), 3.0f32);
            let size = Vec2::new(lines.iter().map(|l| l.size().x).fold(0.0, f32::max), lines.iter().map(|l| l.size().y).sum::<f32>() + gap * (lines.len() as f32 - 1.0));
            // (only where the view is wide enough to have it whole)
            if rect.width() > size.x + pad.x * 2.0 + 16.0 {
                let card = Rect::from_min_size(rect.left_bottom() + Vec2::new(8.0, -8.0 - size.y - pad.y * 2.0), size + pad * 2.0);
                let (fill, rim) = if dark_bg { (Color32::from_rgb(24, 32, 40), Color32::from_rgb(41, 49, 58)) } else { (Color32::from_rgb(244, 246, 249), Color32::from_rgb(205, 210, 218)) };
                painter.rect(card, 6.0, fill, Stroke::new(1.0_f32, rim));
                let mut y = card.top() + pad.y;
                for line in lines {
                    let h = line.size().y;
                    painter.galley(Pos2::new(card.left() + pad.x, y), line, col.text);
                    y += h + gap;
                }
            }
        }

        self.disp = disp;
        resp
    }
}

#[cfg(test)]
mod tests {
    /// The 3D view shows a setup as it stands on the machine, Z up, whichever side of the part the setup has up,
    /// and goes round with the part as the setup turns it about the vertical: a turn about Z leaves every place
    /// on the part where it was on the screen, and the light on it where it was, and it is the axes that move.
    /// The view is the same with the solid shown. Before 2026-12-19 the view was held to the part as it was
    /// drawn every way round while the solid was not shown, and a setup cut from the bottom came up with its
    /// vise above it and its tool underneath; and with the solid shown it was square to the axes, so that
    /// showing the solid swung the view round on a setup turned about Z.
    #[test]
    fn the_3d_view_keeps_z_up_and_goes_round_with_the_part_about_the_vertical() {
        use super::{dot, model_light, Preview, ViewMode, V3};
        use bicam::cam::{Job, Up};
        let cube = bicam::cam::step::load(include_str!("../samples/cube.step")).unwrap().mesh;
        let mut job = Job { geometry: bicam::cam::mesh::geometry(cube), ..Default::default() };
        job.place();
        let mut p = Preview::default();
        assert!(p.mode == ViewMode::Iso && p.scene.is_none());
        let plain = |yaw: f64, elev: f64| -> (V3, V3) {
            let ((sy, cy), (se, ce)) = (yaw.sin_cos(), elev.sin_cos());
            ([cy, sy, 0.0], [-sy * se, cy * se, ce])
        };
        let near = |a: (V3, V3), b: (V3, V3)| (0..3).all(|k| (a.0[k] - b.0[k]).abs() < 1e-9 && (a.1[k] - b.1[k]).abs() < 1e-9);
        assert!(near(p.basis(), plain(p.yaw, p.elev)));
        // where a place on the part as drawn is on the screen, from what the view looks at; and how a face of
        // the part as drawn that looks along `n` is lit
        let on_screen = |p: &Preview, q: V3| {
            let (m, _) = p.scene.unwrap();
            let at = [0, 1, 2].map(|k| dot(m[k], q));
            let (r, u) = p.basis();
            (dot(at, r), dot(at, u))
        };
        let lit = |p: &Preview, n: V3| {
            let (m, _) = p.scene.unwrap();
            let l = p.light();
            dot([0, 1, 2].map(|k| dot(m[k], n)), [l[0] as f64, l[1] as f64, l[2] as f64])
        };
        let places: [V3; 3] = [[10.0, 0.0, 0.0], [0.0, 7.0, 3.0], [-4.0, 5.0, 12.0]];
        for up in Up::ALL {
            let mut unturned: Option<(Vec<(f64, f64)>, Vec<f64>)> = None;
            for turn in [0.0f64, 90.0, 37.5, 180.0, 270.0] {
                job.placement.up = up;
                job.placement.turn = turn;
                job.place();
                p.scene = job.placed_full;
                assert!(p.scene.is_some());
                p.solid = false;
                let (r, u) = p.basis();
                // Z is up: across the screen is level, and up the screen is upwards
                assert!(r[2].abs() < 1e-12 && u[2] > 0.3, "{up:?} turned {turn}: {r:?} {u:?}");
                // and the view has gone round with the part
                assert!(near((r, u), plain(p.yaw + turn.to_radians(), p.elev)), "{up:?} turned {turn}: {r:?} {u:?}");
                // every place on the part, and the light on it, is where it was with no turn
                let now = (places.iter().map(|q| on_screen(&p, *q)).collect::<Vec<_>>(), places.iter().map(|n| lit(&p, *n)).collect::<Vec<_>>());
                assert!(p.light()[2] > 0.7, "the light is above: {:?}", p.light());
                match &unturned {
                    None => unturned = Some(now),
                    Some(was) => {
                        assert!(was.0.iter().zip(&now.0).all(|(a, b)| (a.0 - b.0).abs() < 1e-6 && (a.1 - b.1).abs() < 1e-6), "{up:?} turned {turn}: {:?} {:?}", was.0, now.0);
                        assert!(was.1.iter().zip(&now.1).all(|(a, b)| (a - b).abs() < 1e-5), "{up:?} turned {turn}: {:?} {:?}", was.1, now.1);
                    }
                }
                // with the solid shown the view and the light are the same: showing it does not swing the view
                let light = p.light();
                p.solid = true;
                assert!(near(p.basis(), (r, u)) && p.light() == light, "{up:?} turned {turn}, solid");
            }
        }
        // the views along the axes keep the light over the axes
        p.solid = false;
        p.mode = ViewMode::Top;
        assert_eq!(p.light(), model_light(0.0));
    }

    /// A lathe's tool is drawn by what it is: a drill on the centre line, a boring bar along the spindle with
    /// its insert turned outwards, a turning tool from the side. Every one of them used to be drawn as a
    /// turning tool standing up from the part.
    #[test]
    fn a_lathes_tool_is_drawn_by_what_it_is() {
        let hints = bicam::stock::guess_lathe_tools;
        let src = "(T0101 CNMG ROUGH OD TURNING)\n(T0303 3MM GROOVE TOOL)\n(T0404 60 DEG THREAD TOOL)\n(T0505 12MM DRILL)\n(T0606 16MM BORING BAR)\n(T0707 ID GROOVE TOOL)\n(T0808 ID THREAD TOOL)\n(T0909 M8 TAP)\n(T1010 10MM REAMER)\nG21\n";
        let shapes = hints(&crate::gcode::parse::parse_program(src), src);
        let form = |t: u32, note: &str| LatheTool::of(shapes[&t], Some(note));
        assert_eq!(form(1, "CNMG ROUGH OD TURNING"), LatheTool::Outside);
        assert_eq!(form(3, "3MM GROOVE TOOL"), LatheTool::Blade);
        assert_eq!(form(4, "60 DEG THREAD TOOL"), LatheTool::OutsideThread);
        assert_eq!(form(5, "12MM DRILL"), LatheTool::Axial);
        assert_eq!(form(6, "16MM BORING BAR"), LatheTool::Bar);
        assert_eq!(form(7, "ID GROOVE TOOL"), LatheTool::BarBlade);
        assert_eq!(form(8, "ID THREAD TOOL"), LatheTool::BarThread);
        assert_eq!(form(9, "M8 TAP"), LatheTool::Axial);
        assert_eq!(form(10, "10MM REAMER"), LatheTool::Axial);
        // with nothing said of it, a tool is taken by its kind alone
        assert_eq!(LatheTool::of(shapes[&6], None), LatheTool::Bar);
        assert!(LatheTool::Bar.along_the_spindle() && LatheTool::Axial.along_the_spindle() && !LatheTool::Outside.along_the_spindle() && !LatheTool::Blade.along_the_spindle());
    }

    /// A tool that lies along the spindle has its body on the side it goes into the stock from: towards +Z for
    /// work on the front of the part, towards the chuck for work on its back.
    #[test]
    fn a_tool_along_the_spindle_points_the_way_it_goes_in() {
        use crate::gcode::interp::Options;
        use crate::gcode::reference::Dialect;
        let run = |body: &str, line: usize| {
            let text = format!("%\nO1\n(T0505 12MM DRILL)\n(T0606 16MM BORING BAR)\n(T0707 ID GROOVE TOOL)\n(T0808 ID THREAD TOOL)\nG21 G18 G40 G97 G99\n{body}M30\n%\n");
            let a = crate::gcode::analyze(&text, &Options { dialect: Dialect::Lathe, rapid_rate: 5000.0 });
            let i = a.segments.iter().position(|s| s.line == 6 + line).unwrap_or_else(|| panic!("no move on line {line} of {body:?}"));
            lathe_run(&a.segments, i)
        };
        // a drill from the front: in at Z5, down to Z-35
        assert_eq!(run("T0505\nG0 X0. Z5.\nG1 Z-35. F0.1\nG0 Z5.\n", 3).0, 1.0);
        // a boring bar: two passes, at 24 and at 28 diameter; the bore it must fit is the smaller
        let (toward, bore) = run("T0606\nG0 X24. Z2.\nG1 Z-30. F0.15\nG0 X22.\nG0 Z2.\nG0 X28.\nG1 Z-30.\nG0 X26.\nG0 Z2.\n", 7);
        assert_eq!(toward, 1.0);
        assert!((bore - 12.0).abs() < 1e-6, "{bore}");
        // a thread in a bore, whose first cut is the feed out to depth: the pass along the spindle says which way
        assert_eq!(run("T0808\nG0 X26. Z5.\nG1 X28.8 F0.1\nG1 Z-15. F1.5\nG0 X26.\nG0 Z5.\n", 4).0, 1.0);
        // a groove in a bore cuts across only: it came in from +Z and goes back out that way
        assert_eq!(run("T0707\nG0 X26. Z2.\nG0 Z-20.\nG1 X32. F0.05\nG0 X26.\nG0 Z2.\n", 4).0, 1.0);
        // work on the back of the part: the drill goes in towards +Z, so its body is towards the chuck
        assert_eq!(run("T0505\nG0 X0. Z-90.\nG1 Z-70. F0.1\nG0 Z-90.\n", 3).0, -1.0);
        // and with no cut at all there is nothing to say: the usual way
        assert_eq!(run("T0505\nG0 X0. Z5.\nG0 Z2.\n", 3), (1.0, 0.0));
    }

    use super::*;

    fn read(text: &str) -> Analysis {
        crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 })
    }

    #[test]
    fn a_sliding_headstocks_bushing_and_collet_are_put_where_they_are_on_the_bar() {
        let sw = SwissView { bar: 5.0, stroke: 200.0, bushing: true, collet_at: -90.0 };
        // (along the part: where a block begins and ends, and how far from the centre line it reaches in and out)
        let along = |b: &(V3, V3, &'static str)| (b.0[0], b.1[0]);
        // ---- the tools at the front face: the bushing's two halves just behind them, on the bar; the collet a
        // headstock's travel behind that, with the nose of the headstock behind it ----
        let b = sw.blocks(0.0, 0.0);
        assert_eq!(b.iter().map(|x| x.2).collect::<Vec<_>>(), vec!["guide bushing", "", "collet", "", ""]);
        assert_eq!((along(&b[0]), along(&b[1])), ((-16.0, -1.0), (-16.0, -1.0)));
        assert_eq!((b[0].0[2], b[0].1[2], b[1].0[2], b[1].1[2]), (5.0, 9.0, -9.0, -5.0));
        assert_eq!((along(&b[2]), along(&b[3])), ((-228.0, -218.0), (-228.0, -218.0)));
        assert!(b[4].1[0] == -228.0 && b[4].0[0] < -228.0 && b[4].1[2] > 9.0);
        // ---- the bar fed out 100 mm: the bushing has gone along the part with the tools, and the collet is where it
        // was on the bar ----
        let b = sw.blocks(-100.0, 0.0);
        assert_eq!((along(&b[0]), along(&b[2])), ((-116.0, -101.0), (-228.0, -218.0)));
        // ---- a new hold 180.5 mm further back along the bar: the collet is that much further back ----
        let b = sw.blocks(-196.0, 180.5);
        assert_eq!((along(&b[0]), along(&b[2])), ((-212.0, -197.0), (-408.5, -398.5)));
        // ---- further out than the headstock travels: the collet is not drawn through the bushing ----
        let b = sw.blocks(-250.0, 0.0);
        assert_eq!((along(&b[0]), along(&b[2])), ((-266.0, -251.0), (-278.0, -268.0)));
        // ---- no bushing: the collet alone, where it holds the bar ----
        let b = SwissView { bushing: false, ..sw }.blocks(-30.0, 0.0);
        assert_eq!(b.iter().map(|x| x.2).collect::<Vec<_>>(), vec!["collet", "", ""]);
        assert_eq!(along(&b[0]), (-100.0, -90.0));
    }

    #[test]
    fn the_view_reads_new_holds_and_the_sub_spindles_lines_from_a_program() {
        // one channel: a new hold part of the way, then the sub-spindle between G14 and G15
        let a = read("%\nO1 (P)\n( SWISS: Z+ FEEDS THE BAR OUT. Z0 IS THE FRONT FACE AT THE TOOLS )\nG21 G99\nT0101\nG97 S1000 M3\nG0 Z10.\nG0 X8.\nG1 Z190. F0.1\nG0 X14.\nM11\n( RE-GRIPPED: FROM HERE Z IS 175. LESS THAN THE LENGTH ALONG THE PART )\nG0 Z15.\nM10\nG0 X8.\nG1 Z60.\nG0 X14.\nG14\n( BACK FACE AT Z-240. )\nG0 X0. Z-2.\nG1 Z5.\nG15\nM30\n%\n");
        let m = SwissMarks::read(&a);
        assert_eq!(m.holds, vec![(11, 175.0)]);
        assert_eq!(m.sub, vec![(17, 21)]);
        assert!(!m.at_sub(16) && m.at_sub(17) && m.at_sub(20) && !m.at_sub(21));
        // (and the simulator has the cut after the new hold where it is on the part: 235 mm along)
        assert!(a.segments.iter().any(|s| s.kind != MoveKind::Rapid && (s.to[0] + 235.0).abs() < 1e-9), "{:?}", a.segments.iter().map(|s| s.to[0]).collect::<Vec<_>>());
        // two channels: the second is the sub-spindle's from where it says where the back face is
        let a = read("%\nO1 (P)\n( SWISS: Z+ FEEDS THE BAR OUT. Z0 IS THE FRONT FACE AT THE TOOLS )\n$1\nG21 G99\nT0101\nG97 S1000 M3\nG0 Z10.\nG0 X8.\nG1 Z40. F0.1\n!2L1\nM30\n$2\nG21 G99\n!1L1\nG0 Z-290.\nG53 G0 Z0.\n( BACK FACE AT Z-80. )\nT0505\nG97 S1000 M3\nG0 X0. Z-2.\nG1 Z5. F0.1\nM30\n%\n");
        let m = SwissMarks::read(&a);
        assert!(m.holds.is_empty());
        assert_eq!(m.sub, vec![(17, a.lines.len())]);
        // (the sub-spindle coming up to take hold is not drawn as a tool moving; its drill is, in the back of the part)
        assert!(a.segments.iter().all(|s| s.line < 12 || s.line > 17), "{:?}", a.segments.iter().map(|s| s.line).collect::<Vec<_>>());
        assert!(a.segments.iter().any(|s| s.kind != MoveKind::Rapid && (s.to[0] + 75.0).abs() < 1e-9 && s.to[2].abs() < 1e-9));
        assert!(a.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Error && d.severity != crate::gcode::Severity::Warning), "{:?}", a.diagnostics.iter().map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
    }
}
