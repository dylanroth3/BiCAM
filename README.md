# BiCAM

A desktop editor for CNC and 3D-printer programs, written in Rust with egui.

New here? Read the [quick start guide](QUICKSTART.md), or press F1 in the program.

> **Prove every program before it cuts.** BiCAM's checks, preview and
> simulation are aids, not proof. No program posted by BiCAM has yet been run
> on a machine, and its post for the Citizen Cincom M32 has not been checked
> against that lathe's manual. Read what it writes, and run it in the air first.

## Download

Ready-to-run builds are on the
[releases page](https://github.com/dylanroth3/BiCAM/releases/latest):

- **Linux:** `BiCAM-<version>-x86_64.AppImage`. Make it executable and run it.
- **Windows:** `bicam-<version>-windows-x86_64.exe`, a single file that needs
  nothing installed; or the zip, which has the guide and the samples with it.

BiCAM keeps itself up to date. When it starts it asks GitHub, once a day at
most, whether a newer version is out; if one is, it is fetched in the
background, checked against the checksum GitHub publishes for it, and put in
place of the running copy, to start next time. The first run of a newer version
says so, and the version before is kept beside it as `<name>.previous`.
**Help > Check for updates** looks at once and has the choice of *install*,
*only tell me* or *do not look*. Only the release and its file are asked for:
nothing about you, your computer or your work is sent. A copy built from source
is only told that a newer version is out.

## Run

```bash
cargo run --release                      # opens with a sample program
cargo run --release -- part.nc other.gcode
```

Check files without the GUI (exit status is non-zero when errors are found):

```bash
cargo run --release -- --check --dialect grbl part.nc
```

Ask whether a newer version is out, or fetch it and put it in place of this
copy (an AppImage, or the Windows program):

```bash
bicam --check-update
bicam --update
```

Save a picture of the window (it opens, is pictured, and closes; no setting
is changed). `--cam` or `--machinist` picks the layout, `--sim` moves the
simulation on by so many seconds, and `--solid` shows the cut stock as a solid:

```bash
cargo run --release -- --shot window.png --machinist --sim 30 samples/mill.nc
```

## Packages

Ready-to-run builds are made into `dist/`:

- `BiCAM-<version>-x86_64.AppImage` for Linux
- `bicam-<version>-windows-x86_64.exe` for Windows (also zipped with the guide and samples)

See [packaging/README.md](packaging/README.md) for how they are built.

## Features

- **Editor**: tabs, syntax highlighting, line-number gutter with problem markers,
  find / replace, go to line, toggle comment, drag-and-drop open, recent files,
  CRLF preserved on save, light and dark themes.
- **Predictive text**: as you type a G or M code a list of the codes it could be
  appears, for the selected controller, with what each one does and the words it
  takes. Tab or Enter accepts, the arrow keys choose, Esc closes. At the start of
  a line, typing N offers the next line number in the program's own step. It can
  be turned off in the Edit menu.
- **Hover help**: point at any word for what it means on the selected controller.
- **Checking** as you type: unknown or unsupported codes, modal-group conflicts,
  repeated words, feed moves with no feed rate, bad arcs (missing centre, radius
  too small, end point off the circle), canned cycles missing Z/R/Q, axis words
  with no motion mode, code after M30, out-of-order line numbers, and more.
- **Sequence checks**: the only M code a T word may share a line with is M6
  (`T1 M3` is an error); spindle started with no speed; tool change with cutter
  compensation or a canned cycle on; Z move with no G43 after a tool change;
  G43 H / G41 D not matching the tool.
- **Best practice checks**, using a cut model of the part: taps, reamers,
  boring bars and thread mills going into solid material, or taps and reamers
  past the drilled depth; taps fed
  without a tapping cycle or at a feed that does not match pitch x speed; deep
  holes drilled without pecking. Both sets switch off in the Edit menu.
- **Toolpath preview**: 3D / top / front / side views, pan, zoom, rotate, grid.
  Click a move to jump to its line; the cursor's line is highlighted in the view.
  In the Machinist layout a view cube in the corner turns with the view, and a
  click on one of its faces looks straight at the part from that side; what is
  wanted less often (the machine, the solid model's settings) is under More.
  Tool, and Tools with the list of the program's tools, are in the viewer's row
  in both layouts, with or without the solid model; the status bar counts the
  tools and a click on the count opens the list.
- **Tool colours**: the solid model is tinted by the tool that cut each
  surface, matching the tool bands on the timeline (mill, lathe and 4/5-axis).
- **Work offset tabs**: when a program uses more than one work offset (G54-G59,
  G59.1-G59.3, G54.1 Pn, G154 Pn, G110-G129), the preview grows a tab per offset
  plus All. A tab shows only that offset's moves, and the solid view cuts only
  that offset's part.
- **4 and 5 axis**: A, B and C rotary words are tracked, timed and shown in the
  position readout, machine state and statistics. For table machines the preview
  carries the path round with the rotary axes so it wraps onto the part (about an
  adjustable rotary centre); for programs using tool-centre-point control (G43.4,
  G43.5, G234) it draws X/Y/Z as written. The tool's direction is drawn along the
  path and the simulated tool leans with it. The solid view works for these
  programs too: the stock becomes a block of small cubes that a tool at any angle
  can cut from any side (round bar or block, with an adjustable allowance).
- **Auto-detect**: the editor works out from the program whether it is for a
  mill, a lathe or a 3D printer, and switches controller to match, each time the
  text changes or you change tabs. The Auto button by the controller turns this
  on and off; choosing a controller by hand turns it off.
- **Lathe**: a Fanuc / Haas lathe controller type. X is read as a diameter, U and W as
  incremental moves, arcs in the ZX plane, T0101-style tool words, constant
  surface speed (G96 / G50) and feed per revolution (G99). Cycles: G71 roughing
  and G70 finishing from their P/Q profile blocks, G76 threading, the single
  cycles G90 / G92 / G94, and simple G74 / G75 pecks (G72 / G73 are shown as one
  pass along the profile). The solid view shows the turned bar as a round part
  with a cutaway, including drilled and bored holes and grooves. The tool is
  drawn as what the program calls it: a turning or threading tool standing away
  from the bar, a grooving blade, a drill, reamer or tap on the centre line, a
  boring bar (or an ID grooving or threading tool) lying along the spindle.
  A program for a sliding-headstock (Swiss type) lathe, whose Z+ feeds the bar
  out, is told by its remark or by which way its cuts go, and is modelled the
  right way round. A program that hands its part over to the sub-spindle
  comes back as a job that does, with the work on the back of the part as
  the back's: the part is modelled to its back face, and the sub-spindle's
  work is set aside by the collision check, not faulted. A lathe job made from a 3D model turns about the axis the
  model is round about.
- **Mill-turn**: lathes with driven tools. The C axis (`C`, incremental `H`) and
  Y axis (`Y`, incremental `V`) are tracked; live-tool spindle codes (M133 / M134 /
  M135 and the common M33-35, M103-105 forms), C-axis engage (M154 / M155), polar
  interpolation (Haas G112, Fanuc G12.1) and the live drilling and tapping cycles
  (G83-G85 into the end, G87-G89 into the side) are interpreted. The path is
  drawn turned onto the part, and the solid view switches to the cube model so
  milled flats, hexes and cross holes show up alongside the turning.
- **Pallets**: `M71` / `M72` (pallet 1 / pallet 2 in), `M60` (swap) and Haas `M50`
  (swap, or `P` to name a pallet) are followed
  through the program. The preview gets a tab per pallet beside the work offset
  tabs, the simulation timeline marks each exchange, the readouts show which
  pallet is in the machine, and the run time allows 15 seconds per exchange.
  A switch, "Pallet at every tool", adds the right pallet call after every tool
  change so a restart at any tool brings in the correct pallet, and takes those
  calls out again when switched off.
- **Simulation**: play the program back at adjustable speed, with the executing
  line followed in the editor. A strip above the time slider shows which tool is
  working when, one coloured band per tool; click a band to jump to that tool.
  With **Follow Tool** ticked and the view zoomed in, the view goes with the
  tool, so the tool stays still and the work moves under it; Reset puts the
  view back. With the whole program in view, nothing moves.
- **Solid view** (the Solid box above the preview): shows the stock with the
  material the tool removes, for 3-axis milling. It follows the simulation, or
  shows the finished part when nothing is playing. Tool diameters are detected
  from the tool lists CAM systems write in comments (Mastercam, Fusion 360 /
  HSMWorks, Vectric, GibbsCAM, BobCAD) or from tool-change comments such as
  `(6MM END MILL)`, and can be edited. The tool type is detected too: end mill,
  ball mill, drill (with point angle), tap (sized from its thread, e.g. `M6X1.0`
  or `1/4-20`), thread mill, boring bar, chamfer mill (with angle), reamer and
  face mill. Rapid moves that plough through material are painted red and counted.
- **Tool library and tool model**: keep your tools (type, diameter, tip angle,
  flute length, shank, stick-out and holder) in a library that persists between
  sessions and can be imported and exported as a file. Tools a program describes
  are matched to library tools automatically, or you assign one per tool number.
  Undercutting tools (T-slot, dovetail, keyseat, saw, lollipop) are simulated
  on a solid 3D stock model that keeps the overhang.
  39 tool types: milling cutters from bull nose to T-slot and barrel, hole
  tools from spot drill to back-boring bar, lathe tools with their insert
  shape, and a probe; plus standard holders to pick from.
  The simulation draws the tool, shank and holder to scale, tilted on 5-axis
  work, with an insert and bar for turning. For tools with real measurements the
  solid view also reports moves where the shank or holder would hit the part.
- **Statistics**: estimated run time, cutting and rapid distance, extents, feed
  and spindle ranges, tools used, filament used.
- **Machine state**: position, modes, feed, spindle and tool after the cursor line.
- **Code reference**: searchable list of G and M codes per controller, with insert.
  You can add your own codes (a builder's M code, a macro call) with a name, the
  words it takes and what it does; they are kept between sessions and are then
  known to the checker, hover help and predictive text.
- **Tools**: renumber / remove line numbers, remove comments or blank lines,
  upper-case, normalise spacing, pad codes (G1 <-> G01), move / scale / mirror,
  rotate in XY, XZ or YZ by any angle about any point,
  each for the whole program or for one work offset only; and move work from one
  work offset to another (G55 to G56, say),
  scale feed rates, convert inch <-> mm (the program's own units are read first,
  and what is not a length is left alone). Each is revertible from the Edit menu.
  Each transformation leaves a dated comment in the program's header saying what
  was done, for example `(EDIT 2026-01-05: ROTATED 90 DEG IN XY ABOUT X0 Y0)`;
  this can be turned off in the Transform window.
- **Send to machine** (Machine menu or toolbar): stream the program over a serial
  port. Grbl and Marlin are sent line by line, waiting for `ok`, with pause,
  resume and stop, a console for typed commands, and the line at the machine
  highlighted in the editor. Fanuc / Haas style controls get a plain RS-232 file
  transfer (7E2, XON/XOFF by default; put the control in receive mode first).
  Sending is refused while the program has errors unless you override it.
  Headless: `bicam --send /dev/ttyUSB0 --dialect grbl part.nc`.
  **Receive from machine** captures a program the control sends out (its PUNCH /
  SEND function) and opens it in a new tab; headless:
  `bicam --receive /dev/ttyUSB0 saved.nc`.
  No machine? Choose the **Simulator** port (or `--send sim`) to try it out.
- **Layouts** (View menu): *Machinist* puts the preview on top with a column of
  readout cards beside it (position, feed, spindle, tool and the next tool,
  coolant, time so far out of the whole, work offset), the code below, and the
  panels behind an icon rail; *CAM* is a toolbar with toolpath buttons, the
  toolpaths panel and the viewer, without the editor.
- **Look**: a dark blue-grey theme with a cyan accent (and a light one), with
  outline icons on the toolbars. The Machinist toolbar has a badge for what the
  checker found (green, amber or red; a click goes to the next problem) and one
  for whether a machine is connected. In a narrow window its names shorten and
  then give way to the icons.
- **Cut, copy and paste with the mouse**: a right click in the editor brings up
  Cut, Copy, Paste and Select all. A right click on the selection leaves it
  selected; anywhere else it puts the cursor there.
- **Unsaved work is kept against a crash**: every program with unsaved
  changes, and the CAM job it is posted from, is written every 30 seconds to a
  folder of BiCAM's own (never over your file). If BiCAM closes without
  warning, the next start offers what was kept, to restore or discard. Saving
  or closing as usual clears the kept copies. File > Unsaved work turns it off
  or changes the interval.
- **Compare two programs** (Machinist layout, Tools > Compare with...): the
  program in front side by side with another open tab or a file, with changed,
  added and removed lines marked and counted, Next and Previous difference, and
  a click on a line going to it in the editor. Line numbers, spacing and
  comments can each be left out of the comparison.
- **Right-click a toolpath** (CAM layout) for Open its settings, Copy, Leave
  out of the program, Move up, Move down and Delete.
- **Fixtures from model files** (CAM layout, Holding devices > Fixtures > Add
  fixture from a file...): a fixture read from a STEP, STL or OBJ file, stood
  under the stock and drawn in its true shape. Tools are kept out of the shape
  itself, not a box round it, so a cut can go down beside the stock into a
  pocket or past a low wall. Kept in the library with its model. Checked as
  seen from above; mills only.
- **The zero on a fixture** (CAM layout, Placement > Click a face or feature):
  click a corner, an edge, a hole or a face of a fixture read from a model
  file and the work zero is the fixture's own. It stays on that point however
  the fixture is moved or turned, is kept with the fixture in the library, and
  comes with it onto the next job, so every job on that fixture has the same
  work offset. Clamps, vises and fixtures now go with the stock when the zero
  is moved.
- **Several parts on one fixture** (CAM layout, Holding devices > Fixtures):
  give a fixture read from a model file more stations, by typing how far
  apart they are, setting them out in rows, or clicking points on the fixture.
  The toolpaths are made once and the program makes them at every station,
  with a work offset each (G54 to G59) or in one offset with X and Y moved,
  tool by tool or part by part. The setup sheet lists the stations.
- **Units**: the status bar under the editor says whether the program is in
  millimetres or inches. A program with no G20 or G21 is judged by its numbers
  (places written, feeds, reach, a lathe's feed per turn, sizes in remarks) and
  can have the code written at its top. Click the status bar, or use the Tools
  menu, to convert: lengths, feeds, surface speeds and tool-list sizes are
  rewritten, and block numbers, counts, angles, dwells and spindle speeds are
  left alone (a lathe's `G71 P Q` stays as it is; `G74`/`G75`/`G76` whole-number
  depths are converted as least increments).
- **CAM** (CAM layout): import a drawing (DXF, SVG, IGES wireframe, HPGL, or
  a CSV of hole positions) or a 3D model (STEP solids, STL and OBJ meshes, repaired and rescaled on
  import: shown in the viewer, its
  outline becomes the drawing, the Rough toolpath clears the stock
  from round it in layers, with rest roughing for a smaller tool, and
  Surface, Waterline and Flats finish it, with steep/shallow limits, corner
  cleanup, boundaries, and ball, bull-nose and tapered tools), add face / contour / pocket / drill
  operations, pick outlines and library tools, and the program is posted into the
  editor as you go, ready for the viewer, solid simulation, checks and sending.
  Pockets handle islands; offsets are computed in the program, or left to the
  control with G41 for contours (full radius or wear only).
  The drawing shows as a wireframe in the viewer and outlines are picked by
  clicking them; models draw shaded, with edges, or as a wireframe.
  Setup: stock as a block or round bar with allowances, the part placed any
  side up with a chosen origin, clamps the toolpaths are checked against, and
  several setups per job, each with its own toolpaths and program.
  Adaptive clearing for Pocket and Rough: spiral or side entry, then passes a
  stepover apart working outwards so the tool is not buried, staying down
  between them (evenly spaced passes, not full trochoidal).
  Trochoidal clearing for Pocket and Rough: the same outward passes cut in
  stepping circles, so every cut is a thin crescent.
  Trochoidal slots: a Contour on the line with a slot width wider than the
  tool is cut in circles that step along it, posted as arcs.
  Holes: spot, counterbore, ream and bore cycles, circle milling and thread
  milling. Contours can chamfer an edge; pockets have rest machining.
  Surface patterns: passes, spiral, radial, scallop, pencil, morph and project
  (engraving). Rotary: 2D toolpaths wrapped round a cylinder, radial holes,
  and 5-axis swarf cutting of leaning walls.
  Drawing tools: rectangles, circles, slots, polygons, lines, points and bolt
  circles by size and place, with move, turn, scale, mirror, offset and delete,
  fillet, chamfer, trim and join, and single-stroke text for engraving,
  so a simple part needs no CAD program. Shapes can be typed or clicked into
  place in the view, with a live preview and snapping.
  A speeds and feeds table: what Suggest gives across sizes, and your own
  figures by material, tool and size, which are used first.
  Feed optimisation: the program is run against the stock and each move fed
  to suit what it cuts, slower in heavy cuts and faster in light ones and air.
  Undo and redo for every change to a job, a hundred steps deep.
  The setup sheet lists each tool's offsets, lengths, cutting time and tool
  life (the job's figure, or each tool's own), with a row to sign.
  A lathe setup sheet too: bar and stick-out, a picture of the part in the
  chuck, the turret stations and every toolpath with its speed, feed and time.
  A lathe machine model: chuck and jaws drawn, the program played through,
  and tools, their holders and the turret's block checked against the jaws,
  the chuck, the bar and the turret's travel.
  The turret's other tools carried round with the one cutting, and checked
  against the chuck, the jaws and the bar.
  Sliding-headstock (Swiss-type) lathes: Z feeds the bar out; roughing and
  finishing take turns a stretch at a time, so turned bar is not drawn back
  into the guide bushing; the cut-off blade is the bar's stop and the
  program can go round part after part (M99); a sub-spindle picks the part
  off turning in step; the bushing can be left out; and tools can be held
  to their places on a gang. A part longer than the headstock's travel is
  made by re-gripping the bar part of the way; the sub-spindle's work can
  be written as a second channel that runs alongside the first; and the
  guide bushing and collet are drawn on the bar and move as it is played.
  Lathe roughing ends with a pass along the shape of the part, so no step
  is left at a shoulder for the finishing tool.
  A post for a Citizen Cincom M32 (type V): the program in that lathe's
  three channels and its Mitsubishi control's words, every one of which
  can be changed. Not yet proved on a machine, and it says so.
  Run times that allow for the machine's acceleration, corner slowing and
  rapid rate, for the mill and the lathe.
  Wire EDM: punches and die openings cut on the true outline with G41/G42,
  rough and skim passes with their offsets listed, a tab for the slug, and
  tapered walls (G51 / G52), or 4-axis X Y U V between a bottom outline and a
  different top one.
  No-core cutting: a small die opening eroded away in rings, with no slug.
  Sharp corners slowed for, waited at, or looped in the scrap; given a
  radius, or relieved with a round pocket for a mating sharp corner.
  Thread milling in a hole or on a boss, right or left hand, with half-circle
  arcs on and off the thread.
  Flow finishing: passes that follow a chosen line over the surface, or cross
  it, evenly spaced on the surface itself.
  Plasma, laser and waterjet: parts and holes cut from sheet with a lead-in,
  kerf allowance, pierce wait, torch height, overcut or a holding joint.
  Dog-bone corners on contours and pockets, for joints cut on a router.
  Nesting: copies of the drawing's parts packed in rows on a sheet, with
  every toolpath given the copies.
  5-axis roughing: the tool leans away from the walls it works beside, so a
  shorter tool reaches the bottom.
  Face picking: click a face of the 3D model to keep a toolpath to it; STEP
  files keep their own faces.
  Model changes by clicking a face: close the holes in it, or take it out.
  The wire's slot is cut through the stock in the solid view.
  A wire setup sheet: offsets to set, start holes and tabs on a picture, and
  the cuts in order.
  Probing toolpaths: a face, an edge, the middle of a bore, boss, pocket or
  web, or a corner, setting the work offset (Renishaw macros, or G38.2),
  with tolerances, tool offset correction and printed results on the macros.
  Probing on the lathe too: a face or a diameter, from a probe in the turret.
  Tool setting on the mill and the lathe: the job's tools sent to the tool
  setter to have their offsets set, or checked for breakage, with the
  machine's own codes.
  Tool offsets read back from a file the control writes: measured lengths
  for the head check, measured cutter diameters for the toolpaths.
  Lathe offsets read back too: nose radius and tip direction held against
  what the job expects.
  Feature recognition: holes, pockets with islands, open faces and the
  outside found in a drawing or a 3D model, with toolpaths made for each.
  Sub-programs: passes cut more than once are written once and called (M98);
  the viewer and simulation follow M98 / M99 in any program.
  Associativity: a job watches the file its drawing or model came from, and
  reloads it keeping every toolpath on its own outline.
  An editable post: your own start, end and tool-change lines, codes, number
  and comment formats, arcs by radius, find-and-replace rules, and posts kept
  by name.
  Tabs to hold a part in the sheet, toolpaths repeated in a grid or round a
  point or cut as their mirror image, and toolpath templates saved to a file.
  T-slot and dovetail toolpaths: in from the edge of the stock or a hole,
  along the line at one depth, and out the way it came.
  Linking and safety: ramped entry, lead-in and lead-out arcs, low links
  between 3D passes, holder and cutting-length checks, a gouge check of every
  toolpath against the model, and curves posted as G2/G3.
  Verification: the cut stock compared with the model in colour, rest
  machining from the simulated stock, and travel limits with the machine's
  table shown.
  A spindle head model: the nose and head move with the tool as the program
  plays, and the holder, nose and head are checked against clamps, stock and
  the Z travel with each tool's length.
  A vice round the stock that the tool, holder and head are kept out of, the
  table at its own size, and a check that each tool can be changed over the
  work.
  The same head check with the tool leaning, on 4 and 5 axis jobs, against
  the clamps, the vice and the model.
  Output: posts for Fanuc / Haas, LinuxCNC, Grbl and Mach with options (line
  numbers, inches, cycles, manual tool change), feeds and speeds suggested from
  the material and tool, and a printable setup sheet with the tool list.
  Trochoidal Rotary and Surface passes (leaned on 5 axes), and trochoidal
  roughing from any side.
  4 and 5 axis: any 3D toolpath from any side (3+2), a 4-axis Rotary
  toolpath in rings or lines, and a ball mill leaned towards the surface for
  5-axis finishing, posted with A, or A and C under G43.4.
  Lathe: switch a job to Lathe and the profile is taken from the drawing or
  model, bore included; Face, Rough turn, Finish turn, Groove, Thread, Drill,
  Rough bore, Finish bore, Inside thread and Part off post a Fanuc-style
  lathe program, with tool nose radius compensation on the finish passes
  (worked out in the program, or left to the control with G41/G42). Live
  tooling with a C axis: cross holes, holes in the end, milled flats and
  hexagons, and keyways; with a Y axis, side flats, side pockets and
  off-centre cross holes. Inside and face grooves, tapping, reaming, knurling,
  multi-start and taper threads, live tapping, winding keyways and face slots.
  Bar feed, parts catcher and sub-spindle hand-over are entries in the list;
  work after the hand-over is planned from the part turned end for end.
  Lathe toolpaths take their tools from the library. Trochoidal keyways, side pockets, side flats,
  milled flats and free-form milling. Free-form milling follows a 3D model wherever
  it is not round (cams, lobes), the spindle turning as an axis. A tailstock
  and a steady are entries in the toolpath list: the toolpaths after them
  keep clear.
  Jobs save as `.bicam`. Milling only. Mastercam part files and other
  closed CAM formats cannot be read: export DXF, or open the posted NC.
- **Controllers**: generic RS-274, Fanuc / Haas mill, Fanuc / Haas lathe, LinuxCNC,
  Grbl, Marlin.

## What the interpreter understands

G0-G3 (I/J/K and R arcs, helices, G17/18/19), G4, G10 L2/L20, G20/21, G28/G30,
G52, G53, G54-G59.3, G73 and G81-G89 drill cycles with G98/G99, G90/G91,
G90.1/G91.1, G92, G93/94/95, plus Marlin extrusion (E, M82/M83) and homing.

Not modelled: cutter compensation (G41/G42 paths are shown uncompensated),
tool length offsets, macros / variables / subprogram calls, rotary axes, and
lathe cycles. Run-time estimates ignore acceleration.

The preview and checks are aids; prove programs out on the machine as usual.

## Layout

- `src/gcode/` - parser, code reference, interpreter, linter, transforms (no GUI
  dependencies; `cargo test` covers it)
- `src/editor.rs` - editor widget
- `src/preview.rs` - toolpath view and simulation
- `src/app.rs` - windows, menus, dialogs, files
- `src/update.rs` - looking for a newer release, fetching it and putting it in place

## Licence

MIT. See [LICENSE](LICENSE).
