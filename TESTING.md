# BiCAM: hands-on test checklist

None of the features below has been clicked through by hand or run on a
machine. They were checked by automated tests on the engine and by
screenshots of the window. This list is for finding what those could not:
controls that do not respond, numbers that do not stick, and codes that are
wrong for your machine.

How to use it: work down one section at a time, tick what works, and write a
line beside anything that does not (what you clicked, what you expected, what
happened). Everything is in the CAM layout. Start the program with:

```bash
cargo run --release samples/plate.dxf
```

Two made-up offset files are in `samples/` for the read-back tests:
`offsets_mill.nc` and `offsets_lathe.nc`. They are not from a real control.

---

## Bug hunt, 2026-12-06

Automated only: nothing here was clicked by hand.

**How it was done, and how to do it again**

- `cargo test --release` now includes `tests/robustness.rs`, which damages the
  sample programs, drawings, models and jobs in thousands of ways and runs each
  through everything the program does with it, looking for a crash, a hang or
  a run on memory. `HAMMER=10 cargo test --release --test robustness` is a
  thorough go (a few minutes). A failure leaves each example in a file and
  says where; `HAMMER_REPLAY=file cargo test --release --test robustness
  replay_a_program -- --nocapture` runs one again.
- `tests/roundtrip.rs` opens each sample program as the CAM layout does,
  recreates the job, posts it again, and checks the two agree.

**Fixed** (each has a test)

- A program, drawing or job with one absurd number (a typo such as
  `X-1999999999`, a stray point, a step down of nearly nothing) made the
  program ask for gigabytes of memory, which froze or killed it.
- The collision check crashed on a holding device with a size below zero.
- Making a lathe profile from a drawing with a far-off point crashed.
- Attempt to fix all could renumber over and over, and was not finished
  after one press.
- A drill run out through the underside of a part, and a tool that exactly
  fits its own slot or hole, were reported as cutting into the model.
- A recreated lathe profile lost its fillets (a gentle curve became one long
  chord), and the program's own finishing pass was then reported as a
  collision.
- A recreated job gave every drilling toolpath every hole, made a tap drill,
  pecked what the program did not peck, numbered a tool 0 and posted
  `G43 H0`, and took a helical entry for 3D work (13 times the cutting).
- On a recreated lathe job the chuck was put where a driven tool works, and
  the driven-tool toolpaths were left out without a word.
- A recreated wire job posted one pass where the program had three, because
  its toolpaths were set to cut on the line. The side is now read from the
  program's G41 or G42. **Check on your control** that the side comes back
  right before trusting a program posted from such a job.
- The checker said nothing of a coordinate no machine can reach.

**Still open** (found, not fixed)

- [ ] A recreated plasma, laser or waterjet job pierces on the part's own
      line when posted from the job: the program's lead-ins are left off the
      outlines, and a cut on the line has no lead-in.
- [ ] A program with two work offsets or pallets is recreated as one part
      with both overlaid.
- [ ] Driven-tool work on a lathe is not recreated (now said, not silent).
- [ ] Fix and Attempt to fix all change a program that a CAM job wrote; the
      change is lost the next time the job posts.
- [ ] The window walk-through (every branch and toolpath window opened by
      itself on every sample, pointer swept over it) found no crash, but it
      never clicks: buttons inside the windows are untried.

---

## 0. The redesigned toolpaths list (every machine)

- [ ] Import `samples/plate.dxf`. The panel shows the four "How this list
      works" steps, a **Job** section and a **Work offsets** section. **Hide**
      puts the steps away and they stay hidden next time.
- [ ] Click **Stock**: a window opens beside the list, not on top of it.
      Click the row again: it closes. Open two at once and drag them apart.
- [ ] Add a Contour from the toolbar: its window opens by itself. Close it,
      then **Edit** and a double-click both bring it back.
- [ ] **Add setup**: a second setup appears under the same G54 band.
      **Add offset**: a green G55 band appears with one empty setup. After
      six offsets Add offset greys out.
- [ ] The offsets are coloured tabs side by side. Click **G55**: its
      setups show and the viewer changes to it. **All** lists every offset.
- [ ] Open **Placement**, press **Click a face or feature**, click a hole
      of `samples/plate.dxf` in the viewer: the drawing moves so the hole's
      centre is X0 Y0. Try **Front left corner** on the outer outline.
- [ ] While picking, a banner says what a click does and the face under
      the pointer is edged in yellow. After the click a "G54 zero" mark
      with X Y Z arrows sits where the zero now is.
- [ ] Point at a corner of `samples/cube.step`: a dot and "corner" show;
      click and the zero is on that corner. Point along an edge: the whole
      edge lights up with "middle of this edge". The rounded corner's
      curve is an edge of its own, apart from the straight ones.
- [ ] In Placement, **Turn the axes**: About X **+90** changes Side up to
      Front and the cube shows another side; four presses come back to
      Top. About Z +90 changes Turned. On a flat drawing the X and Y
      quarter turns are greyed and 180 turns it over.
- [ ] In the 3D view the model does not move or change shade when the
      zero is picked, the axes are turned, or the setup is changed: only
      the zero mark, the grid and the axis ball move.
- [ ] **Point X**, then click a straight edge of the cube: the status bar
      says how far the part was turned. A curved edge is refused.
- [ ] With `samples/cube.step`, click the top face: X0 Y0 goes to its
      middle and Z0 to its height. Turn the setup 90: the same spot is
      still the zero. **Undo** takes the click back.
- [ ] Click a greyed toolpath of another setup: the list and viewer change
      to that setup.
- [ ] Untick a toolpath: its dot turns grey. A Pocket with nothing to cut
      shows an amber dot.
- [ ] Switch the job to **Lathe**: the list has the same rows, band and
      dots. **Stock** opens in a window; adding Rough opens its window;
      Tailstock in shows a grey dot and its "from here on" line.
- [ ] **Holding devices** has Vises, Clamps and Fixtures tabs with counts.
      Each shows only its own kind and its own Add and From library.
      Adding a vise from the library while on Clamps switches to Vises.
- [ ] Open **Holding devices**, the **Clamps** tab, **Add clamp**: handles appear on it in the viewer.
      Drag a square: that side stretches. Drag the dot: it moves. Drag the
      corner arrows: its top and its underside. The view does not turn
      while a handle is dragged.
- [ ] A vise is listed as one item. Drag a handle on either jaw: the other
      jaw changes the same way and both stay against the stock. **Step**
      sets Step (how much of the model is in the jaws) to 3 mm and draws
      a ledge under the stock; **Grip** sets 1.5 mm and draws a toothed edge. Change the stock's size: the jaws
      close on it again.
- [ ] **Add vise > Jaws front and back**: two jaws touch the front and back
      of the stock. Drag a jaw towards the stock: it will not go in. Type
      a Y that puts it inside: it is moved back out, with a line saying so.
- [ ] Add a Contour round the cube, full depth, with a plain-jaw vise on
      it: the Contour's dot is red, its line says LEFT OUT and names the
      jaw, and the program has no Contour in it. Set its depth above the
      jaw tops, or delete the vise: it is posted again.
- [ ] In **Holding devices**, set **Tools stay away by** to 3 mm: a toolpath
      passing 2 mm from a clamp turns red and says how near it would come.
- [ ] **Add fixture > Plate under the stock**: a contour to the full depth
      of the stock is still posted; a hole drilled deeper is left out.
- [ ] **Library...** opens a window with Vises, Clamps and Fixtures tabs,
      items in aligned columns under headings. Type `125` in the find box:
      only matching rows stay. **Add** puts one on the job; **x** forgets
      it; **Standard set** brings it back.
- [ ] **From library > Vises > Machine vises, step jaws > 150 mm vise, step jaws**: the vise arrives with
      150 mm jaws and Step 3 mm. Change it, press **Keep**, restart BiCAM:
      it is still in **Library**. **x** forgets one.
- [ ] **Collisions** in the Job list says "none found" on a sound job. Give
      a Pocket 12 mm depth, Sticks out 6 and Holder diameter 32: it says
      FOUND, the Pocket's dot is red, the window lists "Holder in the
      stock", and **Show** rings the place in the viewer.
- [ ] With a collision, **Save NC** and **Send** refuse and say why. Untick
      **Hold the program back**: they work again.
- [ ] Put two clamps in the same place: "Holding devices overlap" is listed
      under "Before anything moves".
- [ ] On a **Lathe** job, **Collisions** says "none found" for Face, Rough
      and Finish on `samples/shaft.dxf`. In **Machine**, set the bar's
      length out of the jaws shorter than the part: it says FOUND, the
      toolpaths that reach the jaws have red dots, and the window gives
      the place as X (diameter) and Z.
- [ ] **More > Wire EDM**, a Wire cut round `samples/plate.dxf`, a clamp
      across its edge: Collisions says "the wire runs into" the clamp.
      Move the clamp clear: none found. The same with **Plasma**; a
      fixture plate under the sheet raises nothing.
- [ ] A Contour round `samples/plate.dxf` with a clamp across its edge:
      Collisions says "none found, 1 avoided", the Contour is posted, and
      the path in the viewer breaks at the clamp and passes over it at
      the clearance height. Untick **Avoid collisions where it can**: the
      Contour is left out instead.
- [ ] The same with **Plasma**: the cut is parted and a bridge left. With
      **Wire EDM**: that outline is not cut. On the **Lathe**, with the
      bar too short out of the jaws: Rough and Finish stop short and say
      by how much.
- [ ] A posted program begins with `( MODEL: ...)`, `( STOCK: ...)` and
      `( SETUP: ...)` remarks, and has a `( TOOLPATH n: ...)` remark above
      each toolpath. Untick **Post > Information**: they are gone.
- [ ] The program's head also has `( SHAPE: ...)` with volume and weight,
      `( HOLES: ...)` by diameter and `( TO CUT AWAY: ...)`. Change the
      material under Properties: the weight follows. The Toolpaths panel
      shows them under **The model**.
- [ ] Click **Toolpaths** on the left rail: every toolpath of the program
      is listed with tool, speed, feeds, depths, length and time. Clicking
      a name goes to it in the program.
- [ ] Open `samples/mastercam.nc`: its operations are listed by the names
      in its remarks, with the tools from its tool list. Edit a feed in
      the program: the panel follows.
- [ ] Import `samples/cube.step` and add nothing: **Model** is the first
      row of the Job list and shows the file and size. Its window gives
      faces, surface, volume, weight, what is cut away and the features
      found. The **Toolpaths** rail panel shows the same under The model.
- [ ] Import `samples/plate.dxf`: Model lists its outlines, area, holes by
      diameter, and the pocket and holes as features found.
- [ ] In the CAM layout, open `samples/mastercam.nc`: the list fills with
      its 11 toolpaths under their own names and the part appears in the
      viewer, without being asked. The program text is unchanged.
- [ ] **Model** in the Job list gives the recreated part's size and volume.
- [ ] **The other branches' windows** (new 2026-11-22): open each branch of the tree on a mill job and a lathe job. Each should open large, with the branches listed on the left, its settings in the middle and a diagram on the right. Stock should show coloured leader lines to the block diagram. Picking another branch on the left should swap windows. Note anything cut off, or any window that opens partly off the screen.
- [ ] **Wire, plasma, laser, waterjet windows** (new 2026-11-22): on each of these machines open a toolpath by clicking it and open the machine's own branch. The diagram should be the machine's own (kerf, lead-in, overcut, joint; or wire, spark gap, skim, lead-in) with leader lines to the rows. Note anything that still shows a milling cutter.
- [x] **3D mouse** (new 2026-11-23): tried on 2026-11-23 with a 3Dconnexion SpaceNavigator on USB, read through spacenavd: it pans, zooms and turns, and the directions feel right as they come. Still to try: reading it without spacenavd (needs `packaging/70-bicam-3dmouse.rules` installed), other models, and the speed over a long session.
- [ ] **Toolbar at any window size** (fixed 2026-11-22): on each machine and in the editor layout, make the window narrow, wide, and maximised. Every toolbar button and the run time, tool count and problem count should be visible, on more rows when it is narrow. Note any size where something is cut off.
- [ ] **Job warnings in the Problems report** (new 2026-11-22): open `samples/order_example.bicam` and open Problems on the rail. It should list an Order warning and the job's notes, and the counts on the rail and at the foot of the window should include them. Drag Face to the top: the warning should leave the report. Set up a collision (a clamp in a toolpath's way with avoidance off): it should appear as an error beginning Collision.
- [ ] **Order and collision checks follow the order** (new 2026-11-22): on a mill job drag Face below another toolpath, and a drill below its tap; on a lathe job drag Finish above Rough, and something below Part off. An orange line beginning Order should appear under the list each time, and go when the order is put right. Collisions should be looked for again after each move. Try it on a job recreated from an .nc file too. Note any Order line that is a false alarm for the way you work.
- [ ] **Switching machines keeps the toolpaths** (fixed 2026-11-22): open a lathe job, press Mill, then Lathe: the lathe toolpaths should be back as they were. Do the same from Wire and from Laser, with a setting changed first: the setting should be kept.
- [ ] **Dragging toolpaths** (new 2026-11-22): on each machine, press on a toolpath in the tree and drag it up or down. A line should show where it will go, and letting go should put it there and renumber the list. A plain click should still open the window, not start a drag. Check the posted program runs the toolpaths in the new order.
- [ ] **Toolpaths open on a click** (new 2026-11-22): in the tree, on each machine, the toolpath rows have no Edit button. A click on a row should open its window, a second click on the same row close it, and a click on another row switch to that one. Up, Dn, Copy and Delete should act on the row clicked last.
- [ ] **Call next tool** (new 2026-11-22): in the tree open Post and tick Next tool. In a job with two or more tools, each `T.. M6` should be followed by a line with the next tool's T number alone, and the last by the first tool's. **Handbook check:** confirm your machine pre-selects on a T word without M6 and does not change tools on it.
- [ ] **Attempt to fix** (new 2026-11-22): open `samples/checks_example.nc`, open Problems. Press Fix on one message and check the line was changed as the bar at the foot says. Press Undo fix. Press Attempt to fix all: about 26 messages should go down to 3, and What the last attempt did should list each change. Read the program: is every change one you would have made? Note any fix that is wrong for your control.
- [ ] **H and D checks, illegal characters** (new 2026-11-22): open `samples/checks_example.nc`. Every faulty line should be marked, with a message that says what is wrong. Then open your own proven programs: note any H, D or character message that is a false alarm on your control (for one, whether your control needs a D word with G41).
- [ ] **Direction of a rotation** (new 2026-11-22): Tools > Transform > Rotate. Rotate a program 90 counter-clockwise, undo, then 90 clockwise, and check each turned the way it says.
- [ ] **Resizing every other window** (new 2026-11-22): open Go to line, Renumber lines, Transform, About, Keyboard shortcuts, the Holding device library, Speeds and feeds, Features, Draw, Tool library, the guide and Machine connection. Each should open at its usual size, and dragging a corner should scale its text. Note any that opens too small, cuts text off, or creeps bigger by itself.
- [ ] **Resizing the windows** (new 2026-11-22): drag a corner of a toolpath's window and of a branch's window, smaller and larger, on each machine. The text, pictures and diagram should scale with it, the window should stay the size you leave it at (not creep bigger), and the leader lines should still meet their rows.
- [ ] **The toolpath window** (new 2026-11-22): open a toolpath by clicking it, on a mill job and on a lathe job. It should have pages and a quick view on the left, parameters with small pictures in the middle, and a big diagram on the right. Pointing at a parameter should show it in the diagram in its own colour, drawn heavier. The buttons on the left (Tool, Speeds and feeds, Cut, Geometry) should each show only their own parameters. Note any parameter that is on the wrong page. A coloured leader line should join each row to its place in the diagram and follow the row when the list scrolls. Note any picture that is wrong or unclear.
- [ ] **Cut-off material** (new 2026-11-22): open a milling program that cuts a window right through, or cuts the part free of a frame. The recreated model should show the part only, not the slug or the frame.
- [ ] **Round holes and corners** (new 2026-11-22): open a milling program with drilled holes and rounded corners. In the recreated model they should be round and smooth, not in steps. A program that uses a ball cutter is still stepped.
- [ ] **Wire, plasma, laser, waterjet programs** (new 2026-11-22): post a wire job and a plasma, laser or waterjet job, save each as .nc, open the .nc in the CAM layout. The Machine should show the right machine, the toolpaths should be listed as Contour toolpaths, and the drawing should show each cut as one closed outline with no lead-in tail. A wire toolpath with 3 passes should come back with 3 passes.
- [ ] Open a wire or torch program from another CAM system: is the machine recognised from its remarks, and are the outlines right? (Recognition needs a remark that says WIRE EDM, PLASMA, LASER or WATERJET.)
      **Edit** on a toolpath shows the tool, speed, feeds and depth the
      program runs it at.
- [ ] **Post from the job** replaces the program with BiCAM's own;
      **Forget this job** (try it on a fresh open) leaves a plain program.
- [ ] In the CAM layout, open `samples/lathe.nc`: a lathe job appears with
      its six toolpaths (face, rough, finish, groove, thread, drill) and
      the part's profile in the viewer. **Model** gives its length,
      diameter and volume. The program text is unchanged.
- [ ] On a lathe job from `samples/shaft.dxf`, add **Drill**: Collisions
      reports "Part cut into", since the drawing is solid there. A Centre
      drill is not reported. With `samples/bush.dxf` a 10 mm Drill up its
      12 mm bore is clean; a 14 mm one is reported.

## 1. Check against your handbooks before anything runs

These were written from memory. Each is a line or a number in a program that
a machine will obey, so they matter more than anything else here.

- [ ] **Mill probing macros.** Post a probing toolpath with the Fanuc / Haas
      post and compare with your Renishaw handbook: `G65 P9810` (protected
      move), `P9811` (single face), `P9812` (web / pocket), `P9814` (bore /
      boss), `P9816` (outside corner), and the words `S` (work offset),
      `H` (tolerance), `M` (position tolerance), `T` (tool to correct),
      `F` (share of the error), `W1.` (print).
- [ ] **Lathe probing macros.** `G65 P9810` and `P9811` with `S`, `H`, `T`,
      `W1.` against your lathe probe's handbook.
- [ ] **Mill tool setter lines** (Machine in the tree): they start as
      `G65 P9851 T{t}`, `G65 P9852 T{t} D{d}`, `G65 P9853 T{t} H{h}`.
      Replace them with your setter's own.
- [ ] **Lathe tool setter line** (Machine in the lathe's tree): it starts as
      `G65 P9011 B{b} T{t}{h}`. Replace it with your setter's own, and fill
      in the codes that bring the arm down and take it back.
- [ ] **Wire EDM codes** (Wire in the tree): thread `M20`, cut `M21`, stop
      `M0`. A Fanuc uses `M60` / `M50`.
- [ ] **Wire taper direction.** The program uses `G51` for "leans left of
      the way it is going" and `G52` for right, cancelled by `G50`. Cut a
      test piece and compare with the remark in the program that says which
      face is wider.
- [ ] **Wire taper angle letter** (`A`, or `T` on a Fanuc) and whether your
      machine wants 4-axis `U V` as a distance from `X Y` or as a position.
- [ ] **Lathe tip directions** assumed for tool setting and offsets: 3 for
      outside turning, 2 for boring, 6 for inside thread and groove, 7 for
      drills, 8 for outside groove, part-off and thread.
- [ ] **Plasma, laser and waterjet codes** (under the machine's name in the
      tree): start `M3` (laser `M3 S1000`), stop `M5`, and the pierce wait,
      written `G4 X..` on a Fanuc post and `G4 P..` on the others. Check
      which your table wants, and that its `G4` is in seconds.
- [ ] **Sliding-headstock Z.** The program takes Z+ as feeding the bar out,
      with Z0 at the front face. Check that against your machine before
      anything else in Swiss mode.

---

## 2. Mill

Open `samples/plate.dxf` and add a Contour.

### Machine and spindle head
- [ ] Open **Machine** in the tree and tick **Check the job against this
      machine**. The table and travel box appear in the view.
- [ ] Tick **Spindle head**. Play, Reset, Speed and a slider appear under
      the view.
- [ ] Press **Play**. The tool moves, with a round nose and a box above it.
- [ ] In the Contour's Tool settings set **Sticks out** 25, **Holder
      diameter** 50, **Holder length** 65. Add a clamp close beside the
      outline, 35 mm high. A warning "the tool holder runs into ..." appears
      under the tree, and the head turns red with a note when it gets there.
- [ ] Set **Holder length** to 5. A warning that the tool is too short to
      reach appears.
- [ ] The **Machine** button over the view hides the table, travel and head.

### Run time with acceleration
- [ ] Under Machine tick **Time with acceleration**. The run time at the
      foot of the window changes (only slightly at low feeds).
- [ ] Raise the toolpath's feed a lot and compare the run time with it on
      and off: the difference should grow.

### Tool life
- [ ] Set **Tool life** in a toolpath's Tool settings to 30 min. Save the
      **Setup sheet** and open it in a browser: the Tools table shows that
      tool's life and how much one part uses.

### Undercut toolpaths
- [ ] Draw an open line from the stock edge inwards. Add a Contour on it,
      Side **On the line**, tick **T-slot / dovetail**, choose a T-slot
      cutter. In **Solid** view the slot shows as a T with its roof on.
- [ ] Tick **Starts in a hole** on a line that reaches no edge: no
      "carried on to the edge" warning.

### Probing
- [ ] The toolbar's **Probe** button opens a menu with **Probe the part**
      and **Set tools**.
- [ ] Add **Probe the part**. Change **Measure** through all ten kinds: the
      rows below change to suit (Diameter or Width, Material in X / Y,
      Depth, Starts off by).
- [ ] For Bore centre, **From a drawn hole** fills in the place and size
      (needs a circle in the drawing).
- [ ] Switch the Post to LinuxCNC: bore, boss, pocket, web and corner are
      marked "(Fanuc / Haas)" and give a warning; a surface gives `G38.2`
      and `G10 L20`.
- [ ] Set **Size within** and **Correct tool**: the measuring line gains
      `H` and `T` words. Tick **Set work offset** as well on a face: a
      warning says the two contradict.
- [ ] The setup sheet has a **Probing** table.

### Setting tools
- [ ] Add **Probe > Set tools** and move it to the top of the list. The
      program begins by calling each tool and a `G65 P9851` line for each.
- [ ] Tick **Measure milling cutters' too**: an end mill gets a second
      line, a drill does not.
- [ ] Set **Broken beyond** to 0.5: the lines become the broken-tool ones.
- [ ] Change the three lines under Machine: the program follows.

### Offsets read back
- [ ] Under Machine press **Read from a file...** and choose
      `samples/offsets_mill.nc`. Lines appear for the job's tools: T1 as
      152.320 mm long and 5.960 across against 6.000.
- [ ] Press **Use the measured diameters**: the toolpath's Diameter becomes
      5.96 and the path moves.
- [ ] **Forget** removes the lines.
- [ ] Try a real offsets file from your control. Note anything not read.

### Thread milling
- [ ] A Drill toolpath with Cycle **Thread mill** has rows for **Thread**
      (In a hole / On a boss), **Hand** (Right / Left) and **On and off**.
      The line beside Hand changes to say which way the cut runs.
- [ ] **On a boss**: the path comes down outside the circle, never over it.
- [ ] **Round half circles**: the path arrives at the thread on a curve.

### Flow finishing (needs a 3D model, e.g. `samples/dome.stl`)
- [ ] Draw a line across the part. A Surface toolpath with Pattern **Flow**
      and that line picked under Geometry gives passes that follow it.
- [ ] **Across it** gives passes that cross the line instead.

### Dog-bone corners
- [ ] On a Pocket or an inside Contour tick **Dog-bone** beside Corners:
      the path gains a short step into each sharp inside corner.

### Vice, table and tool change
- [ ] Under Machine tick **A vice**: two orange jaws and a body appear
      round the stock. Set **Grips** to the stock's thickness and add a
      Contour round the outside: a warning that the tool runs into a jaw.
- [ ] Give **Table** a size bigger than the travel: the slab grows.
- [ ] With Spindle head on, set **Tool change** room to 80 and give a tool
      a long Sticks out and Holder length: a warning that it cannot be
      changed over the work.
- [ ] Tick **Follow** under the view and press Play: the work moves under
      a still tool.

### 4 and 5 axis (set Rotary axes under Machine)
- [ ] With Spindle head on and a tilted toolpath (Tilt on a Surface), the
      head is drawn leaning with the tool as the program plays. Put a tall
      clamp on the side it leans to: it turns red and a warning names it.
- [ ] With 5-axis chosen, a Rough toolpath has **Lean from walls**. Set it
      to 20 and look at the Solid view: the tool leans beside tall walls
      and stands upright in the open. Note anything that looks wrong here;
      this has had no screenshot at all.

### Picking faces and changing the model (open `samples/cube.step`)
- [ ] Add a Surface toolpath, open its Geometry tab and turn on **Pick
      faces on the model**. Click the top of the model: its edge is marked,
      an outline is added, and the passes are kept to that face.
- [ ] Click an upright side: a message says it stands upright, and nothing
      is added.
- [ ] Turn the view and click a face that was hidden: that one is picked.
- [ ] With a Pocket selected, click a level face below the top: the
      Pocket's Depth changes to reach it.
- [ ] On a model with a hole through a flat face, set the list beside the
      button to **closes its holes** and click the face: the hole is
      covered. **Undo model change** brings it back.
- [ ] Set the list to **deletes it** and click a face: it goes, and
      **Undo model change** brings it back.
- [ ] Try picking on an STL (`samples/dome.stl`): a flat is picked whole.

---

## 3. Lathe

Open `samples/shaft.dxf`, press **Lathe**, and add Face, Rough, Finish,
Groove, Thread and Part off.

### Setup sheet
- [ ] **Setup sheet** is on the toolbar and not cut off at the right.
- [ ] Save it and open it in a browser. Check the picture (bar, part, jaws,
      parting cut, red zero mark), the Turret table and the Toolpaths table.
      Print preview: does it fit a page?

### The lathe as a machine
- [ ] Open **Machine** in the lathe's tree and tick **Check the job against
      this lathe**. The chuck and two jaws appear; Play appears under the
      view.
- [ ] Set **Bar stands out** to 48: warnings say the bar is too short and
      that Finish turn and Part off run into the jaws.
- [ ] Set it to 200: a warning about standing out more than four times the
      diameter. Add a Centre drill and Tailstock in (Support menu): it goes.
- [ ] In Part off's Tool settings set **Stands out** to 10: a warning that
      the block would run into the bar.

### Probing and tool setting
- [ ] **More > Probe** adds a probing entry. Try Face (Z), Outside diameter
      and Bore diameter; an outside diameter measured behind a bigger
      shoulder is refused with a warning.
- [ ] **More > Set tools** adds an entry; at the top of the list the program
      begins with the arm coming down (an `M0` stop unless you gave a code)
      and one measuring line a station.
- [ ] Name one station and set **Broken beyond**: one line, with an `H`.

### Offsets read back
- [ ] Under Machine press **Read from a file...** and choose
      `samples/offsets_lathe.nc`. T02 shows a nose of 0.800 against 0.400 in
      the job, and T03 shows "not set", in orange.
- [ ] **Use the control's nose radii** changes the Finish toolpath's nose.
- [ ] Try a real offsets file from your lathe.

### The turret's other tools
- [ ] Under Machine tick **Its other tools**. Give a Finish turn a
      **Stands out** of 40 and add a Drill in the next station with a
      Stands out of 120. With a 250 mm chuck a warning says the drill would
      run into the chuck while the finishing tool cuts. Move the drill to
      the far side of the turret (station 8 or 9): the warning goes.

### Sliding headstock (Swiss type)
- [ ] Tick **Sliding headstock (Swiss type)** under Machine. The program's
      Z values become positive along the part, with a remark at the top
      saying so, and none goes more than 3 mm negative.
- [ ] The simulator still shows the cuts on the part, not mirrored off it.
- [ ] With Rough then Finish over the whole length, a warning says the
      finish pass draws turned bar back into the bushing. With Face, one
      Finish pass and Part off there is no warning.
- [ ] Set **Headstock travel** below the part's length: a warning.

---

## 4. Wire EDM

Open `samples/plate.dxf` and choose **More > Wire EDM** on the toolbar.

### Basic cuts
- [ ] The toolbar shows only **Wire cut**; the tree's title says Wire EDM.
- [ ] Add a Wire cut and pick the outside outline under Geometry. **Keep:
      The inside (a punch)**. The path shows a lead-in from outside.
- [ ] Pick a hole and choose **The outside (a die)**: with no point drawn
      inside it a warning says where a start hole is assumed. Draw a point
      inside (Draw > Point): the warning goes and the lead-in starts there.
- [ ] Set **Passes** to 3: the line under the settings lists D1 to D3.
- [ ] Set a **Tab**: the program has an `M0 ( SECURE THE SLUG ... )`.

### Taper and 4-axis
- [ ] Set **Taper** to 1.5: **Wire's top leans** appears, with a line
      saying which face is wider. The program has `G51` / `G52` and `G50`.
- [ ] Tick **Different top and bottom** and pick two closed outlines: the
      moves gain `U` and `V`. **Swap** changes which is the bottom.

### No-core, corners
- [ ] On a small die opening tick **Erode it all away**. In **Solid** view
      the whole opening is cut away in rings.
- [ ] Set **At corners** to each choice in turn and look at the program:
      lower feeds near corners, `G4` at corners, or loops outside them.
- [ ] Set **Inside corners, relief** to 1.5 on a rectangular die: in Solid
      view a round pocket shows at each corner. Set it to 0.1: a warning
      that it is no bigger than the wire's offset.

### Solid view and setup sheet
- [ ] **Solid** shows the wire's slot cut through the stock, and the legend
      reads "Wire, 0.29 mm slot".
- [ ] **Setup sheet** saves a page with Offsets to set, a picture with
      numbered start points and tabs in orange, and a Cuts table. Check the
      numbers beside the start points are readable.

---

## 5. Plasma, laser and waterjet

Open `samples/plate.dxf` and choose **More > Plasma**.

- [ ] The toolbar shows only **Cut**; the tree's title says Plasma, and
      there is a Plasma entry with Kerf, Feed, Start / stop, Pierce wait,
      Height, Lead-in and Overcut.
- [ ] Add a Cut on the outside outline (**Keep: The inside (a part)**) and
      one on a hole (**The outside (a hole)**). Put the part first in the
      list: a warning says holes are cut first, and the program does so.
- [ ] Each cut in the program reads: move over the pierce point, down to
      pierce height, start, wait, down to cutting height, cut, stop, up.
- [ ] Untick **Set by the program** under Height: no Z moves are left.
- [ ] Choose **By the control** beside Allowed for: `G41 D1` appears and
      the remark at the top gives the D1 to set.
- [ ] Give a **Joint** of 3 mm: the cut stops short of where it began.
- [ ] **Solid** shows the cuts as slots through the sheet, and the legend
      names the process and the slot's width.
- [ ] **More > Laser** and **More > Waterjet** each bring their own
      figures; **Mill** goes back to the milling toolpaths, still there.

### Nesting
- [ ] With the Cuts set up on one part, open **Draw** and, under **Nest on
      a sheet**, ask for 6 of each part on a sheet big enough. Six parts
      appear in rows, each with its holes, and the program cuts them all.
- [ ] A sheet too small for all of them: the line under the button says
      how many fitted.
- [ ] Untick **May be turned** on a tall narrow part: none is laid on its
      side.
- [ ] **Undo** (at the top of the Toolpaths panel) takes the nesting back.

---

## 6. Things that should still work as before

A quick pass to catch anything broken along the way.

- [ ] Open, edit and save an ordinary program (`samples/mill.nc`).
- [ ] The simulator plays `samples/mill.nc` and `samples/lathe.nc`.
- [ ] A mill job with Face, Pocket and Drill posts and simulates in Solid.
- [ ] Save job, close, Open job: every setting above comes back.
- [ ] Undo and Redo step back and forward through changes to a job.
- [ ] Mill, Lathe and the machines under More can be switched between
      without losing the drawing or the milling toolpaths.

---

## What to send back

For anything that fails: the section and line, what you did, and what
happened. A screenshot or the first few lines of the posted program helps.
For the handbook checks in section 1, the correct line from your handbook is
all that is needed.
