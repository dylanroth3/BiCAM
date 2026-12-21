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

**Fixed after the hunt** (the five items that were left open; each has a test)

- A recreated plasma, laser or waterjet job pierced on the part's own line
  when posted from the job. Its outlines are now the part's true size (half
  the kerf the program allows for taken off again), each toolpath is an
  inside or an outside cut by where the program pierces, and the lead-in,
  overrun and joint are read from the program and set in the job.
- A program on two work offsets, or two pallets, came back as one part with
  both laid over each other. Each now comes back as a setup of its own, with
  its own toolpaths, the parts drawn side by side.
- Driven-tool work on a lathe was left out. Holes in the end, holes across
  the part and flats milled on the end are now made again from the program's
  lines. (Keyways, side flats, pockets, slots and free-form milling
  followed: see **Fixed after that**, below.)
- Fix and Attempt to fix all changed a program that a CAM job writes, and
  the change was lost the next time the job posted. They are now greyed on
  such a program, and say why.
- The window walk-through never clicked. It now clicks, drags, types and
  presses Enter, Tab and Escape at seeded places inside every window it
  opens, then in the toolpaths list and the reports. Run in the CAM layout
  over all 23 samples: 8,869 clicks, drags and key presses, about 300 to
  440 a sample, and nothing crashed, hung or grew in memory (the most any
  run held was 0.25 GB). A second pass with other click places over five
  of the samples (about 2,040 more) was as clean. Two clicks asked for a
  file dialog and were held back, as were all saves, so nothing was
  written. Those clicks were blind, and that walk-through was built into
  a throwaway copy of the program. (The one that took its place knows
  what it clicks and is part of the source: see **Fixed after that**.)

Check these by hand:

- [ ] Open `samples/plasma_sheet.nc` in the CAM layout. The list has
      **Window** and **Part**; open each: Window keeps **The outside (a
      hole)**, Part **The inside (a part)**. The Plasma entry reads kerf
      1.2, lead-in 5, overcut 1.
- [ ] Press **Post from the job**. Each cut in the new program starts with
      a rapid to a point 5 mm off the outline, in the scrap (inside the
      window, outside the part), then a `G1` onto the cut. Compare with the
      original: the same sizes, to a few hundredths.
- [ ] The same with `samples/laser_sheet.nc` and
      `samples/waterjet_sheet.nc` (lead-ins 2 and 4 mm).
- [ ] Open `samples/two_offsets.nc`. Work offsets shows **G54** and
      **G55**, each with one setup. G54 has the two slots and one hole; G55
      the two round cuts and one hole. The viewer shows two parts side by
      side, and only the moves of the setup that is picked.
- [ ] Click the G55 setup: its zero mark is on the round boss, and the
      Offset tabs above the picture have G55 picked. Collisions reports
      nothing for either setup.
- [ ] Open `samples/pallets.nc`: the same, with setups **Pallet 1** and
      **Pallet 2**, both on G54.
- [ ] Open `samples/mill_turn.nc` (controller set for a lathe). The list
      has, after the turning: **Mill flats** (6 flats, 36 across, 8 deep),
      **End drill** (4 holes on a 20 circle from 45 degrees, 12 deep, peck
      4) and **Cross drill** (2 holes at Z-30, 11 deep). Post from the job:
      the hexagon, `G83` with `C135. C225. C315.` and `G87 X24.` with
      `C180.` are all there.
- [ ] Import `samples/plate.dxf`, add a Contour, and make the program
      wrong in a way the checker reports (Post > Customise > replace `G43`
      with `G43.` say). In Problems, **Fix** and **Attempt to fix all** are
      grey and say the program is written by its job.
- [ ] Open `samples/checks_example.nc`: there the Fix buttons work as
      before.

**Fixed after that** (the five limits that were left; each has a test)

- A recreated sheet job started each cut in the middle of its longest
  straight side. A cut toolpath now has **Start**: *Middle of the longest
  side* or *Where the outline begins*. A recreated job's outlines are
  drawn from where the program begins each cut, and its toolpaths are set
  to *Where the outline begins*, so the job begins each cut where the
  program does.
- A recreated job with a setup for each work offset had one stock round
  all the parts, and a 3D (Surface) toolpath worked over every part. Each
  setup now has its own part alone (**Part: Its own, of several**), with
  its own stock round it, and a Surface toolpath works over that part
  only. **Whole model** beside it goes back to all the parts.
- Only a mill's program was split by work offset. Lathe, wire EDM, plasma,
  laser and waterjet programs on more than one offset now come back with
  a setup for each as well (on a lathe under **Setups**, each with its own
  bar, profile and toolpaths).
- Driven-tool work that was left out is now made again: **Keyway**
  (straight or winding), **Side flats**, **Side pocket** (centred on the
  part), **Face slot**, and **Free-form** milling with a ball mill. A
  free-form job is made from a 3D model worked out from where the ball's
  tip goes, since what it leaves is not round.
- The walk-through is part of the source (`src/walk.rs`, built with
  `--features walk`) and is no longer blind: see **The walk-through**,
  below.

**The walk-through**

A copy built with `cargo build --release --features walk` (the packages
are built without it) takes `bicam --walk-through FILE`. It opens the file
with no window on the screen, in the CAM layout and then the Machinist
layout, and works its way through what is there:

- it reads every control from the window as a screen reader would, clicks
  each with the pointer, and checks that the click landed on the control
  it was aimed at. Where another control is in front it says so, and
  presses the one it wanted by its name instead;
- it types `7`, `0`, `-3`, `0.001`, `999999`, `abc` and `12.5` into the
  number and text boxes;
- after anything that changed a job it checks that the job saves and
  opens again as the same job, posts a program with no broken number in
  it, is taken back exactly by Undo and put back by Redo;
- it watches the most memory the program has held at once (so a click
  that asks for a gigabyte and gives it straight back counts), and ends
  a walk with a fault when that has grown by more than 700 MB;
- it times every click: over 4 seconds is listed as slow, over 30 is a
  fault.

Run it a few files at a time and under a limit on memory. It types
numbers no one would, so what it finds can be a program that asks for
everything the computer has: eight walks at once with no limit used up
this computer's memory on 2026-12-06 and the desktop went down with them.

```bash
( ulimit -v 2500000; ./target/release/bicam --walk-through --steps 300 --trace samples/plate.dxf )
```

`--keep FILE` writes the job to FILE after every click, so a walk that
hangs or is killed leaves behind the job that did it. `cargo test
--release --features walk` runs a short walk as one of the tests
(`the_walk_through_finds_nothing_wrong`); plain `cargo test` does not.

The last run (2026-12-06; all 33 files in `samples/`, 300 steps in
each layout, three files at a time under the limit above): 11,889
clicks and entries made, 9,036 of them in the CAM layout (a drawing, a
model or a job has next to nothing to click in the Machinist layout);
2,050 changes to a job checked; no fault. The most memory one walk held
was 474 MB, and the longest took 2 minutes 44 seconds (`five_axis.nc`).
7 clicks were slow to answer (5 to 10 seconds), all in the CAM layout and
all on the samples with a 3D model (`samples/camshaft.stl`,
`samples/cube.step`, `samples/dome.stl`): see **Still open**.

**Found by the walk-through, and fixed**

- Undo did nothing in a job made again from a program until **Post from
  the job** had been pressed (listed above, with its check by hand).
- The program closed when a part with a 3D model was **Turned** on the
  table after its features had been found: each feature was looked up by
  the number its outline had before the turn. Features are now found the
  same however the part is turned, and with the top up the drawing turns
  with the part, so a toolpath keeps the outlines it was given. Test:
  `features_are_found_in_a_model_and_machined`.
- **Repeat** 200 x 200 with **Round a point** 360 on one toolpath made
  14 million copies of it and asked for gigabytes of memory. A toolpath
  whose copies come to more than 400,000 moves is now left out of the
  program, with the reason beside it. So is one toolpath of more than
  600,000 moves (two million for 3D work), 3D roughing of more than 2000
  levels and 3D work of more than 10,000 passes. Test:
  `numbers_out_of_all_reason_are_turned_away`.
- A lathe drawing scaled up to tens of metres was programmed all the
  same, and each step of Undo then kept 30 MB. A part over 10 m long is
  now turned away for a lathe, with its reason. The same test.
- Rough, Surface and Waterline on a model scaled up a thousand times
  froze the window for minutes. They are turned away as above. The same
  test.
- Posting a pocket far deeper than its part took 11 seconds, nearly all
  of it in the check for cutting into the model, which worked out the
  same point over and over. It takes a third of a second now and reports
  the same. There is no test of the time itself.
- Switching a milling job with a fine 3D model to **Lathe** asked for
  over a gigabyte for two seconds (`samples/five_axis.nc`, whose model
  has 260,000 triangles): every point dotted over the model to find its
  profile was kept, tens of millions of them. They are no longer kept,
  and the profile comes out the same to the last bit (compared on seven
  models, about each axis and from both ends). The walk did not report
  this one, because it looked at memory only between clicks; it was seen
  in the run's own figures. The walk now watches the peak, as above.
  With the fix that file's walk holds 419 MB at most, where it held
  1,350.
- After a button had been clicked, Ctrl+Z did nothing and changes were
  not noted for Undo until something else was clicked: the button was
  taken for a box being typed in. Only a text box holds them back now.
  This one has no test of its own; the walk checks Undo after every
  click that changes a job.

Check these by hand:

- [ ] Import `samples/cube.step`, press **Templates > Find features...**
      and make the toolpaths. Open **Placement** and set **Turned** to 90
      (or press **90**): the program stays open, the toolpaths are still
      there and still cut the same features, turned with the part.
- [ ] Import `samples/plate.dxf`, add a **Pocket**, and in its settings
      set **Repeat** to 200 x 200 and **Round a point** to 360. The
      toolpath is left out of the program, with a reason beside it that
      so many copies are out of all reason, and the window stays quick.
      Ctrl+Z puts each number back.
- [ ] Delete a toolpath with the **Delete** button and press Ctrl+Z
      straight away, without clicking anywhere first: it comes back.
- [ ] Open `samples/five_axis.nc` and press **Lathe**, with a system
      monitor open beside it: the program's memory does not jump by a
      gigabyte. **Mill** goes back.

Check these by hand:

- [ ] Open `samples/plasma_sheet.nc`. Open **Part**: **Start** reads
      *Where the outline begins*. Press **Post from the job** and compare
      with the original program: each cut goes onto its outline at the
      same place as the original's. The pierce points differ only where
      the original leads in at a slant.
- [ ] Change **Start** to *Middle of the longest side*: the lead-in moves
      to the middle of a side. Ctrl+Z puts it back.
- [ ] Open `samples/two_offsets.nc`. Click the G54 setup, then the G55
      setup: each time the stock box in the viewer goes round that part
      alone, and the setup shows **Part: Its own, of several**. Press
      **Whole model** on one: its stock now goes round both parts. Ctrl+Z
      puts it back.
- [ ] In the G55 setup add a **Surface** toolpath: its passes stay over
      the round part and none run over the plate.
- [ ] Open `samples/two_ends.nc` (a lathe program on G54 and G55).
      **Setups** lists **G54** and **G55**. G54 has a 36 mm bar turned to
      32 for 25 mm; G55 a 30 mm bar turned to 26 for 10 mm. Each shows its
      own profile, and Post from the job writes the one that is picked.
- [ ] Open `samples/driven_tools.nc` (a lathe program). After the turning
      the list has **Keyway** (Z-34 to Z-46, 3 deep, at 90 degrees),
      **Side flats** (24 across, Z-34 to Z-46), **Pocket** (a Side pocket
      12 wide, Z-33 to Z-47, 2 deep) and **Face slot** (on a 12 circle,
      120 degrees round, 2 deep). The box at the head of the list names
      nothing as left out. Post from the job and compare the depths.
- [ ] Open `samples/camshaft.nc` (a lathe program with free-form
      milling; it takes a few seconds). The viewer shows a shaft with a
      cam on it, not a round bar, and the box says the job is made from a
      3D model. The list ends with a **Free-form** toolpath. Collisions
      reports nothing.
- [ ] In any recreated job (open `samples/mill.nc`), delete a toolpath
      **before** pressing Post from the job, then press Ctrl+Z: it comes
      back. (Undo did nothing there before.)

**Still open**

- [ ] Rotary programs are still recreated only roughly (said in the box).
- [ ] A recreated sheet job pierces a lead-in's length straight out from
      where the cut begins. Where the program leads in at a slant or on an
      arc, its pierce point is a little to one side of the job's.
- [ ] A free-form model is as good as the program's passes are close:
      between two passes its surface is taken to run straight. A pocket
      milled off the centre of the part, and free-form milling that
      leaves nothing round at the part's biggest diameter, are still left
      out and named in the box.
- [ ] Some changes freeze the window for 5 to 10 seconds while the
      toolpaths and the checks on them are worked out again, with nothing
      on the screen to say the program is busy. The walk lists them as
      slow. In the last run all seven were on the samples with a 3D
      model: a **Stepover**, **Depth** or **Leave on walls** no one would
      set, and **Surface**, **Waterline** and **Scale** on a job that had
      been given such numbers.
- [ ] The walk-through checks that a control does *something sound*, not
      that a number is the right number or a picture is drawn right. It
      does not drag in the viewer, use the right mouse button or the
      keyboard shortcuts, and it holds back file dialogs, saves and
      connections. The checklist below still wants a hand on the mouse.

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
      zero is picked, the axes are turned about Z, or Turned is changed:
      only the zero mark, the grid, the vise and the axis ball move.
- [ ] Turn the axes about X or Y, change Side up, or click a setup with
      another side up: the model turns over on the screen, so that the
      side being cut is on top, with Z pointing up and the tool above it.
      That is so with **Solid** off as well as on.
- [ ] On a setup with Turned at 30, press **Solid** and press it again:
      the view does not swing round.
- [ ] **Solid before any toolpath** (fixed 2026-12-20): on
      `samples/cube.step` with no toolpaths, press **Solid**: the stock is
      shown whole, as a block, and a note in the corner of the view says
      nothing is cut yet. Before, the model went and nothing came in its
      place. Press **Solid** again: the model is back.
- [ ] **A Contour's lead arcs off the stock** (fixed 2026-12-20): on
      `samples/cube.step`, set **Turned** to 30 in **Placement**, and add a
      Contour round the cube to the full depth with **Lead arcs** at 3. The
      two arcs are by a corner of the cube that touches the edge of the
      stock, outside the stock, not against the middle of a side. Press
      **Solid** and play it: the tool comes down beside the stock at every
      pass, and no notch is left in any of the four corner pieces. Before,
      it came straight down into a corner piece at every pass. Set
      **Turned** back to 0: the arcs are in the middle of a side again.
- [ ] **Lead arcs and the machine's vice** (fixed 2026-12-20): on
      `samples/cube.step`, set the Stock's **Extra on sides** to 8 and
      **Turned** to 90 in **Placement**, and add a Contour round the cube
      20 deep with **Lead arcs** at 10. The two arcs are out past one
      edge of the stock (the part is shown as it was drawn and the axes
      turned, so go by the stock, not by front and right). Open
      **Machine**, tick **Check the job against this machine** and **A
      vice**: the vice is drawn with a jaw against that edge and one
      against the edge opposite, the arcs have moved to an edge with no
      jaw, between the jaws, and nothing under the list says the tool
      runs into a jaw. Set the Contour's depth to 12, which stops above
      the jaws: the arcs are back at the first edge.
- [ ] On `samples/cube.step`, give a Contour of the first setup an outline
      by clicking it, then **Add setup** (it comes bottom up) and give a
      Contour there an outline too. Click the first setup, then the second:
      each Contour still has its own outline picked, not Automatic.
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
      the clearance height. It does not go behind the clamp, off the
      stock, where a heel would stand, and it comes back down on a ramp
      along the outline, not straight down (new 2026-12-17). Untick
      **Avoid collisions where it can**: the Contour is left out instead.
- [ ] Give the stock 30 mm to spare all round (**Stock**) and put the
      clamp wholly on the stock, beside the plate and across the
      Contour's path: now the note says "goes round", and the path goes
      out round the clamp at cutting depth and back onto the outline
      without lifting (new 2026-12-17).
- [ ] A 3D model with stock to spare round it and a clamp on that
      stock, in the way of a **Surface**: every pass goes round the
      clamp on the model's surface, with no lift. A **Rough** goes
      round at the levels where the model lets it and lifts over at
      the others, coming back down on a ramp; between cuts it travels
      above the clamp, never through it (new 2026-12-17).
- [ ] `samples/avoid_example.bicam`: the facing passes go round the
      front of both straps without lifting; the contour lifts over
      them, and nothing goes behind a strap. Nothing is red.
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
- [ ] **Toolbar at any window size** (fixed 2026-11-22): on each machine and in the editor layout, make the window narrow, wide, and maximised. Every toolbar button and the run time, tool count and problem count should be visible, on more rows when it is narrow. Note any size where something is cut off. (Since 2026-12-13 the Machinist layout's toolbar stays on one row and shortens its names instead, and its run time is on the status bar: see 0f.)
- [ ] **Job warnings in the Problems report** (new 2026-11-22): open `samples/order_example.bicam` and open Problems on the rail. It should list an Order warning and the job's notes, and the counts on the rail and at the foot of the window should include them. Drag Face to the top: the warning should leave the report. Set up a collision (a clamp in a toolpath's way with avoidance off): it should appear as an error beginning Collision.
- [ ] **Order and collision checks follow the order** (new 2026-11-22): on a mill job drag Face below another toolpath, and a drill below its tap; on a lathe job drag Finish above Rough, and something below Part off. An orange line beginning Order should appear under the list each time, and go when the order is put right. Collisions should be looked for again after each move. Try it on a job recreated from an .nc file too. Note any Order line that is a false alarm for the way you work.
- [ ] **Switching machines keeps the toolpaths** (fixed 2026-11-22): open a lathe job, press Mill, then Lathe: the lathe toolpaths should be back as they were. Do the same from Wire and from Laser, with a setting changed first: the setting should be kept.
- [ ] **Dragging toolpaths** (new 2026-11-22): on each machine, press on a toolpath in the tree and drag it up or down. A line should show where it will go, and letting go should put it there and renumber the list. A plain click should still open the window, not start a drag. Check the posted program runs the toolpaths in the new order.
- [ ] **Toolpaths open on a click** (new 2026-11-22): in the tree, on each machine, the toolpath rows have no Edit button. A click on a row should open its window, a second click on the same row close it, and a click on another row switch to that one. Up, Dn, Copy and Delete should act on the row clicked last.
- [ ] **Call next tool** (new 2026-11-22): in the tree open Post and tick Next tool. In a job with two or more tools, each `T.. M6` should be followed by a line with the next tool's T number alone, and the last by the first tool's. **Handbook check:** confirm your machine pre-selects on a T word without M6 and does not change tools on it.
- [ ] **Attempt to fix** (new 2026-11-22): open `samples/checks_example.nc`, open Problems. Press Fix on one message and check the line was changed as the bar at the foot says. Press Undo fix. Press Attempt to fix all: about 26 messages should go down to 3, and What the last attempt did should list each change. Read the program: is every change one you would have made? Note any fix that is wrong for your control.
- [ ] **A letter with no number** (new 2026-12-15): in a mill program after a tool change to T2, type a line `G43 H Z15.`. It should be marked as an error whatever the controller is set to. Press Attempt to fix all: the line should read `G43 H2 Z15.`, with no `H` left behind and no message left on it. Then type `G43 H2 H Z15.`: the spare `H` should be reported as left over, and a fix should take it out. A bare letter with nothing to say what its number is (`G1 X F200.`) should be reported and have no Fix.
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

## 0a. The editor: right-click menu and units

In the Machinist layout. Checked by automated tests of the engine and a walk
through the window's controls; not looked at by eye, and not tried on a
machine.

- [ ] Select a few lines with the mouse and right-click on them: the lines
      stay selected and a menu comes up with **Cut**, **Copy**, **Paste** and
      **Select all**. **Copy**, then paste into another program to check.
- [ ] **Cut** takes the selected lines out; Ctrl+Z puts them back.
- [ ] Right-click somewhere else, with nothing selected: the cursor goes
      there, Cut and Copy are grey, and **Paste** puts the clipboard in at
      that place. With lines selected, Paste replaces them.
- [ ] Hold the right button and move the mouse: nothing is selected by it.
- [ ] Copy text in another program on the computer and **Paste** it here.
- [ ] The status bar says **Units: millimetres** for a program with G21 and
      **Units: inches** for one with G20; hovering gives the line.
- [ ] Open `samples/inch_no_units.nc`, an inch program that has no G20 (then
      try one of your own). The status bar says **Units not stated: looks
      like inches** in amber, and hovering says why. Click it: **Write G20 at
      the top** adds the line and nothing else. Edit > Undo tool operation
      takes it back. The same choices are at the foot of the Tools menu.
- [ ] On that program, **Convert to millimetres**: G21, lengths x 25.4, feeds
      x 25.4, the tool list's diameters converted. Spindle speeds, dwells, H,
      D and T numbers, and drilling-cycle repeat counts are as they were. Read
      the whole program through: say what is wrong, with the line.
- [ ] A lathe program with `G71 P.. Q..`, `G76` and `G96`: after converting, P
      and Q of G70 to G73 are unchanged, the G96 surface speed has changed
      between metres and feet a minute, the `G50 S` limit has not, and the
      thread lead is right to four places.
- [ ] With `samples/inch_no_units.nc` open, switch to the CAM layout, then
      back, and write G20 at the top: in the CAM layout the job is made again
      and the plate is now about 50 mm by 32 mm.
- [ ] The CAM layout has no program text under its viewer.

## 0b. Autosave, the toolpath menu and Compare

Checked by automated tests of the engine and a walk through the window's
controls; not looked at by eye. Recovery after a real crash, and writing in
the background while you work, have not been tried in the real window.

- [ ] CAM layout, a job with three or more toolpaths: right-click one that
      is not selected. It becomes the selected one and a menu comes up with
      **Open its settings**, **Copy**, **Leave out of the program**, **Move
      up**, **Move down** and **Delete**. Try each; Undo takes each back.
- [ ] On the first toolpath Move up is grey, on the last Move down is.
      A toolpath left out offers **Put back in the program**.
- [ ] The same menu on a lathe job's list.
- [ ] Hold the right button on a toolpath and drag: it does not move.
- [ ] Machinist layout: change a program and do not save. Wait a minute,
      then end BiCAM from the system monitor (or `kill -9` it) so that it
      cannot close as usual. Start it again: **Unsaved work recovered**
      lists the program with how long ago it was kept. **Restore** opens it
      with your change, the tab starred as unsaved. The file on disk is as
      it was before.
- [ ] The same with a CAM job made from `samples/plate.dxf` with a toolpath
      added: Restore brings back the drawing, the toolpath and the program.
- [ ] The same again, but choose **Not now**: File > Unsaved work >
      **Recovered work** brings the window back. **Discard** removes the
      entry, and it is not offered at the next start.
- [ ] Change a program, wait a minute, save it and close BiCAM as usual:
      nothing is offered at the next start.
- [ ] Two BiCAM windows open at once, each with unsaved work: starting a
      third offers nothing, since neither has crashed.
- [ ] File > Unsaved work: untick **Keep unsaved work against a crash**,
      change a program, kill BiCAM: nothing is offered. Tick it again.
- [ ] Machinist layout, two revisions of a program open in two tabs: Tools >
      **Compare with...** shows them side by side. Changed lines are amber on
      both sides, lines only on the left red, lines only on the right green,
      and the counts at the top are right.
- [ ] **Next difference** and **Previous difference** bring each run of
      differences into view, with *2 of 5* beside them.
- [ ] Click a line on the left, then one on the right: the editor shows that
      program with the cursor on that line.
- [ ] Renumber one of the two (Tools > Renumber lines): every numbered line
      shows as changed. Tick **Ignore line numbers**: only the real changes
      are left. Try **Ignore spacing** and **Ignore comments** the same way.
- [ ] Type in the editor with the window open: the comparison follows.
- [ ] Choose **A file...** in the second list and pick a program that is not
      open: it is compared without being opened in a tab. **Read it again**
      after saving the file from another program.
- [ ] A long program (20,000 lines or more) against a copy with a few lines
      changed: the window opens without a long wait and scrolls smoothly.
- [ ] In the CAM layout, Tools > Compare with... is grey.

## 0c. Fixtures from model files (CAM layout, mills)

Checked by automated tests of the engine and a walk through the window's
controls, with fixtures made up for the tests; not looked at by eye, and not
tried with a model of a real fixture or with a STEP file from a CAD program.

- [ ] Open `samples/plate.dxf` in the CAM layout, open **Holding devices**
      and its **Fixtures** tab: **Add fixture from a file...** opens a file
      dialog that offers STEP, STL and OBJ files.
- [ ] Choose a model of one of your own fixtures. It appears under the
      stock, in its true shape, in orange, with the stock sitting on it, and
      the status line gives its size and how many triangles it has. Check
      the size against the real fixture: an STL or OBJ drawn in inches comes
      in 25.4 times too small.
- [ ] The part and the stock are drawn over the fixture, not hidden by it,
      looking from above and from the front. (From underneath it is drawn
      wrongly behind them: say if that matters.)
- [ ] **X**, **Y** and **Z** move it, **Turn** turns it a quarter turn about
      its middle. With the window open, the round dot in the viewer moves
      it and the arrow raises or lowers it; there are no squares to stretch
      it by. Undo takes each change back.
- [ ] Type a **Z** that lifts it into the stock: it is let down again until
      the stock sits on it, with a line saying so.
- [ ] A fixture with a pocket, a rail or a stop standing up beside the
      stock: a Contour round the part to the full depth of the stock,
      passing between the stock and the wall, is posted. A plate fixture of
      the same outside size (**Add fixture > Plate under the stock**,
      stretched up to the same height) would have left it out.
- [ ] Make that Contour 0.5 mm deeper than the fixture's surface: its dot is
      red, its line says LEFT OUT and names the fixture, and the program has
      no Contour in it.
- [ ] Set **Tools stay away by** to more than the gap between the cutter and
      the wall: the Contour is left out and says how near it would come.
- [ ] **Collisions** says "none found" on the sound job. Give the tool a
      short stick-out and a wide holder and send it down beside a wall: the
      holder is reported against the fixture by name.
- [ ] **Keep**, then **Delete** it, then **From library > Your own**: it
      comes back in its true shape, turned as it was kept. Restart BiCAM: it
      is still in **Library...**, on the Fixtures tab, as "from a model
      file". **x** forgets it.
- [ ] Save the job, close it and open it again: the fixture is where it
      was, in its true shape.
- [ ] Choose a file that is not a model: a message says it could not be
      read and why, and nothing is added to the job.
- [ ] On a plasma or wire job the Fixtures tab has no **Add fixture from a
      file...** button.

## 0d. The zero on a fixture, and holding devices that follow the stock

Checked by automated tests of the engine and a window test that clicks a
corner and a face of a made-up fixture in the viewer; not looked at by eye.
The second half changes how the clamps and plates you already use behave.

- [ ] A job with a clamp, a vise and a plate fixture on it. In **Placement**
      change **X0 Y0 at** from one choice to another: the part moves to the
      new zero and the clamp, the vise and the plate go with it, still on
      the stock where they were. (Before, they were left behind.) Undo puts
      everything back.
- [ ] Change **Z0 at**: the same, up and down.
- [ ] Open a job saved before this change that has clamps on it: they are
      where they were saved.
- [ ] A job with two setups, each with its own clamps: switch between them
      and each has its clamps where they were put.
- [ ] Turn the part a quarter turn in Placement: the clamps move with the
      middle of the stock but are not turned. Say if you want them turned.
- [ ] With a fixture read from a file on the job: **Placement > Click a face
      or feature**, then point at the fixture in the viewer. A corner, an
      edge, the rim of a hole and a face each light up, with a label ending
      "of the fixture". Where the part or an outline of the drawing is under
      the pointer, that lights up instead.
- [ ] Click a corner of the fixture: the zero mark is on that corner, the
      status line names the fixture, and **X0 Y0 at** and **Z0 at** read "On
      the fixture".
- [ ] Click the rim of a dowel hole: the zero is at the hole's centre. Check
      the centre against the fixture's drawing.
- [ ] In **Holding devices > Fixtures** the fixture's line says the zero is
      on it and shows **Stock X** and **Stock Y**. Change Stock X by 5 mm:
      the stock and part move 5 mm on the fixture, the zero mark stays on
      the same point of the fixture, and the program's X values change by 5.
- [ ] Drag the fixture's round dot in the viewer, or press **Turn**: after
      letting go, the zero is still on the same point of the fixture.
- [ ] The posted program's SETUP remark and the **Setup sheet** both say
      the zero is on the fixture, and name it.
- [ ] **Keep** the fixture, start a new job from another drawing with the
      same size of stock, **From library > Your own**: the zero is on the
      fixture at once, and the status line says so. The part's coordinates
      match the first job's.
- [ ] Choose **Part corner** under **X0 Y0 at**: X0 Y0 leaves the fixture,
      Z0 stays on it.
- [ ] **Delete** the fixture: the zero does not jump. **X0 Y0 at** reads "A
      picked point".

## 0e. Several parts on one fixture (CAM layout, mills)

Checked by automated tests of the engine and a window test; not looked at by
eye, and no program from it has been run on a machine. Read a posted program
through before running one: the changes of station above all.

- [ ] A job with a fixture read from a file and two or three toolpaths with
      two different tools. **Holding devices > Fixtures**: the fixture's
      line has **Stations: 1** under it.
- [ ] **Add station** twice: Station 2 and Station 3 appear with X and Y.
      Type the real pitch of your fixture into them. In the viewer the stock
      and the part's outline are drawn at each station, with its number.
- [ ] **In rows**: set 3 along X and 2 along Y with your pitches, **Set
      out**: six stations in two rows. Undo brings back what was there.
- [ ] **Click on the fixture**, then click a dowel hole or a corner of the
      fixture in the viewer: one more station, with its zero there. Check its
      X and Y against the fixture's drawing.
- [ ] **A work offset each**, **Tool by tool**: the program has a remark for
      each station, each tool is called once, and each station's moves start
      with its own G54, G55, G56. The moves themselves are the same in each.
- [ ] Read the program at a change of station: the tool is at the clearance
      height before it travels, and the new offset is on the line that moves
      it there.
- [ ] **Part by part**: the whole of part 1, then the whole of part 2, with
      the tools changed again for each.
- [ ] **One work offset, coordinates moved**: no G55 anywhere, and the X and
      Y of station 2 are station 1's plus its distance. Arcs keep their I
      and J.
- [ ] The viewer shows the toolpath at every station in both ways of
      reaching them.
- [ ] With the job's work offset set to G58 and three stations: the notes
      say only two are in the program, and why.
- [ ] Put a clamp where it is in the way at station 2 only: the note names
      station 2, and the toolpath goes round it, lifts over it or is
      left out at every station.
- [ ] Type a pitch that is wrong for the fixture's nests: **Collisions**
      says the fixture stands inside the stock at that station.
- [ ] **Setup sheet**: a Stations table with each station's work offset and
      its X and Y from station 1.
- [ ] **Keep** the fixture, put it on a new job **From library**: its
      stations come with it.
- [ ] Tilt a toolpath (3+2): the notes say the program is for the first
      station only.
- [ ] At the machine, the first time: run it in the air, single block, over
      every change of station.

## 0g. Known issues put right (new 2026-12-15)

- [ ] **Machine connection stays its size:** Machinist layout, Send to Machine. The window should open about 540 wide and stay there; it used to grow across the screen by itself. Drag its edge wider: the text should grow with it and stop when you let go. Do the same with Machine > Tool library, Machine > Speeds and feeds, Help > Quick start guide, and Draw and Features in the CAM layout.
- [ ] **Type a command line:** in Machine connection, connected to the Simulator port, the line to type on and Send line should fill the row at the foot of the window, with the button at the right.
- [ ] **Lathe tools in the simulation:** open `samples/lathe.nc`, Solid on, and play it. The roughing and finishing tools should stand away from the bar, the groove tool should be a blade, the thread tool should have a pointed insert, and the 12 mm drill should be a round tool on the centre line coming in from the front.
- [ ] **Boring bars:** play a turning program of your own that bores, with the tool named in a remark (as in `(T0606 16MM BORING BAR)`). The bar should lie along the spindle inside the bore with its insert turned outwards. A tool with ID in its name (ID GROOVE, ID THREAD) should be drawn the same way with a blade or a pointed insert. Note any tool that is drawn the wrong way round or the wrong kind, with what the program calls it.
- [ ] **The bar's size:** open `samples/citizen_m32_pin.nc` in the Machinist layout with Solid on. The note over the picture should say the bar is 10 mm, and nothing about rapid moves cutting into the bar; it used to say 38 mm.

## 0h. Which way round a lathe part is modelled (new 2026-12-15)

- [ ] **A program from the sliding-headstock lathe:** open a program that runs on the Citizen, or one typed in its style (face at Z0, turning towards Z+, cut-off at the far end), in the Machinist layout with Solid on. The end of the viewer row should say "Lathe, sliding headstock (Z+ feeds the bar out)", the front face should be at Z0 with the bar running back from it, and nothing should say rapid moves cut into the bar. Note any program that is modelled the wrong way round.
- [ ] **A fixed-headstock program:** open `samples/lathe.nc`. The row should say "Lathe" only, with the chuck at the minus end as before.
- [ ] **A turned part's model along Z:** in the CAM layout, import a STEP or STL of a turned part that was drawn along Z (or Y), and switch the job to Lathe. Under Stock, Turns about should already be on that axis, and the bar should lie along the part. `samples/camshaft.stl` lies along X and should stay on X.

## 0i. A program that hands the part to the sub-spindle (new 2026-12-15)

- [ ] **No false alarms:** open `samples/citizen_m32_pin.nc` in the CAM layout. The toolbar should say "No problems" and the status bar "0 errors, 0 warnings". Before, it showed 6 errors and 2 warnings. Collisions in the tree should read "none found", and its window should list "Work on the sub-spindle, after the part is handed over" under what was not checked.
- [ ] **The solid of a part handed over** (fixed 2026-12-17): open `samples/citizen_m32_pin.nc` in the Machinist layout, turn **Solid** on and play it to the end. Nothing in red: before, it said "3 rapid moves cut into the bar". The pin is whole, with a 4 mm hole 12 mm deep in its back end only: before, the hole was drawn through to the front face. Once the back spindle has the part, the stub of bar behind it is no longer drawn.
- [ ] **One run time, and the post by name** (new 2026-12-17): with the same sample open, the time on the toolbar and the time at the right of the playback bar are the same (25.4s), where before the playback said 23.9s. Play it: the tool stands still for half a second at each of its three dwells. The status bar says "Post: Citizen Cincom M32 (type V)", not "Fanuc / Haas lathe"; in the Machinist layout it still says how the text is read.
- [ ] **The list:** 14 toolpaths, with Sub-spindle pick up before Part off, Sub-spindle take over after it, then Face and Drill, then Back to main spindle. The drill should be T32, a 4MM DRILL, 12 deep.
- [ ] **The model:** a stepped pin 80 mm long (about 6, 8 and 10 mm in diameter), not a thin 4 mm rod. Stock should read "10 mm bar, part 80.0 mm long".
- [ ] **A code changed before posting** (new 2026-12-17): with the sample just opened, before pressing Post from the job, open **Machine** and **The words of this post**. A line in amber at the head of the window says the program is still the one that was opened, and stays in view as you scroll down to the codes. Change Coolant on from `M52` to `M51`: the program keeps `M52`, and the Recreated box over the toolpaths now says "The job has been changed since..." and to press Post from the job. Change it back: that line goes. Before, nothing said why the program kept the old code.
- [ ] **Posted from the Machine window** (new 2026-12-17): change Coolant on to `M51` again and press the **Post from the job** button beside the amber line at the head of the Machine window. The amber line and its button go, the Recreated box goes, and in the Machinist layout the program has `M51` wherever it had `M52`. Change it back to `M52` and the program follows at once.
- [ ] **Posted again:** press Post from the job. The last channel (`$3`) should be the same as in the sample, but for the numbers in the TOOLPATH lines.
- [ ] **The same on `samples/swiss_two_channels.nc`**, whose sub-spindle work is in `$2`.
- [ ] **A real collision is still found:** make a copy of `swiss_two_channels.nc`, add the lines `G0 Z70.` and `G0 X6.` after the `G0 Z39.5 M8` line of its third ROUGH TURN, and open the copy in the CAM layout. One collision should show, on the third Rough turn (toolpath 7), not the first.

## 0k. Updates (new 2026-12-15)

- [ ] **The window:** Help > Check for updates. It should say which version this is, ask GitHub, and say "This is the newest version" (or name a newer one). Under it are three choices for what is done when BiCAM starts, with "Look for a newer version and install it" picked.
- [ ] **Off the internet:** pull the network cable or turn Wi-Fi off, and press Look again. It should say it could not look, and why, within about ten seconds. BiCAM itself should start as fast as ever.
- [ ] **By itself, on Linux:** when a newer release exists, start the AppImage. Within a minute the status bar should say "BiCAM x.y.z is ready: it starts next time". Close it and start it again: it should be the new version, and say "BiCAM was updated" once. Beside the AppImage there should be a file with `.previous` after its name, which is the old version.
- [ ] **By itself, on Windows:** the same with `bicam.exe` in a folder you can write in (not Program Files). This has only been tried under wine.
- [ ] **Only tell me:** pick "Look, and only tell me". With a newer release out, the status bar should say "BiCAM x.y.z is out" and nothing should be fetched until you press Install it now.
- [ ] **Do not look:** pick "Do not look" and start BiCAM again: nothing should be said of updates, and Look again should still work when pressed.
- [ ] **A copy built from source** (`cargo run`) should say a newer version is out, offer the download page, and say it cannot replace itself.

## 0l. Toolpaths that do not cut what is drawn (new 2026-12-16)

- [ ] **A contour on the wrong side:** open `samples/plate.dxf` in the CAM layout and add a Contour. With it selected, click the pocket's outline in the view. Its dot should turn amber with NOT AS DRAWN on its row, a line beginning "Drawing: Contour (1) cuts round the outside..." should show under the list, and the toolbar should count a warning. Set Side to Inside: all three go. Outside again, then Automatic under Geometry: they go too.
- [ ] **A drill of the wrong size:** add a Drill to the same job. It starts at 5 mm and the holes are drawn 6 mm, which should be said the same way. Choose a 6 mm drill: it goes.
- [ ] **The tool's name follows its size:** type 6 as the Drill's Diameter instead of choosing a tool. The tool should now be called 6 mm drill, on its row and in the program's tool list. A name of your own with no size in it should stay as it is.
- [ ] **One number, two tools:** with a Contour and a Pocket both on T1, type 8 as the Contour's Diameter. Both rows should turn amber with "T1 IS TWO TOOLS", and a line beginning "Tools: T1 is 2 different tools" should name both. Give the Contour T3: it goes.
- [ ] **The list of tools over the view is the job's:** in the CAM layout, click Tools over the view and type 8 as T1's Size. Every toolpath on T1 should become 8 mm, with the name following, and the Solid picture should agree. Undo takes it back, in the list too. Choose a Library tool there: every toolpath on that number takes it.
- [ ] **What a clamp leaves uncut:** in the same job, add a clamp under Holding devices and drag it over the edge and one of the holes. The Contour's row should say STOCK LEFT UNCUT and the Drill's 1 HOLE IS NOT DRILLED, both amber; lines beginning "Not cut:" under the list should say where the hole is; and the toolbar should count 2 warnings. Drag the clamp away: they go.
- [ ] **Saving a job:** in the CAM layout, import a drawing, change its stock and press Ctrl+S. It should ask for a .bicam file, and the tab should take its name and lose its star. Change something and press Ctrl+S again: it saves without asking. Change something more and close BiCAM: it should say the job is not saved, and offer to save it.
- [ ] **Only what is left:** import `samples/cube.step` with 2.3 mm of stock at the sides, 1 on top and 8 underneath. Add a Face 1 deep, a Contour 26.9 deep and a Surface, and tick Only what is left on the Surface. It should go over the chamfer and the rounded edge and nothing else, and Compare should show both as finished.
- [ ] **The same stock in both layouts:** open a milling job that shows no collisions, with Solid on, then switch to the Machinist layout. It should show the same block, with nothing in red over the picture.
- [ ] **No false alarms:** open some jobs of your own. Note any toolpath that is right and is still said not to be as drawn.

## 0m. The tool library as a table (new 2026-12-17)

- [ ] **The table:** Machine, Tool library. Each tool should be one row: a small picture of its type, its name,
  type, diameter, radius, flute length and stick-out. Click **Dia**: the smallest tool should come to the top, with
  a small arrow by the heading. Click it again: the largest at the top. A third time: back to the order the tools
  were added in.
- [ ] **The filter:** click the picture of the end mill in the strip above the table: the end mills should go, and
  the foot of the window should say how many of the tools are shown. **None** should empty the table; click the
  drill's picture and only drills should show; **All** should bring every type back. Set Diameter to **greater
  than** 8 mm: only bigger tools should show. Untick **No radius**: only tools with a corner or ball end should be
  left. **Reset all** should show every tool again.
- [ ] **Changing a tool:** click a row: its measurements and drawing should be on the right, as before. Change its
  diameter: the row should change with it. **Add** should put a new tool in the table and choose it, whatever the
  filter was holding back.

## 0n. Tools from a Mastercam library (new 2026-12-17)

- [ ] **A library of your own:** Machine, Tool library, **Import...**, and pick a Mastercam `.tooldb` file. The
  window should say how many tools were added, with a line for anything left out (lathe tools) or matched to the
  nearest type. The tools should be at the foot of the table, the first of them chosen.
- [ ] **Against Mastercam:** pick three or four tools you know and compare the diameter, corner radius, flute
  length and shank diameter with what Mastercam shows, in millimetres. For a drill, a chamfer mill and a taper
  mill, check the angle too: these have not been proved against a real library. Send back any that differ.
- [ ] **Twice, and out again:** import the same file again: it should add 0 tools and say they are already in the
  library. Import into a library without them, then **Take them out again**: the library should be as it was.
- [ ] **Not a library:** Import a file that is not one (pick All files, then any program): it should be refused
  with a message, and the library left alone.

## 0p. Dovetail prep (new 2026-12-18)

- [ ] **The cutter:** with no dovetail cutter of the jaws' angle in the tool library, the window offers **Add a
  cutter to the library...**. Press it: the Tool library should open on a new dovetail cutter with the right
  Taper (45 for 45 degree jaws). Put in its real diameter at the foot and its cutting height (Flute length),
  and give it a name. Back in the Dovetail prep window it should be the cutter chosen. Until its sizes are
  changed, a red cross says so and no job is made. The sizes can be put in at **Cutter's diameter, height**
  under Tools as well, without going to the library.

- [ ] **The window:** open a part's job in the CAM layout, then Machine, **Dovetail prep...**. The stock's sizes
  should be the job's, and the picture should show the stock on the jaws from the end, the part inside it.
- [ ] **Your vise:** put in the jaw's Step and Corner clearance from the vise's drawing, and the dovetail's
  Width, Depth and Angle. The orange line about starting figures should go. Tell me the real figures, so the
  starting ones can be made sensible.
- [ ] **Under the part:** set it to the dovetail's depth plus a tab. The job's stock should grow underneath by
  that much (look at Stock in the job's list).
- [ ] **The checks:** make Depth more than the jaw's Step: a red cross, "Too deep", and the picture's lines turn
  red. Make Width more than three quarters of the stock: an orange "!". Make it wider than the part: "reaches
  beyond the finished part". Do the checks agree with the guide's pictures?
- [ ] **The prep setup (changed 2026-12-18: no new tab):** with every check ticked or "!", press **Add the prep
  setup**. No tab should open. The job should gain a first setup named Dovetail prep, on its own work offset,
  with the stock turned over in a vise and two toolpaths: Rough the shoulders, Cut the dovetail. Its lines
  should lie along the stock where the dovetail goes, and should not show in the part's own setup. Play it.
  Read the program: the dovetail cutter should come in from off one end of the stock at depth and leave off
  the other, and never plunge or lift in the cut. Is the stock turned over the way you would turn it? Press
  the button again: it should be greyed, and say the job has its prep setup.
- [ ] **Its solid:** in the Dovetail prep setup press **Solid**. The stock should stand the right way up in its
  vise, the tool above it, as the Dovetail removal setup does. In the Machinist layout play it through: the
  face of the dovetail should be left whole, with no groove from the zero to where the first tool begins.
- [ ] **A piece of stock with no job:** untick **Sizes from this job** and type the stock's sizes. The button
  should read **Make the prep job**, and make a job of its own in a new tab, as before.
- [ ] **The stop pin:** if your vise has a pin between the jaws, tick **Cut a slot for it** under Jaws and give
  the slot's width, depth and place. The picture should show the slot's floor as a line across the dovetail,
  and the prep setup should have a third toolpath, Cut the pin slot, that runs across the dovetail from off one
  side of the stock to off the other. With a slot narrower than the end mill that roughs the shoulders, **Pin
  slot end mill** should name a smaller one, and the setup should have three tools. Does the slot suit your pin? Tell me the pin's size and how tall it stands.
- [ ] **Taking it off:** with the part's job in front and stock left Under the part, the
  window should show **Taking the dovetail off** under the checks: what comes off, the part's flat sides, how
  much the jaws hold, and the facing tool. Press **Add the removal setup**. The job should gain a setup named
  Dovetail removal, on the work offset chosen (the next one if none is), with the part upside down in a vise and two toolpaths: Face off
  the dovetail, and Finish the bottom face. Are the jaws below the cut, and is the Z zero (the face the part
  rests on) where you would set it? Open the window again: it should say the job has its removal setup.
- [ ] **Work offsets, in cutting order (changed 2026-12-18):** above **Add the prep setup**, **Work offset** should
  say G54, with a grey line beside it saying your part's setup moves to G55. Press the button: the job should
  read Dovetail prep on G54, your part on G55, and the removal (added after) on G56, in the list and in each
  program. Choose another offset for the prep instead and your part should stay where it is; choose one the
  job already uses and an orange line should say which setup is on it. Under **Facing tool**, **Work offset**
  starts at the one after the job's highest.
- [ ] **Prep first, then the removal, in one tab:** with stock left Under the part, press **Add the prep setup**.
  The window should stay open, still offering **Add the removal setup**. Press it: the same job, in the same
  tab, should now read Dovetail prep, your part's setup, Dovetail removal, on G54, G55 and G56. Open the
  window again with any of the three in hand: it should still be about your part, with neither left to add.
- [ ] **On the machine (when you are ready):** cut one in scrap or wax first, and try it in the vise: does it
  rest on the jaw tops and the angled faces, with a gap under it?

## 0q. Changing the model and picking outlines, put right (new 2026-12-19)

Checked by automated tests of the engine and of the window; not clicked
through by hand.

- [ ] **File units and Undo:** open `samples/cube.step` and click
      **Properties**: the line under **File units** says Drawing: 25.4 x 25.4
      mm. Set File units to **inch**: it says 645.2 x 645.2, and the model in
      the view is as big as its outline. **Undo** at the top of the Toolpaths
      panel: 25.4 x 25.4 again, the model with it. Set **inch** again: 645.2,
      and the model is still as big as its outline, not 25 times bigger.
- [ ] **A face changed on one part:** open `samples/two_offsets.nc` and click
      the G55 setup (in **Placement**, Part says **Its own, of several**).
      Turn on **Pick faces on the model** in a toolpath's Geometry tab, set
      the list beside it to **deletes it** and click the top of that part:
      its top goes, and the G54 part is as it was. **Undo model change**
      brings it back. Turn **Pick faces on the model** off again.
- [ ] **Whole model keeps the picks:** in the same job, with G55 picked,
      **Add setup** (it comes bottom up, with that part alone). Add a
      Contour and click that part's outline in the view, so the Contour is
      not Automatic. In **Placement**, click **Whole model**: the Contour is
      still on that part's outline, not on the other part's.
- [ ] **A face picked with another side up:** open `samples/cube.step`,
      **Add setup** (bottom up) and add a Contour. Turn on **Pick faces on
      the model** and click the face on top: the status line says "Picked a
      face: 1 of the outlines traced for this side", and the Contour has the
      cube's outline. Back in Setup 1, Draw lists no more outlines than
      before. In Setup 2 again, turn the view and click the sloped face: a
      note says its edge is not one of this setup's outlines, and the
      Contour keeps what it had. Turn **Pick faces on the model** off again.
- [ ] **Draw with another side up:** in that Setup 2, open **Draw**: it says
      the setup has another side of the model up, and has no tools. A click
      in the view picks an outline, as it does with Draw shut. Click Setup
      1: Draw has its tools again.
- [ ] **A setup's own lines:** open `samples/plate.dxf`. In **Dovetail prep**
      set 6 mm **Under the part**, choose a 45 degree dovetail cutter (see
      section 0p) and press **Add the prep setup**. In that setup, add a
      Contour and click one of the dovetail's lines in the view. In Draw,
      add a Rectangle: the Contour is still on the dovetail's line. Draw's
      Outlines list has the drawing's outlines only, not the dovetail's
      lines.
- [ ] **What Reload says:** copy `samples/cube.step` to another folder and
      open the copy. Open it in a text editor as well, add an empty line at
      the end and save it: within a few seconds the Toolpaths panel says the
      file has changed since it was read. Hold the pointer over **Reload** in
      that note: the tip says Undo puts back the drawing's outlines and the
      toolpaths' picks of them, but not the old model, and to read the old
      file with **Replace...** for that. The same with a copy of
      `samples/plate.dxf`: the tip says Undo puts the old drawing back.
- [ ] **Find features with another side up:** open `samples/cube.step`,
      **Templates**, **Find features...**, and leave its window open. **Add
      setup** (bottom up): **Add toolpaths** is greyed, and a line says the
      setup has another side of the model up. Click Setup 1: the button can
      be pressed again, and adds the toolpaths there.
- [ ] **File units and a picked zero:** open `samples/cube.step`. In
      **Placement** press **Click a face or feature** and click a top corner
      of the cube: the zero is on it. In **Properties** set File units to
      **inch**: the zero is still on that corner of the bigger cube.
- [ ] **Face marks:** open `samples/cube.step`, add a Contour, turn on
      **Pick faces on the model** and click the top face: its edge is
      marked. In **Properties** set File units to **inch**: the marks are
      gone, not left at the small cube's size. Pick the face again and
      click **Add setup**: gone again.
- [ ] **Rounds corner and a setup's own line:** in the `samples/plate.dxf`
      job with the Dovetail prep setup (above), open **Draw**, set Mouse to
      **Rounds corner** and click one of the dovetail's lines: Draw says the
      line is the setup's own, and no corner of the plate is rounded.
- [ ] **Mirror about the middle:** open `samples/plate.dxf`. In
      **Placement** set X0 Y0 to the part's centre and turn the part 90
      degrees. In **Draw** choose a hole in the Outlines list and press
      **Mirror left-right**: the hole stays where it is.

## 0o. Tools from Fusion 360 and from a spreadsheet (new 2026-12-17)

- [ ] **A Fusion 360 library:** in Fusion's tool library, Export a library (.json or .tools). In BiCAM: Machine,
  Tool library, **Import...**, and pick it. The window should say how many tools were added from the Fusion 360
  library, with lines for lathe tools and holders left out. Compare three or four tools with Fusion: diameter,
  corner radius, flute length, shank diameter and stick-out (Fusion's length below holder). For a drill and a
  chamfer mill check the angle too (a 90 degree chamfer mill should show 90). Send back any that differ.
- [ ] **A table:** in a spreadsheet, make a table with the headings Name, Type, Dia (in), LOC (in) and a few
  rows, save it as .csv and import it. The tools should come in, in millimetres. Try a fraction (1/4) as a
  diameter.
- [ ] **Out and back:** **Export...**, and give a name ending in .csv. Open it in a spreadsheet: one row a tool,
  in millimetres. Change a diameter, save it, and import it: the changed tool should be added as a new tool (the
  old one stays), and the others should be said to be in the library already.
- [ ] **Still its own:** Export with a name ending in .json, and import that: 0 tools added, all in the library
  already.

## 0j. The recreated job's box, made shorter (new 2026-12-15)

- [ ] **Short to begin with:** open `samples/citizen_m32_pin.nc` in the CAM layout. The green RECREATED FROM THE PROGRAM box should hold one line ("14 toolpaths and the part's profile were made from this program. The program itself is unchanged."), a **Notes (7)** button in its corner, and Post from the job and Forget this job. No list of notes.
- [ ] **Notes opens and shuts:** press Notes (7). The seven notes appear in small grey text and the button reads **Hide notes**; press it and they go.
- [ ] **It stays as you left it:** open the notes, close BiCAM and start it again on the same file. They should still be open.
- [ ] **What is yours to set stays in view:** open `samples/laser_sheet.nc`. "How thick the stock is cannot be told..." should show in amber without pressing anything, and the button should read Notes (2).

## 0f. The new look (new 2026-12-13)

The colours, the toolbar icons, the simulation bar and the status bar are in
both layouts; everything else here is the Machinist layout. Checked by window
tests and in pictures of the window; not used by hand. Open
`samples/mill.nc` in the Machinist layout.

- [ ] **Colours**: the window is dark blue-grey with a cyan accent, in both
      layouts. Switch to the light theme and back (**Theme** on the left
      strip) and note anything hard to read in either. The light theme has
      not been looked at since the change.
- [ ] **Toolbar**: New, Open, Save, **Find & Replace**, **Go to Line**,
      **Syntax Check**, Comment, Renumber, Transform, **Send to Machine** and
      Receive each have an outline icon. Narrow the window: Controller: goes
      first, then Send to Machine becomes Send, Find & Replace becomes Find,
      and last the icons stand alone, all on one row.
- [ ] **The badge beside Syntax Check** is green and says No problems. Open
      `samples/checks_example.nc`: it is red and counts the errors. Click it:
      the cursor goes to the next problem, as F8 does. Syntax Check itself
      opens the list.
- [ ] **The badge beside Controller** says OFFLINE. Connect to the Simulator
      port in the send window: it should turn green and say CONNECTED. This
      state has not been seen, even in a picture.
- [ ] **Viewer buttons**: 3D, Top, Front, Side and **Fit to View** in one
      frame; Path, Rapids, Grid, Tool and Solid in the next, then **Tools (n)**
      and, with Solid on, Stock. **More** has, with Solid on, Tool colours and
      Smooth.
- [ ] **The tool list** (changed 2026-12-15): click **Tools (n)** in the
      viewer's row with Solid off, in each layout. The list of the program's
      tools should open under the row, each with its description, size and
      type and a library tool to pick. It should stay open when Solid is
      turned on and off. In the Machinist layout the status bar says how many
      tools there are, and a click on that opens the same list.
- [ ] **View cube**: it turns as the view is turned. Click TOP, FRONT and a
      side face: the view looks straight at the part from there.
- [ ] **Legend**: the grid's spacing and the mouse hints are on a card at the
      bottom left of the view.
- [ ] **Readout**: cards for Position, Feed Rate, Spindle, Tool, Coolant,
      Elapsed and Work Offset. Tool names the next tool the program calls;
      Elapsed is the time so far out of the whole. On `samples/five_axis.nc`
      there is a Rotary card too, and the column scrolls to reach the last
      card.
- [ ] **Simulation bar**: the play button becomes pause while it plays. The
      Speed slider goes from very slow to very fast, and the number beside it
      still takes a typed value. **Follow Tool** keeps the line being run in
      view in the editor. Hover over a band of the tool strip, and click it.
- [ ] **Follow Tool in the picture** (new 2026-12-15): with the whole program
      in view, press Play: the view stays still. Zoom in with the wheel and
      press Play: the tool stays where it is on screen and the work moves
      under it. Pan and turn the view while it plays. Press Reset: the view
      is back where you had it. Take the tick off while it plays: the view
      stops where it is. Note whether zooming in while it plays, which sends
      the view to the tool, gets in your way.
- [ ] **Status bar**: a green tick and 0 errors, 0 warnings on a clean
      program; a warning sign and the counts in colour otherwise. Click the
      count: the Problems list opens, also when the left strip's panel was
      shut (fixed 2026-12-13). Hover over Run time for the program at a
      glance, and click it for Statistics.
- [ ] **CAM layout**: the same colours, icons on its toolbar, and the same
      simulation bar and status bar. Nothing else there should have moved.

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
- [ ] **Sliding-headstock codes** (under Machine): collet open and close
      `M11` / `M10`, sub-spindle collet `M111` / `M110`, spindles in step
      `G199` and apart `G198`, sub-spindle on and off `G14` / `G15`, the
      sub-spindle's moves on `B`, and `M99` to go round again. These are a
      Haas lathe's. Part out is empty, so the program stops with `M0`.
      Check every one against your machine's handbook.
- [ ] **The cut-off blade as bar stop.** Bar feed brings the blade to `X-1.`
      at rapid before the collet opens. Check that the end of the bar is
      behind the blade on the first run, and that your machine opens its
      collet with the spindle turning.
- [ ] **Re-gripping the bar** (Re-grip the bar for a long part). The block
      is: the tool clear across, `G0 Z..` to where the next cut begins,
      `M11`, `G4 P0.5`, `G0 Z..` back along the bar at rapid with the
      collet open, `M10`, `G4 P0.5`. The spindle is left turning, and only
      the guide bushing holds the bar meanwhile unless **Hold the bar** and
      **Let the bar go** are given. No `G50` and no work offset is written:
      from there on the program's Z is simply less than the length along
      the part, by what the remark says. Check all of it against your
      machine, and try it on a piece of bar before a part.
- [ ] **Two channels.** `$1` and `$2` begin the channels and `!2L1` /
      `!1L1` are the waits, as on a Mitsubishi control; another control
      wants its own (an M code that is the same in both channels, say). In
      the second channel the sub-spindle's slide is `Z`: it comes up to the
      pick up's **Grip at B** to take hold, and goes away with
      `G53 G0 Z0.`. No `G14` / `G15` is written there. Check every one, and
      that each channel has been given tools of its own.
- [ ] **The Citizen Cincom M32 (type V) post** (Machine, Post for). Its
      codes are from the lists Citizen publishes for its Cincom lathes and
      from the M32's catalogue, not from the M32's own programming manual,
      and none has been run. Check each against the manual: channels `$1`
      (gang tool post), `$2` (turret, no work) and `$3` (back spindle);
      waits `!3L1` / `!1L1`; a tool called `T0100` with its offset as `T01`
      on the first move; `M3 S1=` / `M5` and `M23 S2=` / `M25`; coolant
      `M52` / `M53`; `G4 U0.5`; main collet `M7` / `M6`; back collet `M16`
      / `M15`; spindles in step `G114.1 H1 D-2` then `M77`, apart `G113`;
      part out `M16`, `M10`, `M11`; and each channel ending `G999`, `N999`,
      `M2`, `M99`, the first after `M56`. Check also the tool numbers
      (T01 to T05, T11 to T15, T31 to T35), where the back spindle comes up
      to (Grip at B), where its tools go away to, and that Z is nought for
      the headstock where the program takes it to be: no `G50` is written.
      Then tick **Checked against the machine's manual**.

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
- [ ] Tick **Follow Tool** under the view, zoom in and press Play: the work
      moves under a still tool (new 2026-12-15; before then the box did
      nothing in the CAM layout).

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
- [ ] Add a setup (it comes bottom up) and add a Contour there. Turn
      **Pick faces on the model** off and click the cube's outline in the
      view, so the Contour has it picked and is not Automatic. Go back to
      the top setup and select the Surface, then save the job: the tab's
      name has no star. With the list on **deletes it**, turn picking faces
      on again and delete the top face: the Contour keeps its outline, and
      a star on the tab's name says the job has a change to save. Turn the
      view and delete the bottom face, then the sloped face along one top
      edge: the status line names "Contour in Setup 2", to choose its
      outline again. Press **Undo** at the top of the panel: Setup 2 comes
      back in hand, the faces stay out, its Contour is Automatic, as in the
      job, and the status line names "Contour in Setup 2" again. Press
      **Redo**, then click **Undo model change** three times: the faces
      come back and the Contour is on its outline, and **Undo** at the top
      again brings Setup 2 back with the Contour on it. (The **Undo** at
      the top of the panel does not cover the model.)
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
- [ ] Between toolpaths the tool goes clear across only (`G0 X..` with no
      Z), and each toolpath begins with `G0 Z..` on a line of its own, then
      its X.
- [ ] With Rough turn then Finish turn on a part longer than 15 mm, the
      program has them in turns: `( ROUGH TURN, 0 TO .. MM ALONG )`,
      `( FINISH TURN, 0 TO .. MM ALONG )` and so on, no stretch longer than
      15 mm, and no warning that begins Swiss.
- [ ] Untick **Rough and finish a stretch at a time**: each runs the whole
      length, and a warning says the Rough turn draws turned bar back into
      the guide bushing. Tick it again: the warning goes.
- [ ] Raise **Bar drawn back, turned** to 40: fewer, longer stretches.
- [ ] On a Finish turn set **Begins** to 20 mm: it starts with `G0 Z20.`
      and comes down on to the part at a feed. Untick Sliding headstock:
      Begins is no longer shown, and the program takes no notice of it.
- [ ] Add a Thread after the whole part has been turned: a warning says
      how much turned bar the Thread draws back.
- [ ] Add **Support > Bar feed** and drag it to the top, with a Part off in
      the list. The program calls the cut-off blade, goes to `X-1.`, opens
      the collet, moves Z to minus what is On the face, and closes the
      collet. The tool list at the top has no bar stop, and the Bar feed's
      settings say the cut-off blade is the stop.
- [ ] Tick **Run again for the next part (M99)**: the program has no `G28`
      and ends `M99`, and the last move before it is the Part off cut to
      `X-1.`. Untick the Bar feed in the list: a warning says nothing feeds
      the bar on.
- [ ] Add Sub-spindle pick up, Part off, Sub-spindle take over, a Face and
      Back to main spindle, in that order. The pick up has `G199` after the
      sub-spindle's collet opens, and no `M5`. The take over has `G198`
      then `G14`. The Face after it is drawn on the back end of the part in
      the view. Back to main spindle stops with `M0` and a remark to take
      the part out, until a code is given under Machine, **Part out**.
- [ ] Untick **Guide bushing, fitted**: the stretch remarks go and nothing
      warns of bar drawn back. Set **cut within** to 1 diameter: a warning
      says a tool cuts too far out from the collet.
- [ ] Tick **Tools sit on a gang** on a job with a Drill on T05: a warning
      says T05 is not one of the gang's positions for tools that work on
      the end of the bar. Press **Number the tools for the gang**: the
      Drill becomes T11 and the warning goes.
- [ ] Set **Headstock travel** below the part's length: a warning, which
      says to turn on Re-grip the bar.
- [ ] Tick **Re-grip the bar for a long part**: the warning goes, and the
      program has `( RE-GRIP THE BAR ...` with `M11`, a `G0 Z..` and `M10`
      under it, before the first stretch the headstock could not reach. No
      Z in the program is more than the Headstock travel. Untick **Guide
      bushing, fitted**: Re-grip is greyed out.
- [ ] With Re-grip ticked, type `M68` into **Hold the bar** and `M69` into
      **Let the bar go** (shown with the codes only while Re-grip is
      ticked): `M68` comes before `M11` and `M69` after `M10`.
- [ ] With Re-grip ticked and a Thread at the front put last in the list:
      a warning says it works nearer the front than the headstock can
      reach once the bar has been re-gripped.
- [ ] On a Rough turn, **Last pass, Along the shape of the part** is
      ticked. On a part with a shoulder inside a stretch, the roughing of
      that stretch ends with one more pass that follows the part's shape
      past the shoulder. Untick it: that pass goes. It is there on a
      fixed-headstock lathe's Rough turn too.
- [ ] With Sub-spindle pick up, Part off, Sub-spindle take over, a Face and
      Back to main spindle in the list, tick **Two channels: both spindles
      cut at once**. The program has `$1`, the main spindle's work, then
      `$2` and the sub-spindle's; `!2L1`, `!2L2`, `!2L3` in the first match
      `!1L1`, `!1L2`, `!1L3` in the second, with a fourth pair at the end
      unless Run again is ticked; and the second has no `B`.
- [ ] If the Face at the back has the same station as a tool at the front,
      a warning says the station is called at both spindles. Give it
      another: the warning goes.
- [ ] With Two channels ticked the codes show **Channel 1 begins**,
      **Channel 2 begins**, **Channel 1 waits**, **Channel 2 waits**,
      **Sub-spindle slide** and **First wait**. Set the waits to `M{n}` and
      First wait to 500: the waits become `M500`, `M501`, `M502` in both.
      Empty a wait: the program stops there with `M0`.
- [ ] Untick the Sub-spindle take over in the list with Two channels still
      ticked: a warning says nothing is handed over, and the program is
      one part again.
- [ ] A sliding-headstock job has the **Play** bar under the view, with or
      without Check the job against this lathe. The guide bushing and the
      collet are drawn on the bar and named. Play: the bushing stays
      beside the tool; the collet stays where it has hold of the bar, and
      is further back after a re-grip; neither moves while the sub-spindle
      has the part.
- [ ] Setup sheet: The machine needs begins with sliding headstock with
      its guide bushing, and says how many times the bar is re-gripped and
      that the program is in two channels when it is. With roughing and
      finishing in stretches, each toolpath's time looks right for all of
      its stretches together (Rough turn well above Face).
- [ ] Open `samples/swiss_pin.nc` in the CAM layout. It comes back with
      Sliding headstock and Run again ticked, a Bar feed first, a 10 mm
      bar, and Rough turn and Finish turn toolpaths that begin at the front
      face, 20 mm along and 40 mm along. The notes say how much turned bar
      the program draws back. Post it: no warnings.
- [ ] In Machine, set **Post for** to **Citizen Cincom M32 (type V)**.
      Sliding headstock, Run again, Two channels and Tools sit on a gang
      are ticked, Headstock travel is 320 and the Spindle limit under
      Properties is 8000. Problems has a warning that the post's codes have
      not been proved on the machine. Press **Number the tools for the
      gang**: any warnings about gang positions go.
- [ ] The program begins `$1` and `G40 G97 G99`, has `$2` with only
      `G999`, `N999`, `M2`, `M99` under it, and `$3`. Tools are called
      `T0100`, the first move after each ends `T01`, the spindle is
      `M3 S1=..`, coolant is `M52` / `M53`, and there is no `G28`, `G50`,
      `G96`, `M8`, `M9` or `M30` in it. The view still draws the part.
- [ ] Open **The words of this post** and change Coolant on to `M51`: the
      program has `M51`. Put `G96 S1={s} M3` in At surface speed and
      `G50 S{s}` in Speed limit: a toolpath set to a surface speed has
      both. Empty them again.
- [ ] Give a Rough turn station 22: a warning says T21 to T30 are on a
      tool post this post does not program.
- [ ] Tick **Checked against the machine's manual**: the warning about
      unproved codes goes. Untick it: it is back.
- [ ] Set Post for back to **Fanuc / Haas lathe**: the collet is `M11` /
      `M10` again, the second channel is `$2`, and the program has
      `G96 S.. M3` and `M8`.
- [ ] Open `samples/citizen_m32_pin.nc`. No errors or warnings; the view
      shows the pin with the facing and the 4 mm hole on its back end. In
      the CAM layout it comes back with Post for at Citizen Cincom M32
      (type V) and a note that the program is worded for that lathe.
- [ ] Open `samples/swiss_long_shaft.nc` (350 mm long on 200 mm of
      travel). In the view the whole shaft is drawn in one piece, with no
      break where the bar is re-gripped. In the CAM layout it comes back
      with Re-grip the bar ticked and a note that the program takes a new
      hold of the bar once. Post it: no warnings.
- [ ] Open `samples/swiss_two_channels.nc`. The view shows the pin, and the
      facing and the 4 mm hole on its back end, with no stray move from far
      off to the left. In the CAM layout a note says the program is in two
      channels and that handing the part over is not made again.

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
