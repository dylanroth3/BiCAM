# BiCAM testing kit

Everything needed to try BiCAM by hand: the program for Linux and Windows,
and sample programs, drawings, models and jobs sorted by what they test.
Built 2026-12-06. `CHECKLIST.md` is the full list of things to try
(a copy of `TESTING.md` from the project).

None of these samples has been run on a machine. They are for trying the
program, not for cutting metal.

## apps: the program

| File | For |
|---|---|
| `BiCAM-0.1.0-x86_64.AppImage` | Linux. Make it executable and run it. `--install` puts it in the menu with its icon. |
| `bicam-0.1.0-windows-x86_64.exe` | Windows, the program by itself. Cross-built on Linux; never run on Windows. |
| `BiCAM-0.1.0-windows-x86_64.zip` | Windows, the program with the guide and the samples. |
| `MAC.md` | Why there is no Mac `.dmg` here, and how to build one on a Mac. |

## programs: NC programs to open

Open one and it is checked, drawn and timed. In the CAM layout its toolpaths
and its model are recreated from it.

### mill
| File | Try |
|---|---|
| `mill.nc` | The plain case: an outline, a helical pocket, drilled holes. |
| `recreate_example.nc` | Recreating a job: round corners, a pocket, a window cut through (its slug should not be shown), two holes. |
| `mastercam.nc` | A program in another CAM system's style: tool list in remarks. |
| `four_axis.nc`, `five_axis.nc` | Rotary axes in the viewer. |
| `two_offsets.nc`, `offsets_mill.nc` | Work offsets: Transform > Work offset, and reading offsets back. In the CAM layout `two_offsets.nc` should come back as two setups, G54 and G55, each with its own part and toolpaths, the parts side by side. |
| `pallets.nc` | Pallet changes. In the CAM layout it should come back as two setups, Pallet 1 and Pallet 2. |
| `grbl.nc` | A small router's program: no tool changer. |
| `inch_no_units.nc` | An inch program with no G20: the checker warns that its units depend on the machine, and the picture is drawn as if it were millimetres. The status bar under the editor says **Units not stated: looks like inches**; click it, and **Write G20 at the top** says it in the program, and **Convert to millimetres** rewrites it (a 12.7 mm end mill, a 6.35 mm drill, pecks of 3.175). |

### lathe
| File | Try |
|---|---|
| `lathe.nc` | Face, rough, finish, groove, thread, drill. Drag toolpaths out of order in the tree and watch for Order warnings. |
| `lathe_wrong_order.nc` | Finishes before it roughs: an Order warning should show as soon as it is opened in the CAM layout, in the tree and in Problems. |
| `mill_turn.nc` | Driven tools on a lathe. In the CAM layout the hexagon, the four holes in the end and the two cross holes should come back as Mill flats, End drill and Cross drill toolpaths. |
| `driven_tools.nc` | More driven-tool work. In the CAM layout it should come back with Keyway, Side flats, Pocket (a Side pocket) and Face slot toolpaths after the turning, and nothing named as left out. |
| `camshaft.nc` | Free-form milling with a ball mill (5,800 lines; a few seconds to open). In the CAM layout the part should come back as a 3D model, a shaft with a cam on it, with a Free-form toolpath. |
| `two_ends.nc` | A shaft turned from both ends, on G54 and G55. In the CAM layout it should come back as two setups under Setups, each with its own bar and profile. |
| `offsets_lathe.nc` | Reading lathe tool offsets back. |
| `swiss_pin.nc` | A sliding-headstock (Swiss-type) program: Z+ feeds the bar out, the cut-off blade is the bar's stop, and it ends M99. The view should show the pin the right way round. In the CAM layout it should come back with Sliding headstock ticked, a Bar feed first, and roughing and finishing in stretches that begin part of the way along. |
| `swiss_long_shaft.nc` | A sliding-headstock shaft 350 mm long made on 200 mm of headstock travel: the bar is re-gripped once (look for `RE-GRIP THE BAR`), and after it the program's Z is less than the length along the part. The view should show the shaft whole. In the CAM layout it should come back with Re-grip the bar for a long part ticked. |
| `swiss_two_channels.nc` | A sliding-headstock program in two channels (`$1`, `$2`, waits `!2L1` and `!1L1`): the back of the pin is faced and drilled at the sub-spindle in the second. The view should show the work on both ends. In the CAM layout a note should say that handing the part over is not made again. |
| `citizen_m32_pin.nc` | A program in the words of a Citizen Cincom M32 (type V): channels `$1`, `$2` and `$3`, tools called `T0100` with `T01` on the first move, `M3 S1=`, `M23 S2=`, `M52` / `M53`. It should check with no errors or warnings, and in the CAM layout come back with Post for set to that lathe. Its codes have not been proved on a machine. |

### wire-edm, plasma-laser-waterjet
| File | Try |
|---|---|
| `wire_punch.nc` | A punch outline, three passes. Recreated as a wire job with one outline and 3 passes. |
| `laser_sheet.nc`, `plasma_sheet.nc`, `waterjet_sheet.nc` | The same sheet on each cutting head. Each should be recognised as its own machine, with its kerf, the window as an inside cut and the part as an outside cut, at their drawn sizes (100 x 60, 40 x 20). Post from the job: each cut is pierced in the scrap, a lead-in away, and begins where the original begins it (each toolpath's Start reads Where the outline begins). |

### checker
| File | Try |
|---|---|
| `checks_example.nc` | One of every H, D and illegal-character fault. Problems should list about 26 messages; Attempt to fix all should leave 3. |

### 3d-printer
| File | Try |
|---|---|
| `print.gcode` | A printer's program: small letters and tabs are allowed here. |

## models: drawings and solids to import

In the CAM layout, Import.

| File | Try |
|---|---|
| `drawings/plate.dxf` | A plate with a pocket and four holes: Face, Pocket, Contour, Drill. |
| `drawings/bracket.svg` | An SVG with curves. |
| `drawings/bush.dxf`, `drawings/shaft.dxf` | Turned parts: press Lathe after importing. |
| `solids/cube.step` | A STEP solid: setting the zero by clicking faces, edges and corners; turning the axes; vises and clamps. |
| `solids/dome.stl`, `solids/camshaft.stl` | Meshes for the 3D toolpaths: Rough, Surface, Waterline, Rotary. |

## jobs: saved CAM jobs

Open job, in the CAM layout.

| File | Try |
|---|---|
| `avoid_example.bicam` | Two strap clamps in the way: toolpaths lift over them. Collisions should say none found, 4 avoided. |
| `collision_example.bicam` | The same job with avoidance off: what would hit the clamps is reported, in the tree and in Problems. |
| `order_example.bicam` | Face runs third: an Order warning. Drag Face to the top and it should go. |
| `next_tool_example.bicam` | Three tools with Post > Next tool on: each `T.. M6` in the program is followed by the next tool's T number alone. |

## On every machine

- Click a toolpath in the tree: its window opens, with pages, pictures and a diagram. Click it again to close.
- Drag a toolpath up or down to reorder it.
- Drag a corner of any window: its contents should scale.
- Press Mill, Lathe, and the machines under More, and come back: nothing should be lost.
- Make the main window narrow: the toolbar should wrap, not cut off.
