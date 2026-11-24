# BiCAM testing kit

Everything needed to try BiCAM by hand: the program for Linux and Windows,
and sample programs, drawings, models and jobs sorted by what they test.
Built 2026-11-22. `CHECKLIST.md` is the full list of things to try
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
| `two_offsets.nc`, `offsets_mill.nc` | Work offsets: Transform > Work offset, and reading offsets back. |
| `pallets.nc` | Pallet changes. |
| `grbl.nc` | A small router's program: no tool changer. |

### lathe
| File | Try |
|---|---|
| `lathe.nc` | Face, rough, finish, groove, thread, drill. Drag toolpaths out of order in the tree and watch for Order warnings. |
| `lathe_wrong_order.nc` | Finishes before it roughs: an Order warning should show as soon as it is opened in the CAM layout, in the tree and in Problems. |
| `mill_turn.nc` | Driven tools on a lathe. |
| `offsets_lathe.nc` | Reading lathe tool offsets back. |

### wire-edm, plasma-laser-waterjet
| File | Try |
|---|---|
| `wire_punch.nc` | A punch outline, three passes. Recreated as a wire job with one outline and 3 passes. |
| `laser_sheet.nc`, `plasma_sheet.nc`, `waterjet_sheet.nc` | The same sheet on each cutting head. Each should be recognised as its own machine, with its kerf. |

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
