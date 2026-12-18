# BiCAM: short checklist

20 checks for the mill and the Citizen M32, picked from the full list in
[TESTING.md](TESTING.md), which is unchanged. Everything is in the CAM layout
unless it says otherwise. The sample files are in the project's `samples`
folder.

Tick what works. Where something does not, write what happened under it.
**Nothing BiCAM posts should run on a machine until part A (Citizen) or part B
(mill) is done.** Start the first run of any program above or clear of the
part, in single block, with rapids turned down.

---

## A. Citizen M32: the codes (at the machine, or with its manual)

Use a program that already runs on this lathe, or the manual's code list. If
you have such a program, sending it to me covers most of checks 1 to 4.

Write the right code in the last column wherever BiCAM's is wrong.

- [ ] **1. Spindles, coolant and collets**

  | What | BiCAM writes | Yours, if different |
  |---|---|---|
  | Main spindle on / off | `M3 S1=` / `M5` | |
  | Back spindle on / off | `M23 S2=` / `M25` | |
  | Coolant on / off | `M52` / `M53` | |
  | Main collet open / close | `M7` / `M6` | |
  | Back collet open / close | `M16` / `M15` | |
  | Dwell of half a second | `G4 U0.5` | |
  | Parts catcher out / in | `M32` / `M33` | |

- [ ] **2. Channels, waits and the hand-over**

  | What | BiCAM writes | Yours, if different |
  |---|---|---|
  | Gang / turret / back spindle | `$1` / `$2` / `$3` | |
  | Wait for the other channel | `!3L1` in `$1`, `!1L1` in `$3` | |
  | Spindles in step | `G114.1 H1 D-2`, then `M77` | |
  | Spindles apart | `G113` | |
  | Part out | `M16`, `M10`, `G4 U0.5`, `M11` | |
  | End of each channel | `G999`, `N999`, `M2`, `M99` (`M56` before it in `$1`) | |

- [ ] **3. Tools.** Called as `T0100`, with the offset `T01` on the first
      move after it. Numbers are T01 to T05 and T11 to T15 at the main
      spindle, and T31 to T35 at the back.
      Yours, if different:

- [ ] **4. Which way Z goes.** Z+ feeds the bar out, and Z0 is the front
      face of the part. No `G50` is written. **Do this one before any other
      Swiss work: if it is wrong, every move is wrong.**
      Yours, if different:

- [ ] **5. The cut-off blade as the bar's stop.** The blade goes to `X-1.` at
      rapid, then the collet opens and Z goes back. Is the end of the bar
      behind the blade at that moment, and may the collet open with the
      spindle turning?

## B. Mill: the codes (with your handbooks)

Skip 6 if you have no probe, and 7 if you have no tool setter.

- [ ] **6. Probing.** Toolbar, **Probe > Probe the part**. Compare the
      `G65 P98..` lines in the program with your probe's handbook: the
      program number and every letter after it.
- [ ] **7. Tool setter.** **Probe > Set tools**. BiCAM starts with
      `G65 P9851 T..`, `P9852` and `P9853`. Put your own lines in under
      **Machine** in the list.
- [ ] **8. Start, tool change and end.** Post any small job for your control
      and lay it beside a program that already runs on your mill. Write down
      every line near the start, a tool change or the end that differs.

## C. Mill: in the window (about 20 minutes)

- [x] **9. Make a job.** Import `samples/plate.dxf`. Add a **Contour**, a
      **Pocket** and a **Drill**. Each opens its own window, and the numbers
      you type stay as typed. **Solid** shows the part you expect.
      *Found 2026-12-16: a Contour put on the pocket, and a 5 mm drill in 6 mm
      holes, went unsaid; BiCAM now warns of both. A drill typed
      in as 6 mm was still called 5 MM DRILL in the program; its name now
      follows its size.*
- [x] **10. Set the zero by clicking.** **Placement > Click a face or
      feature**, then click a hole. The zero mark moves to its centre.
      *Found 2026-12-16: the zero landed 0.0024 mm off the hole's centre in
      X; it is now exactly on it.*
- [x] **11. It stops a crash.** In **Holding devices**, add a clamp and drag
      it on to the contour's path. The clamp is avoided, or the toolpath is
      reported. The tool never goes through it in the program.
      *Found 2026-12-16: with "Tools stay away by" at 0, the cutter
      passes 0.05 mm from the clamp. The hole
      beside the clamp is left undrilled, which BiCAM now warns of.*
- [x] **12. The holder is watched.** Open **Machine** and tick **Check the
      job against this machine** and **Spindle head**. On the Contour set
      **Sticks out** 25, **Holder diameter** 50 and **Holder length** 65, and
      put a 35 mm high clamp close beside the path. A warning names the
      holder. Press **Play**: the head turns red there.
      *Found 2026-12-16: the one hit was counted as two errors; it is now
      one.*
- [x] **13. Your own part.** Do a real part of yours from drawing to
      **Save NC**. Read the program through. Would you run it?
      *Done 2026-12-17 with a 25.4 mm cube from a STEP file: Face, Contour
      and Surface, "I'd run it". Found on the way: Ctrl+S saved the program
      and not the job; "cuts the part free" and the Machinist layout's red
      marks were false alarms; Only what is left, on a Surface, left the
      foot of a chamfer uncut. All four are fixed.*

## D. Citizen: in the window (about 15 minutes)

- [x] **14. Open the sample.** `samples/citizen_m32_pin.nc`. The toolbar says
      **No problems**, there are 14 toolpaths, and the view shows a stepped
      pin 80 mm long.
      *Rechecked 2026-12-17: still right. Found: the status bar named how
      the text is read ("Fanuc / Haas lathe") where the job's post belongs,
      and the playback left the three dwells out of its time (23.9 s
      against 25.4 s). Both are fixed.*
- [x] **15. Post it again.** Press **Post from the job** (over the list of
      toolpaths, or at the head of the Machine window). The program still
      has `$1`, `$2` and `$3`, and the hand-over to the back spindle is still
      in it.
      *Rechecked 2026-12-17: still right. `$2` is at line 199 and `$3` at
      204, and the pick up and take over are there with their waits
      (`!3L1` to `!3L3` in `$1`, `!1L1` to `!1L3` in `$3`).*
- [x] **16. Put a code right.** After check 15 (the program only follows
      the job once **Post from the job** is pressed), under **Machine**, open
      **The words of this post** and change a code you found wrong in part A.
      The program changes to match. Leave **Checked against the machine's manual** unticked until
      all of part A is done.
      *Tried 2026-12-17 before pressing Post from the job: the program kept
      the old code and nothing said why. BiCAM now says so in the Recreated
      box and in the Machine window, which has a Post from the job button
      of its own, the other one being under that window and not found.
      Tried again with that button: the program became the job's own (260
      lines) and had `M51` wherever it had `M52`. Passed.*
- [ ] **17. A program of yours.** Open one that runs on the Citizen in the
      Machinist layout, with **Solid** on. The part looks right, the right
      way round, and any warning it gives is true. Note every false one.
      *Found 2026-12-17 on the sample, before a program of your own was
      tried: Solid said "3 rapid moves cut into the bar" and drew the 4 mm
      hole in the back through to the front. Both false, and fixed: the
      solid now cuts back-spindle work from the back of the part. Still to
      be tried on a program of your own.*

## E. Not losing work (about 10 minutes)

- [ ] **18. Save and open.** **Save job**, close BiCAM, **Open job**. The
      drawing, toolpaths, tools and clamps are all as you left them.
- [ ] **19. After a crash.** Use a copy of a program for this. Change it, do
      not save, wait a minute, then end BiCAM from the system monitor. Start
      it again: **Unsaved work recovered** offers the program, and
      **Restore** brings your change back.
- [ ] **20. Undo.** Make five changes to a job, undo all five, then redo
      them. Nothing is lost or left behind.

---

## What to send back

The number of the check, what you did and what happened. A screenshot or the
first lines of the program helps. For parts A and B, the right code from your
handbook is enough.

Left out of this list, and still untested by hand: wire EDM, plasma, laser,
waterjet, nesting, 4 and 5 axis, 3D surfacing, several parts on a fixture, and
updates. They are in [TESTING.md](TESTING.md) when you need them.
