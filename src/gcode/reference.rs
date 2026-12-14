//! Reference database of G and M codes and address letters.

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Dialect {
    /// Accepts everything any supported controller knows.
    Generic,
    Fanuc,
    LinuxCnc,
    Grbl,
    Marlin,
    /// Fanuc-style turning centre (G-code system A): X is a diameter, U/W are
    /// incremental, G70-G76 are turning cycles.
    Lathe,
}

impl Dialect {
    pub const ALL: [Dialect; 6] = [
        Dialect::Generic,
        Dialect::Fanuc,
        Dialect::LinuxCnc,
        Dialect::Grbl,
        Dialect::Marlin,
        Dialect::Lathe,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Dialect::Generic => "Generic (RS-274)",
            Dialect::Fanuc => "Fanuc / Haas mill",
            Dialect::LinuxCnc => "LinuxCNC",
            Dialect::Grbl => "Grbl",
            Dialect::Marlin => "Marlin (3D printer)",
            Dialect::Lathe => "Fanuc / Haas lathe",
        }
    }

    fn flag(self) -> Option<char> {
        match self {
            Dialect::Generic => None,
            Dialect::Fanuc => Some('F'),
            Dialect::LinuxCnc => Some('L'),
            Dialect::Grbl => Some('G'),
            Dialect::Marlin => Some('M'),
            Dialect::Lathe => Some('T'),
        }
    }

    pub fn is_lathe(self) -> bool {
        self == Dialect::Lathe
    }

    pub fn is_printer(self) -> bool {
        self == Dialect::Marlin
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Group {
    NonModal,
    Motion,
    Plane,
    Distance,
    ArcDistance,
    FeedMode,
    Units,
    CutterComp,
    ToolLength,
    ReturnMode,
    Wcs,
    PathControl,
    Stop,
    ToolChange,
    Spindle,
    Coolant,
    Other,
}

impl Group {
    pub fn name(self) -> &'static str {
        match self {
            Group::NonModal => "non-modal",
            Group::Motion => "motion",
            Group::Plane => "plane selection",
            Group::Distance => "distance mode",
            Group::ArcDistance => "arc distance mode",
            Group::FeedMode => "feed rate mode",
            Group::Units => "units",
            Group::CutterComp => "cutter compensation",
            Group::ToolLength => "tool length offset",
            Group::ReturnMode => "canned cycle return",
            Group::Wcs => "work coordinate system",
            Group::PathControl => "path control",
            Group::Stop => "program stop",
            Group::ToolChange => "tool change",
            Group::Spindle => "spindle",
            Group::Coolant => "coolant",
            Group::Other => "miscellaneous",
        }
    }

    /// Whether two codes of this group on one line are a conflict.
    pub fn exclusive(self) -> bool {
        !matches!(self, Group::NonModal | Group::Other | Group::Coolant)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct CodeInfo {
    pub code: &'static str,
    pub name: &'static str,
    pub desc: &'static str,
    /// Typical parameter words.
    pub params: &'static str,
    pub group: Group,
    /// Controllers that support it: F=Fanuc, L=LinuxCNC, G=Grbl, M=Marlin, T=lathe.
    pub dialects: &'static str,
}

impl CodeInfo {
    pub fn supports(&self, d: Dialect) -> bool {
        match d.flag() {
            None => true,
            Some(f) => self.dialects.contains(f),
        }
    }
}

const fn c(
    code: &'static str,
    name: &'static str,
    desc: &'static str,
    params: &'static str,
    group: Group,
    dialects: &'static str,
) -> CodeInfo {
    CodeInfo { code, name, desc, params, group, dialects }
}

use Group::*;

pub static CODES: &[CodeInfo] = &[
    // ---- motion -----------------------------------------------------------
    c("G0", "Rapid move", "Move to the target at the machine's maximum traverse rate. Not for cutting.", "X Y Z [A B C]", Motion, "FLGMT"),
    c("G1", "Linear feed move", "Move in a straight line to the target at the programmed feed rate F.", "X Y Z F [E]", Motion, "FLGMT"),
    c("G2", "Clockwise arc", "Circular or helical move, clockwise in the active plane. Give the centre with I/J/K offsets or the radius with R.", "X Y Z I J K | R, F", Motion, "FLGMT"),
    c("G3", "Counter-clockwise arc", "Circular or helical move, counter-clockwise in the active plane. Give the centre with I/J/K offsets or the radius with R.", "X Y Z I J K | R, F", Motion, "FLGMT"),
    c("G4", "Dwell", "Pause motion. P is seconds on LinuxCNC/Grbl, milliseconds on Fanuc and Marlin (Marlin also takes S seconds).", "P | S | X", NonModal, "FLGMT"),
    c("G5", "Cubic spline", "Cubic B-spline move (LinuxCNC, Marlin). On Fanuc G5 controls high-speed look-ahead.", "X Y I J P Q", Motion, "LM"),
    c("G5.1", "Quadratic spline", "Quadratic B-spline move.", "X Y I J", Motion, "L"),
    c("G7", "Lathe diameter mode", "X words are diameters.", "", Other, "L"),
    c("G8", "Lathe radius mode", "X words are radii.", "", Other, "L"),
    c("G9", "Exact stop (one shot)", "Decelerate to a full stop at the end of this block.", "", NonModal, "FT"),
    c("G10", "Set offsets / data", "Programmable data input. L2 sets work offsets (P1 = G54 ...), L20 sets them so the current position becomes the given value, L1/L10/L11 set tool table entries.", "L P X Y Z R", NonModal, "FLGT"),
    c("G10", "Firmware retract", "Retract filament using the firmware retraction settings.", "[S]", NonModal, "M"),
    c("G11", "Firmware recover", "Recover (un-retract) filament after a G10.", "", NonModal, "M"),
    c("G12", "Circular pocket CW", "Mill a circular pocket clockwise (Haas). On Marlin G12 cleans the nozzle.", "I K Q D F", NonModal, "FM"),
    c("G13", "Circular pocket CCW", "Mill a circular pocket counter-clockwise (Haas).", "I K Q D F", NonModal, "F"),
    c("G17", "XY plane", "Arcs and canned cycles work in the XY plane (tool along Z).", "", Plane, "FLGMT"),
    c("G18", "ZX plane", "Arcs and canned cycles work in the ZX plane (tool along Y).", "", Plane, "FLGMT"),
    c("G19", "YZ plane", "Arcs and canned cycles work in the YZ plane (tool along X).", "", Plane, "FLGMT"),
    c("G20", "Inch units", "Lengths are in inches, feed in inches per minute.", "", Units, "FLGMT"),
    c("G21", "Millimetre units", "Lengths are in millimetres, feed in millimetres per minute.", "", Units, "FLGMT"),
    c("G27", "Reference return check", "Check that the given position is the reference position. On Marlin G27 parks the head.", "X Y Z", NonModal, "FM"),
    c("G28", "Return to home", "Rapid through the optional intermediate point, then to the stored home position.", "[X Y Z]", NonModal, "FLGT"),
    c("G28", "Auto home", "Home the listed axes against their endstops (all axes if none listed).", "[X] [Y] [Z]", NonModal, "M"),
    c("G28.1", "Store home position", "Store the current machine position as the G28 position.", "", NonModal, "LG"),
    c("G29", "Bed levelling", "Probe the bed and build a levelling mesh.", "", NonModal, "M"),
    c("G30", "Return to secondary home", "Rapid through the optional intermediate point, then to the stored G30 position.", "[X Y Z]", NonModal, "FLGT"),
    c("G30", "Single Z probe", "Probe the bed at the current XY position.", "[X Y]", NonModal, "M"),
    c("G30.1", "Store secondary home", "Store the current machine position as the G30 position.", "", NonModal, "LG"),
    c("G31", "Skip / probe move", "Feed towards the target and stop when the skip signal trips.", "X Y Z F", NonModal, "F"),
    c("G33", "Spindle-synchronised move", "Feed synchronised to spindle rotation, used for threading.", "X Y Z K", Motion, "L"),
    c("G33.1", "Rigid tapping", "Synchronised move in and back out for rigid tapping.", "X Y Z K", Motion, "L"),
    c("G38.2", "Probe toward, error on miss", "Probe toward the workpiece and stop on contact; error if no contact.", "X Y Z F", Motion, "LGM"),
    c("G38.3", "Probe toward", "Probe toward the workpiece and stop on contact.", "X Y Z F", Motion, "LGM"),
    c("G38.4", "Probe away, error on miss", "Probe away from the workpiece and stop on loss of contact; error on failure.", "X Y Z F", Motion, "LGM"),
    c("G38.5", "Probe away", "Probe away from the workpiece and stop on loss of contact.", "X Y Z F", Motion, "LGM"),
    c("G40", "Cutter compensation off", "Cancel cutter radius compensation.", "", CutterComp, "FLGT"),
    c("G41", "Cutter compensation left", "Offset the tool to the left of the programmed path by the tool radius.", "D", CutterComp, "FLT"),
    c("G42", "Cutter compensation right", "Offset the tool to the right of the programmed path by the tool radius.", "D", CutterComp, "FLT"),
    c("G43", "Tool length offset +", "Apply the tool length offset from table entry H.", "H [Z]", ToolLength, "FL"),
    c("G43.1", "Dynamic tool length offset", "Apply a tool length offset given directly in the block.", "Z", ToolLength, "LG"),
    c("G43.4", "Tool centre point control", "5-axis TCP: X/Y/Z are the tool tip in part coordinates and the control moves the linear axes to keep it there as the rotary axes turn.", "H", ToolLength, "FL"),
    c("G43.5", "Tool centre point, vector", "5-axis TCP with the tool direction given as a vector (I J K) instead of rotary angles.", "H I J K", ToolLength, "F"),
    c("G234", "Tool centre point control (Haas)", "5-axis TCPC: X/Y/Z are the tool tip in part coordinates.", "H", ToolLength, "F"),
    c("G44", "Tool length offset -", "Apply the tool length offset in the negative direction.", "H", ToolLength, "F"),
    c("G49", "Cancel tool length offset", "Cancel tool length compensation.", "", ToolLength, "FLG"),
    c("G50", "Scaling off", "Cancel scaling. On Fanuc lathes G50 sets the coordinate system / spindle speed clamp.", "", Other, "F"),
    c("G51", "Scaling on", "Scale programmed coordinates about a centre point.", "X Y Z P", Other, "F"),
    c("G52", "Local coordinate shift", "Shift the origin of all work coordinate systems by the given amount.", "X Y Z", NonModal, "FL"),
    c("G53", "Machine coordinates", "The move on this line is in absolute machine coordinates, ignoring work offsets.", "X Y Z", NonModal, "FLGMT"),
    c("G54", "Work offset 1", "Select work coordinate system 1.", "", Wcs, "FLGMT"),
    c("G54.1", "Extended work offset", "Select one of the additional work coordinate systems, P1 to P48 (P99 on some controls).", "P", Wcs, "FT"),
    c("G154", "Extended work offset (Haas)", "Select one of the additional work coordinate systems, P1 to P99.", "P", Wcs, "FT"),
    c("G55", "Work offset 2", "Select work coordinate system 2.", "", Wcs, "FLGMT"),
    c("G56", "Work offset 3", "Select work coordinate system 3.", "", Wcs, "FLGMT"),
    c("G57", "Work offset 4", "Select work coordinate system 4.", "", Wcs, "FLGMT"),
    c("G58", "Work offset 5", "Select work coordinate system 5.", "", Wcs, "FLGMT"),
    c("G59", "Work offset 6", "Select work coordinate system 6.", "", Wcs, "FLGMT"),
    c("G59.1", "Work offset 7", "Select work coordinate system 7.", "", Wcs, "LM"),
    c("G59.2", "Work offset 8", "Select work coordinate system 8.", "", Wcs, "LM"),
    c("G59.3", "Work offset 9", "Select work coordinate system 9.", "", Wcs, "LM"),
    c("G60", "Unidirectional positioning", "Approach the target from one direction to remove backlash. On Marlin G60 saves the position.", "X Y Z", NonModal, "FM"),
    c("G61", "Exact path mode", "Follow the programmed path exactly, slowing at corners as needed.", "", PathControl, "FLG"),
    c("G61.1", "Exact stop mode", "Come to a full stop at the end of every move.", "", PathControl, "L"),
    c("G64", "Path blending", "Blend corners for constant velocity, optionally within tolerance P.", "[P Q]", PathControl, "FL"),
    c("G65", "Macro call", "Call a custom macro program with arguments.", "P [L] args", NonModal, "FT"),
    c("G68", "Coordinate rotation", "Rotate the coordinate system about a centre by angle R.", "X Y R", Other, "F"),
    c("G69", "Cancel rotation", "Cancel coordinate rotation.", "", Other, "F"),
    c("G73", "High-speed peck drill", "Peck drilling with a short chip-breaking retract between pecks.", "X Y Z R Q F", Motion, "FL"),
    c("G74", "Left-hand tapping", "Tapping cycle with reverse spindle rotation.", "X Y Z R F", Motion, "FL"),
    c("G76", "Fine boring / threading", "Fine boring cycle on mills (Fanuc); multi-pass threading on LinuxCNC lathes.", "X Y Z R Q P F", Motion, "FL"),
    c("G80", "Cancel canned cycle", "Cancel the active canned cycle / motion mode.", "", Motion, "FLGT"),
    c("G81", "Drill cycle", "Rapid to R, feed to Z, rapid out.", "X Y Z R F [L]", Motion, "FLT"),
    c("G82", "Drill with dwell", "Drill cycle with a dwell of P at the bottom, for spot facing and counterboring.", "X Y Z R P F", Motion, "FLT"),
    c("G83", "Peck drill cycle", "Deep-hole drilling with full retract to R after each peck of depth Q.", "X Y Z R Q F", Motion, "FLT"),
    c("G84", "Tapping cycle", "Right-hand tapping: feed in, reverse spindle, feed out.", "X Y Z R F", Motion, "FLT"),
    c("G85", "Boring cycle", "Feed in, feed out. For reaming and boring.", "X Y Z R F", Motion, "FLT"),
    c("G86", "Boring, spindle stop", "Feed in, stop spindle, rapid out.", "X Y Z R F", Motion, "FL"),
    c("G87", "Back boring", "Back boring cycle.", "X Y Z R I J F", Motion, "FT"),
    c("G88", "Boring, manual out", "Feed in, dwell, stop for manual retract.", "X Y Z R P F", Motion, "FT"),
    c("G89", "Boring with dwell", "Feed in, dwell P, feed out.", "X Y Z R P F", Motion, "FLT"),
    c("G90", "Absolute distance mode", "Coordinates are positions measured from the work origin.", "", Distance, "FLGM"),
    c("G90.1", "Absolute arc centres", "I/J/K are absolute centre coordinates.", "", ArcDistance, "L"),
    c("G91", "Incremental distance mode", "Coordinates are distances from the current position.", "", Distance, "FLGM"),
    c("G91.1", "Incremental arc centres", "I/J/K are offsets from the arc start point (the default).", "", ArcDistance, "LG"),
    c("G92", "Set position", "Declare the current position to have the given coordinates, without moving.", "X Y Z [E]", NonModal, "FLGM"),
    c("G92.1", "Clear G92 offsets", "Cancel G92 offsets and zero the stored values.", "", NonModal, "LGM"),
    c("G92.2", "Suspend G92 offsets", "Cancel G92 offsets but keep the stored values.", "", NonModal, "L"),
    c("G92.3", "Restore G92 offsets", "Re-apply the stored G92 offsets.", "", NonModal, "L"),
    c("G93", "Inverse time feed", "F is 1 / (minutes for the move). Each feed block needs its own F.", "", FeedMode, "FLG"),
    c("G94", "Feed per minute", "F is units per minute (the default).", "", FeedMode, "FLG"),
    c("G95", "Feed per revolution", "F is units per spindle revolution.", "", FeedMode, "FL"),
    c("G96", "Constant surface speed", "Hold constant surface speed S, limited to D rpm.", "S [D]", Other, "FLT"),
    c("G97", "RPM mode", "S is spindle speed in rpm.", "S", Other, "FLT"),
    c("G98", "Return to initial Z", "After a canned cycle retract to the Z the cycle started at.", "", ReturnMode, "FL"),
    c("G99", "Return to R plane", "After a canned cycle retract only to the R plane.", "", ReturnMode, "FL"),
    // ---- lathe (Fanuc G-code system A) -------------------------------------
    c("G32", "Thread cutting", "Single threading pass, feed synchronised to the spindle. F is the thread lead.", "X Z F", Motion, "T"),
    c("G50", "Spindle speed clamp / set position", "With S: the highest spindle speed allowed in constant surface speed mode. With X/Z: sets the work coordinate system.", "S | X Z", NonModal, "T"),
    c("G70", "Finishing cycle", "Follow the profile between blocks P and Q once, removing the allowance left by roughing.", "P Q", NonModal, "T"),
    c("G71", "Roughing cycle, turning", "Rough along Z in passes of depth U, down to the profile between blocks P and Q, leaving allowances U (on diameter) and W.", "U R / P Q U W F", NonModal, "T"),
    c("G72", "Roughing cycle, facing", "Rough along X in passes of depth W, down to the profile between blocks P and Q.", "W R / P Q U W F", NonModal, "T"),
    c("G73", "Pattern repeat cycle", "Repeat the profile between blocks P and Q, stepping in each time. For castings and forgings.", "U W R / P Q U W F", NonModal, "T"),
    c("G74", "Face peck / drilling cycle", "Peck along Z, for deep drilling or face grooving.", "R / Z Q F", NonModal, "T"),
    c("G75", "Peck grooving cycle", "Peck along X, for grooving and parting.", "R / X Z P Q F", NonModal, "T"),
    c("G76", "Threading cycle", "Cut a thread in several passes of decreasing depth. P is the thread height and Q the first depth of cut, both without a decimal point.", "P Q R / X Z R P Q F", NonModal, "T"),
    c("G90", "Turning cycle", "One pass: rapid in to X, feed along Z, feed out, rapid back. Repeats for each new X.", "X Z [R] F", Motion, "T"),
    c("G92", "Thread cycle", "One threading pass: rapid in to X, thread along Z, rapid out and back. Repeats for each new X.", "X Z [R] F", Motion, "T"),
    c("G94", "Facing cycle", "One pass: rapid to Z, feed in to X, feed back along Z, rapid out. Repeats for each new Z.", "X Z [R] F", Motion, "T"),
    c("G112", "Polar interpolation on (Haas)", "Program X and Y as plain coordinates across the face of the part; the control turns them into X and C moves.", "", Other, "T"),
    c("G113", "Polar interpolation off (Haas)", "Cancel G112.", "", Other, "T"),
    c("G14", "Sub-spindle on (Haas)", "The program carries on at the sub-spindle: spindle codes drive it and Z is mirrored, so toolpaths written for the main spindle cut the part held there.", "", Other, "T"),
    c("G15", "Sub-spindle off (Haas)", "Cancel G14: back to the main spindle.", "", Other, "T"),
    c("G199", "Spindles in step (Haas)", "The sub-spindle turns in step with the main spindle, so that it can take hold of a part that is still turning, and hold it while it is parted off.", "[R]", Other, "T"),
    c("G198", "Spindles in step off (Haas)", "Cancel G199: each spindle turns on its own again.", "", Other, "T"),
    c("G12.1", "Polar interpolation on", "Program X (diameter) and C (as a straight axis, in length units) across the face of the part; the control turns them into X and C moves.", "", Other, "T"),
    c("G13.1", "Polar interpolation off", "Cancel G12.1.", "", Other, "T"),
    c("G107", "Cylindrical interpolation", "Program the C axis as a length around a cylinder of the given radius.", "C", Other, "T"),
    c("G7.1", "Cylindrical interpolation", "Program the C axis as a length around a cylinder of the given radius.", "C", Other, "T"),
    c("G98", "Feed per minute", "F is units per minute.", "", FeedMode, "T"),
    c("G99", "Feed per revolution", "F is units per spindle revolution (the usual mode for turning).", "", FeedMode, "T"),
    // ---- M codes: CNC -----------------------------------------------------
    c("M0", "Program stop", "Pause the program until cycle start is pressed.", "", Stop, "FLGMT"),
    c("M1", "Optional stop", "Pause only if the optional-stop switch is on.", "", Stop, "FLGMT"),
    c("M2", "Program end", "End the program. Spindle and coolant stop.", "", Stop, "FLGT"),
    c("M3", "Spindle on clockwise", "Start the spindle clockwise at speed S. On lasers: constant power mode.", "[S]", Spindle, "FLGMT"),
    c("M4", "Spindle on counter-clockwise", "Start the spindle counter-clockwise at speed S. On Grbl lasers: dynamic power mode.", "[S]", Spindle, "FLGMT"),
    c("M5", "Spindle stop", "Stop the spindle (or turn the laser off).", "", Spindle, "FLGMT"),
    c("M6", "Tool change", "Change to the tool selected by T.", "[T]", ToolChange, "FL"),
    c("M7", "Mist coolant on", "Turn mist coolant on.", "", Coolant, "FLGM"),
    c("M8", "Flood coolant on", "Turn flood coolant on.", "", Coolant, "FLGMT"),
    c("M9", "Coolant off", "Turn all coolant off.", "", Coolant, "FLGMT"),
    c("M19", "Orient spindle", "Stop the spindle at a defined angle.", "[R]", Spindle, "FLT"),
    c("M29", "Rigid tapping mode", "Enable rigid tapping for the following tapping cycle.", "S", Other, "F"),
    c("M30", "Program end and rewind", "End the program and rewind to the start.", "", Stop, "FLGT"),
    c("M48", "Enable overrides", "Allow feed and speed override controls.", "", Other, "FL"),
    c("M49", "Disable overrides", "Lock out feed and speed override controls.", "", Other, "FL"),
    c("M60", "Pallet change", "Exchange the pallets: the one in the machine goes out and the other comes in.", "", Stop, "FL"),
    c("M71", "Pallet 1 in", "Bring pallet 1 into the machine.", "", Other, "FL"),
    c("M72", "Pallet 2 in", "Bring pallet 2 into the machine.", "", Other, "FL"),
    c("M50", "Pallet change (Haas)", "Run the pallet change sequence. P names the pallet to bring in; without it the pallets swap.", "[P]", Other, "F"),
    c("M97", "Local subprogram call", "Call a subprogram at line P in the same program (Haas).", "P [L]", Other, "F"),
    c("M98", "Subprogram call", "Call subprogram P, optionally repeated L times.", "P [L]", Other, "FT"),
    c("M99", "Subprogram return", "Return from a subprogram, or loop the main program.", "", Other, "FT"),
    c("M133", "Live tool forward", "Start the driven tool turning forward at speed P.", "P", Other, "T"),
    c("M134", "Live tool reverse", "Start the driven tool turning in reverse at speed P.", "P", Other, "T"),
    c("M135", "Live tool stop", "Stop the driven tool.", "", Other, "T"),
    c("M21", "Tailstock forward", "Bring the tailstock up to support the end of the part.", "", Other, "T"),
    c("M22", "Tailstock back", "Draw the tailstock back from the part.", "", Other, "T"),
    c("M10", "Chuck clamp", "Close the main spindle's chuck on the bar.", "", Other, "T"),
    c("M11", "Chuck unclamp", "Open the main spindle's chuck, to let the bar be fed or pulled through.", "", Other, "T"),
    c("M36", "Parts catcher out", "Swing the parts catcher under the part, ready for it to be parted off.", "", Other, "T"),
    c("M37", "Parts catcher in", "Take the parts catcher back.", "", Other, "T"),
    c("M110", "Sub-spindle chuck clamp", "Close the sub-spindle's chuck on the part.", "", Other, "T"),
    c("M111", "Sub-spindle chuck unclamp", "Open the sub-spindle's chuck.", "", Other, "T"),
    c("M154", "C axis engage", "Hold the spindle as a positioning C axis.", "", Other, "T"),
    c("M155", "C axis disengage", "Release the spindle from C-axis control.", "", Other, "T"),
    // ---- M codes: Marlin --------------------------------------------------
    c("M17", "Enable steppers", "Energise the stepper motors.", "[X Y Z E]", Other, "M"),
    c("M18", "Disable steppers", "Release the stepper motors.", "[X Y Z E]", Other, "M"),
    c("M20", "List SD card", "List the files on the SD card.", "", Other, "M"),
    c("M23", "Select SD file", "Select a file on the SD card for printing.", "filename", Other, "M"),
    c("M24", "Start / resume SD print", "Start or resume the selected SD print.", "", Other, "M"),
    c("M25", "Pause SD print", "Pause the SD print.", "", Other, "M"),
    c("M73", "Set print progress", "Report print progress to the display.", "P [R]", Other, "M"),
    c("M75", "Start print timer", "Start the print job timer.", "", Other, "M"),
    c("M77", "Stop print timer", "Stop the print job timer.", "", Other, "M"),
    c("M82", "Absolute extruder", "E values are absolute positions.", "", Other, "M"),
    c("M83", "Relative extruder", "E values are relative amounts.", "", Other, "M"),
    c("M84", "Disable steppers", "Release the stepper motors, optionally after S seconds idle.", "[S] [X Y Z E]", Other, "M"),
    c("M92", "Set steps per unit", "Set axis steps per millimetre.", "X Y Z E", Other, "M"),
    c("M104", "Set hotend temperature", "Set the hotend target temperature and continue immediately.", "S [T]", Other, "M"),
    c("M105", "Report temperatures", "Request a temperature report.", "", Other, "M"),
    c("M106", "Fan on", "Set the part-cooling fan speed, S0-255.", "[S] [P]", Other, "M"),
    c("M107", "Fan off", "Turn the part-cooling fan off.", "[P]", Other, "M"),
    c("M108", "Break out of wait", "Cancel a heating wait.", "", Other, "M"),
    c("M109", "Wait for hotend", "Set the hotend temperature and wait until it is reached.", "S | R [T]", Other, "M"),
    c("M110", "Set line number", "Set the current line number for checksummed streaming.", "N", Other, "M"),
    c("M112", "Emergency stop", "Shut everything down immediately.", "", Other, "M"),
    c("M114", "Report position", "Report the current position.", "", Other, "M"),
    c("M115", "Firmware info", "Report firmware version and capabilities.", "", Other, "M"),
    c("M117", "LCD message", "Show the rest of the line on the display.", "text", Other, "M"),
    c("M118", "Serial message", "Echo the rest of the line to the host.", "text", Other, "M"),
    c("M119", "Endstop states", "Report endstop states.", "", Other, "M"),
    c("M140", "Set bed temperature", "Set the bed target temperature and continue immediately.", "S", Other, "M"),
    c("M141", "Set chamber temperature", "Set the chamber target temperature.", "S", Other, "M"),
    c("M190", "Wait for bed", "Set the bed temperature and wait until it is reached.", "S | R", Other, "M"),
    c("M200", "Filament diameter", "Set filament diameter for volumetric extrusion.", "D [T]", Other, "M"),
    c("M201", "Max acceleration", "Set maximum axis accelerations.", "X Y Z E", Other, "M"),
    c("M203", "Max feed rate", "Set maximum axis feed rates.", "X Y Z E", Other, "M"),
    c("M204", "Acceleration", "Set print (P), retract (R) and travel (T) acceleration.", "P R T", Other, "M"),
    c("M205", "Advanced settings", "Set jerk / junction deviation and minimum speeds.", "X Y Z E J", Other, "M"),
    c("M206", "Home offsets", "Set home offsets.", "X Y Z", Other, "M"),
    c("M207", "Retract settings", "Set firmware retraction length, feed rate and Z hop.", "S F Z", Other, "M"),
    c("M209", "Auto retract", "Enable or disable automatic firmware retraction.", "S", Other, "M"),
    c("M211", "Software endstops", "Enable or disable software endstops.", "S", Other, "M"),
    c("M218", "Hotend offset", "Set the offset of a secondary hotend.", "T X Y Z", Other, "M"),
    c("M220", "Feed rate percentage", "Set the global feed rate override, S percent.", "S", Other, "M"),
    c("M221", "Flow percentage", "Set the extrusion flow override, S percent.", "S [T]", Other, "M"),
    c("M280", "Servo position", "Move servo P to angle S.", "P S", Other, "M"),
    c("M300", "Play tone", "Beep at S hertz for P milliseconds.", "S P", Other, "M"),
    c("M301", "Hotend PID", "Set hotend PID constants.", "P I D", Other, "M"),
    c("M303", "PID autotune", "Run PID autotuning.", "E S C", Other, "M"),
    c("M304", "Bed PID", "Set bed PID constants.", "P I D", Other, "M"),
    c("M400", "Finish moves", "Wait for all queued moves to finish.", "", Other, "M"),
    c("M420", "Bed levelling state", "Enable or disable bed levelling, or load a mesh.", "S [L] [Z]", Other, "M"),
    c("M500", "Save settings", "Save settings to EEPROM.", "", Other, "M"),
    c("M501", "Load settings", "Load settings from EEPROM.", "", Other, "M"),
    c("M502", "Factory reset", "Reset settings to firmware defaults.", "", Other, "M"),
    c("M503", "Report settings", "Print the current settings.", "", Other, "M"),
    c("M600", "Filament change", "Pause and run the filament change procedure.", "[X Y Z E L]", Other, "M"),
    c("M851", "Probe offset", "Set the Z probe offset from the nozzle.", "X Y Z", Other, "M"),
    c("M900", "Linear advance", "Set the linear advance K factor.", "K", Other, "M"),
    c("M906", "Stepper current", "Set stepper driver current in milliamps.", "X Y Z E", Other, "M"),
];

/// Find a code for a dialect. `key` is canonical, e.g. `G1` or `G38.2`.
pub fn lookup(key: &str, dialect: Dialect) -> Option<&'static CodeInfo> {
    // the user's own definition of a code comes before the built-in one
    custom_lookup(key).or_else(|| CODES.iter().find(|c| c.code == key && c.supports(dialect)))
}

/// Find a code on any controller (used to say "exists, but not on this machine").
pub fn lookup_any(key: &str) -> Option<&'static CodeInfo> {
    custom_lookup(key).or_else(|| CODES.iter().find(|c| c.code == key))
}

// ---- codes the user has added ------------------------------------------------

/// A code the user has described themselves: a machine builder's own M code,
/// a macro call, an option the built-in list does not know.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct CustomCode {
    /// As typed: `M88`, `g101`, `M08`.
    pub code: String,
    pub name: String,
    pub desc: String,
    /// The words it takes, e.g. `P Q`.
    pub params: String,
}

impl CustomCode {
    /// The code in its canonical spelling (`M08` and `m8` are both `M8`), or
    /// `None` if it is not a G or M code.
    pub fn key(&self) -> Option<String> {
        let t = self.code.trim();
        let letter = t.chars().next()?.to_ascii_uppercase();
        if !matches!(letter, 'G' | 'M') {
            return None;
        }
        let value: f64 = t[1..].trim().parse().ok()?;
        (value >= 0.0 && value < 100_000.0).then(|| super::parse::code_key(letter, value))
    }
}

static CUSTOM: std::sync::RwLock<Vec<&'static CodeInfo>> = std::sync::RwLock::new(Vec::new());
static CUSTOM_REV: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Replace the user's codes. Entries that are not a G or M code, or that
/// repeat an earlier one, are left out. Everything derived from the reference
/// (checking, hover help, predictive text) sees the change at once.
pub fn set_custom(codes: &[CustomCode]) {
    // CodeInfo holds static strings, so the texts are kept for the life of the program
    let keep = |s: &str| -> &'static str { Box::leak(s.trim().to_string().into_boxed_str()) };
    let mut list: Vec<&'static CodeInfo> = Vec::new();
    for c in codes {
        let Some(key) = c.key() else { continue };
        if list.iter().any(|x| x.code == key) {
            continue;
        }
        let name = if c.name.trim().is_empty() { "Custom code" } else { c.name.trim() };
        list.push(Box::leak(Box::new(CodeInfo {
            code: keep(&key),
            name: keep(name),
            desc: keep(&c.desc),
            params: keep(&c.params),
            group: Group::Other,
            dialects: "FLGMT",
        })));
    }
    *CUSTOM.write().unwrap() = list;
    CUSTOM_REV.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
}

/// Changes every time the user's codes do, so cached results can be refreshed.
pub fn custom_rev() -> u64 {
    CUSTOM_REV.load(std::sync::atomic::Ordering::Relaxed)
}

fn custom_lookup(key: &str) -> Option<&'static CodeInfo> {
    CUSTOM.read().unwrap().iter().copied().find(|c| c.code == key)
}

/// Is this one of the user's own codes?
pub fn is_custom(info: &CodeInfo) -> bool {
    CUSTOM.read().unwrap().iter().any(|c| std::ptr::eq(*c, info))
}

/// Every code: the user's first, then the built-in ones they have not redefined.
pub fn all_codes() -> Vec<&'static CodeInfo> {
    let mine: Vec<&'static CodeInfo> = CUSTOM.read().unwrap().clone();
    let mut all = mine.clone();
    all.extend(CODES.iter().filter(|c| !mine.iter().any(|u| u.code == c.code)));
    all
}

/// Description of a parameter / address letter.
pub fn letter_info(letter: char, dialect: Dialect) -> Option<&'static str> {
    Some(match letter {
        'A' => "Rotary axis about X",
        'B' => "Rotary axis about Y",
        'C' if dialect.is_lathe() => "Spindle angle (C axis), degrees",
        'C' => "Rotary axis about Z",
        'D' => "Cutter compensation offset number",
        'E' if dialect.is_printer() => "Extruder position / amount",
        'E' => "Precision feed for threading, or extruder position on printers",
        'F' => "Feed rate",
        'G' => "Preparatory code",
        'H' if dialect.is_lathe() => "Incremental move of the C axis, degrees",
        'H' => "Tool length offset number",
        'I' => "Arc centre offset in X",
        'J' => "Arc centre offset in Y",
        'K' => "Arc centre offset in Z",
        'L' => "Repeat count, or G10 mode",
        'M' => "Miscellaneous code",
        'N' => "Line (block) number",
        'O' => "Program or subprogram number",
        'P' => "Parameter: dwell time, offset number, subprogram number",
        'Q' => "Peck depth in canned cycles",
        'R' => "Arc radius, or retract plane in canned cycles",
        'S' if dialect.is_printer() => "Parameter: temperature, fan speed, power or seconds",
        'S' => "Spindle speed",
        'T' if dialect.is_lathe() => "Tool and offset: T0101 is tool 1 with offset 1",
        'T' => "Tool number",
        'X' if dialect.is_lathe() => "X axis position, as a diameter",
        'Y' if dialect.is_lathe() => "Y axis position (driven tools, off centre)",
        'V' if dialect.is_lathe() => "Incremental move in Y",
        'U' if dialect.is_lathe() => "Incremental move in X, on diameter",
        'W' if dialect.is_lathe() => "Incremental move in Z",
        'U' => "Auxiliary axis parallel to X (incremental X on lathes)",
        'V' => "Auxiliary axis parallel to Y",
        'W' => "Auxiliary axis parallel to Z (incremental Z on lathes)",
        'X' => "X axis position",
        'Y' => "Y axis position",
        'Z' => "Z axis position",
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lathe_codes() {
        // on a lathe G90 is a turning cycle, and the shared basics are known
        assert_eq!(lookup("G90", Dialect::Lathe).unwrap().name, "Turning cycle");
        assert_eq!(lookup("G90", Dialect::Fanuc).unwrap().name, "Absolute distance mode");
        for code in ["G0", "G1", "G2", "G3", "G18", "G28", "G71", "G76", "G96", "G99", "M3", "M30"] {
            assert!(lookup(code, Dialect::Lathe).is_some(), "{code}");
        }
        // driven-tool drilling cycles exist on lathes; printer codes do not
        assert!(lookup("G83", Dialect::Lathe).is_some());
        assert!(lookup("M104", Dialect::Lathe).is_none());
    }

    #[test]
    fn custom_codes() {
        // codes no built-in list has, so other tests are not disturbed
        let mine = vec![
            CustomCode { code: "m0888".into(), name: "Chip conveyor on".into(), desc: "Starts the conveyor.".into(), params: "P".into() },
            CustomCode { code: "G777.5".into(), name: String::new(), desc: String::new(), params: String::new() },
            CustomCode { code: "X5".into(), name: "not a code".into(), ..Default::default() },
            CustomCode { code: "M888".into(), name: "a repeat".into(), ..Default::default() },
        ];
        assert_eq!(mine[0].key().as_deref(), Some("M888"));
        assert_eq!(mine[2].key(), None);
        assert!(lookup("M888", Dialect::Grbl).is_none());
        let before = custom_rev();
        set_custom(&mine);
        assert!(custom_rev() > before);
        // known on every controller, spelt canonically
        for d in Dialect::ALL {
            assert_eq!(lookup("M888", d).unwrap().name, "Chip conveyor on");
        }
        assert_eq!(lookup_any("G777.5").unwrap().name, "Custom code");
        assert!(is_custom(lookup("M888", Dialect::Fanuc).unwrap()));
        assert!(!is_custom(lookup("G1", Dialect::Fanuc).unwrap()));
        // listed first, once each
        let all = all_codes();
        assert_eq!((all[0].code, all[1].code), ("M888", "G777.5"));
        assert_eq!(all.iter().filter(|c| c.code == "M888").count(), 1);
        // and the checker and predictive text know them
        let lines = crate::gcode::parse::parse_program("M888 P2\nM30");
        assert!(crate::gcode::lint::lint(&lines, "M888 P2\nM30", Dialect::Grbl).iter().all(|d| !d.message.contains("M888")));
        let offer = crate::gcode::complete::complete("M88", 3, Dialect::Grbl, false, None).unwrap();
        assert!(offer.items.iter().any(|s| s.insert == "M888" && s.name == "Chip conveyor on"));
        // taking them away again
        set_custom(&[]);
        assert!(lookup("M888", Dialect::Fanuc).is_none());
    }

    #[test]
    fn dialect_specific_lookup() {
        assert_eq!(lookup("G28", Dialect::Marlin).unwrap().name, "Auto home");
        assert_eq!(lookup("G28", Dialect::Grbl).unwrap().name, "Return to home");
        assert!(lookup("M104", Dialect::Grbl).is_none());
        assert!(lookup_any("M104").is_some());
        assert!(lookup("G1", Dialect::Generic).is_some());
    }
}
