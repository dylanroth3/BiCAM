//! A 3D mouse (a 3Dconnexion SpaceMouse or one that speaks the same way): six
//! axes at once, to pan, zoom and turn the viewer with one hand while the
//! other keeps the ordinary mouse.
//!
//! On Linux it is read in whichever way is there: from spacenavd, the usual
//! driver, over its socket; or straight from the kernel's input device. It is
//! looked for every couple of seconds, so it can be plugged in at any time.
//! On Windows it is not read yet.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// How far a puck goes at full push, in the device's own counts.
const FULL: f64 = 350.0;

#[derive(Default)]
struct State {
    /// Pan right, pull back, press down; tilt, roll, twist. Raw counts.
    axes: [f64; 6],
    /// When each axis last had news, and whether it tells of coming back to rest itself.
    seen: [Option<Instant>; 6],
    lasting: bool,
    /// Buttons pressed since they were last asked for.
    pressed: Vec<u16>,
    name: Option<String>,
}

/// What the 3D mouse is doing now.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Motion {
    /// Each from -1 to 1: right, back (towards you), down; tilt, roll, twist.
    pub axes: [f64; 6],
    pub pressed: Vec<u16>,
}

#[derive(Clone)]
pub struct SpaceMouse {
    state: Arc<Mutex<State>>,
}

impl SpaceMouse {
    /// Starts looking for a 3D mouse. `wake` is called whenever it has news, to have the window drawn again.
    pub fn start(wake: impl Fn() + Send + 'static) -> Self {
        let state = Arc::new(Mutex::new(State::default()));
        let shared = state.clone();
        std::thread::Builder::new()
            .name("3d-mouse".into())
            .spawn(move || watch(shared, wake))
            .ok();
        Self { state }
    }

    /// One that is not looked for at all: nothing ever comes of it.
    pub fn idle() -> Self {
        Self { state: Arc::new(Mutex::new(State::default())) }
    }

    /// The device found, if one is.
    pub fn name(&self) -> Option<String> {
        self.state.lock().ok().and_then(|s| s.name.clone())
    }

    /// What it is doing now, and the buttons pressed since this was last asked.
    pub fn take(&self) -> Motion {
        let Ok(mut s) = self.state.lock() else { return Motion::default() };
        let now = Instant::now();
        let mut axes = [0.0; 6];
        for k in 0..6 {
            // (a device that only reports while it is moved is at rest when it has said nothing for a moment)
            let fresh = s.lasting || s.seen[k].is_some_and(|t| now.duration_since(t) < Duration::from_millis(160));
            if fresh {
                axes[k] = shape(s.axes[k]);
            }
        }
        Motion { axes, pressed: std::mem::take(&mut s.pressed) }
    }
}

/// A raw count as a push from -1 to 1: nothing for the first little way, so that a hand resting on the puck
/// does not move the view, then gently at first and faster the further it is pushed.
fn shape(raw: f64) -> f64 {
    let v = (raw / FULL).clamp(-1.0, 1.0);
    let dead = 0.06;
    if v.abs() < dead {
        return 0.0;
    }
    let t = (v.abs() - dead) / (1.0 - dead);
    v.signum() * t * (0.4 + 0.6 * t)
}

/// One event from the kernel's input device: its kind, its code and its value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Event {
    pub kind: u16,
    pub code: u16,
    pub value: i32,
}

/// Reads one kernel input event from its 24 bytes (16 of time, then kind, code and value).
pub fn parse_event(b: &[u8; 24]) -> Event {
    Event { kind: u16::from_ne_bytes([b[16], b[17]]), code: u16::from_ne_bytes([b[18], b[19]]), value: i32::from_ne_bytes([b[20], b[21], b[22], b[23]]) }
}

/// Finds a 3D mouse in the kernel's list of input devices (the text of /proc/bus/input/devices): its name and
/// the event device to read it from.
pub fn find_device(list: &str) -> Option<(String, String)> {
    list.split("\n\n").find_map(|block| {
        let line = |start: &str| block.lines().find_map(|l| l.strip_prefix(start));
        let name = line("N: Name=")?.trim_matches('"').trim().to_string();
        let ids = line("I: ")?.to_ascii_lowercase();
        let lower = name.to_ascii_lowercase();
        let by_name = ["3dconnexion", "spacemouse", "space mouse", "spacenavigator", "space navigator", "spacepilot", "space pilot", "spaceexplorer", "spaceball", "spacetraveler"].iter().any(|k| lower.contains(k));
        // (3Dconnexion's own number, and the Logitech one its older pucks were sold under)
        let by_maker = ids.contains("vendor=256f") || (ids.contains("vendor=046d") && ["c603", "c605", "c606", "c621", "c623", "c625", "c626", "c627", "c628", "c629", "c62b"].iter().any(|p| ids.contains(&format!("product={p}"))));
        if !(by_name || by_maker) {
            return None;
        }
        // (a puck with keys shows up as a keyboard too: the one wanted is the one with axes)
        if !block.lines().any(|l| l.starts_with("B: REL=") || l.starts_with("B: ABS=")) {
            return None;
        }
        let event = line("H: Handlers=")?.split_whitespace().find(|h| h.starts_with("event"))?.to_string();
        Some((name, format!("/dev/input/{event}")))
    })
}

#[cfg(all(unix, not(target_os = "macos")))]
fn watch(state: Arc<Mutex<State>>, wake: impl Fn()) {
    use std::io::Read;
    loop {
        // ---- the driver, if it is running: it gives motion ready sorted into six numbers ----
        // (where the driver listens: as its own programs are told by SPNAV_SOCKET, or its usual places)
        let places: Vec<String> = std::env::var("SPNAV_SOCKET").into_iter().chain(["/var/run/spnav.sock".to_string(), "/run/spnav.sock".to_string()]).collect();
        if let Ok(mut sock) = places.iter().find_map(|p| std::os::unix::net::UnixStream::connect(p).ok()).ok_or(()) {
            if let Ok(mut s) = state.lock() {
                s.name = Some("3D mouse (spacenavd)".into());
                s.lasting = false;
            }
            wake();
            let mut b = [0u8; 32];
            while sock.read_exact(&mut b).is_ok() {
                let n: Vec<i32> = b.chunks(4).map(|c| i32::from_ne_bytes([c[0], c[1], c[2], c[3]])).collect();
                if let Ok(mut s) = state.lock() {
                    match n[0] {
                        0 => {
                            // (the driver: x right, y up, z towards the screen. Here: right, back, down)
                            let now = Instant::now();
                            s.axes = [n[1] as f64, -(n[3] as f64), -(n[2] as f64), n[4] as f64, -(n[6] as f64), -(n[5] as f64)];
                            s.seen = [Some(now); 6];
                        }
                        1 => s.pressed.push(n[1] as u16),
                        _ => {}
                    }
                }
                wake();
            }
        }
        // ---- or the kernel's own device ----
        else if let Some((name, path)) = std::fs::read_to_string("/proc/bus/input/devices").ok().and_then(|l| find_device(&l)) {
            match std::fs::File::open(&path) {
                Ok(mut file) => {
                    if let Ok(mut s) = state.lock() {
                        s.name = Some(name);
                    }
                    wake();
                    let mut b = [0u8; 24];
                    let mut frame: Vec<(usize, f64)> = Vec::new();
                    while file.read_exact(&mut b).is_ok() {
                        let e = parse_event(&b);
                        match e.kind {
                            // relative or absolute, the six axes come numbered 0 to 5
                            2 | 3 if e.code < 6 => {
                                frame.push((e.code as usize, e.value as f64));
                                if e.kind == 3 {
                                    if let Ok(mut s) = state.lock() {
                                        s.lasting = true;
                                    }
                                }
                            }
                            // a button going down (they are numbered from 256)
                            1 if e.value == 1 => {
                                if let Ok(mut s) = state.lock() {
                                    s.pressed.push(e.code.saturating_sub(256));
                                }
                                wake();
                            }
                            // the end of a report: what it told of is now so
                            0 => {
                                if let Ok(mut s) = state.lock() {
                                    let now = Instant::now();
                                    for (k, v) in frame.drain(..) {
                                        s.axes[k] = v;
                                        s.seen[k] = Some(now);
                                    }
                                }
                                wake();
                            }
                            _ => {}
                        }
                    }
                }
                Err(e) => {
                    if let Ok(mut s) = state.lock() {
                        // (the usual case: the system lets only its own input group read the device)
                        let _ = e;
                        s.name = Some(format!("{name}: found, but this user may not read it. Install the driver (sudo apt install spacenavd), and it will be read through that"));
                    }
                }
            }
        }
        // gone, or not there yet: at rest, and looked for again shortly
        if let Ok(mut s) = state.lock() {
            if !s.name.as_ref().is_some_and(|n| n.contains("cannot be read")) {
                s.name = None;
            }
            s.axes = [0.0; 6];
            s.seen = [None; 6];
            s.lasting = false;
        }
        std::thread::sleep(Duration::from_secs(2));
    }
}

#[cfg(not(all(unix, not(target_os = "macos"))))]
fn watch(_state: Arc<Mutex<State>>, _wake: impl Fn()) {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_3d_mouse_is_found_among_the_input_devices() {
        let list = "I: Bus=0003 Vendor=046d Product=c52b Version=0111\nN: Name=\"Logitech USB Receiver\"\nH: Handlers=mouse0 event5\nB: REL=143\n\nI: Bus=0003 Vendor=256f Product=c635 Version=0111\nN: Name=\"3Dconnexion SpaceMouse Compact\"\nP: Phys=usb-0000:00:14.0-2/input0\nH: Handlers=event17 js0\nB: EV=20017\nB: REL=3f\n\nI: Bus=0019 Vendor=0000 Product=0001 Version=0000\nN: Name=\"Power Button\"\nH: Handlers=kbd event1\n";
        assert_eq!(find_device(list), Some(("3Dconnexion SpaceMouse Compact".to_string(), "/dev/input/event17".to_string())));
        // an old puck sold under Logitech's number, known by its product; and an ordinary mouse is not one
        let old = "I: Bus=0003 Vendor=046d Product=c626 Version=0110\nN: Name=\"3Dconnexion SpaceNavigator\"\nH: Handlers=event9\nB: ABS=3f\n";
        assert_eq!(find_device(old).map(|d| d.1), Some("/dev/input/event9".to_string()));
        assert_eq!(find_device("I: Bus=0005 Vendor=046d Product=b023 Version=0001\nN: Name=\"M343-BT5.0\"\nH: Handlers=mouse3 event14\nB: REL=1943\n"), None);
        // the keyboard half of a puck with keys is passed over for the half with axes
        let two = "I: Bus=0003 Vendor=256f Product=c62e Version=0111\nN: Name=\"3Dconnexion SpaceMouse Wireless\"\nH: Handlers=kbd event20\nB: KEY=ff\n\nI: Bus=0003 Vendor=256f Product=c62e Version=0111\nN: Name=\"3Dconnexion SpaceMouse Wireless\"\nH: Handlers=event21\nB: REL=3f\n";
        assert_eq!(find_device(two).map(|d| d.1), Some("/dev/input/event21".to_string()));
    }

    #[test]
    fn events_and_pushes_are_read() {
        let mut b = [0u8; 24];
        b[16..18].copy_from_slice(&2u16.to_ne_bytes());
        b[18..20].copy_from_slice(&5u16.to_ne_bytes());
        b[20..24].copy_from_slice(&(-120i32).to_ne_bytes());
        assert_eq!(parse_event(&b), Event { kind: 2, code: 5, value: -120 });
        // a hand resting on it moves nothing; a full push is all the way; and it goes the way it is pushed
        assert_eq!(shape(10.0), 0.0);
        assert!((shape(350.0) - 1.0).abs() < 1e-9 && (shape(-900.0) + 1.0).abs() < 1e-9);
        assert!(shape(100.0) > 0.0 && shape(100.0) < shape(200.0) && shape(-100.0) < 0.0);
    }
}
