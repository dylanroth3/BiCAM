//! BiCAM: GUI entry point plus a small command-line checker.

// On Windows this is a window program, so no console window opens beside it.
// Command-line use still prints: see `attach_console`.
#![cfg_attr(windows, windows_subsystem = "windows")]

mod app;
mod editor;
mod guide;
mod icons;
mod preview;
mod theme;
#[cfg(feature = "walk")]
mod walk;
#[cfg_attr(not(all(unix, not(target_os = "macos"))), allow(dead_code))]
mod spacemouse;

use bicam::gcode;
use bicam::gcode::interp::Options;
use bicam::gcode::reference::Dialect;
use bicam::gcode::Severity;
use bicam::sender::{self, PortConfig, Protocol, State};
use std::path::PathBuf;
use std::process::ExitCode;

const HELP: &str = "\
BiCAM

USAGE:
    bicam [FILES...]                 open files in the editor
    bicam --check [OPTIONS] FILES... check files and print a report
    bicam --send PORT [OPTIONS] FILE send a program to a machine
                                             (PORT sim is a built-in simulated machine)
    bicam --receive PORT FILE        save a program the machine sends (RS-232)

OPTIONS:
    --dialect <generic|fanuc|linuxcnc|grbl|marlin|lathe>  controller to check against (default: detected)
    --rapid <mm/min>                                 rapid rate for time estimates (default 5000)
    --baud <rate>                                    serial speed for --send (default per protocol)
    --protocol <grbl|marlin|raw>                     how to talk to the machine (default from dialect)
    --force                                          send despite errors / overwrite on receive
    --guide                                          print the quick start guide
    --install                                        put BiCAM and its icon in the desktop menu (Linux)
    --check-update                                   ask GitHub whether there is a newer version, and say
    --update                                         the same, and put a newer version in place of this copy
    --as-version <x.y.z>                             with those two: look as if this copy were that version
    --shot <file.png>                                open the window, save a picture of it and close; nothing is remembered
    --cam, --machinist                               with --shot: the layout to picture (default: the one last used)
    --sim <seconds>                                  with --shot: the simulation moved on this far
    --solid                                          with --shot: the cut stock shown as a solid
    --library                                        with --shot: the Tool library window open
    --dovetail                                       with --shot: the Dovetail prep window open
    --unsaved                                        with --shot: Unsaved changes asked, every tab counted as changed
    --updates                                        with --shot: the Check for updates window open, on a made-up version
    --size <WxH>                                     with --shot: the size of the window (default 1360x860)
    -h, --help                                       show this help
";

fn parse_dialect(s: &str) -> Option<Dialect> {
    Some(match s.to_ascii_lowercase().as_str() {
        "generic" => Dialect::Generic,
        "fanuc" | "haas" => Dialect::Fanuc,
        "linuxcnc" => Dialect::LinuxCnc,
        "grbl" => Dialect::Grbl,
        "marlin" => Dialect::Marlin,
        "lathe" => Dialect::Lathe,
        _ => return None,
    })
}

fn check(files: &[PathBuf], opt: &Options, auto: bool) -> ExitCode {
    let mut failed = false;
    for f in files {
        let text = match std::fs::read(f) {
            Ok(b) => String::from_utf8_lossy(&b).replace("\r\n", "\n"),
            Err(e) => {
                eprintln!("{}: {}", f.display(), e);
                failed = true;
                continue;
            }
        };
        // with no --dialect, read the program as what it looks like
        let mut detected = opt.clone();
        if auto {
            use bicam::gcode::MachineKind;
            match gcode::detect_machine(&gcode::parse::parse_program(&text)) {
                Some(MachineKind::Lathe) => detected.dialect = Dialect::Lathe,
                Some(MachineKind::Printer) => detected.dialect = Dialect::Marlin,
                Some(MachineKind::Mill) => detected.dialect = Dialect::Fanuc,
                None => {}
            }
            println!("{}: checked as {} (detected; use --dialect to choose)", f.display(), detected.dialect.name());
        }
        let opt = &detected;
        let a = gcode::analyze(&text, opt);
        for d in &a.diagnostics {
            println!("{}:{}:{}: {}: {}", f.display(), d.line + 1, d.start + 1, d.severity.label(), d.message);
        }
        let s = &a.stats;
        println!(
            "{}: {} lines, {} errors, {} warnings, {} notes; run time ~{}; cut {:.1} mm, rapid {:.1} mm",
            f.display(),
            a.lines.len(),
            a.count(Severity::Error),
            a.count(Severity::Warning),
            a.count(Severity::Info),
            preview::format_duration(s.time),
            s.feed_len,
            s.rapid_len,
        );
        if let (true, Some((lo, hi))) = (opt.dialect.is_lathe(), s.bounds) {
            // lathe moves are stored as [z, 0, radius]
            println!("{}: extents Z {:.3}..{:.3}  X dia up to {:.3} mm", f.display(), lo[0], hi[0], hi[2] * 2.0);
        } else if let Some((lo, hi)) = s.bounds {
            println!(
                "{}: extents X {:.3}..{:.3}  Y {:.3}..{:.3}  Z {:.3}..{:.3} mm",
                f.display(),
                lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]
            );
        }
        if s.pallet_changes > 0 {
            let pallets = s.pallets_used.iter().map(|p| p.to_string()).collect::<Vec<_>>().join(", ");
            println!("{}: pallets {}; {} pallet change{}", f.display(), pallets, s.pallet_changes, if s.pallet_changes == 1 { "" } else { "s" });
        }
        let rotary: Vec<String> = ["A", "B", "C"]
            .iter()
            .enumerate()
            .filter(|(i, _)| s.rotary_used[*i])
            .map(|(i, n)| format!("{} {:.1}..{:.1} deg", n, s.rotary_range[i].0, s.rotary_range[i].1))
            .collect();
        if s.lathe && s.live_tooling {
            let mut extra = Vec::new();
            if s.rotary_used[0] {
                extra.push(format!("C axis {:.1}..{:.1} deg", s.rotary_range[0].0, s.rotary_range[0].1));
            }
            if s.y_axis {
                extra.push("Y axis".to_string());
            }
            println!("{}: live tooling{}{}", f.display(), if extra.is_empty() { "" } else { ": " }, extra.join(", "));
        } else if !rotary.is_empty() {
            println!(
                "{}: {}-axis: {}{}",
                f.display(),
                3 + rotary.len(),
                rotary.join(", "),
                if s.tcp { " (tool centre point control)" } else { "" }
            );
        }
        let hints = if opt.dialect.is_lathe() {
            println!("{}: lathe program (X is a diameter)", f.display());
            bicam::stock::guess_lathe_tools(&a.lines, &text)
        } else {
            bicam::stock::guess_tools(&a.lines, &text)
        };
        for t in &s.tools {
            match hints.get(t) {
                Some(h) if opt.dialect.is_lathe() && h.kind == bicam::stock::ToolKind::Flat && h.diameter == 3.0 => {
                    println!("{}: tool T{}: turning tool", f.display(), t)
                }
                Some(h) => println!("{}: tool T{}: {:.3} mm {}", f.display(), t, h.diameter, h.kind.name()),
                None => println!("{}: tool T{}: size not found in comments", f.display(), t),
            }
        }
        failed |= a.count(Severity::Error) > 0;
    }
    if failed {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}

fn default_protocol(d: Dialect) -> Protocol {
    match d {
        Dialect::Marlin => Protocol::Marlin,
        Dialect::Fanuc | Dialect::LinuxCnc | Dialect::Lathe => Protocol::Raw,
        Dialect::Grbl | Dialect::Generic => Protocol::Grbl,
    }
}

fn send(file: &PathBuf, cfg: &PortConfig, opt: &Options, force: bool) -> ExitCode {
    let text = match std::fs::read(file) {
        Ok(b) => String::from_utf8_lossy(&b).replace("\r\n", "\n"),
        Err(e) => {
            eprintln!("{}: {}", file.display(), e);
            return ExitCode::FAILURE;
        }
    };
    let a = gcode::analyze(&text, opt);
    let errors = a.count(Severity::Error);
    if errors > 0 && !force {
        for d in a.diagnostics.iter().filter(|d| d.severity == Severity::Error) {
            eprintln!("{}:{}: error: {}", file.display(), d.line + 1, d.message);
        }
        eprintln!("Not sending: the check found {} error(s). Fix them or pass --force.", errors);
        return ExitCode::FAILURE;
    }
    let blocks = sender::prepare(&text, cfg.protocol);
    let link = match sender::Sender::open(cfg, Box::new(|| {})) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("{}", e);
            return ExitCode::FAILURE;
        }
    };
    println!("Sending {} lines to {} at {} baud ({})", blocks.len(), cfg.path, cfg.baud, cfg.protocol.name());
    link.start(blocks);
    let mut printed = 0;
    let mut last_acked = usize::MAX;
    loop {
        std::thread::sleep(std::time::Duration::from_millis(100));
        let st = link.status();
        // machine messages and errors, as they arrive
        for (kind, line) in st.log.iter().skip(printed) {
            match kind {
                sender::LogKind::Received => println!("< {}", line),
                sender::LogKind::Error => eprintln!("! {}", line),
                _ => {}
            }
        }
        printed = st.log.len();
        if st.acked != last_acked {
            last_acked = st.acked;
            println!("{} / {}", st.acked, st.total);
        }
        match st.state {
            State::Done => {
                println!("Done in {}", preview::format_duration(st.elapsed));
                return ExitCode::SUCCESS;
            }
            State::Failed => {
                eprintln!("{}", st.error.unwrap_or_default());
                return ExitCode::FAILURE;
            }
            // there is nobody to press resume here, so a rejected line ends the run
            State::Paused => {
                eprintln!("{}", st.error.unwrap_or_default());
                link.stop();
                std::thread::sleep(std::time::Duration::from_millis(200));
                return ExitCode::FAILURE;
            }
            _ => {}
        }
    }
}

fn receive(file: &PathBuf, cfg: &PortConfig, force: bool) -> ExitCode {
    if file.exists() && !force {
        eprintln!("{} already exists. Choose another name or pass --force to overwrite it.", file.display());
        return ExitCode::FAILURE;
    }
    let link = match sender::Sender::open(cfg, Box::new(|| {})) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("{}", e);
            return ExitCode::FAILURE;
        }
    };
    println!("Listening on {} at {} baud. Start the output (PUNCH / SEND) on the control. Ctrl+C to give up.", cfg.path, cfg.baud);
    link.receive();
    let mut last = 0;
    loop {
        std::thread::sleep(std::time::Duration::from_millis(200));
        let st = link.status();
        if st.received_bytes != last {
            last = st.received_bytes;
            println!("{} bytes", last);
        }
        match st.state {
            State::Done => break,
            State::Failed => {
                eprintln!("{}", st.error.unwrap_or_default());
                return ExitCode::FAILURE;
            }
            _ => {}
        }
    }
    match link.take_received() {
        Some(text) => match std::fs::write(file, &text) {
            Ok(()) => {
                println!("Saved {} lines to {}", text.lines().count(), file.display());
                ExitCode::SUCCESS
            }
            Err(e) => {
                eprintln!("Could not save {}: {}", file.display(), e);
                ExitCode::FAILURE
            }
        },
        None => {
            eprintln!("Nothing was received.");
            ExitCode::FAILURE
        }
    }
}

/// A Windows window program has no console of its own. When it is started
/// from a command prompt, borrow that one so `--check` and the like can print.
#[cfg(windows)]
fn attach_console() {
    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn AttachConsole(process: u32) -> i32;
    }
    const PARENT: u32 = 0xFFFF_FFFF;
    unsafe {
        AttachConsole(PARENT);
    }
}

/// `--check-update` and `--update`: ask GitHub for the newest version, say how it stands to this copy (or to
/// the version given), and with `--update` fetch a newer one and put it in place.
fn update_now(install: bool, have: &str) -> ExitCode {
    use bicam::update::{self, Found};
    let source = update::Source::github();
    match update::check(&source, have) {
        Err(why) => {
            eprintln!("Could not look for a newer version: {why}.");
            ExitCode::FAILURE
        }
        Ok(Found::Nothing) => {
            println!("No version of BiCAM has been published yet.");
            ExitCode::SUCCESS
        }
        Ok(Found::Latest(release)) => {
            println!("BiCAM {have} is the newest version (the newest release is {}).", release.number());
            ExitCode::SUCCESS
        }
        Ok(Found::Newer(release)) => {
            println!("BiCAM {} is out: this is {have}. {}", release.number(), release.page);
            if !install {
                return ExitCode::SUCCESS;
            }
            let running = update::running();
            if let Some(why) = running.why_not() {
                eprintln!("{why}");
                return ExitCode::FAILURE;
            }
            match update::install(&source, &release, &running, &|_, _| {}) {
                Ok(done) => {
                    println!("BiCAM {} is now at {}. The version before is kept as {}.", done.version, done.file.display(), done.previous.display());
                    ExitCode::SUCCESS
                }
                Err(why) => {
                    eprintln!("It could not be put in place: {why}.");
                    ExitCode::FAILURE
                }
            }
        }
    }
}

fn main() -> ExitCode {
    #[cfg(windows)]
    attach_console();
    // let `bicam --check file | head` end quietly when the reader goes away,
    // instead of panicking on the closed pipe
    #[cfg(unix)]
    unsafe {
        libc::signal(libc::SIGPIPE, libc::SIG_DFL);
    }
    let mut files = Vec::new();
    let mut check_mode = false;
    // (`--check-update`, and `--update`, which also puts the newer version in place)
    let mut update_mode: Option<bool> = None;
    let mut as_version: Option<String> = None;
    let mut dialect_given = false;
    let mut force = false;
    let mut send_port: Option<String> = None;
    let mut receive_port: Option<String> = None;
    let mut baud: Option<u32> = None;
    let mut protocol: Option<Protocol> = None;
    let mut opt = Options::default();
    // (a picture of the window, see `app::Shot`)
    let mut shot_to: Option<PathBuf> = None;
    let mut shot_layout: Option<app::Layout> = None;
    let mut shot_sim: Option<f64> = None;
    let mut shot_solid = false;
    let mut shot_library = false;
    let mut shot_dovetail = false;
    let mut shot_unsaved = false;
    let mut shot_updates = false;
    let mut size = [1360.0_f32, 860.0];
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "-h" | "--help" => {
                print!("{}", HELP);
                return ExitCode::SUCCESS;
            }
            "--check" => check_mode = true,
            // (the walk-through, in a build made with `--features walk`: see src/walk.rs)
            #[cfg(feature = "walk")]
            "--walk-through" => {
                let rest: Vec<String> = args.collect();
                let mut steps = 400;
                let mut list = false;
                let mut files = Vec::new();
                let mut k = 0;
                while k < rest.len() {
                    match rest[k].as_str() {
                        "--steps" => {
                            k += 1;
                            steps = rest.get(k).and_then(|v| v.parse().ok()).unwrap_or(steps);
                        }
                        "--list" => list = true,
                        "--trace" => walk::TRACE.store(true, std::sync::atomic::Ordering::Relaxed),
                        "--keep" => {
                            k += 1;
                            if let (Some(path), Ok(mut keep)) = (rest.get(k), walk::KEEP.lock()) {
                                *keep = Some(PathBuf::from(path));
                            }
                        }
                        f => files.push(PathBuf::from(f)),
                    }
                    k += 1;
                }
                if files.is_empty() {
                    eprintln!("--walk-through needs at least one file");
                    return ExitCode::FAILURE;
                }
                return if walk::run(&files, steps, list) { ExitCode::SUCCESS } else { ExitCode::FAILURE };
            }
            "--install" => return install(),
            "--check-update" => update_mode = Some(false),
            "--update" => update_mode = Some(true),
            "--as-version" => match args.next() {
                Some(v) if bicam::update::version(&v).is_some() => as_version = Some(v),
                _ => {
                    eprintln!("--as-version needs a version number, such as 0.1.0");
                    return ExitCode::from(2);
                }
            },
            "--guide" => {
                print!("{}", guide::as_markdown());
                return ExitCode::SUCCESS;
            }
            "--force" => force = true,
            "--shot" => match args.next() {
                Some(p) => shot_to = Some(PathBuf::from(p)),
                None => {
                    eprintln!("--shot needs a file to save the picture in, e.g. window.png");
                    return ExitCode::FAILURE;
                }
            },
            "--cam" => shot_layout = Some(app::Layout::Cam),
            "--machinist" => shot_layout = Some(app::Layout::Machinist),
            "--solid" => shot_solid = true,
            "--library" => shot_library = true,
            "--dovetail" => shot_dovetail = true,
            "--unsaved" => shot_unsaved = true,
            "--updates" => shot_updates = true,
            "--sim" => match args.next().and_then(|v| v.parse::<f64>().ok()).filter(|v| *v >= 0.0) {
                Some(v) => shot_sim = Some(v),
                None => {
                    eprintln!("--sim needs a number of seconds");
                    return ExitCode::FAILURE;
                }
            },
            "--size" => {
                let given = args.next().unwrap_or_default();
                let mut parts = given.split(['x', 'X']).map(|v| v.parse::<f32>().ok().filter(|v| *v >= 200.0 && *v <= 8000.0));
                match (parts.next().flatten(), parts.next().flatten()) {
                    (Some(w), Some(h)) => size = [w, h],
                    _ => {
                        eprintln!("--size needs a width and a height, e.g. 1360x860");
                        return ExitCode::FAILURE;
                    }
                }
            }
            "--send" => match args.next() {
                Some(p) => send_port = Some(p),
                None => {
                    eprintln!("--send needs a port, e.g. /dev/ttyUSB0");
                    return ExitCode::FAILURE;
                }
            },
            "--receive" => match args.next() {
                Some(p) => receive_port = Some(p),
                None => {
                    eprintln!("--receive needs a port, e.g. /dev/ttyUSB0");
                    return ExitCode::FAILURE;
                }
            },
            "--baud" => match args.next().and_then(|v| v.parse::<u32>().ok()).filter(|v| *v > 0) {
                Some(v) => baud = Some(v),
                None => {
                    eprintln!("--baud needs a positive number");
                    return ExitCode::FAILURE;
                }
            },
            "--protocol" => match args.next().as_deref() {
                Some("grbl") => protocol = Some(Protocol::Grbl),
                Some("marlin") => protocol = Some(Protocol::Marlin),
                Some("raw") => protocol = Some(Protocol::Raw),
                _ => {
                    eprintln!("--protocol needs one of: grbl, marlin, raw");
                    return ExitCode::FAILURE;
                }
            },
            "--dialect" => match args.next().as_deref().and_then(parse_dialect) {
                Some(d) => {
                    opt.dialect = d;
                    dialect_given = true;
                }
                None => {
                    eprintln!("--dialect needs one of: generic, fanuc, linuxcnc, grbl, marlin, lathe");
                    return ExitCode::FAILURE;
                }
            },
            "--rapid" => match args.next().and_then(|v| v.parse::<f64>().ok()).filter(|v| *v > 0.0) {
                Some(v) => opt.rapid_rate = v,
                None => {
                    eprintln!("--rapid needs a positive number (mm/min)");
                    return ExitCode::FAILURE;
                }
            },
            s if s.starts_with("--") => {
                eprintln!("Unknown option {}\n\n{}", s, HELP);
                return ExitCode::FAILURE;
            }
            _ => files.push(PathBuf::from(a)),
        }
    }

    if let Some(port) = receive_port {
        if files.len() != 1 {
            eprintln!("--receive needs exactly one file name to save to");
            return ExitCode::FAILURE;
        }
        let mut cfg = PortConfig { path: port, ..Default::default() };
        cfg.preset(Protocol::Raw);
        if let Some(b) = baud {
            cfg.baud = b;
        }
        return receive(&files[0], &cfg, force);
    }

    if let Some(port) = send_port {
        if files.len() != 1 {
            eprintln!("--send needs exactly one file");
            return ExitCode::FAILURE;
        }
        let mut cfg = PortConfig { path: port, ..Default::default() };
        cfg.preset(protocol.unwrap_or(default_protocol(opt.dialect)));
        if let Some(b) = baud {
            cfg.baud = b;
        }
        return send(&files[0], &cfg, &opt, force);
    }

    if let Some(install) = update_mode {
        return update_now(install, as_version.as_deref().unwrap_or(bicam::update::VERSION));
    }
    if check_mode {
        if files.is_empty() {
            eprintln!("--check needs at least one file");
            return ExitCode::FAILURE;
        }
        return check(&files, &opt, !dialect_given);
    }

    let native = eframe::NativeOptions {
        // smooths the edges of the solid model
        multisampling: 4,
        viewport: eframe::egui::ViewportBuilder::default()
            .with_title("BiCAM")
            // the name a desktop matches the window to its launcher by, to show its icon in the taskbar
            .with_app_id("bicam")
            .with_icon(eframe::icon_data::from_png_bytes(include_bytes!("../assets/icon.png")).unwrap_or_default())
            .with_inner_size(size)
            .with_min_inner_size([720.0, 480.0])
            .with_drag_and_drop(true),
        // (a window opened for its picture is not the one whose place on the screen is remembered)
        persist_window: shot_to.is_none(),
        ..Default::default()
    };
    let shot = shot_to.map(|to| app::Shot::new(to, shot_layout, shot_sim, shot_solid, shot_library, shot_dovetail, shot_updates, shot_unsaved));
    if shot.is_some() {
        // a window that is never drawn (a locked screen, say) would wait for ever
        std::thread::spawn(|| {
            std::thread::sleep(std::time::Duration::from_secs(40));
            eprintln!("--shot: the window was not drawn in 40 seconds, so no picture was taken");
            std::process::exit(3);
        });
    }
    match eframe::run_native(
        // the name the settings are stored under; kept from before the project was
        // named BiCAM so the tool library and custom codes carry over
        "bicam",
        native,
        Box::new(move |cc| {
            Ok(Box::new(match shot {
                Some(shot) => app::App::for_a_picture(cc, files, shot),
                None => app::App::new(cc, files),
            }))
        }),
    ) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("Could not start the editor: {}", e);
            ExitCode::FAILURE
        }
    }
}

/// Puts BiCAM in the desktop's menu, for this user: a launcher that starts this very file, and its icon.
/// A Wayland desktop shows a window's icon in the taskbar only for a program it has a launcher for.
#[cfg(unix)]
fn install() -> ExitCode {
    // (inside an AppImage the program runs from a mount that goes away: the AppImage itself is what to start)
    let exe = std::env::var_os("APPIMAGE").map(std::path::PathBuf::from).or_else(|| std::env::current_exe().ok());
    let (Some(exe), Some(home)) = (exe, std::env::var_os("HOME").map(std::path::PathBuf::from)) else {
        eprintln!("cannot tell where BiCAM or your home folder is");
        return ExitCode::FAILURE;
    };
    let share = std::env::var_os("XDG_DATA_HOME").map(std::path::PathBuf::from).unwrap_or_else(|| home.join(".local/share"));
    let icon = share.join("icons/hicolor/256x256/apps/bicam.png");
    let entry = share.join("applications/bicam.desktop");
    let text = format!(
        "[Desktop Entry]\nType=Application\nName=BiCAM\nGenericName=G-code Editor and CAM\nComment=Edit, check and simulate G and M code, and make it from drawings and models\nExec=\"{}\" %F\nIcon={}\nTerminal=false\nCategories=Development;Engineering;\nMimeType=text/x-gcode;text/plain;\nStartupWMClass=bicam\n",
        exe.display(),
        icon.display()
    );
    let done = (|| -> std::io::Result<()> {
        std::fs::create_dir_all(icon.parent().unwrap())?;
        std::fs::create_dir_all(entry.parent().unwrap())?;
        std::fs::write(&icon, include_bytes!("../assets/icon.png"))?;
        std::fs::write(&entry, text)
    })();
    match done {
        Ok(()) => {
            println!("BiCAM is in the menu now, starting {}", exe.display());
            println!("  launcher: {}\n  icon:     {}", entry.display(), icon.display());
            println!("Run this again if you move the file. To take it out of the menu, delete those two files.");
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("could not install: {}", e);
            ExitCode::FAILURE
        }
    }
}

#[cfg(not(unix))]
fn install() -> ExitCode {
    eprintln!("--install is for Linux desktops; on Windows the icon is in the program itself");
    ExitCode::FAILURE
}
