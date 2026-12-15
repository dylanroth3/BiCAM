//! Updates. BiCAM asks GitHub for its newest release and, where this copy runs from a file it may replace (an
//! AppImage on Linux, the program file on Windows), fetches that release's file, checks it against what GitHub
//! says of it, and puts it where the running one is: the next start is the new version, and the one before is
//! kept beside it. Nothing is drawn here: the window is the app's.
//!
//! What is asked of GitHub is the release and its file, under the name `BiCAM/<version>`. Nothing of the
//! person, the machine or the work goes with it.

use serde::{Deserialize, Serialize};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::time::Duration;

/// Where BiCAM is published.
pub const REPO: &str = "dylanroth3/BiCAM";
/// The version of this copy.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");
/// A release's file is not fetched if it is said to be bigger than this.
const BIGGEST: u64 = 400 * 1024 * 1024;

/// What BiCAM does about updates when it starts.
#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Mode {
    /// Looks for a newer version and puts it in place by itself.
    #[default]
    Install,
    /// Looks, and says so if there is one.
    Tell,
    /// Does not look.
    Off,
}

/// Where releases are asked for and fetched from. The tests stand a server of their own in for GitHub.
#[derive(Debug, Clone, PartialEq)]
pub struct Source {
    /// Asked for the newest release: it answers as GitHub does.
    pub latest: String,
    /// What a file's address must begin with for it to be fetched.
    pub files: String,
    /// The page of releases, which a person is sent to. A release's own page must begin with it.
    pub page: String,
}

impl Source {
    pub fn github() -> Self {
        Self {
            latest: format!("https://api.github.com/repos/{REPO}/releases/latest"),
            files: format!("https://github.com/{REPO}/releases/download/"),
            page: format!("https://github.com/{REPO}/releases"),
        }
    }
}

/// One file of a release.
#[derive(Debug, Clone, PartialEq)]
pub struct Asset {
    pub name: String,
    pub url: String,
    pub size: u64,
    /// Its SHA-256 as GitHub gives it, in hexadecimal, where it does.
    pub sha256: Option<String>,
}

/// A release, as much of it as is used.
#[derive(Debug, Clone, PartialEq)]
pub struct Release {
    /// Its tag, as it is written: `v0.2.0`.
    pub tag: String,
    pub version: [u64; 3],
    pub title: String,
    /// What is said of it, as plain text.
    pub notes: String,
    /// Its page.
    pub page: String,
    /// The day it was published, `2026-12-15`.
    pub when: String,
    pub assets: Vec<Asset>,
}

impl Release {
    /// Its version without the `v`: `0.2.0`.
    pub fn number(&self) -> String {
        self.tag.trim().trim_start_matches(['v', 'V']).to_string()
    }
}

/// What asking found.
#[derive(Debug, Clone, PartialEq)]
pub enum Found {
    /// This copy is the newest release, or newer than it.
    Latest(Release),
    /// There is a newer release than this copy.
    Newer(Release),
    /// Nothing has been released.
    Nothing,
}

/// A version number read: `v0.2.0`, `0.2`, `1.4.0-rc1` (what follows a dash or a plus is a note on the build).
pub fn version(s: &str) -> Option<[u64; 3]> {
    let s = s.trim().trim_start_matches(['v', 'V']);
    let s = s.split(['-', '+']).next()?;
    let mut out = [0u64; 3];
    let mut n = 0;
    for part in s.split('.') {
        if n == 3 {
            return None;
        }
        out[n] = part.parse().ok()?;
        n += 1;
    }
    (n > 0).then_some(out)
}

/// Whether the first version is a later one than the second. Neither is, of two that cannot be read.
pub fn newer(a: &str, b: &str) -> bool {
    matches!((version(a), version(b)), (Some(a), Some(b)) if a > b)
}

/// GitHub's answer for a release, read. What it says is not trusted further than it has to be: a page or a file
/// that is not BiCAM's own is not taken from it.
pub fn read(json: &str, source: &Source) -> Result<Release, String> {
    let v: serde_json::Value = serde_json::from_str(json).map_err(|_| "GitHub's answer could not be read".to_string())?;
    let text = |v: &serde_json::Value, k: &str| v.get(k).and_then(|x| x.as_str()).unwrap_or("").to_string();
    let tag = text(&v, "tag_name");
    let version = version(&tag).ok_or_else(|| format!("the newest release is called {tag:?}, which is not a version number"))?;
    let page = Some(text(&v, "html_url")).filter(|p| p.starts_with(&source.page)).unwrap_or_else(|| format!("{}/latest", source.page));
    let assets = v.get("assets").and_then(|a| a.as_array()).map(|list| {
        list.iter().filter_map(|a| {
            let (name, url) = (text(a, "name"), text(a, "browser_download_url"));
            let size = a.get("size").and_then(|s| s.as_u64())?;
            let sha256 = a.get("digest").and_then(|d| d.as_str()).and_then(|d| d.strip_prefix("sha256:")).filter(|h| h.len() == 64 && h.bytes().all(|b| b.is_ascii_hexdigit())).map(|h| h.to_ascii_lowercase());
            (!name.is_empty() && !url.is_empty()).then_some(Asset { name, url, size, sha256 })
        }).collect()
    }).unwrap_or_default();
    let mut notes: String = text(&v, "body").replace('\r', "");
    if notes.chars().count() > 4000 {
        notes = notes.chars().take(4000).collect::<String>() + " ...";
    }
    Ok(Release { tag, version, title: text(&v, "name"), notes, page, when: text(&v, "published_at").chars().take(10).collect(), assets })
}

fn agent() -> ureq::Agent {
    ureq::AgentBuilder::new().timeout_connect(Duration::from_secs(8)).timeout_read(Duration::from_secs(20)).user_agent(&format!("BiCAM/{VERSION}")).build()
}

/// Why GitHub was not reached, in a few words.
fn reason(t: &ureq::Transport) -> String {
    match t.kind() {
        ureq::ErrorKind::Dns => "its name was not found: is this computer on the internet?".to_string(),
        ureq::ErrorKind::ConnectionFailed => "no connection could be made".to_string(),
        ureq::ErrorKind::Io => "the connection was lost, or took too long".to_string(),
        other => other.to_string(),
    }
}

/// Ask for the newest release, and say how it stands to the version given.
pub fn check(source: &Source, have: &str) -> Result<Found, String> {
    let mine = version(have).ok_or_else(|| format!("{have:?} is not a version number"))?;
    let json = match agent().get(&source.latest).set("Accept", "application/vnd.github+json").call() {
        Ok(r) => r.into_string().map_err(|_| "GitHub's answer could not be read".to_string())?,
        Err(ureq::Error::Status(404, _)) => return Ok(Found::Nothing),
        Err(ureq::Error::Status(403 | 429, _)) => return Err("GitHub is not answering this network just now (too many requests): try again in an hour".to_string()),
        Err(ureq::Error::Status(code, _)) => return Err(format!("GitHub answered with error {code}")),
        Err(ureq::Error::Transport(t)) => return Err(format!("GitHub could not be reached ({})", reason(&t))),
    };
    let release = read(&json, source)?;
    Ok(if release.version > mine { Found::Newer(release) } else { Found::Latest(release) })
}

/// What this copy of BiCAM runs from: a file that a newer one can take the place of, or not.
#[derive(Debug, Clone, PartialEq)]
pub enum Running {
    /// An AppImage, at this path.
    AppImage(PathBuf),
    /// The Windows program file, at this path.
    WindowsExe(PathBuf),
    /// Something else: built from source, or put in place by a package.
    Other,
}

/// What this copy runs from.
pub fn running() -> Running {
    if !cfg!(target_arch = "x86_64") {
        return Running::Other;
    }
    #[cfg(target_os = "linux")]
    {
        // (APPIMAGE is handed down to whatever an AppImage starts, so it is believed only by a program that is
        // itself inside that AppImage: one started from another program's AppImage must not replace that one)
        let image = std::env::var_os("APPIMAGE").map(PathBuf::from);
        let inside = std::env::var_os("APPDIR").map(PathBuf::from);
        if let (Some(image), Some(inside), Ok(exe)) = (image, inside, std::env::current_exe()) {
            if image.is_file() && exe.starts_with(&inside) {
                return Running::AppImage(image);
            }
        }
    }
    #[cfg(windows)]
    if let Ok(exe) = std::env::current_exe() {
        if exe.extension().is_some_and(|e| e.eq_ignore_ascii_case("exe")) {
            return Running::WindowsExe(exe);
        }
    }
    Running::Other
}

impl Running {
    /// The file a newer version would take the place of.
    pub fn file(&self) -> Option<&Path> {
        match self {
            Running::AppImage(p) | Running::WindowsExe(p) => Some(p),
            Running::Other => None,
        }
    }

    /// The file of a release that is this kind of program.
    pub fn asset<'a>(&self, release: &'a Release) -> Option<&'a Asset> {
        let ends = match self {
            Running::AppImage(_) => "-x86_64.AppImage",
            Running::WindowsExe(_) => "-windows-x86_64.exe",
            Running::Other => return None,
        };
        release.assets.iter().find(|a| a.name.ends_with(ends))
    }

    /// Whether a file that begins with these bytes is this kind of program.
    fn begins_right(&self, head: &[u8]) -> bool {
        match self {
            Running::AppImage(_) => head.starts_with(b"\x7fELF"),
            Running::WindowsExe(_) => head.starts_with(b"MZ"),
            Running::Other => false,
        }
    }

    /// Why this copy cannot replace itself, where it cannot.
    pub fn why_not(&self) -> Option<&'static str> {
        match self {
            Running::Other if cfg!(target_os = "linux") => Some("This copy was not started from an AppImage, so it cannot replace itself: fetch the new one from the download page."),
            Running::Other => Some("This copy cannot replace itself: fetch the new one from the download page."),
            _ => None,
        }
    }
}

/// A newer version put in place.
#[derive(Debug, Clone, PartialEq)]
pub struct Installed {
    /// The file that is now the new version.
    pub file: PathBuf,
    /// Where the version before was kept.
    pub previous: PathBuf,
    /// The new version's number.
    pub version: String,
}

/// Fetch the release's file for this copy of BiCAM, check it, and put it where the running one is. The running
/// program goes on as it was: the next start is the new one. The one replaced is kept beside it, with `.previous`
/// after its name. `progress` is told how many bytes have come, of how many.
pub fn install(source: &Source, release: &Release, running: &Running, progress: &dyn Fn(u64, u64)) -> Result<Installed, String> {
    let target = running.file().ok_or("this copy of BiCAM cannot replace itself")?;
    let asset = running.asset(release).ok_or_else(|| format!("release {} has no file for this kind of BiCAM", release.tag))?;
    if !asset.url.starts_with(&source.files) {
        return Err("the release's file is not on BiCAM's own release page: not fetched".to_string());
    }
    if asset.size == 0 || asset.size > BIGGEST {
        return Err(format!("the release's file is said to be {} bytes: not fetched", asset.size));
    }
    let (Some(dir), Some(name)) = (target.parent(), target.file_name().and_then(|n| n.to_str())) else {
        return Err("where this copy of BiCAM is kept cannot be told".to_string());
    };
    let temp = dir.join(format!(".{name}.update"));
    let previous = dir.join(format!("{name}.previous"));
    let done = fetch(asset, &temp, running, progress).and_then(|()| swap(running, target, &temp, &previous));
    if done.is_err() {
        let _ = std::fs::remove_file(&temp);
    }
    done.map(|()| Installed { file: target.to_path_buf(), previous, version: release.number() })
}

/// The file fetched to `temp`, and checked: all of it came, it is the file GitHub says it published, and it is
/// a program of the right kind.
fn fetch(asset: &Asset, temp: &Path, running: &Running, progress: &dyn Fn(u64, u64)) -> Result<(), String> {
    let cannot_write = |e: std::io::Error| format!("BiCAM cannot write beside itself, in {} ({})", temp.parent().map(|d| d.display().to_string()).unwrap_or_default(), e.kind());
    let mut file = std::fs::File::create(temp).map_err(cannot_write)?;
    let answer = agent().get(&asset.url).call().map_err(|e| match e {
        ureq::Error::Status(code, _) => format!("GitHub answered with error {code} for the file"),
        ureq::Error::Transport(t) => format!("the file could not be fetched ({})", reason(&t)),
    })?;
    let mut from = answer.into_reader();
    let mut sum = ring::digest::Context::new(&ring::digest::SHA256);
    let mut buf = vec![0u8; 64 * 1024];
    let mut head: Vec<u8> = Vec::new();
    let mut got = 0u64;
    loop {
        let n = from.read(&mut buf).map_err(|_| "the connection was lost while the file was being fetched".to_string())?;
        if n == 0 {
            break;
        }
        got += n as u64;
        if got > asset.size {
            return Err("the file is bigger than GitHub says it is: not kept".to_string());
        }
        if head.len() < 4 {
            head.extend_from_slice(&buf[..n.min(4 - head.len())]);
        }
        sum.update(&buf[..n]);
        file.write_all(&buf[..n]).map_err(cannot_write)?;
        progress(got, asset.size);
    }
    file.sync_all().map_err(cannot_write)?;
    drop(file);
    if got != asset.size {
        return Err(format!("only {got} of the file's {} bytes arrived: not kept", asset.size));
    }
    if let Some(want) = &asset.sha256 {
        let have: String = sum.finish().as_ref().iter().map(|b| format!("{b:02x}")).collect();
        if !have.eq_ignore_ascii_case(want) {
            return Err("the file is not the one GitHub says it published (its checksum is wrong): not kept".to_string());
        }
    }
    if !running.begins_right(&head) {
        return Err("the file is not a program of the kind this copy of BiCAM is: not kept".to_string());
    }
    Ok(())
}

/// The fetched file given the running one's name, and the running one kept as `previous`.
fn swap(running: &Running, target: &Path, temp: &Path, previous: &Path) -> Result<(), String> {
    let cannot = |what: &str, e: std::io::Error| format!("the new version was fetched but could not be put in place ({what}: {})", e.kind());
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        // (it may be run by whoever could run the one it replaces)
        let mode = std::fs::metadata(target).map(|m| m.permissions().mode()).unwrap_or(0o755) | 0o100;
        std::fs::set_permissions(temp, std::fs::Permissions::from_mode(mode)).map_err(|e| cannot("making it a program", e))?;
    }
    let _ = std::fs::remove_file(previous);
    match running {
        // (a program file that is running may be given another name, but not written over: it is moved aside,
        // and the new one given its name)
        Running::WindowsExe(_) => {
            std::fs::rename(target, previous).map_err(|e| cannot("moving the running one aside", e))?;
            if let Err(e) = std::fs::rename(temp, target) {
                let _ = std::fs::rename(previous, target);
                return Err(cannot("naming the new one", e));
            }
        }
        // (the running AppImage goes on from the file it was started from, which keeps its other name; the new
        // one takes its place in one step, so that there is never a moment with no program there)
        _ => {
            if std::fs::hard_link(target, previous).is_err() {
                let _ = std::fs::copy(target, previous);
            }
            std::fs::rename(temp, target).map_err(|e| cannot("naming the new one", e))?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{BufRead, BufReader};
    use std::net::TcpListener;
    use std::sync::atomic::{AtomicU64, Ordering};

    /// A server on this computer that stands in for GitHub: it answers each path it was given with what was
    /// given for it, and anything else with 404. Gives back the address it listens at.
    fn serve(routes: Vec<(&'static str, Vec<u8>)>) -> String {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let at = format!("http://{}", listener.local_addr().unwrap());
        std::thread::spawn(move || {
            for stream in listener.incoming() {
                let Ok(mut stream) = stream else { continue };
                let mut reader = BufReader::new(stream.try_clone().unwrap());
                let mut first = String::new();
                let _ = reader.read_line(&mut first);
                loop {
                    let mut line = String::new();
                    if reader.read_line(&mut line).unwrap_or(0) == 0 || line == "\r\n" {
                        break;
                    }
                }
                let path = first.split(' ').nth(1).unwrap_or("");
                match routes.iter().find(|(p, _)| *p == path) {
                    Some((_, body)) => {
                        let _ = stream.write_all(format!("HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n", body.len()).as_bytes());
                        let _ = stream.write_all(body);
                    }
                    None => {
                        let _ = stream.write_all(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
                    }
                }
            }
        });
        at
    }

    fn source(at: &str) -> Source {
        Source { latest: format!("{at}/latest"), files: format!("{at}/files/"), page: format!("{at}/releases") }
    }

    fn sha(bytes: &[u8]) -> String {
        ring::digest::digest(&ring::digest::SHA256, bytes).as_ref().iter().map(|b| format!("{b:02x}")).collect()
    }

    /// GitHub's answer for a release with these files: each a name, its address, its size and its checksum.
    fn answer(tag: &str, page: &str, files: &[(&str, String, usize, Option<String>)]) -> Vec<u8> {
        let assets: Vec<serde_json::Value> = files.iter().map(|(name, url, size, sum)| serde_json::json!({ "name": name, "browser_download_url": url, "size": size, "digest": sum.as_ref().map(|s| format!("sha256:{s}")) })).collect();
        serde_json::json!({ "tag_name": tag, "name": format!("BiCAM {tag}"), "body": "What is new:\r\n- a thing", "html_url": page, "published_at": "2026-12-15T10:00:00Z", "assets": assets }).to_string().into_bytes()
    }

    /// A folder of this test's own, empty.
    fn folder(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("bicam-update-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn version_numbers_are_read_and_put_in_order() {
        assert_eq!(version("v0.2.0"), Some([0, 2, 0]));
        assert_eq!(version("0.10"), Some([0, 10, 0]));
        assert_eq!(version(" V1.4.2-rc1 "), Some([1, 4, 2]));
        assert_eq!(version("3"), Some([3, 0, 0]));
        for not in ["", "v", "latest", "1.2.3.4", "1..2", "0.x"] {
            assert_eq!(version(not), None, "{not}");
        }
        // (by number, not by letter: 0.10 comes after 0.9)
        assert!(newer("0.10.0", "0.9.5") && newer("v1.0.0", "0.99.99") && newer("0.1.1", "v0.1.0"));
        assert!(!newer("0.1.0", "0.1.0") && !newer("0.1.0", "0.2.0") && !newer("nonsense", "0.1.0") && !newer("0.2.0", ""));
        assert_eq!(version(VERSION).map(|_| ()), Some(()), "this copy's own version is one");
    }

    #[test]
    fn a_release_is_read_and_only_what_is_bicam_s_own_is_taken_from_it() {
        let src = Source::github();
        let good = "https://github.com/dylanroth3/BiCAM/releases/download/v0.2.0/BiCAM-0.2.0-x86_64.AppImage";
        let sum = "A".repeat(64);
        let json = String::from_utf8(answer("v0.2.0", "https://github.com/dylanroth3/BiCAM/releases/tag/v0.2.0", &[
            ("BiCAM-0.2.0-x86_64.AppImage", good.to_string(), 8_000_000, Some(sum.clone())),
            ("bicam-0.2.0-windows-x86_64.exe", "https://github.com/dylanroth3/BiCAM/releases/download/v0.2.0/bicam-0.2.0-windows-x86_64.exe".to_string(), 15_000_000, None),
            ("BiCAM-0.2.0-windows-x86_64.zip", "https://github.com/dylanroth3/BiCAM/releases/download/v0.2.0/BiCAM-0.2.0-windows-x86_64.zip".to_string(), 6_000_000, Some("short".to_string())),
        ])).unwrap();
        let r = read(&json, &src).unwrap();
        assert_eq!((r.tag.as_str(), r.version, r.number().as_str(), r.when.as_str()), ("v0.2.0", [0, 2, 0], "0.2.0", "2026-12-15"));
        assert_eq!(r.notes, "What is new:\n- a thing");
        assert_eq!(r.page, "https://github.com/dylanroth3/BiCAM/releases/tag/v0.2.0");
        assert_eq!(r.assets.len(), 3);
        // (a checksum is kept in small letters; one that is not a SHA-256 is not kept at all)
        assert_eq!(r.assets[0].sha256, Some("a".repeat(64)));
        assert_eq!((r.assets[1].sha256.clone(), r.assets[2].sha256.clone()), (None, None));
        // ---- each kind of program finds its own file, and the zip is nobody's ----
        assert_eq!(Running::AppImage("/x/bicam.appimage".into()).asset(&r).map(|a| a.name.as_str()), Some("BiCAM-0.2.0-x86_64.AppImage"));
        assert_eq!(Running::WindowsExe("C:/x/bicam.exe".into()).asset(&r).map(|a| a.name.as_str()), Some("bicam-0.2.0-windows-x86_64.exe"));
        assert_eq!(Running::Other.asset(&r), None);
        // ---- a page that is not BiCAM's own is not taken: the page of releases stands in for it ----
        let elsewhere = String::from_utf8(answer("v0.2.0", "https://example.com/get-bicam", &[])).unwrap();
        assert_eq!(read(&elsewhere, &src).unwrap().page, "https://github.com/dylanroth3/BiCAM/releases/latest");
        // ---- what is not a release ----
        assert!(read("not json", &src).is_err());
        assert!(read(&String::from_utf8(answer("nightly", "", &[])).unwrap(), &src).unwrap_err().contains("not a version number"));
        // (notes of any length are cut short)
        let long = serde_json::json!({ "tag_name": "v1.0.0", "body": "x".repeat(9000) }).to_string();
        assert!(read(&long, &src).unwrap().notes.chars().count() < 4010);
    }

    #[test]
    fn asking_says_how_the_newest_release_stands_to_this_copy() {
        let at = serve(vec![("/latest", answer("v0.3.0", "", &[]))]);
        let src = source(&at);
        assert!(matches!(check(&src, "0.2.9"), Ok(Found::Newer(r)) if r.tag == "v0.3.0"));
        assert!(matches!(check(&src, "0.3.0"), Ok(Found::Latest(r)) if r.tag == "v0.3.0"));
        // (a copy built ahead of the newest release is not offered an older one)
        assert!(matches!(check(&src, "0.4.0"), Ok(Found::Latest(_))));
        assert!(check(&src, "not a version").is_err());
        // ---- nothing released yet: GitHub answers 404 ----
        let none = serve(vec![]);
        assert_eq!(check(&source(&none), "0.1.0"), Ok(Found::Nothing));
        // ---- an answer that is not a release, and no answer at all ----
        let odd = serve(vec![("/latest", b"<html>sign in</html>".to_vec())]);
        assert_eq!(check(&source(&odd), "0.1.0"), Err("GitHub's answer could not be read".to_string()));
        // (a port nothing listens at)
        let closed = { let l = TcpListener::bind("127.0.0.1:0").unwrap(); format!("http://{}", l.local_addr().unwrap()) };
        assert!(check(&source(&closed), "0.1.0").unwrap_err().starts_with("GitHub could not be reached"));
    }

    #[test]
    fn a_newer_version_is_fetched_checked_and_put_in_place() {
        let new_image: Vec<u8> = [b"\x7fELF".to_vec(), vec![7u8; 200_000]].concat();
        let new_exe: Vec<u8> = [b"MZ".to_vec(), vec![9u8; 150_000]].concat();
        let at = serve(vec![("/files/v0.2.0/BiCAM-0.2.0-x86_64.AppImage", new_image.clone()), ("/files/v0.2.0/bicam-0.2.0-windows-x86_64.exe", new_exe.clone()), ("/elsewhere/BiCAM-0.2.0-x86_64.AppImage", new_image.clone())]);
        let src = source(&at);
        let release = |files: &[(&str, String, usize, Option<String>)]| read(&String::from_utf8(answer("v0.2.0", "", files)).unwrap(), &src).unwrap();
        let image_at = format!("{at}/files/v0.2.0/BiCAM-0.2.0-x86_64.AppImage");
        let exe_at = format!("{at}/files/v0.2.0/bicam-0.2.0-windows-x86_64.exe");
        let whole = release(&[("BiCAM-0.2.0-x86_64.AppImage", image_at.clone(), new_image.len(), Some(sha(&new_image))), ("bicam-0.2.0-windows-x86_64.exe", exe_at.clone(), new_exe.len(), Some(sha(&new_exe)))]);

        // ---- an AppImage: the new one has its name, the old one is kept beside it, and it can be run ----
        let dir = folder("appimage");
        let target = dir.join("bicam.appimage");
        std::fs::write(&target, b"the old one").unwrap();
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&target, std::fs::Permissions::from_mode(0o755)).unwrap();
        }
        let told = AtomicU64::new(0);
        let done = install(&src, &whole, &Running::AppImage(target.clone()), &|got, of| {
            assert!(got <= of && of == new_image.len() as u64);
            told.store(got, Ordering::Relaxed);
        }).unwrap();
        assert_eq!(done, Installed { file: target.clone(), previous: dir.join("bicam.appimage.previous"), version: "0.2.0".to_string() });
        assert_eq!(std::fs::read(&target).unwrap(), new_image);
        assert_eq!(std::fs::read(&done.previous).unwrap(), b"the old one");
        assert_eq!(told.load(Ordering::Relaxed), new_image.len() as u64, "the last word on progress is all of it");
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            assert_eq!(std::fs::metadata(&target).unwrap().permissions().mode() & 0o777, 0o755);
        }
        let left: Vec<String> = std::fs::read_dir(&dir).unwrap().map(|e| e.unwrap().file_name().to_string_lossy().to_string()).collect();
        assert_eq!(left.len(), 2, "nothing else is left behind: {left:?}");
        // (again, over the one just put in place: the version before is now that one)
        std::fs::write(&target, b"the middle one").unwrap();
        install(&src, &whole, &Running::AppImage(target.clone()), &|_, _| {}).unwrap();
        assert_eq!(std::fs::read(&done.previous).unwrap(), b"the middle one");

        // ---- the Windows program: the same, by moving the running one aside ----
        let dir = folder("exe");
        let target = dir.join("bicam.exe");
        std::fs::write(&target, b"the old exe").unwrap();
        let done = install(&src, &whole, &Running::WindowsExe(target.clone()), &|_, _| {}).unwrap();
        assert_eq!(std::fs::read(&target).unwrap(), new_exe);
        assert_eq!(std::fs::read(&done.previous).unwrap(), b"the old exe");
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 2);

        // ---- whatever is wrong with the file, the running one is left as it was and nothing is left behind ----
        let dir = folder("refused");
        let target = dir.join("bicam.appimage");
        let untouched = |why: &str| {
            assert_eq!(std::fs::read(&target).unwrap(), b"the old one", "{why}");
            assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1, "{why}");
        };
        std::fs::write(&target, b"the old one").unwrap();
        let mine = Running::AppImage(target.clone());
        let image = |url: &str, size: usize, sum: Option<String>| release(&[("BiCAM-0.2.0-x86_64.AppImage", url.to_string(), size, sum)]);
        // (not the file that was published)
        let e = install(&src, &image(&image_at, new_image.len(), Some(sha(b"another file"))), &mine, &|_, _| {}).unwrap_err();
        assert!(e.contains("checksum is wrong"), "{e}");
        untouched("a wrong checksum");
        // (more of it than was said, and less)
        let e = install(&src, &image(&image_at, new_image.len() - 10, None), &mine, &|_, _| {}).unwrap_err();
        assert!(e.contains("bigger than GitHub says"), "{e}");
        untouched("too long");
        let e = install(&src, &image(&image_at, new_image.len() + 10, None), &mine, &|_, _| {}).unwrap_err();
        assert!(e.contains("bytes arrived"), "{e}");
        untouched("cut short");
        // (a Windows program offered to an AppImage)
        let e = install(&src, &image(&exe_at, new_exe.len(), Some(sha(&new_exe))), &mine, &|_, _| {}).unwrap_err();
        assert!(e.contains("not a program of the kind"), "{e}");
        untouched("the wrong kind");
        // (a file that is not on the release page is not asked for at all)
        let e = install(&src, &image(&format!("{at}/elsewhere/BiCAM-0.2.0-x86_64.AppImage"), new_image.len(), Some(sha(&new_image))), &mine, &|_, _| {}).unwrap_err();
        assert!(e.contains("not on BiCAM's own release page"), "{e}");
        untouched("from elsewhere");
        // (one that is not there, one of no size, one for another kind of program, and a copy that cannot be replaced)
        assert!(install(&src, &image(&format!("{at}/files/v0.2.0/gone-x86_64.AppImage"), 10, None), &mine, &|_, _| {}).unwrap_err().contains("error 404"));
        untouched("not there");
        assert!(install(&src, &image(&image_at, 0, None), &mine, &|_, _| {}).unwrap_err().contains("0 bytes"));
        assert!(install(&src, &release(&[("bicam-0.2.0-windows-x86_64.exe", exe_at.clone(), new_exe.len(), None)]), &mine, &|_, _| {}).unwrap_err().contains("no file for this kind"));
        assert!(install(&src, &whole, &Running::Other, &|_, _| {}).is_err());
        untouched("nothing to fetch");
        // (a folder that cannot be written in)
        let nowhere = Running::AppImage(dir.join("not-a-folder").join("bicam.appimage"));
        assert!(install(&src, &whole, &nowhere, &|_, _| {}).unwrap_err().contains("cannot write beside itself"));
        for d in ["appimage", "exe", "refused"] {
            let _ = std::fs::remove_dir_all(folder(d));
        }
    }

    #[test]
    fn a_copy_that_is_not_an_appimage_does_not_replace_anything() {
        // (the tests are run from the build folder, not from an AppImage: whatever APPIMAGE says)
        if cfg!(target_os = "linux") {
            assert_eq!(running(), Running::Other);
            assert!(Running::Other.why_not().is_some_and(|w| w.contains("AppImage")));
        }
        assert_eq!(Running::AppImage("/x".into()).why_not(), None);
        assert_eq!(Running::Other.file(), None);
    }
}
