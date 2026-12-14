//! Work kept against a crash.
//!
//! While BiCAM runs, each program with changes that were never saved is written, every so often, to a folder of
//! BiCAM's own: never over the file the program came from. A session that ends as it should clears its folder
//! away. One that does not (a crash, the power going, the desktop killing it) leaves its folder behind, and the
//! next session to start finds it and offers what is in it.
//!
//! Each session has a folder to itself under the store's root, and holds a lock on a file in it for as long as
//! it runs. The system lets go of that lock when the session ends, however it ends: so a folder whose lock can
//! be taken belongs to no running session, and two copies of BiCAM running side by side leave each other's
//! folders alone. A session that finds such a folder keeps the lock, so that a third does not offer the same work.

use crate::cam::Job;
use serde::{Deserialize, Serialize};
use std::fs::File;
use std::io;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, mpsc};

/// The file in each session's folder that the session holds a lock on.
const LOCK: &str = "lock";

/// A program as it stood when it was kept, with its CAM job if it is posted from one.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Kept {
    /// What its tab was called.
    pub name: String,
    /// The file it was opened from or last saved to, if it has one.
    pub path: Option<PathBuf>,
    pub text: String,
    /// The file has Windows line ends, which saving puts back.
    pub crlf: bool,
    /// The text has changes that were never saved.
    pub text_changed: bool,
    /// The CAM job the program is posted from.
    pub job: Option<Job>,
    /// When it was kept: seconds since the start of 1970.
    pub when: u64,
}

impl Kept {
    /// What there is of it, in a few words: for the list of what was recovered.
    pub fn what(&self) -> String {
        let lines = self.text.lines().count();
        let program = format!("{} line{}", lines, if lines == 1 { "" } else { "s" });
        match &self.job {
            Some(job) => {
                let n = job.turn.as_ref().map_or(job.ops.len(), |t| t.ops.len());
                format!("CAM job with {} toolpath{}, and its program of {}", n, if n == 1 { "" } else { "s" }, program)
            }
            None => format!("program of {}", program),
        }
    }
}

/// Something a session that ended without warning left behind.
#[derive(Debug, Clone, PartialEq)]
pub struct Found {
    /// The file it is kept in.
    pub file: PathBuf,
    pub kept: Kept,
}

/// What is asked of the store, in the order it is to be done.
enum Cmd {
    Keep(PathBuf, Box<Kept>),
    Move(PathBuf, PathBuf),
    Remove(PathBuf),
}

/// The folder work is kept in, and this session's place in it.
pub struct Store {
    own: PathBuf,
    /// Held for as long as the session runs.
    _lock: File,
    /// The folders of sessions that ended without clearing up, with their locks.
    left: Vec<(PathBuf, File)>,
    /// Where what is to be done is sent, when it is done on a thread of its own.
    tx: Option<mpsc::Sender<Cmd>>,
    worker: Option<std::thread::JoinHandle<()>>,
    /// What went wrong the last time something was kept.
    fault: Arc<Mutex<Option<String>>>,
}

impl Store {
    /// A place for this session under `root`, which is made if it is not there. With `background`, files are
    /// written on a thread of their own, in the order asked, so that a big job does not hold the window up;
    /// without, each is written before the call returns.
    pub fn open(root: &Path, background: bool) -> io::Result<Self> {
        std::fs::create_dir_all(root)?;
        let stamp = now() * 1000 + u64::from(std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.subsec_millis()));
        let mut n = 0;
        let own = loop {
            let dir = root.join(format!("{}-{}-{}", stamp, std::process::id(), n));
            match std::fs::create_dir(&dir) {
                Ok(()) => break dir,
                Err(e) if e.kind() == io::ErrorKind::AlreadyExists && n < 1000 => n += 1,
                Err(e) => return Err(e),
            }
        };
        let lock = File::create(own.join(LOCK))?;
        lock.try_lock().map_err(|e| io::Error::other(e.to_string()))?;
        let mut left = Vec::new();
        for dir in std::fs::read_dir(root)?.flatten().map(|e| e.path()).filter(|p| p.is_dir() && *p != own) {
            if let Some(lock) = ended(&dir) {
                left.push((dir, lock));
            }
        }
        left.sort_by(|a, b| a.0.cmp(&b.0));
        let fault = Arc::new(Mutex::new(None));
        let (tx, worker) = if background {
            let (tx, rx) = mpsc::channel::<Cmd>();
            let (own, fault) = (own.clone(), fault.clone());
            let worker = std::thread::Builder::new().name("recover".into()).spawn(move || {
                for cmd in rx {
                    run(cmd, &own, &fault);
                }
            })?;
            (Some(tx), Some(worker))
        } else {
            (None, None)
        };
        Ok(Self { own, _lock: lock, left, tx, worker, fault })
    }

    fn ask(&self, cmd: Cmd) {
        match &self.tx {
            Some(tx) => {
                let _ = tx.send(cmd);
            }
            None => run(cmd, &self.own, &self.fault),
        }
    }

    fn file(&self, id: u64) -> PathBuf {
        self.own.join(format!("{id}.json"))
    }

    /// Keep a program under a number of this session's own, in place of what was kept under it before.
    pub fn keep(&self, id: u64, kept: Kept) {
        self.ask(Cmd::Keep(self.file(id), Box::new(kept)));
    }

    /// Let go of what is kept under this number: it has been saved, or closed.
    pub fn forget(&self, id: u64) {
        self.ask(Cmd::Remove(self.file(id)));
    }

    /// What sessions that ended without warning left behind, the latest first. Folders with nothing in them
    /// are cleared away.
    pub fn left_behind(&self) -> Vec<Found> {
        let mut out = Vec::new();
        for (dir, _) in &self.left {
            let mut any = false;
            for file in std::fs::read_dir(dir).into_iter().flatten().flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "json")) {
                any = true;
                if let Some(kept) = std::fs::read(&file).ok().and_then(|bytes| serde_json::from_slice::<Kept>(&bytes).ok()) {
                    out.push(Found { file, kept });
                }
            }
            if !any {
                tidy(dir);
            }
        }
        out.sort_by(|a, b| b.kept.when.cmp(&a.kept.when).then_with(|| a.file.cmp(&b.file)));
        out
    }

    /// Take over something that was left behind: it is kept under a number of this session's own from now on.
    pub fn adopt(&self, found: &Found, id: u64) {
        self.ask(Cmd::Move(found.file.clone(), self.file(id)));
    }

    /// Throw away something that was left behind.
    pub fn discard(&self, found: &Found) {
        self.ask(Cmd::Remove(found.file.clone()));
    }

    /// What went wrong the last time something was kept, if anything has since this was last asked.
    pub fn fault(&self) -> Option<String> {
        self.fault.lock().ok().and_then(|mut f| f.take())
    }

    /// The session is ending as it should: everything asked for is finished, and its folder is cleared away.
    /// What other sessions left behind, and was not taken over or thrown away, stays for the next session.
    pub fn close(mut self) {
        self.tx = None;
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
        let _ = std::fs::remove_dir_all(&self.own);
    }
}

/// Whether the session this folder belongs to has ended: its lock, if so.
fn ended(dir: &Path) -> Option<File> {
    let path = dir.join(LOCK);
    let lock = match File::open(&path) {
        Ok(f) => f,
        Err(_) => {
            // (no lock yet: a session that is just starting, unless the folder has been there a while)
            let age = std::fs::metadata(dir).and_then(|m| m.modified()).ok().and_then(|t| t.elapsed().ok()).map_or(0, |d| d.as_secs());
            if age < 60 {
                return None;
            }
            File::create(&path).ok()?
        }
    };
    lock.try_lock().ok().map(|()| lock)
}

/// Does one thing asked of the store.
fn run(cmd: Cmd, own: &Path, fault: &Mutex<Option<String>>) {
    let done = match &cmd {
        Cmd::Keep(file, kept) => write(file, kept),
        Cmd::Move(from, to) => std::fs::rename(from, to),
        Cmd::Remove(file) => match std::fs::remove_file(file) {
            Err(e) if e.kind() != io::ErrorKind::NotFound => Err(e),
            _ => Ok(()),
        },
    };
    match (&cmd, done) {
        (Cmd::Keep(file, _), Err(e)) => {
            if let Ok(mut f) = fault.lock() {
                *f = Some(format!("{}: {}", file.display(), e));
            }
        }
        (Cmd::Move(from, _) | Cmd::Remove(from), _) => {
            // (the last thing taken out of a folder that was left behind: the folder goes too)
            if let Some(dir) = from.parent().filter(|d| *d != own) {
                let empty = std::fs::read_dir(dir).is_ok_and(|all| !all.flatten().any(|e| e.path().extension().is_some_and(|x| x == "json")));
                if empty {
                    tidy(dir);
                }
            }
        }
        _ => {}
    }
}

/// Writes a kept program to its file: to another beside it first, which then takes its place, so that the
/// file is never half written.
fn write(file: &Path, kept: &Kept) -> io::Result<()> {
    let tmp = file.with_extension("tmp");
    std::fs::write(&tmp, serde_json::to_vec(kept).map_err(io::Error::other)?)?;
    std::fs::rename(&tmp, file)
}

/// Clears away a folder that has nothing left in it worth keeping.
fn tidy(dir: &Path) {
    for file in std::fs::read_dir(dir).into_iter().flatten().flatten().map(|e| e.path()) {
        if file.extension().is_none_or(|e| e != "json") {
            let _ = std::fs::remove_file(file);
        }
    }
    let _ = std::fs::remove_dir(dir);
}

/// Now, in seconds since the start of 1970.
pub fn now() -> u64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs())
}

/// How long ago something was, in words.
pub fn ago(when: u64, now: u64) -> String {
    let s = now.saturating_sub(when);
    let some = |n: u64, what: &str| format!("{} {}{} ago", n, what, if n == 1 { "" } else { "s" });
    match s {
        0..60 => "less than a minute ago".to_string(),
        60..3600 => some(s / 60, "minute"),
        3600..86400 => some(s / 3600, "hour"),
        _ => some(s / 86400, "day"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An empty folder of the test's own, under the build's.
    fn root(name: &str) -> PathBuf {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("target").join("recover-tests").join(name);
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn program(name: &str, text: &str) -> Kept {
        Kept { name: name.into(), path: Some(PathBuf::from("/parts").join(name)), text: text.into(), text_changed: true, when: 1000, ..Default::default() }
    }

    fn folders(root: &Path) -> usize {
        std::fs::read_dir(root).unwrap().flatten().filter(|e| e.path().is_dir()).count()
    }

    #[test]
    fn a_session_that_ends_as_it_should_leaves_nothing() {
        let root = root("clean");
        let a = Store::open(&root, false).unwrap();
        a.keep(1, program("plate.nc", "G0 X1\n"));
        a.keep(2, program("pin.nc", "G0 Z1\n"));
        assert_eq!(folders(&root), 1);
        a.close();
        assert_eq!(folders(&root), 0);
        let b = Store::open(&root, false).unwrap();
        assert!(b.left_behind().is_empty());
        b.close();
    }

    #[test]
    fn what_a_crash_leaves_is_found_by_the_next_session_and_by_no_running_one() {
        let root = root("crash");
        let a = Store::open(&root, false).unwrap();
        let mut plate = program("plate.nc", "G0 X1\nG1 X2 F100\n");
        plate.job = Some(Job { name: "plate".into(), ..Default::default() });
        plate.when = 2000;
        a.keep(1, plate.clone());
        a.keep(2, program("pin.nc", "G0 Z1\n"));
        a.keep(2, program("pin.nc", "G0 Z2\n"));
        a.keep(3, program("gone.nc", "M30\n"));
        a.forget(3);
        // (another copy of BiCAM running beside it: the first is alive, and its work is its own)
        let b = Store::open(&root, false).unwrap();
        assert!(b.left_behind().is_empty());
        b.close();
        // the first ends without clearing up
        drop(a);
        let c = Store::open(&root, false).unwrap();
        let found = c.left_behind();
        assert_eq!(found.iter().map(|f| f.kept.name.as_str()).collect::<Vec<_>>(), ["plate.nc", "pin.nc"], "the latest first");
        assert_eq!(found[0].kept, plate);
        assert_eq!(found[1].kept.text, "G0 Z2\n");
        // (a session that starts while this one has yet to answer is not offered the same work)
        let d = Store::open(&root, false).unwrap();
        assert!(d.left_behind().is_empty());
        d.close();
        // one is taken over and one thrown away: the folder that was left goes with the last of them
        c.adopt(&found[0], 7);
        assert_eq!(folders(&root), 2);
        assert_eq!(c.left_behind().len(), 1);
        c.discard(&found[1]);
        assert_eq!(folders(&root), 1);
        assert!(c.left_behind().is_empty());
        // what was taken over is this session's now: left behind in its turn if it too ends without warning
        drop(c);
        let e = Store::open(&root, false).unwrap();
        let found = e.left_behind();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].kept, plate);
        e.discard(&found[0]);
        e.close();
        assert_eq!(folders(&root), 0);
    }

    #[test]
    fn what_is_left_and_not_answered_is_offered_again() {
        let root = root("later");
        let a = Store::open(&root, false).unwrap();
        a.keep(1, program("plate.nc", "G0 X1\n"));
        drop(a);
        let b = Store::open(&root, false).unwrap();
        assert_eq!(b.left_behind().len(), 1);
        b.close();
        let c = Store::open(&root, false).unwrap();
        assert_eq!(c.left_behind().len(), 1);
        c.close();
    }

    #[test]
    fn files_are_written_in_the_order_asked_on_a_thread_of_their_own() {
        let root = root("thread");
        let a = Store::open(&root, true).unwrap();
        for k in 0..50 {
            a.keep(1, program("plate.nc", &format!("G0 X{k}\n")));
        }
        a.keep(2, program("pin.nc", "M30\n"));
        a.forget(2);
        let own = a.own.clone();
        // (closing waits for the writing to be done; the folder is looked at just before it goes)
        let mut a = a;
        a.tx = None;
        a.worker.take().unwrap().join().unwrap();
        let kept: Kept = serde_json::from_slice(&std::fs::read(own.join("1.json")).unwrap()).unwrap();
        assert_eq!(kept.text, "G0 X49\n");
        assert!(!own.join("2.json").exists() && !own.join("1.tmp").exists());
        assert!(a.fault().is_none());
        a.close();
        assert_eq!(folders(&root), 0);
    }

    #[test]
    fn how_long_ago() {
        assert_eq!(ago(1000, 1030), "less than a minute ago");
        assert_eq!(ago(1000, 1060), "1 minute ago");
        assert_eq!(ago(1000, 1000 + 45 * 60), "45 minutes ago");
        assert_eq!(ago(1000, 1000 + 3600), "1 hour ago");
        assert_eq!(ago(1000, 1000 + 3 * 86400 + 5), "3 days ago");
        assert_eq!(ago(2000, 1000), "less than a minute ago");
    }

    #[test]
    fn what_was_kept_in_a_few_words() {
        assert_eq!(program("a.nc", "G0 X1\n").what(), "program of 1 line");
        let mut k = program("a.nc", "G0 X1\nM30\n");
        k.job = Some(Job::default());
        assert!(k.what().starts_with("CAM job with ") && k.what().ends_with("and its program of 2 lines"), "{}", k.what());
    }
}
