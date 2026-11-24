//! Streaming a program to a machine over a serial port.
//!
//! A worker thread owns the port. The UI talks to it through [`Sender`] and
//! reads progress from a shared [`Status`]. Nothing here depends on the GUI.

use crate::gcode::parse::{parse_line, TokenKind};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::sync::mpsc::{self, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Protocol {
    /// One line at a time, wait for `ok`. Real-time `!` `~` and Ctrl-X.
    Grbl,
    /// One line at a time, wait for `ok`.
    Marlin,
    /// Plain file transfer for RS-232 controls (Fanuc, Haas, ...): the control
    /// must be waiting in its receive / read mode. Paced by flow control only.
    Raw,
}

impl Protocol {
    pub const ALL: [Protocol; 3] = [Protocol::Grbl, Protocol::Marlin, Protocol::Raw];

    pub fn name(self) -> &'static str {
        match self {
            Protocol::Grbl => "Grbl (wait for ok)",
            Protocol::Marlin => "Marlin (wait for ok)",
            Protocol::Raw => "RS-232 file transfer (Fanuc / Haas)",
        }
    }

    fn acked(self) -> bool {
        self != Protocol::Raw
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Parity {
    None,
    Even,
    Odd,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Flow {
    None,
    /// XON / XOFF
    Software,
    /// RTS / CTS
    Hardware,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PortConfig {
    pub path: String,
    pub baud: u32,
    pub data_bits: u8,
    pub parity: Parity,
    pub stop_bits: u8,
    pub flow: Flow,
    pub protocol: Protocol,
}

impl Default for PortConfig {
    fn default() -> Self {
        Self {
            path: String::new(),
            baud: 115_200,
            data_bits: 8,
            parity: Parity::None,
            stop_bits: 1,
            flow: Flow::None,
            protocol: Protocol::Grbl,
        }
    }
}

impl PortConfig {
    /// Usual settings for a protocol; the port path is kept.
    pub fn preset(&mut self, protocol: Protocol) {
        self.protocol = protocol;
        match protocol {
            Protocol::Grbl | Protocol::Marlin => {
                self.baud = 115_200;
                self.data_bits = 8;
                self.parity = Parity::None;
                self.stop_bits = 1;
                self.flow = Flow::None;
            }
            Protocol::Raw => {
                self.baud = 9600;
                self.data_bits = 7;
                self.parity = Parity::Even;
                self.stop_bits = 2;
                self.flow = Flow::Software;
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    Idle,
    Sending,
    Paused,
    /// Capturing a program the machine is sending to us.
    Receiving,
    Done,
    Stopped,
    /// The link failed or the machine raised an alarm.
    Failed,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogKind {
    Sent,
    Received,
    Info,
    Error,
}

#[derive(Debug, Clone)]
pub struct Status {
    pub connected: bool,
    pub state: State,
    pub total: usize,
    pub sent: usize,
    /// Lines the machine has confirmed (equals `sent` for raw transfers).
    pub acked: usize,
    /// Source line of the block most recently sent.
    pub current_line: Option<usize>,
    pub error: Option<String>,
    pub elapsed: f64,
    /// Bytes captured so far while receiving.
    pub received_bytes: usize,
    /// A finished capture, waiting to be collected with [`Sender::take_received`].
    pub received: Option<String>,
    pub log: VecDeque<(LogKind, String)>,
}

impl Status {
    fn new() -> Self {
        Self {
            connected: true,
            state: State::Idle,
            total: 0,
            sent: 0,
            acked: 0,
            current_line: None,
            error: None,
            elapsed: 0.0,
            received_bytes: 0,
            received: None,
            log: VecDeque::new(),
        }
    }

    pub fn busy(&self) -> bool {
        matches!(self.state, State::Sending | State::Paused | State::Receiving)
    }
}

/// Turn program text into the blocks to transmit, each with its source line.
///
/// Acknowledged protocols get comments, `%` and blank lines removed: small
/// controllers have short line buffers and each line costs a round trip.
/// Raw transfers are sent as written, because the control stores the file.
pub fn prepare(text: &str, protocol: Protocol) -> Vec<(usize, String)> {
    let mut out = Vec::new();
    for (i, raw) in text.split('\n').enumerate() {
        let raw = raw.trim_end_matches('\r');
        if protocol == Protocol::Raw {
            out.push((i, raw.to_string()));
            continue;
        }
        let line = parse_line(raw);
        let mut s = String::new();
        for t in &line.tokens {
            if matches!(t.kind, TokenKind::Comment | TokenKind::Percent) {
                continue;
            }
            s.push_str(&raw[t.start..t.end]);
        }
        let s = s.trim();
        // Grbl has no program numbers and rejects a bare O word
        let o_only = protocol == Protocol::Grbl && line.words.len() == 1 && line.words[0].letter == 'O';
        if !s.is_empty() && !o_only {
            out.push((i, s.to_string()));
        }
    }
    if protocol == Protocol::Raw {
        while matches!(out.last(), Some((_, l)) if l.is_empty()) {
            out.pop();
        }
    }
    out
}

/// Port name that connects to the built-in simulated machine instead of hardware.
pub const SIM_PORT: &str = "sim";

const SIM_PROGRAM: &str = "%
O0042 (SIMULATED MACHINE - SLOT)
N10 G21 G17 G90 G40 G49 G80
N20 T3 M6 (8MM SLOT DRILL)
N30 S6000 M3
N40 G54 G0 X15. Y10.
N50 G43 H3 Z10. M8
N60 G1 Z-3. F120.
N70 G1 X60. F500.
N80 G3 X60. Y30. I0. J10.
N90 G1 X15.
N100 G3 X15. Y10. I0. J-10.
N110 G0 Z50. M9
N120 M5
N130 M30
%";

/// A pretend controller for trying the sender without a machine. It answers
/// like Grbl (or Marlin): `ok` per line after a short delay, `error:20` for
/// codes Grbl does not know, and it honours feed hold, resume and reset.
struct SimLink {
    protocol: Protocol,
    line: Vec<u8>,
    replies: VecDeque<(Instant, Vec<u8>)>,
    busy_until: Instant,
    held: bool,
}

impl SimLink {
    fn new(protocol: Protocol) -> Self {
        let mut s = Self { protocol, line: Vec::new(), replies: VecDeque::new(), busy_until: Instant::now(), held: false };
        s.greet();
        s
    }

    fn greet(&mut self) {
        let hello: &[u8] = match self.protocol {
            Protocol::Grbl => b"\r\nGrbl 1.1h ['$' for help] (simulated)\r\n",
            Protocol::Marlin => b"start\r\necho:Marlin (simulated)\r\n",
            Protocol::Raw => b"",
        };
        self.reply(hello, Duration::ZERO);
    }

    fn reply(&mut self, bytes: &[u8], takes: Duration) {
        self.busy_until = self.busy_until.max(Instant::now()) + takes;
        if !bytes.is_empty() {
            self.replies.push_back((self.busy_until, bytes.to_vec()));
        }
    }

    fn exec(&mut self, text: &str) {
        use crate::gcode::parse::code_key;
        use crate::gcode::reference::{lookup, Dialect};
        if self.protocol == Protocol::Raw {
            return; // a control in receive mode just stores the file
        }
        if text == "$$" {
            return self.reply(b"$100=80.000\r\n$110=5000.000\r\n$120=500.000\r\nok\r\n", Duration::from_millis(20));
        }
        if text.eq_ignore_ascii_case("M114") {
            return self.reply(b"X:0.00 Y:0.00 Z:0.00 E:0.00\r\nok\r\n", Duration::from_millis(20));
        }
        let dialect = if self.protocol == Protocol::Grbl { Dialect::Grbl } else { Dialect::Marlin };
        let line = parse_line(text);
        let unknown = !line.errors.is_empty()
            || line
                .words
                .iter()
                .any(|w| matches!(w.letter, 'G' | 'M') && lookup(&code_key(w.letter, w.value), dialect).is_none());
        let answer: &[u8] = match (unknown, self.protocol) {
            (false, _) => b"ok\r\n",
            (true, Protocol::Grbl) => b"error:20\r\n",
            (true, _) => b"echo:Unknown command\r\nok\r\n",
        };
        // pretend each block takes a moment to run
        self.reply(answer, Duration::from_millis(60));
    }
}

impl Read for SimLink {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let ready = !self.held && matches!(self.replies.front(), Some((t, _)) if *t <= Instant::now());
        if !ready {
            std::thread::sleep(Duration::from_millis(5));
            return Err(io::ErrorKind::TimedOut.into());
        }
        let (_, bytes) = self.replies.front_mut().unwrap();
        let n = bytes.len().min(buf.len());
        buf[..n].copy_from_slice(&bytes[..n]);
        bytes.drain(..n);
        if bytes.is_empty() {
            self.replies.pop_front();
        }
        Ok(n)
    }
}

impl Write for SimLink {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        for b in buf {
            match *b {
                b'!' if self.protocol == Protocol::Grbl => self.held = true,
                b'~' if self.protocol == Protocol::Grbl => self.held = false,
                0x18 if self.protocol == Protocol::Grbl => {
                    self.replies.clear();
                    self.line.clear();
                    self.held = false;
                    self.busy_until = Instant::now();
                    self.greet();
                }
                b'?' if self.protocol == Protocol::Grbl => {
                    let state: &[u8] = if self.held { b"<Hold|MPos:0.000,0.000,0.000>\r\n" } else { b"<Idle|MPos:0.000,0.000,0.000>\r\n" };
                    self.replies.push_front((Instant::now(), state.to_vec()));
                }
                0x11 if self.protocol == Protocol::Raw => {
                    // a control whose operator just pressed PUNCH
                    let mut at = Instant::now() + Duration::from_millis(400);
                    for l in SIM_PROGRAM.lines() {
                        at += Duration::from_millis(40);
                        self.replies.push_back((at, format!("{}\r\n", l).into_bytes()));
                    }
                }
                b'\n' => {
                    let text = String::from_utf8_lossy(&self.line).trim().to_string();
                    self.line.clear();
                    if !text.is_empty() {
                        self.exec(&text);
                    }
                }
                other => self.line.push(other),
            }
        }
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

/// Tidy a captured transfer: drop control characters and tape leader, and
/// normalise the line endings controls use (CR LF, LF CR CR, bare CR).
pub fn clean_received(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len());
    let mut last_was_break = true;
    for b in bytes {
        let c = b & 0x7F; // parity bit, if the port did not strip it
        match c {
            b'\n' | b'\r' => {
                if !last_was_break {
                    out.push('\n');
                    last_was_break = true;
                }
            }
            0x20..=0x7E | b'\t' => {
                out.push(c as char);
                last_was_break = false;
            }
            _ => {}
        }
    }
    out
}

enum Cmd {
    Start(Vec<(usize, String)>),
    Pause,
    Resume,
    Stop,
    Manual(String),
    Receive,
    Disconnect,
}

pub trait Link: Read + Write + Send {}
impl<T: Read + Write + Send + ?Sized> Link for T {}

type Wake = Box<dyn Fn() + Send>;

pub struct Sender {
    tx: mpsc::Sender<Cmd>,
    status: Arc<Mutex<Status>>,
}

pub fn list_ports() -> Vec<String> {
    let mut v: Vec<String> = serialport::available_ports()
        .map(|p| p.into_iter().map(|p| p.port_name).collect())
        .unwrap_or_default();
    v.sort();
    v
}

impl Sender {
    /// Open the serial port and start the worker. `wake` is called whenever
    /// the status changes (use it to request a repaint).
    pub fn open(cfg: &PortConfig, wake: Wake) -> Result<Sender, String> {
        if cfg.path.trim().is_empty() {
            return Err("Choose a port first".into());
        }
        if cfg.path.trim() == SIM_PORT {
            let link = SimLink::new(cfg.protocol);
            return Ok(Self::with_link(Box::new(link), cfg.protocol, Duration::from_millis(300), wake));
        }
        let port = serialport::new(cfg.path.trim(), cfg.baud)
            .data_bits(if cfg.data_bits == 7 { serialport::DataBits::Seven } else { serialport::DataBits::Eight })
            .parity(match cfg.parity {
                Parity::None => serialport::Parity::None,
                Parity::Even => serialport::Parity::Even,
                Parity::Odd => serialport::Parity::Odd,
            })
            .stop_bits(if cfg.stop_bits == 2 { serialport::StopBits::Two } else { serialport::StopBits::One })
            .flow_control(match cfg.flow {
                Flow::None => serialport::FlowControl::None,
                Flow::Software => serialport::FlowControl::Software,
                Flow::Hardware => serialport::FlowControl::Hardware,
            })
            .timeout(Duration::from_millis(20))
            .open()
            .map_err(|e| format!("Could not open {}: {}", cfg.path, e))?;
        // most Grbl / Marlin boards reboot when the port opens; give them time
        let settle = if cfg.protocol.acked() { Duration::from_millis(2000) } else { Duration::ZERO };
        Ok(Self::with_link(Box::new(port), cfg.protocol, settle, wake))
    }

    pub fn with_link(link: Box<dyn Link>, protocol: Protocol, settle: Duration, wake: Wake) -> Sender {
        let (tx, rx) = mpsc::channel();
        let status = Arc::new(Mutex::new(Status::new()));
        let shared = status.clone();
        std::thread::spawn(move || {
            Worker {
                link,
                protocol,
                rx,
                status: shared,
                wake,
                job: Vec::new(),
                next: 0,
                awaiting: false,
                error_pending: false,
                out: Vec::new(),
                inbuf: Vec::new(),
                ready_at: Instant::now() + settle,
                started: None,
                capture: Vec::new(),
                last_rx: Instant::now(),
            }
            .run()
        });
        Sender { tx, status }
    }

    pub fn status(&self) -> Status {
        self.status.lock().unwrap().clone()
    }

    /// Read the status without cloning the log.
    pub fn with_status<R>(&self, f: impl FnOnce(&Status) -> R) -> R {
        f(&self.status.lock().unwrap())
    }

    pub fn start(&self, blocks: Vec<(usize, String)>) {
        let _ = self.tx.send(Cmd::Start(blocks));
    }
    pub fn pause(&self) {
        let _ = self.tx.send(Cmd::Pause);
    }
    pub fn resume(&self) {
        let _ = self.tx.send(Cmd::Resume);
    }
    pub fn stop(&self) {
        let _ = self.tx.send(Cmd::Stop);
    }
    /// Capture a program the machine sends (its PUNCH / SEND function). The
    /// capture ends at the closing `%`, after a few seconds of silence, or on
    /// [`Sender::stop`], which keeps what has arrived.
    pub fn receive(&self) {
        let _ = self.tx.send(Cmd::Receive);
    }
    /// Collect a finished capture.
    pub fn take_received(&self) -> Option<String> {
        self.status.lock().unwrap().received.take()
    }
    /// Send one line typed by the user (ignored while a program is streaming).
    pub fn command(&self, line: String) {
        let _ = self.tx.send(Cmd::Manual(line));
    }
}

impl Drop for Sender {
    fn drop(&mut self) {
        let _ = self.tx.send(Cmd::Disconnect);
    }
}

struct Worker {
    link: Box<dyn Link>,
    protocol: Protocol,
    rx: mpsc::Receiver<Cmd>,
    status: Arc<Mutex<Status>>,
    wake: Wake,
    job: Vec<(usize, String)>,
    next: usize,
    /// A block is out and its `ok` has not arrived.
    awaiting: bool,
    /// The machine reported an error for the block we are waiting on.
    error_pending: bool,
    /// Bytes not yet accepted by the port.
    out: Vec<u8>,
    inbuf: Vec<u8>,
    ready_at: Instant,
    started: Option<Instant>,
    /// Raw bytes of the program being received.
    capture: Vec<u8>,
    last_rx: Instant,
}

impl Worker {
    fn update(&self, f: impl FnOnce(&mut Status)) {
        f(&mut self.status.lock().unwrap());
        (self.wake)();
    }

    fn log(&self, kind: LogKind, text: impl Into<String>) {
        let text = text.into();
        self.update(|s| {
            s.log.push_back((kind, text));
            while s.log.len() > 2000 {
                s.log.pop_front();
            }
        });
    }

    fn state(&self) -> State {
        self.status.lock().unwrap().state
    }

    fn queue(&mut self, bytes: &[u8]) {
        self.out.extend_from_slice(bytes);
    }

    fn fail(&mut self, msg: String) {
        self.awaiting = false;
        self.update(|s| {
            s.state = State::Failed;
            s.error = Some(msg.clone());
            s.log.push_back((LogKind::Error, msg));
        });
    }

    fn handle_cmd(&mut self, cmd: Cmd) -> bool {
        match cmd {
            Cmd::Disconnect => return false,
            Cmd::Receive => {
                if !self.status.lock().unwrap().busy() {
                    self.capture.clear();
                    self.inbuf.clear();
                    self.last_rx = Instant::now();
                    self.started = Some(Instant::now());
                    // DC1 (XON) tells a waiting control we are ready
                    self.queue(b"\x11");
                    self.update(|s| {
                        s.state = State::Receiving;
                        s.total = 0;
                        s.sent = 0;
                        s.acked = 0;
                        s.current_line = None;
                        s.received = None;
                        s.received_bytes = 0;
                        s.error = None;
                        s.log.push_back((LogKind::Info, "Waiting for the machine to send. Start the output (PUNCH / SEND) on the control".into()));
                    });
                }
            }
            Cmd::Start(job) => {
                if self.status.lock().unwrap().busy() {
                    return true;
                }
                self.next = 0;
                self.awaiting = false;
                self.error_pending = false;
                self.started = Some(Instant::now());
                let total = job.len();
                self.job = job;
                self.update(|s| {
                    s.state = if total == 0 { State::Done } else { State::Sending };
                    s.total = total;
                    s.sent = 0;
                    s.acked = 0;
                    s.error = None;
                    s.elapsed = 0.0;
                    s.current_line = None;
                    s.log.push_back((LogKind::Info, format!("Sending {} lines", total)));
                });
            }
            Cmd::Pause => {
                if self.state() == State::Sending {
                    if self.protocol == Protocol::Grbl {
                        self.queue(b"!");
                    }
                    self.update(|s| s.state = State::Paused);
                    self.log(LogKind::Info, "Paused");
                }
            }
            Cmd::Resume => {
                if self.state() == State::Paused {
                    if self.error_pending {
                        // the rejected block is skipped
                        self.error_pending = false;
                        self.awaiting = false;
                        let sent = self.next;
                        self.update(|s| s.acked = sent);
                    }
                    if self.protocol == Protocol::Grbl {
                        self.queue(b"~");
                    }
                    self.update(|s| {
                        s.state = State::Sending;
                        s.error = None;
                    });
                    self.log(LogKind::Info, "Resumed");
                }
            }
            Cmd::Stop if self.state() == State::Receiving => self.finish_receive("stopped by you"),
            Cmd::Stop => {
                if matches!(self.state(), State::Sending | State::Paused) {
                    self.out.clear();
                    if self.protocol == Protocol::Grbl {
                        // feed hold, then soft reset to flush the planner
                        self.queue(b"!\x18");
                    }
                    self.awaiting = false;
                    self.error_pending = false;
                    self.update(|s| s.state = State::Stopped);
                    self.log(
                        LogKind::Info,
                        if self.protocol == Protocol::Grbl {
                            "Stopped: feed hold and reset sent"
                        } else {
                            "Stopped sending. Moves already in the machine's buffer will still run"
                        },
                    );
                }
            }
            Cmd::Manual(line) => {
                if self.state() != State::Sending {
                    let line = line.trim().to_string();
                    if !line.is_empty() {
                        self.queue(line.as_bytes());
                        self.queue(b"\n");
                        self.log(LogKind::Sent, line);
                    }
                }
            }
        }
        true
    }

    fn finish_receive(&mut self, why: &str) {
        let text = clean_received(&self.capture);
        self.capture.clear();
        let lines = text.lines().count();
        self.update(|s| {
            s.state = State::Done;
            s.log.push_back((LogKind::Info, format!("Received {} lines ({})", lines, why)));
            s.received = (!text.trim().is_empty()).then_some(text);
        });
    }

    fn handle_rx_line(&mut self, line: &str) {
        let line = line.trim();
        if line.is_empty() {
            return;
        }
        let lower = line.to_ascii_lowercase();
        let sending = matches!(self.state(), State::Sending | State::Paused);
        if !self.protocol.acked() {
            self.log(LogKind::Received, line);
            return;
        }
        if lower.starts_with("ok") {
            if self.awaiting && !self.error_pending {
                self.awaiting = false;
                let acked = self.next;
                self.update(|s| s.acked = acked);
            } else if self.awaiting {
                // Marlin follows an error report with ok; the pause stays
            } else if !sending {
                self.log(LogKind::Received, line);
            }
            return;
        }
        if lower.starts_with("alarm") {
            self.log(LogKind::Received, line);
            if sending {
                self.fail(format!("Machine alarm: {}. Sending stopped", line));
            }
            return;
        }
        if lower.starts_with("error") {
            self.log(LogKind::Error, line);
            if self.awaiting && self.state() == State::Sending {
                self.error_pending = true;
                let (src, text) = self.job.get(self.next.saturating_sub(1)).cloned().unwrap_or_default();
                let msg = format!(
                    "Machine rejected line {} \"{}\": {}. Paused: resume to skip it, or stop",
                    src + 1,
                    text,
                    line
                );
                if self.protocol == Protocol::Grbl {
                    self.queue(b"!");
                }
                self.update(|s| {
                    s.state = State::Paused;
                    s.error = Some(msg);
                });
            }
            return;
        }
        // Marlin keep-alive while a long move or heat-up runs
        if lower.starts_with("echo:busy") || lower.starts_with("busy:") {
            return;
        }
        self.log(LogKind::Received, line);
    }

    fn run(mut self) {
        let mut buf = [0u8; 512];
        loop {
            // commands from the UI
            loop {
                match self.rx.try_recv() {
                    Ok(cmd) => {
                        if !self.handle_cmd(cmd) {
                            self.update(|s| s.connected = false);
                            return;
                        }
                    }
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => return,
                }
            }

            // incoming data
            match self.link.read(&mut buf) {
                Ok(0) => {}
                Ok(n) if self.state() == State::Receiving => {
                    self.capture.extend_from_slice(&buf[..n]);
                    self.last_rx = Instant::now();
                    let got = self.capture.len();
                    self.update(|s| s.received_bytes = got);
                }
                Ok(n) => {
                    self.inbuf.extend_from_slice(&buf[..n]);
                    while let Some(pos) = self.inbuf.iter().position(|b| *b == b'\n' || *b == b'\r') {
                        let line: Vec<u8> = self.inbuf.drain(..=pos).collect();
                        let text = String::from_utf8_lossy(&line[..line.len() - 1]).into_owned();
                        self.handle_rx_line(&text);
                    }
                }
                Err(e) if matches!(e.kind(), io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted) => {}
                Err(e) => {
                    self.fail(format!("Connection lost: {}", e));
                    self.update(|s| s.connected = false);
                    return;
                }
            }

            // a capture ends shortly after the closing %, or when the line goes quiet
            if self.state() == State::Receiving && !self.capture.is_empty() {
                let quiet = self.last_rx.elapsed();
                let closed = self.capture.iter().filter(|b| **b & 0x7F == b'%').count() >= 2;
                if closed && quiet > Duration::from_millis(500) {
                    self.finish_receive("end of tape");
                } else if quiet > Duration::from_secs(5) {
                    self.finish_receive("no more data");
                }
            }

            // next block
            if self.state() == State::Sending && Instant::now() >= self.ready_at {
                let total = self.job.len();
                if self.next < total && self.out.is_empty() && !(self.protocol.acked() && self.awaiting) {
                    let (src, text) = self.job[self.next].clone();
                    self.queue(text.as_bytes());
                    self.queue(if self.protocol == Protocol::Raw { b"\r\n" } else { b"\n" });
                    self.next += 1;
                    self.awaiting = self.protocol.acked();
                    let (sent, acked_all) = (self.next, !self.protocol.acked());
                    self.update(|s| {
                        s.sent = sent;
                        s.current_line = Some(src);
                        if acked_all {
                            s.acked = sent.saturating_sub(1);
                        }
                    });
                } else if self.next >= total && self.out.is_empty() && !self.awaiting {
                    let secs = self.started.map(|t| t.elapsed().as_secs_f64()).unwrap_or(0.0);
                    self.update(|s| {
                        s.state = State::Done;
                        s.acked = total;
                        s.elapsed = secs;
                        s.log.push_back((LogKind::Info, format!("Finished: {} lines sent", total)));
                    });
                }
            }

            // outgoing data; a port held off by flow control accepts nothing for a while
            if !self.out.is_empty() {
                match self.link.write(&self.out) {
                    Ok(n) => {
                        self.out.drain(..n);
                        let _ = self.link.flush();
                    }
                    Err(e) if matches!(e.kind(), io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted) => {}
                    Err(e) => {
                        self.fail(format!("Connection lost: {}", e));
                        self.update(|s| s.connected = false);
                        return;
                    }
                }
            }

            if let (State::Sending, Some(t)) = (self.state(), self.started) {
                let secs = t.elapsed().as_secs_f64();
                self.status.lock().unwrap().elapsed = secs;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::mpsc::{channel, Receiver, Sender as ChanSender};

    /// In-memory serial link whose far end is a scripted controller.
    struct MockLink {
        to_machine: ChanSender<u8>,
        from_machine: Receiver<u8>,
    }

    impl Read for MockLink {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            match self.from_machine.recv_timeout(Duration::from_millis(2)) {
                Ok(b) => {
                    buf[0] = b;
                    let mut n = 1;
                    while n < buf.len() {
                        match self.from_machine.try_recv() {
                            Ok(b) => {
                                buf[n] = b;
                                n += 1;
                            }
                            Err(_) => break,
                        }
                    }
                    Ok(n)
                }
                Err(_) => Err(io::ErrorKind::TimedOut.into()),
            }
        }
    }

    impl Write for MockLink {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            for b in buf {
                let _ = self.to_machine.send(*b);
            }
            Ok(buf.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    /// A controller that answers every line with `ok`, except lines containing
    /// `reject`, which get `error:20`. Returns the lines and raw bytes it saw.
    fn fake_controller(reject: &'static str) -> (MockLink, Arc<Mutex<Vec<String>>>, Arc<Mutex<Vec<u8>>>) {
        let (to_machine, machine_rx) = channel::<u8>();
        let (machine_tx, from_machine) = channel::<u8>();
        let seen = Arc::new(Mutex::new(Vec::new()));
        let raw = Arc::new(Mutex::new(Vec::new()));
        let (seen2, raw2) = (seen.clone(), raw.clone());
        std::thread::spawn(move || {
            let mut line = Vec::new();
            while let Ok(b) = machine_rx.recv() {
                raw2.lock().unwrap().push(b);
                if b == b'!' || b == b'~' || b == 0x18 {
                    continue;
                }
                if b == b'\n' {
                    let text = String::from_utf8_lossy(&line).trim().to_string();
                    line.clear();
                    let reply: &[u8] = if !reject.is_empty() && text.contains(reject) { b"error:20\r\n" } else { b"ok\r\n" };
                    seen2.lock().unwrap().push(text);
                    for r in reply {
                        if machine_tx.send(*r).is_err() {
                            return;
                        }
                    }
                } else {
                    line.push(b);
                }
            }
        });
        (MockLink { to_machine, from_machine }, seen, raw)
    }

    fn wait_for(s: &Sender, what: impl Fn(&Status) -> bool) -> Status {
        let t = Instant::now();
        loop {
            let st = s.status();
            if what(&st) {
                return st;
            }
            assert!(t.elapsed() < Duration::from_secs(5), "timed out in state {:?}", st.state);
            std::thread::sleep(Duration::from_millis(2));
        }
    }

    #[test]
    fn prepare_strips_for_acked_protocols_only() {
        let src = "%\nO100 (prog)\n\nN10 G0 X1 ; go\n(only comment)\nM30\n%\n";
        let p = prepare(src, Protocol::Grbl);
        assert_eq!(p, vec![(3, "N10 G0 X1".to_string()), (5, "M30".to_string())]);
        assert_eq!(prepare(src, Protocol::Marlin).len(), 3);
        let r = prepare(src, Protocol::Raw);
        assert_eq!(r.len(), 7);
        assert_eq!(r[0].1, "%");
        assert_eq!(r[1].1, "O100 (prog)");
    }

    #[test]
    fn streams_in_order_waiting_for_ok() {
        let (link, seen, _) = fake_controller("");
        let s = Sender::with_link(Box::new(link), Protocol::Grbl, Duration::ZERO, Box::new(|| {}));
        let job = prepare("G21\nG0 X1\nG1 X2 F100\nM30", Protocol::Grbl);
        s.start(job);
        let st = wait_for(&s, |st| st.state == State::Done);
        assert_eq!((st.total, st.sent, st.acked), (4, 4, 4));
        assert_eq!(*seen.lock().unwrap(), vec!["G21", "G0 X1", "G1 X2 F100", "M30"]);
        assert_eq!(st.current_line, Some(3));
    }

    #[test]
    fn error_pauses_and_resume_skips() {
        let (link, seen, raw) = fake_controller("G999");
        let s = Sender::with_link(Box::new(link), Protocol::Grbl, Duration::ZERO, Box::new(|| {}));
        s.start(prepare("G0 X1\nG999\nG0 X2", Protocol::Grbl));
        let st = wait_for(&s, |st| st.state == State::Paused);
        assert!(st.error.as_deref().unwrap().contains("line 2"), "{:?}", st.error);
        assert_eq!(st.sent, 2);
        // nothing more goes out while paused
        std::thread::sleep(Duration::from_millis(30));
        assert_eq!(seen.lock().unwrap().len(), 2);
        s.resume();
        let st = wait_for(&s, |st| st.state == State::Done);
        assert_eq!(st.acked, 3);
        assert_eq!(seen.lock().unwrap().last().unwrap(), "G0 X2");
        // Grbl got a feed hold on the error and a cycle start on resume
        let raw = raw.lock().unwrap();
        assert!(raw.contains(&b'!') && raw.contains(&b'~'));
    }

    #[test]
    fn stop_halts_and_resets_grbl() {
        let (to_machine, machine_rx) = channel::<u8>();
        let (_machine_tx, from_machine) = channel::<u8>();
        // this controller never answers, so the first line stays unacknowledged
        let s = Sender::with_link(Box::new(MockLink { to_machine, from_machine }), Protocol::Grbl, Duration::ZERO, Box::new(|| {}));
        s.start(prepare("G0 X1\nG0 X2\nG0 X3", Protocol::Grbl));
        wait_for(&s, |st| st.sent == 1);
        s.stop();
        let st = wait_for(&s, |st| st.state == State::Stopped);
        assert_eq!(st.sent, 1);
        std::thread::sleep(Duration::from_millis(30));
        let bytes: Vec<u8> = machine_rx.try_iter().collect();
        assert_eq!(bytes, b"G0 X1\n!\x18");
    }

    #[test]
    fn raw_transfer_sends_file_verbatim() {
        let (to_machine, machine_rx) = channel::<u8>();
        let (_machine_tx, from_machine) = channel::<u8>();
        let s = Sender::with_link(Box::new(MockLink { to_machine, from_machine }), Protocol::Raw, Duration::ZERO, Box::new(|| {}));
        s.start(prepare("%\nO1 (A)\nG0 X1\n%\n", Protocol::Raw));
        wait_for(&s, |st| st.state == State::Done);
        let bytes: Vec<u8> = machine_rx.try_iter().collect();
        assert_eq!(String::from_utf8(bytes).unwrap(), "%\r\nO1 (A)\r\nG0 X1\r\n%\r\n");
    }

    #[test]
    fn simulator_runs_a_program_and_rejects_unknown_codes() {
        let cfg = PortConfig { path: SIM_PORT.into(), ..Default::default() };
        let s = Sender::open(&cfg, Box::new(|| {})).unwrap();
        s.start(prepare("G21 G90\nG0 X1\nM30", Protocol::Grbl));
        let st = wait_for(&s, |st| st.state == State::Done);
        assert_eq!(st.acked, 3);
        assert!(st.log.iter().any(|(_, l)| l.contains("Grbl 1.1h")));
        s.start(prepare("G0 X1\nM104 S200\nG0 X2", Protocol::Grbl));
        let st = wait_for(&s, |st| st.state == State::Paused);
        assert!(st.error.unwrap().contains("M104"));
    }

    #[test]
    fn receive_captures_until_closing_percent() {
        let (to_machine, machine_rx) = channel::<u8>();
        let (machine_tx, from_machine) = channel::<u8>();
        let s = Sender::with_link(Box::new(MockLink { to_machine, from_machine }), Protocol::Raw, Duration::ZERO, Box::new(|| {}));
        s.receive();
        wait_for(&s, |st| st.state == State::Receiving);
        // leader nulls, LF CR CR line ends and a parity bit on one character
        for b in b"\x00\x00%\n\r\rO1234 (TEST)\n\r\rG0 X1.\n\r\rM30\n\r\r\xa5\n\r\r" {
            machine_tx.send(*b).unwrap();
        }
        let st = wait_for(&s, |st| st.state == State::Done);
        assert!(st.received_bytes > 20);
        assert_eq!(s.take_received().unwrap(), "%\nO1234 (TEST)\nG0 X1.\nM30\n%\n");
        assert!(s.take_received().is_none());
        // we announced readiness with DC1
        assert_eq!(machine_rx.try_iter().collect::<Vec<u8>>(), b"\x11");
    }

    #[test]
    fn simulator_punches_a_program() {
        let mut cfg = PortConfig { path: SIM_PORT.into(), ..Default::default() };
        cfg.preset(Protocol::Raw);
        let s = Sender::open(&cfg, Box::new(|| {})).unwrap();
        s.receive();
        wait_for(&s, |st| st.state == State::Done);
        let text = s.take_received().unwrap();
        assert!(text.starts_with("%\nO0042") && text.trim_end().ends_with('%'), "{text}");
    }

    #[test]
    fn alarm_fails_the_job() {
        let (to_machine, _machine_rx) = channel::<u8>();
        let (machine_tx, from_machine) = channel::<u8>();
        let s = Sender::with_link(Box::new(MockLink { to_machine, from_machine }), Protocol::Grbl, Duration::ZERO, Box::new(|| {}));
        s.start(prepare("G0 X1\nG0 X2", Protocol::Grbl));
        wait_for(&s, |st| st.sent == 1);
        for b in b"ALARM:1\r\n" {
            machine_tx.send(*b).unwrap();
        }
        let st = wait_for(&s, |st| st.state == State::Failed);
        assert!(st.error.unwrap().contains("ALARM:1"));
        assert_eq!(st.sent, 1);
    }
}
