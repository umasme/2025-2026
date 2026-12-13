//! One request per 20 ms coordinator cycle. The Python clock is authoritative.
//! A zero-capacity channel also clocks the coordinator's own heartbeat thread.
use serde::Deserialize;
use serde_json::{Value, json};
use std::cell::RefCell;
use std::collections::VecDeque;
use std::io::{self, Write};
use std::sync::mpsc::{Receiver, SyncSender};

pub type WireFrame = (u32, Vec<u8>);

#[derive(Default, Deserialize)]
pub struct Input {
    pub tick: u64,
    pub key: Option<char>,
    pub feedback: VecDeque<WireFrame>,
    pub perception: Option<String>,
}

#[derive(Default)]
pub struct Session {
    pub input: Input,
    pub output: Vec<WireFrame>,
    pub estimate: Option<Value>,
    pub heartbeat_tx: Option<SyncSender<WireFrame>>,
    heartbeat_rx: Option<Receiver<WireFrame>>,
    active: bool,
    next_tick: u64,
    mode: String,
    status: String,
    localization: String,
}

thread_local! {
    static SESSION: RefCell<Session> = RefCell::new(Session::default());
}

pub fn with_session<T>(f: impl FnOnce(&mut Session) -> T) -> T {
    SESSION.with(|s| f(&mut s.borrow_mut()))
}

pub fn observe(screen: &str) {
    if !screen.starts_with("MODE:") {
        return;
    }
    with_session(|s| {
        for line in screen.lines() {
            if let Some(row) = line.strip_prefix("MODE:") {
                s.localization = row.split('|').next().unwrap().trim().to_string();
            }
            if let Some(row) = line.strip_prefix("SYS:") {
                s.mode = row.split('|').next().unwrap().trim().to_string();
                if let Some((_, msg)) = row.split_once("PATH:") {
                    s.status = msg.trim().to_string();
                }
            }
        }
    });
}

pub fn begin() -> io::Result<bool> {
    with_session(|s| {
        // A replan may continue the control loop before sending any commands.
        if s.active {
            return Ok(false);
        }
        let mut line = String::new();
        if io::stdin().read_line(&mut line)? == 0 {
            // Let the coordinator follow its normal 'q' shutdown path.
            s.input.key = Some('q');
            return Ok(true);
        }
        let request: Input = serde_json::from_str(&line)?;
        if request.tick != s.next_tick {
            return Err(io::Error::other("Out of sequence simulator tick"));
        }
        s.next_tick += 2;
        s.input = request;
        s.output.clear();
        s.active = true;
        Ok(s.input.key.is_some())
    })
}

fn finish() {
    with_session(|s| {
        if !s.active {
            return; // Initial motor neutralization, shutdown, or heartbeat thread.
        }
        let hb = s
            .heartbeat_rx
            .as_ref()
            .unwrap()
            .recv()
            .expect("Heartbeat lost");
        s.output.push(hb);
        let reply = json!({
            "version": 1,
            "tick": s.input.tick,
            "frames": s.output,
            "estimate": s.estimate.take(),
            "mode": s.mode,
            "status": s.status,
            "localization": s.localization,
        });
        let mut stdout = io::stdout().lock();
        writeln!(stdout, "{reply}").unwrap();
        stdout.flush().unwrap();
        s.active = false;
    });
}

pub mod platform {
    pub use std::f32;
    pub mod time {
        pub use std::time::Duration;
        #[derive(Clone, Copy, Debug)]
        pub struct Instant(u64);
        impl Instant {
            pub fn now() -> Self {
                Self(super::super::with_session(|s| s.input.tick))
            }
            pub fn elapsed(&self) -> Duration {
                Duration::from_millis((Self::now().0 - self.0) * 10)
            }
        }
    }

    pub mod thread {
        use super::super::with_session;
        pub fn spawn(f: impl FnOnce() + Send + 'static) {
            let (tx, rx) = std::sync::mpsc::sync_channel(0);
            with_session(|s| s.heartbeat_rx = Some(rx));
            std::thread::spawn(move || {
                with_session(|s| s.heartbeat_tx = Some(tx));
                f();
            });
        }
        pub fn sleep(_: std::time::Duration) {
            super::super::finish();
        }
    }

    pub mod io {
        pub use std::io::{Write, stdout};
        pub struct Menu;
        pub fn stdin() -> Menu {
            Menu
        }
        impl Menu {
            // The coordinator's G menu resets the estimate to its preset 1.
            pub fn read_line(&self, value: &mut String) -> std::io::Result<usize> {
                value.push_str("1\n");
                Ok(2)
            }
        }
    }
}
