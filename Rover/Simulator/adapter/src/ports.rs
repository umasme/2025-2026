//! Narrow simulator implementations of the hardware-facing APIs used by UMRS.
//! No real CAN interface, terminal or network socket is available in this build.
pub mod socketcan {
    use crate::runtime::{WireFrame, with_session};
    use std::io;

    pub struct CanSocket;
    pub struct ExtendedId(u32);
    pub enum Id {
        Extended(ExtendedId),
        Standard,
    }
    pub struct CanFrame(WireFrame);
    pub trait Socket {}
    pub trait Frame {}
    pub trait EmbeddedFrame {}

    impl ExtendedId {
        pub fn new(raw: u32) -> Option<Self> {
            (raw <= 0x1fff_ffff).then_some(Self(raw))
        }
        pub fn as_raw(&self) -> u32 {
            self.0
        }
    }
    impl CanFrame {
        pub fn new(id: ExtendedId, payload: &[u8]) -> Option<Self> {
            (payload.len() <= 8).then(|| Self((id.0, payload.to_vec())))
        }
        pub fn id(&self) -> Id {
            Id::Extended(ExtendedId(self.0.0))
        }
        pub fn data(&self) -> &[u8] {
            &self.0.1
        }
    }
    impl CanSocket {
        pub fn open(name: &str) -> io::Result<Self> {
            assert_eq!(name, "can0");
            Ok(Self)
        }
        pub fn set_nonblocking(&self, enabled: bool) -> io::Result<()> {
            assert!(enabled);
            Ok(())
        }
        pub fn read_frame(&self) -> io::Result<CanFrame> {
            with_session(|s| {
                s.input
                    .feedback
                    .pop_front()
                    .map(CanFrame)
                    .ok_or_else(|| io::ErrorKind::WouldBlock.into())
            })
        }
        pub fn write_frame(&self, frame: &CanFrame) -> io::Result<()> {
            with_session(|s| {
                if let Some(tx) = &s.heartbeat_tx {
                    if tx.send(frame.0.clone()).is_err() {
                        std::process::exit(0);
                    }
                } else {
                    s.output.push(frame.0.clone());
                }
            });
            Ok(())
        }
    }
}

pub mod zmq {
    use crate::runtime::with_session;
    pub const SUB: u8 = 1;
    pub const PUB: u8 = 2;
    pub const DONTWAIT: u8 = 1;
    pub struct Context;
    pub struct Socket(u8);
    impl Context {
        pub fn new() -> Self {
            Self
        }
        pub fn socket(&self, kind: u8) -> Result<Socket, ()> {
            Ok(Socket(kind))
        }
    }
    impl Socket {
        pub fn connect(&self, url: &str) -> Result<(), ()> {
            assert_eq!((self.0, url), (SUB, "tcp://localhost:5555"));
            Ok(())
        }
        pub fn bind(&self, url: &str) -> Result<(), ()> {
            assert_eq!((self.0, url), (PUB, "tcp://*:5556"));
            Ok(())
        }
        pub fn set_subscribe(&self, _: &[u8]) -> Result<(), ()> {
            Ok(())
        }
        pub fn recv_string(&self, _: u8) -> Result<Result<String, ()>, ()> {
            with_session(|s| s.input.perception.take().map(Ok).ok_or(()))
        }
        pub fn send(&self, msg: &str, _: u8) -> Result<(), ()> {
            with_session(|s| s.estimate = Some(serde_json::from_str(msg).unwrap()));
            Ok(())
        }
    }
}

pub mod crossterm {
    macro_rules! execute {
        ($($arg:expr),*) => {{ let _ = ($($arg),*); Ok::<(), ()>(()) }};
    }
    pub(crate) use execute;
    pub mod event {
        use crate::runtime::{begin, with_session};
        pub enum KeyCode {
            Esc,
            Up,
            Down,
            Char(char),
        }
        pub struct KeyEvent {
            pub code: KeyCode,
        }
        pub enum Event {
            Key(KeyEvent),
            Other,
        }
        pub fn poll(_: std::time::Duration) -> std::io::Result<bool> {
            begin()
        }
        pub fn read() -> Result<Event, ()> {
            let key = with_session(|s| s.input.key.take()).ok_or(())?;
            Ok(Event::Key(KeyEvent {
                code: KeyCode::Char(key),
            }))
        }
    }
    pub mod terminal {
        pub fn enable_raw_mode() -> Result<(), ()> {
            Ok(())
        }
        pub fn disable_raw_mode() -> Result<(), ()> {
            Ok(())
        }
        pub enum ClearType {
            All,
        }
        pub struct Clear(pub ClearType);
    }
    pub mod cursor {
        pub struct MoveTo(pub u16, pub u16);
    }
}
