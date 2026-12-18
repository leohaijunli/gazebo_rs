//! PX4 SITL flight-mode / arming status relay.
//!
//! `gazebo-rs` itself only speaks the PX4 HIL (simulator) MAVLink link on TCP
//! 4560, whose single startup heartbeat does not carry the real PX4 mode. The
//! mission script (`logs/sweep_land.py`) owns the GCS MAVLink link and decodes
//! PX4's periodic `HEARTBEAT` (`custom_mode` / `base_mode`). It relays the
//! current mode and arming state over a small local TCP connection to
//! `127.0.0.1:18571`; this module listens for it and exposes a [`Px4Status`]
//! resource for the HUD.
//!
//! Protocol: one line per update,
//! `MODE <mode_name> <armed:0|1>\n` (for example `MODE OFFBOARD 1`).

use std::io::{BufRead, BufReader, ErrorKind};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use bevy::prelude::*;

/// Local TCP address the mission script relays status to.
pub const PX4_STATUS_ADDR: &str = "127.0.0.1:18571";
/// How long a relayed status is considered fresh.
const STALE_AFTER: Duration = Duration::from_secs(5);

#[derive(Default)]
struct Px4StatusInner {
    mode: String,
    armed: bool,
    last_update: Option<Instant>,
}

/// Snapshot of the relayed PX4 state for display.
#[derive(Clone, Debug)]
pub struct Px4View {
    pub mode: String,
    pub armed: bool,
    /// True when a status update arrived recently (the relay is alive).
    pub fresh: bool,
}

/// Shared PX4 status updated by the listener thread and read by the HUD.
#[derive(Resource, Clone)]
pub struct Px4Status {
    inner: Arc<Mutex<Px4StatusInner>>,
}

impl Px4Status {
    /// Current status, with staleness applied.
    pub fn view(&self) -> Px4View {
        let g = self.inner.lock().unwrap();
        let fresh = g
            .last_update
            .map(|t| t.elapsed() <= STALE_AFTER)
            .unwrap_or(false);
        Px4View {
            mode: g.mode.clone(),
            armed: g.armed,
            fresh: fresh && !g.mode.is_empty(),
        }
    }
}

/// Spawn the background TCP listener and return the shared status resource.
pub fn start_listener() -> Px4Status {
    let status = Px4Status {
        inner: Arc::new(Mutex::new(Px4StatusInner::default())),
    };
    let inner = status.inner.clone();
    std::thread::Builder::new()
        .name("px4-status".into())
        .spawn(move || {
            let listener = match TcpListener::bind(PX4_STATUS_ADDR) {
                Ok(l) => l,
                Err(e) => {
                    warn!("px4 status: failed to bind {PX4_STATUS_ADDR}: {e}");
                    return;
                }
            };
            if let Err(e) = listener.set_nonblocking(true) {
                warn!("px4 status: set_nonblocking failed: {e}");
            }
            info!("px4 status: listening on {PX4_STATUS_ADDR}");
            loop {
                match listener.accept() {
                    Ok((stream, _peer)) => {
                        info!("px4 status: relay connected");
                        serve_client(stream, &inner);
                        info!("px4 status: relay disconnected");
                    }
                    Err(e) if e.kind() == ErrorKind::WouldBlock => {
                        std::thread::sleep(Duration::from_millis(40));
                    }
                    Err(e) => {
                        warn!("px4 status: accept failed: {e}");
                        std::thread::sleep(Duration::from_millis(200));
                    }
                }
            }
        })
        .expect("spawn px4 status listener thread");
    status
}

fn serve_client(stream: TcpStream, inner: &Arc<Mutex<Px4StatusInner>>) {
    let _ = stream.set_nodelay(true);
    let _ = stream.set_read_timeout(Some(Duration::from_millis(500)));
    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    loop {
        line.clear();
        match reader.read_line(&mut line) {
            Ok(0) => break,
            Ok(_) => parse_line(&line, inner),
            Err(e)
                if e.kind() == ErrorKind::WouldBlock || e.kind() == ErrorKind::TimedOut =>
            {
                continue;
            }
            Err(_) => break,
        }
    }
}

fn parse_line(line: &str, inner: &Arc<Mutex<Px4StatusInner>>) {
    let mut it = line.split_whitespace();
    let Some("MODE") = it.next() else {
        return;
    };
    let mode = it.next().unwrap_or("").to_ascii_uppercase();
    if mode.is_empty() {
        return;
    }
    let armed = matches!(it.next(), Some("1") | Some("true") | Some("ARMED"));
    let mut g = inner.lock().unwrap();
    g.mode = mode;
    g.armed = armed;
    g.last_update = Some(Instant::now());
}
