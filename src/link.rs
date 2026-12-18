//! MAVLink transport endpoints.
//!
//! Every vehicle gets its own non-blocking UDP socket. Peers (QGC, PX4 SITL,
//! ArduPilot SITL, mock pilot scripts) are learned from incoming datagrams, so
//! no static peer table is required for basic use.
//!
//! For PX4 SITL integration each vehicle may additionally expose a TCP server
//! implementing the PX4 Simulator MAVLink API (default `127.0.0.1:4560`).
//! PX4 connects as a TCP client; the simulator sends `HIL_SENSOR`, `HIL_GPS`
//! and `HIL_STATE_QUATERNION` and receives `HIL_ACTUATOR_CONTROLS`.

use std::io::{ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream, UdpSocket};
use std::time::Duration;

use mavlink::dialects::ardupilotmega::MavMessage;

use crate::config::SimConfig;
use crate::mavlink_io::encode_batch;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LinkChannel {
    Udp,
    Px4Tcp,
}

#[derive(Debug)]
pub struct IncomingPacket {
    pub vehicle: usize,
    pub channel: LinkChannel,
    pub source: Option<SocketAddr>,
    pub bytes: Vec<u8>,
}

struct UdpEndpoint {
    socket: UdpSocket,
    local_addr: SocketAddr,
    peers: Vec<SocketAddr>,
}

struct Px4Endpoint {
    listener: TcpListener,
    local_addr: SocketAddr,
    stream: Option<TcpStream>,
    peer: Option<SocketAddr>,
}

pub struct Link {
    udp: Vec<UdpEndpoint>,
    px4: Vec<Option<Px4Endpoint>>,
    identities: Vec<(u8, u8)>,
    seq_udp: Vec<u8>,
    seq_px4: Vec<u8>,
    rx_buf: Vec<u8>,
}

impl Link {
    pub fn bind(config: &SimConfig) -> Result<Self, String> {
        let n = config.vehicles.len();
        let mut udp = Vec::with_capacity(n);
        let mut px4 = Vec::with_capacity(n);
        let mut identities = Vec::with_capacity(n);
        for (i, v) in config.vehicles.iter().enumerate() {
            let bind_addr: SocketAddr = v
                .udp_bind
                .parse()
                .map_err(|_| format!("vehicle '{}': invalid udp_bind '{}'", v.name, v.udp_bind))?;
            let socket = UdpSocket::bind(bind_addr).map_err(|e| {
                format!(
                    "vehicle '{}': failed to bind UDP {}: {e}",
                    v.name, bind_addr
                )
            })?;
            socket
                .set_nonblocking(true)
                .map_err(|e| format!("vehicle '{}': set_nonblocking UDP failed: {e}", v.name))?;
            let local_addr = socket
                .local_addr()
                .map_err(|e| format!("vehicle '{}': UDP local_addr failed: {e}", v.name))?;
            udp.push(UdpEndpoint {
                socket,
                local_addr,
                peers: Vec::new(),
            });
            identities.push((v.sysid, v.compid));

            if let Some(p) = &v.px4_hil {
                let bind_addr: SocketAddr = p.bind.parse().map_err(|_| {
                    format!("vehicle '{}': invalid px4_hil.bind '{}'", v.name, p.bind)
                })?;
                let listener = TcpListener::bind(bind_addr).map_err(|e| {
                    format!(
                        "vehicle '{}': failed to bind PX4 TCP {}: {e}",
                        v.name, bind_addr
                    )
                })?;
                listener.set_nonblocking(true).map_err(|e| {
                    format!(
                        "vehicle '{}': set_nonblocking TCP listener failed: {e}",
                        v.name
                    )
                })?;
                let local_addr = listener
                    .local_addr()
                    .map_err(|e| format!("vehicle '{}': TCP local_addr failed: {e}", v.name))?;
                px4.push(Some(Px4Endpoint {
                    listener,
                    local_addr,
                    stream: None,
                    peer: None,
                }));
            } else {
                px4.push(None);
            }
            let _ = i;
        }
        Ok(Self {
            udp,
            px4,
            identities,
            seq_udp: vec![0; n],
            seq_px4: vec![0; n],
            rx_buf: vec![0; 65_535],
        })
    }

    pub fn len(&self) -> usize {
        self.udp.len()
    }

    pub fn is_empty(&self) -> bool {
        self.udp.is_empty()
    }

    /// UDP addresses the simulator is listening on (useful for `port 0` tests).
    pub fn local_addrs(&self) -> Vec<SocketAddr> {
        self.udp.iter().map(|u| u.local_addr).collect()
    }

    /// PX4 TCP server addresses, if configured for a vehicle.
    pub fn px4_addrs(&self) -> Vec<Option<SocketAddr>> {
        self.px4
            .iter()
            .map(|p| p.as_ref().map(|p| p.local_addr))
            .collect()
    }

    pub fn px4_connected(&self, vehicle: usize) -> bool {
        self.px4
            .get(vehicle)
            .and_then(|p| p.as_ref())
            .map(|p| p.stream.is_some())
            .unwrap_or(false)
    }

    pub fn udp_peer_count(&self, vehicle: usize) -> usize {
        self.udp.get(vehicle).map(|u| u.peers.len()).unwrap_or(0)
    }

    /// Poll all endpoints without blocking. Call frequently (every sim tick).
    pub fn poll_recv(&mut self) -> Vec<IncomingPacket> {
        let mut out = Vec::new();
        let n = self.udp.len();
        for i in 0..n {
            // ---- UDP ----
            loop {
                let (len, src) = match self.udp[i].socket.recv_from(&mut self.rx_buf) {
                    Ok(v) => v,
                    Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                    Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                    Err(_) => break,
                };
                if len == 0 {
                    continue;
                }
                let bytes = self.rx_buf[..len].to_vec();
                if !self.udp[i].peers.contains(&src) {
                    self.udp[i].peers.push(src);
                }
                out.push(IncomingPacket {
                    vehicle: i,
                    channel: LinkChannel::Udp,
                    source: Some(src),
                    bytes,
                });
            }

            // ---- PX4 Simulator MAVLink TCP server ----
            if let Some(px4) = self.px4[i].as_mut() {
                loop {
                    match px4.listener.accept() {
                        Ok((stream, peer)) => {
                            let _ = stream.set_nonblocking(true);
                            let _ = stream.set_nodelay(true);
                            px4.stream = Some(stream);
                            px4.peer = Some(peer);
                        }
                        Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                        Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                        Err(_) => break,
                    }
                }
                let mut disconnected = false;
                if let Some(stream) = px4.stream.as_mut() {
                    loop {
                        match stream.read(&mut self.rx_buf) {
                            Ok(0) => {
                                disconnected = true;
                                break;
                            }
                            Ok(len) => {
                                out.push(IncomingPacket {
                                    vehicle: i,
                                    channel: LinkChannel::Px4Tcp,
                                    source: px4.peer,
                                    bytes: self.rx_buf[..len].to_vec(),
                                });
                            }
                            Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                            Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                            Err(_) => {
                                disconnected = true;
                                break;
                            }
                        }
                    }
                }
                if disconnected {
                    px4.stream = None;
                    px4.peer = None;
                }
            }
        }
        out
    }

    /// Encode a batch of messages and send it for `vehicle` on `channel`.
    /// Returns the number of peers the batch was sent to. A return value of 0
    /// is normal before any peer/FC has connected.
    pub fn send_batch(
        &mut self,
        vehicle: usize,
        channel: LinkChannel,
        msgs: &[MavMessage],
    ) -> Result<usize, String> {
        if msgs.is_empty() {
            return Ok(0);
        }
        let (sysid, compid) = *self
            .identities
            .get(vehicle)
            .ok_or_else(|| format!("invalid vehicle index {vehicle}"))?;
        let seq = match channel {
            LinkChannel::Udp => &mut self.seq_udp[vehicle],
            LinkChannel::Px4Tcp => &mut self.seq_px4[vehicle],
        };
        let buf = encode_batch(sysid, compid, seq, msgs);
        match channel {
            LinkChannel::Udp => {
                let mut sent = 0;
                for peer in &self.udp[vehicle].peers {
                    if self.udp[vehicle].socket.send_to(&buf, peer).is_ok() {
                        sent += 1;
                    }
                }
                Ok(sent)
            }
            LinkChannel::Px4Tcp => {
                let Some(px4) = self.px4[vehicle].as_mut() else {
                    return Ok(0);
                };
                let Some(stream) = px4.stream.as_mut() else {
                    return Ok(0);
                };
                match stream.write_all(&buf).and_then(|_| stream.flush()) {
                    Ok(()) => Ok(1),
                    Err(e) => {
                        // Drop a broken PX4 connection; PX4 may reconnect.
                        px4.stream = None;
                        px4.peer = None;
                        Err(format!("PX4 TCP write failed on vehicle {vehicle}: {e}"))
                    }
                }
            }
        }
    }
}

impl Drop for Link {
    fn drop(&mut self) {
        // Best effort: avoid lingering non-blocking sockets in tests.
        let _ = Duration::from_millis(0);
    }
}
