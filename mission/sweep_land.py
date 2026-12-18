#!/usr/bin/env python3
"""Offboard mission: wait takeoff -> circle loiter -> lawnmower sweep -> return -> land.

Started before PX4 is armed so it owns the GCS MAVLink link for the whole
flight. It relays the real PX4 flight mode and arming state (decoded from the
GCS-link HEARTBEAT) over TCP 127.0.0.1:18571 to gazebo-rs for the HUD.

Phase 0: wait for PX4 takeoff + climb above 17 m.
Phase 1: 20 m radius circle around home at 20 m for LOITER_SEC seconds.
Phase 2: boustrophedon sweep over a rectangle north of home,
         N in [20, 80] m, E in [-30, 30] m, 5 lanes spaced 15 m,
         flown at SWEEP_SPEED m/s.
Phase 3: return to home (0, 0) at 20 m, hold, then PX4 NAV_LAND.
Phase 4: wait for PX4 to disarm (HEARTBEAT), keep relaying briefly.

PX4's Normal MAVLink only sends heartbeats to partners it has heard from, so
announce ourselves first (that also fixes the target 0,0 deadlock), and keep
announcing for the whole flight so COM_DL_LOSS_T never triggers a failsafe.
"""
import math
import socket
import sys
import time

import os

try:
    from pymavlink import mavutil
except ImportError:
    # Host-WSL fallback: the PX4 venv used during development.
    for _p in (
        os.environ.get("PX4_PYTHON_SITE", ""),
        "/home/dev/px4/.venv/lib/python3.14/site-packages",
        "/home/dev/px4/.venv/lib/python3.12/site-packages",
    ):
        if _p and os.path.isdir(_p):
            sys.path.insert(0, _p)
    from pymavlink import mavutil

ALT = 20.0
RADIUS = 20.0
LOITER_SEC = 20.0

# Sweep rectangle (local NED metres, home = origin).
SWEEP_N0, SWEEP_N1 = 20.0, 80.0
SWEEP_E0, SWEEP_E1 = -30.0, 30.0
LANES = 5
SWEEP_SPEED = 5.0

# gazebo-rs PX4 status listener (see src/px4_status.rs).
STATUS_ADDR = ("127.0.0.1", 18571)

master = mavutil.mavlink_connection("udpout:127.0.0.1:18570", source_system=255)

# --------------------------------------------------------------------------
# GCS heartbeat (keeps PX4's ground-station link alive for the whole flight)
# --------------------------------------------------------------------------
last_hb = [0.0]


def send_hb(force=False):
    now = time.time()
    if force or now - last_hb[0] > 0.5:
        master.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, mavutil.mavlink.MAV_STATE_ACTIVE)
        last_hb[0] = now


# --------------------------------------------------------------------------
# PX4 mode decoding (mirrors src/modules/commander/px4_custom_mode.h)
# --------------------------------------------------------------------------
MAIN_MODES = {
    1: "MANUAL", 2: "ALTCTL", 3: "POSCTL", 4: "AUTO", 5: "ACRO",
    6: "OFFBOARD", 7: "STABILIZED", 8: "RATTITUDE", 9: "SIMPLE",
    10: "TERMINATION",
}
AUTO_SUB_MODES = {
    1: "READY", 2: "TAKEOFF", 3: "LOITER", 4: "MISSION", 5: "RTL",
    6: "LAND", 7: "RESERVED", 8: "FOLLOW_TARGET", 9: "PRECLAND",
    10: "VTOL_TAKEOFF", 11: "EXTERNAL1", 12: "EXTERNAL2", 13: "EXTERNAL3",
    14: "EXTERNAL4", 15: "EXTERNAL5", 16: "EXTERNAL6", 17: "EXTERNAL7",
    18: "EXTERNAL8",
}
POSCTL_SUB_MODES = {0: "POSCTL", 1: "ORBIT", 2: "SLOW"}


def decode_mode(custom_mode):
    """Decode PX4 custom_mode (union: uint16 reserved, uint8 main, uint8 sub)."""
    main = (custom_mode >> 16) & 0xFF
    sub = (custom_mode >> 24) & 0xFF
    if main == 4:
        return "AUTO_" + AUTO_SUB_MODES.get(sub, f"SUB{sub}")
    if main == 3 and sub in POSCTL_SUB_MODES and sub != 0:
        return "POSCTL_" + POSCTL_SUB_MODES[sub]
    return MAIN_MODES.get(main, f"MODE{main}")


def is_px4_heartbeat(msg, sysid=None, compid=None):
    if msg is None or msg.get_type() != "HEARTBEAT":
        return False
    if msg.get_srcSystem() == 0:
        return False
    if msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
        return False
    if sysid is not None and msg.get_srcSystem() != sysid:
        return False
    if compid is not None and msg.get_srcComponent() != compid:
        return False
    return True


# --------------------------------------------------------------------------
# Handshake: announce ourselves and wait for the real PX4 heartbeat.
# --------------------------------------------------------------------------
sysid, compid = 0, 0
t0 = time.time()
first_hb = None
while time.time() - t0 < 120:
    send_hb(force=True)
    msg = master.recv_match(blocking=True, timeout=0.5)
    while msg is not None:
        if is_px4_heartbeat(msg):
            first_hb = msg
            break
        msg = master.recv_match(blocking=False)
    if first_hb is not None:
        sysid, compid = first_hb.get_srcSystem(), first_hb.get_srcComponent()
        break
print("target", sysid, compid, flush=True)
if sysid == 0:
    print("NO HEARTBEAT - aborting", flush=True)
    sys.exit(1)


class Link:
    """Owns the GCS MAVLink link, decodes PX4 status and relays it over TCP."""

    def __init__(self):
        self.pos = None          # latest LOCAL_POSITION_NED
        self.ack = None          # latest COMMAND_ACK
        self.mode = None
        self.armed = False
        self.tcp = None
        self.last_connect_try = 0.0
        self.last_status_sent = 0.0
        self.last_status_key = None
        self.last_batt_print = 0.0

    def handle(self, msg):
        mtype = msg.get_type()
        if mtype == "HEARTBEAT":
            if not is_px4_heartbeat(msg, sysid, compid):
                return
            raw_mode = decode_mode(int(msg.custom_mode))
            armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            mode = raw_mode
            if self.mode is not None and self.armed and not armed \
                    and raw_mode == "OFFBOARD" and self.mode != "OFFBOARD":
                # After a landing disarm PX4 reports OFFBOARD in its heartbeat
                # (nav_state falls back); keep showing the mode it landed in.
                mode = self.mode
            if mode != self.mode or armed != self.armed:
                extra = f" (raw={raw_mode})" if raw_mode != mode else ""
                print(f"[PX4] mode={mode} armed={int(armed)}{extra}", flush=True)
            self.mode = mode
            self.armed = armed
            self.send_status(force=True)
        elif mtype == "LOCAL_POSITION_NED":
            self.pos = msg
        elif mtype == "COMMAND_ACK":
            self.ack = msg
        elif mtype == "STATUSTEXT":
            text = msg.text
            if isinstance(text, bytes):
                text = text.decode("utf-8", "replace")
            text = text.split("\x00", 1)[0].strip()
            print(f"[px4-text] sev={msg.severity} {text}", flush=True)
        elif mtype == "BATTERY_STATUS":
            now = time.time()
            if now - self.last_batt_print > 5.0:
                self.last_batt_print = now
                cells = [v for v in msg.voltages if v != 65535]
                print(f"[battery] remaining={msg.battery_remaining}% "
                      f"cells_mV={cells} current={msg.current_battery * 10}mA",
                      flush=True)

    def pump(self):
        for _ in range(128):
            msg = master.recv_match(blocking=False)
            if msg is None:
                break
            self.handle(msg)

    def send_status(self, force=False):
        if self.mode is None:
            return
        now = time.time()
        key = (self.mode, self.armed)
        if not force and self.tcp is not None and key == self.last_status_key \
                and now - self.last_status_sent < 0.2:
            return
        line = f"MODE {self.mode} {1 if self.armed else 0}\n".encode()
        if self.tcp is None:
            if now - self.last_connect_try < 0.25:
                return
            self.last_connect_try = now
            try:
                self.tcp = socket.create_connection(STATUS_ADDR, timeout=0.25)
                self.tcp.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                print("[relay] connected to gazebo-rs status port 18571", flush=True)
            except OSError:
                self.tcp = None
                return
        try:
            self.tcp.sendall(line)
            self.last_status_sent = time.time()
            self.last_status_key = key
        except OSError:
            try:
                self.tcp.close()
            except OSError:
                pass
            self.tcp = None


link = Link()
link.handle(first_hb)


def service():
    """Pump MAVLink, send GCS heartbeat and relay PX4 status."""
    link.pump()
    send_hb()
    link.send_status()


MASK_POS_ONLY = 3064  # position + yaw setpoints; ignore vel/acc/force/yaw_rate

# Yaw setpoint state. The PX4 yaw setpoint (rad, NED: 0 = north, + = east/right)
# is slewed in software so lane changes and 180-degree turns do not inject step
# jumps into the yaw controller.
YAW_RATE_MAX = math.radians(120.0)
_yaw = {"cmd": 0.0, "t": time.time()}


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def send_target(x, y, z, yaw=0.0):
    now = time.time()
    dt = min(0.2, max(0.0, now - _yaw["t"]))
    _yaw["t"] = now
    d = wrap_pi(yaw - _yaw["cmd"])
    step = YAW_RATE_MAX * dt
    _yaw["cmd"] = wrap_pi(_yaw["cmd"] + max(-step, min(step, d)))
    master.mav.set_position_target_local_ned_send(
        0, sysid, compid, mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        MASK_POS_ONLY, x, y, z, 0, 0, 0, 0, 0, 0, _yaw["cmd"], 0)


def pump_target(x, y, z, secs, yaw=0.0):
    t0 = time.time()
    while time.time() - t0 < secs:
        service()
        send_target(x, y, z, yaw)
        time.sleep(0.03)


def wait_until(cond, timeout, label):
    t0 = time.time()
    while time.time() - t0 < timeout:
        service()
        if cond():
            return True
        time.sleep(0.01)
    print(f"   timeout waiting for {label}", flush=True)
    return False


# --------------------------------------------------------------------------
# Phase 0: wait for the shell's commander takeoff to climb above 17 m.
# --------------------------------------------------------------------------
print("==> waiting for takeoff + climb (alt > 17 m)", flush=True)
t0 = time.time()
last_print = 0.0
climbed = False
while time.time() - t0 < 120:
    service()
    alt = -link.pos.z if link.pos is not None else None
    now = time.time()
    if now - last_print > 1.0:
        last_print = now
        alt_s = f"{alt:5.1f}" if alt is not None else "  -- "
        print(f"   waiting takeoff: alt={alt_s} m mode={link.mode} "
              f"armed={int(link.armed)}", flush=True)
    if link.armed and alt is not None and alt > 17.0:
        climbed = True
        break
    time.sleep(0.02)
if not climbed:
    print("ERROR: takeoff did not reach 17 m", flush=True)
    sys.exit(1)
print(f"==> climb reached alt={-link.pos.z:.1f} m mode={link.mode}", flush=True)


def build_path(start):
    """Polyline: start -> sweep entry -> lawnmower lanes -> home (0, 0)."""
    pts = [start, (SWEEP_N0, SWEEP_E0)]
    for i in range(LANES):
        n = SWEEP_N0 + (SWEEP_N1 - SWEEP_N0) * i / (LANES - 1)
        if i % 2 == 0:
            pts += [(n, SWEEP_E0), (n, SWEEP_E1)]
        else:
            pts += [(n, SWEEP_E1), (n, SWEEP_E0)]
    pts.append((0.0, 0.0))
    # Drop consecutive duplicates.
    out = [pts[0]]
    for p in pts[1:]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > 1e-6:
            out.append(p)
    return out


def path_point(pts, cum, s):
    """Position at arc length s along the polyline."""
    if s <= 0.0:
        return pts[0]
    if s >= cum[-1]:
        return pts[-1]
    lo, hi = 0, len(cum) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if cum[mid] <= s:
            lo = mid
        else:
            hi = mid
    seg = cum[hi] - cum[lo]
    f = (s - cum[lo]) / seg if seg > 1e-9 else 0.0
    a, b = pts[lo], pts[hi]
    return (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)


def path_yaw(pts, cum, s):
    """Heading (rad, NED) of the polyline segment containing arc length s."""
    seg = len(pts) - 2
    for k in range(len(pts) - 1):
        if s <= cum[k + 1]:
            seg = k
            break
    a, b = pts[seg], pts[seg + 1]
    return math.atan2(b[1] - a[1], b[0] - a[0])


def pump_path(pts, speed, label):
    cum = [0.0]
    for a, b in zip(pts, pts[1:]):
        cum.append(cum[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    total = cum[-1]
    print(f"==> {label}: {total:.0f} m at {speed:.1f} m/s ({total / speed:.0f} s)",
          flush=True)
    s = 0.0
    t0 = time.time()
    last = t0
    last_print = 0.0
    while s < total:
        now = time.time()
        s = min(total, s + speed * (now - last))
        last = now
        x, y = path_point(pts, cum, s)
        service()
        send_target(x, y, -ALT, path_yaw(pts, cum, s))
        if link.pos is not None and time.time() - last_print > 1.5:
            last_print = time.time()
            print(f"   {label} s={s:5.0f}/{total:.0f} tgt=({x:5.1f},{y:5.1f}) "
                  f"pos=({link.pos.x:5.1f},{link.pos.y:5.1f}) alt={-link.pos.z:4.1f}",
                  flush=True)
        time.sleep(0.02)
    # Arrive and stabilise on the last point (nose along the final leg).
    yaw_end = path_yaw(pts, cum, total)
    for _ in range(20):
        service()
        send_target(pts[-1][0], pts[-1][1], -ALT, yaw_end)
        time.sleep(0.05)


print("==> pre-stream hold (offboard handshake)", flush=True)
pump_target(0, 0, -ALT, 1.0)

print("==> switch OFFBOARD", flush=True)
link.ack = None
master.mav.command_long_send(sysid, compid, mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                             0, 1, 6, 0, 0, 0, 0, 0)
ok = wait_until(lambda: link.ack is not None
                and link.ack.command == mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                5.0, "OFFBOARD COMMAND_ACK")
print("   offboard ack:", f"result={link.ack.result}" if ok else "none", flush=True)
# Keep streaming setpoints through the 1 s settle window: pausing the stream
# can trip PX4's offboard-loss failsafe (COM_OF_LOSS_T).
pump_target(0, 0, -ALT, 1.0)

print(f"==> circling r={RADIUS} m alt={ALT} m for {LOITER_SEC} s", flush=True)
pump_target(0, 0, -ALT, 1.0)

start = time.time()
last_t = start
ang = -math.pi / 2
last_print = 0.0
while True:
    now = time.time()
    t = now - start
    if t >= LOITER_SEC:
        break
    dt = max(0.001, now - last_t)
    last_t = now
    r = min(RADIUS, 4.0 * t)
    w = 5.0 / max(r, 1.0)
    ang += w * dt
    service()
    # Nose along the circle tangent (counter-clockwise around home).
    send_target(r * math.cos(ang), r * math.sin(ang), -ALT, ang + math.pi / 2.0)
    if link.pos is not None and now - last_print > 1.0:
        last_print = now
        print(f"   alt {-link.pos.z:5.1f} r {math.hypot(link.pos.x, link.pos.y):5.1f}",
              flush=True)
    time.sleep(0.02)

loiter_end = (RADIUS * math.cos(ang), RADIUS * math.sin(ang))
print(f"==> loiter done at ({loiter_end[0]:.1f}, {loiter_end[1]:.1f}), sweep", flush=True)
pump_target(loiter_end[0], loiter_end[1], -ALT, 0.5, ang + math.pi / 2.0)

path = build_path(loiter_end)
pump_path(path, SWEEP_SPEED, "sweep")

print("==> holding at home before landing", flush=True)
pump_target(0, 0, -ALT, 3.0)

print("==> landing at home", flush=True)
link.ack = None
master.mav.command_long_send(sysid, compid, mavutil.mavlink.MAV_CMD_NAV_LAND,
                             0, 0, 0, 0, 0, 0, 0, 0)
ok = wait_until(lambda: link.ack is not None
                and link.ack.command == mavutil.mavlink.MAV_CMD_NAV_LAND,
                5.0, "NAV_LAND COMMAND_ACK")
print("   land ack:", f"result={link.ack.result}" if ok else "none", flush=True)

t0 = time.time()
last_print = 0.0
landed = False
while time.time() - t0 < 120:
    service()
    if link.mode is not None and not link.armed:
        landed = True
        break
    now = time.time()
    if now - last_print > 1.0:
        last_print = now
        alt = -link.pos.z if link.pos is not None else float("nan")
        print(f"   landing: alt={alt:5.1f} m mode={link.mode} armed={int(link.armed)}",
              flush=True)
    time.sleep(0.02)

if landed:
    print(f"==> disarmed, landed (mode={link.mode})", flush=True)
    link.send_status(force=True)
    # Keep relaying briefly so the HUD keeps showing the final disarmed state
    # while the recording winds down.
    t_end = time.time() + 4.0
    while time.time() < t_end:
        link.pump()
        send_hb()
        link.send_status()
        time.sleep(0.05)
else:
    print("==> land timeout (still armed?)", flush=True)
    sys.exit(1)
