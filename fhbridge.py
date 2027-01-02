#!/usr/bin/env python3
"""FH-TDMA LoRa bridge for a Raspberry Pi (high node steps 2 and 3).

Each LoRa node plugged into the Pi over USB runs in bridge mode (`set bridge on`)
and is one net. The bridge:

  * logs everything its nodes hear (daily log files, positions.csv, links.csv),
  * shows each net's link matrix (who hears whom, how well) and the last positions
    on a web page (--web 0.0.0.0:8080),
  * keeps a call-sign directory of every net it can reach,
  * routes `@CALL text` between nets: to another node on this Pi, or over UDP to
    another Pi (peers are listed with --peer, no central server),
  * sends `@ALL text` to every net it can reach, and `#NETB,NETC text` to the
    nets named (a net call after '#', several separated by commas),
  * reports delivery back to the sender ("[KD2ABC got it on NETB]").

Pi-to-Pi messages carry an ID and a hop count, so duplicates and loops are
dropped. Directory entries are passed on with a distance (at most MAX_HOPS
Pis away) and never back to the Pi they came from.

Usage (see pi/README.md):
  python3 fhbridge.py --node /dev/ttyUSB0 --name HILL1 --listen 0.0.0.0:4790 --peer 192.168.1.20:4790

Needs Python 3.7+ and pyserial (apt install python3-serial).
"""

import argparse
import collections
import csv
import json
import logging
import os
import re
import socket
import threading
import time

VERSION = "1.6.1"
MAX_HOPS = 4            # Pi-to-Pi hops a message or directory entry may travel
DIR_EXPIRE_S = 120      # forget a remote call not advertised for this long
SEEN_KEEP_S = 600       # remember message IDs this long (duplicate filter)
DONE_TIMEOUT_S = 90     # give up waiting for a node's DONE after this long
SENT_TIMEOUT_S = 10     # no SENT for a SEND this long (frame lost, board reset): send it again
UDP_RETRY_S = 2         # Pi-to-Pi msg/dlv not acknowledged this long: send it again
UDP_TRIES = 5           # then give up (the link is down) and tell the sender
SEND_RETRY_S = 3        # node said ERR (busy): try again after this long
SEND_TRIES = 6
UNKNOWN_HOLDOFF_S = 600  # "not found" reply at most this often per sender+call
MAX_REMOTE = 32          # calls a node can acknowledge for (bridge.h MAX_REMOTE)
TEXT_MAX = 200           # MSG_TEXT_MAX in the firmware
MAX_NETS = 8             # nets one "#NETB,NETC" prefix may name
LINKS_KEEP_S = 200       # link reports older than this drop off the web page (3 missed reports)
REPORT_SILENT_S = 150    # no link report from a node for this long: an event, and the page marks it
WHO_EVERY_S = 5          # ask each node for HELLO + DIR this often, so joins and leaves show within seconds
EVENTS_KEEP = 500        # events kept for the web page
GPS_EVERY_S = 10         # type `gps` on each bridge node this often (its answer goes on the page)
REOPEN_S = 2             # serial port failed (board reset or unplugged): try to open it again this often
BRIDGE_ON_RETRY_S = 15   # no HELLO from an open port this long: type `set bridge on` again (board was
                         # still booting, or the line was lost), then again this often until it answers

log = logging.getLogger("fhbridge")


# ---- $FHB frames (src/bridgeframe.h) -------------------------------------------

def checksum(body):
    c = 0
    for ch in body.encode("ascii", "replace"):
        c ^= ch
    return c


def build(body):
    return "$%s*%02X" % (body, checksum(body))


def parse(line):
    """Returns the body of a valid $FHB frame in line, else None."""
    i = line.find("$FHB,")
    if i < 0:
        return None
    j = line.rfind("*")
    if j < i + 5 or len(line) < j + 3:
        return None
    body = line[i + 1:j]
    try:
        want = int(line[j + 1:j + 3], 16)
    except ValueError:
        return None
    return body if checksum(body) == want else None


def clean_text(t):
    t = "".join(ch if 32 <= ord(ch) <= 126 else "?" for ch in t)
    return t[:TEXT_MAX]


def net_prefix(text):
    """'#NETB,NETC rest' -> (['NETB', 'NETC'], 'rest'); not a net prefix -> ([], text)."""
    if not text.startswith("#") or len(text) < 2:
        return [], text
    head, _, rest = text[1:].partition(" ")
    nets = []
    for n in head.split(","):
        n = n.strip().upper()
        if n and n not in nets:
            nets.append(n)
    return nets[:MAX_NETS], rest.strip()


def addressee(text):
    """'@KD2ABC rest' -> ('KD2ABC', 'rest'); same stop characters as the firmware."""
    if not text.startswith("@"):
        return None, text
    i = 1
    while i < len(text) and text[i] not in " ,:" and i - 1 < 8:
        i += 1
    to = text[1:i]
    rest = text[i:].lstrip(" ,:")
    return (to.upper() if to else None), rest


_GPS_RES = [
    (re.compile(r"GPS bytes rx: (\d+)\s+sentences ok: (\d+)\s+checksum fail: (\d+)"),
     lambda m: {"bytes": int(m[1]), "ok": int(m[2]), "bad": int(m[3])}),
    (re.compile(r"\s*No data from GPS"), lambda m: {"nodata": True}),
    (re.compile(r"UTC:\s+(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d)"), lambda m: {"utc": m[1]}),
    (re.compile(r"UTC:\s+\(no time yet\)"), lambda m: {"utc": None}),
    (re.compile(r"Fix:\s+(yes|stale)\s+lat (-?[\d.]+)\s+lon (-?[\d.]+)\s+alt (-?[\d.]+) m"),
     lambda m: {"fix": m[1], "lat": float(m[2]), "lon": float(m[3]), "alt": float(m[4])}),
    (re.compile(r"Fix:\s+no\s*$"), lambda m: {"fix": "no"}),
    (re.compile(r"Sats: (\d+)\s+HDOP: ([\d.]+)"), lambda m: {"sats": int(m[1]), "hdop": float(m[2])}),
    (re.compile(r"PPS:\s+(\d+) pulses, last (-?\d+) ms ago"), lambda m: {"pps": int(m[1]), "pps_ms": int(m[2])}),
    (re.compile(r"PPS:\s+not wired"), lambda m: {"pps": None, "pps_note": "not wired"}),
    (re.compile(r"PPS:\s+none seen"), lambda m: {"pps": 0, "pps_note": "none seen"}),
    (re.compile(r"Net:\s+net time ([+-])(\d+)\.(\d{3}) s from this GPS; leap-second fix (-?\d+) s; late NMEA ignored (\d+)"),
     lambda m: {"net_off": (-1 if m[1] == "-" else 1) * (int(m[2]) + int(m[3]) / 1000.0), "leap_fix": int(m[4]),
                "late": int(m[5])}),
]


def parse_gps_line(line):
    """A line of the firmware's `gps` answer as a dict, or None."""
    for rx, f in _GPS_RES:
        m = rx.match(line)
        if m:
            return f(m)
    return None


# ---- One LoRa node on a serial port ------------------------------------------

class NodeLink:
    """A node in bridge mode. stream needs readline() -> bytes, write(bytes), flush()."""

    def __init__(self, bridge, label, stream, auto_on=True, opener=None):
        """opener: returns a fresh stream; given, a failed port is closed and opened again."""
        self.bridge = bridge
        self.label = label
        self.stream = stream
        self.opener = opener
        self.auto_on = auto_on
        self.usb_error = None if stream is not None else "not opened yet"
        self.usb_down_since = None if stream is not None else time.time()
        self.mycall = None
        self.netcall = None
        self.band = None
        self.fw = None
        self.calls = set()
        self.remote_sent = None
        self.remote_ms = 0
        self.wlock = threading.Lock()
        self.queue = []          # texts waiting to go into the net
        self.current = None      # the one the node is working on
        self.next_id = 1
        self.bad_frames = 0
        self.last_rx = 0.0       # any line from the node (USB alive)
        self.last_hello = 0.0
        self.last_quiet = {}     # HELLO / DIR body last logged (repeats are not logged)
        self.gps = {}            # parsed from the node's `gps` answer (see parse_gps_line)
        self.gps_t = 0.0         # when that answer last came
        self.gps_asked = 0.0
        self.alive = True
        self.opened_at = time.time()    # port opened (or reopened)
        self.bridge_on_at = 0.0         # last `set bridge on` typed
        self.no_answer = False          # event given for a node that doesn't answer in bridge mode
        if auto_on and stream is not None:
            self.bridge_on()
        if stream is not None:
            threading.Thread(target=self._reader, args=(stream,), name="node-" + label, daemon=True).start()
        if opener is not None:
            threading.Thread(target=self._reopener, name="reopen-" + label, daemon=True).start()

    # -- output
    def write_raw(self, line):
        with self.wlock:
            st = self.stream
            if st is None:
                return
            try:
                st.write((line + "\r").encode("ascii", "replace"))
                st.flush()
            except Exception as e:  # unplugged
                log.warning("%s: write failed: %s", self.label, e)
                self._port_failed(st, e)

    # -- port lost and found again (board power cycled, reset, cable)
    def _port_failed(self, st, err):
        if self.opener is None or st is not self.stream:
            return
        self.stream = None
        self.usb_error = str(err)
        self.usb_down_since = time.time()
        try:
            st.close()
        except Exception:
            pass
        self.bridge.event("bridge node %s: USB port %s failed (%s); reopening every %d s" % (
            self.mycall or "?", self.label, err, REOPEN_S), self.netcall)

    def _reopen(self):
        try:
            st = self.opener()
        except Exception as e:
            self.usb_error = str(e)
            return False
        down = time.time() - self.usb_down_since if self.usb_down_since else 0
        self.stream = st
        self.usb_error = None
        self.usb_down_since = None
        self.remote_sent = None
        cur = self.current
        if cur and cur["state"] == "wait_sent":  # its SEND went into a dead port: send it again
            self.current = None
            cur["at"] = 0.0
            self.queue.insert(0, cur)
        threading.Thread(target=self._reader, args=(st,), name="node-" + self.label, daemon=True).start()
        self.bridge.event("bridge node %s: USB port %s open again after %.0f s" % (self.mycall or "?", self.label, down),
                          self.netcall)
        self.opened_at = time.time()
        if self.auto_on:
            self.bridge_on()
        self.write_raw(build("FHB,WHO"))
        return True

    def bridge_on(self):
        """Type `set bridge on`, Ctrl-C first: a board left in text mode would send it as a text."""
        self.bridge_on_at = time.time()
        self.write_raw("\x03set bridge on")

    def check_bridge_mode(self, now):
        """The port is open but the node hasn't said HELLO for a while: turn bridge mode on again.

        `set bridge on` is typed once when the port opens. A board that is still starting up
        then, or a line lost on USB, leaves the node in normal terminal mode: it answers
        `gps` but ignores every $FHB frame, and the bridge would wait for ever (seen on a
        T-Beam Supreme plugged in just before the service started)."""
        if not self.auto_on or self.stream is None:
            return
        if now - max(self.last_hello, self.opened_at, self.bridge_on_at) < BRIDGE_ON_RETRY_S:
            return
        if not self.no_answer:
            self.no_answer = True
            self.bridge.event("bridge node on %s: no answer in bridge mode for %.0f s; typing set bridge on again"
                              % (self.label, now - max(self.last_hello, self.opened_at)), self.netcall)
        self.bridge_on()

    def send_frame(self, body):
        self.bridge.logline("TX %s %s" % (self.label, body))
        self.write_raw(build(body))

    def set_remote(self, calls):
        calls = sorted(calls)[:MAX_REMOTE]
        if calls != self.remote_sent or time.time() - self.remote_ms > 60:
            self.send_frame(",".join(["FHB", "REMOTE"] + calls))
            self.remote_sent = calls
            self.remote_ms = time.time()

    def inject(self, text, meta):
        """Queue a text to send into this node's net. meta is passed to the bridge on DONE."""
        self.queue.append({"text": clean_text(text), "meta": meta, "tries": 0, "at": 0.0})
        self.pump()

    def pump(self):
        now = time.time()
        cur = self.current
        if cur and cur["state"] == "wait_done" and now - cur["at"] > DONE_TIMEOUT_S:
            log.warning("%s: no DONE for id %d", self.label, cur["id"])
            self.current = None
            self.bridge.on_done(self, cur["meta"], 0, [])
        elif cur and cur["state"] == "wait_sent" and now - cur["at"] > SENT_TIMEOUT_S:
            # The SEND or its SENT was lost (USB noise, the board reset): try again
            # under a new id, so a late answer to the old one is ignored.
            self.current = None
            if cur["tries"] < SEND_TRIES:
                log.warning("%s: no SENT for id %d, sending again", self.label, cur["id"])
                cur["at"] = 0.0
                self.queue.insert(0, cur)
            else:
                log.warning("%s: gave up on %r: no SENT", self.label, cur["text"])
                self.bridge.on_done(self, cur["meta"], 0, [])
        if self.current or not self.queue:
            return
        item = self.queue[0]
        if now < item["at"]:
            return
        self.queue.pop(0)
        item["id"] = self.next_id
        self.next_id = self.next_id % 999999999 + 1
        item["tries"] += 1
        item["state"] = "wait_sent"
        item["at"] = now
        self.current = item
        self.send_frame("FHB,SEND,%d,%s" % (item["id"], item["text"]))

    # -- the node's own GPS, from its `gps` command (firmware gps.cpp printStatus)
    def ask_gps(self):
        self.gps_asked = time.time()
        # Ctrl-C first: if the terminal were in text mode, "gps" would go out as a text.
        self.write_raw("\x03gps")

    def _gps_line(self, line):
        """One line of the `gps` answer; True if it was one. Changes worth noting become events."""
        g = parse_gps_line(line)
        if g is None:
            return False
        if "bytes" in g:  # first line of an answer: start afresh
            self.gps_prev = self.gps
            self.gps = {}
        old = getattr(self, "gps_prev", {})
        self.gps.update(g)
        self.gps_t = time.time()
        who = self.mycall or self.label
        if "fix" in g and old.get("fix") not in (None, g["fix"]):
            self.bridge.event("bridge node %s: GPS fix %s" % (who, "yes" if g["fix"] == "yes" else "lost (" + g["fix"] + ")"),
                              self.netcall)
        if "net_off" in g:
            whole = round(g["net_off"])
            if "net_off" in old and round(old["net_off"]) != whole:
                self.bridge.event("bridge node %s: net time is now %+.3f s from its GPS (was %+.3f s)" % (
                    who, g["net_off"], old["net_off"]), self.netcall)
        return True

    # -- input
    def _reopener(self):
        while self.alive:
            if self.stream is None:
                self._reopen()
            time.sleep(REOPEN_S)

    def _reader(self, st):
        """Reads one opened port until it fails or is replaced (one thread per opening)."""
        while self.alive and (self.stream is st or self.opener is None):
            try:
                raw = st.readline()
            except Exception as e:
                log.warning("%s: read failed: %s", self.label, e)
                self._port_failed(st, e)
                time.sleep(1)
                continue
            if self.stream is not st and self.opener is not None:
                return
            if not raw:
                time.sleep(0.05)
                continue
            line = raw.decode("ascii", "replace").strip()
            if not line:
                continue
            self.last_rx = time.time()
            body = parse(line)
            if body is None:
                if "$FHB," in line:
                    self.bad_frames += 1
                    self.bridge.logline("BAD %s %s" % (self.label, line))
                elif time.time() - self.gps_asked < 3 and self._gps_line(line):
                    pass  # our own polled `gps` answer: on the page, not in the log
                else:
                    self.bridge.logline("--- %s %s" % (self.label, line))
                continue
            kind = body.split(",", 2)[1] if body.count(",") >= 1 else ""
            if kind in ("HELLO", "DIR"):  # asked for every few seconds: log only changes
                if self.last_quiet.get(kind) != body:
                    self.last_quiet[kind] = body
                    self.bridge.logline("RX %s %s" % (self.label, body))
            else:
                self.bridge.logline("RX %s %s" % (self.label, body))
            try:
                self.handle(body)
            except Exception:
                log.exception("%s: frame %r", self.label, body)

    def handle(self, body):
        kind = body.split(",", 2)[1] if body.count(",") >= 1 else ""
        if kind == "HELLO":
            f = body.split(",")
            if len(f) >= 6:
                first = self.mycall is None
                old_net, old_call = self.netcall, self.mycall
                self.fw, self.mycall, self.netcall, self.band = f[2], f[3].upper(), f[4].upper(), f[5]
                self.last_hello = time.time()
                if self.no_answer:
                    self.no_answer = False
                    self.bridge.event("bridge node %s on %s answering in bridge mode again" % (self.mycall, self.label),
                                      self.netcall)
                if first:
                    log.info("%s: node %s on net %s (%s, firmware %s)", self.label, self.mycall, self.netcall,
                             self.band, self.fw)
                    self.bridge.event("bridge node %s on net %s (firmware %s)" % (self.mycall, self.netcall, self.fw),
                                      self.netcall)
                elif old_net != self.netcall or old_call != self.mycall:
                    self.bridge.on_net_change(self, old_call, old_net)
                self.remote_sent = None  # the node may have rebooted: send REMOTE again
                self.bridge.directory_changed()
        elif kind == "DIR":
            calls = set(c.upper() for c in body.split(",")[2:] if c)
            self.bridge.on_members(self, calls)
            self.calls = calls
            self.bridge.directory_changed()
        elif kind == "TXT":
            f = body.split(",", 5)
            if len(f) == 6:
                self.bridge.on_text(self, f[2].upper(), f[5])
        elif kind == "POS":
            f = body.split(",")
            if len(f) >= 8:
                self.bridge.on_pos(self, f[2:])
        elif kind == "LNK":
            f = body.split(",")
            if len(f) >= 4 and "/" in f[3]:
                part, parts = f[3].split("/", 1)
                self.bridge.on_links(self, f[2].upper(), int(part), int(parts), f[4:])
        elif kind == "SENT":
            f = body.split(",", 4)
            cur = self.current
            if not cur or len(f) < 4 or int(f[2]) != cur["id"]:
                return
            if f[3] == "OK":
                cur["state"] = "wait_done"
                cur["at"] = time.time()
            else:
                why = f[4] if len(f) > 4 else ""
                self.current = None
                if cur["tries"] < SEND_TRIES:
                    cur["at"] = time.time() + SEND_RETRY_S
                    self.queue.insert(0, cur)
                else:
                    log.warning("%s: gave up on %r: %s", self.label, cur["text"], why)
                    self.bridge.on_done(self, cur["meta"], 0, [])
            self.pump()
        elif kind == "DONE":
            f = body.split(",")
            cur = self.current
            if not cur or len(f) < 4 or int(f[2]) != cur["id"]:
                return
            self.current = None
            self.bridge.on_done(self, cur["meta"], int(f[3]), [c.upper() for c in f[4:]])
            self.pump()


# ---- The bridge ---------------------------------------------------------------

class Bridge:
    def __init__(self, name, listen=None, peers=(), log_dir=None, dir_interval=30.0):
        self.name = name
        self.links = []
        self.lock = threading.RLock()
        self.peers = []                # (host, port) as given, resolved
        for p in peers:
            host, port = p.rsplit(":", 1)
            self.peers.append((socket.gethostbyname(host), int(port)))
        self.directory = {}            # call -> {"net", "link" | "peer", "dist", "seen"}
        self.remote_bridges = {}       # bridge node calls learned from peers -> seen
        self.netdir = {}               # net call reached through a peer -> {"peer", "dist", "seen"}
        self.seen = {}                 # message id -> time
        self.unknown_sent = {}         # (src, to) -> time
        self.counter = 0
        # IDs are <name>:<boot>:<n>: after a restart the counter starts again, and the
        # other Pis still hold the old IDs in their duplicate filter for SEEN_KEEP_S.
        self.boot = "%x" % int(time.time() * 1000)
        self.pending = {}              # msg/dlv id -> {"obj", "addr", "tries", "at"}: waiting for the peer's ack
        self.ackers = set()            # peers that acknowledge (fhbridge 1.6+; older ones don't)
        self.dir_interval = dir_interval
        self.last_dir = 0.0
        self.log_dir = log_dir
        self.log_lock = threading.Lock()
        self.matrix = {}               # node link -> reporter call -> {"t", "hears": {call: [rssi, snr, pct]}}
        self.last_pos = {}             # call -> {"net", "lat", "lon", "alt", "rssi", "snr", "t"}
        self.since = {}                # node link -> call -> time it appeared in that node's DIR
        self.events = collections.deque(maxlen=EVENTS_KEEP)  # {"t", "net", "text"}, oldest first
        self.last_who = 0.0
        self.sock = None
        if listen or self.peers:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            if listen:
                host, port = listen.rsplit(":", 1)
                self.sock.bind((host, int(port)))
            else:
                self.sock.bind(("0.0.0.0", 0))
            threading.Thread(target=self._udp_reader, name="udp", daemon=True).start()
        self.running = True
        threading.Thread(target=self._timer, name="timer", daemon=True).start()

    def _new_id(self):
        self.counter += 1
        return "%s:%s:%d" % (self.name, self.boot, self.counter)

    @property
    def udp_port(self):
        return self.sock.getsockname()[1] if self.sock else None

    def add_node(self, label, stream, auto_on=True, opener=None):
        link = NodeLink(self, label, stream, auto_on, opener)
        with self.lock:
            self.links.append(link)
        return link

    # -- logging
    def logline(self, text):
        log.debug(text)
        if not self.log_dir:
            return
        day = time.strftime("%Y-%m-%d")
        with self.log_lock:
            with open(os.path.join(self.log_dir, "fhbridge-%s.log" % day), "a") as f:
                f.write("%s %s\n" % (time.strftime("%H:%M:%S"), text))

    # -- events (joins, leaves, silent nodes) for the web page and the log
    def event(self, text, net=None):
        with self.lock:
            self.events.append({"t": time.time(), "net": net or "", "text": text})
        log.info("event: %s", text)
        self.logline("EVT %s" % text)

    def on_members(self, link, calls):
        """DIR from a node: the calls on its net. Joins and leaves become events."""
        now = time.time()
        with self.lock:
            since = self.since.setdefault(link, {})
            first = not since and not link.calls
            joined = sorted(calls - set(since))
            left = sorted(set(since) - calls)
            for c in joined:
                since[c] = now
            for c in left:
                del since[c]
        net = link.netcall
        if first:
            if calls:
                self.event("net %s: %d on the net: %s" % (net, len(calls), " ".join(sorted(calls))), net)
            return
        for c in joined:
            self.event("net %s: %s joined (%d on the net)" % (net, c, len(calls)), net)
        for c in left:
            self.event("net %s: %s left (%d on the net)" % (net, c, len(calls)), net)

    def on_net_change(self, link, old_call, old_net):
        """The bridge's own node moved to another net (or was renamed): its old reports and members go."""
        with self.lock:
            self.matrix.pop(link, None)
            self.since.pop(link, None)
        link.calls = set()
        self.event("bridge node %s moved from net %s to net %s: old link reports cleared" % (
            link.mycall, old_net, link.netcall), link.netcall)
        self.directory_changed()

    def on_pos(self, link, f):
        """$FHB,POS fields after the kind: six on firmware 0.34 and older; 0.35.0 adds
        sats, hdop, flags, fix time, pps (0/1/empty) and the net-vs-GPS offset in ms (or empty)."""
        call, lat, lon, alt, rssi, snr = f[:6]
        gps = None
        if len(f) >= 12:
            try:
                gps = {"sats": int(f[6]), "hdop": float(f[7]), "fix": bool(int(f[8]) & 1),
                       "fixed": bool(int(f[8]) & 2), "fix_time": int(f[9]),
                       "pps": None if f[10] == "" else f[10] == "1",
                       "off_ms": None if len(f) < 12 or f[11] == "" else int(f[11])}
            except ValueError:
                gps = None
        old = None
        try:
            with self.lock:
                old = self.last_pos.get(call.upper())
                self.last_pos[call.upper()] = {"net": link.netcall, "lat": float(lat), "lon": float(lon),
                                               "alt": float(alt), "rssi": float(rssi), "snr": float(snr),
                                               "gps": gps, "t": time.time()}
        except ValueError:
            pass
        if gps and gps["off_ms"] is not None:
            was = (old or {}).get("gps") or {}
            if was.get("off_ms") is not None and round(was["off_ms"] / 1000.0) != round(gps["off_ms"] / 1000.0):
                self.event("net %s: %s net time is now %+.3f s from its GPS (was %+.3f s)" % (
                    link.netcall, call.upper(), gps["off_ms"] / 1000.0, was["off_ms"] / 1000.0), link.netcall)
        if self.log_dir and gps:
            path = os.path.join(self.log_dir, "gps.csv")
            with self.log_lock:
                new = not os.path.exists(path)
                with open(path, "a", newline="") as fh:
                    w = csv.writer(fh)
                    if new:
                        w.writerow(["utc", "net", "heard_by", "call", "sats", "hdop", "fix", "pps", "net_minus_gps_ms"])
                    w.writerow([time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), link.netcall, link.mycall,
                                call.upper(), gps["sats"], gps["hdop"], int(gps["fix"]),
                                "" if gps["pps"] is None else int(gps["pps"]),
                                "" if gps["off_ms"] is None else gps["off_ms"]])
        if not self.log_dir:
            return
        path = os.path.join(self.log_dir, "positions.csv")
        with self.log_lock:
            new = not os.path.exists(path)
            with open(path, "a", newline="") as fh:
                w = csv.writer(fh)
                if new:
                    w.writerow(["utc", "net", "heard_by", "call", "lat", "lon", "alt_m", "rssi", "snr"])
                w.writerow([time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), link.netcall, link.mycall,
                            call, lat, lon, alt, rssi, snr])

    # -- link reports ($FHB,LNK): what each node hears from each other node
    def on_links(self, link, reporter, part, parts, items):
        now = time.time()
        rows = []
        with self.lock:
            # Kept per node, not per net name: reports can arrive before the node has
            # said which net it is on; the page files them under the name it has now.
            net = self.matrix.setdefault(link, {})
            r = net.get(reporter)
            gone = None if r is None else now - r["t"]
            if part == 0 or r is None:
                # chg: when each cell last changed. A neighbour that went quiet keeps its old
                # numbers in the firmware's reports for up to 5 minutes; frozen cells show that.
                r = net[reporter] = {"t": now, "hears": {}, "chg": r["chg"] if r else {},
                                     "prev": r["hears"] if r else {}}
            r["t"] = now
            for it in items:
                f = it.split(":")
                if len(f) != 4:
                    continue
                try:
                    v = [int(f[1]), float(f[2]), int(f[3])]
                except ValueError:
                    continue
                c = f[0].upper()
                if r["prev"].get(c) != v or c not in r["chg"]:
                    r["chg"][c] = now
                r["hears"][c] = v
                rows.append([c] + v)
        if gone is None and part == 0:
            self.event("net %s: first link report from %s" % (link.netcall or "?", reporter), link.netcall)
        elif gone is not None and gone >= REPORT_SILENT_S and part == 0:
            self.event("net %s: link report from %s again, after %.0f s" % (link.netcall, reporter, gone),
                       link.netcall)
        if not self.log_dir or not rows:
            return
        path = os.path.join(self.log_dir, "links.csv")
        utc = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(now))
        with self.log_lock:
            new = not os.path.exists(path)
            with open(path, "a", newline="") as fh:
                w = csv.writer(fh)
                if new:
                    w.writerow(["utc", "net", "heard_by", "call", "rssi", "snr", "pct_heard"])
                for c, rssi, snr, pct in rows:
                    w.writerow([utc, link.netcall, reporter, c, rssi, snr, "" if pct < 0 else pct])

    def snapshot(self):
        """Link matrices and last positions, for the web page (links.json)."""
        now = time.time()
        with self.lock:
            nets = {}
            for link, reps in self.matrix.items():
                live = nets.setdefault(link.netcall or "?", {})
                for rep, r in reps.items():
                    if now - r["t"] >= LINKS_KEEP_S:
                        continue
                    if rep not in live or live[rep]["age"] > round(now - r["t"]):  # two nodes on one net: newest
                        live[rep] = {"age": round(now - r["t"]), "hears": dict(r["hears"]),
                                     "still": {c: round(now - r["chg"].get(c, r["t"])) for c in r["hears"]}}
            nets = {n: v for n, v in nets.items() if v}
            pos = {c: dict(p, age=round(now - p["t"])) for c, p in self.last_pos.items() if now - p["t"] < 3600}
            for p in pos.values():
                p.pop("t", None)
            nodes = [{"call": l.mycall or "", "net": l.netcall or "", "fw": l.fw or "", "port": l.label,
                      "rx_age": round(now - l.last_rx) if l.last_rx else None,
                      "usb_error": l.usb_error,
                      "gps": dict(l.gps), "gps_age": round(now - l.gps_t) if l.gps_t else None,
                      "usb_down": round(now - l.usb_down_since) if l.usb_down_since else None,
                      "members": {c: round(now - t) for c, t in self.since.get(l, {}).items()}}
                     for l in self.links]
            events = [{"ago": round(now - e["t"]), "net": e["net"], "text": e["text"]}
                      for e in list(self.events)[-200:]][::-1]
        return {"bridge": self.name, "version": VERSION, "nets": nets, "positions": pos, "nodes": nodes,
                "events": events, "silent_s": REPORT_SILENT_S}

    # -- directory
    def bridge_calls(self):
        with self.lock:
            calls = set(l.mycall for l in self.links if l.mycall)
            calls.update(self.remote_bridges)
        return calls

    def local_entries(self):
        """call -> net for every call on a node of this Pi (bridge nodes excluded)."""
        out = {}
        mine = set(l.mycall for l in self.links if l.mycall)
        for l in self.links:
            if not l.netcall:
                continue
            for c in l.calls:
                if c not in mine:
                    out[c] = l.netcall
        return out

    def lookup(self, call):
        """('link', NodeLink) | ('peer', addr) | None."""
        call = call.upper()
        with self.lock:
            for l in self.links:
                if call in l.calls and call != l.mycall:
                    return ("link", l)
            e = self.directory.get(call)
            if e and time.time() - e["seen"] < DIR_EXPIRE_S:
                return ("peer", e["peer"])
        return None

    def lookup_net(self, net):
        """('link', NodeLink) | ('peer', addr) | None for a net call."""
        with self.lock:
            for l in self.links:
                if l.netcall == net:
                    return ("link", l)
            e = self.netdir.get(net)
            if e and time.time() - e["seen"] < DIR_EXPIRE_S:
                return ("peer", e["peer"])
        return None

    def directory_changed(self):
        self.update_remote_lists()

    def update_remote_lists(self):
        with self.lock:
            now = time.time()
            remote = {c: e for c, e in self.directory.items() if now - e["seen"] < DIR_EXPIRE_S}
            local = self.local_entries()
            for l in self.links:
                if not l.mycall:
                    continue
                calls = {c for c, net in local.items() if net != l.netcall and c not in l.calls}
                calls.update(c for c in remote if c not in l.calls)
                # nearest first if more than the node can hold
                ordered = sorted(calls, key=lambda c: remote[c]["dist"] if c in remote else 0)
                l.set_remote(["ALL"] + ordered[:MAX_REMOTE - 1])

    # -- texts heard on a net
    def on_text(self, link, src, text):
        if src in self.bridge_calls():
            return  # sent by a bridge (ours or another Pi's): don't route it again
        nets, body = net_prefix(text)
        if nets:
            self._text_to_nets(link, src, nets, body)
            return
        to, rest = addressee(text)
        if not to:
            return  # plain broadcast stays in its net
        if to == "ALL":
            msg = {"type": "msg", "id": self._new_id(), "hops": 0, "src": src,
                   "srcnet": link.netcall, "to": "ALL", "text": rest, "origin": self.name}
            self.seen[msg["id"]] = time.time()
            self._deliver_all(msg, from_link=link, from_peer=None)
            return
        if to in link.calls:
            return  # on its own net: the radio already delivered it
        where = self.lookup(to)
        if not where:
            key = (src, to)
            if time.time() - self.unknown_sent.get(key, 0) > UNKNOWN_HOLDOFF_S:
                self.unknown_sent[key] = time.time()
                link.inject("@%s [bridge: %s not found]" % (src, to), {"kind": "notice"})
            return
        msg = {"type": "msg", "id": self._new_id(), "hops": 0, "src": src,
               "srcnet": link.netcall, "to": to, "text": rest, "origin": self.name}
        self.seen[msg["id"]] = time.time()
        self._deliver(msg)

    def _text_to_nets(self, link, src, nets, body):
        """'#NETB,NETC text' heard on link's net: a broadcast on each of those nets."""
        missing = []
        for net in nets:
            if net == link.netcall:
                continue  # its own net already heard it
            if net == "ALL":
                msg = {"type": "msg", "id": self._new_id(), "hops": 0, "src": src,
                       "srcnet": link.netcall, "to": "ALL", "text": body, "origin": self.name}
                self.seen[msg["id"]] = time.time()
                self._deliver_all(msg, from_link=link, from_peer=None)
                continue
            if not self.lookup_net(net):
                missing.append(net)
                continue
            msg = {"type": "msg", "id": self._new_id(), "hops": 0, "src": src,
                   "srcnet": link.netcall, "to": None, "tonet": net, "text": body, "origin": self.name}
            self.seen[msg["id"]] = time.time()
            self._deliver(msg)
        if missing:
            key = (src, ",".join(missing))
            if time.time() - self.unknown_sent.get(key, 0) > UNKNOWN_HOLDOFF_S:
                self.unknown_sent[key] = time.time()
                link.inject("@%s [bridge: net %s not found]" % (src, ",".join(missing)), {"kind": "notice"})

    def _deliver(self, msg):
        """Route a directed msg, net msg or dlv one step closer to where it goes."""
        if msg.get("tonet"):
            where = self.lookup_net(msg["tonet"])
            if not where:
                log.info("no route to net %s for %s", msg["tonet"], msg["id"])
                return
            kind, target = where
            if kind == "peer":
                if msg["hops"] < MAX_HOPS:
                    self._udp_send(dict(msg, hops=msg["hops"] + 1), target)
            else:
                target.inject("<%s@%s> %s" % (msg["src"], msg["srcnet"], msg["text"]), {"kind": "netmsg", "msg": msg})
            return
        where = self.lookup(msg["to"])
        if not where:
            log.info("no route to %s for %s", msg["to"], msg["id"])
            return
        kind, target = where
        if kind == "peer":
            if msg["hops"] >= MAX_HOPS:
                return
            out = dict(msg, hops=msg["hops"] + 1)
            self._udp_send(out, target)
        elif msg["type"] == "msg":
            target.inject("@%s <%s@%s> %s" % (msg["to"], msg["src"], msg["srcnet"], msg["text"]),
                          {"kind": "msg", "msg": msg})
        elif msg.get("bynet"):  # dlv for a net text: how many heard it there
            target.inject("@%s [%s: %s]" % (msg["to"], msg["bynet"], "heard by %d" % msg["heard"] if msg["heard"]
                                            else "nobody acknowledged"), {"kind": "notice"})
        else:  # dlv: tell the original sender
            target.inject("@%s [%s %s on %s]" % (msg["to"], msg["by"], "got it" if msg["ok"] else "did not answer",
                                                 msg["net"]), {"kind": "notice"})

    def _deliver_all(self, msg, from_link, from_peer):
        for l in list(self.links):
            if l is from_link or not l.netcall or l.netcall == msg["srcnet"]:
                continue
            l.inject("<%s@%s> %s" % (msg["src"], msg["srcnet"], msg["text"]), {"kind": "notice"})
        if msg["hops"] < MAX_HOPS:
            out = dict(msg, hops=msg["hops"] + 1)
            for p in self.peers:
                if p != from_peer:
                    self._udp_send(out, p)

    # -- a node finished sending one of our texts
    def on_done(self, link, meta, heard, calls):
        kind = meta.get("kind")
        if kind == "netmsg":
            msg = meta["msg"]
            dlv = {"type": "dlv", "id": self._new_id(), "hops": 0, "to": msg["src"],
                   "bynet": msg["tonet"], "heard": heard, "ref": msg["id"]}
            self.seen[dlv["id"]] = time.time()
            self._deliver(dlv)
            return
        if kind != "msg":
            return
        msg = meta["msg"]
        dlv = {"type": "dlv", "id": self._new_id(), "hops": 0, "to": msg["src"],
               "by": msg["to"], "ok": heard > 0, "net": link.netcall, "ref": msg["id"]}
        self.seen[dlv["id"]] = time.time()
        self._deliver(dlv)

    # -- UDP between Pis
    def _udp_send(self, obj, addr):
        if not self.sock:
            return
        obj = dict(obj, frm=self.name)
        if obj.get("type") in ("msg", "dlv") and obj.get("id") and addr in self.ackers:
            with self.lock:
                key = (obj["id"], addr)
                if key not in self.pending:
                    self.pending[key] = {"obj": obj, "addr": addr, "tries": 1, "at": time.time()}
        data = json.dumps(obj, separators=(",", ":")).encode()
        self.logline("UDP> %s:%d %s" % (addr[0], addr[1], data.decode()))
        try:
            self.sock.sendto(data, addr)
        except OSError as e:
            log.warning("UDP to %s: %s", addr, e)

    def _peer_for(self, addr):
        for p in self.peers:
            if p == addr:
                return p
        for p in self.peers:  # same host, other source port (NAT): reply to the configured port
            if p[0] == addr[0]:
                return p
        return None

    def _udp_reader(self):
        while True:
            try:
                data, addr = self.sock.recvfrom(65535)
            except OSError:
                return
            peer = self._peer_for(addr)
            if not peer:
                self.logline("UDP from unknown %s ignored" % (addr,))
                continue
            try:
                obj = json.loads(data.decode())
            except ValueError:
                continue
            self.logline("UDP< %s:%d %s" % (addr[0], addr[1], data.decode()))
            try:
                self._udp_handle(obj, peer)
            except Exception:
                log.exception("UDP message %r", obj)

    def _udp_handle(self, obj, peer):
        t = obj.get("type")
        if t == "ack":
            with self.lock:
                self.pending.pop((obj.get("ref"), peer), None)
            return
        if t in ("msg", "dlv") and obj.get("id"):
            self._udp_send({"type": "ack", "ref": obj["id"]}, peer)  # duplicates too: our ack may have been lost
        if t == "dir":
            if obj.get("acks"):
                self.ackers.add(peer)
            now = time.time()
            with self.lock:
                for call, e in obj.get("entries", {}).items():
                    call = call.upper()
                    dist = int(e.get("dist", 0)) + 1
                    if dist > MAX_HOPS:
                        continue
                    cur = self.directory.get(call)
                    fresh = cur and now - cur["seen"] < DIR_EXPIRE_S
                    if not fresh or cur["peer"] == peer or dist < cur["dist"]:
                        self.directory[call] = {"net": e.get("net"), "peer": peer, "dist": dist, "seen": now}
                for c in obj.get("bridges", []):
                    self.remote_bridges[c.upper()] = now
                mine = set(l.netcall for l in self.links if l.netcall)
                for net, d in obj.get("nets", {}).items():
                    net, dist = net.upper(), int(d) + 1
                    if net in mine or dist > MAX_HOPS:
                        continue
                    cur = self.netdir.get(net)
                    fresh = cur and now - cur["seen"] < DIR_EXPIRE_S
                    if not fresh or cur["peer"] == peer or dist < cur["dist"]:
                        self.netdir[net] = {"peer": peer, "dist": dist, "seen": now}
            self.update_remote_lists()
            return
        mid = obj.get("id")
        if not mid or mid in self.seen:
            return  # duplicate (or loop)
        self.seen[mid] = time.time()
        if t == "msg" and obj.get("to") == "ALL":
            self._deliver_all(obj, from_link=None, from_peer=peer)
        elif t in ("msg", "dlv"):
            self._deliver(obj)

    def _send_directory(self):
        now = time.time()
        with self.lock:
            local = self.local_entries()
            bridges = sorted(self.bridge_calls())
            for p in self.peers:
                entries = {c: {"net": n, "dist": 0} for c, n in local.items()}
                for c, e in self.directory.items():
                    if c in entries or now - e["seen"] >= DIR_EXPIRE_S or e["peer"] == p:
                        continue  # split horizon: never back to the Pi it came from
                    entries[c] = {"net": e["net"], "dist": e["dist"]}
                nets = {l.netcall: 0 for l in self.links if l.netcall}
                for n, e in self.netdir.items():
                    if n not in nets and now - e["seen"] < DIR_EXPIRE_S and e["peer"] != p:
                        nets[n] = e["dist"]
                self._udp_send({"type": "dir", "entries": entries, "bridges": bridges, "nets": nets, "acks": 1}, p)

    def _timer(self):
        while self.running:
            now = time.time()
            if now - self.last_dir >= self.dir_interval:
                self.last_dir = now
                self._send_directory()
                with self.lock:
                    for k in [k for k, t in self.seen.items() if now - t > SEEN_KEEP_S]:
                        del self.seen[k]
                    for k in [k for k, e in self.directory.items() if now - e["seen"] > DIR_EXPIRE_S * 2]:
                        del self.directory[k]
                    for k in [k for k, e in self.netdir.items() if now - e["seen"] > DIR_EXPIRE_S * 2]:
                        del self.netdir[k]
                    for k in [k for k, t in self.remote_bridges.items() if now - t > DIR_EXPIRE_S * 2]:
                        del self.remote_bridges[k]
                self.update_remote_lists()
            if now - self.last_who >= WHO_EVERY_S:
                self.last_who = now
                if now - getattr(self, "last_gps", 0) >= GPS_EVERY_S:
                    self.last_gps = now
                    for l in list(self.links):
                        l.ask_gps()
                for l in list(self.links):
                    l.check_bridge_mode(now)
                    l.write_raw(build("FHB,WHO"))  # not logged: HELLO/DIR answers are logged when they change
                self._check_silent(now)
            self._retry_udp(now)
            for l in list(self.links):
                l.pump()
            time.sleep(min(0.2, self.dir_interval / 4))

    def _retry_udp(self, now):
        """Resend unacknowledged msg/dlv; after UDP_TRIES the link is taken as down."""
        resend, failed = [], []
        with self.lock:
            for key, p in list(self.pending.items()):
                if now - p["at"] < UDP_RETRY_S:
                    continue
                if p["tries"] >= UDP_TRIES:
                    del self.pending[key]
                    failed.append(p)
                else:
                    p["tries"] += 1
                    p["at"] = now
                    resend.append(p)
        for p in resend:
            data = json.dumps(p["obj"], separators=(",", ":")).encode()
            self.logline("UDP> %s:%d (again) %s" % (p["addr"][0], p["addr"][1], data.decode()))
            try:
                self.sock.sendto(data, p["addr"])
            except OSError as e:
                log.warning("UDP to %s: %s", p["addr"], e)
        for p in failed:
            self._link_down(p["obj"], p["addr"])

    def _link_down(self, obj, addr):
        """A msg/dlv the next Pi never acknowledged: forget routes through it, tell the sender."""
        log.warning("UDP to %s:%d not acknowledged after %d tries: link down?", addr[0], addr[1], UDP_TRIES)
        self.event("Pi at %s:%d not answering: a text did not get through" % addr)
        with self.lock:
            for d in (self.directory, self.netdir):
                for k in [k for k, e in d.items() if e.get("peer") == addr]:
                    del d[k]
        self.update_remote_lists()
        if obj.get("type") != "msg" or obj.get("to") == "ALL":
            return  # a lost delivery report or @ALL: nobody to tell
        src = obj.get("src")
        where = self.lookup(src) if src else None
        if not where or where[0] != "link":
            return  # the sender is not on one of our nets: the Pi before us tells it, if it can
        dest = obj.get("tonet") and ("net " + obj["tonet"]) or obj.get("to")
        where[1].inject("@%s [bridge: link to %s down, not delivered]" % (src, dest), {"kind": "notice"})

    def _check_silent(self, now):
        quiet = []
        with self.lock:
            for link, reps in self.matrix.items():
                for rep, r in reps.items():
                    if now - r["t"] >= REPORT_SILENT_S and not r.get("silent"):
                        r["silent"] = True
                        quiet.append((link.netcall, rep, now - r["t"]))
                    elif now - r["t"] < REPORT_SILENT_S:
                        r["silent"] = False
            for link in self.links:
                if link.last_rx and now - link.last_rx >= 20 and not getattr(link, "usb_quiet", False):
                    link.usb_quiet = True
                    quiet.append((link.netcall, None, now - link.last_rx))
                elif link.last_rx and now - link.last_rx < 20 and getattr(link, "usb_quiet", False):
                    link.usb_quiet = False
                    self.events.append({"t": now, "net": link.netcall or "",
                                        "text": "bridge node %s on %s answering again" % (link.mycall, link.label)})
        for net, rep, age in quiet:
            if rep:
                self.event("net %s: no link report from %s for %.0f s (off the net, or out of the bridge's range)"
                           % (net, rep, age), net)
            else:
                self.event("bridge node on the Pi has sent nothing over USB for %.0f s (unplugged or hung?)" % age,
                           net)

    def status(self):
        lines = ["bridge %s (fhbridge %s)" % (self.name, VERSION)]
        for l in self.links:
            lines.append("  node %s: %s on %s, %d calls, queue %d, bad frames %d" % (
                l.label, l.mycall, l.netcall, len(l.calls), len(l.queue), l.bad_frames))
        for c, e in sorted(self.directory.items()):
            lines.append("  remote %-8s net %-10s via %s:%d dist %d, %.0f s ago" % (
                c, e["net"], e["peer"][0], e["peer"][1], e["dist"], time.time() - e["seen"]))
        for n, e in sorted(self.netdir.items()):
            lines.append("  net    %-10s via %s:%d dist %d" % (n, e["peer"][0], e["peer"][1], e["dist"]))
        return "\n".join(lines)

# ---- Web page: link matrix and positions (--web) ------------------------------

PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>FH-TDMA links</title>
<style>
:root { --bg:#fff; --fg:#1b1f24; --mut:#667; --line:#d8dce2; --good:#1a7f37; --ok:#9a6700; --bad:#cf222e; --cell:#f6f8fa;
  --goodbg:#dafbe1; --okbg:#fff1c2; --badbg:#ffd8d3; }
@media (prefers-color-scheme: dark) { :root { --bg:#0d1117; --fg:#e6edf3; --mut:#8b949e; --line:#30363d;
  --good:#3fb950; --ok:#d29922; --bad:#f85149; --cell:#161b22; --goodbg:#12361e; --okbg:#3b2e0a; --badbg:#4a1714; } }
body { background:var(--bg); color:var(--fg); font:14px/1.4 system-ui, sans-serif; margin:16px; }
h1 { font-size:18px; margin:0 0 4px; } h2 { font-size:16px; margin:24px 0 6px; }
.mut { color:var(--mut); } .wrap { overflow-x:auto; } .warn { color:var(--ok); font-weight:600; }
.cols { display:flex; flex-wrap:wrap; gap:24px; align-items:flex-start; }
table { border-collapse:collapse; font-variant-numeric:tabular-nums; }
th, td { border:1px solid var(--line); padding:4px 6px; text-align:center; white-space:nowrap; }
th { background:var(--cell); font-weight:600; } td.n { text-align:left; font-weight:600; background:var(--cell); }
td.g { color:var(--good); background:var(--goodbg); font-weight:600; }
td.o { color:var(--ok); background:var(--okbg); font-weight:600; }
td.b { color:var(--bad); background:var(--badbg); font-weight:600; }
td.x { color:var(--mut); } td.g small, td.o small, td.b small { color:var(--fg); font-weight:400; }
.old { opacity:.35; } .agb { color:var(--bad); font-weight:600; } .ago { color:var(--ok); font-weight:600; }
small { display:block; font-size:11px; color:var(--mut); }
#live { display:inline-block; padding:2px 8px; border-radius:10px; font-size:12px; font-weight:600; }
#live.on { background:var(--goodbg); color:var(--good); } #live.off { background:var(--badbg); color:var(--bad); }
#ev { max-height:340px; overflow-y:auto; border:1px solid var(--line); padding:4px 8px; font-variant-numeric:tabular-nums; }
#ev div { padding:1px 0; } #ev .t { color:var(--mut); display:inline-block; min-width:5.5em; }
#ev .m { color:var(--good); display:inline-block; min-width:4.5em; font-weight:600; }
button { font:inherit; padding:2px 10px; }
</style></head><body>
<h1>FH-TDMA links <span class="mut" id="who"></span> <span id="live">connecting</span></h1>
<div class="mut">Updates every 2 s; ages count up live. Rows send, columns hear. Each cell: % of packets heard, RSSI dBm / SNR dB.
Green 90%+, amber 60-89%, red below; ? = share not known yet. Faded = probably old: the column's node has sent no report for
over <span id="sil">150</span> s, or the cell hasn't changed for 3 minutes (a node that left stays in the others' reports for up to 5 minutes).</div>
<div id="bn"></div>
<div class="cols">
 <div><h2>On the net (bridge node's directory)</h2><div class="wrap" id="mem"></div></div>
 <div style="flex:1;min-width:320px"><h2>Events <button id="mark">Mark now</button> <button id="unmark">Clear mark</button></h2>
  <div class="mut" id="markinfo">Press Mark when you start a test (restart, unplug, walk away): events then show the time since the mark.</div>
  <div id="ev"></div></div>
</div>
<div id="nets"></div>
<h2>Positions</h2><div class="wrap" id="pos"></div>
<script>
let D=null, got=0, okAt=0, mark=+localStorage.getItem("fhmark")||0;
function esc(s){return String(s).replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));}
function cls(p){return p<0?"x":p>=90?"g":p>=60?"o":"b";}
function dur(s){s=Math.max(0,Math.round(s));if(s<120)return s+" s";const m=Math.floor(s/60);if(m<120)return m+" min "+(s%60)+" s";return Math.floor(m/60)+" h "+(m%60)+" min";}
function mmss(s){const neg=s<0;s=Math.abs(Math.round(s));return (neg?"-":"+")+Math.floor(s/60)+":"+String(s%60).padStart(2,"0");}
function hms(ms){return new Date(ms).toLocaleTimeString([], {hour12:false});}
function agecls(a,warn,bad){return a>=bad?"agb":a>=warn?"ago":"";}
function posCell(d,c,x){const p=(d.positions||{})[c];
  if(!p) return "<td class=x>none in the last hour</td>";
  const a=p.age+x; return "<td class='"+agecls(a,120,300)+"'>"+dur(a)+" ago</td>";}
function offCell(ms){if(ms==null)return "<td class=x>not known</td>";const ao=Math.abs(ms)/1000;
  return "<td class='"+(ao>=0.5?"b":ao>=0.005?"o":"g")+"'>"+(ms<0?"-":"+")+ao.toFixed(3)+" s</td>";}
function gpsCells(d,c){const p=(d.positions||{})[c], g=p&&p.gps;
  if(!p) return "<td class=x>.</td><td class=x>.</td><td class=x>.</td>";
  if(!g) return "<td class=x colspan=3>sender's firmware is older than 0.35.0</td>";
  const fx=g.fixed?"<td class=x>fixed position</td>":"<td class="+(g.fix?"g":"b")+">"+(g.fix?"fix":"no fix")+"<small>"+g.sats+" sats, HDOP "+g.hdop.toFixed(1)+"</small></td>";
  return fx+(g.pps==null?"<td class=x>?</td>":"<td class="+(g.pps?"g":"b")+">"+(g.pps?"yes":"no")+"</td>")+offCell(g.off_ms);}
function gpsSelf(n){const g=n.gps||{};
  if(!Object.keys(g).length) return "<td class=x colspan=3>see GPS above</td>";
  return "<td class="+(g.fix==="yes"?"g":"b")+">"+(g.fix==="yes"?"fix":"no fix")+"<small>"+(g.sats!=null?g.sats:"?")+" sats, HDOP "+(g.hdop!=null?g.hdop.toFixed(1):"?")+"</small></td>"+
    "<td class="+(g.pps&&g.pps_ms<2000?"g":"b")+">"+(g.pps&&g.pps_ms<2000?"yes":"no")+"</td>"+offCell(g.net_off==null?null:Math.round(g.net_off*1000));}
function gpsBox(n,x){
  const g=n.gps||{}; if(n.gps_age==null) return "<p class=mut>GPS of "+esc(n.call||"the bridge node")+": no answer to <code>gps</code> yet (asked every 10 s).</p>";
  const a=n.gps_age+x, cell=(k,v,c)=>"<td class='"+(c||"")+"'><small>"+k+"</small>"+v+"</td>";
  let t="<h2>GPS of bridge node "+esc(n.call||"?")+" <small style='display:inline' class='"+agecls(a,25,60)+"'>read "+dur(a)+" ago</small></h2><table><tr>";
  t+=cell("fix", g.fix?esc(g.fix):"?", g.fix==="yes"?"g":g.fix?"b":"");
  t+=cell("sats", g.sats!=null?g.sats:"?", g.sats==null?"":g.sats>=6?"g":g.sats>=4?"o":"b");
  t+=cell("HDOP", g.hdop!=null?g.hdop.toFixed(1):"?", g.hdop==null?"":g.hdop<=2?"g":g.hdop<=5?"o":"b");
  t+=cell("PPS", g.pps?g.pps+" pulses, last "+g.pps_ms+" ms ago":esc(g.pps_note||"?"), g.pps&&g.pps_ms<2000?"g":"b");
  if(g.net_off!=null){const o=g.net_off, ao=Math.abs(o);
    t+=cell("net time vs this GPS", (o<0?"-":"+")+ao.toFixed(3)+" s", ao>=0.5?"b":ao>=0.005?"o":"g");
    t+=cell("leap-second fix", g.leap_fix+" s", g.leap_fix?"o":"");
    t+=cell("late NMEA ignored", g.late, "");}
  else t+=cell("net time vs this GPS","not known (not synced, or no PPS pairing yet)","x");
  t+=cell("GPS UTC", g.utc?esc(g.utc):"none", "");
  t+=cell("NMEA ok / bad", g.ok!=null?g.ok+" / "+g.bad:"?", g.nodata?"b":"");
  t+="</tr></table><small>From the bridge node's own <code>gps</code> command. A whole second in &quot;net time vs this GPS&quot; means the net and this GPS disagree on the second. Other boards' GPS comes in their position reports (firmware 0.35.0 or later), so it is as old as &quot;its last position&quot; in the table below.</small>";
  return t;}
function draw(){
  const now=Date.now(), x=(now-got)/1000, live=document.getElementById("live");
  const off=!okAt||now-okAt>6000;
  live.className=off?"off":"on";
  live.textContent=off?(okAt?"no contact with the Pi for "+dur((now-okAt)/1000):"no contact with the Pi"):"live";
  if(!D) return;
  const d=D, SIL=d.silent_s||150;
  document.getElementById("sil").textContent=SIL;
  document.getElementById("who").textContent="- bridge "+d.bridge+" (fhbridge "+d.version+")";
  // Bridge node(s) and what the page can see
  let b="", m="";
  (d.nodes||[]).forEach(n=>{
    const rx=n.rx_age==null?null:n.rx_age+x;
    b+="<p>Bridge node <b>"+esc(n.call||"?")+"</b> on net <b>"+esc(n.net||"?")+"</b>"+(n.fw?" (firmware "+esc(n.fw)+")":"")+
       ", port "+esc(n.port)+", last line over USB <span class='"+agecls(rx||0,10,20)+"'>"+(rx==null?"never":dur(rx)+" ago")+"</span>.</p>";
    if(n.usb_error!=null) b+="<p class=warn>Can't read the bridge node over USB for "+dur((n.usb_down||0)+x)+" ("+esc(n.usb_error)+"). fhbridge is reopening the port every 2 s; everything below is old until it's back. If this lasts, check the cable and power.</p>";
    else if(rx==null||rx>=20) b+="<p class=warn>The bridge node isn't talking over USB: everything below is old. Check the cable, or restart fhbridge.</p>";
    b+=gpsBox(n,x);
    if(!n.call) return;
    const r=(d.nets[n.net]||{})[n.call.toUpperCase()];
    if(!r) b+="<p class=warn>Bridge node "+esc(n.call)+" has sent no link report of its own: it is probably not on the net (check <code>status</code> on it). Only nets and nodes it hears appear here.</p>";
    else if(r.age+x>SIL) b+="<p class=warn>Bridge node "+esc(n.call)+" last sent its own link report "+dur(r.age+x)+" ago: it has probably dropped off the net, so this page is out of date. Check <code>status</code> and <code>who</code> on it.</p>";
    const reps=d.nets[n.net]||{}, calls=Object.keys(n.members||{}).sort();
    m+="<table><tr><th>call</th><th>listed for</th><th>bridge node hears it</th><th>its last link report</th><th>its last position</th><th>GPS</th><th>PPS</th><th>net time vs its GPS</th></tr>";
    const mine=(reps[n.call.toUpperCase()]||{}).hears||{};
    calls.forEach(c=>{const r=reps[c], a=r?r.age+x:null, v=mine[c];
      m+="<tr><td class=n>"+esc(c)+"</td><td>"+dur(n.members[c]+x)+"</td>"+
         (c===n.call.toUpperCase()?"<td class=x>-</td>":!v?"<td class=x>.</td>":"<td class="+cls(v[2])+">"+(v[2]<0?"?":v[2]+"%")+"<small>"+v[0]+" / "+v[1].toFixed(1)+"</small></td>")+
         "<td class='"+(a==null?"":agecls(a,90,SIL))+"'>"+
         (a==null?"<span class=mut>none heard</span>":dur(a)+" ago")+"</td>"+posCell(d,c,x)+(c===n.call.toUpperCase()?gpsSelf(n):gpsCells(d,c))+"</tr>";});
    m+="</table><small>"+calls.length+" on net "+esc(n.net)+" (bridge node asked every 5 s; listed for = since fhbridge first saw it listed)</small>";
  });
  document.getElementById("bn").innerHTML=b;
  document.getElementById("mem").innerHTML=m||"<p class=mut>No directory from the bridge node yet.</p>";
  // Events
  const evs=d.events||[];
  let e="";
  evs.forEach(v=>{const at=got-(v.ago*1000);
    e+="<div><span class=t>"+hms(at)+"</span>"+(mark?"<span class=m>"+mmss((at-mark)/1000)+"</span>":"")+esc(v.text)+"</div>";});
  const evd=document.getElementById("ev");
  if(evd.dataset.k!==String(evs.length)+(evs[0]||{}).text+mark){evd.innerHTML=e||"<span class=mut>No events yet.</span>";evd.dataset.k=String(evs.length)+(evs[0]||{}).text+mark;}
  document.getElementById("markinfo").textContent=mark?"Mark set at "+hms(mark)+" ("+dur((now-mark)/1000)+" ago). Green times are from the mark.":
    "Press Mark when you start a test (restart, unplug, walk away): events then show the time since the mark.";
  // Link matrices
  let h="";
  const nets=Object.keys(d.nets).sort();
  if(!nets.length) h="<p class=mut>No link reports yet (nodes send one about once a minute; firmware 0.33.0 or later).</p>";
  for(const net of nets){
    const reps=d.nets[net], cols=Object.keys(reps).sort(), rows=new Set(cols);
    cols.forEach(c=>Object.keys(reps[c].hears).forEach(r=>rows.add(r)));
    h+="<h2>Net "+esc(net)+"</h2><div class=wrap><table><tr><th></th>";
    cols.forEach(c=>{const a=reps[c].age+x;
      h+="<th class='"+(a>SIL?"old":"")+"'>"+esc(c)+"<small class='"+agecls(a,90,SIL)+"'>"+dur(a)+" ago</small></th>";});
    h+="</tr>";
    [...rows].sort().forEach(r=>{
      const own=reps[r], silent=!own||own.age+x>SIL;
      h+="<tr><td class=n>"+esc(r)+(silent?"<small class=agb>"+(own?"no report for "+dur(own.age+x):"no report heard")+"</small>":"")+"</td>";
      cols.forEach(c=>{
        if(c===r){h+="<td class=x>-</td>";return;}
        const v=reps[c].hears[r];
        if(!v){h+="<td class=x>.</td>";return;}
        const st=((reps[c].still||{})[r]||0)+x, old=reps[c].age+x>SIL||st>=180;
        h+="<td class='"+cls(v[2])+(old?" old":"")+"' title='"+(old?"unchanged for "+dur(st)+": may be old":"changed "+dur(st)+" ago")+"'>"+
           (v[2]<0?"?":v[2]+"%")+"<small>"+v[0]+" / "+v[1].toFixed(1)+"</small></td>";
      });
      h+="</tr>";
    });
    h+="</table></div>";
  }
  document.getElementById("nets").innerHTML=h;
  const ps=Object.keys(d.positions).sort();
  let t="<table><tr><th>call</th><th>net</th><th>lat</th><th>lon</th><th>alt m</th><th>RSSI / SNR at bridge</th><th>heard</th></tr>";
  ps.forEach(c=>{const p=d.positions[c], a=p.age+x;
    t+="<tr class='"+(a>300?"old":"")+"'><td class=n>"+esc(c)+"</td><td>"+esc(p.net)+"</td><td>"+p.lat.toFixed(5)+"</td><td>"+p.lon.toFixed(5)+
       "</td><td>"+p.alt.toFixed(0)+"</td><td>"+p.rssi.toFixed(0)+" / "+p.snr.toFixed(1)+"</td><td class='"+agecls(a,120,300)+"'>"+dur(a)+" ago</td></tr>";});
  document.getElementById("pos").innerHTML=ps.length?t+"</table>":"<p class=mut>No positions heard in the last hour.</p>";
}
function load(){fetch("links.json",{cache:"no-store"}).then(r=>r.json()).then(j=>{D=j;got=okAt=Date.now();draw();}).catch(()=>draw());}
document.getElementById("mark").onclick=()=>{mark=Date.now();localStorage.setItem("fhmark",mark);draw();};
document.getElementById("unmark").onclick=()=>{mark=0;localStorage.removeItem("fhmark");draw();};
load(); setInterval(load,2000); setInterval(draw,1000);
</script></body></html>
"""


def start_web(bridge, addr):
    """Serve the link page (/) and its data (/links.json) on addr, e.g. 0.0.0.0:8080."""
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path.split("?")[0] in ("/", "/index.html"):
                body, ctype = PAGE.encode("utf-8"), "text/html; charset=utf-8"
            elif self.path.split("?")[0] == "/links.json":
                body, ctype = json.dumps(bridge.snapshot()).encode("utf-8"), "application/json"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, fmt, *args):
            log.debug("web %s " + fmt, self.address_string(), *args)

    host, port = addr.rsplit(":", 1)
    srv = ThreadingHTTPServer((host, int(port)), Handler)
    threading.Thread(target=srv.serve_forever, name="web", daemon=True).start()
    return srv


def main():
    ap = argparse.ArgumentParser(description="FH-TDMA LoRa bridge for a Raspberry Pi")
    ap.add_argument("--node", action="append", default=[], help="serial port of a node (repeat for more nets)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--name", default=socket.gethostname(), help="this bridge's name (unique among the Pis)")
    ap.add_argument("--listen", help="UDP address for other Pis, e.g. 0.0.0.0:4790")
    ap.add_argument("--peer", action="append", default=[], help="another Pi, host:port (repeat)")
    ap.add_argument("--log-dir", default=os.path.expanduser("~/fhbridge-logs"))
    ap.add_argument("--web", help="serve the link page on this address, e.g. 0.0.0.0:8080")
    ap.add_argument("--no-auto-on", action="store_true", help="don't send 'set bridge on' to the nodes")
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args()
    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    if not a.node:
        ap.error("give at least one --node")
    import serial  # pyserial; imported here so the tests run without it
    os.makedirs(a.log_dir, exist_ok=True)
    b = Bridge(a.name, a.listen, a.peer, a.log_dir)
    for port in a.node:
        def opener(port=port):
            return serial.Serial(port, a.baud, timeout=1)
        try:
            s = opener()
        except Exception as e:  # board not plugged in yet: keep trying
            log.warning("%s: %s; will keep trying", port, e)
            s = None
        b.add_node(os.path.basename(port), s, not a.no_auto_on, opener)
    if a.web:
        start_web(b, a.web)
        log.info("link page on http://%s/", a.web)
    log.info("fhbridge %s running as %s, %d node(s), %d peer(s)", VERSION, a.name, len(a.node), len(a.peer))
    try:
        while True:
            time.sleep(60)
            log.info(b.status())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
