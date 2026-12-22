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
import csv
import json
import logging
import os
import socket
import threading
import time

VERSION = "1.2.4"
MAX_HOPS = 4            # Pi-to-Pi hops a message or directory entry may travel
DIR_EXPIRE_S = 120      # forget a remote call not advertised for this long
SEEN_KEEP_S = 600       # remember message IDs this long (duplicate filter)
DONE_TIMEOUT_S = 90     # give up waiting for a node's DONE after this long
SEND_RETRY_S = 3        # node said ERR (busy): try again after this long
SEND_TRIES = 6
UNKNOWN_HOLDOFF_S = 600  # "not found" reply at most this often per sender+call
MAX_REMOTE = 32          # calls a node can acknowledge for (bridge.h MAX_REMOTE)
TEXT_MAX = 200           # MSG_TEXT_MAX in the firmware
MAX_NETS = 8             # nets one "#NETB,NETC" prefix may name
LINKS_KEEP_S = 200       # link reports older than this drop off the web page (3 missed reports)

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


# ---- One LoRa node on a serial port ------------------------------------------

class NodeLink:
    """A node in bridge mode. stream needs readline() -> bytes, write(bytes), flush()."""

    def __init__(self, bridge, label, stream, auto_on=True):
        self.bridge = bridge
        self.label = label
        self.stream = stream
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
        self.alive = True
        if auto_on:
            self.write_raw("set bridge on")
        threading.Thread(target=self._reader, name="node-" + label, daemon=True).start()

    # -- output
    def write_raw(self, line):
        with self.wlock:
            try:
                self.stream.write((line + "\r").encode("ascii", "replace"))
                self.stream.flush()
            except Exception as e:  # unplugged
                log.warning("%s: write failed: %s", self.label, e)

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

    # -- input
    def _reader(self):
        while self.alive:
            try:
                raw = self.stream.readline()
            except Exception as e:
                log.warning("%s: read failed: %s", self.label, e)
                time.sleep(1)
                continue
            if not raw:
                time.sleep(0.05)
                continue
            line = raw.decode("ascii", "replace").strip()
            if not line:
                continue
            body = parse(line)
            if body is None:
                if "$FHB," in line:
                    self.bad_frames += 1
                    self.bridge.logline("BAD %s %s" % (self.label, line))
                else:
                    self.bridge.logline("--- %s %s" % (self.label, line))
                continue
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
                self.fw, self.mycall, self.netcall, self.band = f[2], f[3].upper(), f[4].upper(), f[5]
                if first:
                    log.info("%s: node %s on net %s (%s, firmware %s)", self.label, self.mycall, self.netcall,
                             self.band, self.fw)
                self.remote_sent = None  # the node may have rebooted: send REMOTE again
                self.bridge.directory_changed()
        elif kind == "DIR":
            self.calls = set(c.upper() for c in body.split(",")[2:] if c)
            self.bridge.directory_changed()
        elif kind == "TXT":
            f = body.split(",", 5)
            if len(f) == 6:
                self.bridge.on_text(self, f[2].upper(), f[5])
        elif kind == "POS":
            f = body.split(",")
            if len(f) >= 8:
                self.bridge.on_pos(self, f[2:8])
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
        self.dir_interval = dir_interval
        self.last_dir = 0.0
        self.log_dir = log_dir
        self.log_lock = threading.Lock()
        self.matrix = {}               # node link -> reporter call -> {"t", "hears": {call: [rssi, snr, pct]}}
        self.last_pos = {}             # call -> {"net", "lat", "lon", "alt", "rssi", "snr", "t"}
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

    @property
    def udp_port(self):
        return self.sock.getsockname()[1] if self.sock else None

    def add_node(self, label, stream, auto_on=True):
        link = NodeLink(self, label, stream, auto_on)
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

    def on_pos(self, link, f):
        call, lat, lon, alt, rssi, snr = f
        try:
            with self.lock:
                self.last_pos[call.upper()] = {"net": link.netcall, "lat": float(lat), "lon": float(lon),
                                               "alt": float(alt), "rssi": float(rssi), "snr": float(snr),
                                               "t": time.time()}
        except ValueError:
            pass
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
            if part == 0 or r is None:
                r = net[reporter] = {"t": now, "hears": {}}
            r["t"] = now
            for it in items:
                f = it.split(":")
                if len(f) != 4:
                    continue
                try:
                    v = [int(f[1]), float(f[2]), int(f[3])]
                except ValueError:
                    continue
                r["hears"][f[0].upper()] = v
                rows.append([f[0].upper()] + v)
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
                        live[rep] = {"age": round(now - r["t"]), "hears": dict(r["hears"])}
            nets = {n: v for n, v in nets.items() if v}
            pos = {c: dict(p, age=round(now - p["t"])) for c, p in self.last_pos.items() if now - p["t"] < 3600}
            for p in pos.values():
                p.pop("t", None)
            nodes = [{"call": l.mycall or "", "net": l.netcall or ""} for l in self.links]
        return {"bridge": self.name, "version": VERSION, "nets": nets, "positions": pos, "nodes": nodes}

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
            self.counter += 1
            msg = {"type": "msg", "id": "%s:%d" % (self.name, self.counter), "hops": 0, "src": src,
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
        self.counter += 1
        msg = {"type": "msg", "id": "%s:%d" % (self.name, self.counter), "hops": 0, "src": src,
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
                self.counter += 1
                msg = {"type": "msg", "id": "%s:%d" % (self.name, self.counter), "hops": 0, "src": src,
                       "srcnet": link.netcall, "to": "ALL", "text": body, "origin": self.name}
                self.seen[msg["id"]] = time.time()
                self._deliver_all(msg, from_link=link, from_peer=None)
                continue
            if not self.lookup_net(net):
                missing.append(net)
                continue
            self.counter += 1
            msg = {"type": "msg", "id": "%s:%d" % (self.name, self.counter), "hops": 0, "src": src,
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
            self.counter += 1
            dlv = {"type": "dlv", "id": "%s:%d" % (self.name, self.counter), "hops": 0, "to": msg["src"],
                   "bynet": msg["tonet"], "heard": heard, "ref": msg["id"]}
            self.seen[dlv["id"]] = time.time()
            self._deliver(dlv)
            return
        if kind != "msg":
            return
        msg = meta["msg"]
        self.counter += 1
        dlv = {"type": "dlv", "id": "%s:%d" % (self.name, self.counter), "hops": 0, "to": msg["src"],
               "by": msg["to"], "ok": heard > 0, "net": link.netcall, "ref": msg["id"]}
        self.seen[dlv["id"]] = time.time()
        self._deliver(dlv)

    # -- UDP between Pis
    def _udp_send(self, obj, addr):
        if not self.sock:
            return
        obj = dict(obj, frm=self.name)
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
        if t == "dir":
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
                self._udp_send({"type": "dir", "entries": entries, "bridges": bridges, "nets": nets}, p)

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
            for l in list(self.links):
                l.pump()
            time.sleep(min(0.2, self.dir_interval / 4))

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
table { border-collapse:collapse; font-variant-numeric:tabular-nums; }
th, td { border:1px solid var(--line); padding:4px 6px; text-align:center; white-space:nowrap; }
th { background:var(--cell); font-weight:600; } td.n { text-align:left; font-weight:600; background:var(--cell); }
td.g { color:var(--good); background:var(--goodbg); font-weight:600; }
td.o { color:var(--ok); background:var(--okbg); font-weight:600; }
td.b { color:var(--bad); background:var(--badbg); font-weight:600; }
td.x { color:var(--mut); } td.g small, td.o small, td.b small { color:var(--fg); font-weight:400; }
small { display:block; font-size:11px; color:var(--mut); }
</style></head><body>
<h1>FH-TDMA links <span class="mut" id="who"></span></h1>
<div class="mut">Rows send, columns hear. Each cell: % of packets heard, RSSI dBm / SNR dB.
Green 90%+, amber 60-89%, red below; ? = share not known yet (a node's second report fills it in, about 2 min after it starts). Updates every 30 s.</div>
<div id="nets"></div>
<h2>Positions</h2><div class="wrap" id="pos"></div>
<script>
function esc(s){return String(s).replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));}
function cls(p){return p<0?"x":p>=90?"g":p>=60?"o":"b";}
function draw(d){
  document.getElementById("who").textContent="- bridge "+d.bridge+" (fhbridge "+d.version+")";
  let h="";
  const nets=Object.keys(d.nets).sort();
  if(!nets.length) h="<p class=mut>No link reports yet (nodes send one about once a minute; firmware 0.33.0 or later).</p>";
  // The page only knows what the bridge's own node hears: say so when that node looks off the net.
  (d.nodes||[]).forEach(n=>{
    if(!n.call) return;
    const r=(d.nets[n.net]||{})[n.call.toUpperCase()];
    if(!r) h+="<p class=warn>Bridge node "+esc(n.call)+" has sent no link report of its own: it is probably not on the net (check <code>status</code> on it). Only nets and nodes it hears appear here.</p>";
    else if(r.age>150) h+="<p class=warn>Bridge node "+esc(n.call)+" last sent its own link report "+r.age+" s ago: it has probably dropped off the net, so this page is out of date. Check <code>status</code> and <code>who</code> on it.</p>";
  });
  for(const net of nets){
    const reps=d.nets[net], cols=Object.keys(reps).sort(), rows=new Set(cols);
    cols.forEach(c=>Object.keys(reps[c].hears).forEach(x=>rows.add(x)));
    h+="<h2>Net "+esc(net)+"</h2><div class=wrap><table><tr><th></th>";
    cols.forEach(c=>h+="<th>"+esc(c)+"<small>"+reps[c].age+" s ago</small></th>");
    h+="</tr>";
    [...rows].sort().forEach(r=>{
      h+="<tr><td class=n>"+esc(r)+"</td>";
      cols.forEach(c=>{
        if(c===r){h+="<td class=x>-</td>";return;}
        const v=reps[c].hears[r];
        if(!v){h+="<td class=x>.</td>";return;}
        h+="<td class="+cls(v[2])+">"+(v[2]<0?"?":v[2]+"%")+"<small>"+v[0]+" / "+v[1].toFixed(1)+"</small></td>";
      });
      h+="</tr>";
    });
    h+="</table></div>";
  }
  document.getElementById("nets").innerHTML=h;
  const ps=Object.keys(d.positions).sort();
  let t="<table><tr><th>call</th><th>net</th><th>lat</th><th>lon</th><th>alt m</th><th>RSSI / SNR at bridge</th><th>age</th></tr>";
  ps.forEach(c=>{const p=d.positions[c];
    t+="<tr><td class=n>"+esc(c)+"</td><td>"+esc(p.net)+"</td><td>"+p.lat.toFixed(5)+"</td><td>"+p.lon.toFixed(5)+
       "</td><td>"+p.alt.toFixed(0)+"</td><td>"+p.rssi.toFixed(0)+" / "+p.snr.toFixed(1)+"</td><td>"+p.age+" s</td></tr>";});
  document.getElementById("pos").innerHTML=ps.length?t+"</table>":"<p class=mut>No positions heard in the last hour.</p>";
}
function load(){fetch("links.json",{cache:"no-store"}).then(r=>r.json()).then(draw).catch(()=>{});}
load(); setInterval(load,30000);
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
        s = serial.Serial(port, a.baud, timeout=1)
        b.add_node(os.path.basename(port), s, not a.no_auto_on)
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
