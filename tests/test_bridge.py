#!/usr/bin/env python3
"""Host test of fhbridge.py with simulated nodes (no radios, no pyserial needed).

  python3 tests/test_bridge.py

Each FakeNode speaks the node side of the $FHB protocol over a socket pair, the
way a node in `set bridge on` mode does over USB. The Pis talk real UDP on
127.0.0.1. Checks: frame checksum (same vector as test/host/test_bridgeframe.cpp in the firmware repo),
cross-net @CALL with delivery report, @ALL, unknown call, duplicate UDP message,
a ring of three Pis (no loops), two nets on one Pi, bad frames, retries when the
node is busy.
"""

import json
import socket
import threading
import time

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import fhbridge as fb  # noqa: E402

fb.SEND_RETRY_S = 0.3  # node busy: retry quickly in the test


class FakeNode:
    """The node end: answers SEND with SENT/DONE and lists its net in DIR."""

    def __init__(self, mycall, netcall, calls, busy_first=0):
        self.mycall, self.netcall, self.calls = mycall, netcall, [mycall] + calls
        self.a, b = socket.socketpair()
        self.stream = b.makefile("rwb", buffering=0)
        self.sent = []          # texts the bridge asked us to send into the net
        self.remote = []
        self.raw = []
        self.busy_left = busy_first
        self.lock = threading.Lock()
        threading.Thread(target=self._reader, daemon=True).start()
        self.hello()

    def out(self, body):
        self.a.sendall(("\r\n" + fb.build(body) + "\r\n").encode())

    def hello(self):
        self.out("FHB,HELLO,0.25.0,%s,%s,915" % (self.mycall, self.netcall))
        self.out(",".join(["FHB", "DIR"] + self.calls))

    def hear(self, src, text, seq=1):
        """Someone on our net sent a text: report it like the firmware does."""
        self.out("FHB,TXT,%s,%d,-80,%s" % (src, seq, text))

    def _reader(self):
        buf = b""
        while True:
            d = self.a.recv(4096)
            if not d:
                return
            buf += d
            while b"\r" in buf:
                line, buf = buf.split(b"\r", 1)
                line = line.decode().strip()
                if line:
                    self.raw.append(line)
                    self._handle(line)

    gps_net_off = "-1.000"

    def _handle(self, line):
        body = fb.parse(line)
        if body is None:
            if line.lstrip("\x03") == "gps":  # the firmware's `gps` answer (gps.cpp printStatus)
                self.a.sendall(("\r\nGPS bytes rx: 5120  sentences ok: 80  checksum fail: 1\r\n"
                                "UTC:  2026-12-23 19:58:01\r\n"
                                "Fix:  yes  lat 37.879300  lon -122.263600  alt 70.1 m\r\n"
                                "Sats: 9  HDOP: 1.1\r\nPPS:  1234 pulses, last 412 ms ago\r\n"
                                "Net:  net time %s s from this GPS; leap-second fix 0 s; late NMEA ignored 3\r\n"
                                % self.gps_net_off).encode())
            return
        f = body.split(",", 3)
        if f[1] == "SEND":
            mid, text = int(f[2]), f[3]
            if self.busy_left:
                self.busy_left -= 1
                self.out("FHB,SENT,%d,ERR,still waiting for acknowledgements" % mid)
                return
            with self.lock:
                self.sent.append(text)
            self.out("FHB,SENT,%d,OK" % mid)
            to, _ = fb.addressee(text)
            if to:
                ok = to in self.calls
                self.out("FHB,DONE,%d,%d%s" % (mid, 1 if ok else 0, "," + to if ok else ""))
            else:
                others = [c for c in self.calls if c != self.mycall]
                self.out(",".join(["FHB", "DONE", str(mid), str(len(others))] + others))
        elif f[1] == "REMOTE":
            self.remote = body.split(",")[2:]
        elif f[1] == "WHO":
            self.hello()


def wait_for(cond, what, timeout=5.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return
        time.sleep(0.02)
    raise AssertionError("timed out waiting for " + what)


def pis(names, links):
    """Bridges on 127.0.0.1 with free ports; links = pairs of indexes that peer."""
    socks = []
    for _ in names:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", 0))
        socks.append(s.getsockname()[1])
        s.close()
    out = []
    for i, n in enumerate(names):
        peers = ["127.0.0.1:%d" % socks[j] for a, b in links for j in ((b,) if a == i else (a,) if b == i else ())]
        out.append(fb.Bridge(n, "127.0.0.1:%d" % socks[i], peers, None, dir_interval=0.2))
    return out


def test_frames():
    assert fb.build("FHB,TXT,W6MRR,12,-87,@KD2ABC hi, there") == "$FHB,TXT,W6MRR,12,-87,@KD2ABC hi, there*4B"
    assert fb.parse("x $FHB,TXT,W6MRR,12,-87,@KD2ABC hi, there*4B\r\n") == "FHB,TXT,W6MRR,12,-87,@KD2ABC hi, there"
    assert fb.parse("$FHB,WHO*30") == "FHB,WHO"
    assert fb.parse("$FHB,WHO*31") is None
    assert fb.addressee("@kd2abc, hi") == ("KD2ABC", "hi")
    assert fb.addressee("hello") == (None, "hello")
    assert fb.net_prefix("#netb,NETC, hi there") == (["NETB", "NETC"], "hi there")
    assert fb.net_prefix("#SF-HAB") == (["SF-HAB"], "")
    assert fb.net_prefix("hello #NETB") == ([], "hello #NETB")
    print("1. frames and addressing OK")


def test_two_pis():
    a, b = pis(["PIA", "PIB"], [(0, 1)])
    na = FakeNode("BRA", "NETA", ["W6MRR", "N0XYZ"])
    nb = FakeNode("BRB", "NETB", ["KD2ABC"], busy_first=2)
    a.add_node("A0", na.stream)
    b.add_node("B0", nb.stream)
    wait_for(lambda: "KD2ABC" in na.remote and "W6MRR" in nb.remote, "directories")
    assert "ALL" in na.remote and "BRB" not in na.remote and "W6MRR" not in na.remote
    print("2. directory exchanged: node A acknowledges for", na.remote)

    na.hear("W6MRR", "@KD2ABC are you there?")
    wait_for(lambda: nb.sent, "text on net B")
    assert nb.sent[0] == "@KD2ABC <W6MRR@NETA> are you there?", nb.sent
    wait_for(lambda: na.sent, "delivery report on net A")
    assert na.sent[0] == "@W6MRR [KD2ABC got it on NETB]", na.sent
    print("3. @CALL across Pis, node B busy twice first:", nb.sent[0], "/", na.sent[0])

    nb.hear("KD2ABC", "@ALL net check")
    wait_for(lambda: len(na.sent) >= 2, "@ALL on net A")
    assert na.sent[1] == "<KD2ABC@NETB> net check", na.sent
    time.sleep(0.5)
    assert len(nb.sent) == 1, nb.sent  # not echoed back to its own net
    print("4. @ALL:", na.sent[1])

    na.hear("N0XYZ", "@NOBODY hello")
    wait_for(lambda: len(na.sent) >= 3, "not found reply")
    assert na.sent[2] == "@N0XYZ [bridge: NOBODY not found]", na.sent
    na.hear("N0XYZ", "@NOBODY again")
    time.sleep(0.4)
    assert len(na.sent) == 3, "not found is rate limited"
    print("5. unknown call:", na.sent[2])

    na.hear("W6MRR", "@N0XYZ local only")       # same net: radio did it, bridge stays out
    na.hear("BRA", "@KD2ABC from a bridge")    # a bridge's own text: never routed
    na.hear("W6MRR", "plain broadcast")         # broadcasts stay in their net
    time.sleep(0.5)
    assert len(nb.sent) == 1 and len(na.sent) == 3, (nb.sent, na.sent)
    print("6. local, bridge-sent and plain texts not routed")

    na.hear("W6MRR", "#NETB,NOWHERE status at 5")
    wait_for(lambda: len(nb.sent) >= 2 and len(na.sent) >= 5, "#NET text and replies")
    assert nb.sent[1] == "<W6MRR@NETA> status at 5", nb.sent
    assert "@W6MRR [bridge: net NOWHERE not found]" in na.sent[3:5], na.sent
    assert "@W6MRR [NETB: heard by 1]" in na.sent[3:5], na.sent
    na.hear("W6MRR", "#NETA own net only")
    time.sleep(0.4)
    assert len(nb.sent) == 2 and len(na.sent) == 5
    print("6b. #NET prefix:", nb.sent[1], "/", na.sent[3], "/", na.sent[4])

    # The same UDP message twice (as if it took two paths): delivered once.
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    b.peers.append(("127.0.0.1", s.getsockname()[1]))
    m = {"type": "msg", "id": "PIX:7", "hops": 1, "src": "AA1AA", "srcnet": "NETX", "to": "KD2ABC",
         "text": "dup test", "frm": "PIX"}
    for _ in range(2):
        s.sendto(json.dumps(m).encode(), ("127.0.0.1", b.udp_port))
    wait_for(lambda: len(nb.sent) >= 3, "dup test")
    time.sleep(0.4)
    assert [t for t in nb.sent if "dup test" in t] == ["@KD2ABC <AA1AA@NETX> dup test"], nb.sent
    print("7. duplicate UDP message delivered once")

    # Bad checksum from the node: counted, ignored.
    na.a.sendall(b"\r\n$FHB,TXT,W6MRR,1,-80,@KD2ABC bad*00\r\n")
    time.sleep(0.4)
    assert a.links[0].bad_frames == 1 and not any("bad" in t for t in nb.sent)
    print("8. bad frame ignored")


def test_ring():
    p = pis(["R1", "R2", "R3"], [(0, 1), (1, 2), (2, 0)])
    n = [FakeNode("BR%d" % i, "NET%d" % i, ["USER%d" % i]) for i in range(3)]
    for i in range(3):
        p[i].add_node("n%d" % i, n[i].stream)
    wait_for(lambda: all(len(x.remote) >= 3 for x in n), "ring directories")
    n[0].hear("USER0", "@ALL ring test")
    wait_for(lambda: n[1].sent and n[2].sent, "@ALL around the ring")
    time.sleep(1.0)
    assert n[1].sent == ["<USER0@NET0> ring test"] and n[2].sent == ["<USER0@NET0> ring test"], (n[1].sent, n[2].sent)
    assert not n[0].sent
    print("9. ring of 3 Pis: @ALL arrives once on each other net")
    n[1].hear("USER1", "@USER2 via ring")
    wait_for(lambda: len(n[2].sent) >= 2 and n[1].sent[1:], "ring @CALL")
    assert n[2].sent[1] == "@USER2 <USER1@NET1> via ring" and n[1].sent[1] == "@USER1 [USER2 got it on NET2]"
    print("10. ring @CALL and report:", n[2].sent[1], "/", n[1].sent[1])
    n[2].hear("USER2", "#NET0,NET1 two nets")
    wait_for(lambda: len(n[0].sent) >= 1 and len(n[1].sent) >= 3 and len(n[2].sent) >= 4, "ring #NET0,NET1")
    time.sleep(0.6)
    assert n[0].sent == ["<USER2@NET2> two nets"] and n[1].sent[2] == "<USER2@NET2> two nets", (n[0].sent, n[1].sent)
    assert sorted(n[2].sent[2:]) == ["@USER2 [NET0: heard by 1]", "@USER2 [NET1: heard by 1]"], n[2].sent
    print("10b. ring #NET0,NET1: once on each, two reports")


def test_one_pi_two_nets():
    b = fb.Bridge("SOLO", None, (), None, dir_interval=0.2)
    n1 = FakeNode("BR1", "SF-HAB", ["W6MRR"])
    n2 = FakeNode("BR2", "EASTBAY", ["KD2ABC"])
    b.add_node("ttyUSB0", n1.stream)
    b.add_node("ttyUSB1", n2.stream)
    wait_for(lambda: "KD2ABC" in n1.remote and "W6MRR" in n2.remote, "local REMOTE lists")
    n2.hear("KD2ABC", "@W6MRR one Pi, two nets")
    wait_for(lambda: n1.sent and n2.sent, "local routing")
    assert n1.sent[0] == "@W6MRR <KD2ABC@EASTBAY> one Pi, two nets"
    assert n2.sent[0] == "@KD2ABC [W6MRR got it on SF-HAB]"
    assert all(l.lstrip("\x03").startswith("set bridge on") or "$FHB," in l for l in n1.raw[:1])
    print("11. one Pi, two nets:", n1.sent[0], "/", n2.sent[0])


def test_links_page():
    import tempfile
    import urllib.request
    d = tempfile.mkdtemp()
    b = fb.Bridge("SOLO", None, (), d, dir_interval=0.2)
    n = FakeNode("BR1", "SF-HAB", ["W6MRR-9", "W6MRR-14"])
    b.add_node("ttyUSB0", n.stream)
    n.out("FHB,LNK,W6MRR-9,0/2,W6MRR-14:-48:12.0:98,BR1:-60:9.5:-1")
    n.out("FHB,LNK,W6MRR-9,1/2,W6MRR-17:-70:4.0:75")
    n.out("FHB,LNK,W6MRR-14,0/1,W6MRR-9:-50:11.8:97")
    n.out("FHB,POS,W6MRR-9,37.879300,-122.263600,70,-48,12.0")
    wait_for(lambda: len(b.snapshot()["nets"].get("SF-HAB", {})) == 2 and b.snapshot()["positions"], "link reports")
    m = b.snapshot()["nets"]["SF-HAB"]
    assert m["W6MRR-9"]["hears"] == {"W6MRR-14": [-48, 12.0, 98], "BR1": [-60, 9.5, -1], "W6MRR-17": [-70, 4.0, 75]}, m
    n.out("FHB,LNK,W6MRR-9,0/1,W6MRR-14:-49:12.0:99")  # a new report replaces the old one
    wait_for(lambda: len(b.snapshot()["nets"]["SF-HAB"]["W6MRR-9"]["hears"]) == 1, "new report replaces")
    rows = open(os.path.join(d, "links.csv")).read().splitlines()
    assert rows[0] == "utc,net,heard_by,call,rssi,snr,pct_heard" and len(rows) == 6, rows
    # A report from before the node said its net goes under that net once it's known.
    link = b.links[0]
    link.netcall = None
    b.on_links(link, "W6MRR-17", 0, 1, ["W6MRR-9:-70:4.0:80"])
    assert "?" in b.snapshot()["nets"], b.snapshot()["nets"].keys()
    link.netcall = "SF-HAB"
    nets = b.snapshot()["nets"]
    assert "?" not in nets and "W6MRR-17" in nets["SF-HAB"], nets.keys()
    srv = fb.start_web(b, "127.0.0.1:0")
    port = srv.server_address[1]
    page = urllib.request.urlopen("http://127.0.0.1:%d/" % port).read().decode()
    data = json.loads(urllib.request.urlopen("http://127.0.0.1:%d/links.json" % port).read())
    assert "FH-TDMA links" in page and data["nets"]["SF-HAB"]["W6MRR-14"]["hears"]["W6MRR-9"][2] == 97
    srv.shutdown()
    print("12. link reports: links.csv %d rows, page and links.json served" % (len(rows) - 1))


def test_live_page():
    fb.WHO_EVERY_S = 0.2
    fb.REPORT_SILENT_S = 0.6
    b = fb.Bridge("SOLO", None, (), None, dir_interval=0.2)
    n = FakeNode("BR1", "SF-HAB", ["W6MRR-9"])
    b.add_node("ttyUSB0", n.stream)
    wait_for(lambda: any("WHO" in r for r in n.raw), "bridge asks the node for HELLO/DIR")
    wait_for(lambda: b.snapshot()["nodes"][0]["members"], "members")
    n.out("FHB,DIR,BR1,W6MRR-9,W6MRR-14")
    wait_for(lambda: any("W6MRR-14 joined" in e["text"] for e in b.snapshot()["events"]), "join event")
    n.out("FHB,DIR,BR1,W6MRR-14")
    wait_for(lambda: any("W6MRR-9 left" in e["text"] for e in b.snapshot()["events"]), "leave event")
    # Same numbers in two reports: the cell's 'still' age keeps growing; a change resets it.
    n.out("FHB,LNK,W6MRR-14,0/1,BR1:-50:11.0:99")
    wait_for(lambda: "W6MRR-14" in b.snapshot()["nets"].get("SF-HAB", {}), "report")
    time.sleep(1.1)
    n.out("FHB,LNK,W6MRR-14,0/1,BR1:-50:11.0:99,W6MRR-9:-70:3.0:50")
    wait_for(lambda: "W6MRR-9" in b.snapshot()["nets"]["SF-HAB"]["W6MRR-14"]["hears"], "second report")
    st = b.snapshot()["nets"]["SF-HAB"]["W6MRR-14"]["still"]
    assert st["BR1"] >= 1 and st["W6MRR-9"] == 0, st
    ev = [e["text"] for e in b.snapshot()["events"]]
    assert any("first link report from W6MRR-14" in t for t in ev) and any("again, after" in t for t in ev), ev
    # The silent check runs on the WHO timer.
    wait_for(lambda: any("no link report from W6MRR-14" in e["text"] for e in b.snapshot()["events"]), "silent event")
    # The bridge node moves to another net: the old net's reports go.
    n.netcall = "EASTBAY"
    n.hello()
    wait_for(lambda: "SF-HAB" not in b.snapshot()["nets"] and any("moved from net SF-HAB" in e["text"]
             for e in b.snapshot()["events"]), "net change clears reports")
    fb.WHO_EVERY_S, fb.REPORT_SILENT_S = 5, 150
    print("13. live page: WHO polling, join/leave/silent/net-change events, frozen cells")


class BrokenPort:
    """A serial port whose board lost power: every read and write fails."""

    def readline(self):
        raise OSError("device reports readiness to read but returned no data")

    def write(self, b):
        raise OSError("write failed")

    def flush(self):
        pass

    def close(self):
        pass


def test_port_reopen():
    fb.REOPEN_S = 0.2
    fb.WHO_EVERY_S = 0.2  # the next WHO write finds the broken port
    b = fb.Bridge("SOLO", None, (), None, dir_interval=0.2)
    n1 = FakeNode("BR1", "SF-HAB", ["W6MRR-9"])
    state = {"tries": 0, "node": None}

    def opener():
        state["tries"] += 1
        if state["tries"] < 3:
            raise OSError("no such device")  # still powered off
        state["node"] = FakeNode("BR1", "SF-HAB", ["W6MRR-9", "W6MRR-14"])
        return state["node"].stream

    link = b.add_node("ttyUSB0", n1.stream, opener=opener)
    wait_for(lambda: link.mycall == "BR1", "hello")
    link.stream = BrokenPort()  # the board is power cycled
    wait_for(lambda: b.snapshot()["nodes"][0]["usb_error"], "port failure shown")
    wait_for(lambda: state["node"] is not None and b.snapshot()["nodes"][0]["usb_error"] is None, "port reopened")
    wait_for(lambda: any("set bridge on" in r for r in state["node"].raw), "bridge mode set again")
    wait_for(lambda: "W6MRR-14" in b.snapshot()["nodes"][0]["members"], "directory again")
    ev = [e["text"] for e in b.snapshot()["events"]]
    assert any("failed" in t for t in ev) and any("open again" in t for t in ev), ev
    # Port missing when fhbridge starts: keeps trying.
    state["tries"] = 0
    link2 = b.add_node("ttyUSB1", None, opener=opener)
    wait_for(lambda: link2.stream is not None and link2.usb_error is None, "port opened late")
    fb.WHO_EVERY_S = 5
    print("14. bridge node power cycled: port reopened, bridge mode and directory back")


class SleepyNode(FakeNode):
    """Still booting when the port opens: misses the first `set bridge on`, and until bridge
    mode is on answers no $FHB frame (the firmware ignores them outside bridge mode)."""

    def __init__(self, *a, **k):
        self.bridge_ons = 0
        self.on = False
        self.hello = lambda: FakeNode.hello(self) if self.on else None
        super().__init__(*a, **k)

    def _handle(self, line):
        if line.lstrip("\x03") == "set bridge on":
            self.bridge_ons += 1
            self.on = self.bridge_ons >= 2  # the first one came while it was still starting
            return
        if fb.parse(line) is not None and not self.on:
            return
        super()._handle(line)


def test_bridge_on_retry():
    fb.WHO_EVERY_S, fb.BRIDGE_ON_RETRY_S = 0.2, 0.5
    b = fb.Bridge("SOLO", None, (), None, dir_interval=0.2)
    n = SleepyNode("W6MRR-26", "SF-HAB", ["W6MRR-24"])
    link = b.add_node("ttyACM0", n.stream)
    wait_for(lambda: link.mycall == "W6MRR-26", "hello after set bridge on again")
    assert n.bridge_ons >= 2 and all(r.startswith("\x03") for r in n.raw if "set bridge on" in r)
    ev = [e["text"] for e in b.snapshot()["events"]]
    assert any("no answer in bridge mode" in t for t in ev) and any("answering in bridge mode again" in t for t in ev), ev
    k = n.bridge_ons
    time.sleep(1.5)  # answering now: no more `set bridge on`
    assert n.bridge_ons == k, (k, n.bridge_ons)
    fb.WHO_EVERY_S, fb.BRIDGE_ON_RETRY_S = 5, 15
    print("16. bridge node missed the first set bridge on: typed again until it answers, then left alone")


def test_gps_panel():
    fb.GPS_EVERY_S = 0.3
    fb.WHO_EVERY_S = 0.1
    b = fb.Bridge("SOLO", None, (), None, dir_interval=0.2)
    n = FakeNode("W6MRR-19", "W6MRR", ["W6MRR-3"])
    b.add_node("ttyUSB0", n.stream)
    wait_for(lambda: b.snapshot()["nodes"][0]["gps"].get("net_off") == -1.0, "gps answer parsed", 8)
    g = b.snapshot()["nodes"][0]["gps"]
    assert g["sats"] == 9 and g["hdop"] == 1.1 and g["fix"] == "yes" and g["pps"] == 1234 and g["late"] == 3, g
    assert any("\x03gps" in r for r in n.raw), "Ctrl-C before gps (leaves text mode)"
    n.gps_net_off = "+0.000"
    wait_for(lambda: any("net time is now +0.000 s" in e["text"] for e in b.snapshot()["events"]), "offset event", 8)
    # Other boards' GPS in their position reports (0.35.0), next to a 0.34 report.
    n.out("FHB,POS,W6MRR-3,37.879300,-122.263600,70,-48,12.0,8,1.3,1,1798000000,1,-1000")
    n.out("FHB,POS,W6MRR-8,37.879300,-122.263600,70,-48,12.0")
    n.out("FHB,POS,W6MRR-2,37.879300,-122.263600,70,-48,12.0,0,99.9,2,0,,")
    wait_for(lambda: len(b.snapshot()["positions"]) == 3, "positions")
    p = b.snapshot()["positions"]
    assert p["W6MRR-3"]["gps"] == {"sats": 8, "hdop": 1.3, "fix": True, "fixed": False, "fix_time": 1798000000,
                                   "pps": True, "off_ms": -1000}, p["W6MRR-3"]
    assert p["W6MRR-8"]["gps"] is None and p["W6MRR-2"]["gps"]["pps"] is None and p["W6MRR-2"]["gps"]["fixed"]
    n.out("FHB,POS,W6MRR-3,37.879300,-122.263600,70,-48,12.0,8,1.3,1,1798000010,1,2")
    wait_for(lambda: any("W6MRR-3 net time is now +0.002 s" in e["text"] for e in b.snapshot()["events"]), "pos offset event")
    fb.GPS_EVERY_S, fb.WHO_EVERY_S = 10, 5
    print("15. GPS: bridge node gps answer and other boards' position reports (0.35 and older), offset events")


if __name__ == "__main__":
    test_frames()
    test_two_pis()
    test_ring()
    test_one_pi_two_nets()
    test_links_page()
    test_live_page()
    test_port_reopen()
    test_gps_panel()
    test_bridge_on_retry()
    print("all bridge tests passed")
