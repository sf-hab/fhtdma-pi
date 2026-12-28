#!/usr/bin/env python3
"""Failure-injection tests of fhbridge.py: what happens to texts when things break.

  python3 tests/test_faults.py          (about 1 minute; exit 1 if a check fails)

Uses the simulated nodes of test_bridge.py and real UDP on 127.0.0.1. Between
the two Pis runs a small UDP relay that can drop every datagram (IP link down)
or a share of them (lossy link). Faults:

  serial   the node misses a SEND (board reset mid-text, noise on the USB line),
           the USB port fails with a text in flight, line noise and cut frames
  restart  a Pi restarts (fhbridge stopped and started again) and the other
           Pi keeps running
  ip       the IP link between the Pis goes down for a while, or loses 30 %
  slow     the node's DONE (the radio acknowledgements) comes late, or never,
           while more texts wait behind it; the node stays busy (queue full)

Each check prints PASS or FAIL with what was seen. A FAIL is a finding about
fhbridge.py, not a broken test: see the note printed with it.
"""

import os
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import fhbridge as fb  # noqa: E402
from test_bridge import FakeNode, wait_for  # noqa: E402

fb.SEND_RETRY_S = 0.3
fb.WHO_EVERY_S = 0.3
fb.GPS_EVERY_S = 1000
fb.REOPEN_S = 0.2
fb.SENT_TIMEOUT_S = 2
fb.UDP_RETRY_S = 0.3

results = []


def check(name, ok, seen, note=""):
    results.append((name, ok))
    print("%s %-34s %s" % ("PASS" if ok else "FAIL", name, seen))
    if not ok and note:
        print("     " + note)


def until(cond, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if cond():
            return time.time() - t0
        time.sleep(0.02)
    return None


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


class Relay:
    """One direction of the IP link: forwards every datagram to target. drop = share lost (1.0 = link down)."""

    def __init__(self, target_port):
        self.drop = 0.0
        self.passed = self.dropped = 0
        self.target = ("127.0.0.1", target_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.port = self.sock.getsockname()[1]
        self.n = 0
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(65535)
            except OSError:
                return
            self.n += 1
            if self.drop >= 1.0 or (self.n % 10) < int(round(self.drop * 10)):  # drop the first k of every 10
                self.dropped += 1
                continue
            self.passed += 1
            self.sock.sendto(data, self.target)


def two_pis(name_a="PIA", name_b="PIB", via_relay=True, port_a=None, port_b=None):
    """Pi A and Pi B on 127.0.0.1; with via_relay each direction crosses a Relay (the IP link).
    B hears A from the relay's port, which fhbridge maps to its configured peer on the same host."""
    pa, pb = port_a or free_port(), port_b or free_port()
    if not via_relay:
        a = fb.Bridge(name_a, "127.0.0.1:%d" % pa, ["127.0.0.1:%d" % pb], None, dir_interval=0.2)
        b = fb.Bridge(name_b, "127.0.0.1:%d" % pb, ["127.0.0.1:%d" % pa], None, dir_interval=0.2)
        return a, b, None, (pa, pb)
    ab, ba = Relay(pb), Relay(pa)
    a = fb.Bridge(name_a, "127.0.0.1:%d" % pa, ["127.0.0.1:%d" % ab.port], None, dir_interval=0.2)
    b = fb.Bridge(name_b, "127.0.0.1:%d" % pb, ["127.0.0.1:%d" % ba.port], None, dir_interval=0.2)
    return a, b, (ab, ba), (pa, pb)


def stop(*bridges):
    for b in bridges:
        b.running = False
        if b.sock:
            b.sock.close()
        for l in b.links:
            l.alive = False


# ---------------------------------------------------------------------------
# serial

class DeafNode(FakeNode):
    """Misses the next `miss` SEND frames completely (board resetting, or the line garbled)."""

    def __init__(self, *a, miss=1, **k):
        self.miss = miss
        super().__init__(*a, **k)

    def _handle(self, line):
        body = fb.parse(line)
        if body and body.startswith("FHB,SEND,") and self.miss > 0:
            self.miss -= 1
            return
        super()._handle(line)


def test_serial():
    fb.DONE_TIMEOUT_S = 3
    b = fb.Bridge("SOLO", None, (), None, dir_interval=0.2)
    n1 = DeafNode("BR1", "SF-HAB", ["W6MRR"], miss=1)
    n2 = FakeNode("BR2", "EASTBAY", ["KD2ABC"])
    b.add_node("ttyUSB0", n1.stream)
    b.add_node("ttyUSB1", n2.stream)
    wait_for(lambda: "W6MRR" in n2.remote, "directories")
    n2.hear("KD2ABC", "@W6MRR first")
    n2.hear("KD2ABC", "@W6MRR second", seq=2)
    t = until(lambda: len(n1.sent) >= 2, 15)
    check("serial: SEND lost on the USB line", t is not None,
          "both texts delivered after %.1f s" % t if t else "after 15 s node got %r; link state %s, %d queued"
          % (n1.sent, b.links[0].current and b.links[0].current["state"], len(b.links[0].queue)),
          "fhbridge waits for SENT with no time limit (pump() only times out wait_done): one lost SENT or "
          "SEND blocks every later text to that net until fhbridge restarts.")
    stop(b)

    # USB port fails while a text waits for its SENT; the port comes back.
    b = fb.Bridge("SOLO", None, (), None, dir_interval=0.2)
    n1 = DeafNode("BR1", "SF-HAB", ["W6MRR"], miss=1)
    n2 = FakeNode("BR2", "EASTBAY", ["KD2ABC"])
    fresh = {}

    def opener():
        fresh["n"] = FakeNode("BR1", "SF-HAB", ["W6MRR"])
        return fresh["n"].stream

    link = b.add_node("ttyUSB0", n1.stream, opener=opener)
    b.add_node("ttyUSB1", n2.stream)
    wait_for(lambda: "W6MRR" in n2.remote, "directories")
    n2.hear("KD2ABC", "@W6MRR during the reset")
    wait_for(lambda: link.current is not None, "text in flight")
    from test_bridge import BrokenPort
    link.stream = BrokenPort()
    wait_for(lambda: "n" in fresh, "port reopened")
    t = until(lambda: fresh["n"].sent, 10)
    check("serial: port fails with a text in flight", t is not None,
          "text sent again after the port came back (%.1f s)" % t if t else
          "not delivered 10 s after the port came back; state %s" % (link.current and link.current["state"]),
          "the text in flight is neither resent nor reported when the port reopens.")
    stop(b)

    # Line noise: cut frames, garbage, a frame split over two reads.
    b = fb.Bridge("SOLO", None, (), None, dir_interval=0.2)
    n1 = FakeNode("BR1", "SF-HAB", ["W6MRR"])
    n2 = FakeNode("BR2", "EASTBAY", ["KD2ABC"])
    b.add_node("ttyUSB0", n1.stream)
    b.add_node("ttyUSB1", n2.stream)
    wait_for(lambda: "W6MRR" in n2.remote, "directories")
    n2.a.sendall(b"\r\n$FHB,TXT,KD2A\r\n\x00\xff\xfe garbage \r\n$FHB,TXT,KD2ABC,3,-80,@W6MRR ")
    time.sleep(0.05)
    good = fb.build("FHB,TXT,KD2ABC,4,-80,@W6MRR after noise")
    n2.a.sendall(("\r\n" + good[:10]).encode())
    time.sleep(0.05)
    n2.a.sendall((good[10:] + "\r\n").encode())
    t = until(lambda: any("after noise" in s for s in n1.sent), 5)
    check("serial: noise and cut frames", t is not None and len(n1.sent) == 1,
          "the good frame got through, %d bad frames counted, nothing else sent" % b.links[1].bad_frames
          if t else "good frame lost: %r" % n1.sent)
    stop(b)


# ---------------------------------------------------------------------------
# Pi restart

def test_restart():
    a, b, relays, (pa, pb) = two_pis(via_relay=False)
    na = FakeNode("BRA", "NETA", ["W6MRR"])
    nb = FakeNode("BRB", "NETB", ["KD2ABC"])
    a.add_node("A0", na.stream)
    b.add_node("B0", nb.stream)
    wait_for(lambda: "KD2ABC" in na.remote and "W6MRR" in nb.remote, "directories")
    for i in range(3):
        na.hear("W6MRR", "@KD2ABC before restart %d" % i, seq=i + 1)
    wait_for(lambda: len(nb.sent) >= 3, "texts before restart")
    # Pi A restarts: fhbridge stopped and started again, same name and port; B keeps running.
    stop(a)
    time.sleep(0.3)
    na2 = FakeNode("BRA", "NETA", ["W6MRR"])
    a2 = fb.Bridge("PIA", "127.0.0.1:%d" % pa, ["127.0.0.1:%d" % pb], None, dir_interval=0.2)
    a2.add_node("A0", na2.stream)
    t_dir = until(lambda: "KD2ABC" in na2.remote, 10)
    check("restart: routes back after a Pi restart", t_dir is not None,
          "restarted Pi knows the other net's calls after %.1f s" % t_dir if t_dir is not None else "no directory")
    na2.hear("W6MRR", "@KD2ABC after restart")
    t = until(lambda: any("after restart" in s for s in nb.sent), 5)
    check("restart: first text after a Pi restart", t is not None,
          "delivered in %.1f s" % t if t is not None else
          "dropped by the other Pi; its duplicate filter still holds IDs PIA:1..PIA:%d" % len(
              [k for k in b.seen if k.startswith("PIA:")]),
          "message IDs are <name>:<counter> and the counter starts at 1 again on restart; the other Pi keeps "
          "seen IDs for SEEN_KEEP_S = 600 s, so after a restart the first texts are silently taken for duplicates.")
    stop(a2, b)


# ---------------------------------------------------------------------------
# IP link loss

def test_ip():
    old_expire = fb.DIR_EXPIRE_S
    fb.DIR_EXPIRE_S = 2.0
    a, b, (r1, r2), _ = two_pis()
    na = FakeNode("BRA", "NETA", ["W6MRR"])
    nb = FakeNode("BRB", "NETB", ["KD2ABC"])
    a.add_node("A0", na.stream)
    b.add_node("B0", nb.stream)
    wait_for(lambda: "KD2ABC" in na.remote and "W6MRR" in nb.remote, "directories")
    na.hear("W6MRR", "@KD2ABC link up")
    wait_for(lambda: nb.sent and na.sent, "text and report with the link up")
    # Link down: a text inside the directory expiry is lost; what does the sender hear?
    r1.drop = r2.drop = 1.0
    na.hear("W6MRR", "@KD2ABC link down", seq=2)
    until(lambda: len(na.sent) > 1, fb.UDP_RETRY_S * (fb.UDP_TRIES + 2) + 1)
    told = [s for s in na.sent[1:]]
    check("ip: text while the link is down", bool(told),
          "sender told: %r" % told if told else "sender told nothing (not delivered, no report, no error)",
          "UDP messages are sent once with no acknowledgement or retry; until the directory entry expires "
          "(DIR_EXPIRE_S, 120 s) a text into a dead link vanishes and the sender gets no report at all.")
    time.sleep(fb.DIR_EXPIRE_S + 0.5)
    r1.drop = r2.drop = 1.0
    na.hear("W6MRR", "@KD2ABC after expiry", seq=3)
    t = until(lambda: any("not found" in s for s in na.sent), 3)
    check("ip: link down past the directory expiry", t is not None,
          "sender told 'not found' (%.1f s)" % t if t is not None else "no reply: %r" % na.sent)
    r1.drop = r2.drop = 0.0
    t = until(lambda: "KD2ABC" in a.directory and "KD2ABC" in na.remote, 5)
    check("ip: routes return when the link is back", t is not None,
          "directory back in %.1f s" % t if t is not None else "directory not back")
    na.hear("W6MRR", "@KD2ABC link back", seq=4)
    ok = until(lambda: any("link back" in s for s in nb.sent), 3)
    check("ip: text after the link is back", ok is not None, "delivered" if ok is not None else "lost")
    # 30 % loss on the link, each way.
    r1.drop = r2.drop = 0.3
    before_b, before_a = len(nb.sent), len(na.sent)
    for i in range(20):
        na.hear("W6MRR", "@KD2ABC lossy %d" % i, seq=10 + i)
        time.sleep(0.15)
    until(lambda: len([s for s in na.sent[before_a:] if "got it" in s]) >= 20, 10)
    got = len([s for s in nb.sent[before_b:] if "lossy" in s])
    reports = len([s for s in na.sent[before_a:] if "got it" in s])
    if reports != 20: print("     reports seen:", na.sent[before_a:])
    dups = len(nb.sent[before_b:]) - len(set(nb.sent[before_b:]))
    check("ip: 30 % datagram loss", got == 20 and reports == 20 and dups == 0,
          "%d of 20 texts delivered, %d of 20 delivery reports back, %d duplicates" % (got, reports, dups),
          "no retry on the Pi-to-Pi link: every lost datagram is a lost text or a lost report.")
    r1.drop = r2.drop = 0.0
    fb.DIR_EXPIRE_S = old_expire
    stop(a, b)


# ---------------------------------------------------------------------------
# slow radio acknowledgements, full queues

class SlowNode(FakeNode):
    """Answers SENT at once but DONE only after `delay` s (radio acks slow); delay None = never."""

    def __init__(self, *a, delay=2.0, **k):
        self.delay = delay
        super().__init__(*a, **k)

    def _handle(self, line):
        body = fb.parse(line)
        if body and body.startswith("FHB,SEND,"):
            f = body.split(",", 3)
            mid, text = int(f[2]), f[3]
            with self.lock:
                self.sent.append(text)
            self.out("FHB,SENT,%d,OK" % mid)
            to, _ = fb.addressee(text)
            if self.delay is not None:
                def later():
                    time.sleep(self.delay)
                    self.out("FHB,DONE,%d,1,%s" % (mid, to or self.calls[-1]))
                threading.Thread(target=later, daemon=True).start()
            return
        super()._handle(line)


def test_slow():
    fb.DONE_TIMEOUT_S = 3
    b = fb.Bridge("SOLO", None, (), None, dir_interval=0.2)
    n1 = SlowNode("BR1", "SF-HAB", ["W6MRR"], delay=1.0)
    n2 = FakeNode("BR2", "EASTBAY", ["KD2ABC"])
    b.add_node("ttyUSB0", n1.stream)
    b.add_node("ttyUSB1", n2.stream)
    wait_for(lambda: "W6MRR" in n2.remote, "directories")
    t0 = time.time()
    for i in range(5):
        n2.hear("KD2ABC", "@W6MRR slow %d" % i, seq=i + 1)
    t = until(lambda: len(n1.sent) >= 5 and len([s for s in n2.sent if "got it" in s]) == 5, 20)
    dt = time.time() - t0
    check("slow: 5 texts, DONE 1 s late each", t is not None,
          "all 5 delivered and reported in %.1f s (one at a time: texts queue behind a slow DONE)" % dt
          if t is not None else "only %d sent" % len(n1.sent))
    stop(b)

    # DONE never comes (node rebooted after SENT): reported after DONE_TIMEOUT_S, queue moves on.
    b = fb.Bridge("SOLO", None, (), None, dir_interval=0.2)
    n1 = SlowNode("BR1", "SF-HAB", ["W6MRR"], delay=None)
    n2 = FakeNode("BR2", "EASTBAY", ["KD2ABC"])
    b.add_node("ttyUSB0", n1.stream)
    b.add_node("ttyUSB1", n2.stream)
    wait_for(lambda: "W6MRR" in n2.remote, "directories")
    n2.hear("KD2ABC", "@W6MRR never acked")
    n2.hear("KD2ABC", "@W6MRR behind it", seq=2)
    t = until(lambda: len(n1.sent) >= 2 and len(n2.sent) >= 1, 3 * fb.DONE_TIMEOUT_S + 2)
    check("slow: DONE never comes", t is not None and "did not answer" in n2.sent[0],
          "after %.1f s: sender told %r, next text sent" % (t, n2.sent[0]) if t is not None else
          "stuck: %r / %r" % (n1.sent, n2.sent),
          "")
    note = ("with the real DONE_TIMEOUT_S = %d s, a node that never answers holds each later text for %d s; "
            "the sender is told the addressee 'did not answer', though nobody on the net was asked to."
            % (90, 90))
    print("     note: " + note)
    stop(b)

    # Node busy (its text queue full): ERR on every SEND.
    b = fb.Bridge("SOLO", None, (), None, dir_interval=0.2)
    n1 = FakeNode("BR1", "SF-HAB", ["W6MRR"], busy_first=10 ** 6)
    n2 = FakeNode("BR2", "EASTBAY", ["KD2ABC"])
    b.add_node("ttyUSB0", n1.stream)
    b.add_node("ttyUSB1", n2.stream)
    wait_for(lambda: "W6MRR" in n2.remote, "directories")
    for i in range(3):
        n2.hear("KD2ABC", "@W6MRR into a full queue %d" % i, seq=i + 1)
    t = until(lambda: len([s for s in n2.sent if "did not answer" in s]) >= 3, 3 * fb.SEND_TRIES * fb.SEND_RETRY_S + 5)
    check("slow: node queue always full", t is not None,
          "each text tried %d times, then the sender told (%.1f s for 3)" % (fb.SEND_TRIES, t) if t is not None
          else "sender not told: %r" % n2.sent)
    stop(b)


if __name__ == "__main__":
    which = sys.argv[1:] or ["serial", "restart", "ip", "slow"]
    for w in which:
        print("== " + w)
        globals()["test_" + w]()
    fails = [n for n, ok in results if not ok]
    print("\n%d of %d checks failed%s" % (len(fails), len(results), (": " + "; ".join(fails)) if fails else ""))
    sys.exit(1 if fails else 0)
