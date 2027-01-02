<!-- project header: keep the same in fh-tdma-lora, fhtdma-install, fhtdma-pi and fhtdma-web -->
<img src="docs/logo.svg" width="48" height="48" alt="FH-TDMA LoRa logo">

**FH-TDMA LoRa**: frequency-hopping LoRa networking, licence-free or amateur.
This repository is the Raspberry Pi bridge.

| I want to... | Go to |
|---|---|
| install a node | [Setup utility](https://github.com/sf-hab/fhtdma-install/releases/latest) (Windows, Linux) |
| use my radio | [Phone terminal](https://sf-hab.github.io/fhtdma-web/) (browser, USB or Bluetooth) |
| build or develop | [Firmware](https://github.com/sf-hab/fh-tdma-lora) and hardware documentation |
| connect networks | [Raspberry Pi bridge](https://github.com/sf-hab/fhtdma-pi) |

To send a first message you don't need to clone anything: flash two boards with the setup
utility, then open the phone terminal.

---

# fhtdma-pi: Raspberry Pi bridge for FH-TDMA LoRa nets

Software for a Raspberry Pi 5 or Pi 4 at a high site. It joins FH-TDMA LoRa nets
together: each LoRa node plugged into the Pi by USB is one net, and Pis talk to each
other over any IP link (Ethernet now, 5.8 GHz later). The node firmware is in the
[fh-tdma-lora](https://github.com/sf-hab/fh-tdma-lora) repository (0.25.0 or later; 0.33.0 or
later for the link page).

This covers the first three steps of the high node plan:

1. **Bridge mode in the node firmware** (fh-tdma-lora 0.25): `set bridge on` makes the
   node talk checksummed `$FHB` lines to the Pi.
2. **The bridge program on one Pi** (`fhbridge.py`): logs everything its nodes hear,
   keeps the call-sign directory, routes between nets on the same Pi.
3. **Two or more Pis linked by Ethernet**: UDP between known peers (no central
   server), message IDs and hop counts against duplicates and loops, `@CALL` and
   `@ALL` across nets, `#NET` texts to named nets, delivery reports.

Steps 4 to 6 (5.8 GHz radios, hardening for a remote site, the first real site) come later.

| File | What it is |
|---|---|
| `fhbridge.py` | the bridge (Python 3, needs only pyserial) |
| `install.sh` | installs it as a service on Raspberry Pi OS |
| `systemd/` | the service and its settings file (`/etc/fhbridge.conf` once installed) |
| `tests/test_bridge.py` | test with simulated nodes, no radios or Pi needed |
| `tests/test_faults.py` | failure tests: lost USB frames, port failures, Pi restart, IP link down or lossy, slow acknowledgements |
| `docs/protocol.md` | the node-to-Pi and Pi-to-Pi protocols |

## What users see

| Typed on a node in net A | What happens |
|---|---|
| `@KD2ABC are you there?` (KD2ABC is on net B) | The bridge node on net A acknowledges it at once (`[delivered to KD2ABC]`). Net B shows `@KD2ABC <W6MRR@NETA> are you there?`. When KD2ABC's node acknowledges, net A gets `@W6MRR [KD2ABC got it on NETB]` (or `did not answer`). |
| `@ALL net check` | Every other net shows `<W6MRR@NETA> net check`. |
| `#NETB status at 5` | Net NETB shows `<W6MRR@NETA> status at 5`; net A then gets `@W6MRR [NETB: heard by 3]`. Several nets: `#NETB,NETC status at 5` (commas, no spaces). An unknown net gets `[bridge: net NETX not found]`. `#ALL` is the same as `@ALL`. |
| `@NOBODY hi` (call not known anywhere) | `@W6MRR [bridge: NOBODY not found]`, at most once per 10 min per sender and call. |
| `@KD2ABC hi` while the link to KD2ABC's Pi is down | `@W6MRR [bridge: link to KD2ABC down, not delivered]` after about 10 s of retries. |
| `@N0XYZ hi` (N0XYZ on the same net) | Nothing extra: the radio already delivered it. |
| a plain text without `@` or `#` | Stays in its own net. |

`@` is always a person's call sign and `#` always a net call (what `set call` holds on that
net's nodes), so the two never get mixed up, even when a net call looks like a call sign.
A `#` text is an ordinary broadcast in its own net (everyone there sees it too); only
texts, never voice, cross between nets.

Position reports are logged to `positions.csv` but not passed between nets yet.

**Link page.** With `--web 0.0.0.0:8080` (on in the service's `fhbridge.conf`), open
`http://<the Pi>:8080/` in a browser. It is live: it fetches new data every 2 s, every age
counts up by the second, and a badge says "live" or how long the Pi hasn't answered.

* **Bridge node**: its call, net, firmware, and when it last said anything over USB (a
  warning after 20 s of silence: cable or hung board). If the port fails (the board was
  power cycled or reset, or the cable pulled), fhbridge closes it and opens it again every
  2 s, turns bridge mode back on, and says so on the page and in the events; it also
  starts when a board isn't plugged in yet and picks it up when it appears.
  If the port is open but the node doesn't answer in bridge mode for 15 s (it was still
  starting when `set bridge on` was typed, or the line was lost), fhbridge types
  `set bridge on` again every 15 s until it answers, and says so in the events.
* **GPS of the bridge node**: fhbridge types `gps` on its node every 10 s (after a
  Ctrl-C, so a node left in text mode doesn't send it as a text) and shows fix, satellites,
  HDOP, PPS, GPS UTC, NMEA counts and **net time vs this GPS**: a whole second there means
  the net and this GPS disagree on the second. A change of that offset, and a fix lost or
  regained, are events. The answer isn't written to the log. Other boards' GPS figures
  come in their position reports (firmware 0.35.0 or later): the On the net table shows
  each board's fix, satellites, HDOP, PPS and net time vs its GPS, as old as its last
  position report. Boards on older firmware say so there. A whole-second change in a
  board's offset is an event, and every report with GPS figures is logged to `gps.csv`
  (utc, net, heard_by, call, sats, hdop, fix, pps, net_minus_gps_ms).
* **On the net**: the bridge node's directory (fhbridge asks the node for it every 5 s),
  how long each call has been listed, what the bridge node hears from it, and the age of
  its last link report (amber after 90 s, red after 150 s).
* **Events**: joins and leaves, a node's first link report, a node silent for 150 s and
  back again, the bridge node changing nets, USB going quiet. Press **Mark now** when you
  start a test (cold restart, unplug the manager, walk a board out of range): each event
  then also shows the time since the mark, so settle times read straight off the list.
  Events also go to the log as `EVT` lines.
* **Link matrix** per net: every node's link report (firmware 0.33.0 or later sends one
  about once a minute), rows sending and columns hearing, each cell the share of packets
  heard with RSSI and SNR, green/amber/red. A column fades when its node has sent no report
  for 150 s, and a cell fades when it hasn't changed for 3 minutes: the firmware keeps a
  neighbour that went quiet in its reports for up to 5 minutes with its last numbers, so a
  board that left can otherwise look fine for a while. Reports go after 200 s, and all of
  them when the bridge node moves to another net.
* **Positions**: the last position of every node heard in the last hour, faded after 5 min.

The same data is at `/links.json`. Every report is also logged to `links.csv`
(utc, net, heard_by, call, rssi, snr, pct_heard) for plots over time.
The page can only show what the Pi's own node hears: reports from nodes on the same net
that it can receive. If that node drops off the net, the page warns that its own report is
missing or old, and the matrix stops updating until it rejoins.
Voice is never bridged (slot timing doesn't line up between nets).

## Step 1: the node

1. Flash firmware 0.25.0 or later on the node that will sit at the Pi. Set it up like
   any node of its net (`set call`, `set band`, `set time`, `set mycall`: give it its own
   call sign, for example `W6MRR-10`). Check it joins the net (`status`, `who`).
   Every board needs a call sign of its own: two boards with the same call confuse the
   net's directory and the bridge's routing.
2. Plug it into the Pi by USB. The bridge program sends `set bridge on` itself, so you
   don't have to. In bridge mode the terminal stops echoing what you type and shows no
   prompt; `set bridge off` (typed blind, then Enter) returns to normal. `status` shows
   a Bridge line with frame counters.
3. One node per net. A Pi with two nodes on two nets already bridges them (step 2).

The node side of the protocol is in the firmware repo (`src/bridge.h`); both sides are
described in [docs/protocol.md](docs/protocol.md).

## Step 2: one Pi on the bench

**Which Pi:** a **Pi 4 (2 GB or more)** or a **Pi 5**. The bridge needs very little CPU;
the Pi 4 draws less (about 3 to 4 W against 5 to 8 W), which matters on solar. A Pi 5
needs its 5 V 5 A (27 W) supply, or it limits the current to USB devices; a Pi 4 needs
5 V 3 A. Both have gigabit Ethernet for the backbone radio later.

1. Install **Raspberry Pi OS Lite (64-bit)** with Raspberry Pi Imager. In the Imager's
   settings set the host name (say `hill1`), a user name, your WiFi or use Ethernet, and
   turn on SSH.
2. Log in (`ssh <user>@hill1.local`) and get the software (and, for flashing the boards
   from the Pi, the firmware repository with `upload_all.sh` and `boards.sh`):
   ```
   sudo apt update && sudo apt install -y git
   git clone https://github.com/sf-hab/fhtdma-pi.git
   git clone https://github.com/sf-hab/fh-tdma-lora.git
   cd fhtdma-pi
   ```
3. Plug in the node and try it by hand. Name its port by the hub socket it is in,
   `/dev/serial/by-path/...`, which stays the same across reboots and replugging as long
   as the board goes back in the same socket. `./boards.sh` in the fh-tdma-lora repository
   lists every board on the Pi with its by-path name, call, net and firmware
   (or `ls -l /dev/serial/by-path/`). Don't use `/dev/serial/by-id/` for Heltec boards:
   their CP2102 chips all report the same USB serial number (0001), so several Heltecs
   share one by-id name, and it points at only one of them.
   ```
   sudo apt install -y python3-serial
   sudo usermod -aG dialout $USER     # serial port access; log out and in once
   python3 fhbridge.py --node /dev/serial/by-path/platform-...-port0 --name HILL1 -v
   ```
   Every 60 s it prints the nodes and the remote calls it knows. Logs go to
   `~/fhbridge-logs/` (`fhbridge-YYYY-MM-DD.log` with every frame, `positions.csv` and
   `links.csv`). Add `--web 0.0.0.0:8080` for the link page.
4. With a second node on another net plugged into the same Pi, add a second `--node`:
   texts with `@CALL`, `@ALL` and `#NET` now cross between the two nets. The nets may be on
   different bands, for example a 915 MHz net and a 70cm net, each with one node at the Pi.
   Give every net its own net call (`set call`, say `W6MRR` and `W6MRR70`): the bridge tells
   nets apart by their net call, so two nets with the same one look like one net to it
   (`@ALL` and `#NET` don't cross, and their link matrices mix).
   This has run on hardware: a 70cm net of 433 MHz T-Beams and a 915 MHz net on one Pi, with
   `#W6MRR` texts from the 70cm net heard on the 915 net.
5. To run it at boot, install the service:
   ```
   ./install.sh
   sudo nano /etc/fhbridge.conf          # set --node, --name (and --peer for step 3)
   sudo systemctl restart fhbridge
   journalctl -u fhbridge -f              # watch it
   ```
   As a service it logs to `/var/log/fhbridge/`. Python packages come from apt
   (`python3-serial`), not pip; `install.sh` installs it.
6. Only one program can use a serial port at a time, and the bridge holds its node's port
   while it runs. Before opening that board with anything else (a terminal, `pio device
   monitor`, `boards.sh`, a script), stop the bridge with `sudo systemctl stop fhbridge`,
   and `sudo systemctl start fhbridge` afterwards. To flash the boards on the Pi, use
   `./upload_all.sh` from the fh-tdma-lora repository: it finds every board, flashes them
   all, and stops and restarts the bridge itself.

## Step 3: two Pis on Ethernet

Two Pis, each with a node on its own net (two bench nets with different `set call`).
Put both Pis on the same Ethernet switch (or a crossover cable with fixed addresses).

```
# Pi 1 (192.168.1.10)
python3 fhbridge.py --node /dev/serial/by-path/... --name HILL1 --listen 0.0.0.0:4790 --peer 192.168.1.20:4790
# Pi 2 (192.168.1.20)
python3 fhbridge.py --node /dev/serial/by-path/... --name HILL2 --listen 0.0.0.0:4790 --peer 192.168.1.10:4790
```

- Each Pi lists the others with `--peer host:port` (repeat for more). Messages from
  addresses that aren't peers are ignored. UDP port 4790 must be open between them.
- Every 30 s each Pi sends its peers the calls it can reach. Calls learned from one peer
  are passed on to the others (at most 4 Pis away), never back to where they came from.
  A call not heard of for 2 minutes is dropped. A ring of Pis works: duplicates are
  dropped by message ID.
- Test: on net A type `@<call on net B> hello`; net B shows it and net A gets the
  delivery report a few seconds later. Then `@ALL hello`.
- Each Pi's `--name` must be unique; it is part of every message ID.
- As a service, put the same options in `FHBRIDGE_ARGS` in `/etc/fhbridge.conf`.

## Testing without radios

`python3 tests/test_bridge.py` runs the bridge against simulated nodes and real UDP on
127.0.0.1: two Pis, a ring of three, and one Pi with two nets (a few seconds, no
pyserial needed). The firmware repo's `test/host/test_bridgeframe.cpp` checks the node
side of the frame format against the same vector.

## Notes

- **Part 97:** on a ham band the bridge node transmits texts typed on other nets, so
  the bridge is a station relaying third-party traffic between nets. Every net it links
  should be one whose users are licensed, and the bridge node's own call sign IDs it as
  usual. Linking a Part 15 net (`band 915`) to a Part 97 net is not covered here; keep
  such nets apart.
- No encryption or authentication (project decision): anyone who can reach UDP port 4790
  from a peer's address can inject messages. Keep the backbone on a private network.
- The bridge node acknowledges up to 32 remote calls (nearest first). With more, texts
  to the rest still go through but the sender sees `[not acknowledged]` until the
  delivery report arrives.

## Compatibility

| | Works with |
|---|---|
| Computer | Raspberry Pi 5 or Pi 4 with Raspberry Pi OS; any Linux PC for testing |
| Python | 3, with pyserial |
| Node firmware | 0.25.0 or later for bridging; 0.33.0 or later for the link page; 0.35.0 or later for other boards' GPS figures on the page |
| Nodes per Pi | one per net, any [supported board](https://github.com/sf-hab/fh-tdma-lora#readme) |

## Status

fhbridge 1.6.1, before 1.0. Steps 1 to 3 of the high node plan are built; one Pi bridging
a 915 MHz net and a 70 cm net has run on hardware. There are no tagged releases:
`main` is the newest.

## Known limitations

- Steps 4 to 6 are not built: radio links between high sites, hardening for an unattended
  site, and a first real site.
- No encryption or authentication on the Pi-to-Pi UDP link: keep it on a private network.
- Texts only. Voice is never bridged, and position reports are logged but not passed on.
- Each net needs its own net call, or the bridge can't tell the nets apart.
- Don't link a Part 15 net to a Part 97 net (see Notes).

## Contributing and security

See [CONTRIBUTING.md](CONTRIBUTING.md) and [SECURITY.md](SECURITY.md) (report security problems
privately, not as an issue).

## Contact

- SF-HAB: https://SF-HAB.org

## License

GNU General Public License, version 3 or (at your option) any later version: see
[LICENSE](LICENSE), the same license as the node firmware.
