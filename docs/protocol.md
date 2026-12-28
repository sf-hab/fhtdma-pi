# Protocols

## Node ↔ Pi: `$FHB` lines on USB serial (115200 baud)

The node side is in the firmware repo (`src/bridge.h`, `src/bridgeframe.h`), firmware
0.25.0 or later, enabled with `set bridge on` (the bridge sends that itself at start).

One frame per line: `$FHB,<TYPE>[,<field>...]*HH`. HH is the XOR of every character
between `$` and `*`, two hex digits (as in NMEA). The last field of TXT and SEND is the
text and may contain commas. Texts are printable ASCII, at most 200 characters. Other
terminal output from the node is ignored by the Pi (and logged).

| Direction | Frame | Meaning |
|---|---|---|
| node → Pi | `$FHB,HELLO,<fw>,<mycall>,<netcall>,<band>` | on start, on WHO, every 30 s |
| node → Pi | `$FHB,DIR,<call>,<call>,...` | the nodes on its net (same times) |
| node → Pi | `$FHB,TXT,<from>,<seq>,<rssi>,<text>` | a new text heard on the net |
| node → Pi | `$FHB,POS,<call>,<lat>,<lon>,<alt m>,<rssi>,<snr>` | a position report heard |
| node → Pi | `$FHB,LNK,<reporter>,<part>/<parts>,<call>:<rssi>:<snr>:<pct>,...` | part of a link report: what `<reporter>` hears from each call (part 0 starts a new report; pct -1 = not known yet). Firmware 0.33.0+ |
| node → Pi | `$FHB,SENT,<id>,OK` or `...,ERR,<why>` | answer to SEND (ERR: busy, try again) |
| node → Pi | `$FHB,DONE,<id>,<heard>[,<call>...]` | acknowledgements for a SEND |
| Pi → node | `$FHB,SEND,<id>,<text>` | send a text into the net (id 1-999999999) |
| Pi → node | `$FHB,REMOTE[,<call>...]` | up to 32 calls on other nets: the node acknowledges `@CALL` texts for them |
| Pi → node | `$FHB,WHO` | send HELLO and DIR now |

Test vector (checked by the firmware's `test/host/test_bridgeframe.cpp` and by
`tests/test_bridge.py` here): `$FHB,TXT,W6MRR,12,-87,@KD2ABC hi, there*4B`.

## Pi ↔ Pi: JSON over UDP (port 4790 by default)

One JSON object per datagram. Every message has `type` and `frm` (the sending bridge's
`--name`). Datagrams from addresses that aren't configured peers are ignored.

| type | Fields | Meaning |
|---|---|---|
| `dir` | `entries` {call: {net, dist}}, `nets` {net: dist}, `bridges` [call], `acks` | every 30 s: calls and nets this Pi reaches (dist = Pis away), and bridge node calls (texts from them are never routed again). Never sent back to the Pi an entry came from. `acks: 1`: this Pi acknowledges `msg` and `dlv`. |
| `msg` | `id`, `hops`, `src`, `srcnet`, `to` (call or `ALL`), `tonet` (net or absent), `text`, `origin` | a text on its way |
| `dlv` | `id`, `hops`, `to` (the original sender), `by`+`ok`+`net`, or `bynet`+`heard`; `ref` | delivery report |
| `ack` | `ref` (the `id` received) | sent back for every `msg` and `dlv`, duplicates too |

`id` is `<bridge name>:<start time>:<counter>` (start time in ms, hex), so IDs from before
a restart are never used again; each Pi drops IDs it has seen in the last 10 min.
A `msg` or `dlv` to a Pi that sends `acks` is sent again every 2 s until acknowledged,
up to 5 times. Then the link counts as down: routes through that Pi are dropped (until
its next `dir`), and a sender on this Pi's nets gets `@CALL [bridge: link to X down, not
delivered]`. Pis that don't send `acks` (older fhbridge) get each datagram once, as before.
`hops` goes up by one per Pi; messages and directory entries stop at 4. A call or net
not advertised for 2 minutes is dropped.
