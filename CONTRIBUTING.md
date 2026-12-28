# Contributing to FH-TDMA LoRa

Thanks for helping. This repository is the Raspberry Pi bridge; the whole project is

- [fhtdma-install](https://github.com/sf-hab/fhtdma-install): setup utility
- [fhtdma-web](https://github.com/sf-hab/fhtdma-web): phone terminal (https://sf-hab.github.io/fhtdma-web/)
- [fh-tdma-lora](https://github.com/sf-hab/fh-tdma-lora): node firmware and hardware documentation
- [fhtdma-pi](https://github.com/sf-hab/fhtdma-pi): Raspberry Pi bridge

## Reporting a problem or an idea

Open an issue in the repository the problem is in (the issue form asks for what's needed).
If you aren't sure which one, use the [firmware repository's issues](https://github.com/sf-hab/fh-tdma-lora/issues).
Include the firmware version (`status` on the node), the board type, and what you typed and
saw. Security problems: see [SECURITY.md](SECURITY.md), not a public issue.

## Pull requests

- Keep a pull request to one change, and say what you tested: on which boards, or with
  which simulated test.
- Keep the project's terms (below) so the four repositories read the same.
- Don't commit personal details: email addresses, home locations, serial numbers.
- On the amateur bands the firmware must keep station identification and must not add
  encryption.

## Building and testing

- Tests with simulated nodes, no radios or Pi needed: `python3 tests/test_bridge.py`.
- The frame format is shared with the firmware (`src/bridge.*` and
  `test/host/test_bridgeframe.cpp` there): change both together.
- Bump `VERSION` in `fhbridge.py` when behaviour changes.

## Terms

Words used the same way in every FH-TDMA repository: **net** (nodes that hop together and
share time slots), **net call** (`set call`, the same on every node of a net, seeds the hop
sequence), **node call** (`set mycall`, each node's own call sign), **manager** (the node that
hands out slots), **time source** (the node whose clock the net follows), **bridge** (a Pi
joining nets), **phone terminal** (the web page), **setup utility** (FH-TDMA-Setup).

## License

By contributing you agree that your contribution is released under this repository's
license, the GNU GPL version 3 or later (see [LICENSE](LICENSE)).
