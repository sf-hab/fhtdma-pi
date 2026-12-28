# Security policy

## Reporting a problem

Please report security problems privately, not in a public issue: on this repository's
**Security** tab, choose **Report a vulnerability** (GitHub's private reporting). Only the
maintainers see the report. You should hear back within two weeks.

## What counts

FH-TDMA LoRa has **no encryption and no authentication by design**: anyone with the firmware
and a net call can join or listen to that net, and the Pi-to-Pi link trusts its peers. That
is known and not a vulnerability. Problems worth reporting include:

- text from a node or a peer that runs code on the Pi, or crashes or hangs the bridge;
- the link page showing text from the radio in a way that runs script in the browser;
- loops or floods between Pis that the hop count and message IDs should stop.

## Supported versions

Only the newest version is supported: `main` of each repository, and the newest
[setup utility release](https://github.com/sf-hab/fhtdma-install/releases). Fixes are not
backported.
