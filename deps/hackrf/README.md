# libhackrf (vendored)

The host library of the HackRF (HackRF One, HackRF Pro, Jawbreaker, rad1o) by Great Scott Gadgets.

- Upstream: https://github.com/greatscottgadgets/hackrf, `host/libhackrf/src`
- Release: 2026.01.3, `hackrf.c` and `hackrf.h` unmodified
- License: BSD 3-Clause (the text is at the top of both files)

`hackrf.rules` is OrbitSDR's own: the udev rules for Linux, for every user of the computer.

It is kept here because the packages of older distributions don't know the HackRF Pro.
`scripts/hackrf.sh` compiles it into `.cache/`; `src/HackRfSource.h` uses it.

To update: copy the two files from a newer release and change the release above and in `scripts/hackrf.sh`.
