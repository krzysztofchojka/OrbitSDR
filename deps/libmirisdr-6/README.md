# libmirisdr-6 (vendored)

The open source driver for receivers with the Mirics MSi2500 / MSi001 chips: SDRplay RSP1, RSP1A,
RSP1B, RSP2, RSPdx, RSPduo and their clones. It talks to the receiver over libusb, without the
SDRplay API and its service.

- Upstream: https://github.com/BertoldVdb/libmirisdr-6
- Commit: `154ff16594c61d48b759a96d81408e0de1eb95ff` (2026-12-15), unmodified
- License: GPL-2.0-or-later, parts MIT (see `COPYRIGHT` and `COPYING`)

Only the library is here (`src/libmirisdr.c` includes the other sources). Left out: the command line
tools (`miri_sdr`, `miri_fm`, `miri_eeprom`, `miri_test`), the SoapySDR module, the CMake files and
the documentation. `mirisdr.rules` are the udev rules for Linux.

`scripts/mirisdr.sh` compiles it into `.cache/`; `src/LibMiriSource.h` uses it.

To update: copy the same files from a newer upstream commit and change the commit above.
