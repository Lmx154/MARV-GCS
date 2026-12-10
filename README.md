# MARV-GCS

Ground station for the MARV flight controller, in Rust, speaking MAVLink 2 with the project's own `marv` dialect.
`marv-gcs` is the desktop window (live sensors, parameters, calibrations, motors, radio, map and waypoint missions, flight
commands, on-board log download, log review). Its Development tab guides simulated flight (HIL): the real board flies a
drone that exists only in MARV-sim's `marv-hil`. `marv-cli` is the same station without a window, for a companion computer
or a script. Both run on one shared session layer. Without a board, `gcs-sim` is a simulated vehicle.

## Quick start

```
cargo run -p gcs-sim                                      # simulated vehicle on 127.0.0.1:5760
cargo run -p marv-gcs -- --connect tcp:127.0.0.1:5760     # the window, connected to it
cargo run -p marv-cli -- --connect tcp:127.0.0.1:5760 status
```

With a board, plug in its USB port and use `--connect serial:/dev/ttyACM0` (on Linux the user must be in `dialout`), or
choose `Serial` in the window's top bar. Through the transmitter's WiFi backpack use `--connect udp:0.0.0.0:14550`.

## Building

The compiler is pinned in `rust-toolchain.toml`; on Linux the libudev development package is needed. Under a small memory
cap build with `-j 4`: the test binaries each carry the Map tab's HTTP stack. `tools/appimage.sh` packs the window into
one AppImage file.

## Check

```
tools/check.sh fast
tools/check.sh --negative
tools/check.sh --help
git config core.hooksPath tools/hooks
```

The tests need `/usr/bin/socat` for the serial cases; the ignored ones need a board, a recording or a network.
`tools/board_check.sh <dir>` runs the board tests with a board on its debug probe and USB port.

## MARV project

| Repository | Role |
|---|---|
| [MARV-FC](https://github.com/Lmx154/MARV-FC) | Flight-controller firmware for the MARV V2 board (RP2350B) |
| **MARV-GCS** (this repo) | Ground station (`marv-gcs`) and command line (`marv-cli`) |
| [MARV-sim](https://github.com/Lmx154/MARV-sim) | Simulator that runs the firmware's flight code |
| Links | [mavlink-device](https://github.com/Lmx154/mavlink-device) · [marv-dialect](https://github.com/Lmx154/marv-dialect) · [usb-cdc](https://github.com/Lmx154/usb-cdc) |

The message definitions come from [marv-dialect](https://github.com/Lmx154/marv-dialect), pinned by revision in
`Cargo.toml`.

## Licence

MIT, see `LICENSE`. The Log tab's file dialog uses the `rfd` crate (MIT) through the XDG desktop portal: no GTK is linked.
