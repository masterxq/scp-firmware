# scp-firmware

Free firmware for the SCP of the MediaTek MT6785 (Helio G90/G95), a Cortex-M4F next to the application
processor. It runs the sensor hub of the Motorola moto g60s (codename lisbon) in place of the vendor firmware:
it reads the sensors, keeps their calibration, detects gestures and hands the events to Linux, also while the
application processor sleeps.

It speaks the host protocol of the vendor sensor hub (sensor IPI, CHRE config commands, event FIFO in DRAM, log
ring), so the Linux drivers work with either firmware.

## What it does (lisbon)
- Sensors: ICM-4N607 accelerometer and gyroscope (SCP SPI2), MMC5603 magnetometer and TMD2755 light and
  proximity sensor (SCP I2C0); accelerometer and gyroscope up to 400 Hz, magnetometer up to 100 Hz, light and
  proximity on change.
- Calibration from Linux: accelerometer offset, gyroscope bias (followed while the device rests), magnetometer
  hard iron offset, proximity thresholds and crosstalk offset, light scale.
- Gestures: camgest (twist the wrist twice) and chopchop (chop twice); they can wake the system.
- Event FIFO with latency (batching), time stamps on the 13 MHz system counter, sleep mode of the SCP in
  pauses, watchdog (10 s).

## Layout
| Path | Content |
|---|---|
| `chip/mt6785/` | chip part: start and exceptions, clocks (oscillator calibration), IPI with the AP, timers, watchdog, sleep, log ring, SCP I2C and SPI, linker script |
| `board/lisbon/` | board part: sensor wiring (`board.h`), sensor drivers, calibration, host protocol, gestures, main loop |
| `tests/gestures/` | PC test bench of the gesture detection on recorded sensor data |
| `tests/sensors/` | PC test benches of the sensor and SPI drivers with bus errors and chip resets |
| `fw/`, `host/` | minimal test firmware and its Linux test loader module (bring-up of new hardware) |
| `debian/` | Debian package, built by the workflow `deb` |

A board names its chip in `board/<board>/board.mk`; `make BOARD=<board>` links the chip part with that board.
Another MT6785 device gets its own `board/<name>/`.

## Build
```
make                # build/lisbon/scp-hub.bin
make test           # build/gesture-bench (host)
make sensor-test    # benches of the sensor and SPI drivers (host)
make testfw         # build/scpfw.bin
```
Needs clang, ld.lld and llvm-objcopy (Debian: clang lld llvm).

## Use
The Debian package `tuxling-scp-firmware-lisbon` installs `/usr/lib/firmware/lisbon/scp-hub.bin` and
`/usr/lib/modprobe.d/tuxling-scp-firmware-lisbon.conf` with

```
options mtk_scp mt6785_firmware=lisbon/scp-hub.bin
```

The kernel needs mtk_scp with MT6785 support and its parameter `mt6785_firmware` (a firmware file instead of
the image the bootloader started) and the sensor hub driver `lisbon-scp-hub`
([kernel](https://github.com/masterxq/linux)). Without the parameter, or with it empty, the vendor firmware runs.

The workflow `deb` builds the package on every push; builds of `main` go to the APT registry
[codeberg.org/tuxling](https://codeberg.org/tuxling).

## License
The firmware is GPL-3.0-or-later (`COPYING`); the Linux test module under `host/` is GPL-2.0-only.

Parts of this project were written with the help of an AI assistant.
