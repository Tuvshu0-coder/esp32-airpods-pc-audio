# esp32-airpods-pc-audio

Play PC audio on AirPods through an ESP32, for a PC without Bluetooth.

## Status

- [x] Beep test: an ESP32 connects to AirPods 4 and plays a quiet beep
- [x] Stream PC audio over the USB serial cable (tested with AirPods 4)
- [x] AirPods stem presses control playback on the PC (tested with AirPods 4)

## Hardware

An original ESP32 (not the S3, which has no Bluetooth Classic) and a USB data cable. No wiring or soldering.

## Flash the beep test (Windows)

1. Rename the AirPods to `MyPods`.
2. Install your board's USB-to-serial driver if no COM port appears (CP210x or CH340).
3. Download `esptool.exe` from the [esptool releases](https://github.com/espressif/esptool/releases) and put it in `release/`.
4. Run `release/FLASH.bat`. Hold BOOT if it stays on "Connecting...".
5. Put the AirPods in pairing mode near the board.

## Build from source

With ESP-IDF 5.4:

```
cd firmware/beep-test
idf.py set-target esp32 build
```

The firmware is adapted from Espressif's `a2dp_source` example (Unlicense OR CC0-1.0).

## PC audio streaming

`firmware/stream` receives IMA ADPCM audio at 921600 baud and plays it over A2DP. `pc/airpods_sender.c` captures Windows output and sends it.

Build the sender with:

```
zig cc -target x86_64-windows-gnu -O2 -Icommon pc/airpods_sender.c -o airpods-sender.exe -lole32 -ladvapi32 -luser32 -lshell32 -lgdi32 -Wl,--subsystem,windows
```

The sender has no window. Its tray icon near the clock is green while sending and grey while waiting for the ESP32. Right-click it and choose Exit before flashing.

After the first pairing the ESP32 only connects to that same device. Flash it again to pair a different one (flashing erases the pairing).
