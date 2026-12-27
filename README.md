# esp32-airpods-pc-audio

Play PC audio on AirPods through an ESP32, for a PC without Bluetooth.

## Status

- [x] Beep test: an ESP32 connects to AirPods 4 and plays a quiet beep
- [x] Stream PC audio over the USB serial cable (tested with AirPods 4)
- [x] AirPods stem presses control playback on the PC (tested with AirPods 4)
- [x] Pauses the Bluetooth stream when the PC is quiet, and only connects to the paired AirPods
- [ ] Higher quality: Bluetooth (SBC) compression on the PC (written, not yet tested on hardware in this version)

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

`pc/airpods_sender.c` captures Windows output, compresses it to SBC, the Bluetooth audio format, and sends the frames at 921600 baud. `firmware/stream` passes them to the AirPods unchanged, so the sound is compressed only once. The linker replaces the Bluetooth library's encoder call with ours (`__wrap_SBC_Encoder`), so ESP-IDF itself is not modified.

The firmware and the sender must be from the same version. The SBC encoder is [google/libsbc](https://github.com/google/libsbc) (Apache 2.0), in `third_party/libsbc`.

Build the sender with:

```
zig cc -target x86_64-windows-gnu -O2 -Icommon -Ipc -Ithird_party/libsbc/include pc/airpods_sender.c third_party/libsbc/src/sbc.c third_party/libsbc/src/bits.c -o airpods-sender.exe -lole32 -ladvapi32 -luser32 -lshell32 -lgdi32 -Wl,--subsystem,windows
```

The sender has no window. Its tray icon near the clock is green while sending and grey while waiting for the ESP32. Right-click it and choose Exit before flashing.

After the first pairing the ESP32 only connects to that same device. Flash it again to pair a different one (flashing erases the pairing).
