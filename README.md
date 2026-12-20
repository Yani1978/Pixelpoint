# Pixelpoint

Pixelpoint is an accuracy-focused Game Boy Advance emulator for Android, written in C++.

> **Early development.** Games can't be displayed yet. Right now only the CPU and memory work.

## What works so far
- Memory bus and cartridge loading
- ARM7TDMI CPU (ARM and Thumb), covered by 112 unit tests
- Android app with a ROM picker and touch controls

## Coming next
- [ ] Timers, DMA and save support
- [ ] Graphics
- [ ] Sound
- [ ] Gamepad support and settings

## How to get the app
1. Open the **Actions** tab on this repo.
2. Open the latest **Build APK** run.
3. Download **pixelpoint-apk**, unzip it, and install `app-debug.apk`.

## Using it
Pixelpoint doesn't include any games or BIOS. You pick your own game file inside the app.

## Contributing
Bug reports and ideas are welcome. Open an issue and say which game you tried and what happened.

## Legal
Pixelpoint is not affiliated with or endorsed by Nintendo. "Game Boy Advance" is a trademark of Nintendo.

Licensed under the MIT License. See `LICENSE`.
