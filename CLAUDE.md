# BLDC-Driver

STM32G431 + DRV8316 FOC motor driver firmware (SimpleFOC, PlatformIO) for the BLDC-Driver v0.2
and the MiniFOC Mk2. Docs: `docs/firmware.md`, `docs/can-protocol.md`, `docs/boards/`.

## FOC loop rate comes first

The FOC loop rate is the priority over every other feature. Anything that runs in `loop()` or
inside `loopFOC()`/`move()` must not slow it down:

- No blocking work per loop: no `analogRead()` (STM32duino re-initialises and calibrates the ADC
  on every call, ~150 µs), no I2C/SPI transactions, no `Serial` printing, no `delay()`.
  Do slow things on a timer (every N ms), by DMA, or from flags set elsewhere.
- Measure before and after any change that touches the loop: `config` (or `cur`) on the serial
  console shows `FOC loop … Hz` while FOC runs (`start`), and CAN `PARAM_FOC_LOOP_HZ` reads it.
  Note the numbers in the commit message.
- Reference: MiniFOC Mk2 (inline current sense, fast ADC reads) ~15.4 kHz, `loopFOC()` ~44 µs,
  `move()` ~9 µs (before the fast ADC reads: ~2 kHz); BLDC-Driver v0.2 (low-side) ~17.2 kHz.

## Build

`~/.platformio/penv/Scripts/pio.exe run -e minifoc_mk2` (or `-e bldc_driver_v02`) in `Firmware/`.
Build both boards before committing a change to shared code.

## Provisioning a robot

`Firmware/tools/provisioning/`: `provision.py` (configure, calibrate and test every board over CAN
through CAN Bench, with a report), `psu.py` (WeAct bench supply) and `usb_console.py`. Read its
`README.md` before running them: the motors spin, never run WeAct's `com_pdpower.py`, and don't
save or reset the supply. Procedure: `docs/provisioning.md`.

## Workflow

New features go on a branch, are tested on hardware, then merged into `main` with the user's OK.
