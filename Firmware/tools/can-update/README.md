# BldcCanUpdater

Updates the firmware of BLDC-Driver v0.2 and MiniFOC Mk2 boards over CAN or
CAN FD, from the robot's controller (ESP32-S3: classic CAN; ESP32-S31: CAN FD).
It is the controller-side half of the CAN bootloader; the protocol is in
[`docs/firmware-update.md`](../../../docs/firmware-update.md) and
`Firmware/include/can_protocol.h`.

Portable C++17 with no Arduino or ESP-IDF calls. The host supplies three things:

- `bldc::CanPort`: sends a frame without waiting, says whether to use CAN FD, and gives a millisecond clock.
- `bldc::ImageSource`: reads the update image (LittleFS, SPIFFS, PSRAM, ...).
- Every received CAN frame goes to `Updater::onFrame()`.

Nothing blocks: call `poll()` every pass of the loop.

```cpp
bldc::Updater up(port);
if (!up.start(node, image)) { /* not an update image */ }
// in loop(): feed received frames to up.onFrame(), then
up.poll();
if (up.state() == bldc::Updater::State::Done) { /* new firmware runs */ }
if (up.state() == bldc::Updater::State::Failed) { /* up.error(), up.failedIn(), up.blStatus() */ }
```

## The image

Use `<board>-<version>.bin` from the firmware build (`.pio/build/<env>/`), for
example `minifoc_mk2-1.12.0.bin`. The `-full` file is for USB (DFU) and holds the
bootloader too. `bldc::inspectImage()` reads the board ID and version from the
image header, so a web page can show them before the update starts. The board
refuses an image built for another board.

## What happens

1. **Probe:** `CMD_GET_INFO` and `BL_STATUS` are sent to the node to find out whether the board runs its firmware or its bootloader.
2. **Into the bootloader (firmware only):** `CMD_GET_BOARD_INFO` checks the board ID and `CAP_CAN_UPDATE`, then `CMD_FW_UPDATE` restarts the board into its bootloader. `BL_STATUS` is polled until it answers.
3. **Transfer:** `BL_BEGIN` (size), then for each 2 KB block: `BL_BLOCK`, the data frames on `0x300 + node`, and `BL_BLOCK_END` with the block's CRC-32. A block that fails is sent again, up to 3 tries.
4. **Finish:** `BL_FINISH` makes the bootloader check the whole image and write block 0 last. `BL_START_APP` starts it, and `CMD_GET_INFO` waits for the new version.

A MiniFOC image (~100 KB, 50 blocks) should take roughly 3 s on CAN FD and 5 s on
classic CAN at 1 Mbit/s. That is an estimate, not yet measured: erasing and
writing each 2 KB page takes about 40 ms, and the classic data frames take about 1.7 s.

If the update stops halfway (power, cable, `cancel()`), the board stays in its
bootloader. Its heartbeat shows driver state 4 (`BOOTLOADER`). Run the update
again to finish it.

Several boards: update them one at a time (`start()` again when one is done).
Node 0 is a board without a node ID.

## Files

- `BldcCanUpdater.h/.cpp`: the updater. As a PlatformIO library: `lib_deps = symlink://<path>/tools/can-update`.
- `examples/esp32/`: an ESP32-S3 / S31 sketch using [ACAN-ESP32FD](https://github.com/clawntl/ACAN-ESP32FD). The image comes from LittleFS; `update <node> [file]` on the serial monitor starts the update.
- `test/updater_test.cpp`: a host test against a simulated board. It covers classic and FD transfers, a board already in its bootloader, the wrong board, no bootloader, a corrupted frame, a block that keeps failing, a full send queue, an interrupted update and a bad image. It also checks the constants against `can_protocol.h`.

```sh
cd Firmware/tools/can-update
g++ -std=c++17 -Wall -Wextra -I. -I../../include test/updater_test.cpp BldcCanUpdater.cpp -o updater_test
./updater_test ../../.pio/build/minifoc_mk2/minifoc_mk2-1.12.0.bin
```
