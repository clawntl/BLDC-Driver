# Firmware update over CAN

From firmware 1.12 (protocol 11), a board can be updated over the CAN bus, classic or CAN FD, without USB. A small **CAN bootloader** in the first 4 KB of flash takes the new image from a host:

- CAN Bench: **Firmware…** on a motor card;
- the robot's controller (ESP32-S3 / S31): `Firmware/tools/can-update`, for example with a file uploaded to its web page;
- your own code, using the protocol below.

USB DFU works as before, and it is how a board gets the bootloader in the first place.

## Flash layout

| Address | Size | What |
|---|---|---|
| `0x08000000` | 4 KB | CAN bootloader (`src/bootloader/`) |
| `0x08001000` | up to 122 KB (124,928 B) | Firmware |
| `0x0801F800` | 2 KB | Settings and anti-cogging table (unchanged) |

The numbers are in `Firmware/include/firmware_layout.h`. The firmware is linked at `0x08001000` (`board_build.flash_offset` in each `board.ini`).

## Images

The build writes two files next to `firmware.bin` in `.pio/build/<env>/`:

| File | What | For |
|---|---|---|
| `<env>-<version>.bin`, e.g. `minifoc_mk2-1.12.0.bin` | The **update image**: the firmware, with an image header in its vector table | CAN: CAN Bench, the controller |
| `<env>-<version>-full.bin` | `boards/<board>/bootloader.bin`, padded to 4 KB, then the update image | USB DFU at `0x08000000` |

`pio run -e <board> -t upload` (USB DFU) writes the **full** image, so a USB upload always installs or refreshes the bootloader too. The settings page is not touched.

The **image header** sits in vector table words 7–10, which the Cortex-M4 doesn't use:

| Offset | Content |
|---|---|
| `0x1C` | Magic `0x50414253` (`"SBAP"`) |
| `0x20` | Image size in bytes |
| `0x24` | CRC-32 (IEEE, as zlib) of the whole image, computed with this word as 0 |
| `0x28` | Board ID (byte 0x28), firmware version major, minor, patch (bytes 0x29–0x2B) |

The **board ID** says which board an image is for: 1 = BLDC-Driver v0.2, 2 = MiniFOC Mk2 (`BOARD_ID` in `boards/<board>/bootloader_config.h`). The bootloader refuses an image for another board, and the firmware reports its board ID in `CMD_GET_BOARD_INFO` page 0, byte 7.

`boards/<board>/bootloader.bin` is built from `src/bootloader/` with `pio run -e <board>_boot`, and committed. CI checks that it matches the source.

## The bootloader

At every reset the bootloader runs first:

1. If the firmware asked for USB DFU (`dfu`), it starts the ST ROM bootloader.
2. It checks the firmware's header and CRC. With valid firmware it listens on the bus for **100 ms** (`BL_WINDOW_MS`), then starts the firmware.
3. It stays, and takes an update, in three cases: a `BL_*` command arrives in that window, the firmware asked for it (`CMD_FW_UPDATE`), or there is no valid firmware.

While it stays:

- Its heartbeat is `[0x03][4][0][0][0]`, every 100 ms (driver state 4 = `BOOTLOADER`). It also sends this heartbeat once at every reset, so a host sees a board restart.
- It answers the `BL_*` commands, plus `CMD_REBOOT` (starts the firmware) and `CMD_FW_UPDATE` (OK). Other commands get a NACK.
- The status LED blinks slowly, and quickly while an update runs.
- A board with no node ID uses node 0: commands on `0x020`, replies on `0x100`.

The bootloader:

- Uses the board's node ID from the settings page, and the same bus timing as the firmware: 1 Mbit/s, and 5 Mbit/s for the data phase of FD frames with bit-rate switch.
- Answers in the format of the host's last frame, as the firmware does.
- Never drives the motor: the PWM pins stay inputs.
- On the BLDC-Driver v0.2, first sets the DRV8316's buck converter to 5 V, because the CAN transceiver runs from it.

**Safe against power loss.** `BL_BEGIN` erases the first page of the firmware, so the board no longer has valid firmware and stays in the bootloader from then on. Block 0, which holds the header, is written last, by `BL_FINISH`, and only after the whole image has been checked. A board that loses power mid-update comes back up in the bootloader; run the update again.

**Rescue.** If the firmware hangs or no longer answers (a bad build, for example), send `BL_STATUS` to the board every few ms and power-cycle or reset it. The bootloader answers within its 100 ms window and stays. Then update.

## Protocol

The commands go on the board's command ID (`0x020 + n`); the replies come back on its telemetry ID (`0x100 + n`). Details are in `Firmware/include/can_protocol.h`.

**Into the bootloader.** Send `CMD_FW_UPDATE` (`0x2B`) to the firmware with the key bytes `[0x2B][0xB0][0x07]`.
- The firmware replies `[0x2B][0]`, stops the motor and restarts into the bootloader. Poll `BL_STATUS` until it answers, about 0.2 s.
- Without the key bytes the reply is `[0x2B][2]`.
- A board without the bootloader replies `[0x2B][1]`. Its firmware was installed over USB before 1.12, or with an old full image: flash it once over USB.
- A firmware that can do this sets `CAP_CAN_UPDATE` (bit 3) in `CMD_GET_BOARD_INFO` page 0, and reports the bootloader version (0 = none) in `CMD_GET_INFO` byte 6.

**Bootloader commands:**

| CMD | Request | Reply | |
|---|---|---|---|
| `0x50` `BL_STATUS` | `[0x50]` | `[0x50][bootloader version][state][board ID][1 = valid firmware][major][minor][patch]` | State: 0 idle, 1 receiving, 2 done |
| `0x51` `BL_BEGIN` | `[0x51][image size, u24 big-endian]` | `[0x51][status]` | Starts an update; invalidates the firmware |
| `0x52` `BL_BLOCK` | `[0x52][block]` | `[0x52][block][status]` | Then the block's data frames |
| `0x53` `BL_BLOCK_END` | `[0x53][block][CRC-32, u32 BE][bytes, u16 BE]` | `[0x53][block][status]` | Checks the block and writes it (~50 ms) |
| `0x54` `BL_FINISH` | `[0x54]` | `[0x54][status]` | Checks the image CRC, writes block 0 |
| `0x55` `BL_START_APP` | `[0x55]` | `[0x55][status]` | Starts the firmware |

**Status:**

| Value | Name | Meaning |
|---|---|---|
| 0 | `OK` | |
| 1 | `ERR_STATE` | Not now: `BL_BEGIN` first, or the block number is out of range |
| 2 | `ERR_SIZE` | The image is larger than 124,928 bytes (or tiny) |
| 3 | `ERR_LENGTH` | The block's byte count is wrong |
| 4 | `ERR_CRC` | The block's CRC doesn't match: send the block again |
| 5 | `ERR_FLASH` | Flash erase, write or read-back failed |
| 6 | `ERR_IMAGE` | Block 0 is not an image for this board (header, board ID, size) |
| 7 | `ERR_INCOMPLETE` | `BL_FINISH`: blocks are missing, or the image CRC doesn't match |
| 8 | `ERR_NO_APP` | `BL_START_APP` without valid firmware |

**Blocks.** The image is sent in 2 KB blocks, one flash page each. Block *b* is image bytes `b × 2048` onwards; the last block is shorter.
- After `BL_BLOCK`, send the block's bytes on **`0x300 + n`**, in order.
- Every byte of a data frame is image data, so frames are never padded: 8 bytes per classic frame, or up to 64 per CAN FD frame.
- An FD frame's length must be a valid FD length (0–8, 12, 16, 20, 24, 32, 48, 64). Split the rest of a block accordingly: 2048 bytes = 32 × 64, and the 24 bytes left at the end of an image could go as one 24-byte frame, or as 16 + 8.
- Then send `BL_BLOCK_END` with the block's CRC-32 and byte count. A block can be sent again at any time, so on `ERR_CRC` (a lost frame) send it again.

**An update:**

```
host → firmware     CMD_FW_UPDATE B0 07          → [2B][0], the board restarts
host → bootloader   BL_STATUS (until it answers)  → [50][1][0][board ID][1][1][12][0]
                    BL_BEGIN size                 → [51][0]
  for each block:   BL_BLOCK b                    → [52][b][0]
                    data frames on 0x300 + n
                    BL_BLOCK_END b crc len        → [53][b][0]   (ERR_CRC: this block again)
                    BL_FINISH                     → [54][0]
                    BL_START_APP                  → [55][0], the new firmware starts
host → firmware     CMD_GET_INFO (until it answers with the new version)
```

Before it starts, a host should check:
- the image header: magic, size and CRC;
- that the image's board ID matches the board's (`CMD_GET_BOARD_INFO` page 0, byte 7, or `BL_STATUS`);
- that the board has `CAP_CAN_UPDATE`.

Update several boards one after another: a board in its bootloader doesn't drive its motor.

**Time.** A MiniFOC image of about 100 KB is 50 blocks. Writing each page takes about 40 ms; the data takes about 1.7 s on classic CAN at 1 Mbit/s and much less on CAN FD. Not measured yet: about 3 s on FD and 5 s on classic.

## CAN Bench

**Firmware…** on a motor card opens the board's firmware window. It shows the board, its firmware and CAN bootloader versions, and whether it is running its firmware or waiting in its bootloader. **Choose image and update…**:
- asks for the image, checks it against the board and asks to confirm;
- runs the update, with a progress bar;
- retries a failed block up to 3 times.

It works with the board in its firmware or already in its bootloader, so it can also finish an interrupted update. **Leave bootloader** starts the firmware of a board that is waiting in its bootloader.

From the command line:

```
can-bench --profile bldc-driver.toml --open --sequence "Update firmware" --node 1 --file minifoc_mk2-1.12.0.bin --yes --exit
```

To update every board of a robot as part of provisioning, see [Provisioning](provisioning.md) (`provision.py --firmware`).

## The controller (ESP32)

`Firmware/tools/can-update` is a portable C++ updater (`BldcCanUpdater`) with an ESP32-S3 / S31 example using ACAN-ESP32FD. It is non-blocking: feed it the received frames and call `poll()`. A host test, run by CI, checks it against a simulated bootloader. See its [README](../Firmware/tools/can-update/README.md).
