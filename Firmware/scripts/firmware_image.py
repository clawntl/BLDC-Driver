# Firmware images for the CAN bootloader (docs/firmware-update.md).
#
# After the build, from firmware.bin (linked after the 4 KB bootloader):
#   <env>-<version>.bin       the update image: firmware.bin with the image
#                             header (board ID, version, size, CRC) written
#                             into its vector table. Sent over CAN.
#   <env>-<version>-full.bin  boards/<board>/bootloader.bin, padded to 4 KB,
#                             then the update image: the whole flash below the
#                             settings page. `pio run -t upload` writes this
#                             one over USB DFU, so a USB upload always
#                             installs (or refreshes) the bootloader too.
# The layout and header are in include/firmware_layout.h; keep in step.
import re
import struct
import subprocess
import sys
import zlib
from os.path import basename, isfile, join

Import("env")

FLASH_START = 0x08000000
BOOTLOADER_SIZE = 0x1000
APP_MAX_SIZE = 0x0801F800 - (FLASH_START + BOOTLOADER_SIZE)
APP_HEADER_MAGIC = 0x50414253  # "SBAP"
MAGIC_OFS, SIZE_OFS, CRC_OFS, INFO_OFS = 0x1C, 0x20, 0x24, 0x28

project = env.subst("$PROJECT_DIR")
pioenv = env.subst("$PIOENV")
board = pioenv[: -len("_test")] if pioenv.endswith("_test") else pioenv


def define(path, name):
    with open(path, encoding="utf-8") as f:
        m = re.search(r"^\s*#define\s+%s\s+(\d+)" % name, f.read(), re.M)
    if not m:
        sys.stderr.write("firmware_image.py: %s not found in %s\n" % (name, path))
        env.Exit(1)
    return int(m.group(1))


protocol_h = join(project, "include", "can_protocol.h")
version = tuple(define(protocol_h, "FIRMWARE_VERSION_" + p) for p in ("MAJOR", "MINOR", "PATCH"))
board_id = define(join(project, "boards", board, "bootloader_config.h"), "BOARD_ID")
bootloader_bin = join(project, "boards", board, "bootloader.bin")

build_dir = env.subst("$BUILD_DIR")
stem = "%s-%d.%d.%d" % (pioenv, *version)
update_bin = join(build_dir, stem + ".bin")
full_bin = join(build_dir, stem + "-full.bin")


def split_dfu_suffix(data):
    # PlatformIO adds a 16-byte DFU suffix to firmware.bin (dfu-suffix): IDs,
    # "UFD", its length (16) and a CRC. Returns (image, suffix fields or None).
    if len(data) >= 16 and data[-8:-5] == b"UFD" and data[-5] == 16:
        return data[:-16], data[-16:-4]
    return data, None


def with_dfu_suffix(data, fields):
    # The same fields, and the CRC (CRC-32 without the final inversion) of
    # everything before it.
    body = data + fields
    return body + struct.pack("<I", zlib.crc32(body) ^ 0xFFFFFFFF)


def make_images(source, target, env):
    with open(str(target[0]), "rb") as f:
        image, suffix = split_dfu_suffix(f.read())
    app = bytearray(image)
    if len(app) > APP_MAX_SIZE:
        sys.stderr.write("firmware_image.py: firmware is %d bytes, the most is %d (settings page at 0x0801F800)\n"
                         % (len(app), APP_MAX_SIZE))
        env.Exit(1)
    struct.pack_into("<IIII", app, MAGIC_OFS, APP_HEADER_MAGIC, len(app), 0,
                     board_id | version[0] << 8 | version[1] << 16 | version[2] << 24)
    struct.pack_into("<I", app, CRC_OFS, zlib.crc32(app))  # computed with the CRC word 0
    with open(update_bin, "wb") as f:
        f.write(app)

    if not isfile(bootloader_bin):
        sys.stderr.write("firmware_image.py: %s missing (pio run -e %s_boot)\n" % (bootloader_bin, board))
        env.Exit(1)
    with open(bootloader_bin, "rb") as f:
        boot = f.read()
    if len(boot) > BOOTLOADER_SIZE:
        sys.stderr.write("firmware_image.py: bootloader larger than 4 KB\n")
        env.Exit(1)
    with open(full_bin, "wb") as f:
        full = boot + b"\xff" * (BOOTLOADER_SIZE - len(boot)) + bytes(app)
        f.write(with_dfu_suffix(full, suffix) if suffix else full)

    print("Firmware %d bytes of %d (%.1f %%); update image %s, USB image %s"
          % (len(app), APP_MAX_SIZE, 100.0 * len(app) / APP_MAX_SIZE, basename(update_bin), basename(full_bin)))


# Runs after PlatformIO's own actions on firmware.bin (the DFU suffix). The
# images depend on bootloader.bin too: a new bootloader remakes firmware.bin
# (and so the images) even when the firmware itself is unchanged.
env.AddPostAction(join("$BUILD_DIR", "${PROGNAME}.bin"), make_images)
env.Depends(join("$BUILD_DIR", "${PROGNAME}.bin"), bootloader_bin)

# USB upload: the full image from the start of flash (bootloader included),
# through scripts/dfu_upload.py, which reports dfu-util's real result.
if env.subst("$UPLOAD_PROTOCOL") == "dfu":
    env.Replace(UPLOADCMD='"$PYTHONEXE" "%s" "$UPLOADER" $UPLOADERFLAGS "%s"'
                % (join(project, "scripts", "dfu_upload.py"), full_bin))
