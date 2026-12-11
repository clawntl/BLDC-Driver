# <board>_boot environments: after the build, copy the bootloader to
# boards/<board>/bootloader.bin (committed; see [bootloader] in platformio.ini).
import shutil
import sys
from os.path import isdir, join

Import("env")

board = env.subst("$PIOENV")[: -len("_boot")]
committed = join(env.subst("$PROJECT_DIR"), "boards", board, "bootloader.bin")

# CMSIS headers from the packages the firmware's environments install (same
# versions; build a firmware environment first on a fresh machine).
packages = env.subst("$PROJECT_PACKAGES_DIR")
cmsis_device = join(packages, "framework-arduinoststm32", "system", "Drivers", "CMSIS",
                    "Device", "ST", "STM32G4xx", "Include")
cmsis_core = join(env.PioPlatform().get_package_dir("framework-cmsis"), "CMSIS", "Core", "Include")
for path in (cmsis_device, cmsis_core):
    if not isdir(path):
        sys.stderr.write("Bootloader: %s missing - build a firmware environment first\n" % path)
        env.Exit(1)
env.Append(
    CPPPATH=[cmsis_device, cmsis_core],
    LINKFLAGS=["-nostartfiles", "--specs=nano.specs"],
)


def copy_bin(source, target, env):
    shutil.copyfile(str(target[0]), committed)
    print("Bootloader copied to boards/%s/bootloader.bin" % board)


env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", copy_bin)
