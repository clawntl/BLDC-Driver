# Runs dfu-util for `pio run -t upload` (see firmware_image.py):
#   python dfu_upload.py <dfu-util> <its arguments...> <image>
# Passes its output through, and judges the upload by what dfu-util says, not
# its exit code: with `-s 0x08000000:leave` the STM32 starts the firmware as
# soon as the download ends, dfu-util's last status request then fails
# ("Error during download get_status") and it exits with 74 although the image
# was written. "File downloaded successfully" is the real result.
import os
import subprocess
import sys

args = sys.argv[1:]
print("Uploading %s (CAN bootloader + firmware) to 0x08000000" % os.path.basename(args[-1]), flush=True)
proc = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace")
sys.stdout.write(proc.stdout)
if "File downloaded successfully" in proc.stdout:
    if proc.returncode != 0:
        print("(dfu-util exit code %d after the board left DFU mode: the upload is complete)" % proc.returncode)
    sys.exit(0)
sys.exit(proc.returncode or 1)
