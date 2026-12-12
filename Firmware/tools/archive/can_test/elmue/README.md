# ElmüSoft Candlelight Python classes (third-party)

These files are the Python sample application for the CANable 2.5 firmware, from [our fork](https://github.com/clawntl/CANable-2.5-firmware-Slcan-and-Candlelight) of ElmüSoft's firmware (the firmware CAN Bench uses). They're bundled here so that `cantest.py`, `cantest_gui.py` and `../../sound/play_notes.py` work without any extra setup.

- **Source:** [clawntl/CANable-2.5-firmware-Slcan-and-Candlelight](https://github.com/clawntl/CANable-2.5-firmware-Slcan-and-Candlelight), folder `Samples/Python/Source`, branch `claude/python-newer-firmware` (commit `b332a99`), based on ElmüSoft's [original](https://github.com/Elmue/CANable-2.5-firmware-Slcan-and-Candlelight).
- **License:** BSD 3-Clause, Copyright ElmüSoft. See [License.txt](License.txt). This license applies to the files in this folder only. The rest of the BLDC-Driver repository is AGPL-3.0.
- **Changes:** none. The files are as published in the fork. Only their line endings may differ.

## Known issues

The test tool works around two issues in `OsLibrary_Windows.py` at runtime, so the files in this folder stay unmodified:

1. **64-bit Python, adapter listing:** `EnumDevices()` fails with "API Error 6: The handle is invalid". The SetupAPI functions are called without ctypes `restype`/`argtypes`, so the `HDEVINFO` handle is truncated to 32 bits. The tool's fix is `_fix_elmue_setupapi_types()` in `cantest.py`.
2. **Crash after closing the adapter:** `Close()` lets the receive thread exit while its overlapped `WinUsb_ReadPipe()` is still pending. Cancelling that read then writes into the thread's freed `OVERLAPPED` structure, and the process crashes with an access violation on a later open or soon after. The tool's fix is `ElmueBus._stop_pipe_thread()` in `cantest.py`.

To update these files, copy the newer versions from the fork and update the commit above. If upstream fixes either issue, the corresponding workaround can be removed.
