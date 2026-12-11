# Motors

Motors used with these boards, with the values the firmware's [motor identification](firmware.md#motor-firmware-111) (`motor id`) measured. To use one, either run `motor id` on your board or type its values in (`set pp`, `set r`, `set l`, `set kv`, then `save`).

R and L are **per phase**: half of what a meter shows between two motor wires. Kv uses SimpleFOC's convention (rpm per volt); the torque constant is per amp of q-axis current.

| Motor | Pole pairs | R (Ω/phase) | L (mH/phase) | Kv (rpm/V) | Torque constant (N·m/A) | Current loop from R, L (P, I) | Measured on |
|---|---|---|---|---|---|---|---|
| iFlight iPower GM3506 (the boards' default) | 11 | 2.87 | 0.24 | 131 | 0.063 | 0.12, 1440 | MiniFOC Mk2, firmware 1.11, 11.4 V; three runs within 1 % (R), 2 % (L), 0.5 % (Kv) |

The firmware's defaults (`Firmware/include/motor_config.h`) are the GM3506's datasheet values: 11 pole pairs and 2.8 Ω (its 5.6 Ω is line to line).

## Adding a motor

Run `motor id` with the motor free to turn, then `motor` to print the results, and add a row. Note the board and the supply voltage. A few things to check:

- **Pole pairs** should be within ±0.1 of a whole number (`Pole pairs 11 (11.08)`). Count the magnets and halve it if in doubt.
- **L** comes from the impedance at 2 kHz. When ωL is much smaller than R (very low-inductance motors), it is less accurate.
- **Kv** needs the rotor to reach 25 rad/s. A motor with a high Kv on a small supply reaches it easily; one with a very low Kv on a low supply may not (`test speed not reached`).
