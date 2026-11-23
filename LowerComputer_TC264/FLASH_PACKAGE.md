# TC264 70% continuous-drive build

This package contains the source project after the continuous motor-control update.

Changes in this version:

- Address `03` continuous motor commands accept signed PWM percentages from `-70` to `+70`.
- The motor PWM path accepts up to 7000/10000 duty.
- After a stopped motor accepts a new direction, the firmware applies 30% PWM for 300 ms, then returns to the requested duty. Stop, timeout and reverse protection still clear PWM.
- Address `02` bounded bench pulses remain limited to the existing 20% test range.

## Build and flash

1. Open the project in ADS on a short ASCII path.
2. Refresh the project, then build the active `LQ_TC264DA_CameraC1224` target.
3. Confirm the build has no errors. The old `Debug/*.hex` files are excluded from this package and must not be reused.
4. Flash the newly generated HEX and verify it before connecting the motor power.
5. First send a zero-output command, then test the 70% request with the wheels raised and a physical power cutoff available.

The source entry point remains `tc264_usb_bench_main()`. The motor output is P02.8 at 1 kHz and the direction signal is P11.3.
