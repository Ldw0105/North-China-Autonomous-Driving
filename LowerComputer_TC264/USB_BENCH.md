# TC264 USB motor bench

Current continuous-control version: see [USB_DRIVE.md](USB_DRIVE.md).
The older ordinary-control and diagnostic notes below are historical.

## Entry and hardware

- `Cpu0_Main.c`: `core0_main()` calls `tc264_usb_bench_main()`.
- `src/User/tc264_usb_bench.c`: test entry, PWM, 1 ms STM0 expiry, feedback.
- `src/User/car_link.h` and `.c`: packet parser and limits.
- `src/Driver/LQ_UART.c`: UART0 RX interrupt forwards the hardware FIFO to the parser.
- The test entry also polls pending hardware RX bytes with interrupts briefly disabled.
- Original main remains as `lq_legacy_core0_main()` and is not called.
- Camera, display, key, encoder and PID demos are not initialized.
- USB bridge uses UART0, TX P14.0, RX P14.1, 115200 8N1.
- UART configuration matches the working `TC264_Car` USB bridge code:
  baudrate prescaler 4, oversampling factor 8. The Longqiu defaults were 1 and 4.
- Motor PWM: P02.8 / ATOM0 channel 0, 1 kHz; direction P11.3 = 0.
- Motor pin and frequency follow the user's working `D:\zhinengche\Cpu0_Main.c`.
- That reference drives P11.3 high for positive commands and low for negative
  commands. This unsigned bench test keeps it low; rotation direction must be
  observed before integrating normal driving commands.
- Servo PWM: P33.9 / ATOM1 channel 1, 50 Hz.
- PWM pin mapping to the custom PCB still needs physical confirmation.
- Measured mechanical servo center: 830 (1660 us at 50 Hz).

## Limits and behavior

- Motor: 1..20 percent, 1..5000 ms, no servo pulse in the same command.
- Servo: 710..910, 1..250 ms, motor PWM = 0.
- Reset initializes PWM = 0; it does not start a motor test.
- A motor test expires locally after its requested duration, including when USB disconnects.
- Repeated live test packets cannot extend the deadline.
- Normal zero control or bench stop cancels a pulse.
- Normal control has a 300 ms timeout; the timed bench pulse uses its own deadline.
- Feedback measured speed is always 0: no encoder is initialized or calibrated.
- Feedback flags describe requested software outputs, not measured motor voltage or rotation.
- Startup and 500 ms heartbeat feedback allow diagnosis with power off.

## ADS build and flash

The installed TASKING license requires an ADS build. Build the imported project
`LQ_TC264DA_CameraC1224` in ADS. Confirm Build Finished with 0 errors.
The new output is `Debug/LQ_TC264DA_CameraC1224.hex`.
`Debug/LQ_TC264DA_LIB.hex` is the old supplied binary and must not be used.

With motor/servo power OFF and TC264 control power ON:

```powershell
& 'D:\AURIX-Studio-1.10.40\tools\AurixFlasherSoftwareTool_v3.0.18\AURIXFlasher.exe' `
  -hex 'D:\zhinengche\zhinengche\LowerComputer_TC264\Debug\LQ_TC264DA_CameraC1224.hex' `
  -id 0 -erase on -prog on -ver on -ucb off -connect 6 -start off `
  -log 'D:\zhinengche\zhinengche\LowerComputer_TC264\flash-usb-bench-log.xml'
```

After Flash Pass, disconnect the debug cable, retain the Orange Pi USB link,
and reset the TC264. Verify stop communication before enabling actuator power.

## Orange Pi

```bash
cd ~/tc264-bench-20261003-ZzoCxq
g++ -std=c++17 -O2 -Wall -Wextra -pthread tools/actuator_probe.cpp -o actuator_probe
./actuator_probe --motor-percent 20 --pulse-ms 5000 --dry-run
./actuator_probe --device auto --stop
```

Only after wheels are raised, an observer is present and power is enabled:

```bash
./actuator_probe --device auto --motor-percent 20 --pulse-ms 5000
```

This sends one pulse, without automatic repeat. Observe motion and direction.
For voltage diagnosis measure across the two motor connector terminals during
the pulse. Do not interpret 20% PWM as a calibrated vehicle speed.

## Frames

All multibyte fields are little endian. Checksum is the sum of preceding bytes modulo 256.

- Normal control (10 bytes): `42 01 0A speed_float32 servo_u16 checksum`.
- Bench (10 bytes): `42 02 0A motor_duty_u16 duration_ms_u16 servo_u16 checksum`.
- Motor duty uses a scale of 10000; 2000 is 20%.
- Bench stop: motor, duration and servo all zero.
- Feedback (16 bytes): `42 08 10 target_float32 measured_float32 servo_u16 flags seq checksum`.
- Flags: bit 0 active, bit 1 timeout, bit 2 outputs disabled, bit 3 bench supported,
  bit 4 motor pulse, bit 5 servo pulse.
- Diagnostic flags: bit 6 any RX byte observed, bit 7 RX interrupt observed.

## Status

The UART configuration revision was flashed with verification on 2026-10-04.
UART prescaler and oversampling now match the working old project (4 and 8).
After reset, both normal stop and bench stop frames were received byte for
byte, and feedback sequence advanced from 0 to 1 and 2. The Orange Pi
`./actuator_probe --device auto --stop` check also passed with sequence 4 and
both actuator pulse flags clear. The preceding revision received only about
three bytes per frame; matching the old UART configuration resolved the
observed receive failure.

After the user confirmed power on, raised wheels and an observer, one
`--motor-percent 20 --pulse-ms 5000` command was sent. Sequence 7 reported
motor pulse active and servo pulse inactive throughout, then both pulse flags
clear with a matching completion acknowledgement. The host process exited
successfully in 5.087 seconds, including handshake and serial overhead.
The user observed no wheel rotation. Additional user-requested 20% / 5000 ms
tests completed with sequences 10, 13 and 16, each reporting both outputs off
at completion (host elapsed 5.088, 5.086 and 5.078 seconds respectively).
For the last checks the user disconnected the motor plug and measured the
board-side U12 terminals. The reported reading was 0.00 V. This is an unloaded
DC-meter reading of a PWM output, not a waveform measurement. Software feedback
does not establish physical PWM or motor operation.

The user then supplied a known-working `D:\zhinengche\Cpu0_Main.c`. Its motor
EN/PWM output is P02.8 at 1 kHz, whereas all the tests above used P11.2 at
10 kHz. The test source has now been corrected to P02.8 at 1 kHz, using the
library's ATOM0 channel 0 / TOUT8 mapping. USB communication remains 115200
8N1; the reference uses a different 9600-baud protocol and servo scale, so it
must not replace the complete test entry unchanged. The motor pin correction
is source-only: it has not yet been compiled, flashed or tested. The previous
instruction to measure P11.2 is superseded; the motor control point is P02.8
according to the working reference. No pulse has been sent since the 0.00 V
report.
Original edited files were backed up in
`D:\zhinengche\handoff\LQ-original-before-usb-bench-20261003.zip`.
