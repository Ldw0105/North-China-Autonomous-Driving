# Continuous percent-PWM drive

This document supersedes the ordinary-control behavior in USB_BENCH.md.
See ../UpperComputer_OrangePi/docs/tc264-continuous-drive.md
for the Chinese host guide, commands and configuration.

- Firmware: source updated for signed continuous drive up to 70%; rebuild and flash required.
- Existing HEX in `Debug/` is from the previous 20% firmware and must not be used for this change.
- Flash log: flash-servo-tom-log.xml.
- HEX SHA256: 8D911B011A4E66B49E38F6F0D3E8DC920C002932164A8363492447EEAB9BFBA8.
- Software tests: drive limits, timeout, wrap, motor ramp/reversal and host
  mapping PASS; existing PTY transport/configuration/lifecycle tests PASS.
- Previous build communication/watchdog check: PASS with actuator power off.
  /dev/ttyUSB0 at 115200 8N1 acknowledged address-3 stop, simultaneous
  +/-8 percent and steering 810/850, refresh, watchdog expiry and final stop.
  This validates software acknowledgements, not measured PWM or wheel motion.
- Host stop checks: drive_probe and actuator_probe alternated for 3 cycles,
  all 6 checks PASS after using servo 829 as the zero-only handshake marker
  to distinguish it from a previous process's closing ACK at servo 830.
- Physical servo test on the initial ATOM version: no observed movement.
  The servo route has been restored to the previously successful TOM1 channel 1.
  Current build power-off stop, continuous control and watchdog checks: PASS.
  Current build physical movement check: FAILED; no servo movement observed
  with raised wheels during 830 and 800-to-830 requests. ACKs alone do not
  establish a usable servo signal.
  Read-only DAS inspection with actuator power off: TOM1 channel 1 counter
  advances, CM0/SR0=7813, P33.9 mode=0x88 and TOUT31 selects TOM1.
  Idle CM1/SR1=0 is expected. Active compare values remain unverified because
  new serial requests were not accepted during this debug connection
  (feedback sequence stayed at 192). No further firmware fix is confirmed.

Address 3 is a 10-byte frame: 42 03 0A, little-endian float PWM percent,
little-endian uint16 servo, low 8 bits of the sum of the preceding 9 bytes.
Accepted range: signed PWM percent [-70,70], servo [710,910].
Zero percent with zero servo disables both PWM outputs.
Zero percent with servo 830 holds the measured mechanical center.
Commands expire after 300 ms; boot, reset, stop and timeout disable PWM.

Motor output: P02.8, ATOM0 channel 0, 1 kHz. Direction: P11.3;
positive percent uses high, negative percent uses low.
Physical forward direction must be observed and can be flipped in host config.
Servo output: P33.9, TOM1 channel 1, 50 Hz, center 830 nominally 1660 us.
The period is computed from actual FXCLK2 frequency, with rounded duty ticks.
Global GTM and motor CMU clock settings are preserved. The general LQ TOM
helper is not used: its fixed 6.25 MHz / 50 Hz period exceeds 16 bits.
Motor ramp: a nonzero command starts with 30% PWM for 300 ms to overcome
static friction, then holds the requested value; reduction/stop is immediate,
and direction changes wait 20 ms at zero PWM.

Address 1 accepts only zero-speed diagnostics and never enables outputs.
Address 2 retains bounded bench pulses and the previously tested low direction.
16-byte feedback address 8 retains its layout; target_speed is PWM percent
for address 3, measured_speed is zero with encoder-unavailable bit 7 set.
Status: bit 0 active, bit 1 timeout, bit 2 outputs disabled,
bit 3 bench supported, bits 4/5 bench motor/servo active,
bit 6 percent-drive supported, bit 7 encoder unavailable.

Entry point remains tc264_usb_bench_main(); original camera/PID main is not run.
Changing host speed, direction or center within these bounds needs no flash.
Changing hard bounds, pin routing or adding encoder control needs a new build.
