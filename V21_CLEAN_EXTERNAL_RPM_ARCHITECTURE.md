# Clean Conor baseline + external RPM UART bridge

This overlay is deliberately based on Conor's public `rcom-device` repository.

## Ownership

- Conor's USB serial/API stack owns connect, initialise, homing, mode,
  enable/disable, CANopen, drive faults, and safety.
- The added UART adapter can only:
  - query readiness;
  - write a bounded target velocity through the existing
    `FestoDrive::setTargetVelocity()` API;
  - write zero on lease timeout.
- The Raspberry Pi owns the harmonic estimator and supervisory math.
- The gateway ESP32 only forwards JSON between UDP and UART.

## Motor ESP32 UART

- RX: GPIO 18
- TX: GPIO 17
- Baud: 921600
- Framing: 8-N-1

The USB command surface remains Conor's original `CommandManager`.

## Adapter boundary

When Conor's new stack arrives, replace only
`CurrentRcomMotorRpmSink`. The Pi, UDP protocol, gateway, controller,
and UI remain unchanged.
