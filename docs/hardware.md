# Hardware bring-up

## Observed on 2026-11-15

- Host: Apple silicon Mac, macOS.
- Serial path: `/dev/cu.usbmodem5AAF2637681`.
- USB product: `USB Single Serial`.
- USB VID:PID: `1a86:55d3`.
- USB serial: `5AAF263768`.
- WCH's driver identifies this VID:PID as a CH343 USB/serial converter:
  <https://github.com/WCHSoftGroup/ch343ser_linux/blob/main/udev/99-ch34x.rules>.
- Robot model, controller, firmware, baud rate, joint IDs, and joint limits:
  awaiting identification.

## Checks performed

- USB enumeration through the installed CLI succeeded.
- Opened the serial port at 115200 baud for 5 seconds with DTR/RTS disabled;
  no application bytes transmitted and no bytes received. This confirms the
  Mac can open the port, but does not confirm baud rate, controller response,
  motor power, or motion.
- Host CLI verified using a local pseudo-terminal: received the expected bytes,
  transmitted no command bytes, and handled invalid ports and durations.

## Integration approach

Keep the host-side transport separate from the robot's command protocol.
Keep model-specific joint maps and limits in `config/`. Put named behaviors such
as a wave above the adapter, so future sensors can trigger the same behavior
without duplicating low-level serial commands. Preserve factory firmware unless
the chosen interface requires a documented change.
