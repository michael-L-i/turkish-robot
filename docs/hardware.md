# Hardware bring-up

## Observed on 2026-11-15

- Host: Apple silicon Mac, macOS.
- Serial path: `/dev/cu.usbmodem5AAF2637681`.
- USB product: `USB Single Serial`.
- USB VID:PID: `1a86:55d3`.
- USB serial: `5AAF263768`.
- WCH's driver identifies this VID:PID as a CH343 USB/serial converter:
  <https://github.com/WCHSoftGroup/ch343ser_linux/blob/main/udev/99-ch34x.rules>.
- Robot identified by user: SO-101.
- Six STS3215 servos (model 777), standard IDs 1–6, responded at 1 Mbps.
- Existing joint limits were read from servo memory; no recalibration performed.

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

## First motion result

The wrist-roll motor (ID 5) physically moved according to encoder feedback, from
2669 to approximately 2771 ticks (about 9 degrees). The full three-cycle wave
was **not completed**: the servo reported 57°C after about 1.3 seconds, crossing
the host's 55°C cutoff. An earlier attempt stopped on a corrupt serial reply;
bounded retries and input-buffer recovery were added before the second attempt.

After stopping, all six joints were verified torque-off. The wrist speed and
goal-time registers were restored to zero. All other joint encoder positions
were unchanged. Wrist temperature subsequently fell to 46°C with torque off.
The bus reports approximately 11.6 V, and servo memory has a 14 V upper limit.
These readings do not establish the voltage rating printed on the physical servo.

The temperature rise in this first test remains unexplained. The original 55°C
host cutoff was later changed to a configurable 65°C at the user's request;
the servo's stored 70°C protection setting was not changed.

A compact record is tracked in [first-motion.json](first-motion.json); full local
telemetry remains in ignored `logs/`. No firmware, IDs, or calibration were changed.

## November 16 connection check

The user reported connecting the proper power bank and requested another wave.
The same USB adapter and serial path are present, and the port opens exclusively.
Status and individual pings at the previously working 1 Mbps received no replies
from any of IDs 1–6. No new motion commands were sent. Motor power, cabling, and
power-bank output need checking before movement can be verified.

### Later November 16: communication restored

After a further power change, all six servos responded at 1 Mbps, reporting
4.9–5.1 V and 20–22°C. Ran the configured wrist wave with a 65°C host cutoff.
The wrist encoder remained at 1420 ticks while the goal increased to 1485 and
reported load rose from 0 to 252/1000. The host stopped on tracking error after
approximately 0.48 seconds. Wrist temperature remained 21°C.

Read-back confirmed wrist torque, speed, and goal-time restored to zero, with all
other joints still torque-off. The full wave did not complete. Requested physical
wrist/gripper clearance and the wrist servo's printed voltage rating before any
further motion. Detailed attempt: `logs/wave-20261116-150953.json`.
