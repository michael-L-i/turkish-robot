# Wireless distance sensing for the arm hand

Mount a VL53L1X time-of-flight distance sensor on the hand of the arm and send
its readings wirelessly to the Nucleo at the base. Going wireless removes the
sensor cable running up the arm. The kill switch stays hard-wired to the Nucleo
for safety.

## Materials

Hand (wireless, battery-powered):

- Adafruit VL53L1X time-of-flight distance sensor (STEMMA QT)
- Adafruit QT Py S3 with 2MB PSRAM (ESP32-S3, STEMMA QT port)
- Adafruit LiIon/LiPoly Charger BFF (soldered to the back of the QT Py; charges
  the battery over the QT Py's USB-C; has an on/off switch)
- 3.7V single-cell LiPo, about 400mAh, JST-PH connector
- STEMMA QT / Qwiic JST-SH cable, 200mm (sensor to QT Py)

Base (wired to the arm controller):

- STM32 Nucleo-L4R5ZI-P (main controller for the arm)
- Inland ESP32-WROOM Core Board, USB-C (wireless receiver)
- Female-female jumper wires (ESP32 to Nucleo UART)
- Push buttons, including a hard-wired kill switch

## How it works

1. The QT Py at the hand reads distance from the VL53L1X over I2C through the
   STEMMA QT port.
2. The QT Py sends each reading over ESP-NOW (Espressif's peer-to-peer
   protocol; no Wi-Fi router or pairing needed, delay of a few ms).
3. The base ESP32 receives the packets and passes them to the Nucleo over UART
   (ESP32 TX -> Nucleo RX, shared GND), as lines like `D:1234\n`.
4. The Nucleo parses the readings, using UART interrupt or DMA, and uses them
   in arm control.

## Safety

- The kill switch is wired directly to a Nucleo EXTI interrupt pin, not sent
  over wireless, so it works even if the radio link or the hand battery fails.
  Wired normally-closed where possible, so a broken wire also triggers a stop.
- Data timeout: in the ice-cream game, 300 ms without a distance reading makes
  the arm hold the cone out of reach, and 3 s without one makes it fold and
  release (`DATA_TIMEOUT_MS`, `LINK_LOST_MS`). The retract test folds after
  250 ms.
- Both sides use 3.3V logic, so the UART connects directly with no level
  shifter.

## Wiring

Receiver is an ESP32-WROOM-32E dev board on a breadboard. Pins the firmware
already uses (`firmware/common/board.c`): USART3 PD8/PD9 (servos, the board's
`TX`/`RX` = Arduino D1/D0), LPUART1 PG7/PG8 (ST-Link console), PC13 (button),
PB7/PB14/PC7 (LEDs).

### Hand unit

| From | To |
| --- | --- |
| VL53L1X STEMMA QT port | QT Py S3 STEMMA QT port (`Wire1`, GPIO41 SDA / GPIO40 SCL) |
| Power | USB-C, or the battery (see below) |

### Base receiver to Nucleo (male-to-male jumpers)

| ESP32 pin | Nucleo |
| --- | --- |
| `TXD0` (GPIO1) | `A0` (PA3, USART2 receive, 115200 8N1) |
| `GND` | any `GND` |
| USB-C | Mac or a USB charger (powers the ESP32 only) |

The receiver sends `D:<mm>` lines on UART0, which is also its USB serial, so the
distance data also shows on its USB console. Leave `RXD0` unconnected.

### Kill switch

| From | To |
| --- | --- |
| Switch contact A | Nucleo `D8` (PF12, EXTI12, internal pull-up) |
| Switch contact B | Nucleo `GND` |

Intended: a normally-closed switch, so opening it or breaking a wire stops the
arm. Currently a normally-open push button is used with `make KILL=bench`, where
holding it stops the arm. That mode is NOT fail-safe. Use a normally-closed
switch before the arm runs unattended.

The pin raises an interrupt, and the stop counts once the pin has stayed at its
stop level for about 40 microseconds. Shorter edges are counted as noise; the
ice-cream game shows the count. The wire is held up only by the pin's weak
pull-up, so keep it short and away from the servo cable. Pressing the bench
button in the middle of the ice-cream game stops it: the arm folds and is
released about two seconds later. The switch also tripped once with nobody
touching it (see the firmware README); that has not happened again and was not
explained.

### Servo driver (Seeed Servo Driver Board for XIAO)

| Nucleo | Seeed pad |
| --- | --- |
| `TX` (D1, PD8) | `TX` |
| `RX` (D0, PD9) | `RX` |
| `GND` | `GND` |

Servo cable to the first servo, arm supply (about 12 V) into the `DC: 5-12V`
terminal, jumper cap off (on = the Mac controls the arm over USB). Never connect
the Seeed board's 5V, 3V3 or `D0`..`D10` pads to the Nucleo. The pads are plain
holes, so make sure each jumper really touches its pad.

## Running on the battery

The Charger BFF only works once joined to the QT Py and given a battery with a
JST-PH plug. The BFF was wired beside the QT Py on the breadboard, BFF `5V` to
QT Py `5V` and BFF `Gnd` to QT Py `GND`. A LiPo with bare jumper ends cannot go
in the BFF's socket: use a JST-PH adapter, and check polarity with a multimeter
first, because spliced wires may not follow red = positive. Never put USB and a
battery on the QT Py's 5V pin at the same time.

## Programs

- `esp32/espnow_hand`, `esp32/espnow_receiver`: the ESP-NOW sketches.
  Both use Wi-Fi channel 11 (channel 1 was too crowded here and every send
  failed). Keep their `CHANNEL` constants equal.
- `firmware/proximity_retract` (`make APP=proximity_retract KILL=bench flash`):
  unfolds the arm, pulls it back as the reading drops from 600 mm to 200 mm.
  Folds and releases on the kill button, lost radio data (250 ms) or a servo fault.
- `firmware/ice_cream_wireless` (`make APP=ice_cream_wireless KILL=bench flash`):
  the ice-cream game. Holds the cone out low, moves it about by itself, and
  whips it far away when the sensor sees a hand. See
  [the firmware README](../firmware/README.md).
- `firmware/wave`: unfolds, waves, folds and releases. No radio needed.
- `firmware/uart_test`: prints what arrives from the ESP32; `firmware/pin_probe`:
  lists Nucleo pins that something outside is driving.
- `experiments/esp32_uart_test`, `experiments/wifi_scan`: radio-free UART test and
  a Wi-Fi radio check.

## Status

- Hand unit to Nucleo works end to end at about 10 Hz, including with the hand
  unit on the battery.
- Nucleo to arm works (`arm answering`) when the Seeed pads are in firm contact.
- The retract test succeeded on the arm: with the hand unit on the battery, the
  arm pulls back as something comes close to the sensor. The wave program and a
  normally-closed kill switch are not yet tested.
- The ice-cream game ran on the arm, its dodging tested with faked reaches from
  the console. A person could easily beat its first version, so it was rebuilt:
  lower and less predictable. At a higher speed the servos lost power in the
  middle of a move, so it runs at the first version's speed. A person reaching
  for the cone in the new version has not been tried yet. Details in the
  firmware README.
