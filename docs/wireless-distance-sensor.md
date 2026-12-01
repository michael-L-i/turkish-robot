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
- Data timeout: if the Nucleo receives no distance reading for about 100-200 ms,
  it treats this as a fault and stops or holds the arm.
- Both sides use 3.3V logic, so the UART connects directly with no level
  shifter.

## Wiring

Receiver is an ESP32-WROOM-32E dev board. Nucleo pin positions are proposals;
confirm them against UM2435 before powering up. Pins avoided because the firmware
uses them (`firmware/common/board.c`): USART3 PD8/PD9 (servos, D1/D0), LPUART1
PG7/PG8 (ST-LINK console), I2C1 PB8/PB9, PC13 (button, EXTI13), PB7/PB14/PC7
(LEDs).

### Hand (battery powered)

| # | From | To |
| --- | --- | --- |
| 1 | VL53L1X STEMMA QT port | QT Py S3 STEMMA QT port, 200mm cable (red 3V3, black GND, blue SDA, yellow SCL) |
| 2 | LiPo JST-PH | Charger BFF battery connector (check polarity) |
| 3 | Charger BFF pads | Soldered to the back of the QT Py |

The BFF switch turns the hand unit on and off. Charge over the QT Py USB-C.
VL53L1X I2C address is 0x29. The STEMMA QT port is the QT Py's second bus
(`Wire1`).

### Base receiver to Nucleo

| # | From | To |
| --- | --- | --- |
| 4 | ESP32 GPIO17 (TX2) | Nucleo PC11 (UART4 RX, AF8) |
| 5 | ESP32 GND | Nucleo GND |
| 6 | ESP32 USB-C | Mac or 5V charger (powers the ESP32 only) |

UART4 at 115200 8N1. Leave ESP32 GPIO16 and Nucleo PC10 unconnected. If the
module has PSRAM (the "R2" variants), GPIO16/17 are taken: remap a UART to a
free pin such as GPIO25 and wire that to PC11 instead.

### Kill switch

| # | From | To |
| --- | --- | --- |
| 7 | Normally-closed switch, contact A | Nucleo PF12 (D8), EXTI12, internal pull-up |
| 8 | Switch, contact B | Nucleo GND |

Trigger on the rising edge: pressing the switch or cutting a wire lets the pin
float high and stops the arm. PF12 is EXTI12, so it does not share an interrupt
line with the user button on PC13.

### Servo driver

| # | From | To |
| --- | --- | --- |
| 9 | Nucleo D1 (PD8), D0 (PD9) | Seeed driver board TX/RX pads, either way round |
| 10 | Nucleo GND | Seeed driver board GND pad |
| 11 | Seeed board | Arm power supply and servo cable |

The jumper cap on the Seeed board's 2-pin header must be off. Never connect the
Seeed board's 5V, 3V3 or DC pads to the Nucleo.

### Power and USB

| # | From | To |
| --- | --- | --- |
| 12 | Nucleo ST-LINK USB | Mac (flashing and console) |
| 13 | Arm supply | Seeed board only |

## Bring-up status

- Hand (QT Py S3) reads the VL53L1X and sends over ESP-NOW to the base ESP32,
  which forwards `D:<mm>` lines to the Nucleo on UART4. Verified end to end at
  about 10 Hz (`experiments/espnow_hand`, `experiments/espnow_receiver`,
  `firmware/uart_test`).
- Both ESP32s use Wi-Fi channel 11. Channel 1 was too crowded here and every send
  failed. Keep the `CHANNEL` constants in the two sketches equal.
- `experiments/esp32_uart_test` sends fake readings with no radio, to test the
  UART wire alone. `experiments/wifi_scan` checks that a board's radio works.
- Kill switch on PF12 reads low when closed to GND. A normally-open button reads
  high at rest, which the firmware treats as a stop; the real switch must be
  normally closed. Not yet tested with a normally-closed switch.
- Not yet done: battery and charger BFF test, arm control using the readings.
