# Robot Turkish Ice Cream

EE 186 final project, Fall 2026: Alperen Konukbay, Elizabeth Garcia and Michael Li.

The [poster](docs/poster.pdf) from the December 11 poster session and demo
summarises the design and results.

Turkish ice cream vendors turn a handoff into a game: they offer the cone, then
pull it away just as the customer reaches for it. This robot plays that game. An
SO-101 arm holds a cone out, a distance sensor on its hand watches for a
reaching hand, and an STM32 Nucleo whips the cone out of reach.

## How it works

```mermaid
flowchart LR
    S[VL53L1X distance sensor] -- I2C --> Q[QT Py ESP32-S3<br/>battery hand unit]
    Q -. ESP-NOW radio .-> R[ESP32 receiver]
    R -- UART 115200 --> N[STM32 Nucleo-L4R5ZI-P]
    K[Kill switch] -- pin interrupt --> N
    N -- UART 1 Mbit/s --> D[Seeed servo driver]
    D --> A[SO-101 arm servos]
    N -- USB serial --> C[Console]
```

1. **Sense.** The hand unit rides on the arm's hand. A QT Py ESP32-S3 reads the
   distance in front of the cone from a VL53L1X time-of-flight sensor over I2C.
2. **Transmit.** It sends each reading by ESP-NOW to an ESP32 at the base, which
   forwards it to the Nucleo over UART as a text line such as `D:412`.
3. **Decide.** A timer interrupt on the Nucleo steps the game every 20 ms. A
   reading that comes nearer than the view the arm last settled on is a hand.
4. **Move.** The Nucleo commands four of the arm's servos over a 1 Mbit/s serial
   bus, smoothing every move and checking that each joint follows.

The Nucleo runs the arm by itself. A computer is needed only to flash it and,
optionally, to watch the console.

## How it meets the project requirements

The [final project guidelines](https://ee186.github.io/EE186/assets/labs/EE186_FinalProject_Guidelines.pdf)
ask for at least three of five lab topics, applied to something different from
the labs. The project uses four. It does not use the ADC or DAC.

| Topic | Where it is used | Code |
|---|---|---|
| Bus interfacing | I2C to the VL53L1X distance sensor. The hand unit reads it in the final system. The Nucleo has its own VL53L1X driver, used by the wired version of the game and by the stand-alone sensor check, which drives the I2C registers directly without the HAL. | `esp32/espnow_hand/espnow_hand.ino`, `firmware/common/vl53l1x.c`, `i2c_read()` and `i2c_write()` in `firmware/common/board.c`, `experiments/tof_check/firmware/main.c` |
| Serial communication | Three UARTs on the Nucleo: the servo bus at 1 Mbit/s, speaking the Feetech packet protocol with checksums and retries; the receiver link at 115200 baud, parsed a line at a time; and the console. | `firmware/common/feetech.c`, `firmware/common/servo.c`, `firmware/common/wireless.c`, `firmware/common/board.c` |
| Interrupts | A timer interrupt clocks the control loop. Both data UARTs receive by interrupt. The kill switch is a pin interrupt at the highest priority, with a 40 microsecond test that rejects motor noise. | `TIM7_IRQHandler()` and `USART3_IRQHandler()` in `firmware/common/board.c`; `USART2_IRQHandler()` and `EXTI15_10_IRQHandler()` in `firmware/common/wireless.c` |
| Interfacing with peripherals | Four smart servos, commanded and read back for position, temperature and supply voltage; the distance sensor; two ESP32 radios; the kill switch; the debounced user button and three status LEDs. | `firmware/common/servo.c`, `firmware/common/board.c`, `esp32/` |

Beyond the lab topics:

- **Wireless.** The sensor reaches the controller by ESP-NOW, so no cable runs
  up the moving arm, and the hand unit runs from a battery.
- **Timers.** TIM7 is set up at register level to interrupt every 20 ms, and
  checked against the millisecond clock at start-up before the arm may move.
- **Fail-safe behaviour.** A kill switch, a quiet radio, a hot motor, a sagging
  supply or a joint that cannot follow each have a defined response. The arm
  always folds to its rest pose before its motors are released. See
  [Safety](#safety).
- **Testable logic.** The game, the motion smoothing and the servo packet code
  touch no hardware, so the same C files are compiled and checked on a laptop.

## Hardware

| Part | Role |
|---|---|
| STM32 NUCLEO-L4R5ZI-P | Main controller |
| SO-101 arm, six Feetech STS3215 servos | The arm; four joints are driven |
| Seeed Servo Driver Board for XIAO | Servo power and the serial bus |
| Adafruit VL53L1X time-of-flight sensor | Distance to the reaching hand |
| Adafruit QT Py ESP32-S3, charger board and LiPo cell | Battery-powered hand unit |
| ESP32-WROOM dev board | Radio receiver at the base |
| Push button | Kill switch |

Wiring tables for every connection are in
[docs/wireless-distance-sensor.md](docs/wireless-distance-sensor.md).

## Build and run

The firmware builds from the command line with the compiler and programmer that
ship with STM32CubeIDE. The two ESP32 sketches build in the Arduino IDE.

```sh
make -C firmware test                                      # logic checks, on the computer
make -C firmware APP=ice_cream_wireless KILL=bench flash   # build and program the Nucleo
screen /dev/cu.usbmodem* 115200                            # console (Ctrl-A then K to quit)
```

1. Flash `esp32/espnow_hand` to the QT Py and `esp32/espnow_receiver` to the
   base ESP32.
2. Fold the arm into its rest pose and switch the hand unit on.
3. Flash the Nucleo and open the console. It checks its timer and prints the
   distance, kill switch, arm link, supply voltage and servo temperatures.
4. Press the blue button to start. The arm unfolds and prints
   `open for business`.
5. Reach for the cone. Press the blue button again to fold and release.

`KILL=bench` builds for the normally-open push button used on the bench.
Without it the firmware expects a normally-closed switch, which also stops the
arm if its wire breaks.

The [firmware README](firmware/README.md) explains how the game plays, every
tunable, the console keys and what was measured on the arm.

## Repository layout

| Path | Contents |
|---|---|
| `firmware/ice_cream_wireless/` | **The final program**: state machine (`main.c`), the game (`tease.c`) and every tunable (`config.h`) |
| `firmware/common/` | Drivers shared by all Nucleo programs: board set-up, servo bus, radio link and kill switch, sensor, motion smoothing |
| `firmware/tests/` | Checks of the hardware-independent code, run on a computer |
| `firmware/vendor/` | ST's start-up code, CMSIS headers and HAL, unmodified |
| `esp32/` | Arduino sketches for the hand unit and the base receiver |
| `docs/` | Wiring, hardware notes and the bring-up record |
| `cad/` | Generator for the 3D-printable cone that fits the SO-101 gripper |
| `experiments/` | Small stand-alone checks used during bring-up |
| `src/`, `tests/`, `config/` | Python tools that drove the arm from a Mac during early bring-up |

Earlier stages, kept because the final program grew out of them:

| Program | What it was |
|---|---|
| `firmware/proximity_retract/` | First use of the wireless sensor: the arm pulls back as something comes close |
| `firmware/wave/` | Unfolds, waves and folds, with no sensor |
| `firmware/ice_cream/` | The game for a wired sensor lying on the table; built and tested, never run on the arm |
| `firmware/tap_test/` | Touches a hand held over a table-mounted sensor; its arm model is still used to check the final game's poses |
| `firmware/uart_test/`, `firmware/pin_probe/` | Link and wiring checks |
| `experiments/tof_check/` | Sensor-only check with wiring diagnosis |

## Code style

The firmware follows the lab code: C with the STM32 HAL, four-space indents,
function braces on their own line, `//` comments and lines up to 100 columns.
`.clang-format` holds the rules:

```sh
uvx clang-format -i firmware/common/*.c firmware/common/*.h
```

Each program keeps its tunable numbers in its own `config.h`, and each module's
header opens with a comment saying what the module is for.

## Safety

- The kill switch is wired straight to a Nucleo interrupt pin, not sent over
  the radio, so it works if the radio or the hand battery fails.
- If readings stop for 300 ms the arm holds the cone out of reach. After 3 s it
  folds and releases.
- A joint that falls behind its target means a hand has caught the cone. The
  arm stops pulling.
- Motors that run warm, or a supply voltage that sags, slow the arm down. A
  joint at 65 °C stops the game.
- Commands are clamped inside the limits read from the servos, and nothing is
  ever written to servo EEPROM.
- If the servos lose power the arm drops where it is. Nothing in the firmware
  can prevent that, so keep clear of it while it is unfolded.

## Tests

```sh
make -C firmware test                            # game logic, motion smoothing, servo packets, arm model
uv run python -m unittest discover -s tests -v   # Mac-side servo tools
```

## More documentation

- [Poster](docs/poster.pdf): the one-page summary shown at the demo
- [Firmware README](firmware/README.md): the game in detail, tuning and measurements
- [Wireless distance sensing](docs/wireless-distance-sensor.md): materials, wiring, battery and status
- [Hardware notes](docs/hardware.md): bring-up observations on the arm
- [Mac-side bring-up](docs/mac-bringup.md): the Python tools that first moved the arm
- [Sensor check](experiments/tof_check/README.md): testing the VL53L1X by itself
