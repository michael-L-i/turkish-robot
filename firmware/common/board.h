/* NUCLEO-L4R5ZI-P pins and peripherals.
 *
 *   Sensor  SDA -> D14 (PB9)     SCL -> D15 (PB8)     VIN -> 3V3   GND -> GND
 *   Servos  D1 (PD8, transmit) and D0 (PD9, receive) -> Seeed driver board, plus GND
 *   Console ST-Link USB virtual COM port, 115200 baud (LPUART1 on PG7/PG8)
 *   Button  blue user button B1 (PC13)
 *   LEDs    green LD1 = hand seen, blue LD2 = arm powered, red LD3 = fault
 */
#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { LED_GREEN, LED_BLUE, LED_RED };

void board_init(void);                 /* 80 MHz clock, pins, console; printf works after this */
uint32_t millis(void);
void led(int which, bool on);
bool button_pressed(void);             /* true once per press, debounced */

/* Sensor bus: 16-bit register addresses on the VL53L1X at its default address. */
bool i2c_write(uint16_t reg, const uint8_t *data, uint16_t n);
bool i2c_read(uint16_t reg, uint8_t *data, uint16_t n);

/* Servo bus: 1 Mbit/s, 8N1. Received bytes collect in a buffer until cleared. */
void servo_uart_clear(void);
void servo_uart_send(const uint8_t *data, size_t n);
size_t servo_uart_peek(uint8_t *out, size_t max);
/* Exchange the roles of D1 and D0, for when the two wires are reversed. */
void servo_uart_swap(bool swapped);
/* What is on a servo wire (0 = D0, 1 = D1) when the Nucleo lets go of it. */
enum { LINE_HELD_LOW, LINE_DRIVEN_HIGH, LINE_FLOATING };
int servo_line(int wire);

#endif
