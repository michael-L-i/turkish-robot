/* Wireless distance link and kill switch.
 *
 *   ESP32 GPIO17 (TX) -> PC11 (UART4 receive), 115200 8N1, lines like "D:1234\n"
 *   Kill switch       -> PF12 (D8) and GND, normally closed, internal pull-up
 */
#ifndef WIRELESS_H
#define WIRELESS_H

#include <stdbool.h>
#include <stdint.h>

void wireless_init(void);   /* call after board_init() */

/* Newest reading in millimetres. False until the first line has arrived. */
bool wireless_distance(uint16_t *mm, uint32_t *age_ms);
uint32_t wireless_lines(void);        /* good lines received so far */
uint32_t wireless_bad_lines(void);    /* lines that did not parse, or framing errors */

/* True when the data is missing or older than timeout_ms. */
bool wireless_stale(uint32_t timeout_ms);

/* The switch opening (or its wire breaking) makes PF12 float high. */
bool kill_active(void);               /* the pin is high right now */
bool kill_latched(void);              /* it went high at any time since kill_clear() */
void kill_clear(void);

/* Parse "D:<digits>"; the line has no newline. Exposed so it can be tested on a computer. */
bool wireless_parse_line(const char *line, uint16_t *mm);

#endif
