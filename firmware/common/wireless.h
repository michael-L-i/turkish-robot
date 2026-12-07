/* Wireless distance link and kill switch.
 *
 *   ESP32 GPIO17 (TX) -> A0 (PA3, USART2 receive), 115200 8N1, lines like "D:1234\n"
 *   Kill switch       -> PF12 (D8) and GND, normally closed, internal pull-up
 *
 * Build with -DKILL_BENCH_NO=1 (make KILL=bench) to test with a normally-open
 * push button instead: holding it counts as a stop. That is NOT fail-safe, since
 * a broken wire then looks like a released button. Bench testing only.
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

#ifndef KILL_BENCH_NO
#define KILL_BENCH_NO 0
#endif

/* Normally closed: the switch opening (or its wire breaking) makes PF12 float high.
 * The edge raises an interrupt, which latches the stop if the pin then stays
 * high for about 40 us. Anything shorter is noise picked up by the wire, and is
 * counted instead. */
bool kill_active(void);               /* the pin is high right now, and staying high */
bool kill_latched(void);              /* it went high at any time since kill_clear() */
void kill_clear(void);
uint32_t kill_spikes(void);           /* edges too short to be the switch, since power-up */
/* Make the pin fall as a pressed button does, to test the stop with nobody at
 * the button. Only possible with the bench button (KILL=bench): false otherwise. */
bool kill_test(void);

/* Parse "D:<digits>"; the line has no newline. Exposed so it can be tested on a computer. */
bool wireless_parse_line(const char *line, uint16_t *mm);

#endif
