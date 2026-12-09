/* Sweep the time-of-flight sensor over a set of zones, one measurement each. */
#ifndef SCAN_H
#define SCAN_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint16_t mm;
    bool valid;
} reading_t;

/* `centers` are SPAD numbers, one per zone (at most 16); each zone is `size_spads` square. */
void scan_setup(const uint8_t *centers, int count, uint8_t size_spads, uint16_t budget_ms,
                uint16_t period_ms);
bool scan_ok(void);      /* the sensor is answering */
void scan_restart(void); /* begin again from zone 0 */
/* Call often. Returns the index of the zone just measured, with `reading`
 * filled in, or -1 if nothing new. Starting a silent sensor can block for a
 * moment, so it is only attempted when `may_start` is true. */
int scan_poll(reading_t *reading, bool may_start);

#endif
