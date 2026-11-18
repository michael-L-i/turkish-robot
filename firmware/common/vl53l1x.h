/* Minimal VL53L1X driver: short-distance mode with a movable zone. */
#ifndef VL53L1X_H
#define VL53L1X_H

#include <stdbool.h>
#include <stdint.h>

/* Boot the sensor and start continuous ranging. False if it does not answer. */
bool tof_init(uint16_t budget_ms, uint16_t period_ms, uint8_t zone_size_spads);
bool tof_set_zone_center(uint8_t spad);        /* takes effect on the next measurement */
bool tof_data_ready(void);
/* Read the finished measurement and release the sensor for the next one.
 * `valid` is false when the sensor flags the reading as unreliable. */
bool tof_read(uint16_t *mm, bool *valid);

#endif
