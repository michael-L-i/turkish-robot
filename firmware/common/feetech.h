/* Feetech STS serial-bus servo packets (same protocol the Mac SDK speaks).
 * Portable C, no hardware access; also compiled on the Mac for tests. */
#ifndef FEETECH_H
#define FEETECH_H

#include <stddef.h>
#include <stdint.h>

/* RAM registers used here. EEPROM is only ever read (angle limits). */
enum
{
    FT_MIN_ANGLE = 9,
    FT_MAX_ANGLE = 11,
    FT_TORQUE_ENABLE = 40,
    FT_GOAL_POSITION = 42,
    FT_PRESENT_POSITION = 56,
    FT_PRESENT_VOLTAGE = 62,
    FT_PRESENT_TEMPERATURE = 63,
};

enum
{
    FT_MAX_PACKET = 40
};

/* Each builder fills `packet` and returns its length. */
size_t ft_ping(uint8_t *packet, uint8_t id);
size_t ft_read(uint8_t *packet, uint8_t id, uint8_t address, uint8_t length);
/* One broadcast packet that writes `width` bytes (1 or 2) at `address` on every listed servo. */
size_t ft_sync_write(uint8_t *packet, uint8_t address, uint8_t width, const uint8_t *ids,
                     const uint16_t *values, uint8_t count);

/* Find the status reply from servo `id` carrying `nparams` data bytes in the
 * received bytes. The driver board may echo what we sent, so an exact copy of
 * `sent` at the start is skipped. Returns 0 and fills params/error on success,
 * -1 if no complete valid reply is there (yet). */
int ft_parse(const uint8_t *received, size_t n, const uint8_t *sent, size_t n_sent, uint8_t id,
             uint8_t nparams, uint8_t *params, uint8_t *error);

#endif
