#include "feetech.h"

#include <string.h>

enum
{
    PING = 0x01,
    READ = 0x02,
    SYNC_WRITE = 0x83,
    BROADCAST = 0xFE
};

// Packet: FF FF id length instruction params... checksum; length = params + 2.
static size_t finish(uint8_t *packet, uint8_t id, uint8_t instruction, uint8_t nparams)
{
    packet[0] = 0xFF;
    packet[1] = 0xFF;
    packet[2] = id;
    packet[3] = (uint8_t)(nparams + 2);
    packet[4] = instruction;
    uint8_t sum = 0;
    for (size_t i = 2; i < 5u + nparams; i++)
        sum += packet[i];
    packet[5 + nparams] = (uint8_t)~sum;
    return 6u + nparams;
}

size_t ft_ping(uint8_t *packet, uint8_t id)
{
    return finish(packet, id, PING, 0);
}

size_t ft_read(uint8_t *packet, uint8_t id, uint8_t address, uint8_t length)
{
    packet[5] = address;
    packet[6] = length;
    return finish(packet, id, READ, 2);
}

size_t ft_sync_write(uint8_t *packet, uint8_t address, uint8_t width, const uint8_t *ids,
                     const uint16_t *values, uint8_t count)
{
    uint8_t *p = packet + 5;
    *p++ = address;
    *p++ = width;
    for (uint8_t i = 0; i < count; i++)
    {
        *p++ = ids[i];
        *p++ = (uint8_t)values[i];  // STS servos are little-endian
        if (width == 2)
            *p++ = (uint8_t)(values[i] >> 8);
    }
    return finish(packet, BROADCAST, SYNC_WRITE, (uint8_t)(p - packet - 5));
}

int ft_parse(const uint8_t *received, size_t n, const uint8_t *sent, size_t n_sent, uint8_t id,
             uint8_t nparams, uint8_t *params, uint8_t *error)
{
    size_t start = (n >= n_sent && n_sent && memcmp(received, sent, n_sent) == 0) ? n_sent : 0;
    size_t total = 6u + nparams;  // FF FF id length error params checksum
    for (size_t i = start; i + total <= n; i++)
    {
        const uint8_t *p = received + i;
        if (p[0] != 0xFF || p[1] != 0xFF || p[2] != id || p[3] != nparams + 2)
            continue;
        uint8_t sum = 0;
        for (size_t k = 2; k < total - 1; k++)
            sum += p[k];
        if ((uint8_t)~sum != p[total - 1])
            continue;
        if (error)
            *error = p[4];
        if (nparams)
            memcpy(params, p + 5, nparams);
        return 0;
    }
    return -1;
}
