#include "scan.h"

#include <stdio.h>

#include "board.h"
#include "vl53l1x.h"

static uint8_t centers[16];
static uint8_t size;
static uint16_t budget;
static uint16_t period;
static int count;
static int zone;
static bool ok;
static bool skip_one;
static uint32_t seen;

void scan_setup(const uint8_t *zone_centers, int zone_count, uint8_t size_spads, uint16_t budget_ms,
                uint16_t period_ms)
{
    count = zone_count;
    for (int k = 0; k < count; k++)
        centers[k] = zone_centers[k];
    size = size_spads;
    budget = budget_ms;
    period = period_ms;
}

bool scan_ok(void)
{
    return ok;
}

void scan_restart(void)
{
    zone = 0;
    skip_one = true;  // the measurement in progress used the old zone
    if (ok)
        tof_set_zone_center(centers[0]);
}

int scan_poll(reading_t *reading, bool may_start)
{
    if (!ok)
    {
        if (!may_start || millis() - seen < 1000)
            return -1;
        seen = millis();
        ok = tof_init(budget, period, size);
        printf(ok ? "sensor: ready\n" : "sensor: no reply (check VIN, GND, SDA->D14, SCL->D15)\n");
        scan_restart();
        return -1;
    }
    if (!tof_data_ready())
    {
        if (millis() - seen > 500)
        {
            ok = false;
            printf("sensor: stopped answering\n");
        }
        return -1;
    }
    seen = millis();
    // Aim the next measurement before releasing the sensor to start it.
    int measured = zone;
    int next = skip_one ? zone : (zone + 1) % count;
    tof_set_zone_center(centers[next]);
    if (!tof_read(&reading->mm, &reading->valid))
        return -1;
    zone = next;
    if (skip_one)
    {
        skip_one = false;
        return -1;
    }
    return measured;
}
