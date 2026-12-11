#include "servo.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board.h"
#include "feetech.h"

enum
{
    REPLY_TIMEOUT_MS = 3,
    ATTEMPTS = 3
};
static const uint8_t IDS[ARM_JOINTS] = {1, 2, 3, 4};

// Send one request and wait for its reply.
static bool transact(const uint8_t *request, size_t n, uint8_t id, uint8_t nparams, uint8_t *params)
{
    uint8_t received[64];
    uint8_t error;
    for (int attempt = 0; attempt < ATTEMPTS; attempt++)
    {
        servo_uart_clear();
        servo_uart_send(request, n);
        for (uint32_t start = millis(); millis() - start <= REPLY_TIMEOUT_MS;)
        {
            size_t got = servo_uart_peek(received, sizeof received);
            if (ft_parse(received, got, request, n, id, nparams, params, &error) == 0)
                return true;
        }
    }
    return false;
}

bool servo_ping(int joint)
{
    uint8_t request[FT_MAX_PACKET];
    return transact(request, ft_ping(request, IDS[joint]), IDS[joint], 0, 0);
}

bool servo_read(int joint, uint8_t address, uint8_t width, uint16_t *value)
{
    uint8_t request[FT_MAX_PACKET];
    uint8_t params[2] = {0, 0};
    if (!transact(request, ft_read(request, IDS[joint], address, width), IDS[joint], width, params))
        return false;
    *value = (uint16_t)(params[0] | params[1] << 8);
    return true;
}

bool servo_read_arm(limits_t *limits, ticks_t *now, int *silent)
{
    for (int j = 0; j < ARM_JOINTS; j++)
    {
        uint16_t lo;
        uint16_t hi;
        uint16_t position;
        *silent = j;
        if (!servo_read(j, FT_MIN_ANGLE, 2, &lo) || !servo_read(j, FT_MAX_ANGLE, 2, &hi) ||
            !servo_read(j, FT_PRESENT_POSITION, 2, &position))
            return false;
        limits->min[j] = (int16_t)lo;
        limits->max[j] = (int16_t)hi;
        now->t[j] = (int16_t)position;
    }
    return true;
}

static int peak_lag;
static uint8_t temperature_c[ARM_JOINTS];
static uint16_t position[ARM_JOINTS];
static uint8_t moved[ARM_JOINTS];  // how far each joint travelled between its last two readings

int servo_motion(void)
{
    int most = 0;
    for (int j = 0; j < ARM_JOINTS; j++)
        if (moved[j] > most)
            most = moved[j];
    return most;
}

int servo_peak_lag(void)
{
    int peak = peak_lag;
    peak_lag = 0;
    return peak;
}

int servo_temperature(int joint)
{
    return temperature_c[joint];
}

const char *servo_health(const ticks_t *goal, int max_lag_ticks, int max_temperature_c, int *joint)
{
    static uint32_t count;
    static int silent;
    uint16_t value;
    // One joint's position per call, one temperature every fifth call.
    *joint = (int)(count % ARM_JOINTS);
    if (servo_read(*joint, FT_PRESENT_POSITION, 2, &value))
    {
        silent = 0;
        int travel = abs((int)value - (int)position[*joint]);
        moved[*joint] = (uint8_t)(travel > 255 ? 255 : travel);
        position[*joint] = value;
        int lag = abs((int)value - goal->t[*joint]);
        if (lag > peak_lag)
            peak_lag = lag;
        if (lag > max_lag_ticks)
            return "joint fell behind its target";
    }
    else if (++silent >= 5)
    {
        silent = 0;
        return "servos stopped answering";
    }
    if (count % 5 == 0)
    {
        *joint = (int)(count / 5 % ARM_JOINTS);
        if (servo_read(*joint, FT_PRESENT_TEMPERATURE, 1, &value))
        {
            // The reading can jump several degrees for one sample while the motor
            // works hard and then fall straight back, which a servo cannot really
            // do. A joint is too hot when two readings in a row (0.4 s apart) say so.
            static uint8_t hot_readings[ARM_JOINTS];
            temperature_c[*joint] = (uint8_t)value;
            hot_readings[*joint] = value >= max_temperature_c ? hot_readings[*joint] + 1 : 0;
            if (hot_readings[*joint] >= 2)
            {
                hot_readings[*joint] = 0;
                return "servo too hot";
            }
        }
    }
    count++;
    return NULL;
}

// Ping servo 1 and report what comes back: 2 = a reply, 1 = only our own
// bytes echoed, 0 = silence, -1 = unrecognised bytes.
static int probe(void)
{
    uint8_t request[FT_MAX_PACKET];
    uint8_t received[64];
    size_t n = ft_ping(request, IDS[0]);
    servo_uart_clear();
    servo_uart_send(request, n);
    for (uint32_t start = millis(); millis() - start <= 5;)
    {
    }
    size_t got = servo_uart_peek(received, sizeof received);
    printf(" got %u byte(s):", (unsigned)got);
    for (size_t i = 0; i < got && i < 16; i++)
        printf(" %02X", received[i]);
    if (ft_parse(received, got, request, n, IDS[0], 0, 0, 0) == 0)
        return 2;
    if (got == 0)
        return 0;
    return got == n && memcmp(received, request, n) == 0 ? 1 : -1;
}

bool servo_diagnose(void)
{
    static const char *const lines[] = {"held low", "driven high (something is connected)",
                                        "floating (nothing connected)"};
    static bool swapped;
    int line = servo_line(0);
    printf("link: D0 wire is %s; D1 wire is %s\n", lines[line], lines[servo_line(1)]);
    int result[2];
    for (int attempt = 0; attempt < 2; attempt++)
    {
        printf("link: %s D1/D0:", swapped ? "reversed" : "normal");
        result[attempt] = probe();
        printf("\n");
        if (result[attempt] == 2)
        {
            printf(swapped ? "link: servo 1 answers with D1/D0 reversed; compensating in software\n"
                           : "link: servo 1 answers\n");
            return true;
        }
        swapped = !swapped;
        servo_uart_swap(swapped);
    }
    if (result[0] == 1 || result[1] == 1)
        printf(
            "link: the driver board hears the Nucleo but no servo answers: check the arm's power "
            "supply and the servo cable\n");
    else if (line == LINE_FLOATING)
        printf("link: nothing is wired to D0, or the driver board is unpowered\n");
    else
        printf("link: wires present but nothing comes back: check D1, the jumper cap (must be off) "
               "and the arm's power supply\n");
    return false;
}

static void broadcast(uint8_t address, uint8_t width, const uint16_t *values)
{
    uint8_t packet[FT_MAX_PACKET];
    servo_uart_send(packet, ft_sync_write(packet, address, width, IDS, values, ARM_JOINTS));
}

void servo_torque(bool on)
{
    uint16_t values[ARM_JOINTS] = {on, on, on, on};
    broadcast(FT_TORQUE_ENABLE, 1, values);
}

void servo_goal(const ticks_t *goal)
{
    uint16_t values[ARM_JOINTS];
    for (int i = 0; i < ARM_JOINTS; i++)
        values[i] = (uint16_t)goal->t[i];
    broadcast(FT_GOAL_POSITION, 2, values);
}
