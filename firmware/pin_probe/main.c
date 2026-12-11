// Pin probe: lists Nucleo pins that something outside is driving, so a wire's
// real MCU pin can be found. Each pin is read with its pull-up and with its
// pull-down: reads high either way = driven high, low either way = driven low.
// Skips the debug and console pins. Moves nothing. Console is the ST-Link COM port.
#include <stdio.h>

#include "board.h"
#include "stm32l4xx_hal.h"

static const struct
{
    GPIO_TypeDef *port;
    char name;
} ports[] = {
    {GPIOA, 'A'}, {GPIOB, 'B'}, {GPIOC, 'C'}, {GPIOD, 'D'},
    {GPIOE, 'E'}, {GPIOF, 'F'}, {GPIOG, 'G'},
};

static bool skipped(char port, int pin)
{
    return (port == 'A' && (pin == 13 || pin == 14)) ||  // debug (SWD)
           (port == 'G' && (pin == 7 || pin == 8)) ||    // console
           (port == 'C' && (pin == 14 || pin == 15));
}

static int level(GPIO_TypeDef *port, int pin, uint32_t pull)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = 1u << pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = pull;
    HAL_GPIO_Init(port, &gpio);
    HAL_Delay(1);
    return HAL_GPIO_ReadPin(port, 1u << pin) == GPIO_PIN_SET;
}

// Drive one pin low for a few milliseconds and see whether the other follows.
// A servo adapter that echoes what it sends makes the other pin follow when the
// driving pin's wire really reaches the adapter's receive pad.
static void echo_test(void)
{
    static const struct
    {
        int out;
        int in;
        const char *name;
    } pairs[] = {
        {8, 9, "PD8 -> PD9"},
        {9, 8, "PD9 -> PD8"},
    };
    for (unsigned i = 0; i < 2; i++)
    {
        GPIO_InitTypeDef gpio = {0};
        gpio.Pin = 1u << pairs[i].in;
        gpio.Mode = GPIO_MODE_INPUT;
        gpio.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIOD, &gpio);
        gpio.Pin = 1u << pairs[i].out;
        gpio.Mode = GPIO_MODE_OUTPUT_PP;
        gpio.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOD, &gpio);
        HAL_GPIO_WritePin(GPIOD, 1u << pairs[i].out, GPIO_PIN_SET);
        HAL_Delay(5);
        int high_before = HAL_GPIO_ReadPin(GPIOD, 1u << pairs[i].in) == GPIO_PIN_SET;
        HAL_GPIO_WritePin(GPIOD, 1u << pairs[i].out, GPIO_PIN_RESET);
        HAL_Delay(5);
        int when_low = HAL_GPIO_ReadPin(GPIOD, 1u << pairs[i].in) == GPIO_PIN_SET;
        HAL_GPIO_WritePin(GPIOD, 1u << pairs[i].out, GPIO_PIN_SET);
        HAL_Delay(5);
        int after = HAL_GPIO_ReadPin(GPIOD, 1u << pairs[i].in) == GPIO_PIN_SET;
        printf("echo %s: other pin %s -> %s -> %s   %s\r\n", pairs[i].name,
               high_before ? "high" : "low", when_low ? "high" : "low", after ? "high" : "low",
               (high_before && !when_low && after) ? "FOLLOWS (wire reaches the adapter)"
                                                   : "no echo");
    }
}

int main(void)
{
    board_init();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    printf("\r\npin_probe: pins driven from outside\r\n");

    for (;;)
    {
        printf("---\r\n");
        echo_test();
        for (unsigned p = 0; p < sizeof ports / sizeof ports[0]; p++)
            for (int pin = 0; pin < 16; pin++)
            {
                if (skipped(ports[p].name, pin))
                    continue;
                int with_up = level(ports[p].port, pin, GPIO_PULLUP);
                int with_down = level(ports[p].port, pin, GPIO_PULLDOWN);
                if (with_up && with_down)
                    printf("P%c%d driven HIGH\r\n", ports[p].name, pin);
                else if (!with_up && !with_down)
                    printf("P%c%d driven LOW\r\n", ports[p].name, pin);
            }
        HAL_Delay(1000);
    }
}
