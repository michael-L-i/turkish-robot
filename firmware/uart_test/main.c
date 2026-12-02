/* Link test: prints what the ESP32 receiver sends and the kill-switch state.
 * Moves nothing. Console is the ST-Link virtual COM port at 115200.
 */
#include <stdio.h>

#include "board.h"
#include "stm32l4xx_hal.h"
#include "wireless.h"

#define TIMEOUT_MS 200

int main(void)
{
    board_init();
    wireless_init();
    printf("\r\nuart_test: ESP32 -> A0 (PA3), kill switch on PF12\r\n");

    for (;;) {
        uint16_t mm = 0;
        uint32_t age = 0;
        bool have = wireless_distance(&mm, &age);
        bool stale = wireless_stale(TIMEOUT_MS);

        led(LED_GREEN, !stale);
        led(LED_RED, stale || kill_active());
        if (button_pressed())
            kill_clear();

        printf("dist %s%u mm  age %lu ms  good %lu  bad %lu  %s  kill pin %s latched %s\r\n",
               have ? "" : "-", have ? mm : 0, (unsigned long)age,
               (unsigned long)wireless_lines(), (unsigned long)wireless_bad_lines(),
               stale ? "FAULT(no data)" : "ok",
               kill_active() ? "HIGH" : "low", kill_latched() ? "YES" : "no");
        HAL_Delay(250);
    }
}
