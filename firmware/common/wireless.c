#include "wireless.h"

#include "board.h"
#include "stm32l4xx_hal.h"

#define LINE_MAX 16

static UART_HandleTypeDef link;
static char line[LINE_MAX];
static uint8_t line_length;
static bool overlong;

static volatile uint16_t last_mm;
static volatile uint32_t last_ms, good_lines, bad_lines;
static volatile bool have_reading, kill_seen;

bool wireless_parse_line(const char *text, uint16_t *mm)
{
    if (text[0] != 'D' || text[1] != ':' || text[2] == '\0')
        return false;
    uint32_t value = 0;
    for (const char *p = text + 2; *p; p++) {
        if (*p < '0' || *p > '9')
            return false;
        value = value * 10 + (uint32_t)(*p - '0');
        if (value > 0xFFFE)
            return false;
    }
    *mm = (uint16_t)value;
    return true;
}

void UART4_IRQHandler(void)
{
    uint32_t status = UART4->ISR;
    if (status & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        UART4->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        bad_lines++;
        line_length = 0;
        overlong = false;
    }
    if (status & USART_ISR_RXNE_RXFNE) {
        char c = (char)UART4->RDR;
        if (c == '\n') {
            uint16_t mm;
            line[line_length] = '\0';
            if (!overlong && wireless_parse_line(line, &mm)) {
                last_mm = mm;
                last_ms = millis();
                have_reading = true;
                good_lines++;
            } else if (line_length > 0 || overlong) {
                bad_lines++;
            }
            line_length = 0;
            overlong = false;
        } else if (c != '\r') {
            if (line_length < LINE_MAX - 1)
                line[line_length++] = c;
            else
                overlong = true;
        }
    }
}

void EXTI15_10_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_12)) {
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_12);
        kill_seen = true;
    }
}

void wireless_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    /* UART4 receive on PC11. PC10 (transmit) is left alone. */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_UART4_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_11;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(GPIOC, &gpio);
    link.Instance = UART4;
    link.Init.BaudRate = 115200;
    link.Init.WordLength = UART_WORDLENGTH_8B;
    link.Init.StopBits = UART_STOPBITS_1;
    link.Init.Parity = UART_PARITY_NONE;
    link.Init.Mode = UART_MODE_RX;
    HAL_UART_Init(&link);
    HAL_NVIC_SetPriority(UART4_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(UART4_IRQn);
    SET_BIT(UART4->CR1, USART_CR1_RXNEIE_RXFNEIE);

    /* Kill switch on PF12: pulled up, interrupt on the rising edge. Highest priority. */
    __HAL_RCC_GPIOF_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_12;
    gpio.Mode = GPIO_MODE_IT_RISING;
    gpio.Pull = GPIO_PULLUP;
    gpio.Alternate = 0;
    HAL_GPIO_Init(GPIOF, &gpio);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
    kill_seen = HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_12) == GPIO_PIN_SET;
}

bool wireless_distance(uint16_t *mm, uint32_t *age_ms)
{
    if (!have_reading)
        return false;
    __disable_irq();
    *mm = last_mm;
    *age_ms = millis() - last_ms;
    __enable_irq();
    return true;
}

uint32_t wireless_lines(void) { return good_lines; }
uint32_t wireless_bad_lines(void) { return bad_lines; }

bool wireless_stale(uint32_t timeout_ms)
{
    uint16_t mm;
    uint32_t age;
    return !wireless_distance(&mm, &age) || age > timeout_ms;
}

bool kill_active(void) { return HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_12) == GPIO_PIN_SET; }
bool kill_latched(void) { return kill_seen; }
void kill_clear(void) { kill_seen = kill_active(); }
