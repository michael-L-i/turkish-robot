#include "wireless.h"

#include "board.h"
#include "stm32l4xx_hal.h"

#define LINE_MAX   16
// The motors put spikes on the switch wire, each over in a microsecond or so. A
// switch, even one that bounces, ends up held for milliseconds. So the pin has
// to read active this many times in a row, about 40 us, to count.
#define KILL_LOOKS 400

static UART_HandleTypeDef link;
static char line[LINE_MAX];
static uint8_t line_length;
static bool overlong;

static volatile uint16_t last_mm;
static volatile uint32_t last_ms;
static volatile uint32_t good_lines;
static volatile uint32_t bad_lines;
static volatile uint32_t spikes;
static volatile bool have_reading;
static volatile bool kill_seen;

bool wireless_parse_line(const char *text, uint16_t *mm)
{
    if (text[0] != 'D' || text[1] != ':' || text[2] == '\0')
        return false;
    uint32_t value = 0;
    for (const char *p = text + 2; *p; p++)
    {
        if (*p < '0' || *p > '9')
            return false;
        value = value * 10 + (uint32_t)(*p - '0');
        if (value > 0xFFFE)
            return false;
    }
    *mm = (uint16_t)value;
    return true;
}

void USART2_IRQHandler(void)
{
    uint32_t status = USART2->ISR;
    if (status & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE))
    {
        USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        bad_lines++;
        line_length = 0;
        overlong = false;
    }
    if (status & USART_ISR_RXNE_RXFNE)
    {
        char c = (char)USART2->RDR;
        if (c == '\n')
        {
            uint16_t mm;
            line[line_length] = '\0';
            if (!overlong && wireless_parse_line(line, &mm))
            {
                last_mm = mm;
                last_ms = millis();
                have_reading = true;
                good_lines++;
            }
            else if (line_length > 0 || overlong)
            {
                bad_lines++;
            }
            line_length = 0;
            overlong = false;
        }
        else if (c != '\r')
        {
            if (line_length < LINE_MAX - 1)
                line[line_length++] = c;
            else
                overlong = true;
        }
    }
}

// The switch reads active, and goes on doing so.
static bool held(void)
{
    for (int look = 0; look < KILL_LOOKS; look++)
    {
        bool high = (GPIOF->IDR & GPIO_PIN_12) != 0;
        if (KILL_BENCH_NO ? high : !high)
            return false;
    }
    return true;
}

// An edge that comes while this is looking sets the interrupt off again, so the
// edge that begins a real press is always followed by a full look.
void EXTI15_10_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_12))
    {
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_12);
        if (held())
            kill_seen = true;
        else
            spikes++;
    }
}

void wireless_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    // USART2 receive on PA3 (Arduino header A0).
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);
    link.Instance = USART2;
    link.Init.BaudRate = 115200;
    link.Init.WordLength = UART_WORDLENGTH_8B;
    link.Init.StopBits = UART_STOPBITS_1;
    link.Init.Parity = UART_PARITY_NONE;
    link.Init.Mode = UART_MODE_RX;
    HAL_UART_Init(&link);
    HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    SET_BIT(USART2->CR1, USART_CR1_RXNEIE_RXFNEIE);

    // Kill switch on PF12: pulled up, interrupt on the edge that means stop. Highest priority.
    __HAL_RCC_GPIOF_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_12;
    gpio.Mode = KILL_BENCH_NO ? GPIO_MODE_IT_FALLING : GPIO_MODE_IT_RISING;
    gpio.Pull = GPIO_PULLUP;
    gpio.Alternate = 0;
    HAL_GPIO_Init(GPIOF, &gpio);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
    kill_seen = kill_active();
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

uint32_t wireless_lines(void)
{
    return good_lines;
}
uint32_t wireless_bad_lines(void)
{
    return bad_lines;
}

bool wireless_stale(uint32_t timeout_ms)
{
    uint16_t mm;
    uint32_t age;
    return !wireless_distance(&mm, &age) || age > timeout_ms;
}

bool kill_active(void)
{
    return held();
}
bool kill_latched(void)
{
    return kill_seen;
}
void kill_clear(void)
{
    kill_seen = kill_active();
}
uint32_t kill_spikes(void)
{
    return spikes;
}

bool kill_test(void)
{
    if (!KILL_BENCH_NO)
        return false;
    // Swap the pull-up for a pull-down for a moment. With the button open the
    // pin falls, as it does when the button is pressed.
    MODIFY_REG(GPIOF->PUPDR, GPIO_PUPDR_PUPD12, GPIO_PUPDR_PUPD12_1);
    HAL_Delay(2);
    MODIFY_REG(GPIOF->PUPDR, GPIO_PUPDR_PUPD12, GPIO_PUPDR_PUPD12_0);
    return true;
}
