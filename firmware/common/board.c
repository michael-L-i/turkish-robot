#include "board.h"

#include "stm32l4xx_hal.h"

#define SENSOR_ADDRESS (0x29 << 1)
#define I2C_TIMEOUT_MS 10

static I2C_HandleTypeDef i2c;
static UART_HandleTypeDef console, servo;

// Servo receive buffer, filled by the USART3 interrupt.
static volatile uint8_t rx_bytes[64];
static volatile uint8_t rx_count;

void SysTick_Handler(void)
{
    HAL_IncTick();
}

static volatile bool beat_due;
static volatile uint32_t beats;

void TIM7_IRQHandler(void)
{
    TIM7->SR = 0;  // this timer has only the one flag: it reached its period
    beat_due = true;
    beats++;
}

void USART3_IRQHandler(void)
{
    uint32_t status = USART3->ISR;
    if (status & USART_ISR_RXNE_RXFNE)
    {
        uint8_t byte = (uint8_t)USART3->RDR;
        if (rx_count < sizeof rx_bytes)
            rx_bytes[rx_count++] = byte;
    }
    if (status & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE))
        USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
}

int __io_putchar(int ch)  // printf -> console
{
    uint8_t byte = (uint8_t)ch;
    HAL_UART_Transmit(&console, &byte, 1, 10);
    return ch;
}

int console_read(void)
{
    if (LPUART1->ISR & USART_ISR_ORE)  // keys arrived faster than they were read: drop the extras
        LPUART1->ICR = USART_ICR_ORECF;
    if (!(LPUART1->ISR & USART_ISR_RXNE_RXFNE))
        return -1;
    return (int)(LPUART1->RDR & 0xFF);
}

static void fatal(void)  // a peripheral refused to start: blink red forever
{
    for (;;)
    {
        HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14);
        for (volatile uint32_t i = 0; i < 400000; i++)
        {
        }
    }
}

static void clock_init(void)
{
    // 16 MHz internal oscillator -> PLL -> 80 MHz, so 1 Mbit/s divides exactly.
    RCC_OscInitTypeDef osc = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM = 1;
    osc.PLL.PLLN = 10;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = RCC_PLLQ_DIV2;
    osc.PLL.PLLR = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK)
        fatal();

    RCC_ClkInitTypeDef clk = {0};
    clk.ClockType =
        RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK)
        fatal();

    RCC_PeriphCLKInitTypeDef periph = {0};
    periph.PeriphClockSelection = RCC_PERIPHCLK_I2C1 | RCC_PERIPHCLK_LPUART1 | RCC_PERIPHCLK_USART3;
    periph.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
    periph.Lpuart1ClockSelection = RCC_LPUART1CLKSOURCE_HSI;
    periph.Usart3ClockSelection = RCC_USART3CLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK)
        fatal();
}

static void pin_init(GPIO_TypeDef *port, uint32_t pins, uint32_t mode, uint32_t pull,
                     uint32_t alternate)
{
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = pins;
    gpio.Mode = mode;
    gpio.Pull = pull;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = alternate;
    HAL_GPIO_Init(port, &gpio);
}

void board_init(void)
{
    HAL_Init();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    pin_init(GPIOB, GPIO_PIN_7 | GPIO_PIN_14, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);  // blue, red
    clock_init();

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWREx_EnableVddIO2();  // port G (the console pins) is on its own supply rail

    pin_init(GPIOC, GPIO_PIN_7, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);  // green
    pin_init(GPIOC, GPIO_PIN_13, GPIO_MODE_INPUT, GPIO_PULLDOWN, 0);   // button, high when pressed

    // Console: LPUART1 on PG7 (transmit) / PG8 (receive).
    __HAL_RCC_LPUART1_CLK_ENABLE();
    pin_init(GPIOG, GPIO_PIN_7 | GPIO_PIN_8, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF8_LPUART1);
    console.Instance = LPUART1;
    console.Init.BaudRate = 115200;
    console.Init.WordLength = UART_WORDLENGTH_8B;
    console.Init.StopBits = UART_STOPBITS_1;
    console.Init.Parity = UART_PARITY_NONE;
    console.Init.Mode = UART_MODE_TX_RX;
    if (HAL_UART_Init(&console) != HAL_OK)
        fatal();

    // Sensor: I2C1 on PB8 (SCL) / PB9 (SDA), 100 kHz from the 16 MHz oscillator.
    __HAL_RCC_I2C1_CLK_ENABLE();
    pin_init(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_MODE_AF_OD, GPIO_PULLUP, GPIO_AF4_I2C1);
    i2c.Instance = I2C1;
    i2c.Init.Timing = 0x00303D5B;
    i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    if (HAL_I2C_Init(&i2c) != HAL_OK)
        fatal();

    // Servos: USART3 on PD8 (transmit) / PD9 (receive), 1 Mbit/s.
    __HAL_RCC_USART3_CLK_ENABLE();
    pin_init(GPIOD, GPIO_PIN_8 | GPIO_PIN_9, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF7_USART3);
    servo.Instance = USART3;
    servo.Init.BaudRate = 1000000;
    servo.Init.WordLength = UART_WORDLENGTH_8B;
    servo.Init.StopBits = UART_STOPBITS_1;
    servo.Init.Parity = UART_PARITY_NONE;
    servo.Init.Mode = UART_MODE_TX_RX;
    if (HAL_UART_Init(&servo) != HAL_OK)
        fatal();
    HAL_NVIC_SetPriority(USART3_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    SET_BIT(USART3->CR1, USART_CR1_RXNEIE_RXFNEIE);
}

uint32_t millis(void)
{
    return HAL_GetTick();
}

void ticker_start(uint32_t period_ms)
{
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM7->PSC = HAL_RCC_GetPCLK1Freq() / 10000 -
                1;  // count tenths of a millisecond (the bus clock is not divided)
    TIM7->ARR = period_ms * 10 - 1;
    TIM7->EGR = TIM_EGR_UG;  // take those values now, not after one old period
    TIM7->SR = 0;
    TIM7->DIER = TIM_DIER_UIE;
    // Below the kill switch (0) and the serial ports (1): a beat can wait a moment, they cannot.
    HAL_NVIC_SetPriority(TIM7_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
    beats = 0;
    beat_due = false;
    TIM7->CR1 = TIM_CR1_CEN;
}

bool ticker_due(void)
{
    if (!beat_due)
        return false;
    beat_due = false;
    return true;
}

uint32_t ticker_count(void)
{
    return beats;
}

void led(int which, bool on)
{
    GPIO_PinState state = on ? GPIO_PIN_SET : GPIO_PIN_RESET;
    if (which == LED_GREEN)
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, state);
    if (which == LED_BLUE)
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, state);
    if (which == LED_RED)
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, state);
}

bool button_pressed(void)
{
    static bool held;
    static uint32_t changed;
    bool down = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_SET;
    if (down == held || millis() - changed < 30)
        return false;
    held = down;
    changed = millis();
    return down;
}

bool i2c_write(uint16_t reg, const uint8_t *data, uint16_t n)
{
    return HAL_I2C_Mem_Write(&i2c, SENSOR_ADDRESS, reg, I2C_MEMADD_SIZE_16BIT, (uint8_t *)data, n,
                             I2C_TIMEOUT_MS) == HAL_OK;
}

bool i2c_read(uint16_t reg, uint8_t *data, uint16_t n)
{
    return HAL_I2C_Mem_Read(&i2c, SENSOR_ADDRESS, reg, I2C_MEMADD_SIZE_16BIT, data, n,
                            I2C_TIMEOUT_MS) == HAL_OK;
}

bool i2c_answers(uint8_t address)
{
    return HAL_I2C_IsDeviceReady(&i2c, (uint16_t)(address << 1), 1, 2) == HAL_OK;
}

void servo_uart_clear(void)
{
    rx_count = 0;
}

void servo_uart_send(const uint8_t *data, size_t n)
{
    HAL_UART_Transmit(&servo, (uint8_t *)data, (uint16_t)n, 5);
}

void servo_uart_swap(bool swapped)
{
    CLEAR_BIT(USART3->CR1, USART_CR1_UE);  // the swap bit can only change while disabled
    MODIFY_REG(USART3->CR2, USART_CR2_SWAP, swapped ? USART_CR2_SWAP : 0);
    SET_BIT(USART3->CR1, USART_CR1_UE);
}

int servo_line(int wire)
{
    // Pull the pin each way: a connected, idle output wins against both pulls.
    uint32_t pin = wire ? GPIO_PIN_8 : GPIO_PIN_9;
    pin_init(GPIOD, pin, GPIO_MODE_INPUT, GPIO_PULLDOWN, 0);
    HAL_Delay(2);
    bool with_pulldown = HAL_GPIO_ReadPin(GPIOD, pin) == GPIO_PIN_SET;
    pin_init(GPIOD, pin, GPIO_MODE_INPUT, GPIO_PULLUP, 0);
    HAL_Delay(2);
    bool with_pullup = HAL_GPIO_ReadPin(GPIOD, pin) == GPIO_PIN_SET;
    pin_init(GPIOD, pin, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF7_USART3);

    if (with_pulldown)
        return LINE_DRIVEN_HIGH;
    if (with_pullup)
        return LINE_FLOATING;

    return LINE_HELD_LOW;
}

size_t servo_uart_peek(uint8_t *out, size_t max)
{
    size_t n = rx_count;
    if (n > max)
        n = max;
    for (size_t i = 0; i < n; i++)
        out[i] = rx_bytes[i];
    return n;
}
