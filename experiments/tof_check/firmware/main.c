/* Sensor-only check for the VL53L1X time-of-flight breakout on a NUCLEO-L4R5ZI-P.
 *
 * Standalone and bare-metal: it never touches the servo bus or the arm.
 * It scans I2C1, starts the sensor in short-distance mode and streams one line
 * per reading over the ST-Link USB serial port (115200 8N1):
 *
 *   D,<ms since boot>,<distance mm>,<range status>,<signal kcps>,<ambient kcps>
 *   # free-text progress        E,<what went wrong>
 *
 * Wiring: VIN -> 3V3, GND -> GND, SDA -> D14 (PB9), SCL -> D15 (PB8).
 * LEDs:   blue (LD2) = something valid closer than NEAR_MM,
 *         red  (LD3) = sensor not answering.
 */
#include <stdbool.h>
#include <stdint.h>

#include "stm32l4xx.h"

#define CLOCK_HZ    4000000u /* MSI, the reset default */
#define BAUD        115200u
#define TOF_ADDRESS 0x29
#define NEAR_MM     300 /* blue LED threshold; the Mac viewer has its own */
#define BUDGET_MS   50  /* one reading every 50 ms = 20 per second */

/* ---------------------------------------------------------------- time */

static volatile uint32_t now_ms;
void SysTick_Handler(void)
{
    now_ms++;
}

static void delay_ms(uint32_t ms)
{
    uint32_t start = now_ms;
    while (now_ms - start < ms)
    {
    }
}

/* -------------------------------------------------------------- serial */

static void uart_init(void)
{
    /* LPUART1 on PG7 (TX) / PG8 (RX) is wired to the ST-Link virtual COM port.
     * Port G is powered from VDDIO2, which has to be switched on first. */
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    PWR->CR2 |= PWR_CR2_IOSV;
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOGEN;
    RCC->APB1ENR2 |= RCC_APB1ENR2_LPUART1EN;
    (void)RCC->APB1ENR2;

    GPIOG->MODER = (GPIOG->MODER & ~(GPIO_MODER_MODE7 | GPIO_MODER_MODE8)) | GPIO_MODER_MODE7_1 |
                   GPIO_MODER_MODE8_1; /* alternate function */
    GPIOG->AFR[0] = (GPIOG->AFR[0] & ~GPIO_AFRL_AFSEL7) | (8u << GPIO_AFRL_AFSEL7_Pos);
    GPIOG->AFR[1] = (GPIOG->AFR[1] & ~GPIO_AFRH_AFSEL8) | (8u << GPIO_AFRH_AFSEL8_Pos);

    LPUART1->BRR = (uint32_t)(256ull * CLOCK_HZ / BAUD);
    LPUART1->CR1 = USART_CR1_TE | USART_CR1_UE;
}

static void put_char(char c)
{
    while (!(LPUART1->ISR & USART_ISR_TXE_TXFNF))
    {
    }
    LPUART1->TDR = (uint8_t)c;
}

static void put(const char *s)
{
    while (*s)
        put_char(*s++);
}

static void put_uint(uint32_t value)
{
    char digits[10];
    int n = 0;
    do
    {
        digits[n++] = (char)('0' + value % 10);
        value /= 10;
    } while (value);
    while (n)
        put_char(digits[--n]);
}

static void put_hex8(uint8_t value)
{
    static const char hex[] = "0123456789abcdef";
    put("0x");
    put_char(hex[value >> 4]);
    put_char(hex[value & 15]);
}

/* ---------------------------------------------------------------- LEDs */

static void leds_init(void)
{
    /* GPIOB clock is enabled in i2c_init(). LD2 blue = PB7, LD3 red = PB14. */
    GPIOB->MODER = (GPIOB->MODER & ~(GPIO_MODER_MODE7 | GPIO_MODER_MODE14)) | GPIO_MODER_MODE7_0 |
                   GPIO_MODER_MODE14_0;
}

static void led(uint32_t pin, bool on)
{
    GPIOB->BSRR = on ? (1u << pin) : (1u << (pin + 16));
}

/* ----------------------------------------------------------------- I2C */

enum
{
    SCL_PIN = 8,
    SDA_PIN = 9,
    I2C_TIMEOUT_MS = 20
};

static bool scl_connected, sda_connected; /* sensor board's pull-up seen on the line */

/* Returns a description of a line that is held low, or NULL if the bus idles high. */
static const char *i2c_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_I2C1EN;
    (void)RCC->APB1ENR1;

    /* First look at the raw lines as pulled-up inputs: both must idle high. */
    GPIOB->MODER &= ~(GPIO_MODER_MODE8 | GPIO_MODER_MODE9);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(GPIO_PUPDR_PUPD8 | GPIO_PUPDR_PUPD9)) | GPIO_PUPDR_PUPD8_0 |
                   GPIO_PUPDR_PUPD9_0;
    delay_ms(2);
    uint32_t lines = GPIOB->IDR;
    const char *stuck = 0;
    if (!(lines & (1u << SCL_PIN)) && !(lines & (1u << SDA_PIN)))
        stuck = "SCL and SDA are both held low";
    else if (!(lines & (1u << SCL_PIN)))
        stuck = "SCL (D15) is held low";
    else if (!(lines & (1u << SDA_PIN)))
        stuck = "SDA (D14) is held low";

    /* Then pull them down weakly (about 40k). The breakout's own 10k pull-ups
     * win if it is connected and powered, so a line that now reads low has no
     * sensor board on it. */
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(GPIO_PUPDR_PUPD8 | GPIO_PUPDR_PUPD9)) | GPIO_PUPDR_PUPD8_1 |
                   GPIO_PUPDR_PUPD9_1;
    delay_ms(2);
    lines = GPIOB->IDR;
    scl_connected = lines & (1u << SCL_PIN);
    sda_connected = lines & (1u << SDA_PIN);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(GPIO_PUPDR_PUPD8 | GPIO_PUPDR_PUPD9)) | GPIO_PUPDR_PUPD8_0 |
                   GPIO_PUPDR_PUPD9_0;

    GPIOB->OTYPER |= (1u << SCL_PIN) | (1u << SDA_PIN); /* open drain */
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~(GPIO_AFRH_AFSEL8 | GPIO_AFRH_AFSEL9)) |
                    (4u << GPIO_AFRH_AFSEL8_Pos) | (4u << GPIO_AFRH_AFSEL9_Pos);
    GPIOB->MODER |= GPIO_MODER_MODE8_1 | GPIO_MODER_MODE9_1;

    I2C1->CR1 = 0;
    /* 4 MHz kernel clock, 250 ns ticks: SCL low 5 us, high 4 us (about 100 kHz),
     * data setup 1 us, data hold 250 ns. */
    I2C1->TIMINGR = (3u << I2C_TIMINGR_SCLDEL_Pos) | (1u << I2C_TIMINGR_SDADEL_Pos) |
                    (0x0Fu << I2C_TIMINGR_SCLH_Pos) | 0x13u;
    I2C1->CR1 = I2C_CR1_PE;
    return stuck;
}

static void i2c_recover(void)
{
    I2C1->CR1 &= ~I2C_CR1_PE;
    (void)I2C1->CR1;
    (void)I2C1->CR1;
    (void)I2C1->CR1;
    I2C1->CR1 |= I2C_CR1_PE;
}

/* Wait for any of `flags`; false on NACK or timeout (bus left idle either way). */
static bool i2c_wait(uint32_t flags)
{
    uint32_t start = now_ms;
    for (;;)
    {
        uint32_t isr = I2C1->ISR;
        if (isr & I2C_ISR_NACKF)
        {
            while (!(I2C1->ISR & I2C_ISR_STOPF) && now_ms - start <= I2C_TIMEOUT_MS)
            {
            }
            I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
            I2C1->ISR = I2C_ISR_TXE; /* flush TXDR */
            return false;
        }
        if (isr & flags)
            return true;
        if (now_ms - start > I2C_TIMEOUT_MS)
        {
            i2c_recover();
            return false;
        }
    }
}

static bool i2c_write(uint8_t address, const uint8_t *data, uint32_t count, bool stop)
{
    I2C1->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF;
    I2C1->CR2 = ((uint32_t)address << 1) | (count << I2C_CR2_NBYTES_Pos) |
                (stop ? I2C_CR2_AUTOEND : 0) | I2C_CR2_START;
    for (uint32_t i = 0; i < count; i++)
    {
        if (!i2c_wait(I2C_ISR_TXIS))
            return false;
        I2C1->TXDR = data[i];
    }
    if (!i2c_wait(stop ? I2C_ISR_STOPF : I2C_ISR_TC))
        return false;
    if (stop)
        I2C1->ICR = I2C_ICR_STOPCF;
    return true;
}

static bool i2c_read(uint8_t address, uint8_t *data, uint32_t count)
{
    I2C1->CR2 = ((uint32_t)address << 1) | I2C_CR2_RD_WRN | (count << I2C_CR2_NBYTES_Pos) |
                I2C_CR2_AUTOEND | I2C_CR2_START;
    for (uint32_t i = 0; i < count; i++)
    {
        if (!i2c_wait(I2C_ISR_RXNE))
            return false;
        data[i] = (uint8_t)I2C1->RXDR;
    }
    if (!i2c_wait(I2C_ISR_STOPF))
        return false;
    I2C1->ICR = I2C_ICR_STOPCF;
    return true;
}

/* Wiring finder: weakly pull every spare pin down and list the ones that still
 * read high. Those have something pulling them up, such as the sensor board's
 * SDA or SCL wire landing in the wrong hole. */
static void pin_survey(void)
{
    static GPIO_TypeDef *const ports[] = {GPIOA, GPIOB, GPIOC, GPIOD, GPIOE, GPIOF, GPIOG};
    /* Not touched: SWD and USB (A), LEDs (B7, B14), 32 kHz crystal (C), serial (G7, G8). */
    static const uint16_t skip[] = {0x7800, 0x4080, 0xC000, 0, 0, 0, 0x0180};
    RCC->AHB2ENR |= 0x7Fu; /* GPIOA..GPIOG clocks */
    (void)RCC->AHB2ENR;
    put("# pins pulled high from outside:");
    for (unsigned port = 0; port < 7; port++)
    {
        GPIO_TypeDef *gpio = ports[port];
        uint32_t moder = gpio->MODER, pupdr = gpio->PUPDR, mask = 0;
        for (unsigned pin = 0; pin < 16; pin++)
            if (!(skip[port] & (1u << pin)))
                mask |= 3u << (2 * pin);
        gpio->MODER = moder & ~mask;                          /* inputs */
        gpio->PUPDR = (pupdr & ~mask) | (0xAAAAAAAAu & mask); /* pull-down */
        delay_ms(2);
        uint32_t high = gpio->IDR;
        gpio->PUPDR = pupdr;
        gpio->MODER = moder;
        for (unsigned pin = 0; pin < 16; pin++)
            if (!(skip[port] & (1u << pin)) && (high & (1u << pin)))
            {
                put(" P");
                put_char((char)('A' + port));
                put_uint(pin);
            }
    }
    put("\r\n");
}

/* Prints every address that acknowledges; returns true if the sensor is among them. */
static bool i2c_scan(void)
{
    bool found_sensor = false;
    int found = 0;
    put("# i2c scan:");
    for (uint8_t address = 0x08; address < 0x78; address++)
    {
        if (i2c_write(address, 0, 0, true))
        {
            put(" ");
            put_hex8(address);
            found++;
            if (address == TOF_ADDRESS)
                found_sensor = true;
        }
    }
    if (!found)
        put(" nothing answered");
    put("\r\n");
    return found_sensor;
}

/* ------------------------------------------------------------- VL53L1X */
/* Register sequence follows ST's VL53L1X Ultra Lite Driver (STSW-IMG009). */

enum
{
    REG_VHV_LOOP_BOUND = 0x0008,
    REG_GPIO_MUX = 0x0030,
    REG_GPIO_STATUS = 0x0031,
    REG_PHASECAL_TIMEOUT = 0x004B,
    REG_TIMEOUT_A = 0x005E,
    REG_VCSEL_A = 0x0060,
    REG_TIMEOUT_B = 0x0061,
    REG_VCSEL_B = 0x0063,
    REG_VALID_PHASE_HIGH = 0x0069,
    REG_INTERMEASUREMENT = 0x006C,
    REG_WOI_SD0 = 0x0078,
    REG_INITIAL_PHASE_SD0 = 0x007A,
    REG_INTERRUPT_CLEAR = 0x0086,
    REG_MODE_START = 0x0087,
    REG_RESULT = 0x0089,
    REG_OSC_CALIBRATE = 0x00DE,
    REG_BOOT_STATE = 0x00E5,
    REG_MODEL_ID = 0x010F,
};

/* ST's default configuration for registers 0x2D..0x87. */
static const uint8_t DEFAULT_CONFIG[] = {
    0x00, 0x00, 0x00, 0x01, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00,
    0x00, 0xff, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0b, 0x00, 0x00, 0x02, 0x0a, 0x21,
    0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00,
    0x00, 0x01, 0xcc, 0x0f, 0x01, 0xf1, 0x0d, 0x01, 0x68, 0x00, 0x80, 0x08, 0xb8, 0x00, 0x00, 0x00,
    0x00, 0x0f, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x0f, 0x0d, 0x0e, 0x0e, 0x00,
    0x00, 0x02, 0xc7, 0xff, 0x9b, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00,
};
_Static_assert(sizeof DEFAULT_CONFIG == 0x87 - 0x2D + 1, "config covers 0x2D..0x87");

static bool tof_write(uint16_t reg, uint32_t value, int bytes)
{
    uint8_t frame[6] = {(uint8_t)(reg >> 8), (uint8_t)reg};
    for (int i = 0; i < bytes; i++)
        frame[2 + i] = (uint8_t)(value >> (8 * (bytes - 1 - i)));
    return i2c_write(TOF_ADDRESS, frame, 2u + (uint32_t)bytes, true);
}

static bool tof_read(uint16_t reg, uint8_t *data, uint32_t count)
{
    uint8_t frame[2] = {(uint8_t)(reg >> 8), (uint8_t)reg};
    return i2c_write(TOF_ADDRESS, frame, 2, true) && i2c_read(TOF_ADDRESS, data, count);
}

static bool tof_data_ready(bool *ready)
{
    uint8_t mux, status;
    if (!tof_read(REG_GPIO_MUX, &mux, 1) || !tof_read(REG_GPIO_STATUS, &status, 1))
        return false;
    bool active_high = !(mux & 0x10);
    *ready = (status & 1) == active_high;
    return true;
}

static bool tof_wait_ready(uint32_t timeout_ms)
{
    uint32_t start = now_ms;
    bool ready = false;
    while (now_ms - start < timeout_ms)
    {
        if (!tof_data_ready(&ready))
            return false;
        if (ready)
            return true;
        delay_ms(1);
    }
    return false;
}

/* Returns NULL on success, otherwise what failed. */
static const char *tof_start(void)
{
    uint8_t b[2] = {0};

    uint32_t start = now_ms;
    while (!(b[0] & 1))
    { /* sensor firmware booted? */
        if (!tof_read(REG_BOOT_STATE, b, 1))
            return "no answer at 0x29 while reading boot state";
        if (now_ms - start > 500)
            return "sensor answers but never finished booting";
        delay_ms(2);
    }
    if (!tof_read(REG_MODEL_ID, b, 2))
        return "could not read the model id";
    put("# model id ");
    put_hex8(b[0]);
    put(" ");
    put_hex8(b[1]);
    put(" (VL53L1X is 0xea 0xcc)\r\n");
    if (b[0] != 0xEA)
        return "the chip at 0x29 is not a VL53L1X";

    for (uint16_t i = 0; i < sizeof DEFAULT_CONFIG; i++)
        if (!tof_write((uint16_t)(0x2D + i), DEFAULT_CONFIG[i], 1))
            return "config write failed";
    if (!tof_write(REG_MODE_START, 0x40, 1))
        return "start failed";
    if (!tof_wait_ready(1000))
        return "first measurement never completed";
    tof_write(REG_INTERRUPT_CLEAR, 0x01, 1);
    tof_write(REG_MODE_START, 0x00, 1);
    tof_write(REG_VHV_LOOP_BOUND, 0x09, 1);
    tof_write(0x000B, 0x00, 1);

    /* Short-distance mode (up to about 1.3 m, best in room light), 50 ms budget. */
    tof_write(REG_PHASECAL_TIMEOUT, 0x14, 1);
    tof_write(REG_VCSEL_A, 0x07, 1);
    tof_write(REG_VCSEL_B, 0x05, 1);
    tof_write(REG_VALID_PHASE_HIGH, 0x38, 1);
    tof_write(REG_WOI_SD0, 0x0705, 2);
    tof_write(REG_INITIAL_PHASE_SD0, 0x0606, 2);
    tof_write(REG_TIMEOUT_A, 0x01AE, 2);
    tof_write(REG_TIMEOUT_B, 0x01E8, 2);

    if (!tof_read(REG_OSC_CALIBRATE, b, 2))
        return "could not read the oscillator calibration";
    uint32_t pll = (((uint32_t)b[0] << 8) | b[1]) & 0x3FF;
    tof_write(REG_INTERMEASUREMENT, pll * BUDGET_MS * 1075 / 1000, 4);

    if (!tof_write(REG_MODE_START, 0x40, 1))
        return "could not start continuous ranging";
    return 0;
}

/* ST's public range-status numbering: 0 = valid, 1 = noisy, 2 = weak signal,
 * 4 = out of range, 7 = wrapped; 255 = anything else. */
static uint8_t range_status(uint8_t raw)
{
    static const uint8_t map[24] = {255, 255, 255, 5,   2,   4,   1,  7, 3,   0,   255, 255,
                                    9,   13,  255, 255, 255, 255, 10, 6, 255, 255, 11,  12};
    raw &= 0x1F;
    return raw < sizeof map ? map[raw] : 255;
}

/* ---------------------------------------------------------------- main */

int main(void)
{
    SysTick_Config(CLOCK_HZ / 1000);
    uart_init();
    const char *stuck = i2c_init();
    leds_init();

    put("\r\n# tof_check: VL53L1X on I2C1 (SDA=D14/PB9, SCL=D15/PB8)\r\n");

    for (;;)
    {
        /* ---- bring the sensor up, retrying so wiring can be fixed live ---- */
        led(7, false);
        const char *problem = stuck;
        if (problem)
        {
            put("E,");
            put(problem);
            put(": check for a short to GND, swapped wires, or no 3V3 on VIN\r\n");
            stuck = i2c_init();
        }
        else if (!i2c_scan())
        {
            pin_survey();
            if (!scl_connected && !sda_connected)
                problem = "no sensor board seen on D14 or D15: it is unpowered (VIN->3V3, GND) "
                          "or both signal wires are in the wrong holes";
            else if (!sda_connected)
                problem = "SCL (D15) looks connected but SDA (D14) does not";
            else if (!scl_connected)
                problem = "SDA (D14) looks connected but SCL (D15) does not";
            else
                problem = "both lines look connected but nothing answers at 0x29: "
                          "SDA and SCL may be swapped";
            put("E,");
            put(problem);
            put("\r\n");
            stuck = i2c_init();
        }
        else if ((problem = tof_start()) != 0)
        {
            put("E,");
            put(problem);
            put("\r\n");
        }
        if (problem)
        {
            led(14, true);
            delay_ms(1000);
            continue;
        }
        led(14, false);
        put("# ranging: short mode, ");
        put_uint(BUDGET_MS);
        put(" ms per reading\r\n");

        /* ---- stream readings until the sensor stops answering ---- */
        for (;;)
        {
            uint8_t r[17];
            if (!tof_wait_ready(500) || !tof_read(REG_RESULT, r, sizeof r) ||
                !tof_write(REG_INTERRUPT_CLEAR, 0x01, 1))
            {
                put("E,sensor stopped answering; restarting\r\n");
                break;
            }
            uint8_t status = range_status(r[0]);
            uint32_t ambient = (((uint32_t)r[7] << 8) | r[8]) * 8;  /* 0x0090 */
            uint32_t mm = ((uint32_t)r[13] << 8) | r[14];           /* 0x0096 */
            uint32_t signal = (((uint32_t)r[15] << 8) | r[16]) * 8; /* 0x0098 */

            led(7, status == 0 && mm < NEAR_MM);
            put("D,");
            put_uint(now_ms);
            put(",");
            put_uint(mm);
            put(",");
            put_uint(status);
            put(",");
            put_uint(signal);
            put(",");
            put_uint(ambient);
            put("\r\n");
        }
    }
}
