// Register values and sequences are taken from STMicroelectronics' VL53L1X
// Ultra Lite Driver (as published in stm32duino/VL53L1X, vl53l1x_class.cpp):
//
// COPYRIGHT(c) 2018 STMicroelectronics
//
// Redistribution and use in source and binary forms, with or without modification,
// are permitted provided that the following conditions are met:
//   1. Redistributions of source code must retain the above copyright notice,
//      this list of conditions and the following disclaimer.
//   2. Redistributions in binary form must reproduce the above copyright notice,
//      this list of conditions and the following disclaimer in the documentation
//      and/or other materials provided with the distribution.
//   3. Neither the name of STMicroelectronics nor the names of its contributors
//      may be used to endorse or promote products derived from this software
//      without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
#include "vl53l1x.h"

#include "board.h"

enum
{
    VHV_LOOP_BOUND = 0x0008,
    VHV_START_TEMP = 0x000B,
    TIO_HV_STATUS = 0x0031,
    PHASECAL_TIMEOUT = 0x004B,
    TIMEOUT_MACROP_A = 0x005E,
    VCSEL_PERIOD_A = 0x0060,
    TIMEOUT_MACROP_B = 0x0061,
    VCSEL_PERIOD_B = 0x0063,
    VALID_PHASE_HIGH = 0x0069,
    INTERMEASUREMENT = 0x006C,
    WOI_SD0 = 0x0078,
    INITIAL_PHASE_SD0 = 0x007A,
    ROI_CENTRE_SPAD = 0x007F,
    ROI_XY_SIZE = 0x0080,
    INTERRUPT_CLEAR = 0x0086,
    MODE_START = 0x0087,
    RANGE_STATUS = 0x0089,
    RANGE_MM = 0x0096,
    OSC_CALIBRATE = 0x00DE,
    SYSTEM_STATUS = 0x00E5,
    MODEL_ID = 0x010F,
};

// ST's default settings for registers 0x2D..0x87.
static const uint8_t DEFAULTS[] = {
    0x00, 0x00, 0x00, 0x01, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00,
    0x00, 0xff, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0b, 0x00, 0x00, 0x02, 0x0a, 0x21,
    0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00,
    0x00, 0x01, 0xcc, 0x0f, 0x01, 0xf1, 0x0d, 0x01, 0x68, 0x00, 0x80, 0x08, 0xb8, 0x00, 0x00, 0x00,
    0x00, 0x0f, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x0f, 0x0d, 0x0e, 0x0e, 0x00,
    0x00, 0x02, 0xc7, 0xff, 0x9B, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00,
};

static bool write8(uint16_t reg, uint8_t value)
{
    return i2c_write(reg, &value, 1);
}

static bool write16(uint16_t reg, uint16_t value)
{
    uint8_t bytes[] = {(uint8_t)(value >> 8), (uint8_t)value};
    return i2c_write(reg, bytes, 2);
}

static bool read16(uint16_t reg, uint16_t *value)
{
    uint8_t bytes[2];
    if (!i2c_read(reg, bytes, 2))
        return false;
    *value = (uint16_t)(bytes[0] << 8 | bytes[1]);
    return true;
}

static bool wait_ready(uint32_t timeout_ms)
{
    for (uint32_t start = millis(); millis() - start < timeout_ms;)
        if (tof_data_ready())
            return true;
    return false;
}

bool tof_init(uint16_t budget_ms, uint16_t period_ms, uint8_t zone_size_spads)
{
    uint8_t booted = 0;
    uint16_t model;
    uint16_t oscillator;
    for (uint32_t start = millis(); !(booted & 1);)
    {
        if (millis() - start > 200)
            return false;
        i2c_read(SYSTEM_STATUS, &booted, 1);
    }
    if (!read16(MODEL_ID, &model) || model != 0xEACC)
        return false;

    for (uint16_t i = 0; i < sizeof DEFAULTS; i++)
        if (!write8((uint16_t)(0x2D + i), DEFAULTS[i]))
            return false;
    // One throwaway measurement lets the sensor calibrate itself.
    if (!write8(MODE_START, 0x40) || !wait_ready(1000))
        return false;
    write8(INTERRUPT_CLEAR, 0x01);
    write8(MODE_START, 0x00);
    write8(VHV_LOOP_BOUND, 0x09);
    write8(VHV_START_TEMP, 0);

    // Short-distance mode (up to about 1.3 m; fastest, best in room light).
    write8(PHASECAL_TIMEOUT, 0x14);
    write8(VCSEL_PERIOD_A, 0x07);
    write8(VCSEL_PERIOD_B, 0x05);
    write8(VALID_PHASE_HIGH, 0x38);
    write16(WOI_SD0, 0x0705);
    write16(INITIAL_PHASE_SD0, 0x0606);
    // Timing budget, short-mode values from ST's table.
    uint16_t a;
    uint16_t b;
    switch (budget_ms)
    {
    case 15:
        a = 0x001D;
        b = 0x0027;
        break;
    case 33:
        a = 0x00D6;
        b = 0x006E;
        break;
    case 50:
        a = 0x01AE;
        b = 0x01E8;
        break;
    default:
        a = 0x0051;
        b = 0x006E;
        break;  // 20 ms
    }
    write16(TIMEOUT_MACROP_A, a);
    write16(TIMEOUT_MACROP_B, b);
    if (!read16(OSC_CALIBRATE, &oscillator))
        return false;
    uint32_t period = (uint32_t)((oscillator & 0x3FF) * period_ms * 1.075f);
    uint8_t bytes[] = {(uint8_t)(period >> 24), (uint8_t)(period >> 16), (uint8_t)(period >> 8),
                       (uint8_t)period};
    i2c_write(INTERMEASUREMENT, bytes, 4);

    uint8_t side = (uint8_t)(zone_size_spads - 1);
    write8(ROI_XY_SIZE, (uint8_t)(side << 4 | side));
    return write8(INTERRUPT_CLEAR, 0x01) && write8(MODE_START, 0x40);
}

bool tof_set_zone_center(uint8_t spad)
{
    return write8(ROI_CENTRE_SPAD, spad);
}

bool tof_data_ready(void)
{
    uint8_t status;
    return i2c_read(TIO_HV_STATUS, &status, 1) && (status & 1);  // interrupt is active-high
}

bool tof_read(uint16_t *mm, bool *valid)
{
    uint8_t status;
    if (!i2c_read(RANGE_STATUS, &status, 1) || !read16(RANGE_MM, mm))
        return false;
    *valid = (status & 0x1F) == 9;  // 9 = "range valid" in the raw register
    return write8(INTERRUPT_CLEAR, 0x01);
}
