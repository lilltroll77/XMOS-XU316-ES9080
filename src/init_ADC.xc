/*
 * ES9826Q, I2S slave, 384 kHz.
 *
 * ACLK is not reaching the core, so the standard I2C port stays silent.
 * The DAC is already I2S master and its BCK is 24.576 MHz. That is too fast
 * to be the PLL reference directly (2.5–12 MHz), so Ni = 4 makes Fref
 * 6.144 MHz. FBDIV = 16, No = 2, Fout = 49.152 MHz. CLK_ADC is that clock,
 * which is 128 * 384 kHz. This is not the old 3.072 MHz Test_Board table.
 */

#include "init_ADC.h"
#include <stdio.h>
#include "no_stdio.h"
#include <timer.h>

void check(i2c_regop_res_t report, uint8_t reg, uint8_t data, int &count);

static int write_sync(client i2c_master_if i2c, unsigned sync7,
                       uint8_t reg, uint8_t data, int &count)
{
    check(i2c.write_reg(sync7, reg, data), reg, data, count);
    return count >= 0;
}

int init_ADC_slave_384(client i2c_master_if i2c)
{
    const unsigned sync7 = 0x48 >> 1;
    const unsigned rw7 = 0x40 >> 1;
    i2c_regop_res_t result;
    int count = 0;
    int attempt;
    uint8_t id;
    uint8_t filt;
    uint8_t r0, r1, r4, r59, r62, r67, r68;

    /* Reg 192 bit 0 was left set by the probe. PLL phase stays non-inverted. */
    if (!write_sync(i2c, sync7, 192, 0x00, count))
        return 0;

    /* Nfb = 2^25 / 16 = 0x200000, least significant byte first. */
    if (!write_sync(i2c, sync7, 197, 0x00, count))
        return 0;
    if (!write_sync(i2c, sync7, 198, 0x00, count))
        return 0;
    if (!write_sync(i2c, sync7, 199, 0x20, count))
        return 0;

    /* Reg 200–202: LOAD=1, Ni=4, No=2, reserved=1, PLL regulators on. */
    if (!write_sync(i2c, sync7, 200, 0x07, count))
        return 0;
    if (!write_sync(i2c, sync7, 201, 0x44, count))
        return 0;
    if (!write_sync(i2c, sync7, 202, 0xC0, count))
        return 0;
    /* LOAD 1 then 0 latches the feedback divider. */
    if (!write_sync(i2c, sync7, 200, 0x06, count))
        return 0;

    if (!write_sync(i2c, sync7, 195, 0x7F, count))
        return 0;
    if (!write_sync(i2c, sync7, 204, 0x0C, count))
        return 0;
    if (!write_sync(i2c, sync7, 203, 0x2A, count))
        return 0;

    /* PLL input is BCK, but the core still selects ACLK until the loop locks. */
    if (!write_sync(i2c, sync7, 193, 0x69, count))
        return 0;
    printf("ES9826 PLL: BCK 24.576 MHz / 4, Fout 49.152 MHz\n");
    fflush(stdout);
    delay_milliseconds(10);

    /* Hand the core the PLL clock, then take slave mode before it drives BCK. */
    if (!write_sync(i2c, sync7, 193, 0x6D, count))
        return 0;

    id = 0;
    result = I2C_REGOP_DEVICE_NACK;
    for (attempt = 0; attempt < 8; attempt++) {
        id = i2c.read_reg(rw7, 225, result);
        if (result == I2C_REGOP_SUCCESS)
            break;
        delay_milliseconds(2);
    }
    if (result != I2C_REGOP_SUCCESS) {
        printf("ES9826 0x40 no ACK. PLL from BCK did not lock.\n");
        fflush(stdout);
        return 0;
    }
    if (id == 0x8A)
        printf("ES9826 chip ID reg 225 = 0x8A\n");
    else
        printf("ES9826 chip ID reg 225 = 0x%02x, expected 0x8A\n", id);

    check(i2c.write_reg(rw7, 4, 0x00), 4, 0x00, count);
    /* SELECT_ADC_NUM = 0 divides the 49.152 MHz PLL clock by 1. */
    check(i2c.write_reg(rw7, 1, 0x00), 1, 0x00, count);
    check(i2c.write_reg(rw7, 7, 0x00), 7, 0x00, count);
    check(i2c.write_reg(rw7, 8, 0x01), 8, 0x01, count);

    filt = i2c.read_reg(rw7, 59, result);
    if (result != I2C_REGOP_SUCCESS)
        filt = 0x80;
    filt = (filt & 0xE3) | 0x18;
    check(i2c.write_reg(rw7, 59, filt), 59, filt, count);

    /* ±10 A in 3 mΩ is 30 mV peak, about −40 dBFS at 0 dB PGA.
       +30 dB is the top step and leaves about 10 dB before clipping.
       Write gain and attenuation first, then turn normalization off. */
    check(i2c.write_reg(rw7, 67, 0x00), 67, 0x00, count);
    check(i2c.write_reg(rw7, 68, 0xAA), 68, 0xAA, count);
    check(i2c.write_reg(rw7, 62, 0xCB), 62, 0xCB, count);

    /* Configure ES9826Q Peak Detector -> GPIO4 (pin 26 -> XMOS X0_8D7 / ESP32 IO15).
       Threshold 0xF0 (~-0.5 dBFS), self-clearing CH1/CH2 peak interrupts OR'd on GPIO4.
       Keep GPIO3_CFG=2 (PCM DATA) and GPIO5/6 tristated for ESP32 use. */
    check(i2c.write_reg(rw7, 39, 0xF0), 39, 0xF0, count); /* CH1_PEAK_THRESH (~-0.5 dBFS) */
    check(i2c.write_reg(rw7, 40, 0xF0), 40, 0xF0, count); /* CH2_PEAK_THRESH (~-0.5 dBFS) */
    check(i2c.write_reg(rw7, 38, 0x2B), 38, 0x2B, count); /* DECAY=10, EN_PEAK_CH1|CH2 */
    check(i2c.write_reg(rw7, 12, 0x0C), 12, 0x0C, count); /* unmask CH1|CH2_PEAK_DET */
    check(i2c.write_reg(rw7, 27, 0x72), 27, 0x72, count); /* GPIO4=OR_INT(7), GPIO3=PCM_DATA(2) */
    {
        uint8_t r29 = i2c.read_reg(rw7, 29, result);
        if (result != I2C_REGOP_SUCCESS)
            r29 = 0xC4; /* datasheet default: reserved=3, GPIO3_OE=1 */
        r29 |= (1u << 3); /* GPIO4_OE=1, keep GPIO3_OE=1, GPIO5/6 tristate */
        check(i2c.write_reg(rw7, 29, r29), 29, r29, count);
    }

    check(i2c.write_reg(rw7, 0, 0x06), 0, 0x06, count);

    r0 = i2c.read_reg(rw7, 0, result);
    r1 = i2c.read_reg(rw7, 1, result);
    r4 = i2c.read_reg(rw7, 4, result);
    r59 = i2c.read_reg(rw7, 59, result);
    r62 = i2c.read_reg(rw7, 62, result);
    r67 = i2c.read_reg(rw7, 67, result);
    r68 = i2c.read_reg(rw7, 68, result);
    printf("ES9826 readback reg0=0x%02x reg1=0x%02x reg4=0x%02x reg59=0x%02x\n",
           r0, r1, r4, r59);
    printf("ES9826 PGA reg62=0x%02x reg67=0x%02x reg68=0x%02x\n",
           r62, r67, r68);
    fflush(stdout);

    if (count < 0 || result != I2C_REGOP_SUCCESS)
        return 0;
    return 1;
}
