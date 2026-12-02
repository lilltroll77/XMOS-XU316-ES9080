#include <platform.h>
#include <stdio.h>
#include <stdint.h>
#include <timer.h>
#include <xclib.h>
#include <xs1.h>
#include <math.h>
#include "init_DAC.h"
#include "init_ADC.h"
#include "audio_fs.h"




/* Divider is MCLK/fs. The 44.1 family uses the same codes after the PLL
   has made the system clock 45.1584 MHz. */
#if FS == 44100
#define DAC_MCLK_FS FS1024
#define DAC_USE_PLL 1
#elif FS == 48000
#define DAC_MCLK_FS FS1024
#define DAC_USE_PLL 0
#elif FS == 88200
#define DAC_MCLK_FS FS512
#define DAC_USE_PLL 1
#elif FS == 96000
#define DAC_MCLK_FS FS512
#define DAC_USE_PLL 0
#elif FS == 176400
#define DAC_MCLK_FS FS256
#define DAC_USE_PLL 1
#elif FS == 192000
#define DAC_MCLK_FS FS256
#define DAC_USE_PLL 0
#elif FS == 384000
#define DAC_MCLK_FS FS128
#define DAC_USE_PLL 0
#else
#error FS must be 44100, 48000, 88200, 96000, 176400, 192000 or 384000
#endif

/* One exact repeat of 1 kHz. 44100 and 88200 need 10 ms (441 samples). */
#if (FS == 44100) || (FS == 88200)
#define TONE_SAMPLES 441
#elif FS == 176400
#define TONE_SAMPLES 882
#elif FS == 48000
#define TONE_SAMPLES 48
#elif FS == 96000
#define TONE_SAMPLES 96
#elif FS == 192000
#define TONE_SAMPLES 192
#elif FS == 384000
#define TONE_SAMPLES 384
#endif

static int32_t tone[TONE_SAMPLES];

on tile[1]: out port p_spdif_mux = PORT_SPDIF_MUX;
on tile[1]: port p_scl = PORT_SCL;
on tile[1]: port p_sda = PORT_SDA;

/* Same power and I2S pins as Test_Board. 4E/4F turn on the LDO and the DAC. */
on tile[0]: out port p_ena_e = XS1_PORT_4E;
on tile[0]: out port p_ena_f = XS1_PORT_4F;
on tile[0]: port p_dac_bclk = PORT_DAC_BCLK;
on tile[0]: clock clk_i2s = XS1_CLKBLK_1;
on tile[0]: in port p_wclk = PORT_DAC_WCLK;
on tile[0]: out buffered port:32 p_dac_data[4] = {PORT_DAC_DATA0, PORT_DAC_DATA1, PORT_DAC_DATA2, PORT_DAC_DATA3};
on tile[0]: in buffered port:32 p_adc_data = PORT_ADC_DATA;

static void configure_dac(chanend c_powered, chanend c_ready, client i2c_master_if i2c)
{
    int ready;
    int adc_ok;
    c_powered :> ready;
    init_DACMaster(i2c, DAC_MCLK_FS, DAC_USE_PLL);
    adc_ok = init_ADC_slave_384(i2c);
    c_ready <: adc_ok;
}

/* Adjacent pins share a TRS jack. Reg 107 = 0xCC inverts CH3, CH4, CH7 and CH8.
   Slot 0 is TRS1 on DATA0/1 and TRS2 on DATA2/3.
   Slot 1 is TRS4 on DATA0/1 and TRS3 on DATA2/3. */
static void write_i2s_slot(int32_t data01, int32_t data23)
{
    unsigned a = bitrev((unsigned)data01) & 0xFFFFFF;
    unsigned b = bitrev((unsigned)data23) & 0xFFFFFF;

    p_dac_data[0] <: a;
    p_dac_data[1] <: a;
    p_dac_data[2] <: b;
    p_dac_data[3] <: b;
}

/* 24-bit I2S word in a 32-bit slot. The port shifts the first received bit
   into bit 0, so bitrev puts the MSB back in bit 31. */
static int32_t i2s_sample(unsigned raw)
{
    return (int32_t)(bitrev(raw) & 0xFFFFFF00);
}

/* ES9080 is I2S master (reg 77 = 0x10). XMOS is the slave on the four data lines.
   1 kHz on TRS1 and TRS2. S/PDIF and ASRC are not started. */
static void i2s_dac(chanend c_powered, chanend c_ready)
{
    unsigned i;
    int adc_ok;
    unsigned t;
    unsigned n;
    int32_t adc_ch1;
    int32_t adc_ch2;
    const double two_pi = 6.28318530717958647692;
    /* -12 dB. 0 dBFS differential is about 4 Vrms, so this is about 1 Vrms. */
    const double amplitude = 8388607.0 / 4.0;

    printf("Hello World!\n");
    fflush(stdout);

    p_ena_e <: 0;
    p_ena_f <: 0b1000;
    printf("LDO enabled\n");
    fflush(stdout);
    delay_milliseconds(10);
    p_ena_f <: 0b1100;
    p_ena_e <: 0b1000;
    printf("DAC powered on\n");
    fflush(stdout);
    delay_milliseconds(10);

    configure_clock_src(clk_i2s, p_dac_bclk);
    configure_in_port(p_wclk, clk_i2s);
    configure_in_port(p_adc_data, clk_i2s);
    for (i = 0; i < 4; i++) {
        configure_out_port(p_dac_data[i], clk_i2s, 0);
    }
    clearbuf(p_wclk);
    clearbuf(p_adc_data);

    c_powered <: 1;
    c_ready :> adc_ok;

    /* sin() in double is about 27 us on this tile. A 384 kHz slot is 1.3 us,
       so the call cannot sit in the sample loop. One exact period is enough. */
    for (i = 0; i < TONE_SAMPLES; i++) {
        double y = sin(two_pi * (double)i * 1000.0 / (double)FS) * amplitude;
        int q = (int)(y + (y < 0.0 ? -0.5 : 0.5));
        tone[i] = q << 8;
    }

    if (adc_ok)
        printf("1 kHz sin() på TRS1 och TRS2. ADC kanal 1 på TRS3, kanal 2 på TRS4. PGA +30 dB. %d Hz. Väntar på WCLK.\n", FS);
    else
        printf("1 kHz sin() på TRS1 och TRS2. ADC svarade inte, TRS3 och TRS4 tysta. %d Hz. Väntar på WCLK.\n", FS);
    fflush(stdout);

    start_clock(clk_i2s);
    /* Rising WS + 97 BCLK matches lib_i2s (falling edge + 65).
       96 puts the MSB on the WS edge, one BCLK early. */
    p_wclk when pinseq(0) :> void;
    p_wclk when pinseq(1) :> void @ t;
    t += 97;
    for (i = 0; i < 4; i++) {
        asm("setpt res[%0] , %1 " :: "r"(p_dac_data[i]), "r"(t));
    }
    asm("setpt res[%0] , %1 " :: "r"(p_adc_data), "r"(t));

    write_i2s_slot(tone[0], tone[0]);
    write_i2s_slot(0, 0);
    n = 1;
    adc_ch2 = 0;

    while (1) {
        unsigned raw0;
        unsigned raw1;
        p_adc_data :> raw0;
        adc_ch1 = adc_ok ? i2s_sample(raw0) : 0;
        if (n == TONE_SAMPLES)
            n = 0;
        write_i2s_slot(tone[n], tone[n]);
        write_i2s_slot(adc_ch2, adc_ch1);
        p_adc_data :> raw1;
        adc_ch2 = adc_ok ? i2s_sample(raw1) : 0;
        n++;
    }
}

int main(void)
{
    chan c_powered;
    chan c_ready;
    i2c_master_if i2c[1];

    par {
        on tile[1]: p_spdif_mux <: 0b1000;
        on tile[1]: i2c_master(i2c, 1, p_scl, p_sda, 400);
        on tile[1]: configure_dac(c_powered, c_ready, i2c[0]);
        on tile[0]: i2s_dac(c_powered, c_ready);
    }
    return 0;
}
