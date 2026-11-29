#include <platform.h>
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <timer.h>
#include <xclib.h>
#include <xs1.h>
#include <spdif.h>
#include "init_DAC.h"

/* Balanserad utnivå i dBV. Giltiga heltal: -120 till 12.
   0 ger 1 Vrms differentiellt (0 dBV), inte 0 V.
   0 dBFS differentiellt är 4 Vrms. */
#define BALANCED_DBV 0

/* gain_q31_from_dbv är Q31. 0 dBV ger 2^29. */
int gain_q31_from_dbv(int dbv);
int millivolts_from_dbv(int dbv);

/* Uncomment to capture raw pin data instead of the S/PDIF receiver and I2S output. */
// #define SPDIF_LOGIC_ANALYZER

on tile[1]: out port p_spdif_mux = PORT_SPDIF_MUX;
on tile[1]: clock clk_spdif = XS1_CLKBLK_1;

#ifdef SPDIF_LOGIC_ANALYZER

on tile[1]: in buffered port:32 p_spdif_raw = PORT_SPDIF_IN;

/* 200 KiB of packed pin samples. Reference clock is 100 MHz, divide 0. */
#define CAPTURE_BYTES (200 * 1024)
#define CAPTURE_WORDS (CAPTURE_BYTES / 4)

static uint32_t spdif_raw[CAPTURE_WORDS];

static void capture_spdif_pin(void)
{
    unsigned i;

    stop_clock(clk_spdif);
    configure_clock_ref(clk_spdif, 0);
    configure_in_port(p_spdif_raw, clk_spdif);
    start_clock(clk_spdif);

    for (i = 0; i < CAPTURE_WORDS; i++) {
        p_spdif_raw :> spdif_raw[i];
    }

    stop_clock(clk_spdif);

    printf("LOGIC_BEGIN words=%u sample_hz=100000000 lsb=oldest\n", CAPTURE_WORDS);
    fflush(stdout);
    for (i = 0; i < CAPTURE_WORDS; i += 8) {
        printf("%08x %08x %08x %08x %08x %08x %08x %08x\n",
               spdif_raw[i], spdif_raw[i + 1], spdif_raw[i + 2], spdif_raw[i + 3],
               spdif_raw[i + 4], spdif_raw[i + 5], spdif_raw[i + 6], spdif_raw[i + 7]);
        if ((i & 511) == 0) {
            fflush(stdout);
        }
    }
    printf("LOGIC_END\n");
    fflush(stdout);
}

#else

on tile[1]: in port p_spdif_rx = PORT_SPDIF_IN;
on tile[1]: port p_scl = PORT_SCL;
on tile[1]: port p_sda = PORT_SDA;

/* Same power and I2S pins as Test_Board. 4E/4F turn on the LDO and the DAC. */
on tile[0]: out port p_ena_e = XS1_PORT_4E;
on tile[0]: out port p_ena_f = XS1_PORT_4F;
on tile[0]: port p_dac_bclk = PORT_DAC_BCLK;
on tile[0]: clock clk_i2s = XS1_CLKBLK_1;
on tile[0]: in port p_wclk = PORT_DAC_WCLK;
on tile[0]: out buffered port:32 p_dac_data[4] = {PORT_DAC_DATA0, PORT_DAC_DATA1, PORT_DAC_DATA2, PORT_DAC_DATA3};

/* 48 kHz, 0 dBFS, 24-bit left-aligned. One table period is 1/2/3/4 kHz.
   Balanced level is set with macs against a Q31 gain. 0 dBV is exactly 1/4. */
static const int sine_1k[48] = {
    0, 280302848, 555809536, 821806336, 1073741568, 1307304960,
    1518500096, 1703713024, 1859775232, 1984015872, 2074309632, 2129111296,
    2147483392, 2129111296, 2074309632, 1984015872, 1859775232, 1703713024,
    1518500096, 1307304960, 1073741568, 821806336, 555809536, 280302848,
    0, -280302848, -555809536, -821806336, -1073741568, -1307304960,
    -1518500096, -1703713024, -1859775232, -1984015872, -2074309632, -2129111296,
    -2147483392, -2129111296, -2074309632, -1984015872, -1859775232, -1703713024,
    -1518500096, -1307304960, -1073741824, -821806336, -555809536, -280302848
};

static const int sine_2k[48] = {
    0, 555809536, 1073741568, 1518500096, 1859775232, 2074309632,
    2147483392, 2074309632, 1859775232, 1518500096, 1073741568, 555809536,
    0, -555809536, -1073741568, -1518500096, -1859775232, -2074309632,
    -2147483392, -2074309632, -1859775232, -1518500096, -1073741824, -555809536,
    0, 555809536, 1073741824, 1518500096, 1859775232, 2074309632,
    2147483392, 2074309632, 1859775232, 1518500096, 1073741568, 555809536,
    0, -555809536, -1073741568, -1518500096, -1859775232, -2074309632,
    -2147483392, -2074309632, -1859775232, -1518500096, -1073741824, -555809536
};

static const int sine_3k[48] = {
    0, 821806336, 1518500096, 1984015872, 2147483392, 1984015872,
    1518500096, 821806336, 0, -821806336, -1518500096, -1984015872,
    -2147483392, -1984015872, -1518500096, -821806336, 0, 821806336,
    1518500096, 1984015872, 2147483392, 1984015872, 1518500096, 821806336,
    0, -821806336, -1518500096, -1984015872, -2147483392, -1984015872,
    -1518500096, -821806336, 0, 821806336, 1518500096, 1984015872,
    2147483392, 1984015872, 1518500096, 821806336, 0, -821806336,
    -1518500096, -1984015872, -2147483392, -1984015872, -1518500096, -821806336
};

static const int sine_4k[48] = {
    0, 1073741568, 1859775232, 2147483392, 1859775232, 1073741568,
    0, -1073741568, -1859775232, -2147483392, -1859775232, -1073741824,
    0, 1073741824, 1859775232, 2147483392, 1859775232, 1073741568,
    0, -1073741568, -1859775232, -2147483392, -1859775232, -1073741824,
    0, 1073741824, 1859775232, 2147483392, 1859775232, 1073741824,
    0, -1073741568, -1859775232, -2147483392, -1859775232, -1073741824,
    0, 1073741568, 1859775232, 2147483392, 1859775232, 1073741824,
    0, -1073741568, -1859775232, -2147483392, -1859775232, -1073741824
};

/* (sample * gain) >> 31. gain is Q31. macs is the signed 32x32 MACCS.
   lextract keeps bits 31..62: high word, low word, position 31, width 32.
   Inline asm, so Debug -O0 does not first store the 64-bit product. */
static int scale_sample(int sample, int gain)
{
    signed hi;
    unsigned lo;
    int scaled;

    {hi, lo} = macs(sample, gain, 0, 0);
    asm("lextract %0, %1, %2, %3, 32"
        : "=r"(scaled)
        : "r"(hi), "r"(lo), "r"(31));
    return scaled;
}

/* One sample per TRS jack, in jack order 1..4. */
static void SignalGen(streaming chanend c_audio)
{
    const int gain = gain_q31_from_dbv(BALANCED_DBV);
    unsigned n = 0;

    while (1) {
        c_audio <: scale_sample(sine_1k[n], gain);
        c_audio <: scale_sample(sine_2k[n], gain);
        c_audio <: scale_sample(sine_3k[n], gain);
        c_audio <: scale_sample(sine_4k[n], gain);
        n++;
        if (n == 48) {
            n = 0;
        }
    }
}

#if 0
/* Called from the commented S/PDIF tasks in main(). */
static void forward_spdif(streaming chanend c_rx, streaming chanend c_i2s)
{
    int32_t sample;
    size_t index;
    int32_t pending_left;
    int have_left = 0;

    while (1) {
        select {
            case spdif_rx_sample(c_rx, sample, index):
                if (index == 0) {
                    pending_left = sample;
                    have_left = 1;
                } else if (have_left) {
                    c_i2s <: pending_left;
                    c_i2s <: sample;
                    have_left = 0;
                }
                break;
        }
    }
}
#endif

static void configure_dac(chanend c_powered, chanend c_ready, client i2c_master_if i2c)
{
    int ready;
    c_powered :> ready;
    init_DACMaster(i2c, FS1024);
    c_ready <: 1;
}

/* Adjacent pins share a TRS jack. Reg 107 = 0xCC inverts CH3, CH4, CH7 and CH8.
   Slot 0 is CH1, CH3, CH5, CH7. Slot 1 is CH2, CH4, CH6, CH8. */
static void write_i2s_pairs(int32_t trs1, int32_t trs2, int32_t trs3, int32_t trs4)
{
    unsigned t1 = bitrev((unsigned)trs1) & 0xFFFFFF;
    unsigned t2 = bitrev((unsigned)trs2) & 0xFFFFFF;
    unsigned t3 = bitrev((unsigned)trs3) & 0xFFFFFF;
    unsigned t4 = bitrev((unsigned)trs4) & 0xFFFFFF;

    p_dac_data[0] <: t1;
    p_dac_data[1] <: t1;
    p_dac_data[2] <: t2;
    p_dac_data[3] <: t2;
    p_dac_data[0] <: t4;
    p_dac_data[1] <: t4;
    p_dac_data[2] <: t3;
    p_dac_data[3] <: t3;
}

/* ES9080 is I2S master (reg 77 = 0x10). XMOS is the slave on the four data lines. */
static void i2s_dac(streaming chanend c_audio, chanend c_powered, chanend c_ready)
{
    unsigned i;
    int ready;
    unsigned t;
    int32_t pair1;
    int32_t pair2;
    int32_t pair3;
    int32_t pair4;
    int level_mv;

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
    for (i = 0; i < 4; i++) {
        configure_out_port(p_dac_data[i], clk_i2s, 0);
    }
    clearbuf(p_wclk);

    c_powered <: 1;
    c_ready :> ready;

    level_mv = millivolts_from_dbv(BALANCED_DBV);
    printf("TRS1 1 kHz, TRS2 2 kHz, TRS3 3 kHz, TRS4 4 kHz. %d dBV, %d.%03d Vrms balanserat. Väntar på WCLK.\n",
           BALANCED_DBV, level_mv / 1000, level_mv % 1000);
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

    while (1) {
        c_audio :> pair1;
        c_audio :> pair2;
        c_audio :> pair3;
        c_audio :> pair4;
        write_i2s_pairs(pair1, pair2, pair3, pair4);
    }
}

#endif /* SPDIF_LOGIC_ANALYZER */

int main(void)
{
#ifdef SPDIF_LOGIC_ANALYZER
    par {
        on tile[1]: {
            p_spdif_mux <: 0b1000;
            capture_spdif_pin();
        }
    }
#else
    // streaming chan c_spdif;
    streaming chan c_audio;
    chan c_powered;
    chan c_ready;
    i2c_master_if i2c[1];
    par {
        // on tile[1]: {
        //     p_spdif_mux <: 0b1000;
        //     spdif_rx(c_spdif, p_spdif_rx, clk_spdif, 48000);
        // }
        // on tile[1]: forward_spdif(c_spdif, c_audio);
        on tile[0]: SignalGen(c_audio);
        on tile[1]: i2c_master(i2c, 1, p_scl, p_sda, 400);
        on tile[1]: configure_dac(c_powered, c_ready, i2c[0]);
        on tile[0]: i2s_dac(c_audio, c_powered, c_ready);
    }
#endif
    return 0;
}
