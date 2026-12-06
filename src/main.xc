#include <platform.h>
#include <stdio.h>
#include "no_stdio.h"
#include <stdlib.h>
#include <stdint.h>
#include <timer.h>
#include <xclib.h>
#include <xs1.h>
#include "init_DAC.h"
#include "init_ADC.h"
#include "audio_fs.h"
#include <spdif.h>
#include "spdif_asrc.h"
#include "spdif_paths.h"
#include <xscope.h>

/* printf then uses the xLINK to the XTAG4. JTAG stdio would halt every
   logical core on the tile, including the I2S port loop. */
void xscope_user_init(void)
{
    xscope_config_io(XSCOPE_IO_BASIC);
    /* Drop a probe sample rather than stall audio_rx, which would stall spdif_rx. */
    xscope_mode_lossy();
}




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

on tile[1]: out port p_spdif_mux = PORT_SPDIF_MUX;
on tile[1]: in port p_spdif_in = PORT_SPDIF_IN;
on tile[1]: clock clk_spdif = XS1_CLKBLK_1;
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

/* 192 kHz frames (pre-bitrev'd 24-bit I2S words). The 384 kHz loop takes one
   every second frame. audio_rx watches rd to see how fast the DAC is consuming. */
#define SSRC_RING 32
#define LINK_TARGET_DEPTH 16
typedef struct {
    unsigned l;
    unsigned r;
} ssrc_frame_t;

typedef struct {
    ssrc_frame_t buf[SSRC_RING];
    unsigned wr;
    unsigned rd;
    int rd_ts;
    unsigned started;
} ssrc_link_t;

static void configure_DAC_ADC(chanend c_status, client i2c_master_if i2c)
{
    int ADC_ok;
    int DAC_ok;

    /* Tile 0 enables the LDO and the DAC, then sends this. I2C before that
       NACKs, and the inrush is what collapsed the USB supply. */
    c_status :> int powered;
    DAC_ok = init_DACMaster(i2c, DAC_MCLK_FS, DAC_USE_PLL);
    ADC_ok = init_ADC_slave_384(i2c);
    c_status <: (ADC_ok && DAC_ok);
}

/* Adjacent pins share a TRS jack. Reg 107 = 0xCC inverts CH3, CH4, CH7 and CH8.
   Slot 0 is TRS1 on DATA0/1 and TRS2 on DATA2/3.
   Slot 1 is TRS4 on DATA0/1 and TRS3 on DATA2/3. */
static inline void write_i2s_slot_raw(unsigned a, unsigned b)
{
    p_dac_data[0] <: a;
    p_dac_data[1] <: a;
    p_dac_data[2] <: b;
    p_dac_data[3] <: b;
}

static inline void write_i2s_slot(int32_t data01, int32_t data23)
{
    unsigned a = bitrev((unsigned)data01) & 0xFFFFFF;
    unsigned b = bitrev((unsigned)data23) & 0xFFFFFF;

    write_i2s_slot_raw(a, b);
}

/* 384 kHz port service. A waiting S/PDIF pair is taken without waiting.
   The port write runs on every iteration, so a late pair repeats the last
   sample instead of stalling the port timer. TRS3 keeps a local 1 kHz saw. */
unsafe static void play(volatile ssrc_link_t * unsafe link)
{
    unsigned phase384 = 0;
    unsigned adc;
    unsigned rd = 0;
    unsigned cur_l = 0;
    unsigned cur_r = 0;
    const unsigned inc384 = 11184811;
    link->started = 1;
    /* Each I2S slot is 32 bits, the ADC sample is the first 24.
       partin(24) returns 8 BCLK before the slot ends, which is when
       the following port write has to be posted. partin(8) then
       throws away the padding so the next slot stays aligned.
       A 192 kHz frame is taken every second 384 kHz frame.
       Nothing else belongs in this loop: those 8 BCLK are the whole budget. */

    /* First 192 kHz pair (two 384 kHz frames) peels off the initial missing
       partin(8) so the main loop has zero startup or hold-parity branches. */
    write_i2s_slot_raw(cur_l, cur_r);
    adc = partin(p_adc_data, 24) << 8;
    write_i2s_slot(adc, (int32_t)phase384);
    partin(p_adc_data, 8);
    partin(p_adc_data, 24);
    phase384 += inc384;

    write_i2s_slot_raw(cur_l, cur_r);
    partin(p_adc_data, 8);
    adc = partin(p_adc_data, 24) << 8;
    write_i2s_slot(adc, (int32_t)phase384);
    partin(p_adc_data, 8);
    partin(p_adc_data, 24);
    phase384 += inc384;

    while (1) {
        /* Even 384 kHz frame: take one pre-bitrev'd 192 kHz frame. */
        if (rd != link->wr) {
            unsigned i = rd & (SSRC_RING - 1);
            int t_now;
            asm volatile("gettime %0" : "=r"(t_now));
            cur_l = link->buf[i].l;
            cur_r = link->buf[i].r;
            link->rd_ts = t_now;
            rd++;
            link->rd = rd;
        }
        write_i2s_slot_raw(cur_l, cur_r);
        partin(p_adc_data, 8);
        adc = partin(p_adc_data, 24) << 8;
        write_i2s_slot(adc, (int32_t)phase384);
        partin(p_adc_data, 8);
        partin(p_adc_data, 24);
        phase384 += inc384;

        /* Odd 384 kHz frame: hold the same 192 kHz frame. */
        write_i2s_slot_raw(cur_l, cur_r);
        partin(p_adc_data, 8);
        adc = partin(p_adc_data, 24) << 8;
        write_i2s_slot(adc, (int32_t)phase384);
        partin(p_adc_data, 8);
        partin(p_adc_data, 24);
        phase384 += inc384;
    }
}

/* ES9080 is I2S master at 384 kHz. S/PDIF is 48 kHz and is not waited on.
   DCF is not started. */
unsafe static void i2s_dac(chanend c_status, volatile ssrc_link_t * unsafe link)
{
    unsigned i;
    int adc_ok;
    unsigned t;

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

    c_status <: 1;
    c_status :> adc_ok;
    if(!adc_ok){
        printf("DAC or ADC did not answer correctly. Exiting...\n");
        fflush(stdout);
        exit(1);
    }
        
    start_clock(clk_i2s);
    printf("\n");
    printf("============================================================\n");
    printf("AUDIO START: S/PDIF 48 kHz ASRC to 192 kHz locked to the DAC. DAC running at %u Hz.\n", FS);
    printf("============================================================\n");
    fflush(stdout);

    /* Rising WS + 97 BCLK. One less puts the sign bit early and the
       positive crest is read as a negative sample. */
    p_wclk when pinseq(0) :> void;
    p_wclk when pinseq(1) :> void @ t;
    {
        unsigned sample_t = t + 97;
        #pragma loop unroll
        for (i = 0; i < 4; i++) {
            asm("setpt res[%0] , %1 " :: "r"(p_dac_data[i]), "r"(sample_t));
        }
        asm("setpt res[%0] , %1 " :: "r"(p_adc_data), "r"(sample_t));
    }
    play(link);
}

unsafe void audio_rx(streaming chanend c_audio, volatile ssrc_link_t * unsafe link)
{
    //unsigned counter = 0;
    //unsigned count_zeros = 0;
    unsigned pairs = 0;
    unsigned primed = 0;
    unsigned wr = 0;
    int prev_ts = 0;
    int32_t left = 0;
    timer spdif_time;

    spdif_asrc_init();

    while (1) {
        int32_t sample;
        size_t index;
        select {
        case spdif_rx_sample(c_audio, sample, index): {
            /* The select already took the word off the channel. Read the
               100 MHz timer before anything else, so xscope cannot move it. */
            int ts_in;
            spdif_time :> ts_in;
            /* index 0 is left (preamble X or Z), index 1 is right (Y).
               spdif_rx_sample moves the 24-bit audio to bits 31:8. */
            if (index == 0) {
                left = sample;
            } else {
                unsigned n = 0;
                unsigned i;
                int ts_dac = ts_in;
                if (!link->started) {
                    break;
                }
                //xscope_int(SPDIF_LEFT, (unsigned)left);
                //xscope_int(SPDIF_RIGHT, (unsigned)sample);
                /* Refill link BEFORE spdif_asrc_input() so link always holds
                   LINK_TARGET_DEPTH (16 samples = 83 us) when asrc_process()
                   runs (~26 us), preventing play() underruns. */
                if (primed) {
                    unsigned rd_now = link->rd;
                    ts_dac = link->rd_ts;
                    unsigned depth = wr - rd_now;
                    unsigned space = (SSRC_RING - 1) - depth;
                    if (depth < LINK_TARGET_DEPTH)
                        n = LINK_TARGET_DEPTH - depth;
                    if (n > space)
                        n = space;
                } else if (pairs >= 4) {
                    n = LINK_TARGET_DEPTH;
                }
                if (n > 0) {
                    int origin;
                    int dt;
                    unsigned step_q15;
                    unsigned acc_q15 = 0;
                    if (!primed) {
                        dt = 521 * (int)n;
                        origin = ts_in - dt;
                        primed = 1;
                        prev_ts = ts_in;
                    } else {
                        dt = ts_dac - prev_ts;
                        if (dt < (int)n || dt > (int)n * 2000) {
                            dt = 521 * (int)n;
                            origin = ts_dac - dt;
                        } else {
                            origin = prev_ts;
                        }
                        prev_ts = ts_dac;
                    }
                    /* Single division per S/PDIF pair (Q15: dt <= 62000 fits easily). */
                    step_q15 = ((unsigned)dt << 15) / n;
                    for (i = 0; i < n; i++) {
                        int32_t out_l;
                        int32_t out_r;
                        unsigned slot = wr & (SSRC_RING - 1);
                        int ts;
                        acc_q15 += step_q15;
                        ts = origin + (int)(acc_q15 >> 15);
                        spdif_asrc_output(out_l, out_r, ts);
                        link->buf[slot].l = bitrev((unsigned)out_l) & 0xFFFFFF;
                        link->buf[slot].r = bitrev((unsigned)out_r) & 0xFFFFFF;
                        wr++;
                    }
                    link->wr = wr;
                }
                spdif_asrc_input(left, sample, ts_in);
                pairs++;
                /*
                if (left == 0 && sample == 0)
                    count_zeros++;
                else
                    count_zeros = 0;
                counter++;
                if (counter == 480000) { // 10 s of 48 kHz pairs 
                    printf("10 s S/PDIF 48 kHz. %u zero pairs. left=0x%08x right=0x%08x\n",
                           count_zeros, (unsigned)left, (unsigned)sample);
                    fflush(stdout);
                    counter = 0;
                    count_zeros = 0;
                }
                */
            }
            break;
        }
        }
    }
}

int main(void)
{
   
    chan c_status;
    //streaming chan c_spdif_rx;
    //streaming chan c_spdif_frames;
    streaming chan c_audio;
    i2c_master_if i2c[1];

    par {
        on tile[0]: unsafe{
            ssrc_link_t link = { {{0, 0}}, 0, 0, 0, 0 };
            volatile ssrc_link_t * unsafe ptr = &link;
                par {
                //spdif_collect(c_spdif_frames);
                //spdif_bypass(c_audio);
                audio_rx(c_audio, ptr);
                i2s_dac(c_status, ptr);
            }
        }
        on tile[1]: {
            p_spdif_mux <: 0b1000; //select S/PDIF input
            par {
                i2c_master(i2c, 1, p_scl, p_sda, 400); 
                configure_DAC_ADC(c_status, i2c[0]); //configure DAC and ADC over I2C
                spdif_rx(c_audio, p_spdif_in, clk_spdif, 48000);
                //spdif_forward(c_spdif_rx, c_spdif_frames);

            }
        }
    }

    return 0;
}
