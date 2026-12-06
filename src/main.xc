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
#include "DCF.h"
#include "filters.h"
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

/* 192 kHz frames: l is raw Q31 for Dcf(), r is pre-bitrev'd 24-bit I2S for TRS2.
   The 384 kHz loop takes one every second frame. audio_rx watches rd to track DAC rate. */
#define SSRC_RING 32
#define LINK_TARGET_DEPTH 16
typedef struct {
    int32_t l;
    unsigned r;
} ssrc_frame_t;

typedef struct {
    ssrc_frame_t buf[SSRC_RING];
    unsigned wr;
    unsigned rd;
    int rd_ts;
    unsigned started;
} ssrc_link_t;

[[combinable]]
static void configure_DAC_ADC(chanend c_status, client i2c_master_if i2c)
{
    /* Tile 0 enables the LDO and the DAC, then sends this. I2C before that
       NACKs, and the inrush is what collapsed the USB supply. */
    while (1) {
        select {
        case c_status :> int powered:
            {
                int DAC_ok = init_DACMaster(i2c, DAC_MCLK_FS, DAC_USE_PLL);
                int ADC_ok = init_ADC_slave_384(i2c);
                c_status <: (ADC_ok && DAC_ok);
            }
            break;
        }
    }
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

/* 384 kHz closed-loop I2S port service paired with DCF_fast.S.
   Dcf() owns p_adc_data and runs U_OUT = F(X - k*I_OUT) + G(I_OUT) at 384 kHz
   (~0.74 us hot path for G=16, F=3). Slot 0 drives TRS1=U_OUT, TRS2=S/PDIF R;
   Slot 1 drives TRS4/TRS3 silent (0) to avoid analog crosstalk into CLIO. */
unsafe static void play(volatile ssrc_link_t * unsafe link,
                        streaming chanend c_dcf_audio,
                        streaming chanend c_dcf_i2s)
{
    unsigned rd = 0;
    int32_t cur_l = 0;
    unsigned cur_r = 0;
    int32_t u_out;

    link->started = 1;

    /* Pre-fill Frame 0 (Slot 0 + Slot 1) on the DAC ports starting at t + 97.
       The second write blocks until t + 97 when Slot 0 enters the shift reg,
       leaving 32 BCLKs (1.30 us) before Dcf's first ADC Slot 0 arrives at t + 129. */
    write_i2s_slot_raw(0, 0);
    write_i2s_slot_raw(0, 0);

    while (1) {
        /* Even 384 kHz frame: pop one 192 kHz sample from ASRC link. */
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
        c_dcf_audio <: cur_l;
        c_dcf_i2s :> u_out;
        write_i2s_slot_raw(bitrev((unsigned)u_out) & 0xFFFFFF, cur_r);
        write_i2s_slot_raw(0, 0);

        /* Odd 384 kHz frame: hold the same 192 kHz X(n), run DCF at full 384 kHz. */
        c_dcf_audio <: cur_l;
        c_dcf_i2s :> u_out;
        write_i2s_slot_raw(bitrev((unsigned)u_out) & 0xFFFFFF, cur_r);
        write_i2s_slot_raw(0, 0);
    }
}

/* ES9080 is I2S master at 384 kHz. DCF_fast.S runs closed-loop at 384 kHz on its
   own logical core reading ES9826 ADC directly from p_adc_data. */
unsafe static void i2s_dac(chanend c_status, chanend c_dcf_coef,
                           volatile ssrc_link_t * unsafe link)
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
    printf("AUDIO START: S/PDIF 48 kHz ASRC -> 192 kHz -> DCF_fast (G=16, F=3) @ %u Hz.\n", FS);
    printf("============================================================\n");
    fflush(stdout);

    /* Lock both DAC and ADC ports to rising WS + 97 BCLK with empty buffers.
       Dcf() applies t + 97 to p_adc_data internally. */
    p_wclk when pinseq(0) :> void;
    p_wclk when pinseq(1) :> void @ t;
    clearbuf(p_adc_data);
    {
        unsigned sample_t = t + 97;
        #pragma loop unroll
        for (i = 0; i < 4; i++) {
            clearbuf(p_dac_data[i]);
            asm("setpt res[%0] , %1 " :: "r"(p_dac_data[i]), "r"(sample_t));
        }
    }
    {
        streaming chan c_dcf_audio;
        streaming chan c_dcf_i2s;
        par {
            Dcf(c_dcf_i2s, c_dcf_audio, c_dcf_coef, p_adc_data, t);
            play(link, c_dcf_audio, c_dcf_i2s);
        }
    }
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
                        link->buf[slot].l = out_l;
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

/* 8-word runtime update protocol for DCF_fast.S:
   bank 0..31 = SOS section (0..gbanks-1 = G, gbanks..gbanks+fbanks-1 = F)
   bank >= 32 = update feedback gain k (Q30) in word 1 */
void send_dcf_coef(chanend c_coef, unsigned bank,
                   int32_t b0, int32_t b1, int32_t b2,
                   int32_t a1, int32_t a2,
                   unsigned gbanks, unsigned fbanks)
{
    master {
        c_coef <: bank;
        c_coef <: b0;
        c_coef <: b1;
        c_coef <: b2;
        c_coef <: a1;
        c_coef <: a2;
        c_coef <: gbanks;
        c_coef <: fbanks;
    }
}

[[combinable]]
static void dcf_init_coefs(chanend c_dcf_coef)
{
    timer tmr;
    unsigned next_t;

    tmr :> next_t;
    next_t += 100000000;

    /* Keep chanend open so Dcf's UpdateCoef event never sees a closed channel.
       Runtime updates use send_dcf_coef(c_dcf_coef, bank, b0, b1, b2, a1, a2, gbanks, fbanks). */
    while (1) {
        select {
        case tmr when timerafter(next_t) :> next_t:
            next_t += 100000000;
            break;
        }
    }
}

int main(void)
{
    chan c_status;
    chan c_dcf_coef;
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
                i2s_dac(c_status, c_dcf_coef, ptr);
            }
        }
        on tile[1]: {
            p_spdif_mux <: 0b1000; //select S/PDIF input
            par {
                spdif_rx(c_audio, p_spdif_in, clk_spdif, 48000);
                [[distribute]] i2c_master(i2c, 1, p_scl, p_sda, 400);
                [[combine]] par {
                    configure_DAC_ADC(c_status, i2c[0]); //configure DAC and ADC over I2C
                    dcf_init_coefs(c_dcf_coef);
                }
            }
        }
    }

    return 0;
}
