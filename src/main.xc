#include <platform.h>
#include <stdio.h>
#include <stdint.h>
#include <timer.h>
#include <xclib.h>
#include <xs1.h>
#include "init_DAC.h"
#include "init_ADC.h"
#include "audio_fs.h"
#include "eq.h"
#include "DCF.h"
#include "filters.h"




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
   ADC channel 1 goes through three notch SOS and out on every TRS.
   S/PDIF and ASRC are not started. */
static void i2s_dac(chanend c_powered, chanend c_ready, chanend c_coef_ready,
                    streaming chanend c_eq_in, streaming chanend c_eq_out)
{
    unsigned i;
    int adc_ok;
    unsigned t;
    int32_t adc_ch1;
    int32_t filtered;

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

    if (adc_ok)
        printf("Notch 25, 50 and 75 Hz, Q=30, three SOS on TRS1, TRS2, TRS3 and TRS4. ADC channel 1 in. PGA +30 dB. %d Hz. Waiting for WCLK.\n", FS);
    else
        printf("Notch silent. ADC did not answer. %d Hz. Waiting for WCLK.\n", FS);
    fflush(stdout);

    /* EQ has stored all three sections before the ports run. */
    c_coef_ready :> int ready_coef;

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

    write_i2s_slot(0, 0);
    write_i2s_slot(0, 0);

    while (1) {
        unsigned raw0;
        unsigned raw1;
        p_adc_data :> raw0;
        adc_ch1 = adc_ok ? i2s_sample(raw0) : 0;
        c_eq_in <: adc_ch1;
        c_eq_out :> filtered;
        write_i2s_slot(filtered, filtered);
        write_i2s_slot(filtered, filtered);
        p_adc_data :> raw1;
    }
}

/* RBJ notches. Bandwidth between the -3 dB points is about fc/Q.
   Q=30 keeps 25, 50 and 75 Hz apart at 384 kHz. */
#define NOTCH_Q 30.0

static void send_notches(chanend c_coef, chanend c_coef_ready)
{
    EQ_section_t section;
    struct SOS_t coef;
    const double fc[3] = {25.0, 50.0, 75.0};
    unsigned i;
    timer t;
    unsigned now;

    section.type = Notch;
    section.Q = NOTCH_Q;
    section.Gain = 0.0;
    for (i = 0; i < 3; i++) {
        section.Fc = fc[i];
        calcFilt(section, FS, coef);
        sendCoef(c_coef, i, 3, coef);
    }
    c_coef_ready <: 1;

    /* Stay paused so the coef chanend is not closed under EQ. */
    while (1) {
        t :> now;
        t when timerafter(now + 100000000) :> now;
    }
}

int main(void)
{
    chan c_powered;
    chan c_ready;
    chan c_coef;
    chan c_coef_ready;
    streaming chan c_eq_in;
    streaming chan c_eq_out;
    i2c_master_if i2c[1];

    
    par {   

        on tile[0]:
            par{
                EQ(c_eq_in, c_eq_out, c_coef);
                i2s_dac(c_powered, c_ready, c_coef_ready, c_eq_in, c_eq_out);
                }
        on tile[1]:{
            //Initialise
            p_spdif_mux <: 0b1000;
            
            //Loop
            par{
                i2c_master(i2c, 1, p_scl, p_sda, 400);
                configure_dac(c_powered, c_ready, i2c[0]);
                send_notches(c_coef, c_coef_ready);
                }
        }
        
    }
    return 0;
}
