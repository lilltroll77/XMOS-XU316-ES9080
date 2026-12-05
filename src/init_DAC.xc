/*
 * init_DAC.xc
 *
 *  Created on: 20 feb 2024
 *      Author: users
 */

#include "init_DAC.h"
#include <stdio.h>
#include "no_stdio.h"

void check(i2c_regop_res_t report , uint8_t reg , uint8_t data , int &count);






//Fin = 3.072 MHz , Ni = 1
//Fvco = 98.304 MHz, FBDIV = 16
//Nfb = 2^25 / 98.304 M = 1<<20 = 0x100000
//No = 2;
//Fout = 49.152 MHz



extern void setDACPLLreg7(unsigned char byte[3] , unsigned InDiv , unsigned OutDiv, unsigned load );

static struct i2c_t DACSlave_WriteOnly_reg[]={
        //Initialize into I2S with 4 data lines (8 channel), MCLK = 49.152MHz, DRE enabled, automute enabled
        {192, 0x03}, //Set GPIO1 (MCLK) pad to input mode, Invert CLKHV phase for better DNR
        {193, 0xC3}, //Set PLL Bypass, Remove 10k DVDD shunt to ground, set PLL input to MCLK, enable the PLL clock inputs
        {202, 0x40}, //Set PLL Parameters
};

/* 49.152 MHz oscillator on GPIO1/MCLK, pin 39. PLL bypassed, ESS external-clock order. */
static struct i2c_t DACMaster_MclkDirect_reg[]={
        {202, 0x40},
        {192, 0x03}, // GPIO1 pad input, invert CLKHV
        {193, 0xC3}, // PLL_BYP, MCLK selected, PLL clock input enabled
};

#if 0
/* Earlier DPLL attempt. Not used while MCLK is the 49.152 MHz oscillator. */
#define XTAL 0
#define MCLK 1
#define XIN  2
#define BCK  3

static struct i2c_t DACMaster_WriteOnly_reg[]={
/*0*/   { 202 , 0xC8}, //Set PLL Parameters, do not load PLL FB_DIV
/*1*/   { 192 , 0x03}, //Set GPIO1 (MCLK) pad to input mode, Invert CLKHV phase for better DNR
/*2*/   { 193 , 0b01011001 | (MCLK<<1)}, // PLL REG 2
/*3*/   { 194 , 0x00}, // PLL REG 3
/*4*/   { 195 , 0b01111111}, // PLL REG 4
/*5*/   { 196 , 0x43}, // PLL REG 5
/*6*/   { 197 , 0xAA}, // PLL REG 6 0:7
/*7*/   { 198 , 0xAA}, // PLL REG 6 8:15
/*8*/   { 199 , 0x0A}, // PLL REG 6 16:23
/*9*/   { 200 , 0   }, // POS 9
/*10*/  { 201 , 0   }, // POS 10
/*11*/  { 202 , 0   }, // POS 11
/*12*/  { 203 , 0x30 },
/*13*/  { 195 , 0xFF },
/*14*/  { 194 , 0x05 }
};
#endif

/* 49.152 MHz on GPIO1 converted to 45.1584 MHz (ESS Table 11: Ni=54,
   FBDIV=0x0528F5, No=2). Register 202 is written first, register 194 last.
   The bypass table above stays for the 48 kHz family. */
static struct i2c_t DACMaster_Pll44k1_reg[]={
        {202, 0xC8},
        {192, 0x03}, // GPIO1 pad input, invert CLKHV
        {193, 0x5B}, // PLL on, 1.7 V, PLL input is MCLK, clocks enabled
        {196, 0x43},
        {197, 0xF5}, // FBDIV 0x0528F5, least significant byte first
        {198, 0x28},
        {199, 0x05},
        {200, 0x6D}, // LOAD=1, Ni=54
        {201, 0x08}, // No=2
        {202, 0xC8}, // PDB and LOW_BW, same as the first write
        {203, 0x30},
        {195, 0xFF},
        {194, 0x05}, // AUTO_LOCK_EN and VREF_HOLD
};

#define GAIN 2

enum DAC_e {CLOCK_ENABLE , SYS_MODE_CONFIG , DAC_CONFIG , MASTER_CLOCK_CONFIG};
static struct i2c_t DACSlave_ReadWrite_reg[]={
       {1 , 0xFF},  //Enable Interpolation and modulator clocks for all 8 channels;
       {2 , 0x01},  //Enable the TDM decoder
       {3 , 0   }, //This sets the MCLK/FS rate
       {4 , 0   }, //I2S

       {5 , 0xFF},   //Enable all 8 channels Analog section.
       {6 , 0x1F},  //Set the PNEG charge pump clock frequency to 705.6kHz or 768kHz (depending on MCLK being 22.5792MHz or 24.576MHz)
       {7 , 0xBB},  //Setup automated delay sequence for analog section quietest pop
       {51, 0x80},  //Force a PLL_LOCKL signal from analog since it it bypassed to prevent muting the DAC automatically
       //GPIO Registers
       {62, 0x0E},  //Enable GPIO2/3/4 Inputs

       //TDM/I2S Registers
       {77, 0x00}, //Enable Slave Mode
       {  78 , 0x01}, //Invert Master mode BCK for I2S spec
       {  79 , 0x01}, //Set 2 TDM slots per frame
       {  80 , 0x01}, //Set to I2S format
       {  84 , 0x00}, //TDM_CH1_LINE_SEL = 00 (DATA2), TDM_CH1_SLOT_SEL = 0
       {  85 , 0x01}, //TDM_CH2_LINE_SEL = 00 (DATA2), TDM_CH2_SLOT_SEL = 1
       {  86 , 0x10}, //TDM_CH3_LINE_SEL = 01 (DATA2), TDM_CH3_SLOT_SEL = 0
       {  87 , 0x11}, //TDM_CH4_LINE_SEL = 01 (DATA2), TDM_CH4_SLOT_SEL = 1
       {  88 , 0x20}, //TDM_CH5_LINE_SEL = 02 (DATA2), TDM_CH5_SLOT_SEL = 0
       {  89 , 0x21}, //TDM_CH6_LINE_SEL = 02 (DATA2), TDM_CH6_SLOT_SEL = 1
       {  90 , 0x30}, //TDM_CH7_LINE_SEL = 03 (DATA2), TDM_CH7_SLOT_SEL = 0
       {  91 , 0x31}, //TDM_CH8_LINE_SEL = 03 (DATA2), TDM_CH8_SLOT_SEL = 1
       {  94 , GAIN}, //Volume CH0
       {  95 , GAIN},
       {  96 , GAIN},
       {  97 , GAIN},
       {  98 , GAIN},
       {  99 , GAIN},
       {  101 , GAIN},
       {  102 , GAIN},

       {108 , 0x56}, // FILTER CONFIG Mimimum phase slow roll-off
       {109, 0xE4}, //Set Dither into the IIR filters for best low level linearity

       //Automute Registers
       {119, 0xFF}, //Enable Automute for 8 channels w 0x90 120 0x0F; //Set Automute parameters
       {121, 0xC0}, //Set Automute parameters
       {122, 0x08}, //Set Automute Engage level to -120.4dB
       {124, 0x0A}, //Set Automute Disengage level to -118.4dB

       //NSMOD Registers
       {128, 0xCC}, //Set the NSMOD dither phases for best performance if summing channels together, (NOTE: not strictly needed for 8 channel mode)
       {129, 0x54}, //Set NSMOD dither type
       {131, 0x44}, //Set the Amount of dither into the NSMOD CH1/2 quantizer to best linearity
       {132, 0x44}, //Set the Amount of dither into the NSMOD CH3/4 quantizer to best linearity
       {133, 0x44}, //Set the Amount of dither into the NSMOD CH5/6 quantizer to best linearity
       {134, 0x44}, //Set the Amount of dither into the NSMOD CH7/8 quantizer to best linearity

       //DRE Registers
       {136, 0xFF}, //Set the DRE to turn off the THDR at low volume for power saving, and to swap analog and digital gain at low volume for best DNR
       {139, 0xFF}, //Allow DRE to still trigger is there is a small DC offset in the music. (Some recordings have smal DC offsets in them)
       {140, 0x56}, //Set DRE digital gain of CH1/3/5/7 to 16.37dB to match the Analog attenuate amount when DRE turns on
       {141, 0x1A}, //Set DRE digital gain of CH1/3/5/7 to 16.37dB to match the Analog attenuate amount when DRE turns on
       {142, 0x56}, //Set DRE digital gain of CH2/4/6/8 to 16.37dB to match the Analog attenuate amount when DRE turns on
       {143, 0x1A}, //Set DRE digital gain of CH2/4/6/8 to 16.37dB to match the Analog attenuate amount when DRE turns on

       {144, 0xF1},   //Set   DRE ON theshold to -48dB
       {145, 0x0C},   //Set   DRE ON theshold to -48dB
       {146, 0x84},   //Set   DRE OFF theshold to -28dB
       {147, 0x81},   //Set   DRE OFF theshold to -28dB
       {148, 0x8F},   //Set   DRE decay rate (time it takes   to  automatically engage    DRE if  the        signal drops below the DRE ON threshold



       //Enable Audio
       {92, 0x10}, //Toggle DAC clock Resync to line up all the clocks in the DAC core for best analog performance
       {92, 0x0F}, //Toggle DAC clock Resync to line up all the clocks in the DAC core for best analog performance
       {92, 0x00}, //Toggle DAC clock Resync to line up all the clocks in the DAC core for best analog performance


       {0 , 2}    //Turn on the AMP in 786k MODE (This runs a state machine to gracefully turn on the DAC's
};

static struct i2c_t DACMaster_ReadWrite_reg[]={
        { 1   , 0xFF}, //Enable Interpolation and modulator clocks for all 8 channels
        { 2   , 0x01}, //Enable the TDM decoder
        { 3   , 0   }, //This sets the MCLK/FS rate
        { 4   , 0x7 }, //I2S
        { 5   , 0xFF}, //Enable all 8 channels Analog section.
        { 6   , 0x1F}, //Set the PNEG charge pump clock frequency to 705.6kHz or 768kHz (depending on MCLK being 22.5792MHz or 24.576MHz)
        { 7   , 0xBB}, //Setup automated delay sequence for analog section quietest pop
        { 51  , 0x80}, //Force a PLL_LOCKL signal from analog since it it bypassed to prevent muting the DAC automatically
        //GPIO Registers

       // { 55 , 0xA9}, // Set pin function

        { 62  , 0x0E}, //Enable GPIO2/3/4 Inputs
       // { 64, 0x30}, //Enable GPIO5/6 Outputs
       // { 68, 1} , //PWM1_COUNT
       // { 69, 1} , //PWM_FREQ
       // { 71, 64} , //PWM1_COUNT
       // { 72, 127} , //PWM1_COUNT

        //TDM/I2S Registers
        {  77 , 0x10}, //Enable Master Mode
        {  78 , 0x01}, //Invert Master mode BCK for I2S spec
        {  79 , 0x01}, //Set 2 TDM slots per frame
        {  80 , 0x01}, //Set to I2S format
        {  84 , 0x00}, //TDM_CH1_LINE_SEL = 00 (DATA2), TDM_CH1_SLOT_SEL = 0
        {  85 , 0x01}, //TDM_CH2_LINE_SEL = 00 (DATA2), TDM_CH2_SLOT_SEL = 1
        {  86 , 0x10}, //TDM_CH3_LINE_SEL = 01 (DATA2), TDM_CH3_SLOT_SEL = 0
        {  87 , 0x11}, //TDM_CH4_LINE_SEL = 01 (DATA2), TDM_CH4_SLOT_SEL = 1
        {  88 , 0x20}, //TDM_CH5_LINE_SEL = 02 (DATA2), TDM_CH5_SLOT_SEL = 0
        {  89 , 0x21}, //TDM_CH6_LINE_SEL = 02 (DATA2), TDM_CH6_SLOT_SEL = 1
        {  90 , 0x30}, //TDM_CH7_LINE_SEL = 03 (DATA2), TDM_CH7_SLOT_SEL = 0
        {  91 , 0x31}, //TDM_CH8_LINE_SEL = 03 (DATA2), TDM_CH8_SLOT_SEL = 1
        {  94 , 0}, // Volume 0 dB. 0.5 dB/step, 0 = 0 dB
        {  95 , 0},
        {  96 , 0},
        {  97 , 0},
        {  98 , 0},
        {  99 , 0},
        {  100 , 0},
        {  101 , 0},
        {  102 , 150}, // Volume ramp rate, default 150
        {  105 , 0x10}, // Run volume update


        { 107 , 0xCC}, //Invert CH3/4/7/8. One leg of each adjacent TRS pair.
        { 109 , 0xE4}, //Set Dither into the IIR filters for best low level linearity

        //THD Compensation Registers
    /*    {  111 , 0x68}, //THD C2 Coefficient for CH1/3/5/7
        {  112 , 0x01}, //THD C2 Coefficient for CH1/3/5/7
        {  113 , 0x8D}, //THD C3 Coefficient for CH1/3/5/7
        {  115 , 0x68}, //THD C2 Coefficient for CH2/4/6/8
        {  116 , 0x01}, //THD C2 Coefficient for CH2/4/6/8
        {  117 , 0x8D}, //THD C3 Coefficient for CH2/4/6/8
*/
        //Automute Registers
        {  119 , 0xFF}, //Enable Automute for 8 channels
        {  120 , 0x0F}, //Set Automute parameters
        {  121 , 0xC0}, //Set Automute parameters
        {  122 , 0x08}, //Set Automute Engage level to -120.4dB
        {  124 , 0x0A}, //Set Automute Disengage level to -118.4dB

        //NSMOD Registers
        {  128 , 0xCC}, //Same dither polarity inside each pair, so dither is common-mode on the balanced output
        {  129 , 0x54}, //Set NSMOD dither type
        {  131 , 0x44}, //Set the Amount of dither into the NSMOD CH1/2 quantizer to best linearity
        {  132 , 0x44}, //Set the Amount of dither into the NSMOD CH3/4 quantizer to best linearity
        {  133 , 0x44}, //Set the Amount of dither into the NSMOD CH5/6 quantizer to best linearity
        {  134 , 0x44}, //Set the Amount of dither into the NSMOD CH7/8 quantizer to best linearity

        //DRE Registers
        {  136 , 0xFF}, //Set the DRE to turn off the THDR at low volume for power saving, and to swap analog and digital gain at low volume for best DNR
        {  139 , 0xFF}, //Allow DRE to still trigger if there is a small DC offset in the music.

        //(Some recordings have small DC offsets in them)
        {  140 , 0x56}, //Set DRE digital gain of CH1/3/5/7 to 16.37dB to match the Analog attenuate amount when DRE turns on
        {  141 , 0x1A}, //Set DRE digital gain of CH1/3/5/7 to 16.37dB to match the Analog attenuate amount when DRE turns on
        {  142 , 0x56}, //Set DRE digital gain of CH2/4/6/8 to 16.37dB to match the Analog attenuate amount when DRE turns on
        {  143 , 0x1A}, //Set DRE digital gain of CH2/4/6/8 to 16.37dB to match the Analog attenuate amount when DRE turns on
        {  144 , 0xF1}, //Set DRE ON theshold to -48dB
        {  145 , 0x0C}, //Set DRE ON theshold to -48dB
        {  146 , 0x84}, //Set DRE OFF theshold to -28dB
        {  147 , 0x81}, //Set DRE OFF theshold to -28dB
        {  148 , 0x8F}, //Set DRE decay rate (time it takes to automatically engage DRE if the signal drops below the DRE ON threshold

        //Enable Audio
        {  92 , 0x10}, //Toggle DAC clock Resync to line up all the clocks in the DAC core for best analog performance
        {  92 , 0x0F}, //Toggle DAC clock Resync to line up all the clocks in the DAC core for best analog performance


        {  92 , 0x00}, //Toggle DAC clock Resync to line up all the clocks in the DAC core forbest analog performance

        {  0 , 0x02} // turn on Amps
};

int init_DACSlave(client i2c_master_if i2c_if , enum FS_e fs ){
    int count =0;
    struct i2c_t *DAC;

    for(int i=0 ; i < (sizeof(DACSlave_WriteOnly_reg)/sizeof(struct i2c_t)) ; i++){
        DAC = &DACSlave_WriteOnly_reg[i];
        check(i2c_if.write_reg( 0x98>>1   , DAC->reg , DAC->data) , DAC->reg, DAC->data, count);
    }

    for(int i=0 ; i < (sizeof(DACSlave_ReadWrite_reg)/sizeof(struct i2c_t)) ; i++){
        DAC = &DACSlave_ReadWrite_reg[i];
        check(i2c_if.write_reg( 0x90>>1   , DAC->reg , DAC->data) , DAC->reg, DAC->data, count);
    }
    if(count<0){
        printf(" DAC write failed \n");
        return 0;
    }
    printf("%d DAC reg. written over i2c with success!\n", count);
    return 1;   
    
}

int init_DACMaster(client i2c_master_if i2c_if , enum FS_e fs , int pll_44k1 ){
    //This sets the MCLK/FS rate
    /* Reg 3 is MCLK/fs. Reg 4 is BCK/WS. The same code on both keeps a
       64 BCLK frame. 0x07 is 48 kHz, 0x03 is 96 kHz, 0 is 384 kHz.
       CLIO: the local saw is 125 Hz, 250 Hz and 1 kHz at those three rates.
       At 384 kHz, t+97 still puts the S/PDIF sign bit on the I2S MSB. */
    switch(fs){
    case FS64:
        break;
    case FS128:
        DACMaster_ReadWrite_reg[2].data = 0; //128FS Eg, 49.152MHz/384kHz
        DACMaster_ReadWrite_reg[3].data = 0;
        break;
    case FS256:
        DACMaster_ReadWrite_reg[2].data = 0x01; //256FS Eg, 49.152MHz/192kHz
        DACMaster_ReadWrite_reg[3].data = 0x01;
        break;
    case FS512:
        DACMaster_ReadWrite_reg[2].data = 0x03; //512FS Eg, 49.152MHz/96kHz
        DACMaster_ReadWrite_reg[3].data = 0x03;
        break;
    case FS1024:
        DACMaster_ReadWrite_reg[2].data = 0x07; //1024FS Eg, 49.152MHz/48kHz
        DACMaster_ReadWrite_reg[3].data = 0x07;
        break;
    default:
        printf("Error FS\n");
        break;
    }

    int count =0;
    struct i2c_t *DAC;

    if (pll_44k1) {
        printf("ES9080 PLL: 49.152 MHz to 45.1584 MHz\n");
        for(int i=0 ; i < (sizeof(DACMaster_Pll44k1_reg)/sizeof(struct i2c_t)) ; i++){
            DAC = &DACMaster_Pll44k1_reg[i];
            check(i2c_if.write_reg( 0x98>>1   , DAC->reg , DAC->data) , DAC->reg, DAC->data, count);
        }
    } else {
        for(int i=0 ; i < (sizeof(DACMaster_MclkDirect_reg)/sizeof(struct i2c_t)) ; i++){
            DAC = &DACMaster_MclkDirect_reg[i];
            check(i2c_if.write_reg( 0x98>>1   , DAC->reg , DAC->data) , DAC->reg, DAC->data, count);
        }
    }

    for(int i=0 ; i < (sizeof(DACMaster_ReadWrite_reg)/sizeof(struct i2c_t)) ; i++){
        DAC = &DACMaster_ReadWrite_reg[i];
        check(i2c_if.write_reg( 0x90>>1   , DAC->reg , DAC->data) , DAC->reg, DAC->data, count);
    }


    //check(i2c_if.write_reg8_data16( device_addr   , reg , DAC->data) , reg, count);

    if(count < 0)
        printf(" DAC write failed \n");
    else
        printf("%d DAC reg. written over i2c with success. 0 failed\n", count);

    i2c_regop_res_t result;
    uint8_t data = i2c_if.read_reg(0x90>>1 , 225 , result ) ;
    if(data == 0x67)
        printf("Chip ID read OK!\n");
    else{
         printf("WARNING: Chip ID does not have the expected value: %u\n", data);
    }
    if(data == 0x67 && count >= 0)
        return 1;
    else
        return 0;

}


//extern void write_i2c_reg(unsigned i2c_addr , unsigned addr , unsigned reg);

/*
 * I2S Master
 * Initialize into I2S with 4 data lines (8 channel), MCLK = 49.152MHz, fs = 48kHz, DRE
 * enabled, automute enabled
 */


