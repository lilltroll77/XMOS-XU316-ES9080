/*
 * set_PLLreg.c
 *
 *  Created on: 25 feb 2024
 *      Author: users
 */

struct PLLreg7_t{
    unsigned PLL_FB_DIV_LOAD:   1;
    unsigned PLL_CLOCK_IN_DIV:  9;
    unsigned PLL_CLOCK_OUT_DIV: 9;
    unsigned PLL_LOW_BW:        1;
    unsigned RESERVED:          2;
    unsigned PLL_REG_PDB_1V2:   1;
    unsigned PLL_REG_PDB_HV:    1;
};

//#pragma pack(1)
struct ADC_REG200_t{
    unsigned PLL_FB_DIV_LOAD    :1;
    unsigned PLL_CLK_IN_DIV     :9;
    unsigned PLL_CLK_OUT_DIV    :4;
    unsigned RESERVED           :8;
    unsigned PLL_REG_PDB        :2;
};

void setDACPLLreg7(unsigned char* byte , unsigned InDiv , unsigned OutDiv , unsigned load){

    struct PLLreg7_t* reg = (struct PLLreg7_t*) byte ;
    reg->PLL_REG_PDB_HV  = 1;
    reg->PLL_REG_PDB_1V2 = 1;
    reg->RESERVED = 0;
    reg->PLL_LOW_BW      = 1;
    reg->PLL_CLOCK_OUT_DIV = OutDiv;
    reg->PLL_CLOCK_IN_DIV  = InDiv;
    reg->PLL_FB_DIV_LOAD = load;

}

void setADC_REG200(unsigned char *byte , unsigned ClkInDiv , unsigned ClkOutDiv){
    struct ADC_REG200_t* reg = (struct ADC_REG200_t*) byte;
    reg->PLL_REG_PDB = 0b11;
    reg->RESERVED = 1;
    reg->PLL_CLK_OUT_DIV = ClkOutDiv-1;
    reg->PLL_CLK_IN_DIV = ClkInDiv-1;
    reg->PLL_FB_DIV_LOAD = 1;

}
