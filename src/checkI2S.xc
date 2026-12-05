/*
 * checkI2S.xc
 *
 *  Created on: 16 mar 2024
 *      Author: users
 */
#include "i2c.h"
#include <stdio.h>
#include "no_stdio.h"

void check(i2c_regop_res_t report , uint8_t reg , uint8_t data , int &count){
    if(report!= I2C_REGOP_SUCCESS){
        printf("ERROR writing to reg %u\n", reg);
        count=-1;
    }
    else{
        printf("OK writing to reg %u : 0x%02x\n", reg, data);
    }
    if(count>=0)
        count++;
    fflush(stdout);
}
