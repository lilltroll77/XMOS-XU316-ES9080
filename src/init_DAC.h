/*
 * init_DAC.h
 *
 *  Created on: 20 feb 2024
 *      Author: users
 */


#ifndef INIT_DAC_H_
#define INIT_DAC_H_

#include "i2c.h"

struct i2c_t{
    const uint8_t reg;
    uint8_t data;
};

/*
struct SYSTEM_CONFIG_t{
    unsigned char SOFT_RESET :1;
    unsigned char ENA_2X_MODE:1;
    unsigned char CH_78_SEL  :2;
    unsigned char CH_56_SEL  :1;
    unsigned char CH_34_SEL  :1;
    unsigned char AMP_MODE_REG:1;
    unsigned char reserved :1;
  };


struct systemConfig_t{
    const char i2c_addr = 0x90;
    const char Address = 0;
    struct SYSTEM_CONFIG_t Register;
};

*/


enum FS_e{FS64, FS128 , FS256 , FS512 , FS1024};


void init_DACMaster(client i2c_master_if i2c_if , enum FS_e fs , int pll_44k1 );
void init_DACSlave( client i2c_master_if i2c_if , enum FS_e fs );

#endif /* INIT_DAC_H_ */
