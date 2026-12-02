#ifndef INIT_ADC_H_
#define INIT_ADC_H_

#include "i2c.h"

/* ES9826 as I2S slave at 384 kHz, clocked from ACLK.
   Returns 1 when the standard I2C port answers and the writes succeed. */
int init_ADC_slave_384(client i2c_master_if i2c);

#endif
