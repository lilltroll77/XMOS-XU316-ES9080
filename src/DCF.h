/*
 * EQ.h
 *
 *  Created on: 8 feb 2024
 *      Author: users
 */
#ifndef DCF_H_
#define DCF_H_

extern const int _GAIN;

void Dcf(streaming chanend c_I2S,
         streaming chanend c_Audio,
         chanend c_N,
         in buffered port:32 p,
         unsigned t);
#endif /* DCF_H_ */

