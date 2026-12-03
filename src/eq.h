#ifndef EQ_H_
#define EQ_H_

/* Residual biquad cascade. Loads three sections on c_coef before
   the first sample, then streams audio. */
void EQ(streaming chanend c_in, streaming chanend c_out, chanend c_coef);

#endif
