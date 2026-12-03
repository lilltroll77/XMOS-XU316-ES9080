/*
 * filters.h
 *
 *  Created on: Aug 22, 2012
 *      Author: mikael
 */

#ifndef FILTERS_H_
#define FILTERS_H_


#define DEFAULT_FC 1000
#define DEFAULT_Q 0.5
#define DEFAULT_GAIN 0
#define DEFAULT_MASTERGAIN 1
#define DEFAULT_FILTERTYPE LP1
#define FASTEST_FC_STEP 1.05
#define FASTEST_Q_STEP 1.05
#define FASTEST_GAIN_STEP 0.2

enum coef_e{LEFT , RIGHT , CENTER , SUB };
enum FilterType{LP1, LP2 , HP1 , HP2 , LowShelf , HighShelf , PeakingEQ , Notch , AllPass , BandPass , Mute};

typedef struct{
        enum FilterType type;
        float Fc;
        float Q;
        float Gain;
}EQ_section_t;


struct SOS_t{
    int A[2];
    int B[3];
};

void calcFilt(EQ_section_t &EQ, unsigned fs , struct SOS_t &coef);
void sendCoef(chanend c , unsigned bank, unsigned banks  , struct SOS_t &coef);
#endif /* FILTERS_H_ */
