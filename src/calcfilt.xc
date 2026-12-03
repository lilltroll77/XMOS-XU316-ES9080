/*
 * calcfilt.xc
 *
 *  Created on: 7 okt 2013
 *      Author: Mikael
 */

#include <math.h>
#include "filters.h"
#include <print.h>


void sendCoef(chanend c , unsigned bank , unsigned banks , struct SOS_t &coef){
        master{
            c<: bank;//
            c<: coef.B[0];
            c<: coef.B[1];
            c<: coef.B[2];
            c<: coef.A[0];
            c<: coef.A[1];
            c<: banks;//
        }
}

double norm(double a,double b,double c){
	double max;
	max = fabs(a);
	if(fabs(b)>max)
		max=fabs(b);
	if(fabs(c)>max)
		max=fabs(c);
	return max;
}

//#define PRINTOUT

void calcFilt(EQ_section_t &EQ, unsigned fs , struct SOS_t &coef){
	/*Calculate parametric EQ coef
    %f0 is the filter frequency
    %Q is the Q value
    %GaindB is the gain in dB
    %fs is the sampling frequency
    %Filtertype is one of
    % 1 LPF (Lowpass Filter)
    % 2 HPF (High pass filter)
    % 3 BPFs (Band pass filter constant skirt gain, peak gain = Q)
    % 4 BPFp (constant 0 dB peak gain)
    % 5 notch
    % 6 APF AllPass filter
    % 7 peakingEQ
    % 8 lowShelf
    % 9 highSelf*/



	double SCALE=(double)(1<<30);
	double w0;
	//Disable the filter with H=1 of f is out of bound
    if( (EQ.Fc < 10.0) || (EQ.Fc > fs *(20000.0/44100.0))  ){
        coef.B[0]=1<<30;
        coef.B[1]=0;
        coef.B[2]=0;
        coef.A[0]=0;
        coef.A[1]=0;
        return;
    }
    w0 = (2.0*M_PI) * (double)EQ.Fc/ (double)fs;
    double cos_w0 = cos(w0);
    double alpha=sin(w0)/(2.0*(double)EQ.Q);
    double A = pow(10.0,((double)EQ.Gain/40.0));
    double sqA;
    double Gain=pow(10.0,((double)EQ.Gain/20.0));
    double p; //prewarp factor
    double b0, b1, b2 ,a0 ,a1 ,a2;
    switch(EQ.type){
        case LP1:
            p = tan(0.5*w0);
            a0 = 1;
            a1 = (p-1)/(p+1);
            a2 = 0;
            b0 = Gain*p/(p+1);
            b1 = b0;
            b2 = 0;
            break;
        case LP2:
    		b0 = Gain *  (1 - cos_w0)/2;
            b1 =  2.0*b0;
            b2 =  b0;
            a0 =   1 + alpha;
            a1 =  -2.0*cos_w0;
            a2 =   1 - alpha;
            break;
        case HP1:
             p = tan(0.5*w0);
             a0 = 1;
             a1 = (p-1)/(p+1);
             a2 = 0;
             b0 = Gain*(a0-a1)*0.5;
             b1 = -b0;
             b2 = 0;
             break;
        case HP2:
            b0 = Gain * (1 + cos_w0)*0.5;
            b1 = -2.0*b0;
            b2 = b0;
            a0 =   1.0 + alpha;
            a1 =  -2.0*cos_w0;
            a2 =   1.0 - alpha;
            break;
    /*case BPFs :
            b0 =   sin(w0)/2 ;
            b1 =   0 ;
            b2 =  -b0;
            a0 =   1 + alpha;
            a1 =  -2*cos_w0;
            a2 =   1 - alpha;
            break;*/
    case BandPass:
            b0 = Gain *  alpha;
            b1 =   0;
            b2 = Gain * -alpha;
            a0 =   1.0 + alpha;
            a1 =  -2.0*cos_w0;
            a2 =   1.0 - alpha;
            break;
     case Notch:
            b0 =   1.0;
            b1 =  -2.0*cos_w0;
            b2 =   1.0;
            a0 =   1.0 + alpha;
            a1 =  -2.0*cos_w0;
            a2 =   1.0 - alpha;
            break;
     case AllPass:
            b0 =   1.0 - alpha;
            b1 =  -2.0*cos_w0;
            b2 =   1.0 + alpha;
            a0 =   1.0 + alpha;
            a1 =  -2.0*cos_w0;
            a2 =   1.0 - alpha;
            break;
     case PeakingEQ:
            b0 =   1.0 + alpha*A;
            b1 =  -2.0*cos_w0;
            b2 =   1.0 - alpha*A;
            a0 =   1.0 + alpha/A;
            a1 =  -2.0*cos_w0;
            a2 =   1.0 - alpha/A;
            break;
      case LowShelf:
            sqA=sqrt(A);
    	    b0 =    A*( (A+1) - (A-1)*cos_w0 + 2.0*sqA*alpha );
            b1 =2.0*A*( (A-1) - (A+1)*cos_w0                   );
            b2 =    A*( (A+1) - (A-1)*cos_w0 - 2.0*sqA*alpha );
            a0 =        (A+1) + (A-1)*cos_w0 + 2.0*sqA*alpha;
            a1 = -2.0*( (A-1) + (A+1)*cos_w0                   );
            a2 =        (A+1) + (A-1)*cos_w0 - 2.0*sqA*alpha;
      break;
      case HighShelf:
    	    sqA=sqrt(A);
    	  	b0 =     A*((A+1) + (A-1)*cos_w0 + 2.0*sqA*alpha );
            b1 =-2.0*A*((A-1) + (A+1)*cos_w0                   );
            b2 =     A*((A+1) + (A-1)*cos_w0 - 2.0*sqA*alpha );
            a0 =        (A+1) - (A-1)*cos_w0 + 2.0*sqA*alpha;
            a1 =  2.0*( (A-1) - (A+1)*cos_w0                   );
            a2 =        (A+1) - (A-1)*cos_w0 - 2.0*sqA*alpha;
      break;
      case Mute:
          coef.B[0]=0.0;
          coef.B[1]=0.0;
          coef.B[2]=0.0;
          coef.A[0]=0.0;
          coef.A[1]=0.0;
     return;
    }
    //double max = norm(b0 ,b1 , b2);
    //double range = SCALE/max;


    coef.A[0]=(int) round(SCALE* -a1/a0);
    coef.A[1]=(int) round(SCALE* -a2/a0);
    coef.B[0]=(int) round(SCALE*  b0/a0);
    coef.B[1]=(int) round(SCALE*  b1/a0);
    coef.B[2]=(int) round(SCALE*  b2/a0);
#ifdef PRINTOUT
    printintln(coef.B[0]);
    printintln(coef.B[1]);
    printintln(coef.B[2]);
    printintln(coef.A[0]);
    printintln(coef.A[1]);
#endif

}
