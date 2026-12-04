/*
 * EQasm.S
 *
 *  Created on: 4 feb 2024
 *      Author: users
 */

#define FUNCTION_NAME Dcf

#define PortTime 	0
#define CH_I2S 		1
#define CH_AUDIO 	2
#define CH_COEF 	3
#define ADC_P		4
#define GAIN   		5
#define G_OUT 		6
#define T0	  		7
#define T1	  		8

#define OFFSET 10

#define B0X0 0
#define X0   0
#define B0   1

#define B1X1 1
#define X1   2
#define B1   3

#define B2X2 2
#define X2   4
#define B2   5

#define A1Y1 3
#define A1   6
#define Y1   7

#define A2Y2 4
#define A2   8
#define Y2   9

#define REM  10
#define _ 11

#define MAX_EQSECTIONS 32
#define NSTACKWORDS (OFFSET + MAX_EQSECTIONS*12)


// Control tokens
#define CT_END 0x1

#define FBANKS   r0
#define GBANKS	 r1
#define BANK_F   r2
#define SHIFTreg r3
#define MASKreg  r4
#define BANK_G	 r5
#define LO 		r10
#define HI 		r11

#define SHIFT 30
#define BSHIFT 6

//void Dcf(	streaming chanend c_I2S , =r0
//			streaming chanend c_Audio , =r1
//			chanend c_N, =r2
//			in buffered port:32 p , =r3
//			unsigned t );

.text
.issue_mode dual
.globl FUNCTION_NAME;
.type FUNCTION_NAME,@function
.align 4
.cc_top FUNCTION_NAME.function , FUNCTION_NAME

FUNCTION_NAME:
	ldw  r4 , sp[1]  // fetch 4:rd argument
	dualentsp NSTACKWORDS
	stw  r4 ,  sp[PortTime]
	ldaw dp , sp[0] //backup sp at dp
	stw r0  , dp[CH_I2S]
	stw r1  , dp[CH_AUDIO]
	stw r2  , dp[CH_COEF]
	stw r3  , dp[ADC_P]
	ldw r11 , cp[_GAIN]
	stw r11 , dp[GAIN]
	ldc r11 , 97
	add r11 , r4 , r11
	setpt res[r3] , r11
	ldc   SHIFTreg, SHIFT
	mkmsk MASKreg , SHIFTreg

	{vclrdr  ; ldc r9 , 32}
	ldc r10 , ((MAX_EQSECTIONS*3)/2)
	ldaw r11 , dp[OFFSET]
CLR_MEM:
	{vstr r11[0] 		;	 sub r10 , r10 , 1}
	{bt r10 , CLR_MEM   ; 	 add r11 , r11 , r9}

	ldw r2 , dp[CH_COEF]
CLR_EVENT_VECTOR:
	clre
	ldap r11,   UpdateCoef
	setv res[r2], r11
	eeu  res[r2]

	ldc FBANKS, 3
	mov BANK_F , FBANKS
	ldc GBANKS, 16
	mov BANK_G, GBANKS
	add r10 , FBANKS, GBANKS
	ldaw sp , dp[OFFSET]

SET_SOS0:
	ldw r11, cp[_B0]
	stw r11 , sp[B0]
	ldw r11, cp[_B1]
	stw r11 , sp[B1]
	ldw r11, cp[_B2]
	stw r11 , sp[B2]
	ldw r11, cp[_A1]
	stw r11 , sp[A1]
	ldw r11, cp[_A2]
	stw r11 , sp[A2]
	ldaw sp , sp[12]
	sub r10 , r10 , 1
	bt r10 , SET_SOS0
	ldaw sp , dp[OFFSET]

SETSTATUSREG:
	{setsr 0x1 ; }
SampleEvenInCurrent:
	ldaw sp , dp[OFFSET]
	mov BANK_G , GBANKS
	mov BANK_F , FBANKS
	ldw r11 , dp[ADC_P]
	in  r6 , res[r11]
	bitrev r6 , r6
	mkmsk r7 , 24
	shl r7 , r7 , 8
	and r6 , r6 , r7

//Switch X1 with X2 and Y1 with Y2 for all load but not for store
SampleEvenLoop_G:
	ldw LO , sp[REM]
	{ldw r7  , sp[B0] 		    ;  ldc HI , 0 } //Load B0 ; HI=0
	maccs HI, LO , r7 , r6  	//B0*X0
	ldd  r8 , r9 , sp[B1X1] 	//Load  B1X1
	stw  r6 , sp[X1]			//Overwrite X1, In value can be fetched at dp[X1 + OFFSET]
	ldd  r6 , r7 , sp[B2X2]   	//Load  B2X2

	maccs HI, LO , r7 , r8      //B1*X2
	maccs HI, LO , r6 , r9      //B2*X1

	ldd r8 , r9 , sp[A1Y1]  	//A1Y1
	ldd r6 , r7 , sp[A2Y2]  	//A2Y2

	maccs HI, LO , r8 , r7      //A1*Y2
	maccs HI, LO , r6 , r9      //A2*Y1

    lextract r6 , HI , LO , SHIFTreg, 32
    {stw r6 , sp[Y1] 	 		; and LO , LO , MASKreg } // Can be fetched at dp[Y1 + OFFSET]
	{stw LO , sp[REM]			; sub BANK_G , BANK_G , 1	}
	{bt BANK_G , SampleEvenLoop_G ; ldaw sp , sp[12] }
	{ldw   r11, dp[CH_AUDIO]  	; mov BANK_G , GBANKS }
	{stw r6 , dp[G_OUT]			; gettime r6 }
	 stw r6 , dp[T0]


SampleEvenInAudio:
	// F input is X(n) - k*I(n). k is Q30. I(n) is the current just stored in X1.
	{in   r6 , res[r11] 		; ldw r7 , dp[X1 + OFFSET] }
	{ldc HI , 0					; ldw r8 , dp[GAIN]}
	ldc LO , 0
	maccs HI, LO , r7 , r8
	lextract r7 , HI , LO , SHIFTreg, 32
	sub r6 , r6 , r7

//Switch X1 with X2 and Y1 with Y2 for all load but not for store
SampleEvenLoop_F:
	ldw LO , sp[REM]
	{ldw r7  , sp[B0] 		    ;  ldc HI , 0 } //Load B0 ; HI=0
	maccs HI, LO , r7 , r6  	//B0*X0

	ldd  r8 , r9 , sp[B1X1]   	//Load  B1X1
	stw  r6 , sp[X1]			//Overwrite X1 Can be fetched at dp[X1 + OFFSET]
	ldd  r6 , r7 , sp[B2X2]   	//Load  B2X2

	maccs HI, LO , r8 , r7      //B1*X2
	maccs HI, LO , r6 , r9      //B2*X1

	ldd r8 , r9 , sp[A1Y1]  	//A1Y1
	ldd r6 , r7 , sp[A2Y2]  	//A2Y2

	maccs HI, LO , r8 , r7      //A1*Y2
	maccs HI, LO , r6 , r9      //A2*Y1

    lextract r6 , HI , LO , SHIFTreg, 32
    {stw r6 , sp[Y1] 	 		; and LO , LO , MASKreg } // Can be fetched at dp[Y1 + OFFSET]
	{stw LO , sp[REM]			; sub BANK_F , BANK_F , 1	}
	{bt BANK_F , SampleEvenLoop_F ; ldaw sp , sp[12] }
	{ldw r9 , dp[G_OUT]   		; mov BANK_F , FBANKS }
	{add r6 , r6 , r9			; ldw r11 , dp[CH_I2S]}
	{out res[r11] , r6			; ldaw sp , dp[OFFSET] }
	ldw r8 , dp[ADC_P]
	in  r8 , res[r8]

SampleOddInCurrent:
	ldw r11 , dp[ADC_P]
	in  r6 , res[r11]
	bitrev r6 , r6
	mkmsk r7 , 24
	shl r7 , r7 , 8
	and r6 , r6 , r7
SampleOddLoop_G:
//Switch X1 with X2 and Y1 with Y2 for all store but not for load
	ldw LO , sp[REM]
	{ldw r7  , sp[B0] 		    ;  ldc HI , 0 } //Load F1B0 ; AND G1 Sample2
	maccs HI, LO , r7 , r6  	//B0*X0

	ldd  r8 , r9 , sp[B2X2]   	//Load B2X2
	stw  r6 , sp[X2]			//Overwrite X2, Can be fetched at dp[X2 + OFFSET]
	ldd  r6 , r7 , sp[B1X1]   	//Load B1X1

	maccs HI, LO , r6 , r7     //B1*X1
	maccs HI, LO , r8 , r9     //B2*X2

	ldd r8 , r9 , sp[A1Y1]  	//A1Y1
	ldd r6 , r7 , sp[A2Y2]  	//A2Y2

	maccs HI, LO , r8 , r9     //A1*Y1
	maccs HI, LO , r6 , r7     //A2*Y2

    lextract r6 , HI , LO , SHIFTreg , 32
    {stw r6 , sp[Y2] 	 		; and LO , LO , MASKreg } // Can be fetched at dp[Y2 + OFFSET]
	{stw LO , sp[REM]			; sub BANK_G , BANK_G , 1	}
	{bt BANK_G , SampleOddLoop_G ; ldaw sp , sp[12] }
	{ldw   r11, dp[CH_AUDIO]  	; mov BANK_G , GBANKS   }
	{stw r6 , dp[G_OUT]			; gettime r6 }
	 stw r6 , dp[T1]

SampleOddInAudio:
	// F input is X(n) - k*I(n). I(n) is the current just stored in X2.
	{in   r6 , res[r11] 		; ldw r7 , dp[X2 + OFFSET] }
	{ldc HI , 0					; ldw r8 , dp[GAIN]}
	ldc LO , 0
	maccs HI, LO , r7 , r8
	lextract r7 , HI , LO , SHIFTreg, 32
	sub r6 , r6 , r7

SampleOddLoop_F:
	ldw LO , sp[REM]
	{ldw r7  , sp[B0] 		    ;  ldc HI , 0 } //Load B0 ; HI=0
	maccs HI, LO , r7 , r6  	//B0*X0
	ldd  r8 , r9 , sp[B2X2]   	//Load  B2X2
	stw  r6 , sp[X2]			//OVerwrite X2 Can be fetched at dp[X2 + OFFSET]
	ldd  r6 , r7 , sp[B1X1]   	//Load  B1X1

	maccs HI, LO , r6 , r7      //B1*X1
	maccs HI, LO , r8 , r9      //B2*X2

	ldd r8 , r9 , sp[A1Y1]  	//A1Y1
	ldd r6 , r7 , sp[A2Y2]  	//A2Y2

	maccs HI, LO , r6 , r7      //A1*Y2
	maccs HI, LO , r8 , r9      //A2*Y1

    lextract r6 , HI , LO , SHIFTreg, 32

    {stw r6 , sp[Y2] 	 		; and LO , LO , MASKreg } // Can be fetched at dp[Y1 + OFFSET]
	{stw LO , sp[REM]			; sub BANK_F , BANK_F , 1	}
	{bt BANK_F , SampleOddLoop_F; ldaw sp , sp[12] }
	{ldw r9 , dp[G_OUT]         ; mov BANK_F , FBANKS }
	{add r6 , r6 , r9			; ldw r11 , dp[CH_I2S]}
	{out res[r11] , r6			; ldaw sp , dp[OFFSET] }
	ldw r8 , dp[ADC_P]
	in  r8 , res[r8]
	bu SETSTATUSREG


UpdateCoef:
	{ ldw r9 , dp[CH_COEF]  ; clrsr 0x1 }
	{ chkct res[r9], CT_END ; ldc r8 , 48}
    { outct res[r9], CT_END ; ldaw r7 , dp[OFFSET]}
	{ in  r10 , res[r9]      }
	  mul r10 , r10 , r8
	{ in r8 , res[r9]  ; add r10 , r10 , r7};
	{ stw r8 , r10[B0] ; in r8 , res[r9]}
	{ stw r8 , r10[B1] ; in r8 , res[r9]}
	{ stw r8 , r10[B2] ; in r8 , res[r9]}
	{ stw r8 , r10[A1] ; in r8 , res[r9]}
	{ stw r8 , r10[A2] ; in GBANKS , res[r9]}
	{ in FBANKS , res[r9] ;   mov BANK_G , GBANKS }
	{ chkct res[r9], CT_END ; mov BANK_F , FBANKS }
	  outct res[r9], CT_END
	  bu SampleEvenInCurrent


	.cc_bottom FUNCTION_NAME.function;
.set FUNCTION_NAME.nstackwords,NSTACKWORDS;  	.global FUNCTION_NAME.nstackwords;
.set FUNCTION_NAME.maxcores,1;               	.global FUNCTION_NAME.maxcores;
.set FUNCTION_NAME.maxtimers,1;                 .global FUNCTION_NAME.maxtimers;
.set FUNCTION_NAME.maxchanends,0;               .global FUNCTION_NAME.maxchanends;
.L_size_end:
.size FUNCTION_NAME, .L_size_end - FUNCTION_NAME


