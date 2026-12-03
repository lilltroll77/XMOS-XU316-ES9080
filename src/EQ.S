/*
 * EQasm.S
 *
 *  Created on: 4 feb 2024
 *      Author: users
 */

#define FUNCTION_NAME EQ

#define CH_COEF 0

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
#define ACTIVE 11

#define MAX_EQSECTIONS 32
#define NSTACKWORDS (MAX_EQSECTIONS*12)


// Control tokens
#define CT_END 0x1

#define CH_IN	 r0
#define CH_OUT	 r1
#define BANKS    r2
#define SHIFTreg r3
#define MASKreg  r4
#define BANK	 r5
#define LO 		r10
#define HI 		r11

#define SHIFT 30
#define BSHIFT 6


.text
.issue_mode dual
.globl FUNCTION_NAME;
.type FUNCTION_NAME,@function
.align 4
.cc_top FUNCTION_NAME.function , FUNCTION_NAME

FUNCTION_NAME:
	dualentsp NSTACKWORDS
	ldc   SHIFTreg, SHIFT
	mkmsk MASKreg , SHIFTreg
	ldaw dp , sp[0] //backup sp at dp
	stw r2  , dp[CH_COEF]
	ldaw sp , dp[2]

	{vclrdr  ; ldc r9 , 32}
	ldc r10 , (NSTACKWORDS/8)
	ldaw r11 , dp[2]
CLR_MEM:
	{vstr r11[0] 		;	 sub r10 , r10 , 1}
    {bt r10 , CLR_MEM   ; 	 add r11 , r11 , r9}

CLR_EVENT_VECTOR:
	clre
    ldap r11,   UpdateCoef
    setv res[r2], r11
    eeu  res[r2]


	ldc BANKS, 1
	mov BANK , BANKS
	mov r10 , BANKS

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
    ldaw sp , dp[2]

	// Three slave transactions before the first sample. Events stay off
	// until SETSTATUSREG, so this cannot be overtaken by UpdateCoef.
	// Each transaction is one SOS. The last word sets BANKS.
	ldc r6, 3
LoadInitCoef:
	ldw r9, dp[CH_COEF]
	{chkct res[r9], CT_END ; ldc r8, 48}
	{outct res[r9], CT_END ; ldaw r7, dp[2]}
	in r10, res[r9]
	mul r10, r10, r8
	{in r11, res[r9] ; add r10, r10, r7}
	{stw r11, r10[B0] ; in r11, res[r9]}
	{stw r11, r10[B1] ; in r11, res[r9]}
	{stw r11, r10[B2] ; in r11, res[r9]}
	{stw r11, r10[A1] ; in r11, res[r9]}
	{stw r11, r10[A2] ; in BANKS, res[r9]}
	{chkct res[r9], CT_END ; mov BANK, BANKS}
	outct res[r9], CT_END
	sub r6, r6, 1
	bt r6, LoadInitCoef

SETSTATUSREG:
    {setsr 0x1 ;  }  //Check if an event is waiting
SampleEvenIn:
	{in   r6 , res[CH_IN] 		;  ldw LO , sp[REM] }
//Switch X1 with X2 and Y1 with Y2 for all load but not for store
SampleEvenLoop:
	{ldw r7  , sp[B0] 		    ;  ldc HI , 0 } //Load B0 ; HI=0
	maccs HI, LO , r7 , r6  	//B0*X0
	ldd  r8 , r9 , sp[B1X1]   	//Load  B1X1
	stw  r6 , sp[X1]
	ldd  r6 , r7 , sp[B2X2]   	//Load  B2X2

	maccs HI, LO , r7 , r8      //B1*X2
	maccs HI, LO , r6 , r9      //B2*X1

	ldd r8 , r9 , sp[A1Y1]  	//A1Y1
	ldd r6 , r7 , sp[A2Y2]  	//A2Y2

	maccs HI, LO , r8 , r7      //A1*Y2
	maccs HI, LO , r6 , r9      //A2*Y1

    lextract r6 , HI , LO , SHIFTreg, 32
    {stw r6 , sp[Y1] 	 		; and LO , LO , MASKreg }
	{stw LO , sp[REM]			; sub BANK , BANK , 1	}
	{bt BANK , SampleEvenLoop   ; ldaw sp , sp[12] }
	{ldaw sp , dp[2]            ; mov BANK , BANKS}
	 out res[CH_OUT] , r6

SampleOddIn:
	{in   r6 , res[CH_IN] 		;  ldw LO , sp[REM] }
//Switch X1 with X2 and Y1 with Y2 for all store but not for load
SampleOddLoop:
	{ldw r7  , sp[B0] 		    ;  ldc HI , 0 } //Load F1B0 ; AND G1 Sample2
	maccs HI, LO , r7 , r6  	//B0*X0

	ldd  r8 , r9 , sp[B2X2]   	//Load B2X2
	stw  r6 , sp[X2]			//Overwrite X2
	ldd  r6 , r7 , sp[B1X1]   	//Load B1X1

	maccs HI, LO , r8 , r9     //B1*X1
	maccs HI, LO , r6 , r7     //B2*X2

	ldd r8 , r9 , sp[A1Y1]  	//A1Y1
	ldd r6 , r7 , sp[A2Y2]  	//A2Y2

	maccs HI, LO , r8 , r9     //A1*Y1
	maccs HI, LO , r6 , r7     //A2*Y2

    lextract r6 , HI , LO , SHIFTreg , 32
    {stw r6 , sp[Y2] 	 		; and LO , LO , MASKreg }
	{stw LO , sp[REM]			; sub BANK , BANK ,1	}
	{bt BANK , SampleOddLoop    ; ldaw sp , sp[12] }
	{ldaw sp , dp[2]            ; mov BANK , BANKS }
	{bu SETSTATUSREG 			; out res[CH_OUT] , r6 }


UpdateCoef:
	  ldw r9 , dp[CH_COEF]
	  {chkct res[r9], CT_END ; ldc r8 , 48}
      {outct res[r9], CT_END ; ldaw r7 , dp[2]}
	  in r10 , res[r9]
	  mul r10 , r10 , r8
	{  in r11 , res[r9] ; add r10 , r10 , r7};
	{ stw r11 , r10[B0] ; in r11 , res[r9]}
	{ stw r11 , r10[B1] ; in r11 , res[r9]}
	{ stw r11 , r10[B2] ; in r11 , res[r9]}
	{ stw r11 , r10[A1] ; in r11 , res[r9]}
	{ stw r11 , r10[A2] ; in BANKS , res[r9]}
	{ chkct res[r9], CT_END ; mov BANK , BANKS}
	  outct res[r9], CT_END
	{  bu SampleEvenIn	;  clrsr 0x1 }



	.cc_bottom FUNCTION_NAME.function;
.set FUNCTION_NAME.nstackwords,NSTACKWORDS;  	.global FUNCTION_NAME.nstackwords;
.set FUNCTION_NAME.maxcores,1;               	.global FUNCTION_NAME.maxcores;
.set FUNCTION_NAME.maxtimers,0;                 .global FUNCTION_NAME.maxtimers;
.set FUNCTION_NAME.maxchanends,0;               .global FUNCTION_NAME.maxchanends;
.L_size_end:
.size FUNCTION_NAME, .L_size_end - FUNCTION_NAME


