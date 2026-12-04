/*
 * EQ_fast.S
 *
 * Low-latency XS3 implementation of EQ(c_in, c_out, c_coef).
 * Precomputes the state-dependent partial sum S_k = B1*x1 + B2*x2 + A1*y1 + A2*y2 + REM
 * for each biquad section OUTSIDE the in->out critical path, and caches sections in
 * registers for BANKS <= 3 (with a 6-slot/section precomputed loop for BANKS = 4..32).
 *
 * Note on XMOS XS3 ldd/std operand order (little-endian 64-bit pairs):
 *   ldd hi, lo, sp[u]  ==>  lo <- mem[sp + 8*u], hi <- mem[sp + 8*u + 4]
 *   std hi, lo, sp[u]  ==>  mem[sp + 8*u] <- lo, mem[sp + 8*u + 4] <- hi
 *
 * Bit-exact 64-bit Q30.1 + per-section 30-bit truncation residual error feedback.
 */

#define FUNCTION_NAME EQ

// Header slots at dp[0..3] (keeps dp[4] 8-byte aligned)
#define CH_COEF_SLOT 0
#define CH_IN_SLOT   1
#define BANKS_SLOT   2
#define SEC_BASE     4

// Per-section 12-word (48-byte, 8-byte aligned) layout relative to sp:
// Double-word indices (for ldd/std: first reg = odd word, second reg = even word):
#define S_PAIR 0    // word 0: S_LO (or tmp LO_k), word 1: S_HI (or tmp x_k)
#define B1X1   1    // word 2: X1 (2nd reg),       word 3: B1 (1st reg)
#define B2X2   2    // word 4: X2 (2nd reg),       word 5: B2 (1st reg)
#define A1Y1   3    // word 6: A1 (2nd reg),       word 7: Y1 (1st reg)
#define A2Y2   4    // word 8: A2 (2nd reg),       word 9: Y2 (1st reg)
#define B0REM  5    // word 10: B0 (2nd reg),      word 11: REM (1st reg)

// Word offsets within a section:
#define S_LO   0
#define S_HI   1
#define X1     2
#define B1     3
#define X2     4
#define B2     5
#define A1     6
#define Y1     7
#define A2     8
#define Y2     9
#define B0     10
#define REM    11

#define MAX_EQSECTIONS 32
// 4 header words + 32*12 section words + 2 extra words (sec[32].word1 for y_{31}, even aligned)
#define NSTACKWORDS (4 + MAX_EQSECTIONS*12 + 2)

// Control tokens
#define CT_END 0x1

// Persistent registers across hot/cold paths
#define CH_OUT   r1
#define SHIFTreg r3

#define SHIFT 30

.text
.issue_mode dual
.globl FUNCTION_NAME
.type FUNCTION_NAME,@function
.align 4
.cc_top FUNCTION_NAME.function , FUNCTION_NAME

FUNCTION_NAME:
    dualentsp NSTACKWORDS
    { ldc SHIFTreg, SHIFT      ; ldaw dp, sp[0] }
    { stw r2, dp[CH_COEF_SLOT] ; nop }
    { stw r0, dp[CH_IN_SLOT]   ; nop }

    // Zero all 32 sections (384 words = 48 * 8-word vectors) starting at dp[4]
    { vclrdr                   ; ldc r9, 32 }
    { ldc r10, (MAX_EQSECTIONS*12/8) ; ldaw r11, dp[SEC_BASE] }
CLR_MEM:
    { vstr r11[0]              ; sub r10, r10, 1 }
    { bt r10, CLR_MEM          ; add r11, r11, r9 }

    // Configure UpdateCoef event on c_coef (stays disabled until setsr 0x1)
    clre
    ldap r11, UpdateCoef
    setv res[r2], r11
    eeu  res[r2]

    // Seed section 0 from cp[_B0.._A2] (keeps link compatibility with eq_seed.xc)
    ldaw sp, dp[SEC_BASE]
    ldw r11, cp[_B0]
    stw r11, sp[B0]
    ldw r11, cp[_B1]
    stw r11, sp[B1]
    ldw r11, cp[_B2]
    stw r11, sp[B2]
    ldw r11, cp[_A1]
    stw r11, sp[A1]
    ldw r11, cp[_A2]
    stw r11, sp[A2]
    ldc r11, 1
    stw r11, dp[BANKS_SLOT]

    // Three slave transactions before the first sample (events are off).
    ldc r6, 3
LoadInitCoef:
    ldw r9, dp[CH_COEF_SLOT]
    { chkct res[r9], CT_END    ; ldc r8, 48 }
    { outct res[r9], CT_END    ; ldaw r7, dp[SEC_BASE] }
    in r10, res[r9]
    mul r10, r10, r8
    { in r11, res[r9]          ; add r10, r10, r7 }
    { stw r11, r10[B0]         ; in r11, res[r9] }
    { stw r11, r10[B1]         ; in r11, res[r9] }
    { stw r11, r10[B2]         ; in r11, res[r9] }
    { stw r11, r10[A1]         ; in r11, res[r9] }
    { stw r11, r10[A2]         ; in r2, res[r9] }
    { chkct res[r9], CT_END    ; stw r2, dp[BANKS_SLOT] }
    { outct res[r9], CT_END    ; sub r6, r6, 1 }
    bt r6, LoadInitCoef
    bu RecomputeAll

// ============================================================================
// Hot paths: in -> out critical sections
// ============================================================================

// --- BANKS == 3: 7 issue slots = 35 core clocks (hardware lower bound) ---
.align 16
Enter3:
    { setsr 0x1                ; nop }
Sample3_In:
    { in r6, res[r0]           ; ldw r0, sp[34] }      // t=0:  r6=x0, r0=B0[2]
    maccs r4, r5, r2, r6                               // t=+1: acc0 = S0 + B0[0]*x0
    lextract r4, r4, r5, SHIFTreg, 32                  // t=+2: r4=y0, r5=LO0, r6=x0
    maccs r8, r9, r7, r4                               // t=+3: acc1 = S1 + B0[1]*y0
    lextract r8, r8, r9, SHIFTreg, 32                  // t=+4: r8=y1, r9=LO1
    maccs r11, r10, r0, r8                             // t=+5: acc2 = S2 + B0[2]*y1
    lextract r2, r11, r10, SHIFTreg, 32                // t=+6: r2=y2, r10=LO2
    { out res[CH_OUT], r2      ; stw r6, sp[1] }       // t=+7: OUT y2! Save x0 -> sec0.S_HI
    { clrsr 0x1                ; stw r5, sp[0] }       // disable events, save LO0 -> sec0.S_LO
    std r4, r9, sp[6]                                  // save y0 -> sec1[1], LO1 -> sec1[0]
    { stw r8, sp[25]           ; mkmsk r4, SHIFTreg }  // save y1 -> sec2[1], r4=MASK
    { stw r10, sp[24]          ; ldc r5, 3 }           // save LO2 -> sec2[0], r5=3
    { stw r2, sp[37]           ; nop }                 // save y2 -> sec3[1]
    bu PostUpdateLoop

// --- BANKS == 2: 5 issue slots = 25 core clocks ---
.align 16
Enter2:
    { setsr 0x1                ; nop }
Sample2_In:
    { in r6, res[r0]           ; nop }                 // t=0:  r6=x0
    maccs r4, r5, r2, r6                               // t=+1: acc0
    lextract r4, r4, r5, SHIFTreg, 32                  // t=+2: r4=y0, r5=LO0
    maccs r8, r9, r7, r4                               // t=+3: acc1
    lextract r2, r8, r9, SHIFTreg, 32                  // t=+4: r2=y1, r9=LO1
    { out res[CH_OUT], r2      ; stw r6, sp[1] }       // t=+5: OUT y1! Save x0 -> sec0[1]
    { clrsr 0x1                ; stw r5, sp[0] }       // save LO0 -> sec0[0]
    std r4, r9, sp[6]                                  // save y0 -> sec1[1], LO1 -> sec1[0]
    { stw r2, sp[25]           ; mkmsk r4, SHIFTreg }  // save y1 -> sec2[1], r4=MASK
    { ldc r5, 2                ; nop }
    bu PostUpdateLoop

// --- BANKS == 1: 3 issue slots = 15 core clocks ---
.align 16
Enter1:
    { setsr 0x1                ; nop }
Sample1_In:
    { in r6, res[r0]           ; nop }                 // t=0:  r6=x0
    maccs r4, r5, r2, r6                               // t=+1: acc0
    lextract r2, r4, r5, SHIFTreg, 32                  // t=+2: r2=y0, r5=LO0
    { out res[CH_OUT], r2      ; stw r6, sp[1] }       // t=+3: OUT y0! Save x0 -> sec0[1]
    { clrsr 0x1                ; stw r5, sp[0] }       // save LO0 -> sec0[0]
    { stw r2, sp[13]           ; mkmsk r4, SHIFTreg }  // save y0 -> sec1[1], r4=MASK
    { ldc r5, 1                ; nop }
    bu PostUpdateLoop

// --- BANKS >= 4 (up to 32): 6*(N-1) + 3 issue slots ---
.align 16
EnterN:
    { setsr 0x1                ; nop }
SampleN_In:
    { in r6, res[r0]           ; nop }                 // t=0: r6=x0
HotLoopN:
    maccs r11, r10, r7, r6                             // +1
    std r6, r10, sp[S_PAIR]                            // +2: save x_k -> sp[1], LO_k -> sp[0]
    lextract r6, r11, r10, SHIFTreg, 32                // +3: r6=y_k
    ldd r11, r10, sp[6]                                // +4: load S_{k+1}.HI, S_{k+1}.LO
    { ldw r7, sp[22]           ; sub r5, r5, 1 }       // +5: load B0_{k+1}, r5--
    { bt r5, HotLoopN          ; ldaw sp, sp[12] }     // +6: loop & advance sp
LastSecN:
    maccs r11, r10, r7, r6                             // +1
    lextract r2, r11, r10, SHIFTreg, 32                // +2: r2=y_{N-1}
    { out res[CH_OUT], r2      ; stw r6, sp[1] }       // +3: OUT y_{N-1}! Save x_{N-1} -> sp[1]
    { clrsr 0x1                ; stw r10, sp[0] }      // save LO_{N-1} -> sp[0]
    { stw r2, sp[13]           ; mkmsk r4, SHIFTreg }  // save y_{N-1} -> sec[N][1], r4=MASK
    { ldw r5, dp[BANKS_SLOT]   ; ldaw sp, dp[SEC_BASE] }
    // fall through to PostUpdateLoop

// ============================================================================
// Cold path: update delay lines (X1, X2, Y1, Y2, REM) and precompute next S_k
// Inputs: sp = dp[SEC_BASE], r5 = BANKS, r4 = MASKreg (0x3fffffff)
// ============================================================================
.align 16
PostUpdateLoop:
    ldd r6, r10, sp[S_PAIR]                            // r6=x_new (sp[1]), r10=LO_new (sp[0])
    { ldw r7, sp[13]           ; and r10, r10, r4 }    // r7=y_new (sec[k+1][1]), r10=REM
    { stw r10, sp[REM]         ; ldc r11, 0 }          // save REM, HI=0
    ldd r9, r8, sp[B1X1]                               // r9=B1 (sp[3]), r8=old_X1 (sp[2])
    { stw r6, sp[X1]           ; nop }                 // X1 <- x_new
    maccs r11, r10, r9, r6                             // += B1 * x_new
    { ldw r9, sp[B2]           ; nop }                 // r9=B2
    { stw r8, sp[X2]           ; nop }                 // X2 <- old_X1
    maccs r11, r10, r9, r8                             // += B2 * old_X1
    ldd r9, r8, sp[A1Y1]                               // r9=old_Y1 (sp[7]), r8=A1 (sp[6])
    { stw r7, sp[Y1]           ; nop }                 // Y1 <- y_new
    maccs r11, r10, r8, r7                             // += A1 * y_new
    { ldw r8, sp[A2]           ; nop }                 // r8=A2
    { stw r9, sp[Y2]           ; sub r5, r5, 1 }       // Y2 <- old_Y1, r5--
    maccs r11, r10, r8, r9                             // += A2 * old_Y1
    std r11, r10, sp[S_PAIR]                           // store S_HI -> sp[1], S_LO -> sp[0]
    { bt r5, PostUpdateLoop    ; ldaw sp, sp[12] }

Dispatch:
    { ldw r5, dp[BANKS_SLOT]   ; ldaw sp, dp[SEC_BASE] }
    { ldw r0, dp[CH_IN_SLOT]   ; eq r6, r5, 3 }
    { bt r6, Preload3          ; eq r6, r5, 2 }
    { bt r6, Preload2          ; eq r6, r5, 1 }
    { bt r6, Preload1          ; sub r5, r5, 1 }       // r5 = BANKS - 1 (>= 3)
    // Preload for BANKS >= 4
    ldd r11, r10, sp[S_PAIR]
    { ldw r7, sp[B0]           ; nop }
    bu EnterN

Preload3:
    ldd r4, r5, sp[S_PAIR]                             // r4=S0_hi, r5=S0_lo
    ldd r8, r9, sp[6]                                  // r8=S1_hi, r9=S1_lo
    { ldw r2, sp[B0]           ; nop }                 // B0[0]
    { ldw r7, sp[22]           ; nop }                 // B0[1] (12 + 10)
    { ldw r10, sp[24]          ; nop }                 // S2_lo (24 + 0)
    { ldw r11, sp[25]          ; nop }                 // S2_hi (24 + 1)
    bu Enter3

Preload2:
    ldd r4, r5, sp[S_PAIR]                             // r4=S0_hi, r5=S0_lo
    ldd r8, r9, sp[6]                                  // r8=S1_hi, r9=S1_lo
    { ldw r2, sp[B0]           ; nop }                 // B0[0]
    { ldw r7, sp[22]           ; nop }                 // B0[1]
    bu Enter2

Preload1:
    ldd r4, r5, sp[S_PAIR]                             // r4=S0_hi, r5=S0_lo
    { ldw r2, sp[B0]           ; nop }                 // B0[0]
    bu Enter1

// ============================================================================
// RecomputeAll: recompute S_k from existing X1, X2, Y1, Y2, REM and new coefs
// Used after LoadInitCoef and after UpdateCoef event.
// ============================================================================
RecomputeAll:
    { ldw r5, dp[BANKS_SLOT]   ; ldaw sp, dp[SEC_BASE] }
RecomputeLoop:
    { ldw r10, sp[REM]         ; ldc r11, 0 }
    ldd r9, r8, sp[B1X1]                               // r9=B1 (sp[3]), r8=X1 (sp[2])
    maccs r11, r10, r9, r8                             // B1*X1
    ldd r9, r8, sp[B2X2]                               // r9=B2 (sp[5]), r8=X2 (sp[4])
    maccs r11, r10, r9, r8                             // B2*X2
    ldd r9, r8, sp[A1Y1]                               // r9=Y1 (sp[7]), r8=A1 (sp[6])
    maccs r11, r10, r8, r9                             // A1*Y1
    ldd r9, r8, sp[A2Y2]                               // r9=Y2 (sp[9]), r8=A2 (sp[8])
    maccs r11, r10, r8, r9                             // A2*Y2
    std r11, r10, sp[S_PAIR]
    { sub r5, r5, 1            ; nop }
    { bt r5, RecomputeLoop     ; ldaw sp, sp[12] }
    bu Dispatch

// ============================================================================
// UpdateCoef: event handler on c_coef (hardware clears eeble on event entry)
// ============================================================================
UpdateCoef:
    ldw r9, dp[CH_COEF_SLOT]
    { chkct res[r9], CT_END    ; ldc r8, 48 }
    { outct res[r9], CT_END    ; ldaw r7, dp[SEC_BASE] }
    in r10, res[r9]
    mul r10, r10, r8
    { in r11, res[r9]          ; add r10, r10, r7 }
    { stw r11, r10[B0]         ; in r11, res[r9] }
    { stw r11, r10[B1]         ; in r11, res[r9] }
    { stw r11, r10[B2]         ; in r11, res[r9] }
    { stw r11, r10[A1]         ; in r11, res[r9] }
    { stw r11, r10[A2]         ; in r2, res[r9] }
    { chkct res[r9], CT_END    ; stw r2, dp[BANKS_SLOT] }
    outct res[r9], CT_END
    { bu RecomputeAll          ; clrsr 0x1 }

.cc_bottom FUNCTION_NAME.function
.set FUNCTION_NAME.nstackwords,NSTACKWORDS;     .global FUNCTION_NAME.nstackwords
.set FUNCTION_NAME.maxcores,1;                  .global FUNCTION_NAME.maxcores
.set FUNCTION_NAME.maxtimers,0;                 .global FUNCTION_NAME.maxtimers
.set FUNCTION_NAME.maxchanends,0;               .global FUNCTION_NAME.maxchanends
.L_size_end:
.size FUNCTION_NAME, .L_size_end - FUNCTION_NAME
