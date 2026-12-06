/*
 * DCF_fast.S — Low-Latency Digital Current Feedback (XS3)
 *
 * Implements Figure 4 of US20070154021A1:
 *   U_OUT(n) = F( X(n) - k * I_OUT(n) ) + G( I_OUT(n) )
 *
 * Key optimizations over src/DCF.S:
 *  1. State-dependent partial sums S_k = B1*x1 + B2*x2 + A1*y1 + A2*y2 + REM
 *     are precomputed in the cold path (after out U_OUT), so the closed-loop
 *     hot path (in ADC_P -> out CH_I2S) runs only 1 MAC/section (6 slots/sec)
 *     instead of 5 MACs/section (~17.5 slots/sec).
 *     For G=16, F=3: closed-loop latency drops from 1695 clk (2.12 us) to
 *     595 clk (0.74 us) at 800 MHz — a 2.85x reduction!
 *  2. Zero-FNOP 13-slot/section ping-pong cold path: drops per-sample REM
 *     store (REM is recovered bit-exact from S_k - P_old inside UpdateCoef)
 *     and passes y_{k-1} -> x_k in registers, fitting all 19 sections (G=16, F=3)
 *     in ~1900 clocks/sample (< 2083 clocks at 384 kHz / 800 MHz!).
 *  3. Reads X(n) from CH_AUDIO BEFORE reading I_OUT(n) from ADC_P, with
 *     eeble=1 ONLY around the CH_AUDIO wait (clrsr 0x1 before ADC_P read),
 *     eliminating the I2S desync / play() deadlock hazard of src/DCF.S and
 *     supporting arbitrary back-to-back runtime updates.
 *  4. Fast 2-slot I2S 24-bit extraction (bitrev + andnot with 0xFF).
 *  5. Discards ADC I2S Slot 1 AFTER the cold path (zero stall at 384 kHz).
 *  6. Supports runtime updates of G/F SOS banks (bank 0..31), feedback gain k
 *     (bank >= 32), and dynamic GBANKS/FBANKS via the existing 8-word protocol.
 *  7. Removed unused gettime/T0/T1 debug code (maxtimers = 0).
 */

#include <xs1.h>

#define FUNCTION_NAME Dcf
#define MAX_EQSECTIONS 32
#define DEF_GBANKS 16
#define DEF_FBANKS 3

// Section layout (12 words = 48 bytes, 8-byte aligned for ldd/std):
//   Pair 0 (words 0..1):  [0] = S_LO (cold) / LO_new (hot)
//                         [1] = S_HI (cold) / x_new  (hot)
//   Pair 1 (words 2..3):  [2] = B1,  [3] = B2
//   Pair 2 (words 4..5):  [4] = A1,  [5] = A2
//   Pair 3 (words 6..7):  [6] = X1,  [7] = Y1   (Even sample writes Pair 3)
//   Pair 4 (words 8..9):  [8] = X2,  [9] = Y2   (Odd  sample writes Pair 4)
//   Pair 5 (words 10..11):[10]= B0,  [11]= unused pad (keeps 8-byte alignment)
#define SEC_WORDS 12
#define S_PAIR  0
#define S_LO    0
#define S_HI    1
#define B1B2    1
#define B1      2
#define B2      3
#define A1A2    2
#define A1      4
#define A2      5
#define X1Y1    3
#define X1      6
#define Y1      7
#define X2Y2    4
#define X2      8
#define Y2      9
#define B0      10

// DP frame layout (dp is 8-byte aligned; OFFSET=16 -> 8-byte aligned sections)
#define CH_I2S       0
#define CH_AUDIO     1
#define CH_COEF      2
#define ADC_P        3
#define GAIN         4
#define ZERO_SLOT    5
#define GBANKS_M1    6
#define FBANKS_M1    7
#define GBANKS_SLOT  8
#define FBANKS_SLOT  9
#define F_BASE_SLOT  10
#define TMP_XF0      11
#define PHASE_SLOT   12
#define TMP_REM      13
#define OFFSET       16

// Total stack words: OFFSET + (MAX_EQSECTIONS * 12) + 2 guard words (for sec[end][1])
#define NSTACKWORDS (OFFSET + MAX_EQSECTIONS * SEC_WORDS + 2)

#define SHIFTreg r3
#define MASKreg  r4

.text
.align 16
.issue_mode dual
.globl FUNCTION_NAME
.type  FUNCTION_NAME, @function
.cc_top FUNCTION_NAME.function, FUNCTION_NAME

// void Dcf(streaming chanend c_I2S, streaming chanend c_Audio,
//          chanend c_N, in buffered port:32 p, unsigned t);
// Entry: r0=c_I2S, r1=c_Audio, r2=c_N, r3=p, sp[1]=t
FUNCTION_NAME:
    dualentsp NSTACKWORDS
    ldw r4, sp[NSTACKWORDS + 1]                     // r4 = t (5th arg from caller stack)
    { ldaw r11, sp[0]          ; nop }
    set dp, r11                                     // dp = frame base (8-byte aligned)

    // Store channel / port handles & constants in DP
    { stw r0, dp[CH_I2S]       ; ldc r6, 0 }
    { stw r1, dp[CH_AUDIO]     ; ldc r7, DEF_GBANKS }
    { stw r2, dp[CH_COEF]      ; ldc r8, DEF_FBANKS }
    { stw r3, dp[ADC_P]        ; nop }
    { stw r6, dp[ZERO_SLOT]    ; nop }
    { stw r7, dp[GBANKS_SLOT]  ; sub r7, r7, 1 }
    { stw r8, dp[FBANKS_SLOT]  ; sub r8, r8, 1 }
    { stw r7, dp[GBANKS_M1]    ; nop }
    { stw r8, dp[FBANKS_M1]    ; nop }
    { stw r6, dp[PHASE_SLOT]   ; nop }              // PHASE = 0 (Even first)
    ldw r0, cp[_GAIN]
    { stw r0, dp[GAIN]         ; nop }

    // F_BASE_SLOT = &sec[DEF_GBANKS]
    { ldaw r0, dp[OFFSET]      ; ldc r1, DEF_GBANKS }
    { ldc r5, 48               ; nop }
    mul r1, r1, r5
    { add r0, r0, r1           ; nop }
    { stw r0, dp[F_BASE_SLOT]  ; nop }

    // Set up ADC port start timestamp: t + 97 (16-bit port time)
    ldc r5, 97
    { add r4, r4, r5           ; nop }
    setpt res[r3], r4

    // Register event handler for c_N (UpdateCoef)
    { ldap r11, UpdateCoef     ; nop }
    setv res[r2], r11
    eeu res[r2]

    // Initialize all MAX_EQSECTIONS sections with default coefficients & zero states
    ldw r0, cp[_B0]
    ldw r1, cp[_B1]
    ldw r2, cp[_B2]
    ldw r3, cp[_A1]
    ldw r4, cp[_A2]
    { ldc r10, 0               ; ldaw sp, dp[OFFSET] }
    { ldc r11, 0               ; nop }
    { ldc r5, MAX_EQSECTIONS   ; nop }
InitLoop:
    std r11, r10, sp[S_PAIR]                        // S_LO = 0, S_HI = 0
    std r2, r1, sp[B1B2]                            // B1, B2
    std r4, r3, sp[A1A2]                            // A1, A2
    std r11, r10, sp[X1Y1]                          // X1 = 0, Y1 = 0
    std r11, r10, sp[X2Y2]                          // X2 = 0, Y2 = 0
    { stw r0, sp[B0]           ; sub r5, r5, 1 }    // B0
    { bt r5, InitLoop          ; ldaw sp, sp[12] }
    { stw r10, sp[S_HI]        ; nop }              // guard word sec[32][1] = 0

    // Set permanent constants SHIFTreg = 30, MASKreg = 0x3fffffff
    { ldc SHIFTreg, 30         ; nop }
    { mkmsk MASKreg, SHIFTreg  ; ldw r2, dp[ADC_P] }
    bu PreloadAndEnter

// ============================================================================
// Hot Path: minimal closed-loop latency from ADC_P -> CH_I2S
// Entry invariants (set by PreloadAndEnter):
//   sp  = &sec[0] (G_0)
//   r11:r10 = S_{G,0}, r7 = B0_{G,0}
//   r5  = GBANKS - 1
//   r1  = CH_AUDIO, r2 = ADC_P, r8 = GAIN (k, Q30), r9 = CH_I2S
//   r3  = SHIFTreg (30), r4 = MASKreg (0x3fffffff)
// ============================================================================
.align 16
EnterSample:
    { setsr 0x1                ; nop }              // Service UpdateCoef if pending / while waiting for X(n)
    { in r0, res[r1]           ; mkmsk r1, 8 }      // r0 = X(n), r1 = 0xFF
    { clrsr 0x1                ; nop }              // Disable events BEFORE ADC_P read (100% I2S safe!)
SampleInADC:
    { in r6, res[r2]           ; nop }              // t=0:  read I2S Slot 0 from ADC_P
    { bitrev r6, r6            ; nop }              // t=+1: bit-reverse MSB -> bit 31
    { andnot r6, r1            ; bf r5, LastSecG }  // t=+2: r6 = I_OUT(n) (& 0xFFFFFF00); skip loop if GBANKS==1
HotLoopG:                                           // 6 slots/section, 0 FNOPs
    maccs r11, r10, r7, r6                          // +1
    std r6, r10, sp[S_PAIR]                         // +2: save x_{G,k} -> sp[1], LO_{G,k} -> sp[0]
    lextract r6, r11, r10, SHIFTreg, 32             // +3: r6 = y_{G,k}
    ldd r11, r10, sp[6]                             // +4: load S_{G,k+1}
    { ldw r7, sp[22]           ; sub r5, r5, 1 }    // +5: load B0_{G,k+1}, r5--
    { bt r5, HotLoopG          ; ldaw sp, sp[12] }  // +6: loop & advance sp
LastSecG:
    maccs r11, r10, r7, r6                          // +1: acc_{G,last}
    std r6, r10, sp[S_PAIR]                         // +2: save x_{G,last}, LO_{G,last}
    lextract r1, r11, r10, SHIFTreg, 32             // +3: r1 = y_G
    // e(n) = X(n) - lextract(k * I_OUT(n)), where I_OUT(n) is at dp[OFFSET + 1]
    { ldw r6, dp[OFFSET + 1]   ; ldc r11, 0 }       // +4: r6 = I_OUT(n), HI = 0
    { ldw r5, dp[FBANKS_M1]    ; ldc r10, 0 }       // +5: r5 = FBANKS - 1, LO = 0
    maccs r11, r10, r6, r8                          // +6: k * I_OUT(n)
    lextract r6, r11, r10, SHIFTreg, 32             // +7: r6 = lextract(k * I_OUT(n))
    ldd r11, r10, sp[6]                             // +8: load S_{F,0} (at G_last + 12 words = pair 6)
    { ldw r7, sp[22]           ; sub r6, r0, r6 }   // +9: r7 = B0_{F,0}, r6 = e(n) = X(n) - k*I_OUT(n)
    { bf r5, LastSecF          ; ldaw sp, sp[12] }  // +10: sp = F_0; skip loop if FBANKS == 1
HotLoopF:                                           // 6 slots/section, 0 FNOPs
    maccs r11, r10, r7, r6                          // +1
    std r6, r10, sp[S_PAIR]                         // +2: save x_{F,j}, LO_{F,j}
    lextract r6, r11, r10, SHIFTreg, 32             // +3: r6 = y_{F,j}
    ldd r11, r10, sp[6]                             // +4: load S_{F,j+1}
    { ldw r7, sp[22]           ; sub r5, r5, 1 }    // +5: load B0_{F,j+1}, r5--
    { bt r5, HotLoopF          ; ldaw sp, sp[12] }  // +6: loop & advance sp
LastSecF:
    maccs r11, r10, r7, r6                          // +1: acc_{F,last}
    std r6, r10, sp[S_PAIR]                         // +2: save x_{F,last}, LO_{F,last}
    lextract r6, r11, r10, SHIFTreg, 32             // +3: r6 = y_F
    { add r0, r6, r1           ; stw r6, sp[13] }   // +4: r0 = y_F + y_G, save y_F -> sec[end][1]
    { out res[r9], r0          ; nop }              // +5: OUTPUT U_OUT(n)!! (r1 still holds y_G)

// ============================================================================
// Cold path: update delay lines & precompute next S_k (13 slots/sec, 0 FNOPs)
// Entry: r1 = y_G, r2 = ADC_P
// ============================================================================
ColdDispatch:
    { ldw r0, dp[F_BASE_SLOT]  ; ldaw sp, dp[OFFSET] } // r0 = &F_0, sp = &G_0
    { ldw r6, r0[S_HI]         ; nop }              // r6 = x_{F,0}
    { stw r6, dp[TMP_XF0]      ; nop }              // save x_{F,0}
    { stw r1, r0[S_HI]         ; nop }              // F_0[1] <- y_G (so G_last reads y_G at sp[13])
    { ldw r7, sp[S_HI]         ; nop }              // r7 = x_{G,0} (= I_OUT)
    { ldw r5, dp[GBANKS_SLOT]  ; ldc r1, 1 }        // r5 = GBANKS, r1 = 1
    { ldw r2, dp[PHASE_SLOT]   ; nop }
    { bt r2, ColdOddG          ; nop }

// --- Even sample (PHASE == 0): overwrite X1,Y1 (pair 3), read X2,Y2 (pair 4) ---
.align 16
ColdEvenG:                                          // 13 slots/section (65 clk), 0 FNOPs!
    { ldw r10, sp[S_LO]        ; add r6, r7, 0 }    // 1 (0x00): r10 = LO_new, r6 = x_new
    ldd r9, r8, sp[B1B2]                            // 2 (0x04): r9 = B2, r8 = B1
    { ldw r11, dp[ZERO_SLOT]   ; and r10, r10, MASKreg } // 3 (0x08): r11 = 0, r10 = REM
    maccs r11, r10, r8, r6                          // 4 (0x0c): += B1 * x_new (ALU -> prefetches 0x10!)
    { ldw r7, sp[13]           ; sub r5, r5, 1 }    // 5 (0x10): r7 = y_new (next x_new), r5--
    std r7, r6, sp[X1Y1]                            // 6 (0x14): X1 <- x_new, Y1 <- y_new
    ldd r6, r8, sp[X2Y2]                            // 7 (0x18): r6 = Y2, r8 = X2
    maccs r11, r10, r9, r8                          // 8 (0x1c): += B2 * X2 (ALU -> prefetches 0x20!)
    ldd r9, r8, sp[A1A2]                            // 9 (0x20): r9 = A2, r8 = A1
    maccs r11, r10, r8, r7                          // 10(0x24): += A1 * y_new (ALU -> prefetches 0x30!)
    maccs r11, r10, r9, r6                          // 11(0x28): += A2 * Y2
    std r11, r10, sp[S_PAIR]                        // 12(0x2c): store S_HI, S_LO
    { bt r5, ColdEvenG         ; ldaw sp, sp[12] }  // 13(0x30): loop & sp += 12

    { ldw r7, dp[TMP_XF0]      ; nop }              // r7 = x_{F,0}
    { ldw r5, dp[FBANKS_SLOT]  ; nop }              // r5 = FBANKS
.align 16
ColdEvenF:                                          // 13 slots/section (65 clk), 0 FNOPs!
    { ldw r10, sp[S_LO]        ; add r6, r7, 0 }    // 1
    ldd r9, r8, sp[B1B2]                            // 2
    { ldw r11, dp[ZERO_SLOT]   ; and r10, r10, MASKreg } // 3
    maccs r11, r10, r8, r6                          // 4
    { ldw r7, sp[13]           ; sub r5, r5, 1 }    // 5
    std r7, r6, sp[X1Y1]                            // 6
    ldd r6, r8, sp[X2Y2]                            // 7
    maccs r11, r10, r9, r8                          // 8
    ldd r9, r8, sp[A1A2]                            // 9
    maccs r11, r10, r8, r7                          // 10
    maccs r11, r10, r9, r6                          // 11
    std r11, r10, sp[S_PAIR]                        // 12
    { bt r5, ColdEvenF         ; ldaw sp, sp[12] }  // 13

    { stw r1, dp[PHASE_SLOT]   ; nop }              // PHASE <- 1 (next sample is Odd)
    bu FinishFrame

// --- Odd sample (PHASE == 1): overwrite X2,Y2 (pair 4), read X1,Y1 (pair 3) ---
.align 16
ColdOddG:                                           // 13 slots/section (65 clk), 0 FNOPs!
    { ldw r10, sp[S_LO]        ; add r6, r7, 0 }    // 1
    ldd r9, r8, sp[B1B2]                            // 2
    { ldw r11, dp[ZERO_SLOT]   ; and r10, r10, MASKreg } // 3
    maccs r11, r10, r8, r6                          // 4
    { ldw r7, sp[13]           ; sub r5, r5, 1 }    // 5
    std r7, r6, sp[X2Y2]                            // 6: X2 <- x_new, Y2 <- y_new
    ldd r6, r8, sp[X1Y1]                            // 7: r6 = Y1, r8 = X1
    maccs r11, r10, r9, r8                          // 8
    ldd r9, r8, sp[A1A2]                            // 9
    maccs r11, r10, r8, r7                          // 10
    maccs r11, r10, r9, r6                          // 11
    std r11, r10, sp[S_PAIR]                        // 12
    { bt r5, ColdOddG          ; ldaw sp, sp[12] }  // 13

    { ldw r7, dp[TMP_XF0]      ; nop }
    { ldw r5, dp[FBANKS_SLOT]  ; nop }
.align 16
ColdOddF:                                           // 13 slots/section (65 clk), 0 FNOPs!
    { ldw r10, sp[S_LO]        ; add r6, r7, 0 }    // 1
    ldd r9, r8, sp[B1B2]                            // 2
    { ldw r11, dp[ZERO_SLOT]   ; and r10, r10, MASKreg } // 3
    maccs r11, r10, r8, r6                          // 4
    { ldw r7, sp[13]           ; sub r5, r5, 1 }    // 5
    std r7, r6, sp[X2Y2]                            // 6
    ldd r6, r8, sp[X1Y1]                            // 7
    maccs r11, r10, r9, r8                          // 8
    ldd r9, r8, sp[A1A2]                            // 9
    maccs r11, r10, r8, r7                          // 10
    maccs r11, r10, r9, r6                          // 11
    std r11, r10, sp[S_PAIR]                        // 12
    { bt r5, ColdOddF          ; ldaw sp, sp[12] }  // 13

    { ldc r1, 0                ; nop }
    { stw r1, dp[PHASE_SLOT]   ; nop }              // PHASE <- 0 (next sample is Even)

FinishFrame:
    // Discard I2S Slot 1 (channel 2) AFTER ColdLoop — zero stall at 384 kHz!
    { ldw r2, dp[ADC_P]        ; nop }
    { in r8, res[r2]           ; nop }

PreloadAndEnter:                                    // Expects r2 = ADC_P
    { ldw r5, dp[GBANKS_M1]    ; ldaw sp, dp[OFFSET] }
    ldd r11, r10, sp[S_PAIR]                        // S_{G,0}
    { ldw r7, sp[B0]           ; nop }              // B0_{G,0}
    { ldw r1, dp[CH_AUDIO]     ; nop }
    { ldw r8, dp[GAIN]         ; nop }
    { ldw r9, dp[CH_I2S]       ; nop }
    bu EnterSample

// ============================================================================
// UpdateCoef: runtime parameter update event on c_coef
// Protocol (8-word master transaction, backwards-compatible with src/DCF.S):
//   bank   (0..31 = SOS section; >= 32 = update GAIN k in word 1)
//   b0     (or new GAIN k in Q30 when bank >= 32)
//   b1, b2, a1, a2
//   gbanks (1..31)
//   fbanks (1..31)
// ============================================================================
UpdateCoef:
    { ldw r9, dp[CH_COEF]      ; clrsr 0x1 }
    { chkct res[r9], XS1_CT_END    ; ldc r8, 48 }
    { outct res[r9], XS1_CT_END    ; ldc r7, MAX_EQSECTIONS }
    { in r6, res[r9]           ; nop }              // r6 = bank
    { lsu r0, r6, r7           ; nop }              // r0 = (bank < 32)
    bf r0, UpdateGainPath

    // --- Update SOS section bank (0..31) ---
    // Step 1: point sp = &sec[bank] and recover exact REM_k = (S_LO_old - P_old_LO) & MASKreg
    mul r10, r6, r8
    { ldaw r7, dp[OFFSET]      ; nop }
    { add r10, r10, r7         ; nop }
    set sp, r10
    { ldw r2, dp[PHASE_SLOT]   ; ldc r11, 0 }
    { ldc r10, 0               ; nop }
    ldd r1, r0, sp[B1B2]                            // r1 = B2_old, r0 = B1_old
    { bt r2, RecovOdd          ; nop }
RecovEven:
    ldd r7, r6, sp[X2Y2]                            // r7 = Y2 (newest), r6 = X2 (newest)
    maccs r11, r10, r0, r6                          // += B1_old * X2
    ldd r6, r0, sp[X1Y1]                            // r6 = Y1 (older),  r0 = X1 (older)
    maccs r11, r10, r1, r0                          // += B2_old * X1
    ldd r1, r0, sp[A1A2]                            // r1 = A2_old, r0 = A1_old
    maccs r11, r10, r0, r7                          // += A1_old * Y2
    maccs r11, r10, r1, r6                          // += A2_old * Y1
    bu RecovDone
RecovOdd:
    ldd r7, r6, sp[X1Y1]                            // r7 = Y1 (newest), r6 = X1 (newest)
    maccs r11, r10, r0, r6                          // += B1_old * X1
    ldd r6, r0, sp[X2Y2]                            // r6 = Y2 (older),  r0 = X2 (older)
    maccs r11, r10, r1, r0                          // += B2_old * X2
    ldd r1, r0, sp[A1A2]                            // r1 = A2_old, r0 = A1_old
    maccs r11, r10, r0, r7                          // += A1_old * Y1
    maccs r11, r10, r1, r6                          // += A2_old * Y2
RecovDone:
    { ldw r0, sp[S_LO]         ; nop }
    { sub r0, r0, r10          ; nop }
    { and r0, r0, MASKreg      ; nop }
    { stw r0, dp[TMP_REM]      ; nop }

    // Step 2: receive new B0, B1, B2, A1, A2, GBANKS, FBANKS
    { in r11, res[r9]          ; nop }              // B0
    { stw r11, sp[B0]          ; in r11, res[r9] }  // B1
    { stw r11, sp[B1]          ; in r11, res[r9] }  // B2
    { stw r11, sp[B2]          ; in r11, res[r9] }  // A1
    { stw r11, sp[A1]          ; in r11, res[r9] }  // A2
    { stw r11, sp[A2]          ; in r0, res[r9] }   // r0 = new GBANKS
    { in r1, res[r9]           ; nop }              // r1 = new FBANKS
    { chkct res[r9], XS1_CT_END    ; ldaw r7, dp[OFFSET] }
    { outct res[r9], XS1_CT_END    ; nop }
    { stw r0, dp[GBANKS_SLOT]  ; sub r6, r0, 1 }
    { stw r1, dp[FBANKS_SLOT]  ; sub r1, r1, 1 }
    { stw r6, dp[GBANKS_M1]    ; nop }
    { stw r1, dp[FBANKS_M1]    ; nop }
    mul r0, r0, r8
    { add r0, r0, r7           ; nop }
    { stw r0, dp[F_BASE_SLOT]  ; nop }

    // Step 3: recompute S_k = (0, REM_k) + P_new using current PHASE
    { ldw r10, dp[TMP_REM]     ; ldc r11, 0 }
    ldd r9, r8, sp[B1B2]                            // r9 = B2, r8 = B1
    { bt r2, RecompOdd         ; nop }
RecompEven:
    ldd r7, r6, sp[X2Y2]                            // r7 = Y2 (newest), r6 = X2 (newest)
    maccs r11, r10, r8, r6                          // += B1 * X2
    ldd r6, r8, sp[X1Y1]                            // r6 = Y1 (older),  r8 = X1 (older)
    maccs r11, r10, r9, r8                          // += B2 * X1
    ldd r9, r8, sp[A1A2]                            // r9 = A2, r8 = A1
    maccs r11, r10, r8, r7                          // += A1 * Y2
    maccs r11, r10, r9, r6                          // += A2 * Y1
    std r11, r10, sp[S_PAIR]
    { ldw r2, dp[ADC_P]        ; nop }
    bu PreloadAndEnter
RecompOdd:
    ldd r7, r6, sp[X1Y1]                            // r7 = Y1 (newest), r6 = X1 (newest)
    maccs r11, r10, r8, r6                          // += B1 * X1
    ldd r6, r8, sp[X2Y2]                            // r6 = Y2 (older),  r8 = X2 (older)
    maccs r11, r10, r9, r8                          // += B2 * X2
    ldd r9, r8, sp[A1A2]                            // r9 = A2, r8 = A1
    maccs r11, r10, r8, r7                          // += A1 * Y1
    maccs r11, r10, r9, r6                          // += A2 * Y2
    std r11, r10, sp[S_PAIR]
    { ldw r2, dp[ADC_P]        ; nop }
    bu PreloadAndEnter

UpdateGainPath:
    // --- Update GAIN (k) when bank >= 32 (words 2..5 ignored, words 6..7 = gbanks, fbanks) ---
    { in r11, res[r9]          ; nop }              // r11 = new GAIN (k)
    { stw r11, dp[GAIN]        ; in r11, res[r9] }  // discard w2
    { in r11, res[r9]          ; nop }              // discard w3
    { in r11, res[r9]          ; nop }              // discard w4
    { in r11, res[r9]          ; nop }              // discard w5
    { in r0, res[r9]           ; nop }              // r0 = new GBANKS
    { in r1, res[r9]           ; nop }              // r1 = new FBANKS
    { chkct res[r9], XS1_CT_END    ; ldaw r7, dp[OFFSET] }
    { outct res[r9], XS1_CT_END    ; nop }
    { stw r0, dp[GBANKS_SLOT]  ; sub r6, r0, 1 }
    { stw r1, dp[FBANKS_SLOT]  ; sub r1, r1, 1 }
    { stw r6, dp[GBANKS_M1]    ; nop }
    { stw r1, dp[FBANKS_M1]    ; nop }
    mul r0, r0, r8
    { add r0, r0, r7           ; nop }
    { stw r0, dp[F_BASE_SLOT]  ; nop }
    { ldw r2, dp[ADC_P]        ; nop }
    bu PreloadAndEnter

.cc_bottom FUNCTION_NAME.function
.set FUNCTION_NAME.nstackwords,NSTACKWORDS;     .global FUNCTION_NAME.nstackwords
.set FUNCTION_NAME.maxcores,1;                  .global FUNCTION_NAME.maxcores
.set FUNCTION_NAME.maxtimers,0;                 .global FUNCTION_NAME.maxtimers
.set FUNCTION_NAME.maxchanends,0;               .global FUNCTION_NAME.maxchanends
.L_size_end:
.size FUNCTION_NAME, .L_size_end - FUNCTION_NAME
