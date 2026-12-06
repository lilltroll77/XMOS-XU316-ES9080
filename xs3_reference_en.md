# XMOS XS3 (XU316) Technical Architecture Reference

> Primary source: *The XMOS XS3 Architecture* (`XM-014007-PS v2.1.0`, 343 pp.), cited as `[p. X]`.
> Device-specific XU316-1024 specs: *XU316 Product Series Datasheet* (`XM-015129-PC v2.0.0`), cited as `[XU316 p. X]`.
> Notation: `bpw=32`, `Bpw=4`, `bpv=256` (bits/vector on XU316), `epv=bpv/bpe`, `iw=2` (single-issue) or `4` (dual-issue), `@` = XOR, `:` = bit-concatenation, `//` = integer divide.

---

# PART 1: CORE ARCHITECTURE, DUAL-ISSUE & INSTRUCTION SET

## 1. Execution Model, Pipeline & Thread Scheduling `[p. 2–3, 9–12, 18–19]` `[XU316 p. 5–6, 18]`

- **Architecture Parameters (XU316-1024)**: 2 tiles, up to **8 logical cores (hardware threads) per tile** (16 total) `[XU316 p. 5, 18]`.
- **Pipeline**: Shared short pipeline with depth **\(p = 5\) stages** on XU316 `[XU316 p. 18]`, **no forwarding**, **no speculative execution**, and **no branch prediction** `[p. 9–10]`.
- **Thread Rate / Deterministic Guaranteed Performance** `[p. 10]` `[XU316 p. 18]`:
  - With \(n\) active (runnable) threads in round-robin, each thread is guaranteed at least \(\frac{1}{\max(p, n)}\) of the tile clock.
  - One **thread cycle** = \(\max(p, n)\) processor cycles (minimum 5 processor cycles on XU316).
  - Paused threads (waiting on I/O, channel, timer, sync, lock, or event) are skipped; unused cycles are taken by other runnable threads (for \(n > 5\), actual rate is often higher than the minimum, never lower).
  - Restart latency for a paused thread: at most **1 thread cycle** `[p. 10]`.

| Speed Grade | Tile Clock | Max MIPS (DI) | Max MFLOPS | 1–5 threads (min/thread) | 6 threads | 7 threads | 8 threads | Source |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| 24 | 600 MHz | 2400 MIPS | 1200 | 120 MHz (1/5) | 100 MHz (1/6) | 86 MHz (1/7) | 75 MHz (1/8) | `[XU316 p. 6, 18]` |
| 32 | 800 MHz | 3200 MIPS | 1600 | 160 MHz (1/5) | 133 MHz (1/6) | 114 MHz (1/7) | 100 MHz (1/8) | `[XU316 p. 6, 18]` |

- **Instruction Buffer & Unified Memory Fetch Rules** `[p. 10]`:
  - Internal memory is **128-bit wide** for instruction fetch; each thread has its own **256-bit instruction buffer** (16 short 16-bit or 8 long 32-bit instructions) `[p. 10]`.
  - The pipeline memory-access stage is shared between data access and instruction fetch under fixed rules:
    1. Data-access instructions use the memory stage for data.
    2. Branch instructions fetch their branch target in the memory stage, *unless* they also perform a data access (`BLACP`, `BLAT`, `RETSP`, etc. leave the buffer empty -> may incur **+1 fetch no-op** thread cycle) `[p. 10, 58–59]`.
    3. Conditional branches (`BRFT`/`BRFF`/`BRBT`/`BRBF`) only fetch instructions around the target address `[p. 10]`.
    4. Other instructions (e.g., ALU/resource ops without data access) use the memory stage to refill the thread's own instruction buffer (if not full) `[p. 10]`.
    5. Empty instruction buffer at issue -> automatic **fetch no-op** (costs **1 extra thread cycle**). *Optimization*: break up long load/store runs by interspersing ALU instructions `[p. 10]`.
- **Fast-mode (`sr[7] = FAST`)** `[p. 11]`: Thread is *not* descheduled on blocking resource I/O; instead the instruction is continuously re-issued until it completes -> enables **1 I/O per thread cycle** (eliminates 1-cycle re-entry + pipeline refill latency).
- **High-priority threads (`sr[10] = HIPRI`)** `[p. 12]`: High-priority threads are scheduled ahead of low-priority threads, but **at least 1 low-priority thread** is executed per iteration of the high-priority queue (guaranteed forward progress). Threads start in low-priority mode.

---

## 2. Register File, SR Bits, VPU Registers & ABI `[p. 8–9, 12, 16–18, 40–41]`

### 2.1 Thread Registers (per hardware thread) `[p. 8–9, 18]`

| Reg | No. | Type | Function / Hardware Usage |
|---|---:|---|---|
| `r0`–`r9` | 0–9 | Operand | General-purpose 32-bit operand registers |
| `r10` | 10 | Operand | General-purpose + implicit for `VEQCR`, `VEQDR` (dest), `VLADDD` (base address) `[p. 267–268, 275]` |
| `r11` | 11 | Operand | General-purpose + implicit for `BLAT`, `LDAWCP`, `LDWCPL`, `LDAPF`, `LDAPB`, `GETED`, `GETET`, `GETID`, `GETKEP`, `GETKSP`, `GETSR`, `SETV`, `SETEV`, `SETKEP`, `PREFETCH`, `VGETC`, `VSETC`, `VLDR`, `VSTC` `[p. 14, 16, 41, 121–130, 212–213, 222]` |
| `cp` | 12 | Access | Constant Pool Pointer (base for `LDWCP`/`LDWCPL`/`LDAWCP`/`BLACP`; word-aligned) |
| `dp` | 13 | Access | Data Pointer (base for `LDWDP`/`STWDP`/`LDAWDP`/`EXTDP`; word-aligned) |
| `sp` | 14 | Access | Stack Pointer (word-aligned; **8-byte / double-word aligned** for `LDDSP`/`STDSP` `[p. 15, 162, 234]`) |
| `lr` | 15 | Access | Link Register (`bit 0` saves/restores `sr[di]` across `BL*`/`RETSP` `[p. 12, 16]`) |
| `pc` | 16 | Control | Program Counter (during execution points to *next* instruction; current = `pc_old` `[p. 12]`; 16-bit aligned in SI, **32-bit aligned in DI** `[p. 11]`) |
| `sr` | 17 | Control | Status Register (see bit table below) |
| `spc` | 18 | Exception | Saved PC (saved/restored at `sp+4` via `STSPC`/`LDSPC`) `[p. 166, 237]` |
| `ssr` | 19 | Exception | Saved SR (saved/restored at `sp+8` via `STSSR`/`LDSSR`) `[p. 167, 238]` |
| `et` | 20 | Exception | Exception Type (saved/restored at `sp+16` via `STET`/`LDET`) `[p. 163, 235]` |
| `ed` | 21 | Exception | Exception Data / Event Environment (loaded from `SETEV` on event) `[p. 31, 212]` |
| `sed` | 22 | Exception | Saved Exception Data (saved/restored at `sp+12` via `STSED`/`LDSED`) `[p. 165, 236]` |
| `kep` | 23 | Kernel | Kernel Entry Pointer (exception vector `kep+0`, kcall `kep+64`, interrupt vector via `SETV`) `[p. 33–34, 140]` |
| `ksp` | 24 | Kernel | Kernel Stack Pointer (`KENTSP`/`KRESTSP`) `[p. 142–143]` |

> **Thread Initialization** `[p. 18–19]`: Newly allocated threads start with `sr[waiting]=1` and all other `sr` bits `=0`. `pc` must be initialized (`TINITPC`); `dp`, `sp`, `cp` retain prior values across `FREER`/`GETR`.

### 2.2 Status Register `sr` `[p. 9, 31, 220]` `[XU316 p. 59]`

| Bit | Name | Mask | Description | Writable via `SETSR`/`CLRSR`? |
|---:|---|---:|---|---|
| 0 | `eeble` | `0x0001` | Event enable (1 = events enabled) | Yes `[p. 220]` |
| 1 | `ieble` | `0x0002` | Interrupt enable (1 = interrupts enabled) | Yes `[p. 220]` |
| 2 | `inenb` | `0x0004` | Thread is in an event-enabling sequence | Yes `[p. 220]` |
| 3 | `inint` | `0x0008` | Thread is in interrupt mode | Read / HW & kernel managed |
| 4 | `ink` | `0x0010` | Thread is in kernel mode | Read / HW & kernel managed |
| 5 | *reserved* | `0x0020` | Reserved (do not use) `[p. 9]` | No |
| 6 | `waiting` | `0x0040` | Thread waiting to execute current instruction | HW status |
| 7 | `fast` | `0x0080` | Fast I/O mode (continuous re-issue without descheduling) | Yes `[p. 31]` |
| 8 | `di` | `0x0100` | Dual-issue mode (1 = dual-issue, 0 = single-issue) | Via `DUALENTSP`/`ENTSP`/`RETSP` `[p. 12]` |
| 9 | `kedi` | `0x0200` | Switch to dual-issue on kernel entry | Yes `[p. 31]` |
| 10 | `hipri` | `0x0400` | High-priority mode | Yes `[p. 31]` |

*(Note: `SETSR` p. 220 prose lists EEBLE/IEBLE/INENB, whereas Ch. 17 p. 31 also lists HIPRI, FAST, and KEDI as valid operands for `SETSR`/`CLRSR`/`GETSR`.)*

### 2.3 Vector Unit (VPU) Registers `[p. 40–41, 44, 273, 288]` `[XU316 p. 5]`

Each hardware thread has a dedicated set of vector registers of width `bpv = 256` bits (32 bytes) on XU316:

| Reg | Width | Role & Implicit Usage |
|---|---:|---|
| `vC` | 256 bit | Coefficient / Kernel vector (`VLDC`, `VSTC`, `VCM*`, `VLMACC`, `VLMACCR`, `VLMACCR1`, `VEQCR`) |
| `vD` | 256 bit | Data vector / Accumulator high-part / headroom (`VLDD`, `VSTD`, `VLADDD`, `VCM*`, `VLADSB`, `VFTT*`, `VLMACC*`, `VLSAT`, `VADDDR`, `VCLRDR`, `VEQDR`) |
| `vR` | 256 bit | Result / Output vector / Accumulator low-part (`VLDR`, `VSTR`, `VSTRPV`, `VLADD`, `VLSUB`, `VLMUL`, `VLASHR`, `VCM*`, `VLADSB`, `VFTF*`, `VLMACC*`, `VLSAT`, `VADDDR`, `VCLRDR`, `VPOS`, `VSIGN`, `VDEPTH*`, `VEQ*`) |
| `vCTRL` | 12 bit | Control & headroom register; read/written via `r11` with `VGETC`/`VSETC` `[p. 40–41, 273, 288]` |

**`vCTRL` Bit Layout `[p. 40–41]`**:

| Bits | Field | Constants / Values | Effect |
|---|---|---|---|
| `5..0` | Magnitude (`vH`) | `0..32` | Max number of significant bits (differing from sign bit) seen on `VSTR`/`VSTD`/`VSTC`. `VSETC` sets `vH <- mkmsk(32 - r11[5:0])`; `VGETC` returns `clz(vH)` in `r11[5:0]` `[p. 273, 288]`. |
| `7..6` | Shift | `0` = `VEC_SH0`, `1` = `VEC_SHL` (×2), `2` = `VEC_SHR` (×½) | Implicit shift applied on `VLADSB`, `VFTFF`, `VFTFB`, `VFTTF`, `VFTTB` `[p. 40, 44]`. |
| `11..8` | Type | `0` = `VSETCTRL_TYPE_INT32` (8 elem, `bpe=32`, default)<br>`1` = `VSETCTRL_TYPE_INT16` (16 elem, `bpe=16`)<br>`2` = `VSETCTRL_TYPE_INT8` (32 elem, `bpe=8`) | Element width `bpe` and element count `epv = 256/bpe`. Unknown type resets to `0` (`INT32`) `[p. 40, 288]`. 1-bit supported via `VLMACCR1` (256 elem) and `VDEPTH1`. |

**VPU Accumulator Precision (`vD:vR`) `[p. 44–45]`**:
- `INT8` / `INT16`: both `vD` and `vR` hold 16-bit halves per accumulator = **32-bit full precision** with saturation.
- `INT32`: `vR` holds 32-bit, `vD` holds **8-bit headroom** (`vac=8`, upper 24 bits of `vD` replicate the sign bit); products are shifted down by `bpe-2 = 30` bits (Q1.30 / bit 30 = 1.0) `[p. 42, 44]`.

### 2.4 Hardware Calling Mechanics & ABI `[p. 12, 16–17]`

- **ISA Hardware Support** `[p. 16–17]`:
  - `BLRF`/`BLRB`/`BLACP`/`BLAT`/`BLA`: saves `lr <- pc | sr[di]` (bit 0 = dual-issue flag).
  - `ENTSP u16` / `DUALENTSP u16`: if `u16 > 0`, saves `mem[sp] <- lr`, `sp <- sp - u16*4`; sets `sr[di] <- 0` (SI) or `1` (DI).
  - `RETSP u16`: if `u16 > 0`, `sp <- sp + u16*4`, `lr <- mem[sp]`; restores `sr[di] <- lr & 1`, `pc <- lr & ~1`.
- **ABI Note**: `XM-014007-PS` does *not* specify the C/xC compiler register convention (caller/callee-saved split). (Standard XTC/xCORE ABI outside the manual: `r0`–`r3` = args/return values/caller-saved; `r4`–`r10` = callee-saved; `r11` = scratch/implicit; `sp` 8-byte aligned on call for `LDDSP`/`STDSP`.)

---

## 3. Dual-Issue Rules (CRITICAL) `[p. 11–12, 16–17, 337–342]`

### 3.1 Packet Format, Lanes & Alignment Requirements `[p. 11–12, 16–17]`

- **Two pipeline lanes**:
  - **Memory lane (`M`)**: Memory accesses, branches/calls, 16-bit VPU instructions, basic ALU.
  - **Resource lane (`R`)**: Resource instructions (port/channel/timer/sync/event), basic ALU.
- **32-bit Issue Slot (4-byte aligned)** `[p. 11]`:
  - In dual-issue mode (`sr[di] = 1`), **PC is always 32-bit aligned** (`4n`) and points to a 32-bit issue slot (not an individual 16-bit instruction):
    - **Bytes `4n+0..4n+1` (low halfword)**: 16-bit instruction for **Resource lane (`R`)**.
    - **Bytes `4n+2..4n+3` (high halfword)**: 16-bit instruction for **Memory lane (`M`)**.
    - **Or** a single **32-bit long instruction** in `4n+0..4n+3` occupying **both lanes (`M and R`)**.
  - In single-issue mode (`sr[di] = 0`), 16-bit-aligned (unaligned) 32-bit instructions are permitted `[p. 12]`.
  - **Branch/Call Scaling**: Relative offsets (`BR*`, `BLR*`, `LDAP*`) are scaled by `iw` (`iw=4` in DI, `iw=2` in SI) `[p. 12, 16]`.
- **Function Entry (`ENTSP`/`DUALENTSP`)** `[p. 17]`:
  - SI function callable from DI: must begin with a 32-bit-aligned long `ENTSP`, or a 32-bit-aligned short `ENTSP` paired with an R-lane instruction.
  - DI function: must begin with a 32-bit-aligned long `DUALENTSP`, or a short `DUALENTSP` placed in bytes `4n+2..4n+3` (M-lane) paired with an R-lane instruction in `4n+0..4n+1`. A short `DUALENTSP` in the low 16 bits executed in SI mode raises a **PC-misalignment exception** on the following instruction `[p. 17]`.

### 3.2 Lane Classes & Pairing Matrix `[p. 11, 338–342]`

| Class | Size | Legal Pairings in Same 32-bit Slot |
|---|---:|---|
| **`M`** (`MEMORY_LANE`) `[p. 339]` | 16 bit | Pairs with **`R`** or **`M or R`** (placed in M-lane, bytes `4n+2..4n+3`). **Never** with another `M`. |
| **`R`** (`RESOURCE_LANE`) `[p. 340]` | 16 bit | Pairs with **`M`** or **`M or R`** (placed in R-lane, bytes `4n+0..4n+1`). **Never** with another `R`. |
| **`M or R`** (`MEMORY_OR_RESOURCE_LANE`) `[p. 341]` | 16 bit | Pairs with **`M`**, **`R`**, or another **`M or R`** (two ALU ops/cycle!). |
| **`M and R`** (`MEMORY_AND_RESOURCE_LANE`) `[p. 342]` | 32 bit | Occupies the entire 32-bit slot alone. **Never pairable** (includes all `PFIX`-prefixed 32-bit variants of `ru6`/`u6`/`u10`, i.e., `u16 >= 64` or `u20 >= 1024`). |

### 3.3 Forbidden Combinations, Stalls & Exceptions in Dual-Issue `[p. 11–12, 337]`

1. **Overlapping destination registers (WAW conflict)** `[p. 11]`: If both instructions in a dual-issue pair write the same destination register (including implicit registers like `r11`) -> **exception** (destinations must be disjoint).
2. **Same exclusive lane**: `M + M` or `R + R` cannot be encoded (only 1 M-slot + 1 R-slot per 32-bit packet).
3. **32-bit instruction in a pair**: Any `M and R` instruction (and any 16-bit instruction whose immediate requires `PFIX`, i.e., `u16 >= 64` or `u20 >= 1024`) consumes the entire 32-bit slot.
4. **Resource stall** `[p. 11]`: If the R-lane stalls/pauses the thread, the M-lane stalls as well. If an interrupt or exception fires while stalled, no registers are overwritten and `spc` points to the full issue slot for re-execution.
5. **Dual-issue exception semantics** `[p. 11–12, 337]`:
   - Exception in one lane -> the other lane's instruction is aborted (`et` is ORed with `ET_IOLANE = 16` if the fault occurred in the R-lane `[p. 337]`).
   - Exception in *both* lanes -> only one exception is reported, both are aborted, **but any memory store in progress completes** `[p. 11–12]`.
6. **XTC Assembler Syntax (`{ inst1 ; inst2 }`)**: *(Note: textual assembly syntax is not defined in `XM-014007-PS`, but in XMOS XTC assembler, dual-issue pairs are written in braces `{ inst1 ; inst2 }` under `.issue_mode dual`; the assembler automatically places the M-lane op in high 16 bits (`4n+2..4n+3`) and the R-lane op in low 16 bits (`4n+0..4n+1`), padding unpaired 16-bit ops with `NOP`.)*

### 3.4 Complete Lane Map (Quick Reference) `[p. 339–342]`

- **`M` (16-bit, Memory lane only)** `[p. 339]`:
  `BAU`, `BLA`, `BLACP(u10<1024)`, `BLAT(u6<64)`, `BLRB(u10)`, `BLRF(u10)`, `BRBF(u6)`, `BRBT(u6)`, `BRBU(u6)`, `BRFF(u6)`, `BRFT(u6)`, `BRFU(u6)`, `BRU`, `DGETREG`, `DUALENTSP(u6)`, `ENTSP(u6)`, `FENAN`, `FLUSH`, `INVALIDATE`, `KCALL`, `KCALLI(u6)`, `KENTSP(u6)`, `LD8U`, `LD16S`, `LDET`, `LDSED`, `LDSPC`, `LDSSR`, `LDW`, `LDWI`, `LDWCP(u6)`, `LDWCPL(u10)`, `LDWDP(u6)`, `LDWSP(u6)`, `PREFETCH`, `RETSP(u6)`, `SETCP`, `SETDP`, `SETKEP`, `SETSP`, `STET`, `STSED`, `STSPC`, `STSSR`, `STWI`, `STWDP(u6)`, `STWSP(u6)` + **all 16-bit VPU instructions** (`VCLRDR`, `VADDDR`, `VCMCI`, `VCMCR`, `VCMI`, `VCMR`, `VDEPTH1`, `VDEPTH8`, `VDEPTH16`, `VEQCR`, `VEQDR`, `VFTFB`, `VFTFF`, `VFTTB`, `VFTTF`, `VGETC`, `VLADD`, `VLADDD`, `VLADSB`, `VLDC`, `VLDD`, `VLDR`, `VLMACC`, `VLMACCR`, `VLMACCR1`, `VLMUL`, `VLSAT`, `VLSUB`, `VPOS`, `VSETC`, `VSIGN`, `VSTC`, `VSTD`, `VSTR`).
  > *Optimization tip*: Because nearly all VPU ops are 16-bit `M`-lane, they **dual-issue in 1 cycle alongside pointer/loop-counter scalar ops (`ADD`, `ADDI`, `SUB`, `SUBI`, `LSS`, `EQ`, `SHL`, `SHR`) in the `R`-lane** `[p. 40]`! Also note `STW` (register index) is 32-bit (`M and R`), whereas `STWI` (imm `0..11`) is 16-bit (`M`)!
- **`R` (16-bit, Resource lane only)** `[p. 340]`:
  `CHKCT`, `CHKCTI`, `CLRE`, `CLRPT`, `CLRSR(u6)`, `EDU`, `EEF`, `EET`, `EEU`, `ENDIN`, `FREER`, `FREET`, `GETR`, `GETST`, `GETTS`, `IN`, `INCT`, `INSHR`, `INT`, `MJOIN`, `MSYNC`, `OUT`, `OUTCT`, `OUTCTI`, `OUTSHR`, `OUTT`, `PEEK`, `SETCI(u6)`, `SETD`, `SETEV`, `SETPSC`, `SETPT`, `SETSR(u6)`, `SETV`, `SSYNC`, `SYNCR`, `TESTCT`, `TESTWCT`, `TSTART`, `WAITEF`, `WAITET`, `WAITEU`.
- **`M or R` (16-bit, either lane — 2 per cycle possible)** `[p. 341]`:
  `ADD`, `ADDI`, `AND`, `ANDNOT`, `BITREV`, `BYTEREV`, `CLS`, `CLZ`, `DCALL`, `ECALLF`, `ECALLT`, `ELATE`, `EQ`, `EQI`, `EXTDP(u6)`, `EXTSP(u6)`, `GETED`, `GETET`, `GETID`, `GETKEP`, `GETKSP`, `GETSR(u6)`, `GETTIME`, `LDAPB(u10)`, `LDAPF(u10)`, `LDAWCP(u6)`, `LDAWDP(u6)`, `LDAWSP(u6)`, `LDC(u6)`, `LSS`, `LSU`, `MKMSK`, `MKMSKI`, `NEG`, `NOP`, `NOT`, `OR`, `SEXT`, `SEXTI`, `SHL`, `SHLI`, `SHR`, `SHRI`, `SUB`, `SUBI`, `ZEXT`, `ZEXTI`.
- **`M and R` (32-bit, both lanes — non-pairable)** `[p. 342]`:
  All `l3r`, `l2rus`, `l2r`, `lr2r`, `l0r`, `l4r`, `l3rus`, `l4rus`, `l5r`, `l6r` instructions (including `ASHR/I`, `CRC*`, `DIV*`, `REM*`, `LDIVU`, `FADD/FSUB/FMUL/FMACC/F*`, `LDD/LDDI/LDDSP`, `STD/STDI/STDSP`, `STW`, `ST8`, `ST16`, `LDA16*`, `LDAWB*`, `LDAWF*`, `LADD`, `LSUB`, `LMUL`, `MACCS`, `MACCU`, `LSATS`, `LEXTRACT`, `LINSERT`, `MUL`, `XOR`, `XOR4`, `ZIP`, `UNZIP`, `VLASHR`, `VSTRPV`, `DVLD`, `DVST`, `INPW`, `OUTPW/I`, `SETCLK/SETRDY/SETTW/SETN/SETPS/SETC`, `GETD/GETN/GETPS`, `TESTLCL`, `TINIT*`, `TSETR/TSETMR`, `KRET/KRESTSP/DRET/DENTSP/DRESTSP`) plus all `PFIX`-prefixed `lu6`/`lru6`/`lu10` variants.

---

## 4. Complete Instruction Set Reference (All 250 XS3 Instructions) `[p. 47–325, 338–342]`

### Common Operand & Cycle Rules `[p. 10, 12, 47–48, 302–325]` `[XU316 p. 5]`
- **Cycle Count (Thread Cycles)**: Every instruction executes in **1 thread cycle** `[XU316 p. 5]` with these exact exceptions:
  - `DIVS`, `DIVU`, `REMS`, `REMU`, `LDIVU`: **up to `bpw` (32) thread cycles**, shared divide unit across threads `[p. 84–85, 164, 200–201]`.
  - `BLACP`, `BLAT`, `RETSP` (data access + branch): **1 + possibly 1** thread cycle (empty instr buffer causes fetch no-op) `[p. 10, 58–59]`.
  - Blocking resource ops (`IN`, `OUT`, `INT`, `OUTT`, `INCT`, `OUTCT*`, `CHKCT*`, `INPW`, `OUTPW*`, `INSHR`, `OUTSHR`, `TESTCT`, `TESTWCT`, `ENDIN`, `SYNCR`, `FREER` on pending-tx chanend, `MSYNC`, `SSYNC`, `MJOIN`, `WAIT*`): **1 cycle if ready**, otherwise pauses thread until ready (`+1` cycle wake-up, or 0 extra in `FAST` mode) `[p. 10–11]`.
  - External / SW-defined memory access (on cache miss): variable latency `[p. 30–31]`.
- **Register sets**: `d,e,s,x,y,v,w,b,i,c,r,t` ∈ `r0..r11`; `D,S` ∈ `r0..r11, cp, dp, sp, lr` `[p. 12]`.
- **Immediate encodings** `[p. 12, 47, 305–312]`:
  - `u_s`: `0..11`.
  - `bitp`: 12 legal values encoded as `u_s` (`0..11`): `{bpw(32), 1, 2, 3, 4, 5, 6, 7, 8, 16, 24, 32}` `[p. 12, 47]`.
  - `u6`/`u16`: `0..63` = 16-bit (no `PFIX`), `64..65535` = 32-bit (`PFIX`, becomes `M and R`).
  - `u10`/`u20`: `0..1023` = 16-bit (no `PFIX`), `1024..1048575` = 32-bit (`PFIX`, becomes `M and R`).
- **Format -> Size**: `0r, 1r, 2r, r2r, 3r, rus, 2rus, u6, ru6, u10` = **16-bit**; all `l*` (`l0r, l2r, lr2r, l3r, l2rus, l3rus, l4r, l4rus, l5r, l6r, lu6, lru6, lu10`) = **32-bit** `[p. 302–325]`.

---

### 4.1 Arithmetic, Logic, Shift & Bit Manipulation (Scalar) `[p. 15–16, 36–38, 49–301]`

| Mnemonic | Operands | Format | Operation | Cycles | DI-Lane | Constraints / Exceptions / Ref |
|---|---|---|---|---|---|---|
| `ADD` | `d, x, y` | `3r` | `d <- (x + y) mod 2^32` | 1 | `M or R` | `r0..r11` `[p. 49]` |
| `ADDI` | `d, x, u_s` | `2rus` | `d <- (x + u_s) mod 2^32` | 1 | `M or R` | `u_s` ∈ `0..11` `[p. 50]` |
| `SUB` | `d, x, y` | `3r` | `d <- (x - y) mod 2^32` | 1 | `M or R` | `[p. 243]` |
| `SUBI` | `d, x, u_s` | `2rus` | `d <- (x - u_s) mod 2^32` | 1 | `M or R` | `u_s` ∈ `0..11` `[p. 244]` |
| `NEG` | `d, s` | `2r` | `d <- -s` (two's complement) | 1 | `M or R` | `[p. 187]` |
| `AND` | `d, x, y` | `3r` | `d <- x & y` | 1 | `M or R` | `[p. 51]` |
| `ANDNOT` | `d, s` | `2r` | `d <- d & ~s` (note `d` is both src & dest) | 1 | `M or R` | `[p. 14, 52]` |
| `OR` | `d, x, y` | `3r` | `d <- x \| y` | 1 | `M or R` | `[p. 190]` |
| `NOT` | `d, s` | `2r` | `d <- ~s` | 1 | `M or R` | `[p. 189]` |
| `XOR` | `d, x, y` | `l3r` | `d <- x @ y` | 1 | `M and R` | 32-bit! Non-dual-issuable `[p. 297]` |
| `XOR4` | `d, e, x, y, v` | `l5r` | `d <- x @ y @ e @ v` | 1 | `M and R` | 4-input XOR `[p. 298]` |
| `EQ` | `c, x, y` | `3r` | `c <- (x == y)` (1/0) | 1 | `M or R` | `[p. 100]` |
| `EQI` | `c, x, u_s` | `2rus` | `c <- (x == u_s)` (1/0) | 1 | `M or R` | `u_s` ∈ `0..11` `[p. 101]` |
| `LSS` | `c, x, y` | `3r` | `c <- (x <_s y)` (signed, 1/0) | 1 | `M or R` | `[p. 177]` |
| `LSU` | `c, x, y` | `3r` | `c <- (x <_u y)` (unsigned, 1/0) | 1 | `M or R` | `[p. 178]` |
| `SHL` | `d, x, y` | `3r` | `d <- x << y`; **if `y < 0`: arith shift right `-y`** (XS3) | 1 | `M or R` | `y >= 32 -> 0` `[p. 15, 225]` |
| `SHLI` | `d, x, bitp` | `2rus` | `d <- x << bitp` | 1 | `M or R` | `bitp` ∈ `{1..8,16,24,32}` `[p. 226]` |
| `SHR` | `d, x, y` | `3r` | `d <- x >>_u y`; **if `y < 0`: logical shift left `-y`** (XS3) | 1 | `M or R` | `y >= 32 -> 0` `[p. 15, 227]` |
| `SHRI` | `d, x, bitp` | `2rus` | `d <- x >>_u bitp` | 1 | `M or R` | `bitp` ∈ `{1..8,16,24,32}` `[p. 228]` |
| `ASHR` | `d, x, y` | `l3r` | `d <- x >>_s y`; **if `y < 0`: shift left `-y`** (XS3) | 1 | `M and R` | 32-bit `[p. 15, 53]` |
| `ASHRI` | `d, x, bitp` | `l2rus` | `d <- x >>_s bitp` | 1 | `M and R` | 32-bit; `bitp` `[p. 54]` |
| `MKMSK` | `d, s` | `2r` | `d <- (1<<s)-1` (if `s>=32`: `~0`) | 1 | `M or R` | `[p. 183]` |
| `MKMSKI` | `d, bitp` | `rus` | `d <- (1<<bitp)-1` | 1 | `M or R` | `bitp` `[p. 184]` |
| `SEXT` | `d, s` | `2r` | `d <- sext(d, s)` (in-place) | 1 | `M or R` | `s<=0 \|\| s>=32`: no-op `[p. 223]` |
| `SEXTI` | `d, bitp` | `rus` | `d <- sext(d, bitp)` (in-place) | 1 | `M or R` | `bitp` `[p. 224]` |
| `ZEXT` | `d, s` | `2r` | `d <- zext(d, s)` (in-place) | 1 | `M or R` | `[p. 299]` |
| `ZEXTI` | `s, bitp` | `rus` | `s <- zext(s, bitp)` (in-place) | 1 | `M or R` | `bitp` `[p. 300]` |
| `BITREV` | `d, s` | `2r` | Bit-reverse 32 bits `s -> d` | 1 | `M or R` | `[p. 56]` |
| `BYTEREV` | `d, s` | `2r` | Byte-reverse 4 bytes `s -> d` | 1 | `M or R` | `[p. 69]` |
| `CLZ` | `d, s` | `2r` | Count Leading Zeros (`0 -> 32`) | 1 | `M or R` | `[p. 76]` |
| `CLS` | `d, s` | `2r` | Count Leading Sign bits (`0/-1 -> 32`, new in XS3) | 1 | `M or R` | `[p. 4, 15, 74]` |
| `ZIP` | `d, e, s` | `l2rus` | Interleave `d,e` in `2^s`-bit chunks -> `d:e` (in-place) | 1 | `M and R` | `s` ∈ `0..11` (bit..16-bit) `[p. 301]` |
| `UNZIP` | `d, e, s` | `l2rus` | De-interleave `d:e` in `2^s`-bit chunks -> `d,e` (in-place) | 1 | `M and R` | `s` ∈ `0..11` `[p. 257]` |
| `MUL` | `d, x, y` | `l3r` | `d <- (x * y) mod 2^32` | 1 | `M and R` | 32×32->32 `[p. 186]` |
| `DIVS` | `d, x, y` | `l3r` | `d <- x //_s y` (round toward 0) | **≤32** | `M and R` | Shared div unit; `ET_ARITHMETIC` on `y=0` or `INT_MIN/-1` `[p. 84]` |
| `DIVU` | `d, x, y` | `l3r` | `d <- x //_u y` | **≤32** | `M and R` | Shared div unit; `ET_ARITHMETIC` on `y=0` `[p. 85]` |
| `REMS` | `d, x, y` | `l3r` | `d <- x %_s y` | **≤32** | `M and R` | Shared div unit; `ET_ARITHMETIC` on `y=0` or `INT_MIN%-1` `[p. 200]` |
| `REMU` | `d, x, y` | `l3r` | `d <- x %_u y` | **≤32** | `M and R` | Shared div unit; `ET_ARITHMETIC` on `y=0` `[p. 201]` |
| `LADD` | `d, e, x, y, v` | `l5r` | `r = x+y+v[0]; d <- r[31:0]; e <- r[32]` | 1 | `M and R` | `d`=sum, `e`=carry-out, `v[0]`=carry-in `[p. 145]` |
| `LSUB` | `d, e, x, y, v` | `l5r` | `r = x-y-v[0]; d <- r[31:0]; e <- r[32]` | 1 | `M and R` | `d`=diff, `e`=borrow-out, `v[0]`=borrow-in `[p. 179]` |
| `LMUL` | `d, e, x, y, v, w` | `l6r` | `d:e <- x*y + v + w` (unsigned 64-bit, cannot overflow) | 1 | `M and R` | `d`=hi, `e`=lo; 6 regs `r0..r11` `[p. 176]` |
| `LDIVU` | `d, e, x, y, v` | `l5r` | `d <- (v:x)//y; e <- (v:x)%y` (unsigned) | **≤32** | `M and R` | `ET_ARITHMETIC` if `y=0 \|\| v>=y` `[p. 164]` |
| `MACCS` | `d, e, x, y` | `l4r` | `d:e <- (d:e) +_s (x *_s y)` (signed 64-bit acc) | 1 | `M and R` | `d`(hi),`e`(lo) are both src & dest `[p. 180]` |
| `MACCU` | `d, e, x, y` | `l4r` | `d:e <- (d:e) +_u (x *_u y)` (unsigned 64-bit acc) | 1 | `M and R` | `d`(hi),`e`(lo) are both src & dest `[p. 181]` |
| `LSATS` | `d, x, y` | `l3r` | Saturate signed `d:x` to `[-2^(y+32), 2^(y+32)-1]` | 1 | `M and R` | Used between `MACCS` and `LEXTRACT` `[p. 203]` |
| `LEXTRACT` | `d, l, r, x, bitp` | `l4rus` | `d <- (l:r)[bitp+x-1..x]` (sign-ext if `>64`, 0 if `x<0`) | 1 | `M and R` | `x` signed; `bitp` `[p. 37, 174]` |
| `LINSERT` | `d, e, x, s, bitp` | `l4rus` | Insert `bitp` bits from `x` into `d:e` at pos `s` (`0..31`) | 1 | `M and R` | `d,e` both src & dest; `bitp` `[p. 175]` |
| `CRC` | `d, x, p` | `l3r` | 32-step CRC32: fold word `x` with poly `p` into `d` | 1 | `M and R` | `d` both src & dest `[p. 78]` |
| `CRC8` | `d, x, e, p` | `l4r` | 8-step CRC over `e[7:0]` into `d`; `x <- e >> 8` | 1 | `M and R` | `d` src/dest, `x` dest `[p. 77]` |
| `CRCN` | `x, d, p, n` | `l4r` | `min(n,32)`-step CRC over `d` with poly `p` into `x` | 1 | `M and R` | `x` src/dest `[p. 80]` |
| `CRC32_INC` | `d, a, x, p, bitp` | `l4rus` | 32-step CRC + simultaneous `a <- a + bitp` | 1 | `M and R` | `d,a` src/dest `[p. 79]` |
| `NOP` | — | `0r` | No operation | 1 | `M or R` | `[p. 188]` |

---

### 4.2 Floating-Point (IEEE-754 Single Precision, roundTiesToEven) `[p. 38–39, 104–119]`

| Mnemonic | Operands | Format | Operation | Cycles | DI-Lane | Constraints / Exceptions / Ref |
|---|---|---|---|---|---|---|
| `FADD` | `d, x, y` | `l3r` | `d <- x + y` | 1 | `M and R` | NaN propagated with Q-bit (bit 22) `[p. 39, 104]` |
| `FSUB` | `d, x, y` | `l3r` | `d <- x - y` | 1 | `M and R` | `[p. 118]` |
| `FMUL` | `d, x, y` | `l3r` | `d <- x * y` | 1 | `M and R` | `[p. 113]` |
| `FMACC` | `d, z, x, y` | `l4r` | `z <- d + x * y` (fused, rounded only after add) | 1 | `M and R` | **NOTE operand order**: dest is 2nd operand `z`! `[p. 110]` |
| `FEQ` | `d, l, r` | `l3r` | `d <- (l == r)` (1/0, never traps) | 1 | `M and R` | `[p. 106]` |
| `FGT` | `d, l, r` | `l3r` | `d <- (l > r)` (1/0, never traps) | 1 | `M and R` | `[p. 107]` |
| `FLT` | `d, l, r` | `l3r` | `d <- (l < r)` (1/0, never traps) | 1 | `M and R` | `[p. 108]` |
| `FUN` | `d, l, r` | `l3r` | `d <- unordered(l, r)` (1/0) | 1 | `M and R` | `[p. 119]` |
| `FENAN` | `s` | `1r` | If `isNaN(s)` -> `ET_ARITHMETIC` | 1 | `M` | 16-bit M-lane `[p. 105]` |
| `FSPEC` | `d, x` | `l2r` | Classify: `0:+num, 1:+0, 2:+inf, 3:sNaN, 4:-num, 5:-0, 6:-inf, 7:qNaN` | 1 | `M and R` | `[p. 38, 117]` |
| `FMANT` | `d, x` | `l2r` | Extract normalized mantissa (incl. implicit `1<<23`) | 1 | `M and R` | `ET_ARITHMETIC` on NaN/Inf `[p. 112]` |
| `FSEXP` | `s, e, x` | `l3r` | `s <- sign(x)` (0/1); `e <- unbiased exp(x)` | 1 | `M and R` | `ET_ARITHMETIC` on NaN/Inf `[p. 116]` |
| `FMAKE` | `d, s, e, m_h, m_l` | `l5r` | Build FP `(-1)^(s&1) * (m_h:m_l) * 2^-23 * 2^e` | 1 | `M and R` | `FSEXP`+`FMANT`+`FMAKE` = identity `[p. 111]` |

---

### 4.3 Memory Access, Address Calculation & Cache `[p. 13–15, 30, 109–242]`

| Mnemonic | Operands | Format | Operation | Cycles | DI-Lane | Alignment / Constraints / Ref |
|---|---|---|---|---|---|---|
| `LDW` | `d, b, i` | `3r` | `d <- mem[b + i*4]` | 1 | `M` | 4-byte align (`ET_LOAD_STORE`) `[p. 168]` |
| `LDWI` | `d, b, u_s` | `2rus` | `d <- mem[b + u_s*4]` | 1 | `M` | `u_s` ∈ `0..11`; 4-byte align `[p. 169]` |
| `LDWSP` | `D, u16` | `ru6`/`lru6` | `D <- mem[sp + u16*4]` | 1 | `M` / `M&R` | `D` ∈ `r0..r11,cp,dp,sp,lr`; `u16<64` -> `M` `[p. 173]` |
| `LDWDP` | `D, u16` | `ru6`/`lru6` | `D <- mem[dp + u16*4]` | 1 | `M` / `M&R` | `u16<64` -> `M` `[p. 172]` |
| `LDWCP` | `D, u16` | `ru6`/`lru6` | `D <- mem[cp + u16*4]` | 1 | `M` / `M&R` | `u16<64` -> `M` `[p. 170]` |
| `LDWCPL` | `u20` | `u10`/`lu10` | `r11 <- mem[cp + u20*4]` | 1 | `M` / `M&R` | Implicit `r11`; `u20<1024` -> `M` `[p. 171]` |
| `LD16S` | `d, b, i` | `3r` | `d <- sext(mem16[b + i*2], 16)` | 1 | `M` | 2-byte align `[p. 147]` |
| `LD8U` | `d, b, i` | `3r` | `d <- zext(mem8[b + i], 8)` | 1 | `M` | Byte-aligned `[p. 146]` |
| `LDD` | `d, e, b, i` | `l4r` | `d <- mem[b+i*8]; e <- mem[b+i*8+4]` | 1 | `M and R` | **8-byte align on `b`** (`ET_LOAD_STORE`) `[p. 160]` |
| `LDDI` | `d, e, b, u_s` | `l3rus` | `d <- mem[b+u_s*8]; e <- mem[b+u_s*8+4]` | 1 | `M and R` | **8-byte align on `b`**; `u_s` ∈ `0..11` `[p. 161]` |
| `LDDSP` | `d, e, u_s` | `l2rus` | `d <- mem[sp+u_s*8]; e <- mem[sp+u_s*8+4]` | 1 | `M and R` | **8-byte align on `sp`**; `u_s` ∈ `0..11` `[p. 162]` |
| `STW` | `s, b, i` | `l3r` | `mem[b + i*4] <- s` | 1 | `M and R` | **NOTE: 32-bit!** 4-byte align `[p. 239]` |
| `STWI` | `s, b, u_s` | `2rus` | `mem[b + u_s*4] <- s` | 1 | `M` | **16-bit M-lane!** `u_s` ∈ `0..11`; 4-byte align `[p. 240]` |
| `STWSP` | `S, u16` | `ru6`/`lru6` | `mem[sp + u16*4] <- S` | 1 | `M` / `M&R` | `S` ∈ `r0..lr`; `u16<64` -> `M` `[p. 242]` |
| `STWDP` | `S, u16` | `ru6`/`lru6` | `mem[dp + u16*4] <- S` | 1 | `M` / `M&R` | `u16<64` -> `M` `[p. 241]` |
| `ST16` | `s, b, i` | `l3r` | `mem16[b + i*2] <- s[15:0]` | 1 | `M and R` | 2-byte align `[p. 231]` |
| `ST8` | `s, b, i` | `l3r` | `mem8[b + i] <- s[7:0]` | 1 | `M and R` | Byte-aligned `[p. 230]` |
| `STD` | `d, e, b, i` | `l4r` | `mem[b+i*8]<-d; mem[b+i*8+4]<-e` | 1 | `M and R` | **8-byte align on `b`** `[p. 232]` |
| `STDI` | `d, e, b, u_s` | `l3rus` | `mem[b+u_s*8]<-d; mem[b+u_s*8+4]<-e` | 1 | `M and R` | **8-byte align on `b`**; `u_s` ∈ `0..11` `[p. 233]` |
| `STDSP` | `d, e, u_s` | `l2rus` | `mem[sp+u_s*8]<-d; mem[sp+u_s*8+4]<-e` | 1 | `M and R` | **8-byte align on `sp`**; `u_s` ∈ `0..11` `[p. 234]` |
| `LDC` | `D, u16` | `ru6`/`lru6` | `D <- u16` | 1 | `M or R` / `M&R` | `D` ∈ `r0..lr`; `u16<64` -> `M or R` `[p. 159]` |
| `LDAWSP` | `D, u16` | `ru6`/`lru6` | `D <- sp + u16*4` | 1 | `M or R` / `M&R` | `u16<64` -> `M or R` `[p. 158]` |
| `LDAWDP` | `D, u16` | `ru6`/`lru6` | `D <- dp + u16*4` | 1 | `M or R` / `M&R` | `u16<64` -> `M or R` `[p. 155]` |
| `LDAWCP` | `u16` | `u6`/`lu6` | `r11 <- cp + u16*4` | 1 | `M or R` / `M&R` | Implicit `r11`; `u16<64` -> `M or R` `[p. 154]` |
| `LDAPF` | `u20` | `u10`/`lu10` | `r11 <- pc + u20*iw` | 1 | `M or R` / `M&R` | Implicit `r11`; `u20<1024` -> `M or R` `[p. 151]` |
| `LDAPB` | `u20` | `u10`/`lu10` | `r11 <- pc - u20*iw` | 1 | `M or R` / `M&R` | Implicit `r11`; `u20<1024` -> `M or R` `[p. 150]` |
| `LDAWF` | `d, b, i` | `l3r` | `d <- b + i*4` | 1 | `M and R` | `[p. 156]` |
| `LDAWB` | `d, b, i` | `l3r` | `d <- b - i*4` | 1 | `M and R` | `[p. 152]` |
| `LDAWFI` | `d, b, u_s` | `l2rus` | `d <- b + u_s*4` | 1 | `M and R` | `u_s` ∈ `0..11` `[p. 157]` |
| `LDAWBI` | `d, b, u_s` | `l2rus` | `d <- b - u_s*4` | 1 | `M and R` | `u_s` ∈ `0..11` `[p. 153]` |
| `LDA16F` | `d, b, i` | `l3r` | `d <- b + i*2` | 1 | `M and R` | `[p. 149]` |
| `LDA16B` | `d, b, i` | `l3r` | `d <- b - i*2` | 1 | `M and R` | `[p. 148]` |
| `EXTSP` | `u16` | `u6`/`lu6` | `sp <- sp - u16*4` | 1 | `M or R` / `M&R` | `u16<64` -> `M or R` `[p. 103]` |
| `EXTDP` | `u16` | `u6`/`lu6` | `dp <- dp - u16*4` | 1 | `M or R` / `M&R` | `u16<64` -> `M or R` `[p. 102]` |
| `SETSP` | `s` | `1r` | `sp <- s` | 1 | `M` | `[p. 219]` |
| `SETDP` | `s` | `1r` | `dp <- s` | 1 | `M` | `[p. 211]` |
| `SETCP` | `s` | `1r` | `cp <- s` | 1 | `M` | `[p. 209]` |
| `LDSPC`/`STSPC` | — | `0r` | `spc <-> mem[sp + 4]` | 1 | `M` | Exception context save/restore `[p. 166, 237]` |
| `LDSSR`/`STSSR` | — | `0r` | `ssr <-> mem[sp + 8]` | 1 | `M` | `[p. 167, 238]` |
| `LDSED`/`STSED` | — | `0r` | `sed <-> mem[sp + 12]` | 1 | `M` | `[p. 165, 236]` |
| `LDET`/`STET` | — | `0r` | `et <-> mem[sp + 16]` | 1 | `M` | `[p. 163, 235]` |
| `FLUSH` | — | `0r` | Flush all cache lines (ext/swmem) | 1+ | `M` | `[p. 30, 109]` |
| `INVALIDATE` | — | `0r` | Invalidate all cache lines (ext/swmem) | 1 | `M` | `[p. 30, 139]` |
| `PREFETCH` | — | `0r` | Start cache prefetch of address in `r11` | 1 | `M` | Implicit `r11` `[p. 30, 199]` |

---

### 4.4 Branches, Calls, Stack Frames, Kernel, Exceptions & Debug `[p. 16–17, 31–36, 55–238]`

| Mnemonic | Operands | Format | Operation | Cycles | DI-Lane | Constraints / Ref |
|---|---|---|---|---|---|---|
| `BRFU`/`BRBU` | `u16` | `u6`/`lu6` | `pc <- pc ± u16*iw` | 1 | `M` / `M&R` | `u16<64` -> `M` `[p. 64, 67]` |
| `BRFT`/`BRFF` | `c, u16` | `ru6`/`lru6` | `if c!=0` / `c==0`: `pc <- pc + u16*iw` | 1 | `M` / `M&R` | `u16<64` -> `M` `[p. 65–66]` |
| `BRBT`/`BRBF` | `c, u16` | `ru6`/`lru6` | `if c!=0` / `c==0`: `pc <- pc - u16*iw` | 1 | `M` / `M&R` | `u16<64` -> `M` `[p. 62–63]` |
| `BRU` | `s` | `1r` | `pc <- pc + s_signed * iw` (jump table) | 1 | `M` | `[p. 68]` |
| `BAU` | `s` | `1r` | `pc <- s` | 1 | `M` | `s` must be aligned (`ET_ILLEGAL_PC`) `[p. 55]` |
| `BLRF`/`BLRB` | `u20` | `u10`/`lu10` | `lr <- pc\|di; pc <- pc ± u20*iw` | 1 | `M` / `M&R` | `u20<1024` -> `M` `[p. 60–61]` |
| `BLA` | `s` | `1r` | `lr <- pc\|di; pc <- s` (fetches target directly) | 1 | `M` | No fetch delay `[p. 57]` |
| `BLACP` | `u20` | `u10`/`lu10` | `lr <- pc\|di; pc <- mem[cp + u20*4]` | **1–2** | `M` / `M&R` | Data access -> possible +1 fetch cycle `[p. 58]` |
| `BLAT` | `u16` | `u6`/`lu6` | `lr <- pc\|di; pc <- mem[r11 + u16*4]` | **1–2** | `M` / `M&R` | Implicit `r11`; possible +1 fetch cycle `[p. 59]` |
| `ENTSP` | `u16` | `u6`/`lu6` | If `u16>0`: `mem[sp]<-lr; sp-=u16*4`; `sr[di]<-0` | 1 | `M` / `M&R` | `u16<64` -> `M` `[p. 99]` |
| `DUALENTSP` | `u16` | `u6`/`lu6` | If `u16>0`: `mem[sp]<-lr; sp-=u16*4`; `sr[di]<-1` | 1 | `M` / `M&R` | Short form must be in bytes `4n+2..3` `[p. 17, 88]` |
| `RETSP` | `u16` | `u6`/`lu6` | If `u16>0`: `sp+=u16*4; lr<-mem[sp]`; `di<-lr&1; pc<-lr&~1` | **1–2** | `M` / `M&R` | Data access if `u16>0` `[p. 16, 202]` |
| `ECALLF`/`ECALLT` | `c` | `1r` | If `c==0` / `c!=0`: raise `ET_ECALL` (8) | 1 | `M or R` | `[p. 91–92]` |
| `ELATE` | `s` | `1r` | If `!(s after current_time)`: raise `ET_ECALL` | 1 | `M or R` | `[p. 97]` |
| `KCALL` | `s` | `1r` | Kernel call: `spc<-pc; ssr<-sr; et<-15; sed<-ed; ed<-s; pc<-kep+64` | 1 | `M` | `sr[ink]<-1`, `di<-kedi` `[p. 140]` |
| `KCALLI` | `u16` | `u6`/`lu6` | Same as `KCALL` with `ed <- u16` | 1 | `M` / `M&R` | `u16<64` -> `M` `[p. 141]` |
| `KENTSP` | `u16` | `u6`/`lu6` | `mem[ksp] <- sp; sp <- ksp - u16*4` | 1 | `M` / `M&R` | `u16<64` -> `M` `[p. 142]` |
| `KRESTSP` | `u16` | `lu6` | `ksp <- sp + u16*4; sp <- mem[ksp]` | 1 | `M and R` | Always 32-bit `[p. 143]` |
| `KRET` | — | `l0r` | `pc <- spc; sr <- ssr; ed <- sed` | 1 | `M and R` | `[p. 144]` |
| `SETKEP` | — | `0r` | `kep <- r11` | 1 | `M` | Implicit `r11` `[p. 213]` |
| `GETKEP`/`GETKSP` | — | `0r` | `r11 <- kep` / `r11 <- ksp` | 1 | `M or R` | Implicit `r11` `[p. 124–125]` |
| `GETED`/`GETET`/`GETID` | — | `0r` | `r11 <- ed` / `et` / `tid` | 1 | `M or R` | Implicit `r11` `[p. 121–123]` |
| `GETSR` | `u16` | `u6`/`lu6` | `r11 <- sr & u16` | 1 | `M or R` / `M&R` | Implicit `r11`; `u16<64` -> `M or R` `[p. 130]` |
| `SETSR`/`CLRSR` | `u16` | `u6`/`lu6` | `sr <- sr \| u16` / `sr & ~u16` | 1 | `R` / `M&R` | `u16<64` -> `R` `[p. 75, 220]` |
| `GETPS`/`SETPS` | `d, r` / `r, s` | `l2r`/`lr2r` | Read/write processor status register `PS[r]` | 1 | `M and R` | `ET_ILLEGAL_PS` (6) `[p. 127, 215]` |
| `DCALL` | — | `0r` | Enter debug mode (t0 runs debug handler, others frozen) | 1 | `M or R` | `[p. 36, 81]` |
| `DENTSP`/`DRESTSP` | — | `l0r` | Save/restore `sp <-> dssp` (`sp <- ramend`) | 1 | `M and R` | Debug mode only (`ET_ILLEGAL_INSTRUCTION`) `[p. 82, 86]` |
| `DRET` | — | `l0r` | Return from debug mode (`pc(t0)<-dspc; sr(t0)<-dssr`) | 1 | `M and R` | Debug mode only `[p. 87]` |
| `DGETREG` | `s` | `1r` | `s <- register(dtid, dtreg)` | 1 | `M` | Debug mode only `[p. 83]` |
| `DVLD`/`DVST` | `d, t, r` | `l3r` | Load/store VPU reg `r` (`0:vC,1:vD,2:vR,16:vCTRL`) of thread `t` | 1 | `M and R` | Debug mode only `[p. 41, 89–90]` |

---

### 4.5 Thread, Resource, Channel, Port, Timer & Event Instructions `[p. 17–29, 31–35, 70–296]`

| Mnemonic | Operands | Format | Operation | Cycles | DI-Lane | Constraints / Ref |
|---|---|---|---|---|---|---|
| `GETR` | `d, u_s` | `rus` | Allocate resource type `u_s` (`1:TIMER,2:CHANEND,3:SYNC,4:THREAD,5:LOCK`); `0` if none | 1 | `R` | `[p. 128–129]` |
| `FREER` | `r` | `1r` | Free allocated resource (pauses on chanend with pending tx) | 1* | `R` | `[p. 114]` |
| `GETST` | `d, r` | `2r` | Allocate synchronized slave thread attached to sync `r` | 1 | `R` | `[p. 131]` |
| `TINITPC`, `TINITSP`, `TINITDP`, `TINITCP`, `TINITLR` | `s, t` | `l2r` | Set `pc`/`sp`/`dp`/`cp`/`lr` on paused thread `t` | 1 | `M and R` | Thread `t` must be paused `[p. 18–19, 249–253]` |
| `TSETR` | `d, s, t` | `l3r` | `reg(t, d) <- s` (works even while `t` is running) | 1 | `M and R` | `[p. 19, 255]` |
| `TSETMR` | `d, s` | `l2r` | `reg(master_tid, d) <- s` | 1 | `M and R` | `[p. 19, 254]` |
| `TSTART` | `t` | `1r` | Start asynchronous thread `t` (`waiting(t)<-0`) | 1 | `R` | `[p. 256]` |
| `FREET` | — | `0r` | Terminate and free current asynchronous thread | 1 | `R` | `[p. 115]` |
| `MSYNC`/`MJOIN` | `r` | `1r` | Master sync / Master join (frees slaves) on sync `r` | 1* | `R` | Pauses until slaves hit `SSYNC` `[p. 19, 182, 185]` |
| `SSYNC` | — | `0r` | Slave sync / join | 1* | `R` | Pauses until all slaves + master sync `[p. 19, 229]` |
| `SETC` | `r, s` | `l2r` | `control(r) <- s` (resource control bits) | 1 | `M and R` | `[p. 204–205]` |
| `SETCI` | `r, u16` | `ru6`/`lru6` | `control(r) <- u16` | 1 | `R` / `M&R` | `u16<64` -> `R` `[p. 206–207]` |
| `SETD`/`GETD` | `r, s` / `d, r` | `r2r`/`l2r` | Set/get data/dest/clock-divider reg for resource `r` | 1 | `R` / `M&R` | `[p. 120, 210]` |
| `SETN`/`GETN` | `r, s` / `d, r` | `lr2r`/`l2r` | Set/get network ID for chanend `r` | 1 | `M and R` | `[p. 126, 214]` |
| `TESTLCL` | `d, r` | `l2r` | `d <- 1` if `dest(r)` is on same node/tile as `r` | 1 | `M and R` | `[p. 247]` |
| `IN` | `d, r` | `2r` | Read word from port/timer/chanend, or acquire `LOCK` | 1* | `R` | Pauses if not ready `[p. 134]` |
| `OUT` | `r, s` | `r2r` | Write word to port/chanend, or release `LOCK` (see Part 2) | 1* | `R` | Pauses if not ready `[p. 191]` |
| `INT`/`OUTT` | `d, r` / `r, s` | `2r`/`r2r` | Read/write 1 data token (byte) on chanend (`INT` traps on CT) | 1* | `R` | `[p. 138, 197]` |
| `INCT`/`OUTCT` | `d, r` / `r, s` | `2r`/`2r` | Read/write control token on chanend (`INCT` traps on data) | 1* | `R` | `[p. 135, 192]` |
| `OUTCTI` | `r, u_s` | `rus` | Write control token `u_s` (`0..11`, e.g., `1=END, 2=PAUSE`) | 1* | `R` | `u_s` ∈ `0..11` `[p. 193]` |
| `CHKCT`/`CHKCTI` | `r, s` / `r, u_s` | `2r`/`rus` | Verify & consume control token (`ET_ILLEGAL_RESOURCE` on mismatch) | 1* | `R` | `[p. 70–71]` |
| `TESTCT` | `d, r` | `2r` | `d <- 1` if next token is CT (non-consuming, never traps) | 1* | `R` | `[p. 246]` |
| `TESTWCT` | `d, r` | `2r` | Position `1..4` of first CT in next word, or `0` if 4 data tokens | 1* | `R` | `[p. 248]` |
| `INSHR`/`OUTSHR` | `d, r` / `r, d` | `2r`/`r2r` | Shift-in / shift-out `portwidth(r)` bits with `d` | 1* | `R` | `[p. 137, 196]` |
| `INPW` | `d, r, bitp` | `l2rus` | Partial port input of width `bitp` (`shiftcount(r)<-bitp`) | 1* | `M and R` | `bitp` `[p. 136]` |
| `OUTPW`/`OUTPWI` | `s, r, w` / `bitp` | `l3r`/`l2rus` | Partial port output of width `w` / `bitp` | 1* | `M and R` | `[p. 194–195]` |
| `PEEK` | `d, r` | `2r` | Sample live pin levels without waiting or consuming buffer | 1 | `R` | Non-blocking `[p. 198]` |
| `ENDIN` | `d, r` | `2r` | Terminate buffered port input; `d <- buffercount(r)` (bits buffered) | 1 | `R` | `[p. 98]` |
| `SYNCR` | `r` | `1r` | Wait until port output has fully shifted out to pins | 1* | `R` | `[p. 245]` |
| `GETTS` | `d, r` | `2r` | `d <- timestamp(r)` (16-bit port timer of last transfer) | 1 | `R` | `[p. 133]` |
| `SETPT`/`CLRPT` | `r, s` / `r` | `r2r`/`1r` | Set/clear 16-bit port time for next I/O | 1 | `R` | `[p. 73, 217]` |
| `SETPSC` | `r, s` | `r2r` | `shiftcount(r) <- s` | 1 | `R` | `[p. 216]` |
| `SETTW` | `r, s` | `lr2r` | `transferwidth(r) <- s` (buffered port transfer width) | 1 | `M and R` | `[p. 221]` |
| `SETCLK` | `r, s` | `lr2r` | Attach port/clockblock `r` to clock/1-bit port `s` | 1 | `M and R` | `[p. 208]` |
| `SETRDY` | `r, s` | `lr2r` | Attach ready-in/ready-out port `s` to resource `r` | 1 | `M and R` | `[p. 218]` |
| `GETTIME` | `d` | `1r` | `d <- reference-time` (32-bit tile ref clock, no timer resource needed!) | 1 | `M or R` | Non-blocking `[p. 132]` |
| `SETV`/`SETEV` | `r` | `1r` | Set event vector `v(r) <- r11` / environment vector `ev(r) <- r11` | 1 | `R` | Implicit `r11` `[p. 212, 222]` |
| `EEU`/`EDU` | `r` | `1r` | Enable/Disable events on resource `r` for current thread | 1 | `R` | `[p. 93, 96]` |
| `EET`/`EEF` | `d, r` | `2r` | Enable event on `r` if `d!=0` / `d==0`, otherwise disable | 1 | `R` | `[p. 94–95]` |
| `CLRE` | — | `0r` | Disable all events on thread's resources, `sr[eeble/inenb]<-0` | 1 | `R` | `[p. 72]` |
| `WAITEU` | — | `0r` | `sr[eeble]<-1`; pause until event fires (does not save PC) | 1* | `R` | `[p. 296]` |
| `WAITET`/`WAITEF` | `c` | `1r` | Same as `WAITEU` if `c!=0` / `c==0` | 1* | `R` | `[p. 294–295]` |

---

### 4.6 Vector Unit (VPU) Instructions (All 35 VPU Instructions) `[p. 40–46, 258–293]`

> All 16-bit VPU instructions execute in the **`M`-lane** (`1 thread cycle`) and can dual-issue with scalar `R` or `M or R` ops (pointers/loop control)!
> **Exceptions (32-bit `M and R`)**: only `VLASHR` and `VSTRPV` (plus debug `DVLD`/`DVST`).
> **Alignment**: Memory addresses for VPU load/store must be word-aligned (`ET_LOAD_STORE` on non-word-aligned address; for `VLDC`/`VLDD`/`VLDR`/`VSTC`/`VSTD`/`VSTR` the manual prose also states vector-width alignment `[p. 41, 278–280, 290–292]`).

| Mnemonic | Operands | Format | Operation (`bpv=256`, `epv=256/bpe`) | Cycles | DI-Lane | Type / Implicit Regs / Exceptions / Ref |
|---|---|---|---|---|---|---|
| `VSETC` | — | `0r` | `vSR <- r11[15:6]; vH <- mkmsk(32 - r11[5:0])` | 1 | `M` | Implicit `r11` `[p. 288]` |
| `VGETC` | — | `0r` | `r11 <- 0 : vSR : clz(vH)` | 1 | `M` | Implicit `r11` `[p. 273]` |
| `VCLRDR` | — | `0r` | `vD <- 0; vR <- 0` | 1 | `M` | Clear accumulator `[p. 258]` |
| `VLDC` | `s` | `1r` | `vC <- mem[s..s+31]` | 1 | `M` | `ET_LOAD_STORE` `[p. 278]` |
| `VLDD` | `s` | `1r` | `vD <- mem[s..s+31]` | 1 | `M` | `ET_LOAD_STORE` `[p. 279]` |
| `VLDR` | — | `0r` | `vR <- mem[r11..r11+31]` | 1 | `M` | **Implicit `r11`** `[p. 280]` |
| `VSTC` | — | `0r` | `mem[r11..r11+31] <- vC`; update `vH` | 1 | `M` | **Implicit `r11`** `[p. 290]` |
| `VSTD` | `s` | `1r` | `mem[s..s+31] <- vD`; update `vH` | 1 | `M` | Updates headroom `vH` `[p. 291]` |
| `VSTR` | `s` | `1r` | `mem[s..s+31] <- vR`; update `vH` | 1 | `M` | Updates headroom `vH` `[p. 292]` |
| `VSTRPV` | `s, t` | `l2r` | Partial store of `vR` with 32-bit byte mask `t` (bit `k` -> byte `k`) | 1 | `M and R` | 32-bit; `s` word-aligned `[p. 293]` |
| `VLADD` | `s` | `1r` | `vR[k] <- ssat(vR[k] + mem[s][k])` | 1 | `M` | All types (INT8/16/32) `[p. 274]` |
| `VLADDD` | — | `0r` | `vD[k] <- ssat(vD[k] + mem[r10][k])` | 1 | `M` | **Implicit `r10`** `[p. 275]` |
| `VLSUB` | `s` | `1r` | `vR[k] <- ssat(mem[s][k] - vR[k])` (**note order: mem - vR**) | 1 | `M` | All types `[p. 286]` |
| `VLMUL` | `s` | `1r` | `vR[k] <- msat(vR[k] * mem[s][k])` (shifted down `bpe-2`) | 1 | `M` | Non-complex; Q1.(bpe-2) `[p. 42, 284]` |
| `VLASHR` | `s, t` | `l2r` | `vR[k] <- mem[s][k] >>_s t` (if `t<0`: sat left-shift `-t`) | 1 | `M and R` | 32-bit; all types `[p. 46, 277]` |
| `VLMACC` | `s` | `1r` | Element-wise MACC: `vD:vR[k] += vC[k] * mem[s][k]` (sat) | 1 | `M` | INT8/16: 32b full prec; INT32: 32+8b (>>30) `[p. 44, 281]` |
| `VLMACCR` | `s` | `1r` | Inner product: `s = sum(mem[s][k]*vC[k])`; rotate `vD:vR` left 1 elem & add to elem 0 | 1 | `M` | Acc elem width `bpe16=max(bpe,16)` `[p. 44–45, 282]` |
| `VLMACCR1` | `s` | `1r` | 256-bit binary inner product (`0->+1, 1->-1`, `/2`); rotate & add to `vD:vR[0]` | 1 | `M` | 256 1-bit MACCs/cycle `[p. 45–46, 283]` |
| `VADDDR` | — | `0r` | Reduce all 16-bit pairs in `vD:vR` to 32-bit sum in `vD[0]:vR[0]` (upper = 0) | 1 | `M` | For `INT8`/`INT16` after `VLMACC` `[p. 45, 259]` |
| `VLSAT` | `s` | `1r` | `vR[i] <- sat(vD[i]:vR[i] >> mem[s][i])` (left-shift if `<0`); `vD <- 0` | 1 | `M` | Per-element shift vector from `mem[s]` `[p. 45, 285]` |
| `VCMR` | — | `0r` | Complex mult real part: `vR[2i] <- msat(vD_re*vC_re - vD_im*vC_im)` | 1 | `M` | **`INT32` only** (`ET_ARITHMETIC` otherwise); 4 complex `[p. 43, 263]` |
| `VCMI` | — | `0r` | Complex mult imag part: `vR[2i+1] <- msat(vD_im*vC_re + vD_re*vC_im)` | 1 | `M` | **`INT32` only** `[p. 43, 262]` |
| `VCMCR` | — | `0r` | Complex conj mult real: `vR[2i] <- msat(vD_re*vC_re + vD_im*vC_im)` | 1 | `M` | **`INT32` only** `[p. 43, 261]` |
| `VCMCI` | — | `0r` | Complex conj mult imag: `vR[2i+1] <- msat(vD_im*vC_re - vD_re*vC_im)` | 1 | `M` | **`INT32` only** `[p. 43, 260]` |
| `VLADSB` | `s` | `1r` | FFT butterfly: `vR<-ssat((mem[s]+vR)*x)`, `vD<-ssat((mem[s]-vR)*x)` | 1 | `M` | **`INT32` only**; `x` from `vCTRL[7:6]` `[p. 44, 276]` |
| `VFTFF`/`VFTFB` | — | `0r` | 4-point complex DIF FFT (forward/backward) in-place on `vR` (*x) | 1 | `M` | **`INT32` only**; `x` from `vCTRL[7:6]` `[p. 44, 269–270]` |
| `VFTTF`/`VFTTB` | — | `0r` | 4-point complex DIT FFT (forward/backward) in-place on `vD` (*x) | 1 | `M` | **`INT32` only**; `x` from `vCTRL[7:6]` `[p. 44, 271–272]` |
| `VPOS` | — | `0r` | ReLU: `vR[i] <- max(0, vR[i])` | 1 | `M` | All types `[p. 46, 287]` |
| `VSIGN` | — | `0r` | `vR[i] < 0 ? -2^(bpe-2) : +2^(bpe-2)` (`0` unchanged on p. 289) | 1 | `M` | All types `[p. 46, 289]` |
| `VDEPTH1` | — | `0r` | Binarize `vR` to `epv` bits (`<0 -> 1`, `>=0 -> 0`) | 1 | `M` | All types `[p. 46, 264]` |
| `VDEPTH8` | — | `0r` | Pack/round `vR` elements to 8-bit in low `epv*8` bits | 1 | `M` | **Not `INT8`** (`ET_ARITHMETIC`) `[p. 46, 266]` |
| `VDEPTH16` | — | `0r` | Pack/round `vR` elements to 16-bit in low `epv*16` bits | 1 | `M` | **`INT32` only** (`ET_ARITHMETIC` on `INT8`/`INT16`) `[p. 46, 265]` |
| `VEQCR` | — | `0r` | `r10 <- (vC == vR)` (1/0) | 1 | `M` | **Implicit `r10`** `[p. 267]` |
| `VEQDR` | — | `0r` | `r10 <- (vD == vR)` (1/0) | 1 | `M` | **Implicit `r10`** `[p. 268]` |

---

# PART 2: COMMUNICATION, SWITCH, MEMORY & BANDWIDTH (XU316)

## 5. Memory Architecture & Intra-Tile Bandwidth `[p. 10, 30–31]` `[XU316 p. 5, 28–30, 55–56, 63]`

### 5.1 Address Space & Memory Types (per tile on XU316-1024) `[p. 30–31]` `[XU316 p. 28–30]`

| Memory Type | Address Range (XU316) | Size | Bus Width | Latency / Cache | Notes |
|---|---|---:|---:|---|---|
| **Internal SRAM** | `0x0008_0000`–`0x000F_FFFF` (base in `PS[RAM_BASE=0x00]`) | **512 KB / tile** (1024 KB total, **1 unified bank/tile**) | **256-bit** (32 B) `[XU316 p. 28]` *(128-bit instr fetch `[p. 10]`)* | **1 tile cycle (0 extra latency)**, no data cache | Shared code + data; 8/16/32/64/256-bit accesses complete in 1 tile cycle `[XU316 p. 28]` |
| **External LPDDR1** | `0x1000_0000`–`0x1FFF_FFFF` | 16–128 MB (FB265 only) | 16-bit DQ, ≤100 MHz DDR | Variable (via **8-line buffer/cache**) | Only 1 tile at a time (`XCORE_CTRL0[0]=1`); not shared across tiles `[p. 30]` `[XU316 p. 28–30]` |
| **SW-Defined Memory** | `0x4000_0000`–`0x7FFF_FFFF` | Arbitrary (emulated) | — | 0 delay on cache hit; pause + `SWMEM` event on miss | Shares same 8-line mini-cache (`>= 2*bpv` bits); controlled via `SWMEM` resource `[p. 30–31]` `[XU316 p. 109]` |
| **Boot ROM** | `0xFFF0_0000`–`0xFFF0_3FFF` | 16 KB | — | Internal | Fixed boot/debug ROM `[XU316 p. 29]` |
| **OTP** | Not directly addressable | 4 KB / tile (8 KB total) | — | Via library | Unified or split mode `[XU316 p. 5, 28, 30]` |

> Cache counters (ext/SWMEM): `PS[0xA0]` = `CACHE_MISS_CNT`, `PS[0xA1]` = `CACHE_ACCESS_CNT` `[XU316 p. 55, 63]`. Cache instructions: `FLUSH`, `INVALIDATE`, `PREFETCH` (`r11`) `[p. 30]`.

### 5.2 Contention Risks: Inter-Thread vs Intra-Thread `[p. 3, 10]` `[XU316 p. 28]`

- **Between different threads on the same tile (incl. VPU 256-bit load/store): ZERO contention!**
  - The pipeline is time-multiplexed (1 thread per tile clock cycle in the memory-access stage), and SRAM executes 8/16/32/64-bit as well as **256-bit VPU accesses in 1 tile clock cycle** `[p. 3, 10]` `[XU316 p. 28]`.
  - One thread's `VLMACC`/`VLDC`/`VSTR` can **never** stall or collide with another thread's SRAM access.
- **Within the same thread (instruction fetch vs data access)** `[p. 10]`:
  - Each thread has a **256-bit instruction buffer** (16×16-bit or 8×32-bit instructions).
  - The pipeline memory stage is shared between the thread's own data accesses and its instruction fetch:
    - ALU/resource instructions without data access automatically refill the instruction buffer (128 bits/access `[p. 10]`).
    - A long unbroken run of data accesses (load/store/VPU-load/store) without non-memory instructions eventually empties the thread's 256-bit buffer and triggers a **fetch no-op = +1 extra thread cycle** `[p. 10]`.
    - Combined data-access + branch ops (`BLACP`, `BLAT`, `RETSP u16>0`) also leave the buffer empty -> **+1 fetch no-op** `[p. 10, 58–59]`.
  - *Optimization*: Interleave at least one non-memory instruction (e.g., `ADD`/`SUB`/`LSS`/`VPOS`/`VCMR`) within every 8× 32-bit (or 16× 16-bit) memory ops; in dual-issue, an `M`-lane memory op paired with an `R`-lane ALU op still uses the memory stage for data (does not refill the instruction buffer that cycle) `[p. 10]`.

### 5.3 Theoretical Intra-Tile SRAM Bandwidth (XU316) `[p. 10]` `[XU316 p. 6, 18, 28]`

| Access Type | Bytes / thread cycle | Per thread @ 600 MHz (≤5 threads = 120 MHz) | Per thread @ 800 MHz (≤5 threads = 160 MHz) | Aggregate per tile @ 600 / 800 MHz |
|---|---:|---:|---:|---:|
| **VPU 256-bit** (`VLDC`/`VSTR`/`VLMACC`, etc.) | 32 B | 3.84 GB/s | 5.12 GB/s | 19.2 / 25.6 GB/s |
| **Double-word 64-bit** (`LDD`/`STD`/`LDDSP`/`STDSP`) | 8 B | 960 MB/s | 1.28 GB/s | 4.8 / 6.4 GB/s |
| **Word 32-bit** (`LDW`/`STW`/`LDWI`/`STWI`) | 4 B | 480 MB/s | 640 MB/s | 2.4 / 3.2 GB/s |

*(Assumes the instruction buffer is refilled during non-memory cycles; an unbroken stream of pure 32-bit `LDD`/`STD` or 16-bit `VLDC` incurs 1 fetch no-op whenever the 256-bit buffer drains `[p. 10]`.)*

---

## 6. Channels, Control Tokens & Streaming Channels `[p. 4–7, 20–22, 70–71, 128, 134–138, 191–197, 246–248]` `[XU316 p. 5, 20–21, 108]`

### 6.1 Resource & Buffer Specification
- **Count**: **32 channel ends per tile** (64 total on XU316), allocated via `GETR d, 2` (`RES_TYPE_CHANEND`), released via `FREER` `[p. 128]` `[XU316 p. 5, 108]`.
- **Channel End ID (32-bit)** `[p. 128]`: `[31:24]` Node ID | `[23:16]` Core/Tile ID | `[15:8]` Resource counter (chanend index) | `[7:0]` Type (`0x02`).
- **Hardware Buffer (FIFO)**: Each channel end is architecturally guaranteed to buffer **at least 1 word = 4 bytes/tokens** `[p. 22]` (a control token occupies **1 byte** in the buffer `[p. 21]`). *(Note: Neither the XS3 Architecture manual nor the XU316 datasheet specifies a larger exact FIFO depth beyond "at least one word" `[p. 22]`.)*
- **Network Partitioning**: `SETN`/`GETN` assigns a channel end to an independent network ID (2 bits `0..3` in `LINK_NETWORK[5:4]`) to separate short control messages from long data streams `[p. 5, 20]` `[XU316 p. 79]`.

### 6.2 Control Tokens (CT) `[p. 4–6, 21]`

| Range | Category | Key Codes & Rules |
|---|---|---|
| `0–127` | **Application tokens** | `0–11` encodable in 16-bit `OUTCTI`/`CHKCTI` `[p. 21]`. **`CT_END = 1`** (tears down route/ends message, delivered to receiver), **`CT_PAUSE = 2`** (tears down switch route for sharing, **NOT delivered to receiver**) `[p. 6, 21]`. |
| `128–191` | **Special tokens** | Architecturally defined for HW/SW data types `[p. 4]`. |
| `192–223` | **Privileged tokens** | System functions (resource sharing/config/debug); **exception** in unprivileged SW `[p. 5]`. |
| `224–255` | **Hardware tokens** | Physical link control only: `224=CREDIT8`, `225=CREDIT64`, `228=CREDIT16`, `230=HELLO`. Attempting `OUTCT` raises **`ET_LINK_ERROR` (`et=1`)** `[p. 5–6, 327]`. |

### 6.3 Protocol Comparison: Packet Channel (`chan`) vs Streaming Channel (`streaming chan`) `[p. 5, 21]` `[XU316 p. 21]`

| Property | Packet / Synchronized Channel (`chan`) | Streaming Channel (`streaming chan`) |
|---|---|---|
| **Switch Route** | Opened on first `OUT*` (sends 24-bit or 8-bit header `[p. 5]`), closed on **`CT_END` (1)** or **`CT_PAUSE` (2)** `[p. 21]`. | Opened once and held permanently open (no `CT_END`/`CT_PAUSE` between words) `[XU316 p. 21]`. |
| **Per-Transaction Handshake** | Synchronized: Sender `OUTCTI END; CHKCTI END`, Receiver `CHKCTI END; OUTCTI END` (+4 instr + RTT pause per message) `[p. 21]`. Unacknowledged packet: +1 `OUTCTI END` / `CHKCTI END`. | **0 control tokens** in data loop -> raw `OUT` / `IN` stream (1 word/thread cycle). |
| **Link Reservation (Inter-Tile)** | Multiple packet channels **multiplex** over shared PLinks/SLinks (round-robin on shared destination chanend) `[p. 21]` `[XU316 p. 21]`. | Each inter-tile streaming channel **reserves 1 full link** between switches in both directions (max **4** concurrent per tile on XU316!) `[XU316 p. 21]`. |
| **Deadlock Risk** | Low with short packets + `CT_PAUSE`/`CT_END`. | High if both ends fill buffers simultaneously without draining, or if >4 inter-tile streams are allocated per tile. |

### 6.4 Cycle Cost of Channel Instructions `[p. 10–11, 20–22, 70–71, 134–138, 191–197, 246–248, 340]`

| Instruction | Data / Effect | Cycles (if ready) | DI-Lane | Blocking & Trap Rules |
|---|---|---:|---|---|
| `OUT r, s` / `IN d, r` | 1 word (4 bytes, MSB first) | **1** | `R` | Pauses if buffer full (`OUT`) or `<4` data tokens (`IN`). `IN` traps on CT `[p. 21, 134, 191]`. |
| `OUTT r, s` / `INT d, r` | 1 data token (1 byte) | **1** | `R` | Pauses if full/empty. `INT` traps on CT `[p. 138, 197]`. |
| `OUTCT r, s` / `OUTCTI r, u_s` | 1 control token (1 byte) | **1** | `R` | Pauses if full. `ET_LINK_ERROR` if `>=224` or unset `SETD` `[p. 192–193, 327]`. |
| `INCT d, r` | Read 1 CT into `d` | **1** | `R` | Pauses if empty. Traps if next token is data `[p. 135]`. |
| `CHKCT r, s` / `CHKCTI r, u_s` | Verify & consume CT | **1** | `R` | Pauses if empty. Traps (`ET_ILLEGAL_RESOURCE`) on data or mismatched CT `[p. 70–71]`. |
| `TESTCT d, r` | `d <- is_ctoken(next)` (non-consuming) | **1** | `R` | Pauses until ≥1 token available; never traps `[p. 246]`. |
| `TESTWCT d, r` | `0` if 4 data tokens, else `1..4` (pos of 1st CT) | **1** | `R` | Pauses until 4 data tokens or 1 CT arrive; never traps `[p. 21–22, 248]`. |

> **Pause Cost**: Blocking deschedules the thread; wake-up costs up to **1 thread cycle** + pipeline traversal. Enabling **`SETSR FAST` (`sr[7]=1`)** re-issues continuously without descheduling -> **1 `OUT`/`IN` per thread cycle** `[p. 10–11]`. Because all channel ops are `R`-lane, they dual-issue at **0 extra cycles** alongside `LDW`/`LDWI`/`STWI`/branch in the `M`-lane!

---

## 7. xCONNECT Switch & Inter-Tile Bandwidth (XU316) `[p. 4–7]` `[XU316 p. 5, 20–22, 72–73, 78–80]`

### 7.1 Topology & Links on XU316-1024 `[p. 5]` `[XU316 p. 3, 20–21, 72, 78–80]`
- **On-chip topology**: Tile 0 and Tile 1 connect to **1 shared non-blocking on-chip xCONNECT switch (SSwitch)** `[p. 5]` `[XU316 p. 3, 20]`.
- **Internal links (PLinks)**: **4 PLinks per xCORE tile** connect directly to the on-chip switch (`PLINK 0x40..0x47`, 8 PLinks total across 2 tiles) `[p. 5]` `[XU316 p. 79]`.
- **External links (SLinks / XLINKs)**: Up to **8 external XLINKs** (`SLINK 0x20..0x28`, `XLINK 0x80..0x88`, 1..8 exposed depending on package; muxed onto GPIO pins) `[XU316 p. 5, 19, 78–80]`.
- **Routing Header** `[p. 5]` `[XU316 p. 72]`:
  - `NODE_CONFIG[0] = 0` (default): **24-bit header** (16-bit chip+tile, 8-bit chanend — referred to as "2-byte headers").
  - `NODE_CONFIG[0] = 1`: **8-bit header** (3-bit chip+tile, 5-bit chanend — "1-byte headers").
  - Switch routing: bit-by-bit comparison against `NODE_ID`; first differing bit selects outgoing direction (`DIMENSION_DIRECTION0/1`), full match routes locally to target tile/chanend `[p. 5]` `[XU316 p. 70, 72]`.
  - Static forwarding: `XSTATIC 0xA0..0xA7` bypasses routing for a dedicated external link -> fixed `(proc, chanend)` `[XU316 p. 80]`.

### 7.2 Clocking, Signaling & Bandwidth `[p. 5–7]` `[XU316 p. 21, 73, 80]`
- **Switch Clock**: Driven by Core PLL via `SSWITCH_SWITCH_CLK_DIVIDER` (`CLK_DIVIDER 0x07`, reset=`0` -> **1:1 with Core PLL, i.e., 600 MHz or 800 MHz**) `[XU316 p. 21, 73]`.
- **External XLINK Encoding** `[p. 5–7]` `[XU316 p. 80]`:
  - **2-wire Serial (`XLINK_WIDE=0`)**: 2 wires/direction, NRZ transition coding, **10 symbols (bits) / token** (1 type bit + 8 value bits + 1 RTZ bit).
  - **5-wire Fast (`XLINK_WIDE=1`)**: 5 wires/direction, 1-of-5 transition coding (2 bits/symbol), **4 symbols / token** (+ NOP symbol for RTZ after `END`/`PAUSE`).
  - Flow control: credit-based (`HELLO` -> `CREDIT8`/`CREDIT16`/`CREDIT64`) `[p. 6–7]`.
  - Rate control: `XLINK[21:11]` = min idle system clocks between intra-token symbols (`-1`), `XLINK[10:0]` = min idle system clocks between consecutive tokens (`-1`) `[XU316 p. 80]`.
- **Documentation Boundary (Internal PLinks)**: Neither `XM-014007-PS` nor `XU316-1024_DS_v2.0.0.pdf` specifies exact bits/clock on internal PLinks, exact switch FIFO depth, or exact hop latency in switch clocks (the datasheet points to the separate *xCONNECT Architecture* document `[XU316 p. 116]`).
- **Instruction-Limited Peak Bandwidth per Inter-Tile Streaming Channel** (given `OUT`/`IN` = 4 B / thread cycle):
  - **1 thread @ 600 MHz** (120 MHz thread rate): max **480 MB/s** (120 Mwords/s) per channel.
  - **1 thread @ 800 MHz** (160 MHz thread rate): max **640 MB/s** (160 Mwords/s) per channel.
  - **Max 4 independent permanent inter-tile streaming channels** concurrently (bounded by 4 PLinks/tile `[p. 5]` `[XU316 p. 21]`).

---

## 8. Optimizing Intra-Tile Data Exchange: Shared Memory vs Streaming Channel `[p. 10, 21–22, 134, 191, 247, 335]` `[XU316 p. 5, 28, 108]`

### 8.1 Hardware Locks & Shared-Memory Synchronization `[p. 19, 22, 128, 134, 191, 335]` `[XU316 p. 5, 108]`
- **Hardware Locks (`LOCK`)**: **4 locks per tile** (8 total), `GETR l, 5` `[XU316 p. 5, 108]`.
  - Acquire: `IN l, l` (**1 thread cycle** if free; pauses in HW queue with zero CPU spin if held; always returns `l`, so same register can be src & dest) `[p. 22, 134]`.
  - Release: `OUT l, l` (**1 thread cycle**, wakes next queued thread; data operand ignored) `[p. 22]`.
- **Atomics / Spinlocks**: **XS3 ISA has NO atomic RMW instructions (no CAS / LL-SC / XCHG).** **Never** use software spinlocks on shared memory (wastes thread cycles and degrades determinism for other threads); instead use HW `LOCK` (hardware-queued pause frees cycles for other threads), lock-free SPSC ring buffers (atomic 32-bit `STW`/`LDW`), or `MSYNC`/`SSYNC` (**7 synchronizers per tile** `[XU316 p. 108]`).
- **Cache Coherency**: **Zero coherency issues** in internal 512 KB SRAM (single unified 256-bit bank with no per-thread data cache `[XU316 p. 28]`). *Note*: does not apply to external LPDDR/SWMEM (cached via 8-line buffer).
- **Resource Sharing Trap (`ET_RESOURCE_DEP`, `et=9`)** `[p. 335]`: Ports, timers, and channel ends are single-thread owned — if two threads access the same resource within **4 cycles**, `ET_RESOURCE_DEP` is raised. (`LOCK` is explicitly shared across threads via `IN`/`OUT` `[p. 22]`.)

### 8.2 Trade-off Matrix: Intra-Tile Data Exchange `[p. 10, 21–22, 247]` `[XU316 p. 21, 28]`

| Mechanism | Max Throughput (per thread @ 800 MHz, ≤5 threads) | Cycle Cost per Transfer | Resources Used | Best Use Case |
|---|---:|---|---|---|
| **Shared SRAM + pointer/double-buffer (zero-copy)** | **5.12 GB/s** (VPU 32 B/cyc)<br>**1.28 GB/s** (`LDD`/`STD` 8 B/cyc) | **0 copy cycles** + 1 `OUT`/`IN` (pointer) or `IN`/`OUT` on `LOCK` (2 cycles/block) | 0–1 `LOCK` or 1 chan pair for signaling | Audio blocks, FFT frames, filter coefficients, VPU buffers on same tile. Detect local tile at runtime with `TESTLCL` `[p. 22, 247]`. |
| **Intra-Tile Streaming Channel (`streaming chan`)** | **640 MB/s** (4 B/cyc, requires `LDW`+`OUT` and `IN`+`STW`) | **1 cycle/word** in DI (`{ LDWI ; OUT }` and `{ STWI ; IN }`) | 2 channel ends (of 32/tile) | Sample-by-sample streams (1–2 words/event), event-driven `select`/`WAITEU` without polling, tile-portable code. |
| **Packet Channel (`chan` with `CT_END`)** | <640 MB/s (depends on block size) | 1 cycle/word + **2–4 cycles** (`OUTCTI`/`CHKCTI` handshake) | 2 channel ends | Low-rate RPC/control messages, many-to-one (shared dest chanend) `[p. 21]`. |
| **Register-to-Register (`TSETR`/`TSETMR`)** | 32-bit write | **1 cycle** (`M and R`) | 0 resources | Thread startup/params; no built-in sync if target is running `[p. 19, 254–255]`. |

---

# PART 3: PORTS, CLOCK BLOCKS, TIMERS & EVENTS

## 9. Ports, Buffering, SERDES & Partial Transfers `[p. 23–29, 98, 133, 136–137, 194–196, 204–207, 216–218, 221, 245]` `[XU316 p. 5, 19, 106–107]`

### 9.1 Port Resources & Pin Multiplexing (XU316-1024) `[XU316 p. 5, 19, 106]`
- **Port counts (total across 2 tiles)**: **32× 1-bit**, **12× 4-bit**, **8× 8-bit**, **4× 16-bit**, **2× 32-bit** `[XU316 p. 5, 106]`.
- **Pin-sharing precedence rules** `[XU316 p. 19]`:
  1. An enabled **xCONNECT link** overrides and disables underlying port pins.
  2. An enabled **narrower port** overrides wider ports sharing those pins (non-shared pins of the wider port remain usable).
- **Max port sampling rate**: up to **60 MHz** relative to an external clock `[XU316 p. 5]`.
- **Initial state**: Ports start `OFF` (Hi-Z / weak pull-down on unused pins `[XU316 p. 16]`). Enable via `SETC p, INUSE_ON` (`0x0008`), which also starts the port. Reconfiguring requires `SETC STOP` -> configure -> `SETC START` `[p. 24]`.

### 9.2 Port Width vs Transfer Width, Shift Register & Direction Change `[p. 24, 28–29, 221]` `[XU316 p. 19]`

| Mode | Hardware FIFO | `transfer_width` (`SETTW`) | Behavior & Direction Turnaround |
|---|---|---|---|
| **`SYNCHRONISED` (`BUF_NOBUFFERS`, default)** | **Transfer Register** only (no SERDES) | Fixed: `transfer_width == port_width` | `IN` zero-extends; `OUT` drives LSBs. Switches direction automatically between `IN` and `OUT` at next setup period `[p. 24, 29]`. |
| **`BUFFERED` (`BUF_BUFFERS`, `0x200F`)** | **Shift Register (SERDES)** + **Transfer Register** (2 stages!) | Configurable via `SETTW p, w`: multiple of `port_width` (typically **1, 4, 8, or 32 bits** for 32-bit words) `[p. 28]` | Auto-serializes/deserializes `n = transfer_width / port_width` clock cycles (LSB out first). **Direction change requires** completed transfer + `SETC STOP` -> `SETC START` `[p. 28–29]`. |

### 9.3 Ready, Strobed, Master/Slave & Conditional Modes (`SETC` / `SETCI`) `[p. 25–29, 204–207]` `[XU316 p. 106–107]`

| Group | `SETC` Constant | Code | Function & Buffered Behavior |
|---|---|---:|---|
| **Inuse** | `INUSE_OFF` / `INUSE_ON` | `0x0000` / `0x0008` | Turn port off / on (and start) `[p. 204]` |
| **Run** | `RUN_STOPR` / `RUN_STARTR` / `RUN_CLRBUF` | `0x0007` / `0x000F` / `0x0017` | Stop / start / clear port buffer `[p. 204]` `[XU316 p. 107]` |
| **Ready** | `RDY_NOREADY` (**default**) | `0x3007` | No ready signals; max 1 transfer/port clock (behaves like `STROBED` always ready) `[p. 26]` |
| | `RDY_STROBED` | `0x300F` | 1 ready pin (`SETRDY`). **`MASTER`**: drives ready-out (like handshake with rdy-in=1). **`SLAVE` in**: on overrun, shift reg keeps shifting (newest retained). **`SLAVE` out**: on underrun, last data is held on pins `[p. 26, 28]`. |
| | `RDY_HANDSHAKE` | `0x3017` | 2 ready pins (req + ack, ready-out = 1-bit `READYPORT`). Shifts only when shift reg not full (in) / not empty (out) `[p. 26, 28]`. |
| **Role** | `MS_MASTER` (**default**) / `MS_SLAVE` | `0x1007` / `0x100F` | Master or slave in `STROBED`/`HANDSHAKE` `[p. 25, 204]` |
| **Buffer** | `BUF_NOBUFFERS` (**def**) / `BUF_BUFFERS` | `0x2007` / `0x200F` | Synchronized vs buffered (SERDES) `[p. 25, 204]` |
| **Cond** | `COND_NONE` (**def**) / `COND_EQ` / `COND_NEQ` | `0x0001` / `0x0011` / `0x0019` | Compare pins against `SETD` value. On buffered ports, only top `port_width` bits are compared; on match, **condition auto-resets to `NONE`** and timestamp is latched `[p. 27, 29]`. |
| **Edge** | `SDELAY_NOSDELAY` (**def**) / `SDELAY_SDELAY` | `0x4007` / `0x400F` | `SDELAY`: sample input on **falling edge** (½ clock period delay) `[p. 25]` `[XU316 p. 107]` |
| **Pad Delay** | `PAD_DELAY` (XU316) | `0x7007` + `(val<<3)` | Delays input signals by `val` ∈ **`0..4` core clock ticks** (default 0) `[XU316 p. 107]` |
| **Port Type** | `PORT_DATAPORT` (**def**) / `CLOCKPORT` / `READYPORT` | `0x5007` / `0x500F` / `0x5017` | `CLOCKPORT` & `READYPORT` **1-bit ports only** `[p. 25–26]` |
| **Invert** | `INV_NOINVERT` (**def**) / `INV_INVERT` | `0x6007` / `0x600F` | Invert pin polarity (**1-bit ports only**) `[p. 25]` |
| **Drive** | `DRIVE_DRIVE` (**def**) / `PULL_DOWN` / `PULL_UP` | `0x0003` / `0x000B` / `0x0013` | Push-pull / drive-high+PD / drive-low+PU `[p. 25, 204]` |
| **Pad Ctrl** | `MODE_SETPADCTRL` (XU316) | `0x0006` + bits `[23:18]` | `[19:18]` pull (`00`:none,`01`:PU,`10`:PD,`11`:keep), `[21:20]` drive (`00`:2mA,`01`:4mA def,`10`:8mA,`11`:12mA), `[22]` slew, `[23]` Schmitt `[XU316 p. 107]` |

> `SETC` bit format (XU316): `[15:12]` long mode, `[11:3]` value, `[2:0]` mode (`0x7` = long mode) `[XU316 p. 106]`.

### 9.4 Partial Transfers (`partin`/`partout`), Shift I/O & Port Timer `[p. 24, 26–29, 73, 98, 133, 136–137, 194–196, 216–217, 245]`
- **`SETPSC r, s`** (`R`, 1 cycle): sets `shiftcount(r) <- s` for next partial buffered transfer (< `transfer_width`).
- **`INPW d, r, bitp`** (`M&R`, 1 cycle*): atomic `shiftcount(r) <- bitp` + `IN` (`partin`).
- **`OUTPW s, r, w`** / **`OUTPWI s, r, bitp`** (`M&R`, 1 cycle*): atomic `shiftcount(r) <- w/bitp` + `OUT` (`partout`).
- **`ENDIN d, r`** (`R`, 1 cycle): ends buffered input, returns total buffered bits (shift reg + transfer reg) in `d`, and sets `shiftcount` to remaining bits in shift reg so a following `IN` completes without blocking `[p. 29, 98]`.
- **`INSHR d, r`** / **`OUTSHR r, d`** (`R`, 1 cycle*): shifts `d` right by `trwidth(r)` bits while inserting at MSB (`INSHR`) or outputting from LSB (`OUTSHR`) in 1 instruction `[p. 24]`.
- **`SYNCR r`** (`R`): blocks until all data in transfer reg and shift reg has been driven out to the pins `[p. 245]`.
- **`PEEK d, r`** (`R`, 1 cycle): non-blocking read of current pin levels (works even while port is outputting) `[p. 25, 198]`.
- **16-bit Port Timer** (`SETPT r, t` / `CLRPT r` / `GETTS d, r`):
  - Counts edges of the port's clock (max relative delay **65,535** port clock edges) `[p. 26–27, 217]`.
  - On buffered ports, `SETPT` delays movement between shift reg and transfer reg until port time `t` (pauses if transfer reg is full on output) `[p. 29]`.
  - `GETTS` returns the 16-bit timestamp of the last shift<->transfer movement. **Rule for conditional input**: execute `GETTS` *between* `WAITEU` and `IN` `[p. 133]`.

---

## 10. Clock Blocks, Timers & Asynchronous Clock Domains `[p. 22–23]` `[XU316 p. 5, 19–22, 70, 73, 108]`

### 10.1 Timers `[p. 22–23, 132, 204]` `[XU316 p. 5, 21, 73, 108]`
- **Count**: **10 timers per tile** (20 total on XU316), 32-bit counter driven by the **100 MHz reference clock** (`10 ns`/tick, wraps after ~42.95 s; configured via `SSWITCH_REF_CLK_DIVIDER 0x08`, default=`3`) `[p. 22]` `[XU316 p. 21, 73, 108]`.
- **Direct Read Without Allocating a Timer**: **`GETTIME d`** (`1r`, `M or R`, **1 thread cycle**) reads current 32-bit reference time directly without consuming a timer resource `[p. 22, 132]`.
- **Timer Modes (`SETC`)**: `COND_NONE` (`0x0001`, always ready -> `IN` reads current time) or `COND_AFTER` (`0x0009`, `IN`/event triggers once `current_time` is after `SETD` value in 32-bit modular comparison, half-range `2^31` ticks ≈ 21.47 s) `[p. 23, 204]`.

### 10.2 Clock Blocks `[p. 23]` `[XU316 p. 5, 19–20, 108]`
- **Count**: **6 clock blocks per tile** (12 total on XU316). Clock block 0 defaults to the **100 MHz tile reference clock**; the other 5 are freely configurable `[XU316 p. 5, 19, 108]`.
- **Clock Source (`SETCLK clk, src`)**:
  - Reference clock (`REF`, 100 MHz) **or** any **1-bit port** (external clock pin, e.g., BCLK/MCLK) `[p. 23]` `[XU316 p. 19]`.
  - Attach ports via `SETCLK port, clk`. Output a clock on a 1-bit pin via `CLOCKPORT` mode (`SETC p, 0x500F` + `SETCLK p, clk`) `[p. 23, 26]`.
- **Clock Divider (`SETD clk, n`, 8-bit `n = 0..255`)** `[p. 23]` `[XU316 p. 19]`:
  - `n = 0`: direct pass-through (`f_out = f_in`, undivided).
  - `n = 1..255`: divides on **falling edge** -> **`f_out = f_in / (2 * n)`** (50% duty cycle). On XS3/XU316, this **also works with an external 1-bit port clock source** `[XU316 p. 19]`.
- **Phase Shift / Edge Delays (`SETC` on Clock Block, XU316)** `[XU316 p. 108]`:
  - **`FALL_DELAY`** (`0x8007`, value **`0..511`**): delays falling output edge by `0..511` **core clock cycles** (e.g., `1.25 ns`/step @ 800 MHz; cannot delay past the next rising input edge).
  - **`RISE_DELAY`** (`0x9007`, value **`0..511`**): delays rising output edge by `0..511` **core clock cycles** (cannot delay past the next falling input edge).
  - Complemented at port level by `SDELAY` (½ clock period) and `PAD_DELAY` (`0..4` core clocks) `[XU316 p. 107]`.
- **Start/Sync Rule**: Configure `SETCLK`/`SETD`/delays and attach all ports *before* `SETC clk, RUN_STARTR` (`0x000F`). Starting the clock block aligns all attached ports' 16-bit timers and sampling/driving edges. A running clock block cannot be reconfigured without `RUN_STOPR` (`0x0007`) `[p. 23]` `[XU316 p. 108]`.

### 10.3 Synchronizing Two Asynchronous Clock Domains (I2S / TDM / ASRC) `[p. 23]` `[XU316 p. 19, 21–22, 70]`
1. **Hardware Domain Isolation**: Assign each asynchronous audio domain its own clock block (e.g., `clkA` from external `BCLK_A` on a 1-bit port, `clkB` from external `BCLK_B` or from XU316's **Secondary Fractional-N PLL**).
   - **Secondary App PLL (XU316)** `[XU316 p. 21–22, 70]`: Programmable fractional-N PLL (`SS_APP_PLL_CTL 0x0F`, `SS_APP_PLL_FRAC_N_DIVIDER 0x12`, even output divider `SS_APP_CLK_DIVIDER 0x0E` -> **`171 Hz – 200 MHz`**). Routed internally to **`X1D11` / `PORT_1D` on Tile 1** (for Tile 0 use, route on PCB to a 1-bit port on Tile 0 `[XU316 p. 22]`).
2. **Decoupling from Tile Clock**: Buffered 32-bit ports (`SETTW 32`) attached to `clkA` and `clkB` handle all bit-level timing in each domain completely decoupled from the 600/800 MHz tile clock `[p. 23]`.
3. **Phase/Frequency Measurement for ASRC / Clock Recovery**:
   - Use the shared **100 MHz reference clock** (`GETTIME`, 10 ns resolution) inside each I/O thread's event handler (or LRCLK/word event) to timestamp arrivals from both domains on a common timebase.
   - For low-jitter data handoff between domain A and domain B threads: use a shared SRAM SPSC ring buffer (0 bank conflicts) or streaming channel + software ASRC driven by `GETTIME` deltas (or tune `SS_APP_PLL_FRAC_N_DIVIDER` in hardware to phase-lock the secondary PLL).

---

## 11. Events, Interrupts & Exceptions/Traps `[p. 11, 31–35, 72, 93–96, 140–144, 212–213, 220, 222, 294–296, 326–337]` `[XU316 p. 56]`

### 11.1 Events (`select` / `WAITEU` / `SETV` / `EEU`) — Cycle Mechanics & Latency `[p. 10–11, 31–33]`

**Typical event setup & dispatch sequence** (all resource ops in `R`-lane = **1 thread cycle** each):
```asm
; Setup (typically done ONCE before the event loop):
LDAPF handler_addr      ; r11 <- handler_addr (M or R, 1 cyc)
SETV  res               ; v(res)  <- r11      (R, 1 cyc)
; Optional: load env in r11 -> SETEV res (R, 1 cyc)
SETC  res, cond         ; condition for port/timer (R/M&R, 1 cyc)
SETD  res, val          ; compare value            (R, 1 cyc)
EEU   res               ; enb(res) <- 1; thread(res) <- tid (R, 1 cyc)
; Wait for event:
WAITEU                  ; sr[eeble] <- 1; pause until ready (R, 1 cyc)
```
- **Hardware Event Transition (0 registers saved!)** `[p. 32]` `[XU316 p. 56]`:
  - `ed <- ev(res)` (if `SETEV` not set: `ed <- res_id` `[p. 212]`)
  - `pc <- VECTOR_BASE[31:16] : v(res)[15:0]` (`VECTOR_BASE` = `PS[0x01]`, bits `31:19` `[XU316 p. 56]`)
  - `sr[inenb] <- 0`, `sr[eeble] <- 0`, `sr[waiting] <- 0`.
  - **NOTE**: `pc` and `sr` are **NOT saved**! After servicing an event, the thread can jump straight back to `WAITEU` without re-running `SETV`/`EEU` (resource event setup persists until `EDU` or `CLRE`) `[p. 31–32]`.
- **Exact Latency from Ready (Pin/Channel/Timer) to First Vector Instruction** `[p. 10–11]`:
  1. Resource asserts the thread's `ready request` -> thread re-enters round-robin (**max 1 thread cycle**) with an **empty instruction buffer**.
  2. Pipeline automatically injects **1 `event no-op`** (**max 1 thread cycle**): fetches the vector from the resource via thread ID and uses its memory-access stage to fetch target instructions at `v(res)`.
  3. **Total max hardware latency = 2 thread cycles** from resource ready to issuing the first vector instruction (e.g., @ 800 MHz with ≤5 threads = `2 × 6.25 ns = 12.5 ns`; with 8 threads = `2 × 10 ns = 20 ns`) `[p. 11]`!
- **Prioritized / Non-Blocking `select` Optimization** `[p. 32]`:
  - Execute `SETSR EEBLE` *before* a priority-ordered sequence of `EEU`/`EET`/`EEF`: the highest-priority ready resource fires immediately without reaching `WAITEU`.
  - For `select` with a `default` branch (polling): end with `CLRSR EEBLE` instead of `WAITEU` `[p. 32]`.
  - `CLRE` (`R`, 1 cycle) disables events on all of the thread's resources and clears `eeble`/`inenb` `[p. 32–33, 72]`.

### 11.2 Interrupts `[p. 11, 31, 33, 144]`
- Enabled per resource via `SETC r, IE_MODE_INTERRUPT` (`0x000A`) and globally per thread via `SETSR IEBLE` (`0x0002`) `[p. 31, 204]`.
- Taken **between instructions** (prior instruction completed; next instruction saved in `spc`). Latency: same `event no-op` mechanism = **max 2 thread cycles** `[p. 11, 33]`.
- **Automatic HW Entry Sequence** `[p. 33]`:
  `spc <- pc; ssr <- sr; sed <- ed; sr[di] <- sr[kedi]; sr[eeble] <- 0; sr[ieble] <- 0; ed <- ev(res); pc <- v(res); sr[inint] <- 1; sr[waiting] <- 0`.
- **Return**: `KRET` (`l0r`, `M&R`, 1 cycle): `pc <- spc & ~1; sr <- ssr; ed <- sed` (also restores `sr[di]`) `[p. 33, 144]`.

### 11.3 Exceptions, Traps & Kernel Calls (`KEP`) `[p. 11–12, 33–35, 140–144, 326–337]`
- **Vector Offsets Relative to `kep`** (set via `SETKEP` from `r11` `[p. 213]`):
  - **Hardware Exception / Trap (`ECALLT`/`ECALLF`/`ELATE`)**: `pc <- kep + 0`, `spc <- pc_old` (faulting instruction), `et <- code`, `ed <- data`, `sr[di] <- sr[kedi]`, `sr[eeble/ieble] <- 0`, `ssr <- sr`, `sed <- ed` `[p. 33–34]`.
  - **Kernel Call (`KCALL s` / `KCALLI u16`)**: `pc <- kep + 64`, `spc <- pc` (next instruction), `et <- 15`, `ed <- s/u16`, `sr[ink] <- 1`, `sr[di] <- sr[kedi]`, `eeble/ieble <- 0` `[p. 34, 140–141]`. *Safe to dual-issue* (if the other lane raises an exception, `KCALL` is aborted) `[p. 34]`.
- **Kernel Stack & Context Save** `[p. 35, 142–143, 163–167, 235–238]`:
  - `KENTSP n`: `mem[ksp] <- sp; sp <- ksp - n*4`.
  - `STSPC` (`sp+4`), `STSSR` (`sp+8`), `STSED` (`sp+12`), `STET` (`sp+16`) and matching `LD*` (all 16-bit `M`, 1 cycle).
  - `KRESTSP n`: `ksp <- sp + n*4; sp <- mem[ksp]`, followed by `KRET`.
- **Dual-Issue Exception Flag (`ET_IOLANE`, bit 4)** `[p. 11–12, 34, 337]`:
  - If an exception occurs in the **Resource lane (`R`)** under dual-issue (two instructions issued), **bit 4 (`+16`) is ORed into `et`**! The other lane's instruction is aborted; if both lanes fault, one is reported and **any memory store in progress completes** `[p. 11–12, 34, 337]`.

#### Complete Exception Table (`et` & `ed`) `[p. 34, 326–337]`

| `et` | Name | `ed` Content | Cause / Triggering Instructions |
|---:|---|---|---|
| **1** | `ET_LINK_ERROR` | Channel-end ID | HW control token (`>=224`) sent, or `OUT`/`OUTT`/`OUTCT` on channel without `SETD` `[p. 327]` |
| **2** | `ET_ILLEGAL_PC` | Illegal PC | PC out of memory or misaligned (16-bit in SI / 32-bit in DI); raised at dispatch (`BAU`/`BLA`/`BL*`/`BR*`/`KRET`/`DRET`/`MSYNC`/`TSTART`, or after bad `SETV`) `[p. 328]` |
| **3** | `ET_ILLEGAL_INSTRUCTION` | `0` | Invalid opcode, or debug-only instruction outside debug mode (`DENTSP`/`DRESTSP`/`DRET`/`DGETREG`/`DVLD`/`DVST`) `[p. 329]` |
| **4** | `ET_ILLEGAL_RESOURCE` | Resource ID | Invalid/unallocated resource ID, illegal op/SETC mode for resource, or `CHKCT`/`INCT`/`INT`/`IN` token mismatch `[p. 330]` |
| **5** | `ET_LOAD_STORE` | Faulting address | Misaligned memory access (2B for `LD16S`/`ST16`, 4B for word/VPU, **8B for `LDD`/`STD`/`LDDSP`/`STDSP`**) or invalid address `[p. 331]` |
| **6** | `ET_ILLEGAL_PS` | PS reg ID | `GETPS`/`SETPS` on non-existent processor status register `[p. 332]` |
| **7** | `ET_ARITHMETIC` | `0` | `DIV*`/`REM*`/`LDIVU` div-by-0 / overflow (`INT_MIN/-1`, `v>=y`); `FENAN`/`FMANT`/`FSEXP` on NaN/Inf; wrong `vCTRL` type for `VCM*`/`VFT*`/`VLADSB`/`VDEPTH8`/`VDEPTH16` `[p. 333]` |
| **8** | `ET_ECALL` | `0` (or `e`/`s` `[p. 34]`) | Software trap via `ECALLF`, `ECALLT`, `ELATE` `[p. 34, 334]` |
| **9** | `ET_RESOURCE_DEP` | Resource ID | **Two threads accessed the same resource within 4 cycles** (resource sharing violation) `[p. 335]` |
| **15** | `ET_KCALL` | KCALL operand | `KCALL` / `KCALLI` (jumps to `kep + 64`) `[p. 34, 336]` |
| **`+16`** | `ET_IOLANE` | *(ORed into `et`)* | Bit 4 set (`et \| 16`) => exception occurred in the **Resource lane (`R`)** during dual-issue `[p. 34, 337]` |

