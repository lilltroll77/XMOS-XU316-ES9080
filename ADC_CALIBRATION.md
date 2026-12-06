# ES9826Q ADC Current-Sense Calibration

This branch (`cal/adc-current-calibration`) runs a dual-channel 384 kHz ADC current-sense calibration analyzer while keeping the ES9080 DAC running as I2S master (24.576 MHz BCLK, 384 kHz WCLK).

## How It Works

1. **`play_cal()` (`src/main.xc`)** locks `p_adc_data` to `t + 129` (CH1 = Slot 0, CH2 = Slot 1) and reads both 24-bit ADC channels at **384 kHz** as signed Q31 (`bitrev(raw) & ~0xFFu`).
2. Every 8 samples (`384 kHz -> 48 kHz`), a non-blocking 64-entry ring buffer passes:
   - 8-sample boxcar-averaged CH1 & CH2 (`48 kHz`)
   - 384 kHz peak magnitude (`pk1`, `pk2`)
   - 384 kHz wideband sum-of-squares (`wb1`, `wb2`)
3. **`adc_cal_push()` (`src/spdif_asrc.c`)** runs an integer-MAC 480-sample Hann-windowed 3-bin DFT (bins 9, 10, 11 = 900 / 1000 / 1100 Hz) averaged over 100 blocks (**1.000 s**) to extract:
   - Exact tone frequency (`850..1150 Hz`)
   - Narrowband 1 kHz fundamental RMS (immune to Class-D HF switching ripple, DC offset, 50 Hz hum, and harmonics, with analytical Hann scalloping and 8-sample boxcar correction)
   - 48 kHz-band RMS, 384 kHz wideband RMS, 384 kHz Peak, and DC offset.

## How to Run

```powershell
# Build
cmd /c "call C:\XMOS\XTC\15.3.1\SetEnv.bat && cmake --build build"

# Flash & stream 1-second calibration blocks over xSCOPE
cmd /c 'call C:\XMOS\XTC\15.3.1\SetEnv.bat && xrun --xscope --adapter-id F8T2E2RE "bin\Debug\hello_world_Debug.xe"'
```

No S/PDIF cable is required — the ES9080 generates BCLK/WCLK internally. Drive a known ~1 kHz AC current measured with a True-RMS ammeter (e.g. XDM1041) through the current-sense shunt of **IN1** or **IN2**, wait 3–4 seconds for the reading to settle, and compute:

$$I_{\text{peak,FS}} = \frac{I_{\text{meas,RMS}}}{\text{1kHz\_RMS\_FS}}, \qquad I_{\text{RMS,FS}} = \frac{I_{\text{peak,FS}}}{\sqrt{2}}$$

---

## Measured Calibration Results (PGA = +30 dB, 384 kHz)

### Channel 1 (IN1) — Measured 2026-12-06
- **Load:** 0.82 Ω resistive load driven by Class-D amplifier (no voice-coil inductance)
- **Reference current (XDM1041):** `494.43 mA RMS` @ `1 kHz`
- **Measured `1kHz_RMS`:** `0.12504 FS` (`-18.06 dBFS`, `268,525,000 Q31`)
- **48 kHz RMS / 384 kHz RMS / 384 kHz Peak:** `-17.82 dBFS` / `-17.62 dBFS` / `-7.0 dBFS`
- **DC offset:** `±0.0002 FS`
- **Calibrated Full Scale (+30 dB PGA):**
  - **Full-scale peak (`Q31 = ±2^31`):** `I_peak_FS = 3.954 A_peak`
  - **Full-scale sine RMS (`-3.01 dBFS`):** `I_RMS_FS = 2.796 A_RMS`
  - **Sensitivity:** `543,102,000 Q31 / A` (`0.2529 FS / A_peak`, `1.841 nA / Q31`)

### Channel 2 (IN2) — Pending
- `C14` and `C15` not yet populated on the PCB during the 2026-12-06 run (measured open-input noise floor: `-87.6 dBFS` @ 48 kHz, `-77.1 dBFS` @ 384 kHz).
- Re-run this branch after populating `C14` and `C15` to record CH2 full-scale calibration.
