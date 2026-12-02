"""Log-chirp through one bandpass SOS at 384 kHz.

Coefficients are Q30.1. The signal inside the filter is Q27.4, and the
truncation residual of y is added to the next sample's MAC. The reference
keeps the same coefficients with a Q88.7 state and a 128-bit MAC. Both
paths take and return q31.

Q30.1, Q27.4 and Q88.7 count fraction bits, then integer bits, with the
sign bit extra. q31 is a signed value with 31 fraction bits.
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

FS = 384_000
FC = 25.0
Q = 3.0
F0 = 10.0
F1 = 200.0
SECONDS = 2.0

# RBJ constant-0 dB peak bandpass, rounded to Q30.1 (value = n / 2**30).
B0 = 73199
B1 = 0
B2 = -73199
A1 = -2147337069
A2 = 1073595425

Q31_MAX = 2147483647
Q31_MIN = -2147483648
FULL_SCALE = 2.0**31


def sat32(value):
    if value > Q31_MAX:
        return Q31_MAX
    if value < Q31_MIN:
        return Q31_MIN
    return value


def chirp_q31(n_samples):
    """0 dBFS log chirp. Peak code is 2**31 - 1, since q31 cannot hold +1."""
    t = np.arange(n_samples, dtype=np.float64) / FS
    duration = n_samples / FS
    k = np.log(F1 / F0)
    phase = (2.0 * np.pi * F0 * duration / k) * (np.exp(k * t / duration) - 1.0)
    codes = np.rint(np.sin(phase) * Q31_MAX).astype(np.int64)
    return t, codes


def run_filters(codes):
    """Return reference and Q27.4 outputs as float amplitudes in [-1, 1)."""
    x1 = x2 = y1 = y2 = error = 0
    wx1 = wx2 = wy1 = wy2 = werror = 0
    reference = np.empty(codes.size, dtype=np.float64)
    narrow = np.empty(codes.size, dtype=np.float64)

    for n, x31 in enumerate(codes):
        x = sat32(int(x31) >> 4)
        acc = error + B0 * x + B1 * x1 + B2 * x2 - A1 * y1 - A2 * y2
        y = sat32(acc >> 30)
        error = acc - (y << 30)
        x2, x1 = x1, x
        y2, y1 = y1, y
        narrow[n] = sat32(y << 4) / FULL_SCALE

        wx = int(x31) << 57
        wacc = werror + B0 * wx + B1 * wx1 + B2 * wx2 - A1 * wy1 - A2 * wy2
        wy = wacc >> 30
        werror = wacc - (wy << 30)
        wx2, wx1 = wx1, wx
        wy2, wy1 = wy1, wy
        half = 1 << 56
        rounded = (wy + half) >> 57 if wy >= 0 else -(((-wy) + half) >> 57)
        reference[n] = sat32(rounded) / FULL_SCALE

    return reference, narrow


def save_plot(time, reference, error, path):
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(11.0, 6.4), layout="constrained")
    axes[0].plot(time, reference, color="#1f4e79", linewidth=0.4)
    axes[1].plot(time, error, color="#9c2f2f", linewidth=0.4)

    t_fc = SECONDS * np.log(FC / F0) / np.log(F1 / F0)
    for axis in axes:
        axis.axvline(t_fc, color="#888888", linewidth=0.7, linestyle="--")
        axis.grid(True, color="#dddddd", linewidth=0.6)
        axis.set_xlim(0.0, time[-1])

    axes[0].set_ylabel("Referens")
    axes[1].set_ylabel("Referens − Q27.4")
    axes[1].set_xlabel("Tid (s)")
    axes[0].annotate(
        "25 Hz",
        xy=(t_fc, 0.92),
        xycoords=("data", "axes fraction"),
        xytext=(6, 0),
        textcoords="offset points",
        color="#555555",
        va="top",
    )
    fig.suptitle("Log-chirp 10–200 Hz, 0 dBFS, fs = 384 kHz, bandpass fc = 25 Hz, Q = 3")
    fig.savefig(path, dpi=140)
    plt.close(fig)


def main():
    n_samples = int(FS * SECONDS)
    time, codes = chirp_q31(n_samples)
    reference, narrow = run_filters(codes)
    error = reference - narrow
    out = Path(__file__).with_name("chirp_ref_vs_q274.png")
    save_plot(time, reference, error, out)

    rms_ref = np.sqrt(np.mean(reference**2))
    rms_err = np.sqrt(np.mean(error**2))
    full_scale_rms = 1.0 / np.sqrt(2.0)
    print(f"wrote {out}")
    print(f"reference rms {20 * np.log10(rms_ref / full_scale_rms):.2f} dBFS")
    print(f"error rms {20 * np.log10(rms_err / full_scale_rms):.2f} dBFS")
    print(f"error peak {20 * np.log10(np.max(np.abs(error))):.2f} dB")


if __name__ == "__main__":
    main()
