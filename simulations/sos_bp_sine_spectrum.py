"""Side tones of a coherent 25 Hz sine, with and without shaped dither.

The record starts after the resonator has settled. The FFT length is an
integer number of sine periods, so a rectangular window has no leakage and
every harmonic of 25 Hz falls in a single bin.
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import sos_bp_chirp as sos

FS = sos.FS
F_SINE = 25.0
PERIOD = FS // int(F_SINE)  # 15360 samples, exact
SETTLE_PERIODS = 50  # 2.0 s, about fifty time constants
FFT_PERIODS = 250  # 10.0 s, bin spacing 0.1 Hz
SPAN = 1 << 30  # one Q27.4 LSB in the accumulator

B0, B1, B2, A1, A2 = sos.B0, sos.B1, sos.B2, sos.A1, sos.A2


def narrow(codes, dither=None):
    """Q27.4 direct form I. Dither is shaped: the whole distance from the
    undithered sum to the truncated y is fed back."""
    x1 = x2 = y1 = y2 = error = 0
    out = np.empty(codes.size, dtype=np.int64)
    for n, x31 in enumerate(codes):
        x = sos.sat32(int(x31) >> 4)
        acc = error + B0 * x + B1 * x1 + B2 * x2 - A1 * y1 - A2 * y2
        dithered = acc if dither is None else acc + int(dither[n])
        y = sos.sat32(dithered >> 30)
        error = acc - (y << 30)
        x2, x1 = x1, x
        y2, y1 = y1, y
        out[n] = sos.sat32(y << 4)
    return out


def wide(codes):
    x1 = x2 = y1 = y2 = error = 0
    out = np.empty(codes.size, dtype=np.int64)
    half = 1 << 56
    for n, x31 in enumerate(codes):
        x = int(x31) << 57
        acc = error + B0 * x + B1 * x1 + B2 * x2 - A1 * y1 - A2 * y2
        y = acc >> 30
        error = acc - (y << 30)
        x2, x1 = x1, x
        y2, y1 = y1, y
        rounded = (y + half) >> 57 if y >= 0 else -(((-y) + half) >> 57)
        out[n] = sos.sat32(rounded)
    return out


def sine_q31(n):
    phase = 2.0 * np.pi * F_SINE * np.arange(n) / FS
    return np.rint(np.sin(phase) * sos.Q31_MAX).astype(np.int64)


def rpdf(n, rng):
    """Rectangular dither, ±0.5 Q27.4 LSB, in accumulator units."""
    return rng.integers(0, SPAN, n, dtype=np.int64) - (SPAN // 2)


def tone_db(samples):
    """Bin magnitude in dBFS. 0 dBFS is a full-scale sine. No window."""
    spec = np.fft.rfft(samples)
    mag = np.abs(spec) / samples.size
    mag[1:-1] *= 2.0
    db = 20.0 * np.log10(np.maximum(mag, 1e-24))
    freq = np.fft.rfftfreq(samples.size, 1.0 / FS)
    return freq, db, mag


def top_bins(freq, db, k=12, f_max=400.0):
    band = np.flatnonzero(freq <= f_max)
    order = band[np.argsort(db[band])[-k:]][::-1]
    return [(float(freq[i]), float(db[i])) for i in order]


def save_plot(freq, db_off, db_on, path):
    fig, axes = plt.subplots(2, 1, figsize=(11.0, 6.6), layout="constrained")
    spans = ((0.0, 200.0), (20.0, 30.0))
    for axis, (lo, hi) in zip(axes, spans):
        keep = (freq >= lo) & (freq <= hi)
        axis.plot(freq[keep], db_off[keep], color="#9c2f2f", linewidth=0.8, label="No dither")
        axis.plot(freq[keep], db_on[keep], color="#1f4e79", linewidth=0.8, label="RPDF ±0.5 LSB")
        axis.set_xlim(lo, hi)
        axis.set_ylim(-200.0, -110.0)
        axis.set_ylabel("dBFS")
        axis.grid(True, color="#dddddd", linewidth=0.6)
        axis.legend(loc="upper right", frameon=False)
    axes[1].set_xlabel("Frequency (Hz)")
    fig.suptitle(
        f"Error against the reference, 25 Hz sine after {SETTLE_PERIODS / F_SINE:.0f} s settling, "
        f"FFT {FFT_PERIODS} periods, df = {F_SINE / FFT_PERIODS:.1f} Hz, no window"
    )
    fig.savefig(path, dpi=140)
    plt.close(fig)


def main():
    assert FS % int(F_SINE) == 0
    n_settle = SETTLE_PERIODS * PERIOD
    n_fft = FFT_PERIODS * PERIOD
    n = n_settle + n_fft
    codes = sine_q31(n)
    rng = np.random.default_rng(1)
    dither = rpdf(n, rng)

    ref = wide(codes)[n_settle:]
    off = narrow(codes)[n_settle:]
    on = narrow(codes, dither)[n_settle:]
    # Amplitude relative to a full-scale peak. Integer codes are exact in float64.
    scale = np.float64(sos.FULL_SCALE)
    err_off = (ref - off) / scale
    err_on = (ref - on) / scale

    freq, db_off, _ = tone_db(err_off)
    _, db_on, _ = tone_db(err_on)
    _, db_ref, _ = tone_db(ref / scale)

    out = Path(__file__).with_name("sine25_sidebands.png")
    save_plot(freq, db_off, db_on, out)

    def level(db, hz):
        return float(db[int(round(hz / F_SINE * FFT_PERIODS))])

    print(f"wrote {out}")
    print(f"N = {n_fft}, df = {F_SINE / FFT_PERIODS:.3f} Hz, settle = {n_settle / FS:.1f} s")
    print(f"reference 25 Hz {level(db_ref, 25):.2f} dBFS, 50 Hz {level(db_ref, 50):.1f} dBFS")
    for name, db in (("no dither", db_off), ("RPDF", db_on)):
        print(name)
        for hz in (0, 25, 50, 75, 100, 125, 150, 175, 225):
            print(f"  {hz:6.1f} Hz  {level(db, hz):7.2f} dBFS")
        others = [
            (hz, val)
            for hz, val in top_bins(freq, db, 8, 200.0)
            if abs(hz / F_SINE - round(hz / F_SINE)) > 1e-6
        ]
        print("  strongest bins beside the 25 Hz harmonics:")
        for hz, val in others[:6]:
            print(f"    {hz:8.2f} Hz  {val:7.2f} dBFS")


if __name__ == "__main__":
    main()
