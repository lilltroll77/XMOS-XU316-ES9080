"""Decode a raw XS1_PORT_1A capture dumped by the logic-analyzer build.

The device prints lines between LOGIC_BEGIN and LOGIC_END. Each line holds
eight 32-bit port words in hex. The header gives the sample clock and
whether the MSB of each word is the oldest pin sample.
"""

import math
import sys
from collections import Counter


PREAMBLES = {
    "11101000": "Z",
    "00010111": "Z",
    "11100010": "X",
    "00011101": "X",
    "11100100": "Y",
    "00011011": "Y",
}


def load_words(path):
    sample_hz = 100_000_000
    msb_oldest = True
    words = []
    inside = False
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for line in handle:
            text = line.strip()
            if text.startswith("LOGIC_BEGIN"):
                inside = True
                for part in text.split():
                    if part.startswith("sample_hz="):
                        sample_hz = int(part.split("=", 1)[1])
                    elif part.startswith("msb="):
                        msb_oldest = part.split("=", 1)[1] == "oldest"
                continue
            if text.startswith("LOGIC_END"):
                break
            if not inside:
                continue
            for token in text.split():
                if len(token) == 8:
                    try:
                        words.append(int(token, 16))
                    except ValueError:
                        pass
    return words, sample_hz, msb_oldest


def unpack(words, msb_oldest, invert):
    bits = []
    for word in words:
        if msb_oldest:
            order = range(31, -1, -1)
        else:
            order = range(32)
        for shift in order:
            bit = (word >> shift) & 1
            bits.append(bit ^ invert)
    return bits


def run_lengths(bits):
    if not bits:
        return []
    runs = []
    level = bits[0]
    count = 1
    for bit in bits[1:]:
        if bit == level:
            count += 1
        else:
            runs.append((level, count))
            level = bit
            count = 1
    runs.append((level, count))
    return runs


def estimate_ui(runs):
    """Shortest common pulse is one unit interval."""
    lengths = [count for _level, count in runs if count < 80]
    if not lengths:
        return None
    hist = Counter(lengths)
    # Ignore single-sample spikes from a lonely glitch.
    candidates = [(length, count) for length, count in hist.items() if count >= 20]
    if not candidates:
        candidates = hist.most_common(1)
    ui = min(candidates)[0]
    return ui


def to_units(runs, ui):
    units = []
    for level, count in runs:
        n = int(round(count / ui))
        if n < 1:
            n = 1
        units.extend([level] * n)
    return units


def find_grid(units):
    """Pick the phase where an 8-UI preamble repeats every 64 UI."""
    best = None
    text = "".join(str(bit) for bit in units)
    for phase in range(64):
        hits = []
        pos = phase
        while pos + 8 <= len(text):
            name = PREAMBLES.get(text[pos:pos + 8])
            if name:
                hits.append((pos, name))
            pos += 64
        if best is None or len(hits) > len(best[1]):
            best = (phase, hits)
    return best


def bmc_bits(units, start, count):
    bits = []
    pos = start
    for _ in range(count):
        if pos + 1 >= len(units):
            return None
        bits.append(0 if units[pos] == units[pos + 1] else 1)
        pos += 2
    return bits


def subframe_audio(bits):
    """24-bit audio, aux in the low bits, transmitted LSB first."""
    if bits is None or len(bits) < 28:
        return None
    sample = 0
    for i in range(24):
        sample |= bits[i] << i
    if sample & 0x800000:
        sample -= 0x1000000
    return sample


def decode_stream(units, phase, hits):
    frames = []
    for pos, name in hits:
        data = bmc_bits(units, pos + 8, 28)
        sample = subframe_audio(data)
        if sample is None:
            continue
        frames.append((name, sample))
    pairs = []
    pending = None
    for name, sample in frames:
        if name in ("X", "Z"):
            pending = sample
        elif name == "Y" and pending is not None:
            pairs.append((pending, sample))
            pending = None
    return frames, pairs


def fit_tone(samples, fs, freq):
    w = 2 * math.pi * freq / fs
    ss = sc = cc = ys = yc = 0.0
    for i, sample in enumerate(samples):
        s = math.sin(w * i)
        c = math.cos(w * i)
        y = float(sample)
        ss += s * s
        sc += s * c
        cc += c * c
        ys += s * y
        yc += c * y
    det = ss * cc - sc * sc
    amp_s = (ys * cc - yc * sc) / det
    amp_c = (ss * yc - sc * ys) / det
    amp = math.hypot(amp_s, amp_c)
    err = 0.0
    for i, sample in enumerate(samples):
        pred = amp_s * math.sin(w * i) + amp_c * math.cos(w * i)
        err += (sample - pred) ** 2
    rms = math.sqrt(err / len(samples))
    phase = math.atan2(amp_c, amp_s)
    return rms, freq, amp, phase


def sine_fit(samples, fs):
    if len(samples) < 16:
        return None
    best = None
    # Coarse search around 1 kHz, then refine the winner.
    for freq_i in range(200, 5000, 20):
        freq = freq_i
        w = 2 * math.pi * freq / fs
        ss = sc = cc = ys = yc = 0.0
        for i, sample in enumerate(samples):
            s = math.sin(w * i)
            c = math.cos(w * i)
            y = float(sample)
            ss += s * s
            sc += s * c
            cc += c * c
            ys += s * y
            yc += c * y
        det = ss * cc - sc * sc
        if abs(det) < 1e-9:
            continue
        amp_s = (ys * cc - yc * sc) / det
        amp_c = (ss * yc - sc * ys) / det
        amp = math.hypot(amp_s, amp_c)
        err = 0.0
        for i, sample in enumerate(samples):
            pred = amp_s * math.sin(w * i) + amp_c * math.cos(w * i)
            err += (sample - pred) ** 2
        rms = math.sqrt(err / len(samples))
        if best is None or rms < best[0]:
            phase = math.atan2(amp_c, amp_s)
            best = (rms, freq, amp, phase)
    return best


def try_variant(words, msb_oldest, invert, sample_hz):
    bits = unpack(words, msb_oldest, invert)
    runs = run_lengths(bits)
    ui = estimate_ui(runs)
    if ui is None:
        return None
    units = to_units(runs, ui)
    phase, hits = find_grid(units)
    frames, pairs = decode_stream(units, phase, hits)
    rate = sample_hz / (ui * 128.0)
    return {
        "msb_oldest": msb_oldest,
        "invert": invert,
        "ui": ui,
        "rate": rate,
        "hits": len(hits),
        "pairs": pairs,
        "preamble_names": [name for _pos, name in hits[:24]],
        "edges": len(runs),
    }


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "capture/port1a_raw.txt"
    words, sample_hz, msb_header = load_words(path)
    print(f"words {len(words)} sample_hz {sample_hz} header_msb_oldest {msb_header}")
    if len(words) < 16:
        print("Ingen fångst att analysera.")
        return 1

    bits = unpack(words, True, 0)
    ones = sum(bits)
    print(f"pin samples {len(bits)} duty {ones / len(bits):.3f} edges {len(run_lengths(bits))}")

    variants = []
    for msb_oldest in (True, False):
        for invert in (0, 1):
            variant = try_variant(words, msb_oldest, invert, sample_hz)
            if variant:
                variants.append(variant)
    variants.sort(key=lambda item: item["hits"], reverse=True)
    best = variants[0]
    print(
        f"best msb_oldest={best['msb_oldest']} invert={best['invert']} "
        f"ui_samples={best['ui']} preambles={best['hits']}"
    )
    print("preamble sequence", " ".join(best["preamble_names"]))
    pairs = best["pairs"]
    print(f"stereo pairs {len(pairs)}")
    if len(pairs) < 8 or best["hits"] < 8:
        print("För få preamblar. Signalen ser inte ut som S/PDIF i den här fångsten.")
        show = run_lengths(unpack(words, True, 0))[:12]
        print("first runs", show)
        return 0

    for i, (left, right) in enumerate(pairs[:8]):
        print(f"{i:4d} {left:10d} {right:10d}")

    left = [pair[0] for pair in pairs]
    right = [pair[1] for pair in pairs]
    duration = len(words) * 32 / sample_hz
    fs = len(pairs) / duration
    for standard in (32000, 44100, 48000, 88200, 96000, 176400, 192000):
        if abs(fs - standard) / standard < 0.02:
            fs = float(standard)
            break
    crossings = []
    for i in range(len(left) - 1):
        if left[i] == 0 or left[i] < 0 < left[i + 1] or left[i] > 0 > left[i + 1]:
            span = left[i + 1] - left[i]
            frac = 0.0 if span == 0 else -left[i] / span
            crossings.append(i + frac)
    periods = [crossings[i + 2] - crossings[i] for i in range(len(crossings) - 2)]
    period = sum(periods) / len(periods) if periods else None
    print(f"capture {duration * 1000:.3f} ms audio_hz {fs:.1f} period_samples {period}")
    if period:
        fit_l = fit_tone(left, fs, fs / period)
        fit_r = fit_tone(right, fs, fs / period)
    else:
        fit_l = sine_fit(left, fs)
        fit_r = sine_fit(right, fs)
    if fit_l and fit_r:
        rms_l, freq_l, amp_l, phase_l = fit_l
        rms_r, freq_r, amp_r, phase_r = fit_r
        delta = math.degrees(phase_r - phase_l)
        while delta > 180:
            delta -= 360
        while delta < -180:
            delta += 360
        samples = delta / (360.0 * freq_l / fs) if freq_l else float("nan")
        full = float(1 << 23)
        print(
            f"left {freq_l:.1f} Hz {20 * math.log10(amp_l / full):.2f} dBFS "
            f"rms_err {rms_l:.1f}"
        )
        print(
            f"right {freq_r:.1f} Hz {20 * math.log10(amp_r / full):.2f} dBFS "
            f"rms_err {rms_r:.1f}"
        )
        print(f"phase right-left {delta:.2f} deg ({samples:.3f} samples at {freq_l:.1f} Hz)")
        same = sum(1 for a, b in pairs if a == b)
        shift = sum(1 for a, b in zip(left[1:], right[:-1]) if a == b)
        print(f"identical pairs {same}/{len(pairs)} left[n+1]==right[n] {shift}/{len(pairs) - 1}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
