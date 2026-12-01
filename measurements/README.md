# Measurements

CLIO measurements of a 1 kHz tone from the ES9080, balanced on TRS1 and TRS2.

The tone is `sin()` in double precision, rounded to 24 bits, at about 1 Vrms. The 3rd harmonic is relative to the fundamental.

48, 96, 192 and 384 kHz use the 49.152 MHz oscillator directly. 44.1, 88.2 and 176.4 kHz use the ES9080 PLL to make 45.1584 MHz from that oscillator. The same 999.9 Hz on every rate is the crystal, about −100 ppm, and shows that the PLL tracks it.

| Sample rate | Level | 3rd harmonic | Frequency |
| --- | ---: | ---: | ---: |
| 44.1 kHz | 1.014 Vrms | −113 dB | 999.9 Hz |
| 48 kHz | 1.013 Vrms | −113 dB | 999.9 Hz |
| 88.2 kHz | 1.011 Vrms | −113 dB | 999.9 Hz |
| 96 kHz | 1.011 Vrms | −114 dB | 999.9 Hz |
| 176.4 kHz | 1.011 Vrms | −113 dB | 999.9 Hz |
| 192 kHz | 1.012 Vrms | −113 dB | 999.9 Hz |
| 384 kHz | 1.011 Vrms | −113 dB | 999.9 Hz |
