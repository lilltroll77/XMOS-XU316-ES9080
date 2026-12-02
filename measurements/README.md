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

## ADC to DAC phase at 384 kHz

CLIO measured the path from the ES9826 input to the ES9080 output. CLIO B was an analog loopback and was the reference, so the phase below is the board.

Both converters run at 384 kHz. The ES9080 is I2S master with the minimum-phase slow roll-off. The ES9826 is I2S slave on those clocks, with the same filter. PGA gain is +30 dB on both channels, normalization is off, and the ADC attenuation is 0 dB. ADC channel 1 is on TRS3 and channel 2 is on TRS4. The 1 kHz sine is still on TRS1 and TRS2.

A 47 µF capacitor is fitted on the ADC input. The ADC input impedance is 2.5 kΩ. The digital DC-block in the ES9826 is still at its default, which is on. The datasheet does not state that filter's cutoff.

| Frequency | Phase | Equivalent delay |
| --- | ---: | ---: |
| 10 Hz | +10° | |
| 4.05 kHz | −45° | 31 µs |
| 17.3 kHz | −180° | 29 µs |
| 35.6 kHz | −360° | 28 µs |

The +10° at 10 Hz is the high-pass of 47 µF into 2.5 kΩ. That pole is 1.35 Hz, which is +7.7° at 10 Hz. The electrolytic is ±20%, and a capacitor 20% under its nominal value is +9.6°. A 29 µs delay is only −0.1° at 10 Hz, so it does not show in that point. At 4 kHz the same pole is +0.02°.

From 4 kHz up the phase is a delay of about 29 µs. It gets slightly shorter toward 36 kHz, which is what the minimum-phase slow filters do.

The published delays at 384 kHz are 15.3 µs for the ES9826 and 5.2 µs for the ES9080. The ES9826 figure is its minimum-phase slow filter, 133 µs at 44.1 kHz, scaled with sample rate. The ES9080 figure is 2/fs for the minimum-phase slow roll-off. The sum is 20.5 µs: about −30° at 4.05 kHz, −128° at 17.3 kHz, and −263° at 35.6 kHz.

The measurement is about 8 µs longer than that sum. One I2S frame in the loop is 2.6 µs. The board has eight 300 Ω resistors and eight 2.2 nF capacitors, which add 0.7 µs if they are the DAC output network. The ES9826 4× and 2× FIR stages are still enabled, and their delay is not part of the 133 µs table.
