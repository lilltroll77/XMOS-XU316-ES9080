#ifndef AUDIO_FS_H_
#define AUDIO_FS_H_

/* Sample rate in Hz. Change this and rebuild.
   48000, 96000, 192000 and 384000 use the 49.152 MHz oscillator directly.
   44100, 88200 and 176400 turn the ES9080 PLL on (45.1584 MHz out).
   176.4 kHz is 176400, four times 44.1 kHz. */
#define FS 384000

#if (FS != 44100) && (FS != 48000) && (FS != 88200) && (FS != 96000) \
    && (FS != 176400) && (FS != 192000) && (FS != 384000)
#error FS must be 44100, 48000, 88200, 96000, 176400, 192000 or 384000
#endif

#endif
