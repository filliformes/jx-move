# JX-3P: circuit facts and measured laws

Tags: [P] the program, read and run in an 8031 emulator; [S] schematic or service notes, [M] measured on a recording with the panel in view, [D] derived, [U] unsure.
Recordings (kept out of the repo): **V1** Jorb, "The Best Vintage Roland" (2:50 to 8:00, direct sound, PG-200 filmed from above); **V2** Espen Kraft, "A Fantastic Classic" (direct stereo). Two different machines. V1's recording chain rolls the treble off (same droop on saw, square and noise at any note; V2 is flat to 10 kHz), so V1 levels were read against that curve. Knobs are read to about +-0.2.

| Part | Fact | Source |
|---|---|---|
| Saw | C115 1 nF through R143 33k, 0 to -12 V; TR108 resets it and holds ~30 us | [S], hold [M] |
| Pulse | same integrator at maximum current: fixed ~80 us ramp. Area 62 to 78 us of full swing at 73, 185, 220 Hz | [S], [M] V1 |
| Square | 5 V / 12k against saw 12 V / 22k into 56R: 0.62 of the saw's swing, +1.9 dB at the fundamental | [S], [M] V1 |
| Noise | about 0.25 of the saw (rms) by the schematic, 0.11 on V1; 0.20 used | [U] |
| Low saws | charge CV is a few mV per 10 Hz, so DAC offsets make voices fall short or clip | [S] D/A Offset |
| Source Mix | TR105/TR106 as variable resistors from 56R into a shared 1k; BAL1 = 9.4 V x mix, BAL2 = 8.33 - BAL1, zeners at 5.1 V | [S] |
| VCF | IR3109, 4 x 330 pF, 68k / 560R. 4 poles, fits the open-filter curve | [S], [M] |
| VCF CV | one 12-bit word, 4.7 V x 555R / 12.06k (R109 is **4.7k**: colour bands on the board photo) / 18 mV = 12 octaves | [S], [D] |
| Cutoff, ENV Mod | DAC = clip(cutoff + LFO), + key, clipped, + ENV x ENV Mod, clipped. 254/256 of 12 octaves each. Neg adds (1 - ENV). 13.5 Hz at DAC 0 fits every patch best | [P], [S], [M] |
| Pitch Follow | 2 DAC steps per semitone above the bottom key at 10: 1.116 octave per octave (1.00 near 9; the panel prints 100 % at 8) | [P] |
| CV smoothing | C104 0.47 uF: 1.4 ms | [S] |
| Resonance | TR103/TR104 back to back, 2.2M base: saturating. Sine 12 dB under a full saw. Bass drops 10 to 12 dB at 10 (model: 14, the value of any uncompensated 4-pole loop) | [S], [M] V1 |
| VCA | one 2SC945 as variable resistor into IC101: exp-shaped current, h2 -37 dB on the resonance sine. 2 x 2.2 ms on its CV | [S], [M] V1 |
| HPF | BA662 one-pole, 3.3 nF, 560R / 150k: linear in the CV, 0 to 1.28 kHz | [S], [D]; the knob-to-CV table is [U] |
| Chorus clock | ramp charged by a constant current up to the sweep voltage: the **period**, so the delay, is linear in the triangle. "40k-200kHz" | [S] |
| Chorus delays | 3.33 +- 1.87 and 3.10 +- 1.80 ms in opposition, 0.474 Hz (V2) and 0.490 Hz (V1), wet 1.4 x dry; five passages agree, 1/triangle fits worse everywhere | [M] V1, V2 |
| BBD | biased so a 3-key chord clips both peaks equally | [S] BBD Bias |
| Attack | straight, one 16-bit rate table for every time: 0.106 s at 2, 0.23 at 2.5, 0.58 at 5, 1.9 at 8, 4.0 at 10. Below 2.5 the knob is four times coarser | [P] |
| Decay, Release | exponential, same table: tau 0.25 s at 2.5, 0.62 at 5, 4.1 at 10. Heard about twice as fast, because of the VCA threshold | [P], [M] |
| Sustain | linear | [M] V1 |
| LFO rate | a 16-bit count of 48 x byte + 192 per loop, half a cycle = whole loops: 0.13 Hz at 0, 1.75 at 2, 3.98 at 5, 7.3 at 10 | [P]; three patches agree within 1 % [M] |
| CPU loop | 11.4 ms: DCO pitch, LFO and switches once, envelopes, VCF and VCA twice (4.5 and 6.9 ms apart). Hardly moves with the number of keys | [P] |
| LFO Delay | a ramp from the same rate table, silent for its first quarter; restarts when a key goes down with none held | [P] |
| VCA CV | ENV x 0.906 Level + a standing 12/256, just under the transistor's threshold | [P]; threshold [M] on six decays |
| Bender | 2, 4 or 7 semitones | [P] |
| LFO depth | linear: DCO +-1.8 semitone, VCF +-2.2 octaves at 10 | [P] |
| LFO shapes | triangle (the panel draws a sine), square, random twice per cycle, and "D": a new value every loop | [P] |
| ENV to DCO | linear, 23.6 semitones at 10; Neg adds (1 - ENV) | [P] |

**Independent check:** with every knob where the program puts it and nothing fitted, the engine is 2.0 to 6.9 dB from 18 recorded patches (mean 4.0; patches fitted freely to the same recordings reached 3.6 over the whole set). Note decays follow within 1 to 3 dB. Synth Brass II is left out: its recording does not evolve like the ROM patch.

## Preset banks A and B
The 32 patches sit in the program ROM as 21 bytes each (3 of switches, 18 pots, 0 to 254), in the layout Phaysis published for the data cassette. They are the same 32 patches as the factory cassette's C1 to D16, byte for byte once rounded. A listing of the program by O. Dahlmann (2002) gave the way in. The ROM and the listing are Roland's: they stay out of the repo, and no code is copied. Random values come from our own generator (the program reads its own code as noise).

A patch is never retuned to fit a recording. If one sounds wrong, a law is wrong.

## What nobody has settled
The analog side of the HPF, Source Mix and Fine Tune ranges, the noise level, and differences between units. Weakest patches against the recordings: String II, Clav, Celesta, Brass I (5.7 to 6.7 dB).

## Probes
`tests/run.sh` (Docker; `JX_GCC=<image>` to pick a compiler) checks the built engine against the numbers above; `run.sh loud` prints the level of every patch; `run.sh wav OUT PRESET SECONDS key=val -- notes` renders a chord. The chorus was judged by running the recordings' own analysis on such a render: 3.30 +- 1.87, 3.07 +- 1.80 ms, 0.482 Hz, 1.41.

Sources: JX-3P Service Notes (July 1983); main and panel board schematics and photos, https://www.florian-anwander.de/roland_jx3p/
