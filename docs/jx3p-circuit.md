# JX-3P: circuit facts and measured laws

Tags: [S] schematic or service notes, [M] measured on a recording with the panel in view, [D] derived, [U] unsure.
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
| Cutoff, ENV Mod | 13.5 Hz x 2^(11.9 (cutoff + env x ENV Mod)): ENV Mod 2.8 and 4.6, peak and sustain, all from one constant | [M] V1 |
| Pitch Follow | 106 % at 10 over D4 to D5 (the panel prints 100 % at 8) | [M] V1, [U] between units |
| CV smoothing | C104 0.47 uF: 1.4 ms | [S] |
| Resonance | TR103/TR104 back to back, 2.2M base: saturating. Sine 12 dB under a full saw. Bass drops 10 to 12 dB at 10 (model: 14, the value of any uncompensated 4-pole loop) | [S], [M] V1 |
| VCA | one 2SC945 as variable resistor into IC101: exp-shaped current, h2 -37 dB on the resonance sine. 2 x 2.2 ms on its CV | [S], [M] V1 |
| HPF | BA662 one-pole, 3.3 nF, 560R / 150k: linear in the CV, 0 to 1.28 kHz | [S], [D]; the knob-to-CV table is [U] |
| Chorus clock | ramp charged by a constant current up to the sweep voltage: the **period**, so the delay, is linear in the triangle. "40k-200kHz" | [S] |
| Chorus delays | 3.33 +- 1.87 and 3.10 +- 1.80 ms in opposition, 0.474 Hz (V2) and 0.490 Hz (V1), wet 1.4 x dry; five passages agree, 1/triangle fits worse everywhere | [M] V1, V2 |
| BBD | biased so a 3-key chord clips both peaks equally | [S] BBD Bias |
| Attack | linear; 2.1: 0.108 s, 4.7: 0.44 s. Above 5 extrapolated | [M] V1, [U] |
| Decay, Release | exponential; tau 0.25 s at 4.9 and 4.6, about 0.5 s at 5.5, under 10 ms near 0.5. Above 6 extrapolated | [M] V1, [U] |
| Sustain | linear | [M] V1 |
| LFO rate | linear: 3.15: 2.95 Hz, 4.7: 4.39, 5.2: 4.87, 6.3: 5.5 | [M] V1 |
| LFO depth | VCF +-0.60, 0.72, 1.13 octave at 4.6, 4.8, 5.6: square law, 3.1 x k^2. DCO +-1.5 semitone at 8 | [M] V1, law [U] |
| LFO shapes | sine, square, random, and B10 "D": a new value every CPU loop | V1, florian-anwander.de |
| ENV to DCO | 16.5 semitones at 7: linear, 24 at 10 | [M] V1 |

**Independent check:** the 32 factory patches, played untouched, spread over 18.6 dB of loudness with the old guessed laws and 11.4 dB with these.

## Preset banks A and B
No dump of the ROM banks is public. Each patch was matched to a recording: same notes rendered by this engine, knobs searched by CMA-ES, distance = mean dB error over log bands and time, power-averaged so DCO beating does not count, level free. Attack was read off the waveform, not searched.

| Patches | Recording |
|---|---|
| A1, A2, A8, A9, A10, B6, B10, B12 | real JX-3P, direct (Jorb) [M] |
| A3 to A7, A11 to A16 | real JX-3P, Roland's own A-section demo video, direct mono [M] |
| B1 to B5, B7, B8, B9, B11, B13 to B16 | Roland JX-03, the maker's digital re-issue of the same bank [M on the JX-03, U for the JX-3P] |

Mean distance over the 32: 7.7 dB before, about 3.6 after. Weakest: A2, A10, A14, B3, B5, B13 (over 5 dB). Bank A was also scored on JX-03 notes that were never fitted.
- **Planet, Juicy Funk**: inverted ENV on the filter. **Chime**: METAL with DCO-2 8.2 semitones above DCO-1's pitch (162 and 261 Hz). **Pulsar**: random LFO at 12.5 steps/s (one JX-3P passage agrees). **Voice**: a fixed-width pulse with the resonance on its 3rd harmonic.
- Vibrato on the JX-03: Violin 5.5 Hz +-11 cents, Song Whistle 6.3 Hz +-47 cents, both delayed. Voice has none on the JX-3P, so ours is on the wheel only.
- Not measured, chosen: Chorus on for all 32, and the vibrato rate where a patch has none.
- Read the player's hands before trusting a filmed demo: passages with a hand on the panel or the ribbon were dropped.

## What nobody has settled
Envelope times above 6, the HPF knob table, the noise level, LFO Delay, tolerance of Pitch Follow between units. A recording of a real unit at known settings would settle each one.

## Probes
`tests/run.sh` (Docker; `JX_GCC=<image>` to pick a compiler) checks the built engine against the numbers above; `run.sh loud` prints the level of every patch; `run.sh wav OUT PRESET SECONDS key=val -- notes` renders a chord. The chorus was judged by running the recordings' own analysis on such a render: 3.30 +- 1.87, 3.07 +- 1.80 ms, 0.482 Hz, 1.41.

Sources: JX-3P Service Notes (July 1983); main and panel board schematics and photos, https://www.florian-anwander.de/roland_jx3p/
