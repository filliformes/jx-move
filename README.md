# JX

*(module id `jx-move`)*

A faithful **Roland JX-3P** port for [Ableton Move](https://www.ableton.com/move/),
built for the [Schwung](https://github.com/charlesvestal/schwung) framework.

> Modelled from the JX-3P service notes, schematics, recordings of real units, and the behaviour of
> the instrument's own program, which was read and run in an emulator to measure its control laws and
> its preset settings. None of Roland's code is included. Not affiliated with or endorsed by Roland.

## Features

- **6-voice polyphonic** (plus Unison and Mono modes), two DCOs per voice.
- JX-style DCOs modelled on the service-note circuit: a constant-amplitude **Saw**, the raw
  **Square**, and the JX **Pulse** (the over-biased integrator, so its width is fixed in time,
  not duty), plus **Noise** on DCO-2. Band-limited with 4-point BLEP/BLAMP at exact event times.
- **Cross-Mod: Off / Sync / Metal** — hard sync and the signature inharmonic "metal" mode.
- **IR3109 4-pole VCF** modelled on the circuit: resonance through a differential pair, true
  tuning and 1:1 Pitch Follow across the range, bass thinning as resonance rises; plus the
  JX's single non-resonant **HPF** on the voice mix.
- One ADSR per voice fanned to **VCA, VCF and DCO pitch** (independent depth + polarity).
- **Envelopes, LFO and control voltages follow the JX's own program**: its rate table, its 11.4 ms loop,
  its LFO Delay and polarity rules. The VCA's RC-smoothed CV keeps it click-free. One shared LFO
  (Sine / Square / Random / Fast Random).
- **Dual-BBD stereo chorus**: two MN3009 lines swept in opposition, 1.3 to 5.2 ms at 0.48 Hz, as
  measured on two real JX-3Ps, clipping firmly on loud chords (Off / I authentic / II deeper extra).
- Not velocity-sensitive unless you ask (see MODS), like the original keyboard. HOLD pedal (CC64).
  Mono/Unison remember held notes.
- **Pitch wheel** (Bend Range) and **mod wheel** (vibrato on every patch, as on the MKS-30 rack version).
- **MODS page**, off by default: **Velocity** to the filter envelope, the VCA or both, with an
  **Amount** (7.5 = the MKS-30's scaling), and **Chorus Speed** (5 = the original's fixed speed).
- **Drift** modelled on the two master oscillators (DCO-1 vs DCO-2 beat slowly) plus per-voice
  filter/VCA tolerances.
- **The original presets A1–B16** (01–32), String I to Jet, with Roland's exact settings for every knob
  and switch. The factory data cassette holds the same 32 patches.
- **33 JX-move originals** (33–65; 33 is Init) — pads, brass, keys, bass, leads, sync/metal and FX.
  Loading a patch keeps your octave, tuning, bend range, volume, drift and MODS.
- **Even levels**: all 65 patches are trimmed to the same measured loudness, without changing their knobs.

## Pages & controls

The interface speaks the PG-200 programmer's language: section-named pages, panel names, and every
continuous knob on a **0–10 scale** like the printed panel. Browse pages with the jog wheel;
Knobs 1–8 edit the current page.

| Page | Knobs 1–8 |
|------|-----------|
| **Main** | Cutoff Freq · Resonance · ENV Mod · Source Mix · LFO Rate · Attack · Release · Chorus |
| **DCO-1 / DCO-2** | DCO-1 Range · DCO-1 Waveform · DCO-2 Range · DCO-2 Waveform · Cross Mod · DCO-2 Tune · DCO-2 Fine Tune · Source Mix |
| **Freq Mod** | LFO Depth · ENV Depth · ENV Polarity · DCO-1 LFO · DCO-1 ENV · DCO-2 LFO · DCO-2 ENV · Octave |
| **VCF / VCA** | HPF · Cutoff Freq · Resonance · LFO Mod · ENV Mod · Pitch Follow · ENV Polarity · VCA Mode |
| **ENV / LFO** | Attack · Decay · Sustain · Release · LFO Waveform · LFO Rate · LFO Delay Time · VCA Level |
| **MODS** | Velocity · Velocity Amount · Chorus Speed |
| **Patch** | Patch (01–65) · Random · Init · Master Tune · Bend Range · Key Assign · Volume · Drift |

## Building

```
./scripts/build.sh
```

Requires Docker (ARM64 cross-compile) or an `aarch64-linux-gnu-gcc` toolchain.

## Installation

```
./scripts/install.sh
```

Or install a release: download `jx-move-module.tar.gz` from the
[releases page](https://github.com/filliformes/jx-move/releases) and unpack it into
`/data/UserData/schwung/modules/sound_generators/` on the Move, then power-cycle.

## Status

v0.2.0. The engine is checked against the original program's behaviour and recordings of real JX-3Ps
(`tests/run.sh`; facts, sources and what is still unsure in `docs/jx3p-circuit.md`).

## License

MIT — see [LICENSE](LICENSE).
