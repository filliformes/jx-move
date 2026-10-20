# JX-move

A faithful **Roland JX-3P** port for [Ableton Move](https://www.ableton.com/move/),
built for the [Schwung](https://github.com/charlesvestal/schwung) framework.

> Clean-room emulation modelled from the JX-3P service notes and schematics — no
> circuit netlists or original firmware are used. Not affiliated with or endorsed by Roland.

## Features

- **6-voice polyphonic** (plus Unison and Mono modes), two DCOs per voice.
- JX-style DCOs modelled on the service-note circuit: a constant-amplitude **Saw**, the raw
  **Square**, and the JX **Pulse** (the over-biased integrator, so its width is fixed in time,
  not duty), plus **Noise** on DCO-2. Band-limited with 4-point BLEP/BLAMP at exact event times.
- **Cross-Mod: Off / Sync / Metal** — hard sync and the signature inharmonic "metal" mode.
- **4-pole VCF** (IR3109-style) with resonance, LFO + ENV modulation, key follow, and a
  separate non-resonant **HPF**.
- One ADSR per voice fanned to **VCA, VCF and DCO pitch** (independent depth + polarity).
- One shared LFO (Triangle / Square / Random) with Rate, and a Delay that fades in per voice.
- **BBD-style stereo chorus** (Off / I / II) with compander breathing and gated BBD hiss.
- Not velocity-sensitive, like the original keyboard.
- Per-voice analog **Drift**.
- **33 factory presets** — pads & strings, brass, keys, bass, leads, sync/metal and FX
  (Patch page → Preset). Loading a preset keeps your octave, tuning, bend range, volume and drift.

## Pages & controls

Browse pages with the jog wheel; Knobs 1–8 edit the current page.

| Page | Knobs 1–8 |
|------|-----------|
| **Root** | Cutoff · Resonance · Env Mod · Source Mix · LFO Rate · Attack · Release · Chorus |
| **Oscillators** | Range 1 · Wave 1 · Range 2 · Wave 2 · Cross Mod · DCO2 Tune · Fine · Source Mix |
| **Pitch Mod** | LFO→Pitch · Env→Pitch · Pitch Pol · FM-LFO1 · FM-ENV1 · FM-LFO2 · FM-ENV2 · Octave |
| **Filter** | HPF · Cutoff · Resonance · LFO Mod · Env Mod · Pitch Follow · Env Pol · VCA Mode |
| **Env / LFO** | Attack · Decay · Sustain · Release · LFO Wave · LFO Rate · LFO Delay · VCA Level |
| **Patch** | Preset · Rnd Patch · Init · Master Tune · Bend Range · Polyphony · Volume · Drift |

## Building

```
./scripts/build.sh
```

Requires Docker (ARM64 cross-compile) or an `aarch64-linux-gnu-gcc` toolchain.

## Installation

```
./scripts/install.sh
```

Or install via the Schwung Manager.

## Status

v0.1.0 in progress — faithful DCOs, Metal, IR3109-style VCF, BBD chorus and the preset bank are
built; on-device voicing is next (see `design-spec.md`).

## License

MIT — see [LICENSE](LICENSE).
