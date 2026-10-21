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
- **IR3109 4-pole VCF** modelled on the circuit: resonance through a differential pair, true
  tuning and 1:1 Pitch Follow across the range, bass thinning as resonance rises; plus the
  JX's single non-resonant **HPF** on the voice mix.
- One ADSR per voice fanned to **VCA, VCF and DCO pitch** (independent depth + polarity).
- Envelopes, LFO and all control voltages run on the JX's ~10 ms CPU loop; the VCA's RC-smoothed
  CV keeps it click-free. One shared LFO (Triangle / Square / Random) with a per-voice Delay.
- **Dual-BBD stereo chorus** from the schematic: two MN3009 lines swept in anti-phase by a slow
  triangle, with 4-pole Butterworth pre/post filters (Off / I authentic / II faster).
- Not velocity-sensitive, like the original keyboard. HOLD pedal (CC64). Mono/Unison remember held notes.
- **Drift** modelled on the two master oscillators (DCO-1 vs DCO-2 beat slowly) plus per-voice
  filter/VCA tolerances.
- **33 factory presets** — pads & strings, brass, keys, bass, leads, sync/metal and FX
  (Patch page → Preset). Loading a preset keeps your octave, tuning, bend range, volume and drift.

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
| **Patch** | Patch (01–33) · Random · Init · Master Tune · Bend Range · Key Assign · Volume · Drift |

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
