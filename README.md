# JX

*(module id `jx-move`)*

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
  CV keeps it click-free. One shared LFO (Sine / Square / Random / Fast Random) with a per-voice Delay.
- **Dual-BBD stereo chorus**: two MN3009 lines swept in opposition, 1.3 to 5.2 ms at 0.48 Hz, as
  measured on two real JX-3Ps, clipping firmly on loud chords (Off / I authentic / II deeper extra).
- Not velocity-sensitive, like the original keyboard. HOLD pedal (CC64). Mono/Unison remember held notes.
- **Drift** modelled on the two master oscillators (DCO-1 vs DCO-2 beat slowly) plus per-voice
  filter/VCA tolerances.
- **Preset banks A1–B16** (01–32) — the 32 ROM presets named on the JX-3P's front panel
  (String I … Jet). No dump of the ROM is public, so these are reconstructions: each one was matched,
  note for note, to a recording of that patch. Bank A, Synth Brass II, Fat Fifth and Sync Sweep come
  from real JX-3Ps, the rest of bank B from Roland's own JX-03 re-issue.
- **Even levels**: all 97 patches are trimmed to the same measured loudness, without changing their knobs.
- **The JX-3P factory bank** — patches 33–64 are the original programmable bank C1–D16,
  decoded from Roland's factory data cassette (every record checksum-verified, both tape copies
  agreeing). Knob positions are the tape's own pot readings; the knob laws were measured on
  filmed JX-3Ps (`docs/jx3p-circuit.md`), so the readings mean what they meant on the hardware.
- **33 JX-move originals** (65–97; 65 is Init) — pads, brass, keys, bass, leads, sync/metal and FX.
  Loading a patch keeps your octave, tuning, bend range, volume and drift.
- **Mod wheel = the JX's LFO Trigger**: on a DCO whose LFO switch is off, the wheel brings in
  vibrato at the patch's LFO Depth (owner's manual, Note 2).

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
| **Patch** | Patch (01–97) · Random · Init · Master Tune · Bend Range · Key Assign · Volume · Drift |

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

v0.1.0, first release. The engine is checked against numbers measured on real JX-3Ps
(`tests/run.sh`; facts, sources and what is still unsure in `docs/jx3p-circuit.md`).

## License

MIT — see [LICENSE](LICENSE).
