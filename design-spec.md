# JX-move — a faithful Roland JX-3P port for Ableton Move (Schwung)

**Status:** design LOCKED (decisions below). Ready to scaffold on your go.

### Locked decisions (2026-10-20)
- **Polyphony:** 6 voices (hardware-accurate) + Unison/Mono mode.
- **Scope:** purist **hardware-only** v0.1.0 — only the PG-200 control set. No Modern menu, no
  (mod) extras **except** the one you approved: Chorus has an optional **II** mode (Off / I / II).
- **Name:** `JX-move` (brand: Filliformes).
- A **Modern** menu (PWM, sub-osc, stereo spread, velocity depth, etc.) is deferred to a later release.
**Author/brand:** Filliformes. **Type:** Schwung `sound_generator` (`plugin_api_v2`), sibling to `aphex-move`.

---

## 1. What the JX-3P actually is (reverse-engineered from the docs)

Sources read: *JX-3P/PG-200 Service Notes* — "JX-3P Circuit Descriptions" (p.6), "Waveforms
Switching Chart" (p.5), Block Diagram (p.4); PG-200 panel legend (p.2). Key findings:

### Voice architecture
- **6-voice polyphonic, 12 DCOs** (2 DCOs per voice). CPU assigns a note to the "most suitable"
  of 6 modules; an assigned module stays held until stolen (last-note-ish voice stealing).
- **One ADSR envelope per voice**, shared by VCF, VCA *and* DCO pitch (this is NOT a 2-envelope
  synth — the single ENV is routed three ways with independent depth/polarity). This is a key
  difference from `aphex`, which split EG1/EG2.
- **One LFO per voice** (software-generated), waveform tri / square / random, with Delay + Rate.
- CV routing confirmed verbatim from the service notes:
  - **DCO CV** = KCV + LFO + ADSR + BENDER + (RANGE/TUNING)
  - **VCF CV** = KCV + ADSR + CUTOFF + LFO
  - **VCA CV** = ADSR + LEVEL + MUTE

### DCO (Digitally Controlled Oscillator) — the "high quality" oscillator
The DCO is why the JX-3P is rock-stable and bright:
- A ~6 MHz master clock feeds an **8253 programmable counter** (16-bit + 2-bit footage divide →
  16′/8′/4′). Output is a **rectangular** wave at the note frequency.
- **Sawtooth** is made by a **constant-current integrator** (C115 charged by a current set from the
  DCO CV S/H, reset by the rectangular edge). Because charge current tracks pitch, the **saw
  amplitude stays constant across the range** — the bright, even JX-3P saw.
- A **"pulse-like sawtooth"** is produced when the CPU adds extra bias to the charge current
  (there is **no PW knob** on the hardware — pulse widths are fixed shapes, not a swept PWM).
- **DCO-1 waveforms:** pulse, square, saw. **DCO-2 waveforms:** pulse, square, saw, **noise**.
- **DCO-2 Cross Mod switch: OFF / SYNC / METAL**
  - **SYNC** — IC105 sends DCO-1-rate reset pulses to the DCO-2 counter → classic hard sync.
  - **METAL** — DCO-2 counter is *not* synced; TR107 is re-clocked on **every negative edge of
    both** DCO-1 and DCO-2 rectangulars → inharmonic, "something like ring modulation" (the
    service notes' words). This is the JX-3P's signature clangor and must be modeled, not faked.

### VCF
- **4-pole low-pass** built on the **IR3109** OTA filter chip (`mIC102`), same family as the Juno.
  Resonance via a bidirectional feedback pair (TR103/104). CV at pin 9 = KCV + CUTOFF + LFO + ADSR.
- A separate **non-resonant HPF** stage (panel "HPF") sits in the path (Juno-style tone shaping).

### VCA
- ENV or **Gate** mode (slide switch), plus a Level. Gate mode = organ-style on/off amplitude.

### Chorus
- A single **BBD (bucket-brigade) stereo chorus**, mono-in → stereo-out, **On/Off only** (no I/II
  modes like the Juno-6 — one lush mode). This plus 6-voice poly is the iconic JX-3P pad sound.

### The complete PG-200 editable control set (what we must cover)
DCO-1: Range, Waveform, Freq-Mod LFO on/off, Freq-Mod ENV on/off ·
DCO-2: Range, Waveform, Cross-Mod (off/sync/metal), Tune, Fine Tune, Freq-Mod LFO/ENV on/off ·
Pitch-mod: LFO Depth, ENV Depth, Polarity · Mixer: Source Mix · VCF: HPF, Cutoff, Resonance,
LFO Mod, ENV Mod, Pitch Follow (key track), ENV Polarity · VCA: Mode (ENV/Gate), Level ·
LFO: Waveform, Delay, Rate · ENV: Attack, Decay, Sustain, Release · Chorus: On/Off.

---

## 2. DSP plan for the port

| Block | Approach |
|---|---|
| **Oscillators** | Band-limited (PolyBLEP/minBLEP) saw + pulse + square so they're clean at Move's SR, but modeled on the JX "integrated rectangular" path: constant-amplitude saw across range, fixed-width pulse, and the CPU "biased pulse-saw" as a selectable shape. Pitch from a stable digital phasor (DCO = very stable; drift is deliberately tiny on pitch). |
| **SYNC** | True hard sync: DCO-1 phase wrap resets DCO-2 phase, BLEP-corrected. |
| **METAL** | Faithful cross-clock: DCO-2 phase advance re-triggered on edges of both oscillators → inharmonic/ring-mod character (a proper model of the TR107 re-clocking, not a plain ring mod). |
| **Noise** | White noise on DCO-2's slot. |
| **Mixer** | Source Mix crossfade DCO-1↔DCO-2 (+ noise when DCO-2=noise). |
| **VCF** | Clean-room **IR3109 4-pole OTA ladder** model (TPT/zdf, resonance with the bidirectional-feedback character + mild self-oscillation). Reuses the structure proven in `aphex` (k35_ota) but as a true 4-pole LP. Plus a 1–2 pole non-resonant HPF stage. |
| **Envelope** | One ADSR per voice (analog-style exp curves), fanned to VCA, VCF (depth+polarity), DCO pitch (depth+polarity). |
| **LFO** | Tri/square/random, Delay + Rate, per-voice; targets DCO pitch and VCF. |
| **Chorus** | BBD stereo chorus model: modulated fractional delay lines, companding + band-limiting voiced to the JX/CE tone, mono→stereo. Global (post-mix). |
| **Analog drift** | Per-voice offsets + thermal walk (strong on VCF & VCA, subtle on the stable DCO pitch), à la `aphex`'s `drift.h`. Gives polyphonic "chorus of detune". |
| **Polyphony** | Target **6 voices** (hardware-accurate) + a **Unison/Mono** mode for fat sync/metal leads. CPU budget to be confirmed on-device during build; voices are cheap (phasor + one 4-pole filter each). |
| **Velocity** | `sqrt` curve + floor + depth param (the `aphex` lesson — avoids soft hits collapsing). JX-3P itself isn't velocity sensitive; offered as an optional modern depth, default modest. |

---

## 3. Move / Schwung mapping — pages & 8-knob layout (purist v0.1.0)

Move has 8 encoders per page. Final `ui_hierarchy`: 5 knob pages + a Patch menu. Every PG-200
control is present; the only non-hardware knobs are platform necessities (octave, master tune,
bend range, poly mode, volume) and the approved Chorus II.

**root — Performance**
1. VCF Cutoff · 2. Resonance · 3. ENV Mod (→VCF) · 4. Source Mix · 5. LFO Rate · 6. Attack ·
7. Release · 8. Chorus (Off / I / II)

**OSC — DCO-1 & DCO-2**
1. Range 1 (16/8/4) · 2. Wave 1 (pulse/square/saw) · 3. Range 2 · 4. Wave 2 (pulse/sq/saw/noise) ·
5. Cross Mod (Off/Sync/Metal) · 6. DCO-2 Tune · 7. DCO-2 Fine · 8. Source Mix

**PITCH — DCO frequency modulation**
1. LFO→Pitch Depth · 2. ENV→Pitch Depth · 3. Pitch ENV Polarity · 4. FM-LFO DCO1 (on/off) ·
5. FM-ENV DCO1 (on/off) · 6. FM-LFO DCO2 (on/off) · 7. FM-ENV DCO2 (on/off) · 8. Octave

**FILTER — VCF**
1. HPF · 2. Cutoff · 3. Resonance · 4. LFO Mod · 5. ENV Mod · 6. Pitch Follow (key track) ·
7. ENV Polarity · 8. VCA Mode (ENV/Gate)

**ENV / LFO**
1. Attack · 2. Decay · 3. Sustain · 4. Release · 5. LFO Waveform (tri/square/random) ·
6. LFO Rate · 7. LFO Delay · 8. VCA Level

**Patch (menu)**
preset · random · init · master tune · bend range · polyphony (6 / Unison / Mono) · volume · drift amount

*Deferred to a later "Modern" release:* PWM, sub-osc, stereo-spread, chorus rate/depth, velocity
depth, extra waves, filter drive, portamento.

---

## 4. Build approach
Scaffold with `scaffold-sound-generator`, structured like `aphex-move` (single-file C DSP +
`k35`-style filter header + `drift.h` + presets). Clean-room DSP — no circuit netlists copied,
behavior modeled from the block diagram and waveform chart. Build via Docker ARM64, deploy to
`move.local`, iterate on-device. Ship `dsp.so` + `module.json` + `help.json`, then the Schwung
module-catalog PR. Authoritative knob map lives in the C `get_param("ui_hierarchy")`, mirrored in
`module.json`.
