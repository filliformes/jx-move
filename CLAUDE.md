# JX-move — Claude Code context

## What this is
A faithful **Roland JX-3P** port for Ableton Move. Schwung `sound_generator`,
`plugin_api_v2_t`, language C. Author/brand: **Filliformes** (never the real name in
`module.json` author, LICENSE, or source headers).

Full reverse-engineering notes and the agreed page/knob map: **`design-spec.md`**.

## Voice architecture (traced to the service-notes schematics — keep it that way)
- **6-voice polyphonic** (+ Unison / Mono with last-note memory), 2 DCOs per voice.
- **10 ms CPU loop** (`CTL_TICK` 441): envelopes, the shared LFO and the bender are refreshed
  once per loop, per voice from its note-on (so note timing isn't quantised).
- **Knob smoothing**: continuous panel knobs (cutoff, resonance, env/LFO mod, pitch follow, HPF,
  source mix, VCA level, volume, sustain, LFO/ENV pitch depth, DCO-2 tune/fine, master tune) go
  through a 10 ms one-pole (`s->sm`, `SM_COEF`). Pitch + cutoff are re-applied every `KNOB_TICK`
  (32 samples) from the smoothed knobs + the held CPU-loop sources, so knob turns glide while
  env/LFO keep the 10 ms JX stepping. Render reads `s->sm.*`, never the raw knob, for these.
- **One ADSR per voice** (linear attack, exponential decay/release, both τ = T/3), fanned to
  VCA + VCF (depth+polarity) + DCO pitch (depth+polarity). One shared LFO (tri/square/random)
  with per-voice delay fade. No velocity (the JX-3P keyboard has none). HOLD = CC64.
- **VCF** = IR3109: TPT 4-pole with zero-delay feedback, tanh in the resonance feedback
  (TR103/104 differential pair), no passband makeup (bass thins with resonance, like the HW).
- **VCA** CV through two 2.2 ms RC poles (R103/C102, R104/C103) — also de-clicks Gate mode.
- **HPF**: one first-order HPF on the summed voices (after the mixer, before the chorus).
- **Chorus**: shared 4th-order Butterworth pre-filter (~10 kHz) -> two MN3009 BBDs swept by one
  triangle and its inverse (0.25 Hz, delay 1.66–5.35 ms via the clock VCO), each with its own
  Butterworth post-filter; L = dry + BBD1, R = dry + BBD2. No compander (none on the board).
- **Drift**: DCO-1 and DCO-2 have separate master oscillators (mTR10/mTR11) that wander
  independently (≤ ±6 cents at Drift 1); per-voice VCF/VCA component tolerances.

## Repo structure
- `src/dsp/jx-move.c` — all DSP (voice engine, MIDI, params, pages, chorus).
- `src/module.json` — metadata + chain_params (keep in sync with the C `CHAIN_PARAMS`).
- `scripts/build.sh` / `install.sh` / `Dockerfile` — Docker ARM64 build + deploy to move.local.
- `.github/workflows/release.yml` — CI on `v*` tags.

## Pages (jog-wheel browse; authoritative copy is C `get_param("ui_hierarchy")`)
- **root** ("Main"): cutoff, resonance, env_mod, src_mix, lfo_rate, attack, release, chorus
- **osc** "DCO-1 / DCO-2": range1, wave1, range2, wave2, xmod, tune2, fine2, src_mix
- **pitch** "Freq Mod": lfo_pitch, env_pitch, pitch_pol, fm_lfo1, fm_env1, fm_lfo2, fm_env2, octave
- **filter** "VCF / VCA": hpf, cutoff, resonance, lfo_mod, env_mod, key_follow, env_pol, vca_mode
- **envlfo** "ENV / LFO": attack, decay, sustain, release, lfo_wave, lfo_rate, lfo_delay, vca_level
- **patch** "Patch" (last — the user wants it there): preset, rnd_patch, init, master_tune, bend_range, poly, volume, drift

**Vintage-panel face (user requirement: must feel like the hardware, not a plugin).** PG-200
names (`name`) + terse panel labels (`short_name`, ≤5 chars) per param; continuous knobs are
exchanged **0–10** at the API boundary (`PANEL_SCALE`, `is_panel_key`; `min 0 max 10 step 0.1
display_format "%.1f"`) while the engine stays 0–1. State carries `"panel":"10"`; untagged
(legacy) states are lifted ×10 on load. Switch positions in panel words (ENV/Gate, Pos/Neg,
Tri/Square/Random, Poly/Unison/Mono); `legacy_alias()` still accepts the old names. Patches
show numbered ("01 Init"); `parse_preset` accepts numbered or bare names. Test harnesses drive
the engine in 0–1 with `-DPANEL_SCALE=1.0f`; `ui.c`/`face.c` test the real 0–10 wire.
The C CHAIN_PARAMS / UI_HIERARCHY / module.json are generated together (scratchpad `panel.py`
pattern) — keep them identical.
Hierarchy shape (Aphex pattern): `"modes":null`; root = 8 perf knobs + `params` of
`{"level","label"}` navigation entries (Patch, Oscillators, Pitch Mod, Filter, Env / LFO); each
page = `knobs` + the same keys as `params` (the jog-wheel menu list). Root `knob_N_name/value`
popups are served in C (`ROOT_KNOB_NAMES`, same order as root.knobs).
When changing a page's knobs, update BOTH the C `get_param("ui_hierarchy")` string AND
`module.json` — the C copy is authoritative at runtime for a sound_generator.
- Float params return `%.4f`; tune2/fine2/master_tune are `int` (+ `unit` st/ct), stored whole.
- `src/help.json` = on-device help (lines ≤ 38 chars); build.sh copies it into the tarball.
- Build flags `-O2 -shared -fPIC -ffast-math` (fleet standard). UI contract test: `ui.c`.

## DSP model notes
- DCO = 8253 counter `c` + integrator `r` (`dco_t`). Saw/Pulse read the integrator
  (`v = -1 + 2*min(r/w,1)`, w=1 saw, w=f*JX_PULSE_T pulse); Square reads the counter.
  SYNC resets both from DCO-1's falling edge; METAL resets only the integrator (from both
  DCOs' falling edges) and forces DCO-2 through the integrator.
- Band-limiting: 4-point B-spline BLEP/BLAMP at exact event times, 2-sample latency.
  Bare-oscillator aliasing ≈ −41..−44 dB at C7 (analysis floor −47 dB).
- Gain staging: per-voice gain 1.1 x vca_level (Mono x1.6, Unison x0.85), chorus 0.6 dry /
  0.6 wet, then `softlim()` — exactly transparent below 0.80, soft above. Preset `lvl` values are
  normalised on short-term loudness (max 50 ms RMS ≈ 0.20, 12 trials — random DCO phase makes
  single trials vary ±30%), peaks ≤ ~0.8. Never go back to a blanket output tanh: 20/33 presets
  used to sit at full scale and overloaded the user's interface.
- Pitch Follow 100% = 1:1 key tracking (cutoff law spans LOG2_1000 octaves per unit).
- Voices start from silence at a random DCO phase (free-running counters); otherwise chords and
  Unison sum coherently. Allocation: same note -> free -> quietest released -> oldest.
- Offline harnesses (session scratchpad): `ptest.c` presets, `spec.c` aliasing/CPU, `idle.c` hiss,
  `gain.c` (build with -DJX_LINEAR_OUT) true peaks + voice/held-note checks, `width.c` chorus width,
  `behave.c` (-DNEW) VCF tuning/key tracking, mono memory, HOLD, Gate click, drift;
  `loud.c` + `norm.py` short-term-loudness preset normalisation.

## Faithful-DSP stages (all done; history kept for context)
1. **Oscillators** — add the JX constant-current rectangular→saw amplitude law + fixed
   pulse shapes (PolyBLEP base is in place).
2. **METAL cross-mod** — model TR107 re-clocking on edges of both rectangulars (currently
   a ring-mod placeholder).
3. **VCF** — replace the ladder stand-in with a clean-room IR3109 OTA 4-pole model.
4. **Chorus** — replace the modulated-delay stand-in with BBD companding/voicing.
5. ~~Presets~~ — DONE: 33-patch built-in bank (`PRESETS[]` table in `jx-move.c`, applied by the
   `preset` enum; names must match the `preset` options in `CHAIN_PARAMS` and `module.json`).

## Critical constraints (Schwung)
- `.so` MUST be named `dsp.so`; module.json `dsp:"dsp.so"`.
- `plugin_api_v2_t` has **8 fields** incl. `get_error` (set NULL) — wrong count = SIGSEGV.
- Sound generators MUST serve `ui_hierarchy` from `get_param` (module.json copy is inert).
- `get_param` returns **-1** for unknown keys (0 breaks Master FX editing).
- Enums return option NAME strings; `set_param` accepts name OR index (`parse_enum`).
- `render_block`: no malloc / printf / locks / file I/O. Output-only `int16` stereo.
- State round-trip: `get_param("state")` emits quoted raw values (no units, no triggers);
  `set_param("state")` parses with the whitespace-tolerant `st_get` and delegates per-key.
- Install path: `modules/sound_generators/jx-move/`; files owned `ableton:users`; `chmod +x`.
- CI on `ubuntu-22.04` (glibc 2.35 ceiling) — never ubuntu-latest/24.04.
- Git tag `vX.Y.Z` must equal `version` in `module.json`.

## Build & deploy
```bash
./scripts/build.sh      # Docker ARM64 cross-compile -> dist/jx-move/dsp.so
./scripts/install.sh    # scp to move.local, chmod +x, chown
```
Power-cycle the Move after module.json changes (host caches it).

## Release
Use `/move-schwung-release 0.1.0`. Repo convention: `filliformes/jx-move` (default branch `master`).
