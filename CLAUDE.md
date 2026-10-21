# JX-move — Claude Code context

## What this is
A faithful **Roland JX-3P** port for Ableton Move. Schwung `sound_generator`,
`plugin_api_v2_t`, language C. Author/brand: **Filliformes** (never the real name in
`module.json` author, LICENSE, or source headers).

Full reverse-engineering notes and the agreed page/knob map: **`design-spec.md`**.

## Voice architecture
- **6-voice polyphonic** (+ Unison / Mono modes), 2 DCOs per voice.
- **One ADSR per voice**, fanned to VCA + VCF (depth+polarity) + DCO pitch (depth+polarity).
- **One shared LFO** (tri/square/random) with per-voice delay fade-in; targets DCO pitch and VCF.
- No velocity (JX-3P keyboard isn't velocity-sensitive).
- IR3109-style 4-pole VCF + non-resonant HPF; BBD-style global stereo chorus.

## Repo structure
- `src/dsp/jx-move.c` — all DSP (voice engine, MIDI, params, pages, chorus).
- `src/module.json` — metadata + chain_params (keep in sync with the C `CHAIN_PARAMS`).
- `scripts/build.sh` / `install.sh` / `Dockerfile` — Docker ARM64 build + deploy to move.local.
- `.github/workflows/release.yml` — CI on `v*` tags.

## Pages (jog-wheel browse; authoritative copy is C `get_param("ui_hierarchy")`)
- **root**: cutoff, resonance, env_mod, src_mix, lfo_rate, attack, release, chorus
- **osc**: range1, wave1, range2, wave2, xmod, tune2, fine2, src_mix
- **pitch**: lfo_pitch, env_pitch, pitch_pol, fm_lfo1, fm_env1, fm_lfo2, fm_env2, octave
- **filter**: hpf, cutoff, resonance, lfo_mod, env_mod, key_follow, env_pol, vca_mode
- **envlfo**: attack, decay, sustain, release, lfo_wave, lfo_rate, lfo_delay, vca_level
- **patch**: preset, rnd_patch, init, master_tune, bend_range, poly, volume, drift

When changing a page's knobs, update BOTH the C `get_param("ui_hierarchy")` string AND
`module.json` — the C copy is authoritative at runtime for a sound_generator.

## DSP model notes
- DCO = 8253 counter `c` + integrator `r` (`dco_t`). Saw/Pulse read the integrator
  (`v = -1 + 2*min(r/w,1)`, w=1 saw, w=f*JX_PULSE_T pulse); Square reads the counter.
  SYNC resets both from DCO-1's falling edge; METAL resets only the integrator (from both
  DCOs' falling edges) and forces DCO-2 through the integrator.
- Band-limiting: 4-point B-spline BLEP/BLAMP at exact event times, 2-sample latency.
  Bare-oscillator aliasing ≈ −41..−44 dB at C7 (analysis floor −47 dB).
- `FILT_DRIVE` 0.3: DCO level inside the VCF tanh stages. Hotter = audibly distorted + aliased.
- Gain staging: per-voice gain 0.5 x vca_level (Mono x1.6, Unison x0.85), chorus 0.6 dry /
  0.6 wet, then `softlim()` — exactly transparent below 0.80, soft above. Preset `lvl` values are
  normalised so a 4-note chord / mono note peaks ~0.6 (all presets 0.4–0.76). Never go back to a
  blanket output tanh: 20/33 presets used to sit at full scale and overloaded the user's interface.
- Voices start from silence at a random DCO phase (free-running counters); otherwise chords and
  Unison sum coherently. Allocation: same note -> free -> quietest released -> oldest.
- Offline harnesses (session scratchpad): `ptest.c` presets, `spec.c` aliasing/CPU, `idle.c` hiss,
  `gain.c` (build with -DJX_LINEAR_OUT) true peaks + voice/held-note checks, `width.c` chorus width.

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
