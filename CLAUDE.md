# JX (module id `jx-move`) — Claude Code context

## What this is
A faithful **Roland JX-3P** port for Ableton Move, displayed as **"JX"** (`get_param("name")`,
module.json `name`/`abbrev`); the module id and install folder stay `jx-move` so saved sets load. Schwung `sound_generator`,
`plugin_api_v2_t`, language C. Author/brand: **Filliformes** (never the real name in
`module.json` author, LICENSE, or source headers).

Circuit facts, measured laws and what is still unsure: **`docs/jx3p-circuit.md`** (trust it over
`design-spec.md`, which is the original plan). Prove changes with `tests/run.sh`.

## Voice architecture (traced to the service-notes schematics — keep it that way)
- **6-voice polyphonic** (+ Unison / Mono with last-note memory), 2 DCOs per voice.
- **CPU loop** 11.4 ms (`LOOP_TICK` 503), the program's: LFO, bender and DCO pitch once per loop, envelopes,
  VCF and VCA twice (`HALF_TICK`), per voice from its note-on (so note timing isn't quantised).
- **Knob smoothing**: continuous panel knobs (cutoff, resonance, env/LFO mod, pitch follow, HPF,
  source mix, VCA level, volume, sustain, LFO/ENV pitch depth, DCO-2 tune/fine, master tune) go
  through a 10 ms one-pole (`s->sm`, `SM_COEF`). Pitch + cutoff are re-applied every `KNOB_TICK`
  (32 samples) from the smoothed knobs + the held CPU-loop sources, so knob turns glide while
  env/LFO keep the 10 ms JX stepping. Render reads `s->sm.*`, never the raw knob, for these.
- **One ADSR per voice**: every time comes from the program's rate table (`env_rate`), fanned to VCA + VCF +
  DCO pitch. Neg polarity = `1 - env`, added. One shared LFO: triangle / square / random twice a cycle / fast
  random, rate and depths **linear**, LFO Delay global (silent quarter, then fade). Mod wheel = MKS-30: vibrato
  up to half of LFO Depth's range on both DCOs, whatever the patch. HOLD = CC64.
- **MODS page** (user's choice, 2026-12-28; the only extras besides Chorus II): Velocity (default Off), its
  Amount (`1 - amt * (1 - vel)`, default 7.5 = MKS-30, 25 to 100 %) and Chorus Speed (default 5 = stock). Presets leave them alone; state saves them.
- **VCF** = IR3109: TPT 4-pole, zero-delay feedback, saturating transistor pair in the feedback
  (`FB_SAT`, `reso_k()`: shut below 2 of 10), stages linear on purpose (measured inaudible), no passband makeup. CV = one DAC word clamped to 12 octaves, C104 1.4 ms.
- **VCA** = one transistor as a variable resistor: `vca_curve` (even harmonics), then the op-amp's
  headroom (`vca_drive`). CV through two 2.2 ms RC poles — also de-clicks Gate mode.
- **HPF**: one OTA one-pole on the summed voices, cutoff **linear** in the knob (0–1.28 kHz).
- **Source Mix** through two transistor resistors (plateau in the middle), not a lerp. The program inverts the knob:
  BAL1 = 9.4 V × (1 − mix) = DCO-1.
- **Chorus**: ~10 kHz 4-pole filter + 7.2 kHz pole → two MN3009 (firm clip on loud chords), delays
  **linear in the triangle**: 3.33±1.87 / 3.10±1.80 ms in opposition, 0.48 Hz, wet 1.4× dry
  (measured on two machines). No compander. Mode II is an extra, not hardware.
- **Drift**: DCO-1 and DCO-2 have separate master oscillators (mTR10/mTR11) that wander
  independently (≤ ±6 cents at Drift 1); per-voice VCF/VCA tolerances and low-note saw amplitude (DAC offset).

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
- **mods** "MODS": velocity, vel_amt, cho_speed
- **patch** "Patch" (last — the user wants it there): preset, rnd_patch, init, master_tune, bend_range, poly, volume, drift

**Vintage-panel face (user requirement: must feel like the hardware, not a plugin).** PG-200
names (`name`) + terse panel labels (`short_name`, ≤5 chars) per param; continuous knobs are
exchanged **0–10** at the API boundary (`PANEL_SCALE`, `is_panel_key`; `min 0 max 10 step 0.1
display_format "%.1f"`) while the engine stays 0–1. State carries `"panel":"10"`; untagged
(legacy) states are lifted ×10 on load. Switch positions in panel words (ENV/Gate, Pos/Neg,
Sine/Square/Random/Fast Rnd, Poly/Unison/Mono); `legacy_alias()` still accepts the old names. Patches
show numbered ("01 A1 String I", "33 C1", "65 Init"); `parse_preset` accepts numbered or bare names. Test harnesses drive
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
- `src/help.json` = on-device help (never wrapped, cut by pixel width at about 20 characters: run `check_help.py` from the `/move-schwung-release` skill); build.sh copies it into the tarball.
- Build flags `-O2 -shared -fPIC -ffast-math` (fleet standard). UI contract test: `ui.c`.

## DSP model notes
- DCO = 8253 counter `c` + integrator `r` (`dco_t`). Saw/Pulse read the integrator
  (`v = -1 + 2*clamp((r-h)/w,0,1)`, w=1 saw, w=f*JX_PULSE_T pulse, h=f*JX_HOLD_T reset dwell); Square reads the counter.
  SYNC resets both from DCO-1's falling edge; METAL resets only the integrator (from both
  DCOs' falling edges) and forces DCO-2 through the integrator.
- Band-limiting: 4-point B-spline BLEP/BLAMP at exact event times, 2-sample latency.
  Bare-oscillator aliasing ≈ −41..−44 dB at C7 (analysis floor −47 dB).
- **Knob laws are measured** on filmed machines (constants tagged [M] / [S] at the top of the C file).
  `relaw()` converts saved sets from before them (state tag `"law":"4"`, chain `relaw`, `relaw2`, `relaw3`); never change a law without
  bumping that tag, converting the 33 originals, and leaving A1–B16 alone.
- Gain staging: VCA = `vca_drive(filt * vca2 * vca_level / 0.6)` — linear to 1.0, soft ceiling
  1.25 (owner's manual Note 5: Level too high distorts) — then `OUT_GAIN` 0.70 × mode gain
  (Mono 1.6, Unison 0.85), chorus 0.55 dry / 0.77 wet, `softlim()` (transparent < 0.80). Factory
  patches use their own tape VCA Level; the originals' `lvl` are normalised to the factory median
  short-term loudness (≈0.18). Never go back to a blanket output tanh (it overloaded the
  user's interface).
- **Patch level**: every `PRESETS[]` row ends with an output `trim` in dB, applied after the voice (with Volume,
  before `softlim`). It evens out the patches without touching the tape's VCA Level or the drive. Measured, never
  typed: after any change to a patch or the engine run `python tests/level.py write` (twice), then
  `python tests/level.py check` (fails past +2/-3 dB). State carries `"trim"`; sets without it load at 0 dB.
- Voices start from silence at a random DCO phase (free-running counters); otherwise chords and
  Unison sum coherently. Allocation: same note -> free -> quietest released -> oldest.
- Probes: `tests/probe.c` via `tests/run.sh` (checks, `loud`, `wav`).

## Faithful-DSP stages (all done; history kept for context)
1. **Oscillators** — add the JX constant-current rectangular→saw amplitude law + fixed
   pulse shapes (PolyBLEP base is in place).
2. **METAL cross-mod** — model TR107 re-clocking on edges of both rectangulars (currently
   a ring-mod placeholder).
3. **VCF** — replace the ladder stand-in with a clean-room IR3109 OTA 4-pole model.
4. **Chorus** — replace the modulated-delay stand-in with BBD companding/voicing.
5. ~~Presets~~ — DONE: 65 patches in `PRESETS[]`: 01–32 = A1–B16, Roland's exact settings from the program ROM
   (identical to the C1–D16 cassette bank, whose slots were removed at the user's request; "C1" in an old set loads
   A1), then the `/* ── JX-move originals ── */` marker and 33 originals (Init is 33; `set_defaults` finds it by
   name). Names must match the `preset` options in `CHAIN_PARAMS` and `module.json`. **Never retune a Roland row**:
   change the law, convert only the originals. ROM, listing, emulator (`reference/work/emu`) and calibration
   (`reference/work/fit/calib.py`) are in the gitignored `reference/`: never commit them, never copy Roland's code.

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
Use `/move-schwung-release <version>`. Repo convention: `filliformes/jx-move` (default branch `master`).
