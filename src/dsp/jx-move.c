/**
 * JX-move — Schwung sound generator
 * A faithful Roland JX-3P port for Ableton Move.
 * Author: Filliformes
 * License: MIT
 * Architecture: 6-voice polyphonic (+ Unison / Mono), 2 DCOs per voice,
 *               one ADSR + one LFO per voice, IR3109-style 4-pole VCF,
 *               non-resonant HPF, BBD-style global chorus.
 *
 * API: plugin_api_v2_t  |  Audio: 44100Hz, 128 frames/block, stereo int16 out.
 *
 * Faithful-model notes live next to each block (DCO, Metal, VCF, chorus) and
 * in design-spec.md; preset data is the PRESETS[] table.
 */

#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <stdint.h>

#define SAMPLE_RATE   44100.0f
#define N_VOICES      6
#define TWO_PI        6.28318530717958647692f
#define CHORUS_MAXDL  2048          /* samples (~46ms @44.1k) */

/* JX "pulse": the DCO integrator over-biased to a fixed (maximum) charge current,
 * so its ramp to the rail lasts a fixed TIME rather than a fixed duty — thin at
 * low notes, fuller up high (service notes + waveform chart). The time is
 * estimated from the DCO-CV ceiling (~top of the range); tune on device. */
#define JX_PULSE_T    0.00018f      /* seconds */

/* Level of the DCO mix inside the VCF's OTA stages. The DCOs are ±1; driving the
 * tanh stages that hot distorts (and aliases) every patch, where the real IR3109
 * runs near-linear and only saturates at high resonance. */
#ifndef FILT_DRIVE
#define FILT_DRIVE    0.3f
#endif

/* ── small helpers ──────────────────────────────────────────────────────── */

static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}
static inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }

/* Padé tanh: within ~2% of tanhf for |x| < 3, exactly ±1 beyond (continuous
 * there), several times cheaper. Used for the OTA saturation stages. */
static inline float ftanh(float x) {
    if (x >  3.0f) return  1.0f;
    if (x < -3.0f) return -1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

/* modulation (pitch, cutoff, pulse width) is evaluated every CTL samples */
#define CTL 8

/* Output soft limiter: exactly transparent below the knee, then a gentle
 * compression of the overshoot toward a ±1 ceiling. Unlike a blanket tanh it
 * does NOT round normal-level signals, so patches stay clean until they'd clip. */
#define OUT_KNEE 0.80f
static inline float softlim(float x) {
    float a = fabsf(x);
    if (a <= OUT_KNEE) return x;
    float s = x < 0.0f ? -1.0f : 1.0f;
    float o = a - OUT_KNEE;                         /* overshoot above the knee */
    return s * (OUT_KNEE + (1.0f - OUT_KNEE) * (1.0f - expf(-o / (1.0f - OUT_KNEE))));
}

static float note_to_freq(float note) {
    return 440.0f * powf(2.0f, (note - 69.0f) / 12.0f);
}

/* time knob (0..1) -> seconds, exponential 1ms .. maxs */
static inline float time_knob(float k, float maxs) {
    return 0.001f * powf(maxs / 0.001f, clampf(k, 0.0f, 1.0f));
}

/* xorshift RNG per voice for noise/random-LFO/drift */
static inline uint32_t xs(uint32_t *s) {
    uint32_t x = *s; x ^= x << 13; x ^= x >> 17; x ^= x << 5; return (*s = x);
}
static inline float xf(uint32_t *s) { return (xs(s) >> 8) * (1.0f / 16777216.0f) * 2.0f - 1.0f; }

/* ── enums ──────────────────────────────────────────────────────────────── */

enum { WV1_PULSE, WV1_SQUARE, WV1_SAW };                 /* DCO-1 */
enum { WV2_PULSE, WV2_SQUARE, WV2_SAW, WV2_NOISE };      /* DCO-2 */
enum { XM_OFF, XM_SYNC, XM_METAL };
enum { LFO_TRI, LFO_SQUARE, LFO_RANDOM };
enum { VCA_ENV, VCA_GATE };
enum { CHO_OFF, CHO_I, CHO_II };
enum { POLY_6, POLY_UNISON, POLY_MONO };

static const char *RANGE_NAMES[3] = {"16'", "8'", "4'"};
static const char *WV1_NAMES[3]   = {"Pulse", "Square", "Saw"};
static const char *WV2_NAMES[4]   = {"Pulse", "Square", "Saw", "Noise"};
static const char *XM_NAMES[3]    = {"Off", "Sync", "Metal"};
static const char *LFOW_NAMES[3]  = {"Triangle", "Square", "Random"};
static const char *VCA_NAMES[2]   = {"Env", "Gate"};
static const char *POL_NAMES[2]   = {"Normal", "Invert"};
static const char *CHO_NAMES[3]   = {"Off", "I", "II"};
static const char *POLY_NAMES[3]  = {"6 Voice", "Unison", "Mono"};
static const char *OCT_NAMES[5]   = {"-2", "-1", "0", "+1", "+2"};

/* range foot -> octave multiply: 16'=-1 oct, 8'=0, 4'=+1 */
static const float RANGE_OCT[3] = {-12.0f, 0.0f, 12.0f};

/* ── voice ──────────────────────────────────────────────────────────────── */

/* One DCO = the 8253 counter (rectangular) + the C115 integrator (ramp).
 * Normally the integrator resets on the counter's falling edge, so r == c;
 * METAL resets the integrator from DCO-1 too, letting them diverge. */
typedef struct {
    float c;        /* counter phase 0..1 (rectangular low <0.5, falls at wrap) */
    float r;        /* integrator: cycles since its last reset */
    float y1, y2;   /* the last two samples, still open to BLEP corrections */
    float carry;    /* correction already owed to the next sample */
} dco_t;

typedef struct {
    int    active;
    int    note;            /* base MIDI note */
    float  vel;             /* 0..1 */
    int    gate;            /* key held */
    uint32_t age;           /* for stealing */

    dco_t  d1, d2;          /* the two DCOs */
    float  detune;          /* unison/drift offset in semitones */

    /* envelope */
    int    estage;          /* 0=atk 1=dcy 2=sus 3=rel 4=off */
    float  env;
    float  gate_env;        /* de-clicked key gate for VCA Gate mode */

    /* LFO delay (the LFO itself is shared, like the JX's single CPU LFO) */
    float  lfo_delay_t;     /* elapsed since note-on, for delay fade */

    /* 4-pole ladder state */
    float  f[4];
    /* 1-pole HPF state */
    float  hp_z;
    /* DC blocker (the time-fixed pulse carries a large offset) */
    float  dcb_x1, dcb_y1;

    /* control-rate cache, refreshed every CTL samples */
    float  k_f1, k_f2;      /* DCO frequencies, Hz */
    float  k_g;             /* VCF integrator coefficient */

    uint32_t rng;
    float  drift_c, drift_f; /* slow drift for cutoff/pitch */
} voice_t;

/* ── instance ───────────────────────────────────────────────────────────── */

typedef struct {
    voice_t v[N_VOICES];
    uint32_t age_counter;

    /* DCO */
    int   range1, wave1;
    int   range2, wave2;
    int   xmod;
    float tune2;            /* semitones, coarse -12..+12 */
    float fine2;            /* cents -50..+50 */
    float src_mix;          /* 0 = DCO1, 1 = DCO2 */

    /* pitch mod */
    float lfo_pitch;        /* 0..1 depth */
    float env_pitch;        /* 0..1 depth */
    int   pitch_pol;        /* polarity */
    int   fm_lfo1, fm_env1, fm_lfo2, fm_env2;
    int   octave;           /* 0..4 -> -2..+2 */

    /* VCF */
    float hpf;              /* 0..1 */
    float cutoff;           /* 0..1 */
    float resonance;        /* 0..1 */
    float lfo_mod;          /* VCF LFO depth 0..1 */
    float env_mod;          /* VCF ENV depth 0..1 */
    float key_follow;       /* 0..1 */
    int   env_pol;          /* VCF env polarity */
    int   vca_mode;

    /* ENV / LFO / VCA */
    float attack, decay, sustain, release;
    int   lfo_wave;
    float lfo_rate;         /* 0..1 */
    float lfo_delay;        /* 0..1 */
    float vca_level;        /* 0..1 */

    /* global */
    int   chorus;
    float master_tune;      /* cents -50..+50 */
    int   bend_range;       /* semitones */
    int   poly;
    float volume;           /* master 0..1 */
    float drift;            /* 0..1 analog amount */

    /* preset browser (placeholder until preset bank exists) */
    int   preset;

    /* performance state */
    float pitch_bend;       /* semitones */
    float mod_wheel;        /* 0..1 */

    /* the single shared LFO */
    float lfo_ph;
    float lfo_rnd;          /* sample & hold value for Random */

    /* BBD chorus: one mono delay line, two modulated stereo taps */
    float cho_buf[CHORUS_MAXDL];
    int   cho_w;
    float cho_ph;
    float cho_in_z;          /* BBD input band-limit */
    float cho_lp_l, cho_lp_r;/* reconstruction LP per side */
    float cho_env_in;        /* compander: compressor detector */
    float cho_env_l, cho_env_r; /* compander: expander detectors */

    uint32_t grng;
    int      idle_n;        /* samples since the last active voice */
} synth_t;

/* ── defaults ───────────────────────────────────────────────────────────── */

static void set_defaults(synth_t *s) {
    s->range1 = 1; s->wave1 = WV1_SAW;
    s->range2 = 1; s->wave2 = WV2_SAW;
    s->xmod = XM_OFF; s->tune2 = 0.0f; s->fine2 = 0.0f; s->src_mix = 0.5f;
    s->lfo_pitch = 0.0f; s->env_pitch = 0.0f; s->pitch_pol = 0;
    s->fm_lfo1 = s->fm_env1 = s->fm_lfo2 = s->fm_env2 = 0;
    s->octave = 2; /* 0 */
    s->hpf = 0.0f; s->cutoff = 0.75f; s->resonance = 0.1f;
    s->lfo_mod = 0.0f; s->env_mod = 0.4f; s->key_follow = 0.3f;
    s->env_pol = 0; s->vca_mode = VCA_ENV;
    s->attack = 0.02f; s->decay = 0.3f; s->sustain = 0.8f; s->release = 0.25f;
    s->lfo_wave = LFO_TRI; s->lfo_rate = 0.35f; s->lfo_delay = 0.0f;
    s->vca_level = 0.85f;
    s->chorus = CHO_I; s->master_tune = 0.0f; s->bend_range = 2;
    s->poly = POLY_6; s->volume = 0.85f; s->drift = 0.3f;
    s->preset = 0; s->pitch_bend = 0.0f; s->mod_wheel = 0.0f;
}

/* ── lifecycle ──────────────────────────────────────────────────────────── */

static void *create_instance(const char *module_dir, const char *json_defaults) {
    (void)module_dir; (void)json_defaults;
    synth_t *s = calloc(1, sizeof(synth_t));
    if (!s) return NULL;
    set_defaults(s);
    s->grng = 0x1234567u ^ (uint32_t)(uintptr_t)s;
    for (int i = 0; i < N_VOICES; i++) {
        s->v[i].rng = 0x9e3779b9u * (i + 1) ^ (uint32_t)(uintptr_t)s;
        s->v[i].drift_c = xf(&s->v[i].rng);
        s->v[i].drift_f = xf(&s->v[i].rng);
    }
    return s;
}

static void destroy_instance(void *instance) { free(instance); }

/* ── voice alloc ────────────────────────────────────────────────────────── */

static void voice_on(synth_t *s, voice_t *v, int note, float vel, float det) {
    /* The JX DCO counters free-run, so a note starts at whatever phase they are
     * in. Give a voice starting from silence a random phase: without this, voices
     * struck together (chords, and above all Unison) start in phase and sum into
     * one coherent spike. Sounding voices keep their phase (no click). */
    if (!v->active || v->env < 0.001f) {
        if (!v->rng) v->rng = 0x2545F491u + note;
        dco_t *ds[2] = {&v->d1, &v->d2};
        for (int k = 0; k < 2; k++) {
            float ph = 0.5f + 0.5f * xf(&v->rng);
            ds[k]->c = ds[k]->r = ph;
            ds[k]->y1 = ds[k]->y2 = ds[k]->carry = 0.0f;
        }
    }
    v->active = 1; v->gate = 1; v->note = note; v->vel = vel;
    v->detune = det;
    v->estage = 0; /* attack (env keeps current level for legato-ish) */
    v->lfo_delay_t = 0.0f;
    v->age = ++s->age_counter;
    if (!v->rng) v->rng = 0x2545F491u + note;
}

static void note_on(synth_t *s, int note, float vel) {
    if (s->poly == POLY_MONO) {
        voice_on(s, &s->v[0], note, vel, 0.0f);
        return;
    }
    if (s->poly == POLY_UNISON) {
        for (int i = 0; i < N_VOICES; i++) {
            float det = (i - (N_VOICES - 1) * 0.5f) * 0.12f; /* spread */
            voice_on(s, &s->v[i], note, vel, det);
        }
        return;
    }
    /* POLY_6 allocation, in priority order:
     *  1. a voice already holding this note  -> retrigger it (so a duplicate
     *     note-on, e.g. from two MIDI sources, can't consume two voices — the
     *     cause of the "only 3-voice" halving),
     *  2. a free voice,
     *  3. the quietest RELEASED voice (gate up — a fading tail, never a held
     *     note; the old oldest-first rule cut held notes while tails kept
     *     their slots, which felt like 3-voice polyphony),
     *  4. the oldest voice overall. */
    int idx = -1;
    for (int i = 0; i < N_VOICES; i++)
        if (s->v[i].active && s->v[i].note == note) { idx = i; break; }
    if (idx < 0)
        for (int i = 0; i < N_VOICES; i++)
            if (!s->v[i].active) { idx = i; break; }
    if (idx < 0) {
        float quietest = 2.0f;
        for (int i = 0; i < N_VOICES; i++)
            if (!s->v[i].gate && s->v[i].env < quietest) { quietest = s->v[i].env; idx = i; }
    }
    if (idx < 0) {
        uint32_t best = 0xffffffffu;
        for (int i = 0; i < N_VOICES; i++)
            if (s->v[i].age < best) { best = s->v[i].age; idx = i; }
    }
    voice_on(s, &s->v[idx], note, vel, 0.0f);
}

static void note_off(synth_t *s, int note) {
    for (int i = 0; i < N_VOICES; i++) {
        if (s->v[i].active && s->v[i].note == note && s->v[i].gate) {
            s->v[i].gate = 0;
            s->v[i].estage = 3; /* release */
        }
    }
}

/* ── MIDI ───────────────────────────────────────────────────────────────── */

static void on_midi(void *instance, const uint8_t *msg, int len, int source) {
    (void)source;
    synth_t *s = (synth_t *)instance;
    if (len < 2) return;
    uint8_t st = msg[0] & 0xF0, d1 = msg[1], d2 = (len > 2) ? msg[2] : 0;

    if (st == 0x90 && d2 > 0)           note_on(s, d1, d2 / 127.0f);
    else if (st == 0x80 || (st == 0x90 && d2 == 0)) note_off(s, d1);
    else if (st == 0xE0) {
        int bend = (d2 << 7) | d1;
        s->pitch_bend = (bend - 8192) / 8192.0f * (float)s->bend_range;
    } else if (st == 0xB0 && d1 == 1)   s->mod_wheel = d2 / 127.0f;
    else if (st == 0xB0 && (d1 == 120 || d1 == 123)) {
        for (int i = 0; i < N_VOICES; i++) { s->v[i].gate = 0; s->v[i].estage = 3; }
    }
}

/* ── DSP: the DCO ───────────────────────────────────────────────────────────
 * Waveforms, as the service notes and waveform-switching chart show them:
 *  - SAW:    the integrator charged by a current that tracks pitch, so the ramp
 *            reaches the same height every cycle (constant amplitude).
 *  - PULSE:  the same integrator over-biased to a fixed current: it ramps to the
 *            rail in a fixed time and holds there until reset ("pulse-like
 *            sawtooth"). Width is fixed in time, not duty.
 *  - SQUARE: the raw 8253 rectangular.
 * Both ramp shapes are one law: v = -1 + 2*min(r/w, 1), with w = 1 for the saw and
 * w = f*JX_PULSE_T for the pulse.
 *
 * Band-limiting is exact-event: every discontinuity (counter wrap, rectangular
 * edge, sync/metal reset) gets a step residual and every slope corner (pulse ramp
 * hitting the rail, ramp restart) a ramp residual, placed at its true sub-sample
 * time. The residuals come from a cubic B-spline kernel (4-point BLEP/BLAMP), so
 * each event touches the two samples before and after it; output is delayed two
 * samples to make room. */

enum { SH_RAMP, SH_SQUARE };

static inline float dco_naive(const dco_t *d, int shape, float w) {
    if (shape == SH_SQUARE) return d->c < 0.5f ? -1.0f : 1.0f;
    float x = d->r / w;
    return x < 1.0f ? -1.0f + 2.0f * x : 1.0f;
}

/* ramp slope in output units per sample */
static inline float dco_slope(const dco_t *d, int shape, float w, float dt) {
    if (shape == SH_SQUARE) return 0.0f;
    return (w >= 1.0f || d->r < w) ? 2.0f * dt / w : 0.0f;
}

/* Unit-step residual (band-limited step minus ideal step), cubic B-spline
 * kernel, t in samples relative to the event, support [-2, 2]. */
static inline float blep4(float t) {
    if (t <= -2.0f || t >= 2.0f) return 0.0f;
    if (t < -1.0f) { float u = 2.0f + t; return u * u * u * u * (1.0f / 24.0f); }
    float t2 = t * t, t3 = t2 * t, t4 = t2 * t2;
    if (t < 0.0f)  return  0.5f + t * (2.0f / 3.0f) - t3 * (1.0f / 3.0f) - t4 * 0.125f;
    if (t < 1.0f)  return -0.5f + t * (2.0f / 3.0f) - t3 * (1.0f / 3.0f) + t4 * 0.125f;
    float u = 2.0f - t; return -u * u * u * u * (1.0f / 24.0f);
}

/* Unit-slope-change residual (integral of blep4), even in t. */
static inline float blamp4(float t) {
    float a = fabsf(t);
    if (a >= 2.0f) return 0.0f;
    if (a >= 1.0f) { float u = 2.0f - a; return u * u * u * u * u * (1.0f / 120.0f); }
    float a2 = a * a, a4 = a2 * a2;
    return (7.0f / 30.0f) - a * 0.5f + a2 * (1.0f / 3.0f) - a4 * (1.0f / 12.0f) + a4 * a * (1.0f / 40.0f);
}

/* acc[0..3] = corrections for samples n-2, n-1, n, n+1; f = time from the event
 * to sample n (0..1), so those samples sit at t = f-2, f-1, f, f+1. */
static inline void blep_step(float *acc, float h, float f) {
    acc[0] += h * blep4(f - 2.0f); acc[1] += h * blep4(f - 1.0f);
    acc[2] += h * blep4(f);        acc[3] += h * blep4(f + 1.0f);
}
static inline void blep_kink(float *acc, float dm, float f) {
    acc[0] += dm * blamp4(f - 2.0f); acc[1] += dm * blamp4(f - 1.0f);
    acc[2] += dm * blamp4(f);        acc[3] += dm * blamp4(f + 1.0f);
}

/* Integrator (and, if reset_counter, counter) reset at the event. */
static inline void dco_reset(dco_t *d, int shape, float w, float dt, int reset_counter,
                             float f, float *acc) {
    float v0 = dco_naive(d, shape, w), m0 = dco_slope(d, shape, w, dt);
    if (reset_counter) d->c = 0.0f;
    d->r = 0.0f;
    blep_step(acc, dco_naive(d, shape, w) - v0, f);
    blep_kink(acc, dco_slope(d, shape, w, dt) - m0, f);
}

/* Advance len samples starting t0 into the current sample, correcting every
 * discontinuity crossed: counter wrap (falling edge -> integrator reset), the
 * rectangular's rising edge at c = 0.5, and the pulse ramp reaching the rail. */
static void dco_advance(dco_t *d, float dt, float len, float t0, int shape, float w,
                        float *acc) {
    float t = 0.0f;
    for (int guard = 0; guard < 8; guard++) {
        float tn = (1.0f - d->c) / dt, te = 1e9f, tk = 1e9f;
        int ev = 0;
        if (shape == SH_SQUARE && d->c < 0.5f)          te = (0.5f - d->c) / dt;
        if (shape == SH_RAMP && w < 1.0f && d->r < w)   tk = (w - d->r) / dt;
        if (te < tn) { tn = te; ev = 1; }
        if (tk < tn) { tn = tk; ev = 2; }
        if (tn > len - t) { d->c += dt * (len - t); d->r += dt * (len - t); return; }
        float m0 = dco_slope(d, shape, w, dt);
        d->c += dt * tn; d->r += dt * tn; t += tn;
        float f = clampf(1.0f - (t0 + t), 0.0f, 1.0f);
        if (ev == 0) {
            d->c = 1.0f;                       /* exact, for the "before" value */
            dco_reset(d, shape, w, dt, 1, f, acc);
        } else if (ev == 1) {
            d->c = 0.5f;
            blep_step(acc, 2.0f, f);
        } else {
            d->r = w;
            blep_kink(acc, 0.0f - m0, f);
        }
    }
}

/* One output sample (two samples late). ext_t in [0,1] is the time of an
 * external reset (DCO-1's falling edge) or <0 for none; reset_counter selects
 * SYNC (counter + integrator) versus METAL (integrator only). */
static inline float dco_tick(dco_t *d, float dt, int shape, float w,
                             float ext_t, int reset_counter) {
    float acc[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    if (ext_t >= 0.0f) {
        dco_advance(d, dt, ext_t, 0.0f, shape, w, acc);
        dco_reset(d, shape, w, dt, reset_counter, 1.0f - ext_t, acc);
        dco_advance(d, dt, 1.0f - ext_t, ext_t, shape, w, acc);
    } else {
        dco_advance(d, dt, 1.0f, 0.0f, shape, w, acc);
    }
    float out = d->y2 + acc[0];
    d->y2 = d->y1 + acc[1];
    d->y1 = dco_naive(d, shape, w) + d->carry + acc[2];
    d->carry = acc[3];
    return out;
}

/* ── DSP: IR3109-style OTA 4-pole low-pass ─────────────────────────────────
 * The JX-3P VCF (mIC102 = IR3109) is four cascaded OTA integrators (-24 dB/oct)
 * with resonance fed back around all four stages (TR103/104 bidirectional),
 * reaching gentle self-oscillation near maximum. Clean-room model: a nonlinear
 * ladder with per-stage tanh saturation (OTA soft limiting) and a one-pole
 * exp-coefficient integrator for accurate, stable cutoff tracking. */
static inline float ladder_g(float cutoff_hz) {
    float fc = clampf(cutoff_hz, 10.0f, SAMPLE_RATE * 0.45f);
    return 1.0f - expf(-TWO_PI * fc / SAMPLE_RATE);       /* 0..1, always stable */
}

static inline float ladder(voice_t *v, float in, float g, float res) {
    float k  = res * 4.2f;                                 /* feedback to self-osc */
    float makeup = 1.0f + 0.35f * k;                       /* keep passband level up */

    float x  = ftanh(in * FILT_DRIVE * makeup - k * v->f[3]); /* input OTA limiting */
    float t0 = ftanh(v->f[0]), t1 = ftanh(v->f[1]);
    float t2 = ftanh(v->f[2]), t3 = ftanh(v->f[3]);
    v->f[0] += g * (x  - t0);
    v->f[1] += g * (t0 - t1);
    v->f[2] += g * (t1 - t2);
    v->f[3] += g * (t2 - t3);
    return v->f[3] * (1.0f / FILT_DRIVE);
}

/* ── render ─────────────────────────────────────────────────────────────── */

static void render_block(void *instance, int16_t *out_lr, int frames) {
    synth_t *s = (synth_t *)instance;

    const float atk = time_knob(s->attack, 4.0f);
    const float dcy = time_knob(s->decay, 4.0f);
    const float rel = time_knob(s->release, 8.0f);
    const float sus = s->sustain;
    const float lfo_hz = 0.05f * powf(600.0f, s->lfo_rate); /* 0.05 .. ~30 Hz */
    const float lfo_delay_s = time_knob(s->lfo_delay, 3.0f);
    const float mtune = s->master_tune * 0.01f;             /* cents -> semis */
    const float oct = (s->octave - 2) * 12.0f;
    const float hp_g = clampf(20.0f * powf(200.0f, s->hpf) / SAMPLE_RATE, 0.0f, 0.45f);

    /* Idle: once no voice has sounded for longer than the chorus tail, skip all
     * DSP (an empty slot then costs almost nothing). */
    int any = 0;
    for (int i = 0; i < N_VOICES; i++) any |= s->v[i].active;
    if (!any) {
        if (s->idle_n > 3 * CHORUS_MAXDL) { memset(out_lr, 0, sizeof(int16_t) * 2 * frames); return; }
        s->idle_n += frames;
    } else {
        s->idle_n = 0;
    }

    for (int n = 0; n < frames; n++) {
        float mix = 0.0f;

        /* ---- the shared LFO (one CPU-generated LFO on the JX-3P) ---- */
        s->lfo_ph += lfo_hz / SAMPLE_RATE;
        if (s->lfo_ph >= 1.0f) {
            s->lfo_ph -= 1.0f;
            s->lfo_rnd = xf(&s->grng);              /* S&H on each cycle */
        }
        float lfo_g;
        switch (s->lfo_wave) {
            case LFO_SQUARE: lfo_g = s->lfo_ph < 0.5f ? 1.0f : -1.0f; break;
            case LFO_RANDOM: lfo_g = s->lfo_rnd; break;
            default: lfo_g = 2.0f * fabsf(2.0f * s->lfo_ph - 1.0f) - 1.0f; /* tri */
        }

        for (int i = 0; i < N_VOICES; i++) {
            voice_t *v = &s->v[i];
            if (!v->active) continue;

            /* LFO delay: each voice fades the shared LFO in from its own note-on */
            v->lfo_delay_t += 1.0f / SAMPLE_RATE;
            float lfo_env = (lfo_delay_s > 0.001f)
                          ? clampf(v->lfo_delay_t / lfo_delay_s, 0.0f, 1.0f) : 1.0f;
            float lfo = lfo_g * lfo_env;

            /* ---- envelope ---- */
            switch (v->estage) {
                case 0: v->env += (1.0f) / (atk * SAMPLE_RATE);
                        if (v->env >= 1.0f) { v->env = 1.0f; v->estage = 1; } break;
                case 1: v->env += (sus - 1.0f) / (dcy * SAMPLE_RATE);
                        if (v->env <= sus) { v->env = sus; v->estage = 2; } break;
                case 2: v->env = sus; break;
                case 3: v->env += (0.0f - v->env) / (rel * SAMPLE_RATE);
                        if (v->env <= 0.0001f) { v->env = 0.0f; v->active = 0; v->estage = 4; } break;
                default: break;
            }
            float envu = v->env;                 /* 0..1 */

            /* drift (slow walk) */
            v->drift_c += (xf(&v->rng) - v->drift_c) * 0.00002f;
            v->drift_f += (xf(&v->rng) - v->drift_f) * 0.00001f;
            float dpitch = v->drift_f * s->drift * 0.08f;    /* small, DCO is stable */

            /* ---- pitch ---- */
            /* mod wheel = performance vibrato on both DCOs (up to ±0.5 st) */
            float base = v->note + s->pitch_bend + mtune + oct + v->detune + dpitch
                       + s->mod_wheel * 0.5f * lfo;
            /* panel depths use a squared curve: fine control low, big sweeps high */
            float pit_lfo = s->lfo_pitch * s->lfo_pitch * 12.0f * lfo;               /* ≤ ±12 st */
            float pit_env = s->env_pitch * s->env_pitch * 24.0f
                          * (s->pitch_pol ? -envu : envu);                           /* ≤ 24 st */

            /* ---- control rate: pitch -> Hz and cutoff -> coefficient every CTL
             * samples (the JX's CPU refreshed these CVs only every ~10 ms) ---- */
            if ((n & (CTL - 1)) == 0) {
                float n1 = base + RANGE_OCT[s->range1]
                         + (s->fm_lfo1 ? pit_lfo : 0.0f) + (s->fm_env1 ? pit_env : 0.0f);
                float n2 = base + RANGE_OCT[s->range2] + s->tune2 + s->fine2 * 0.01f
                         + (s->fm_lfo2 ? pit_lfo : 0.0f) + (s->fm_env2 ? pit_env : 0.0f);
                const float fmax = SAMPLE_RATE * 0.45f;
                v->k_f1 = clampf(note_to_freq(n1), 1.0f, fmax);
                v->k_f2 = clampf(note_to_freq(n2), 1.0f, fmax);

                float kf = s->key_follow * (v->note - 60) / 60.0f;
                float cut = clampf(s->cutoff + kf
                            + s->env_mod * (s->env_pol ? -envu : envu)
                            + s->lfo_mod * lfo
                            + v->drift_c * s->drift * 0.05f, 0.0f, 1.0f);
                v->k_g = ladder_g(20.0f * powf(1000.0f, cut));   /* 20 Hz .. 20 kHz */
            }
            float f1 = v->k_f1, f2 = v->k_f2;
            float dt1 = f1 / SAMPLE_RATE, dt2 = f2 / SAMPLE_RATE;

            /* ---- DCO-1 ---- */
            int   sh1 = (s->wave1 == WV1_SQUARE) ? SH_SQUARE : SH_RAMP;
            float w1  = (s->wave1 == WV1_PULSE) ? f1 * JX_PULSE_T : 1.0f;
            float t1  = (1.0f - v->d1.c) / dt1;     /* DCO-1 falling edge this sample? */
            float o1  = dco_tick(&v->d1, dt1, sh1, w1, -1.0f, 0);

            /* ---- DCO-2 ----
             * SYNC:  DCO-1's falling edge resets DCO-2's counter AND integrator.
             * METAL: DCO-2's counter runs free; its integrator is reset by the
             *        falling edges of BOTH rectangulars, and the rectangular path
             *        is gated off, so DCO-2 always speaks through the integrator
             *        (Square plays the saw ramp) -> inharmonic, ring-mod-like. */
            float o2;
            if (s->wave2 == WV2_NOISE) {
                o2 = xf(&v->rng);
            } else {
                int metal = (s->xmod == XM_METAL);
                int sh2 = (s->wave2 == WV2_SQUARE && !metal) ? SH_SQUARE : SH_RAMP;
                float w2 = (s->wave2 == WV2_PULSE) ? f2 * JX_PULSE_T : 1.0f;
                float ext = (s->xmod != XM_OFF && t1 <= 1.0f) ? t1 : -1.0f;
                o2 = dco_tick(&v->d2, dt2, sh2, w2, ext, !metal);
            }

            float src = lerpf(o1, o2, s->src_mix);
            /* DC blocker (removes pulse/noise offsets; keeps the DAC AC-coupled) */
            float dcb = src - v->dcb_x1 + 0.9995f * v->dcb_y1;
            v->dcb_x1 = src; v->dcb_y1 = dcb; src = dcb;

            /* ---- VCF ---- */
            float filt = ladder(v, src, v->k_g, s->resonance);

            /* non-resonant HPF (one-pole, up to ~4 kHz) */
            if (s->hpf > 0.001f) {
                v->hp_z += hp_g * (filt - v->hp_z);
                filt = filt - v->hp_z;
            }

            /* ---- VCA ----
             * Gate mode follows the key (organ-style) through a ~2 ms de-click;
             * previously it stayed fully open until the hidden envelope's release
             * finished and then cut off — a pop on every note-off. */
            v->gate_env += 0.0113f * ((v->gate ? 1.0f : 0.0f) - v->gate_env);
            float amp = envu;
            if (s->vca_mode == VCA_GATE) {
                amp = v->gate_env;
                if (!v->gate && v->gate_env < 0.0001f) { v->active = 0; v->estage = 4; }
            }
            /* the JX-3P keyboard has no velocity: amplitude is the envelope alone */
            mix += filt * amp;
        }

        /* Fixed per-voice gain; the soft limiter (not a blanket tanh) absorbs
         * dense-chord stacking without rounding normal levels. Preset levels are
         * normalised so a 4-note chord / a mono note peaks around -3..-5 dBFS. */
        /* Mono can't stack, so it is lifted to sit with played chords; Unison
         * stacks six voices on one note, so it is pulled down. */
        float mode_gain = (s->poly == POLY_MONO) ? 1.6f : (s->poly == POLY_UNISON) ? 0.85f : 1.0f;
        mix *= s->vca_level * 0.5f * mode_gain;

        /* ---- global BBD stereo chorus ----
         * Roland BBD-chorus model: the input is band-limited (BBD bandwidth),
         * written to a mono delay line, and read by two taps swept by a TRIANGLE
         * LFO in quadrature. One wet side is phase-inverted for a wide image, and
         * a reconstruction LP rolls off the BBD clock/high end. Mode I is the
         * authentic single JX mode; Mode II is a deeper/faster variant. */
        float l = mix, r = mix;
        if (s->chorus != CHO_OFF) {
            const float base  = 265.0f;                                   /* ~6 ms */
            float rate  = (s->chorus == CHO_II) ? 0.82f : 0.50f;          /* Hz */
            float depth = (s->chorus == CHO_II) ? 150.0f : 70.0f;         /* samples */

            /* BBD input band-limit (~7 kHz one-pole) */
            s->cho_in_z += 0.63f * (mix - s->cho_in_z);

            /* Compander (NE570-style 2:1): compress into the BBD, expand after.
             * The detectors' attack/release mismatch gives the faint breathing,
             * and BBD hiss added inside the loop rides on the signal. */
            float ax = fabsf(s->cho_in_z);
            s->cho_env_in += (ax > s->cho_env_in ? 0.0045f : 0.00038f) * (ax - s->cho_env_in);
            float comp = 0.5f / sqrtf(s->cho_env_in + 0.001f);
            s->cho_buf[s->cho_w] = tanhf(s->cho_in_z * comp)       /* BBD headroom */
                                 + 0.0008f * xf(&s->grng);          /* BBD hiss    */

            s->cho_ph += rate / SAMPLE_RATE;
            if (s->cho_ph >= 1.0f) s->cho_ph -= 1.0f;
            float p2 = s->cho_ph + 0.25f; if (p2 >= 1.0f) p2 -= 1.0f;
            float triL = 2.0f * fabsf(2.0f * s->cho_ph - 1.0f) - 1.0f;    /* -1..1 */
            float triR = 2.0f * fabsf(2.0f * p2 - 1.0f) - 1.0f;

            float dL = base + depth * (triL * 0.5f + 0.5f);
            float dR = base + depth * (triR * 0.5f + 0.5f);
            float rl = s->cho_w - dL; while (rl < 0) rl += CHORUS_MAXDL;
            float rr = s->cho_w - dR; while (rr < 0) rr += CHORUS_MAXDL;
            int il = (int)rl; float fl = rl - il;
            int ir = (int)rr; float fr = rr - ir;
            float wl = lerpf(s->cho_buf[il], s->cho_buf[(il + 1) % CHORUS_MAXDL], fl);
            float wr = lerpf(s->cho_buf[ir], s->cho_buf[(ir + 1) % CHORUS_MAXDL], fr);
            /* reconstruction LP */
            s->cho_lp_l += 0.63f * (wl - s->cho_lp_l);
            s->cho_lp_r += 0.63f * (wr - s->cho_lp_r);
            s->cho_w = (s->cho_w + 1) % CHORUS_MAXDL;

            /* expanders (gain = 4 * detected level undoes the 2:1 compression) */
            float al = fabsf(s->cho_lp_l), ar = fabsf(s->cho_lp_r);
            s->cho_env_l += (al > s->cho_env_l ? 0.0045f : 0.00038f) * (al - s->cho_env_l);
            s->cho_env_r += (ar > s->cho_env_r ? 0.0045f : 0.00038f) * (ar - s->cho_env_r);
            float wetL = s->cho_lp_l * 4.0f * s->cho_env_l;
            float wetR = s->cho_lp_r * 4.0f * s->cho_env_r;

            l = mix * 0.6f + wetL * 0.6f;
            r = mix * 0.6f - wetR * 0.6f;          /* invert wet R for width */
        }

        /* output stage: transparent soft limiter + hard-clamp guard */
        l = l * s->volume; r = r * s->volume;
#ifndef JX_LINEAR_OUT
        l = softlim(l); r = softlim(r);
#endif
        out_lr[n * 2]     = (int16_t)(clampf(l, -1.0f, 1.0f) * 32767.0f);
        out_lr[n * 2 + 1] = (int16_t)(clampf(r, -1.0f, 1.0f) * 32767.0f);
    }
}

/* ── enum parse (accept option name OR index) ───────────────────────────── */

static int parse_enum(const char *val, const char *const *names, int count) {
    for (int i = 0; i < count; i++) if (strcmp(val, names[i]) == 0) return i;
    int idx = atoi(val);
    return (idx >= 0 && idx < count) ? idx : 0;
}

/* ── randomize ──────────────────────────────────────────────────────────── */

static void do_rnd_patch(synth_t *s) {
    uint32_t *g = &s->grng;
    s->wave1 = (int)((xf(g) * 0.5f + 0.5f) * 3) % 3;
    s->wave2 = (int)((xf(g) * 0.5f + 0.5f) * 4) % 4;
    s->xmod  = (int)((xf(g) * 0.5f + 0.5f) * 3) % 3;
    s->src_mix   = xf(g) * 0.5f + 0.5f;
    s->cutoff    = 0.3f + 0.6f * (xf(g) * 0.5f + 0.5f);
    s->resonance = 0.5f * (xf(g) * 0.5f + 0.5f);
    s->env_mod   = xf(g) * 0.5f + 0.5f;
    s->attack    = 0.3f * (xf(g) * 0.5f + 0.5f);
    s->decay     = xf(g) * 0.5f + 0.5f;
    s->sustain   = xf(g) * 0.5f + 0.5f;
    s->release   = xf(g) * 0.5f + 0.5f;
    s->lfo_rate  = xf(g) * 0.5f + 0.5f;
}

/* ── factory presets ────────────────────────────────────────────────────────
 * Original JX-flavoured patches (not Roland's factory data). Each row is a full
 * PG-200 voice; global performance settings (octave, master tune, bend range,
 * volume, drift) are left untouched when a preset loads.
 * Knob values use the same 0..1 laws as the panel (see render_block). */

#define R16 0
#define R8  1
#define R4  2
#define WP  0   /* pulse  */
#define WQ  1   /* square */
#define WS  2   /* saw    */
#define WN  3   /* noise (DCO-2 only) */

typedef struct {
    const char *name;
    int   r1, w1, r2, w2, xm;     float tune2, fine2, mix;
    float lfoP, envP; int pPol, fl1, fe1, fl2, fe2;
    float hpf, cut, res, lfoM, envM, kf; int ePol, vca;
    float a, d, su, re; int lw; float lrate, ldel, lvl;
    int   cho, poly;
} preset_t;

static const preset_t PRESETS[] = {
/*  name             r1  w1  r2  w2  xm        tune fine  mix   lfoP envP pp fl1 fe1 fl2 fe2  hpf  cut  res  lfoM envM kf   ep vca      A    D    S    R    lw         lrate ldel lvl   cho     poly */
 {"Init",           R8, WS, R8, WS, XM_OFF,   0,   0,  .50f, 0,   0,   0, 0, 0, 0, 0,  0,  .75f,.10f, 0,  .40f,.30f, 0, VCA_ENV, .02f,.30f,.80f,.25f, LFO_TRI,   .35f, 0,  1.00f, CHO_I,  POLY_6},
 /* pads & strings */
 {"JX Strings",     R8, WS, R8, WS, XM_OFF,   0,   7,  .50f,.11f, 0,   0, 1, 0, 1, 0,  .10f,.55f,.05f, 0,  .15f,.30f, 0, VCA_ENV, .55f,.60f,.85f,.70f, LFO_TRI,   .45f,.50f,1.00f, CHO_I,  POLY_6},
 {"Silk Pad",       R8, WS, R4, WQ, XM_OFF,   0,   5,  .35f, 0,   0,   0, 0, 0, 0, 0,  0,  .50f,.15f,.05f,.20f,.30f, 0, VCA_ENV, .65f,.70f,.80f,.80f, LFO_TRI,   .30f, 0,  0.85f, CHO_II, POLY_6},
 {"Glass Pad",      R8, WP, R4, WS, XM_OFF,   0,   4,  .50f, 0,   0,   0, 0, 0, 0, 0,  .25f,.60f,.25f, 0,  .10f,.30f, 0, VCA_ENV, .60f,.60f,.80f,.80f, LFO_TRI,   .35f, 0,  1.00f, CHO_I,  POLY_6},
 {"Warm Choir",     R8, WQ, R8, WQ, XM_OFF,   0,  -8,  .50f,.10f, 0,   0, 1, 0, 1, 0,  .15f,.45f,.20f, 0,  .10f,.30f, 0, VCA_ENV, .70f,.60f,.90f,.75f, LFO_TRI,   .45f,.60f,0.61f, CHO_II, POLY_6},
 {"Slow Sweep",     R8, WS, R8, WS, XM_OFF,   0,   6,  .50f, 0,   0,   0, 0, 0, 0, 0,  0,  .30f,.45f, 0,  .45f,.30f, 0, VCA_ENV, .85f,.90f,.40f,.85f, LFO_TRI,   .35f, 0,  1.00f, CHO_I,  POLY_6},
 {"Space Drift",    R8, WQ, R4, WS, XM_OFF,   0,   9,  .45f,.20f, 0,   0, 1, 0, 0, 0,  .30f,.50f,.30f,.08f,.10f,.30f, 0, VCA_ENV, .90f,.80f,.80f,.90f, LFO_TRI,   .25f,.40f,0.77f, CHO_II, POLY_6},
 /* brass */
 {"Poly Brass",     R8, WS, R8, WS, XM_OFF,   0,   6,  .50f, 0,   0,   0, 0, 0, 0, 0,  0,  .42f,.10f, 0,  .40f,.40f, 0, VCA_ENV, .50f,.50f,.70f,.40f, LFO_TRI,   .45f,.50f,1.00f, CHO_I,  POLY_6},
 {"Soft Horns",     R8, WS, R8, WP, XM_OFF,   0,   4,  .40f, 0,   0,   0, 0, 0, 0, 0,  0,  .38f,.08f, 0,  .35f,.40f, 0, VCA_ENV, .58f,.60f,.75f,.45f, LFO_TRI,   .45f,.50f,1.00f, CHO_I,  POLY_6},
 {"Brass Stab",     R8, WS, R8, WS, XM_OFF,   0,   5,  .50f, 0,   0,   0, 0, 0, 0, 0,  0,  .35f,.15f, 0,  .55f,.40f, 0, VCA_ENV, .20f,.50f,.35f,.35f, LFO_TRI,   .45f, 0,  1.00f, CHO_I,  POLY_6},
 /* keys */
 {"JX Piano",       R8, WP, R4, WQ, XM_OFF,   0,   3,  .45f, 0,   0,   0, 0, 0, 0, 0,  .10f,.45f,.10f, 0,  .50f,.50f, 0, VCA_ENV, 0,   .78f, 0,  .55f, LFO_TRI,   .35f, 0,  0.56f, CHO_I,  POLY_6},
 {"Poly Clav",      R8, WP, R8, WP, XM_OFF,   0,   0,  0,    0,   0,   0, 0, 0, 0, 0,  .35f,.55f,.30f, 0,  .40f,.50f, 0, VCA_ENV, 0,   .60f,.10f,.30f, LFO_TRI,   .35f, 0,  0.35f, CHO_OFF,POLY_6},
 {"Organ",          R8, WQ, R4, WQ, XM_OFF,   0,   0,  .50f,.10f, 0,   0, 1, 0, 1, 0,  0,  .80f, 0,   0,   0,  .30f, 0, VCA_GATE,0,   0,   1,  .15f, LFO_TRI,   .55f, 0,  0.45f, CHO_II, POLY_6},
 {"Harpsi",         R4, WS, R8, WP, XM_OFF,   0,   0,  .50f, 0,   0,   0, 0, 0, 0, 0,  .30f,.60f,.20f, 0,  .30f,.50f, 0, VCA_ENV, 0,   .65f, 0,  .50f, LFO_TRI,   .35f, 0,  0.96f, CHO_I,  POLY_6},
 {"Bell Keys",      R8, WQ, R4, WS, XM_METAL, 7,   0,  .55f, 0,   0,   0, 0, 0, 0, 0,  .10f,.70f,.10f, 0,  .20f,.40f, 0, VCA_ENV, 0,   .80f, 0,  .70f, LFO_TRI,   .35f, 0,  0.63f, CHO_I,  POLY_6},
 /* bass */
 {"Poly Bass",      R16,WS, R16,WQ, XM_OFF,   0,  -4,  .50f, 0,   0,   0, 0, 0, 0, 0,  0,  .30f,.25f, 0,  .45f,.50f, 0, VCA_ENV, 0,   .55f,.30f,.25f, LFO_TRI,   .35f, 0,  1.00f, CHO_OFF,POLY_MONO},
 {"Fat Unison",     R16,WS, R8, WS, XM_OFF,   0,   8,  .50f, 0,   0,   0, 0, 0, 0, 0,  0,  .40f,.20f, 0,  .40f,.50f, 0, VCA_ENV, 0,   .60f,.50f,.30f, LFO_TRI,   .35f, 0,  0.96f, CHO_OFF,POLY_UNISON},
 {"Pluck Bass",     R16,WP, R16,WP, XM_OFF,   0,   0,  0,    0,   0,   0, 0, 0, 0, 0,  0,  .25f,.40f, 0,  .55f,.50f, 0, VCA_ENV, 0,   .45f, 0,  .30f, LFO_TRI,   .35f, 0,  1.00f, CHO_OFF,POLY_MONO},
 {"Sub Square",     R16,WQ, R8, WQ, XM_OFF,   0,   0,  .30f, 0,   0,   0, 0, 0, 0, 0,  0,  .35f,.05f, 0,  .20f,.50f, 0, VCA_ENV, 0,   .50f,.80f,.20f, LFO_TRI,   .35f, 0,  1.00f, CHO_OFF,POLY_MONO},
 {"Sync Bass",      R16,WS, R16,WS, XM_SYNC,  5,   0,  .60f, 0,  .40f, 0, 0, 0, 0, 1,  0,  .45f,.20f, 0,  .30f,.50f, 0, VCA_ENV, 0,   .50f,.40f,.25f, LFO_TRI,   .35f, 0,  1.00f, CHO_OFF,POLY_MONO},
 /* leads */
 {"Sync Lead",      R8, WS, R8, WS, XM_SYNC,  7,   0,  .70f,.12f,.50f, 0, 1, 0, 1, 1,  0,  .70f,.20f, 0,  .20f,.40f, 0, VCA_ENV, .02f,.55f,.70f,.30f, LFO_TRI,   .50f,.55f,1.00f, CHO_I,  POLY_MONO},
 {"Unison Lead",    R8, WS, R8, WS, XM_OFF,   0,  10,  .50f,.10f, 0,   0, 1, 0, 1, 0,  0,  .60f,.25f, 0,  .30f,.40f, 0, VCA_ENV, .05f,.50f,.80f,.30f, LFO_TRI,   .50f,.50f,0.84f, CHO_OFF,POLY_UNISON},
 {"Square Lead",    R8, WQ, R4, WQ, XM_OFF,   0,   4,  .30f,.12f, 0,   0, 1, 0, 1, 0,  0,  .55f,.30f, 0,  .25f,.40f, 0, VCA_ENV, .02f,.50f,.80f,.30f, LFO_TRI,   .50f,.50f,1.00f, CHO_I,  POLY_MONO},
 {"Metal Lead",     R8, WQ, R8, WS, XM_METAL, 3,   0,  .60f,.10f, 0,   0, 1, 0, 1, 0,  0,  .60f,.30f, 0,  .30f,.40f, 0, VCA_ENV, .02f,.55f,.75f,.30f, LFO_TRI,   .50f,.55f,0.89f, CHO_I,  POLY_MONO},
 {"Whistle",        R4, WQ, R4, WQ, XM_OFF,   0,   0,  0,   .12f, 0,   0, 1, 0, 0, 0,  0,  .62f,.70f, 0,  .10f,1.0f, 0, VCA_ENV, .30f,.50f,.90f,.35f, LFO_TRI,   .50f,.50f,0.57f, CHO_I,  POLY_MONO},
 /* sync / metal */
 {"Metal Bells",    R8, WQ, R4, WS, XM_METAL, 0,  13,  .60f, 0,   0,   0, 0, 0, 0, 0,  .15f,.75f,.10f, 0,  .10f,.40f, 0, VCA_ENV, 0,   .85f, 0,  .80f, LFO_TRI,   .35f, 0,  0.72f, CHO_II, POLY_6},
 {"Clang",          R16,WP, R8, WS, XM_METAL, 6,   0,  .60f, 0,   0,   0, 0, 0, 0, 0,  0,  .65f,.35f, 0,  .30f,.40f, 0, VCA_ENV, 0,   .70f,.20f,.60f, LFO_TRI,   .35f, 0,  0.44f, CHO_I,  POLY_6},
 {"Sync Sweep",     R8, WS, R8, WS, XM_SYNC,  0,   0,  .70f, 0,  .50f, 0, 0, 0, 0, 1,  0,  .55f,.20f, 0,  .20f,.30f, 0, VCA_ENV, .40f,.90f,.30f,.60f, LFO_TRI,   .35f, 0,  0.80f, CHO_I,  POLY_6},
 {"Laser",          R8, WS, R8, WS, XM_SYNC,  0,   0,  .80f, 0,  .70f, 0, 0, 0, 0, 1,  0,  .80f,.20f, 0,  .10f,.30f, 0, VCA_ENV, 0,   .45f, 0,  .30f, LFO_TRI,   .35f, 0,  1.00f, CHO_I,  POLY_MONO},
 /* fx */
 {"Noise Wind",     R8, WS, R8, WN, XM_OFF,   0,   0,  1.0f, 0,   0,   0, 0, 0, 0, 0,  0,  .52f,.60f,.30f, 0,  .00f, 0, VCA_ENV, .80f,.80f,.80f,.80f, LFO_TRI,   .20f, 0,  0.85f, CHO_II, POLY_6},
 {"Random Bleeps",  R4, WQ, R4, WQ, XM_OFF,   0,   0,  0,   .60f, 0,   0, 1, 0, 0, 0,  0,  .60f,.30f, 0,  .20f,.40f, 0, VCA_ENV, 0,   .30f,.60f,.20f, LFO_RANDOM,.55f, 0,  0.70f, CHO_I,  POLY_6},
 {"Wobble",         R8, WS, R8, WS, XM_OFF,   0,   5,  .50f, 0,   0,   0, 0, 0, 0, 0,  0,  .35f,.50f,.30f, 0,  .40f, 0, VCA_ENV, 0,   .50f,.90f,.30f, LFO_TRI,   .50f, 0,  1.00f, CHO_OFF,POLY_MONO},
 {"Siren",          R8, WS, R8, WQ, XM_OFF,   0,   0,  .50f,.55f, 0,   0, 1, 0, 1, 0,  0,  .65f,.30f, 0,  .10f,.40f, 0, VCA_ENV, .05f,.50f,.90f,.40f, LFO_TRI,   .30f, 0,  1.00f, CHO_I,  POLY_MONO},
};
#define PRESET_COUNT ((int)(sizeof(PRESETS) / sizeof(PRESETS[0])))

static void apply_preset(synth_t *s, int idx) {
    if (idx < 0 || idx >= PRESET_COUNT) return;
    const preset_t *p = &PRESETS[idx];
    s->range1 = p->r1; s->wave1 = p->w1; s->range2 = p->r2; s->wave2 = p->w2;
    s->xmod = p->xm; s->tune2 = p->tune2; s->fine2 = p->fine2; s->src_mix = p->mix;
    s->lfo_pitch = p->lfoP; s->env_pitch = p->envP; s->pitch_pol = p->pPol;
    s->fm_lfo1 = p->fl1; s->fm_env1 = p->fe1; s->fm_lfo2 = p->fl2; s->fm_env2 = p->fe2;
    s->hpf = p->hpf; s->cutoff = p->cut; s->resonance = p->res;
    s->lfo_mod = p->lfoM; s->env_mod = p->envM; s->key_follow = p->kf;
    s->env_pol = p->ePol; s->vca_mode = p->vca;
    s->attack = p->a; s->decay = p->d; s->sustain = p->su; s->release = p->re;
    s->lfo_wave = p->lw; s->lfo_rate = p->lrate; s->lfo_delay = p->ldel;
    s->vca_level = p->lvl; s->chorus = p->cho;
    if (s->poly != p->poly) {               /* switching voice mode: silence cleanly */
        for (int i = 0; i < N_VOICES; i++) { s->v[i].gate = 0; s->v[i].estage = 3; }
        s->poly = p->poly;
    }
    s->preset = idx;
}

static int parse_preset(const char *val) {
    for (int i = 0; i < PRESET_COUNT; i++) if (strcmp(val, PRESETS[i].name) == 0) return i;
    int idx = atoi(val);
    return (idx >= 0 && idx < PRESET_COUNT) ? idx : 0;
}

/* ── param tables ───────────────────────────────────────────────────────── */

/* chain_params + ui_hierarchy are served below. Keep both in sync with module.json. */

static const char *CHAIN_PARAMS =
"["
 "{\"key\":\"cutoff\",\"name\":\"Cutoff\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"resonance\",\"name\":\"Resonance\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"env_mod\",\"name\":\"Env Mod\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"src_mix\",\"name\":\"Source Mix\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"lfo_rate\",\"name\":\"LFO Rate\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"attack\",\"name\":\"Attack\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"decay\",\"name\":\"Decay\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"sustain\",\"name\":\"Sustain\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"release\",\"name\":\"Release\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"chorus\",\"name\":\"Chorus\",\"type\":\"enum\",\"options\":[\"Off\",\"I\",\"II\"]},"
 "{\"key\":\"range1\",\"name\":\"Range 1\",\"type\":\"enum\",\"options\":[\"16'\",\"8'\",\"4'\"]},"
 "{\"key\":\"wave1\",\"name\":\"Wave 1\",\"type\":\"enum\",\"options\":[\"Pulse\",\"Square\",\"Saw\"]},"
 "{\"key\":\"range2\",\"name\":\"Range 2\",\"type\":\"enum\",\"options\":[\"16'\",\"8'\",\"4'\"]},"
 "{\"key\":\"wave2\",\"name\":\"Wave 2\",\"type\":\"enum\",\"options\":[\"Pulse\",\"Square\",\"Saw\",\"Noise\"]},"
 "{\"key\":\"xmod\",\"name\":\"Cross Mod\",\"type\":\"enum\",\"options\":[\"Off\",\"Sync\",\"Metal\"]},"
 "{\"key\":\"tune2\",\"name\":\"DCO2 Tune\",\"type\":\"float\",\"min\":-12,\"max\":12,\"step\":1},"
 "{\"key\":\"fine2\",\"name\":\"DCO2 Fine\",\"type\":\"float\",\"min\":-50,\"max\":50,\"step\":1},"
 "{\"key\":\"lfo_pitch\",\"name\":\"LFO>Pitch\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"env_pitch\",\"name\":\"Env>Pitch\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"pitch_pol\",\"name\":\"Pitch Pol\",\"type\":\"enum\",\"options\":[\"Normal\",\"Invert\"]},"
 "{\"key\":\"fm_lfo1\",\"name\":\"FM LFO 1\",\"type\":\"enum\",\"options\":[\"Off\",\"On\"]},"
 "{\"key\":\"fm_env1\",\"name\":\"FM Env 1\",\"type\":\"enum\",\"options\":[\"Off\",\"On\"]},"
 "{\"key\":\"fm_lfo2\",\"name\":\"FM LFO 2\",\"type\":\"enum\",\"options\":[\"Off\",\"On\"]},"
 "{\"key\":\"fm_env2\",\"name\":\"FM Env 2\",\"type\":\"enum\",\"options\":[\"Off\",\"On\"]},"
 "{\"key\":\"octave\",\"name\":\"Octave\",\"type\":\"enum\",\"options\":[\"-2\",\"-1\",\"0\",\"+1\",\"+2\"]},"
 "{\"key\":\"hpf\",\"name\":\"HPF\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"lfo_mod\",\"name\":\"LFO Mod\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"key_follow\",\"name\":\"Pitch Follow\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"env_pol\",\"name\":\"Env Pol\",\"type\":\"enum\",\"options\":[\"Normal\",\"Invert\"]},"
 "{\"key\":\"vca_mode\",\"name\":\"VCA Mode\",\"type\":\"enum\",\"options\":[\"Env\",\"Gate\"]},"
 "{\"key\":\"lfo_wave\",\"name\":\"LFO Wave\",\"type\":\"enum\",\"options\":[\"Triangle\",\"Square\",\"Random\"]},"
 "{\"key\":\"lfo_delay\",\"name\":\"LFO Delay\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"vca_level\",\"name\":\"VCA Level\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"preset\",\"name\":\"Preset\",\"type\":\"enum\",\"options\":[\"Init\",\"JX Strings\",\"Silk Pad\",\"Glass Pad\",\"Warm Choir\",\"Slow Sweep\",\"Space Drift\",\"Poly Brass\",\"Soft Horns\",\"Brass Stab\",\"JX Piano\",\"Poly Clav\",\"Organ\",\"Harpsi\",\"Bell Keys\",\"Poly Bass\",\"Fat Unison\",\"Pluck Bass\",\"Sub Square\",\"Sync Bass\",\"Sync Lead\",\"Unison Lead\",\"Square Lead\",\"Metal Lead\",\"Whistle\",\"Metal Bells\",\"Clang\",\"Sync Sweep\",\"Laser\",\"Noise Wind\",\"Random Bleeps\",\"Wobble\",\"Siren\"]},"
 "{\"key\":\"rnd_patch\",\"name\":\"Rnd Patch\",\"access\":\"write\"},"
 "{\"key\":\"init\",\"name\":\"Init\",\"access\":\"write\"},"
 "{\"key\":\"master_tune\",\"name\":\"Master Tune\",\"type\":\"float\",\"min\":-50,\"max\":50,\"step\":1},"
 "{\"key\":\"bend_range\",\"name\":\"Bend Range\",\"type\":\"int\",\"min\":0,\"max\":12,\"step\":1},"
 "{\"key\":\"poly\",\"name\":\"Polyphony\",\"type\":\"enum\",\"options\":[\"6 Voice\",\"Unison\",\"Mono\"]},"
 "{\"key\":\"volume\",\"name\":\"Volume\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01},"
 "{\"key\":\"drift\",\"name\":\"Drift\",\"type\":\"float\",\"min\":0,\"max\":1,\"step\":0.01}"
"]";

static const char *UI_HIERARCHY =
"{\"levels\":{"
 "\"root\":{\"name\":\"JX-move\",\"knobs\":[\"cutoff\",\"resonance\",\"env_mod\",\"src_mix\",\"lfo_rate\",\"attack\",\"release\",\"chorus\"]},"
 "\"osc\":{\"name\":\"Oscillators\",\"knobs\":[\"range1\",\"wave1\",\"range2\",\"wave2\",\"xmod\",\"tune2\",\"fine2\",\"src_mix\"]},"
 "\"pitch\":{\"name\":\"Pitch Mod\",\"knobs\":[\"lfo_pitch\",\"env_pitch\",\"pitch_pol\",\"fm_lfo1\",\"fm_env1\",\"fm_lfo2\",\"fm_env2\",\"octave\"]},"
 "\"filter\":{\"name\":\"Filter\",\"knobs\":[\"hpf\",\"cutoff\",\"resonance\",\"lfo_mod\",\"env_mod\",\"key_follow\",\"env_pol\",\"vca_mode\"]},"
 "\"envlfo\":{\"name\":\"Env / LFO\",\"knobs\":[\"attack\",\"decay\",\"sustain\",\"release\",\"lfo_wave\",\"lfo_rate\",\"lfo_delay\",\"vca_level\"]},"
 "\"patch\":{\"name\":\"Patch\",\"knobs\":[\"preset\",\"rnd_patch\",\"init\",\"master_tune\",\"bend_range\",\"poly\",\"volume\",\"drift\"]}"
"}}";

/* state keys for save/restore (exclude triggers) */
static const char *STATE_KEYS[] = {
    "preset",   /* first: loads a full voice, the keys below then override */
    "range1","wave1","range2","wave2","xmod","tune2","fine2","src_mix",
    "lfo_pitch","env_pitch","pitch_pol","fm_lfo1","fm_env1","fm_lfo2","fm_env2","octave",
    "hpf","cutoff","resonance","lfo_mod","env_mod","key_follow","env_pol","vca_mode",
    "attack","decay","sustain","release","lfo_wave","lfo_rate","lfo_delay","vca_level",
    "chorus","master_tune","bend_range","poly","volume","drift"
};
#define NUM_STATE_KEYS ((int)(sizeof(STATE_KEYS)/sizeof(STATE_KEYS[0])))

/* whitespace/newline-tolerant fully-quoted-key extractor */
static int st_get(const char *j, const char *k, char *out, int n) {
    char q[72]; int ql = snprintf(q, sizeof q, "\"%s\"", k);
    const char *p = strstr(j, q); if (!p) return 0; p += ql;
    while (*p==' '||*p=='\t'||*p=='\r'||*p=='\n') p++;
    if (*p++ != ':') return 0;
    while (*p==' '||*p=='\t'||*p=='\r'||*p=='\n') p++;
    if (*p++ != '"') return 0;
    int i = 0; while (*p && *p != '"' && i < n-1) out[i++] = *p++;
    out[i] = 0; return 1;
}

/* ── set_param ──────────────────────────────────────────────────────────── */

static void set_param(void *instance, const char *key, const char *val) {
    synth_t *s = (synth_t *)instance;
    if (!s || !key || !val) return;

    /* triggers */
    if (strcmp(key, "rnd_patch") == 0) { do_rnd_patch(s); return; }
    if (strcmp(key, "init") == 0)      { set_defaults(s); return; }

    /* state restore */
    if (strcmp(key, "state") == 0) {
        char v[64];
        for (int i = 0; i < NUM_STATE_KEYS; i++)
            if (st_get(val, STATE_KEYS[i], v, sizeof v)) set_param(s, STATE_KEYS[i], v);
        return;
    }

    float f = atof(val);
    /* enums (name or index) */
    if      (strcmp(key,"range1")==0)   s->range1 = parse_enum(val, RANGE_NAMES, 3);
    else if (strcmp(key,"wave1")==0)    s->wave1  = parse_enum(val, WV1_NAMES, 3);
    else if (strcmp(key,"range2")==0)   s->range2 = parse_enum(val, RANGE_NAMES, 3);
    else if (strcmp(key,"wave2")==0)    s->wave2  = parse_enum(val, WV2_NAMES, 4);
    else if (strcmp(key,"xmod")==0)     s->xmod   = parse_enum(val, XM_NAMES, 3);
    else if (strcmp(key,"pitch_pol")==0)s->pitch_pol = parse_enum(val, POL_NAMES, 2);
    else if (strcmp(key,"fm_lfo1")==0)  s->fm_lfo1 = parse_enum(val, (const char*[]){"Off","On"}, 2);
    else if (strcmp(key,"fm_env1")==0)  s->fm_env1 = parse_enum(val, (const char*[]){"Off","On"}, 2);
    else if (strcmp(key,"fm_lfo2")==0)  s->fm_lfo2 = parse_enum(val, (const char*[]){"Off","On"}, 2);
    else if (strcmp(key,"fm_env2")==0)  s->fm_env2 = parse_enum(val, (const char*[]){"Off","On"}, 2);
    else if (strcmp(key,"octave")==0)   s->octave = parse_enum(val, OCT_NAMES, 5);
    else if (strcmp(key,"env_pol")==0)  s->env_pol = parse_enum(val, POL_NAMES, 2);
    else if (strcmp(key,"vca_mode")==0) s->vca_mode = parse_enum(val, VCA_NAMES, 2);
    else if (strcmp(key,"lfo_wave")==0) s->lfo_wave = parse_enum(val, LFOW_NAMES, 3);
    else if (strcmp(key,"chorus")==0)   s->chorus = parse_enum(val, CHO_NAMES, 3);
    else if (strcmp(key,"poly")==0)     s->poly = parse_enum(val, POLY_NAMES, 3);
    /* floats/ints */
    else if (strcmp(key,"tune2")==0)      s->tune2 = clampf(f, -12, 12);
    else if (strcmp(key,"fine2")==0)      s->fine2 = clampf(f, -50, 50);
    else if (strcmp(key,"src_mix")==0)    s->src_mix = clampf(f,0,1);
    else if (strcmp(key,"lfo_pitch")==0)  s->lfo_pitch = clampf(f,0,1);
    else if (strcmp(key,"env_pitch")==0)  s->env_pitch = clampf(f,0,1);
    else if (strcmp(key,"hpf")==0)        s->hpf = clampf(f,0,1);
    else if (strcmp(key,"cutoff")==0)     s->cutoff = clampf(f,0,1);
    else if (strcmp(key,"resonance")==0)  s->resonance = clampf(f,0,1);
    else if (strcmp(key,"lfo_mod")==0)    s->lfo_mod = clampf(f,0,1);
    else if (strcmp(key,"env_mod")==0)    s->env_mod = clampf(f,0,1);
    else if (strcmp(key,"key_follow")==0) s->key_follow = clampf(f,0,1);
    else if (strcmp(key,"attack")==0)     s->attack = clampf(f,0,1);
    else if (strcmp(key,"decay")==0)      s->decay = clampf(f,0,1);
    else if (strcmp(key,"sustain")==0)    s->sustain = clampf(f,0,1);
    else if (strcmp(key,"release")==0)    s->release = clampf(f,0,1);
    else if (strcmp(key,"lfo_rate")==0)   s->lfo_rate = clampf(f,0,1);
    else if (strcmp(key,"lfo_delay")==0)  s->lfo_delay = clampf(f,0,1);
    else if (strcmp(key,"vca_level")==0)  s->vca_level = clampf(f,0,1);
    else if (strcmp(key,"master_tune")==0)s->master_tune = clampf(f,-50,50);
    else if (strcmp(key,"bend_range")==0) s->bend_range = (int)clampf(f,0,12);
    else if (strcmp(key,"volume")==0)     s->volume = clampf(f,0,1);
    else if (strcmp(key,"drift")==0)      s->drift = clampf(f,0,1);
    else if (strcmp(key,"preset")==0)     apply_preset(s, parse_preset(val));
}

/* ── get_param ──────────────────────────────────────────────────────────── */

static int serve_str(char *buf, int buf_len, const char *str) {
    int n = (int)strlen(str);
    if (n >= buf_len) n = buf_len - 1;
    memcpy(buf, str, n); buf[n] = 0; return n;
}

static int get_param(void *instance, const char *key, char *buf, int buf_len) {
    synth_t *s = (synth_t *)instance;
    if (!s || !key) return -1;

    if (strcmp(key, "chain_params") == 0) return serve_str(buf, buf_len, CHAIN_PARAMS);
    if (strcmp(key, "ui_hierarchy") == 0) return serve_str(buf, buf_len, UI_HIERARCHY);
    if (strcmp(key, "name") == 0)         return serve_str(buf, buf_len, "JX-move");

    /* state save */
    if (strcmp(key, "state") == 0) {
        int n = snprintf(buf, buf_len, "{");
        for (int i = 0; i < NUM_STATE_KEYS; i++) {
            char v[64];
            int vl = get_param(s, STATE_KEYS[i], v, sizeof v);
            if (vl < 0) continue;
            n += snprintf(buf + n, buf_len - n, "%s\"%s\":\"%s\"", i ? "," : "", STATE_KEYS[i], v);
            if (n >= buf_len) return -1;
        }
        n += snprintf(buf + n, buf_len - n, "}");
        return n;
    }

    /* enums -> option name */
    if (strcmp(key,"range1")==0)   return serve_str(buf,buf_len,RANGE_NAMES[s->range1]);
    if (strcmp(key,"wave1")==0)    return serve_str(buf,buf_len,WV1_NAMES[s->wave1]);
    if (strcmp(key,"range2")==0)   return serve_str(buf,buf_len,RANGE_NAMES[s->range2]);
    if (strcmp(key,"wave2")==0)    return serve_str(buf,buf_len,WV2_NAMES[s->wave2]);
    if (strcmp(key,"xmod")==0)     return serve_str(buf,buf_len,XM_NAMES[s->xmod]);
    if (strcmp(key,"pitch_pol")==0)return serve_str(buf,buf_len,POL_NAMES[s->pitch_pol]);
    if (strcmp(key,"fm_lfo1")==0)  return serve_str(buf,buf_len,s->fm_lfo1?"On":"Off");
    if (strcmp(key,"fm_env1")==0)  return serve_str(buf,buf_len,s->fm_env1?"On":"Off");
    if (strcmp(key,"fm_lfo2")==0)  return serve_str(buf,buf_len,s->fm_lfo2?"On":"Off");
    if (strcmp(key,"fm_env2")==0)  return serve_str(buf,buf_len,s->fm_env2?"On":"Off");
    if (strcmp(key,"octave")==0)   return serve_str(buf,buf_len,OCT_NAMES[s->octave]);
    if (strcmp(key,"env_pol")==0)  return serve_str(buf,buf_len,POL_NAMES[s->env_pol]);
    if (strcmp(key,"vca_mode")==0) return serve_str(buf,buf_len,VCA_NAMES[s->vca_mode]);
    if (strcmp(key,"lfo_wave")==0) return serve_str(buf,buf_len,LFOW_NAMES[s->lfo_wave]);
    if (strcmp(key,"chorus")==0)   return serve_str(buf,buf_len,CHO_NAMES[s->chorus]);
    if (strcmp(key,"poly")==0)     return serve_str(buf,buf_len,POLY_NAMES[s->poly]);

    /* floats/ints -> raw */
    if (strcmp(key,"tune2")==0)      return snprintf(buf,buf_len,"%.0f",s->tune2);
    if (strcmp(key,"fine2")==0)      return snprintf(buf,buf_len,"%.0f",s->fine2);
    if (strcmp(key,"src_mix")==0)    return snprintf(buf,buf_len,"%.3f",s->src_mix);
    if (strcmp(key,"lfo_pitch")==0)  return snprintf(buf,buf_len,"%.3f",s->lfo_pitch);
    if (strcmp(key,"env_pitch")==0)  return snprintf(buf,buf_len,"%.3f",s->env_pitch);
    if (strcmp(key,"hpf")==0)        return snprintf(buf,buf_len,"%.3f",s->hpf);
    if (strcmp(key,"cutoff")==0)     return snprintf(buf,buf_len,"%.3f",s->cutoff);
    if (strcmp(key,"resonance")==0)  return snprintf(buf,buf_len,"%.3f",s->resonance);
    if (strcmp(key,"lfo_mod")==0)    return snprintf(buf,buf_len,"%.3f",s->lfo_mod);
    if (strcmp(key,"env_mod")==0)    return snprintf(buf,buf_len,"%.3f",s->env_mod);
    if (strcmp(key,"key_follow")==0) return snprintf(buf,buf_len,"%.3f",s->key_follow);
    if (strcmp(key,"attack")==0)     return snprintf(buf,buf_len,"%.3f",s->attack);
    if (strcmp(key,"decay")==0)      return snprintf(buf,buf_len,"%.3f",s->decay);
    if (strcmp(key,"sustain")==0)    return snprintf(buf,buf_len,"%.3f",s->sustain);
    if (strcmp(key,"release")==0)    return snprintf(buf,buf_len,"%.3f",s->release);
    if (strcmp(key,"lfo_rate")==0)   return snprintf(buf,buf_len,"%.3f",s->lfo_rate);
    if (strcmp(key,"lfo_delay")==0)  return snprintf(buf,buf_len,"%.3f",s->lfo_delay);
    if (strcmp(key,"vca_level")==0)  return snprintf(buf,buf_len,"%.3f",s->vca_level);
    if (strcmp(key,"master_tune")==0)return snprintf(buf,buf_len,"%.0f",s->master_tune);
    if (strcmp(key,"bend_range")==0) return snprintf(buf,buf_len,"%d",s->bend_range);
    if (strcmp(key,"volume")==0)     return snprintf(buf,buf_len,"%.3f",s->volume);
    if (strcmp(key,"drift")==0)      return snprintf(buf,buf_len,"%.3f",s->drift);
    if (strcmp(key,"preset")==0)     return serve_str(buf,buf_len,PRESETS[s->preset].name);

    /* CRITICAL: unknown keys -> -1 (returning 0 breaks Master FX editing) */
    return -1;
}

/* ── API v2 export ──────────────────────────────────────────────────────── */

typedef struct {
    uint32_t api_version;
    void* (*create_instance)(const char *, const char *);
    void  (*destroy_instance)(void *);
    void  (*on_midi)(void *, const uint8_t *, int, int);
    void  (*set_param)(void *, const char *, const char *);
    int   (*get_param)(void *, const char *, char *, int);
    int   (*get_error)(void *, char *, int);
    void  (*render_block)(void *, int16_t *, int);
} plugin_api_v2_t;

plugin_api_v2_t* move_plugin_init_v2(const void *host) {
    (void)host;
    static plugin_api_v2_t api = {
        .api_version      = 2,
        .create_instance  = create_instance,
        .destroy_instance = destroy_instance,
        .on_midi          = on_midi,
        .set_param        = set_param,
        .get_param        = get_param,
        .get_error        = NULL,
        .render_block     = render_block,
    };
    return &api;
}
