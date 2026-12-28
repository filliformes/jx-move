/**
 * JX — Schwung sound generator (module id: jx-move)
 * A faithful Roland JX-3P port for Ableton Move.
 * Author: Filliformes
 * License: MIT
 * Architecture: 6-voice polyphonic (+ Unison / Mono), 2 DCOs per voice, one
 *               ADSR per voice + one shared LFO on the JX's own CPU loop, IR3109 VCF,
 *               VCA with RC-smoothed CV, global HPF, dual-BBD stereo chorus.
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
#define PI_F          3.14159265358979323846f
#define CHORUS_MAXDL  512           /* samples (11.6 ms; the BBD sweep tops out at 8.5 ms) */
#define IDLE_SAMPLES  4096          /* silence after the last voice before render sleeps */

/* The JX-3P's 8031 runs one main loop of 11.4 ms. It writes the pitches and moves the
 * LFO once per loop, and the envelopes, VCF and VCA twice, 4.5 and 6.9 ms apart
 * [P: the program itself, run in an emulator; docs/jx3p-circuit.md]. DCO pitch steps
 * (counter reload), VCF cutoff steps (S/H), the VCA CV is smoothed by its RC network. */
#define LOOP_TICK     503           /* samples = 11.4 ms */
#define HALF_TICK     200           /* 4.53 ms, then the other 303 = 6.87 ms */

/* VCA CV filter: R103/C102 and R104/C103 (100k x 0.022uF) = two 2.2 ms poles */
#define VCA_RC_COEF   0.010256f     /* 1 - exp(-1 / (0.0022 * 44100)) */

/* Laws below: [P] Roland's program, [M] measured on recordings of real JX-3Ps playing
 * patches whose exact settings are known, [S] from the schematic / service notes. See docs/jx3p-circuit.md. */

/* VCF CV = one 12-bit DAC word: CUTOFF + LFO, clipped, + key, clipped, + ENV, clipped
 * [P]. The whole word spans 12 octaves [S: 4.7 V x 555R/12.06k / 18 mV per octave].
 * A knob at 10 is 254 of the DAC's 256 steps; the key adds 2 steps per semitone above
 * the bottom key at Pitch Follow 10. Neg polarity adds the envelope upside down. */
#ifndef CUT_F0
#define CUT_F0        13.5f         /* Hz at DAC 0 [M] */
#define DAC_OCT       12.0f
#endif
#define KNOB_DAC      0.992f        /* 254 / 256 */
#define KCV_REF       36.0f         /* MIDI note where the key CV is 0 */
#define LFO_VCF_DAC   0.185f        /* +-DAC at LFO Mod 10, linear [P] (+-2.2 octaves) */
#define LFO_DCO_ST    1.80f         /* +-semitones at LFO Depth 10, linear [P] */
#define ENV_DCO_ST    23.8f         /* semitones at ENV Depth 10, linear [P] */
/* CV smoothing C104 0.47u x (6.8k || 5.25k) = 1.4 ms [S] */
#define VCF_CV_COEF   0.0162f

/* Resonance: TR103/TR104 back to back carry the feedback, 0.282 of the filter's output
 * (R125/R126) across them. Solved from the parts, their current is exactly a tanh with
 * its corner at 2 Vt = 52 mV, 0.176 of a full-scale saw. The knob feeds their bases
 * through VR103 and 2.2M, so nothing passes until it clears a base-emitter drop [S];
 * where that falls depends on the trimmer: 2 of 10 fits the recordings best [M]. */
#ifndef FB_SAT
#define FB_SAT        0.176f
#endif
#ifndef RESO_K
#define RESO_K        5.6f          /* loop gain at Resonance 10 (rings above 4): sets the sine's level [M] */
#endif
#ifndef RESO_R0
#define RESO_R0       0.20f
#endif

/* VCA: one transistor (TR101) used as a variable resistor, so its current follows
 * exp(v): the gain is larger on one polarity. h2 = -37 dB on the resonance sine [M]. */
#define VCA_CURVE     0.20f
/* Its CV: envelope x 0.899 Level, on a standing 12/256 [P] that parks the transistor just
 * under its base-emitter drop. What is left of the drop keeps the bottom of the CV
 * silent, so an exponential envelope is heard to fall faster than it does [M]. */
#ifndef VCA_VTH
#define VCA_VTH       0.050f        /* 200k into the base of a 2SC945, solved [S] */
#define VCA_KNEE      0.0065f
#endif

/* Source levels at the mixer, saw = 1. Square: 5 V / 12k against 12 V / 22k [S],
 * +1.9 dB at the fundamental [M]. Noise: 0.25 by the schematic, 0.11 on video 1. */
#ifndef SQ_LEVEL
#define SQ_LEVEL      0.62f
#define NOISE_LEVEL   0.20f
#endif

/* HPF: OTA one-pole, its bias current linear in the CV: 286 Hz per volt with 66 Hz
 * of offset, 4.7 V at HPF 10 [S]. The coupling capacitors leave ~3 Hz. */
#ifndef HPF_HZ
#define HPF_HZ        1344.0f
#define HPF_OFFS      66.0f
#endif
#define HPF_MIN       3.0f

/* Panel knobs are smoothed with a 10 ms one-pole so turning them never zippers.
 * Knob values are re-applied to pitch and cutoff every KNOB_TICK samples, on top
 * of the envelope / LFO / bender values the CPU loop holds. */
#define SM_COEF       0.0022650f    /* 1 - exp(-1 / (0.010 * 44100)) */
#define KNOB_TICK     32            /* 0.73 ms */

/* The integrator (C115): after each reset TR108 holds it for the ~30 us its base
 * pulse lasts, then it charges. JX "pulse" is the same integrator at the maximum
 * charge current, so it reaches the rail in a fixed ~80 us and stays there: a thin
 * pulse of fixed TIME (area = 70 us of full swing at any note [M]). */
#define JX_HOLD_T     0.000030f     /* seconds */
#define JX_PULSE_T    0.000080f     /* seconds */

/* ── small helpers ──────────────────────────────────────────────────────── */

static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}
static inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }

/* Padé tanh: within ~2% of tanhf for |x| < 3, exactly ±1 beyond (continuous
 * there), several times cheaper. */
static inline float ftanh(float x) {
    if (x >  3.0f) return  1.0f;
    if (x < -3.0f) return -1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

/* VCA headroom: exactly linear to 1.0, then a soft knee toward 1.25 */
static inline float vca_drive(float x) {
    float a = fabsf(x);
    if (a <= 1.0f) return x;
    float o = 1.0f + 0.25f * (1.0f - expf(-(a - 1.0f) * 4.0f));
    return x < 0.0f ? -o : o;
}

#ifndef OUT_GAIN
#define OUT_GAIN      0.70f         /* calibrated: factory-bank median ~ -15 dBFS short-term */
#endif

/* RBJ biquad (TDF2), for the chorus's Sallen-Key pre/post filters */
typedef struct { float b0, b1, b2, a1, a2, z1, z2; } biquad_t;

static void biquad_lp(biquad_t *q, float fc, float Q) {
    float w = TWO_PI * fc / SAMPLE_RATE, cs = cosf(w), al = sinf(w) / (2.0f * Q);
    float a0 = 1.0f + al;
    q->b0 = (1.0f - cs) * 0.5f / a0; q->b1 = (1.0f - cs) / a0; q->b2 = q->b0;
    q->a1 = -2.0f * cs / a0;         q->a2 = (1.0f - al) / a0;
    q->z1 = q->z2 = 0.0f;
}

static inline float biquad(biquad_t *q, float x) {
    float y = q->b0 * x + q->z1;
    q->z1 = q->b1 * x - q->a1 * y + q->z2;
    q->z2 = q->b2 * x - q->a2 * y;
    return y;
}

/* The VCR transistor's exponential, to third order. */
static inline float vca_curve(float x) {
    x = clampf(x, -3.0f, 3.0f);
    return x * (1.0f + x * (VCA_CURVE * 0.5f + x * (VCA_CURVE * VCA_CURVE / 6.0f)));
}

/* MN3009 headroom: clean, then a firm symmetrical clip. The service notes bias it so
 * that a three-key chord clips both peaks equally. */
static inline float bbd_clip(float x) {
    float r = x * x * (1.0f / (1.3f * 1.3f));
    return x / sqrtf(sqrtf(1.0f + r * r));
}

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

/* The program's one rate table [P]: a knob byte becomes a fraction added (attack) or
 * taken off (decay, release, LFO delay) every step. Exponential, with a kink at 2.5
 * where the knob gets four times finer. */
static inline float env_rate(float k) {
    int a = (int)(clampf(k, 0.0f, 1.0f) * 254.0f + 0.5f);
    int r = ((a < 64 ? a * 2 : a / 2 + 96) * 176) >> 8;
    return (float)((0x87FF | ((~r & 15) << 11)) >> (r >> 4)) * (1.0f / 65536.0f);
}
/* LFO: half a cycle = a 16-bit count of 48 x knob + 192 per loop [P]: 0.13 to 7.3 Hz */
static inline float lfo_step(float k) { return (48.0f * 254.0f * k + 192.0f) * (1.0f / 65536.0f); }

/* Resonance knob to loop gain: the base current of TR103/TR104 through 2.2M. */
static inline float reso_k(float r) {
    #define RL(x) (0.5f * ((x) + sqrtf((x) * (x) + 0.0004f)))
    return RESO_K * (RL(r - RESO_R0) - RL(-RESO_R0)) / (RL(1.0f - RESO_R0) - RL(-RESO_R0));
    #undef RL
}

/* The VCA transistor: gain for a CV of 0..1, 1 at Level 6. */
static inline float vca_law(float cv) { float x = cv - VCA_VTH; return 0.5f * (x + sqrtf(x * x + VCA_KNEE * VCA_KNEE)); }
static inline float vca_gain(float cv) {
    return (vca_law(cv) - vca_law(0.0f)) * (1.0f / (0.5394f - VCA_VTH));   /* 0.5394 = Level 6 */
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
enum { LFO_SINE, LFO_SQUARE, LFO_RANDOM, LFO_FASTRND };
enum { VCA_ENV, VCA_GATE };
enum { VEL_OFF, VEL_VCF, VEL_VCA, VEL_BOTH };
enum { CHO_OFF, CHO_I, CHO_II };
enum { POLY_6, POLY_UNISON, POLY_MONO };

static const char *RANGE_NAMES[3] = {"16'", "8'", "4'"};
static const char *WV1_NAMES[3]   = {"Pulse", "Square", "Saw"};
static const char *WV2_NAMES[4]   = {"Pulse", "Square", "Saw", "Noise"};
static const char *XM_NAMES[3]    = {"Off", "Sync", "Metal"};
static const char *LFOW_NAMES[4]  = {"Sine", "Square", "Random", "Fast Rnd"};
static const char *VCA_NAMES[2]   = {"ENV", "Gate"};
static const char *POL_NAMES[2]   = {"Pos", "Neg"};
static const char *CHO_NAMES[3]   = {"Off", "I", "II"};
static const char *POLY_NAMES[3]  = {"Poly", "Unison", "Mono"};
static const char *VEL_NAMES[] = {"Off","VCF","VCA","Both"};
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
    float  vel;             /* 0..1, heard only with MODS Velocity on */
    int    gate;            /* key (or HOLD pedal) down */
    uint32_t age;           /* for stealing */

    dco_t  d1, d2;          /* the two DCOs */
    float  detune;          /* unison spread, semitones */

    /* CPU-rate state, refreshed from note-on (note timing isn't quantised) */
    int    tick_n;          /* samples until the next refresh */
    int    half;            /* which half of the CPU loop comes next */
    int    estage;          /* 0=atk 1=dcy 2=sus 3=rel 4=done */
    float  env;
    float  env_d;           /* envelope as the DCOs see it: once per loop */
    float  lfo_h, lfo_raw;  /* LFO after and before the delay fade, held from the last loop */
    float  bend_h;          /* bender held from the last CPU loop */
    float  k_f1, k_f2;      /* DCO frequencies, Hz (counter reload) */
    float  k_oct;           /* VCF CV, octaves above CUT_F0 */
    float  k_w1, k_w2;      /* saw charge time, cycles (DAC offset error) */
    float  a_t;             /* VCF coefficient written to the S/H */
    float  vca_t;           /* VCA CV written to the S/H */

    /* audio-rate state */
    float  a;               /* VCF coefficient (lightly slewed toward a_t; <0 = unset) */
    float  s[4];            /* VCF stage states (TPT integrators) */
    float  vca1, vca2;      /* VCA CV after each of its two RC poles */
    float  dcb_x1, dcb_y1;  /* DC blocker (the time-fixed pulse carries an offset) */

    /* analog component tolerances, fixed per voice (scaled by Drift) */
    float  tol_vcf, tol_vca, tol_saw;

    uint32_t rng;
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
    float trim;             /* patch output trim, dB: evens out the patches after the voice, no knob */
    float drift;            /* 0..1 analog amount */

    int   preset;

    /* performance state */
    float pitch_bend;       /* semitones */
    float mod_wheel;        /* 0..1 */
    uint8_t key_down[128];  /* physical key state (for HOLD + mono memory) */
    int   hold;             /* HOLD pedal (CC64) */
    int   stack[16];        /* Mono/Unison held-note memory, newest last */
    int   nstack;

    /* MODS page: what owners add to a JX-3P */
    int   velocity;         /* VEL_*: off on the original */
    float vel_amt;          /* 0..1: how far a soft note falls; 0.75 = the MKS-30 */
    float cho_speed;        /* 0..1, 0.5 = the original's fixed speed */

    /* the single shared LFO, refreshed every loop */
    float lfo_ph;
    int   lfo_dir, lfo_wrap;
    float lfo_dly;          /* LFO Delay ramp 0..1; restarts when a key goes down with none held */
    float lfo_rnd;          /* sample & hold value for Random */
    float lfo_val;
    int   lfo_tick;

    /* DCO-1 and DCO-2 each run from their own ~6 MHz master oscillator (mTR10 /
     * mTR11): all voices share each clock's pitch, and the two drift apart */
    float clk_drift[2], clk_target[2];
    int   clk_timer;

    float hp_z;             /* the one HPF, after the voice mixer */

    /* 10 ms-smoothed copies of the continuous panel knobs */
    struct {
        float cutoff, resonance, env_mod, lfo_mod, key_follow, hp_g;
        float src_mix, vca_level, volume, sustain;
        float lfo_pitch, env_pitch, tune2, fine2, master_tune;
        float vel_amt;
        float gain, cho_dry, cho_wet, cho_c[2], cho_a[2];   /* key assign and chorus switches */
    } sm;
    float mix_g1, mix_g2;       /* DCO-1 / DCO-2 gains through TR106 / TR105 */
    int   sm_ready;             /* 0 until the first block snaps sm to the knobs */

    /* BBD chorus: shared pre-filter, two MN3009 channels swept in anti-phase */
    float cho_buf[CHORUS_MAXDL];
    int   cho_w;
    float cho_ph;
    float cho_lp;           /* R102/C104 input pole in front of each MN3009 */
    biquad_t cho_pre[2];
    biquad_t cho_post[2][2];

    uint32_t grng;
    int      idle_n;        /* samples since the last active voice */
} synth_t;

/* ── defaults ───────────────────────────────────────────────────────────── */

static void apply_preset(synth_t *s, int idx);
static int parse_preset(const char *val);

/* Globals, then the voice itself = the Init preset (so a new instance, the
 * Init trigger and the "Init" preset are the same sound). */
static void set_defaults(synth_t *s) {
    s->octave = 2; /* 0 */
    s->master_tune = 0.0f; s->bend_range = 2;
    s->volume = 0.85f; s->drift = 0.3f;
    s->pitch_bend = 0.0f; s->mod_wheel = 0.0f;
    s->velocity = VEL_OFF; s->vel_amt = 0.75f; s->cho_speed = 0.5f;
    apply_preset(s, parse_preset("Init"));
}

/* ── lifecycle ──────────────────────────────────────────────────────────── */

static void *create_instance(const char *module_dir, const char *json_defaults) {
    (void)module_dir; (void)json_defaults;
    synth_t *s = calloc(1, sizeof(synth_t));
    if (!s) return NULL;
    s->grng = 0x1234567u ^ (uint32_t)(uintptr_t)s;
    for (int i = 0; i < N_VOICES; i++) {
        voice_t *v = &s->v[i];
        v->rng = 0x9e3779b9u * (i + 1) ^ (uint32_t)(uintptr_t)s;
        v->tol_vcf = xf(&v->rng);
        v->tol_vca = xf(&v->rng);
        v->tol_saw = xf(&v->rng);
        v->a = -1.0f;
    }
    set_defaults(s);

    /* Chorus filters from the service-notes part values. Each is two unity-gain
     * Sallen-Key stages (22k/22k): 820p+680p -> 9.69 kHz Q 0.55, and
     * 1800p+270p -> 10.38 kHz Q 1.29, i.e. a 4th-order Butterworth at ~10 kHz.
     * Same values before the BBDs (TR2/TR1) and after each one (TR105/106). */
    biquad_lp(&s->cho_pre[0], 9690.0f, 0.549f);
    biquad_lp(&s->cho_pre[1], 10380.0f, 1.29f);
    for (int c = 0; c < 2; c++) {
        biquad_lp(&s->cho_post[c][0], 9690.0f, 0.549f);
        biquad_lp(&s->cho_post[c][1], 10380.0f, 1.29f);
    }
    s->lfo_tick = 0;
    return s;
}

static void destroy_instance(void *instance) { free(instance); }

/* ── voice alloc ────────────────────────────────────────────────────────── */

static void voice_on(synth_t *s, voice_t *v, int note, float vel, float det) {
    /* The JX DCO counters free-run, so a note starts at whatever phase they are
     * in. Give a voice starting from silence a random phase: without this, voices
     * struck together (chords, and above all Unison) start in phase and sum into
     * one coherent spike. Sounding voices keep their phase (no click). */
    if (!v->active || v->vca2 < 0.001f) {
        dco_t *ds[2] = {&v->d1, &v->d2};
        for (int k = 0; k < 2; k++) {
            float ph = 0.5f + 0.5f * xf(&v->rng);
            ds[k]->c = ds[k]->r = ph;
            ds[k]->y1 = ds[k]->y2 = ds[k]->carry = 0.0f;
        }
        v->a = -1.0f;                      /* VCF coefficient: take the first S/H value */
    }
    v->active = 1; v->gate = 1; v->note = note; v->vel = vel;
    v->detune = det;
    v->estage = 0;                         /* attack from the current level */
    v->tick_n = 0; v->half = 0;            /* refresh the CVs on the next sample */
    v->age = ++s->age_counter;
}

static void voice_release(voice_t *v) {
    v->gate = 0;
    if (v->estage < 3) v->estage = 3;
}

static void release_all(synth_t *s) {
    for (int i = 0; i < N_VOICES; i++) if (s->v[i].active) voice_release(&s->v[i]);
}

/* ── Mono / Unison: last-note priority with memory ──────────────────────── */

static void stack_remove(synth_t *s, int note) {
    int j = 0;
    for (int i = 0; i < s->nstack; i++) if (s->stack[i] != note) s->stack[j++] = s->stack[i];
    s->nstack = j;
}

static void stack_push(synth_t *s, int note) {
    stack_remove(s, note);
    if (s->nstack == 16) { memmove(s->stack, s->stack + 1, 15 * sizeof(int)); s->nstack = 15; }
    s->stack[s->nstack++] = note;
}

/* Play `note` on the mono voice (or all six for Unison). retrig = 0 returns to a
 * still-held note without restarting the envelope. */
static void mono_play(synth_t *s, int note, int retrig, float vel) {
    int n = (s->poly == POLY_UNISON) ? N_VOICES : 1;
    for (int i = 0; i < n; i++) {
        voice_t *v = &s->v[i];
        float det = (s->poly == POLY_UNISON) ? (i - (N_VOICES - 1) * 0.5f) * 0.12f : 0.0f;
        if (retrig || !v->active || !v->gate) voice_on(s, v, note, vel, det);
        else { v->note = note; v->tick_n = 0; }
    }
}

/* Changing the voice mode: release everything and forget held notes. */
static void set_poly(synth_t *s, int poly) {
    if (s->poly == poly) return;
    release_all(s);
    s->nstack = 0;
    s->poly = poly;
}

static void note_on(synth_t *s, int note, float vel) {
    int held = 0;
    for (int i = 0; i < 128; i++) held |= s->key_down[i];
    if (!held) s->lfo_dly = 0.0f;
    s->key_down[note] = 1;
    if (s->poly != POLY_6) {
        stack_push(s, note);
        mono_play(s, note, 1, vel);
        return;
    }
    /* POLY_6 allocation, in priority order:
     *  1. a voice already holding this note  -> retrigger it (so a duplicate
     *     note-on, e.g. from two MIDI sources, can't consume two voices),
     *  2. a free voice,
     *  3. the quietest RELEASED voice (gate up — a fading tail, never a held
     *     note; an oldest-first rule cut held notes while tails kept their
     *     slots, which felt like 3-voice polyphony),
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
            if (!s->v[i].gate && s->v[i].vca2 < quietest) { quietest = s->v[i].vca2; idx = i; }
    }
    if (idx < 0) {
        uint32_t best = 0xffffffffu;
        for (int i = 0; i < N_VOICES; i++)
            if (s->v[i].age < best) { best = s->v[i].age; idx = i; }
    }
    voice_on(s, &s->v[idx], note, vel, 0.0f);
}

static void note_off(synth_t *s, int note) {
    s->key_down[note] = 0;
    if (s->hold) return;                   /* HOLD keeps it sounding until pedal-up */
    if (s->poly != POLY_6) {
        int was_top = s->nstack > 0 && s->stack[s->nstack - 1] == note;
        stack_remove(s, note);
        if (was_top) {
            if (s->nstack > 0) mono_play(s, s->stack[s->nstack - 1], 0, 1.0f);
            else release_all(s);
        }
        return;
    }
    for (int i = 0; i < N_VOICES; i++)
        if (s->v[i].active && s->v[i].gate && s->v[i].note == note) voice_release(&s->v[i]);
}

/* HOLD pedal up: release whatever is no longer physically held. */
static void hold_up(synth_t *s) {
    s->hold = 0;
    if (s->poly != POLY_6) {
        int j = 0;
        for (int i = 0; i < s->nstack; i++)
            if (s->key_down[s->stack[i]]) s->stack[j++] = s->stack[i];
        s->nstack = j;
        if (s->nstack == 0) release_all(s);
        else if (s->v[0].note != s->stack[s->nstack - 1]) mono_play(s, s->stack[s->nstack - 1], 0, 1.0f);
        return;
    }
    for (int i = 0; i < N_VOICES; i++)
        if (s->v[i].active && s->v[i].gate && !s->key_down[s->v[i].note]) voice_release(&s->v[i]);
}

/* ── MIDI ───────────────────────────────────────────────────────────────── */

static void on_midi(void *instance, const uint8_t *msg, int len, int source) {
    synth_t *s = (synth_t *)instance;
    if (len < 2) return;
    uint8_t st = msg[0] & 0xF0, d1 = msg[1] & 0x7F, d2 = (len > 2) ? (msg[2] & 0x7F) : 0;

    /* raw_midi lets the wheels through, and the Move's knob touches (internal notes 0-9) */
    if (source == 0 && d1 < 10 && (st == 0x90 || st == 0x80)) return;

    if (st == 0x90 && d2 > 0)           note_on(s, d1, d2 / 127.0f);
    else if (st == 0x80 || (st == 0x90 && d2 == 0)) note_off(s, d1);
    else if (st == 0xE0) {
        int bend = (d2 << 7) | d1;
        s->pitch_bend = (bend - 8192) / 8192.0f * (float)s->bend_range;
    } else if (st == 0xB0 && d1 == 1)   s->mod_wheel = d2 / 127.0f;
    else if (st == 0xB0 && d1 == 64) {  /* HOLD pedal (the JX-3P has a HOLD jack) */
        if (d2 >= 64) s->hold = 1;
        else if (s->hold) hold_up(s);
    } else if (st == 0xB0 && (d1 == 120 || d1 == 123)) {
        memset(s->key_down, 0, sizeof s->key_down);
        s->hold = 0; s->nstack = 0;
        release_all(s);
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
 * Both ramp shapes are one law: v = -1 + 2*clamp((r-h)/w, 0, 1), with w = 1 for the
 * saw, w = f*JX_PULSE_T for the pulse, and h = f*JX_HOLD_T, the reset dwell.
 *
 * Band-limiting is exact-event: every discontinuity (counter wrap, rectangular
 * edge, sync/metal reset) gets a step residual and every slope corner (pulse ramp
 * hitting the rail, ramp restart) a ramp residual, placed at its true sub-sample
 * time. The residuals come from a cubic B-spline kernel (4-point BLEP/BLAMP), so
 * each event touches the two samples before and after it; output is delayed two
 * samples to make room. */

enum { SH_RAMP, SH_SQUARE };

static inline float dco_naive(const dco_t *d, int shape, float w, float h) {
    if (shape == SH_SQUARE) return d->c < 0.5f ? -1.0f : 1.0f;
    float x = (d->r - h) / w;
    return x <= 0.0f ? -1.0f : x < 1.0f ? -1.0f + 2.0f * x : 1.0f;
}

/* ramp slope in output units per sample */
static inline float dco_slope(const dco_t *d, int shape, float w, float h, float dt) {
    if (shape == SH_SQUARE) return 0.0f;
    return (d->r >= h && d->r < h + w) ? 2.0f * dt / w : 0.0f;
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
static inline void dco_reset(dco_t *d, int shape, float w, float h, float dt, int reset_counter,
                             float f, float *acc) {
    float v0 = dco_naive(d, shape, w, h), m0 = dco_slope(d, shape, w, h, dt);
    if (reset_counter) d->c = 0.0f;
    d->r = 0.0f;
    blep_step(acc, dco_naive(d, shape, w, h) - v0, f);
    blep_kink(acc, dco_slope(d, shape, w, h, dt) - m0, f);
}

/* Advance len samples starting t0 into the current sample, correcting every
 * discontinuity crossed: counter wrap (falling edge -> integrator reset), the
 * rectangular's rising edge at c = 0.5, the end of the reset dwell, and the ramp
 * reaching the rail. */
static void dco_advance(dco_t *d, float dt, float len, float t0, int shape, float w, float h,
                        float *acc) {
    float t = 0.0f;
    for (int guard = 0; guard < 8; guard++) {
        float tn = (1.0f - d->c) / dt, te = 1e9f, tk = 1e9f;
        int ev = 0;
        if (shape == SH_SQUARE && d->c < 0.5f)          te = (0.5f - d->c) / dt;
        float corner = d->r < h ? h : h + w;            /* the ramp's next slope corner */
        if (shape == SH_RAMP && d->r < corner)          tk = (corner - d->r) / dt;
        if (te < tn) { tn = te; ev = 1; }
        if (tk < tn) { tn = tk; ev = 2; }
        if (tn > len - t) { d->c += dt * (len - t); d->r += dt * (len - t); return; }
        float m0 = dco_slope(d, shape, w, h, dt);
        d->c += dt * tn; d->r += dt * tn; t += tn;
        float f = clampf(1.0f - (t0 + t), 0.0f, 1.0f);
        if (ev == 0) {
            d->c = 1.0f;                       /* exact, for the "before" value */
            dco_reset(d, shape, w, h, dt, 1, f, acc);
        } else if (ev == 1) {
            d->c = 0.5f;
            blep_step(acc, 2.0f, f);
        } else {
            d->r = corner;
            blep_kink(acc, dco_slope(d, shape, w, h, dt) - m0, f);
        }
    }
}

/* One output sample (two samples late). ext_t in [0,1] is the time of an
 * external reset (DCO-1's falling edge) or <0 for none; reset_counter selects
 * SYNC (counter + integrator) versus METAL (integrator only). */
static inline float dco_tick(dco_t *d, float dt, int shape, float w, float h,
                             float ext_t, int reset_counter) {
    float acc[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    if (ext_t >= 0.0f) {
        dco_advance(d, dt, ext_t, 0.0f, shape, w, h, acc);
        dco_reset(d, shape, w, h, dt, reset_counter, 1.0f - ext_t, acc);
        dco_advance(d, dt, 1.0f - ext_t, ext_t, shape, w, h, acc);
    } else {
        dco_advance(d, dt, 1.0f, 0.0f, shape, w, h, acc);
    }
    float out = d->y2 + acc[0];
    d->y2 = d->y1 + acc[1];
    d->y1 = dco_naive(d, shape, w, h) + d->carry + acc[2];
    d->carry = acc[3];
    return out;
}

/* ── DSP: IR3109 VCF ────────────────────────────────────────────────────────
 * Service notes + main-board schematic: four OTA integrators in IC102 (IR3109),
 * 330 pF each, fed through 68k/560 dividers so the stages run near-linear. The
 * output (pin 15) is fed back through TR103/TR104, two transistors back to back used
 * as a voltage-controlled resistor (RESO CV), into the IC103 input summer. There is no passband
 * compensation, so the bass thins as resonance rises, as on other Roland OTA
 * filters.
 *
 * Model: four TPT one-pole stages with the feedback solved implicitly (zero-delay),
 * so cutoff and resonance stay true across the whole range (a one-sample feedback
 * delay detunes the peak and pushes the loop unstable at high cutoffs), with the
 * transistor pair's saturation in the feedback path limiting resonance and
 * self-oscillation. */
static inline float vcf_coef(float cutoff_hz) {
    float fc = clampf(cutoff_hz, 10.0f, SAMPLE_RATE * 0.45f);
    float g = tanf(PI_F * fc / SAMPLE_RATE);           /* bilinear prewarp */
    return g / (1.0f + g);
}

static inline float vcf(voice_t *v, float x, float k) {
    float a = v->a, b = 1.0f - a, a2 = a * a, a4 = a2 * a2;
    /* linear zero-delay solve for the output, given the stage states */
    float S  = b * (a2 * a * v->s[0] + a2 * v->s[1] + a * v->s[2] + v->s[3]);
    float y4 = (a4 * x + S) / (1.0f + k * a4);
    /* the feedback pair saturates: one Newton step on y = a4 (x - k sat(y)) + S,
     * and the feedback read off the same tangent */
    float fb = 0.0f;
    if (k > 0.0f) {
        float t = ftanh(y4 * (1.0f / FB_SAT)), m = k * (1.0f - t * t);
        float F = y4 - a4 * (x - k * FB_SAT * t) - S;
        fb = k * FB_SAT * t - m * F / (1.0f + a4 * m);
    }
    float u = x - fb;
    /* The four OTAs stay linear: 68k/560R leaves them +-8 mV for a full saw, 0.16 of 2 Vt.
     * Their saturation was modelled and measured 41 to 85 dB under the note: left out. */
    for (int i = 0; i < 4; i++) {
        float d = (u - v->s[i]) * a;
        float y = d + v->s[i];
        v->s[i] = y + d;
        u = y;
    }
    return u;
}

/* ── render ─────────────────────────────────────────────────────────────── */

/* Drift: the two master oscillators wander slowly and independently. */
static void drift_update(synth_t *s, int frames) {
    s->clk_timer -= frames;
    if (s->clk_timer <= 0) {
        s->clk_timer = (int)(SAMPLE_RATE * (2.0f + 2.0f * (0.5f + 0.5f * xf(&s->grng))));
        s->clk_target[0] = xf(&s->grng);
        s->clk_target[1] = xf(&s->grng);
    }
    const float c = 1.0f - expf(-(float)frames / (SAMPLE_RATE * 4.0f));   /* ~4 s glide */
    s->clk_drift[0] += c * (s->clk_target[0] - s->clk_drift[0]);
    s->clk_drift[1] += c * (s->clk_target[1] - s->clk_drift[1]);
}

static void render_block(void *instance, int16_t *out_lr, int frames) {
    synth_t *s = (synth_t *)instance;

    drift_update(s, frames);               /* the master clocks wander even in silence */

    /* Idle: once no voice has sounded for longer than every tail, skip all DSP
     * (an empty slot then costs almost nothing). */
    int any = 0;
    for (int i = 0; i < N_VOICES; i++) any |= s->v[i].active;
    if (!any) {
        if (s->idle_n > IDLE_SAMPLES) { memset(out_lr, 0, sizeof(int16_t) * 2 * frames); return; }
        s->idle_n += frames;
    } else {
        if (s->idle_n > IDLE_SAMPLES) s->sm_ready = 0;   /* asleep, the smoothers stood still: start at the knobs */
        s->idle_n = 0;
    }

    const float trim_g = powf(10.0f, s->trim * 0.05f);
    /* per-block constants for the CPU loop */
    const float ka = env_rate(s->attack), kd = env_rate(s->decay), kr = env_rate(s->release);
    const float lfo_inc = lfo_step(s->lfo_rate), dly_inc = env_rate(s->lfo_delay);
    const float oct = (s->octave - 2) * 12.0f;
    const float drift_st = s->drift * 0.06f;                               /* ≤ ±6 cents */
    /* Mono can't stack, so it is lifted to sit with played chords; Unison stacks
     * six voices on one note, so it is pulled down. */
    const float mode_gain = (s->poly == POLY_MONO) ? 1.6f : (s->poly == POLY_UNISON) ? 0.85f : 1.0f;
    const float gain_k = OUT_GAIN * mode_gain;
    /* Chorus sweep. Each MN3101 clock is a ramp that a constant current charges up to
     * the sweep voltage (TR101-104), so its PERIOD, hence the BBD delay, is linear in
     * the triangle: a VCO of 40-200 kHz (service notes) = 256 periods of delay. Solved
     * from the left/right ratio of two machines [M]: 3.33 +- 1.87 ms and 3.10 +- 1.80 ms
     * in opposition, 0.474 and 0.490 Hz. Mode II is the approved extra, not on the
     * hardware: faster and deeper. */
    const int   cho2 = (s->chorus == CHO_II);
    const float cho_rate = (cho2 ? 0.90f : 0.482f) * exp2f(8.0f * (s->cho_speed - 0.5f));   /* Hz; MODS Speed 5 = as built */
    const float cho_c[2] = {(cho2 ? 5.10f : 3.33f) * 0.001f * SAMPLE_RATE, (cho2 ? 4.90f : 3.10f) * 0.001f * SAMPLE_RATE};
    const float cho_a[2] = {(cho2 ? 3.40f : 1.87f) * 0.001f * SAMPLE_RATE, (cho2 ? 3.30f : 1.80f) * 0.001f * SAMPLE_RATE};
    /* the wet sits 1.4x above the dry [M, both machines]; dry alone without chorus */
    const float cho_dry = (s->chorus != CHO_OFF) ? 0.55f : 1.0f, cho_wet = (s->chorus != CHO_OFF) ? 0.77f : 0.0f;
    /* knob targets for the smoothers */
    const float hp_g_t = 1.0f - expf(-TWO_PI * fmaxf(HPF_MIN, HPF_HZ * s->hpf - HPF_OFFS) / SAMPLE_RATE);
    if (!s->sm_ready) {                    /* first block: start AT the knobs, no glide */
        s->sm.cutoff = s->cutoff; s->sm.resonance = s->resonance; s->sm.env_mod = s->env_mod;
        s->sm.lfo_mod = s->lfo_mod; s->sm.key_follow = s->key_follow; s->sm.hp_g = hp_g_t;
        s->sm.src_mix = s->src_mix; s->sm.vca_level = s->vca_level; s->sm.volume = s->volume * trim_g;
        s->sm.sustain = s->sustain; s->sm.lfo_pitch = s->lfo_pitch; s->sm.env_pitch = s->env_pitch;
        s->sm.tune2 = s->tune2; s->sm.fine2 = s->fine2; s->sm.master_tune = s->master_tune;
        s->sm.vel_amt = s->vel_amt; s->sm.gain = gain_k; s->sm.cho_dry = cho_dry; s->sm.cho_wet = cho_wet;
        for (int c = 0; c < 2; c++) { s->sm.cho_c[c] = cho_c[c]; s->sm.cho_a[c] = cho_a[c]; }
        s->sm_ready = 1;
    }

    for (int n = 0; n < frames; n++) {
        /* ---- 10 ms knob smoothing ---- */
#define SMOOTH(f, t) s->sm.f += SM_COEF * ((t) - s->sm.f)
        SMOOTH(cutoff, s->cutoff);     SMOOTH(resonance, s->resonance); SMOOTH(env_mod, s->env_mod);
        SMOOTH(lfo_mod, s->lfo_mod);   SMOOTH(key_follow, s->key_follow); SMOOTH(hp_g, hp_g_t);
        SMOOTH(src_mix, s->src_mix);   SMOOTH(vca_level, s->vca_level);  SMOOTH(volume, s->volume * trim_g);
        SMOOTH(sustain, s->sustain);   SMOOTH(lfo_pitch, s->lfo_pitch);  SMOOTH(env_pitch, s->env_pitch);
        SMOOTH(tune2, s->tune2);       SMOOTH(fine2, s->fine2);          SMOOTH(master_tune, s->master_tune);
        SMOOTH(vel_amt, s->vel_amt);   SMOOTH(gain, gain_k);          SMOOTH(cho_dry, cho_dry);        SMOOTH(cho_wet, cho_wet);
#undef SMOOTH
        for (int c = 0; c < 2; c++) {                                      /* 50 ms: these move the delay */
            s->sm.cho_c[c] += 0.2f * SM_COEF * (cho_c[c] - s->sm.cho_c[c]);
            s->sm.cho_a[c] += 0.2f * SM_COEF * (cho_a[c] - s->sm.cho_a[c]);
        }
        const float sus = s->sm.sustain;
        const float k = reso_k(s->sm.resonance);                          /* self-osc above 4 */

        /* Source Mix: BAL1/BAL2 bias TR106/TR105 as variable resistors from each DCO's 56R
         * divider into the shared 1k (R129). The program sends the knob upside down [P], so
         * BAL1 = 9.4 V x (1 - mix) is DCO-1 and BAL2 = 8.33 - BAL1 is DCO-2 [S], both
         * zener-clamped at 5.1 V: DCO-1 alone up to 1, both in between, DCO-2 alone past 9. */
        if ((n & (KNOB_TICK - 1)) == 0) {
            float b1 = 9.4f * (1.0f - KNOB_DAC * s->sm.src_mix), b2 = 8.33f - b1, g[2];
            for (int j = 0; j < 2; j++) {
                float ib = clampf((fminf(j ? b2 : b1, 5.1f) - 0.6f) * (1.0f / 4.5f), 0.0f, 1.0f);
                g[j] = ib / (120.0f + 56.0f * ib);              /* siemens */
            }
            float d = 1.0f / ((g[0] + g[1] + 0.001f) * 0.85f);  /* 0.85 = one DCO alone */
            s->mix_g1 = g[0] * d; s->mix_g2 = g[1] * d;
        }

        /* ---- the shared LFO, moved once per CPU loop [P] ---- a triangle whose halves are
         * whole numbers of loops; Random draws at each half, position "D" every loop */
        if (--s->lfo_tick <= 0) {
            s->lfo_tick = LOOP_TICK;
            if (s->lfo_wrap) { s->lfo_wrap = 0; s->lfo_ph = 0.0f; s->lfo_dir ^= 1; s->lfo_rnd = xf(&s->grng); }
            switch (s->lfo_wave) {
                case LFO_SQUARE:  s->lfo_val = s->lfo_dir ? -1.0f : 1.0f; break;
                case LFO_RANDOM:  s->lfo_val = s->lfo_rnd; break;
                case LFO_FASTRND: s->lfo_val = xf(&s->grng); break;
                default:          s->lfo_val = (s->lfo_dir ? -1.0f : 1.0f) * (2.0f * s->lfo_ph - 1.0f);
            }
            s->lfo_ph += lfo_inc;
            if (s->lfo_ph >= 1.0f) s->lfo_wrap = 1;
            s->lfo_dly = fminf(1.0f, s->lfo_dly + dly_inc);
        }
        /* LFO Delay: nothing for the first quarter of the ramp, then a straight fade [P] */
        const float lfo_fade = fmaxf(0.0f, s->lfo_dly - 0.25f) * (1.0f / 0.75f);

        float mix = 0.0f;
        for (int i = 0; i < N_VOICES; i++) {
            voice_t *v = &s->v[i];
            if (!v->active) continue;

            /* ---- CPU loop [P]: the envelope moves twice per loop, LFO and bender once ---- */
            int knob_now = (n & (KNOB_TICK - 1)) == 0;
            if (--v->tick_n <= 0) {
                v->tick_n = v->half ? LOOP_TICK - HALF_TICK : HALF_TICK;

                switch (v->estage) {
                    case 0: v->env += ka;                               /* straight attack */
                            if (v->env >= 0.992f) { v->env = 1.0f; v->estage = 1; } break;
                    case 1: v->env -= (v->env - sus) * kd;              /* exponential decay */
                            if (v->env < sus + 0.004f) { v->env = sus; v->estage = 2; } break;
                    case 2: v->env = sus; break;
                    case 3: v->env -= v->env * kr;                      /* exponential release */
                            if (v->env < 0.004f) { v->env = 0.0f; v->estage = 4; } break;
                    default: v->env = 0.0f; break;
                }
                if (!v->half) { v->lfo_raw = s->lfo_val; v->lfo_h = s->lfo_val * lfo_fade; v->bend_h = s->pitch_bend; v->env_d = v->env; }
                v->half ^= 1;
                knob_now = 1;
            }

            /* ---- knob tick: smoothed panel knobs + the held CPU-loop sources ---- */
            if (knob_now) {
                const float env = v->env, lfo = v->lfo_h;
                /* DCO CV = KCV + LFO + ADSR + BENDER (+ each bank's master clock) */
                float base = v->note + v->bend_h + s->sm.master_tune * 0.01f + oct + v->detune;
                /* The mod wheel is the rack version's (MKS-30): it brings in the LFO on both
                 * DCOs whatever the switches say, without the delay, up to half of what
                 * LFO Depth can do. */
                float wheel = s->mod_wheel * 0.5f * LFO_DCO_ST * v->lfo_raw, own = s->sm.lfo_pitch * LFO_DCO_ST * lfo;
                float pit_lfo1 = (s->fm_lfo1 && fabsf(own) > fabsf(wheel)) ? own : wheel;
                float pit_lfo2 = (s->fm_lfo2 && fabsf(own) > fabsf(wheel)) ? own : wheel;
                float pit_env = s->sm.env_pitch * ENV_DCO_ST * (s->pitch_pol ? 1.0f - v->env_d : v->env_d);
                float n1 = base + RANGE_OCT[s->range1] + s->clk_drift[0] * drift_st
                         + pit_lfo1 + (s->fm_env1 ? pit_env : 0.0f);
                float n2 = base + RANGE_OCT[s->range2] + s->sm.tune2 + s->sm.fine2 * 0.01f
                         + s->clk_drift[1] * drift_st
                         + pit_lfo2 + (s->fm_env2 ? pit_env : 0.0f);
                const float fmax = SAMPLE_RATE * 0.45f;
                v->k_f1 = clampf(note_to_freq(n1), 1.0f, fmax);
                v->k_f2 = clampf(note_to_freq(n2), 1.0f, fmax);
                /* The saw's charge current is a DAC voltage of a few mV per 10 Hz, so
                 * each voice's DAC offset makes its low saws fall short of the rail, or
                 * clip on it (service notes, D/A Offset). Scaled by Drift. */
                float wt = v->tol_saw * s->drift * 13.0f;
                v->k_w1 = clampf(1.0f - wt / v->k_f1, 0.7f, 1.3f);
                v->k_w2 = clampf(1.0f + wt / v->k_f2, 0.7f, 1.3f);

                /* Velocity, off on the original. A full hit is the patch as programmed, a soft
                 * one falls by Amount: 7.5 is the MKS-30's scaling, a quarter to all. */
                float vel = 1.0f - s->sm.vel_amt * (1.0f - v->vel);
                float vf = (s->velocity & VEL_VCF) ? vel : 1.0f, va = (s->velocity & VEL_VCA) ? vel : 1.0f;
                float dac = clampf(s->sm.cutoff * KNOB_DAC + s->sm.lfo_mod * LFO_VCF_DAC * lfo, 0.0f, 1.0f);
                dac = fminf(1.0f, dac + s->sm.key_follow * KNOB_DAC * fmaxf(0.0f, v->note + oct - KCV_REF) * (2.0f / 256.0f));
                dac = fminf(1.0f, dac + s->sm.env_mod * KNOB_DAC * vf * (s->env_pol ? 1.0f - env : env));
                float oct_cv = dac * DAC_OCT + v->tol_vcf * s->drift * 0.12f;
                v->k_oct = oct_cv;
                /* VCA CV = ADSR (or the key gate in Gate mode) x Level */
                v->vca_t = ((s->vca_mode == VCA_GATE) ? (v->gate ? 1.0f : 0.0f) : env) * s->sm.vca_level * va * 0.899f;
                v->a_t = vcf_coef(CUT_F0 * exp2f(oct_cv));
                if (v->a < 0.0f) v->a = v->a_t;
            }

            float f1 = v->k_f1, f2 = v->k_f2;
            float dt1 = f1 / SAMPLE_RATE, dt2 = f2 / SAMPLE_RATE;

            /* ---- DCO-1 ---- */
            int   sh1 = (s->wave1 == WV1_SQUARE) ? SH_SQUARE : SH_RAMP;
            float w1  = (s->wave1 == WV1_PULSE) ? f1 * JX_PULSE_T : v->k_w1;
            float t1  = (1.0f - v->d1.c) / dt1;     /* DCO-1 falling edge this sample? */
            float o1  = dco_tick(&v->d1, dt1, sh1, w1, f1 * JX_HOLD_T, -1.0f, 0);
            if (sh1 == SH_SQUARE) o1 *= SQ_LEVEL;

            /* ---- DCO-2 ----
             * SYNC:  DCO-1's falling edge resets DCO-2's counter AND integrator.
             * METAL: DCO-2's counter runs free; its integrator is reset by the
             *        falling edges of BOTH rectangulars, and the rectangular path
             *        is gated off, so DCO-2 always speaks through the integrator
             *        (Square plays the saw ramp) -> inharmonic, ring-mod-like. */
            float o2;
            if (s->wave2 == WV2_NOISE) {
                o2 = NOISE_LEVEL * xf(&v->rng);
            } else {
                int metal = (s->xmod == XM_METAL);
                int sh2 = (s->wave2 == WV2_SQUARE && !metal) ? SH_SQUARE : SH_RAMP;
                float w2 = (s->wave2 == WV2_PULSE) ? f2 * JX_PULSE_T : v->k_w2;
                float ext = (s->xmod != XM_OFF && t1 <= 1.0f) ? t1 : -1.0f;
                o2 = dco_tick(&v->d2, dt2, sh2, w2, f2 * JX_HOLD_T, ext, !metal);
                if (sh2 == SH_SQUARE) o2 *= SQ_LEVEL;
            }

            /* BAL (source mix) */
            float src = o1 * s->mix_g1 + o2 * s->mix_g2;
            /* DC blocker (removes pulse/noise offsets; keeps the DAC AC-coupled) */
            float dcb = src - v->dcb_x1 + 0.9995f * v->dcb_y1;
            v->dcb_x1 = src; v->dcb_y1 = dcb; src = dcb;

            /* ---- VCF (its CV through C104, so the steps are rounded) ---- */
            v->a += VCF_CV_COEF * (v->a_t - v->a);
            float filt = vca_curve(vcf(v, src, k));

            /* ---- VCA: CV through its two 2.2 ms RC poles ---- */
            v->vca1 += VCA_RC_COEF * (v->vca_t - v->vca1);
            v->vca2 += VCA_RC_COEF * (v->vca1 - v->vca2);
            /* VCA Level sets each voice's VCA gain; past ~6 the stage runs out of
             * headroom and bends ("setting this VCA level too high may cause sound
             * distortion", owner's manual Note 5). 1.0 here = a full-scale voice at 6. */
            float u = filt * vca_gain(v->vca2) * (1.0f + v->tol_vca * s->drift * 0.06f);
            mix += vca_drive(u);

            /* voice done once its envelope (or gate) has closed and the VCA settled */
            int closed = (s->vca_mode == VCA_GATE) ? !v->gate : (v->estage == 4);
            if (closed && v->vca1 < 1e-5f && v->vca2 < 1e-5f) {
                v->active = 0; v->vca1 = v->vca2 = 0.0f;
            }
        }

        mix *= s->sm.gain;

        /* ---- the one HPF, on the mixed voices (first order) ---- */
        s->hp_z += s->sm.hp_g * (mix - s->hp_z);
        if (fabsf(s->hp_z) < 1e-20f) s->hp_z = 0.0f;           /* denormal guard */
        mix -= s->hp_z;

        /* ---- BBD chorus (service notes, main board) ----
         * Shared 4-pole pre-filter -> two MN3009 BBDs (CHANNEL 1 / 2), whose
         * MN3101 clocks are swept by one triangle LFO (IC2) and its inverse
         * (IC1): the two delays move in anti-phase. Each BBD has its own 4-pole
         * post-filter. Channel 1 -> left, channel 2 -> right, each added to the
         * dry signal. The BBD path always runs, so switching it on doesn't click. */
        float x = biquad(&s->cho_pre[1], biquad(&s->cho_pre[0], mix));
        s->cho_lp += 0.6416f * (x - s->cho_lp);    /* 10k / 2.2n = 7.2 kHz (same on both channels) */
        if (fabsf(s->cho_lp) < 1e-20f) s->cho_lp = 0.0f;
        s->cho_buf[s->cho_w] = bbd_clip(s->cho_lp)
                             + 0.00008f * xf(&s->grng);         /* MN3009 noise floor */

        s->cho_ph += cho_rate / SAMPLE_RATE;
        if (s->cho_ph >= 1.0f) s->cho_ph -= 1.0f;
        float tri = 2.0f * fabsf(2.0f * s->cho_ph - 1.0f) - 1.0f;          /* -1..1 */

        float wet[2];
        for (int c = 0; c < 2; c++) {
            float rp = (float)s->cho_w - (s->sm.cho_c[c] + s->sm.cho_a[c] * (c ? -tri : tri));
            if (rp < 0.0f) rp += CHORUS_MAXDL;
            int ip = (int)rp; float fp = rp - ip;
            /* 4-point Lagrange: a linear tap would dull the treble as it sweeps */
            float p0 = s->cho_buf[(ip - 1) & (CHORUS_MAXDL - 1)], p1 = s->cho_buf[ip & (CHORUS_MAXDL - 1)];
            float p2 = s->cho_buf[(ip + 1) & (CHORUS_MAXDL - 1)], p3 = s->cho_buf[(ip + 2) & (CHORUS_MAXDL - 1)];
            float m = fp - 1.0f, q = fp - 2.0f, r = fp + 1.0f;
            float tap = -fp * m * q * (1.0f / 6.0f) * p0 + r * m * q * 0.5f * p1
                      - r * fp * q * 0.5f * p2 + r * fp * m * (1.0f / 6.0f) * p3;
            wet[c] = biquad(&s->cho_post[c][1], biquad(&s->cho_post[c][0], tap));
        }
        s->cho_w = (s->cho_w + 1) & (CHORUS_MAXDL - 1);

        float l = mix, r = mix;
        /* Output mixer IC8: dry via R19/R22 47k, BBD via R21/R23 39k. With the MN3009's
         * own gain the wet sits 1.4x above the dry [M, both machines]. */
        l = mix * s->sm.cho_dry + wet[0] * s->sm.cho_wet;
        r = mix * s->sm.cho_dry + wet[1] * s->sm.cho_wet;

        /* output stage: transparent soft limiter + hard-clamp guard */
        l = l * s->sm.volume; r = r * s->sm.volume;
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
    float trim;             /* dB, measured by tests/level.py: tape VCA Levels stay as they are */
} preset_t;

static const preset_t PRESETS[] = {
/*  name             r1  w1  r2  w2  xm        tune fine  mix   lfoP envP pp fl1 fe1 fl2 fe2  hpf  cut  res  lfoM envM kf   ep vca      A    D    S    R    lw         lrate ldel lvl   cho     poly */
 /* ── JX-3P preset banks A1-B16: Roland's own settings, read from the instrument's program
  *    (21 bytes a patch, 0-254 pot positions) and identical to the factory data cassette
  *    that fills C1-D16. Tune + Fine are folded into semitones + cents. Never retune
  *    these: if one sounds wrong, a law is wrong. Names from the front panel. */
 {"A1 String I",         R16,WS, R16,WS, XM_OFF, 0, 12, 0.476f, 0.327f,0.350f, 0, 0, 0, 0, 0,  0.067f,0.535f,0.000f,0.000f,0.087f,0.673f, 0, VCA_ENV, 0.197f,0.287f,0.846f,0.276f, LFO_SINE, 0.787f,0.083f,0.339f, CHO_I, POLY_6, -3.3f},
 {"A2 String II",        R8,WS, R8,WS, XM_OFF, 0, 2, 0.496f, 0.201f,0.000f, 1, 0, 0, 0, 0,  0.000f,0.606f,0.000f,0.000f,0.067f,0.465f, 0, VCA_ENV, 0.248f,0.244f,0.768f,0.220f, LFO_SINE, 0.819f,0.189f,0.280f, CHO_I, POLY_6, -2.0f},
 {"A3 Organ I",          R16,WS, R16,WS, XM_OFF, 0, -7, 0.484f, 0.406f,0.000f, 0, 0, 0, 0, 0,  0.000f,0.244f,1.000f,0.000f,0.098f,0.992f, 0, VCA_GATE, 0.000f,0.000f,0.000f,0.000f, LFO_SINE, 0.717f,0.244f,0.445f, CHO_I, POLY_6, -1.2f},
 {"A4 Organ II",         R16,WQ, R4,WQ, XM_SYNC, 0, 17, 0.484f, 0.370f,0.000f, 0, 0, 0, 0, 0,  0.000f,0.331f,0.484f,0.000f,0.138f,0.992f, 0, VCA_GATE, 0.000f,0.000f,0.000f,0.000f, LFO_SINE, 0.583f,0.028f,0.362f, CHO_I, POLY_6, -0.4f},
 {"A5 Organ III",        R16,WS, R4,WS, XM_SYNC, 0, -6, 0.752f, 0.476f,0.000f, 0, 0, 0, 0, 0,  0.000f,0.488f,0.000f,0.000f,0.047f,0.516f, 0, VCA_ENV, 0.154f,0.756f,0.791f,0.220f, LFO_SINE, 0.803f,0.165f,0.488f, CHO_I, POLY_6, -7.7f},
 {"A6 Brass I",          R16,WS, R16,WS, XM_OFF, 0, 6, 0.000f, 0.476f,0.039f, 0, 0, 0, 0, 0,  0.000f,0.000f,0.000f,0.000f,1.000f,0.413f, 0, VCA_ENV, 0.161f,0.201f,0.618f,0.146f, LFO_SINE, 0.598f,0.130f,0.382f, CHO_OFF, POLY_6, -6.1f},
 {"A7 Brass II",         R16,WS, R16,WS, XM_OFF, 0, 26, 0.000f, 0.579f,0.000f, 0, 0, 0, 0, 0,  0.165f,0.000f,0.000f,0.000f,0.571f,0.441f, 0, VCA_ENV, 0.185f,0.268f,0.496f,0.236f, LFO_SINE, 0.591f,0.000f,0.374f, CHO_I, POLY_6, -0.7f},
 {"A8 Electric Piano I", R8,WS, R8,WQ, XM_SYNC, -5, -21, 0.992f, 0.000f,0.516f, 0, 0, 0, 0, 1,  0.587f,0.000f,0.500f,0.248f,0.457f,0.343f, 0, VCA_ENV, 0.000f,0.756f,0.531f,0.122f, LFO_SINE, 0.114f,0.000f,0.996f, CHO_OFF, POLY_6, -3.5f},
 {"A9 Electric Piano II", R8,WS, R8,WQ, XM_SYNC, -9, 48, 1.000f, 0.244f,0.000f, 0, 0, 0, 0, 0,  0.390f,0.421f,0.161f,0.000f,0.110f,0.382f, 0, VCA_ENV, 0.000f,0.453f,0.276f,0.228f, LFO_SINE, 0.819f,0.075f,0.516f, CHO_I, POLY_6, -1.5f},
 {"A10 Clav",            R16,WQ, R16,WQ, XM_SYNC, -10, -11, 1.000f, 0.150f,0.000f, 0, 0, 0, 0, 0,  0.449f,0.248f,0.000f,0.000f,0.508f,0.512f, 0, VCA_ENV, 0.000f,0.717f,0.173f,0.118f, LFO_SINE, 0.563f,0.059f,0.331f, CHO_OFF, POLY_6, 1.0f},
 {"A11 Harpsichord",     R8,WS, R4,WS, XM_OFF, 0, -9, 0.689f, 0.122f,0.000f, 0, 0, 0, 0, 0,  0.929f,1.000f,0.614f,0.000f,0.150f,0.512f, 0, VCA_ENV, 0.000f,0.472f,0.000f,0.094f, LFO_SINE, 0.783f,0.000f,0.854f, CHO_OFF, POLY_6, 1.2f},
 {"A12 Vibraphone",      R8,WQ, R4,WQ, XM_OFF, 7, 13, 0.551f, 0.362f,0.000f, 0, 0, 0, 0, 0,  0.000f,0.161f,0.000f,0.248f,0.311f,0.406f, 0, VCA_ENV, 0.000f,0.669f,0.000f,0.634f, LFO_SINE, 0.496f,0.000f,0.543f, CHO_OFF, POLY_6, -5.8f},
 {"A13 Chime",           R4,WS, R4,WS, XM_METAL, -8, -22, 1.000f, 0.000f,0.000f, 0, 0, 0, 0, 1,  0.000f,0.000f,0.118f,0.000f,0.445f,1.000f, 0, VCA_ENV, 0.000f,0.917f,0.000f,0.732f, LFO_SINE, 0.850f,0.232f,0.453f, CHO_I, POLY_6, -2.5f},
 {"A14 Celesta",         R8,WQ, R4,WQ, XM_OFF, 12, 50, 0.949f, 0.559f,0.437f, 0, 0, 0, 0, 0,  0.992f,0.287f,0.000f,0.000f,0.469f,1.000f, 0, VCA_ENV, 0.000f,0.311f,0.000f,0.390f, LFO_SINE, 0.634f,0.244f,0.453f, CHO_OFF, POLY_6, -4.1f},
 {"A15 Accordion",       R16,WS, R16,WS, XM_OFF, 12, 17, 0.783f, 0.000f,0.504f, 0, 1, 0, 1, 0,  1.000f,0.610f,0.248f,0.142f,0.087f,0.295f, 0, VCA_ENV, 0.130f,1.000f,0.732f,0.055f, LFO_SINE, 0.031f,0.000f,0.413f, CHO_I, POLY_6, 3.1f},
 {"A16 Voice",           R16,WP, R8,WQ, XM_SYNC, 0, 40, 0.000f, 0.453f,0.500f, 0, 1, 1, 0, 0,  0.461f,0.370f,0.803f,0.000f,0.051f,0.508f, 0, VCA_ENV, 0.165f,0.350f,0.992f,0.000f, LFO_SINE, 0.862f,0.465f,1.000f, CHO_OFF, POLY_6, 0.2f},
 {"B1 Violin",           R8,WS, R8,WS, XM_SYNC, 0, 27, 0.000f, 0.059f,0.000f, 0, 1, 1, 0, 1,  0.000f,0.717f,0.000f,0.035f,0.000f,0.390f, 0, VCA_ENV, 0.287f,0.315f,0.941f,0.173f, LFO_SINE, 0.866f,0.331f,0.248f, CHO_OFF, POLY_6, -4.1f},
 {"B2 Flute",            R4,WS, R4,WQ, XM_SYNC, 0, 18, 0.346f, 0.276f,0.000f, 1, 0, 0, 0, 0,  0.362f,0.339f,0.413f,0.118f,0.150f,0.591f, 0, VCA_ENV, 0.189f,0.457f,0.717f,0.110f, LFO_SINE, 0.657f,0.169f,0.437f, CHO_OFF, POLY_6, -2.4f},
 {"B3 Oboe",             R8,WQ, R8,WQ, XM_SYNC, -9, 30, 1.000f, 0.087f,0.000f, 1, 0, 0, 0, 0,  1.000f,0.594f,0.409f,0.000f,0.000f,0.445f, 0, VCA_ENV, 0.157f,0.571f,1.000f,0.118f, LFO_SINE, 0.728f,0.122f,0.453f, CHO_OFF, POLY_6, 2.1f},
 {"B4 Song Whistle",     R4,WQ, R8,WS, XM_OFF, 11, 31, 1.000f, 0.150f,0.039f, 0, 0, 0, 1, 1,  0.504f,0.287f,0.630f,0.047f,0.000f,1.000f, 0, VCA_ENV, 0.173f,0.311f,1.000f,0.118f, LFO_SINE, 0.787f,0.213f,0.528f, CHO_OFF, POLY_6, -1.2f},
 {"B5 Synth Brass I",    R8,WS, R8,WS, XM_OFF, -3, 36, 0.406f, 0.366f,0.110f, 0, 0, 0, 0, 1,  0.000f,0.402f,0.000f,0.000f,0.327f,0.925f, 0, VCA_GATE, 0.134f,0.000f,1.000f,0.004f, LFO_SINE, 0.740f,0.130f,0.248f, CHO_I, POLY_6, -3.1f},
 {"B6 Synth Brass II",   R16,WS, R16,WS, XM_OFF, 0, 6, 0.441f, 0.469f,0.039f, 0, 0, 0, 0, 0,  0.000f,0.055f,0.488f,0.000f,0.583f,0.413f, 0, VCA_ENV, 0.161f,0.260f,0.524f,0.000f, LFO_SINE, 0.693f,0.173f,0.563f, CHO_I, POLY_6, -1.3f},
 {"B7 Dist Guitar",      R16,WP, R16,WQ, XM_SYNC, 0, 8, 1.000f, 0.252f,0.685f, 1, 0, 0, 0, 1,  0.000f,0.575f,0.000f,0.000f,0.630f,0.677f, 0, VCA_GATE, 0.000f,0.610f,0.476f,0.000f, LFO_SINE, 0.630f,0.126f,0.177f, CHO_I, POLY_6, 0.4f},
 {"B8 Juicy Funk",       R16,WS, R16,WS, XM_OFF, 0, 27, 0.000f, 0.413f,0.000f, 0, 0, 0, 0, 0,  0.000f,0.000f,0.886f,0.000f,0.791f,0.488f, 0, VCA_GATE, 0.142f,0.177f,0.504f,0.000f, LFO_SINE, 0.681f,0.087f,0.531f, CHO_OFF, POLY_6, -2.2f},
 {"B9 Filter Flow",      R16,WS, R16,WS, XM_OFF, 0, -19, 0.528f, 0.437f,0.000f, 0, 0, 0, 0, 0,  0.000f,0.295f,0.382f,0.000f,0.437f,0.307f, 0, VCA_GATE, 0.709f,0.752f,0.768f,0.000f, LFO_SINE, 0.724f,0.067f,0.386f, CHO_I, POLY_6, -3.4f},
 {"B10 Fat Fifth",       R16,WS, R16,WS, XM_OFF, 7, 13, 0.626f, 0.358f,0.000f, 0, 0, 0, 0, 0,  0.000f,0.094f,0.000f,0.000f,0.591f,0.488f, 0, VCA_GATE, 0.000f,0.311f,0.906f,0.000f, LFO_SINE, 0.669f,0.134f,0.252f, CHO_I, POLY_6, -1.2f},
 {"B11 Sync Wah",        R16,WS, R16,WS, XM_SYNC, 6, -34, 1.000f, 0.299f,1.000f, 0, 0, 0, 0, 1,  0.000f,0.382f,0.354f,0.000f,0.461f,0.720f, 0, VCA_GATE, 0.118f,0.079f,1.000f,0.024f, LFO_SINE, 0.717f,0.118f,0.220f, CHO_I, POLY_6, -1.0f},
 {"B12 Sync Sweep",      R16,WS, R8,WQ, XM_SYNC, -3, -33, 1.000f, 0.386f,0.638f, 0, 0, 0, 0, 1,  0.000f,0.780f,0.000f,0.000f,0.000f,0.488f, 1, VCA_GATE, 0.693f,0.000f,1.000f,0.000f, LFO_SINE, 0.685f,0.138f,0.193f, CHO_I, POLY_6, -2.8f},
 {"B13 Funky Clav",      R16,WP, R16,WQ, XM_SYNC, 10, 46, 0.642f, 0.614f,0.138f, 0, 0, 0, 0, 1,  0.000f,0.134f,0.445f,0.000f,0.551f,0.382f, 0, VCA_ENV, 0.000f,0.220f,0.516f,0.000f, LFO_SINE, 0.610f,0.165f,0.567f, CHO_I, POLY_6, 0.5f},
 {"B14 Pulsar",          R16,WS, R8,WS, XM_METAL, 0, -6, 0.500f, 1.000f,0.000f, 1, 0, 0, 0, 0,  0.000f,0.252f,0.807f,0.512f,0.146f,0.929f, 0, VCA_ENV, 0.000f,0.000f,0.980f,0.846f, LFO_RANDOM, 0.756f,0.000f,0.488f, CHO_I, POLY_6, -0.4f},
 {"B15 Planet",          R4,WQ, R8,WQ, XM_OFF, 0, 4, 0.516f, 0.823f,0.000f, 0, 0, 0, 0, 0,  0.000f,0.232f,1.000f,0.000f,0.685f,0.504f, 1, VCA_ENV, 0.000f,0.736f,0.000f,0.803f, LFO_SINE, 0.764f,0.189f,0.488f, CHO_I, POLY_6, -2.3f},
 {"B16 Jet",             R8,WP, R4,WN, XM_METAL, 1, 28, 1.000f, 0.000f,0.220f, 0, 1, 0, 1, 0,  0.000f,0.000f,0.000f,0.000f,0.606f,1.000f, 0, VCA_ENV, 1.000f,0.000f,0.996f,1.000f, LFO_SINE, 0.909f,0.000f,0.665f, CHO_I, POLY_6, 7.0f},
 /* ── JX-move originals ── */
 {"Init",           R8, WS, R8, WS, XM_OFF,   0,   0, 0.619f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.000f,0.408f,0.260f, 0.158f,0.335f, 0.538f, 0, VCA_ENV, 0.000f, 0.000f,.80f, 0.051f, LFO_SINE, 0.000f, 0.000f, 0.385f, CHO_I,  POLY_6, -3.5f},
 /* pads & strings */
 {"JX Strings",     R8, WS, R8, WS, XM_OFF,   0,   7, 0.619f, 0.081f,0.000f,   0, 1, 0, 1, 0,0.074f,0.408f,0.230f, 0.000f,0.126f, 0.538f, 0, VCA_ENV, 0.189f, 0.165f,.85f, 0.520f, LFO_SINE, 0.093f, 0.106f, 0.269f, CHO_I,  POLY_6, -0.7f},
 {"Silk Pad",       R8, WS, R4, WQ, XM_OFF,   0,   5, 0.468f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.000f,0.365f,0.290f, 0.223f,0.168f, 0.538f, 0, VCA_ENV, 0.244f, 0.217f,.80f, 0.756f, LFO_SINE, 0.026f, 0.000f, 0.374f, CHO_II, POLY_6, -3.0f},
 {"Glass Pad",      R8, WP, R4, WS, XM_OFF,   0,   4, 0.619f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.105f,0.449f,0.350f, 0.000f,0.084f, 0.538f, 0, VCA_ENV, 0.217f, 0.165f,.80f, 0.756f, LFO_SINE, 0.042f, 0.000f, 0.626f, CHO_I,  POLY_6, -3.0f},
 {"Warm Choir",     R8, WQ, R8, WQ, XM_OFF,   0,  -8, 0.619f, 0.066f,0.000f,   0, 1, 0, 1, 0,0.082f,0.324f,0.320f, 0.000f,0.084f, 0.538f, 0, VCA_ENV, 0.323f, 0.165f,.90f, 0.646f, LFO_SINE, 0.093f, 0.161f, 0.326f, CHO_II, POLY_6, -2.6f},
 {"Slow Sweep",     R8, WS, R8, WS, XM_OFF,   0,   6, 0.619f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.000f,0.198f,0.470f, 0.000f,0.377f, 0.538f, 0, VCA_ENV, 0.669f, 0.543f,.40f, 0.874f, LFO_SINE, 0.042f, 0.000f, 0.638f, CHO_I,  POLY_6, -5.2f},
 {"Space Drift",    R8, WQ, R4, WS, XM_OFF,   0,   9, 0.568f, 0.267f,0.000f,   0, 1, 0, 0, 0,0.122f,0.365f,0.380f, 0.359f,0.084f, 0.538f, 0, VCA_ENV, 0.772f, 0.323f,.80f, 0.953f, LFO_SINE, 0.014f, 0.055f, 0.608f, CHO_II, POLY_6, -5.6f},
 /* brass */
 {"Poly Brass",     R8, WS, R8, WS, XM_OFF,   0,   6, 0.619f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.000f,0.265f,0.260f, 0.000f,0.335f, 0.717f, 0, VCA_ENV, 0.165f, 0.106f,.70f, 0.142f, LFO_SINE, 0.093f, 0.106f, 0.389f, CHO_I,  POLY_6, -2.4f},
 {"Soft Horns",     R8, WS, R8, WP, XM_OFF,   0,   4, 0.518f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.000f,0.232f,0.248f, 0.000f,0.293f, 0.717f, 0, VCA_ENV, 0.209f, 0.165f,.75f, 0.173f, LFO_SINE, 0.093f, 0.106f, 0.465f, CHO_I,  POLY_6, -1.3f},
 {"Brass Stab",     R8, WS, R8, WS, XM_OFF,   0,   5, 0.619f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.000f,0.207f,0.290f, 0.000f,0.461f, 0.717f, 0, VCA_ENV, 0.000f, 0.106f,.35f, 0.114f, LFO_SINE, 0.093f, 0.000f, 0.707f, CHO_I,  POLY_6, -1.0f},
 /* keys */
 {"JX Piano",       R8, WP, R4, WQ, XM_OFF,   0,   3, 0.568f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.074f,0.256f,0.260f, 0.000f,0.419f, 0.896f, 0, VCA_ENV, 0.000f, 0.291f, 0, 0.228f, LFO_SINE, 0.042f, 0.000f, 0.456f, CHO_I,  POLY_6, -0.9f},
 {"Poly Clav",      R8, WP, R8, WQ, XM_OFF,   0,   3, 0.468f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.144f,0.340f,0.380f, 0.000f,0.335f, 0.896f, 0, VCA_ENV, 0.000f, 0.165f,.10f, 0.083f, LFO_SINE, 0.042f, 0.000f, 0.933f, CHO_OFF,POLY_6, -0.1f},
 {"Organ",          R8, WQ, R4, WQ, XM_OFF,   0,   0, 0.619f, 0.066f,0.000f,   0, 1, 0, 1, 0,0.000f,0.616f,0.000f, 0.000f,0.000f, 0.538f, 0, VCA_GATE, 0.000f, 0.000f,   1, 0.000f, LFO_SINE, 0.191f, 0.000f, 0.216f, CHO_II, POLY_6, -0.6f},
 {"Harpsi",         R4, WS, R8, WP, XM_OFF,   0,   0, 0.619f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.122f,0.382f,0.320f, 0.000f,0.251f, 0.896f, 0, VCA_ENV, 0.000f, 0.189f, 0, 0.201f, LFO_SINE, 0.042f, 0.000f, 0.725f, CHO_I,  POLY_6, 0.4f},
 {"Bell Keys",      R8, WQ, R4, WS, XM_METAL, 7,   0, 0.669f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.074f,0.499f,0.260f, 0.000f,0.168f, 0.717f, 0, VCA_ENV, 0.000f, 0.323f, 0, 0.520f, LFO_SINE, 0.042f, 0.000f, 0.342f, CHO_I,  POLY_6, -1.0f},
 /* bass */
 {"Poly Bass",      R16,WS, R16,WQ, XM_OFF,   0,  -4, 0.619f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.000f,0.181f,0.350f, 0.000f,0.377f, 0.896f, 0, VCA_ENV, 0.000f, 0.134f,.30f, 0.051f, LFO_SINE, 0.042f, 0.000f, 0.670f, CHO_OFF,POLY_MONO, -2.9f},
 {"Fat Unison",     R16,WS, R8, WS, XM_OFF,   0,   8, 0.619f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.000f,0.215f,0.320f, 0.000f,0.335f, 0.896f, 0, VCA_ENV, 0.000f, 0.165f,.50f, 0.083f, LFO_SINE, 0.042f, 0.000f, 0.454f, CHO_OFF,POLY_UNISON, -5.9f},
 {"Pluck Bass",     R16,WQ, R16,WP, XM_OFF,   0,   0, 0.367f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.000f,0.181f,0.440f, 0.000f,0.461f, 0.896f, 0, VCA_ENV, 0.000f, 0.083f, 0, 0.083f, LFO_SINE, 0.042f, 0.000f, 0.990f, CHO_OFF,POLY_MONO, 2.5f},
 {"Sub Square",     R16,WQ, R8, WQ, XM_OFF,   0,   0, 0.417f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.000f,0.181f,0.230f, 0.000f,0.168f, 0.896f, 0, VCA_ENV, 0.000f, 0.106f,.80f, 0.024f, LFO_SINE, 0.042f, 0.000f, 0.362f, CHO_OFF,POLY_MONO, -3.5f},
 {"Sync Bass",      R16,WS, R16,WS, XM_SYNC,  5,   0, 0.720f, 0.000f,0.160f, 0, 0, 0, 0, 1,0.000f,0.256f,0.320f, 0.000f,0.251f, 0.896f, 0, VCA_ENV, 0.000f, 0.106f,.40f, 0.051f, LFO_SINE, 0.042f, 0.000f, 0.592f, CHO_OFF,POLY_MONO, -2.3f},
 /* leads */
 {"Sync Lead",      R8, WS, R8, WS, XM_SYNC,  7,   0, 0.820f, 0.096f,0.250f, 0, 1, 0, 1, 1,0.000f,0.499f,0.320f, 0.000f,0.168f, 0.717f, 0, VCA_ENV, 0.000f, 0.134f,.70f, 0.083f, LFO_SINE, 0.134f, 0.134f, 0.408f, CHO_I,  POLY_MONO, -5.2f},
 {"Unison Lead",    R8, WS, R8, WS, XM_OFF,   0,  10, 0.619f, 0.066f,0.000f,   0, 1, 0, 1, 0,0.000f,0.416f,0.350f, 0.000f,0.251f, 0.717f, 0, VCA_ENV, 0.000f, 0.106f,.80f, 0.083f, LFO_SINE, 0.134f, 0.106f, 0.294f, CHO_OFF,POLY_UNISON, -5.2f},
 {"Square Lead",    R8, WQ, R4, WQ, XM_OFF,   0,   4, 0.417f, 0.096f,0.000f,   0, 1, 0, 1, 0,0.000f,0.374f,0.380f, 0.000f,0.209f, 0.717f, 0, VCA_ENV, 0.000f, 0.106f,.80f, 0.083f, LFO_SINE, 0.134f, 0.106f, 0.457f, CHO_I,  POLY_MONO, -4.9f},
 {"Metal Lead",     R8, WQ, R8, WS, XM_METAL, 3,   0, 0.720f, 0.066f,0.000f,   0, 1, 0, 1, 0,0.000f,0.416f,0.380f, 0.000f,0.251f, 0.717f, 0, VCA_ENV, 0.000f, 0.134f,.75f, 0.083f, LFO_SINE, 0.134f, 0.134f, 0.479f, CHO_I,  POLY_MONO, -5.7f},
 {"Whistle",        R4, WQ, R4, WQ, XM_OFF,   0,   0, 0.000f, 0.096f,0.000f,   0, 1, 0, 0, 0,0.000f,0.399f,0.620f, 0.000f,0.084f, 0.896f, 0, VCA_ENV, 0.055f, 0.106f,.90f, 0.114f, LFO_SINE, 0.134f, 0.106f, 0.508f, CHO_I,  POLY_MONO, -6.0f},
 /* sync / metal */
 {"Metal Bells",    R8, WQ, R4, WS, XM_METAL, 0,  13, 0.720f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.082f,0.542f,0.260f, 0.000f,0.084f, 0.717f, 0, VCA_ENV, 0.000f, 0.449f, 0, 0.756f, LFO_SINE, 0.042f, 0.000f, 0.314f, CHO_II, POLY_6, -1.4f},
 {"Clang",          R16,WP, R8, WS, XM_METAL, 6,   0, 0.720f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.000f,0.458f,0.410f, 0.000f,0.251f, 0.717f, 0, VCA_ENV, 0.000f, 0.217f,.20f, 0.291f, LFO_SINE, 0.042f, 0.000f, 0.584f, CHO_I,  POLY_6, -0.3f},
 {"Sync Rise",      R8, WS, R8, WS, XM_SYNC,  0,   0, 0.820f, 0.000f,0.250f, 0, 0, 0, 0, 1,0.000f,0.408f,0.320f, 0.000f,0.168f, 0.538f, 0, VCA_ENV, 0.106f, 0.543f,.30f, 0.291f, LFO_SINE, 0.042f, 0.000f, 0.370f, CHO_I,  POLY_6, -2.6f},
 {"Laser",          R8, WS, R8, WS, XM_SYNC,  0,   0, 0.921f, 0.000f,0.490f, 0, 0, 0, 0, 1,0.000f,0.616f,0.320f, 0.000f,0.084f, 0.538f, 0, VCA_ENV, 0.000f, 0.083f, 0, 0.083f, LFO_SINE, 0.042f, 0.000f, 0.827f, CHO_I,  POLY_MONO, -0.6f},
 /* fx */
 {"Noise Wind",     R8, WS, R8, WN, XM_OFF,   0,   0, 1.000f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.000f,0.483f,0.560f, 1.000f,0.000f, 0.000f, 0, VCA_ENV, 0.543f, 0.323f,.80f, 0.756f, LFO_SINE, 0.006f, 0.000f, 0.990f, CHO_II, POLY_6, 13.9f},
 {"Random Bleeps",  R4, WQ, R4, WQ, XM_OFF,   0,   0, 0.000f, 1.000f,0.000f,   0, 1, 0, 0, 0,0.000f,0.416f,0.380f, 0.000f,0.168f, 0.717f, 0, VCA_ENV, 0.000f, 0.000f,.60f, 0.024f, LFO_RANDOM, 0.088f, 0.000f, 0.518f, CHO_I,  POLY_6, -4.3f},
 {"Wobble",         R8, WS, R8, WS, XM_OFF,   0,   5, 0.619f, 0.000f,0.000f,   0, 0, 0, 0, 0,0.000f,0.207f,0.500f, 1.000f,0.000f, 0.717f, 0, VCA_ENV, 0.000f, 0.106f,.90f, 0.083f, LFO_SINE, 0.134f, 0.000f, 0.452f, CHO_OFF,POLY_MONO, -4.7f},
 {"Siren",          R8, WS, R8, WQ, XM_OFF,   0,   0, 0.619f, 1.000f,0.000f,   0, 1, 0, 1, 0,0.000f,0.458f,0.380f, 0.000f,0.084f, 0.717f, 0, VCA_ENV, 0.000f, 0.106f,.90f, 0.142f, LFO_SINE, 0.026f, 0.000f, 0.438f, CHO_I,  POLY_MONO, -6.4f},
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
    s->vca_level = p->lvl; s->chorus = p->cho; s->trim = p->trim;
    set_poly(s, p->poly);
    s->preset = idx;
}

static int parse_preset(const char *val) {
    for (int i = 0; i < PRESET_COUNT; i++) {
        if (strcmp(val, PRESETS[i].name) == 0) return i;                   /* "Init"    */
        if (strlen(val) > 3 && val[2] == ' ' && strcmp(val + 3, PRESETS[i].name) == 0)
            return i;                                                       /* "01 Init" */
    }
    /* "34 C2" / "C2": bank C1-D16 was a copy of A1-B16 */
    const char *b = (strlen(val) > 3 && val[2] == ' ') ? val + 3 : val;
    if ((b[0] == 'C' || b[0] == 'D') && b[1] >= '1' && b[1] <= '9') {
        int n = atoi(b + 1);
        if (n >= 1 && n <= 16) return (b[0] - 'C') * 16 + n - 1;
    }
    int idx = atoi(val);
    return (idx >= 0 && idx < PRESET_COUNT) ? idx : 0;
}

/* ── param tables ───────────────────────────────────────────────────────── */

/* chain_params + ui_hierarchy are served below. Keep both in sync with module.json. */

static const char *CHAIN_PARAMS =
"["
 "{\"key\":\"cutoff\",\"name\":\"Cutoff Freq\",\"short_name\":\"FREQ\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"resonance\",\"name\":\"Resonance\",\"short_name\":\"RES\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"env_mod\",\"name\":\"ENV Mod\",\"short_name\":\"ENV\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"src_mix\",\"name\":\"Source Mix\",\"short_name\":\"MIX\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"lfo_rate\",\"name\":\"LFO Rate\",\"short_name\":\"RATE\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"attack\",\"name\":\"Attack\",\"short_name\":\"A\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"decay\",\"name\":\"Decay\",\"short_name\":\"D\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"sustain\",\"name\":\"Sustain\",\"short_name\":\"S\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"release\",\"name\":\"Release\",\"short_name\":\"R\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"chorus\",\"name\":\"Chorus\",\"short_name\":\"CHOR\",\"type\":\"enum\",\"options\":[\"Off\",\"I\",\"II\"]},"
 "{\"key\":\"range1\",\"name\":\"DCO-1 Range\",\"short_name\":\"RNG1\",\"type\":\"enum\",\"options\":[\"16'\",\"8'\",\"4'\"]},"
 "{\"key\":\"wave1\",\"name\":\"DCO-1 Waveform\",\"short_name\":\"WAV1\",\"type\":\"enum\",\"options\":[\"Pulse\",\"Square\",\"Saw\"]},"
 "{\"key\":\"range2\",\"name\":\"DCO-2 Range\",\"short_name\":\"RNG2\",\"type\":\"enum\",\"options\":[\"16'\",\"8'\",\"4'\"]},"
 "{\"key\":\"wave2\",\"name\":\"DCO-2 Waveform\",\"short_name\":\"WAV2\",\"type\":\"enum\",\"options\":[\"Pulse\",\"Square\",\"Saw\",\"Noise\"]},"
 "{\"key\":\"xmod\",\"name\":\"Cross Mod\",\"short_name\":\"XMOD\",\"type\":\"enum\",\"options\":[\"Off\",\"Sync\",\"Metal\"]},"
 "{\"key\":\"tune2\",\"name\":\"DCO-2 Tune\",\"short_name\":\"TUNE\",\"type\":\"int\",\"min\":-12,\"max\":12,\"step\":1,\"unit\":\"st\"},"
 "{\"key\":\"fine2\",\"name\":\"DCO-2 Fine Tune\",\"short_name\":\"FINE\",\"type\":\"int\",\"min\":-50,\"max\":50,\"step\":1,\"unit\":\"ct\"},"
 "{\"key\":\"lfo_pitch\",\"name\":\"LFO Depth\",\"short_name\":\"LFO\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"env_pitch\",\"name\":\"ENV Depth\",\"short_name\":\"ENV\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"pitch_pol\",\"name\":\"ENV Polarity\",\"short_name\":\"POL\",\"type\":\"enum\",\"options\":[\"Pos\",\"Neg\"]},"
 "{\"key\":\"fm_lfo1\",\"name\":\"DCO-1 LFO\",\"short_name\":\"LFO1\",\"type\":\"enum\",\"options\":[\"Off\",\"On\"]},"
 "{\"key\":\"fm_env1\",\"name\":\"DCO-1 ENV\",\"short_name\":\"ENV1\",\"type\":\"enum\",\"options\":[\"Off\",\"On\"]},"
 "{\"key\":\"fm_lfo2\",\"name\":\"DCO-2 LFO\",\"short_name\":\"LFO2\",\"type\":\"enum\",\"options\":[\"Off\",\"On\"]},"
 "{\"key\":\"fm_env2\",\"name\":\"DCO-2 ENV\",\"short_name\":\"ENV2\",\"type\":\"enum\",\"options\":[\"Off\",\"On\"]},"
 "{\"key\":\"octave\",\"name\":\"Octave\",\"short_name\":\"OCT\",\"type\":\"enum\",\"options\":[\"-2\",\"-1\",\"0\",\"+1\",\"+2\"]},"
 "{\"key\":\"hpf\",\"name\":\"HPF\",\"short_name\":\"HPF\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"lfo_mod\",\"name\":\"LFO Mod\",\"short_name\":\"LFO\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"key_follow\",\"name\":\"Pitch Follow\",\"short_name\":\"PFOL\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"env_pol\",\"name\":\"ENV Polarity\",\"short_name\":\"POL\",\"type\":\"enum\",\"options\":[\"Pos\",\"Neg\"]},"
 "{\"key\":\"vca_mode\",\"name\":\"VCA Mode\",\"short_name\":\"MODE\",\"type\":\"enum\",\"options\":[\"ENV\",\"Gate\"]},"
 "{\"key\":\"lfo_wave\",\"name\":\"LFO Waveform\",\"short_name\":\"WAVE\",\"type\":\"enum\",\"options\":[\"Sine\",\"Square\",\"Random\",\"Fast Rnd\"]},"
 "{\"key\":\"lfo_delay\",\"name\":\"LFO Delay Time\",\"short_name\":\"DELAY\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"vca_level\",\"name\":\"VCA Level\",\"short_name\":\"LEVEL\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"preset\",\"name\":\"Patch\",\"short_name\":\"PATCH\",\"type\":\"enum\",\"options\":[\"01 A1 String I\",\"02 A2 String II\",\"03 A3 Organ I\",\"04 A4 Organ II\",\"05 A5 Organ III\",\"06 A6 Brass I\",\"07 A7 Brass II\",\"08 A8 Electric Piano I\",\"09 A9 Electric Piano II\",\"10 A10 Clav\",\"11 A11 Harpsichord\",\"12 A12 Vibraphone\",\"13 A13 Chime\",\"14 A14 Celesta\",\"15 A15 Accordion\",\"16 A16 Voice\",\"17 B1 Violin\",\"18 B2 Flute\",\"19 B3 Oboe\",\"20 B4 Song Whistle\",\"21 B5 Synth Brass I\",\"22 B6 Synth Brass II\",\"23 B7 Dist Guitar\",\"24 B8 Juicy Funk\",\"25 B9 Filter Flow\",\"26 B10 Fat Fifth\",\"27 B11 Sync Wah\",\"28 B12 Sync Sweep\",\"29 B13 Funky Clav\",\"30 B14 Pulsar\",\"31 B15 Planet\",\"32 B16 Jet\",\"33 Init\",\"34 JX Strings\",\"35 Silk Pad\",\"36 Glass Pad\",\"37 Warm Choir\",\"38 Slow Sweep\",\"39 Space Drift\",\"40 Poly Brass\",\"41 Soft Horns\",\"42 Brass Stab\",\"43 JX Piano\",\"44 Poly Clav\",\"45 Organ\",\"46 Harpsi\",\"47 Bell Keys\",\"48 Poly Bass\",\"49 Fat Unison\",\"50 Pluck Bass\",\"51 Sub Square\",\"52 Sync Bass\",\"53 Sync Lead\",\"54 Unison Lead\",\"55 Square Lead\",\"56 Metal Lead\",\"57 Whistle\",\"58 Metal Bells\",\"59 Clang\",\"60 Sync Rise\",\"61 Laser\",\"62 Noise Wind\",\"63 Random Bleeps\",\"64 Wobble\",\"65 Siren\"]},"
 "{\"key\":\"rnd_patch\",\"name\":\"Random\",\"short_name\":\"RND\",\"access\":\"write\"},"
 "{\"key\":\"init\",\"name\":\"Init\",\"short_name\":\"INIT\",\"access\":\"write\"},"
 "{\"key\":\"master_tune\",\"name\":\"Master Tune\",\"short_name\":\"MTUNE\",\"type\":\"int\",\"min\":-50,\"max\":50,\"step\":1,\"unit\":\"ct\"},"
 "{\"key\":\"bend_range\",\"name\":\"Bend Range\",\"short_name\":\"BEND\",\"type\":\"int\",\"min\":0,\"max\":12,\"step\":1,\"unit\":\"st\"},"
 "{\"key\":\"poly\",\"name\":\"Key Assign\",\"short_name\":\"ASSGN\",\"type\":\"enum\",\"options\":[\"Poly\",\"Unison\",\"Mono\"]},"
 "{\"key\":\"volume\",\"name\":\"Volume\",\"short_name\":\"VOL\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"drift\",\"name\":\"Drift\",\"short_name\":\"DRIFT\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"velocity\",\"name\":\"Velocity\",\"short_name\":\"VEL\",\"type\":\"enum\",\"options\":[\"Off\",\"VCF\",\"VCA\",\"Both\"]},"
 "{\"key\":\"vel_amt\",\"name\":\"Velocity Amount\",\"short_name\":\"AMT\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"},"
 "{\"key\":\"cho_speed\",\"name\":\"Chorus Speed\",\"short_name\":\"SPEED\",\"type\":\"float\",\"min\":0,\"max\":10,\"step\":0.1,\"display_format\":\"%.1f\"}"
"]";

/* Root = 8 performance knobs + navigation to the pages (the jog-wheel menu);
 * each page = its 8 knobs, also listed as its menu params. Mirrored in module.json. */
static const char *UI_HIERARCHY =
 "{\"modes\":null,\"levels\":{"
 "\"root\":{\"name\":\"JX\",\"knobs\":[\"cutoff\",\"resonance\",\"env_mod\",\"src_mix\",\"lfo_rate\",\"attack\",\"release\",\"chorus\"],\"params\":[{\"level\":\"osc\",\"label\":\"DCO-1 / DCO-2\"},{\"level\":\"pitch\",\"label\":\"Freq Mod\"},{\"level\":\"filter\",\"label\":\"VCF / VCA\"},{\"level\":\"envlfo\",\"label\":\"ENV / LFO\"},{\"level\":\"mods\",\"label\":\"MODS\"},{\"level\":\"patch\",\"label\":\"Patch\"}]},"
 "\"osc\":{\"name\":\"DCO-1 / DCO-2\",\"knobs\":[\"range1\",\"wave1\",\"range2\",\"wave2\",\"xmod\",\"tune2\",\"fine2\",\"src_mix\"],\"params\":[\"range1\",\"wave1\",\"range2\",\"wave2\",\"xmod\",\"tune2\",\"fine2\",\"src_mix\"]},"
 "\"pitch\":{\"name\":\"Freq Mod\",\"knobs\":[\"lfo_pitch\",\"env_pitch\",\"pitch_pol\",\"fm_lfo1\",\"fm_env1\",\"fm_lfo2\",\"fm_env2\",\"octave\"],\"params\":[\"lfo_pitch\",\"env_pitch\",\"pitch_pol\",\"fm_lfo1\",\"fm_env1\",\"fm_lfo2\",\"fm_env2\",\"octave\"]},"
 "\"filter\":{\"name\":\"VCF / VCA\",\"knobs\":[\"hpf\",\"cutoff\",\"resonance\",\"lfo_mod\",\"env_mod\",\"key_follow\",\"env_pol\",\"vca_mode\"],\"params\":[\"hpf\",\"cutoff\",\"resonance\",\"lfo_mod\",\"env_mod\",\"key_follow\",\"env_pol\",\"vca_mode\"]},"
 "\"envlfo\":{\"name\":\"ENV / LFO\",\"knobs\":[\"attack\",\"decay\",\"sustain\",\"release\",\"lfo_wave\",\"lfo_rate\",\"lfo_delay\",\"vca_level\"],\"params\":[\"attack\",\"decay\",\"sustain\",\"release\",\"lfo_wave\",\"lfo_rate\",\"lfo_delay\",\"vca_level\"]},"
 "\"mods\":{\"name\":\"MODS\",\"knobs\":[\"velocity\",\"vel_amt\",\"cho_speed\"],\"params\":[\"velocity\",\"vel_amt\",\"cho_speed\"]},"
 "\"patch\":{\"name\":\"Patch\",\"knobs\":[\"preset\",\"rnd_patch\",\"init\",\"master_tune\",\"bend_range\",\"poly\",\"volume\",\"drift\"],\"params\":[\"preset\",\"rnd_patch\",\"init\",\"master_tune\",\"bend_range\",\"poly\",\"volume\",\"drift\"]}}}";

/* Panel scale: continuous knobs are shown and exchanged 0..10, like the PG-200's
 * printed scales; inside the engine they stay 0..1. (Test builds can pass
 * -DPANEL_SCALE=1.0f to keep driving the engine in 0..1.) */
#ifndef PANEL_SCALE
#define PANEL_SCALE 10.0f
#endif
static const char *PANEL_KEYS[] = {"cutoff","resonance","env_mod","src_mix","lfo_rate","attack","decay","sustain","release","lfo_pitch","env_pitch","hpf","lfo_mod","key_follow","lfo_delay","vca_level","volume","drift","vel_amt","cho_speed"};
static int is_panel_key(const char *k) {
    for (unsigned i = 0; i < sizeof PANEL_KEYS / sizeof PANEL_KEYS[0]; i++)
        if (strcmp(k, PANEL_KEYS[i]) == 0) return 1;
    return 0;
}

/* Switch positions renamed to the panel's words; older saved sets still load. */
static const char *legacy_alias(const char *val) {
    static const char *map[][2] = {{"Normal","Pos"},{"Invert","Neg"},{"Env","ENV"},
                                   {"Triangle","Sine"},{"Tri","Sine"},{"6 Voice","Poly"}};
    for (unsigned i = 0; i < sizeof map / sizeof map[0]; i++)
        if (strcmp(val, map[i][0]) == 0) return map[i][1];
    return val;
}

/* state keys for save/restore (exclude triggers) */
static const char *STATE_KEYS[] = {
    "preset",   /* first: loads a full voice, the keys below then override */
    "range1","wave1","range2","wave2","xmod","tune2","fine2","src_mix",
    "lfo_pitch","env_pitch","pitch_pol","fm_lfo1","fm_env1","fm_lfo2","fm_env2","octave",
    "hpf","cutoff","resonance","lfo_mod","env_mod","key_follow","env_pol","vca_mode",
    "attack","decay","sustain","release","lfo_wave","lfo_rate","lfo_delay","vca_level",
    "chorus","master_tune","bend_range","poly","volume","drift","velocity","vel_amt","cho_speed"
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

/* Knob laws were re-measured on real JX-3Ps ("law" 2). A knob value written under the
 * old laws is moved to the position that gives the same sound today. (0..1 in and out;
 * Cutoff: same Hz, times: same seconds, depths: same swing.) */
static float relaw(const char *key, float x) {
    if (strcmp(key,"cutoff")==0)     return clampf((2.152f + 9.0f * x) / 11.9f, 0, 1);
    if (strcmp(key,"env_mod")==0)    return x * (7.0f / 11.9f);
    if (strcmp(key,"lfo_mod")==0)    return clampf(sqrtf(x * (7.0f / 3.1f)), 0, 1);
    if (strcmp(key,"key_follow")==0) return x / 1.06f;
    if (strcmp(key,"resonance")==0)  return x * (4.2f / 4.8f);
    if (strcmp(key,"lfo_pitch")==0)  return clampf(sqrtf(x * x * x * (12.0f / 2.36f)), 0, 1);
    if (strcmp(key,"env_pitch")==0)  return x * x;
    if (strcmp(key,"lfo_rate")==0)   return x <= 0.0f ? 0.0f : clampf((0.05f * powf(600.0f, x) - 0.05f) / 9.3f, 0, 1);
    if (strcmp(key,"lfo_delay")==0)  return x <= 0.0f ? 0.0f : clampf(sqrtf(0.001f * powf(3000.0f, x) / 3.0f), 0, 1);
    if (strcmp(key,"attack")==0)     return x <= 0.0f ? 0.0f : clampf(logf(0.001f * powf(4000.0f, x) / 0.0885f + 1.0f) / 3.8f, 0, 1);
    if (strcmp(key,"decay")==0)      return clampf(powf(0.001f * powf(4000.0f, x) / 10.2f, 1.0f / 3.5f), 0, 1);
    if (strcmp(key,"release")==0)    return clampf(powf(0.001f * powf(8000.0f, x) / 10.2f, 1.0f / 3.5f), 0, 1);
    if (strcmp(key,"hpf")==0)        return x <= 0.0f ? 0.0f : clampf((20.0f * powf(40.0f, x) + 66.0f) / 1344.0f, 0, 1);
    return x;
}
static float panel_value(synth_t *s, const char *key);

/* "law" 3: the laws are now the program's own. Same idea, from law 2. */
static float rate_for(float secs, float step) {          /* the knob that takes this long */
    float best = 0, err = 1e9f;
    for (int a = 0; a < 255; a++) {
        float k = a / 254.0f, e = fabsf(logf(fmaxf(secs, 1e-4f) / (step / env_rate(k))));
        if (e < err) { err = e; best = k; }
    }
    return best;
}
/* "law" 4: Source Mix the right way round, and the Resonance knob's dead start. Both
 * convert exactly: same two voltages, same loop gain. */
static float relaw3(const char *key, float x) {
    if (strcmp(key,"src_mix")==0)   return (x <= 0.0f) ? 0.0f : clampf(1.008f * x + 0.1147f, 0, 1);
    if (strcmp(key,"resonance")==0) return (x <= 0.01f) ? 0.0f : RESO_R0 + (1.0f - RESO_R0) * (4.8f / RESO_K) * x;
    return x;
}
static float relaw2(const synth_t *s, const char *key, float x) {
    if (strcmp(key,"lfo_mod")==0)    return clampf(1.396f * x * x, 0, 1);
    if (strcmp(key,"lfo_pitch")==0)  return clampf(1.311f * x * x, 0, 1);
    if (strcmp(key,"key_follow")==0) return 0.95f * x;
    if (strcmp(key,"lfo_rate")==0)   return clampf(((0.05f + 9.3f * x) * (s->lfo_wave == LFO_RANDOM ? 0.0114f : 0.0228f) * 65536.0f - 192.0f) / 12192.0f, 0, 1);
    if (strcmp(key,"lfo_delay")==0)  return x <= 0.02f ? 0.0f : rate_for(3.0f * x * x, 0.0114f);
    if (strcmp(key,"attack")==0)     return x <= 0.005f ? 0.0f : rate_for(0.0885f * (expf(3.8f * x) - 1.0f), 0.0057f);
    if (strcmp(key,"decay")==0 || strcmp(key,"release")==0) return x <= 0.02f ? 0.0f : rate_for(4.42f * powf(x, 3.5f), 0.0057f);
    if (strcmp(key,"vca_level")==0)  return clampf(0.977f * x + 0.013f, 0, 1);
    return x;
}

/* ── set_param ──────────────────────────────────────────────────────────── */

static void set_param(void *instance, const char *key, const char *val) {
    synth_t *s = (synth_t *)instance;
    if (!s || !key || !val) return;

    /* triggers */
    if (strcmp(key, "rnd_patch") == 0) { do_rnd_patch(s); return; }
    if (strcmp(key, "init") == 0)      { set_defaults(s); return; }

    /* state restore. No "panel" tag: 0..1 values, lifted to 0..10. No "law" tag:
     * knobs from before the laws were measured, converted by relaw() unless they
     * still sit where the (Roland) patch put them. */
    if (strcmp(key, "state") == 0) {
        char v[64], v2[64];
        const float scale = st_get(val, "panel", v, sizeof v) ? 1.0f / PANEL_SCALE : 1.0f;
        const int law = st_get(val, "law", v, sizeof v) ? atoi(v) : 1;
        int neg_cut = 0;
        for (int i = 0; i < NUM_STATE_KEYS; i++) {
            const char *k = STATE_KEYS[i];
            if (!st_get(val, k, v, sizeof v)) continue;
            if (!is_panel_key(k)) { set_param(s, k, v); continue; }
            float x = atof(v) * scale;
            if (law < 4 && fabsf(x - panel_value(s, k)) > 0.0015f) {
                if (law < 2) x = relaw(k, x);
                if (law < 3) { x = relaw2(s, k, x); neg_cut |= strcmp(k, "cutoff") == 0; }
                x = relaw3(k, x);
            }
            snprintf(v2, sizeof v2, "%.6f", x * PANEL_SCALE);
            set_param(s, k, v2);
        }
        if (neg_cut && s->env_pol) s->cutoff = clampf(s->cutoff - s->env_mod, 0, 1);   /* Neg used to pull down from Cutoff, it adds from above */
        s->trim = st_get(val, "trim", v, sizeof v) ? clampf(atof(v), -24, 24) : 0.0f;   /* sets from before the trim keep their level */
        return;
    }

    val = legacy_alias(val);
    float f = atof(val);
    if (is_panel_key(key)) f /= PANEL_SCALE;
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
    else if (strcmp(key,"lfo_wave")==0) s->lfo_wave = parse_enum(val, LFOW_NAMES, 4);
    else if (strcmp(key,"chorus")==0)   s->chorus = parse_enum(val, CHO_NAMES, 3);
    else if (strcmp(key,"velocity")==0) s->velocity = parse_enum(val, VEL_NAMES, 4);
    else if (strcmp(key,"poly")==0)     set_poly(s, parse_enum(val, POLY_NAMES, 3));
    /* floats/ints */
    else if (strcmp(key,"tune2")==0)      s->tune2 = clampf(roundf(f), -12, 12);
    else if (strcmp(key,"fine2")==0)      s->fine2 = clampf(roundf(f), -50, 50);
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
    else if (strcmp(key,"master_tune")==0)s->master_tune = clampf(roundf(f),-50,50);
    else if (strcmp(key,"bend_range")==0) s->bend_range = (int)clampf(f,0,12);
    else if (strcmp(key,"volume")==0)     s->volume = clampf(f,0,1);
    else if (strcmp(key,"vel_amt")==0)    s->vel_amt = clampf(f,0,1);
    else if (strcmp(key,"cho_speed")==0)  s->cho_speed = clampf(f,0,1);
    else if (strcmp(key,"drift")==0)      s->drift = clampf(f,0,1);
    else if (strcmp(key,"preset")==0)     apply_preset(s, parse_preset(val));
}

/* ── get_param ──────────────────────────────────────────────────────────── */

static int serve_str(char *buf, int buf_len, const char *str) {
    int n = (int)strlen(str);
    if (n >= buf_len) return -1;           /* never hand back a truncated answer */
    memcpy(buf, str, n + 1);
    return n;
}

static int get_param(void *instance, const char *key, char *buf, int buf_len);
static float panel_value(synth_t *s, const char *key) {
    char b[32];
    return get_param(s, key, b, sizeof b) > 0 ? (float)atof(b) / PANEL_SCALE : 0.0f;
}

/* Root knob popup (legacy knob_N_name / knob_N_value path), same order as
 * root.knobs in UI_HIERARCHY. */
static const char *ROOT_KNOB_NAMES[8] = {"Cutoff Freq","Resonance","ENV Mod","Source Mix",
                                         "LFO Rate","Attack","Release","Chorus"};

static int get_param(void *instance, const char *key, char *buf, int buf_len) {
    synth_t *s = (synth_t *)instance;
    if (!s || !key || !buf || buf_len < 1) return -1;

    if (strncmp(key, "knob_", 5) == 0 && (strstr(key, "_name") || strstr(key, "_value"))) {
        int idx = atoi(key + 5) - 1;
        if (idx < 0 || idx >= 8) return -1;
        if (strstr(key, "_name")) return snprintf(buf, buf_len, "%s", ROOT_KNOB_NAMES[idx]);
        if (idx == 7) return snprintf(buf, buf_len, "%s", CHO_NAMES[s->chorus]);
        const float *vals[7] = {&s->cutoff, &s->resonance, &s->env_mod, &s->src_mix,
                                &s->lfo_rate, &s->attack, &s->release};
        return snprintf(buf, buf_len, "%.1f", *vals[idx] * PANEL_SCALE);
    }

    if (strcmp(key, "chain_params") == 0) return serve_str(buf, buf_len, CHAIN_PARAMS);
    if (strcmp(key, "ui_hierarchy") == 0) return serve_str(buf, buf_len, UI_HIERARCHY);
    if (strcmp(key, "name") == 0)         return serve_str(buf, buf_len, "JX");

    /* state save */
    if (strcmp(key, "state") == 0) {
        int n = snprintf(buf, buf_len, "{\"panel\":\"10\",\"law\":\"4\",\"trim\":\"%.2f\"", s->trim);   /* 0..10 scale, measured knob laws */
        for (int i = 0; i < NUM_STATE_KEYS; i++) {
            char v[64];
            int vl = get_param(s, STATE_KEYS[i], v, sizeof v);
            if (vl < 0) continue;
            n += snprintf(buf + n, buf_len - n, ",\"%s\":\"%s\"", STATE_KEYS[i], v);
            if (n >= buf_len) return -1;
        }
        n += snprintf(buf + n, buf_len - n, "}");
        return (n >= buf_len) ? -1 : n;          /* never hand back truncated JSON */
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
    if (strcmp(key,"velocity")==0) return serve_str(buf,buf_len,VEL_NAMES[s->velocity]);
    if (strcmp(key,"poly")==0)     return serve_str(buf,buf_len,POLY_NAMES[s->poly]);

    /* floats/ints -> raw */
    if (strcmp(key,"tune2")==0)      return snprintf(buf,buf_len,"%d",(int)lrintf(s->tune2));
    if (strcmp(key,"fine2")==0)      return snprintf(buf,buf_len,"%d",(int)lrintf(s->fine2));
    if (strcmp(key,"src_mix")==0)    return snprintf(buf,buf_len,"%.4f",s->src_mix * PANEL_SCALE);
    if (strcmp(key,"lfo_pitch")==0)  return snprintf(buf,buf_len,"%.4f",s->lfo_pitch * PANEL_SCALE);
    if (strcmp(key,"env_pitch")==0)  return snprintf(buf,buf_len,"%.4f",s->env_pitch * PANEL_SCALE);
    if (strcmp(key,"hpf")==0)        return snprintf(buf,buf_len,"%.4f",s->hpf * PANEL_SCALE);
    if (strcmp(key,"cutoff")==0)     return snprintf(buf,buf_len,"%.4f",s->cutoff * PANEL_SCALE);
    if (strcmp(key,"resonance")==0)  return snprintf(buf,buf_len,"%.4f",s->resonance * PANEL_SCALE);
    if (strcmp(key,"lfo_mod")==0)    return snprintf(buf,buf_len,"%.4f",s->lfo_mod * PANEL_SCALE);
    if (strcmp(key,"env_mod")==0)    return snprintf(buf,buf_len,"%.4f",s->env_mod * PANEL_SCALE);
    if (strcmp(key,"key_follow")==0) return snprintf(buf,buf_len,"%.4f",s->key_follow * PANEL_SCALE);
    if (strcmp(key,"attack")==0)     return snprintf(buf,buf_len,"%.4f",s->attack * PANEL_SCALE);
    if (strcmp(key,"decay")==0)      return snprintf(buf,buf_len,"%.4f",s->decay * PANEL_SCALE);
    if (strcmp(key,"sustain")==0)    return snprintf(buf,buf_len,"%.4f",s->sustain * PANEL_SCALE);
    if (strcmp(key,"release")==0)    return snprintf(buf,buf_len,"%.4f",s->release * PANEL_SCALE);
    if (strcmp(key,"lfo_rate")==0)   return snprintf(buf,buf_len,"%.4f",s->lfo_rate * PANEL_SCALE);
    if (strcmp(key,"lfo_delay")==0)  return snprintf(buf,buf_len,"%.4f",s->lfo_delay * PANEL_SCALE);
    if (strcmp(key,"vca_level")==0)  return snprintf(buf,buf_len,"%.4f",s->vca_level * PANEL_SCALE);
    if (strcmp(key,"master_tune")==0)return snprintf(buf,buf_len,"%d",(int)lrintf(s->master_tune));
    if (strcmp(key,"bend_range")==0) return snprintf(buf,buf_len,"%d",s->bend_range);
    if (strcmp(key,"vel_amt")==0)    return snprintf(buf,buf_len,"%.4f",s->vel_amt * PANEL_SCALE);
    if (strcmp(key,"cho_speed")==0)  return snprintf(buf,buf_len,"%.4f",s->cho_speed * PANEL_SCALE);
    if (strcmp(key,"volume")==0)     return snprintf(buf,buf_len,"%.4f",s->volume * PANEL_SCALE);
    if (strcmp(key,"drift")==0)      return snprintf(buf,buf_len,"%.4f",s->drift * PANEL_SCALE);
    if (strcmp(key,"preset")==0)     return snprintf(buf,buf_len,"%02d %s",s->preset + 1,PRESETS[s->preset].name);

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
