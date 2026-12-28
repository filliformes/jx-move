/* JX probes, built against the real engine source (tests/run.sh).
 *   probe            all checks: engine numbers against the measured JX-3P
 *   probe wav OUT PRESET SECONDS key=val... -- note note ...     render a held chord  */
#include SRC
#include <time.h>
#define SR 44100
static plugin_api_v2_t *A; static int fails;
static void check(const char *what, double got, double want, double tol) {
    int ok = fabs(got - want) <= tol; fails += !ok;
    printf("%s %-46s %9.3f  want %9.3f +-%g\n", ok ? "  ok " : " FAIL", what, got, want, tol);
}
static synth_t *mk(void) {                       /* plain voice: DCO-1 saw, everything else neutral */
    synth_t *s = A->create_instance(0, 0); const char *kv[][2] = {{"preset","Init"},{"src_mix","0"},{"chorus","Off"},{"drift","0"},
     {"lfo_mod","0"},{"env_mod","0"},{"cutoff","10"},{"resonance","0"},{"hpf","0"},{"key_follow","0"},{"attack","0"},{"decay","5"},
     {"sustain","10"},{"release","0"},{"vca_level","3"},{"lfo_rate","0"},{"lfo_pitch","0"},{"env_pitch","0"},{"volume","10"},{"range1","8'"},{"range2","8'"}};
    for (unsigned i = 0; i < sizeof kv / sizeof kv[0]; i++) A->set_param(s, kv[i][0], kv[i][1]);
    return s;
}
static void non(synth_t *s, int n) { uint8_t m[3] = {0x90, n, 100}; A->on_midi(s, m, 3, 0); }
static void nof(synth_t *s, int n) { uint8_t m[3] = {0x80, n, 0};   A->on_midi(s, m, 3, 0); }
static double buf[2][SR * 4];
static void reseed(synth_t *s, int r) {          /* the engine seeds from its heap address: fix it, so a measurement repeats */
    s->grng = (r + 1) * 2654435761u; for (int i = 0; i < N_VOICES; i++) { voice_t *v = &s->v[i]; v->rng = (r * 8 + i + 1) * 0x9e3779b9u; v->tol_vcf = xf(&v->rng); v->tol_vca = xf(&v->rng); v->tol_saw = xf(&v->rng); }
}
static void run(synth_t *s, int n, int keep) {
    int16_t b[256]; for (int i = 0; i < n; i += 128) { A->render_block(s, b, 128);
        if (keep) for (int j = 0; j < 128 && i + j < n; j++) { buf[0][i+j] = b[2*j] / 32768.0; buf[1][i+j] = b[2*j+1] / 32768.0; } }
}
static double amp(double f, int n) {             /* windowed single-bin amplitude */
    double r = 0, q = 0, w = 0; for (int i = 0; i < n; i++) { double h = .5 - .5 * cos(2*M_PI*i/n), p = 2*M_PI*f*i/SR; r += h*buf[0][i]*cos(p); q += h*buf[0][i]*sin(p); w += h; }
    return 2 * hypot(r, q) / w;
}
static double peak(int n) { double m = 0; for (int c = 0; c < 2; c++) for (int i = 0; i < n; i++) if (fabs(buf[c][i]) > m) m = fabs(buf[c][i]); return m; }
static double kloud(int n) {                     /* BS.1770 K-weighted power of the loudest 200 ms, both channels */
    static double e[SR*4/441]; int f = n/441; memset(e,0,sizeof e);
    double K = tan(M_PI*1681.974/SR), Vh = pow(10,3.99984/20), Vb = pow(Vh,.499667), Q = .707175, d = 1+K/Q+K*K;
    double B[2][3] = {{(Vh+Vb*K/Q+K*K)/d, 2*(K*K-Vh)/d, (Vh-Vb*K/Q+K*K)/d}}, C[2][2] = {{2*(K*K-1)/d, (1-K/Q+K*K)/d}};
    K = tan(M_PI*38.1355/SR); Q = .500327; d = 1+K/Q+K*K; B[1][0] = 1; B[1][1] = -2; B[1][2] = 1; C[1][0] = 2*(K*K-1)/d; C[1][1] = (1-K/Q+K*K)/d;
    for (int c = 0; c < 2; c++) { double z[2][2] = {{0}}; for (int i = 0; i < f*441; i++) { double x = buf[c][i]; for (int k = 0; k < 2; k++) { double y = B[k][0]*x + z[k][0]; z[k][0] = B[k][1]*x - C[k][0]*y + z[k][1]; z[k][1] = B[k][2]*x - C[k][1]*y; x = y; } e[i/441] += x*x/441; } }
    double mx = 0; for (int i = 0; i + 20 <= f; i += 2) { double w = 0; for (int k = 0; k < 20; k++) w += e[i+k]/20; if (w > mx) mx = w; } return mx;
}
static double rms(int a, int b) { double e = 0; for (int i = a; i < b; i++) e += buf[0][i]*buf[0][i]; return sqrt(e / (b - a)); }
static double db(double x) { return 20 * log10(x + 1e-12); }
static double peakf(double lo, double hi, int n) { double b = 0, bf = 0; for (double f = lo; f < hi; f *= 1.002) { double a = amp(f, n); if (a > b) b = a, bf = f; }
    double c = bf; for (double f = c*.998; f < c*1.002; f *= 1.0001) { double a = amp(f, n); if (a > b) b = a, bf = f; } return bf; }

static void waves(void) {
    puts("-- waveforms (video 1: levels at the DCO-1 fundamental)");
    double h[3], f = 246.94; const char *w[3] = {"Saw","Square","Pulse"};
    for (int i = 0; i < 3; i++) { synth_t *s = mk(); A->set_param(s, "wave1", w[i]); non(s, 59); run(s, SR/2, 0); run(s, SR, 1); h[i] = db(amp(f, SR)); 
        if (i == 2) check("pulse h16 (4 kHz) re h1, dB (nearly flat)", db(amp(f*16, SR)) - h[2], -1.7, 1.5);
        A->destroy_instance(s); }
    check("square - saw, dB", h[1] - h[0], 1.9, .4); check("pulse - saw, dB (247 Hz)", h[2] - h[0], -19.0, 1.5);
    synth_t *s = mk(); A->set_param(s, "wave2", "Noise"); A->set_param(s, "src_mix", "10"); non(s, 59); run(s, SR/2, 0); run(s, SR, 1); double nz = db(rms(0, SR)); A->destroy_instance(s);
    check("noise - saw, dB rms", nz - (h[0] - .93), -14, 2);
}
static void filter(void) {
    puts("-- VCF laws");
    struct { double c, pf; int n; double hz; } t[] = {{4.1,0,60,390},{4.3,0,60,470},{6.4,0,60,2650}};   /* first: by the law, the resonance tests hang on it */
    for (int i = 0; i < 3; i++) { synth_t *s = mk(); char v[16]; snprintf(v,16,"%g",t[i].c); A->set_param(s,"cutoff",v); snprintf(v,16,"%g",t[i].pf); A->set_param(s,"key_follow",v);
        A->set_param(s,"resonance","10"); A->set_param(s,"wave2","Noise"); A->set_param(s,"src_mix","10"); non(s,t[i].n); run(s,SR,0); run(s,SR/4,1);
        double f = peakf(t[i].hz*.5,t[i].hz*2,SR/4); snprintf(v,16,"%.0f",t[i].hz); printf("       cutoff %.1f follow %.0f key %d:", t[i].c,t[i].pf,t[i].n); check("ring, cents from measured", 1200*log2(f/t[i].hz), 0, 300);   /* knob read to +-0.25 = 300 c */
        if (i == 0) { double a1 = 0, h2 = 0; for (int r = 0; r < 16; r++) {      /* the noise that starts the ring differs per take: average fixed takes */
                synth_t *z = mk(); reseed(z,r); A->set_param(z,"cutoff","4.1"); A->set_param(z,"resonance","10"); A->set_param(z,"wave2","Noise"); A->set_param(z,"src_mix","10"); non(z,62); run(z,SR,0); run(z,SR/4,1);
                double fz = peakf(t[0].hz*.5,t[0].hz*2,SR/4); double az = amp(fz,SR/4); a1 += db(az)/16; h2 += db(amp(2*fz,SR/4)/az)/16; A->destroy_instance(z); }
            check("resonance sine h2, dB", h2, -37, 4);
            synth_t *q = mk(); non(q,62); run(q,SR/2,0); run(q,SR/4,1); double sp = amp(293.66,SR/4)*M_PI/2; check("resonance sine re saw peak, dB", a1 - db(sp), -11.7, 2.5); A->destroy_instance(q); }
        A->destroy_instance(s); }
    double l[2]; for (int i = 0; i < 2; i++) { synth_t *s = mk(); A->set_param(s,"resonance",i?"10":"0"); non(s,54); run(s,SR,0); run(s,SR/2,1); l[i] = db(amp(185,SR/2)); A->destroy_instance(s); }
    check("bass at Resonance 10 re 0, dB", l[1]-l[0], -12, 3);
    synth_t *s = mk(); A->set_param(s,"cutoff","0"); non(s,54); run(s,SR/2,0); run(s,SR/4,1); double shut = db(rms(0,SR/4)); A->destroy_instance(s);
    check("Cutoff 0 silences a 185 Hz saw, dB", shut < -75 ? -75 : shut, -75, 3);
}
/* Reference numbers: Roland's program run in an 8031 emulator, read at the DAC (docs/jx3p-circuit.md). */
static void set(synth_t *s, const char *k, double x) { char v[24]; snprintf(v,24,"%.4f",x); A->set_param(s,k,v); }
/* Reference numbers: the main-board schematic solved with 2SC945s (docs/jx3p-circuit.md). */
static void parts(void) {
    puts("-- parts of the main board");
    struct { double m, d1, d2; } g[] = {{2,-.5,-23.1},{3.5,-2.4,-10.1},{5.5,-5.0,-5.4},{7.8,-10.4,-2.3},{8.5,-13.9,-1.5}};
    for (int i = 0; i < 5; i++) { synth_t *s = mk(); A->set_param(s,"src_mix","0"); non(s,60); run(s,4096,0); double r = s->mix_g1; char v[64]; snprintf(v,16,"%g",g[i].m); A->set_param(s,"src_mix",v); run(s,SR/4,0);
        snprintf(v,64,"Source Mix %.1f: DCO-1, dB",g[i].m); check(v, db(s->mix_g1/r), g[i].d1, .8); snprintf(v,64,"Source Mix %.1f: DCO-2, dB",g[i].m); check(v, db(s->mix_g2/r), g[i].d2, 1.6); A->destroy_instance(s); }
    check("Resonance 1: still shut, loop gain", reso_k(.1f), 0, .02); check("Resonance 6, loop gain", reso_k(.6f), 2.8, .1);
    double hz[] = {0,68,269,606,1279}, k[] = {0,1,2.5,5,10}; for (int i = 1; i < 5; i++) { synth_t *s = mk(); char v[40]; snprintf(v,16,"%g",k[i]); A->set_param(s,"hpf",v); non(s,60); run(s,SR/4,0); snprintf(v,40,"HPF %.1f, Hz",k[i]); check(v, -log1p(-s->sm.hp_g)*SR/(2*M_PI), hz[i], 4); A->destroy_instance(s); }
    double cv[] = {.05,.12,.3,.89}, dbv[] = {-42.7,-18.1,-6.1,4.8}; for (int i = 0; i < 4; i++) { char v[40]; snprintf(v,40,"VCA at CV %.2f, dB",cv[i]); check(v, db(vca_gain(cv[i])), dbv[i], i ? 1.3 : 3); }
}
static void envs(void) {
    puts("-- the program's laws");
    struct { double k, t; } a[] = {{2.008,.106},{2.52,.230},{5.0,.584},{8.0,1.88}};
    for (int i = 0; i < 4; i++) { synth_t *s = mk(); set(s,"attack",a[i].k); non(s,60); double t = 0; while (s->v[0].env < .97 && t < 5) { run(s,128,0); t += 128./SR; }
        char v[40]; snprintf(v,40,"Attack %.1f, s",a[i].k); check(v, t, a[i].t, a[i].t*.05 + .004); A->destroy_instance(s); }
    struct { const char *k; double v, tau; } d[] = {{"decay",2.52,.246},{"decay",5.0,.620},{"decay",10,4.14},{"release",4.0,.458},{"release",10,4.40}};
    for (int i = 0; i < 5; i++) { synth_t *s = mk(); set(s,d[i].k,d[i].v); int rel = i > 2; if (!rel) A->set_param(s,"sustain","0"); non(s,60); run(s, rel ? SR/2 : 1024, 0); if (rel) nof(s,60);
        run(s,512,0); double e0 = s->v[0].env, t = 0; while (s->v[0].env > e0*.3679 && t < 9) { run(s,128,0); t += 128./SR; } char v[40]; snprintf(v,40,"%s %.1f tau, s",d[i].k,d[i].v); check(v, t, d[i].tau, d[i].tau*.07 + .004); A->destroy_instance(s); }
    struct { double k, hz; } r[] = {{0,.128},{2.0,1.751},{4.96,3.979},{10,7.294}};
    for (int i = 0; i < 4; i++) { synth_t *s = mk(); set(s,"lfo_rate",r[i].k); non(s,60); double z0 = -1, z1 = 0; int c = 0; float p = 0; for (int q = 0; q < 24*SR/128; q++) { run(s,128,0); if (p < 0 && s->lfo_val >= 0) { z1 = q*128./SR; if (z0 < 0) z0 = z1; else c++; } p = s->lfo_val; }
        char v[40]; snprintf(v,40,"LFO Rate %.1f, Hz",r[i].k); check(v, c/(z1-z0), r[i].hz, r[i].hz*.02); A->destroy_instance(s); }
    { synth_t *s = mk(); A->set_param(s,"lfo_wave","Random"); set(s,"lfo_rate",7.56); non(s,60); int c = 0; float p = 9; for (int q = 0; q < 10*SR/128; q++) { run(s,128,0); c += s->lfo_val != p; p = s->lfo_val; } check("Pulsar's random steps a second (12.5 on tape)", c/10., 12.5, .4); A->destroy_instance(s); }
    { synth_t *s = mk(); A->set_param(s,"lfo_rate","5"); A->set_param(s,"lfo_pitch","8"); A->set_param(s,"fm_lfo1","On"); non(s,60); run(s,SR,0); double lo = 1e9, hi = 0; for (int q = 0; q < 400; q++) { run(s,128,0); double f = s->v[0].k_f1; if (f<lo) lo=f; if (f>hi) hi=f; }
      check("LFO Depth 8, semitones peak to peak", 12*log2(hi/lo), 2.86, .12); A->destroy_instance(s); }
    { synth_t *s = mk(); A->set_param(s,"lfo_pitch","10"); A->set_param(s,"fm_lfo1","On"); A->set_param(s,"lfo_wave","Square"); set(s,"lfo_delay",5.0); non(s,60); double t = 0, on = 0, full = 0; float T = .0114f / env_rate(.5f);
      while (t < 3) { run(s,128,0); t += 128./SR; double d = fabs(s->v[0].lfo_h); if (d > .01 && !on) on = t; if (d > .985 && !full) full = t; } check("LFO Delay 5: silence, then", on, T*.25, .04); check("  full depth at, s", full, T, .06); A->destroy_instance(s); }
    { synth_t *s = mk(); A->set_param(s,"cutoff","2"); A->set_param(s,"env_mod","5"); A->set_param(s,"env_pol","Neg"); A->set_param(s,"sustain","0"); set(s,"decay",3); non(s,60); run(s,256,0); double c0 = s->v[0].k_oct; run(s,2*SR,0); check("Neg ENV opens by ENV Mod as it falls, octaves", s->v[0].k_oct - c0, .5*.992*12, .3); A->destroy_instance(s); }
    { double o[2]; for (int i = 0; i < 2; i++) { synth_t *s = mk(); A->set_param(s,"cutoff","0"); A->set_param(s,"key_follow","10"); non(s, 48 + 12*i); run(s,2048,0); o[i] = s->v[0].k_oct; A->destroy_instance(s); } check("Pitch Follow 10, octaves an octave", o[1]-o[0], 1.116, .01); }
}
static void mods(void) {
    puts("-- wheels and MODS");
    int silent = 0, bend = 0; for (int p = 0; p < PRESET_COUNT; p++) { synth_t *s = A->create_instance(0,0); A->set_param(s,"preset",PRESETS[p].name); A->set_param(s,"drift","0"); A->set_param(s,"lfo_wave","Sine"); A->set_param(s,"lfo_rate","8"); A->set_param(s,"env_pitch","0"); A->set_param(s,"lfo_pitch","0"); non(s,60); run(s,4096,0); double f0 = s->v[0].k_f1, hi = 0;
        uint8_t w[3] = {0xB3,1,127}; A->on_midi(s,w,3,2); for (int i = 0; i < 200; i++) { run(s,128,0); if (s->v[0].k_f1 > hi) hi = s->v[0].k_f1; } if (fabs(12*log2(hi/f0) - .9) > .12) silent++;
        w[2] = 0; A->on_midi(s,w,3,2); uint8_t b[3] = {0xE3,127,127}; A->on_midi(s,b,3,2); run(s,4096,0); if (fabs(12*log2(s->v[0].k_f1/f0) - 2) > .05) bend++; A->destroy_instance(s); }
    check("patches where the mod wheel does nothing", silent, 0, 0); check("patches where the pitch wheel is not +-2", bend, 0, 0);
    const char *m[] = {"Off","VCF","VCA","Both"}; for (int i = 0; i < 4; i++) { double g[2], o[2]; for (int q = 0; q < 2; q++) { synth_t *s = mk(); A->set_param(s,"cutoff","2"); A->set_param(s,"env_mod","5"); A->set_param(s,"vca_level","10"); A->set_param(s,"velocity",m[i]); uint8_t e[3] = {0x90,60,(uint8_t)(q ? 127 : 1)}; A->on_midi(s,e,3,0); run(s,4096,0); g[q] = s->v[0].vca2; o[q] = s->v[0].k_oct; A->destroy_instance(s); }
        char v[64]; snprintf(v,64,"Velocity %s: soft / hard, volume CV",m[i]); check(v, g[0]/g[1], i & 2 ? .256 : 1, .01); snprintf(v,64,"Velocity %s: filter octaves between them",m[i]); check(v, o[1]-o[0], i & 1 ? 4.43 : 0, .15); }
    const char *am[] = {"0","7.5","10"}; for (int i = 0; i < 3; i++) { double g[2]; for (int q = 0; q < 2; q++) { synth_t *s = mk(); A->set_param(s,"vca_level","10"); A->set_param(s,"velocity","VCA"); A->set_param(s,"vel_amt",am[i]); uint8_t e[3] = {0x90,60,(uint8_t)(q ? 127 : 32)}; A->on_midi(s,e,3,0); run(s,8192,0); g[q] = s->v[0].vca2; A->destroy_instance(s); }
        char v[64]; snprintf(v,64,"Velocity Amount %s: a quarter-strength hit",am[i]); check(v, g[0]/g[1], i == 0 ? 1 : i == 1 ? .439 : .252, .01); }
    for (int i = 0; i < 3; i++) { synth_t *s = mk(); A->set_param(s,"chorus","I"); if (i) A->set_param(s,"cho_speed", i == 1 ? "6.25" : "10"); non(s,60); run(s,128,0); double p = s->cho_ph; run(s,12800,0); double d = s->cho_ph - p; if (d < 0) d += 1; check(i == 0 ? "Chorus Speed as built, Hz" : i == 1 ? "Chorus Speed 6.25 = twice" : "Chorus Speed 10, Hz (wraps)", i == 2 ? fmod(d,1) : d*SR/12800, i == 0 ? .482 : i == 1 ? .964 : fmod(.482*16*12800/SR,1), .01); A->destroy_instance(s); }
}
static double kink(int a, int b) { double m = 0; for (int i = a; i < b; i++) { double d = fabs(buf[0][i+3] - 3*buf[0][i+2] + 3*buf[0][i+1] - buf[0][i]); if (d > m) m = d; } return m; }   /* a click on a dark sound */
static void switches(void) {
    enum { W = 69*128 };                         /* whole blocks: the two halves must join */
    puts("-- switches and waking");
    const char *k[4][3] = {{"chorus","I","II"},{"chorus","II","I"},{"chorus","I","Off"},{"poly","Unison","Mono"}};
    for (int i = 0; i < 4; i++) { double worst = -200; for (int r = 0; r < 4; r++) { synth_t *s = mk(); reseed(s, r); A->set_param(s,"cutoff","3"); A->set_param(s,k[i][0],k[i][1]); non(s,48); run(s,SR/2 + 700*r,0); run(s,W,1);
            double e[3]; for (int j = 0; j < 3; j++) e[j] = buf[0][W-3+j]; A->set_param(s,k[i][0],k[i][2]); run(s,W,1); memmove(buf[0]+3,buf[0],W*sizeof(double)); memcpy(buf[0],e,sizeof e); double w = db(kink(0,W)); if (w > worst) worst = w; A->destroy_instance(s); }
        char v[64]; snprintf(v,64,"%s %s to %s: click, dB full scale",k[i][0],k[i][1],k[i][2]); check(v, worst, -90, 30);   /* the corner of a 10 ms fade over 5.5 dB is -63 */ }
    synth_t *s = A->create_instance(0,0); A->set_param(s,"preset","A13 Chime"); non(s,60); run(s,SR/4,0); nof(s,60); int n = 0; while (s->idle_n <= IDLE_SAMPLES && n++ < 60) run(s,SR,0); run(s,1280,0); check("falls asleep, s", n, 30, 30);
    A->set_param(s,"preset","C5"); run(s,1280,0); non(s,60); run(s,128,0); check("first note after a patch change: cutoff already there", s->sm.cutoff, s->cutoff, .001); check("  and DCO-2 fine", s->sm.fine2, s->fine2, .05); check("  and the level", s->sm.volume, s->volume * pow(10, s->trim/20), .002); A->destroy_instance(s);
}
static void robust(void) {
    puts("-- robustness"); { int k = 0; for (int p = 0; p < PRESET_COUNT; p++) { const preset_t *q = &PRESETS[p]; const float x[] = {q->mix,q->lfoP,q->envP,q->hpf,q->cut,q->res,q->lfoM,q->envM,q->kf,q->a,q->d,q->su,q->re,q->lrate,q->ldel,q->lvl};
        int z = q->r1 < 0 || q->r1 > 2 || q->r2 < 0 || q->r2 > 2 || q->w1 < 0 || q->w1 > 2 || q->w2 < 0 || q->w2 > 3 || q->xm < 0 || q->xm > 2 || fabsf(q->tune2) > 12 || fabsf(q->fine2) > 50; for (unsigned i = 0; i < sizeof x / sizeof *x; i++) z |= x[i] < 0 || x[i] > 1;
        if (z) { printf("       %s\n", q->name); k++; } } check("presets the JX panel cannot set", k, 0, 0); if (k) exit(1); }
    int bad = 0; double worst = 0; char st[8192], st2[8192];
    for (int p = 0; p < PRESET_COUNT; p++) { synth_t *s = A->create_instance(0,0); A->set_param(s,"preset",PRESETS[p].name); int n[6] = {36,48,55,60,64,96}; for (int i = 0; i < 6; i++) non(s,n[i]); 
        for (int r = 0; r < 2; r++) { run(s,SR/2,1); for (int i = 0; i < SR/2; i++) { double a = fabs(buf[0][i]); if (a > worst) worst = a; } for (int i = 0; i < 6; i++) nof(s,n[i]); }
        for (int i = 0; i < 6; i++) for (int j = 0; j < 4; j++) if (!isfinite(*(volatile float*)&s->v[i].s[j]) || fabsf(s->v[i].s[j]) > 20) bad++;
        A->get_param(s,"state",st,sizeof st); synth_t *q = A->create_instance(0,0); A->set_param(q,"state",st); A->get_param(q,"state",st2,sizeof st2); if (strcmp(st,st2)) { bad++; printf("state differs: %s\n", PRESETS[p].name); }
        A->destroy_instance(q); A->destroy_instance(s); }
    { synth_t *q = A->create_instance(0,0), *z = A->create_instance(0,0); static char st[8192]; A->set_param(q,"preset","C5"); A->get_param(q,"state",st,sizeof st); A->set_param(z,"state",st);
      check("patch trim survives save and load (dB)", z->trim, q->trim, .006); char *e = strstr(st,",\"trim\""); if (e) { char *g = strchr(e+1,','); memmove(e,g,strlen(g)+1); } A->set_param(z,"state",st);
      check("a set saved before the trim keeps its level", z->trim, 0, 0); A->destroy_instance(q); A->destroy_instance(z); }
    check("presets with a bad voice or state round trip", bad, 0, 0); check("loudest sample", worst, .9, .1001);
    bad = 0; uint32_t g = 12345; for (int k = 0; k < 120; k++) { synth_t *s = A->create_instance(0,0); for (unsigned i = 0; i < sizeof PANEL_KEYS/sizeof PANEL_KEYS[0]; i++) A->set_param(s,PANEL_KEYS[i], xs(&g)&1 ? "10" : "0"); 
        char v[4]; const char *e[] = {"wave1","wave2","xmod","lfo_wave","chorus","range1","range2","env_pol","fm_env2"}; for (int i = 0; i < 9; i++) { snprintf(v,4,"%u",xs(&g)%3); A->set_param(s,e[i],v); }
        A->set_param(s,"volume","10"); for (int i = 0; i < 6; i++) non(s, 24 + xs(&g)%84); run(s,SR/4,1); for (int i = 0; i < 6; i++) if (fabsf(s->v[i].s[3]) > 50 || s->v[i].s[3] != s->v[i].s[3]) bad++; A->destroy_instance(s); }
    check("knob corners that blow up", bad, 0, 0);
    synth_t *s = A->create_instance(0,0); A->set_param(s,"state","{\"panel\":\"10\",\"preset\":\"65 Init\",\"cutoff\":\"5.0\",\"lfo_rate\":\"6.0\"}");
    check("old set: Cutoff 5.0 keeps its Hz", CUT_F0*pow(2,DAC_OCT*KNOB_DAC*s->cutoff), 60*pow(2,4.5), 8); check("old set: LFO 6.0 keeps its Hz", lfo_step(s->lfo_rate)/.0228, .05*pow(600,.6), .05);
    A->set_param(s,"state","{\"panel\":\"10\",\"preset\":\"33 C1\",\"cutoff\":\"5.3500\"}"); check("old set on C1: becomes A1, tape value kept", s->cutoff + 10*s->preset, .5354, .0011);
    A->set_param(s,"state","{\"panel\":\"10\",\"law\":\"2\",\"preset\":\"40 C8\",\"env_pol\":\"Neg\",\"env_mod\":\"3.0\",\"cutoff\":\"8.0\",\"attack\":\"4.7\"}"); check("law 2 set: Neg ENV, resting cutoff kept", s->cutoff, .5, .0006); { synth_t *q = A->create_instance(0,0); A->set_param(q,"state","{\"panel\":\"10\",\"law\":\"3\",\"preset\":\"33 Init\",\"src_mix\":\"3.0\",\"resonance\":\"5.0\"}"); non(q,60); run(q,4096,0);
      double b2 = 9.4*.3, i1 = fmin(1,(8.33-b2-.6)/4.5), i2 = (b2-.6)/4.5; i1 = fmin(i1, 1); check("law 3 set: same DCO balance, dB", db(q->mix_g2/q->mix_g1), db(i2/(120+56*i2)*(120+56*i1)/i1), .1); check("law 3 set: same loop gain", reso_k(q->resonance), 2.4, .05); A->destroy_instance(q); }
    check("law 2 set: attack kept, s", .0057/env_rate(s->attack), .44, .03); A->destroy_instance(s);
}
static void cpu(void) {
    synth_t *s = A->create_instance(0,0); A->set_param(s,"preset","A1 String I"); A->set_param(s,"resonance","5"); A->set_param(s,"wave2","Pulse"); for (int i = 0; i < 6; i++) non(s,60+4*i); run(s,SR/2,0);
    clock_t t = clock(); run(s,SR*8,0); printf("-- CPU here: %.1f us per 128-frame block (6 voices, chorus)\n", 1e6*(clock()-t)/CLOCKS_PER_SEC/(SR*8/128.)); A->destroy_instance(s);
}
int main(int c, char **v) {
    A = move_plugin_init_v2(0);
    if (c > 4 && !strcmp(v[1],"wav")) {
        synth_t *s = A->create_instance(0,0); A->set_param(s,"preset",v[3]); int i = 5; for (; i < c && strcmp(v[i],"--"); i++) { char *e = strchr(v[i],'='); *e = 0; A->set_param(s,v[i],e+1); } 
        for (i++; i < c; i++) non(s, atoi(v[i]));
        int n = (int)(atof(v[4])*SR/128)*128, by = n*4, x; short h; FILE *f = fopen(v[2],"wb");
        fwrite("RIFF",1,4,f); x = 36+by; fwrite(&x,4,1,f); fwrite("WAVEfmt ",1,8,f); x = 16; fwrite(&x,4,1,f); h = 1; fwrite(&h,2,1,f); h = 2; fwrite(&h,2,1,f); x = SR; fwrite(&x,4,1,f); x = SR*4; fwrite(&x,4,1,f); h = 4; fwrite(&h,2,1,f); h = 16; fwrite(&h,2,1,f); fwrite("data",1,4,f); fwrite(&by,4,1,f);
        int16_t b[256]; for (int k = 0; k < n/128; k++) { A->render_block(s,b,128); fwrite(b,4,128,f); } fclose(f); return 0;
    }
    if (c > 3 && !strcmp(v[1],"level")) {       /* level FROM TO: loudness (LKFS, loudest 200 ms) and peak of five ways of playing, for tests/level.py */
        const int play[5][4] = {{36,0},{48,0},{60,0},{55,60,64,0},{67,72,76,0}};
        for (int p = atoi(v[2]); p < atoi(v[3]) && p < PRESET_COUNT; p++) { printf("%d|%s|%.2f", p, PRESETS[p].name, PRESETS[p].trim);
            for (int q = 0; q < 5; q++) { double st = 0, pk = 0; for (int r = 0; r < 10; r++) {
                synth_t *s = A->create_instance(0,0); reseed(s, r); A->set_param(s,"preset",PRESETS[p].name); run(s, 128*(40 + 37*r), 0); int m = 0; while (play[q][m]) m++;
                if (PRESETS[p].poly != POLY_6) m = 1; for (int i = 0; i < m; i++) non(s, play[q][i]); int n = PRESETS[p].a > .6f ? SR*4 : SR*2; run(s, n, 1); st += kloud(n); double x = peak(n); if (x > pk) pk = x; A->destroy_instance(s); }
                printf("|%.2f|%.3f", 10*log10(st/10 + 1e-12) - .691, pk); } printf("\n"); }
        return 0;
    }
    if (c > 1 && !strcmp(v[1],"loud")) {        /* loudest 50 ms, peak, spectral centroid-free: level sheet of every patch */
        for (int p = 0; p < PRESET_COUNT; p++) { double st = 0, pk = 0; for (int r = 0; r < 4; r++) { synth_t *s = A->create_instance(0,0); A->set_param(s,"preset",PRESETS[p].name);
            int m = PRESETS[p].poly == POLY_6 ? 3 : 1, nn[3] = {60,64,67}; for (int i = 0; i < m; i++) non(s,nn[i]); run(s,SR*3/2,1); double mx = 0; for (int i = 0; i + 2205 <= SR*3/2; i += 735) { double q = rms(i,i+2205); if (q > mx) mx = q; } st += mx/4;
            for (int i = 0; i < SR*3/2; i++) if (fabs(buf[0][i]) > pk) pk = fabs(buf[0][i]);
            A->destroy_instance(s); } printf("%s|%.4f|%.3f|%.3f\n", PRESETS[p].name, st, pk, PRESETS[p].lvl); }
        return 0;
    }
    waves(); filter(); parts(); envs(); mods(); switches(); robust(); cpu(); printf("%s\n", fails ? "FAILED" : "all checks passed"); return fails != 0;
}
