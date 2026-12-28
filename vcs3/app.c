/* SPDX-License-Identifier: MPL-2.0 */
/* VCS 3: drie oscillatoren, ruis, ringmodulator, trapezium-envelope, resonant filter, galm,
 * met een 9x9 matrix en exponentiele FM. Monofoon. v1.4.0: joystick met ANGLE + TILT, en een aparte FX-pagina
 * (knop FX) met een stereo ping-pong delay. v1.5.0: snellere vernier-knoppen en een nieuwe standaardpatch
 * (droge houten ratel). v1.5.1: nieuwe standaardpatch in de stijl van Jean-Michel Jarre (Oxygene): zuiver, zwevend,
 * zonder ruis, met een ruime stereo ping-pong delay. Alles intern op 88,2 kHz (2x oversampling).
 * v1.6.0: de klankvorming volgt de schema's uit het EMS VCS3 service manual (PC-board A, B en C). Geen
 * fabrieksklank meer: zonder opgeslagen patch staan de verniers op 500, al het andere op nul, en zit er geen pin in de matrix.
 * Alle namen beginnen met vc_ of VC_: de app wordt in een "unity build" met het platform samengevoegd. */
#include "fastmath.h"

#define VC_VERSION "1.10.1"
#define VC_MAGIC 0x44523409u
#define VC_MAGIC_V16 0x44523408u                 /* v1.5.1 - v1.8.0: zelfde indeling, oude knopschaal; wordt omgerekend */
#define VC_MAGIC_V15 0x44523407u                 /* v1.5.0: de standaardpatch is nieuw, dus die opslag wordt niet meer geladen */
#define VC_JOY_TILT_DEF 85                       /* standaard TILT: 85% van de baan (zoals v1.2.0) */
#define VC_MAGIC_V12 0x44523405u                 /* instellingen van v1.2.x: worden bij het laden omgezet */
#define VC_MAGIC_V11 0x44523404u                 /* instellingen van v1.1.x: idem */
enum { VC_SIN, VC_TRI, VC_SAW, VC_SQR };
enum { S_O1, S_O2, S_O3, S_NOI, S_RING, S_ENV, S_FLT, S_JX, S_JY, NSRC };            /* bronnen (rijen) */
enum { D_O1, D_O2, D_O3, D_CUT, D_FIN, D_OUT, D_AMP, D_RNG, D_MTR, NDST };            /* bestemmingen (kolommen) */
enum { PG_O1, PG_O2, PG_O3, PG_MIX, PG_FLT, PG_ENV, PG_JOY, PG_MTX, NPAGE };
#define VC_FS 88200.0f

static struct {
    uint32_t magic;
    int8_t v[7][4];
    int8_t m[NSRC][NDST];
    int16_t vern[3];                           /* de drie vernier-dials: 0..999 */
    int8_t octave, loop;
    int16_t jang;                              /* joystick-hoek 0..359 (v1.2.0) */
    int8_t jtilt;                              /* joystick-kanteling -100..+100 (v1.4.0) */
    uint8_t fx_on;                             /* ping-pong delay aan/uit (v1.4.0) */
    int8_t fx[4];                              /* delay: MIX 0..100, TIME 0..100, FDBK 0..90, TONE 0..100 */
    uint8_t rsv[2];
} vc_set;

typedef struct {                               /* de indeling van v1.1.x / v1.2.x, alleen om oude patches in te lezen */
    uint32_t magic;
    int8_t v[7][4];
    int8_t m[NSRC][NDST];
    int16_t vern[3];
    int8_t octave, loop;
    int16_t jang;
} vc_old_t;

typedef struct { const char *name; int8_t lo, hi, def; } vc_par_t;
static const vc_par_t VC_PAR[7][4] = {
    {{"FREQ", 0, 0, 0},     {"SHAPE", 0, 3, 0}, {"FINE", -99, 99, 0}, {"KEY", 0, 1, 0}},
    {{"FREQ", 0, 0, 0},     {"SHAPE", 0, 3, 0}, {"FINE", -99, 99, 0}, {"KEY", 0, 1, 0}},
    {{"FREQ", 0, 0, 0},     {"SHAPE", 0, 3, 0}, {"FINE", -99, 99, 0}, {"LFO", 0, 1, 0}},
    {{"COLOR", 0, 100, 0}, {"REVERB", 0, 100, 0},  {"DECAY", 0, 100, 0}, {"LEVEL", 0, 100, 0}},
    {{"CUTOFF", 0, 100, 0}, {"RESON", 0, 100, 0},  {"KEY", 0, 100, 0},  {"-", 0, 0, 0}},
    {{"ATTACK", 0, 100, 0}, {"ON", 0, 100, 0},    {"DECAY", 0, 100, 0},  {"OFF", 0, 100, 0}},
    {{"ANGLE", 0, 0, 0},   {"-", 0, 0, 0},          {"-", 0, 0, 0},          {"-", 0, 0, 0}},
};
static const char *const VC_WAVE[4] = {"SIN", "TRI", "SAW", "SQR"};
static const char *const VC_SRC[NSRC] = {"OSC1", "OSC2", "OSC3", "NOISE", "RING", "TRAP", "FILT", "JOY X", "JOY Y"};
static const char *const VC_DST[NDST] = {"OSC1 FREQ", "OSC2 FREQ", "OSC3 FREQ", "CUTOFF", "FILTER IN", "OUTPUT", "LEVEL", "RING IN", "METER"};
static const char *const VC_DST_S[NDST] = {"F1", "F2", "F3", "CUT", "IN", "OUT", "LVL", "RNG", "MTR"};

/* ------------------------------------------------------------------ geluid --- */
static volatile int32_t vc_note = -1, vc_pitch = 60;
static volatile int vc_drone;
static float vc_ph[3], vc_src[NSRC], vc_jx, vc_jy;
static float vc_sq_lp[3];                      /* stijgtijd van de blokgolf */
static float vc_nz_hf, vc_nz_lp;               /* ruis: toonnetwerk */
static float vc_fs[4], vc_fb_lp, vc_lad_dc;               /* diode-ladder: vier condensatoren + koppel-C in de terugkoppeling */
static float vc_ring_dc;
static float vc_out_lp, vc_out_dc;             /* uitgangsversterker */
static float vc_env, vc_meter;
static int vc_stage, vc_was_gate;
static uint32_t vc_cnt, vc_rng = 22222u;
#define VC_NSCOPE 220
static int8_t vc_scope[VC_NSCOPE];
static uint32_t vc_scope_i;

/* ---------------------------------------------------------------- schakeling --- */
/* zachte begrenzer (Pade-benadering van tanh): een deling, geen reeksen */
static inline float vc_sat(float x)
{
    x = fm_clampf(x, -3.0f, 3.0f);
    return x * (27.0f + x * x) / (27.0f + 9.0f * x * x);
}

static inline float vc_dsat(float x)           /* helling van vc_sat */
{
    float q;
    x = fm_clampf(x, -3.0f, 3.0f);
    q = (x * x - 9.0f) / (x * x + 3.0f);
    return q * q * (1.0f / 9.0f);
}

/* Osc-vormer (pag. 1): driehoek via weerstand in D34-D41 (2 + 2 diodes antiparallel) met R206 ernaast. De kromme
 * wordt bij het opstarten een keer uitgerekend; in de audiolus is het alleen een tabel met interpolatie. */
#define VC_SH_N 256
static float vc_shaper[VC_SH_N + 1];

static void vc_shaper_init(void)
{
    const float nvt = 0.096f;                  /* twee 1N4148 in serie: 2 x n x Vt */
    const float is2 = 5.0e-9f;                 /* 2 x Is */
    const float g_lin = 1.0f / 68000.0f;       /* R206 */
    const float r_src = 27000.0f;              /* R207: bronweerstand van de stroom */
    const float drive = 1.9f;                  /* PR17 "sine shape": hoe ver de diodes in geleiding komen (V piek) */
    const float bias = 0.035f;                 /* kleine onbalans van de afregeling: wat even harmonischen */
    float lo, hi, v, mid;
    int i, it;
    for (i = 0; i <= VC_SH_N; i++) {
        float vin = drive * (2.0f * (float)i / (float)VC_SH_N - 1.0f + bias);
        lo = -1.0f; hi = 1.0f;
        for (it = 0; it < 24; it++) {          /* bisectie: (vin - v) / R = v / R206 + diodestroom */
            v = 0.5f * (lo + hi);
            mid = fm_expf(v / nvt);
            if ((vin - v) / r_src > v * g_lin + is2 * 0.5f * (mid - 1.0f / mid)) lo = v; else hi = v;
        }
        vc_shaper[i] = 0.5f * (lo + hi);
    }
    {                                          /* normeren: piek-piek = 2, gemiddelde 0 */
        float a = vc_shaper[0], b = vc_shaper[VC_SH_N], mean = 0.0f;
        for (i = 0; i <= VC_SH_N; i++) vc_shaper[i] = (vc_shaper[i] - 0.5f * (a + b)) * (2.0f / (b - a));
        for (i = 0; i < VC_SH_N; i++) mean += vc_shaper[i] / (float)VC_SH_N;
        for (i = 0; i <= VC_SH_N; i++) vc_shaper[i] -= mean;
    }
}

static inline float vc_shape_sine(float tri)    /* tri: -1..1 */
{
    float x = fm_clampf((tri + 1.0f) * (0.5f * (float)VC_SH_N), 0.0f, (float)VC_SH_N - 0.001f);
    int i = (int)x;
    return vc_shaper[i] + (x - (float)i) * (vc_shaper[i + 1] - vc_shaper[i]);
}

/* Diode-ladder (pag. 6, D10-D23, C33-C36). Halve schakeling: vier knopen met gelijke C, onderaan (C36) de stroom uit
 * Q22/Q25, een diode tussen de knopen en DRIE diodes (D10-D12) van C33 naar AC-massa. Trapeziumregel, opgelost als
 * een tridiagonaal stelsel zonder vertraging. g is zo geschaald dat de zelfoscillatie op fc ligt. */
#define VC_LAD_W180 0.973082f                  /* fase -180 graden bij deze (genormeerde) frequentie */
#define VC_LAD_GAIN 18.0f                      /* geijkt: zelfoscillatie 1,5 Vpp bij RESON 100 */
#define VC_LAD_KOSC 29.4513f                   /* lusversterking waarbij hij gaat zingen */
typedef struct { float g, d1, d2, d3, d4, b1, b2, b3, b4, gg; } vc_lad_t;

static void vc_lad_set(vc_lad_t *c, float fc)
{
    float g = fm_tanf(FM_PI * fm_clampf(fc, 5.0f, 36000.0f) / VC_FS) * (1.0f / VC_LAD_W180);
    c->g = g;
    c->d1 = 1.0f / (1.0f + g * (4.0f / 3.0f));       c->b1 = g * c->d1;
    c->d2 = 1.0f / (1.0f + 2.0f * g - g * c->b1);    c->b2 = g * c->d2;
    c->d3 = 1.0f / (1.0f + 2.0f * g - g * c->b2);    c->b3 = g * c->d3;
    c->d4 = 1.0f / (1.0f + g - g * c->b3);           c->b4 = g * c->d4;
    c->gg = c->b1 * c->b2 * c->b3 * c->b4 * (1.0f / 3.0f);
}

/* x: ingang, k: terugkoppeling (Q26). Geeft het signaal op C33 (door de differentiele versterker Q27-Q31). */
static inline float vc_lad_run(const vc_lad_t *c, float x, float k)
{
    float a1 = vc_fs[0] * c->d1;
    float a2 = (vc_fs[1] + c->g * a1) * c->d2;
    float a3 = (vc_fs[2] + c->g * a2) * c->d3;
    float a4 = (vc_fs[3] + c->g * a3) * c->d4;
    float s = (a1 + c->b1 * (a2 + c->b2 * (a3 + c->b3 * a4))) * (1.0f / 3.0f);
    float y = (s + c->gg * (x + k * vc_fb_lp)) / (1.0f + c->gg * k);   /* eerste schatting van de uitgang */
    float u = 0.0f, v1, v2, v3, v4;
    const float off = vc_sat(0.18f);
    int it;
    for (it = 0; it < 3; it++) {               /* Newton: y = s + gg * u(y). Alleen wisselspanning komt terug (C38) */
        float fa = k * (y - vc_fb_lp) + 0.18f;
        float fb = x - (vc_sat(fa) - off);     /* FET: scheve verzadiging */
        u = vc_sat(fb);                        /* ingangspaar Q22 / Q25 */
        y -= (y - s - c->gg * u) / (1.0f + c->gg * k * vc_dsat(fa) * vc_dsat(fb));
    }
    v4 = a4 + c->b4 * u;
    v3 = a3 + c->b3 * v4;
    v2 = a2 + c->b2 * v3;
    v1 = a1 + c->b1 * v2;
    vc_fs[0] = fm_clampf(2.0f * v1 - vc_fs[0], -8.0f, 8.0f);
    vc_fs[1] = fm_clampf(2.0f * v2 - vc_fs[1], -8.0f, 8.0f);
    vc_fs[2] = fm_clampf(2.0f * v3 - vc_fs[2], -8.0f, 8.0f);
    vc_fs[3] = fm_clampf(2.0f * v4 - vc_fs[3], -8.0f, 8.0f);
    y = v1 * (1.0f / 3.0f);
    vc_fb_lp += 0.00219f * (y - vc_fb_lp);                            /* C38 47 nF met R89 // R90: 31 Hz */
    return y;
}

/* Veer-galm (pag. 9): aandrijfversterker (IC1), twee veren met dispersie (allpass-ketens: de "boing"), opnemer.
 * Band ca. 120 Hz - 4,5 kHz. Loopt op 44,1 kHz. */
#define VC_SP_A 1453                           /* ca. 33 ms */
#define VC_SP_B 1811                           /* ca. 41 ms */
#define VC_SP_AP 12                            /* allpass-trappen per veer */
typedef struct { float lp, ap[VC_SP_AP]; int i; } vc_spring_t;
static float vc_spa[VC_SP_A], vc_spb[VC_SP_B];
static vc_spring_t vc_sa, vc_sb;
static float vc_sp_hp, vc_sp_in, vc_sp_out;

static inline float vc_spring(vc_spring_t *s, float *buf, int n, float x, float fb, float coef)
{
    float y = buf[s->i];
    int k;
    for (k = 0; k < VC_SP_AP; k++) {           /* eerste-orde allpass in cascade */
        float o = s->ap[k] - coef * y;
        s->ap[k] = (y + coef * o + 1e-18f) - 1e-18f;
        y = o;
    }
    s->lp += 0.45f * (y - s->lp);              /* demping: elke rondgang wordt doffer */
    buf[s->i] = (x - s->lp * fb + 1e-18f) - 1e-18f;
    if (++s->i >= n) s->i = 0;
    return y;
}

/* stereo ping-pong delay op het eindsignaal (44,1 kHz): 16-bit stereo ringbuffer, 2 x 66 kB.
 * L-buffer krijgt het ingangssignaal + de teruggekoppelde R, R-buffer krijgt de teruggekoppelde L:
 * de echo's springen dus links - rechts - links ... Tone = low-pass op de herhalingen. */
#define VC_OUT_FS 44100.0f
#define VC_DLY_N 33100                          /* > 750 ms (33075 samples) + interpolatie */
static int16_t vc_dly_l[VC_DLY_N] PLAT_POOL, vc_dly_r[VC_DLY_N] PLAT_POOL;   /* 132 kB: in het .pool-geheugen, niet in .bss */
static int vc_dly_w;
static float vc_dly_t = 2646.0f, vc_fx_g, vc_fx_lpl, vc_fx_lpr;
static struct { int on; float mix, dt, fb, a; } vc_fxp;

static float vc_fx_ms(int k) { return 60.0f + 6.9f * (float)k; }        /* TIME 0..100 -> 60..750 ms */

static void vc_fx_prepare(void)
{
    float t = (float)vc_set.fx[3] * 0.01f;
    vc_fxp.on = vc_set.fx_on ? 1 : 0;
    vc_fxp.mix = (float)vc_set.fx[0] * 0.01f;
    vc_fxp.dt = vc_fx_ms(vc_set.fx[1]) * (VC_OUT_FS / 1000.0f);
    vc_fxp.fb = (float)vc_set.fx[2] * 0.01f;
    vc_fxp.a = 0.04f + 0.96f * t * t;           /* TONE 0: ca. 270 Hz, 65%: ca. 3 kHz, 100%: open */
}

static inline float vc_dread(const int16_t *b, float rp)
{
    int i0 = (int)rp, i1;
    if (i0 >= VC_DLY_N) i0 -= VC_DLY_N;                                  /* rp kan na het afronden net op N uitkomen */
    i1 = i0 + 1;
    float f = rp - (float)i0, x0 = (float)b[i0];
    if (i1 >= VC_DLY_N) i1 = 0;
    return (x0 + f * ((float)b[i1] - x0)) * (1.0f / 32000.0f);
}

static inline void vc_fx_run(float y, float *ol, float *orr)
{
    float rp, dl, dr, wl, wr, wet, dry;
    vc_dly_t += 0.0004f * (vc_fxp.dt - vc_dly_t);                       /* gladgestreken: geen klikken bij TIME */
    vc_fx_g += 0.002f * ((vc_fxp.on ? 1.0f : 0.0f) - vc_fx_g);
    if (!vc_fxp.on && vc_fx_g < 0.001f) {                                /* uit: bypass, de buffer loopt leeg */
        vc_dly_l[vc_dly_w] = 0; vc_dly_r[vc_dly_w] = 0;
        vc_fx_lpl = 0.0f; vc_fx_lpr = 0.0f;
        if (++vc_dly_w >= VC_DLY_N) vc_dly_w = 0;
        *ol = y; *orr = y;
        return;
    }
    rp = (float)vc_dly_w - vc_dly_t;
    if (rp < 0.0f) rp += (float)VC_DLY_N;
    dl = vc_dread(vc_dly_l, rp);
    dr = vc_dread(vc_dly_r, rp);
    vc_fx_lpl += vc_fxp.a * (dl - vc_fx_lpl);
    vc_fx_lpr += vc_fxp.a * (dr - vc_fx_lpr);
    wl = (vc_fxp.on ? y : 0.0f) + vc_fxp.fb * vc_fx_lpr;                 /* R -> L */
    wr = vc_fxp.fb * vc_fx_lpl;                                          /* L -> R */
    vc_dly_l[vc_dly_w] = (int16_t)(fm_clampf(wl, -1.0f, 1.0f) * 32000.0f);
    vc_dly_r[vc_dly_w] = (int16_t)(fm_clampf(wr, -1.0f, 1.0f) * 32000.0f);
    if (++vc_dly_w >= VC_DLY_N) vc_dly_w = 0;
    wet = vc_fxp.mix * vc_fx_g;
    dry = y * (1.0f - 0.3f * wet);
    *ol = dry + vc_fx_lpl * wet;
    *orr = dry + vc_fx_lpr * wet;
}

static inline float vc_blep(float t, float dt)
{
    if (t < dt) { t /= dt; return t + t - t * t - 1.0f; }
    if (t > 1.0f - dt) { t = (t - 1.0f) / dt; return t * t + t + t + 1.0f; }
    return 0.0f;
}

/* de drie oscillatoren. SIN: driehoek door de diodevormer. SAW: de integrator is niet helemaal lineair (bol).
 * TRI: gelijkgerichte zaagtand met een afgeronde top en een kleine scheefstand ("waveform shape adjust", per
 * oscillator anders: R226/R228 en R261/R262). SQR: hysterese-schakelaar met een eindige stijgtijd. */
static const float VC_TRIM[3] = {0.020f, 0.045f, -0.035f};
static const float VC_RAMP[3] = {0.6667f, 1.0f, 1.0f};

static inline float vc_osc(int k, float inc, int wave)
{
    float t, s, dt = fm_clampf(inc, 0.000001f, 0.45f);
    t = vc_ph[k] + dt;
    if (t >= 1.0f) t -= 1.0f;
    vc_ph[k] = t;
    /* niveaus (EMS service manual): sinus 2 Vpp, zaag OSC1 2 Vpp, zaag/driehoek OSC2-3 3 Vpp, blok 2 Vpp */
    if (wave == VC_SIN) return 0.6667f * vc_shape_sine(4.0f * fm_fabsf(t - 0.5f) - 1.0f);
    if (wave == VC_TRI) {
        s = 4.0f * fm_fabsf(t - 0.5f) - 1.0f;
        s *= 1.06f - 0.06f * s * s;
        return (s + VC_TRIM[k] * (s * s - 0.3333f)) * VC_RAMP[k];
    }
    if (wave == VC_SAW) {
        s = 2.0f * t - 1.0f - vc_blep(t, dt);
        return (s + 0.07f * (0.6667f - fm_minf(s * s, 1.0f))) * VC_RAMP[k];
    }
    s = t < 0.5f ? 1.0f : -1.0f;
    s += vc_blep(t, dt);
    t += 0.5f;
    if (t >= 1.0f) t -= 1.0f;
    s -= vc_blep(t, dt);
    vc_sq_lp[k] += 0.76f * (s - vc_sq_lp[k]);
    return 0.6667f * vc_sq_lp[k];
}

static float vc_hz_inc(float semis)             /* fasestap per stap bij 88,2 kHz; semis t.o.v. A4 */
{
    return 440.0f / VC_FS * fm_exp2f(semis / 12.0f);
}

/* trapezium-tijden volgens de EMS-servicehandleiding: ATTACK 2 ms - 1 s, ON 0 - 2,5 s, DECAY 3 ms - 15 s,
 * OFF 10 ms - 5 s met op de uiterste stand "off" (niet vanzelf herhalen) */
enum { E_ATT, E_ON, E_DEC, E_OFF };
static float vc_env_s(int e, int knob)
{
    float k = (float)knob;
    if (e == E_ATT) return 0.002f * fm_exp2f(k * 0.089658f);
    if (e == E_ON) return 2.5f * (fm_exp2f(k * 0.1f) - 1.0f) / 1023.0f;
    if (e == E_DEC) return 0.003f * fm_exp2f(k * 0.122877f);
    return 0.010f * fm_exp2f(k * 0.089658f);
}

static void vc_midi_in(void)
{
    uint32_t pkt;
    int port;
    while (plat_midi_in(&pkt, &port)) {
        uint32_t st = (pkt >> 8) & 0xF0u, d1 = (pkt >> 16) & 0x7Fu, d2 = pkt >> 24;
        if (st == 0x90u && d2) { vc_note = (int32_t)d1; vc_pitch = vc_note; }
        else if ((st == 0x80u || st == 0x90u) && vc_note == (int32_t)d1) vc_note = -1;
    }
}

void app_render(int32_t *lr, uint32_t n, uint32_t master_q12)
{
    uint32_t i;
    int j, p, s, d, np = 0, has_amp = 0, n_mod = 0, n_fin = 0, n_snd = 0;
    uint8_t ps[NSRC * NDST], pd[NSRC * NDST];
    float pg[NSRC * NDST];
    float key, inc1, inc2, inc3, nz_gl, nz_gh, cut_oct0, k_res, vol, rev_mix, rev_fb, gain;
    vc_lad_t lad0, ladm;
    uint8_t nout[NSRC], nin[NDST];
    float a_inc, d_inc, jx_t, jy_t, sm1, sm2, sm3, rxg = 1.0f, ryg = 1.0f;
    int rxs = S_O1, rys = S_O2, nr = 0;
    uint32_t on_cnt, off_cnt;
    int gate;

    vc_midi_in();
    key = (float)(vc_pitch - 69);
    sm1 = ((float)vc_set.vern[0] - 500.0f) * 0.096f;     /* vernier: 10 slagen = 96 halve tonen */
    sm2 = ((float)vc_set.vern[1] - 500.0f) * 0.096f;
    sm3 = ((float)vc_set.vern[2] - 500.0f) * 0.096f;
    inc1 = vc_hz_inc((vc_set.v[PG_O1][3] ? key : 0.0f) + sm1 + vc_set.v[PG_O1][2] * 0.01f);
    inc2 = vc_hz_inc((vc_set.v[PG_O2][3] ? key : 0.0f) + sm2 + vc_set.v[PG_O2][2] * 0.01f);
    inc3 = vc_set.v[PG_O3][3] ? vc_hz_inc(sm3 - 96.0f + vc_set.v[PG_O3][2] * 0.01f)
                              : vc_hz_inc(key + sm3 + vc_set.v[PG_O3][2] * 0.01f);
    {                                           /* ruis-toonnetwerk (pag. 4): COLOR kantelt tussen laag en hoog */
        float t = vc_set.v[PG_MIX][0] / 100.0f;
        const float w = 1.8f;                  /* stand 5 = wit: laag en hoog even sterk */
        nz_gl = t < 0.5f ? 5.0f + (w - 5.0f) * 2.0f * t : w + (0.5f - w) * (2.0f * t - 1.0f);
        nz_gh = t < 0.5f ? 0.27f + (w - 0.27f) * 2.0f * t : w + (2.47f - w) * (2.0f * t - 1.0f);
    }
    rev_mix = vc_set.v[PG_MIX][1] / 100.0f;
    rev_fb = 0.55f + 0.385f * vc_set.v[PG_MIX][2] / 100.0f;     /* max. ca. 2 s (EMS) */
    vol = vc_set.v[PG_MIX][3] / 100.0f;
    cut_oct0 = vc_set.v[PG_FLT][0] * 0.11f + (key + 9.0f) / 12.0f * vc_set.v[PG_FLT][2] / 100.0f - 3.0f;  /* EMS: 5 Hz .. 10 kHz */
    k_res = VC_LAD_KOSC * 2.0f * vc_set.v[PG_FLT][1] / 100.0f;           /* EMS: oscilleert pas boven stand 5 (RESON 50) */
    vc_lad_set(&lad0, 20.0f * fm_exp2f(cut_oct0 + 1.0f));
    ladm = lad0;
    /* RC-krommen (pag. 5): laden naar 1,25 en ontladen naar -0,08, afgekapt op 1 en 0; de tijden blijven gelijk */
    a_inc = 1.60944f / (vc_env_s(E_ATT, vc_set.v[PG_ENV][0]) * VC_FS);  /* ln(1,25 / 0,25) */
    d_inc = 2.60269f / (vc_env_s(E_DEC, vc_set.v[PG_ENV][2]) * VC_FS);  /* ln(1,08 / 0,08) */
    on_cnt = (uint32_t)(vc_env_s(E_ON, vc_set.v[PG_ENV][1]) * VC_FS);
    off_cnt = (uint32_t)(vc_env_s(E_OFF, vc_set.v[PG_ENV][3]) * VC_FS);
    {                                           /* joystick: hoek + kanteling -> JOY X (cosinus) en JOY Y (sinus) */
        float ang = (float)vc_set.jang * 0.0174533f, tilt = (float)vc_set.jtilt * 0.01f;   /* -1 (achter) .. +1 (voor) */
        jx_t = fm_cosf(ang) * tilt;
        jy_t = fm_sinf(ang) * tilt;
    }
    gate = vc_note >= 0 || vc_drone;
    vc_fx_prepare();
    gain = (float)master_q12 / 4096.0f * 8000000.0f * vol;

    /* pinmatrix: elke extra pin belast de bron (rij) en de sommeerlijn (kolom) een beetje. Met een pin is de
     * versterking precies 1; de meter telt niet mee. */
    for (s = 0; s < NSRC; s++) nout[s] = 0;
    for (d = 0; d < NDST; d++) nin[d] = 0;
    for (s = 0; s < NSRC; s++)
        for (d = 0; d < D_MTR; d++)
            if (vc_set.m[s][d]) { nout[s]++; nin[d]++; }
    for (s = 0; s < NSRC; s++)                  /* RNG: de eerste twee pennen zijn de ingangen van de ringmodulator */
        if (s != S_RING && vc_set.m[s][D_RNG]) {
            float g = vc_set.m[s][D_RNG] / 99.0f / (1.0f + 0.03f * (float)(nout[s] - 1));
            if (nr == 0) { rxs = s; rxg = g; } else if (nr == 1) { rys = s; ryg = g; }
            nr++;
        }
    for (d = 0; d < NDST; d++) {                /* actieve matrixpunten, per bestemming bij elkaar (snellere lussen) */
        for (s = 0; s < NSRC; s++)
            if (vc_set.m[s][d]) {
                ps[np] = (uint8_t)s; pd[np] = (uint8_t)d;
                pg[np] = vc_set.m[s][d] / 99.0f;
                if (d != D_MTR)
                    pg[np] /= (1.0f + 0.03f * (float)(nout[s] - 1)) * (1.0f + 0.015f * (float)(nin[d] - 1));
                if (d == D_AMP) has_amp = 1;
                np++;
            }
        if (d == D_CUT) n_mod = np;             /* 0 .. n_mod: frequenties en cutoff */
        if (d == D_FIN) n_fin = np;             /* n_mod .. n_fin: filteringang */
        if (d == D_AMP) n_snd = np;             /* n_fin .. n_snd: uitgang en versterking */
    }

    if (gate && !vc_was_gate && !vc_set.loop) vc_stage = 1;
    vc_was_gate = gate;

    for (i = 0; i < n; i++) {
        float pair = 0.0f;
        for (j = 0; j < 2; j++) {
            float acc[NDST] = {0, 0, 0, 0, 0, 0, 0}, white, o1, o2, o3, lp, amp, step_out = 0.0f;
            const vc_lad_t *lad;
            for (p = 0; p < n_mod; p++)         /* modulatie van de vorige stap */
                acc[pd[p]] += vc_src[ps[p]] * pg[p];

            o3 = vc_osc(2, acc[D_O3] != 0.0f ? inc3 * fm_exp2f(acc[D_O3] * 4.0f) : inc3, vc_set.v[PG_O3][1]);
            o1 = vc_osc(0, acc[D_O1] != 0.0f ? inc1 * fm_exp2f(acc[D_O1] * 4.0f) : inc1, vc_set.v[PG_O1][1]);
            o2 = vc_osc(1, acc[D_O2] != 0.0f ? inc2 * fm_exp2f(acc[D_O2] * 4.0f) : inc2, vc_set.v[PG_O2][1]);

            vc_rng ^= vc_rng << 13; vc_rng ^= vc_rng >> 17; vc_rng ^= vc_rng << 5;
            white = (float)(int32_t)vc_rng * (1.0f / 2147483648.0f);
            vc_nz_hf += 0.59f * (white - vc_nz_hf);      /* ca. 12,5 kHz (C73) */
            vc_nz_lp += 0.0855f * (vc_nz_hf - vc_nz_lp); /* ca. 1,25 kHz (R 2k7, C 47 nF) */

            /* envelope (trapezium) */
            if (vc_set.loop) {                  /* herhaalt zichzelf zolang een toets (of de drone) aan is */
                if (vc_stage == 0 && gate) vc_stage = 1;
                if (vc_stage == 1) { vc_env += (1.25f - vc_env) * a_inc; if (vc_env >= 1.0f) { vc_env = 1.0f; vc_stage = 2; vc_cnt = on_cnt; } }
                else if (vc_stage == 2) { if (vc_cnt) vc_cnt--; else vc_stage = 3; }
                else if (vc_stage == 3) { vc_env -= (vc_env + 0.08f) * d_inc; if (vc_env <= 0.0f) { vc_env = 0.0f; vc_stage = 4; vc_cnt = off_cnt; } }
                else if (vc_stage == 4) {
                    if (vc_set.v[PG_ENV][3] >= 100) { if (!gate) vc_stage = 0; }   /* OFF op "off": wachten op een nieuwe toets */
                    else if (vc_cnt) vc_cnt--; else vc_stage = gate ? 1 : 0;
                }
            } else {
                if (vc_stage == 1) { vc_env += (1.25f - vc_env) * a_inc; if (vc_env >= 1.0f) { vc_env = 1.0f; vc_stage = 2; } }
                else if (vc_stage == 2) { if (!gate) vc_stage = 3; }
                else if (vc_stage == 3) { vc_env -= (vc_env + 0.08f) * d_inc; if (vc_env <= 0.0f) { vc_env = 0.0f; vc_stage = 0; } }
                else if (vc_stage == 4) vc_stage = 0;
            }

            vc_src[S_O1] = o1; vc_src[S_O2] = o2; vc_src[S_O3] = o3;
            vc_src[S_NOI] = vc_nz_lp * nz_gl + (vc_nz_hf - vc_nz_lp) * nz_gh;
            vc_src[S_ENV] = vc_env;
            vc_jx += 0.001f * (jx_t - vc_jx);            /* gladgestreken: geen krakjes bij het draaien */
            vc_jy += 0.001f * (jy_t - vc_jy);
            vc_src[S_JX] = vc_jx; vc_src[S_JY] = vc_jy;
            {                                   /* ringmodulator (pag. 7, TAB 101) */
                float x = fm_clampf(vc_src[rxs] * rxg, -2.0f, 2.0f), c = vc_src[rys] * ryg, r;
                r = (x - x * x * x * (1.0f / 12.0f)) * 1.0909f          /* signaalpoort: met emitterweerstand, mild */
                    * vc_sat(1.5f * c) * 1.1053f                        /* draaggolfpoort: verzadigt eerder */
                    + 0.0015f * x + 0.0015f * c;                        /* doorlek: EMS geeft 50-60 dB onderdrukking */
                vc_ring_dc += 0.00014f * (r - vc_ring_dc);              /* koppel-C (C45), ca. 2 Hz */
                vc_src[S_RING] = r - vc_ring_dc;
            }

            for (p = n_mod; p < n_fin; p++)     /* filteringang */
                acc[D_FIN] += vc_src[ps[p]] * pg[p];

            if (acc[D_CUT] != 0.0f) {
                if (j == 0) vc_lad_set(&ladm, 20.0f * fm_exp2f(cut_oct0 + 1.0f + acc[D_CUT] * 5.0f));   /* op 44,1 kHz */
                lad = &ladm;
            } else {
                lad = &lad0;
            }
            /* klein ruisje: het filter kan zelf gaan zingen */
            lp = fm_clampf(vc_lad_run(lad, vc_sat(acc[D_FIN] * 0.5f) * (1.0f / VC_LAD_GAIN) + white * 0.00002f, k_res)
                               * VC_LAD_GAIN, -4.0f, 4.0f);              /* vaste versterker Q27-Q31 */
            vc_lad_dc += 0.00014f * (lp - vc_lad_dc);              /* uitgang AC-gekoppeld (C39): ca. 2 Hz */
            lp -= vc_lad_dc;
            vc_src[S_FLT] = lp;

            amp = 0.0f;
            for (p = n_fin; p < n_snd; p++) {   /* uitgang en versterking (AMP vermenigvuldigt de uitgang) */
                if (pd[p] == D_OUT) step_out += vc_src[ps[p]] * pg[p];
                else if (pd[p] == D_AMP) amp += vc_src[ps[p]] * pg[p];
            }
            if (has_amp) step_out *= fm_clampf(amp, -1.0f, 2.0f);
            pair += step_out * 0.5f;
        }
        {
            float y, wet, in;
            /* uitgangsversterker (pag. 10): zachte afval in het hoog, FET-VCA met scheve verzadiging, koppel-C */
            vc_out_lp += 0.86f * (pair - vc_out_lp);                     /* ca. 14 kHz */
            y = vc_sat(vc_out_lp * 0.8f + 0.12f) - vc_sat(0.12f);
            vc_out_dc += 0.0011f * (y - vc_out_dc);                      /* ca. 8 Hz */
            y -= vc_out_dc;
            /* veer-galm (pag. 9) */
            vc_sp_hp += 0.017f * (y - vc_sp_hp);                         /* ca. 120 Hz */
            vc_sp_in += 0.47f * (vc_sat((y - vc_sp_hp) * 1.4f) - vc_sp_in);
            in = vc_sp_in * 0.5f;
            wet = vc_spring(&vc_sa, vc_spa, VC_SP_A, in, rev_fb, 0.62f)
                + vc_spring(&vc_sb, vc_spb, VC_SP_B, in, rev_fb, 0.58f);
            vc_sp_out += 0.47f * (wet - vc_sp_out);                      /* opnemer: ca. 4,5 kHz */
            y = y * (1.0f - 0.5f * rev_mix) + vc_sp_out * rev_mix * 1.2f;
            if ((i & 1u) == 0) {
                vc_scope[vc_scope_i] = (int8_t)(fm_clampf(y, -1.0f, 1.0f) * 100.0f);
                vc_scope_i = (vc_scope_i + 1u) % VC_NSCOPE;
            }
            y = fm_clampf(y, -1.0f, 1.0f);
            {                                   /* stereo ping-pong delay, na de galm */
                float fl, fr;
                vc_fx_run(y, &fl, &fr);
                lr[2 * i] = (int32_t)(fm_clampf(fl, -1.0f, 1.0f) * gain);
                lr[2 * i + 1] = (int32_t)(fm_clampf(fr, -1.0f, 1.0f) * gain);
            }
        }
    }
    {                                           /* uitstervende filtertoestanden op echt nul zetten (geen denormalen) */
        float *const z[] = {&vc_lad_dc, &vc_fs[0], &vc_fs[1], &vc_fs[2], &vc_fs[3], &vc_fb_lp, &vc_ring_dc, &vc_out_lp, &vc_out_dc,
                            &vc_sp_hp, &vc_sp_in, &vc_sp_out, &vc_sa.lp, &vc_sb.lp, &vc_sq_lp[0], &vc_sq_lp[1], &vc_sq_lp[2]};
        for (p = 0; p < (int)(sizeof z / sizeof z[0]); p++)
            if (fm_fabsf(*z[p]) < 1e-15f) *z[p] = 0.0f;
    }
    {                                           /* de naaldmeter: MTR-pennen, of anders de trapezium */
        float m = 0.0f;
        int hm = 0;
        for (p = 0; p < np; p++)
            if (pd[p] == D_MTR) { m += vc_src[ps[p]] * pg[p]; hm = 1; }
        if (!hm) m = vc_env;
        vc_meter += 0.12f * (fm_clampf(fm_fabsf(m), 0.0f, 1.0f) - vc_meter);
    }
}

void app_panic(void) { vc_note = -1; vc_drone = 0; vc_env = 0.0f; vc_stage = 0; vc_meter = 0.0f; }

static void vc_defaults(void)                  /* geen fabrieksklank: verniers op 500, de rest op nul, geen pin */
{
    int p, k;
    vc_set.magic = VC_MAGIC;
    vc_set.octave = 0;
    vc_set.loop = 0;
    vc_set.jang = 0;
    vc_set.jtilt = 0;
    vc_set.fx_on = 0;
    vc_set.rsv[0] = vc_set.rsv[1] = 0;
    for (k = 0; k < 3; k++) vc_set.vern[k] = 500;     /* verniers in de middenstand */
    for (k = 0; k < 4; k++) vc_set.fx[k] = 0;
    for (p = 0; p < 7; p++)
        for (k = 0; k < 4; k++)
            vc_set.v[p][k] = 0;
    for (p = 0; p < NSRC; p++)
        for (k = 0; k < NDST; k++)
            vc_set.m[p][k] = 0;
}

/* ==== presets: acht effectklanken op de PRESET-knop ====
 * Niets hiervan wordt bij het opstarten geladen. vern, {golf, fine, KEY/LFO} per osc, OUTPUT, FILTER, TRAPEZOID,
 * TILT, delay, en de pennen {rij, kolom, niveau}. Alle presets: trapezium in LOOP, zonder reverb en delay. */
typedef struct { const char *name; int16_t vern[3]; int8_t osc[3][3]; int8_t mix[4], flt[3], env[4], tilt, fx[4], pin[11][3]; } vc_preset_t;
#define VC_NPRESET 8
static const vc_preset_t VC_PRESET[VC_NPRESET] = {
    {"1 UFO LANDING", {500, 500, 760}, {{0, 0, 1}, {1, 0, 1}, {0, 0, 1}},
     {50, 0, 80, 69}, {72, 85, 30}, {85, 40, 72, 20}, 85, {0, 62, 70, 70},
     {{6, 5, 99}, {2, 3, 16}, {5, 3, 55}, {2, 0, 10}, {0, 4, 20}}},
    {"2 LASER BATTLE", {625, 520, 690}, {{2, 0, 1}, {3, 0, 1}, {3, 0, 1}},
     {50, 0, 60, 100}, {88, 20, 50}, {0, 0, 46, 18}, 85, {0, 30, 65, 85},
     {{0, 5, 95}, {1, 5, 75}, {5, 0, 75}, {5, 1, -60}, {2, 0, 30}, {2, 1, 22}, {5, 6, 99}}},
    {"3 ALIEN BIRDS", {500, 560, 815}, {{0, 0, 1}, {1, 0, 1}, {3, 0, 1}},
     {50, 0, 75, 100}, {80, 80, 60}, {20, 30, 50, 30}, 85, {0, 45, 70, 80},
     {{6, 5, 99}, {2, 3, 24}, {5, 3, 38}, {0, 3, 9}, {5, 6, 99}, {2, 5, 16}}},
    {"4 MAD COMPUTER", {590, 713, 785}, {{3, 0, 1}, {0, 0, 1}, {3, 0, 1}},
     {50, 0, 55, 96}, {84, 30, 50}, {0, 30, 30, 0}, 85, {0, 28, 60, 80},
     {{2, 0, 55}, {2, 1, -38}, {4, 5, 95}, {4, 4, 60}, {6, 5, 99}, {2, 3, 30}, {5, 3, 25}, {5, 6, 99}}},
    {"5 STORM FRONT", {150, 500, 230}, {{2, 0, 1}, {1, 0, 1}, {0, 0, 1}},
     {62, 0, 100, 97}, {62, 66, 0}, {100, 60, 85, 0}, 85, {0, 80, 70, 45},
     {{3, 4, 99}, {6, 5, 99}, {2, 3, 52}, {3, 5, 14}, {5, 3, 30}, {0, 3, 8}}},
    {"6 DOOM ENGINE", {250, 252, 330}, {{2, 0, 1}, {2, 14, 1}, {0, 0, 1}},
     {30, 0, 90, 75}, {64, 25, 40}, {60, 50, 60, 10}, 85, {0, 55, 65, 40},
     {{0, 5, 45}, {1, 5, 45}, {0, 4, 60}, {6, 5, 80}, {2, 3, 35}, {4, 5, 22}, {2, 1, 2}}},
    {"7 RED ALERT", {575, 578, 410}, {{2, 0, 1}, {3, 9, 1}, {1, 0, 1}},
     {50, 0, 70, 87}, {78, 25, 70}, {50, 50, 50, 0}, 85, {0, 50, 60, 70},
     {{0, 5, 50}, {1, 5, 30}, {1, 4, 50}, {6, 5, 60}, {2, 0, 26}, {2, 1, 26}, {2, 3, 28}}},
    {"8 METEOR HIT", {430, 547, 880}, {{2, 0, 1}, {0, 0, 1}, {0, 0, 0}},
     {70, 0, 95, 100}, {66, 58, 30}, {0, 20, 78, 48}, 85, {0, 58, 62, 50},
     {{3, 4, 99}, {6, 5, 99}, {5, 3, 70}, {4, 5, 75}, {5, 0, -55}, {5, 1, 45}, {5, 6, 99}, {3, 5, 30}}},
};

/* Oude patches staan in de knopschaal van v1.5.1. Hier worden CUTOFF en de
 * trapeziumtijden omgezet naar de stand met dezelfde frequentie of tijd op de EMS-schaal. */
static void vc_convert_scale(void)
{
    int e, k, best;
    int c = vc_set.v[PG_FLT][0];
    vc_set.v[PG_FLT][0] = (int8_t)clamp((200 + 10 * c + 5) / 11, 0, 100);   /* 20*2^(c/10) = 5*2^(0,11 k) */
    for (e = 0; e < 4; e++) {
        float t = 0.002f * fm_exp2f((float)vc_set.v[PG_ENV][e] * 0.1f), err = 1e9f;
        for (best = 0, k = 0; k <= (e == E_OFF ? 99 : 100); k++) {
            float d = fm_fabsf(vc_env_s(e, k) - t);
            if (d < err) { err = d; best = k; }
        }
        vc_set.v[PG_ENV][e] = (int8_t)best;
    }
}

static void vc_preset_load(const vc_preset_t *q)
{
    int k, j;
    vc_defaults();
    for (k = 0; k < 3; k++) {
        vc_set.vern[k] = q->vern[k];
        for (j = 0; j < 3; j++) vc_set.v[k][j + 1] = q->osc[k][j];
    }
    for (k = 0; k < 4; k++) { vc_set.v[PG_MIX][k] = q->mix[k]; vc_set.v[PG_ENV][k] = q->env[k]; vc_set.fx[k] = q->fx[k]; }
    for (k = 0; k < 3; k++) vc_set.v[PG_FLT][k] = q->flt[k];
    vc_set.jtilt = q->tilt;
    vc_set.loop = 1;
    vc_set.fx_on = 0;                          /* presets zonder effecten: geen delay, REVERB staat op 0 */
    for (k = 0; k < 11 && q->pin[k][2]; k++) vc_set.m[q->pin[k][0]][q->pin[k][1]] = q->pin[k][2];
}
/* ==== einde presets ==== */

void app_init(void)
{
    static vc_old_t old;
    vc_shaper_init();
    if (plat_store_load(OBJ_SETTINGS, &vc_set, sizeof vc_set) == (int)sizeof vc_set && vc_set.magic == VC_MAGIC) {
        /* een patch van deze versie: klaar */
    } else if (plat_store_load(OBJ_SETTINGS, &vc_set, sizeof vc_set) == (int)sizeof vc_set && vc_set.magic == VC_MAGIC_V16) {
        vc_set.magic = VC_MAGIC;
        vc_convert_scale();                    /* zelfde frequenties en tijden als voorheen */
    } else if (plat_store_load(OBJ_SETTINGS, &old, sizeof old) == (int)sizeof old &&
               (old.magic == VC_MAGIC_V12 || old.magic == VC_MAGIC_V11)) {   /* een oude patch: alles blijft, de rest krijgt de standaard */
        int p, k;
        vc_defaults();
        vc_set.fx_on = 0;                      /* een oude patch had geen delay: die start zoals voorheen met de delay uit */
        for (p = 0; p < 7; p++) for (k = 0; k < 4; k++) vc_set.v[p][k] = old.v[p][k];
        for (p = 0; p < NSRC; p++) for (k = 0; k < NDST; k++) vc_set.m[p][k] = old.m[p][k];
        for (k = 0; k < 3; k++) vc_set.vern[k] = old.vern[k];
        vc_set.octave = old.octave;
        vc_set.loop = old.loop;
        vc_set.jang = old.magic == VC_MAGIC_V12 ? old.jang : 0;
        vc_set.jtilt = VC_JOY_TILT_DEF;        /* oude patches speelden met deze vaste kanteling */
        vc_convert_scale();
    } else {
        vc_defaults();                         /* ook een opgeslagen v1.4.x-patch: die wordt bewust niet geladen */
    }
    if (vc_set.jang < 0 || vc_set.jang > 359) vc_set.jang = 0;
    if (vc_set.jtilt < -100 || vc_set.jtilt > 100) vc_set.jtilt = 0;
    vc_set.fx_on = vc_set.fx_on ? 1u : 0u;
    {                                          /* een geladen patch altijd binnen de grenzen houden */
        int p, k;
        for (p = 0; p < 7; p++)
            for (k = 0; k < 4; k++)
                vc_set.v[p][k] = (int8_t)clamp(vc_set.v[p][k], VC_PAR[p][k].lo, VC_PAR[p][k].hi);
        for (p = 0; p < NSRC; p++)
            for (k = 0; k < NDST; k++)
                vc_set.m[p][k] = (int8_t)clamp(vc_set.m[p][k], -99, 99);
        for (k = 0; k < 3; k++) vc_set.vern[k] = (int16_t)clamp(vc_set.vern[k], 0, 999);
        vc_set.octave = (int8_t)clamp(vc_set.octave, -2, 2);
        vc_set.loop = vc_set.loop ? 1 : 0;
    }
    if (vc_set.fx[0] < 0 || vc_set.fx[0] > 100) vc_set.fx[0] = 0;
    if (vc_set.fx[1] < 0 || vc_set.fx[1] > 100) vc_set.fx[1] = 0;
    if (vc_set.fx[2] < 0 || vc_set.fx[2] > 90) vc_set.fx[2] = 0;
    if (vc_set.fx[3] < 0 || vc_set.fx[3] > 100) vc_set.fx[3] = 0;
}

/* ------------------------------------------------------------------- scherm --- */
static int vc_page, vc_row, vc_col, vc_redraw = 1, vc_fxpage;     /* vc_fxpage: het aparte FX-scherm is open */
static uint32_t vc_old_keys, vc_old_btn, vc_msg_until, vc_drawn_at;
static const char *vc_msg = "";
static int vc_preset, vc_msg_preset;           /* 0 = eigen patch, 1..8 = preset */
static __typeof__(vc_set) vc_own;              /* de eigen patch, bewaard zolang een preset gekozen is */

void app_say(const char *a, const char *b)
{
    (void)b;
    vc_msg = a;
    vc_msg_preset = 0;
    vc_msg_until = plat_ms() + 1200u;
    vc_redraw = 1;
}

/* ANGLE: 1 tik = 5 graden (precies), 2 tikken kort na elkaar = 12 graden per tik, 3 of meer = 24 graden per tik.
 * "Kort na elkaar" = binnen 140 ms; een andere draairichting of een pauze begint opnieuw bij 5 graden. */
static uint32_t vc_ang_t;
static int vc_ang_n, vc_ang_dir;
static void vc_turn_angle(int32_t e)
{
    uint32_t now = plat_ms();
    int dir = e > 0 ? 1 : -1, n = e > 0 ? (int)e : (int)-e, tot, deg;
    if (dir != vc_ang_dir || now - vc_ang_t > 140u) vc_ang_n = 0;
    vc_ang_dir = dir;
    vc_ang_t = now;
    tot = vc_ang_n + n;
    vc_ang_n = tot > 1000 ? 1000 : tot;
    deg = tot == 1 ? 5 : (tot == 2 ? 12 : 24);
    vc_set.jang = (int16_t)(((vc_set.jang + dir * n * deg) % 360 + 360) % 360);
}

/* vernier (v1.5.0): 2,5x gevoeliger dan v1.4.0. 1 tik = 2,5 stap (via een rest in halve stappen, zodat het
 * gemiddeld precies klopt), snel draaien = 10 stappen per tik. Het hele bereik (0..999) is dus ca. 400 tikken. */
static int32_t vc_vern_acc;

static void vc_input(void)
{
    uint32_t keys = plat_keys(), btn = plat_buttons(), down = btn & ~vc_old_btn, k;
    int32_t e;
    for (k = 0; k < NKEYS; k++) {
        uint32_t bit = 1u << k;
        int32_t nn = 53 + (int32_t)k + 12 * vc_set.octave;
        if ((keys & bit) && !(vc_old_keys & bit)) {
            vc_note = nn;
            vc_pitch = nn;
            plat_midi_send(0x09u | 0x90u << 8 | (uint32_t)nn << 16 | 100u << 24, TO_USB);
        } else if (!(keys & bit) && (vc_old_keys & bit)) {
            if (vc_note == nn) vc_note = -1;
            plat_midi_send(0x08u | 0x80u << 8 | (uint32_t)nn << 16, TO_USB);
        }
    }
    if (down & (1u << B_OCTDN)) { vc_note = -1; vc_set.octave = (int8_t)clamp(vc_set.octave - 1, -2, 2); vc_redraw = 1; }
    if (down & (1u << B_OCTUP)) { vc_note = -1; vc_set.octave = (int8_t)clamp(vc_set.octave + 1, -2, 2); vc_redraw = 1; }
    if (down & (1u << B_PLAY)) { vc_drone = !vc_drone; app_say(vc_drone ? "DRONE ON" : "DRONE OFF", ""); }
    if (down & (1u << B_ENV)) { vc_set.loop = !vc_set.loop; vc_stage = 0; app_say(vc_set.loop ? "TRAP LOOP" : "TRAP KEY", ""); }
    if (down & (1u << B_FX)) {                  /* FX: delay aan + FX-scherm open; nogmaals: delay uit + terug naar de VCS 3 */
        vc_set.fx_on = vc_set.fx_on ? 0u : 1u;
        vc_fxpage = vc_set.fx_on ? 1 : 0;
        if (!vc_set.fx_on) app_say("DELAY OFF", "");
        vc_redraw = 1;
    }
    if (down & (1u << B_SAVE)) {
        int ok = plat_store_save(OBJ_SETTINGS, &vc_set, sizeof vc_set) == 0;
        if (ok) vc_preset = 0;                  /* wat opgeslagen is, is nu de eigen patch */
        app_say(ok ? "SAVED" : "ERROR", "");
    }
    if ((e = plat_enc(EN_PRESET)) != 0) {       /* PRESET-knop: 0 = eigen patch, 1..8 = de patches uit de handleiding */
        int n = (int)clamp(vc_preset + e, 0, VC_NPRESET);
        if (n != vc_preset) {
            if (vc_preset == 0) vc_own = vc_set;
            if (n == 0) vc_set = vc_own; else vc_preset_load(&VC_PRESET[n - 1]);
            vc_preset = n;
            vc_stage = 0;
            vc_vern_acc = 0;
        }
        app_say(n ? VC_PRESET[n - 1].name : "0 OWN PATCH", "");
        vc_msg_preset = 1;
    }
    if ((e = plat_enc(EN_SELECT)) != 0) {       /* terugbladeren naar de VCS 3: de delay blijft gewoon aan */
        vc_fxpage = 0;
        vc_vern_acc = 0;
        vc_page = (int)clamp(vc_page + e, 0, NPAGE - 1);
        vc_redraw = 1;
    }
    if (vc_fxpage) {                           /* FX-scherm: K1 MIX, K2 TIME, K3 FDBK, K4 TONE */
        for (k = 0; k < 4; k++)
            if ((e = plat_enc(EN_K1 + (int)k)) != 0) {
                int32_t st = (e > 1 || e < -1) ? e * 3 : e;
                vc_set.fx[k] = (int8_t)clamp(vc_set.fx[k] + st, 0, k == 2 ? 90 : 100);
                vc_redraw = 1;
            }
    } else if (vc_page == PG_MTX) {            /* K1 rij, K2 kolom, K3 niveau (grof), K4 niveau (fijn) */
        int8_t *pt;
        if ((e = plat_enc(EN_K1)) != 0) { vc_row = (int)clamp(vc_row + e, 0, NSRC - 1); vc_redraw = 1; }
        if ((e = plat_enc(EN_K2)) != 0) { vc_col = (int)clamp(vc_col + e, 0, NDST - 1); vc_redraw = 1; }
        pt = &vc_set.m[vc_row][vc_col];
        if ((e = plat_enc(EN_K3)) != 0) { *pt = (int8_t)clamp(*pt + 5 * e, -99, 99); vc_redraw = 1; }
        if ((e = plat_enc(EN_K4)) != 0) { *pt = (int8_t)clamp(*pt + e, -99, 99); vc_redraw = 1; }
    } else {
        if (vc_page <= PG_O3 && (e = plat_enc(EN_K1)) != 0) {      /* de vernier: 2,5x sneller dan v1.4.0, snel draaien = nog grover */
            int32_t half = (e > 1 || e < -1) ? e * 20 : e * 5, st;   /* in halve stappen: 5 = 2,5 stap per tik */
            vc_vern_acc += half;
            st = vc_vern_acc / 2;
            vc_vern_acc -= st * 2;
            vc_set.vern[vc_page] = (int16_t)clamp(vc_set.vern[vc_page] + st, 0, 999);
            vc_redraw = 1;
        }
        if (vc_page == PG_JOY && (e = plat_enc(EN_K1)) != 0) {      /* K1 ANGLE: eindeloos rond, de stap hangt af van hoe snel je draait */
            vc_turn_angle(e);
            vc_redraw = 1;
        }
        if (vc_page == PG_JOY && (e = plat_enc(EN_K2)) != 0) {      /* K2 TILT: -100 (achter) .. 0 (midden) .. +100 (voor), onafhankelijk van K1 */
            int32_t st = (e > 1 || e < -1) ? e * 4 : e, old = vc_set.jtilt, nv = clamp(old + st, -100, 100);
            if ((old < 0 && nv > 0) || (old > 0 && nv < 0)) nv = 0;   /* het midden (0) is altijd te vinden */
            vc_set.jtilt = (int8_t)nv;
            vc_redraw = 1;
        }
        for (k = (vc_page <= PG_O3 ? 1u : 0u); vc_page != PG_JOY && k < 4; k++) {     /* op de JOYSTICK-pagina doen K3 en K4 niets */
            const vc_par_t *p = &VC_PAR[vc_page][k];
            if ((e = plat_enc(EN_K1 + (int)k)) != 0) {
                vc_set.v[vc_page][k] = (int8_t)clamp(vc_set.v[vc_page][k] + e, p->lo, p->hi);
                vc_redraw = 1;
            }
        }
    }
    if (keys != vc_old_keys) vc_redraw = 1;
    vc_old_keys = keys;
    vc_old_btn = btn;
    plat_glow(1);
    plat_leds(btn | (vc_drone ? 1u << B_PLAY : 0u) | (vc_set.loop ? 1u << B_ENV : 0u) | (vc_set.fx_on ? 1u << B_FX : 0u), keys);
}

static void vc_num(int32_t v, char *b)
{
    uint32_t u = (uint32_t)(v < 0 ? -v : v);
    if (v < 0) *b++ = '-';
    if (u >= 100u) *b++ = (char)('0' + u / 100u);
    if (u >= 10u) *b++ = (char)('0' + u / 10u % 10u);
    *b++ = (char)('0' + u % 10u);
    *b = 0;
}

static void vc_cat(char *d, const char *s)
{
    while (*d) d++;
    while (*s) *d++ = *s++;
    *d = 0;
}

/* ---- scherm in de stijl van een VCS 3: zwart paneel, witte opdruk, ronde knoppen, pinmatrix ---- */
#define VC_PANEL RGB(24, 24, 26)
#define VC_INK RGB(236, 232, 220)
#define VC_INK2 RGB(140, 138, 130)
#define VC_RULE RGB(70, 70, 74)
#define VC_LAMP_OFF RGB(60, 30, 28)

static void vc_disc(int cx, int cy, int r, uint16_t c)
{
    int dy;
    for (dy = -r; dy <= r; dy++) {
        int hw = (int)fm_sqrtf((float)(r * r - dy * dy) + 0.5f);
        cv_rect(cx - hw, cy + dy, 2 * hw + 1, 1, c);
    }
}

static void vc_hline(int x, int y, int w, uint16_t c) { cv_rect(x, y, w, 1, c); }

#define VC_BLUE RGB(60, 110, 230)
#define VC_GREEN RGB(60, 190, 90)
#define VC_YELLOW RGB(235, 200, 50)
#define VC_RED RGB(220, 50, 45)
#define VC_WHITE RGB(235, 235, 235)

/* VCS 3-kleurcodes: blauw = sub-frequentie/sync, groen = golfvorm, geel = filter, rood = envelope, wit = niveau */
static uint16_t vc_cap(int page, int k)
{
    if (page <= PG_O3) return k == 1 ? VC_GREEN : VC_BLUE;
    if (page == PG_FLT) return VC_YELLOW;
    if (page == PG_ENV) return VC_RED;
    return VC_WHITE;
}

/* een knop met schaal en gekleurde kap: t = 0..1 over 270 graden; ndet > 0: een schakelaar met die standen */
static void vc_knob(int cx, int cy, int R, float t, int ndet, uint16_t cap)
{
    int i, nt = ndet ? ndet : 11;
    float a, sn, cs, f;
    for (i = 0; i < nt; i++) {
        int r0 = R + 4, r1 = (!ndet && (i % 5) != 0) ? R + 7 : R + 10;
        f = ndet ? (ndet == 2 ? 0.30f + 0.40f * (float)i : 0.10f + 0.80f * (float)i / (float)(ndet - 1)) : (float)i / 10.0f;
        a = (-135.0f + 270.0f * f) * 0.0174533f;
        sn = fm_sinf(a); cs = fm_cosf(a);
        cv_line(cx + (int)(sn * (float)r0), cy - (int)(cs * (float)r0), cx + (int)(sn * (float)r1), cy - (int)(cs * (float)r1), VC_INK);
    }
    vc_disc(cx, cy, R + 1, VC_RULE);
    vc_disc(cx, cy, R, RGB(10, 10, 12));
    vc_disc(cx, cy, R * 3 / 4 + 1, cap);                     /* gekleurde kap */
    vc_disc(cx, cy, R * 3 / 4 - 2, RGB(22, 22, 26));
    vc_disc(cx - R * 7 / 20, cy - R * 2 / 5, R * 3 / 20 + 1, RGB(52, 52, 58));
    f = ndet ? (ndet == 2 ? 0.30f + 0.40f * t : 0.10f + 0.80f * t) : t;
    a = (-135.0f + 270.0f * f) * 0.0174533f;
    sn = fm_sinf(a); cs = fm_cosf(a);
    cv_line(cx + (int)(sn * (float)(R / 4)), cy - (int)(cs * (float)(R / 4)), cx + (int)(sn * (float)(R - 1)), cy - (int)(cs * (float)(R - 1)), VC_INK);
    cv_line(cx + (int)(sn * (float)(R / 4)) + 1, cy - (int)(cs * (float)(R / 4)), cx + (int)(sn * (float)(R - 1)) + 1, cy - (int)(cs * (float)(R - 1)), VC_INK);
}

static void vc_lamp(int x, int y, int on, uint16_t col)
{
    vc_disc(x, y, 5, VC_RULE);
    vc_disc(x, y, 4, on ? col : VC_LAMP_OFF);
    if (on) vc_disc(x - 1, y - 1, 1, VC_INK);
}

static void vc_window_scope(void)                /* het scoopvenster */
{
    int i, start = 0, prev;
    cv_rect(8, 102, 224, 42, VC_RULE);
    cv_rect(9, 103, 222, 40, RGB(6, 14, 10));
    cv_rect(10, 123, 220, 1, RGB(20, 44, 28));
    for (i = 1; i < VC_NSCOPE / 2; i++)
        if (vc_scope[i - 1] < 0 && vc_scope[i] >= 0) { start = i; break; }
    prev = 123 - vc_scope[start] / 5;
    for (i = 1; i < VC_NSCOPE; i++) {
        int y = 123 - vc_scope[(start + i) % VC_NSCOPE] / 5;
        int top = y < prev ? y : prev, h = (y < prev ? prev - y : y - prev) + 1;
        cv_rect(10 + i, top, 1, h, RGB(90, 235, 130));
        prev = y;
    }
}

static void vc_window_env(void)                  /* dezelfde plek: de trapezium van de envelope */
{
    float ta = vc_env_s(E_ATT, vc_set.v[PG_ENV][0]), to = vc_set.loop ? vc_env_s(E_ON, vc_set.v[PG_ENV][1]) : 0.0f;
    float td = vc_env_s(E_DEC, vc_set.v[PG_ENV][2]), tu = vc_set.loop ? vc_env_s(E_OFF, vc_set.v[PG_ENV][3]) : 0.0f;
    float tot = ta + to + td + tu + 0.0001f, x1 = ta / tot, x2 = (ta + to) / tot, x3 = (ta + to + td) / tot;
    int x, prev = 140;
    cv_rect(8, 102, 224, 42, VC_RULE);
    cv_rect(9, 103, 222, 40, RGB(6, 14, 10));
    for (x = 0; x < 220; x++) {
        float t = (float)x / 220.0f, l;
        int y;
        if (t < x1) l = t / x1;
        else if (t < x2) l = 1.0f;
        else if (t < x3) l = 1.0f - (t - x2) / (x3 - x2);
        else l = 0.0f;
        y = 140 - (int)(l * 34.0f);
        cv_rect(10 + x, y < prev ? y : prev, 1, (y < prev ? prev - y : y - prev) + 1, RGB(90, 235, 130));
        prev = y;
    }
}

/* de joystick-unit van de VCS 3, van boven gezien: montageplaat met vier schroefjes, ronde zwarte kuip met
 * metalen rand en een kruis, een zilveren pook vanuit het draaipunt en een zwarte bol met glansstip */
static void vc_joystick_unit(int ox, int oy)
{
    int cx = ox + 65, cy = oy + 65, i, rmax = 38, len, sg;
    float a = (float)vc_set.jang * 0.0174533f, thr = (float)vc_set.jtilt * 0.01f, dx = fm_cosf(a), dy = -fm_sinf(a);
    int px, py;
    cv_rect(ox, oy, 130, 130, RGB(88, 88, 94));                      /* montageplaat */
    cv_rect(ox + 1, oy + 1, 128, 128, RGB(50, 50, 54));
    for (i = 0; i < 4; i++) {                                        /* vier hoekschroefjes */
        int sx = ox + (i & 1 ? 120 : 10), sy = oy + (i & 2 ? 120 : 10);
        vc_disc(sx, sy, 4, RGB(110, 110, 116));
        vc_disc(sx, sy, 3, RGB(176, 178, 184));
        cv_line(sx - 2, sy + (i & 1 ? 1 : -1), sx + 2, sy + (i & 1 ? -1 : 1), RGB(70, 70, 76));
    }
    vc_disc(cx, cy, 53, RGB(190, 192, 198));                         /* metalen rand */
    vc_disc(cx, cy, 51, RGB(120, 122, 128));
    vc_disc(cx, cy, 49, RGB(6, 6, 8));                               /* de kuip */
    vc_disc(cx, cy, 25, RGB(36, 36, 40));                            /* ring op halve uitslag */
    vc_disc(cx, cy, 24, RGB(6, 6, 8));
    cv_line(cx - 46, cy, cx + 46, cy, RGB(74, 74, 80));              /* X-as */
    cv_line(cx, cy - 46, cx, cy + 46, RGB(74, 74, 80));              /* Y-as */
    len = (int)(thr * (float)rmax);                                  /* met teken: negatief = achterover */
    px = cx + (int)(dx * (float)len); py = cy + (int)(dy * (float)len);
    sg = len < 0 ? -1 : 1;
    for (i = 0; i <= len * sg; i++) {                                /* de pook: schaduw, zilver, hooglicht */
        int qx = cx + (int)(dx * (float)(i * sg)), qy = cy + (int)(dy * (float)(i * sg));
        vc_disc(qx + 3, qy + 3, 2, RGB(2, 2, 4));
    }
    for (i = 0; i <= len * sg; i++) {
        int qx = cx + (int)(dx * (float)(i * sg)), qy = cy + (int)(dy * (float)(i * sg));
        vc_disc(qx, qy, 2, RGB(196, 199, 206));
        cv_rect(qx - 1, qy - 1, 1, 1, RGB(246, 247, 250));
    }
    vc_disc(cx, cy, 5, RGB(96, 96, 102));                            /* draaipunt */
    vc_disc(cx, cy, 3, RGB(200, 202, 208));
    vc_disc(px + 3, py + 3, 9, RGB(2, 2, 4));                        /* de bol: schaduw, metalen rand, zwart lichaam, glansstip */
    vc_disc(px, py, 9, RGB(110, 112, 120));
    vc_disc(px, py, 8, RGB(34, 34, 38));
    vc_disc(px + 1, py + 1, 6, RGB(16, 16, 19));
    vc_disc(px - 3, py - 3, 2, VC_WHITE);
    cv_rect(px - 1, py - 5, 3, 1, RGB(150, 152, 160));
}

static uint16_t vc_pin_colour(int v)
{
    if (v < 0) return RGB(225, 60, 50);          /* rood: omgekeerd */
    if (v <= 33) return RGB(70, 130, 235);       /* blauw: zacht */
    if (v <= 66) return RGB(70, 200, 100);       /* groen: middel */
    return RGB(240, 240, 235);                   /* wit: vol */
}

/* de zilver-met-zwarte multi-turn vernier van de VCS 3: ring met maatstreepjes draait mee,
 * zwarte plaat met wijzer, en een venstertje met de slagen (0-9) en de fijne stand (00-99) */
static void vc_vernier(int cx, int cy, int P)
{
    int i, R = 40;
    char t[8];
    float rot = (float)(P % 100) * 0.0628319f, a, sn, cs;
    vc_disc(cx, cy, R, RGB(104, 106, 112));
    vc_disc(cx, cy, R - 1, RGB(188, 190, 196));
    vc_disc(cx, cy, R - 3, RGB(204, 206, 211));
    for (i = 0; i < 100; i++) {                         /* de maatstreepjes langs de rand */
        int len = (i % 10 == 0) ? 8 : 4;
        a = rot + (float)i * 0.0628319f;
        sn = fm_sinf(a); cs = fm_cosf(a);
        cv_line(cx + (int)(sn * (float)(R - 3)), cy - (int)(cs * (float)(R - 3)),
                cx + (int)(sn * (float)(R - 3 - len)), cy - (int)(cs * (float)(R - 3 - len)), RGB(20, 20, 22));
    }
    vc_disc(cx, cy, R - 12, RGB(70, 70, 74));
    vc_disc(cx, cy, R - 13, RGB(14, 14, 16));           /* de matzwarte plaat */
    a = rot; sn = fm_sinf(a); cs = fm_cosf(a);          /* de witte wijzer */
    cv_line(cx + (int)(sn * 15.0f), cy - (int)(cs * 15.0f), cx + (int)(sn * 26.0f), cy - (int)(cs * 26.0f), VC_INK);
    cv_line(cx + (int)(sn * 15.0f) + 1, cy - (int)(cs * 15.0f), cx + (int)(sn * 26.0f) + 1, cy - (int)(cs * 26.0f), VC_INK);
    cv_rect(cx - 2, cy - R - 4, 5, 2, VC_INK);          /* vast referentiemerkje boven de ring */
    cv_rect(cx - 1, cy - R - 2, 3, 2, VC_INK);
    cv_rect(cx - 18, cy - 7, 36, 15, RGB(120, 120, 124));   /* het afleesvenstertje */
    cv_rect(cx - 17, cy - 6, 34, 13, RGB(228, 228, 218));
    t[0] = (char)('0' + P / 100); t[1] = '|'; t[2] = (char)('0' + P / 10 % 10); t[3] = (char)('0' + P % 10); t[4] = 0;
    cv_text(cx - text_w(&FONT_XS, t) / 2, cy - 6, &FONT_XS, t, RGB(16, 16, 18));
}

/* de rode envelope-led: fel tijdens attack/on, dimmend tijdens decay, donkerrood tijdens off */
static void vc_led(int cx, int cy, int r)
{
    float lv = (vc_stage == 1 || vc_stage == 2) ? 1.0f : (vc_stage == 3 ? fm_clampf(vc_env, 0.0f, 1.0f) : 0.0f);
    vc_disc(cx, cy, r + 1, VC_RULE);
    vc_disc(cx, cy, r, RGB(62 + (int)(193.0f * lv), 8 + (int)(40.0f * lv), 8 + (int)(26.0f * lv)));
    if (lv > 0.5f) vc_disc(cx - r / 3, cy - r / 3, r / 3, RGB(255, 190, 170));
}

/* de analoge naaldmeter: crème plaat, zwarte boog en wijzer; MTR-kolom (anders de trapezium) */
static void vc_meter_draw(void)
{
    int i, cx = 210, cy = 70, px = 0, py = 0;
    float a, sn, cs, pos = fm_clampf(vc_meter, 0.0f, 1.0f);
    cv_text(cx - text_w(&FONT_XS, "METER") / 2, 0, &FONT_XS, "METER", VC_INK);
    cv_rect(183, 14, 54, 62, RGB(96, 92, 76));
    cv_rect(184, 15, 52, 60, RGB(236, 228, 200));
    for (i = 0; i <= 20; i++) {
        a = (-50.0f + 5.0f * (float)i) * 0.0174533f;
        sn = fm_sinf(a); cs = fm_cosf(a);
        if (i > 0) cv_line(px, py, cx + (int)(sn * 30.0f), cy - (int)(cs * 30.0f), RGB(16, 16, 18));
        px = cx + (int)(sn * 30.0f); py = cy - (int)(cs * 30.0f);
        if (i % 5 == 0)
            cv_line(px, py, cx + (int)(sn * 36.0f), cy - (int)(cs * 36.0f), RGB(16, 16, 18));
    }
    a = (-50.0f + 100.0f * pos) * 0.0174533f;
    sn = fm_sinf(a); cs = fm_cosf(a);
    cv_line(cx, cy, cx + (int)(sn * 28.0f), cy - (int)(cs * 28.0f), RGB(10, 10, 12));
    cv_line(cx + 1, cy, cx + 1 + (int)(sn * 28.0f), cy - (int)(cs * 28.0f), RGB(10, 10, 12));
    vc_disc(cx, cy, 3, RGB(10, 10, 12));
}

static const char *vc_pin_name(int v) { return v < 0 ? "RED" : v == 0 ? "-" : v <= 33 ? "BLUE" : v <= 66 ? "GREEN" : "WHITE"; }

#define VC_MX0 44
#define VC_CW 21
#define VC_MY0 13
#define VC_RH 14
static void vc_draw_matrix(void)
{
    int r, c, x, y;
    for (c = 0; c < NDST; c++)
        cv_text(VC_MX0 + c * VC_CW + (VC_CW - text_w(&FONT_XS, VC_DST_S[c])) / 2, 0, &FONT_XS, VC_DST_S[c], c == vc_col ? VC_INK : VC_INK2);
    vc_hline(VC_MX0, VC_MY0 + vc_row * VC_RH + 7, NDST * VC_CW, RGB(52, 52, 56));         /* kruis van de cursor */
    cv_rect(VC_MX0 + vc_col * VC_CW + 10, VC_MY0, 1, NSRC * VC_RH, RGB(52, 52, 56));
    for (r = 0; r < NSRC; r++) {
        cv_text(2, VC_MY0 + r * VC_RH + 1, &FONT_XS, VC_SRC[r], r == vc_row ? VC_INK : VC_INK2);
        for (c = 0; c < NDST; c++) {
            int cx = VC_MX0 + c * VC_CW + 10, cy = VC_MY0 + r * VC_RH + 7, v = vc_set.m[r][c];
            vc_disc(cx, cy, 3, RGB(96, 96, 102));        /* gat */
            vc_disc(cx, cy, 1, RGB(6, 6, 8));
            if (v) {
                vc_disc(cx, cy, 6, RGB(10, 10, 12));
                vc_disc(cx, cy, 5, vc_pin_colour(v));
                vc_disc(cx - 2, cy - 2, 1, VC_INK);
            }
        }
    }
    x = VC_MX0 + vc_col * VC_CW; y = VC_MY0 + vc_row * VC_RH;      /* haken om het gekozen punt */
    cv_rect(x, y, VC_CW, 1, VC_INK); cv_rect(x, y + VC_RH - 1, VC_CW, 1, VC_INK);
    cv_rect(x, y, 1, VC_RH, VC_INK); cv_rect(x + VC_CW - 1, y, 1, VC_RH, VC_INK);
}

/* ---- het aparte FX-scherm: modern, donkerblauw met cyaan en amber (los van het VCS 3-paneel) ---- */
#define FX_BG RGB(8, 14, 26)
#define FX_PANEL RGB(18, 28, 44)
#define FX_RULE RGB(44, 62, 88)
#define FX_CYAN RGB(40, 220, 240)
#define FX_AMBER RGB(255, 176, 32)
#define FX_DIM RGB(110, 132, 160)
#define FX_TXT RGB(214, 228, 242)

static void vc_fx_arc(int cx, int cy, int r, float t, uint16_t c)
{
    int i;
    for (i = 0; i <= 36; i++) {
        float f = (float)i / 36.0f, a = (-135.0f + 270.0f * f) * 0.0174533f;
        int x = cx + (int)(fm_sinf(a) * (float)r), y = cy - (int)(fm_cosf(a) * (float)r), on = f <= t + 0.0001f;
        vc_disc(x, y, on ? 2 : 1, on ? c : FX_RULE);
    }
}

static float vc_fx_pos(uint32_t ms, uint32_t T)     /* 0 = links, 1 = rechts: de bal stuitert elke TIME heen of terug */
{
    float p = (float)(ms % (2u * T)) / (float)T;
    return p <= 1.0f ? p : 2.0f - p;
}

static void vc_draw_fx(void)
{
    static const char *const NM[4] = {"MIX", "TIME", "FDBK", "TONE"};
    static const char *const TITLE = "STEREO PING-PONG DELAY";
    int k, j, show_msg = plat_ms() < vc_msg_until;
    uint32_t now = plat_ms(), T = (uint32_t)vc_fx_ms(vc_set.fx[1]);
    char t[24], n[8];

    cv_begin(240, 48, FX_BG);                                       /* kop */
    cv_rect(0, 0, 240, 3, FX_CYAN);
    cv_text(8, 9, &FONT_XS, "FX", FX_CYAN);
    cv_text(232 - text_w(&FONT_XS, vc_set.fx_on ? "ON" : "BYPASS"), 9, &FONT_XS, vc_set.fx_on ? "ON" : "BYPASS", vc_set.fx_on ? FX_AMBER : FX_DIM);
    if (text_w(&FONT_B, TITLE) <= 224) cv_text(8, 22, &FONT_B, TITLE, FX_TXT);
    else cv_text(8, 24, &FONT_XS, TITLE, FX_TXT);
    cv_rect(8, 44, 224, 1, FX_RULE);
    cv_blit(0, 0);

    cv_begin(240, 144, FX_BG);                                      /* midden: ping-pong indicator + 4 regelaars */
    cv_rect(6, 2, 228, 48, FX_RULE);
    cv_rect(7, 3, 226, 46, FX_PANEL);
    cv_text(12, 20, &FONT_XS, "L", FX_CYAN);
    cv_text(224, 20, &FONT_XS, "R", FX_CYAN);
    cv_rect(30, 26, 180, 1, FX_RULE);
    {
        float p0 = vc_fx_pos(now, T);
        vc_disc(30, 26, 4, p0 < 0.08f ? FX_CYAN : FX_RULE);
        vc_disc(210, 26, 4, p0 > 0.92f ? FX_CYAN : FX_RULE);
        for (j = 2; j >= 0; j--) {                                   /* de bal met een staartje van echo's */
            float p = vc_fx_pos(now - (uint32_t)j * 45u, T);
            int x = 30 + (int)(180.0f * p), lv = j == 0 ? 255 : (j == 1 ? 120 : 60);
            vc_disc(x, 26, j == 0 ? 6 : 5, RGB(lv, lv * 176 / 255, lv * 32 / 255));
        }
    }
    cv_text(12, 38, &FONT_XS, "ECHO", FX_DIM);
    vc_num((int32_t)T, n);
    t[0] = 0; vc_cat(t, n); vc_cat(t, " MS");
    cv_text(228 - text_w(&FONT_XS, t), 38, &FONT_XS, t, FX_DIM);
    for (k = 0; k < 4; k++) {
        int cx = 30 + k * 60, cy = 92, hi = k == 2 ? 90 : 100;
        float tt = (float)vc_set.fx[k] / (float)hi, a = (-135.0f + 270.0f * tt) * 0.0174533f;
        cv_text(cx - text_w(&FONT_XS, NM[k]) / 2, 58, &FONT_XS, NM[k], FX_DIM);
        vc_fx_arc(cx, cy, 21, tt, FX_CYAN);
        vc_disc(cx, cy, 14, FX_PANEL);
        cv_line(cx + (int)(fm_sinf(a) * 5.0f), cy - (int)(fm_cosf(a) * 5.0f), cx + (int)(fm_sinf(a) * 13.0f), cy - (int)(fm_cosf(a) * 13.0f), FX_TXT);
        t[0] = 0;
        if (k == 1) { vc_num((int32_t)vc_fx_ms(vc_set.fx[1]), n); vc_cat(t, n); vc_cat(t, "MS"); }
        else { vc_num(vc_set.fx[k], n); vc_cat(t, n); vc_cat(t, "%"); }
        cv_text(cx - text_w(&FONT_B, t) / 2, 120, &FONT_B, t, FX_AMBER);
    }
    cv_blit(0, 48);

    cv_begin(240, 48, FX_BG);                                       /* voet */
    cv_rect(8, 0, 224, 1, FX_RULE);
    if (show_msg) {
        cv_text(8, 14, &FONT_B, vc_msg, FX_AMBER);
    } else {
        vc_disc(14, 16, 5, FX_RULE);
        vc_disc(14, 16, 4, vc_set.fx_on ? FX_CYAN : FX_PANEL);
        cv_text(26, 12, &FONT_XS, vc_set.fx_on ? "DELAY ON" : "DELAY OFF", FX_TXT);
        cv_text(8, 30, &FONT_XS, "FX: BYPASS    SELECT: VCS 3", FX_DIM);
    }
    cv_blit(0, 192);
}

static void vc_draw(void)
{
    int k, show_msg = plat_ms() < vc_msg_until;
    char t[24];
    static const char *const NAME[NPAGE] = {"OSCILLATOR 1", "OSCILLATOR 2", "OSCILLATOR 3", "OUTPUT", "FILTER", "TRAPEZOID", "JOYSTICK", "MATRIX"};

    if (vc_fxpage) { vc_draw_fx(); return; }

    /* kop: opdruk, titel, envelope-led, paginapuntjes */
    cv_begin(240, 48, VC_PANEL);
    cv_text(8, 4, &FONT_XS, "VCS 3", VC_INK2);
    cv_text(8, 18, &FONT_B, NAME[vc_page], VC_INK);
    vc_led(142, 10, 4);
    for (k = 0; k < NPAGE; k++)
        vc_disc(158 + k * 11, 10, k == vc_page ? 3 : 2, k == vc_page ? C_HI : VC_RULE);
    if (vc_page == PG_ENV) {
        cv_text(184, 24, &FONT_XS, "ENV", VC_INK2);
        vc_led(214, 30, 8);
    }
    vc_hline(8, 44, 224, VC_INK);
    cv_blit(0, 0);

    /* midden: vernier + knoppen, of de matrix */
    cv_begin(240, 144, VC_PANEL);
    if (vc_page == PG_MTX) {
        vc_draw_matrix();
    } else if (vc_page == PG_JOY) {
        int w, tl = vc_set.jtilt;
        vc_joystick_unit(4, 7);
        cv_text(146, 14, &FONT_XS, "K1 ANG", VC_INK2);               /* rechts, onder elkaar: K1 = hoek, K2 = kanteling */
        vc_num(vc_set.jang, t);
        w = text_w(&FONT_B, t);
        cv_text(222 - w, 24, &FONT_B, t, C_HI);
        vc_disc(227, 27, 3, C_HI);                          /* het graden-teken */
        vc_disc(227, 27, 1, VC_PANEL);
        cv_text(146, 48, &FONT_XS, "K2 TILT", VC_INK2);
        t[0] = 0;
        if (tl > 0) vc_cat(t, "+");
        { char n[8]; vc_num(tl, n); vc_cat(t, n); }
        vc_cat(t, "%");
        cv_text(232 - text_w(&FONT_B, t), 58, &FONT_B, t, C_HI);
        cv_rect(146, 86, 86, 5, VC_RULE);                   /* kantelbalk: midden = neutraal */
        cv_rect(147, 87, 84, 3, RGB(6, 6, 8));
        if (tl > 0) cv_rect(189, 87, tl * 42 / 100, 3, C_HI);
        else if (tl < 0) cv_rect(189 + tl * 42 / 100, 87, -tl * 42 / 100, 3, C_HI);
        cv_rect(188, 83, 1, 11, VC_INK2);
        cv_text(146, 98, &FONT_XS, "BACK", VC_INK2);
        cv_text(232 - text_w(&FONT_XS, "FWD"), 98, &FONT_XS, "FWD", VC_INK2);
    } else if (vc_page <= PG_O3) {
        cv_text(64 - text_w(&FONT_XS, "FREQ") / 2, 0, &FONT_XS, "FREQ", VC_INK);
        vc_vernier(64, 58, vc_set.vern[vc_page]);
        for (k = 1; k < 4; k++) {
            const vc_par_t *p = &VC_PAR[vc_page][k];
            const char *val = t;
            int cx = 136 + (k - 1) * 40, ndet = k == 1 ? 4 : (k == 3 ? 2 : 0);
            float tt = (float)(vc_set.v[vc_page][k] - p->lo) / (float)(p->hi - p->lo);
            cv_text(cx - text_w(&FONT_XS, p->name) / 2, 14, &FONT_XS, p->name, VC_INK);
            vc_knob(cx, 44, 11, tt, ndet, vc_cap(vc_page, k));
            if (ndet == 4) val = VC_WAVE[vc_set.v[vc_page][k]];
            else if (ndet == 2) val = vc_set.v[vc_page][k] ? "ON" : "OFF";
            else vc_num(vc_set.v[vc_page][k], t);
            cv_text(cx - text_w(&FONT_B, val) / 2, 66, &FONT_B, val, C_HI);
        }
        vc_window_scope();
    } else {
        for (k = 0; k < 4; k++) {
            const vc_par_t *p = &VC_PAR[vc_page][k];
            int cx = 30 + k * 60;
            float tt;
            if (p->name[0] == '-') continue;
            tt = (float)(vc_set.v[vc_page][k] - p->lo) / (float)(p->hi - p->lo);
            cv_text(cx - text_w(&FONT_XS, p->name) / 2, 0, &FONT_XS, p->name, VC_INK);
            vc_knob(cx, 46, 20, tt, 0, vc_cap(vc_page, k));
            vc_num(vc_set.v[vc_page][k], t);
            cv_text(cx - text_w(&FONT_B, t) / 2, 80, &FONT_B, t, C_HI);
        }
        if (vc_page == PG_FLT) vc_meter_draw();
        if (vc_page == PG_ENV) vc_window_env();
        else vc_window_scope();
    }
    cv_blit(0, 48);

    /* voet: lampjes, octaaf, of de route van de matrix */
    cv_begin(240, 48, VC_PANEL);
    vc_hline(8, 0, 224, VC_INK);
    if (vc_page == PG_MTX && !(show_msg && vc_msg_preset)) {
        int v = vc_set.m[vc_row][vc_col];
        t[0] = 0;
        vc_cat(t, VC_SRC[vc_row]);
        vc_cat(t, " > ");
        vc_cat(t, VC_DST[vc_col]);
        cv_text(8, 8, &FONT_B, t, VC_INK);
        vc_num(v, t);
        cv_text(8, 28, &FONT_XS, "LEVEL", VC_INK2);
        cv_text(46, 24, &FONT_B, t, v ? C_HI : VC_INK2);
        cv_text(80, 28, &FONT_XS, vc_pin_name(v), v ? vc_pin_colour(v) : VC_INK2);
        cv_text(124, 28, &FONT_XS, "ROW COL COARSE FINE", VC_INK2);
    } else if (show_msg) {
        cv_text(8, 14, &FONT_B, vc_msg, C_HI);
    } else {
        vc_num(vc_set.octave, t);
        cv_text(8, 10, &FONT_XS, "OCTAVE", VC_INK2);
        cv_text(8, 26, &FONT_B, t, VC_INK);
        vc_lamp(110, 16, vc_drone, RGB(240, 70, 50));
        cv_text(110 - text_w(&FONT_XS, "DRONE") / 2, 28, &FONT_XS, "DRONE", VC_INK2);
        vc_lamp(168, 16, vc_set.loop, RGB(120, 240, 90));
        cv_text(168 - text_w(&FONT_XS, "LOOP") / 2, 28, &FONT_XS, "LOOP", VC_INK2);
        vc_lamp(212, 16, vc_note >= 0, RGB(240, 190, 60));
        cv_text(212 - text_w(&FONT_XS, "NOTE") / 2, 28, &FONT_XS, "NOTE", VC_INK2);
    }
    cv_blit(0, 192);
}

void app_splash(void)                            /* het eerste scherm bij het opstarten */
{
    static const uint16_t pins[7] = {RGB(70, 130, 235), RGB(70, 200, 100), RGB(240, 240, 235), RGB(225, 60, 50),
                                     RGB(70, 130, 235), RGB(70, 200, 100), RGB(240, 240, 235)};
    int i;
    lcd_fill(0, 0, 240, 240, VC_PANEL);
    cv_begin(240, 120, VC_PANEL);
    cv_rect(24, 2, 192, 1, VC_INK);
    cv_text((240 - text_w(&APP_BIG_FONT, "VCS 3")) / 2, 14, &APP_BIG_FONT, "VCS 3", VC_INK);
    cv_rect(24, 70, 192, 1, VC_INK);
    cv_text((240 - text_w(&FONT_XS, "FM-1 EDITION  V" VC_VERSION)) / 2, 80, &FONT_XS, "FM-1 EDITION  V" VC_VERSION, VC_INK2);
    for (i = 0; i < 7; i++) {
        vc_disc(48 + i * 24, 108, 4, VC_RULE);
        vc_disc(48 + i * 24, 108, 3, pins[i]);
    }
    cv_blit(0, 60);
}

void app_input_only(void) { vc_input(); }
void app_ui_init(void) { lcd_fill(0, 0, 240, 240, C_BLACK); vc_redraw = 1; }

void app_frame(void)
{
    uint32_t now = plat_ms();
    vc_input();
    if (vc_redraw || now - vc_drawn_at >= 66u) {
        vc_redraw = 0;
        vc_drawn_at = now;
        vc_draw();
    }
}
