/* SPDX-License-Identifier: MPL-2.0 */
/* VCS 3: drie oscillatoren, ruis, ringmodulator, trapezium-envelope, resonant filter, galm,
 * met een 7x7 matrix en exponentiele FM. Monofoon. Alles intern op 88,2 kHz (2x oversampling).
 * Alle namen beginnen met vc_ of VC_: de app wordt in een "unity build" met het platform samengevoegd. */
#include "fastmath.h"

#define VC_MAGIC 0x44523403u
enum { VC_SIN, VC_TRI, VC_SAW, VC_SQR };
enum { S_O1, S_O2, S_O3, S_NOI, S_RING, S_ENV, S_FLT, S_JX, S_JY, NSRC };            /* bronnen (rijen) */
enum { D_O1, D_O2, D_O3, D_CUT, D_FIN, D_OUT, D_AMP, NDST };            /* bestemmingen (kolommen) */
enum { PG_O1, PG_O2, PG_O3, PG_MIX, PG_FLT, PG_ENV, PG_JOY, PG_MTX, NPAGE };
#define VC_FS 88200.0f

static struct {
    uint32_t magic;
    int8_t v[7][4];
    int8_t m[NSRC][NDST];
    int8_t octave, loop;
} vc_set;

typedef struct { const char *name; int8_t lo, hi, def; } vc_par_t;
static const vc_par_t VC_PAR[7][4] = {
    {{"FREQ", -48, 48, 0},  {"SHAPE", 0, 3, VC_SAW}, {"FINE", -99, 99, 0}, {"KEY", 0, 1, 1}},
    {{"FREQ", -48, 48, 0},  {"SHAPE", 0, 3, VC_SQR}, {"FINE", -99, 99, 7}, {"KEY", 0, 1, 1}},
    {{"FREQ", -48, 48, 0},  {"SHAPE", 0, 3, VC_SIN}, {"FINE", -99, 99, 0}, {"LFO", 0, 1, 1}},
    {{"COLOR", 0, 100, 100}, {"REVERB", 0, 100, 15},  {"DECAY", 0, 100, 50},  {"LEVEL", 0, 100, 70}},
    {{"CUTOFF", 0, 100, 65},   {"RESON", 0, 100, 20},    {"KEY", 0, 100, 50},  {"-", 0, 0, 0}},
    {{"ATTACK", 0, 100, 10},   {"ON", 0, 100, 40},    {"DECAY", 0, 100, 50},   {"OFF", 0, 100, 40}},
    {{"X", -99, 99, 0},        {"Y", -99, 99, 0},     {"X RANGE", 0, 100, 100}, {"Y RANGE", 0, 100, 100}},
};
static const char *const VC_WAVE[4] = {"SIN", "TRI", "SAW", "SQR"};
static const char *const VC_SRC[NSRC] = {"OSC1", "OSC2", "OSC3", "NOISE", "RING", "TRAP", "FILT", "JOY X", "JOY Y"};
static const char *const VC_DST[NDST] = {"OSC1 FREQ", "OSC2 FREQ", "OSC3 FREQ", "CUTOFF", "FILTER IN", "OUTPUT", "LEVEL"};
static const char *const VC_DST_S[NDST] = {"F1", "F2", "F3", "CUT", "IN", "OUT", "LVL"};

/* ------------------------------------------------------------------ geluid --- */
static volatile int32_t vc_note = -1, vc_pitch = 60;
static volatile int vc_drone;
static float vc_ph[3], vc_src[NSRC], vc_noise_lp, vc_jx, vc_jy;
static float vc_ic1, vc_ic2;                   /* filtertoestand */
static float vc_env;
static int vc_stage, vc_was_gate;
static uint32_t vc_cnt, vc_rng = 22222u;
#define VC_NSCOPE 220
static int8_t vc_scope[VC_NSCOPE];
static uint32_t vc_scope_i;

/* galm: vier combfilters en twee allpass, op 44,1 kHz */
#define VC_C0 1557
#define VC_C1 1617
#define VC_C2 1491
#define VC_C3 1422
#define VC_A0 556
#define VC_A1 441
static float vc_cb0[VC_C0], vc_cb1[VC_C1], vc_cb2[VC_C2], vc_cb3[VC_C3], vc_ab0[VC_A0], vc_ab1[VC_A1];
static int vc_ci0, vc_ci1, vc_ci2, vc_ci3, vc_ai0, vc_ai1;
static float vc_cd0, vc_cd1, vc_cd2, vc_cd3;

static inline float vc_comb(float *b, int n, int *idx, float *damp, float x, float fb)
{
    float y = b[*idx];
    *damp += 0.3f * (y - *damp);
    b[*idx] = x + *damp * fb;
    if (++*idx >= n) *idx = 0;
    return y;
}
static inline float vc_allp(float *b, int n, int *idx, float x)
{
    float d = b[*idx], y = d - x;
    b[*idx] = x + d * 0.5f;
    if (++*idx >= n) *idx = 0;
    return y;
}

static inline float vc_blep(float t, float dt)
{
    if (t < dt) { t /= dt; return t + t - t * t - 1.0f; }
    if (t > 1.0f - dt) { t = (t - 1.0f) / dt; return t * t + t + t + 1.0f; }
    return 0.0f;
}

static inline float vc_osc(int k, float inc, int wave)
{
    float t, s, dt = fm_clampf(inc, 0.000001f, 0.45f);
    t = vc_ph[k] + dt;
    if (t >= 1.0f) t -= 1.0f;
    vc_ph[k] = t;
    if (wave == VC_SIN) return fm_sinf(t * FM_TWO_PI);
    if (wave == VC_TRI) return 4.0f * fm_fabsf(t - 0.5f) - 1.0f;
    if (wave == VC_SAW) return 2.0f * t - 1.0f - vc_blep(t, dt);
    s = t < 0.5f ? 1.0f : -1.0f;
    s += vc_blep(t, dt);
    t += 0.5f;
    if (t >= 1.0f) t -= 1.0f;
    return s - vc_blep(t, dt);
}

static float vc_hz_inc(float semis)             /* fasestap per stap bij 88,2 kHz; semis t.o.v. A4 */
{
    return 440.0f / VC_FS * fm_exp2f(semis / 12.0f);
}

static float vc_time_s(int knob)                /* 2 ms .. 2 s */
{
    return 0.002f * fm_exp2f((float)knob * 0.1f);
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
    int j, p, s, d, np = 0, has_amp = 0;
    uint8_t ps[NSRC * NDST], pd[NSRC * NDST];
    float pg[NSRC * NDST];
    float key, inc1, inc2, inc3, noise_col, cut_oct0, g0, k_res, vol, rev_mix, rev_fb, gain;
    float a_inc, d_inc, jx_t, jy_t;
    uint32_t on_cnt, off_cnt;
    int gate;

    vc_midi_in();
    key = (float)(vc_pitch - 69);
    inc1 = vc_hz_inc((vc_set.v[PG_O1][3] ? key : 0.0f) + vc_set.v[PG_O1][0] + vc_set.v[PG_O1][2] * 0.01f);
    inc2 = vc_hz_inc((vc_set.v[PG_O2][3] ? key : 0.0f) + vc_set.v[PG_O2][0] + vc_set.v[PG_O2][2] * 0.01f);
    inc3 = vc_set.v[PG_O3][3] ? vc_hz_inc((float)vc_set.v[PG_O3][0] - 96.0f + vc_set.v[PG_O3][2] * 0.01f)
                              : vc_hz_inc(key + vc_set.v[PG_O3][0] + vc_set.v[PG_O3][2] * 0.01f);
    noise_col = 0.02f + 0.98f * vc_set.v[PG_MIX][0] / 100.0f;
    rev_mix = vc_set.v[PG_MIX][1] / 100.0f;
    rev_fb = 0.70f + 0.28f * vc_set.v[PG_MIX][2] / 100.0f;
    vol = vc_set.v[PG_MIX][3] / 100.0f;
    cut_oct0 = vc_set.v[PG_FLT][0] * 0.1f + (key + 9.0f) / 12.0f * vc_set.v[PG_FLT][2] / 100.0f - 1.0f;   /* 20 Hz * 2^oct */
    k_res = 2.0f - 1.98f * vc_set.v[PG_FLT][1] / 100.0f;
    g0 = 0.0f;                                  /* g bij het basis-cutoff, hieronder gezet */
    {
        float fc = fm_clampf(20.0f * fm_exp2f(cut_oct0 + 1.0f), 20.0f, 18000.0f);
        g0 = fm_tanf(FM_PI * fc / VC_FS);
    }
    a_inc = 1.0f / (vc_time_s(vc_set.v[PG_ENV][0]) * VC_FS);
    d_inc = 1.0f / (vc_time_s(vc_set.v[PG_ENV][2]) * VC_FS);
    on_cnt = (uint32_t)(vc_time_s(vc_set.v[PG_ENV][1]) * VC_FS);
    off_cnt = (uint32_t)(vc_time_s(vc_set.v[PG_ENV][3]) * VC_FS);
    jx_t = vc_set.v[PG_JOY][0] / 99.0f * vc_set.v[PG_JOY][2] / 100.0f;
    jy_t = vc_set.v[PG_JOY][1] / 99.0f * vc_set.v[PG_JOY][3] / 100.0f;
    gate = vc_note >= 0 || vc_drone;
    gain = (float)master_q12 / 4096.0f * 8000000.0f * vol;

    for (s = 0; s < NSRC; s++)                  /* actieve matrixpunten */
        for (d = 0; d < NDST; d++)
            if (vc_set.m[s][d]) {
                ps[np] = (uint8_t)s; pd[np] = (uint8_t)d;
                pg[np] = vc_set.m[s][d] / 99.0f;
                if (d == D_AMP) has_amp = 1;
                np++;
            }

    if (gate && !vc_was_gate && !vc_set.loop) vc_stage = 1;
    vc_was_gate = gate;

    for (i = 0; i < n; i++) {
        float pair = 0.0f;
        for (j = 0; j < 2; j++) {
            float acc[NDST] = {0, 0, 0, 0, 0, 0, 0}, white, o1, o2, o3, g, a1, a2, a3, v1, v2, v3, lp, amp, step_out = 0.0f;
            for (p = 0; p < np; p++)            /* modulatie van de vorige stap */
                if (pd[p] <= D_CUT) acc[pd[p]] += vc_src[ps[p]] * pg[p];

            o3 = vc_osc(2, acc[D_O3] != 0.0f ? inc3 * fm_exp2f(acc[D_O3] * 4.0f) : inc3, vc_set.v[PG_O3][1]);
            o1 = vc_osc(0, acc[D_O1] != 0.0f ? inc1 * fm_exp2f(acc[D_O1] * 4.0f) : inc1, vc_set.v[PG_O1][1]);
            o2 = vc_osc(1, acc[D_O2] != 0.0f ? inc2 * fm_exp2f(acc[D_O2] * 4.0f) : inc2, vc_set.v[PG_O2][1]);

            vc_rng ^= vc_rng << 13; vc_rng ^= vc_rng >> 17; vc_rng ^= vc_rng << 5;
            white = (float)(int32_t)vc_rng * (1.0f / 2147483648.0f);
            vc_noise_lp += noise_col * (white - vc_noise_lp);

            /* envelope (trapezium) */
            if (vc_set.loop) {
                if (vc_stage == 0) vc_stage = 1;
                if (vc_stage == 1) { vc_env += a_inc; if (vc_env >= 1.0f) { vc_env = 1.0f; vc_stage = 2; vc_cnt = on_cnt; } }
                else if (vc_stage == 2) { if (vc_cnt) vc_cnt--; else vc_stage = 3; }
                else if (vc_stage == 3) { vc_env -= d_inc; if (vc_env <= 0.0f) { vc_env = 0.0f; vc_stage = 4; vc_cnt = off_cnt; } }
                else { if (vc_cnt) vc_cnt--; else vc_stage = 1; }
            } else {
                if (vc_stage == 1) { vc_env += a_inc; if (vc_env >= 1.0f) { vc_env = 1.0f; vc_stage = 2; } }
                else if (vc_stage == 2) { if (!gate) vc_stage = 3; }
                else if (vc_stage == 3) { vc_env -= d_inc; if (vc_env <= 0.0f) { vc_env = 0.0f; vc_stage = 0; } }
                else if (vc_stage == 4) vc_stage = 0;
            }

            vc_src[S_O1] = o1; vc_src[S_O2] = o2; vc_src[S_O3] = o3;
            vc_src[S_NOI] = vc_noise_lp * 1.6f;
            vc_src[S_RING] = o1 * o2;
            vc_src[S_ENV] = vc_env;
            vc_jx += 0.001f * (jx_t - vc_jx);            /* gladgestreken: geen krakjes bij het draaien */
            vc_jy += 0.001f * (jy_t - vc_jy);
            vc_src[S_JX] = vc_jx; vc_src[S_JY] = vc_jy;

            for (p = 0; p < np; p++)            /* filteringang en cutoff-modulatie */
                if (pd[p] == D_FIN) acc[D_FIN] += vc_src[ps[p]] * pg[p];

            if (acc[D_CUT] != 0.0f) {
                float fc = fm_clampf(20.0f * fm_exp2f(cut_oct0 + 1.0f + acc[D_CUT] * 5.0f), 20.0f, 18000.0f);
                g = fm_tanf(FM_PI * fc / VC_FS);
            } else {
                g = g0;
            }
            a1 = 1.0f / (1.0f + g * (g + k_res)); a2 = g * a1; a3 = g * a2;
            v3 = acc[D_FIN] * 0.5f + white * 0.00002f - vc_ic2;          /* klein ruisje: het filter kan zelf gaan zingen */
            v1 = a1 * vc_ic1 + a2 * v3;
            v2 = vc_ic2 + a2 * vc_ic1 + a3 * v3;
            vc_ic1 = fm_clampf(2.0f * v1 - vc_ic1, -4.0f, 4.0f);
            vc_ic2 = fm_clampf(2.0f * v2 - vc_ic2, -4.0f, 4.0f);
            lp = v2;
            vc_src[S_FLT] = lp;

            amp = 0.0f;
            for (p = 0; p < np; p++) {          /* uitgang en versterking (AMP vermenigvuldigt de uitgang) */
                if (pd[p] == D_OUT) step_out += vc_src[ps[p]] * pg[p];
                else if (pd[p] == D_AMP) amp += vc_src[ps[p]] * pg[p];
            }
            if (has_amp) step_out *= fm_clampf(amp, -1.0f, 2.0f);
            pair += step_out * 0.5f;
        }
        {
            float y = pair, wet, r;
            y = fm_tanhf(y * 0.8f);
            r = vc_comb(vc_cb0, VC_C0, &vc_ci0, &vc_cd0, y, rev_fb) + vc_comb(vc_cb1, VC_C1, &vc_ci1, &vc_cd1, y, rev_fb)
              + vc_comb(vc_cb2, VC_C2, &vc_ci2, &vc_cd2, y, rev_fb) + vc_comb(vc_cb3, VC_C3, &vc_ci3, &vc_cd3, y, rev_fb);
            wet = vc_allp(vc_ab1, VC_A1, &vc_ai1, vc_allp(vc_ab0, VC_A0, &vc_ai0, r * 0.25f));
            y = y * (1.0f - 0.5f * rev_mix) + wet * rev_mix * 1.2f;
            if ((i & 1u) == 0) {
                vc_scope[vc_scope_i] = (int8_t)(fm_clampf(y, -1.0f, 1.0f) * 100.0f);
                vc_scope_i = (vc_scope_i + 1u) % VC_NSCOPE;
            }
            y = fm_clampf(y, -1.0f, 1.0f);
            lr[2 * i] = lr[2 * i + 1] = (int32_t)(y * gain);
        }
    }
}

void app_panic(void) { vc_note = -1; vc_drone = 0; vc_env = 0.0f; vc_stage = 0; }

static void vc_defaults(void)
{
    int p, k;
    vc_set.magic = VC_MAGIC;
    vc_set.octave = 0;
    vc_set.loop = 0;
    for (p = 0; p < 7; p++)
        for (k = 0; k < 4; k++)
            vc_set.v[p][k] = VC_PAR[p][k].def;
    for (p = 0; p < NSRC; p++)
        for (k = 0; k < NDST; k++)
            vc_set.m[p][k] = 0;
    vc_set.m[S_O1][D_FIN] = 99;                /* een speelbaar beginpunt */
    vc_set.m[S_O2][D_FIN] = 60;
    vc_set.m[S_FLT][D_OUT] = 99;
    vc_set.m[S_ENV][D_AMP] = 99;
    vc_set.m[S_ENV][D_CUT] = 40;
}

void app_init(void)
{
    if (plat_store_load(OBJ_SETTINGS, &vc_set, sizeof vc_set) != (int)sizeof vc_set || vc_set.magic != VC_MAGIC)
        vc_defaults();
}

/* ------------------------------------------------------------------- scherm --- */
static int vc_page, vc_row, vc_col, vc_redraw = 1;
static uint32_t vc_old_keys, vc_old_btn, vc_msg_until, vc_drawn_at;
static const char *vc_msg = "";

void app_say(const char *a, const char *b)
{
    (void)b;
    vc_msg = a;
    vc_msg_until = plat_ms() + 1200u;
    vc_redraw = 1;
}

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
    if (down & (1u << B_ENV)) { vc_set.loop = !vc_set.loop; vc_stage = vc_set.loop ? 1 : 0; app_say(vc_set.loop ? "TRAP LOOP" : "TRAP KEY", ""); }
    if (down & (1u << B_SAVE))
        app_say(plat_store_save(OBJ_SETTINGS, &vc_set, sizeof vc_set) == 0 ? "SAVED" : "ERROR", "");
    if ((e = plat_enc(EN_SELECT)) != 0) {
        vc_page = (int)clamp(vc_page + e, 0, NPAGE - 1);
        vc_redraw = 1;
    }
    if (vc_page == PG_MTX) {                   /* K1 rij, K2 kolom, K3 niveau (grof), K4 niveau (fijn) */
        int8_t *pt;
        if ((e = plat_enc(EN_K1)) != 0) { vc_row = (int)clamp(vc_row + e, 0, NSRC - 1); vc_redraw = 1; }
        if ((e = plat_enc(EN_K2)) != 0) { vc_col = (int)clamp(vc_col + e, 0, NDST - 1); vc_redraw = 1; }
        pt = &vc_set.m[vc_row][vc_col];
        if ((e = plat_enc(EN_K3)) != 0) { *pt = (int8_t)clamp(*pt + 5 * e, -99, 99); vc_redraw = 1; }
        if ((e = plat_enc(EN_K4)) != 0) { *pt = (int8_t)clamp(*pt + e, -99, 99); vc_redraw = 1; }
    } else {
        for (k = 0; k < 4; k++) {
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
    plat_leds(btn | (vc_drone ? 1u << B_PLAY : 0u) | (vc_set.loop ? 1u << B_ENV : 0u), keys);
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

/* een knop met schaal: t = 0..1 over 270 graden; ndet > 0: een schakelaar met die standen */
static void vc_knob(int cx, int cy, float t, int ndet)
{
    int i, nt = ndet ? ndet : 11;
    float a, sn, cs;
    for (i = 0; i < nt; i++) {
        float f = ndet ? (ndet == 2 ? 0.30f + 0.40f * (float)i : 0.10f + 0.80f * (float)i / (float)(ndet - 1))
                       : (float)i / 10.0f;
        int r0 = 24, r1 = (!ndet && (i % 5) != 0) ? 27 : 30;
        a = (-135.0f + 270.0f * f) * 0.0174533f;
        sn = fm_sinf(a); cs = fm_cosf(a);
        cv_line(cx + (int)(sn * (float)r0), cy - (int)(cs * (float)r0), cx + (int)(sn * (float)r1), cy - (int)(cs * (float)r1), VC_INK);
    }
    vc_disc(cx, cy, 21, VC_RULE);                /* rand */
    vc_disc(cx, cy, 20, RGB(10, 10, 12));        /* knop */
    vc_disc(cx, cy, 15, RGB(26, 26, 30));        /* kap */
    vc_disc(cx - 7, cy - 8, 3, RGB(52, 52, 58)); /* glans */
    a = (-135.0f + 270.0f * (ndet ? (ndet == 2 ? 0.30f + 0.40f * t : 0.10f + 0.80f * t) : t)) * 0.0174533f;
    sn = fm_sinf(a); cs = fm_cosf(a);
    cv_line(cx + (int)(sn * 5.0f), cy - (int)(cs * 5.0f), cx + (int)(sn * 20.0f), cy - (int)(cs * 20.0f), VC_INK);
    cv_line(cx + (int)(sn * 5.0f) + 1, cy - (int)(cs * 5.0f), cx + (int)(sn * 20.0f) + 1, cy - (int)(cs * 20.0f), VC_INK);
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
    float ta = vc_time_s(vc_set.v[PG_ENV][0]), to = vc_set.loop ? vc_time_s(vc_set.v[PG_ENV][1]) : 0.0f;
    float td = vc_time_s(vc_set.v[PG_ENV][2]), tu = vc_set.loop ? vc_time_s(vc_set.v[PG_ENV][3]) : 0.0f;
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

static void vc_window_joy(void)                  /* het veld waarin de joystick zich beweegt */
{
    int px = 120 + (int)(vc_jx * 105.0f), py = 123 - (int)(vc_jy * 18.0f);
    cv_rect(8, 102, 224, 42, VC_RULE);
    cv_rect(9, 103, 222, 40, RGB(6, 14, 10));
    cv_rect(10, 123, 220, 1, RGB(20, 44, 28));
    cv_rect(120, 104, 1, 38, RGB(20, 44, 28));
    vc_disc(px, py, 5, RGB(10, 10, 12));
    vc_disc(px, py, 4, RGB(240, 240, 235));
    vc_disc(px - 1, py - 1, 1, RGB(160, 160, 155));
}

static uint16_t vc_pin_colour(int v)
{
    if (v < 0) return RGB(225, 60, 50);          /* rood: omgekeerd */
    if (v <= 33) return RGB(70, 130, 235);       /* blauw: zacht */
    if (v <= 66) return RGB(70, 200, 100);       /* groen: middel */
    return RGB(240, 240, 235);                   /* wit: vol */
}

static void vc_draw_matrix(void)
{
    int r, c;
    for (c = 0; c < NDST; c++)
        cv_text(46 + c * 27 + (27 - text_w(&FONT_XS, VC_DST_S[c])) / 2, 0, &FONT_XS, VC_DST_S[c], c == vc_col ? VC_INK : VC_INK2);
    vc_hline(46, 13 + vc_row * 14 + 7, NDST * 27, RGB(52, 52, 56));                  /* kruis van de cursor */
    cv_rect(46 + vc_col * 27 + 13, 13, 1, NSRC * 14, RGB(52, 52, 56));
    for (r = 0; r < NSRC; r++) {
        cv_text(2, 13 + r * 14 + 1, &FONT_XS, VC_SRC[r], r == vc_row ? VC_INK : VC_INK2);
        for (c = 0; c < NDST; c++) {
            int cx = 46 + c * 27 + 13, cy = 13 + r * 14 + 7, v = vc_set.m[r][c];
            vc_disc(cx, cy, 3, RGB(96, 96, 102));        /* gat */
            vc_disc(cx, cy, 1, RGB(6, 6, 8));
            if (v) {
                vc_disc(cx, cy, 6, RGB(10, 10, 12));
                vc_disc(cx, cy, 5, vc_pin_colour(v));
                vc_disc(cx - 2, cy - 2, 1, VC_INK);
            }
        }
    }
    {                                                    /* haken om het gekozen punt */
        int x = 46 + vc_col * 27, y = 13 + vc_row * 14;
        cv_rect(x, y, 27, 1, VC_INK); cv_rect(x, y + 13, 27, 1, VC_INK);
        cv_rect(x, y, 1, 14, VC_INK); cv_rect(x + 26, y, 1, 14, VC_INK);
    }
}

static void vc_draw(void)
{
    int k, show_msg = plat_ms() < vc_msg_until;
    char t[24];
    static const char *const NAME[NPAGE] = {"OSCILLATOR 1", "OSCILLATOR 2", "OSCILLATOR 3", "OUTPUT", "FILTER", "TRAPEZOID", "JOYSTICK", "MATRIX"};

    /* kop: opdruk, titel, paginapuntjes */
    cv_begin(240, 48, VC_PANEL);
    cv_text(8, 4, &FONT_XS, "VCS 3", VC_INK2);
    cv_text(8, 18, &FONT_B, NAME[vc_page], VC_INK);
    for (k = 0; k < NPAGE; k++)
        vc_disc(158 + k * 11, 10, k == vc_page ? 3 : 2, k == vc_page ? C_HI : VC_RULE);
    vc_hline(8, 44, 224, VC_INK);
    cv_blit(0, 0);

    /* midden: de knoppen of de matrix */
    cv_begin(240, 144, VC_PANEL);
    if (vc_page == PG_MTX) {
        vc_draw_matrix();
    } else {
        for (k = 0; k < 4; k++) {
            const vc_par_t *p = &VC_PAR[vc_page][k];
            const char *val = t;
            int cx = 30 + k * 60, ndet = 0;
            float tt;
            if (p->name[0] == '-') continue;
            if (vc_page <= PG_O3 && k == 1) ndet = 4;
            else if (vc_page <= PG_O3 && k == 3) ndet = 2;
            tt = (float)(vc_set.v[vc_page][k] - p->lo) / (float)(p->hi - p->lo);
            cv_text(cx - text_w(&FONT_XS, p->name) / 2, 0, &FONT_XS, p->name, VC_INK);
            vc_knob(cx, 46, tt, ndet);
            if (ndet == 4) val = VC_WAVE[vc_set.v[vc_page][k]];
            else if (ndet == 2) val = vc_set.v[vc_page][k] ? ("ON") : "OFF";
            else vc_num(vc_set.v[vc_page][k], t);
            cv_text(cx - text_w(&FONT_B, val) / 2, 80, &FONT_B, val, C_HI);
        }
        if (vc_page == PG_ENV) vc_window_env();
        else if (vc_page == PG_JOY) vc_window_joy();
        else vc_window_scope();
    }
    cv_blit(0, 48);

    /* voet: lampjes, octaaf, of de route van de matrix */
    cv_begin(240, 48, VC_PANEL);
    vc_hline(8, 0, 224, VC_INK);
    if (vc_page == PG_MTX) {
        int v = vc_set.m[vc_row][vc_col];
        t[0] = 0;
        vc_cat(t, VC_SRC[vc_row]);
        vc_cat(t, " > ");
        vc_cat(t, VC_DST[vc_col]);
        cv_text(8, 8, &FONT_B, t, VC_INK);
        vc_num(v, t);
        cv_text(8, 28, &FONT_XS, "LEVEL", VC_INK2);
        cv_text(56, 24, &FONT_B, t, v ? C_HI : VC_INK2);
        cv_text(104, 28, &FONT_XS, "ROW COL COARSE FINE", VC_INK2);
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
    cv_text((240 - text_w(&FONT_XS, "FM-1 EDITION")) / 2, 80, &FONT_XS, "FM-1 EDITION", VC_INK2);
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
    if (vc_redraw || now - vc_drawn_at >= 80u) {
        vc_redraw = 0;
        vc_drawn_at = now;
        vc_draw();
    }
}
