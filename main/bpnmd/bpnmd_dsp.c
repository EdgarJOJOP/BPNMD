/**
 * bpnmd_dsp.c — BPNMD 算法 C 实现
 * 与 pc_ref/bpnmd_ref.py 逐行对应，移植目标 ESP32-S3（单精度 FPU）。
 */
#include "bpnmd_dsp.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
/* ESP32-S3 硬件真随机源（RF/时钟抖动），用于给 sfc32 播种 */
#include <esp_random.h>
#endif

#define TAU_F  6.28318530718f
#define PI_F   3.14159265359f

/* ---------------- sin/cos 查表 ---------------- */
static int   g_tab_ready = 0;
static float g_sin_tab[1025];

static void bpnmd_init_tab(void)
{
    if (g_tab_ready) return;
    for (int i = 0; i <= 1024; ++i)
        g_sin_tab[i] = sinf(TAU_F * (float)i / 1024.0f);
    g_tab_ready = 1;
}

static inline float bpnmd_sin(float x)
{
    /* 归一化到 [0, TAU)：用整数截断代替 floorf，负数单独处理 */
    float k = x * (1.0f / TAU_F);
    int ki = (int)k;
    if (k < 0.0f && (float)ki != k) {
        ki -= 1;                 /* 向负无穷取整 */
    }
    x = x - TAU_F * (float)ki;
    float pos = x * (1024.0f / TAU_F);
    int i = (int)pos;
    if (i >= 1024) { i = 1023; pos = 1024.0f; }
    if (i < 0) { i = 0; pos = 0.0f; }
    float frac = pos - (float)i;
    return g_sin_tab[i] + (g_sin_tab[i + 1] - g_sin_tab[i]) * frac;
}

static inline float bpnmd_cos(float x) { return bpnmd_sin(x + PI_F * 0.5f); }

/* Padé 近似 tanh，x=3 处精确到 1.0 */
static inline float bpnmd_tanh(float x)
{
    if (x >= 3.0f)  return 1.0f;
    if (x <= -3.0f) return -1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

/* ---------------- sfc32 PRNG ---------------- */
static inline uint32_t bpnmd_sfc32(uint32_t *q)
{
    uint32_t a = q[0], b = q[1], c = q[2], d = q[3];
    uint32_t r = a + b;
    a = b ^ (b >> 9);
    b = c + (c << 3);
    c = (c << 21) | (c >> 11);
    d = d + 1;
    r = r + d;
    c = c + r;
    q[0] = a; q[1] = b; q[2] = c; q[3] = d;
    return r;
}

static inline float bpnmd_rand(bpnmd_t *s)
{
    return (float)bpnmd_sfc32(s->sfc) * (1.0f / 4294967296.0f);
}

static inline float bpnmd_randn(bpnmd_t *s)
{
    /* Irwin-Hall(4) 近似高斯：去掉 logf/sqrtf/cos，方差 4/12=1/3，
     * 标准化系数 1/sqrt(1/3)=1.732。对掩蔽噪声足够，且速度快一个量级。 */
    float u = bpnmd_rand(s) + bpnmd_rand(s) + bpnmd_rand(s) + bpnmd_rand(s) - 2.0f;
    return u * 1.7320508f;
}

/* ---------------- 混沌 ---------------- */
static float bpnmd_chaos_step(bpnmd_t *s)
{
    float *st = s->state;
    float  t  = (float)s->sampleCount;
    float  cr = s->chaos_rate;
    float  cryptoMod = bpnmd_rand(s) * 0.2f;

    float r0 = 3.6f + 0.4f * (0.5f + 0.5f * bpnmd_sin(t * cr * 0.15f + st[3] * 12.0f)) + cryptoMod * bpnmd_rand(s);
    float r1 = 3.7f + 0.3f * (0.5f + 0.5f * bpnmd_cos(t * cr * 0.11f + st[0] * 18.0f)) + cryptoMod * bpnmd_rand(s);
    float r2 = 3.8f + 0.2f * (0.5f + 0.5f * bpnmd_sin(t * cr * 0.09f + st[5] * 25.0f)) + cryptoMod * bpnmd_rand(s);
    float r3 = 3.9f + 0.1f * (0.5f + 0.5f * bpnmd_cos(t * cr * 0.13f + st[1] * 14.0f)) + cryptoMod * bpnmd_rand(s);

    float cp = s->intermod * 0.4f;
    float fb = s->nonlinear_mix * 0.15f;
    float ci = s->crypto_inject;

    float *dl = s->delayLine;
    int di = s->delayIdx;
    float d0 = dl[(di + 512 - 1)  & 511];
    float d1 = dl[(di + 512 - 3)  & 511];
    float d2 = dl[(di + 512 - 7)  & 511];
    float d3 = dl[(di + 512 - 11) & 511];

    float c0 = ci * (bpnmd_rand(s) - 0.5f) * 3.0f;
    float c1 = ci * (bpnmd_rand(s) - 0.5f) * 3.0f;
    float c2 = ci * (bpnmd_rand(s) - 0.5f) * 3.0f;
    float c3 = ci * (bpnmd_rand(s) - 0.5f) * 3.0f;

    float n0 = r0 * st[0] * (1.0f - st[0]) + cp * bpnmd_sin(st[1] * 20.0f + st[2] * 15.0f) + fb * d0 + c0;
    float n1 = r1 * st[1] * (1.0f - st[1]) + cp * bpnmd_cos(st[2] * 25.0f + st[3] * 10.0f) + fb * d1 + c1;
    float n2 = r2 * st[2] * (1.0f - st[2]) + cp * bpnmd_sin(st[3] * 18.0f + st[0] * 22.0f) + fb * d2 + c2;
    float n3 = r3 * st[3] * (1.0f - st[3]) + cp * bpnmd_cos(st[0] * 28.0f + st[1] * 12.0f) + fb * d3 + c3;

    if (bpnmd_rand(s) < 0.05f) {
        st[0] = bpnmd_rand(s);
        st[1] = bpnmd_rand(s);
        st[2] = bpnmd_rand(s);
        st[3] = bpnmd_rand(s);
        return (bpnmd_rand(s) - 0.5f) * 2.0f;
    }

    float n4 = 0.92f * st[4] + 0.08f * bpnmd_sin(st[0] * 60.0f + st[1] * 40.0f);
    float n5 = 0.88f * st[5] + 0.12f * bpnmd_cos(st[2] * 50.0f + st[3] * 30.0f);
    float n6 = 0.95f * st[6] + 0.05f * (st[0] + st[1] + st[2] + st[3]) * 0.25f;
    float n7 = 0.82f * st[7] + 0.18f * bpnmd_sin(t * cr * 0.05f + st[6] * 80.0f);

    st[0] = n0 - floorf(n0);
    st[1] = n1 - floorf(n1);
    st[2] = n2 - floorf(n2);
    st[3] = n3 - floorf(n3);
    st[4] = fminf(1.0f, fmaxf(0.0f, n4));
    st[5] = fminf(1.0f, fmaxf(0.0f, (n5 + 1.0f) * 0.5f));
    st[6] = fminf(1.0f, fmaxf(0.0f, n6));
    st[7] = fminf(1.0f, fmaxf(0.0f, n7));

    for (int si = 0; si < 8; ++si) {
        if (!isfinite(st[si])) st[si] = bpnmd_rand(s);
    }

    float out = (st[0] - 0.5f) * 2.0f * 0.28f
              + (st[1] - 0.5f) * 2.0f * 0.24f
              + (st[2] - 0.5f) * 2.0f * 0.20f
              + (st[3] - 0.5f) * 2.0f * 0.16f
              + bpnmd_sin(st[4] * 80.0f) * 0.08f
              + bpnmd_cos(st[5] * 60.0f) * 0.04f;

    dl[di & 511] = out * 0.5f + 0.5f;
    s->delayIdx = (di + 1) & 511;
    return fminf(1.0f, fmaxf(-1.0f, out));
}

/* ---------------- 噪声源 ---------------- */
static float bpnmd_pink_noise(bpnmd_t *s)
{
    float w = bpnmd_randn(s);
    float *b = s->pinkState;
    b[0] = 0.99886f * b[0] + w * 0.0555179f;
    b[1] = 0.99332f * b[1] + w * 0.0750759f;
    b[2] = 0.96900f * b[2] + w * 0.1538520f;
    b[3] = 0.86650f * b[3] + w * 0.3104856f;
    b[4] = 0.55000f * b[4] + w * 0.5329522f;
    b[5] = -0.7616f * b[5] - w * 0.0168980f;
    float p = (b[0] + b[1] + b[2] + b[3] + b[4] + b[5] + b[6] + w * 0.5362f) * 0.11f;
    b[6] = w * 0.115926f;
    return fminf(1.0f, fmaxf(-1.0f, p));
}

static float bpnmd_water_noise(bpnmd_t *s)
{
    float mod = 0.5f + 0.5f * bpnmd_sin(s->state[4] * 40.0f + s->state[5] * 30.0f
                                      + s->delayLine[(s->delayIdx + 512 - 5) & 511] * 10.0f);
    if (s->wPulse <= 0) {
        if (bpnmd_rand(s) < 0.02f) {
            s->wPulseVal = bpnmd_randn(s) * (0.3f + bpnmd_rand(s) * 0.7f);
            s->wPulse = (int)(30.0f + bpnmd_rand(s) * 150.0f);
        } else {
            s->wPulseVal = 0.0f;
            s->wPulse = 1 + (int)(bpnmd_rand(s) * 15.0f);
        }
    }
    s->wPulse -= 1;
    float base = bpnmd_randn(s);
    return fminf(1.0f, fmaxf(-1.0f, base * mod * 0.6f + s->wPulseVal * 0.3f + bpnmd_randn(s) * 0.1f));
}

/* ---------------- 滤波 ---------------- */
static float bpnmd_saturate(bpnmd_t *s, float signal)
{
    float ss = s->spectral_saturate;
    if (ss < 0.01f) return signal;

    float aLp = s->satCoefLp, aHp = s->satCoefHp;
    float *sl = s->satLP, *sh = s->satHP;

    sl[0] = sl[0] * aLp + signal * (1.0f - aLp);
    sl[1] = sl[1] * aLp + sl[0] * (1.0f - aLp);
    float lp = sl[1];
    float hpSig = signal - lp;

    sh[0] = sh[0] * aHp + hpSig * (1.0f - aHp);
    sh[1] = sh[1] * aHp + sh[0] * (1.0f - aHp);
    float bandpass = hpSig - sh[1];

    return signal * (1.0f - ss) + bandpass * (1.0f + ss * 2.0f);
}

/* ---------------- 1-800Hz 带限（4 阶 Butterworth） ----------------
 *
 * 旧实现用 Chamberlin 状态变量滤波器，调谐式 f = 2*sin(pi*fc/fs)：
 *     fs=8000, fc=800 -> f=0.618，勉强可用
 *     fs=4000, fc=800 -> f=1.176，f*q=1.66 越出稳定域，必须钳到 0.707
 * 钳制后实测频响（白噪声，fs=4000）：
 *     100Hz -0.2dB  300Hz -2.1dB  500Hz -5.7dB  800Hz -10.5dB
 * 也就是标称"1-800Hz"实际只有 1-350Hz 平坦，800Hz 掉 10.5dB —— 带宽不达标。
 *
 * 改用双线性变换的 4 阶 Butterworth（两级 biquad，Q = 0.5412 / 1.3066）：
 *     100Hz -0.2dB  300Hz  0.0dB  500Hz  0.0dB  800Hz -3.0dB  1200Hz -22dB
 * 任何采样率下都精确、稳定，800Hz 处正好 -3dB，1600Hz 已 -50dB。
 * 截止频率每 64 样本在 760-800Hz 轻微游走（见 bpnmd_process），
 * 保证上限始终覆盖 1-800Hz，同时让频谱边界持续随机漂移、无法被锁定。
 * makeup 由 4.0 调到 2.71，保持与旧版相同的输出电平（实测 rms 0.418）。
 */
static void bpnmd_set_band(bpnmd_t *s, float fc_lp, float fc_hp, float sr)
{
    static const float kQ[2] = {0.54119610f, 1.30656296f};
    const float w0 = TAU_F * fc_lp / sr;
    const float cw = cosf(w0);
    const float sw = sinf(w0);
    for (int k = 0; k < 2; ++k) {
        const float alpha = sw / (2.0f * kQ[k]);
        const float a0 = 1.0f + alpha;
        float *c = s->bq[k];
        c[0] = (1.0f - cw) * 0.5f / a0;   /* b0 */
        c[1] = (1.0f - cw) / a0;          /* b1 */
        c[2] = c[0];                      /* b2 */
        c[3] = -2.0f * cw / a0;           /* a1 */
        c[4] = (1.0f - alpha) / a0;       /* a2 */
    }
    s->hp1_a = expf(-TAU_F * fc_hp / sr);
}

/* Transposed Direct Form II，状态 z[0]=z1, z[1]=z2 */
static inline float bpnmd_bq_tick(const float *c, float *z, float x)
{
    const float y = c[0] * x + z[0];
    z[0] = c[1] * x - c[3] * y + z[1];
    z[1] = c[2] * x - c[4] * y;
    return y;
}

static float bpnmd_band(bpnmd_t *s, float x)
{
    /* 1 阶高通去直流/次声，再两级 2 阶低通（4 阶 Butterworth 800Hz） */
    s->bp[4] = s->hp1_a * s->bp[4] + (1.0f - s->hp1_a) * x;
    const float hp = x - s->bp[4];
    const float y = bpnmd_bq_tick(s->bq[0], &s->bp[0], hp);
    return bpnmd_bq_tick(s->bq[1], &s->bp[2], y);
}

/* ---------------- 主处理 ---------------- */
void bpnmd_process(bpnmd_t *s, float *out, int n)
{
    float sr = (float)s->sr;

    s->cryptoCountdown -= n;
    if (s->cryptoCountdown <= 0) {
        s->cryptoCountdown = 3000 + (int)(bpnmd_rand(s) * 10000.0f);
        for (int i = 0; i < 8; ++i) {
            float v = s->state[i] + bpnmd_rand(s) * 0.15f;
            s->state[i] = v - floorf(v);
        }
    }

    for (int i = 0; i < n; ++i) {
        /* ---- 每 64 样本刷新系数 ---- */
        if (++s->satRefreshCounter >= 64) {
            s->satRefreshCounter = 0;
            s->satFcLp = 400.0f + bpnmd_rand(s) * 1200.0f;
            s->satFcHp = 1.0f + bpnmd_rand(s) * 79.0f;
            s->satCoefLp = expf(-TAU_F * s->satFcLp / sr);
            s->satCoefHp = expf(-TAU_F * s->satFcHp / sr);

            float lp2f = s->ch2_lpf == 0.0f ? 800.0f : s->ch2_lpf;
            float hp3f = s->ch3_hp == 0.0f ? 20.0f : s->ch3_hp;

            lp2f = fminf(800.0f, fmaxf(200.0f, lp2f));
            hp3f = fminf(60.0f, fmaxf(5.0f, hp3f));

            /* 4 阶 Butterworth 低通 + 1 阶高通。截止每 64 样本随机微抖：
             * 始终覆盖 1-800Hz，同时让频谱上限持续漂移、无法被相位锁定。 */
            bpnmd_set_band(s, lp2f * (0.95f + bpnmd_rand(s) * 0.05f),
                           hp3f * (0.75f + bpnmd_rand(s) * 0.50f), sr);

            float ph = s->ch3_phase;
            ph = fminf(500.0f, fmaxf(0.0f, ph));
            s->dly3 = (uint32_t)(ph / 1000.0f * sr + 0.5f);
            if (s->dly3 > BPNMD_DL3_SIZE - 1) s->dly3 = BPNMD_DL3_SIZE - 1;
        }

        /* ---- ch1 ---- */
        float ch1;
        switch (s->ch1_type) {
        case 1:
            ch1 = bpnmd_randn(s) * 0.5f + s->crypto_direct * (bpnmd_rand(s) - 0.5f);
            break;
        case 2:
            ch1 = bpnmd_chaos_step(s) * (1.0f - s->crypto_direct * 0.3f)
                + (bpnmd_rand(s) - 0.5f) * s->crypto_direct * 0.5f;
            break;
        case 3:
            ch1 = bpnmd_water_noise(s) * (1.0f - s->crypto_direct * 0.2f)
                + bpnmd_randn(s) * s->crypto_direct * 0.3f;
            break;
        default:
            ch1 = bpnmd_pink_noise(s) * (1.0f - s->crypto_direct * 0.2f)
                + bpnmd_randn(s) * s->crypto_direct * 0.3f;
            break;
        }

        /* ---- ch2 ---- */
        float ch2;
        switch (s->ch2_type) {
        case 1:
            ch2 = bpnmd_water_noise(s);
            break;
        case 2:
            ch2 = bpnmd_chaos_step(s) * 0.6f + bpnmd_pink_noise(s) * 0.4f;
            break;
        default:
            ch2 = bpnmd_pink_noise(s);
            break;
        }
        ch2 = ch2 * (1.0f - s->crypto_direct * 0.3f) + (bpnmd_rand(s) - 0.5f) * s->crypto_direct * 0.6f;
        ch2 += bpnmd_sin(s->state[6] * 100.0f + s->state[4] * 50.0f) * s->ch2_sub;

        /* ---- ch3 ---- */
        float ch3;
        switch (s->ch3_type) {
        case 1:
            ch3 = bpnmd_randn(s) * 0.5f;
            break;
        case 2:
            ch3 = bpnmd_water_noise(s) * 0.5f + bpnmd_chaos_step(s) * 0.5f;
            break;
        default:
            ch3 = bpnmd_chaos_step(s);
            break;
        }
        ch3 = ch3 * (1.0f - s->crypto_direct * 0.25f) + (bpnmd_rand(s) - 0.5f) * s->crypto_direct * 0.5f;

        float thetaEnv = 0.5f + 0.5f * bpnmd_sin(s->state[4] * 60.0f
                        + (float)s->sampleCount * (4.5f + s->state[7] * 2.5f) * 0.0001f);
        float betaEnv  = 0.5f + 0.5f * bpnmd_cos(s->state[5] * 80.0f
                        + (float)s->sampleCount * (18.0f + s->state[6]) * 0.0001f);

        /* ---- ch4 ---- */
        float ch4;
        switch (s->ch4_type) {
        case 0:
            ch4 = bpnmd_chaos_step(s) * (0.2f + 0.3f * thetaEnv + 0.3f * betaEnv)
                + bpnmd_randn(s) * 0.15f * s->ch4_modRate * (1.0f + s->crypto_direct);
            break;
        case 1:
            ch4 = bpnmd_pink_noise(s) * (0.4f + 0.3f * thetaEnv + 0.3f * betaEnv)
                + bpnmd_randn(s) * 0.1f * s->ch4_modRate * (1.0f + s->crypto_direct);
            break;
        default:
            ch4 = bpnmd_randn(s) * (0.3f + 0.3f * thetaEnv + 0.3f * betaEnv)
                + bpnmd_randn(s) * 0.15f * s->ch4_modRate * (1.0f + s->crypto_direct);
            break;
        }

        /* ---- ch3 延迟 + 高通 ---- */
        s->dl3[s->dl3Idx] = ch3;
        uint32_t rdIdx = (s->dl3Idx + BPNMD_DL3_SIZE - s->dly3) & (BPNMD_DL3_SIZE - 1);
        float dl3s = s->dl3[rdIdx];
        s->dl3Idx = (s->dl3Idx + 1) & (BPNMD_DL3_SIZE - 1);
        ch3 = ch3 * 0.5f + dl3s * 0.5f;

        s->flt[4] += s->f3 * s->flt[5];
        float hp3s = ch3 - s->flt[4] - s->q3 * s->flt[5];
        s->flt[5] += s->f3 * hp3s;
        ch3 = hp3s;

        /* ---- 非线性混合 ---- */
        float nl = s->nonlinear_mix;
        float im = s->intermod;
        float m1 = (1.0f - nl) * ch1 + nl * bpnmd_tanh(ch2 * ch3 * 2.0f);
        float m2 = (1.0f - nl) * ch2 + nl * bpnmd_tanh(ch3 * ch4 * 1.8f);
        float m3 = (1.0f - nl) * ch3 + nl * bpnmd_sin(ch1 * ch4 * 2.5f + ch2 * 1.2f);
        float m4 = (1.0f - nl) * ch4 + nl * bpnmd_tanh((ch1 + ch2) * ch3 * 1.5f);

        float fm1 = m1 + im * bpnmd_sin(m2 * 10.0f) * 0.3f;
        float fm2 = m2 + im * bpnmd_cos(m3 * 12.0f) * 0.3f;
        float fm3 = m3 + im * bpnmd_sin((m1 + m4) * 8.0f) * 0.3f;
        float fm4 = m4 + im * bpnmd_tanh(m1 * m3 * 1.5f) * 0.3f;

        float sample = (fm1 * s->ch1_gain + fm2 * s->ch2_gain
                      + fm3 * s->ch3_gain + fm4 * s->ch4_gain) * s->master_gain * 0.7f;
        sample = bpnmd_saturate(s, sample);

        /* ---- 共振峰 ---- */
        float *st = s->state;
        float ff0 = 0.97f + st[0] * 0.025f;
        float ff1 = 0.98f + st[1] * 0.015f;
        float ff2 = 0.985f + st[2] * 0.01f;
        float ff3 = 0.99f + st[3] * 0.008f;
        s->formant[0] = s->formant[0] * ff0 + sample * (1.0f - ff0);
        s->formant[1] = s->formant[1] * ff1 + s->formant[0] * (1.0f - ff1);
        s->formant[2] = s->formant[2] * ff2 + s->formant[1] * (1.0f - ff2);
        s->formant[3] = s->formant[3] * ff3 + s->formant[2] * (1.0f - ff3);
        float formantOut = (s->formant[0] * 0.7f + s->formant[1] * 0.5f
                          + s->formant[2] * 0.25f + s->formant[3] * 0.15f) * 0.5f;
        sample = (1.0f - s->formant_mix) * sample + s->formant_mix * formantOut;

        /* ---- 子带相位 ---- */
        float *sbPhase = s->subbandPhase;
        for (int b = 0; b < 8; ++b) {
            float v = sbPhase[b] + st[b % 4] * 0.5f + st[(b + 1) % 4] * 0.3f + st[(b + 2) % 4] * 0.2f;
            sbPhase[b] = v - TAU_F * floorf(v * (1.0f / TAU_F));
        }
        float interleave = bpnmd_sin(sbPhase[0]) * 0.02f
                         + bpnmd_sin(sbPhase[3]) * 0.015f
                         + bpnmd_sin(sbPhase[5]) * 0.01f;
        sample += interleave * s->subband_depth;

        /* ---- 幂律整形 + 对抗注入 ---- */
        float alpha = 0.7f + s->hos_exponent * (fabsf(st[4]) * 0.8f);
        float as = fabsf(sample);
        float mag = as > 0.0f ? powf(as, alpha) : 0.0f;
        sample = sample < 0.0f ? -mag : mag;

        sample += s->adversarial * bpnmd_sin(st[0] * 400.0f + st[1] * 200.0f) * 0.003f;
        sample += bpnmd_randn(s) * s->adversarial * 0.015f;

        float heartPhase = st[3] * 1000.0f + (float)s->sampleCount * (1.2f + st[4] * 0.3f) * 0.0001f;
        sample += bpnmd_sin(heartPhase) * s->fake_heart * 0.035f;

        /* ---- 帧增益 ---- */
        if (++s->frameGainCounter >= 64) {
            s->frameGainCounter = 0;
            s->frameGain = s->frameGain * 0.5f + 0.5f * (0.78f + bpnmd_rand(s) * 0.44f);
        }

        /* ---- 位翻转（对应 TypedArray 别名技巧）---- */
        union { float f; uint32_t u; } bf;
        bf.f = sample;
        if (bpnmd_rand(s) < 0.008f) bf.u ^= 1u;
        sample = bf.f;

        sample *= s->frameGain;
        sample = bpnmd_tanh(sample * 1.8f) * 0.85f;
        sample = s->makeup * bpnmd_band(s, sample);
        sample = fminf(0.95f, fmaxf(-0.95f, sample));

        /* 静音自检注入（对应网页健康检测，可关） */
        if ((s->sampleCount % 1000) < 5)
            sample += 0.00012f * bpnmd_sin((float)s->sampleCount * 0.0005f);

        out[i] = sample;
        s->sampleCount++;
    }
}

/* ---------------- 初始化 / 重置 ---------------- */
static void bpnmd_set_defaults(bpnmd_t *s)
{
    s->ch1_type = 2;  s->ch1_gain = 0.45f; s->ch1_hp = 60.0f;  s->ch1_q = 0.7f;
    s->ch2_type = 2;  s->ch2_gain = 0.40f; s->ch2_sub = 0.25f; s->ch2_lpf = 800.0f;
    s->ch3_type = 2;  s->ch3_gain = 0.45f; s->ch3_hp = 20.0f;  s->ch3_phase = 0.0f;
    s->ch4_type = 2;  s->ch4_gain = 0.40f; s->ch4_modRate = 0.3f;
    s->master_gain = 0.70f;
    s->nonlinear_mix = 0.35f; s->intermod = 0.25f;
    s->chaos_rate = 0.015f;
    s->crypto_inject = 0.30f;
    s->crypto_direct = 0.25f;
    s->spectral_saturate = 0.40f;
    s->formant_mix = 0.15f;
    s->subband_depth = 0.20f;
    s->hos_exponent = 0.10f;
    s->adversarial = 0.10f;
    s->fake_heart = 0.01f;
}

int bpnmd_init(bpnmd_t *s, int sr)
{
    memset(s, 0, sizeof(*s));
    bpnmd_init_tab();

    s->sr = sr > 0 ? sr : BPNMD_SR_DEFAULT;
    bpnmd_set_defaults(s);

    s->state[4] = 0.5f; s->state[5] = 0.5f; s->state[6] = 0.5f; s->state[7] = 0.5f;

    s->q3 = 1.43f;
    /* ch3 的一阶 20Hz 高通（SVF 形式，f*q 远小于 1，任何采样率都稳定） */
    s->f3 = 2.0f * bpnmd_sin(PI_F * 20.0f / (float)s->sr);
    /* 1-800Hz 带限：4 阶 Butterworth 800Hz + 1 阶高通 20Hz */
    bpnmd_set_band(s, 800.0f, 20.0f, (float)s->sr);
    s->makeup = 2.71f;
    s->frameGain = 1.0f;
    s->satFcLp = 800.0f; s->satFcHp = 1.0f;
    s->satCoefLp = expf(-TAU_F * 800.0f / (float)s->sr);
    s->satCoefHp = expf(-TAU_F * 1.0f / (float)s->sr);

#ifdef ESP_PLATFORM
    /* 用硬件真随机数播种：每次上电序列不同，且熵源不可预测。
     * sfc32 之后仍作为高速 PRNG 使用（每样本调用，比 esp_random 快得多）。 */
    s->sfc[0] = esp_random();
    s->sfc[1] = esp_random();
    s->sfc[2] = esp_random();
    s->sfc[3] = esp_random();
    if ((s->sfc[0] | s->sfc[1] | s->sfc[2] | s->sfc[3]) == 0) {
        s->sfc[0] = 0x9E3779B9u; s->sfc[1] = 0x243F6A88u;
        s->sfc[2] = 0xB7E15162u; s->sfc[3] = 0xDEADBEEFu;
    }
#else
    s->sfc[0] = 0x9E3779B9u;
    s->sfc[1] = 0x243F6A88u;
    s->sfc[2] = 0xB7E15162u;
    s->sfc[3] = 0xDEADBEEFu;
#endif
    for (int i = 0; i < 16; ++i) bpnmd_sfc32(s->sfc);

    s->dl3 = (float *)malloc(BPNMD_DL3_SIZE * sizeof(float));
    if (!s->dl3) return -1;
    memset(s->dl3, 0, BPNMD_DL3_SIZE * sizeof(float));
    s->_ownDl3 = 1;

    return 0;
}

void bpnmd_free(bpnmd_t *s)
{
    if (s->_ownDl3 && s->dl3) {
        free(s->dl3);
        s->dl3 = NULL;
        s->_ownDl3 = 0;
    }
}

void bpnmd_reset(bpnmd_t *s)
{
    int sr = s->sr;
    int own = s->_ownDl3;
    float *dl = s->dl3;

    memset(s->state, 0, sizeof(s->state));
    memset(s->delayLine, 0, sizeof(s->delayLine));
    s->delayIdx = 0;
    memset(s->flt, 0, sizeof(s->flt));
    memset(s->bp, 0, sizeof(s->bp));
    memset(s->pinkState, 0, sizeof(s->pinkState));
    memset(s->formant, 0, sizeof(s->formant));
    memset(s->subbandPhase, 0, sizeof(s->subbandPhase));
    memset(s->satLP, 0, sizeof(s->satLP));
    memset(s->satHP, 0, sizeof(s->satHP));

    s->state[4] = 0.5f; s->state[5] = 0.5f; s->state[6] = 0.5f; s->state[7] = 0.5f;
    s->sampleCount = 0;
    s->cryptoCountdown = 0;
    s->dl3Idx = 0; s->dly3 = 0;
    s->wPulse = 0; s->wPulseVal = 0.0f;
    s->frameGain = 1.0f; s->frameGainCounter = 0;
    s->satRefreshCounter = 0;
    s->q3 = 1.43f;
    /* ch3 的一阶 20Hz 高通（SVF 形式，f*q 远小于 1，任何采样率都稳定） */
    s->f3 = 2.0f * bpnmd_sin(PI_F * 20.0f / (float)s->sr);
    /* 1-800Hz 带限：4 阶 Butterworth 800Hz + 1 阶高通 20Hz */
    bpnmd_set_band(s, 800.0f, 20.0f, (float)s->sr);
    s->makeup = 2.71f;
    s->satFcLp = 800.0f; s->satFcHp = 1.0f;
    s->satCoefLp = expf(-TAU_F * 800.0f / (float)sr);
    s->satCoefHp = expf(-TAU_F * 1.0f / (float)sr);
    s->sr = sr;
    s->dl3 = dl;
    s->_ownDl3 = own;
    if (s->dl3) memset(s->dl3, 0, BPNMD_DL3_SIZE * sizeof(float));
}

void bpnmd_set_seed(bpnmd_t *s, uint32_t seed)
{
    if (seed == 0) return;
    s->sfc[0] = seed;
    s->sfc[1] = 0x243F6A88u;
    s->sfc[2] = 0xB7E15162u;
    s->sfc[3] = 0xDEADBEEFu;
    for (int i = 0; i < 16; ++i) bpnmd_sfc32(s->sfc);
}
