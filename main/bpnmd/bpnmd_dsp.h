/**
 * bpnmd_dsp.h — BPNMD_bata.html NoiseProcessor 的 C 移植（ESP32-S3 / 任意平台）
 *
 * 算法与网页 AudioWorklet 逐行对应：
 *   混沌映射 ×4 → 粉红/白噪 → 4通道非线性混合 → 饱和器
 *   → 共振峰 → 子带相位 → 幂律整形 → 帧增益 → 位翻转
 *   → tanh 软限幅 → 4阶带限(1-800Hz) → 输出
 *
 * 设计约束（ESP32-S3 无 PSRAM 也够）：
 *   - 全 float（S3 有单精度 FPU；double 是软件模拟，跑不动）
 *   - sin/cos 用 1024 点查表 + 线性插值
 *   - tanh 用 Padé 近似
 *   - 随机源 sfc32（对应网页的 WebCrypto 替代路径）
 *   - dl3 延迟线需外部提供 32768 个 float（128KB），或用 bpnmd_init 内置 malloc
 *
 * 精度说明：混沌系统对浮点精度敏感，float 版与网页 double 版听感一致，
 * 但波形不会逐样本相同（会逐渐发散），属正常现象。
 */
#ifndef BPNMD_DSP_H
#define BPNMD_DSP_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BPNMD_SR_DEFAULT 48000
#define BPNMD_DL3_SIZE   32768u   /* 500ms @ 48kHz 需 24000，取 2^15 便于掩码 */

typedef struct {
    int sr;

    /* ---- 混沌状态 ---- */
    float state[8];
    float delayLine[512];
    int   delayIdx;

    /* ---- 参数（默认值 = 网页默认）---- */
    int   ch1_type;  float ch1_gain, ch1_hp, ch1_q;
    int   ch2_type;  float ch2_gain, ch2_sub, ch2_lpf;
    int   ch3_type;  float ch3_gain, ch3_hp, ch3_phase;
    int   ch4_type;  float ch4_gain, ch4_modRate;
    float master_gain;
    float nonlinear_mix, intermod, chaos_rate, crypto_inject, crypto_direct;
    float spectral_saturate, formant_mix, subband_depth, hos_exponent;
    float adversarial, fake_heart;

    /* ---- 运行时状态 ---- */
    uint32_t sampleCount;
    int      cryptoCountdown;

    float flt[6];
    float f3, q3;
    float *dl3;                 /* 由 init 分配，或外部提供 */
    uint32_t dl3Idx, dly3;

    float bp[6];                /* bp[0..1]=低通1 状态, [2..3]=低通2 状态, [4]=高通状态 */
    float bq[2][5];             /* 两级 2 阶低通系数 b0,b1,b2,a1,a2（4 阶 Butterworth） */
    float hp1_a;                /* 1 阶高通（去直流）系数 */
    float makeup;

    float pinkState[7];
    float formant[4];
    float subbandPhase[8];
    int   wPulse;
    float wPulseVal;

    float frameGain;
    int   frameGainCounter;

    float satFcLp, satFcHp;
    int   satRefreshCounter;
    float satLP[2], satHP[2], satCoefLp, satCoefHp;

    uint32_t sfc[4];            /* sfc32 状态 */
    int      _ownDl3;           /* dl3 是否由本库 malloc */
} bpnmd_t;

/* 初始化：sr 通常 48000；返回 0 成功，-1 内存不足 */
int  bpnmd_init(bpnmd_t *s, int sr);

/* 释放内部 malloc 的 dl3 */
void bpnmd_free(bpnmd_t *s);

/* 重置状态（不改变参数） */
void bpnmd_reset(bpnmd_t *s);

/* 设置 PRNG 种子（0 表示保持当前） */
void bpnmd_set_seed(bpnmd_t *s, uint32_t seed);

/* 渲染 n 个样本到 out（单声道，范围约 [-0.95, 0.95]） */
void bpnmd_process(bpnmd_t *s, float *out, int n);

#ifdef __cplusplus
}
#endif

#endif /* BPNMD_DSP_H */
