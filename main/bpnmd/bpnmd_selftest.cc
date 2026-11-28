#include "bpnmd_selftest.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#include <esp_log.h>

#include "bpnmd_dsp.h"
#include "bpnmd_service.h"

#define TAG "BpnmdSelftest"

namespace {

constexpr int kBlock = 160;             /* 8000 Hz 下一个 20 ms 块的源帧数 */
constexpr int kMaxRatio = 8;
constexpr int kMaxSrcFrames = 480;
constexpr int kMaxOutFrames = kMaxSrcFrames * kMaxRatio;

int g_checks = 0;
int g_failed = 0;

void Report(const char* group, const char* name, bool ok, const char* detail) {
    ++g_checks;
    if (!ok) {
        ++g_failed;
    }
    if (ok) {
        ESP_LOGI(TAG, "[%s] %-26s PASS  %s", group, name, detail);
    } else {
        ESP_LOGE(TAG, "[%s] %-26s FAIL  %s", group, name, detail);
    }
}

/* ---- A. DSP 采样率分支 ---- */
void TestDspRate(int sr) {
    static bpnmd_t dsp;
    static float buf[kBlock];
    if (bpnmd_init(&dsp, sr) != 0) {
        Report("A", "bpnmd_init", false, "returned -1");
        return;
    }

    /* 每种采样率跑 0.5 秒音频，足够统计且不拖长启动时间 */
    const int total = sr / 2;
    int done = 0;
    float peak = 0.0f;
    float prev = 0.0f;
    double sumsq = 0.0;
    double sum = 0.0;
    int n = 0;
    int zc = 0;
    int bad = 0;

    while (done < total) {
        int frames = (total - done) < kBlock ? (total - done) : kBlock;
        bpnmd_process(&dsp, buf, frames);
        for (int i = 0; i < frames; ++i) {
            const float v = buf[i];
            if (!std::isfinite(v)) {
                ++bad;
                continue;
            }
            const float av = v < 0.0f ? -v : v;
            if (av > peak) peak = av;
            sumsq += (double)v * v;
            sum += v;
            ++n;
            if ((prev <= 0.0f && v > 0.0f) || (prev >= 0.0f && v < 0.0f)) {
                ++zc;
            }
            prev = v;
        }
        done += frames;
    }

    const float rms = n > 0 ? (float)std::sqrt(sumsq / n) : 0.0f;
    const float mean = n > 0 ? (float)(sum / n) : 0.0f;
    const float crest_db = rms > 1e-6f ? 20.0f * (float)std::log10(peak / rms) : 0.0f;
    const float zcr = n > 0 ? (float)zc * (float)sr / (float)n : 0.0f;

    char detail[128];
    snprintf(detail, sizeof(detail),
             "rms=%.3f peak=%.3f mean=%+.4f crest=%.1fdB zcr=%.0f/s nan=%d",
             rms, peak, mean, crest_db, zcr, bad);

    char name[32];
    snprintf(name, sizeof(name), "dsp@%dHz", sr);

    /* 判据：
     *  - 无 NaN/Inf
     *  - 直流偏置 < 0.02（旧固件在 4000 Hz 下是恒定 +0.95，mean≈0.95）
     *  - RMS 落在正常噪声区间（不是 0，也不是 0.95 的饱和常数）
     *  - crest > 3 dB（饱和方波/直流会掉到 0 dB 附近）
     *  - 过零率 > 20/s（有交流成分） */
    const bool ok = (bad == 0) && (fabsf(mean) < 0.02f) && (peak <= 1.0001f) &&
                    (rms > 0.02f) && (rms < 0.98f) && (crest_db > 3.0f) && (zcr > 20.0f);
    Report("A", name, ok, detail);

    bpnmd_free(&dsp);
}

/* ---- B. 上采样矩阵：源帧数 × 比值 × 音量 ---- */
void TestUpsampleMatrix() {
    static int16_t out[kMaxOutFrames];
    static float src[kMaxSrcFrames];

    const int frame_set[] = {80, 160, 480};
    const int ratio_set[] = {1, 2, 3, 4, 6, 8};
    const int vol_set[] = {0, 10, 25, 50, 75, 100};

    int combos = 0;
    int fails = 0;
    char first_fail[96] = {0};

    for (size_t fi = 0; fi < sizeof(frame_set) / sizeof(frame_set[0]); ++fi) {
        const int nf = frame_set[fi];
        for (int i = 0; i < nf; ++i) {
            src[i] = 0.5f * (float)std::sin(6.28318531f * 100.0f * (float)i / 8000.0f);
        }
        for (size_t ri = 0; ri < sizeof(ratio_set) / sizeof(ratio_set[0]); ++ri) {
            const int ratio = ratio_set[ri];
            for (size_t vi = 0; vi < sizeof(vol_set) / sizeof(vol_set[0]); ++vi) {
                const int vp = vol_set[vi];
                ++combos;

                memset(out, 0, sizeof(int16_t) * (size_t)nf * (size_t)ratio);
                float prev = 0.0f;
                float peak = 0.0f;
                double acc = 0.0;
                const int got = BpnmdService::UpsampleBlock(
                    src, nf, ratio, (float)vp / 100.0f, prev, out, peak, acc);
                const int want = nf * ratio;

                bool ok = (got == want);
                if (ok && vp == 0) {
                    /* 音量 0 必须完全静音 */
                    for (int i = 0; i < got; ++i) {
                        if (out[i] != 0) {
                            ok = false;
                            break;
                        }
                    }
                } else if (ok) {
                    /* 峰值不超过满幅；100% 时峰值应接近源峰值 0.5 */
                    if (peak > 0.9991f) ok = false;
                    if (vp == 100 && (peak < 0.45f || peak > 0.55f)) ok = false;
                    /* 单声道写出：与 float 结果一致（ratio=1 时逐点比对） */
                    if (ok && ratio == 1) {
                        for (int i = 0; i < nf; ++i) {
                            const float want_f = src[i] * ((float)vp / 100.0f);
                            int exp = (int)(want_f * 32767.0f);
                            if (exp > 32767) exp = 32767;
                            if (exp < -32768) exp = -32768;
                            if (out[i] != (int16_t)exp) {
                                ok = false;
                                break;
                            }
                        }
                    }
                }

                if (!ok) {
                    ++fails;
                    if (first_fail[0] == '\0') {
                        snprintf(first_fail, sizeof(first_fail),
                                 "nf=%d ratio=%d vol=%d got=%d want=%d peak=%.3f",
                                 nf, ratio, vp, got, want, peak);
                    }
                }
            }
        }
    }

    char detail[256];
    snprintf(detail, sizeof(detail), "combos=%d fails=%d %.90s", combos, fails, first_fail);
    Report("B", "upsample matrix", fails == 0, detail);
}

/* ---- C. 跨块连续性 ---- */
void TestBlockContinuity() {
    static int16_t out[2 * 480];
    static float src[480];

    for (int i = 0; i < 160; ++i) {
        src[i] = 0.6f;
    }
    float prev = 0.0f;
    float peak = 0.0f;
    double acc = 0.0;
    const int n1 = BpnmdService::UpsampleBlock(src, 160, 3, 1.0f, prev, out, peak, acc);

    /* 第二块输入 0：若 up_prev_ 正确跨块保留，第一个输出样本必须是
     * 0.6 + (0 - 0.6) * (1/3) = 0.4 -> 13107；状态丢失则为 0。 */
    for (int i = 0; i < 160; ++i) {
        src[i] = 0.0f;
    }
    const int n2 = BpnmdService::UpsampleBlock(src, 160, 3, 1.0f, prev, out + n1, peak, acc);
    const int expect = (int)(0.4f * 32767.0f + 0.5f);
    const int got = (int)out[n1];
    const int diff = got > expect ? got - expect : expect - got;

    char detail[96];
    snprintf(detail, sizeof(detail), "n1=%d n2=%d first2=%d expect=%d |diff|=%d",
             n1, n2, got, expect, diff);
    /* 允许 1 LSB 的量化差 */
    Report("C", "block continuity", n1 == 480 && n2 == 480 && diff <= 1, detail);
}

/* ---- D. 非法入参 ---- */
void TestEdgeCases() {
    static int16_t out[16];
    static float src[4] = {0.1f, 0.2f, 0.3f, 0.4f};
    float prev = 0.0f;
    float peak = 0.0f;
    double acc = 0.0;

    const int r1 = BpnmdService::UpsampleBlock(nullptr, 4, 3, 1.0f, prev, out, peak, acc);
    const int r2 = BpnmdService::UpsampleBlock(src, 0, 3, 1.0f, prev, out, peak, acc);
    const int r3 = BpnmdService::UpsampleBlock(src, 4, 0, 1.0f, prev, out, peak, acc);
    const int r4 = BpnmdService::UpsampleBlock(src, 4, 3, 1.0f, prev, nullptr, peak, acc);

    char detail[96];
    snprintf(detail, sizeof(detail), "null_src=%d n=0:%d ratio=0:%d null_out=%d",
             r1, r2, r3, r4);
    Report("D", "invalid args", r1 == 0 && r2 == 0 && r3 == 0 && r4 == 0, detail);
}

}  // namespace

extern "C" int bpnmd_selftest_run(void) {
    g_checks = 0;
    g_failed = 0;
    ESP_LOGI(TAG, "=== BPNMD selftest start ===");

    const int rates[] = {8000, 12000, 16000, 24000, 4000, 48000};
    for (size_t i = 0; i < sizeof(rates) / sizeof(rates[0]); ++i) {
        TestDspRate(rates[i]);
    }
    TestUpsampleMatrix();
    TestBlockContinuity();
    TestEdgeCases();

    ESP_LOGI(TAG, "=== BPNMD selftest done: %d checks, %d failed ===", g_checks, g_failed);
    return g_failed;
}
