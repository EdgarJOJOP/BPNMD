#include "bpnmd_selftest.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#include <esp_log.h>

#include "bpnmd_dsp.h"
#include "bpnmd_power.h"
#include "bpnmd_battery.h"
#include "bpnmd_undervolt.h"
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

/* ---- E. 电量报告：屏幕 / 语音同源穷举（每次启动都跑，约 2 ms） ---- */
extern "C" int bpnmd_power_selftest_run(void) {
    int checks = 0;
    int fails = 0;

    auto check = [&](const char* name, bool ok, const char* detail) {
        ++checks;
        if (!ok) {
            ++fails;
            ESP_LOGE(TAG, "[E] %-30s FAIL  %s", name, detail);
        } else {
            ESP_LOGI(TAG, "[E] %-30s PASS  %s", name, detail);
        }
    };

    const float saved_scale = BpnmdPower::scale();

    /* E1: 续航随电量单调不减 */
    bool mono = true;
    int prev = -1;
    static char d1[96] = {0};
    for (int pct = 0; pct <= 100; ++pct) {
        const int m = BpnmdPower::EstimateMinutesLeft(4000, pct, 10, false);
        if (m < prev) {
            mono = false;
            snprintf(d1, sizeof(d1), "pct=%d m=%d prev=%d", pct, m, prev);
            break;
        }
        prev = m;
    }
    check("E1 minutes monotonic", mono, mono ? "0..100% non-decreasing" : d1);

    /* E2: 屏幕文本 / 语音文本的时长字段逐字一致。
     *
     * 全组合是 101 pct × 21 vol × 2 chg = 4242 组；实测 80 MHz 下这段要
     * 7.6 s（COM3 启动日志：E1 完成于 I(598)，E2 完成于 I(8248)）。
     * 它跑在电源锁存脚（GPIO21）拉高之前 —— 用户必须把 POWER 键一直按住
     * 到 E2 结束，这就是"按住 POWER 9 秒多才开机、关机后按 3 秒起不来"的
     * 直接原因，也是每次开机白白多耗约 7.6 s 的 80 MHz 功耗。
     *
     * 日常启动只跑"边界 + 抽样"网格（12 pct × 4 vol × 2 chg = 96 组，<0.2 s），
     * 覆盖 pct<10 的"请充电"、满电、充电中、0/10/50/100 音量等关键分支；
     * 要跑完整 4242 组时用 -DBPNMD_POWER_SELFTEST_FULL=1 构建。 */
#ifndef BPNMD_POWER_SELFTEST_FULL
#define BPNMD_POWER_SELFTEST_FULL 0
#endif

    int combos = 0;
    int mism = 0;
    static char first[384] = {0};
    static char s[96];
    static char p[160];
    static char dur[40];

    auto check_combo = [&](int pct, int vol, bool charging) {
        const bool full = charging && (pct >= 100);
        ++combos;
        const BpnmdReport r =
            BpnmdPower::BuildReport(4000, pct, vol, charging, full, true);
        BpnmdPower::FormatScreen(r, s, sizeof(s));
        BpnmdPower::FormatSpeech(r, p, sizeof(p));
        bool ok = true;
        if (r.charging) {
            /* 充电中：两边都要说明充电状态；若已有充满 ETA，两边必须出现
             * 同一个时长文本（屏幕"约N分钟"、语音"N分钟后充满"）。 */
            const bool status_s =
                (strstr(s, "充电") != nullptr) || (strstr(s, "充满") != nullptr);
            const bool status_p =
                (strstr(p, "充电") != nullptr) || (strstr(p, "充满") != nullptr);
            ok = status_s && status_p;
            if (ok && r.charge_minutes >= 0) {
                char eta[40];
                BpnmdPower::FormatDuration(r.charge_minutes, eta, sizeof(eta));
                ok = (strstr(s, eta) != nullptr) && (strstr(p, eta) != nullptr);
            }
        } else if (r.minutes_left <= 0) {
            ok = (strstr(s, "请充电") != nullptr) && (strstr(p, "请充电") != nullptr);
        } else {
            BpnmdPower::FormatDuration(r.minutes_left, dur, sizeof(dur));
            ok = (strstr(s, dur) != nullptr) && (strstr(p, dur) != nullptr);
        }
        if (!ok) {
            ++mism;
            if (first[0] == 0) {
                snprintf(first, sizeof(first),
                         "pct=%d vol=%d chg=%d min=%d s=%s p=%s",
                         pct, vol, (int)charging, r.minutes_left, s, p);
            }
        }
    };

#if BPNMD_POWER_SELFTEST_FULL
    for (int pct = 0; pct <= 100; ++pct) {
        for (int vol = 0; vol <= 100; vol += 5) {
            for (int chg = 0; chg <= 1; ++chg) {
                check_combo(pct, vol, chg != 0);
            }
        }
    }
#else
    static const int kPctGrid[] = {0, 1, 2, 5, 9, 10, 11, 20, 50, 80, 99, 100};
    static const int kVolGrid[] = {0, 10, 50, 100};
    for (int pct : kPctGrid) {
        for (int vol : kVolGrid) {
            for (int chg = 0; chg <= 1; ++chg) {
                check_combo(pct, vol, chg != 0);
            }
        }
    }
#endif
    static char d2[240];
    snprintf(d2, sizeof(d2), "combos=%d mismatch=%d %.140s", combos, mism, first);
    check("E2 screen==speech", mism == 0, d2);

    /* E3: 24 小时上限 */
    BpnmdPower::SetScale(BpnmdPower::kScaleMax);
    const int capped = BpnmdPower::EstimateMinutesLeft(4200, 100, 0, false);
    static char d3[96];
    snprintf(d3, sizeof(d3), "max_scale@100%%=%dmin cap=%d", capped, BpnmdPower::kMaxMinutes);
    check("E3 24h cap", capped <= BpnmdPower::kMaxMinutes, d3);

    /* E4: 兜底模型与实测桶的优先级。
     * 有桶时 DefaultRate 由实测等效电流决定，不该再被 scale 拉动；
     * 完全没桶（首次上电）时 scale 必须生效。两种状态都要判对。 */
    const int total_buckets =
        BpnmdPower::learned_buckets(0) + BpnmdPower::learned_buckets(1);
    BpnmdPower::SetScale(0.5f);
    const int m_low = BpnmdPower::EstimateMinutesLeft(4300, 100, 10, true);
    BpnmdPower::SetScale(6.0f);
    const int m_hi = BpnmdPower::EstimateMinutesLeft(4300, 100, 10, true);
    const bool scale_ok = (total_buckets > 0) ? (m_low == m_hi) : (m_hi > m_low);
    char d4[128];
    snprintf(d4, sizeof(d4), "buckets=%d scale .5/6 -> %d/%d min", total_buckets,
             m_low, m_hi);
    check("E4 scale priority", scale_ok, d4);

    /* E5: 满电文案 + 充电中不估算 */
    const BpnmdReport chg = BpnmdPower::BuildReport(4100, 100, 10, true, true, true);
    static char s5[96];
    static char p5[160];
    BpnmdPower::FormatScreen(chg, s5, sizeof(s5));
    BpnmdPower::FormatSpeech(chg, p5, sizeof(p5));
    static char d5[384];
    snprintf(d5, sizeof(d5), "screen=%s speech=%s", s5, p5);
    check("E5 full wording",
          strstr(s5, "已充满") != nullptr && strstr(p5, "已充满") != nullptr &&
              chg.minutes_left < 0,
          d5);

    /* E6: 兜底速率在 3300..4300 mV 全段有限且为正；
     * 低压段（3400）必须比平台段（4100）掉得快 —— 这是锂电 OCV 曲线的基本形状。 */
    bool rates_ok = true;
    static char d6[128];
    for (int mv = 3300; mv <= 4300; mv += 20) {
        const float r = BpnmdPower::DefaultRate(mv, 10, false);
        if (!(r > 0.0f) || r > 200.0f) {
            rates_ok = false;
            snprintf(d6, sizeof(d6), "bad default rate at %dmV: %.3f", mv, (double)r);
            break;
        }
    }
    const float r_low = BpnmdPower::DefaultRate(3400, 10, false);
    const float r_plateau = BpnmdPower::DefaultRate(4100, 10, false);
    snprintf(d6, sizeof(d6), "3400=%.2f 4100=%.2f mV/min", (double)r_low,
             (double)r_plateau);
    check("E6 default rate sane", rates_ok && r_low > r_plateau, d6);

    /* 自检隔离：E7/E11 会往学习器里喂合成样本。先给整张速率表 + 在线样本环
     * 拍快照，等这两项跑完再恢复 —— 否则每次开机都会往真实表里塞 2 条假样本，
     * 凑满 8 条后还会被 SaveRateTable() 写进 NVS，自检就污染了生产数据。 */
    static BpnmdPower::TableImage e_check_saved;
    BpnmdPower::Snapshot(&e_check_saved);
    const int iso_buckets = BpnmdPower::learned_buckets(0);

    /* E7: 学习一个"空桶"——样本必须落表，速率必须等于喂进去的 4 mV/min。
     *
     * 旧实现把电压写死 4260..4200（(4260+4200)/2 = 4230 -> 桶 51），并假设
     * 这个桶原本是空的、且 4 mV/min 一定比兜底快。实测在已学过 24 个桶的
     * 设备上 FAIL（buckets 24->24, min 877->877）：
     *   - 桶 51 早就有样本，再喂两轮只走 EMA，桶数自然不变；
     *   - 4 mV/min 与本机兜底速率只差约 0.1 mV/min，分钟数四舍五入也可能不动。
     * 这是"断言挑了一个已经被学过的桶"，不是学习逻辑坏了。
     *
     * 新判据不依赖设备已学状态：
     *   1. 运行时找一个还没学的电压段（BucketRate()==0 表示样本 < 2 条）；
     *   2. 在这个段内喂两轮"60 mV / 900 s"（= 4.0 mV/min，dv/dt 都在窗口内）；
     *   3. 断言该段里至少有一个桶变成已学、且速率落在 4.0 mV/min 附近
     *      （EMA 两条同样本，仍是 4.0）。
     * 这样换设备、换电池、已学桶多寡都不会影响结论。 */
    const int before_buckets = BpnmdPower::learned_buckets(0);
    int e7_mv = -1;
    for (int mv = 4300; mv >= 3420; mv -= 20) {
        /* 60 mV 落差会跨 3 个 20 mV 桶，整段都空才用它 */
        bool empty = true;
        for (int m = mv; m >= mv - 60 && empty; m -= 10) {
            if (BpnmdPower::BucketRate(m, false) > 0.0f) {
                empty = false;
            }
        }
        if (empty) {
            e7_mv = mv;
            break;
        }
    }
    static char d7[192];
    if (e7_mv < 0) {
        /* 56 个桶全学完了：没有可学的空桶，不算失败 */
        check("E7 learn a bucket", true, "all buckets already learned, nothing to learn");
    } else {
        BpnmdPower::Observe(e7_mv,      false, false, 10, 100000);
        BpnmdPower::Observe(e7_mv - 20, false, false, 10, 100300);
        BpnmdPower::Observe(e7_mv - 40, false, false, 10, 100600);
        BpnmdPower::Observe(e7_mv - 60, false, false, 10, 100900);
        BpnmdPower::Observe(e7_mv,      false, false, 10, 101200);
        BpnmdPower::Observe(e7_mv - 20, false, false, 10, 101500);
        BpnmdPower::Observe(e7_mv - 40, false, false, 10, 101800);
        BpnmdPower::Observe(e7_mv - 60, false, false, 10, 102100);
        const int after_buckets = BpnmdPower::learned_buckets(0);
        float best_rate = 0.0f;
        int best_mv = 0;
        for (int m = e7_mv; m >= e7_mv - 60; m -= 10) {
            const float r = BpnmdPower::BucketRate(m, false);
            if (r > 0.0f && (best_rate == 0.0f || r > best_rate)) {
                best_rate = r;
                best_mv = m;
            }
        }
        snprintf(d7, sizeof(d7), "@%d..%dmV buckets %d->%d, rate %.2f mV/min @%dmV",
                 e7_mv, e7_mv - 60, before_buckets, after_buckets,
                 (double)best_rate, best_mv);
        check("E7 learn a bucket",
              after_buckets > before_buckets && best_rate > 3.0f && best_rate < 5.0f,
              d7);

        /* E14: 没学过的桶用"最近已学桶 × OCV 斜率比"外推。
         * 与容量无关：rate = (I/C)·dV/dSOC，换容量只改公共倍数。
         * 刚学的区间是 e7_mv..e7_mv-60，检查区间外一格（-80 / +20）能外推出
         * 有限正速率，且不越界。 */
        const float ext_down = BpnmdPower::NearestBucketRate(e7_mv - 80, false);
        const float ext_up = BpnmdPower::NearestBucketRate(e7_mv + 20, false);
        static char d14[128];
        snprintf(d14, sizeof(d14), "@%d: down %.2f, up %.2f mV/min",
                 e7_mv, (double)ext_down, (double)ext_up);
        check("E14 nearest bucket extrapolation",
              ext_down > 0.0f && ext_down < 200.0f &&
                  ext_up > 0.0f && ext_up < 200.0f,
              d14);
    }

    /* E11: 拔电后的两个学习窗必须被屏蔽。
     * 去极化段速率是稳态的好几倍，学进去会把桶表带偏。
     * 这里喂 4 条：第 2 条充电中、第 3 条拔电，第 4 条与第 1 条差 60 mV/900 s，
     * 本可成一条有效样本 —— 必须被 settle 挡掉，桶数不能变。 */
    const int b0 = BpnmdPower::learned_buckets(0);
    BpnmdPower::Observe(4180, false, false, 10, 110000);
    BpnmdPower::Observe(4160, true, false, 10, 110300);
    BpnmdPower::Observe(4140, false, false, 10, 110600);
    BpnmdPower::Observe(4120, false, false, 10, 110900);
    const int b1 = BpnmdPower::learned_buckets(0);
    static char d11[128];
    snprintf(d11, sizeof(d11), "buckets %d -> %d after unplug window", b0, b1);
    check("E11 settle after unplug", b1 == b0, d11);

    /* E12: 恢复快照后，学习表必须回到自检开始前的样子（自检零污染）。
     * 这条同时兜住 E7/E11 的副作用：它们喂的样本不能留在真实表里。 */
    BpnmdPower::Restore(&e_check_saved);
    const int iso_after = BpnmdPower::learned_buckets(0);
    static char d12[96];
    snprintf(d12, sizeof(d12), "buckets %d -> %d after restore", iso_buckets, iso_after);
    check("E12 selftest isolation", iso_after == iso_buckets, d12);

    /* E13: 标称容量可配置（运行时 + 边界钳位 + 恢复）。
     * persist=false：自检不写 NVS，避免每次开机擦写 flash。 */
    const int cap_saved = BpnmdPower::capacity_mah();
    const bool cap_set = BpnmdPower::SetCapacityMah(2000, /*persist=*/false);
    const bool cap_get = (BpnmdPower::capacity_mah() == 2000);
    const bool cap_lo_reject =
        !BpnmdPower::SetCapacityMah(BpnmdPower::kCapacityMinMah - 1, false);
    const bool cap_hi_reject =
        !BpnmdPower::SetCapacityMah(BpnmdPower::kCapacityMaxMah + 1, false);
    const bool cap_restore = BpnmdPower::SetCapacityMah(cap_saved, false);
    static char d13[160];
    snprintf(d13, sizeof(d13),
             "saved=%d set2000=%d get=%d lo_rej=%d hi_rej=%d restore=%d",
             cap_saved, (int)cap_set, (int)cap_get, (int)cap_lo_reject,
             (int)cap_hi_reject, (int)cap_restore);
    check("E13 capacity configurable",
          cap_set && cap_get && cap_lo_reject && cap_hi_reject && cap_restore, d13);

    /* E15: 充电协同参数自洽。
     *   - 充电偏移（IR+极化）必须在 0..400 mV 之间；
     *   - 容量估计要么还没学出来（0），要么落在允许区间；
     *   - 充电速率不能是负数/NaN。 */
    const int chg_off = BpnmdBatteryModel::GetInstance().charge_offset_mv();
    const int cap_est = BpnmdPower::capacity_est_mah();
    const float rate_chg = BpnmdPower::charge_rate_mv_per_min();
    const int rate_x100 = (int)(rate_chg * 100.0f);
    static char d15[160];
    snprintf(d15, sizeof(d15), "chg_off=%dmV cap_est=%dmAh rate_chg=%d.%02d mV/min",
             chg_off, cap_est, rate_x100 / 100, rate_x100 % 100);
    check("E15 charge fit sane",
          chg_off >= 0 && chg_off <= 400 &&
              (cap_est == 0 || (cap_est >= BpnmdPower::kCapacityMinMah &&
                                cap_est <= BpnmdPower::kCapacityMaxMah)) &&
              rate_chg >= 0.0f && std::isfinite(rate_chg),
          d15);

    /* E8: 数字 LDO 偏移边界。只读校验，绝不写寄存器 ——
     * 写错档位会让整机当场不稳，自检不能干那种事。 */
    const int uv_base = BpnmdUndervolt::base_dbias();
    const int uv_off = BpnmdUndervolt::offset();
    const int uv_applied = BpnmdUndervolt::applied_dbias();
    static char d8[192];
    snprintf(d8, sizeof(d8), "base=%d offset=%d applied=%d fail=%d conf=%d trials=%d",
             uv_base, uv_off, uv_applied, BpnmdUndervolt::fail_offset(),
             BpnmdUndervolt::confirmed(), BpnmdUndervolt::trial_count());
    /* applied 允许两种合法状态：正常档位（base+offset，含硬下限钳制）、
     * 低电量保护（临时回 base）。 */
    const int uv_want = uv_base + uv_off;
    const int uv_clamped = uv_want < BpnmdUndervolt::kDbiasFloor
                               ? BpnmdUndervolt::kDbiasFloor
                               : uv_want;
    const bool applied_ok = (uv_applied == uv_clamped) || (uv_applied == uv_base);
    check("E8 undervolt bounds",
          uv_base >= BpnmdUndervolt::kDbiasFloor && uv_base <= 31 && uv_off <= 0 &&
              uv_off >= -BpnmdUndervolt::kMaxDrop && applied_ok &&
              uv_applied >= BpnmdUndervolt::kDbiasFloor && uv_applied <= 31,
          d8);

    /* E9: 自学习状态自洽。
     *   - 有失败点时，best 必须严格高于它（回退一档），否则会反复撞墙；
     *   - 失败点不能比允许的最低档还低；
     *   - 确认次数不为负。 */
    const int uv_fail = BpnmdUndervolt::fail_offset();
    const bool fail_ok = (uv_fail == 0) ||
                         (uv_fail < 0 && uv_off > uv_fail &&
                          uv_fail >= -BpnmdUndervolt::kMaxDrop);
    static char d9[128];
    snprintf(d9, sizeof(d9), "fail=%d best=%d conf=%d", uv_fail, uv_off,
             BpnmdUndervolt::confirmed());
    check("E9 undervolt state", fail_ok && BpnmdUndervolt::confirmed() >= 0, d9);

    /* E10: 崩溃回退状态机穷举 —— 这是"降到临界再退回一档"的核心逻辑。
     * DecideOnBoot 是纯函数（不碰寄存器/NVS），这里把所有输入的组合都跑一遍：
     *   有无 RTC 标记 × 标记状态(0/TRIAL/COMMITTED) × 是否异常复位
     *   × best(0..-kMaxDrop) × fail(0..-kMaxDrop) × conf(0..3)
     * 断言只靠不变量，不靠"我记得它应该返回什么"。 */
    int uv_cases = 0;
    int uv_bad = 0;
    static char d10[192];
    for (int present = 0; present <= 1; ++present) {
        for (uint32_t st = 0; st <= 2; ++st) {
            for (int crashed = 0; crashed <= 1; ++crashed) {
                for (int best = -BpnmdUndervolt::kMaxDrop; best <= 0; ++best) {
                    for (int fail = -BpnmdUndervolt::kMaxDrop; fail <= 0; ++fail) {
                        for (int conf = 0; conf <= 3; ++conf) {
                            /* rtc_offset 有两种可能：正好是当前 best，或比它低一档
                             * （标记过期/档位已回退的情况） */
                            for (int rd = 0; rd >= -1; --rd) {
                                int rtc_off = best + rd;
                                if (rtc_off > 0) {
                                    rtc_off = 0;
                                }
                                ++uv_cases;
                                BpnmdUndervolt::UvState in{best, fail, conf, false};
                                const BpnmdUndervolt::UvState out =
                                    BpnmdUndervolt::DecideOnBoot(
                                        in, present != 0, rtc_off, st, crashed != 0);
                                bool ok = out.best >= -BpnmdUndervolt::kMaxDrop &&
                                          out.best <= 0 && out.conf >= 0;
                                if (out.fail != 0) {
                                    ok = ok && out.fail < 0 &&
                                         out.fail >= -BpnmdUndervolt::kMaxDrop &&
                                         out.best > out.fail;
                                }
                                if (!present) {
                                    /* 没有标记：状态不动，更不能误判回退 */
                                    ok = ok && !out.recovered && out.conf == conf;
                                }
                                if (present && st == 1) {
                                    /* TRIAL 中复位：必须判失败并回退 */
                                    ok = ok && out.recovered;
                                }
                                if (present && st == 2 && !crashed) {
                                    /* 正常复位：必须确认，不回退 */
                                    ok = ok && !out.recovered && out.conf >= conf;
                                }
                                if (present && st == 2 && crashed &&
                                    rtc_off != best) {
                                    /* 标记指向的不是当前档：不能拿它判当前档失败 */
                                    ok = ok && !out.recovered;
                                }
                                if (!ok) {
                                    ++uv_bad;
                                    if (uv_bad == 1) {
                                        snprintf(d10, sizeof(d10),
                                                 "p=%d st=%u cr=%d best=%d fail=%d "
                                                 "conf=%d rtc=%d -> best=%d fail=%d rec=%d",
                                                 present, (unsigned)st, crashed, best,
                                                 fail, conf, rtc_off, out.best, out.fail,
                                                 (int)out.recovered);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    if (uv_bad == 0) {
        snprintf(d10, sizeof(d10), "cases=%d", uv_cases);
    }
    check("E10 undervolt state machine", uv_bad == 0, d10);

    BpnmdPower::SetScale(saved_scale);

    ESP_LOGI(TAG, "=== power report selftest: %d checks, %d failed (scale=%.2f) ===",
             checks, fails, BpnmdPower::scale());
    return fails;
}
