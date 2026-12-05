#include "bpnmd_power.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>

#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <nvs.h>
#include <nvs_flash.h>

#include "bpnmd_battery.h"
#include "bpnmd_power_log.h"

#define TAG "BpnmdPower"

namespace {

constexpr const char* kNvsNamespace = "bpwr";
constexpr const char* kNvsScaleKey = "cal";
constexpr const char* kNvsRateKey = "rate";

constexpr uint32_t kScaleMagic = 0x42504332u;   /* 'BPC2' */
constexpr uint32_t kRateMagic = 0x42505232u;    /* 'BPR2' */
constexpr uint16_t kRateVersion = 1;
/* 学够这么多新样本就落一次 NVS，避免每 5 分钟擦写 */
constexpr int kSaveEverySamples = 8;
/* 速率合理范围（mV/min）：低于 0.01 等于永不掉电，高于 200 等于瞬间掉光 */
constexpr float kRateMin = 0.01f;
constexpr float kRateMax = 200.0f;
constexpr int kBucketMaxN = 50;

struct ScaleBlob {
    uint32_t magic;
    float scale;
    int32_t samples;
};

struct RateBlob {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    float rate[BpnmdPower::kLoadProfiles][BpnmdPower::kBucketCount];
    uint16_t n[BpnmdPower::kLoadProfiles][BpnmdPower::kBucketCount];
    uint32_t crc;
};

struct RateTable {
    float rate[BpnmdPower::kLoadProfiles][BpnmdPower::kBucketCount];
    uint16_t n[BpnmdPower::kLoadProfiles][BpnmdPower::kBucketCount];
};

RateTable g_table{};
int g_last_voltage_mv = 0;
float g_scale = 1.0f;
int g_scale_samples = 0;
int g_new_samples = 0;
bool g_table_loaded = false;

/* 标称容量（mAh）：默认来自 Kconfig，可被 NVS（bpwr/cap）覆盖。
 * 只用于"完全没有实测数据"的冷启动兜底与等效电流诊断，见 bpnmd_power.h。 */
int g_capacity_mah = BpnmdPower::kCapacityDefaultMah;

constexpr uint32_t kCapMagic = 0x42504334u;   /* 'BPC4' */

struct CapBlob {
    uint32_t magic;
    int32_t mah;
};

bool LoadCapBlob() {
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    CapBlob b{};
    size_t len = sizeof(b);
    const esp_err_t err = nvs_get_blob(h, "cap", &b, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(b) || b.magic != kCapMagic) {
        return false;
    }
    if (b.mah < BpnmdPower::kCapacityMinMah || b.mah > BpnmdPower::kCapacityMaxMah) {
        return false;
    }
    g_capacity_mah = (int)b.mah;
    return true;
}

void SaveCapBlob() {
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    CapBlob b{};
    b.magic = kCapMagic;
    b.mah = g_capacity_mah;
    if (nvs_set_blob(h, "cap", &b, sizeof(b)) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

/*
 * 速率表跨任务访问：按键播报在 button 任务里读（EstimateMinutesLeft），
 * 每 5 分钟的周期报告在 ui_timer 任务里写（Observe -> LearnPair）。
 * float / uint16 的单次读写本身是原子的，但"读到 rate 却读到旧的 n"
 * 会让"样本是否足够"的判断瞬间不一致，所以统一用自旋锁保护。
 * 临界区里只做内存操作，NVS 写入放在锁外。
 */
portMUX_TYPE g_table_mux = portMUX_INITIALIZER_UNLOCKED;

/* 在线 Observe 的最近 3 条样本：用 15 分钟基线摊薄 1 mV ADC 的量化噪声。
 * 5 分钟只掉 2-3 mV，取整误差 20-30%；15 分钟掉 6-9 mV，误差降到个位数。 */
struct ObsSample {
    int mv;
    bool charging;
    bool screen;
    uint32_t up_s;
};
ObsSample g_obs[3] = {};
int g_obs_count = 0;
/* 刚拔电后跳过的样本数（15 分钟） */
int g_settle_pairs = 0;

/* 充电速率环：插电期间每次周期报告写一条（5 分钟），最多 8 条 = 40 分钟。
 * 充电 ETA 就是 (满电端点 - 当前电压) / 这段实测 dV/dt —— 不依赖容量。 */
struct ChgSample {
    uint32_t up_s;
    int mv;
};
constexpr int kChgRing = 8;
ChgSample g_chg[kChgRing] = {};
int g_chg_count = 0;
int g_chg_head = 0;

/* 学习窗口：10..20 分钟。低于 10 分钟的量化和瞬时负载噪声会主导。 */
constexpr int32_t kLearnDtMinS = 600;
constexpr int32_t kLearnDtMaxS = 1200;

uint32_t CalcRateCrc(const RateBlob& b) {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&b);
    const size_t nbytes = offsetof(RateBlob, crc);
    uint32_t h = 0x811C9DC5u;
    for (size_t i = 0; i < nbytes; ++i) {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

bool ScaleValid(float s) {
    return std::isfinite(s) && s >= BpnmdPower::kScaleMin && s <= BpnmdPower::kScaleMax;
}

/* 兜底模型电流（不含背光） */
int ModelSystemMa(int volume_percent) {
    const int v = std::clamp(volume_percent, 0, 100);
    const float pout_w = (v / 100.0f) * (v / 100.0f) * 1.0f * 0.30f;
    const float amp_ma = pout_w / (3.8f * 0.85f) * 1000.0f;
    return BpnmdPower::kSystemBaseMa + BpnmdPower::kAmpQuiescentMa +
           (int)(amp_ma + 0.5f);
}

int BucketIndex(int mv) {
    if (mv < BpnmdPower::kBucketBaseMv) {
        return 0;
    }
    int idx = (mv - BpnmdPower::kBucketBaseMv) / BpnmdPower::kBucketMv;
    if (idx >= BpnmdPower::kBucketCount) {
        idx = BpnmdPower::kBucketCount - 1;
    }
    return idx;
}

/* OCV 曲线在 mv 处的局部斜率 dSOC/dV（%/mV）。
 * 端点内缩 8 mV：曲线在 full/empty 处是硬 clamp，直接用 ±4 mV 差分
 * 会把"越界那半边"算成常数，斜率凭空减半、速率凭空翻倍，
 * 表现就是"电压越高续航反而越短"的非单调。
 *
 * 端点合理性区间按化学体系区分：LCO/NCM 是 3.3/4.2 V，LiFePO4 是
 * 2.9/3.65 V；用同一套 3.0–4.4 V 的钳位会把 LFP 的端点直接改坏。 */
float LocalSlope(int mv) {
    auto& model = BpnmdBatteryModel::GetInstance();
    const bool lfp = (model.chemistry() == BpnmdBatteryModel::kChemLiFePO4);
    int e = model.empty_mv();
    int f = model.full_mv();
    const int e_lo = lfp ? 2600 : 3000;
    const int e_hi = lfp ? 3200 : 3500;
    const int f_lo = lfp ? 3400 : 3900;
    const int f_hi = lfp ? 3800 : 4400;
    if (e < e_lo || e > e_hi) {
        e = lfp ? 2900 : 3300;
    }
    if (f < f_lo || f > f_hi) {
        f = lfp ? 3650 : 4200;
    }
    int base = mv;
    if (base < e + 8) {
        base = e + 8;
    }
    if (base > f - 8) {
        base = f - 8;
    }
    if (base < e + 8) {
        base = e + 8;
    }
    const float lo = model.PercentForVoltageF(base - 4);
    const float hi = model.PercentForVoltageF(base + 4);
    float slope = (hi - lo) / 8.0f;
    if (slope < 0.002f) {
        slope = 0.002f;   /* 防止除零；极端平台不会真到 0 */
    }
    return slope;
}

/* 最近的已学桶外推（调用方必须已持 g_table_mux）。
 *
 * 物理依据：rate = dV/dt = (I/C) · (dV/dSOC)。同电流下 rate ∝ dV/dSOC，
 * 所以可用"最近已学桶的实测 rate × 两点 OCV 斜率比"外推。
 * 换更大/更小容量的电池只改变 I/C 这个公共倍数，比例不变 ——
 * 因此这条兜底路径与容量无关，容量常数只剩"完全没有数据时的冷启动"用。 */
constexpr int kExtrapMaxBuckets = 10;   /* 200 mV 以内才外推 */

float ExtrapolateNearestLocked(int idx, int load) {
    const bool screen_on = (load == 1);
    const float base_ma = (float)ModelSystemMa(10);
    const float i_on = base_ma + (float)BpnmdPower::kBacklightMa;
    const float ratio = screen_on ? (i_on / base_ma) : (base_ma / i_on);
    const int mv_here = BpnmdPower::kBucketBaseMv + idx * BpnmdPower::kBucketMv +
                        BpnmdPower::kBucketMv / 2;
    const float slope_here = LocalSlope(mv_here);
    const int other = 1 - load;

    for (int pass = 0; pass < 2; ++pass) {
        const int prof = (pass == 0) ? load : other;
        const float prof_ratio = (pass == 0) ? 1.0f : ratio;
        for (int d = 1; d <= kExtrapMaxBuckets; ++d) {
            for (int sgn = -1; sgn <= 1; sgn += 2) {
                const int j = idx + sgn * d;
                if (j < 0 || j >= BpnmdPower::kBucketCount) {
                    continue;
                }
                if (g_table.n[prof][j] < BpnmdPower::kMinBucketSamples ||
                    g_table.rate[prof][j] <= 0.0f) {
                    continue;
                }
                const int mv0 = BpnmdPower::kBucketBaseMv + j * BpnmdPower::kBucketMv +
                                BpnmdPower::kBucketMv / 2;
                const float slope0 = LocalSlope(mv0);
                float r = g_table.rate[prof][j] * prof_ratio * (slope_here / slope0);
                if (r < kRateMin) {
                    r = kRateMin;
                }
                if (r > kRateMax) {
                    r = kRateMax;
                }
                return r;
            }
        }
    }
    return 0.0f;
}

bool AddBucketRate(int mv, bool screen_on, float rate) {
    if (!std::isfinite(rate) || rate < kRateMin || rate > kRateMax) {
        return false;
    }
    const int load = screen_on ? 1 : 0;
    const int idx = BucketIndex(mv);
    taskENTER_CRITICAL(&g_table_mux);
    int n = (int)g_table.n[load][idx];
    if (n < kBucketMaxN) {
        ++n;
    }
    /* EMA：样本越多，单个异常点影响越小 */
    const float w = 1.0f / (float)n;
    g_table.rate[load][idx] = g_table.rate[load][idx] * (1.0f - w) + rate * w;
    g_table.n[load][idx] = (uint16_t)n;
    ++g_new_samples;
    taskEXIT_CRITICAL(&g_table_mux);
    return true;
}

/* 一对样本 -> 一条速率样本。返回是否被采纳。 */
bool LearnPair(int mv_a, int mv_b, int dt_s, bool screen_on) {
    if (dt_s < kLearnDtMinS || dt_s > kLearnDtMaxS) {
        return false;
    }
    const int dv = mv_a - mv_b;
    if (dv < 3) {
        return false;   /* 电压没降够，噪声 */
    }
    const float rate = (float)dv * 60.0f / (float)dt_s;
    return AddBucketRate((mv_a + mv_b) / 2, screen_on, rate);
}

bool LoadScaleBlob() {
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    ScaleBlob b{};
    size_t len = sizeof(b);
    const esp_err_t err = nvs_get_blob(h, kNvsScaleKey, &b, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(b) || b.magic != kScaleMagic) {
        return false;
    }
    if (!ScaleValid(b.scale)) {
        return false;
    }
    g_scale = b.scale;
    g_scale_samples = (int)b.samples;
    return true;
}

void SaveScaleBlob() {
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    ScaleBlob b{};
    b.magic = kScaleMagic;
    b.scale = g_scale;
    b.samples = g_scale_samples;
    if (nvs_set_blob(h, kNvsScaleKey, &b, sizeof(b)) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

bool LoadRateTable() {
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    RateBlob b{};
    size_t len = sizeof(b);
    const esp_err_t err = nvs_get_blob(h, kNvsRateKey, &b, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(b) || b.magic != kRateMagic ||
        b.version != kRateVersion) {
        return false;
    }
    if (b.crc != CalcRateCrc(b)) {
        ESP_LOGW(TAG, "rate table crc mismatch, fall back to defaults");
        return false;
    }
    for (int l = 0; l < BpnmdPower::kLoadProfiles; ++l) {
        for (int i = 0; i < BpnmdPower::kBucketCount; ++i) {
            const float r = b.rate[l][i];
            const uint16_t n = b.n[l][i];
            if (n > 0 && std::isfinite(r) && r >= kRateMin && r <= kRateMax) {
                g_table.rate[l][i] = r;
                g_table.n[l][i] = n > kBucketMaxN ? kBucketMaxN : n;
            }
        }
    }
    return true;
}

void SaveRateTable() {
    /* 先在临界区里把表拷出来，NVS 读写（可能阻塞几十毫秒）放在锁外 */
    RateBlob b{};
    b.magic = kRateMagic;
    b.version = kRateVersion;
    taskENTER_CRITICAL(&g_table_mux);
    for (int l = 0; l < BpnmdPower::kLoadProfiles; ++l) {
        for (int i = 0; i < BpnmdPower::kBucketCount; ++i) {
            b.rate[l][i] = g_table.rate[l][i];
            b.n[l][i] = g_table.n[l][i];
        }
    }
    /* 成败都清零：NVS 写失败时不清零会让每个采样周期都重试写 flash */
    g_new_samples = 0;
    taskEXIT_CRITICAL(&g_table_mux);
    b.crc = CalcRateCrc(b);

    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "rate table open failed");
        return;
    }
    const esp_err_t err = nvs_set_blob(h, kNvsRateKey, &b, sizeof(b));
    if (err == ESP_OK) {
        nvs_commit(h);
    } else {
        ESP_LOGW(TAG, "rate table save failed (%d)", (int)err);
    }
    nvs_close(h);
}

}  // namespace

void BpnmdPower::SetLastVoltageMv(int mv) {
    g_last_voltage_mv = mv;
}

int BpnmdPower::last_voltage_mv() {
    return g_last_voltage_mv;
}

void BpnmdPower::Snapshot(TableImage* out) {
    if (out == nullptr) {
        return;
    }
    taskENTER_CRITICAL(&g_table_mux);
    memcpy(out->rate, g_table.rate, sizeof(out->rate));
    memcpy(out->n, g_table.n, sizeof(out->n));
    out->new_samples = g_new_samples;
    for (int i = 0; i < 3; ++i) {
        out->obs[i].mv = g_obs[i].mv;
        out->obs[i].charging = g_obs[i].charging;
        out->obs[i].screen = g_obs[i].screen;
        out->obs[i].up_s = g_obs[i].up_s;
    }
    out->obs_count = g_obs_count;
    out->settle_pairs = g_settle_pairs;
    taskEXIT_CRITICAL(&g_table_mux);
}

void BpnmdPower::Restore(const TableImage* in) {
    if (in == nullptr) {
        return;
    }
    taskENTER_CRITICAL(&g_table_mux);
    memcpy(g_table.rate, in->rate, sizeof(g_table.rate));
    memcpy(g_table.n, in->n, sizeof(g_table.n));
    g_new_samples = in->new_samples;
    for (int i = 0; i < 3; ++i) {
        g_obs[i].mv = in->obs[i].mv;
        g_obs[i].charging = in->obs[i].charging;
        g_obs[i].screen = in->obs[i].screen;
        g_obs[i].up_s = in->obs[i].up_s;
    }
    g_obs_count = in->obs_count;
    g_settle_pairs = in->settle_pairs;
    taskEXIT_CRITICAL(&g_table_mux);
}

int BpnmdPower::EstimateCurrentMa(int volume_percent, bool screen_on) {
    int total = ModelSystemMa(volume_percent);
    if (screen_on) {
        total += kBacklightMa;
    }
    return total;
}

float BpnmdPower::LearnedEquivMa(bool screen_on) {
    const int load = screen_on ? 1 : 0;
    float sum = 0.0f;
    int cnt = 0;
    taskENTER_CRITICAL(&g_table_mux);
    for (int i = 0; i < kBucketCount; ++i) {
        if (g_table.n[load][i] < kMinBucketSamples || g_table.rate[load][i] <= 0.0f) {
            continue;
        }
        const int mv = kBucketBaseMv + i * kBucketMv + kBucketMv / 2;
        const float slope = LocalSlope(mv);
        /* rate[mV/min] * slope[%/mV] = %/min；%*容量 = mAh/min；*60 = mA */
        const float i_ma = g_table.rate[load][i] * slope * (float)g_capacity_mah * 60.0f / 100.0f;
        if (i_ma > 1.0f && i_ma < 500.0f) {
            sum += i_ma;
            ++cnt;
        }
    }
    taskEXIT_CRITICAL(&g_table_mux);
    if (cnt == 0) {
        return 0.0f;
    }
    return sum / (float)cnt;
}

float BpnmdPower::DefaultRate(int mv, int volume_percent, bool screen_on) {
    const float slope = LocalSlope(mv);

    /*
     * 兜底电流的优先级：
     *   1. 已学桶反推的等效电流 —— 这是本机实测出来的，换电池也自动跟着变；
     *   2. 分项模型 / 旧版 scale —— 只在完全没有桶数据时用。
     * 屏亮档没有自己的桶时，用屏灭档的等效电流 + 已知背光 30 mA。
     */
    float i_eq = LearnedEquivMa(screen_on);
    if (i_eq <= 0.0f && screen_on) {
        const float off = LearnedEquivMa(false);
        if (off > 0.0f) {
            i_eq = off + (float)kBacklightMa;
        }
    }
    if (i_eq <= 0.0f) {
        const float sc = ScaleValid(g_scale) ? g_scale : 1.0f;
        i_eq = (float)ModelSystemMa(volume_percent) / sc +
               (screen_on ? (float)kBacklightMa : 0.0f);
    }

    const float dsoc_per_min = i_eq / 60.0f / (float)g_capacity_mah * 100.0f;
    return dsoc_per_min / slope;
}

float BpnmdPower::BucketRate(int mv, bool screen_on) {
    const int idx = BucketIndex(mv);
    const int load = screen_on ? 1 : 0;
    float r = 0.0f;
    taskENTER_CRITICAL(&g_table_mux);
    if (g_table.n[load][idx] >= kMinBucketSamples && g_table.rate[load][idx] > 0.0f) {
        r = g_table.rate[load][idx];
    } else {
        /* 本档样本不足时，先用同桶的另一档按电流比例折算（背光是已知的 30 mA）；
         * 连同一桶都没有数据，再用"最近的已学桶 × OCV 斜率比"外推。
         * 外推与容量无关，所以换 200 mAh / 2000 mAh 电池时，没走过的电压段
         * 也不会再按固定 500 mAh 的比例系统性偏。 */
        const int other = 1 - load;
        if (g_table.n[other][idx] >= kMinBucketSamples &&
            g_table.rate[other][idx] > 0.0f) {
            const float base = (float)ModelSystemMa(10);
            const float i_off = base;
            const float i_on = base + (float)kBacklightMa;
            const float ratio = screen_on ? (i_on / i_off) : (i_off / i_on);
            r = g_table.rate[other][idx] * ratio;
        } else {
            r = ExtrapolateNearestLocked(idx, load);
        }
    }
    taskEXIT_CRITICAL(&g_table_mux);
    return r;
}

float BpnmdPower::NearestBucketRate(int mv, bool screen_on) {
    const int idx = BucketIndex(mv);
    const int load = screen_on ? 1 : 0;
    float r = 0.0f;
    taskENTER_CRITICAL(&g_table_mux);
    r = ExtrapolateNearestLocked(idx, load);
    taskEXIT_CRITICAL(&g_table_mux);
    return r;
}

int BpnmdPower::EstimateMinutesLeft(int battery_mv, int battery_percent,
                                    int volume_percent, bool screen_on) {
    if (battery_percent <= 0 || battery_percent > 100) {
        return 0;
    }
    if (battery_mv <= 0) {
        battery_mv = 3300 + battery_percent * 9;
    }

    /* 空电电压取本机自学习模型的端点；异常值退回通用 3.3 V */
    int floor_mv = BpnmdBatteryModel::GetInstance().empty_mv();
    if (BpnmdBatteryModel::GetInstance().chemistry() ==
        BpnmdBatteryModel::kChemLiFePO4) {
        if (floor_mv < 2600 || floor_mv > 3200) {
            floor_mv = 2900;
        }
    } else if (floor_mv < 3000 || floor_mv > 3500) {
        floor_mv = 3300;
    }
    if (battery_mv <= floor_mv) {
        return 0;
    }

    /*
     * 逐桶积分：minutes = Σ (桶宽 / 该桶速率)。
     * 已学桶用实测速率，没学到的桶用物理兜底。
     */
    float minutes = 0.0f;
    int v = battery_mv;
    int guard = 0;
    while (v > floor_mv && guard++ < 256) {
        int step = v - floor_mv;
        if (step > kBucketMv) {
            step = kBucketMv;
        }
        float rate = BucketRate(v - 1, screen_on);
        if (rate <= 0.0f) {
            rate = DefaultRate(v, volume_percent, screen_on);
        }
        if (rate < kRateMin) {
            rate = kRateMin;
        }
        minutes += (float)step / rate;
        if (minutes >= (float)kMaxMinutes) {
            minutes = (float)kMaxMinutes;
            break;
        }
        v -= step;
    }

    int m = (int)(minutes + 0.5f);
    if (m < 0) {
        m = 0;
    }
    if (m > kMaxMinutes) {
        m = kMaxMinutes;
    }
    return m;
}

BpnmdReport BpnmdPower::BuildReport(int battery_mv, int battery_percent,
                                    int volume_percent, bool charging, bool full,
                                    bool screen_on) {
    BpnmdReport r{};
    r.battery_mv = battery_mv;
    r.battery_percent = std::clamp(battery_percent, 0, 100);
    r.volume_percent = std::clamp(volume_percent, 0, 100);
    r.charging = charging;
    r.full = full;
    r.current_ma = EstimateCurrentMa(r.volume_percent, screen_on);
    r.minutes_left = charging
                         ? -1
                         : EstimateMinutesLeft(battery_mv, r.battery_percent,
                                               r.volume_percent, screen_on);
    r.charge_minutes = (charging && !full) ? ChargeMinutesLeft(battery_mv) : -1;
    return r;
}

void BpnmdPower::FormatDuration(int minutes, char* out, size_t n) {
    if (out == nullptr || n == 0) {
        return;
    }
    if (minutes < 0) {
        minutes = 0;
    }
    /* 不加空格：屏幕排版更紧凑，esp-tts 的解析路径也少一个未知量 */
    if (minutes < 60) {
        snprintf(out, n, "%d分钟", minutes);
    } else {
        snprintf(out, n, "%d小时%d分钟", minutes / 60, minutes % 60);
    }
}

void BpnmdPower::FormatScreen(const BpnmdReport& r, char* out, size_t n) {
    if (out == nullptr || n == 0) {
        return;
    }
    if (r.charging) {
        if (r.full) {
            snprintf(out, n, "已充满");
        } else if (r.charge_minutes >= 0) {
            snprintf(out, n, "正在充电 约%d分钟", r.charge_minutes);
        } else {
            snprintf(out, n, "正在充电");
        }
        return;
    }
    if (r.minutes_left <= 0) {
        snprintf(out, n, "请充电");
        return;
    }
    char dur[40];
    FormatDuration(r.minutes_left, dur, sizeof(dur));
    snprintf(out, n, "约 %s", dur);
}

void BpnmdPower::FormatSpeech(const BpnmdReport& r, char* out, size_t n) {
    if (out == nullptr || n == 0) {
        return;
    }
    if (r.charging) {
        if (r.full) {
            snprintf(out, n, "电量%d，已充满", r.battery_percent);
        } else if (r.charge_minutes >= 0) {
            char cdur[40];
            FormatDuration(r.charge_minutes, cdur, sizeof(cdur));
            snprintf(out, n, "电量%d，正在充电，%s后充满", r.battery_percent, cdur);
        } else {
            snprintf(out, n, "电量%d，正在充电", r.battery_percent);
        }
        return;
    }
    if (r.minutes_left <= 0) {
        snprintf(out, n, "电量%d，请充电", r.battery_percent);
        return;
    }
    char dur[40];
    FormatDuration(r.minutes_left, dur, sizeof(dur));
    if (r.battery_percent < 10) {
        snprintf(out, n, "电量%d，可用%s，请充电", r.battery_percent, dur);
    } else {
        snprintf(out, n, "电量%d，可用%s", r.battery_percent, dur);
    }
}

void BpnmdPower::Observe(int mv, bool charging, bool screen_on,
                         int volume_percent, uint32_t uptime_s) {
    if (mv <= 0) {
        return;
    }

    /* 充电采样：插电期间攒 5 分钟一条，用来算充电速率与 ETA；拔电即作废。 */
    if (charging) {
        g_chg[g_chg_head].up_s = uptime_s;
        g_chg[g_chg_head].mv = mv;
        g_chg_head = (g_chg_head + 1) % kChgRing;
        if (g_chg_count < kChgRing) {
            ++g_chg_count;
        }
    } else if (g_chg_count > 0) {
        g_chg_count = 0;
        g_chg_head = 0;
    }

    /*
     * 拔电检测：和"最近一条"比。ring 里 g_obs[2] 恒为最新样本
     * （g_obs[0] 最旧）；旧写法用 g_obs[g_obs_count-1] 在前两次调用时
     * 读到的是尚未填充的空槽（mv=0、charging=false），拔电检测会漏。
     */
    if (g_obs_count >= 1 && g_obs[2].charging && !charging) {
        g_settle_pairs = 2;
    }

    /* 和 15 分钟前那条比（攒满 3 条样本后） */
    if (g_obs_count >= 3) {
        const ObsSample& old = g_obs[0];
        const int32_t dt = (int32_t)(uptime_s - old.up_s);
        if (g_settle_pairs > 0) {
            --g_settle_pairs;
        } else if (!charging && !old.charging && screen_on == old.screen) {
            LearnPair(old.mv, mv, dt, screen_on);
        }
    }

    /* ring 前移 */
    g_obs[0] = g_obs[1];
    g_obs[1] = g_obs[2];
    g_obs[2].mv = mv;
    g_obs[2].charging = charging;
    g_obs[2].screen = screen_on;
    g_obs[2].up_s = uptime_s;
    if (g_obs_count < 3) {
        ++g_obs_count;
    }
    (void)volume_percent;

    if (g_new_samples >= kSaveEverySamples) {
        SaveRateTable();
    }
}

int BpnmdPower::LearnFromHistory() {
    auto& log = BpnmdPowerLog::GetInstance();
    static BpnmdPowerLog::Sample s[BpnmdPowerLog::kSlots];
    const int n = log.Snapshot(s, BpnmdPowerLog::kSlots);
    if (n < 4) {
        return 0;
    }
    int learned = 0;
    /*
     * 用 15 分钟基线（i-3 -> i）：
     *   - 5 分钟只掉 2-3 mV，1 mV 的 ADC 量化会让速率误差 20-30%；
     *   - 刚拔充电器的那两个窗口不学：电压里含去极化恢复和负载压降回落，
     *     前 3 分钟能掉 20 mV，是后段稳态的 7 倍，学进去会把整张表带偏。
     */
    int settle = 0;
    for (int i = 3; i < n; ++i) {
        const auto& a = s[i - 3];
        const auto& b = s[i];
        if (a.charging && !b.charging) {
            settle = 2;
            continue;
        }
        if (settle > 0) {
            --settle;
            continue;
        }
        if (a.charging || b.charging) {
            continue;
        }
        if (a.screen_on != b.screen_on) {
            continue;   /* 负载档不同，不混进同一张表 */
        }
        const int32_t dt = (int32_t)(b.up_s - a.up_s);
        if (LearnPair(a.mv, b.mv, dt, a.screen_on)) {
            ++learned;
        }
    }
    return learned;
}

int BpnmdPower::learned_buckets(int load_profile) {
    if (load_profile < 0 || load_profile >= kLoadProfiles) {
        return 0;
    }
    int n = 0;
    taskENTER_CRITICAL(&g_table_mux);
    for (int i = 0; i < kBucketCount; ++i) {
        if (g_table.n[load_profile][i] >= kMinBucketSamples) {
            ++n;
        }
    }
    taskEXIT_CRITICAL(&g_table_mux);
    return n;
}

float BpnmdPower::scale() {
    return g_scale;
}

int BpnmdPower::capacity_mah() {
    return g_capacity_mah;
}

bool BpnmdPower::SetCapacityMah(int mah, bool persist) {
    if (mah < kCapacityMinMah || mah > kCapacityMaxMah) {
        ESP_LOGW(TAG, "capacity %d mAh out of range (%d..%d), ignored", mah,
                 (int)kCapacityMinMah, (int)kCapacityMaxMah);
        return false;
    }
    if (mah == g_capacity_mah) {
        return true;
    }
    g_capacity_mah = mah;
    if (persist) {
        SaveCapBlob();
        ESP_LOGI(TAG, "capacity set to %d mAh (persisted)", mah);
    }
    return true;
}

float BpnmdPower::charge_rate_mv_per_min() {
    if (g_chg_count < 2) {
        return 0.0f;
    }
    /* 只用"最近两条"（5 分钟）：旧实现用整个环的最老到最新，
     * 充电后期电压不再上升时仍报出 0.6 mV/min 的旧速率，
     * 于是"明明没在充"却给出 400 多分钟的 ETA。 */
    const int newest = (g_chg_head - 1 + kChgRing) % kChgRing;
    const int prev = (g_chg_head - 2 + kChgRing) % kChgRing;
    const uint32_t dt = g_chg[newest].up_s - g_chg[prev].up_s;
    const int dv = g_chg[newest].mv - g_chg[prev].mv;
    if (dt < 180 || dv <= 0) {
        return 0.0f;
    }
    return (float)dv * 60.0f / (float)dt;
}

int BpnmdPower::ChargeMinutesLeft(int mv) {
    if (mv <= 0) {
        return -1;
    }
    const int full_mv = BpnmdBatteryModel::GetInstance().full_mv();
    if (mv >= full_mv - 10) {
        return 0;
    }
    const float rate = charge_rate_mv_per_min();
    if (!(rate >= 0.05f)) {
        return -1;   /* 还没攒够两个充电采样 */
    }
    int m = (int)((float)(full_mv - mv) / rate + 0.5f);
    if (m < 0) {
        m = 0;
    }
    if (m > kMaxMinutes) {
        m = kMaxMinutes;
    }
    return m;
}

int BpnmdPower::capacity_est_mah() {
    /* 没有电流采样电阻，绝对 mAh 测不出来；这里给的是"模型 mAh"：
     * 用已学速率把满→空的全程折成分钟数，再乘模型电流。
     * 换大/小电池时它会跟着变，用来对照标称值、判断兜底是否合理。 */
    if (learned_buckets(0) + learned_buckets(1) < 2) {
        return 0;
    }
    auto& model = BpnmdBatteryModel::GetInstance();
    const int top = model.full_mv();
    const int bot = model.empty_mv();
    if (top - bot < 300) {
        return 0;
    }
    float minutes = 0.0f;
    int covered = 0;
    for (int v = top; v > bot; v -= kBucketMv) {
        int step = v - bot;
        if (step > kBucketMv) {
            step = kBucketMv;
        }
        const float rate = BucketRate(v - 1, false);
        if (rate <= 0.0f) {
            continue;
        }
        minutes += (float)step / rate;
        covered += step;
    }
    if (covered < 150) {
        return 0;
    }
    minutes *= (float)(top - bot) / (float)covered;   /* 按覆盖比例外推到全量程 */
    const float i_ma = (float)ModelSystemMa(10);      /* 屏灭、10% 音量 */
    return (int)(minutes / 60.0f * i_ma + 0.5f);
}

void BpnmdPower::SetScale(float s) {
    g_scale = ScaleValid(s) ? s : 1.0f;
}

int BpnmdPower::scale_samples() {
    return g_scale_samples;
}

void BpnmdPower::ResetForTest() {
    taskENTER_CRITICAL(&g_table_mux);
    memset(&g_table, 0, sizeof(g_table));
    g_new_samples = 0;
    taskEXIT_CRITICAL(&g_table_mux);
    g_scale = 1.0f;
    g_scale_samples = 0;
    memset(g_obs, 0, sizeof(g_obs));
    g_obs_count = 0;
    g_settle_pairs = 0;
}

void BpnmdPower::Init() {
    const bool had_scale = LoadScaleBlob();
    const bool had_cap = LoadCapBlob();
    g_table_loaded = LoadRateTable();
    if (!g_table_loaded) {
        memset(&g_table, 0, sizeof(g_table));
    }

    const int learned = LearnFromHistory();
    if (learned > 0 || g_new_samples > 0 || !g_table_loaded) {
        SaveRateTable();
    }
    if (!had_scale) {
        /* 没有旧标定就不写 cal：默认 1.0 只影响兜底模型 */
    }
    ESP_LOGI(TAG,
             "model: buckets off=%d/%d on=%d/%d, history_learned=%d, "
             "scale=%.2f%s, capacity=%d mAh%s",
             learned_buckets(0), (int)kBucketCount, learned_buckets(1),
             (int)kBucketCount, learned, g_scale, had_scale ? "" : " (default)",
             g_capacity_mah, had_cap ? "" : " (kconfig default)");
}

