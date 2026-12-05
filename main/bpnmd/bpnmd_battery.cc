#include "bpnmd_battery.h"

#include <cstddef>
#include <cstring>

#include <esp_log.h>
#include <esp_timer.h>
#include <nvs.h>
#include <nvs_flash.h>

#define TAG "BpnmdBattery"

#define NVS_NS        "bbat"
#define NVS_KEY       "model"
#define MODEL_MAGIC   0x42544131u   /* "BTA1" */
#define MODEL_VERSION 2

namespace {

/* 归一化 OCV-SOC 曲线：x = (v - empty)/(full - empty)，0=空 1=满。
 *
 * 数值取自常见 4.2 V 锂电（LCO/NCM）的静置 OCV 实测曲线，按
 * empty=3300 mV / full=4200 mV 归一化：
 *   4200→100 4150→95 4100→90 4050→85 4000→80 3950→72 3900→65
 *   3800→50  3750→35 3700→25 3650→15 3600→8  3500→3  3400→1  3300→0
 * 形状跨电芯基本一致（化学共性），端点差异由学习修正：
 * 换电池/换设备后只改 empty/full 两个端点，整条曲线跟着平移缩放。 */
constexpr int kPoints = 15;
constexpr float kX[kPoints] = {0.000f, 0.111f, 0.222f, 0.333f, 0.389f,
                               0.444f, 0.500f, 0.556f, 0.667f, 0.722f,
                               0.778f, 0.833f, 0.889f, 0.944f, 1.000f};
/* LCO/NCM/LMO：4.2 V 满、3.3 V 空，平台段在 3.7–3.9 V。 */
constexpr float kSocLiIon[kPoints] = {0.0f, 1.0f, 3.0f, 8.0f, 15.0f,
                                      25.0f, 35.0f, 50.0f, 65.0f, 72.0f,
                                      80.0f, 85.0f, 90.0f, 95.0f, 100.0f};
/* LiFePO4：3.65 V 满、2.9 V 空。LFP 的 OCV 在 3.25–3.35 V 之间非常平，
 * 所以同样 15 个归一化点上，SOC 在低电压段上升更慢、高压段更陡。
 * 数值取自常见 LFP 电芯的静置 OCV（每 50 mV 一个观测点，插值到本网格）。 */
constexpr float kSocLiFePO4[kPoints] = {0.0f, 2.0f, 8.0f, 18.0f, 24.0f,
                                        32.0f, 40.0f, 50.0f, 68.0f, 76.0f,
                                        83.0f, 88.0f, 92.0f, 96.0f, 100.0f};

/* v1：只有端点与样本数（1.0.1 及以前写的）。
 * v2：多一个"充电端电压偏移" chg_off_mv（插电时的 IR + 极化）。 */
struct ModelBlobV1 {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    int32_t  full_mv;
    int32_t  empty_mv;
    uint32_t samples;
    uint32_t crc;
};

struct ModelBlob {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    int32_t  full_mv;
    int32_t  empty_mv;
    uint32_t samples;
    int32_t  chg_off_mv;
    uint32_t crc;
};

uint32_t CalcCrcRaw(const uint8_t* p, size_t n) {
    uint32_t sum = 0x811C9DC5u;
    for (size_t i = 0; i < n; ++i) {
        sum ^= p[i];
        sum *= 16777619u;
    }
    return sum;
}

uint32_t CalcCrc(const ModelBlob& b) {
    return CalcCrcRaw(reinterpret_cast<const uint8_t*>(&b), offsetof(ModelBlob, crc));
}

uint32_t CalcCrcV1(const ModelBlobV1& b) {
    return CalcCrcRaw(reinterpret_cast<const uint8_t*>(&b), offsetof(ModelBlobV1, crc));
}

int AbsDiff(int a, int b) { return a > b ? a - b : b - a; }

}  // namespace

BpnmdBatteryModel& BpnmdBatteryModel::GetInstance() {
    static BpnmdBatteryModel instance;
    return instance;
}

void BpnmdBatteryModel::Init() {
#ifdef CONFIG_BPNMD_BATTERY_CHEM_LFP
    const Chemistry want = kChemLiFePO4;
#else
    const Chemistry want = kChemLiIon;
#endif
    chem_ = want;
    full_mv_ = default_full_mv(want);
    empty_mv_ = default_empty_mv(want);

    Load();              /* 有效 blob 会把 chem_ 覆盖成上次记录值 */
    if (chem_ != want) {
        /* 化学体系是硬件属性：以编译配置为准。换了电池就重新编 LFP 版，
         * 这里端点回到该体系默认值并清掉学习标记，随后重新学习。 */
        chem_ = want;
        full_mv_ = default_full_mv(want);
        empty_mv_ = default_empty_mv(want);
        learned_full_ = learned_empty_ = false;
        percent_ = -1;
        samples_ = 0;
        dirty_ = true;
        Save();
        ESP_LOGW(TAG, "chemistry reset to compiled default (%d), endpoints %d/%d mV",
                 (int)want, full_mv_, empty_mv_);
    }
    nvs_ready_ = true;   /* nvs_flash_init 在 main() 里已做过 */
}

void BpnmdBatteryModel::SetChemistry(Chemistry chem) {
    if (chem == chem_) {
        return;
    }
    chem_ = chem;
    full_mv_ = default_full_mv(chem);
    empty_mv_ = default_empty_mv(chem);
    learned_full_ = learned_empty_ = false;
    percent_ = -1;
    samples_ = 0;
    dirty_ = true;
    full_candidate_ = 0;
    full_lock_ = false;
    Save();
    ESP_LOGW(TAG, "chemistry -> %d, endpoints reset to %d/%d mV",
             (int)chem, full_mv_, empty_mv_);
}

void BpnmdBatteryModel::Load() {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "no saved model, defaults full=%d empty=%d mV",
                 full_mv_, empty_mv_);
        return;
    }
    uint8_t raw[sizeof(ModelBlob)] = {0};
    size_t len = sizeof(raw);
    const esp_err_t err = nvs_get_blob(h, NVS_KEY, raw, &len);
    nvs_close(h);

    bool ok = false;
    if (err == ESP_OK && len == sizeof(ModelBlob)) {
        ModelBlob b{};
        memcpy(&b, raw, sizeof(b));
        if (b.magic == MODEL_MAGIC && b.version == 2 && b.crc == CalcCrc(b)) {
            full_mv_ = b.full_mv;
            empty_mv_ = b.empty_mv;
            samples_ = (int)b.samples;
            chg_off_mv_ = b.chg_off_mv;
            chem_ = (b.reserved <= (uint16_t)kChemLiFePO4)
                        ? (Chemistry)b.reserved
                        : kChemLiIon;
            ok = true;
            ESP_LOGI(TAG,
                     "loaded model v2: full=%d empty=%d samples=%d chem=%d chg_off=%dmV",
                     full_mv_, empty_mv_, samples_, (int)chem_, chg_off_mv_);
        }
    } else if (err == ESP_OK && len == sizeof(ModelBlobV1)) {
        ModelBlobV1 b{};
        memcpy(&b, raw, sizeof(b));
        if (b.magic == MODEL_MAGIC && b.version == 1 && b.crc == CalcCrcV1(b)) {
            full_mv_ = b.full_mv;
            empty_mv_ = b.empty_mv;
            samples_ = (int)b.samples;
            chg_off_mv_ = 0;   /* v1 没学过充电偏移，交给插电时重新学 */
            chem_ = (b.reserved <= (uint16_t)kChemLiFePO4)
                        ? (Chemistry)b.reserved
                        : kChemLiIon;
            ok = true;
            ESP_LOGI(TAG, "migrated model v1: full=%d empty=%d samples=%d chem=%d",
                     full_mv_, empty_mv_, samples_, (int)chem_);
        }
    }
    if (ok) {
        learned_full_ = true;
        learned_empty_ = true;
        saved_full_mv_ = full_mv_;
        saved_empty_mv_ = empty_mv_;
        dirty_ = true;   /* 下次 Save() 顺手升级成 v2 */
    } else {
        ESP_LOGW(TAG, "saved model invalid (err=%d len=%u), defaults full=%d empty=%d chem=%d",
                 (int)err, (unsigned)len, full_mv_, empty_mv_, (int)chem_);
    }
}

void BpnmdBatteryModel::Save() {
    ModelBlob b{};
    b.magic = MODEL_MAGIC;
    b.version = MODEL_VERSION;
    b.reserved = (uint16_t)chem_;
    b.full_mv = full_mv_;
    b.empty_mv = empty_mv_;
    b.samples = (uint32_t)samples_;
    b.chg_off_mv = chg_off_mv_;
    b.crc = CalcCrc(b);

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open failed (%d)", (int)err);
        return;
    }
    err = nvs_set_blob(h, NVS_KEY, &b, sizeof(b));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK) {
        dirty_ = false;
        saved_full_mv_ = full_mv_;
        saved_empty_mv_ = empty_mv_;
        ESP_LOGI(TAG, "model saved: full=%d empty=%d samples=%d",
                 full_mv_, empty_mv_, samples_);
    } else {
        ESP_LOGW(TAG, "model save failed (%d)", (int)err);
    }
}

float BpnmdBatteryModel::CurvePercentF(int mv) const {
    if (mv <= empty_mv_) return 0.0f;
    if (mv >= full_mv_) return 100.0f;
    const int span_mv = full_mv_ - empty_mv_;
    if (span_mv <= 0) return 0.0f;
    const float* soc = (chem_ == kChemLiFePO4) ? kSocLiFePO4 : kSocLiIon;
    const float x = (float)(mv - empty_mv_) / (float)span_mv;
    for (int i = 1; i < kPoints; ++i) {
        if (x <= kX[i]) {
            const float dx = kX[i] - kX[i - 1];
            const float t = dx > 1e-6f ? (x - kX[i - 1]) / dx : 0.0f;
            return soc[i - 1] + (soc[i] - soc[i - 1]) * t;
        }
    }
    return 100.0f;
}

int BpnmdBatteryModel::CurvePercent(int mv) const {
    return (int)(CurvePercentF(mv) + 0.5f);
}

/* 局部 dSOC/dV（%/mV）。LFP 平台段曲线很平，这里会得到很大的斜率，
 * 这是对的：同样 10 mV 在 LFP 上就是几十个百分点。 */
float BpnmdBatteryModel::LocalSlopePct(int mv) const {
    const float lo = CurvePercentF(mv - 4);
    const float hi = CurvePercentF(mv + 4);
    float s = (hi - lo) / 8.0f;
    if (s < 0.002f) {
        s = 0.002f;
    }
    return s;
}

void BpnmdBatteryModel::PushWindow(int mv, uint32_t ms) {
    win_mv_[win_head_] = (int16_t)mv;
    win_ms_[win_head_] = ms;
    win_head_ = (win_head_ + 1) % kWinN;
    if (win_n_ < kWinN) {
        ++win_n_;
    }
}

float BpnmdBatteryModel::window_rate_mv_min() const {
    /* 无效用 -999 当哨兵：CV 段电压本来就会微降（-0.3 mV/min 左右），
     * 真实的负速率必须被当作有效值，不能用 -1 混在一起。 */
    if (win_n_ < 2) {
        return kRateInvalid;
    }
    const int oldest = (win_head_ - win_n_ + kWinN) % kWinN;
    const int newest = (win_head_ - 1 + kWinN) % kWinN;
    const uint32_t dt_ms = win_ms_[newest] - win_ms_[oldest];
    const int dv = win_mv_[newest] - win_mv_[oldest];
    if (dt_ms < 240000) {   /* 至少 4 分钟窗口才有意义 */
        return kRateInvalid;
    }
    return (float)dv * 60000.0f / (float)dt_ms;
}

int BpnmdBatteryModel::Update(int mv, bool charging) {
    just_learned_ = false;
    if (mv <= 0) {
        return percent_ < 0 ? 0 : percent_;
    }

    const int64_t now_us = esp_timer_get_time();
    const int64_t dt_ms = last_us_ > 0 ? (now_us - last_us_) / 1000 : 0;
    last_us_ = now_us;

    /* 电压稳定度：相邻采样变化 <= 4 mV 认为近似静置/小电流 */
    if (last_mv_ > 0) {
        if (AbsDiff(mv, last_mv_) <= 4) {
            if (dt_ms > 0 && dt_ms < 120000) {
                stable_ms_ += (int)dt_ms;
            }
        } else {
            stable_ms_ = 0;
        }
    }
    last_mv_ = mv;

    /* 静置电压：不充电且已稳定 >= 2 分钟，记成"准 OCV"，作为插电前参考 */
    if (!charging && stable_ms_ >= 120000) {
        rest_mv_ = (rest_mv_ == 0) ? mv : (rest_mv_ * 7 + mv) / 8;
    }
    /* 插上充电器的瞬间：端电压 - 静置电压 = IR + 极化，学成充电偏移。
     * 以后充电中把端电压减去它再查 OCV 曲线，避免"一插电就 90%"。 */
    const bool chg_edge = (charging != last_charging_);
    if (charging && !last_charging_ && rest_mv_ > 0) {
        int off = mv - rest_mv_;
        if (off < 0) off = 0;
        if (off > 400) off = 400;
        const int before = chg_off_mv_;
        chg_off_mv_ = (chg_off_mv_ == 0) ? off : (chg_off_mv_ * 3 + off) / 4;
        if (AbsDiff(chg_off_mv_, before) >= 3) {
            dirty_ = true;
            ESP_LOGI(TAG, "charge offset learned: %d mV (this plug %d, rest %d)",
                     chg_off_mv_, off, rest_mv_);
        }
    }
    last_charging_ = charging;
    if (chg_edge) {
        /* 插拔瞬间端电压会跳一个偏移量，积分必须从这里重新锚定，
         * 否则会把这次跳变当成真实电量变化。 */
        soc_f_ = -1.0f;
        last_mv_eff_ = 0;
    }

    /* 充电中把端电压还原成近似 OCV 再查曲线；放电直接用端电压 */
    const int mv_eff = charging ? (mv - chg_off_mv_) : mv;

    /* ---- 1. 充满平台：充电中、接近满电区间、5 分钟窗口内电压几乎不动
     * （充电器进入 CV 段）-> 认定充满：SoC 锁 100%，并把满电端点学成实测
     * 平台电压。这是"充满显示不准"的根治办法：只依赖"充电电压不再上升"
     * 这个可观测事实，不依赖绝对电压标定（ADC/分压有偏差也能判对）。
     * 反过来，CC 段（电压还在涨）绝不提前学端点，避免把 4.0 V 当满电。 */
    PushWindow(mv_eff, (uint32_t)(now_us / 1000));
    const float rate5 = window_rate_mv_min();
    const int soc_ocv = CurvePercent(mv_eff);
    soc_ocv_ = soc_ocv;
    const int span_mv = full_mv_ - empty_mv_;

    const bool near_top = charging && mv_eff >= full_mv_ - 150;
    /* CV 段电压会停住、甚至随温度/涓流微降（实测 -0.4 mV/min），
     * 所以判据是"不再上升"，不是"速率 >= 0"；无效窗口(kRateInvalid)排除。 */
    const bool flat = (rate5 > -900.0f) && (rate5 < 0.5f);
    if (near_top && flat) {
        plateau_ms_ += (uint32_t)(dt_ms > 0 ? dt_ms : 0);
    } else {
        plateau_ms_ = 0;
    }
    plateau_ = charging && plateau_ms_ >= 300000;   /* 连续 5 分钟平台 */

    if (plateau_) {
        int target = mv_eff;
        const int f_lo = (chem_ == kChemLiFePO4) ? 3300 : 3600;
        const int f_hi = (chem_ == kChemLiFePO4) ? 3750 : 4300;
        if (target < f_lo) target = f_lo;
        if (target > f_hi) target = f_hi;
        if (!learned_full_ || AbsDiff(target, full_mv_) >= 5) {
            full_mv_ = target;
            learned_full_ = true;
            just_learned_ = true;
            dirty_ = true;
            ESP_LOGI(TAG, "full endpoint learned at charge plateau: %d mV", full_mv_);
        }
    } else {
        full_candidate_ = 0;
    }

    /* ---- 2. 放空端点学习 ----
     * 没充电、电压进入区间下 8%、且已静置 >= 60 s：
     * 负载纹波会把电压压得比 OCV 低，只有静置时才可信。 */
    const bool near_empty = (!charging) && span_mv > 0 &&
                            mv <= empty_mv_ + span_mv * 8 / 100 &&
                            stable_ms_ >= 60000;
    if (near_empty) {
        int target = (empty_mv_ * 4 + mv) / 5;
        const int e_lo = (chem_ == kChemLiFePO4) ? 2600 : 2900;
        const int e_hi = (chem_ == kChemLiFePO4) ? 3250 : 3550;
        if (target < e_lo) target = e_lo;
        if (target > e_hi) target = e_hi;
        if (!learned_empty_ || AbsDiff(target, empty_mv_) >= 5) {
            empty_mv_ = target;
            learned_empty_ = true;
            just_learned_ = true;
            dirty_ = true;
        }
    }

    /* ---- 3. 动态 SoC ----
     *   - 充满平台：直接 100%（见步骤 1）
     *   - 静置 >= 2 分钟：电压就是 OCV，锚定曲线值
     *   - 充电 / 放电过程中：按 ΔSOC = ΔV × dSOC/dV 逐步积分（这才是
     *     "用动态数据算电量"），再缓慢向 OCV 靠拢，避免长期积分漂移。 */
    if (plateau_) {
        soc_f_ = 100.0f;
    } else if (full_lock_) {
        soc_f_ = 100.0f;
    } else if (!charging && stable_ms_ >= 120000) {
        soc_f_ = (float)soc_ocv;
    } else if (soc_f_ < 0.0f) {
        soc_f_ = (float)soc_ocv;
    } else {
        const float slope = LocalSlopePct(mv_eff);
        if (last_mv_eff_ > 0) {
            soc_f_ += (float)(mv_eff - last_mv_eff_) * slope;
        }
        /* 向 OCV 缓慢靠拢：充电 2%/采样、放电 1%/采样（10 s 一次） */
        soc_f_ += ((float)soc_ocv - soc_f_) * (charging ? 0.02f : 0.01f);
    }
    last_mv_eff_ = mv_eff;
    if (soc_f_ < 0.0f) soc_f_ = 0.0f;
    if (soc_f_ > 100.0f) soc_f_ = 100.0f;
    int pct = (int)(soc_f_ + 0.5f);

    /* ---- 4. 满充锁（补电时不掉格） ----
     * 平台（CV 段）或接近满电端点都算充满；一拔充电器且电压明显回落才解除。 */
    if (plateau_ || (charging && mv_eff >= full_mv_ - 20)) {
        full_lock_ = true;
    } else if (!charging || mv_eff < full_mv_ - 60) {
        full_lock_ = false;
    }
    if (full_lock_) {
        soc_f_ = 100.0f;
        pct = 100;
    }

    /* ---- 5. 迟滞：小幅抖动保持原值，但最多保持 5 分钟 ----
     * 旧实现只看 stable_ms_ < 120 s：平台段电压每 10 s 只动 1-2 mV，
     * 迟滞一旦命中就一直命中，显示电量能在同一格卡十几分钟再突然跳 3 格。 */
    if (!full_lock_ && percent_ >= 0 && AbsDiff(pct, percent_) <= 2 &&
        hold_ms_ < 300000) {
        hold_ms_ += (int)dt_ms;
        pct = percent_;
    } else {
        hold_ms_ = 0;
    }
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    percent_ = pct;
    ++samples_;

    /* 参数变化 >= 5 mV 才写 flash，避免擦写寿命被耗尽 */
    if (dirty_ && (saved_full_mv_ == 0 ||
                   AbsDiff(full_mv_, saved_full_mv_) >= 5 ||
                   AbsDiff(empty_mv_, saved_empty_mv_) >= 5)) {
        Save();
    }
    return percent_;
}





