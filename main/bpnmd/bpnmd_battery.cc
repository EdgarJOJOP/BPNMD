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
#define MODEL_VERSION 1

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
constexpr float kSoc[kPoints] = {0.0f, 1.0f, 3.0f, 8.0f, 15.0f,
                                 25.0f, 35.0f, 50.0f, 65.0f, 72.0f,
                                 80.0f, 85.0f, 90.0f, 95.0f, 100.0f};

struct ModelBlob {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    int32_t  full_mv;
    int32_t  empty_mv;
    uint32_t samples;
    uint32_t crc;
};

uint32_t CalcCrc(const ModelBlob& b) {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&b);
    const size_t n = offsetof(ModelBlob, crc);
    uint32_t sum = 0x811C9DC5u;
    for (size_t i = 0; i < n; ++i) {
        sum ^= p[i];
        sum *= 16777619u;
    }
    return sum;
}

int AbsDiff(int a, int b) { return a > b ? a - b : b - a; }

}  // namespace

BpnmdBatteryModel& BpnmdBatteryModel::GetInstance() {
    static BpnmdBatteryModel instance;
    return instance;
}

void BpnmdBatteryModel::Init() {
    Load();
    nvs_ready_ = true;   /* nvs_flash_init 在 main() 里已做过 */
}

void BpnmdBatteryModel::Load() {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "no saved model, defaults full=%d empty=%d mV",
                 full_mv_, empty_mv_);
        return;
    }
    ModelBlob b{};
    size_t len = sizeof(b);
    const esp_err_t err = nvs_get_blob(h, NVS_KEY, &b, &len);
    nvs_close(h);
    if (err == ESP_OK && len == sizeof(b) && b.magic == MODEL_MAGIC &&
        b.version == MODEL_VERSION && b.crc == CalcCrc(b)) {
        full_mv_ = b.full_mv;
        empty_mv_ = b.empty_mv;
        samples_ = (int)b.samples;
        learned_full_ = true;
        learned_empty_ = true;
        saved_full_mv_ = full_mv_;
        saved_empty_mv_ = empty_mv_;
        ESP_LOGI(TAG, "loaded model: full=%d empty=%d samples=%d mV",
                 full_mv_, empty_mv_, samples_);
    } else {
        ESP_LOGW(TAG, "saved model invalid (err=%d), defaults full=%d empty=%d",
                 (int)err, full_mv_, empty_mv_);
    }
}

void BpnmdBatteryModel::Save() {
    ModelBlob b{};
    b.magic = MODEL_MAGIC;
    b.version = MODEL_VERSION;
    b.full_mv = full_mv_;
    b.empty_mv = empty_mv_;
    b.samples = (uint32_t)samples_;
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
    const float x = (float)(mv - empty_mv_) / (float)span_mv;
    for (int i = 1; i < kPoints; ++i) {
        if (x <= kX[i]) {
            const float dx = kX[i] - kX[i - 1];
            const float t = dx > 1e-6f ? (x - kX[i - 1]) / dx : 0.0f;
            return kSoc[i - 1] + (kSoc[i] - kSoc[i - 1]) * t;
        }
    }
    return 100.0f;
}

int BpnmdBatteryModel::CurvePercent(int mv) const {
    return (int)(CurvePercentF(mv) + 0.5f);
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

    /* ---- 1. 满充端点学习 ----
     * 充电中、电压进入区间上 15%、连续 30 次采样满足（10 s 周期约 5 分钟）
     * => 认定确实充满。用 EMA(0.2) 平滑充电 CV 阶段的纹波，钳在 4050..4250。 */
    const int span_mv = full_mv_ - empty_mv_;
    const bool near_full = charging && span_mv > 0 &&
                           mv >= empty_mv_ + span_mv * 85 / 100;
    if (near_full) {
        if (++full_candidate_ >= 30) {
            full_candidate_ = 0;
            int target = (full_mv_ * 4 + mv) / 5;
            if (target < 4050) target = 4050;
            if (target > 4250) target = 4250;
            if (!learned_full_ || AbsDiff(target, full_mv_) >= 5) {
                full_mv_ = target;
                learned_full_ = true;
                just_learned_ = true;
                dirty_ = true;
            }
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
        if (target < 3000) target = 3000;
        if (target > 3450) target = 3450;
        if (!learned_empty_ || AbsDiff(target, empty_mv_) >= 5) {
            empty_mv_ = target;
            learned_empty_ = true;
            just_learned_ = true;
            dirty_ = true;
        }
    }

    /* ---- 3. 百分比 + 静置 OCV 修正 ---- */
    int pct = CurvePercent(mv);

    /* 静置 >= 2 分钟后，电压就是 OCV，把显示慢慢拉向曲线值（互补滤波，
     * 每次只走 1/10），这样"自动校准"不会让数字突然跳。 */
    if (!charging && stable_ms_ >= 120000 && percent_ >= 0) {
        pct = (pct * 9 + percent_) / 10;
    }

    /* ---- 4. 满充锁（补电时不掉格） ----
     * 只在"正在充电"时锁 100%，一拔充电器立即解除。
     * 旧实现要求电压跌到 full-60 mV 才解锁：拔电后负载压降只有几十 mV，
     * 100% 会被钉住好几分钟，同一个电量在"刚拔电"和"一分钟后再看"
     * 会给出差很多的续航。 */
    if (charging && mv >= full_mv_ - 20) {
        full_lock_ = true;
    } else if (!charging || mv < full_mv_ - 60) {
        full_lock_ = false;
    }
    if (full_lock_) {
        pct = 100;
    }

    /* ---- 5. 迟滞：小幅抖动保持原值，但最多保持 5 分钟 ----
     * 旧实现只看 stable_ms_ < 120 s：平台段电压每 10 s 只动 1-2 mV，
     * 迟滞一旦命中就一直命中，显示电量能在同一格卡十几分钟再突然跳 3 格。 */
    if (percent_ >= 0 && AbsDiff(pct, percent_) <= 2 && hold_ms_ < 300000) {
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
