#include "bpnmd_power_log.h"

#include <cstring>

#include <esp_log.h>
#include <nvs.h>
#include <nvs_flash.h>

#define TAG "BpnmdPowerLog"

namespace {
constexpr const char* kNvsNamespace = "bpwr";
constexpr const char* kNvsKey = "hist";
constexpr uint32_t kMagic = 0x42505731u;   /* 'BPW1' */

struct Blob {
    uint32_t magic;
    uint32_t head;
    uint32_t count;
    struct {
        uint32_t up_s;
        uint16_t mv;
        uint8_t pct;
        uint8_t chg;
    } recs[BpnmdPowerLog::kSlots];
};
}  // namespace

BpnmdPowerLog& BpnmdPowerLog::GetInstance() {
    static BpnmdPowerLog instance;
    return instance;
}

void BpnmdPowerLog::Begin() {
    /* 幂等：Board 构造里的充电回调可能先触发一次 Dump，
     * 再被 app_main 显式 Begin，重复初始化会打两遍 "history: empty"。 */
    if (begun_) {
        return;
    }
    begun_ = true;

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs init failed (%s), history kept in RAM only", esp_err_to_name(err));
        nvs_ok_ = false;
        return;
    }
    /* nvs_flash_init 成功就代表可写；Load() 失败只说明还没有历史（首次上电），
     * 不能因此把 nvs_ok_ 置 false —— 否则 Save() 永远跳过，历史永远存不下来。 */
    nvs_ok_ = true;
    if (Load()) {
        ESP_LOGI(TAG, "history slots=%d, stored=%d", kSlots, count_);
    } else {
        count_ = 0;
        head_ = 0;
        ESP_LOGI(TAG, "history slots=%d, empty (first boot)", kSlots);
    }
}

bool BpnmdPowerLog::Load() {
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    Blob blob = {};
    size_t len = sizeof(blob);
    esp_err_t err = nvs_get_blob(h, kNvsKey, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(blob) || blob.magic != kMagic) {
        return false;
    }
    if (blob.count > (uint32_t)kSlots || blob.head >= (uint32_t)kSlots) {
        return false;
    }
    head_ = (int)blob.head;
    count_ = (int)blob.count;
    for (int i = 0; i < kSlots; ++i) {
        recs_[i].up_s = blob.recs[i].up_s;
        recs_[i].mv = blob.recs[i].mv;
        recs_[i].pct = blob.recs[i].pct;
        recs_[i].chg = blob.recs[i].chg;
    }
    return true;
}

void BpnmdPowerLog::Save() {
    if (!nvs_ok_) {
        return;
    }
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    Blob blob = {};
    blob.magic = kMagic;
    blob.head = (uint32_t)head_;
    blob.count = (uint32_t)count_;
    for (int i = 0; i < kSlots; ++i) {
        blob.recs[i].up_s = recs_[i].up_s;
        blob.recs[i].mv = recs_[i].mv;
        blob.recs[i].pct = recs_[i].pct;
        blob.recs[i].chg = recs_[i].chg;
    }
    nvs_set_blob(h, kNvsKey, &blob, sizeof(blob));
    nvs_commit(h);
    nvs_close(h);
}

void BpnmdPowerLog::Add(int mv, int pct, bool charging, uint32_t uptime_s) {
    if (mv <= 0) {
        return;
    }
    Rec& r = recs_[head_];
    r.up_s = uptime_s;
    r.mv = (uint16_t)(mv > 0xFFFF ? 0xFFFF : mv);
    r.pct = (uint8_t)(pct < 0 ? 0 : (pct > 100 ? 100 : pct));
    r.chg = charging ? 1 : 0;
    head_ = (head_ + 1) % kSlots;
    if (count_ < kSlots) {
        ++count_;
    }
    Save();
}

void BpnmdPowerLog::Dump() {
    if (count_ == 0) {
        ESP_LOGI(TAG, "history: empty");
        return;
    }
    ESP_LOGI(TAG, "history: %d record(s), oldest first", count_);
    /* 最早一条的槽位：count 满时是 head，否则是 0 */
    const int start = (count_ == kSlots) ? head_ : 0;
    for (int i = 0; i < count_; ++i) {
        const Rec& r = recs_[(start + i) % kSlots];
        ESP_LOGI(TAG, "  t=%us v=%umV %u%% chg=%u",
                 (unsigned)r.up_s, (unsigned)r.mv, (unsigned)r.pct, (unsigned)r.chg);
    }
}
