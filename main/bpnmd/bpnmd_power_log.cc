#include "bpnmd_power_log.h"

#include <cstring>

#include <esp_err.h>
#include <esp_log.h>
#include <nvs.h>
#include <nvs_flash.h>

#define TAG "BpnmdPowerLog"

namespace {

constexpr const char* kNvsNamespace = "bpwr";
constexpr const char* kNvsKey = "hist";

/* v2 格式：多出 screen / vol */
constexpr uint32_t kMagicV2 = 0x42505732u;   /* 'BPW2' */
/* v1 格式：老固件写的，只有 up_s/mv/pct/chg */
constexpr uint32_t kMagicV1 = 0x42505731u;   /* 'BPW1' */

struct RecV1 {
    uint32_t up_s;
    uint16_t mv;
    uint8_t pct;
    uint8_t chg;
};

struct BlobV2 {
    uint32_t magic;
    uint32_t head;
    uint32_t count;
    struct {
        uint32_t up_s;
        uint16_t mv;
        uint8_t pct;
        uint8_t chg;
        uint8_t screen;
        uint8_t vol;
    } recs[BpnmdPowerLog::kSlots];
};

struct BlobV1 {
    uint32_t magic;
    uint32_t head;
    uint32_t count;
    RecV1 recs[BpnmdPowerLog::kSlots];
};

/* 读 NVS 时先整块读进这个缓冲，再按 magic 解析，避免旧 blob 长度不符读花。 */
constexpr size_t kMaxBlobBytes = 512;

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
    static uint8_t raw[kMaxBlobBytes];
    size_t len = sizeof(raw);
    const esp_err_t err = nvs_get_blob(h, kNvsKey, raw, &len);
    nvs_close(h);
    if (err != ESP_OK || len < sizeof(uint32_t)) {
        return false;
    }

    uint32_t magic = 0;
    memcpy(&magic, raw, sizeof(magic));

    if (magic == kMagicV2 && len == sizeof(BlobV2)) {
        BlobV2 b{};
        memcpy(&b, raw, sizeof(b));
        if (b.count > (uint32_t)kSlots || b.head >= (uint32_t)kSlots) {
            return false;
        }
        head_ = (int)b.head;
        count_ = (int)b.count;
        for (int i = 0; i < kSlots; ++i) {
            recs_[i].up_s = b.recs[i].up_s;
            recs_[i].mv = b.recs[i].mv;
            recs_[i].pct = b.recs[i].pct;
            recs_[i].chg = b.recs[i].chg;
            recs_[i].screen = b.recs[i].screen ? 1 : 0;
            recs_[i].vol = b.recs[i].vol > 100 ? 100 : b.recs[i].vol;
        }
        return true;
    }

    if (magic == kMagicV1 && len == sizeof(BlobV1)) {
        /* v1 -> v2 迁移：老记录没有负载状态。这块板默认熄屏省电，
         * 历史里绝大多数样本是屏灭，按 screen=0 / vol=10 迁移最接近事实。 */
        BlobV1 b{};
        memcpy(&b, raw, sizeof(b));
        if (b.count > (uint32_t)kSlots || b.head >= (uint32_t)kSlots) {
            return false;
        }
        head_ = (int)b.head;
        count_ = (int)b.count;
        for (int i = 0; i < kSlots; ++i) {
            recs_[i].up_s = b.recs[i].up_s;
            recs_[i].mv = b.recs[i].mv;
            recs_[i].pct = b.recs[i].pct;
            recs_[i].chg = b.recs[i].chg;
            recs_[i].screen = 0;
            recs_[i].vol = 10;
        }
        ESP_LOGI(TAG, "migrated v1 history (%d records) to v2 layout", count_);
        return true;
    }

    ESP_LOGW(TAG, "history blob unknown (magic=0x%08x len=%u)", (unsigned)magic,
             (unsigned)len);
    return false;
}

void BpnmdPowerLog::Save() {
    if (!nvs_ok_) {
        return;
    }
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    BlobV2 b{};
    b.magic = kMagicV2;
    b.head = (uint32_t)head_;
    b.count = (uint32_t)count_;
    for (int i = 0; i < kSlots; ++i) {
        b.recs[i].up_s = recs_[i].up_s;
        b.recs[i].mv = recs_[i].mv;
        b.recs[i].pct = recs_[i].pct;
        b.recs[i].chg = recs_[i].chg;
        b.recs[i].screen = recs_[i].screen;
        b.recs[i].vol = recs_[i].vol;
    }
    /* 旧实现忽略 nvs_set_blob / nvs_commit 的返回值：NVS 满、擦写失败、
     * 掉电都会让放电历史静默丢失，而这块板拔电后串口就断，历史是唯一的
     * 现场证据。这里必须把失败打到串口（限流，避免每 5 分钟刷屏）。 */
    const esp_err_t set_err = nvs_set_blob(h, kNvsKey, &b, sizeof(b));
    const esp_err_t cerr = (set_err == ESP_OK) ? nvs_commit(h) : set_err;
    nvs_close(h);
    if (cerr != ESP_OK) {
        static int fail_count = 0;
        ++fail_count;
        if (fail_count <= 3 || (fail_count % 8) == 0) {
            ESP_LOGW(TAG, "history save failed (%s), %d record(s) not persisted",
                     esp_err_to_name(cerr), count_);
        }
    }
}
void BpnmdPowerLog::Add(int mv, int pct, bool charging, uint32_t uptime_s,
                        bool screen_on, int volume_percent) {
    if (mv <= 0) {
        return;
    }
    Rec& r = recs_[head_];
    r.up_s = uptime_s;
    r.mv = (uint16_t)(mv > 0xFFFF ? 0xFFFF : mv);
    r.pct = (uint8_t)(pct < 0 ? 0 : (pct > 100 ? 100 : pct));
    r.chg = charging ? 1 : 0;
    r.screen = screen_on ? 1 : 0;
    r.vol = (uint8_t)(volume_percent < 0 ? 0 : (volume_percent > 100 ? 100 : volume_percent));
    head_ = (head_ + 1) % kSlots;
    if (count_ < kSlots) {
        ++count_;
    }
    Save();
}

int BpnmdPowerLog::Snapshot(Sample* out, int max) const {
    if (out == nullptr || max <= 0 || count_ <= 0) {
        return 0;
    }
    /* 最早一条的槽位：count 满时是 head，否则是 0（与 Dump 一致） */
    const int start = (count_ == kSlots) ? head_ : 0;
    int k = 0;
    for (int i = 0; i < count_ && k < max; ++i) {
        const Rec& r = recs_[(start + i) % kSlots];
        out[k].up_s = r.up_s;
        out[k].mv = (int)r.mv;
        out[k].pct = (int)r.pct;
        out[k].charging = r.chg != 0;
        out[k].screen_on = r.screen != 0;
        out[k].vol = (int)r.vol;
        ++k;
    }
    return k;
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
        ESP_LOGI(TAG, "  t=%us v=%umV %u%% chg=%u scr=%u vol=%u",
                 (unsigned)r.up_s, (unsigned)r.mv, (unsigned)r.pct,
                 (unsigned)r.chg, (unsigned)r.screen, (unsigned)r.vol);
    }
}
