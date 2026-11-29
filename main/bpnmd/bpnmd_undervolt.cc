#include "bpnmd_undervolt.h"

#include <cstring>

#include <esp_attr.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <nvs.h>
#include <nvs_flash.h>

#include "esp_private/regi2c_ctrl.h"
#include "soc/regi2c_dig_reg.h"

#define TAG "BpnmdUndervolt"

/* IDF 在 esp_hw_support/port/esp32s3/rtc_init.c 里定义，80 MHz 档用它。
 * 这是 eFuse PVT 校准后的值（本机 26），不是写死的常量。 */
extern "C" {
extern uint32_t g_dig_dbias_pvt_non_240m;
extern uint32_t g_rtc_dbias_pvt_non_240m;
}

namespace {

constexpr const char* kNvsNamespace = "bpwr";
constexpr const char* kNvsKey = "uv";
constexpr uint32_t kBlobMagic = 0x55564F32u;   /* 'UVO2'（v1 -> v2：加 conf） */
constexpr uint32_t kRtcMagic = 0x55565254u;    /* 'UVRT' */

/* RTC 标记的状态：正在试 / 已提交待观察 */
constexpr uint32_t kStateTrial = 1;
constexpr uint32_t kStateCommitted = 2;

struct UvBlob {
    uint32_t magic;
    uint8_t enabled;
    int8_t best;      /* 当前生效偏移（<= 0） */
    int8_t fail;      /* 已知不可用的偏移（0 = 还没失败点） */
    int8_t conf;      /* best 档被"正常重启"确认过几次 */
    uint8_t trials;   /* 累计试验次数 */
};

/* 试验标记：RTC 域内存，软件复位/panic/看门狗都不清零；
 * 掉电会丢，所以掉电不会误判成"降压失败"。 */
RTC_NOINIT_ATTR static uint32_t g_rtc_magic;
RTC_NOINIT_ATTR static int32_t g_rtc_offset;
RTC_NOINIT_ATTR static uint32_t g_rtc_state;

int g_base_dig = 27;
int g_base_rtc = 27;
int g_best = 0;
int g_fail = 0;
int g_conf = 0;
int g_trial_count = 0;
bool g_enabled = true;
int g_applied = 0;

bool g_trial = false;
int g_trial_offset = 0;
uint32_t g_trial_start_ms = 0;
uint32_t g_boot_ms = 0;
uint32_t g_last_trial_ms = 0;
int g_check_stage = 0;
bool g_low_batt_guard = false;
bool g_crash_recovered = false;

/* 只有"异常复位"才算降压不稳；正常上电/软复位/深睡唤醒都不算。 */
bool IsCrashReset() {
    switch (esp_reset_reason()) {
        case ESP_RST_PANIC:
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:
            return true;
        default:
            return false;
    }
}

}  // namespace

bool BpnmdUndervolt::enabled() {
    return g_enabled;
}

int BpnmdUndervolt::base_dbias() {
    return g_base_dig;
}

int BpnmdUndervolt::applied_dbias() {
    return g_applied;
}

int BpnmdUndervolt::offset() {
    return g_best;
}

int BpnmdUndervolt::best_offset() {
    return g_best;
}

int BpnmdUndervolt::fail_offset() {
    return g_fail;
}

int BpnmdUndervolt::trial_count() {
    return g_trial_count;
}

int BpnmdUndervolt::confirmed() {
    return g_conf;
}

bool BpnmdUndervolt::crash_recovered() {
    return g_crash_recovered;
}

bool BpnmdUndervolt::trial_active() {
    return g_trial;
}

void BpnmdUndervolt::SetEnabled(bool on) {
    g_enabled = on;
    Save();
}

bool BpnmdUndervolt::low_battery_guard() {
    return g_low_batt_guard;
}

void BpnmdUndervolt::SetLowBatteryGuard(bool on) {
    if (on == g_low_batt_guard) {
        return;
    }
    g_low_batt_guard = on;
    if (on && g_trial) {
        /* 试验进行中被低电量打断：本次试验作废，回滚到已提交档位 */
        g_trial = false;
        g_rtc_magic = 0;
        ++g_trial_count;
        Save();
    }
    Apply(on ? 0 : g_best);
    ESP_LOGI(TAG, "low-battery guard %s (applied dbias %d, offset %d)",
             on ? "on" : "off", g_applied, on ? 0 : g_best);
}

void BpnmdUndervolt::Load() {
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    UvBlob b{};
    size_t len = sizeof(b);
    const esp_err_t err = nvs_get_blob(h, kNvsKey, &b, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(b) || b.magic != kBlobMagic) {
        return;
    }
    g_enabled = b.enabled != 0;
    g_best = b.best;
    g_fail = b.fail;
    g_conf = b.conf;
    g_trial_count = b.trials;
    /* 参数自检：越界值一律回默认，避免 NVS 被写坏后把电压拉到底 */
    if (g_best > 0) {
        g_best = 0;
    }
    if (g_best < -kMaxDrop) {
        g_best = -kMaxDrop;
    }
    if (g_fail > 0) {
        g_fail = 0;
    }
    if (g_conf < 0) {
        g_conf = 0;
    }
    if (g_trial_count < 0 || g_trial_count > kMaxTrialCount) {
        g_trial_count = kMaxTrialCount;
    }
}

void BpnmdUndervolt::Save() {
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    UvBlob b{};
    b.magic = kBlobMagic;
    b.enabled = g_enabled ? 1 : 0;
    b.best = (int8_t)g_best;
    b.fail = (int8_t)g_fail;
    b.conf = (int8_t)g_conf;
    b.trials = (uint8_t)g_trial_count;
    if (nvs_set_blob(h, kNvsKey, &b, sizeof(b)) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

void BpnmdUndervolt::Apply(int off) {
    int dig = g_base_dig + off;
    int rtc = g_base_rtc + off;
    if (dig < kDbiasFloor) {
        dig = kDbiasFloor;
    }
    if (rtc < kDbiasFloor) {
        rtc = kDbiasFloor;
    }
    REGI2C_WRITE_MASK(I2C_DIG_REG, I2C_DIG_REG_EXT_DIG_DREG, (uint32_t)dig);
    REGI2C_WRITE_MASK(I2C_DIG_REG, I2C_DIG_REG_EXT_RTC_DREG, (uint32_t)rtc);
    esp_rom_delay_us(40);   /* 与 IDF 切频时相同的稳定等待 */
    g_applied = dig;
}

bool BpnmdUndervolt::PsramPatternCheck() {
    /* 64 KB PSRAM 逐字节写读：数字域降压最先崩的往往是 PSRAM 时序。 */
    constexpr size_t kBytes = 64 * 1024;
    uint8_t* p = (uint8_t*)heap_caps_malloc(kBytes, MALLOC_CAP_SPIRAM);
    if (p == nullptr) {
        return true;   /* 分配不到就跳过，别把内存不足误判成电压不稳 */
    }
    bool ok = true;
    for (size_t i = 0; i < kBytes; ++i) {
        p[i] = (uint8_t)((i * 31u + 7u) & 0xFFu);
    }
    for (size_t i = 0; i < kBytes; ++i) {
        if (p[i] != (uint8_t)((i * 31u + 7u) & 0xFFu)) {
            ok = false;
            break;
        }
    }
    heap_caps_free(p);
    return ok;
}

BpnmdUndervolt::UvState BpnmdUndervolt::DecideOnBoot(UvState in, bool rtc_present,
                                                     int rtc_offset, uint32_t rtc_state,
                                                     bool crashed) {
    in.recovered = false;
    if (!rtc_present) {
        /* 没有标记：状态保持不变，但仍要走完下面的钳制与一致性修复 ——
         * 坏 NVS 可能给出 best == fail 这种矛盾状态，不能原样透传。 */
    } else if (rtc_state == kStateTrial) {
        /* 试验中崩了：这一档不可用，退回上一档 */
        in.fail = rtc_offset;
        in.best = rtc_offset + 1;
        if (in.best > 0) {
            in.best = 0;
        }
        in.recovered = true;
    } else if (rtc_state == kStateCommitted) {
        if (crashed && rtc_offset == in.best) {
            /* 提交后真实使用中崩了：同样判不可用并回退 */
            in.fail = rtc_offset;
            in.best = rtc_offset + 1;
            if (in.best > 0) {
                in.best = 0;
            }
            in.recovered = true;
        } else if (!crashed) {
            if (in.conf < 100) {
                ++in.conf;
            }
        }
    }
    /* 统一钳制，防止 NVS 被写坏或状态机被喂进异常值 */
    if (in.best > 0) {
        in.best = 0;
    }
    if (in.best < -kMaxDrop) {
        in.best = -kMaxDrop;
    }
    if (in.fail > 0) {
        in.fail = 0;
    }
    if (in.fail < -kMaxDrop) {
        in.fail = -kMaxDrop;
    }
    if (in.conf < 0) {
        in.conf = 0;
    }
    /*
     * 一致性修复：失败点必须严格低于当前档。
     * NVS 被写坏、或者状态被喂进互相矛盾的值（best == fail）时，
     * 丢掉失败点比"锁在一个不存在的档位"安全 —— best 是经过试验提交的，
     * 它本身能跑，不能因为一条坏记录把电压抬回基线。
     */
    if (in.fail != 0 && in.fail >= in.best) {
        in.fail = 0;
    }
    return in;
}

void BpnmdUndervolt::Init() {
    g_base_dig = (int)g_dig_dbias_pvt_non_240m;
    g_base_rtc = (int)g_rtc_dbias_pvt_non_240m;
    if (g_base_dig < kDbiasFloor || g_base_dig > 31) {
        g_base_dig = 27;
    }
    if (g_base_rtc < kDbiasFloor || g_base_rtc > 31) {
        g_base_rtc = 27;
    }

    Load();

    const bool crashed = IsCrashReset();

    /*
     * 上一轮留下的 RTC 标记有两种含义：
     *   TRIAL     —— 正在试的那一档还没提交就复位了；
     *   COMMITTED —— 该档已提交，等这次的复位原因来判定它到底稳不稳。
     *
     * 判定只用异常复位（panic / 看门狗）。正常上电、软复位、深睡唤醒都算"用过
     * 一段时间没崩"，给该档 +1 确认。这样即使提交之后在真实使用中崩了，
     * 下次启动也会把它判为不稳定并回退一档，而不是只认 60 秒压力窗口。
     *
     * 决策本身在 DecideOnBoot() 里，是纯函数，PC 侧可以穷举所有分支。
     */
    UvState st{g_best, g_fail, g_conf, false};
    const bool rtc_present = (g_rtc_magic == kRtcMagic);
    const UvState out =
        DecideOnBoot(st, rtc_present, (int)g_rtc_offset, g_rtc_state, crashed);
    g_best = out.best;
    g_fail = out.fail;
    g_conf = out.conf;
    g_crash_recovered = out.recovered;
    if (out.recovered) {
        if (g_trial_count < 255) {
            ++g_trial_count;
        }
        Save();
        ESP_LOGE(TAG, "offset %d judged unstable -> back off to %d", g_fail, g_best);
    } else if (rtc_present) {
        Save();
        ESP_LOGI(TAG, "offset %d confirmed (%d time(s))", g_best, g_conf);
    }
    g_rtc_magic = 0;
    g_rtc_state = 0;

    Apply(g_best);
    g_boot_ms = (uint32_t)(esp_timer_get_time() / 1000);
    g_last_trial_ms = 0;
    ESP_LOGI(TAG,
             "base dbias=%d/%d, offset=%d (applied %d), best=%d fail=%d conf=%d trials=%d",
             g_base_dig, g_base_rtc, g_best, g_applied, g_best, g_fail, g_conf,
             g_trial_count);
}

void BpnmdUndervolt::Tick() {
    const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);

    if (!g_trial) {
        if (!g_enabled || g_trial_count >= kMaxTrialCount) {
            return;
        }
        if (g_best <= -kMaxDrop) {
            return;   /* 已经降到允许的最低档 */
        }
        const int next = g_best - 1;
        /* g_fail 用 0 表示"还没有失败点"；只有它真的记了负数才拦截 */
        if (g_fail < 0 && next <= g_fail) {
            return;   /* 这一档已经证明不可用，锁在稳定档 */
        }
        if (g_base_dig + next < kDbiasFloor) {
            return;
        }
        if (now - g_boot_ms < kTrialDelayMs) {
            return;
        }
        /* 同一会话里每 kSessionTrialIntervalMs 降一档，
         * 而不是无限连锁：每档至少先用一段时间再继续。 */
        if (g_last_trial_ms != 0 &&
            now - g_last_trial_ms < kSessionTrialIntervalMs) {
            return;
        }

        g_trial_offset = next;
        g_rtc_offset = next;
        g_rtc_state = kStateTrial;
        g_rtc_magic = kRtcMagic;
        Apply(next);
        g_trial = true;
        g_trial_start_ms = now;
        g_last_trial_ms = now;
        g_check_stage = 0;
        ESP_LOGW(TAG, "trial: offset %d -> %d (dbias %d), %u ms window",
                 g_best, next, g_base_dig + next, (unsigned)kTrialWindowMs);
        return;
    }

    const uint32_t elapsed = now - g_trial_start_ms;

    /* 两个检查点：刚降下去 5 s 和满负荷走 20 s。
     * 任何一次 PSRAM 读错都立即回退，不等窗口结束。 */
    if (g_check_stage == 0 && elapsed >= 5000) {
        g_check_stage = 1;
        if (!PsramPatternCheck()) {
            ESP_LOGE(TAG, "psram pattern mismatch @5s, revert");
            g_fail = g_trial_offset;
            g_trial = false;
            g_rtc_magic = 0;
            g_rtc_state = 0;
            ++g_trial_count;
            Apply(g_best);
            Save();
            return;
        }
    }
    if (g_check_stage == 1 && elapsed >= 20000) {
        g_check_stage = 2;
        if (!PsramPatternCheck()) {
            ESP_LOGE(TAG, "psram pattern mismatch @20s, revert");
            g_fail = g_trial_offset;
            g_trial = false;
            g_rtc_magic = 0;
            g_rtc_state = 0;
            ++g_trial_count;
            Apply(g_best);
            Save();
            return;
        }
    }
    if (elapsed >= kTrialWindowMs) {
        g_best = g_trial_offset;
        g_trial = false;
        ++g_trial_count;
        /*
         * 提交但不清 RTC 标记：把它改成 COMMITTED，下次启动用复位原因来判定
         * 这一档在真实使用里稳不稳。这是"60 秒窗口"和"长期稳定性"之间缺的那一环。
         */
        g_rtc_offset = g_best;
        g_rtc_state = kStateCommitted;
        g_rtc_magic = kRtcMagic;
        Save();
        ESP_LOGI(TAG, "trial passed: offset=%d (dbias %d), kept; will confirm on next boot",
                 g_best, g_applied);
    }
}
