#include "bpnmd_jammer.h"

#include <atomic>
#include <cstring>

#include <esp_log.h>
#include <esp_random.h>
#include <esp_phy_cert_test.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <sdkconfig.h>

#define TAG "BpnmdJammer"

using bpnmd_jammer_logic::kSweepChannelCount;
using bpnmd_jammer_logic::kWifiBackoff;
using bpnmd_jammer_logic::kWifiPacketBytes;

/*
 * RF 测试模式说明
 * ----------------
 * esp_phy_cert_test.h 是 Espressif 官方的认证测试 API（IDF example:
 * examples/phy/cert_test）。esp_phy_wifi_tx() 在 RF 测试模式下发
 * 11b 1M 长包，占用约 20 MHz 带宽；不需要初始化 Wi-Fi 协议栈。
 *
 * 为什么不用 BLE 的 40 信道单载波：
 *   单载波只有 ~2 MHz 带宽，40 个信道轮一遍要 400 ms，对 BLE 连接
 *   事件命中率太低。1/6/13 三个 20 MHz 宽带信道轮换，一轮约 60 ms，
 *   对 50 cm 内的链路压制明显更强。
 *
 * 代价：进入 RF 测试模式后，正常 Wi-Fi/BT 协议栈不能同时工作。本板
 * （bpnmd-1.54tft）本来就不跑 Wi-Fi/BT，所以可以在播放噪声的同时做
 * 近距离阻塞测试；关闭开关时会退出测试模式。
 *
 * 注意：CONFIG_ESP_PHY_ENABLE_CERT_TEST=y 必须打开，否则链接不到
 * librftest.a / libbttestmode.a。该配置写在 board 的 config.json 与
 * sdkconfig 里。
 */

namespace {

constexpr uint32_t kTaskStack = 3072;
constexpr UBaseType_t kTaskPriority = 4;   /* 低于音频任务(5)，避免抢 I2S */

SemaphoreHandle_t AsSemaphore(void* p) {
    return static_cast<SemaphoreHandle_t>(p);
}

}  // namespace

BpnmdJammer& BpnmdJammer::GetInstance() {
    static BpnmdJammer instance;
    return instance;
}

bool BpnmdJammer::running() const {
    return running_.load();
}

bool BpnmdJammer::failed() const {
    return failed_.load();
}

uint32_t BpnmdJammer::sweeps() const {
    return sweeps_.load();
}

int BpnmdJammer::channel() const {
    return channel_.load();
}

bool BpnmdJammer::Start() {
    if (lock_ == nullptr) {
        lock_ = xSemaphoreCreateMutex();
    }
    if (lock_ == nullptr) {
        failed_.store(true);
        return false;
    }
    xSemaphoreTake(AsSemaphore(lock_), portMAX_DELAY);
    const bool ok = StartLocked();
    xSemaphoreGive(AsSemaphore(lock_));
    return ok;
}

void BpnmdJammer::Stop() {
    if (lock_ == nullptr) {
        return;
    }
    xSemaphoreTake(AsSemaphore(lock_), portMAX_DELAY);
    StopLocked();
    xSemaphoreGive(AsSemaphore(lock_));
}

bool BpnmdJammer::Toggle() {
    if (lock_ == nullptr) {
        lock_ = xSemaphoreCreateMutex();
    }
    if (lock_ == nullptr) {
        failed_.store(true);
        return false;
    }
    xSemaphoreTake(AsSemaphore(lock_), portMAX_DELAY);
    bool on = false;
    if (running_.load()) {
        StopLocked();
        on = false;
    } else {
        on = StartLocked();
    }
    xSemaphoreGive(AsSemaphore(lock_));
    return on;
}

bool BpnmdJammer::StartLocked() {
    if (running_.load()) {
        return true;   /* 幂等：重复开不重复建任务 */
    }

    if (done_sem_ == nullptr) {
        done_sem_ = xSemaphoreCreateBinary();
    }
    if (done_sem_ == nullptr) {
        ESP_LOGE(TAG, "cannot allocate done semaphore");
        failed_.store(true);
        return false;
    }
    /* 清掉上一轮残留的 give，避免 Stop 立刻误判任务已退出。 */
    xSemaphoreTake(AsSemaphore(done_sem_), 0);

    failed_.store(false);

#if CONFIG_SOC_WIFI_SUPPORTED
    /* 官方 example 的顺序：先开 Wi-Fi 电源域，再进 RF 测试模式。
     * 这里只用 PHY，不初始化 Wi-Fi 协议栈。 */
    esp_wifi_power_domain_on();
#endif
    esp_phy_rftest_config(1);
    esp_phy_rftest_init();

    run_requested_.store(true);
    running_.store(true);

    if (xTaskCreate(&BpnmdJammer::TaskEntry, "bpnmd_jam", kTaskStack, this,
                    kTaskPriority, nullptr) != pdPASS) {
        ESP_LOGE(TAG, "failed to create jammer task");
        run_requested_.store(false);
        running_.store(false);
        failed_.store(true);
        esp_phy_test_start_stop(0);
        esp_phy_rftest_config(0);
#if CONFIG_SOC_WIFI_SUPPORTED
        esp_wifi_power_domain_off();
#endif
        return false;
    }

    ESP_LOGI(TAG, "on: wifi 20MHz ch %u/%u/%u, dwell=%u ms, gap=%u ms, "
                  "backoff=%u (%.2f dB)",
             (unsigned)bpnmd_jammer_logic::kSweepChannels[0],
             (unsigned)bpnmd_jammer_logic::kSweepChannels[1],
             (unsigned)bpnmd_jammer_logic::kSweepChannels[2],
             (unsigned)bpnmd_jammer_logic::kDwellMs,
             (unsigned)bpnmd_jammer_logic::kGapMs,
             (unsigned)kWifiBackoff, (double)kWifiBackoff * 0.25);
    return true;
}

void BpnmdJammer::StopLocked() {
    if (!running_.load() && !run_requested_.load()) {
        return;
    }
    run_requested_.store(false);
    if (done_sem_ != nullptr) {
        if (xSemaphoreTake(AsSemaphore(done_sem_), pdMS_TO_TICKS(1500)) != pdTRUE) {
            /* 任务最坏只差一次 vTaskDelay(1)，1.5 s 足够；超时只告警，
             * 不再并发调用 RF API（那会和任务里的 wifi_tx 调用撞车）。 */
            ESP_LOGW(TAG, "stop timeout; RF cleanup may still be running");
        }
    }
    running_.store(false);
    ESP_LOGI(TAG, "off: sweeps=%u, last_ch=%d",
             (unsigned)sweeps_.load(), channel_.load());
}

void BpnmdJammer::TaskEntry(void* arg) {
    static_cast<BpnmdJammer*>(arg)->TaskLoop();
}

void BpnmdJammer::TaskLoop() {
    /* 种子混入 esp_timer：进入 RF 测试模式后 Wi-Fi/BT 已关闭，
     * esp_random() 的硬件熵源可能暂时退化；时间戳保证每次开机的
     * 起始信道不同（轮换顺序仍由 xorshift 演进）。 */
    uint32_t rng = esp_random() ^ static_cast<uint32_t>(esp_timer_get_time());
    if (rng == 0) {
        rng = 0x12345678u;
    }

    while (run_requested_.load()) {
        const int start = bpnmd_jammer_logic::StartIndex(rng);
        for (int i = 0; i < kSweepChannelCount && run_requested_.load(); ++i) {
            const uint32_t ch = bpnmd_jammer_logic::ChannelAt(start, i);
            channel_.store(static_cast<int>(ch));

            /* 官方 example 的顺序：先 test_start_stop(3)，再发 wifi_tx；
             * 切信道前 test_start_stop(0) 停止。 */
            esp_phy_test_start_stop(3);
            /* 只发 1 个 PSDU：11b 1M + 1500 B 约 12 ms，函数返回后再切
             * 下一个信道。不能用 packet_num=0（连续）——那会一直占着
             * 任务不返回，Stop 只能超时（实测 1.5 s 超时、sweeps=0）。 */
            esp_phy_wifi_tx(ch, PHY_RATE_1M, static_cast<int8_t>(kWifiBackoff),
                            kWifiPacketBytes, 0, 1);
            esp_phy_test_start_stop(0);
        }
        if (!run_requested_.load()) {
            break;
        }
        /* 三个信道一轮结束：停 kGapMs，再开始下一轮。 */
        vTaskDelay(pdMS_TO_TICKS(bpnmd_jammer_logic::kGapMs));
        sweeps_.fetch_add(1);
    }

    esp_phy_test_start_stop(0);
    esp_phy_rftest_config(0);
#if CONFIG_SOC_WIFI_SUPPORTED
    esp_wifi_power_domain_off();
#endif

    running_.store(false);
    if (done_sem_ != nullptr) {
        xSemaphoreGive(AsSemaphore(done_sem_));
    }
    vTaskDelete(nullptr);
}

int BpnmdJammer::Selftest() {
    using namespace bpnmd_jammer_logic;

    int checks = 0;
    int fails = 0;
    auto check = [&](bool ok, const char* what) {
        ++checks;
        if (!ok) {
            ++fails;
            ESP_LOGE(TAG, "selftest FAIL: %s", what);
        }
    };

    /* 1) 三信道常量：必须是 1/6/13，且频率范围覆盖 BLE 频段两端。 */
    check(kSweepChannelCount == 3, "must use exactly three channels");
    check(kSweepChannels[0] == 1 && kSweepChannels[1] == 6 && kSweepChannels[2] == 13,
          "channels must be 1/6/13");
    check(kDwellMs >= 5 && kDwellMs <= 50, "dwell must be 5..50 ms");
    check(kGapMs >= 10 && kGapMs <= 200, "gap must be 10..200 ms");
    check(kWifiBackoff <= 63, "backoff must be <= 63 (0.25 dB step)");
    check(kWifiPacketBytes >= 64 && kWifiPacketBytes <= 1500,
          "11b PSDU must be 64..1500 bytes");

    /* 2) 轮换覆盖：1024 个随机起点，三个 step 必须各命中 1/6/13 一次，
     *    且不重复。这是逐分支穷举，不是抽样。 */
    uint32_t st = 0x13572468u;
    for (int n = 0; n < 1024; ++n) {
        const int start = StartIndex(st);
        bool seen[3] = {};
        bool ok = true;
        for (int i = 0; i < kSweepChannelCount; ++i) {
            const uint32_t ch = ChannelAt(start, i);
            int idx = -1;
            for (int k = 0; k < kSweepChannelCount; ++k) {
                if (kSweepChannels[k] == ch) {
                    idx = k;
                    break;
                }
            }
            if (idx < 0 || seen[idx]) {
                ok = false;
                break;
            }
            seen[idx] = true;
        }
        check(ok, "rotation must cover 1/6/13 exactly once");
    }

    /* 3) 双击窗口：负时间、恰好 3 s、超过 1 µs、时间倒流全组合。 */
    const int64_t times[] = {-1, 0, 1, 2999999, 3000000, 3000001, 6000000};
    for (int64_t a : times) {
        for (int64_t b : times) {
            const bool expect = (b >= a) && ((b - a) <= kDoubleClickWindowUs);
            check(IsDoubleClick(a, b) == expect, "double-click window");
        }
    }

    /* 4) 信道 / 衰减边界。 */
    for (uint32_t ch = 0; ch <= 14; ++ch) {
        check(ChannelValid(ch) == (ch >= 1 && ch <= 13), "channel range");
    }
    check(BackoffValid(0) && BackoffValid(63) && !BackoffValid(64),
          "backoff range");

    /* 5) 状态机：3 状态 × 3 事件 × 2 结果 = 18 条分支全穷举。 */
    const State states[] = {State::kStopped, State::kRunning, State::kFailed};
    const Event events[] = {Event::kStart, Event::kStop, Event::kToggle};
    for (State s : states) {
        for (Event e : events) {
            for (int ok = 0; ok < 2; ++ok) {
                const State ns = NextState(s, e, ok != 0);
                bool good = true;
                if (e == Event::kStop && ns != State::kStopped) {
                    good = false;
                }
                if (s == State::kRunning && e == Event::kToggle &&
                    ns != State::kStopped) {
                    good = false;
                }
                if (ok == 0 && e != Event::kStop && s != State::kRunning &&
                    ns != State::kFailed) {
                    good = false;
                }
                check(good, "state machine invariants");
            }
        }
    }

    /* 6) 文案：三条分支都有内容且互不相同。 */
    const char* on = StatusText(true, false);
    const char* off = StatusText(false, false);
    const char* fail = StatusText(false, true);
    check(on != nullptr && off != nullptr && fail != nullptr, "status text non-null");
    check(strcmp(on, off) != 0 && strcmp(on, fail) != 0 && strcmp(off, fail) != 0,
          "status text distinct");

    ESP_LOGI(TAG, "selftest: %d checks, %d failed", checks, fails);
    return fails;
}

int BpnmdJammer::RfSelftest() {
    auto& jam = GetInstance();
    int fails = 0;

    if (!jam.Start()) {
        ESP_LOGE(TAG, "rf selftest: Start failed");
        return 1;
    }

    /* 600 ms 足够跑完至少 6 轮（3×15 ms 驻留 + 30 ms 间隔）。 */
    vTaskDelay(pdMS_TO_TICKS(600));

    const bool on = jam.running();
    const int ch = jam.channel();
    const uint32_t sweeps = jam.sweeps();
    jam.Stop();
    const bool off = !jam.running();

    if (!on) ++fails;
    if (sweeps == 0) ++fails;
    if (!bpnmd_jammer_logic::ChannelValid(static_cast<uint32_t>(ch))) ++fails;
    if (!off) ++fails;

    ESP_LOGI(TAG, "rf selftest: start=1 running=%d ch=%d sweeps=%u stopped=%d fails=%d",
             (int)on, ch, (unsigned)sweeps, (int)off, fails);
    return fails;
}
