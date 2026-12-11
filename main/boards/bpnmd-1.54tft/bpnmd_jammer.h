#ifndef BPNMD_JAMMER_H
#define BPNMD_JAMMER_H

#include <atomic>
#include <cstddef>
#include <cstdint>

/* 真机 RF 自检开关：默认关闭。打开后 board 构造时会自动
 * Start -> 600 ms -> Stop，串口打印 rf selftest 结果。 */
#ifndef BPNMD_JAMMER_RF_SELFTEST
#define BPNMD_JAMMER_RF_SELFTEST 0
#endif

/*
 * BPNMD 2.4 GHz 蓝牙射频阻塞测试开关（授权安全测试专用）
 * ============================================================
 *
 * 用途
 * ----
 * 在设备本机（ESP32-S3）上，用 Wi-Fi PHY 的 20 MHz 宽带信号在
 * 1 / 6 / 13 三个信道上快速轮换发射，对 50 cm 内的 BLE 链路做
 * “宽带阻塞式”压力测试：观察已配对设备在重连握手时是否丢包、
 * 卡顿或断开。
 *
 * 为什么是 1/6/13
 * ----------------
 * BLE 的 40 个信道占 2402..2480 MHz。Wi-Fi 20 MHz 信道：
 *   ch1  2402..2422 MHz（覆盖 BLE 37 = 2402）
 *   ch6  2427..2447 MHz（覆盖 BLE 38 = 2426 附近）
 *   ch13 2462..2482 MHz（覆盖 BLE 39 = 2480）
 * 三个信道轮换，比 BLE 单载波扫 40 个 2 MHz 信道宽得多，也快得多。
 *
 * 能力边界（必须如实理解）
 * ------------------------
 * 1) ESP32-S3 只有一套 2.4 GHz 射频，严格意义上不能“三个信道同时”
 *    发射；本实现是每个信道驻留 15 ms 后切下一个，三个信道一轮
 *    45 ms，再停 30 ms 进入间隔，然后重复。对 BLE 的连接事件来说，
 *    这近似“宽带同时压制”，但不是三套射频并行。
 * 2) 它不是协议层的连接间隔劫持，也不能保证一定断开已配对设备；
 *    测试结论只能写成“在该距离/该功率下是否观察到断连”。
 * 3) 发射功率被压低到 12 dB 衰减档（约 8 dBm 量级），只适合近距离、
 *    受控、授权的自测；不得用于干扰他人通信。使用前请确认当地法规。
 *
 * 开关方式
 * --------
 * 开机状态下 3 秒内连按两下 POWER（GPIO0）键：开/关切换，屏幕显示
 * “蓝牙干扰 开 / 关”，串口同步打印信道、衰减、驻留与间隔。
 *
 * 实现分层
 * --------
 * - bpnmd_jammer_logic：纯计算（三信道轮换、双击窗口、状态机、文案），
 *   不依赖 ESP-IDF，可被启动自检逐分支穷举。
 * - BpnmdJammer：ESP-IDF 侧，负责 RF 测试模式初始化、跳频任务与停止。
 */

namespace bpnmd_jammer_logic {

/* 三个宽带信道：1 / 6 / 13，覆盖 BLE 频段两端与中间。 */
constexpr int kSweepChannelCount = 3;
constexpr uint32_t kSweepChannels[kSweepChannelCount] = {1, 6, 13};

/* 每个信道发 1 个 1500 B PSDU（11b 1M，约 12 ms）；三个信道一轮约
 * 36 ms，然后停 15 ms 再重复。kDwellMs 只用于日志标称值。 */
constexpr uint32_t kDwellMs = 15;
constexpr uint32_t kGapMs = 15;

/* Wi-Fi TX 功率衰减，单位 0.25 dB；44 -> 11 dB backoff，约 9 dBm。 */
constexpr uint32_t kWifiBackoff = 44;

/* 11b 1M 长包：PSDU 1500 字节，连续发送（packet_num=0），占空比高。 */
constexpr uint32_t kWifiPacketBytes = 1500;

/* 3 秒内连按两下 POWER 才算双击（与产品需求一致）。 */
constexpr int64_t kDoubleClickWindowUs = 3LL * 1000 * 1000;

/* xorshift32：确定性、无锁、可用 esp_random() 播种；state 不能为 0。 */
inline uint32_t NextRandom(uint32_t& state) {
    uint32_t x = state;
    if (x == 0) {
        x = 0x9E3779B9u;   /* 兜底，避免全 0 状态卡死 */
    }
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    state = x;
    return x;
}

/* 每轮随机选一个起始信道，然后按 1 -> 6 -> 13 循环顺序发三个信道。
 * 返回 0..2，代表 kSweepChannels 的下标。 */
inline int StartIndex(uint32_t& state) {
    return static_cast<int>(NextRandom(state) % kSweepChannelCount);
}

inline uint32_t ChannelAt(int start, int step) {
    return kSweepChannels[(start + step) % kSweepChannelCount];
}

/* 双击判定：第二次按下不早于第一次，且间隔 <= 3 s。 */
inline bool IsDoubleClick(int64_t first_us, int64_t second_us) {
    if (second_us < first_us) {
        return false;
    }
    return (second_us - first_us) <= kDoubleClickWindowUs;
}

inline bool ChannelValid(uint32_t channel) {
    return channel >= 1 && channel <= 13;
}

inline bool BackoffValid(uint32_t backoff) {
    /* 0.25 dB/step，0 表示最大功率；上限取 63（约 15.75 dB）。 */
    return backoff <= 63;
}

/* 屏幕文案：只保留必要信息，避免 240 px 屏上换行。 */
inline const char* StatusText(bool running, bool failed) {
    if (failed) {
        return "蓝牙干扰 失败";
    }
    return running ? "蓝牙干扰 开" : "蓝牙干扰 关";
}

enum class State : uint8_t { kStopped = 0, kRunning, kFailed };
enum class Event : uint8_t { kStart = 0, kStop, kToggle };

/* 纯状态机：3 状态 × 3 事件 × 2 结果，全部由自检穷举。 */
inline State NextState(State state, Event event, bool ok) {
    switch (event) {
    case Event::kStop:
        return State::kStopped;
    case Event::kStart:
        if (state == State::kRunning) {
            return State::kRunning;   /* 重复启动幂等 */
        }
        return ok ? State::kRunning : State::kFailed;
    case Event::kToggle:
        if (state == State::kRunning) {
            return State::kStopped;
        }
        return ok ? State::kRunning : State::kFailed;
    }
    return state;
}

}  // namespace bpnmd_jammer_logic

class BpnmdJammer {
public:
    static BpnmdJammer& GetInstance();

    /* 开/关切换；返回切换后的状态（true = 正在发射）。 */
    bool Toggle();
    bool Start();
    void Stop();

    bool running() const;
    bool failed() const;
    uint32_t sweeps() const;
    int channel() const;

    /* 逐分支穷举自检：纯计算，不启动射频；返回失败项数。 */
    static int Selftest();

    /* 真机 RF 自检：Start -> 600 ms -> Stop，返回失败项数。
     * 只应在 BPNMD_JAMMER_RF_SELFTEST=1 时调用。 */
    static int RfSelftest();

private:
    BpnmdJammer() = default;
    ~BpnmdJammer() = default;
    BpnmdJammer(const BpnmdJammer&) = delete;
    BpnmdJammer& operator=(const BpnmdJammer&) = delete;

    static void TaskEntry(void* arg);
    void TaskLoop();

    bool StartLocked();
    void StopLocked();

    std::atomic<bool> run_requested_{false};
    std::atomic<bool> running_{false};
    std::atomic<bool> failed_{false};
    std::atomic<uint32_t> sweeps_{0};
    std::atomic<int> channel_{-1};

    void* done_sem_ = nullptr;
    void* lock_ = nullptr;
};

#endif  // BPNMD_JAMMER_H
