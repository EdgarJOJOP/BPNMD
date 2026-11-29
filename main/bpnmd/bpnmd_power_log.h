#ifndef BPNMD_POWER_LOG_H
#define BPNMD_POWER_LOG_H

#include <cstdint>

/**
 * BpnmdPowerLog — 电池充放电历史，落在 NVS 里的固定 32 条环形记录。
 *
 * 这块板只有一个 USB 口，同时供电和串口；一拔充电器串口就断，放电过程
 * 没法在线采集。所以把"每 5 分钟一条"的电压/电量/负载状态记到 NVS，
 * 插回 USB 或下次上电时打印出来。
 *
 * 这份历史有两个用途：
 *   1. 给人看：插回充电器时整段打印，能反推真实放电曲线；
 *   2. 给 BpnmdPower 学"电压桶下降速率表"——按负载档（屏开/屏灭）分开，
 *      不同电池、不同负载都能各自收敛，不依赖任何写死的电流常数。
 *
 * 兼容性（v1 -> v2）：
 *   v1 每条 8 字节（up_s, mv, pct, chg），blob magic 'BPW1'；
 *   v2 每条 12 字节，多出 screen / vol 两个字段，blob magic 'BPW2'。
 *   Load() 先看 magic 与长度，遇到 v1 会逐条迁移（screen 记 0、vol 记 10），
 *   老设备升级固件后历史不丢，也不会读花。
 */
class BpnmdPowerLog {
public:
    static BpnmdPowerLog& GetInstance();

    /* 打开 NVS（失败则降级为内存环形缓冲，不影响播放） */
    void Begin();

    /* 记一条。5 分钟一次由调用方控制频率。
     * screen_on / volume_percent 用于把样本归到正确的负载档。 */
    void Add(int mv, int pct, bool charging, uint32_t uptime_s,
             bool screen_on, int volume_percent);

    /* 打印历史（最近最多 32 条，从旧到新）。上电或插回充电器时调用。 */
    void Dump();

    int count() const { return count_; }

    /* 读出来的历史快照（旧 -> 新），供自校准用。返回条数。 */
    struct Sample {
        uint32_t up_s;
        int mv;
        int pct;
        bool charging;
        bool screen_on;
        int vol;
    };
    int Snapshot(Sample* out, int max) const;

    static constexpr int kSlots = 32;

private:
    BpnmdPowerLog() = default;

    struct Rec {
        uint32_t up_s;
        uint16_t mv;
        uint8_t pct;
        uint8_t chg;
        uint8_t screen;   /* 1 = 当时屏亮 */
        uint8_t vol;      /* 音量百分比 */
    };

    bool Load();
    void Save();

    Rec recs_[kSlots] = {};
    int head_ = 0;
    int count_ = 0;
    bool nvs_ok_ = false;
    bool begun_ = false;
};

#endif  // BPNMD_POWER_LOG_H
