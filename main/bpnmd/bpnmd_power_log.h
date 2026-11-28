#ifndef BPNMD_POWER_LOG_H
#define BPNMD_POWER_LOG_H

#include <cstdint>

/**
 * BpnmdPowerLog — 电池充放电历史，落在 NVS 里的固定 32 条环形记录。
 *
 * 为什么需要它：这块板只有一个 USB 口，同时供电和串口。一拔充电器串口就断，
 * 放电过程没法在线采集。所以把"每 5 分钟一条"的电压/电量记到 NVS，
 * 插回 USB 或下次上电时打印出来，就能反推真实放电曲线。
 *
 * 存储安全：
 *   - 固定 32 条（每条 8 字节），总 blob 272 字节，永远不会长大
 *   - 环形覆盖，只保留最近的记录（旧的自动丢弃）
 *   - 5 分钟才写一次，NVS 擦写寿命完全够
 */
class BpnmdPowerLog {
public:
    static BpnmdPowerLog& GetInstance();

    /* 打开 NVS（失败则降级为内存环形缓冲，不影响播放） */
    void Begin();

    /* 记一条。5 分钟一次由调用方控制频率。 */
    void Add(int mv, int pct, bool charging, uint32_t uptime_s);

    /* 打印历史（最近最多 32 条，从旧到新）。上电或插回充电器时调用。 */
    void Dump();

    int count() const { return count_; }

    static constexpr int kSlots = 32;

private:
    BpnmdPowerLog() = default;

    struct Rec {
        uint32_t up_s;   /* 运行秒数 */
        uint16_t mv;     /* 电池电压 mV */
        uint8_t pct;     /* 电量百分比 */
        uint8_t chg;     /* 1 = 当时在充电 */
    };

    bool Load();
    void Save();

    Rec recs_[kSlots] = {};
    int head_ = 0;    /* 下一条写入槽位 */
    int count_ = 0;   /* 已存条数（<= kSlots） */
    bool nvs_ok_ = false;
    bool begun_ = false;
};

#endif  // BPNMD_POWER_LOG_H
