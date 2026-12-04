#ifndef BPNMD_POWER_H
#define BPNMD_POWER_H

#include <cstddef>
#include <cstdint>

/**
 * BpnmdPower — 基于「电压桶下降速率表」的续航估算（v3）
 *
 * 为什么又重写一次：v2 虽然把固定 119 mA 换成了从历史学来的单标量 scale，
 * 但本质还是"一条 OCV 曲线 × 一个常数电流"，换一块电芯、换一个负载档
 * （屏亮/屏灭）又要重新拍一遍。v3 改成经验模型优先、物理模型兜底：
 *
 *   1. 把 3.2 V–4.32 V 按 20 mV 切成 56 个桶，按负载档（屏灭 / 屏亮）
 *      各维护一张「mV/min 下降速率」表。表里的值全部来自本机实测：
 *      每 5 分钟一条 NVS 历史，相邻两条的 (ΔmV, Δt) 就是一个样本。
 *   2. 预测时从当前电压逐桶积分到空电电压：
 *          minutes = Σ (桶宽 / 该桶速率)
 *      没有"容量""电流"这两个需要假设的量，只有"实测这个电压区间掉多快"。
 *   3. 某个桶还没学到（样本 < 2）时，用物理兜底：
 *          rate = (等效电流 / 容量) / (dSOC/dV)
 *      其中 dSOC/dV 取本机自学习电池模型的 OCV 曲线局部斜率，
 *      等效电流用分项模型（基线 + 功放 + 背光）除以兼容旧版的 scale。
 *      兜底值只会影响"还没走到过的电压区间"，随着放电数据积累被实测覆盖。
 *   4. 换锂电池不需要改代码：OCV 形状差异、容量差异、内阻差异
 *      （表现为同样负载下电压掉得更快）都会被桶表吸收；
 *      只有从未去过的深放电区间才暂时用兜底。
 *
 * 兼容性：
 *   - NVS 速率表是独立 key（bpwr/rate，magic 'BPR2' + CRC），
 *     读失败就清零走兜底，不会崩。
 *   - 旧版 bpwr/hist（magic 'BPW1'）在 BpnmdPowerLog 里逐条迁移到 v2 布局。
 *   - 旧版 bpwr/cal（单标量 scale）继续作为兜底模型的修正因子，不浪费历史学习。
 *
 * 报告一致性（v2 已建立，v3 保留）：
 *   BpnmdReport 是唯一真源，屏幕与语音共用同一个 minutes_left
 *   和同一个 FormatDuration，数字与单位逐字相同。
 */

struct BpnmdReport {
    int battery_percent;  /* 0..100 */
    int battery_mv;       /* 电池电压 mV；0 = 还没采到 */
    int volume_percent;   /* 0..100 */
    int current_ma;       /* 兜底模型的等效电流 mA（诊断用） */
    int minutes_left;     /* 预计可用分钟；<0 表示不估算（充电中 / 无数据） */
    int charge_minutes;   /* 充电中：预计还要多少分钟充满；<0 = 还没测出充电速率 */
    bool charging;
    bool full;
};

class BpnmdPower {
public:
    /* 兜底物理模型分项（mA）。只用于"还没学到的电压桶"的相对比例。 */
    static constexpr int kSystemBaseMa = 80;
    static constexpr int kAmpQuiescentMa = 8;
    static constexpr int kBacklightMa = 30;

    /*
     * 电池标称容量（mAh）。只影响两处：
     *   1) 完全没有实测数据的电压段的兜底速率（首次上电的深放电区间）；
     *   2) 由已学速率反推的"等效电流"（诊断 / 兜底优先级）。
     * 续航分钟数本身是 Σ(mV / mV每分)，不含容量项 —— 所以换 2000 mAh
     * 或 200 mAh 的电池，学过的电压段自动正确，没学过的段靠最近桶外推。
     *
     * 默认值来自 Kconfig（CONFIG_BPNMD_BATTERY_MAH），运行时可用
     * SetCapacityMah() 覆盖并写 NVS（bpwr/cap），不需要改代码重编。
     */
#ifdef CONFIG_BPNMD_BATTERY_MAH
    static constexpr int kCapacityDefaultMah = CONFIG_BPNMD_BATTERY_MAH;
#else
    static constexpr int kCapacityDefaultMah = 500;
#endif
    static constexpr int kCapacityMinMah = 100;
    static constexpr int kCapacityMaxMah = 20000;

    /* 电压桶速率表 */
    static constexpr int kBucketMv = 20;
    static constexpr int kBucketBaseMv = 3200;
    static constexpr int kBucketCount = 56;   /* 3200 .. 4319 mV */
    static constexpr int kLoadProfiles = 2;   /* 0 = 屏灭, 1 = 屏亮 */
    static constexpr int kMinBucketSamples = 2;

    /* 兜底模型的标定系数（兼容 v2 的 bpwr/cal） */
    static constexpr float kScaleMin = 0.4f;
    static constexpr float kScaleMax = 8.0f;
    /* 续航显示上限：超过 24 小时按 24 小时显示 */
    static constexpr int kMaxMinutes = 24 * 60;

    /* 兜底模型的等效电流（mA），不含速率表修正 */
    static int EstimateCurrentMa(int volume_percent, bool screen_on);

    /* 剩余可用分钟；参数为电压(mV)、电量(%)、音量、是否亮屏 */
    static int EstimateMinutesLeft(int battery_mv, int battery_percent,
                                   int volume_percent, bool screen_on);

    /* 唯一真源：一次采样组装完整报告，屏幕与语音都从这里取数 */
    static BpnmdReport BuildReport(int battery_mv, int battery_percent,
                                   int volume_percent, bool charging, bool full,
                                   bool screen_on);

    /* 渲染：两者共用 minutes_left，时长文本逐字一致 */
    static void FormatScreen(const BpnmdReport& r, char* out, size_t n);
    static void FormatSpeech(const BpnmdReport& r, char* out, size_t n);
    static void FormatDuration(int minutes, char* out, size_t n);

    /* 载入速率表 + 从历史补学一次 + 保存。app_main 里调用一次。 */
    static void Init();

    /* 在线喂样本：每 5 分钟写 NVS 历史时同时调用。
     * 同负载档、均未充电、Δt 120..900 s、电压确实下降，才计入学习。 */
    static void Observe(int mv, bool charging, bool screen_on,
                        int volume_percent, uint32_t uptime_s);

    /* 从 NVS 历史批量补学（启动时）。返回写入的样本数。 */
    static int LearnFromHistory();

    /* 诊断 / 自检 */
    static int learned_buckets(int load_profile);
    static float BucketRate(int mv, bool screen_on);
    /* 用最近的已学桶按 OCV 斜率比外推出来的速率；0 = 附近没有可用数据。
     * 与容量无关：rate ∝ dV/dSOC，同电流下换容量只改倍数、不改比例。 */
    static float NearestBucketRate(int mv, bool screen_on);
    static float DefaultRate(int mv, int volume_percent, bool screen_on);
    /* 从已学桶反推的等效电流（mA）：0 表示还没有可用的桶 */
    static float LearnedEquivMa(bool screen_on);
    /* 标称容量（mAh）：默认来自 Kconfig，可被 NVS 覆盖。
     * persist=false 只改运行时值（自检用，避免每次开机写 flash）。 */
    static int capacity_mah();
    static bool SetCapacityMah(int mah, bool persist = true);
    /* 用已学速率反推出来的容量（"模型 mAh"）：没有电流采样电阻，
     * 绝对 mAh 无法实测，这个值 = Σ(ΔmV/rate) × 模型电流，用于诊断/对照。 */
    static int capacity_est_mah();
    /* 充电速率（mV/min）：用插电期间的采样实测，<0.05 视为还没测出来。 */
    static float charge_rate_mv_per_min();
    /* 充电中预计还要多少分钟充满；<0 = 还没测出充电速率 */
    static int ChargeMinutesLeft(int mv);
    static float scale();
    static void SetScale(float s);
    static int scale_samples();
    static void ResetForTest();

    static void SetLastVoltageMv(int mv);
    static int last_voltage_mv();

    /* 自检用：整张速率表 + 在线样本环的快照/恢复。
     * 自检（E7/E11）会喂合成样本，不恢复的话这些假样本会混进真实学习结果、
     * 并在下一次 SaveRateTable 时被写进 NVS —— 自检不能污染生产数据。 */
    struct TableImage {
        float rate[kLoadProfiles][kBucketCount];
        uint16_t n[kLoadProfiles][kBucketCount];
        int new_samples;
        struct {
            int32_t mv;
            bool charging;
            bool screen;
            uint32_t up_s;
        } obs[3];
        int obs_count;
        int settle_pairs;
    };
    static void Snapshot(TableImage* out);
    static void Restore(const TableImage* in);
};

#endif  // BPNMD_POWER_H
