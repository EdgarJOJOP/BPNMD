#ifndef BPNMD_BATTERY_H
#define BPNMD_BATTERY_H

#include <cstdint>

/**
 * BpnmdBatteryModel — 自学习锂电池电量模型
 *
 * 为什么需要它：固定"电压→百分比"表只在一种电芯上成立。换一块电池
 * （不同容量、不同正极体系、不同内阻）或换一台设备（不同分压比、
 * 不同负载电流）后，同一张表会系统性偏几格到十几格。
 *
 * 手机的做法是"库仑计 + 满放满充端点学习 + 静置 OCV 修正"。本板没有
 * 电流采样电阻，所以只做后两项：
 *
 *   1. 形状固定：锂电的 OCV-SOC 曲线形状由化学体系决定，跨电芯高度一致，
 *      用一张归一化表描述（x = 0 空 .. 1 满）。
 *   2. 端点自学习：把"确实充满"和"确实放空"时观测到的电压记下来，
 *      作为这张表的 x=1 与 x=0。换电池后只要完整充放一次，映射就自动重标定。
 *   3. 静置 OCV 修正：充电器拔掉、电压稳定（无负载纹波）时，电压最接近开路
 *      电压，用它和当前估计做互补滤波，慢慢把误差拉回来。
 *   4. 补电锁：满充后锁 100%，直到电压跌到 full-60 mV 才允许下降，
 *      避免"充着电 99/100 来回跳"。
 *
 * 学到的参数写 NVS（命名空间 bbat），跨重启、跨换电池都保留；参数变化
 * < 5 mV 不写 flash，避免擦写寿命被日志级更新耗光。
 */
class BpnmdBatteryModel {
public:
    /* 化学体系：决定 OCV 曲线形状、端点默认值与学习钳位范围。
     * 形状跨电芯基本一致，所以不需要标定每颗电芯，只要选对体系。 */
    enum Chemistry : uint8_t {
        kChemLiIon = 0,    /* LCO/NCM/LMO：4.20 V 满、3.30 V 空 */
        kChemLiFePO4 = 1,  /* LFP：3.65 V 满、2.90 V 空，3.2 V 附近是平台 */
    };

    static BpnmdBatteryModel& GetInstance();

    /* 从 NVS 载入学习结果；没有历史时按化学体系给默认端点。 */
    void Init();

    /* 切换化学体系：端点回到该体系的默认值、学习标记清零并写 NVS。
     * 换电池（LCO -> LFP 或反过来）时调用；同体系调用是空操作。 */
    void SetChemistry(Chemistry chem);
    Chemistry chemistry() const { return chem_; }

    static int default_full_mv(Chemistry c) {
        return c == kChemLiFePO4 ? 3650 : 4200;
    }
    static int default_empty_mv(Chemistry c) {
        return c == kChemLiFePO4 ? 2900 : 3300;
    }

    /* 喂一个采样，返回校准后的电量百分比 0..100。 */
    int Update(int mv, bool charging);

    /* 电压 -> 曲线百分比（纯查表，不含迟滞/满充锁）。
     * 续航自校准要用它算 ΔSOC，必须拿到"原始曲线值"而不是显示值。
     * F 版保留小数：平台段相邻两点的 SOC 差只有零点几个百分点，
     * 取整后再做差全是 0/1 的量化噪声，会把标定系数算偏一倍。 */
    float PercentForVoltageF(int mv) const { return CurvePercentF(mv); }
    int PercentForVoltage(int mv) const { return CurvePercent(mv); }

    int percent() const { return percent_; }
    int full_mv() const { return full_mv_; }
    int empty_mv() const { return empty_mv_; }
    int samples() const { return samples_; }
    /* 是否至少学到过一个端点（否则用的是默认区间） */
    bool learned_full() const { return learned_full_; }
    bool learned_empty() const { return learned_empty_; }
    /* 最近一次是否有参数更新（用于打日志） */
    bool just_learned() const { return just_learned_; }

    /* 充电时端电压相对静置 OCV 的偏移（IR + 极化，mV）。
     * 插上充电器的瞬间用"端电压 - 最近静置电压"学，充电中把端电压减去它
     * 再查曲线，避免一插电就跳到 90%+。 */
    int charge_offset_mv() const { return chg_off_mv_; }
    /* 充电是否已经进入"电压不再上升"的平台（CV 段）：这是 100% 的锚点。
     * 不依赖绝对电压标定，所以换电池/ADC 有偏差也能判对。 */
    bool plateau() const { return plateau_; }
    /* 是否判定已充满：充电平台（CV 段）或电压到了满电端点。
     * 屏幕"已充满"/IsFull() 必须都用这个，不能再各算一套阈值。 */
    bool full_detected() const { return full_lock_ || plateau_; }
    /* 5 分钟窗口速率（mV/min，正=上升，负=下降，0=完全静止）：
     * kRateInvalid(-999) = 样本不足或窗口太短。 */
    static constexpr float kRateInvalid = -999.0f;
    float window_rate_mv_min() const;
    /* 纯 OCV 查表得到的百分比（诊断对照，不含积分） */
    int soc_ocv() const { return soc_ocv_; }

private:
    BpnmdBatteryModel() = default;

    float CurvePercentF(int mv) const;
    int CurvePercent(int mv) const;
    /* 曲线在 mv 处的局部斜率 dSOC/dV（%/mV），用于 ΔV 积分 */
    float LocalSlopePct(int mv) const;
    void PushWindow(int mv, uint32_t ms);
    void Save();
    void Load();

    /* 学习区间（默认值随化学体系；学习后按实测端点替换） */
    int full_mv_ = 4200;
    int empty_mv_ = 3300;
    Chemistry chem_ = kChemLiIon;
    /* 充电端电压偏移（mV）与最近静置电压：用于充电中的百分比校正 */
    int chg_off_mv_ = 0;
    int rest_mv_ = 0;
    bool last_charging_ = false;

    /* 动态 SoC：静置锚定 OCV，充/放电中按 ΔV × dSOC/dV 积分。
     * soc_f_ = 当前滤波后的 SoC（%），soc_ocv_ = 纯查表值（诊断）。 */
    float soc_f_ = -1.0f;
    int soc_ocv_ = -1;
    int last_mv_eff_ = -1;

    /* 5 分钟窗口：约 10 s 一个采样，48 个 ≈ 8 分钟，用来判"充电平台"。 */
    static constexpr int kWinN = 48;
    int16_t win_mv_[kWinN] = {};
    uint32_t win_ms_[kWinN] = {};
    int win_head_ = 0;
    int win_n_ = 0;
    uint32_t plateau_ms_ = 0;
    bool plateau_ = false;

    int percent_ = -1;
    int samples_ = 0;
    bool learned_full_ = false;
    bool learned_empty_ = false;
    bool just_learned_ = false;

    /* 满充锁 */
    bool full_lock_ = false;

    /* 迟滞保持计时（ms）：超过 5 分钟必须放行，防止平台段长期卡格 */
    int hold_ms_ = 0;

    /* 静置判定：记录上一次采样用于算电压变化率 */
    int last_mv_ = 0;
    int stable_ms_ = 0;          /* 电压"几乎没变"累计时长 */
    int64_t last_us_ = 0;

    /* 满充候选计数（连续满足条件才认定充满） */
    int full_candidate_ = 0;

    bool nvs_ready_ = false;
    bool dirty_ = false;
    int saved_full_mv_ = 0;
    int saved_empty_mv_ = 0;
};

#endif  // BPNMD_BATTERY_H
