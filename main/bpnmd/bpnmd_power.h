#ifndef BPNMD_POWER_H
#define BPNMD_POWER_H

/**
 * BpnmdPower — 动态功耗/续航估算。
 *
 * 模型（已按 NVS 实测放电记录修正一次）：
 *   系统基线（80 MHz CPU + PSRAM + I2S + 系统任务 + LDO 损耗）  ~80 mA
 *   功放静态                                                    ~8 mA
 *   功放动态：8Ω/1W，Pout ≈ (vol^2) * 0.30 W，η≈0.85
 *   背光（仅亮屏时）                                           ~30 mA
 *   电池容量 500 mAh，锂电电压由 PowerManager 提供
 *
 * 基线取值依据（2026-11-28 实测，见 MIGRATION_PLAN §6.3.2）：
 *   拔电后 NVS 记录  t=0s 4163mV -> t=301s 4090mV -> t=601s 4043mV
 *   10 分钟压降 120 mV。前 5 分钟的 73 mV 含充电刚断开时的去极化虚高，
 *   后 5 分钟的 47 mV 更接近真实放电。按 500 mAh 锂电平台段反推，
 *   整机电流在 80~110 mA 量级，远高于原先按 160 MHz 估的 30 mA。
 *   这里取保守的 80 mA；若后续有 30 分钟以上连续放电数据，应再标定。
 *
 * 这份估算只用于界面上的"还能用多久"，不是电量计；
 * 真实剩余时间取决于电池老化与负载，实测偏差见 MIGRATION_PLAN §6.3。
 */
class BpnmdPower {
public:
    static constexpr int kSystemBaseMa = 80;
    static constexpr int kAmpQuiescentMa = 8;
    static constexpr int kBacklightMa = 30;
    static constexpr int kCapacityMah = 500;

    /* 估算当前总电流（mA） */
    static int EstimateCurrentMa(int volume_percent, bool screen_on);

    /* 剩余可用分钟；参数为电压(mV)、电量(%) */
    static int EstimateMinutesLeft(int battery_mv, int battery_percent,
                                   int volume_percent, bool screen_on);

    /* 最近一次读到的电池电压（mV）。Board 每次采样后写入，
     * 供 BpnmdPowerLog / 周期日志使用；0 表示还没采到。 */
    static void SetLastVoltageMv(int mv);
    static int last_voltage_mv();
};

#endif  // BPNMD_POWER_H
