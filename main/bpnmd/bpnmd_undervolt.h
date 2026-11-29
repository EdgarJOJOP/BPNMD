#ifndef BPNMD_UNDERVOLT_H
#define BPNMD_UNDERVOLT_H

#include <cstdint>

/**
 * BpnmdUndervolt — ESP32-S3 数字 LDO 电压偏移的自学习探索（undervolting）
 *
 * 硬件事实（来自 ESP-IDF 源码，不是推测）：
 *   ESP32-S3 的 CPU/数字域由片内 LDO 供电，输出电压由 REGI2C 寄存器
 *       I2C_DIG_REG(0x6D) / I2C_DIG_REG_EXT_DIG_DREG（5 位，0..31）
 *   决定；IDF 自己在切频时会改写它：
 *       components/esp_hw_support/port/esp32s3/rtc_clk.c
 *       "cpu_frequency < 240M: dbias = pvt-dig + 2; 240M: pvt-dig + 3"
 *   80 MHz 档用的是 `g_dig_dbias_pvt_non_240m`（本机实测 26，
 *   来自 eFuse PVT 校准，不是常量）。
 *
 * 关键限制：内部 LDO 电压**没有任何回读通道**，片上 ADC 也测不到。
 * 所以"准不准"只能靠稳定性来判：这就是本模块的全部依据。
 *
 * 自学习流程（逐档降到临界，再退回一档）：
 *   1. 启动后 60 s，把电压码值降 1 档（dbias-1），写 RTC 标记 = TRIAL；
 *   2. 60 s 压力窗口：5 s / 20 s 两次 64 KB PSRAM 逐字节校验；
 *      窗口通过 -> 提交 best，RTC 标记改成 COMMITTED；
 *   3. 下次启动看 `esp_reset_reason()`：
 *        - 异常复位（panic/看门狗）且标记指向刚提交的档 -> 该档不稳，
 *          fail=该档，best 回退一档，永久锁定；
 *        - 正常复位（上电/软复位/深睡）-> 该档 +1 次确认，继续往下试；
 *   4. 同一会话里每 30 分钟降一档（不是无限连锁降），每档至少跑一段真实负载；
 *   5. 最多降到 kMaxDrop 档，且 dbias 硬下限 kDbiasFloor。
 *
 * 这样设备会自己一档一档往下探，直到某一档在真实运行里崩掉，
 * 再自动退回上一档并锁死 —— 不需要任何人设定"该降几档"。
 *
 * 风险边界：
 *   - 不改 eFuse，掉电重启即恢复默认电压，不会永久砖；
 *   - bootloader 阶段始终用官方电压，即使应用层降过猛，串口重烧仍然可用；
 *   - 电压不足的典型表现（随机复位、PSRAM 读错、看门狗）都会被回滚吸收；
 *   - 低电量时（电池 < 3.55 V）临时回官方电压，恢复后回到已学偏移。
 */
class BpnmdUndervolt {
public:
    /* 自学习状态。抽成结构体 + 纯函数，是为了让"崩溃回退"这条最危险的
     * 分支能在 PC 上逐分支穷举（见 tools 里的验证脚本），而不是只能靠真机撞。 */
    struct UvState {
        int best;       /* 当前生效偏移（<= 0） */
        int fail;       /* 已知不可用偏移（0 = 还没有失败点） */
        int conf;       /* best 被正常复位确认的次数 */
        bool recovered; /* 本次是否因上一次崩溃而回退 */
    };

    /* 纯函数：给定上一轮状态 + RTC 标记 + 本次复位原因，算出本轮状态。
     * 不碰寄存器、不碰 NVS，可被任意穷举。 */
    static UvState DecideOnBoot(UvState in, bool rtc_present, int rtc_offset,
                                uint32_t rtc_state, bool crashed);

    /* 最多降几档（1 档约 20 mV 量级，具体幅度没有公开数值）。
     * 8 档 = 从 26 探到硬下限 18，这台机的实测余量比预期大。 */
    static constexpr int kMaxDrop = 8;
    /* dbias 硬下限：低于这个值连启动都可能不稳，绝不写 */
    static constexpr int kDbiasFloor = 18;
    /* 启动后多久开始第一次试验 / 试验窗口多长（毫秒） */
    static constexpr uint32_t kTrialDelayMs = 60000;
    static constexpr uint32_t kTrialWindowMs = 60000;
    /* 同一会话内两次降档的最小间隔：30 分钟 */
    static constexpr uint32_t kSessionTrialIntervalMs = 30u * 60u * 1000u;
    /* 试验次数上限，防止反复试探把设备拖进复位循环 */
    static constexpr int kMaxTrialCount = 12;

    /* 读 NVS、用上次复位原因判定上一档、应用已学偏移。app_main 早期调用一次。 */
    static void Init();

    /* 每 100 ms 调一次：推进试验窗口与压力检查。 */
    static void Tick();

    /* 低电量保护：电池电压低时内阻上升、压降更深，降压余量会被吃掉。
     * 一旦置位就临时回到官方基线电压；恢复后自动回到已学偏移。 */
    static void SetLowBatteryGuard(bool on);
    static bool low_battery_guard();

    static bool enabled();
    static void SetEnabled(bool on);
    static int base_dbias();     /* 80 MHz 档的官方基线（eFuse 校准值） */
    static int applied_dbias();  /* 当前实际写入值 */
    static int offset();         /* 当前生效偏移（<= 0） */
    static int best_offset();
    static int fail_offset();    /* 已知不可用的偏移（0 = 还没失败点） */
    static int confirmed();      /* best 档被正常复位确认过几次 */
    static int trial_count();
    static bool trial_active();
    static bool crash_recovered();  /* 本次启动是否因上一次崩溃而回退 */

private:
    static void Load();
    static void Save();
    static void Apply(int off);
    static bool PsramPatternCheck();
};

#endif  // BPNMD_UNDERVOLT_H
