#include "bpnmd_power.h"

#include <algorithm>

namespace {
int g_last_voltage_mv = 0;
}  // namespace

void BpnmdPower::SetLastVoltageMv(int mv) {
    g_last_voltage_mv = mv;
}

int BpnmdPower::last_voltage_mv() {
    return g_last_voltage_mv;
}

int BpnmdPower::EstimateCurrentMa(int volume_percent, bool screen_on) {
    int v = std::clamp(volume_percent, 0, 100);

    /*
     * 功放动态：8Ω/1W 喇叭，音量 100% 时理论 1W。
     * 噪声信号 RMS 远低于满幅正弦，取 0.30 的等效系数。
     * I = Pout / (Vbat * η)，Vbat 取 3.8V 标称、η=0.85。
     */
    float pout_w = (v / 100.0f) * (v / 100.0f) * 1.0f * 0.30f;
    float amp_ma = pout_w / (3.8f * 0.85f) * 1000.0f;

    int total = kSystemBaseMa + kAmpQuiescentMa + (int)(amp_ma + 0.5f);
    if (screen_on) {
        total += kBacklightMa;
    }
    return total;
}

int BpnmdPower::EstimateMinutesLeft(int battery_mv, int battery_percent,
                                    int volume_percent, bool screen_on) {
    if (battery_percent <= 0 || battery_percent > 100) {
        return 0;
    }
    /* 调用方没有电压时（例如只拿到百分比的周期日志），用百分比反推名义电压。 */
    if (battery_mv <= 0) {
        battery_mv = 3300 + battery_percent * 9;   /* 3.30 V .. 4.20 V */
    }
    int current_ma = EstimateCurrentMa(volume_percent, screen_on);
    if (current_ma <= 0) {
        return 0;
    }

    /* 剩余容量按电压修正：3.8V 以上按线性，低于 3.5V 加速衰减 */
    float factor = 1.0f;
    if (battery_mv < 3500) {
        factor = 0.7f;
    } else if (battery_mv < 3700) {
        factor = 0.85f;
    }

    float remaining_mah =
        (float)kCapacityMah * (battery_percent / 100.0f) * factor;
    float hours = remaining_mah / (float)current_ma;
    return (int)(hours * 60.0f + 0.5f);
}
