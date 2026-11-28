#ifndef BPNMD_SELFTEST_H
#define BPNMD_SELFTEST_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 逐分支穷举自检（端到端验证用）。
 *
 * 覆盖分支：
 *   A. DSP 采样率：8000 / 12000 / 16000 / 24000 / 4000 / 48000 Hz
 *      —— 4000 是"曾经的默认值"，用来验证 SVF 稳定钳制确实生效。
 *   B. 上采样矩阵：源帧数 {80,160,480} × 比值 {1,2,3,4,6,8} × 音量 {0,10,25,50,75,100}
 *      —— 108 个组合，验证帧数、增益、限幅、左右一致。
 *   C. 跨块连续性：两块拼接处不能有阶跃。
 *   D. 非法入参：nullptr / n=0 / ratio=0 必须返回 0，不得越界。
 *
 * 返回失败项数（0 = 全部通过）。日志经 ESP_LOGI/ESP_LOGE 输出到串口。
 */
int bpnmd_selftest_run(void);

#ifdef __cplusplus
}
#endif

#endif  // BPNMD_SELFTEST_H
