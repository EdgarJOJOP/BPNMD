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
 *   E. 电量报告（新增）：pct 0..100 × 音量 0..100 × 充电/满电 全组合，
 *      验证"屏幕文本"与"语音文本"里的时长字段逐字一致、边界文案正确、
 *      续航随 pct 与标定系数单调、且不超过 24 小时上限。
 *
 * 返回失败项数（0 = 全部通过）。日志经 ESP_LOGI/ESP_LOGE 输出到串口。
 */
int bpnmd_selftest_run(void);

/* E 组单独入口：只跑电量报告穷举（约 2 ms，纯计算），
 * 供 app_main 每次启动都跑一遍，作为"按键前算法正确"的现场证据。 */
int bpnmd_power_selftest_run(void);

#ifdef __cplusplus
}
#endif

#endif  // BPNMD_SELFTEST_H
