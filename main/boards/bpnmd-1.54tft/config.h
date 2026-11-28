#ifndef _BOARD_CONFIG_BPNMD_H_
#define _BOARD_CONFIG_BPNMD_H_

#include <driver/gpio.h>

/*
 * BPNMD 本地噪声播放器板级配置
 *
 * 引脚取自 xingzhi-cube-1.54tft-wifi（同一套硬件），
 * 与 main/boards/nologo/xingzhi-cube-1.54tft-wifi/config.h 保持一致。
 */

/* ---------------- 音频（I2S 直驱功放） ----------------
 * 输出采样率固定 24000 Hz：板上 I2S 数字功放在 4000/8000 Hz 直出实测无声，
 * 必须 >= 16000 Hz 才能工作。DSP 用更低的内部率生成源样本，再整数倍上采样。
 *
 * DSP 内部率用 4000 Hz（用户选择：优先省电，接受更闷的音色）：
 *   CPU 160 -> 80 MHz 时，8 kHz 的 DSP 需要 22.6 ms / 20 ms 预算（112.9%，实测过载），
 *   4 kHz 只要约 11.1 ms（55.7%），上采样自动变成 6 倍。
 *
 * 4000 Hz 下的滤波器代价（已实测，不是估算）：
 *   bpnmd_band() 的 Chamberlin SVF 用 f = 2*sin(pi*fc/fs) 调谐，阻尼 q = 1.414，
 *   稳定条件是 f*q < 1。800 Hz 低通在 fs=4000 时 f = 1.1756，f*q = 1.66 > 1，
 *   会数值发散并把输出压在 +0.95 直流上（这正是旧固件"完全无声"的根因）。
 *   bpnmd_dsp.c 里的 bpnmd_svf_f() 把 f 钳到 1/q = 0.707，等效低通截止从
 *   800 Hz 降到约 460 Hz —— 音色明显更闷，但稳定、不再输出直流。
 */
#define AUDIO_INPUT_SAMPLE_RATE  16000
#define AUDIO_OUTPUT_SAMPLE_RATE 24000

/* DSP 内部生成率：必须能整除 AUDIO_OUTPUT_SAMPLE_RATE，BPNMD_BLOCK_FRAMES
 * 要被上采样比整除。4000 -> 6 倍上采样；8000 -> 3 倍（需要 160 MHz）。 */
#define BPNMD_DSP_SR             4000

#define AUDIO_I2S_MIC_GPIO_WS    GPIO_NUM_4
#define AUDIO_I2S_MIC_GPIO_SCK   GPIO_NUM_5
#define AUDIO_I2S_MIC_GPIO_DIN   GPIO_NUM_6
#define AUDIO_I2S_SPK_GPIO_DOUT  GPIO_NUM_7
#define AUDIO_I2S_SPK_GPIO_BCLK  GPIO_NUM_15
#define AUDIO_I2S_SPK_GPIO_LRCK  GPIO_NUM_16

/* ---------------- 按钮 ---------------- */
#define BOOT_BUTTON_GPIO         GPIO_NUM_0      /* 短按=播报，长按3s=关机 */
#define VOLUME_UP_BUTTON_GPIO    GPIO_NUM_40
#define VOLUME_DOWN_BUTTON_GPIO  GPIO_NUM_39

/* ---------------- 电源（与 xingzhi-cube-1.54tft-wifi 一致） ---------------- */
#define POWER_CHARGING_DETECT_PIN GPIO_NUM_38   /* 充电检测输入 */
#define POWER_CONTROL_PIN         GPIO_NUM_21   /* 电源/功放保持脚：高=工作，低=断电 */

/* ---------------- 屏幕（ST7789，240x240，SPI） ---------------- */
#define DISPLAY_SDA              GPIO_NUM_10
#define DISPLAY_SCL              GPIO_NUM_9
#define DISPLAY_DC               GPIO_NUM_8
#define DISPLAY_CS               GPIO_NUM_14
#define DISPLAY_RES              GPIO_NUM_18

#define DISPLAY_WIDTH            240
#define DISPLAY_HEIGHT           240
#define DISPLAY_SWAP_XY          false
#define DISPLAY_MIRROR_X         false
#define DISPLAY_MIRROR_Y         false
#define BACKLIGHT_INVERT         false

#define DISPLAY_OFFSET_X         0
#define DISPLAY_OFFSET_Y         0
#define DISPLAY_BACKLIGHT_PIN    GPIO_NUM_13
#define DISPLAY_BACKLIGHT_OUTPUT_INVERT false

#endif  // _BOARD_CONFIG_BPNMD_H_
