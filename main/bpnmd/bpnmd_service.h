#ifndef BPNMD_SERVICE_H
#define BPNMD_SERVICE_H

#include <atomic>
#include <cstdint>
#include <vector>

#include "bpnmd_dsp.h"

class AudioCodec;
class Display;

/**
 * BpnmdService — 把 bpnmd_dsp 生成的 PCM 直接送到 AudioCodec 的喇叭出口。
 *
 * 与 xiaozhi 的语音链路互斥：激活时由本服务独占 codec 输出。
 *
 * 音量只有一层：BpnmdService::master_volume_（线性 0..1）。
 * codec 自身的 output_volume_ 在 Start() 里固定为 100，
 * 否则 AudioCodec::Write() 会再乘一次 (vol/100)^2，
 * 默认 70 就等于白白损失 6.2 dB（这是"音量开到 100 仍然很小"的原因之一）。
 */
class BpnmdService {
public:
    static BpnmdService& GetInstance();

    bool Start(AudioCodec* codec, int sample_rate, Display* display = nullptr);
    void Stop();

    void SetActive(bool active);
    bool active() const { return active_.load(); }

    void SetMasterVolume(float gain_0_1);
    float master_volume() const { return master_volume_.load(); }

    /* 0-100 便于 UI/按键使用 */
    int volume_percent() const;
    void SetVolumePercent(int pct);

    /* 参数访问（线程安全地读写 bpnmd_t 的公开字段，由调用方保证合理性） */
    bpnmd_t& dsp() { return dsp_; }

    /* 显示用：最近一块的 RMS 电平（0..1） */
    float level() const { return level_.load(); }

    /* 实际使用的工作点，供日志与自检打印 */
    int sample_rate() const { return sample_rate_; }
    int dsp_rate() const { return dsp_rate_; }
    int up_ratio() const { return up_ratio_; }

    /* 整数比上采样 + 软限幅，写入单声道 int16 缓冲（1 个 int16 = 1 个 I2S 帧）。
     * 返回实际写入的帧数（n * ratio）。
     * 出参 peak 为本块峰值绝对值，acc 为平方和（供电平/RMS 统计）。
     *
     * 抽成静态函数的目的：bpnmd_selftest 直接调用它，
     * 保证被验证的代码路径与实际播放完全一致。 */
    static int UpsampleBlock(const float* src, int n, int ratio, float vol,
                             float& prev, int16_t* out, float& peak, double& acc);

private:
    BpnmdService() = default;
    ~BpnmdService() = default;
    BpnmdService(const BpnmdService&) = delete;
    BpnmdService& operator=(const BpnmdService&) = delete;

    static void TaskEntry(void* arg);
    void Run();

    bpnmd_t dsp_{};
    AudioCodec* codec_ = nullptr;
    Display* display_ = nullptr;
    /* 输出采样率（送给 codec / I2S，功放的实际要求） */
    int sample_rate_ = BPNMD_SR_DEFAULT;
    /* DSP 内部生成率 = 输出率 / up_ratio_，必须 >= BPNMD_DSP_SR 才能保证
     * bpnmd_band() 的 SVF 稳定（见 boards/bpnmd-1.54tft/config.h 注释）。 */
    int dsp_rate_ = BPNMD_SR_DEFAULT;
    int up_ratio_ = 1;
    /* 上采样的块间状态（上一块最后一个源样本），保证跨块连续 */
    float up_prev_ = 0.0f;

    std::atomic<bool> running_{false};
    std::atomic<bool> active_{false};
    /* 上电默认音量 10%（用户要求：更安静、更省电） */
    std::atomic<float> master_volume_{0.10f};
    std::atomic<float> level_{0.0f};
    /* 背景噪声增益：播报时 1 -> 0，播报结束 0 -> 1（交叉淡化） */
    float bg_gain_ = 1.0f;
};

#endif  // BPNMD_SERVICE_H
