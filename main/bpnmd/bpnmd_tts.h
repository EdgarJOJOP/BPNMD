#ifndef BPNMD_TTS_H
#define BPNMD_TTS_H

#include <atomic>
#include <cstddef>
#include <cstdint>

#include <freertos/FreeRTOS.h>

/**
 * BpnmdTts — 中文语音播报（esp-tts 合成，先合成后播放）。
 *
 * 数据流：
 *   assets 分区里的 esp_tts_voice_data_xiaole.dat（2.9 MB，比 app 分区还大）
 *     -> 拷进 PSRAM -> esp_tts_voice_set_init() -> esp_tts_create()
 *     -> Speak("电量八十，大约还能用六小时") -> TTS 任务
 *     -> esp_tts_stream_play() 得到 16 kHz / 16 bit PCM
 *     -> 3 抽头 FIR（1-2-1）抗混叠 + 2:1 抽取 -> 8 kHz PCM
 *     -> 整段存进 PSRAM
 *     -> 音频任务 Pull() 实时线性插值到 DSP 率（4 kHz），与噪声交叉淡化
 *
 * 为什么合成缓冲用 8 kHz 而不是 DSP 的 4 kHz：
 *   4 kHz 只有 2 kHz 频带，中文的塞音/擦音（2–4 kHz）全部丢失，
 *   直接 4:1 抽取又没有抗混叠，听感是"连成一片、听不出字"。
 *   8 kHz（3.4 kHz 带宽，电话级）才够可懂，代价只是多 48 KB PSRAM。
 *
 * 为什么"先合成完再播"而不是流式：
 *   80 MHz 下 esp-tts 合成速度约为实时的 0.84 倍（1.76 s 合成 1.49 s 音频），
 *   流式会欠载、播报断续。先一次性合成到 PSRAM，播报时只做实时读取。
 *
 * 为什么数据放 PSRAM 副本：esp_tts_voice_set_init() 会按 header 解析并可能
 * 回写指针，直接传 flash 只读映射不安全；2.9 MB 内部 RAM 也放不下。
 */
class BpnmdTts {
public:
    static BpnmdTts& GetInstance();

    /* 初始化引擎、分配合成缓冲并起 TTS 任务。
     * dsp_rate 是播放侧采样率（= 24000 / 上采样比），仅用于报告与限幅。 */
    bool Init(int dsp_rate);
    bool ready() const { return tts_handle_ != nullptr; }

    /* 异步请求：把 UTF-8 文本拷进请求槽并唤醒 TTS 任务。
     * 正在合成或正在播报时返回 false（不排队，避免叠加）。 */
    bool Speak(const char* utf8);
    bool busy() const { return speaking_.load() || playing_.load(); }

    /* 是否正在输出人声。音频任务据此把背景噪声淡出。 */
    bool IsPlaying() const { return playing_.load(); }

    /* 音频任务每块调用：按 out_rate 取 frames 个样本（-1..1），无播报时填 0。
     * 内部把 8 kHz 缓冲线性插值到 out_rate（4 kHz 时是 2 倍上采样）。 */
    void Pull(float* out, int frames, int out_rate);

    int pcm_rate() const { return kPcmRate; }
    int dsp_rate() const { return dsp_rate_; }

private:
    BpnmdTts() = default;
    ~BpnmdTts() = default;
    BpnmdTts(const BpnmdTts&) = delete;
    BpnmdTts& operator=(const BpnmdTts&) = delete;

    static void TaskEntry(void* arg);
    void TaskLoop();

    /* 把一段 16 kHz int16 抗混叠抽取后追加到合成缓冲（输出 8 kHz） */
    void AppendResampled(const int16_t* src, int samples);

    static constexpr int kTextMax = 192;
    /* 合成缓冲的采样率：8 kHz 是中文可懂度的下限（电话级） */
    static constexpr int kPcmRate = 8000;
    /* 合成缓冲长度（秒）。
     * 实测"电量八十，大约还能用六小时三十八分钟"整句是 6.01 s 音频
     * （96221 个 16 kHz 样本），旧上限 6 s 正好把尾巴截掉。
     * 10 s = 80000 个 8 kHz 样本 = 160 KB PSRAM。 */
    static constexpr int kSynthSeconds = 10;

    void* tts_handle_ = nullptr;
    void* voice_ = nullptr;
    uint8_t* voice_buf_ = nullptr;
    size_t voice_size_ = 0;
    int dsp_rate_ = 4000;
    int src_rate_ = 16000;

    /* 合成缓冲：8 kHz 下的 int16，放 PSRAM */
    int16_t* synth_ = nullptr;
    uint32_t synth_cap_ = 0;
    std::atomic<uint32_t> synth_len_{0};
    std::atomic<bool> playing_{false};

    char pending_[kTextMax] = {};
    std::atomic<bool> request_{false};
    /* 忙时被拒的最新文本：空闲后补播。旧实现直接丢弃，
     * 用户连按时会听到更早那次播报，和屏幕上的新数字对不上。 */
    char retry_[kTextMax] = {};
    std::atomic<bool> retry_pending_{false};
    /* pending_/retry_ 跨任务读写（button 任务写、tts 任务读），
     * strncpy 不是原子的，不加锁可能念出半截文本或乱码。 */
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    std::atomic<bool> speaking_{false};
    std::atomic<bool> running_{false};

    /* 抽取状态：3 抽头 FIR 的两个历史样本 + 抽取相位累加器 */
    float rs_prev1_ = 0.0f;
    float rs_prev2_ = 0.0f;
    float rs_acc_ = 0.0f;

    /* 播放相位（以 8 kHz 样本为单位，浮点，支持任意输出率） */
    std::atomic<float> play_phase_{0.0f};
};

#endif  // BPNMD_TTS_H
