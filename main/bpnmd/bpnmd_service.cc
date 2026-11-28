#include "bpnmd_service.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "audio_codec.h"
#include "bpnmd_tts.h"

/* 板级配置提供 BPNMD_DSP_SR（DSP 内部率下限）。service 本身是通用模块，
 * 这里显式依赖 bpnmd-1.54tft 的 config.h；若该文件缺失，退回安全默认值。 */
#include "../boards/bpnmd-1.54tft/config.h"
#ifndef BPNMD_DSP_SR
#define BPNMD_DSP_SR 8000
#endif

#define TAG "BpnmdService"

/* 一个输出块的帧数。必须能被上采样比整除（24000/8000 = 3）。 */
#define BPNMD_BLOCK_FRAMES 480
#define BPNMD_TASK_STACK   (8 * 1024)
/* 不绑核：绑 CPU1 且优先级过高会饿死 IDLE1，触发任务看门狗 */
#define BPNMD_TASK_CORE    tskNO_AFFINITY
#define BPNMD_TASK_PRIO    5
/* 每多少块打一条性能日志：3000 块 × 20 ms = 60 s。
 * 原来每 100 块（2 s）一条，10 分钟就 300 行，抓串口的一方很容易被撑爆。 */
#define BPNMD_LOG_BLOCKS   3000

BpnmdService& BpnmdService::GetInstance() {
    static BpnmdService instance;
    return instance;
}

int BpnmdService::volume_percent() const {
    int pct = (int)(master_volume_.load() * 100.0f + 0.5f);
    return pct < 0 ? 0 : (pct > 100 ? 100 : pct);
}

void BpnmdService::SetMasterVolume(float gain_0_1) {
    master_volume_.store(std::clamp(gain_0_1, 0.0f, 1.0f));
}

void BpnmdService::SetVolumePercent(int pct) {
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    master_volume_.store((float)pct / 100.0f);
}

bool BpnmdService::Start(AudioCodec* codec, int sample_rate, Display* display) {
    if (running_.load()) {
        return true;
    }
    if (codec == nullptr) {
        ESP_LOGE(TAG, "codec is null");
        return false;
    }

    codec_ = codec;
    display_ = display;
    sample_rate_ = sample_rate > 0 ? sample_rate : BPNMD_SR_DEFAULT;

    /* The I2S output rate is dictated by the amp (24000 Hz on this board; it is
     * silent at 8000 Hz or below). We only need 1-800 Hz of content, so the DSP
     * runs at a lower internal rate and the result is upsampled by an integer
     * factor. Pick the largest integer ratio r with:
     *   sample_rate_ % r == 0, BPNMD_BLOCK_FRAMES % r == 0,
     *   sample_rate_ / r >= BPNMD_DSP_SR        (filter stability floor)
     * For 24000 Hz output and BPNMD_DSP_SR = 8000 this yields r = 3 / 8000 Hz. */
    dsp_rate_ = sample_rate_ < BPNMD_DSP_SR ? sample_rate_ : BPNMD_DSP_SR;
    up_ratio_ = 1;
    for (int r = 1; r <= 16; ++r) {
        if (sample_rate_ % r != 0) continue;
        if (BPNMD_BLOCK_FRAMES % r != 0) continue;
        const int cand = sample_rate_ / r;
        if (cand < BPNMD_DSP_SR) break;
        up_ratio_ = r;
        dsp_rate_ = cand;
    }
    up_prev_ = 0.0f;

    if (bpnmd_init(&dsp_, dsp_rate_) != 0) {
        ESP_LOGE(TAG, "bpnmd_init failed (dl3 needs %u bytes)",
                 (unsigned)BPNMD_DL3_SIZE * sizeof(float));
        return false;
    }

    /* 音量只在这一层控制：AudioCodec::Write() 会再乘 (output_volume_/100)^2，
     * 默认 70 等于凭空 -6.2 dB。这里固定 100，把音量完全交给 master_volume_。 */
    const int prev_codec_volume = codec_->output_volume();
    codec_->SetOutputVolume(100);

    running_.store(true);
    BaseType_t ok = xTaskCreatePinnedToCore(
        &BpnmdService::TaskEntry, "bpnmd_audio", BPNMD_TASK_STACK, this,
        BPNMD_TASK_PRIO, nullptr, BPNMD_TASK_CORE);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "failed to create audio task");
        running_.store(false);
        bpnmd_free(&dsp_);
        return false;
    }

    const int dsp_frames = BPNMD_BLOCK_FRAMES * dsp_rate_ / sample_rate_;
    ESP_LOGI(TAG, "started, out_sr=%d, dsp_sr=%d, block=%d (dsp %d frames + %dx upsample)",
             sample_rate_, dsp_rate_, BPNMD_BLOCK_FRAMES, dsp_frames, up_ratio_);
    ESP_LOGI(TAG, "codec output_volume %d -> 100 (single volume stage)", prev_codec_volume);
    return true;
}

void BpnmdService::Stop() {
    running_.store(false);
    active_.store(false);
    vTaskDelay(pdMS_TO_TICKS(50));
    bpnmd_free(&dsp_);
}

void BpnmdService::SetActive(bool active) {
    if (active == active_.load()) {
        return;
    }
    active_.store(active);
    if (codec_ != nullptr) {
        codec_->EnableOutput(active);
    }
    ESP_LOGI(TAG, "active=%d", active);
}

void BpnmdService::TaskEntry(void* arg) {
    static_cast<BpnmdService*>(arg)->Run();
}

int BpnmdService::UpsampleBlock(const float* src, int n, int ratio, float vol,
                                float& prev, int16_t* out, float& peak, double& acc) {
    if (src == nullptr || out == nullptr || n <= 0 || ratio <= 0) {
        return 0;
    }
    /* I2S 是 I2S_SLOT_MODE_MONO：Write() 里每 1 个 int16 就发 1 个 int32 帧。
     * 所以这里每帧只写 1 个 int16 —— 写成「左右声道各一个」会让每个样本被发两次，
     * 等效 12000 Hz 播放、音调降一个八度（这是修复前块时长 40 ms 的根因）。 */
    int o = 0;
    for (int i = 0; i < n; ++i) {
        float cur = src[i] * vol;
        if (cur > 0.999f) cur = 0.999f;
        if (cur < -0.999f) cur = -0.999f;
        const float p = prev;

        for (int k = 1; k <= ratio; ++k) {
            const float t = (float)k / (float)ratio;   /* (0, 1] */
            float v = p + (cur - p) * t;
            if (v > 0.999f) v = 0.999f;
            if (v < -0.999f) v = -0.999f;
            const float av = v < 0.0f ? -v : v;
            if (av > peak) peak = av;
            acc += (double)v * v;
            out[o] = (int16_t)(v * 32767.0f);
            ++o;
        }
        prev = cur;
    }
    return o;
}

void BpnmdService::Run() {
    /* 放在静态区，避免 4KB 局部数组触发 -Werror=frame-larger-than */
    static std::vector<int16_t> pcm(BPNMD_BLOCK_FRAMES);
    static float fbuf[BPNMD_BLOCK_FRAMES];
    static float tts_buf_[BPNMD_BLOCK_FRAMES];
    static int64_t t_dsp = 0;
    static int64_t t_wall = 0;
    static int t_blocks = 0;

    while (running_.load()) {
        if (!active_.load()) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        const int64_t t0 = esp_timer_get_time();
        /* DSP 只按 dsp_rate_ 生成这么多源样本，正好对应一个输出块的时长 */
        const int dsp_frames = BPNMD_BLOCK_FRAMES * dsp_rate_ / sample_rate_;
        if (dsp_frames <= 0 || dsp_frames > BPNMD_BLOCK_FRAMES) {
            ESP_LOGE(TAG, "bad dsp_frames=%d (out_sr=%d dsp_sr=%d)", dsp_frames,
                     sample_rate_, dsp_rate_);
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        bpnmd_process(&dsp_, fbuf, dsp_frames);
        const int64_t t1 = esp_timer_get_time();

        const float vol = master_volume_.load();
        double acc = 0.0;
        float peak = 0.0f;
        /* Integer upsampling by `up_ratio_` (output rate / dsp rate).
         * Polyphase linear interpolation between the previous and current
         * source sample; up_prev_ carries across blocks so the boundary is
         * seamless. ratio == 1 degenerates to a plain copy.
         * 与 bpnmd_selftest 走同一个函数，验证覆盖的就是线上路径。 */
        const int ratio = up_ratio_ > 0 ? up_ratio_ : 1;
        const int out_frames = UpsampleBlock(fbuf, dsp_frames, ratio, vol,
                                             up_prev_, pcm.data(), peak, acc);
        level_.store(out_frames > 0 ? (float)std::sqrt(acc / out_frames) : 0.0f);

        /* 只把实际填充的帧交给 codec。
         *
         * I2S 配的是 I2S_SLOT_MODE_MONO，AudioCodec::Write() 每 1 个 int16 发 1 帧。
         * 旧实现给每个输出帧写了两次（当作左右声道），于是 480 帧的内容被当成
         * 960 帧发送出去：
         *   - 每个 24000 Hz 样本被 I2S 发两次，等效 12000 Hz 播放，音调降一个八度
         *   - 块时长 20 ms -> 40 ms（串口日志 100 块 = 4 s 就是证据）
         * 现在 1 帧 = 1 个 int16，块时长回到 20 ms。 */
        const size_t filled = (size_t)out_frames;
        if (codec_ != nullptr && filled > 0) {
            /* ---- 播报：噪声淡出 + 人声淡入 ----
             * 用户要求播报时先关掉屏蔽音、只播电量与续航。
             * 用约 10 ms 的交叉淡化避免硬切换的咔哒声：
             *   bg_gain_ 1 -> 0：噪声渐弱、人声渐强；播报结束再反着来。
             * 没有播报且已完全恢复（bg_gain_ == 1）时整段跳过，常规零开销。 */
            auto& tts = BpnmdTts::GetInstance();
            const bool tts_on = tts.IsPlaying();
            /* Pull 直接把 8 kHz 的播报缓冲插值到输出采样率（24 kHz），
             * 与 pcm 同域，混音时不需要再换采样率。 */
            tts.Pull(tts_buf_, out_frames, sample_rate_);
            const float target = tts_on ? 0.0f : 1.0f;
            if (tts_on || bg_gain_ != target) {
                const float step = 1.0f / (float)((out_frames > 16) ? (out_frames / 2) : 16);
                for (int i = 0; i < out_frames; ++i) {
                    if (bg_gain_ < target) {
                        bg_gain_ += step;
                        if (bg_gain_ > target) bg_gain_ = target;
                    } else if (bg_gain_ > target) {
                        bg_gain_ -= step;
                        if (bg_gain_ < target) bg_gain_ = target;
                    }
                    const float bg = (float)pcm[i] * (1.0f / 32767.0f) * bg_gain_;
                    const float tp = tts_buf_[i] * 0.95f * (1.0f - bg_gain_);
                    float v = bg + tp;
                    if (v > 0.999f) v = 0.999f;
                    if (v < -0.999f) v = -0.999f;
                    pcm[i] = (int16_t)(v * 32767.0f);
                }
            }
            pcm.resize(filled);
            codec_->OutputData(pcm);
            pcm.resize((size_t)BPNMD_BLOCK_FRAMES);
        }

        const int64_t t2 = esp_timer_get_time();
        t_dsp += (t1 - t0);
        t_wall += (t2 - t0);
        if (++t_blocks >= BPNMD_LOG_BLOCKS) {   /* 3000 × 20 ms = 60 s 一条，控制串口日志量 */
            const float sr = (float)sample_rate_;
            const float block_ms = (float)BPNMD_BLOCK_FRAMES * 1000.0f / sr;
            const float dsp_ms = t_dsp / (float)BPNMD_LOG_BLOCKS / 1000.0f;
            const float wall_ms = t_wall / (float)BPNMD_LOG_BLOCKS / 1000.0f;
            const float rms = level_.load();
            ESP_LOGI(TAG,
                     "dsp %.2f ms/block, wall %.2f ms/block (budget %.2f ms @ %dHz), "
                     "%.1f%% of realtime, frames=%d, rms %.1f dBFS, peak %.1f dBFS",
                     dsp_ms, wall_ms, block_ms, sample_rate_,
                     dsp_ms / block_ms * 100.0f, out_frames,
                     rms > 0.0f ? 20.0f * log10f(rms) : -120.0f,
                     peak > 0.0f ? 20.0f * log10f(peak) : -120.0f);
            t_dsp = 0;
            t_wall = 0;
            t_blocks = 0;
        }

        /* 让出一次 CPU：I2S 若因引脚未接功放而不阻塞，这里保证 IDLE 能喂狗 */
        vTaskDelay(1);
    }

    ESP_LOGI(TAG, "audio task stopped");
}
