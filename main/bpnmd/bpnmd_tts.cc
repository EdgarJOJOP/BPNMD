#include "bpnmd_tts.h"

#include <cmath>
#include <cstring>

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "assets.h"

#include "esp_tts.h"
#include "esp_tts_voice.h"
#include "esp_tts_voice_template.h"

#define TAG "BpnmdTts"

#define TTS_VOICE_FILE   "esp_tts_voice_data_xiaole.dat"
#define TTS_TASK_STACK   (12 * 1024)
#define TTS_TASK_PRIO    4
/* esp-tts 的语速档位：1 = 正常，2 = 明显偏快（实测听起来像快进）。
 * 之前用 2，再叠加 4 kHz 无抗混叠抽取，中文就完全听不出字了。 */
#define TTS_SPEED        1

BpnmdTts& BpnmdTts::GetInstance() {
    static BpnmdTts instance;
    return instance;
}

bool BpnmdTts::Init(int dsp_rate) {
    if (tts_handle_ != nullptr) {
        return true;
    }
    dsp_rate_ = dsp_rate > 0 ? dsp_rate : 4000;

    void* ptr = nullptr;
    size_t size = 0;
    auto& assets = Assets::GetInstance();
    if (!assets.GetAssetData(TTS_VOICE_FILE, ptr, size) || ptr == nullptr || size == 0) {
        ESP_LOGE(TAG, "voice data %s not found in assets partition", TTS_VOICE_FILE);
        return false;
    }

    /* copy the voice set into PSRAM: esp_tts_voice_set_init() parses the header
     * and needs writable memory, and 2.9 MB would never fit in internal RAM */
    voice_buf_ = (uint8_t*)heap_caps_malloc(size, MALLOC_CAP_SPIRAM);
    if (voice_buf_ == nullptr) {
        ESP_LOGE(TAG, "no PSRAM for voice data (%u bytes)", (unsigned)size);
        return false;
    }
    memcpy(voice_buf_, ptr, size);
    voice_size_ = size;

    voice_ = esp_tts_voice_set_init(&esp_tts_voice_template, voice_buf_);
    if (voice_ == nullptr) {
        ESP_LOGE(TAG, "esp_tts_voice_set_init failed (bad voice data?)");
        heap_caps_free(voice_buf_);
        voice_buf_ = nullptr;
        return false;
    }

    auto* v = (esp_tts_voice_t*)voice_;
    src_rate_ = v->sample_rate > 0 ? v->sample_rate : 16000;
    ESP_LOGI(TAG, "voice=%s fmt=%s src_sr=%d bit=%d sylls=%d, pcm_sr=%d",
             v->voice_name ? v->voice_name : "?",
             v->format ? v->format : "?",
             v->sample_rate, v->bit_width, v->syll_num, kPcmRate);

    /* 合成缓冲：8 kHz 下 6 s = 48000 样本 = 96 KB PSRAM */
    synth_cap_ = (uint32_t)kPcmRate * (uint32_t)kSynthSeconds;
    synth_ = (int16_t*)heap_caps_malloc((size_t)synth_cap_ * sizeof(int16_t),
                                        MALLOC_CAP_SPIRAM);
    if (synth_ == nullptr) {
        ESP_LOGE(TAG, "no PSRAM for synth buffer (%u samples)", (unsigned)synth_cap_);
        esp_tts_voice_set_free((esp_tts_voice_t*)voice_);
        voice_ = nullptr;
        heap_caps_free(voice_buf_);
        voice_buf_ = nullptr;
        return false;
    }
    synth_len_.store(0);
    play_phase_.store(0.0f);
    playing_.store(false);

    tts_handle_ = esp_tts_create((esp_tts_voice_t*)voice_);
    if (tts_handle_ == nullptr) {
        ESP_LOGE(TAG, "esp_tts_create failed");
        heap_caps_free(synth_);
        synth_ = nullptr;
        esp_tts_voice_set_free((esp_tts_voice_t*)voice_);
        voice_ = nullptr;
        heap_caps_free(voice_buf_);
        voice_buf_ = nullptr;
        return false;
    }

    rs_prev1_ = rs_prev2_ = 0.0f;
    rs_acc_ = 0.0f;
    running_.store(true);
    if (xTaskCreate(&BpnmdTts::TaskEntry, "bpnmd_tts", TTS_TASK_STACK, this,
                    TTS_TASK_PRIO, nullptr) != pdPASS) {
        ESP_LOGE(TAG, "failed to create TTS task");
        running_.store(false);
        esp_tts_destroy(tts_handle_);
        tts_handle_ = nullptr;
        return false;
    }

    ESP_LOGI(TAG, "ready (voice %d Hz -> %d Hz pcm -> %d Hz mix, speed=%d, %u samples)",
             src_rate_, kPcmRate, dsp_rate_, TTS_SPEED, (unsigned)synth_cap_);
    return true;
}

bool BpnmdTts::Speak(const char* utf8) {
    if (tts_handle_ == nullptr || utf8 == nullptr) {
        return false;
    }
    if (speaking_.load() || request_.load() || playing_.load()) {
        /* 忙时不丢弃，只把"最新一条"记下来，等当前这段播完再补播。
         * 旧实现直接 drop：三秒内连按两次触发播报时，如果上一段还在
         * 合成/播放，这一次会被丢掉，用户听到的是更早的数字。 */
        taskENTER_CRITICAL(&mux_);
        strncpy(retry_, utf8, kTextMax - 1);
        retry_[kTextMax - 1] = '\0';
        taskEXIT_CRITICAL(&mux_);
        retry_pending_.store(true);
        ESP_LOGW(TAG, "busy, queued latest prompt (will speak when idle)");
        return false;
    }
    taskENTER_CRITICAL(&mux_);
    strncpy(pending_, utf8, kTextMax - 1);
    pending_[kTextMax - 1] = '\0';
    taskEXIT_CRITICAL(&mux_);
    request_.store(true);
    return true;
}

void BpnmdTts::TaskEntry(void* arg) {
    static_cast<BpnmdTts*>(arg)->TaskLoop();
}

void BpnmdTts::TaskLoop() {
    while (running_.load()) {
        if (!request_.load()) {
            /* 忙时被拒的播报：空闲后补播"最新那一条"。
             * 只在 playing_/speaking_ 都为假时接管，避免打断正在播的。 */
            if (retry_pending_.load() && !playing_.load() && !speaking_.load()) {
                retry_pending_.store(false);
                taskENTER_CRITICAL(&mux_);
                strncpy(pending_, retry_, kTextMax - 1);
                pending_[kTextMax - 1] = '\0';
                taskEXIT_CRITICAL(&mux_);
                request_.store(true);
            } else {
                vTaskDelay(pdMS_TO_TICKS(50));
                continue;
            }
        }

        request_.store(false);
        speaking_.store(true);
        /* 先停掉上一段并让音频任务跑完当前块，再复用 synth_ 缓冲 */
        playing_.store(false);
        synth_len_.store(0);
        play_phase_.store(0.0f);
        vTaskDelay(pdMS_TO_TICKS(40));

        char text[kTextMax];
        taskENTER_CRITICAL(&mux_);
        strncpy(text, pending_, sizeof(text) - 1);
        text[sizeof(text) - 1] = '\0';
        taskEXIT_CRITICAL(&mux_);

        const int64_t t0 = esp_timer_get_time();
        if (esp_tts_parse_chinese(tts_handle_, text) != 1) {
            ESP_LOGE(TAG, "parse failed: %s", text);
            speaking_.store(false);
            continue;
        }

        rs_prev1_ = rs_prev2_ = 0.0f;
        rs_acc_ = 0.0f;
        int total_in = 0;
        while (running_.load() && synth_len_.load() < synth_cap_) {
            int len = 0;
            short* pcm = esp_tts_stream_play(tts_handle_, &len, TTS_SPEED);
            if (pcm == nullptr || len <= 0) {
                break;
            }
            total_in += len;
            AppendResampled((const int16_t*)pcm, len);
            /* 让出 CPU，避免长时间占用导致音频任务饿死 */
            vTaskDelay(1);
        }
        esp_tts_stream_reset(tts_handle_);

        const int64_t t1 = esp_timer_get_time();
        const uint32_t n = synth_len_.load();
        if (n > 0) {
            play_phase_.store(0.0f);
            playing_.store(true);
        }
        speaking_.store(false);
        ESP_LOGI(TAG,
                 "synth \"%s\": %d in @%d Hz -> %u out @%d Hz (%u ms audio), took %d ms, "
                 "heap int %u KB psram %u KB",
                 text, total_in, src_rate_, (unsigned)n, kPcmRate,
                 (unsigned)(n * 1000u / (unsigned)kPcmRate),
                 (int)((t1 - t0) / 1000),
                 (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
                 (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
    }
    ESP_LOGI(TAG, "task stopped");
}

void BpnmdTts::AppendResampled(const int16_t* src, int samples) {
    if (src == nullptr || samples <= 0 || src_rate_ <= 0 || synth_ == nullptr) {
        return;
    }

    /* 3 抽头 FIR（1-2-1）/4 做抗混叠，再 2:1 抽取到 8 kHz。
     * 之前是直接线性插值取点、没有任何低通，16 kHz 的 4–8 kHz 内容全部
     * 折叠进 0–4 kHz，中文塞音/擦音糊成一片 —— 这是"听不出字"的主因之一。 */
    uint32_t n = synth_len_.load(std::memory_order_relaxed);

    for (int i = 0; i < samples; ++i) {
        const float x = (float)src[i];
        const float y = (rs_prev2_ + 2.0f * rs_prev1_ + x) * 0.25f;
        rs_prev2_ = rs_prev1_;
        rs_prev1_ = x;

        rs_acc_ += (float)kPcmRate;
        if (rs_acc_ >= (float)src_rate_) {
            rs_acc_ -= (float)src_rate_;
            if (n < synth_cap_) {
                float v = y;
                if (v > 32767.0f) v = 32767.0f;
                if (v < -32768.0f) v = -32768.0f;
                synth_[n++] = (int16_t)v;
            }
        }
    }
    (void)n;
    synth_len_.store(n, std::memory_order_release);
}

void BpnmdTts::Pull(float* out, int frames, int out_rate) {
    if (out == nullptr || frames <= 0) {
        return;
    }
    int n = 0;
    if (playing_.load() && synth_ != nullptr && out_rate > 0) {
        const uint32_t len = synth_len_.load(std::memory_order_acquire);
        /* 长度保护：len < 2 时 (len - 1) 会无符号下溢成 0xFFFFFFFF，
         * 下面的插值就会越界读 synth_。 */
        if (len < 2) {
            playing_.store(false);
        } else {
            const float step = (float)kPcmRate / (float)out_rate;   /* 8000/24000 = 1/3 */
            const float last = (float)(len - 1);
            float phase = play_phase_.load(std::memory_order_relaxed);
            if (phase > last) {
                phase = last;
            }

            while (n < frames && phase < last) {
                const uint32_t i = (uint32_t)phase;
                const float frac = phase - (float)i;
                const float a = (float)synth_[i];
                const float b = (float)synth_[i + 1];
                out[n++] = (a + (b - a) * frac) * (1.0f / 32768.0f);
                phase += step;
            }

            play_phase_.store(phase, std::memory_order_release);
            if (phase >= last) {
                playing_.store(false);
                ESP_LOGI(TAG, "prompt finished (%u ms @%d Hz pcm)",
                         (unsigned)(len * 1000u / (unsigned)kPcmRate), kPcmRate);
            }
        }
    }
    for (; n < frames; ++n) {
        out[n] = 0.0f;
    }
}
