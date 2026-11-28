#include "board.h"
#include "../boards/bpnmd-1.54tft/config.h"
#include "bpnmd/bpnmd_battery.h"
#include "bpnmd/bpnmd_selftest.h"
#include "bpnmd/bpnmd_power.h"
#include "bpnmd/bpnmd_power_log.h"
#include "bpnmd/bpnmd_service.h"
#include "bpnmd/bpnmd_tts.h"
#include "bpnmd/bpnmd_ui.h"

#include "audio_codec.h"
#include "assets.h"
#include "backlight.h"
#include "bpnmd/bpnmd_power.h"
#include "display/display.h"
#include "lvgl_font.h"

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define TAG "BpnmdApp"

/* 默认关闭；做播报链路回归时临时改成 1。 */
#ifndef BPNMD_TTS_AUTOTEST
#define BPNMD_TTS_AUTOTEST 0
#endif

/* 5 分钟一次的电源摘要 + 写 NVS 历史，用于 §6.3.2 的放电/充电现场验证。
 *
 * 频率从 60 s 降到 300 s 的原因：这块板只有一个 USB 口，
 * 串口日志量越大抓取端的文件越容易涨；5 分钟一条足够反推放电斜率。
 * 实测的原始电压同时写进 BpnmdPowerLog 的 32 条环形记录（NVS, 272 字节），
 * 拔掉充电器时串口会断，插回后 Dump 就能回看这段放电曲线。 */
static void bpnmd_power_report() {
    auto& board = Board::GetInstance();
    auto& ui = BpnmdUi::GetInstance();
    auto& svc = BpnmdService::GetInstance();
    int level = 0;
    bool charging = false, discharging = false;
    if (!board.GetBatteryLevel(level, charging, discharging)) {
        return;
    }
    const int mv = BpnmdPower::last_voltage_mv();
    const int minutes = charging
                            ? -1
                            : BpnmdPower::EstimateMinutesLeft(mv, level, svc.volume_percent(),
                                                              ui.screen_on());
    ESP_LOGI(TAG, "pwr bat=%d%% %dmV chg=%d dis=%d vol=%d%% screen=%d est=%dmin "
                  "model=%d/%dmV L%d%d",
             level, mv, (int)charging, (int)discharging, svc.volume_percent(),
             (int)ui.screen_on(), minutes,
             BpnmdBatteryModel::GetInstance().full_mv(),
             BpnmdBatteryModel::GetInstance().empty_mv(),
             (int)BpnmdBatteryModel::GetInstance().learned_full(),
             (int)BpnmdBatteryModel::GetInstance().learned_empty());
    BpnmdPowerLog::GetInstance().Add(mv, level, charging,
                                     (uint32_t)(esp_timer_get_time() / 1000000));
}

/* 周期性把 DSP 电平刷到 LVGL 振幅条（只在亮屏时刷，省电） */
static void bpnmd_ui_tick(void*) {
    static int tick = 0;
    auto& ui = BpnmdUi::GetInstance();
    if (ui.screen_on()) {
        ui.SetLevel(BpnmdService::GetInstance().level());
    }
    if (++tick >= 3000) {   /* 3000 * 100 ms = 300 s（5 分钟） */
        tick = 0;
        bpnmd_power_report();
    }
}

/*
 * BPNMD 独立启动入口：
 *  - 不走 Application / WiFi / 语音链路
 *  - Board 构造已完成显示/按钮/codec 初始化
 *  - 背光默认关闭（省电），按 BOOT 亮屏 5 秒
 *  - 上电即播放
 */
extern "C" void bpnmd_app_main() {
    ESP_LOGI(TAG, "BPNMD local player booting...");

    /* 先把 NVS 充放电历史读出来。Board 构造里会注册充电回调，
     * 插着 USB 时那条回调会立刻触发并 Dump —— 若那时 Load 还没跑完，
     * 就会先打出 "history: empty"，把真实的放电记录挡在后面。
     * （原代码写在 codec 初始化附近，所以每次启动第一行都是 empty。） */
    BpnmdPowerLog::GetInstance().Begin();

    /* 逐分支穷举自检：DSP 采样率 × 上采样矩阵 × 跨块连续性 × 非法入参。
     * 默认关闭 —— 它要在启动时跑约 4 秒（启动延迟 + 无谓功耗）。
     * 需要重新验证时用 -DBPNMD_RUN_SELFTEST=1 构建。 */
#ifndef BPNMD_RUN_SELFTEST
#define BPNMD_RUN_SELFTEST 0
#endif
#if BPNMD_RUN_SELFTEST
    /* 自学习电量模型：先载入 NVS 里学到的端点，再开始采样。
     * 换电池/换设备后不需要改代码，充放一次就会重标定。 */
#endif

    /* 自学习电量模型：无条件载入 NVS 里学到的端点（与自检开关无关）。
     * 换电池/换设备后不需要改代码，完整充放一次就会重标定。 */
    BpnmdBatteryModel::GetInstance().Init();

#if BPNMD_RUN_SELFTEST
    const int selftest_failures = bpnmd_selftest_run();
    if (selftest_failures != 0) {
        ESP_LOGE(TAG, "selftest reported %d failure(s): audio chain NOT verified",
                 selftest_failures);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
#else
    (void)0;
#endif

    auto& board = Board::GetInstance();
    auto codec = board.GetAudioCodec();
    if (codec == nullptr) {
        ESP_LOGE(TAG, "no audio codec");
        return;
    }
    ESP_LOGI(TAG, "codec: in_sr=%d out_sr=%d out_vol=%d",
             codec->input_sample_rate(), codec->output_sample_rate(),
             codec->output_volume());

    /* 背光先关掉，避免上电常亮耗电 */
    auto backlight = board.GetBacklight();
    if (backlight != nullptr) {
        backlight->SetBrightness(0);
    }

    /* 屏可能没插：这里用编译开关 CONFIG_BPNMD_HAS_DISPLAY 控制 */
#ifdef CONFIG_BPNMD_HAS_DISPLAY
    const bool has_display = true;
#else
    const bool has_display = false;
#endif

    auto& ui = BpnmdUi::GetInstance();

    /* 1) 先用内置字体把界面建起来，保证 UI 一定存在。 */
    ui.Init(board.GetDisplay(), backlight, has_display);
    ui.SetScreenTimeoutMs(3000);   /* 3 s 自动熄屏（省背光电流） */

    /* 2) 再从 assets 分区挂 CJK 字体。只走最小路径：
     *      assets 分区 -> GetAssetData -> LvglCBinFont -> Display::SetTextFont
     *
     *    不走 Assets::Apply() 全路径的原因（实测）：
     *      Apply() 里 LoadSrmodelsFromIndex() 之后还会处理 emoji/skin/背景图，
     *      在 BPNMD 的独立启动流程下会触发 LoadProhibited（EXCVADDR=0x28）
     *      并反复重启。字体只需要 SetTextFont 一步，没必要走全套。
     *
     *    assets.bin 里已经带着 font_noto_sans_common_20_4.bin
     *    （index.json 的 text_font 字段指向它），所以是零拷贝的 flash 映射指针。 */
    auto& assets = Assets::GetInstance();
    ESP_LOGI(TAG, "assets partition valid=%d", (int)assets.partition_valid());
    assets.SetSkipSrmodels(true);
    if (assets.partition_valid()) {
        void* font_ptr = nullptr;
        size_t font_size = 0;
        if (assets.GetAssetData("font_noto_sans_common_20_4.bin", font_ptr, font_size)) {
            ESP_LOGI(TAG, "font asset found: ptr=%p size=%u", font_ptr, (unsigned)font_size);
            if (ui.ApplyCjkFont(font_ptr)) {
                ESP_LOGI(TAG, "CJK font applied to UI");
            } else {
                ESP_LOGW(TAG, "CJK font rejected, keeping builtin font");
            }
        } else {
            ESP_LOGW(TAG, "font_noto_sans_common_20_4.bin not found in assets");
        }
    } else {
        ESP_LOGW(TAG, "assets partition invalid, keeping builtin font");
    }

    /* 电池充放电历史已在函数开头 Begin() 过（Load 完成并打印），
     * 这里不再重复 Dump。 */

    codec->EnableOutput(true);

    auto& svc = BpnmdService::GetInstance();
    if (!svc.Start(codec, AUDIO_OUTPUT_SAMPLE_RATE, board.GetDisplay())) {
        ESP_LOGE(TAG, "failed to start BPNMD service");
        return;
    }
    ESP_LOGI(TAG, "workpoint: out_sr=%d dsp_sr=%d up=%dx",
             svc.sample_rate(), svc.dsp_rate(), svc.up_ratio());

    svc.SetVolumePercent(10);   /* default volume 10% (user request) */
    svc.SetActive(true);

    /* TTS 引擎：voice 数据来自 assets（2.9 MB，编进固件会超 app 分区）。
     * 失败不影响噪声播放，只是没有语音播报。 */
    auto& tts = BpnmdTts::GetInstance();
    if (tts.Init(svc.dsp_rate())) {
        /* 不在这里自动播报：本机是"插电就出噪声"，开机说话会打扰。
         * 用户按 BOOT 才播报（见 BpnmdBoard::ReportToUser）。 */
        ESP_LOGI(TAG, "tts ready, dsp_rate=%d, pcm=%d", tts.dsp_rate(), tts.pcm_rate());
    } else {
        ESP_LOGW(TAG, "tts init failed - voice prompts disabled");
    }

#if BPNMD_TTS_AUTOTEST
    /* 仅用于产线/回归验证：启动 6 s 后自动播报一次，串口会打出
     * "synth ... -> N out @8000 Hz" 与 "prompt finished"，用默认 0 关闭。 */
    vTaskDelay(pdMS_TO_TICKS(6000));
    if (tts.Speak("电量八十，大约还能用六小时三十八分钟")) {
        ESP_LOGI(TAG, "[autotest] prompt requested");
    }
#endif

    /* 100ms 周期刷新振幅条（只亮屏时刷新） */
    {
        static esp_timer_handle_t ui_timer = nullptr;
        esp_timer_create_args_t targs = {};
        targs.callback = bpnmd_ui_tick;
        targs.dispatch_method = ESP_TIMER_TASK;
        targs.name = "bpnmd_ui";
        esp_timer_create(&targs, &ui_timer);
        esp_timer_start_periodic(ui_timer, 100000);  /* 100ms */
    }

    /* 首次读取电量并刷新 UI（不实时刷新，仅初始化） */
    int level = 100;
    bool charging = false, discharging = false;
    board.GetBatteryLevel(level, charging, discharging);
    ui.SetBattery(level, charging);
    ui.SetVolume(svc.volume_percent());

    /* 上电也记一条（uptime=0），这样第一次开机就能验证 NVS 写入是否正常，
     * 之后每 5 分钟一条；32 条环形约覆盖 2.5 小时。
     * 历史本身已在 Begin() 里 Dump 过，这里只写不重复打印。 */
    BpnmdPowerLog::GetInstance().Add(BpnmdPower::last_voltage_mv(), level, charging, 0);

    ESP_LOGI(TAG, "running - BOOT click: screen+report, BOOT double-click(3s): voice, "
                  "long BOOT: shutdown, VOL+/-: volume 5%");
    ESP_LOGI(TAG, "power: bat=%d%% chg=%d dis=%d, display=%d, default volume=%d%%",
             level, (int)charging, (int)discharging, (int)has_display, svc.volume_percent());
    ESP_LOGI(TAG, "heap: internal free %u KB, PSRAM free %u KB, min internal %u KB",
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
             (unsigned)(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) / 1024));
}
