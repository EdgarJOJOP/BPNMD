#include "board.h"
#include "boards/bpnmd-1.54tft/bpnmd_jammer.h"
#include "../boards/bpnmd-1.54tft/config.h"
#include "bpnmd/bpnmd_battery.h"
#include "bpnmd/bpnmd_selftest.h"
#include "bpnmd/bpnmd_power.h"
#include "bpnmd/bpnmd_power_log.h"
#include "bpnmd/bpnmd_service.h"
#include "bpnmd/bpnmd_tts.h"
#include "bpnmd/bpnmd_undervolt.h"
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
    auto& model = BpnmdBatteryModel::GetInstance();
    /* 与 IsFull()/屏幕/语音共用同一个判据（充电平台或到达满电端点） */
    const bool full_now = model.full_detected();
    /* 与按键报告走同一个 BuildReport，且同样按"稳态屏灭"估算：
     * 屏只在按键后亮 3 秒，5 分钟粒度的放电记录必须看屏灭档，
     * 否则学习样本会被"恰好亮着屏"的样本污染。 */
    const BpnmdReport rep = BpnmdPower::BuildReport(
        mv, level, svc.volume_percent(), charging, full_now,
        /*screen_on=*/false);
    ESP_LOGI(TAG, "pwr bat=%d%% %dmV chg=%d dis=%d vol=%d%% screen=%d est=%dmin "
                  "i=%dmA scale=%.2f model=%d/%dmV L%d%d",
             rep.battery_percent, rep.battery_mv, (int)rep.charging, (int)discharging,
             rep.volume_percent, (int)ui.screen_on(), rep.minutes_left,
             rep.current_ma, BpnmdPower::scale(),
             model.full_mv(), model.empty_mv(),
             (int)model.learned_full(), (int)model.learned_empty());
    /* 充电时 BuildReport 的 minutes_left 固定为 -1（设计如此）。这里用
     * 同一份电压/电量再做一次“假如放电”的纯计算，确认 RF 开启时剩余
     * 时间估算路径仍能给出正数分钟；不改变实际充电状态。 */
    const BpnmdReport dis = BpnmdPower::BuildReport(
        mv, level, svc.volume_percent(), /*charging=*/false, /*full=*/false,
        /*screen_on=*/false);
    ESP_LOGI(TAG, "est_check: discharge=%dmin current=%dmA (simulated, real_chg=%d)",
             dis.minutes_left, dis.current_ma, (int)charging);
    /* 拟合结果：容量/充电偏移/充电速率/充满 ETA，供现场核对 */
    ESP_LOGI(TAG, "fit cap_est=%dmAh cap_cfg=%dmAh chg_off=%dmV rate_chg=%.2fmV/min "
                  "eta_full=%dmin chg=%d",
             BpnmdPower::capacity_est_mah(), BpnmdPower::capacity_mah(),
             model.charge_offset_mv(), (double)BpnmdPower::charge_rate_mv_per_min(),
             rep.charge_minutes, (int)charging);
    /* 动态 SoC：soc=显示值，ocv=纯查表值，rate=5 分钟窗口速率，pf=充电平台 */
    ESP_LOGI(TAG, "soc=%d%% ocv=%d%% rate5=%.2fmV/min plateau=%d full=%d",
             rep.battery_percent, model.soc_ocv(),
             (double)BpnmdBatteryModel::GetInstance().window_rate_mv_min(),
             (int)model.plateau(), (int)full_now);
    BpnmdPowerLog::GetInstance().Add(rep.battery_mv, rep.battery_percent, rep.charging,
                                     (uint32_t)(esp_timer_get_time() / 1000000),
                                     /*screen_on=*/false, rep.volume_percent);
    /* 同步喂给速率表学习器：同一批样本既留历史，也用来标定"电压桶下降速率" */
    BpnmdPower::Observe(rep.battery_mv, rep.charging, /*screen_on=*/false,
                        rep.volume_percent, (uint32_t)(esp_timer_get_time() / 1000000));
    /* 低电量时欠压余量变小，降压必须让路：低于 3.55 V 回到官方基线电压 */
    BpnmdUndervolt::SetLowBatteryGuard(rep.battery_mv > 0 && rep.battery_mv < 3550);
}

/* 100 ms 周期任务：振幅条 + 降压试验推进 + 5 分钟电源报告。
 *
 * 旧实现挂在 esp_timer 任务上（与 5 ms 按键扫描、1 s ADC 定时器共用同一个
 * 3584 B 栈的任务）。这段要拿 LVGL 锁（DisplayLockGuard 最长等 30 s）并写
 * 332 B 的 NVS blob（BpnmdPowerLog::Save），会把按键扫描整个拖住 ——
 * 这是"按键反应慢/长按判定被拖长"的隐患，也是 esp_timer 栈紧张的主因。
 * 挪到独立任务后，esp_timer 任务只剩极短的回调，互不阻塞。 */
static void bpnmd_tick_task(void*) {
    int tick = 0;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(100));
        auto& ui = BpnmdUi::GetInstance();
        if (ui.screen_on()) {
            ui.SetLevel(BpnmdService::GetInstance().level());
        }
        /* 数字 LDO 降压试验推进（100 ms 一次，默认全程只试一档） */
        BpnmdUndervolt::Tick();
        if (++tick >= 3000) {   /* 3000 * 100 ms = 300 s（5 分钟） */
            tick = 0;
            bpnmd_power_report();
        }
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

    /* 续航估算自校准：从上电前留下的放电历史里学一次"模型电流 -> 实测电流"
     * 的折算系数，再写回 NVS。必须在 BpnmdPowerLog::Begin()（上面已调用）
     * 与电池模型 Init() 之后，因为要读历史、并按 OCV 曲线换算 ΔSOC。 */
    BpnmdPower::Init();

    /* 数字 LDO 降压探索：读 NVS 偏移、处理上次试验的回滚、应用当前档位。
     * 必须在 NVS 初始化之后（BpnmdPowerLog::Begin 已做）。 */
    BpnmdUndervolt::Init();

    /* E 组自检：屏幕/语音同源穷举 + 边界文案 + 上限保护。
     * 纯计算（约 2 ms），每次启动都跑，作为"按键前算法已通过"的现场证据。 */
    {
        const int power_fails = bpnmd_power_selftest_run();
        if (power_fails != 0) {
            ESP_LOGE(TAG, "power report selftest FAILED (%d), report may be wrong",
                     power_fails);
        }
    }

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

    /* 100 ms 周期任务（振幅条 / 降压试验 / 5 分钟报告）：
     * 不再用 esp_timer 回调 —— 见 bpnmd_tick_task() 的说明。 */
    if (xTaskCreate(&bpnmd_tick_task, "bpnmd_tick", 4096, nullptr, 2, nullptr) != pdPASS) {
        ESP_LOGE(TAG, "failed to create periodic task: report/level disabled");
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
    BpnmdPowerLog::GetInstance().Add(BpnmdPower::last_voltage_mv(), level, charging, 0,
                                     /*screen_on=*/false, svc.volume_percent());
    BpnmdPower::Observe(BpnmdPower::last_voltage_mv(), charging, /*screen_on=*/false,
                        svc.volume_percent(), 0);

    ESP_LOGI(TAG, "running - BOOT click: screen+report, BOOT double-click(3s): voice, "
                  "long BOOT: shutdown, VOL+/-: volume 5%");
    ESP_LOGI(TAG, "power: bat=%d%% chg=%d dis=%d, display=%d, default volume=%d%%",
             level, (int)charging, (int)discharging, (int)has_display, svc.volume_percent());
    ESP_LOGI(TAG, "heap: internal free %u KB, PSRAM free %u KB, min internal %u KB",
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
             (unsigned)(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) / 1024));

    /* 默认开机开启三信道宽带干扰（用户要求）：音频/UI 已就绪后再进
     * RF 测试模式；屏幕状态行写好但不主动亮屏。 */
    auto& jammer = BpnmdJammer::GetInstance();
    if (jammer.Start()) {
        ui.SetJammer(true, false);
        ESP_LOGI(TAG, "jammer default on (wifi 1/6/13, 9 dBm)");
    } else {
        ui.SetJammer(false, true);
        ESP_LOGE(TAG, "jammer default on failed");
    }

    /* 干扰开启状态下再采样一次电源动态数据（电压/电量/充电/剩余时间），
     * 串口留证：确认 RF 发射期间 ADC 与估算仍能正常出数。 */
    bpnmd_power_report();
}
