#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "button.h"
#include "config.h"
#include "power_manager.h"

#include "bpnmd/bpnmd_service.h"
#include "bpnmd/bpnmd_ui.h"
#include "bpnmd/bpnmd_power.h"
#include "bpnmd/bpnmd_power_log.h"
#include "bpnmd/bpnmd_tts.h"

#include <esp_log.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_sleep.h>
#include <driver/rtc_io.h>
#include <driver/spi_master.h>

#define TAG "BpnmdBoard"

/* 电池容量（mAh），用于续航估算 */
#define BPNMD_BATTERY_MAH 500

/*
 * BPNMD 板级定义（引脚 = xingzhi-cube-1.54tft-wifi）
 *  - 屏 / 按钮 / codec / 电源管理
 *  - 按钮直接控制 BpnmdService / BpnmdUi
 *  - 长按 BOOT 3 秒 = 拉低 POWER_CONTROL_PIN 断电
 */
class BpnmdBoard : public WifiBoard {
private:
    Button boot_button_;
    Button volume_up_button_;
    Button volume_down_button_;
    SpiLcdDisplay* display_ = nullptr;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    PowerManager* power_manager_ = nullptr;

    void InitializePowerManager() {
        power_manager_ = new PowerManager(POWER_CHARGING_DETECT_PIN);
        /* 插拔充电器时立即打日志：这是"充放电检测通路"是否好使的直接证据，
         * 不用等 60 秒周期日志。 */
        power_manager_->OnChargingStatusChanged([](bool charging) {
            ESP_LOGI(TAG, "charger %s", charging ? "plugged" : "unplugged");
            /* 插回充电器时把 NVS 里的放电历史打出来：这块板拔掉充电器
             * 串口就断，放电数据只能靠 NVS 环形记录（32 条）留证。 */
            if (charging) {
                BpnmdPowerLog::GetInstance().Dump();
            }
        });
    }

    /*
     * POWER_CONTROL_PIN（GPIO21）在 xingzhi-cube-1.54tft-wifi 上是电源/功放
     * 保持脚：参照板在 InitializePowerSaveTimer() 里第一件事就是
     *     rtc_gpio_init(GPIO_NUM_21);
     *     rtc_gpio_set_direction(GPIO_NUM_21, RTC_GPIO_MODE_OUTPUT_ONLY);
     *     rtc_gpio_set_level(GPIO_NUM_21, 1);
     * 本板原来只在 Shutdown() 里拉低，上电后从不主动置高。若该脚是功放使能/
     * 电源自锁，浮空（或外部下拉）会让功放处于关断或半偏置状态，表现就是
     * "喇叭贴到耳朵才有一点点声音"。这里补上与参照板一致的上电置高。
     */
    void InitializePowerHold() {
        rtc_gpio_init(POWER_CONTROL_PIN);
        rtc_gpio_set_direction(POWER_CONTROL_PIN, RTC_GPIO_MODE_OUTPUT_ONLY);
        rtc_gpio_set_level(POWER_CONTROL_PIN, 1);
        ESP_LOGI(TAG, "power hold pin GPIO%d driven high", (int)POWER_CONTROL_PIN);
    }

    /* 真正断电：拉低 POWER_CONTROL_PIN 并保持到 deep sleep 之后 */
    void Shutdown() {
        ESP_LOGI(TAG, "shutting down...");
        if (panel_ != nullptr) {
            esp_lcd_panel_disp_on_off(panel_, false);
        }
        rtc_gpio_init(POWER_CONTROL_PIN);
        rtc_gpio_set_direction(POWER_CONTROL_PIN, RTC_GPIO_MODE_OUTPUT_ONLY);
        rtc_gpio_set_level(POWER_CONTROL_PIN, 0);
        rtc_gpio_hold_en(POWER_CONTROL_PIN);
        esp_deep_sleep_start();
    }

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_SDA;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_SCL;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeSt7789Display() {
        gpio_config_t io_conf = {};
        io_conf.pin_bit_mask = (1ULL << DISPLAY_RES);
        io_conf.mode = GPIO_MODE_OUTPUT;
        gpio_config(&io_conf);
        gpio_set_level(DISPLAY_RES, 0);
        vTaskDelay(pdMS_TO_TICKS(20));
        gpio_set_level(DISPLAY_RES, 1);

        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS;
        io_config.dc_gpio_num = DISPLAY_DC;
        io_config.spi_mode = 3;
        io_config.pclk_hz = 80 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io_));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RES;
        panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
        panel_config.bits_per_pixel = 16;
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io_, &panel_config, &panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_init(panel_));
        ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel_, DISPLAY_SWAP_XY));
        ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y));
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_, true));

        display_ = new SpiLcdDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                     DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y,
                                     DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

    /* 双击判定窗口：3 秒内连按两次算一次"双击" */
    static constexpr int64_t kDoubleWindowUs = 3LL * 1000 * 1000;
    /* 同一段播报的最小间隔：防止快速双击被 iot_button 拆成两次 OnClick 而播两遍 */
    static constexpr int64_t kSpeakGuardUs = 1500LL * 1000;
    /* 报告快照复用窗口：要盖住 TTS 合成（约 3 s）与用户听到声音后的反应时间。
     * 第二次（播报）必须复用第一次（显示）那份数据，否则两次采样之间
     * ADC / 迟滞 / 满充锁的变化会让屏幕和语音报出不同数字。
     * 3 s 太短：TTS 合成就要 3 s，稍慢一点的第二下就会跨出窗口。 */
    static constexpr int64_t kReportReuseUs = 10LL * 1000 * 1000;
    static inline int64_t s_last_press_us = 0;
    static inline int64_t s_last_speak_us = 0;
    static inline bool s_double_pending = false;
    static inline BpnmdReport s_last_report{};
    static inline int64_t s_last_report_us = 0;

    /* speak=false：只亮屏 + 显示电量/续航（单击 BOOT）
     * speak=true ：显示 + 语音播报（3 秒内连按两次 BOOT）
     *
     * 屏幕与语音必须来自同一份 BpnmdReport 快照：
     *   - 不重新采样、不各算一遍 minutes；
     *   - 文本由 BpnmdPower::FormatScreen / FormatSpeech 生成，
     *     两者的时长字段来自同一个 FormatDuration。
     * 这样"三秒内按两次"看到的数字和听到的数字在结构上就不可能不同。 */
    void ReportToUser(bool speak) {
        const int64_t now = esp_timer_get_time();
        const bool reuse = (s_last_report_us != 0) &&
                           ((now - s_last_report_us) <= kReportReuseUs);

        if (!reuse) {
            /* 强制刷新一次 ADC：否则拿到的是最多 10 秒前的旧值 */
            power_manager_->RefreshNow();

            const int mv = power_manager_->GetBatteryVoltageMv();
            const int pct = power_manager_->GetBatteryPercentVoltage();
            const bool charging = power_manager_->IsCharging();
            const bool full = power_manager_->IsFull();
            const int vol = BpnmdService::GetInstance().volume_percent();

            /* 估算必须按"稳态负载"算，不能按"按键瞬间屏亮"算。
             * 本固件屏只在按键后亮 3 秒，占整段续航的万分之一；
             * 把 30 mA 背光摊到全程，会把屏灭下的 18 小时说成 9 小时。
             * 这里固定用屏灭档，与 NVS 历史/速率表学习的档位保持一致
             * （用户实际使用就是熄屏/无屏状态，屏只是查数时闪 3 秒）。 */
            s_last_report = BpnmdPower::BuildReport(mv, pct, vol, charging, full,
                                                    /*screen_on=*/false);
            s_last_report_us = now;

            ESP_LOGI(TAG,
                     "report: bat=%d%% vbat=%dmV raw_adc=%d chg=%d chg_pin=%d full=%d "
                     "vol=%d%% i=%dmA remain=%dmin scale=%.2f speak=%d",
                     s_last_report.battery_percent, s_last_report.battery_mv,
                     power_manager_->GetRawAdc(), (int)s_last_report.charging,
                     power_manager_->GetChargingPinLevel(), (int)s_last_report.full,
                     s_last_report.volume_percent, s_last_report.current_ma,
                     s_last_report.minutes_left, BpnmdPower::scale(), (int)speak);
        } else {
            ESP_LOGI(TAG, "report: reuse snapshot %lld ms old (speak=%d)",
                     (long long)((now - s_last_report_us) / 1000), (int)speak);
        }

        const BpnmdReport& r = s_last_report;
        auto& ui = BpnmdUi::GetInstance();

        char screen_text[64];
        BpnmdPower::FormatScreen(r, screen_text, sizeof(screen_text));

        ui.SetBattery(r.battery_percent, r.charging);
        ui.SetVolume(r.volume_percent);
        ui.SetReportText(screen_text);

        if (!speak) {
            return;      /* 单击只显示，不播报 */
        }

        char speech[160];
        BpnmdPower::FormatSpeech(r, speech, sizeof(speech));
        /* 两段文本一起打日志：串口就能直接核对屏幕与播报的数字是否一致 */
        ESP_LOGI(TAG, "render: screen=\"%s\" speech=\"%s\"", screen_text, speech);
        if (!BpnmdTts::GetInstance().Speak(speech)) {
            ESP_LOGW(TAG, "tts busy, latest prompt queued");
        }
    }

    void InitializeButtons() {
        auto& svc = BpnmdService::GetInstance();
        auto& ui = BpnmdUi::GetInstance();

        /* BOOT 按下：记录时间，判断是否落在上一次按下的 3 秒窗口内 */
        boot_button_.OnPressDown([]() {
            const int64_t now = esp_timer_get_time();
            s_double_pending = (s_last_press_us != 0) &&
                               ((now - s_last_press_us) <= kDoubleWindowUs);
            s_last_press_us = now;
        });

        /* BOOT 单击：只亮屏 + 显示电量/续航
         * BOOT 双击（3 秒内两次）：显示 + 语音播报 */
        boot_button_.OnClick([this]() {
            if (s_double_pending) {
                s_double_pending = false;
                s_last_press_us = 0;
                const int64_t now = esp_timer_get_time();
                if (now - s_last_speak_us >= kSpeakGuardUs) {
                    s_last_speak_us = now;
                    ReportToUser(true);
                }
                return;
            }
            ReportToUser(false);
        });

        /* 兜底：iot_button 若把两次快按合并成 DoubleClick 事件（默认窗口约 200 ms），
         * 这条也能触发播报，且用 kSpeakGuardUs 去重不会播两遍。 */
        boot_button_.OnDoubleClick([this]() {
            s_double_pending = false;
            s_last_press_us = 0;
            const int64_t now = esp_timer_get_time();
            if (now - s_last_speak_us >= kSpeakGuardUs) {
                s_last_speak_us = now;
                ReportToUser(true);
            }
        });

        boot_button_.OnLongPress([this]() {
            Shutdown();
        });

        volume_up_button_.OnClick([&svc, &ui]() {
            int v = svc.volume_percent() + 5;
            if (v > 100) v = 100;
            svc.SetVolumePercent(v);
            ui.SetVolume(v);
            ui.ScreenOn();
        });

        volume_down_button_.OnClick([&svc, &ui]() {
            int v = svc.volume_percent() - 5;
            if (v < 0) v = 0;
            svc.SetVolumePercent(v);
            ui.SetVolume(v);
            ui.ScreenOn();
        });
    }

public:
    BpnmdBoard() :
        boot_button_(BOOT_BUTTON_GPIO, false, 3000),   /* 长按阈值 3 秒 */
        volume_up_button_(VOLUME_UP_BUTTON_GPIO),
        volume_down_button_(VOLUME_DOWN_BUTTON_GPIO) {
        ESP_LOGI(TAG, "Initializing BPNMD board (xingzhi-cube pinout)");
        InitializePowerHold();
        InitializePowerManager();
        InitializeSpi();
        InitializeButtons();
        InitializeSt7789Display();
        /* 注意：不调用 RestoreBrightness()，默认熄屏省电 */
    }

    virtual AudioCodec* GetAudioCodec() override {
        static NoAudioCodecSimplex audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override { return display_; }

    virtual Backlight* GetBacklight() override {
        static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
        return &backlight;
    }

    virtual bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
        charging = power_manager_->IsCharging();
        discharging = power_manager_->IsDischarging();
        level = power_manager_->GetBatteryLevel();
        /* 缓存原始电压给周期日志与 NVS 放电历史用（Board 基类只暴露百分比） */
        BpnmdPower::SetLastVoltageMv(power_manager_->GetBatteryVoltageMv());
        return true;
    }
};

DECLARE_BOARD(BpnmdBoard);
