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
    static inline int64_t s_last_press_us = 0;
    static inline int64_t s_last_speak_us = 0;
    static inline bool s_double_pending = false;

    /* speak=false：只亮屏 + 显示电量/续航（单击 BOOT）
     * speak=true ：显示 + 语音播报（3 秒内连按两次 BOOT） */
    void ReportToUser(bool speak) {
        /* 强制刷新一次 ADC：否则拿到的是最多 10 秒前的旧值 */
        power_manager_->RefreshNow();

        const int mv = power_manager_->GetBatteryVoltageMv();
        const int pct = power_manager_->GetBatteryPercentVoltage();
        const bool charging = power_manager_->IsCharging();
        const bool full = power_manager_->IsFull();

        auto& svc = BpnmdService::GetInstance();
        auto& ui = BpnmdUi::GetInstance();
        const int vol = svc.volume_percent();

        /* 充电中不估算"还能用多久"（插着电算这个没有意义） */
        const int minutes = charging ? -1
                                     : BpnmdPower::EstimateMinutesLeft(mv, pct, vol, true);
        const int current_ma = BpnmdPower::EstimateCurrentMa(vol, true);

        ESP_LOGI(TAG,
                 "report: bat=%d%% vbat=%dmV raw_adc=%d chg=%d chg_pin=%d full=%d "
                 "vol=%d%% i=%dmA remain=%dmin speak=%d",
                 pct, mv, power_manager_->GetRawAdc(), (int)charging,
                 power_manager_->GetChargingPinLevel(), (int)full, vol,
                 current_ma, minutes, (int)speak);

        ui.SetBattery(pct, charging);
        ui.SetVolume(vol);
        ui.ShowReport(pct, charging, vol, minutes < 0 ? 0 : minutes);

        if (!speak) {
            return;      /* 单击只显示，不播报 */
        }

        /* 播报只念电量与续航；播报期间噪声由 BpnmdService 交叉淡化静音。
         * 边界：满电追加"已充满"，充电中追加"正在充电"，电量 <10% 追加"请充电"。
         * 文本刻意短：80 MHz 下 esp-tts 合成速度约为实时的 0.9 倍，
         * "电量N，可用X小时Y分" 约 3 s 音频、合成约 3.3 s。 */
        char tail[32] = "";
        if (full) {
            snprintf(tail, sizeof(tail), "，已充满");
        } else if (charging) {
            snprintf(tail, sizeof(tail), "，正在充电");
        } else if (pct < 10) {
            snprintf(tail, sizeof(tail), "，请充电");
        }

        char speech[160];
        if (minutes < 0) {
            snprintf(speech, sizeof(speech), "电量%d%s", pct, tail);
        } else if (minutes >= 60) {
            snprintf(speech, sizeof(speech), "电量%d，可用%d小时%d分%s",
                     pct, minutes / 60, minutes % 60, tail);
        } else {
            snprintf(speech, sizeof(speech), "电量%d，可用%d分%s", pct, minutes, tail);
        }
        if (!BpnmdTts::GetInstance().Speak(speech)) {
            ESP_LOGW(TAG, "tts busy or unavailable, prompt dropped");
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
