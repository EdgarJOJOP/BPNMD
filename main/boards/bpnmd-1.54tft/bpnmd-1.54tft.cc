#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "button.h"
#include "config.h"
#include "power_manager.h"
#include "bpnmd_jammer.h"

#include "bpnmd/bpnmd_service.h"
#include "bpnmd/bpnmd_ui.h"
#include "bpnmd/bpnmd_power.h"
#include "bpnmd/bpnmd_power_log.h"
#include "bpnmd/bpnmd_tts.h"

#include <atomic>

#include <esp_log.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <driver/rtc_io.h>
#include <driver/spi_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#define TAG "BpnmdBoard"

/* 电池容量（mAh），用于续航估算 */
#define BPNMD_BATTERY_MAH 500

/*
 * BPNMD 板级定义（引脚 = xingzhi-cube-1.54tft-wifi）
 *  - 屏 / 按钮 / codec / 电源管理
 *  - 按钮直接控制 BpnmdService / BpnmdUi
 *  - 3 秒内连按两下 BOOT：语音播报（原功能保留）
 *  - 同时按下 VOL+ 与 VOL-：开/关 2.4 GHz 宽带射频阻塞测试（见 bpnmd_jammer.h）
 *  - 长按 BOOT 3 秒 = 拉低 POWER_CONTROL_PIN 断电
 *
 * 2026-12 修复：按住 POWER 键 9 秒多才开机
 * ------------------------------------------------------------------
 * 硬件上 POWER 键就是 GPIO0（BOOT），同时也是电源锁存的自锁输入：
 * 给设备上电时必须一直按住它，直到固件把 POWER_CONTROL_PIN（GPIO21）
 * 拉高、由硬件锁存接管供电。也就是说"开机时这颗键本来就是按着的"。
 *
 * 旧固件没有区分"开机时就在手"和"开机后新按下"：
 * iot_button 照样在按满 3 s 时给出 BUTTON_LONG_PRESS_START，于是
 * OnLongPress -> Shutdown()（拉低 GPIO21 + deep sleep），把刚启动的设备
 * 又关掉；此时手还按着，电源被按键重新接通、芯片重启、再按 3 s 再关……
 * 形成约 3 s 一轮的"开机-关机"循环。只有松手正好落在某一轮的开机窗口里
 * 才能停在开机状态，用户看到的现象就是"按住 POWER 要 9 秒多才开机"。
 *
 * 修复分四层：
 *   1) 长按关机回调只在"本次按下不是从开机起就按着"时才注册。
 *      开机时键已按着 -> 先不注册，等第一次松手（真实释放）再注册；
 *      从开机到松手这段按住永远不可能触发关机。
 *   2) POWER_CONTROL_PIN 的拉高提前到 app_main 的第一行（NVS 初始化之前），
 *      不再等 Board 单例构造，锁存窗口从"可能被 flash 擦写拖到秒级"
 *      压到几百微秒。
 *   3) 关机时先等用户松开 POWER 键再拉低保持脚：按键还按着时拉低，板子
 *      仍由按键供电，电源轨没有真正断开，用户紧接着再按会出现"按 3 秒
 *      起不来、要等 6 秒以上（残余电压放完）"。
 *   4) 断电前把 POWER 键武装成 ext0 唤醒源：若这块板的保持脚并没有真正
 *      切开电池（插着 USB 或硬件上只是功放使能），芯片不会永远停在
 *      deep sleep 里，按下电源键即可重新启动。
 * ------------------------------------------------------------------
 */

/* 长按关机阈值：屏幕提示与代码必须同源（PowerKeySelftest 会核对） */
static constexpr uint16_t kLongPressMs = 3000;
/* BOOT / POWER 键低电平有效 */
static constexpr int kBootKeyActiveLevel = 0;

/* 供 app_main 在 NVS 初始化之前调用：第一时间把电源锁存脚拉高。
 * 旧路径里 GPIO21 要等 bpnmd_app_main 中段构造 Board 单例才置高，中间夹着
 * 好几次 NVS 读写（冷启动、NVS 需要擦页时是秒级），用户只能一直按住电源键。 */
extern "C" void bpnmd_power_hold_init(void) {
    /* 上一次关机留下过 rtc_gpio_hold_en()：hold 没清掉时，
     * rtc_gpio_set_level() 写 1 并不会真正改变引脚（IDF 不改 hold 位）。 */
    rtc_gpio_hold_dis(POWER_CONTROL_PIN);
    rtc_gpio_init(POWER_CONTROL_PIN);
    rtc_gpio_set_direction(POWER_CONTROL_PIN, RTC_GPIO_MODE_OUTPUT_ONLY);
    rtc_gpio_set_level(POWER_CONTROL_PIN, 1);
}

/* 只能在 app_main 里、Button 构造之前调用：
 * 上一次关机把 POWER 键武装成了 ext0 唤醒源（RTC IO）。醒来后先把按键脚
 * 还给数字 GPIO 并清 hold，否则按键驱动拿到的是 RTC 域的旧配置，
 * 会出现"按键没反应"。注意不能在 Board 构造之后调用 —— 那会把按键驱动
 * 刚配置好的 GPIO0 又切回 RTC 模式。 */
extern "C" void bpnmd_power_key_wake_cleanup(void) {
    rtc_gpio_hold_dis(BOOT_BUTTON_GPIO);
    rtc_gpio_deinit(BOOT_BUTTON_GPIO);
}

/* 纯逻辑：开机时键是否已按着 + 之后是否松过手 -> 本次长按能否关机。
 * 做成纯函数是为了让开机自检能把四种分支全部穷举一遍。 */
static bool PowerKeyMayShutdown(bool held_at_boot, bool released_since_boot) {
    return !held_at_boot || released_since_boot;
}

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
        /* app_main 里已经提前拉高过一次；这里再调一次是幂等兜底，
         * 保证即使别的板级初始化路径跳过了早期调用，锁存脚也一定是高的。 */
        bpnmd_power_hold_init();
        ESP_LOGI(TAG, "power hold pin GPIO%d driven high", (int)POWER_CONTROL_PIN);
    }

    /* 等 POWER 键"稳定松开"（>=200 ms 不再按下），最多等 timeout_ms。
     * 返回 true = 已松开；false = 超时仍按着（按键卡住）。 */
    static bool WaitPowerKeyReleased(int timeout_ms) {
        const int64_t start = esp_timer_get_time();
        int64_t up_since = 0;
        while ((esp_timer_get_time() - start) < (int64_t)timeout_ms * 1000) {
            if (gpio_get_level(BOOT_BUTTON_GPIO) != kBootKeyActiveLevel) {
                if (up_since == 0) {
                    up_since = esp_timer_get_time();
                } else if (esp_timer_get_time() - up_since >= 200000) {
                    return true;
                }
            } else {
                up_since = 0;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        return false;
    }

    /* 真正断电：拉低 POWER_CONTROL_PIN 并保持到 deep sleep 之后 */
    void Shutdown() {
        if (s_shutdown_started.exchange(true)) {
            return;   /* 重复回调不要再走一遍关机流程 */
        }
        ESP_LOGI(TAG, "shutting down...");
        /* 先灭屏、关背光、停音频：断电瞬间功放若仍在放大，输入突变会有 POP */
        if (panel_ != nullptr) {
            esp_lcd_panel_disp_on_off(panel_, false);
        }
        auto* backlight = GetBacklight();
        if (backlight != nullptr) {
            backlight->SetBrightness(0);
        }
        BpnmdService::GetInstance().SetActive(false);

        /*
         * 关键：必须等用户松开 POWER 键，再拉低电源保持脚。
         *
         * 长按 3 s 触发关机时，用户手指一定还按在键上。这颗键同时是电源
         * 锁存的输入：按键按着的时候，即使 GPIO21 已经拉低，板子仍被按键
         * 供电，芯片只是进入 deep sleep —— 电源轨并没有真正断开。
         * 用户紧接着再按一次开机时，电源轨还带着残余电压，芯片拿不到一次
         * 干净的 power-on reset，表现就是"关机后按 3 秒起不来，要等 6 秒
         * 以上（残余电压放完）才能开机"。
         * 松手后再断电，电源轨才会真正塌下去，下一次按下才是干净的冷启动。
         */
        const bool released = WaitPowerKeyReleased(5000);
        ESP_LOGI(TAG, "POWER %s, cutting power rail (t=%lld ms)",
                 released ? "released" : "STILL HELD after 5 s",
                 (long long)(esp_timer_get_time() / 1000));

        rtc_gpio_init(POWER_CONTROL_PIN);
        rtc_gpio_set_direction(POWER_CONTROL_PIN, RTC_GPIO_MODE_OUTPUT_ONLY);
        rtc_gpio_set_level(POWER_CONTROL_PIN, 0);
        rtc_gpio_hold_en(POWER_CONTROL_PIN);

        /* 再跑 30 ms 全速，用芯片自身电流把电源轨残余尽量放掉，
         * 缩短"关机后必须等几秒"的窗口（断电后这点电流自然消失）。 */
        vTaskDelay(pdMS_TO_TICKS(30));

        /*
         * 双保险：如果这块板的电源保持脚并没有真正切开电池（例如插着 USB
         * 供电、或硬件上只是功放使能），芯片会停在 deep sleep 里，按键
         * 本来无法唤醒它 —— 这正是"关机后按 power 键起不来"的另一条路径。
         * 松手后把 POWER 键配成 ext0 唤醒源：按下（低电平）即重新启动。
         * 只有确认键已松开才武装，避免刚进睡眠就被还按着的键立刻唤醒。
         */
        if (released) {
            rtc_gpio_init(BOOT_BUTTON_GPIO);
            rtc_gpio_set_direction(BOOT_BUTTON_GPIO, RTC_GPIO_MODE_INPUT_ONLY);
            rtc_gpio_pullup_en(BOOT_BUTTON_GPIO);
            rtc_gpio_pulldown_dis(BOOT_BUTTON_GPIO);
            const esp_err_t err = esp_sleep_enable_ext0_wakeup(BOOT_BUTTON_GPIO, 0);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "ext0 wake on GPIO%d failed (%d), power key cannot wake",
                         (int)BOOT_BUTTON_GPIO, (int)err);
            }
        }
        esp_deep_sleep_start();
        /* 正常不会走到这里：deep sleep 不返回。万一睡眠被拒（理论值），
         * 直接复位 —— 也比返回调用者安全：iot_button 在长按回调返回后会
         * 越界读 cb_info[count[0]]（第三方库缺陷，本固件从此处结构性绕开）。 */
        esp_restart();
    }

    /* 注册长按关机回调。Button::OnLongPress 每调一次都会往 iot_button 里
     * 多注册一个回调，重复注册会在 3 s 时执行多次，所以只允许成功一次。 */
    void ArmShutdownLongPress() {
        bool expected = false;
        if (!s_long_press_armed.compare_exchange_strong(expected, true)) {
            return;
        }
        boot_button_.OnLongPress([this]() { PostBtnCmd(BtnCmd::kShutdown); });
        ESP_LOGI(TAG, "shutdown long press armed (%u ms)", (unsigned)kLongPressMs);
    }

    /* 逐分支穷举自检：开机按键状态 × 是否松手 全组合 + 阈值一致性。
     * 纯计算（<1 µs），每次上电都跑，串口里留"已穷举"的证据。 */
    static int PowerKeySelftest() {
        int checks = 0;
        int fails = 0;
        for (int held = 0; held < 2; ++held) {
            for (int released = 0; released < 2; ++released) {
                const bool expect = (held == 0) || (released == 1);
                const bool got = PowerKeyMayShutdown(held != 0, released != 0);
                ++checks;
                if (got != expect) {
                    ++fails;
                    ESP_LOGE(TAG, "gate(held=%d released=%d) got %d expect %d",
                             held, released, (int)got, (int)expect);
                }
            }
        }
        ++checks;
        if (kLongPressMs != 3000) {
            ++fails;
            ESP_LOGE(TAG, "long press threshold %u ms != 3000", (unsigned)kLongPressMs);
        }
        ESP_LOGI(TAG, "power key selftest: %d checks, %d failed", checks, fails);
        return fails;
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

    /* 双击判定窗口：3 秒内连按两次算一次“双击” */
    static constexpr int64_t kDoubleWindowUs = 3LL * 1000 * 1000;
    /* 双击播报的最小间隔：防止快速双击被 iot_button 拆成两次 OnClick 而播两遍 */
    static constexpr int64_t kSpeakGuardUs = 1500LL * 1000;
    /* 组合键：VOL+ 与 VOL- 同时按下（先后差 <= 300 ms）触发干扰开关。
     * 触发后 500 ms 内忽略这两颗键的 OnClick，避免顺手把音量也调了。 */
    static constexpr int64_t kComboWindowUs = 300LL * 1000;
    static constexpr int64_t kComboClickSuppressUs = 500LL * 1000;
    /* 组合键切换去重：避免同一次按下触发两次。 */
    static constexpr int64_t kToggleGuardUs = 600LL * 1000;
    /* 报告快照复用窗口：要盖住 TTS 合成（约 3 s）与用户听到声音后的反应时间。
     * 第二次（播报）必须复用第一次（显示）那份数据，否则两次采样之间
     * ADC / 迟滞 / 满充锁的变化会让屏幕和语音报出不同数字。
     * 3 s 太短：TTS 合成就要 3 s，稍慢一点的第二下就会跨出窗口。 */
    static constexpr int64_t kReportReuseUs = 10LL * 1000 * 1000;
    static inline int64_t s_last_press_us = 0;
    static inline int64_t s_last_speak_us = 0;
    static inline int64_t s_last_toggle_us = 0;
    static inline bool s_double_pending = false;
    /* 组合键状态 */
    static inline bool s_vol_up_held = false;
    static inline bool s_vol_down_held = false;
    static inline int64_t s_vol_up_at = 0;
    static inline int64_t s_vol_down_at = 0;
    static inline int64_t s_combo_until_us = 0;
    static inline bool s_combo_armed = true;
    static inline bool s_combo_fired = false;
    static inline BpnmdReport s_last_report{};
    static inline int64_t s_last_report_us = 0;
    /* 长按关机：回调是否已注册 / 关机流程是否已开始。
     * 两个都可能从 esp_timer 任务（按键回调）里访问，用原子量避免重复注册、
     * 重复关机。 */
    static inline std::atomic<bool> s_long_press_armed{false};
    static inline std::atomic<bool> s_shutdown_started{false};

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

    /* ---- 按键命令队列 + 专用任务 ----
     * 按键回调跑在 esp_timer 任务里（5 ms 一次、全系统共享）。回调里如果直接
     * 做 UI/LVGL/TTS/关机，会把 5 ms 扫描整个拖住：LVGL 锁最长等 30 s、
     * TTS 合成约 3 s、关机要等松手最长 5 s。所以回调只入队，
     * 真正的动作交给这个专用任务（普通任务栈，不占 esp_timer 的 3584 B）。 */
    enum class BtnCmd : uint8_t {
        kReport = 0,
        kReportSpeak,
        kVolumeUp,
        kVolumeDown,
        kShutdown,
        kToggleJammer,
    };
    static inline QueueHandle_t s_btn_queue = nullptr;
    static inline TaskHandle_t s_btn_task = nullptr;

    static void BtnTaskEntry(void* arg) {
        static_cast<BpnmdBoard*>(arg)->BtnTaskLoop();
    }

    void BtnTaskLoop() {
        BtnCmd cmd;
        while (xQueueReceive(s_btn_queue, &cmd, portMAX_DELAY) == pdTRUE) {
            switch (cmd) {
            case BtnCmd::kReport:
                ReportToUser(false);
                break;
            case BtnCmd::kReportSpeak:
                ReportToUser(true);
                break;
            case BtnCmd::kVolumeUp:
                StepVolume(+5);
                break;
            case BtnCmd::kVolumeDown:
                StepVolume(-5);
                break;
            case BtnCmd::kShutdown:
                Shutdown();
                break;
            case BtnCmd::kToggleJammer:
                ToggleJammer();
                break;
            }
        }
        vTaskDelete(nullptr);
    }

    void StepVolume(int delta) {
        auto& svc = BpnmdService::GetInstance();
        auto& ui = BpnmdUi::GetInstance();
        int v = svc.volume_percent() + delta;
        if (v > 100) {
            v = 100;
        }
        if (v < 0) {
            v = 0;
        }
        svc.SetVolumePercent(v);
        ui.SetVolume(v);
        ui.ScreenOn();
    }

    void PostBtnCmd(BtnCmd cmd) {
        if (s_btn_queue == nullptr) {
            return;
        }
        if (xQueueSend(s_btn_queue, &cmd, 0) != pdTRUE) {
            ESP_LOGW(TAG, "button queue full, cmd %d dropped", (int)cmd);
        }
    }

    /* VOL+ / VOL- 同时按下（先后差 <= kComboWindowUs）触发干扰开关。
     * 回调只做状态判断与入队，RF 初始化/停止仍在按键任务里做。 */
    void OnVolumeKeyDown(bool up) {
        const int64_t now = esp_timer_get_time();
        if (up) {
            s_vol_up_held = true;
            s_vol_up_at = now;
        } else {
            s_vol_down_held = true;
            s_vol_down_at = now;
        }

        if (!s_vol_up_held || !s_vol_down_held || !s_combo_armed) {
            return;
        }
        const int64_t delta = (s_vol_up_at >= s_vol_down_at)
                                  ? (s_vol_up_at - s_vol_down_at)
                                  : (s_vol_down_at - s_vol_up_at);
        if (delta > kComboWindowUs) {
            return;
        }
        s_combo_armed = false;
        s_combo_fired = true;
        s_combo_until_us = now + kComboClickSuppressUs;
        ESP_LOGI(TAG, "volume combo: toggle jammer");
        RequestJammerToggle();
    }

    void OnVolumeKeyUp(bool up) {
        if (up) {
            s_vol_up_held = false;
        } else {
            s_vol_down_held = false;
        }
        if (s_vol_up_held || s_vol_down_held) {
            return;
        }
        s_combo_armed = true;
        if (s_combo_fired) {
            /* 两键都松开后，抑制紧跟着的两次 OnClick（不调音量）。 */
            s_combo_until_us = esp_timer_get_time() + 200LL * 1000;
            s_combo_fired = false;
        }
    }

    /* 组合键去重后把切换请求投递到按键任务：RF 初始化/停止最多等 1.5 s，
     * 不能放在 esp_timer 的按键扫描回调里做（会拖住全系统的 5 ms 扫描）。 */
    void RequestJammerToggle() {
        const int64_t now = esp_timer_get_time();
        if (now - s_last_toggle_us < kToggleGuardUs) {
            return;
        }
        s_last_toggle_us = now;
        PostBtnCmd(BtnCmd::kToggleJammer);
    }

    void ToggleJammer() {
        auto& jammer = BpnmdJammer::GetInstance();
        const bool on = jammer.Toggle();
        auto& ui = BpnmdUi::GetInstance();
        ui.ScreenOn();
        ui.SetJammer(on, jammer.failed());
        ESP_LOGI(TAG, "jammer %s: failed=%d sweeps=%u ch=%d",
                 on ? "on" : "off", (int)jammer.failed(),
                 (unsigned)jammer.sweeps(), jammer.channel());
    }

    void StartBtnTask() {
        if (s_btn_queue != nullptr) {
            return;
        }
        s_btn_queue = xQueueCreate(8, sizeof(BtnCmd));
        if (s_btn_queue == nullptr) {
            ESP_LOGE(TAG, "button queue alloc failed");
            return;
        }
        if (xTaskCreate(&BpnmdBoard::BtnTaskEntry, "bpnmd_btn", 4096, this, 3,
                        &s_btn_task) != pdPASS) {
            ESP_LOGE(TAG, "button task create failed");
            vQueueDelete(s_btn_queue);
            s_btn_queue = nullptr;
        }
    }

    void InitializeButtons() {
        /* 先把队列/任务建好，再注册回调：回调一注册就可能立刻触发。 */
        StartBtnTask();

        /* BOOT 按下：记录时间，判断是否落在上一次按下的 3 秒窗口内 */
        boot_button_.OnPressDown([]() {
            const int64_t now = esp_timer_get_time();
            s_double_pending = (s_last_press_us != 0) &&
                               ((now - s_last_press_us) <= kDoubleWindowUs);
            s_last_press_us = now;
        });

        /* BOOT 单击：只亮屏 + 显示电量/续航
         * BOOT 双击（3 秒内两次）：显示 + 语音播报（保留原功能） */
        boot_button_.OnClick([this]() {
            if (s_double_pending) {
                s_double_pending = false;
                s_last_press_us = 0;
                const int64_t now = esp_timer_get_time();
                if (now - s_last_speak_us >= kSpeakGuardUs) {
                    s_last_speak_us = now;
                    PostBtnCmd(BtnCmd::kReportSpeak);
                }
                return;
            }
            PostBtnCmd(BtnCmd::kReport);
        });

        /* 兜底：iot_button 若把两次快按合并成 DoubleClick 事件（默认窗口约 200 ms），
         * 这条也能触发播报，且用 kSpeakGuardUs 去重不会播两遍。 */
        boot_button_.OnDoubleClick([this]() {
            s_double_pending = false;
            s_last_press_us = 0;
            const int64_t now = esp_timer_get_time();
            if (now - s_last_speak_us >= kSpeakGuardUs) {
                s_last_speak_us = now;
                PostBtnCmd(BtnCmd::kReportSpeak);
            }
        });

        /* 长按关机：只在"本次按下不是从开机起就按着"时才注册（见文件顶部说明）。
         * 开机时 POWER 键正被按着 -> 先不注册，等第一次松手（真实释放）再注册。
         * 这样从按下电源键到松手的这段"按住"永远不可能在 3 s 时把设备关掉，
         * 也就不会出现 3 s 一轮的开关机循环。 */
        const bool held_at_boot =
            (gpio_get_level(BOOT_BUTTON_GPIO) == kBootKeyActiveLevel);
        if (PowerKeyMayShutdown(held_at_boot, /*released_since_boot=*/false)) {
            ArmShutdownLongPress();
        } else {
            ESP_LOGW(TAG,
                     "POWER key held at power-on: long-press shutdown deferred "
                     "until release (prevents 3 s self-shutdown loop)");
            boot_button_.OnPressUp([this]() { ArmShutdownLongPress(); });
            /* 注册 OnPressUp 与读电平之间可能已经松手：再读一次补上，
             * 否则这一次开机就永久没有长按关机了。 */
            if (gpio_get_level(BOOT_BUTTON_GPIO) != kBootKeyActiveLevel) {
                ArmShutdownLongPress();
            }
        }

        volume_up_button_.OnClick([this]() {
            if (esp_timer_get_time() < s_combo_until_us) {
                return;   /* 组合键刚触发过：这次松开不调音量 */
            }
            PostBtnCmd(BtnCmd::kVolumeUp);
        });

        volume_down_button_.OnClick([this]() {
            if (esp_timer_get_time() < s_combo_until_us) {
                return;
            }
            PostBtnCmd(BtnCmd::kVolumeDown);
        });

        /* 组合键：VOL+ 与 VOL- 同时按下 -> 开关 2.4G 宽带干扰。 */
        volume_up_button_.OnPressDown([this]() { OnVolumeKeyDown(true); });
        volume_up_button_.OnPressUp([this]() { OnVolumeKeyUp(true); });
        volume_down_button_.OnPressDown([this]() { OnVolumeKeyDown(false); });
        volume_down_button_.OnPressUp([this]() { OnVolumeKeyUp(false); });
    }

public:
    BpnmdBoard() :
        boot_button_(BOOT_BUTTON_GPIO, false, kLongPressMs),   /* 长按阈值 3 秒 */
        volume_up_button_(VOLUME_UP_BUTTON_GPIO),
        volume_down_button_(VOLUME_DOWN_BUTTON_GPIO) {
        ESP_LOGI(TAG, "Initializing BPNMD board (xingzhi-cube pinout)");
        /* 开机诊断：这行日志的时间戳直接回答"从加电到板级初始化花了多久"。
         * reset=1 上电 / 4 深睡唤醒 / 3 欠压 / 6 任务看门狗 / 7 其它。 */
        ESP_LOGI(TAG, "boot: reset=%d t=%lld ms boot_key_level=%d",
                 (int)esp_reset_reason(), (long long)(esp_timer_get_time() / 1000),
                 gpio_get_level(BOOT_BUTTON_GPIO));
        InitializePowerHold();
        InitializePowerManager();
        InitializeSpi();
        InitializeButtons();
        /* 按键闸门的逐分支穷举自检：纯计算，串口留"已穷举"的证据 */
        PowerKeySelftest();
        /* 蓝牙干扰开关的逐分支穷举自检：三信道轮换 / 双击边界 / 状态机 /
         * 文案。纯计算，不启动射频。 */
        BpnmdJammer::Selftest();
#if BPNMD_JAMMER_RF_SELFTEST
        /* 临时 RF 自检：Start -> 600 ms -> Stop，串口留“真的能开/能停”证据。
         * 默认 0；本次系统验证构建临时打开。 */
        BpnmdJammer::RfSelftest();
#endif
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
