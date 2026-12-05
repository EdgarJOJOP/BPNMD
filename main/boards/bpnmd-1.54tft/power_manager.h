#pragma once
#include <vector>
#include <functional>

#include <esp_err.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <driver/gpio.h>
#include "bpnmd/bpnmd_battery.h"
#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>


class PowerManager {
private:
    esp_timer_handle_t timer_handle_;
    std::function<void(bool)> on_charging_status_changed_;
    std::function<void(bool)> on_low_battery_status_changed_;

    gpio_num_t charging_pin_ = GPIO_NUM_NC;
    std::vector<uint16_t> adc_values_;
    uint32_t battery_level_ = 0;
    float battery_voltage_ = 0.0f;
    bool is_charging_ = false;
    bool is_low_battery_ = false;
    /* 最近一次换算：cal=校准值，raw=线性换算值（诊断对比） */
    int cal_mv_ = 0;
    int raw_mv_ = 0;
    int ticks_ = 0;
    /* 10 秒采样一次：电量显示更及时，ADC 单次转换只有几十微秒，功耗可忽略。
     * 旧值 60 秒会让"按键查电量"拿到一分钟前的数据。 */
    const int kBatteryAdcInterval = 10;
    /* 8 点滑动平均：锂电在 D 类功放 1 W 峰值负载下会有 30~40 mV 纹波 */
    const int kBatteryAdcDataCount = 8;
    const int kLowBatteryLevel = 20;

    adc_oneshot_unit_handle_t adc_handle_;
    /* eFuse 校准后的 raw->mV 换算句柄。裸线性换算（raw/4095*3300）在
     * ESP32-S3 的 12 dB 档上误差可达 3~6%，会把"充满"读成 70% 多。 */
    adc_cali_handle_t cali_handle_ = nullptr;
    bool cali_ok_ = false;
    /* 按键任务（RefreshNow）与 1 s 采样定时器会并发进 ADC：
     * adc_values_ 是 std::vector，并发 push_back/erase 会踩坏堆。 */
    SemaphoreHandle_t adc_mutex_ = nullptr;

    void CheckBatteryStatus() {
        // Get charging status
        bool new_charging_status = gpio_get_level(charging_pin_) == 1;
        if (new_charging_status != is_charging_) {
            is_charging_ = new_charging_status;
            if (on_charging_status_changed_) {
                on_charging_status_changed_(is_charging_);
            }
            ReadBatteryAdcData();
            return;
        }

        // 如果电池电量数据不足，则读取电池电量数据
        if (adc_values_.size() < kBatteryAdcDataCount) {
            ReadBatteryAdcData();
            return;
        }

        // 如果电池电量数据充足，则每 kBatteryAdcInterval 个 tick 读取一次电池电量数据
        ticks_++;
        if (ticks_ % kBatteryAdcInterval == 0) {
            ReadBatteryAdcData();
        }
    }

    void ReadBatteryAdcData() {
        /* 按键任务（RefreshNow）和 1 s 采样定时器会并发进来：adc_values_ 是
         * std::vector，并发 push_back/erase 会把堆踩坏，必须串行化。
         * 用递归锁是因为失败日志里会再调 GetRawAdc()。 */
        if (adc_mutex_ != nullptr && xSemaphoreTakeRecursive(adc_mutex_, portMAX_DELAY) != pdTRUE) {
            return;
        }
        int adc_value = 0;
        /* 旧实现用 ESP_ERROR_CHECK(adc_oneshot_read(...))：ADC 偶发错误
         * （通道忙、校准未就绪、瞬时掉压）会直接 abort 重启整机 ——
         * 一个采样失败不该把设备打重启。这里失败就保留上一次的滑动平均，
         * 下个周期再试，串口限流打印。 */
        const esp_err_t err = adc_oneshot_read(adc_handle_, ADC_CHANNEL_6, &adc_value);
        if (err != ESP_OK) {
            static int adc_err_count = 0;
            ++adc_err_count;
            if (adc_err_count <= 3 || (adc_err_count % 32) == 0) {
                ESP_LOGW("PowerManager", "adc read failed (%s), keep last avg=%lu",
                         esp_err_to_name(err), (unsigned long)GetRawAdc());
            }
            if (adc_mutex_ != nullptr) {
                xSemaphoreGiveRecursive(adc_mutex_);
            }
            return;
        }
        
        // 将 ADC 值添加到队列中
        adc_values_.push_back(adc_value);
        if (adc_values_.size() > kBatteryAdcDataCount) {
            adc_values_.erase(adc_values_.begin());
        }
        uint32_t average_adc = 0;
        for (auto value : adc_values_) {
            average_adc += value;
        }
        average_adc /= adc_values_.size();

        /*
         * 电量百分比交给自学习模型（BpnmdBatteryModel）。
         *
         * 不再用任何写死的 ADC 阈值表或固定电压表 —— 那种表只在一种电芯、
         * 一种分压比、一种负载电流下成立，换电池/换设备就系统性偏几格。
         * 模型的形状是通用锂电 OCV 曲线（化学共性），
         * 端点由"确实充满""确实放空"自动学习并写 NVS，
         * 迟滞、满充锁（补电不掉格）、静置 OCV 修正都在模型内部完成。
         */
        /* raw -> 引脚 mV：优先用 eFuse 校准曲线（误差约 1%），校准不可用时
         * 退回线性换算（ESP32-S3 的 12 dB 档线性误差可达 3~6%）——这就是
         * "充满却显示 70%" 的物理根源之一。 */
        int pin_mv = -1;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        if (cali_ok_) {
            int v = 0;
            if (adc_cali_raw_to_voltage(cali_handle_, (int)average_adc, &v) == ESP_OK) {
                pin_mv = v;
            }
        }
#endif
        const float linear_mv = (float)average_adc / 4095.0f * 3300.0f;
        battery_voltage_ = (pin_mv > 0 ? (float)pin_mv : linear_mv) * 2.0f;
        cal_mv_ = (int)battery_voltage_;
        raw_mv_ = (int)(linear_mv * 2.0f);
        battery_level_ = (uint32_t)BpnmdBatteryModel::GetInstance().Update(
            (int)battery_voltage_, is_charging_);

        // Check low battery status
        if (adc_values_.size() >= kBatteryAdcDataCount) {
            bool new_low_battery_status = battery_level_ <= kLowBatteryLevel;
            if (new_low_battery_status != is_low_battery_) {
                is_low_battery_ = new_low_battery_status;
                if (on_low_battery_status_changed_) {
                    on_low_battery_status_changed_(is_low_battery_);
                }
            }
        }

        /* 只在电压变化 >= 25 mV（或首次采样）时打印：
         * 3 mV 阈值在放电时几乎每 10 秒都会触发，日志量太大。 */
        const int now_mv = cal_mv_;
        static int last_log_mv = -1;
        const int delta = (now_mv > last_log_mv) ? (now_mv - last_log_mv)
                                                 : (last_log_mv - now_mv);
        if (last_log_mv < 0 || delta >= 25) {
            last_log_mv = now_mv;
            ESP_LOGI("PowerManager",
                     "adc=%d avg=%lu vbat=%dmV linear=%dmV pct=%lu%% chg=%d",
                     adc_value, (unsigned long)average_adc, now_mv, raw_mv_,
                     (unsigned long)battery_level_, (int)is_charging_);
        }
        if (adc_mutex_ != nullptr) {
            xSemaphoreGiveRecursive(adc_mutex_);
        }
    }

public:
    PowerManager(gpio_num_t pin) : charging_pin_(pin) {
        adc_mutex_ = xSemaphoreCreateRecursiveMutex();
        // 初始化充电引脚
        gpio_config_t io_conf = {};
        io_conf.intr_type = GPIO_INTR_DISABLE;
        io_conf.mode = GPIO_MODE_INPUT;
        io_conf.pin_bit_mask = (1ULL << charging_pin_);
        io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE; 
        io_conf.pull_up_en = GPIO_PULLUP_DISABLE;     
        gpio_config(&io_conf);

        // 创建电池电量检查定时器
        esp_timer_create_args_t timer_args = {
            .callback = [](void* arg) {
                PowerManager* self = static_cast<PowerManager*>(arg);
                self->CheckBatteryStatus();
            },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "battery_check_timer",
            .skip_unhandled_events = true,
        };
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer_handle_));
        ESP_ERROR_CHECK(esp_timer_start_periodic(timer_handle_, 1000000));

        // 初始化 ADC
        adc_oneshot_unit_init_cfg_t init_config = {
            .unit_id = ADC_UNIT_2,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };
        ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle_));
        
        adc_oneshot_chan_cfg_t chan_config = {
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_12,
        };
        ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle_, ADC_CHANNEL_6, &chan_config));

        /* eFuse 曲线拟合校准：raw -> 引脚真实 mV。失败就退回线性换算，
         * 不影响启动。 */
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        adc_cali_curve_fitting_config_t cali_cfg = {};
        cali_cfg.unit_id = ADC_UNIT_2;
        cali_cfg.chan = ADC_CHANNEL_6;
        cali_cfg.atten = ADC_ATTEN_DB_12;
        cali_cfg.bitwidth = ADC_BITWIDTH_12;
        if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_handle_) == ESP_OK) {
            cali_ok_ = true;
            ESP_LOGI("PowerManager", "ADC curve-fitting calibration enabled");
        } else {
            ESP_LOGW("PowerManager", "ADC calibration unavailable, using linear scale");
        }
#endif
    }

    ~PowerManager() {
        if (timer_handle_) {
            esp_timer_stop(timer_handle_);
            esp_timer_delete(timer_handle_);
        }
        if (adc_handle_) {
            adc_oneshot_del_unit(adc_handle_);
        }
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        if (cali_handle_) {
            adc_cali_delete_scheme_curve_fitting(cali_handle_);
        }
#endif
    }

    bool IsCharging() {
        /* 旧实现：battery_level_ == 100 时直接 return false，
         * 于是"插着电、刚充满"会被显示成"未充电"，用户无法判断还在不在充。
         * 现在如实返回充电脚电平；"已充满"用 IsFull() 单独表达。 */
        return is_charging_;
    }

    /* 充电中且模型判定已充满 → 视为充满。
     * 判据全部来自学习模型（full_detected = 充电平台 || 扣掉充电偏移后到达满电端点），
     * 屏幕、语音、Board 接口共用同一个判断，避免三处阈值各算一套。 */
    bool IsFull() {
        return is_charging_ && BpnmdBatteryModel::GetInstance().full_detected();
    }

    /* 按键查询电量时强制刷新一次 ADC，避免拿到 10 秒前的旧值。 */
    void RefreshNow() {
        ReadBatteryAdcData();
    }

    /* 最近一次滑动平均后的 ADC 原始值（0..4095），便于与电压换算核对。
     * 递归锁：ReadBatteryAdcData 的失败日志会调到这里。 */
    int GetRawAdc() {
        if (adc_mutex_ != nullptr && xSemaphoreTakeRecursive(adc_mutex_, portMAX_DELAY) != pdTRUE) {
            return 0;
        }
        int out = 0;
        if (!adc_values_.empty()) {
            uint32_t avg = 0;
            for (auto v : adc_values_) {
                avg += v;
            }
            out = (int)(avg / adc_values_.size());
        }
        if (adc_mutex_ != nullptr) {
            xSemaphoreGiveRecursive(adc_mutex_);
        }
        return out;
    }

    bool IsDischarging() {
        // 没有区分充电和放电，所以直接返回相反状态
        return !is_charging_;
    }

    uint8_t GetBatteryLevel() {
        return battery_level_;
    }

    /*
     * 电池电压（mV）。
     * ADC12 + 12 dB 衰减：满量程约 3.3 V，分压比 2:1，即
     *     Vbat = raw / 4095 * 3300 * 2
     * 实测核对：raw = 2570 -> 4141 mV，与"满电静置 4.14 V"吻合，
     * 说明这块板的 2:1 分压成立；若换板或换了分压电阻，必须按实测重新标定。
     */
    int GetBatteryVoltageMv() {
        /* 用最近一次校准换算的结果；还没采到时才退回线性估算。 */
        if (battery_voltage_ > 1.0f) {
            return (int)battery_voltage_;
        }
        const int raw = GetRawAdc();
        if (raw <= 0) {
            return 0;
        }
        return (int)((float)raw / 4095.0f * 3300.0f * 2.0f);
    }

    /* 诊断：同一时刻的校准值 / 线性换算值，用于核对 ADC 校准效果。 */
    int last_cal_mv() { return cal_mv_; }
    int last_raw_mv() { return raw_mv_; }

    /* 充电检测脚的原始电平（1 = 检测到充电器），用于串口诊断。 */
    int GetChargingPinLevel() {
        return gpio_get_level(charging_pin_);
    }

    /* 锂电电压 -> 电量百分比（非线性曲线） */
    /* 电量百分比由 BpnmdBatteryModel 提供（通用 OCV 形状 + 端点自学习），
     * 这里不再保留任何写死的电压表。 */

    /* 按电压算出的百分比（比 ADC 阈值映射更接近真实锂电曲线） */
    int GetBatteryPercentVoltage() {
        const int pct = BpnmdBatteryModel::GetInstance().percent();
        if (pct < 0) {
            return (int)battery_level_;
        }
        return pct;
    }

    void OnLowBatteryStatusChanged(std::function<void(bool)> callback) {
        on_low_battery_status_changed_ = callback;
    }

    void OnChargingStatusChanged(std::function<void(bool)> callback) {
        on_charging_status_changed_ = callback;
    }
};



