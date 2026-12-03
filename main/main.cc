#include <esp_log.h>
#include <esp_err.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <driver/gpio.h>
#include <esp_event.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "application.h"

#define TAG "main"

#ifdef CONFIG_BOARD_TYPE_BPNMD_1_54TFT
extern "C" void bpnmd_app_main();
/* 板级导出的电源锁存初始化：把 POWER_CONTROL_PIN（GPIO21）立刻拉高。
 * 电源键同时是硬件电源锁存的输入，用户必须按住它直到这个问题引脚变高；
 * 放在 nvs_flash_init() 之前，避免冷启动的 flash 操作把锁存窗口拖到秒级。 */
extern "C" void bpnmd_power_hold_init();
/* 上一次关机把 POWER 键武装成了 ext0 唤醒源：醒来后先把按键脚还给数字 GPIO。
 * 必须在 Button 构造之前调用。 */
extern "C" void bpnmd_power_key_wake_cleanup();
#endif

extern "C" void app_main(void)
{
#ifdef CONFIG_BOARD_TYPE_BPNMD_1_54TFT
    /* 开机第一行日志：reset 原因 + 进入 app_main 的时刻。
     * t 接近 0 说明 ROM/bootloader 很快；t 是 6~9 s 说明延迟在启动前半段，
     * 与固件应用代码无关。reset: 1=上电, 3=欠压, 4=深睡唤醒, 6/7=看门狗。 */
    ESP_LOGI(TAG, "boot: reset=%d t=%lld ms", (int)esp_reset_reason(),
             (long long)(esp_timer_get_time() / 1000));
    bpnmd_power_key_wake_cleanup();
    bpnmd_power_hold_init();
#endif

    // Initialize NVS flash for WiFi configuration
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "Erasing NVS flash to fix corruption");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

#ifdef CONFIG_BOARD_TYPE_BPNMD_1_54TFT
    // BPNMD 本地播放器：不启动 WiFi / 语音链路
    bpnmd_app_main();
#else
    // Initialize and run the application
    auto& app = Application::GetInstance();
    app.Initialize();
    app.Run();  // This function runs the main event loop and never returns
#endif
}
