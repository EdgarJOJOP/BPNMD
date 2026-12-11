#ifndef BPNMD_UI_H
#define BPNMD_UI_H

#include <cstdint>
#include <memory>

#include <lvgl.h>
#include <esp_timer.h>

class Display;
class Backlight;
class LvglFont;

/**
 * BpnmdUi — 极简 LVGL 界面：
 *   - 电池百分比（充电时显示 ⚡）
 *   - 音量百分比
 *   - 实时输出振幅条
 *   - BOOT 短按时显示「电量 / 音量 / 预估续航」
 *
 * 所有 LVGL 操作都在 DisplayLockGuard 内完成。
 * 没有屏幕时（has_display=false）所有方法都是空操作。
 */
class BpnmdUi {
public:
    static BpnmdUi& GetInstance();

    void Init(Display* display, Backlight* backlight, bool has_display);

    void SetBattery(int percent, bool charging);
    void SetLevel(float level_0_1);
    void SetVolume(int percent);

    /* 音量行右侧的干扰状态：干扰 开 / 关 / 失败。
     * 只占一行小字，不抢 report_label_ 的位置。 */
    void SetJammer(bool on, bool failed);

    /* BOOT 短按：亮屏 + 显示报告 */
    void ShowReport(int battery_percent, bool charging, int volume_percent, int minutes_left);

    /* 亮屏 + 直接显示一段已经渲染好的续航文本。
     * 文本由 BpnmdPower::FormatScreen 生成，保证与语音播报同源同值。 */
    void SetReportText(const char* text);

    /* 把 assets 分区里的 cbin 字体直接挂到本界面所有 label 上。
     *
     * 刻意不走 Display::SetTextFont()：那条路会进 LvglThemeManager 重新绑定主题样式，
     * 在 BPNMD 的独立启动流程下会 LoadProhibited（EXCVADDR=0x28）。
     * 这里只做 lv_obj_set_style_text_font()，字体对象由 cjk_font_ 持有，
     * 保证 lv_font_t 指针在界面存活期间有效。
     *
     * data 是 font_noto_sans_common_20_4.bin 在 flash 映射区的指针（零拷贝）。
     * 返回是否成功。 */
    bool ApplyCjkFont(void* data);

    void ScreenOn();
    void ScreenOff();
    bool screen_on() const { return screen_on_; }

    /* 熄屏超时（毫秒），默认 5000 */
    void SetScreenTimeoutMs(uint32_t ms) { timeout_ms_ = ms; }

    bool has_display() const { return has_display_; }

private:
    BpnmdUi() = default;
    ~BpnmdUi() = default;
    BpnmdUi(const BpnmdUi&) = delete;
    BpnmdUi& operator=(const BpnmdUi&) = delete;

    static void TimeoutCallback(void* arg);

    Display* display_ = nullptr;
    Backlight* backlight_ = nullptr;
    bool has_display_ = false;

    lv_obj_t* root_ = nullptr;
    lv_obj_t* battery_label_ = nullptr;
    lv_obj_t* volume_label_ = nullptr;
    lv_obj_t* jammer_label_ = nullptr;
    lv_obj_t* level_bar_ = nullptr;
    lv_obj_t* report_label_ = nullptr;
    lv_obj_t* title_label_ = nullptr;
    lv_obj_t* hint_label_ = nullptr;

    esp_timer_handle_t timeout_timer_ = nullptr;
    bool screen_on_ = false;
    uint32_t timeout_ms_ = 5000;
    std::shared_ptr<LvglFont> cjk_font_;
};

#endif  // BPNMD_UI_H
