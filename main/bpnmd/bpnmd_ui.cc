#include "bpnmd_ui.h"

#include <cstdio>
#include <cstring>

#include <esp_log.h>
#include <esp_timer.h>

#include "backlight.h"
#include "display/display.h"
#include "lvgl_font.h"
#include "lvgl_theme.h"

#define TAG "BpnmdUi"

BpnmdUi& BpnmdUi::GetInstance() {
    static BpnmdUi instance;
    return instance;
}

/* Resolve the CJK-capable font loaded from assets (font_noto_sans_common_*).
 * Falls back to the small built-in Latin font if assets were not applied. */
static const lv_font_t* ResolveTextFont() {
    auto* theme = LvglThemeManager::GetInstance().GetTheme("dark");
    if (theme == nullptr) {
        theme = LvglThemeManager::GetInstance().GetTheme("light");
    }
    if (theme != nullptr) {
        auto font = theme->GetTextFont();
        if (font != nullptr && font->font() != nullptr) {
            return font->font();
        }
    }
    return &lv_font_montserrat_14;
}

static void SetLabelText(lv_obj_t* label, const char* text) {
    if (label != nullptr) {
        lv_label_set_text(label, text);
    }
}

void BpnmdUi::Init(Display* display, Backlight* backlight, bool has_display) {
    display_ = display;
    backlight_ = backlight;
    has_display_ = has_display && (display != nullptr);

    if (!has_display_) {
        ESP_LOGI(TAG, "no display, UI disabled");
        return;
    }

    DisplayLockGuard lock(display_);

    const lv_font_t* font = ResolveTextFont();
    ESP_LOGI(TAG, "UI font: %s", (font == &lv_font_montserrat_14) ? "builtin-14" : "assets-common");

    lv_obj_t* scr = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    title_label_ = lv_label_create(scr);
    lv_obj_set_style_text_color(title_label_, lv_color_hex(0x3498DB), 0);
    lv_obj_set_style_text_font(title_label_, font, 0);
    /* 11 个字 @20px = 220px，屏宽 240；给 232 的宽度并允许换行兜底 */
    lv_obj_set_width(title_label_, 232);
    lv_obj_set_style_text_align(title_label_, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(title_label_, LV_LABEL_LONG_WRAP);
    lv_label_set_text(title_label_, "生物防护抗AI学习系统");
    lv_obj_align(title_label_, LV_ALIGN_TOP_MID, 0, 10);

    battery_label_ = lv_label_create(scr);
    lv_obj_set_style_text_color(battery_label_, lv_color_white(), 0);
    lv_obj_set_style_text_font(battery_label_, font, 0);
    lv_label_set_text(battery_label_, "电量 --%");
    lv_obj_align(battery_label_, LV_ALIGN_TOP_LEFT, 12, 60);

    volume_label_ = lv_label_create(scr);
    lv_obj_set_style_text_color(volume_label_, lv_color_white(), 0);
    lv_obj_set_style_text_font(volume_label_, font, 0);
    lv_label_set_text(volume_label_, "音量 10%");
    lv_obj_align(volume_label_, LV_ALIGN_TOP_LEFT, 12, 92);

    /* 干扰状态放在音量行右侧：20px 字体下“音量 100%”约 120px，
     * “干扰 开”约 70px，240px 宽度足够，不会和左侧撞车。 */
    jammer_label_ = lv_label_create(scr);
    lv_obj_set_style_text_color(jammer_label_, lv_color_hex(0x666666), 0);
    lv_obj_set_style_text_font(jammer_label_, font, 0);
    lv_label_set_text(jammer_label_, "蓝牙干扰 关");
    lv_obj_align(jammer_label_, LV_ALIGN_TOP_RIGHT, -12, 92);

    level_bar_ = lv_bar_create(scr);
    lv_obj_set_size(level_bar_, 200, 12);
    lv_obj_align(level_bar_, LV_ALIGN_TOP_MID, 0, 128);
    lv_bar_set_range(level_bar_, 0, 100);
    lv_bar_set_value(level_bar_, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(level_bar_, lv_color_hex(0x333333), LV_PART_MAIN);
    lv_obj_set_style_bg_color(level_bar_, lv_color_hex(0x2ECC71), LV_PART_INDICATOR);

    report_label_ = lv_label_create(scr);
    lv_obj_set_style_text_color(report_label_, lv_color_hex(0xF1C40F), 0);
    lv_obj_set_style_text_font(report_label_, font, 0);
    lv_obj_set_style_text_align(report_label_, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(report_label_, "");
    lv_obj_align(report_label_, LV_ALIGN_TOP_MID, 0, 154);

    hint_label_ = lv_label_create(scr);
    lv_obj_set_style_text_color(hint_label_, lv_color_hex(0x666666), 0);
    lv_obj_set_style_text_font(hint_label_, font, 0);
    lv_obj_set_style_text_align(hint_label_, LV_TEXT_ALIGN_CENTER, 0);
    /* 主语补全：明确"长按 POWER 键"。给 216 px 宽并允许自动换行，
     * 20 px 字体下 11 个汉字会超 240 px。 */
    lv_obj_set_width(hint_label_, 216);
    lv_label_set_long_mode(hint_label_, LV_LABEL_LONG_WRAP);
    lv_label_set_text(hint_label_, "长按 POWER 键 3 秒关机");
    lv_obj_align(hint_label_, LV_ALIGN_BOTTOM_MID, 0, -10);

    lv_screen_load(scr);
    root_ = scr;

    esp_timer_create_args_t args = {};
    args.callback = &BpnmdUi::TimeoutCallback;
    args.arg = this;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "bpnmd_ui_to";
    esp_timer_create(&args, &timeout_timer_);

    ESP_LOGI(TAG, "UI ready");
}

void BpnmdUi::TimeoutCallback(void* arg) {
    static_cast<BpnmdUi*>(arg)->ScreenOff();
}

void BpnmdUi::ScreenOn() {
    if (!has_display_ || backlight_ == nullptr || screen_on_) {
        return;
    }
    screen_on_ = true;
    backlight_->SetBrightness(80);
    if (timeout_timer_ != nullptr) {
        esp_timer_stop(timeout_timer_);
        esp_timer_start_once(timeout_timer_, (uint64_t)timeout_ms_ * 1000ULL);
    }
}

void BpnmdUi::ScreenOff() {
    if (!has_display_ || backlight_ == nullptr || !screen_on_) {
        return;
    }
    screen_on_ = false;
    if (timeout_timer_ != nullptr) {
        esp_timer_stop(timeout_timer_);
    }
    backlight_->SetBrightness(0);
    ESP_LOGI(TAG, "screen off");
}

void BpnmdUi::SetBattery(int percent, bool charging) {
    if (!has_display_) return;
    DisplayLockGuard lock(display_);
    char buf[48];
    snprintf(buf, sizeof(buf), "电量 %d%%%s", percent, charging ? " 充电中" : "");
    SetLabelText(battery_label_, buf);
}

void BpnmdUi::SetVolume(int percent) {
    if (!has_display_) return;
    DisplayLockGuard lock(display_);
    char buf[32];
    snprintf(buf, sizeof(buf), "音量 %d%%", percent);
    SetLabelText(volume_label_, buf);
}

void BpnmdUi::SetJammer(bool on, bool failed) {
    if (!has_display_) return;
    DisplayLockGuard lock(display_);

    const char* text = failed ? "蓝牙干扰 失败" : (on ? "蓝牙干扰 开" : "蓝牙干扰 关");
    SetLabelText(jammer_label_, text);

    const lv_color_t color = failed ? lv_color_hex(0xE74C3C)
                             : (on ? lv_color_hex(0x2ECC71) : lv_color_hex(0x666666));
    lv_obj_set_style_text_color(jammer_label_, color, 0);

    /* 是否亮屏由调用方决定：开机默认开启时不应把屏幕点亮。 */
}

bool BpnmdUi::ApplyCjkFont(void* data) {
    if (!has_display_ || data == nullptr) {
        return false;
    }
    auto font = std::make_shared<LvglCBinFont>(data);
    if (font->font() == nullptr) {
        ESP_LOGW(TAG, "cbin font rejected: %p", data);
        return false;
    }

    DisplayLockGuard lock(display_);
    cjk_font_ = font;
    lv_obj_t* labels[] = {title_label_, battery_label_, volume_label_, jammer_label_,
                          report_label_, hint_label_};
    for (size_t i = 0; i < sizeof(labels) / sizeof(labels[0]); ++i) {
        if (labels[i] != nullptr) {
            lv_obj_set_style_text_font(labels[i], font->font(), 0);
        }
    }
    ESP_LOGI(TAG, "CJK font applied (bpp=%d)", (int)font->bpp());
    return true;
}

void BpnmdUi::SetLevel(float level_0_1) {
    if (!has_display_) return;
    int v = (int)(level_0_1 * 100.0f + 0.5f);
    if (v > 100) v = 100;
    if (v < 0) v = 0;
    DisplayLockGuard lock(display_);
    lv_bar_set_value(level_bar_, v, LV_ANIM_OFF);
}

void BpnmdUi::SetReportText(const char* text) {
    if (!has_display_) return;
    DisplayLockGuard lock(display_);
    SetLabelText(report_label_, text != nullptr ? text : "");
    ScreenOn();
}

void BpnmdUi::ShowReport(int battery_percent, bool charging, int volume_percent,
                         int minutes_left) {
    if (!has_display_) return;
    DisplayLockGuard lock(display_);

    char buf[96];
    if (charging) {
        /* 充电中不报"还能用多久"：插着电这个数字没有意义 */
        snprintf(buf, sizeof(buf), "正在充电");
    } else if (minutes_left >= 60) {
        snprintf(buf, sizeof(buf), "约 %d 小时 %d 分钟", minutes_left / 60, minutes_left % 60);
    } else if (minutes_left > 0) {
        snprintf(buf, sizeof(buf), "约 %d 分钟", minutes_left);
    } else {
        snprintf(buf, sizeof(buf), "请充电");
    }
    SetLabelText(report_label_, buf);
    ScreenOn();

    char bat[48];
    snprintf(bat, sizeof(bat), "电量 %d%%%s", battery_percent, charging ? " 充电中" : "");
    SetLabelText(battery_label_, bat);

    char vol[32];
    snprintf(vol, sizeof(vol), "音量 %d%%", volume_percent);
    SetLabelText(volume_label_, vol);
}
