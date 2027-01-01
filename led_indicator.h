#pragma once
#include <Arduino.h>

void led_indicator_init();
void led_indicator_loop();
void led_indicator_trigger_flash(int targetOs = -1, uint32_t durationMs = 200);
void led_trigger_bright_pulse(int targetOs = -1);
enum BootButtonLedState : uint8_t {
    BOOT_LED_NONE = 0,
    BOOT_LED_SOLID_RED = 1,
    BOOT_LED_WEB_PREVIEW = 2,
    BOOT_LED_FAST_RED = 3,
    BOOT_LED_OFF = 4
};

void led_indicator_set_web_service_active(bool active);
void led_indicator_set_boot_override(BootButtonLedState state);
