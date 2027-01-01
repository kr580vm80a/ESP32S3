#include "boot_button.h"
#include "ble_server.h"
#include "kvm_config.h"
#include "led_indicator.h"
#include "kvm_types.h"

#define BOOT_BUTTON_PIN 0
#define BOOT_PRESS_DEBOUNCE_MS      35UL
#define BOOT_RELEASE_DEBOUNCE_MS    60UL
#define BOOT_LONG_HOLD_RELEASE_MS   650UL  // Absorb brief SMD tactile dome dropouts (<650ms) during 4..20s hold
#define BOOT_POST_ACTION_COOLDOWN   400UL
#define BOOT_WEB_WIN_START_MS       2000UL
#define BOOT_WEB_WIN_END_MS         4000UL
#define BOOT_RESET_FAST_WARN_MS     15000UL
#define BOOT_FACTORY_RESET_MS       20000UL

static bool rawLastState = false;
static uint32_t rawChangeMs = 0;
static uint32_t cooldownUntilMs = 0;
static bool btnIsPressed = false;
static uint32_t btnPressStart = 0;
static bool btnStartedInWebMode = false;
static bool btnWebPreviewLogged = false;
static bool btnResetHoldLogged = false;
static bool btnFastWarnLogged = false;
static bool btnFactoryResetTriggered = false;

void boot_button_init() {
    pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);
    logPrint("[BOOT BTN] Initialized BOOT button on GPIO %d", BOOT_BUTTON_PIN);
}

void boot_button_loop() {
    bool rawPressed = (digitalRead(BOOT_BUTTON_PIN) == LOW);
    uint32_t now = millis();

    if (rawPressed != rawLastState) {
        rawLastState = rawPressed;
        rawChangeMs = now;
    }

    bool debouncedPressed = btnIsPressed;
    if (!btnIsPressed) {
        // Ignore new press chatter during post-release cooldown
        if ((int32_t)(now - cooldownUntilMs) >= 0 && rawLastState && (now - rawChangeMs) >= BOOT_PRESS_DEBOUNCE_MS) {
            debouncedPressed = true;
        }
    } else {
        // Once past 4s (Factory Reset hold), require 650ms continuous HIGH before treating as released
        // so brief micro-dropouts of the stiff SMD button under finger fatigue never split a 20s hold!
        uint32_t currentHeldMs = now - btnPressStart;
        uint32_t requiredReleaseMs = (!btnStartedInWebMode && currentHeldMs >= BOOT_WEB_WIN_END_MS)
                                         ? BOOT_LONG_HOLD_RELEASE_MS
                                         : BOOT_RELEASE_DEBOUNCE_MS;
        if (!rawLastState && (now - rawChangeMs) >= requiredReleaseMs) {
            debouncedPressed = false;
        }
    }

    if (debouncedPressed && !btnIsPressed) {
        btnIsPressed = true;
        btnPressStart = rawChangeMs;
        btnStartedInWebMode = isWebServiceModeActive();
        btnWebPreviewLogged = false;
        btnResetHoldLogged = false;
        btnFastWarnLogged = false;
        btnFactoryResetTriggered = false;

        if (!btnStartedInWebMode) {
            led_indicator_set_boot_override(BOOT_LED_SOLID_RED);
            led_indicator_loop();
        } else {
            led_indicator_set_boot_override(BOOT_LED_NONE);
        }
    } else if (debouncedPressed && btnIsPressed) {
        if (btnStartedInWebMode || btnFactoryResetTriggered) {
            return;
        }

        uint32_t heldMs = now - btnPressStart;
        if (heldMs >= BOOT_FACTORY_RESET_MS) {
            btnFactoryResetTriggered = true;
            led_indicator_set_boot_override(BOOT_LED_OFF);
            led_indicator_loop();
            logPrint("[BOOT BTN] 20s hold detected -> LED OFF, triggering FULL FACTORY RESET!");
            performFactoryReset();
        } else if (heldMs >= BOOT_RESET_FAST_WARN_MS) {
            led_indicator_set_boot_override(BOOT_LED_FAST_RED);
            if (!btnFastWarnLogged) {
                btnFastWarnLogged = true;
                logPrint("[BOOT BTN] ⚠️ 15s held -> Fast RED blink (Factory Reset at 20s, release to cancel)...");
            }
        } else if (heldMs >= BOOT_WEB_WIN_END_MS) {
            led_indicator_set_boot_override(BOOT_LED_SOLID_RED);
            if (!btnResetHoldLogged) {
                btnResetHoldLogged = true;
                logPrint("[BOOT BTN] 4s held -> Web Service window passed, holding for Factory Reset (20s)...");
            }
        } else if (heldMs >= BOOT_WEB_WIN_START_MS) {
            led_indicator_set_boot_override(BOOT_LED_WEB_PREVIEW);
            if (!btnWebPreviewLogged) {
                btnWebPreviewLogged = true;
                logPrint("[BOOT BTN] 2s held -> Purple window active (release within 2s to enter Web Service Mode)...");
            }
        } else {
            led_indicator_set_boot_override(BOOT_LED_SOLID_RED);
        }
    } else if (!debouncedPressed && btnIsPressed) {
        uint32_t heldMs = rawChangeMs - btnPressStart;
        btnIsPressed = false;
        cooldownUntilMs = now + BOOT_POST_ACTION_COOLDOWN;
        led_indicator_set_boot_override(BOOT_LED_NONE);

        if (btnStartedInWebMode) {
            if (isWebServiceModeActive()) {
                logPrint("[BOOT BTN] Button released -> Exiting Web Service Mode");
                deactivateWebServiceMode();
            }
            led_indicator_loop();
            return;
        }

        if (!btnFactoryResetTriggered) {
            if (heldMs >= BOOT_WEB_WIN_START_MS && heldMs < BOOT_WEB_WIN_END_MS) {
                logPrint("[BOOT BTN] Released in 2..4s window (%lu ms) -> Activating Web Service Mode!", (unsigned long)heldMs);
                activateWebServiceMode();
            } else if (heldMs >= BOOT_WEB_WIN_END_MS) {
                logPrint("[BOOT BTN] Factory Reset cancelled (released at %lu ms).", (unsigned long)heldMs);
            }
            led_indicator_loop();
        }
    }
}
