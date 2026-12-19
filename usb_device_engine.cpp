#include "usb_device_engine.h"

#if CONFIG_IDF_TARGET_ESP32S3
#include "USB.h"
#include "tusb.h"
#include "USBHIDMouse.h"
#include "USBHIDKeyboard.h"
#include "USBHIDConsumerControl.h"
#include "hid_descriptors.h"
#include "kvm_types.h"
#include "cursor_engine.h"
#include "ble_server.h"
#include "usb_manager.h"

void logPrint(const char* format, ...);

static volatile int s_usbHostOs = -1;
static volatile bool s_seenMsftDescriptor = false;
static volatile bool s_seenWindowsLedSync = false;
static uint32_t s_usbMountTimeMs = 0;
static bool s_waitingInitialOsDetect = false;
static String s_usbBoundMac = "";
static bool s_usbDetectionAttempted = false;
static volatile bool s_probeActive = false;
static volatile uint32_t s_probeStartTime = 0;
static volatile int s_probeTargetOs = -1;
static volatile bool s_probeSentRelease = false;
static volatile int s_pendingRevertOs = -1;
static volatile bool s_pendingProbeCheck = false;
static volatile uint32_t s_pendingProbeCheckAtMs = 0;
static uint32_t s_lastAutoProbePerClientMs[MAX_SUPPORTED_KVM_CLIENTS] = {0};
static uint8_t s_probeInitialLeds[MAX_SUPPORTED_KVM_CLIENTS] = {0};

static void sendUsbKeyboardWaitReady(const uint8_t* rep8) {
    if (!tud_ready() || !rep8) return;
    for (int w = 0; w < 15 && !tud_hid_n_ready(0); w++) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    tud_hid_n_report(0, REPORT_ID_KEYBOARD, rep8, 8);
}

// Override TinyUSB weak callback to catch Microsoft OS String Descriptor (0xEE)
extern "C" uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    if (index == 0xEE) {
        s_seenMsftDescriptor = true;
        s_usbHostOs = OS_WINDOWS;
        return NULL;
    }
    static uint16_t _desc_str[127];
    uint8_t chr_count = 0;
    if (index == 0) {
        _desc_str[1] = 0x0409;
        chr_count = 1;
    } else {
        const char *str = NULL;
        if (index == 1) str = USB.manufacturerName();
        else if (index == 2) str = USB.productName();
        else if (index == 3) str = USB.serialNumber();
        if (!str) return NULL;
        chr_count = strlen(str);
        if (chr_count > 126) chr_count = 126;
        for (uint8_t i = 0; i < chr_count; i++) {
            _desc_str[1 + i] = str[i];
        }
    }
    _desc_str[0] = (0x03 << 8) | (2 * chr_count + 2);
    return _desc_str;
}

static USBHIDMouse s_usbMouse;
static USBHIDKeyboard s_usbKeyboard;
static USBHIDConsumerControl s_usbConsumer;

class USBHIDAbsolute : public USBHIDDevice {
private:
    USBHID hid;
public:
    USBHIDAbsolute() : hid() {
        static bool initialized = false;
        if (!initialized) {
            initialized = true;
            hid.addDevice(this, sizeof(usb_custom_abs_report_descriptor));
        }
    }
    void begin() {
        hid.begin();
    }
    void end() {}
    uint16_t _onGetDescriptor(uint8_t* dst) {
        memcpy(dst, usb_custom_abs_report_descriptor, sizeof(usb_custom_abs_report_descriptor));
        return sizeof(usb_custom_abs_report_descriptor);
    }
    bool sendWindowsAbs(const uint8_t* rep4) {
        return hid.SendReport(REPORT_ID_WIN_ABS, rep4, 4);
    }
    bool sendMacDigitizer(const uint8_t* rep5) {
        return hid.SendReport(REPORT_ID_MAC_ABS, rep5, 5);
    }
};

static USBHIDAbsolute s_usbAbs;
static bool s_usbDeviceStarted = false;
static usb_led_cb_t s_ledCallback = nullptr;
static uint8_t s_lastButtons = 0;

static volatile bool s_eventMounted = false;
static volatile bool s_eventUnmounted = false;
static volatile bool s_eventSuspended = false;
static volatile bool s_eventResumed = false;
static volatile uint8_t s_pendingLeds = 0;
static volatile bool s_hasPendingLeds = false;

static void onKeyboardLed(void* arg, esp_event_base_t base, int32_t id, void* data) {
    if (id == ARDUINO_USB_HID_KEYBOARD_LED_EVENT && data) {
        arduino_usb_hid_keyboard_event_data_t* ledData = (arduino_usb_hid_keyboard_event_data_t*)data;
        s_pendingLeds = ledData->leds;
        s_hasPendingLeds = true;
    }
}

void usb_device_set_led_callback(usb_led_cb_t cb) {
    s_ledCallback = cb;
}

int usb_device_get_detected_os() {
    return s_usbHostOs;
}

String usb_device_get_bound_mac() {
    return s_usbBoundMac;
}

void usb_device_set_bound_mac(const String& mac) {
    s_usbBoundMac = mac;
    if (!isCalibrated && firstConnectedPcMac.length() == 0) {
        firstConnectedPcMac = mac;
        scheduleBootCalibration();
    }
    updateKvmPowerAndRateProfiles("", true);
    ejectUsbBoundBleClient();
}

static void scheduleUsbUnplugFailoverCheck(const String& unpluggedMac) {
    if (unpluggedMac.length() == 0) return;
    String* pMac = new String(unpluggedMac);
    xTaskCreate([](void* param) {
        String targetMac = *(String*)param;
        delete (String*)param;
        // Give the unplugged PC ~3.5s to auto-reconnect over BLE once Hardware Whitelist is unlocked
        vTaskDelay(pdMS_TO_TICKS(3500));
        if (usb_manager_is_pc_connected() && usb_device_get_bound_mac().equals(targetMac)) {
            vTaskDelete(NULL);
            return;
        }
        bool hasBle = false;
        for (int k = 0; k < MAX_SUPPORTED_KVM_CLIENTS; k++) {
            if (kvmClients[k].active && kvmClients[k].mac.equals(targetMac)) {
                hasBle = true;
                break;
            }
        }
        if (!hasBle && monitorCount > 0 && monitors[currentMonitorIndex].mac.equals(targetMac)) {
            isCalibrated = false;
            firstConnectedPcMac = "";
            for (int k = 0; k < MAX_SUPPORTED_KVM_CLIENTS; k++) {
                if (kvmClients[k].active && isMacInActiveLayout(kvmClients[k].mac)) {
                    firstConnectedPcMac = kvmClients[k].mac;
                    break;
                }
            }
            if (firstConnectedPcMac.length() > 0) {
                scheduleBootCalibration();
                logPrint("[FAILOVER] USB PC %s unplugged and did not reconnect over BLE! Switched control to active PC %s",
                         targetMac.c_str(), firstConnectedPcMac.c_str());
            } else {
                logPrint("[FAILOVER] USB PC %s unplugged and no active BLE PC available.", targetMac.c_str());
            }
            updateKvmPowerAndRateProfiles(isCalibrated ? firstConnectedPcMac : "");
        }
        vTaskDelete(NULL);
    }, "usbFailoverCheck", 3072, pMac, 1, NULL);
}

void usb_device_clear_bound_mac() {
    s_usbBoundMac = "";
    s_usbDetectionAttempted = false;
}

void usb_device_unbind_to_foreign() {
    s_usbBoundMac = "";
    s_probeActive = false;
    s_usbDetectionAttempted = true;
    checkAndResumeAdvertising();
    updateKvmPowerAndRateProfiles("", true);
    updateSmartAccumulatorProfile();
}

void usb_device_check_detection() {
    if (!usb_device_is_connected() || s_usbHostOs == -1) return;
    if (s_usbBoundMac.length() > 0 && !s_probeActive) return;

    int matchingCount = getLayoutBlePcCountByOs(s_usbHostOs);
    if (matchingCount == 0) {
        logPrint("[USB DETECT] No layout monitor matched detected OS (%s) -> Foreign USB-C Direct Pass-Through (Boundless) active!",
                 s_usbHostOs == OS_WINDOWS ? "Windows" : "macOS");
        return;
    }

    int connectedBleCount = getConnectedLayoutBlePcCountByOs(s_usbHostOs);

    if (s_usbHostOs == OS_MAC) {
        logPrint("[USB DETECT] macOS USB-C host ready (%d layout Mac(s), %d on BLE) -> Foreign Boundless active (Right-drag: CCW=Left Mac, CW=Right Mac, Zigzag=Foreign)",
                 matchingCount, connectedBleCount);
        return;
    }

    if (connectedBleCount == 0) {
        logPrint("[USB DETECT] %d Windows candidate(s) in layout, 0 connected via BLE -> Foreign USB-C Direct Pass-Through (Boundless) active until BLE verifies!",
                 matchingCount);
        return;
    }

    // Snapshot initial LED states before sending Echo Probe so toggle works regardless of initial ScrollLock state
    for (int k = 0; k < MAX_SUPPORTED_KVM_CLIENTS; k++) {
        s_probeInitialLeds[k] = kvmClients[k].ledState;
    }

    // Trigger Echo Probe to cryptographically verify whether USB-C host is actually the BLE layout PC
    logPrint("[USB DETECT] Starting Echo Probe for Windows (ScrollLock) (%d BLE connected candidate(s))...",
             connectedBleCount);
    s_probeActive = true;
    s_probeStartTime = millis();
    s_probeTargetOs = OS_WINDOWS;
    s_probeSentRelease = false;

    uint8_t p[8] = {0, 0, 0x47, 0, 0, 0, 0, 0}; // ScrollLock press (released after 25ms in usb_device_loop)
    sendUsbKeyboardWaitReady(p);
}

void usb_device_on_ble_led_report(const String& mac, uint8_t leds) {
    if (!s_probeActive) {
        // When a Windows BLE PC finishes initializing HidBthLe, Windows sends its initial LED state (~700-1050ms after HID subscribe).
        // Use this exact readiness signal to trigger the USB Echo Probe if USB is still unbound!
        if (usb_device_is_connected() && s_usbHostOs == OS_WINDOWS && s_usbBoundMac.length() == 0) {
            bool isWinLayoutCandidate = false;
            for (int i = 0; i < monitorCount; i++) {
                if (monitors[i].os == OS_WINDOWS && monitors[i].mac.equals(mac)) {
                    isWinLayoutCandidate = true;
                    break;
                }
            }
            if (isWinLayoutCandidate) {
                for (int k = 0; k < MAX_SUPPORTED_KVM_CLIENTS; k++) {
                    if (kvmClients[k].mac.equals(mac)) {
                        uint32_t now = millis();
                        if (s_lastAutoProbePerClientMs[k] == 0 || (int32_t)(now - s_lastAutoProbePerClientMs[k]) > 3000) {
                            s_lastAutoProbePerClientMs[k] = now;
                            s_pendingProbeCheck = true;
                            s_pendingProbeCheckAtMs = now + 80;
                        }
                        break;
                    }
                }
            }
        }
        return;
    }

    bool isCandidate = false;
    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].os == s_probeTargetOs && monitors[i].mac.equals(mac)) {
            isCandidate = true;
            break;
        }
    }
    if (!isCandidate) return;

    uint8_t mask = (s_probeTargetOs == OS_WINDOWS) ? 0x04 : 0x02;
    bool match = false;
    for (int k = 0; k < MAX_SUPPORTED_KVM_CLIENTS; k++) {
        if (kvmClients[k].mac.equals(mac)) {
            if (((leds ^ s_probeInitialLeds[k]) & mask) != 0) {
                match = true;
            }
            break;
        }
    }

    if (match) {
        int matchedOs = s_probeTargetOs;
        s_probeActive = false;
        s_pendingProbeCheck = false;
        usb_device_set_bound_mac(mac);
        String cliName = getKvmClientNameByMac(mac);
        logPrint("[USB DETECT] >>> Echo Probe Match! Bound USB-C (1000Hz) to %s PC '%s' [%s] <<<",
                 getOsDisplayName(matchedOs), cliName.length() > 0 ? cliName.c_str() : "PC", mac.c_str());
        // Schedule clean key revert on Core 1 usb_device_loop (never block NimBLE callback)
        s_pendingRevertOs = matchedOs;
    }
}

void usb_device_on_ble_connect(const String& mac, int os) {
    if (!usb_device_is_connected()) return;
    if (s_usbHostOs == -1) return;
    if (os != s_usbHostOs) return;
    if (s_usbBoundMac.equals(mac) && !s_probeActive) {
        if (isWebServiceModeActive()) {
            logPrint("[USB DETECT] USB-bound PC %s connected via BLE during Web Service Mode -> Holding link until Web Service ends.", mac.c_str());
            return;
        }
        logPrint("[USB DETECT] USB-bound PC %s reconnected via BLE while USB-C is active -> Ejecting BLE link...", mac.c_str());
        ejectUsbBoundBleClient();
        return;
    }
    if (s_usbBoundMac.length() == 0 && os == OS_WINDOWS) {
        logPrint("[USB DETECT] Candidate %s connected via BLE (Win). Checking USB binding...",
                 mac.c_str());
        usb_device_check_detection();
    }
}

void usb_device_init() {
    if (s_usbDeviceStarted) return;
    logPrint("[USB DEVICE] Initializing TinyUSB HID Mouse, Keyboard, Consumer & Absolute Pointer...");
    USB.productName(getFullBleDeviceName().c_str());
    USB.manufacturerName("Espressif");
    USB.onEvent([](void* arg, esp_event_base_t base, int32_t id, void* data) {
        if (id == ARDUINO_USB_STARTED_EVENT) {
            s_eventMounted = true;
        } else if (id == ARDUINO_USB_STOPPED_EVENT) {
            s_eventUnmounted = true;
        } else if (id == ARDUINO_USB_SUSPEND_EVENT) {
            s_eventSuspended = true;
        } else if (id == ARDUINO_USB_RESUME_EVENT) {
            s_eventResumed = true;
        }
    });
    s_usbKeyboard.onEvent(onKeyboardLed);
    s_usbMouse.begin();
    s_usbKeyboard.begin();
    s_usbConsumer.begin();
    s_usbAbs.begin();
    USB.begin();
    s_usbDeviceStarted = true;
    logPrint("[USB DEVICE] TinyUSB HID started successfully!");
}

void usb_device_loop() {
    usb_device_flush_mouse();

    if (s_eventMounted) {
        s_eventMounted = false;
        s_usbMountTimeMs = millis();
        if (s_seenMsftDescriptor || s_seenWindowsLedSync) {
            s_usbHostOs = OS_WINDOWS;
            s_waitingInitialOsDetect = false;
            logPrint("[USB DEVICE] Host PC MOUNTED device (Ready for 1000Hz HID)! Detected OS: Windows (%s)",
                     s_seenMsftDescriptor ? "MSFT100" : "HID LED Sync");
            s_usbDetectionAttempted = true;
            usb_device_check_detection();
            updateSmartAccumulatorProfile();
        } else {
            // Windows caches String Descriptor 0xEE in Registry after first plug-in,
            // so wait 150ms for Windows kbdhid.sys enumeration SET_REPORT (LED sync, ~40ms) before assuming macOS!
            s_waitingInitialOsDetect = true;
        }
    }
    if (s_eventUnmounted) {
        s_eventUnmounted = false;
        // If tud_ready() is still true, this was a transient bus reset or out-of-order event during enumeration
        if (tud_ready()) {
            logPrint("[USB DEVICE] Filtered transient USB bus reset during enumeration (tud_ready is active).");
        } else {
            s_seenMsftDescriptor = false;
            s_seenWindowsLedSync = false;
            s_waitingInitialOsDetect = false;
            s_usbMountTimeMs = 0;
            s_pendingProbeCheck = false;
            s_usbHostOs = -1;
            String oldBoundMac = s_usbBoundMac;
            usb_device_clear_bound_mac();
            s_probeActive = false;
            checkAndResumeAdvertising();
            if (oldBoundMac.length() > 0) {
                logPrint("[USB DEVICE] Host PC UNMOUNTED device! Cleared USB binding & unlocked BLE Whitelist for %s.", oldBoundMac.c_str());
                updateKvmPowerAndRateProfiles(oldBoundMac, true);
                if (monitorCount > 0 && monitors[currentMonitorIndex].mac.equals(oldBoundMac)) {
                    scheduleUsbUnplugFailoverCheck(oldBoundMac);
                }
            } else {
                logPrint("[USB DEVICE] Foreign USB-C PC UNMOUNTED! Returning control to BLE layout.");
                updateKvmPowerAndRateProfiles("", true);
                if (monitorCount > 0 && currentMonitorIndex >= 0 && currentMonitorIndex < monitorCount) {
                    syncPhysicalKeyboardLedsForPc(monitors[currentMonitorIndex].mac);
                }
            }
        }
    }
    if (s_eventSuspended) {
        s_eventSuspended = false;
        s_seenMsftDescriptor = false;
        s_seenWindowsLedSync = false;
        s_waitingInitialOsDetect = false;
        checkAndResumeAdvertising();
        if (s_usbBoundMac.length() > 0) {
            logPrint("[USB DEVICE] USB Bus Suspended (Cable unplugged or PC Sleep) -> Unlocked BLE Whitelist & resuming BLE for %s", s_usbBoundMac.c_str());
            updateKvmPowerAndRateProfiles(s_usbBoundMac, true);
            if (monitorCount > 0 && monitors[currentMonitorIndex].mac.equals(s_usbBoundMac)) {
                scheduleUsbUnplugFailoverCheck(s_usbBoundMac);
            }
        } else {
            logPrint("[USB DEVICE] Foreign USB-C Bus Suspended -> Returning control to BLE layout.");
            updateKvmPowerAndRateProfiles("", true);
            if (monitorCount > 0 && currentMonitorIndex >= 0 && currentMonitorIndex < monitorCount) {
                syncPhysicalKeyboardLedsForPc(monitors[currentMonitorIndex].mac);
            }
        }
    }
    if (s_eventResumed) {
        s_eventResumed = false;
        if (s_usbBoundMac.length() > 0) {
            logPrint("[USB DEVICE] USB Bus Resumed -> Re-activating 1000Hz HID!");
            updateKvmPowerAndRateProfiles("", true);
            ejectUsbBoundBleClient();
        }
    }

    if (s_hasPendingLeds) {
        s_hasPendingLeds = false;
        uint8_t leds = s_pendingLeds;
        logPrint("[USB DEVICE] PC sent keyboard LED state: 0x%02X (Caps: %d, Num: %d, Scroll: %d)",
                 leds, (leds & 0x02) ? 1 : 0, (leds & 0x01) ? 1 : 0, (leds & 0x04) ? 1 : 0);

        // Windows kbdhid.sys always sends SET_REPORT LED state within ~40ms of USB mount (or with Num/Scroll bits 0x05),
        // whereas macOS never sends unsolicited enumeration LED reports and never sets NumLock/ScrollLock.
        bool isEnumWindow = (s_usbMountTimeMs > 0) && ((uint32_t)(millis() - s_usbMountTimeMs) <= 2000);
        bool hasWinOnlyBits = (leds & 0x05) != 0;
        if ((isEnumWindow || hasWinOnlyBits) && s_usbHostOs != OS_WINDOWS) {
            s_seenWindowsLedSync = true;
            s_usbHostOs = OS_WINDOWS;
            if (s_waitingInitialOsDetect) {
                s_waitingInitialOsDetect = false;
                logPrint("[USB DEVICE] Host PC MOUNTED device (Ready for 1000Hz HID)! Detected OS: Windows (HID LED Sync)");
            } else {
                logPrint("[USB DEVICE] Upgraded detected USB Host OS -> Windows (HID LED Sync 0x%02X)!", leds);
            }
            s_usbDetectionAttempted = true;
            usb_device_check_detection();
            updateSmartAccumulatorProfile();
        }

        if (s_ledCallback) {
            s_ledCallback(leds);
        }
    }

    if (s_waitingInitialOsDetect && (uint32_t)(millis() - s_usbMountTimeMs) >= 150) {
        s_waitingInitialOsDetect = false;
        if (s_usbHostOs != OS_WINDOWS) {
            s_usbHostOs = OS_MAC;
        }
        logPrint("[USB DEVICE] Host PC MOUNTED device (Ready for 1000Hz HID)! Detected OS: %s",
                 (s_usbHostOs == OS_WINDOWS) ? "Windows (MSFT100)" : "macOS / Apple HID");
        s_usbDetectionAttempted = true;
        usb_device_check_detection();
        updateSmartAccumulatorProfile();
    }

    // Authoritative hardware state synchronization:
    // If TinyUSB is ready (tud_ready()) and ARDUINO_USB_STARTED_EVENT was missed, initiate 150ms OS detection window once!
    if (s_usbDeviceStarted && tud_ready() && !s_waitingInitialOsDetect) {
        if (s_usbHostOs == -1) {
            if (s_seenMsftDescriptor || s_seenWindowsLedSync) {
                s_usbHostOs = OS_WINDOWS;
            } else if (s_usbMountTimeMs == 0) {
                s_usbMountTimeMs = millis();
                s_waitingInitialOsDetect = true;
            } else {
                s_usbHostOs = OS_MAC;
            }
        }
        if (!s_waitingInitialOsDetect && s_usbBoundMac.length() == 0 && !s_usbDetectionAttempted) {
            s_usbDetectionAttempted = true;
            logPrint("[USB DEVICE] Hardware link ready (1000Hz HID)! Checking layout binding for USB...");
            usb_device_check_detection();
            updateSmartAccumulatorProfile();
        }
    }

    // Execute deferred Echo Probe revert tap safely on Core 1
    if (s_pendingRevertOs != -1) {
        int revOs = s_pendingRevertOs;
        s_pendingRevertOs = -1;
        uint8_t rel[8] = {0};
        if (!s_probeSentRelease) {
            sendUsbKeyboardWaitReady(rel);
            vTaskDelay(pdMS_TO_TICKS(15));
            s_probeSentRelease = true;
        }
        if (revOs == OS_WINDOWS) {
            uint8_t p[8] = {0, 0, 0x47, 0, 0, 0, 0, 0};
            sendUsbKeyboardWaitReady(p);
            vTaskDelay(pdMS_TO_TICKS(20));
            sendUsbKeyboardWaitReady(rel);
        } else if (revOs == OS_MAC) {
            uint8_t p[8] = {0, 0, 0x39, 0, 0, 0, 0, 0};
            sendUsbKeyboardWaitReady(p);
            vTaskDelay(pdMS_TO_TICKS(50));
            sendUsbKeyboardWaitReady(rel);
        }
        updateSmartAccumulatorProfile();
    }

    // Trigger deferred Echo Probe once a Windows BLE client's HidBthLe LED output pipe reports ready
    if (s_pendingProbeCheck && !s_probeActive && (int32_t)(millis() - s_pendingProbeCheckAtMs) >= 0) {
        s_pendingProbeCheck = false;
        if (usb_device_is_connected() && s_usbHostOs == OS_WINDOWS && s_usbBoundMac.length() == 0) {
            logPrint("[USB DETECT] Windows BLE Keyboard LED pipe ready -> Checking USB binding...");
            usb_device_check_detection();
        }
    }

    // Active probe release & timeout handling
    if (s_probeActive) {
        uint32_t elapsed = millis() - s_probeStartTime;
        uint32_t releaseMs = (s_probeTargetOs == OS_MAC) ? 80 : 25;
        if (!s_probeSentRelease && elapsed >= releaseMs) {
            uint8_t rel[8] = {0};
            sendUsbKeyboardWaitReady(rel);
            s_probeSentRelease = true;
        }
        // Timeout after 650ms (accommodates BLE Slave Latency up to 337ms + OS HID round-trip)
        if (elapsed >= 650) {
            int timedOutOs = s_probeTargetOs;
            s_probeActive = false;
            logPrint("[USB DETECT] Probe timeout: No BLE client echoed -> Foreign USB-C Direct Pass-Through (Boundless) active!");
            s_pendingRevertOs = timedOutOs;
        }
    }
}

void usb_device_stop() {
    if (!s_usbDeviceStarted) return;
    logPrint("[USB DEVICE] Stopping TinyUSB HID...");
    s_usbAbs.end();
    s_usbConsumer.end();
    s_usbKeyboard.end();
    s_usbMouse.end();
    s_usbDeviceStarted = false;
}

bool usb_device_is_connected() {
    return s_usbDeviceStarted && tud_ready();
}

static int16_t s_pendingDx = 0;
static int16_t s_pendingDy = 0;
static int8_t  s_pendingWheel = 0;
static int8_t  s_pendingPan = 0;
static uint8_t s_transmittedButtons = 0;

void usb_device_flush_mouse() {
    if (!s_usbDeviceStarted || !tud_ready() || !tud_hid_n_ready(0)) return;
    bool buttonsChanged = (s_lastButtons != s_transmittedButtons);
    if (!buttonsChanged && s_pendingDx == 0 && s_pendingDy == 0 && s_pendingWheel == 0 && s_pendingPan == 0) return;

    int8_t curX = (int8_t)constrain(s_pendingDx, -127, 127);
    int8_t curY = (int8_t)constrain(s_pendingDy, -127, 127);
    int8_t curWheel = (int8_t)constrain(s_pendingWheel, -127, 127);
    int8_t curPan = (int8_t)constrain(s_pendingPan, -127, 127);

    uint8_t mouseReport[5] = {
        s_lastButtons,
        (uint8_t)curX,
        (uint8_t)curY,
        (uint8_t)curWheel,
        (uint8_t)curPan
    };

    if (tud_hid_n_report(0, REPORT_ID_MOUSE, mouseReport, sizeof(mouseReport))) {
        s_pendingDx -= curX;
        s_pendingDy -= curY;
        s_pendingWheel -= curWheel;
        s_pendingPan -= curPan;
        s_transmittedButtons = s_lastButtons;
    }
}

void usb_device_send_mouse(uint8_t buttons, int16_t dx, int16_t dy, int8_t wheel, int8_t pan) {
    if (!s_usbDeviceStarted || !tud_ready()) return;

    s_pendingDx += dx;
    s_pendingDy += dy;
    s_pendingWheel += wheel;
    s_pendingPan += pan;
    s_lastButtons = buttons;

    usb_device_flush_mouse();
}

void usb_device_send_keyboard(const uint8_t* rep8) {
    if (!s_usbDeviceStarted || !tud_ready() || !rep8) return;
    tud_hid_n_report(0, REPORT_ID_KEYBOARD, rep8, 8);
}

void usb_device_send_consumer(uint16_t usage) {
    if (!s_usbDeviceStarted || !tud_ready()) return;
    tud_hid_n_report(0, REPORT_ID_MEDIA, &usage, sizeof(usage));
}

void usb_device_send_mac_abs(const uint8_t* rep5) {
    if (!s_usbDeviceStarted || !tud_ready() || !rep5) return;
    tud_hid_n_report(0, REPORT_ID_MAC_ABS, rep5, 5);
}

void usb_device_send_win_abs(const uint8_t* rep4) {
    if (!s_usbDeviceStarted || !tud_ready() || !rep4) return;
    tud_hid_n_report(0, REPORT_ID_WIN_ABS, rep4, 4);
}

#endif
