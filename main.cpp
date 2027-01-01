#include <Arduino.h>
#include <Preferences.h>
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>

#include "kvm_types.h"
#include "hid_descriptors.h"
#include "kvm_config.h"
#include "cursor_engine.h"
#include "keyboard_engine.h"
#include "cmd_processor.h"
#include "ble_server.h"
#include "ble_central.h"
#include "logi_bolt.h"
#include "usb_manager.h"
#include "led_indicator.h"
#include "boot_button.h"
#include "log_manager.h"

Preferences preferences;

// NVS Flash Storage Constants
const char* NVS_NAMESPACE = "kvm_config";
const char* NVS_KEY_ACT_LAYOUT_ID = "actLayoutId";
const char* NVS_KEY_MOUSE_MAC     = "mouseMac";
const char* NVS_KEY_MOUSE_NAME    = "mouseName";
const char* NVS_KEY_KB_MAC        = "keyboardMac";
const char* NVS_KEY_KB_NAME       = "keyboardName";
const char* NVS_KEY_TEXT_CONV     = "textConv";
const char* NVS_KEY_LANG_SWITCH   = "langSwitch";
const char* NVS_KEY_EDGE_TRANS    = "edgeTrans";
const char* NVS_KEY_FOREIGN_KA    = "usbKA";
const char* NVS_KEY_LOG_FS        = "log";
const char* NVS_KEY_DEV_NAME      = "name";
const char* NVS_KEY_LOCK_MODE     = "lock";
const char* NVS_KEY_BLE_PIN       = "blePin";
const char* NVS_KEY_WEB_PASS      = "webPass";

bool g_textConverterEnabled = true;
uint8_t g_languageSwitch = 0; // 0 = Ctrl+Shift, 1 = Alt+Shift
String g_edgeTransition = "";
bool g_foreignKeepAlive = false;
bool g_littleFsLogEnabled = true;
String g_deviceNameSuffix = BLE_DEVICE_NAME_DEFAULT_SUFFIX;
uint8_t g_lockMode = 0; // 0 = 1-tap locks all PCs (default), 1 = 1-tap active PC / double-tap all PCs
uint32_t g_blePairingPin = DEFAULT_BLE_PAIRING_PIN;
String g_webBlePassphrase = DEFAULT_WEB_BLE_AUTH_PASSPHRASE;

String getFullBleDeviceName() {
    return String(BLE_DEVICE_NAME_PREFIX) + (g_deviceNameSuffix.length() > 0 ? g_deviceNameSuffix : BLE_DEVICE_NAME_DEFAULT_SUFFIX);
}

String firstConnectedPcMac = "";
bool isCalibrated = false;

MonitorConfig monitors[MAX_MONITORS];
int monitorCount = 0;

// --- BLE Peripheral (Server) Variables ---
NimBLEServer* pServer = nullptr;
NimBLEHIDDevice* hidDevice = nullptr;
NimBLECharacteristic* inputChar = nullptr;
NimBLECharacteristic* absInputChar = nullptr;
NimBLECharacteristic* macAbsInputChar = nullptr;
NimBLECharacteristic* keyboardInputChar = nullptr;
NimBLECharacteristic* keyboardOutputChar = nullptr;
NimBLECharacteristic* mediaInputChar = nullptr;
NimBLERemoteCharacteristic* pKbLedChar = nullptr;
NimBLERemoteCharacteristic* pKbBootLedChar = nullptr;

// Config Characteristics
NimBLECharacteristic* configTxChar = nullptr;
NimBLECharacteristic* configRxChar = nullptr;

bool isWebBleAuthenticated = false;
String currentAuthNonce = "";
std::vector<String> bleCmdQueue;

KVMClient kvmClients[MAX_SUPPORTED_KVM_CLIENTS];
NonKvmClient nonKvmClients[MAX_NON_KVM_CLIENTS];

// Virtual Cursor Position & State
long virtualX = 0;
long virtualY = 0;
int currentMonitorIndex = 0;

// Central Target Variables
String targetMouseMac = "";
String targetMouseName = "";
bool isScanningForMice = false;
bool mouseConnected = false;
bool doConnectMouse = false;

String targetKeyboardMac = "";
String targetKeyboardName = "";
bool kbConnected = false;
bool doConnectKeyboard = false;

volatile uint32_t lastConfigActivityTime = 0;

// Dual-Core FreeRTOS Input Queue Handle
QueueHandle_t g_inputEventQueue = nullptr;

// Fast decoding helper for Logitech standard 12-bit HID mouse reports
static inline bool decodeMouseRaw(const uint8_t* pData, size_t length, uint8_t& buttons, int16_t& dx, int16_t& dy, int8_t& scroll, int8_t& hScroll) {
    if (!pData || length < 6) return false;
    buttons = pData[0] & 0x1F;
    dx = pData[2] | ((pData[3] & 0x0F) << 8);
    if (dx & 0x800) dx |= 0xF000;
    dy = (pData[3] >> 4) | (pData[4] << 4);
    if (dy & 0x800) dy |= 0xF000;
    scroll = (int8_t)pData[5];
    hScroll = (length > 6) ? (int8_t)pData[6] : 0;
    return true;
}

// Dedicated KVM processing task pinned to Core 1 (APP CPU) with Event Coalescing & Smart Accumulator
static void kvmEngineTask(void* pvParameters) {
    InputEvent ev;
    static int32_t s_accumDx = 0;
    static int32_t s_accumDy = 0;
    static uint8_t s_accumPackets = 0;
    static uint8_t s_lastButtons = 0;

    while (true) {
        TickType_t waitTicks = (s_accumPackets > 0 && !g_smartAccumConfig.bypass)
                                ? pdMS_TO_TICKS(g_smartAccumConfig.minIntervalMs > 0 ? g_smartAccumConfig.minIntervalMs : 10)
                                : portMAX_DELAY;

        if (xQueueReceive(g_inputEventQueue, &ev, waitTicks) == pdTRUE) {
            switch (ev.type) {
                case INPUT_EVENT_MOUSE_RAW:     // BLE mouse
                case INPUT_EVENT_MOUSE_MOVE: {  // Logi Bolt
                    uint8_t buttons = 0;
                    int32_t totalDx = 0;
                    int32_t totalDy = 0;
                    int32_t totalScroll = 0;
                    int32_t totalHScroll = 0;

                    if (ev.type == INPUT_EVENT_MOUSE_RAW) {
                        int16_t dx = 0, dy = 0;
                        int8_t scroll = 0, hScroll = 0;
                        if (!decodeMouseRaw(ev.raw, ev.length, buttons, dx, dy, scroll, hScroll)) break;
                        totalDx = dx;
                        totalDy = dy;
                        totalScroll = scroll;
                        totalHScroll = hScroll;
                    } else { // INPUT_EVENT_MOUSE_MOVE
                        buttons = ev.mouse.buttons;
                        totalDx = ev.mouse.dx;
                        totalDy = ev.mouse.dy;
                        totalScroll = ev.mouse.scroll;
                        totalHScroll = ev.mouse.hScroll;
                    }

                    // Event Coalescing: Drain & sum all contiguous pending mouse events with identical button state
                    InputEvent nextEv;
                    while (xQueuePeek(g_inputEventQueue, &nextEv, 0) == pdTRUE) {
                        if (nextEv.type == INPUT_EVENT_MOUSE_RAW) {
                            uint8_t nextButtons = 0;
                            int16_t nextDx = 0, nextDy = 0;
                            int8_t nextScroll = 0, nextHScroll = 0;
                            if (decodeMouseRaw(nextEv.raw, nextEv.length, nextButtons, nextDx, nextDy, nextScroll, nextHScroll)) {
                                if (nextButtons == buttons) {
                                    xQueueReceive(g_inputEventQueue, &nextEv, 0); // Pop consumed event
                                    totalDx += nextDx;
                                    totalDy += nextDy;
                                    totalScroll += nextScroll;
                                    totalHScroll += nextHScroll;
                                    continue;
                                }
                            }
                        } else if (nextEv.type == INPUT_EVENT_MOUSE_MOVE) {
                            if (nextEv.mouse.buttons == buttons) {
                                xQueueReceive(g_inputEventQueue, &nextEv, 0); // Pop consumed event
                                totalDx += nextEv.mouse.dx;
                                totalDy += nextEv.mouse.dy;
                                totalScroll += nextEv.mouse.scroll;
                                totalHScroll += nextEv.mouse.hScroll;
                                continue;
                            }
                        }
                        // Stop coalescing if next event is keyboard or mouse with different button state
                        break;
                    }

                    int16_t clampedDx = (int16_t)constrain(totalDx, -32767, 32767);
                    int16_t clampedDy = (int16_t)constrain(totalDy, -32767, 32767);
                    int8_t clampedScroll = (int8_t)constrain(totalScroll, -127, 127);
                    int8_t clampedHScroll = (int8_t)constrain(totalHScroll, -127, 127);

                    // Smart Zero-Overhead Rate Matcher
                    if (g_smartAccumConfig.bypass) {
                        // Scenario 2: Mouse and PC speed matched (or PC faster) -> 1:1 Direct pass-through
                        if (s_accumPackets > 0) {
                            // Flush any leftover accumulated residue if mode just transitioned to bypass
                            clampedDx = (int16_t)constrain((int32_t)clampedDx + s_accumDx, -32767, 32767);
                            clampedDy = (int16_t)constrain((int32_t)clampedDy + s_accumDy, -32767, 32767);
                            s_accumDx = 0;
                            s_accumDy = 0;
                            s_accumPackets = 0;
                        }
                        s_lastButtons = buttons;
                        updateVirtualCursorAndSend(buttons, clampedDx, clampedDy, clampedScroll, clampedHScroll);
                    } else {
                        // Scenario 1: Mouse is faster than PC -> Smart Accumulator active
                        s_accumDx += clampedDx;
                        s_accumDy += clampedDy;
                        s_accumPackets++;

                        bool buttonChanged = (buttons != s_lastButtons);
                        bool hasScroll = (clampedScroll != 0 || clampedHScroll != 0);
                        bool ratioReached = (s_accumPackets >= g_smartAccumConfig.ratio);

                        s_lastButtons = buttons;

                        if (buttonChanged || hasScroll || ratioReached) {
                            int16_t sendDx = (int16_t)constrain(s_accumDx, -32767, 32767);
                            int16_t sendDy = (int16_t)constrain(s_accumDy, -32767, 32767);
                            s_accumDx = 0;
                            s_accumDy = 0;
                            s_accumPackets = 0;
                            updateVirtualCursorAndSend(buttons, sendDx, sendDy, clampedScroll, clampedHScroll);
                        }
                    }
                    break;
                }
                case INPUT_EVENT_KEYBOARD_RAW:
                    processKeyboardEvent(ev.charHandle, ev.raw, ev.length);
                    break;
            }
        } else {
            // Queue timeout expired while mouse movement was pending in accumulator
            if (s_accumPackets > 0 && !g_smartAccumConfig.bypass) {
                int16_t sendDx = (int16_t)constrain(s_accumDx, -32767, 32767);
                int16_t sendDy = (int16_t)constrain(s_accumDy, -32767, 32767);
                s_accumDx = 0;
                s_accumDy = 0;
                s_accumPackets = 0;
                updateVirtualCursorAndSend(s_lastButtons, sendDx, sendDy, 0, 0);
            }
        }
    }
}

static SemaphoreHandle_t s_logMutex = nullptr;
static SemaphoreHandle_t s_kvmClientsMutex = nullptr;
static const int MAX_KB_PIN_ATTEMPTS = 3;
static volatile uint32_t s_pendingKbPasskey = 0;
static volatile bool s_sendKbPinPending = false;
static volatile bool s_kbPasskeyPromptActive = false;
static volatile int s_kbPinFailCount = 0;
static volatile int8_t s_pendingKbPairEvent = 0; // 1 = OK, 2 = RETRY, 3 = ABORT

void resetWebKbPairingAttempts() {
    s_kbPinFailCount = 0;
    s_kbPasskeyPromptActive = false;
    s_sendKbPinPending = false;
    s_pendingKbPairEvent = 0;
}

void notifyWebKbPasskeyPrompt(uint32_t passkey) {
    s_pendingKbPasskey = passkey;
    s_kbPasskeyPromptActive = true;
    s_pendingKbPairEvent = 0;
    s_sendKbPinPending = true;
}

void notifyWebKbPairSuccess() {
    bool wasPrompted = s_kbPasskeyPromptActive || (s_kbPinFailCount > 0);
    s_kbPasskeyPromptActive = false;
    s_kbPinFailCount = 0;
    if (wasPrompted) {
        s_pendingKbPairEvent = 1;
    }
}

bool handleWebKbPairFailure(bool& outShouldAbort) {
    outShouldAbort = false;
    if (!s_kbPasskeyPromptActive) {
        return false;
    }
    s_kbPasskeyPromptActive = false;
    s_kbPinFailCount++;
    if (s_kbPinFailCount >= MAX_KB_PIN_ATTEMPTS) {
        outShouldAbort = true;
        s_pendingKbPairEvent = 3;
    } else {
        s_pendingKbPairEvent = 2;
    }
    return true;
}

static void processPendingKbPairNotifications() {
    if (s_sendKbPinPending) {
        s_sendKbPinPending = false;
        uint32_t pin = s_pendingKbPasskey;
        int attemptNum = s_kbPinFailCount + 1;
        if (attemptNum > MAX_KB_PIN_ATTEMPTS) attemptNum = MAX_KB_PIN_ATTEMPTS;
        String kbName = targetKeyboardName.length() > 0 ? targetKeyboardName : String("BLE Keyboard");
        char msg[112];
        snprintf(msg, sizeof(msg), "KB_PAIR_PIN %06lu %d/%d %s",
                 (unsigned long)pin, attemptNum, MAX_KB_PIN_ATTEMPTS, kbName.c_str());
        sendConfigResponse(String(msg));
    }
    if (s_pendingKbPairEvent != 0) {
        int8_t ev = s_pendingKbPairEvent;
        s_pendingKbPairEvent = 0;
        if (ev == 1) {
            sendConfigResponse("KB_PAIR_OK");
        } else if (ev == 2) {
            char retryMsg[48];
            snprintf(retryMsg, sizeof(retryMsg), "KB_PAIR_RETRY %d/%d", (int)s_kbPinFailCount, MAX_KB_PIN_ATTEMPTS);
            sendConfigResponse(String(retryMsg));
        } else if (ev == 3) {
            s_kbPinFailCount = 0;
            sendConfigResponse("OK_UNBIND_KEYBOARD");
            sendConfigResponse("KB_PAIR_ABORT");
        }
    }
}

void serialWriteLocked(const uint8_t* data, size_t len) {
    if (!data || len == 0) return;
    bool locked = (s_logMutex && !xPortInIsrContext() && xSemaphoreTake(s_logMutex, pdMS_TO_TICKS(1000)) == pdTRUE);
    Serial.write(data, len);
    if (locked) xSemaphoreGive(s_logMutex);
}

bool lockKvmClients(uint32_t timeoutMs) {
    if (!s_kvmClientsMutex || xPortInIsrContext()) return false;
    return (xSemaphoreTake(s_kvmClientsMutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE);
}

void unlockKvmClients() {
    if (s_kvmClientsMutex && !xPortInIsrContext()) {
        xSemaphoreGive(s_kvmClientsMutex);
    }
}

void logPrint(const char* format, ...) {
    char buffer[410];
    const size_t maxTextSize = sizeof(buffer) - 2; // Reserve 2 bytes for trailing "\r\n"
    log_manager_format_timestamp(buffer, maxTextSize);
    size_t offset = strlen(buffer);

    va_list args;
    va_start(args, format);
    va_list argsCopy;
    va_copy(argsCopy, args);
    int needed = vsnprintf(buffer + offset, maxTextSize - offset, format, args);
    va_end(args);

    if (needed >= 0 && (offset + (size_t)needed) >= maxTextSize) {
        size_t msgLen = (size_t)needed;
        char* dynMsg = (char*)malloc(msgLen + 1);
        if (dynMsg) {
            vsnprintf(dynMsg, msgLen + 1, format, argsCopy);
            va_end(argsCopy);

            bool locked = (s_logMutex && !xPortInIsrContext() && xSemaphoreTake(s_logMutex, pdMS_TO_TICKS(1000)) == pdTRUE);

            // Stream long log lines as ONE unbroken line in <= 320-byte chunks (single timestamp at start,
            // single '\n' at end) with backpressure so the 4 KB BLE Live ring buffer never overflows.
            const size_t CHUNK_SIZE = 320;
            for (size_t pos = 0; pos < msgLen; pos += CHUNK_SIZE) {
                size_t partLen = (msgLen - pos > CHUNK_SIZE) ? CHUNK_SIZE : (msgLen - pos);
                bool isFirst = (pos == 0);
                bool isLast = (pos + partLen >= msgLen);

                if (log_manager_is_ble_live() && !xPortInIsrContext()) {
                    for (int w = 0; w < 10 && log_manager_ble_live_free_bytes() < 1024; w++) {
                        vTaskDelay(pdMS_TO_TICKS(50));
                    }
                }

                size_t chunkLen = 0;
                if (isFirst) {
                    memcpy(buffer + offset, dynMsg, partLen);
                    chunkLen = offset + partLen;
                } else {
                    memcpy(buffer, dynMsg + pos, partLen);
                    chunkLen = partLen;
                }
                log_manager_append_chunk(buffer, chunkLen, isFirst, isLast);
                if (isLast) {
                    buffer[chunkLen++] = '\r';
                    buffer[chunkLen++] = '\n';
                }
                Serial.write((const uint8_t*)buffer, chunkLen);
            }

            if (locked) xSemaphoreGive(s_logMutex);
            free(dynMsg);
            return;
        }
    }
    va_end(argsCopy);

    size_t len = strlen(buffer);
    bool locked = (s_logMutex && !xPortInIsrContext() && xSemaphoreTake(s_logMutex, pdMS_TO_TICKS(1000)) == pdTRUE);
    log_manager_append_line(buffer);
    buffer[len] = '\r';
    buffer[len + 1] = '\n';
    Serial.write((const uint8_t*)buffer, len + 2);
    if (locked) xSemaphoreGive(s_logMutex);
}

void setup() {
    Serial.setRxBufferSize(16384);
    Serial.begin(115200);
    delay(2000);

    s_logMutex = xSemaphoreCreateMutex();
    s_kvmClientsMutex = xSemaphoreCreateMutex();
    log_manager_init();
    
    logPrint("--- ESP32 KVM Switcher Started (Firmware v%d) ---", FIRMWARE_VERSION);

    // Initialize FreeRTOS event queue and start dedicated KVM engine on Core 1 (Priority 10)
    g_inputEventQueue = xQueueCreate(64, sizeof(InputEvent));
    xTaskCreatePinnedToCore(kvmEngineTask, "kvm_engine", 4096, NULL, 10, NULL, 1);
    logPrint("[CORE CONFIG] Core 0: NimBLE Radio Stack | Core 1: KVM Engine Task (Pri 10)");

    led_indicator_init();
    boot_button_init();

    // Preload custom device name before USB & BLE initialization
    preferences.begin(NVS_NAMESPACE, true);
    g_deviceNameSuffix = preferences.isKey(NVS_KEY_DEV_NAME)
                             ? preferences.getString(NVS_KEY_DEV_NAME, BLE_DEVICE_NAME_DEFAULT_SUFFIX)
                             : String(BLE_DEVICE_NAME_DEFAULT_SUFFIX);
    if (g_deviceNameSuffix.length() == 0) g_deviceNameSuffix = BLE_DEVICE_NAME_DEFAULT_SUFFIX;
    preferences.end();

    usb_manager_init();
    loadConfiguration();
    
    initBleServer();

    // If target devices are bound, start persistent background reconnect task
    startHostReconnectTask();
}

static void maskJsonStringField(String& s, const char* keyName) {
    String needle = String("\"") + keyName + "\":\"";
    int start = 0;
    while ((start = s.indexOf(needle, start)) != -1) {
        int valStart = start + needle.length();
        int valEnd = valStart;
        while (valEnd < (int)s.length()) {
            if (s[valEnd] == '\\' && valEnd + 1 < (int)s.length()) {
                valEnd += 2;
                continue;
            }
            if (s[valEnd] == '"') break;
            valEnd++;
        }
        s = s.substring(0, valStart) + "******" + s.substring(valEnd);
        start = valStart + 6;
    }
}

static String redactSensitiveCmdForLog(const String& cmd) {
    if (!cmd.startsWith("SAVE_CONFIG ")) return cmd;
    if (cmd.indexOf("\"blePin\"") == -1 && cmd.indexOf("\"webPass\"") == -1) return cmd;
    String safe = cmd;
    maskJsonStringField(safe, "blePin");
    maskJsonStringField(safe, "webPass");
    return safe;
}

void loop() {
    boot_button_loop();
    checkWebServiceTimeout();
    led_indicator_loop();
    usb_manager_loop();
    checkWindowsCtrlShiftDwell();

    // Smart Web Grace Period Watchdog: disconnects unconfigured PCs after 45s
    static uint32_t lastGraceCheck = 0;
    if (millis() - lastGraceCheck > 500) {
        lastGraceCheck = millis();
        checkWebGracePeriod();
    }

    // Smart Keep-Alive Watchdog: sends 60s micro-jiggle to background PCs with keepAlive enabled
    checkKeepAlive();

    executePendingSave();
    processPendingKbPairNotifications();

    String cmd;
    if (dequeueBleCommand(cmd)) {
        if (!cmd.equals("PING")) {
            String safeLog = redactSensitiveCmdForLog(cmd);
            logPrint("[BLE RX CMD]: %s", safeLog.c_str());
        }
        processCommand(cmd, true); // isBleSource = true (requires g_webBlePassphrase)
    }

    if (doConnectMouse) {
        doConnectMouse = false;
        xTaskCreate([](void* param) {
            connectToMouse();
            vTaskDelete(NULL);
        }, "mouseConnTask", 4096, NULL, 5, NULL);
    }

    if (doConnectKeyboard) {
        doConnectKeyboard = false;
        xTaskCreate([](void* param) {
            connectToKeyboard();
            vTaskDelete(NULL);
        }, "kbConnTask", 4096, NULL, 5, NULL);
    }

    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        if (input.length() > 0) {
            String safeLog = redactSensitiveCmdForLog(input);
            logPrint("[UART RX CMD]: %s", safeLog.c_str());
            processCommand(input, false);
        }
    }
}
