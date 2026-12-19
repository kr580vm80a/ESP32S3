#pragma once

#include <Arduino.h>
#include <Preferences.h>
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include "nimble/nimble/host/include/host/ble_gap.h"

#define BLE_DEVICE_NAME_PREFIX "esp "
#define BLE_DEVICE_NAME_DEFAULT_SUFFIX "test"
#define BLE_DEVICE_NAME_MAX_SUFFIX_LEN 14
#define FIRMWARE_VERSION 109
#define KEEPALIVE_INTERVAL_SEC 60
#define KEEPALIVE_INTERVAL_MS (KEEPALIVE_INTERVAL_SEC * 1000)
#define KEYBOARD_LOG false

// Bluetooth SIG HID Appearance Definitions (KVM Keyboard & Mouse)
#ifndef GENERIC_HID
#define GENERIC_HID        0x03C0
#define HID_KEYBOARD       0x03C1
#define HID_MOUSE          0x03C2
#endif

// Dual-Core Input Event Queue Definitions
enum InputEventType : uint8_t {
    INPUT_EVENT_MOUSE_RAW = 0,
    INPUT_EVENT_MOUSE_MOVE = 1,
    INPUT_EVENT_KEYBOARD_RAW = 2
};

struct InputEvent {
    InputEventType type;
    uint16_t charHandle;
    uint8_t length;
    union {
        uint8_t raw[24];
        struct {
            uint8_t buttons;
            int16_t dx;
            int16_t dy;
            int8_t scroll;
            int8_t hScroll;
        } mouse;
    };
};

extern QueueHandle_t g_inputEventQueue;

// NVS Flash Storage Constants
extern const char* NVS_NAMESPACE;
extern const char* NVS_KEY_ACT_LAYOUT_ID;
extern const char* NVS_KEY_LAYOUTS;
extern const char* NVS_KEY_CLIENTS;
extern const char* NVS_KEY_MOUSE_MAC;
extern const char* NVS_KEY_MOUSE_NAME;
extern const char* NVS_KEY_KB_MAC;
extern const char* NVS_KEY_KB_NAME;
extern const char* NVS_KEY_TEXT_CONV;
extern const char* NVS_KEY_LANG_SWITCH;
extern const char* NVS_KEY_EDGE_TRANS;
extern const char* NVS_KEY_FOREIGN_KA;
extern const char* NVS_KEY_LOG_FS;
extern const char* NVS_KEY_DEV_NAME;
extern const char* NVS_KEY_LOCK_MODE;

// Settings
extern bool g_textConverterEnabled;
extern uint8_t g_languageSwitch;
extern String g_edgeTransition;
extern bool g_foreignKeepAlive;
extern bool g_littleFsLogEnabled;
extern String g_deviceNameSuffix;
extern uint8_t g_lockMode;

String getFullBleDeviceName();

enum os {
    OS_WINDOWS = 0,
    OS_MAC = 1,
    OS_ANDROID = 2
};

// Structure to store monitor configuration
struct MonitorConfig {
    int id = 1;
    String name;
    int x;
    int y;
    int width;
    int height;
    String mac;
    int os = OS_WINDOWS;
    int scale = 100;
    bool isPrimary = false;
    int keepAlive = 0;
};

#define MAX_MONITORS 10
extern MonitorConfig monitors[MAX_MONITORS];
extern int monitorCount;

// --- Security & Authentication Constants ---
#define BLE_PAIRING_PIN             123456           // Static 6-digit PIN code for PC Bluetooth pairing
#define WEB_BLE_AUTH_PASSPHRASE     "esp32s3"        // Passphrase required for Web Bluetooth browser access

#define CONN_HANDLE_USB_DEVICE      0xFFFE           // Virtual connection handle for wired USB-C PC/Mac
#define MAX_SUPPORTED_KVM_CLIENTS 10 // Saved KVM client slots in NVS (active BLE links still capped by maxAllowedPcConnections)
struct KVMClient {
    uint16_t conn_id = BLE_HS_CONN_HANDLE_NONE;
    String mac = "";
    String name = "";
    bool active = false;
    bool isTurbo = false;
    bool isHandshaking = false;
    bool hidSubscribed = false;
    uint32_t handshakeStartMs = 0;
    uint8_t ledState = 0; // Saved keyboard LED state (Caps/Num/Scroll) for this PC
    uint32_t lastParamUpdateMs = 0; // Debounce duplicate updateConnParams calls
};
extern KVMClient kvmClients[MAX_SUPPORTED_KVM_CLIENTS];

// Dedicated tracking for non-KVM / Web Bluetooth connections
struct NonKvmClient {
    uint16_t conn_id = BLE_HS_CONN_HANDLE_NONE;
    String mac = "";
    uint32_t connectedTimeMs = 0;
    bool isWebConfig = false;
};
#define MAX_NON_KVM_CLIENTS 2
extern NonKvmClient nonKvmClients[MAX_NON_KVM_CLIENTS];

// Virtual Cursor Position & State
extern long virtualX;
extern long virtualY;
extern int currentMonitorIndex;

// Global BLE Server & HID Characteristics
extern NimBLEServer* pServer;
extern NimBLEHIDDevice* hidDevice;
extern NimBLECharacteristic* inputChar;
extern NimBLECharacteristic* absInputChar;
extern NimBLECharacteristic* macAbsInputChar;
extern NimBLECharacteristic* keyboardInputChar;
extern NimBLECharacteristic* keyboardOutputChar;
extern NimBLECharacteristic* mediaInputChar;
extern NimBLERemoteCharacteristic* pKbLedChar;
extern NimBLERemoteCharacteristic* pKbBootLedChar;

// Config Characteristics
extern NimBLECharacteristic* configTxChar;
extern NimBLECharacteristic* configRxChar;

// Preferences & Target Devices
extern Preferences preferences;
extern String targetMouseMac;
extern String targetMouseName;
// Keyboard Central Variables
extern String targetKeyboardMac;
extern String targetKeyboardName;
extern bool mouseConnected;
extern bool kbConnected;
extern bool doConnectMouse;
extern bool doConnectKeyboard;
extern bool isScanningForMice;

// Web Bluetooth Auth & State
extern bool isWebBleAuthenticated;
extern String currentAuthNonce;
extern volatile uint32_t lastConfigActivityTime;
extern std::vector<String> bleCmdQueue;

// Common KVM / BLE helpers
void sendHidReport(NimBLECharacteristic* pChar, uint16_t connHandle, const uint8_t* report, size_t length);
uint16_t getTargetConnHandle(const String& targetMac);
int getActiveClientOs();
String getMonDisplayName(int idx);
bool isMacInActiveLayout(const String& mac);
bool isKnownKvmClient(const String& mac);
bool isAnyPcHandshaking();
int getActiveLayoutPcCount();
int getConnectedLayoutPcCount();
int getLayoutBlePcCountByOs(int targetOs);
int getConnectedLayoutBlePcCountByOs(int targetOs);
String getKvmClientNameByMac(const String& mac);
const char* getOsDisplayName(int os);
bool isForeignUsbOverrideActive();
bool isBoundlessModeActive();
bool isConfigModeActive();
void updateKvmPowerAndRateProfiles(String activeMac = "", bool force = false);
void checkAndResumeAdvertising();
void markClientAsWebConfig(uint16_t connHandle);
void checkWebGracePeriod();
void checkKeepAlive();
extern volatile uint32_t g_lastUserActivityMs;
void syncPhysicalKeyboardLedsForPc(const String& targetMac);

// Smart Rate-Matching Accumulator definitions
struct SmartAccumulatorConfig {
    bool bypass;            // true = direct pass-through (1:1), 0 latency
    uint8_t ratio;          // packet ratio (e.g. 1, 2, 4...)
    uint32_t minIntervalMs; // timeout threshold (e.g. 7ms, 14ms, 29ms)
};
extern volatile SmartAccumulatorConfig g_smartAccumConfig;
void updateSmartAccumulatorProfile();
uint16_t getBleMouseConnItvl();
uint16_t getActivePcConnItvl();

// BLE Host / Central helpers
void startHostReconnectTask();
bool connectToMouse();
bool connectToKeyboard();
bool isHostConnectingPeripheral();
void disconnectMouse();
void disconnectKeyboard();
void triggerDeviceDiscoveryScan();

// Command Processor helpers
void sendConfigResponse(const String& response);
void processCommand(String input, bool isBleSource = false);
String calculateSha256(const String& input);

// Logging
void logPrint(const char* format, ...);

