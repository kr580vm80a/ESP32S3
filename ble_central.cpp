#include "ble_central.h"
#include "ble_server.h"
#include "cursor_engine.h"
#include "keyboard_engine.h"
#include "cmd_processor.h"
#include "kvm_config.h"
#include "logi_bolt.h"
#include <ArduinoJson.h>

// --- BLE Host (Central) Functions ---

static bool isConnectingToMouse = false;
static volatile bool s_mouseTaskRunning = false;
static SemaphoreHandle_t s_mouseConnMutex = nullptr;
static NimBLEClient* pMouseClient = nullptr;
static NimBLEAdvertisedDevice* advDevice = nullptr;

static bool isConnectingToKeyboard = false;
static volatile bool s_kbTaskRunning = false;
static SemaphoreHandle_t s_kbConnMutex = nullptr;
static SemaphoreHandle_t s_centralGapMutex = nullptr;
static NimBLEClient* pKbClient = nullptr;
static NimBLEAdvertisedDevice* advKbDevice = nullptr;

static NimBLEUUID hidServiceUUID("1812");
static NimBLEUUID reportCharUUID("2a4d");

static JsonDocument scannedMiceDoc;
static TaskHandle_t hostScanTaskHandle = NULL;

struct KnownPeripheralAddrType {
    char mac[18];
    uint8_t addrType;
    bool valid;
};
static KnownPeripheralAddrType s_knownAddrTypes[16] = {};
static uint8_t s_knownAddrWriteIdx = 0;

static void rememberPeripheralAddrType(const String& mac, uint8_t addrType) {
    if (mac.length() != 17) return;
    for (int i = 0; i < 16; i++) {
        if (s_knownAddrTypes[i].valid && mac.equalsIgnoreCase(s_knownAddrTypes[i].mac)) {
            s_knownAddrTypes[i].addrType = addrType;
            return;
        }
    }
    strncpy(s_knownAddrTypes[s_knownAddrWriteIdx].mac, mac.c_str(), 17);
    s_knownAddrTypes[s_knownAddrWriteIdx].mac[17] = '\0';
    s_knownAddrTypes[s_knownAddrWriteIdx].addrType = addrType;
    s_knownAddrTypes[s_knownAddrWriteIdx].valid = true;
    s_knownAddrWriteIdx = (s_knownAddrWriteIdx + 1) % 16;
}

// Resolves BLE address type (0 = Public, 1 = Random) from:
// 1) Exact advertisement packet seen during SCAN_DEVICES / background scan
// 2) Existing NimBLE NVS bond database
// 3) Bluetooth Core Spec Vol 6 Part B §1.3.2.1 MSB bits (top 2 bits '11' = Static Random >= 0xC0, '01' = RPA)
static uint8_t resolveBestBleAddrType(const String& mac, bool& outExact) {
    outExact = false;
    if (mac.length() < 17) return BLE_ADDR_PUBLIC;

    for (int i = 0; i < 16; i++) {
        if (s_knownAddrTypes[i].valid && mac.equalsIgnoreCase(s_knownAddrTypes[i].mac)) {
            outExact = true;
            return s_knownAddrTypes[i].addrType;
        }
    }
    if (NimBLEDevice::isBonded(NimBLEAddress(mac.c_str(), BLE_ADDR_RANDOM))) {
        outExact = true;
        return BLE_ADDR_RANDOM;
    }
    if (NimBLEDevice::isBonded(NimBLEAddress(mac.c_str(), BLE_ADDR_PUBLIC))) {
        outExact = true;
        return BLE_ADDR_PUBLIC;
    }

    uint8_t firstByte = (uint8_t)strtol(mac.substring(0, 2).c_str(), NULL, 16);
    uint8_t topBits = firstByte & 0xC0;
    if (topBits == 0xC0 || topBits == 0x40) {
        return BLE_ADDR_RANDOM;
    }
    return BLE_ADDR_PUBLIC;
}

static bool isSameDeviceMacPrefix(const String& mac1, const String& mac2, int maxLastByteDiff = 3) {
    if (mac1.length() < 17 || mac2.length() < 17) return false;
    if (!mac1.substring(0, 15).equals(mac2.substring(0, 15))) {
        return false;
    }
    int b1 = (int)strtol(mac1.substring(15, 17).c_str(), NULL, 16);
    int b2 = (int)strtol(mac2.substring(15, 17).c_str(), NULL, 16);
    return abs(b1 - b2) <= maxLastByteDiff;
}

class ScanCallbacks : public NimBLEAdvertisedDeviceCallbacks {
    void onResult(NimBLEAdvertisedDevice* advertisedDevice) {
        String devMac = advertisedDevice->getAddress().toString().c_str();
        rememberPeripheralAddrType(devMac, advertisedDevice->getAddressType());

        String devName = advertisedDevice->getName().c_str();
        int rssi = advertisedDevice->getRSSI();

        if (isScanningForMice) {
            String nameLower = devName;
            nameLower.toLowerCase();

            bool hasHidService = advertisedDevice->haveServiceUUID() && advertisedDevice->isAdvertisingService(NimBLEUUID((uint16_t)0x1812));
            uint16_t appearance = advertisedDevice->haveAppearance() ? advertisedDevice->getAppearance() : 0;
            bool hasHidAppearance = (appearance == GENERIC_HID || appearance == HID_KEYBOARD || appearance == HID_MOUSE);
            bool isTargetDevice = (targetMouseMac.length() > 0 && devMac.equals(targetMouseMac)) || 
                                 (targetKeyboardMac.length() > 0 && devMac.equals(targetKeyboardMac));

            // Standard Bluetooth SIG Filter: Only include genuine HID input peripherals (Mice, Keyboards)
            if (!hasHidService && !hasHidAppearance && !isTargetDevice) {
                return; // Ignore smartphones, TVs, smart meters, beacons, etc.
            }

            String devType = "unknown";
            if (appearance == HID_MOUSE || nameLower.indexOf("mouse") != -1 || devMac.equals(targetMouseMac)) {
                devType = "mouse";
            } else if (appearance == HID_KEYBOARD || nameLower.indexOf("keyboard") != -1 || devMac.equals(targetKeyboardMac)) {
                devType = "keyboard";
            } else {
                devType = "hid";
            }

            JsonArray arr = scannedMiceDoc.as<JsonArray>();
            bool exists = false;
            for (JsonObject m : arr) {
                if (m["mac"].as<String>() == devMac) {
                    m["rssi"] = rssi;
                    m["type"] = devType;
                    // If real name arrives in subsequent Scan Response (SCAN_RSP), update it!
                    if (devName.length() > 0 && devName != "BLE Mouse" && devName != "BLE Keyboard" && devName != "HID Device") {
                        m["name"] = devName;
                    }
                    exists = true;
                    break;
                }
            }
            if (!exists) {
                JsonObject obj = arr.add<JsonObject>();
                obj["mac"] = devMac;
                String finalName = devName;
                if (finalName.length() == 0 || finalName == "Bluetooth Device") {
                    if (devMac == targetMouseMac && targetMouseName.length() > 0) {
                        finalName = targetMouseName;
                    } else if (devMac == targetKeyboardMac && targetKeyboardName.length() > 0) {
                        finalName = targetKeyboardName;
                    } else {
                        finalName = (devType == "mouse" ? "BLE Mouse" : (devType == "keyboard" ? "BLE Keyboard" : "HID Device"));
                    }
                }
                obj["name"] = finalName;
                obj["rssi"] = rssi;
                obj["type"] = devType;
            }
            return;
        }

        bool isLogitechMfg = false;
        if (advertisedDevice->haveManufacturerData()) {
            std::string mfg = advertisedDevice->getManufacturerData();
            if (mfg.length() >= 2) {
                uint8_t b0 = (uint8_t)mfg[0];
                uint8_t b1 = (uint8_t)mfg[1];
                if ((b0 == 0x6D && b1 == 0x04) || (b0 == 0x04 && b1 == 0x6D)) {
                    isLogitechMfg = true;
                }
            }
        }

        bool hasHidService = advertisedDevice->haveServiceUUID() && advertisedDevice->isAdvertisingService(NimBLEUUID((uint16_t)0x1812));
        uint16_t appearance = advertisedDevice->haveAppearance() ? advertisedDevice->getAppearance() : 0;
        bool isKeyboardAppearance = (appearance == HID_KEYBOARD);
        bool isMouseAppearance = (appearance == HID_MOUSE);

        // 1. Mouse Check (Exact match OR dynamic +/-3 MAC shift from same physical device)
        bool isKbMac = (targetKeyboardMac.length() > 0 && devMac.equals(targetKeyboardMac));
        bool mouseMatch = false;

        if (!isKbMac && targetMouseMac.length() > 0) {
            if (devMac.equals(targetMouseMac)) {
                mouseMatch = true;
            } else if (isSameDeviceMacPrefix(targetMouseMac, devMac, 3) && (isMouseAppearance || hasHidService)) {
                int diff = (int)strtol(devMac.substring(15, 17).c_str(), NULL, 16) - (int)strtol(targetMouseMac.substring(15, 17).c_str(), NULL, 16);
                logPrint("[BLE Scan] ⚡ TARGET MOUSE MAC SHIFT DETECTED (%+d)! Old: %s -> New: %s. Auto-updating target...",
                         diff, targetMouseMac.c_str(), devMac.c_str());
                saveMouseToNvsLayout(devMac, targetMouseName.length() > 0 ? targetMouseName : devName);
                mouseMatch = true;
            }
        }

        if (!mouseConnected && !isConnectingToMouse && mouseMatch) {
            isConnectingToMouse = true; // Set flag immediately to throttle multiple advertising packets
            logPrint("[BLE Scan] TARGET MOUSE MATCH! Connecting to %s (%s)", devName.c_str(), devMac.c_str());
            NimBLEDevice::getScan()->stop();
            advDevice = new NimBLEAdvertisedDevice(*advertisedDevice);
            doConnectMouse = true;
        }

        // 2. Keyboard Check (Exact match OR dynamic +/-3 MAC shift from same physical device)
        bool kbMatch = false;
        if (!mouseMatch && targetKeyboardMac.length() > 0) {
            if (devMac.equals(targetKeyboardMac)) {
                kbMatch = true;
            } else if (isSameDeviceMacPrefix(targetKeyboardMac, devMac, 3) && (isKeyboardAppearance || hasHidService)) {
                int diff = (int)strtol(devMac.substring(15, 17).c_str(), NULL, 16) - (int)strtol(targetKeyboardMac.substring(15, 17).c_str(), NULL, 16);
                logPrint("[BLE Scan] ⚡ TARGET KEYBOARD MAC SHIFT DETECTED (%+d)! Old: %s -> New: %s. Auto-updating target...",
                         diff, targetKeyboardMac.c_str(), devMac.c_str());
                saveKeyboardToNvsLayout(devMac, targetKeyboardName.length() > 0 ? targetKeyboardName : devName);
                kbMatch = true;
            }
        }

        if (!kbConnected && !isConnectingToKeyboard && kbMatch) {
            isConnectingToKeyboard = true; // Set flag immediately to throttle multiple advertising packets
            logPrint("[BLE Scan] TARGET KEYBOARD MATCH! Connecting to %s (%s)...", devName.c_str(), devMac.c_str());
            NimBLEDevice::getScan()->stop();
            advKbDevice = new NimBLEAdvertisedDevice(*advertisedDevice);
            doConnectKeyboard = true;
        } else if (!kbConnected && !isConnectingToKeyboard) {
            // Universal Bluetooth SIG standard detection (Appearance 0x03C1 or HID Service, zero brand dependency!)
            if (isKeyboardAppearance || (hasHidService && !isMouseAppearance)) {
                static uint32_t lastKbSeenTime = 0;
                if (millis() - lastKbSeenTime > 2500) {
                    lastKbSeenTime = millis();
                    logPrint("[BLE Scan] 🔍 Discovered BLE Keyboard (Appearance: 0x%04X, HID: %d) MAC: %s '%s' (Target: %s)",
                             appearance, hasHidService ? 1 : 0, devMac.c_str(), devName.c_str(), targetKeyboardMac.c_str());
                }
            }
        }
    }
};

bool isHostConnectingPeripheral() {
    return isConnectingToMouse || isConnectingToKeyboard || doConnectMouse || doConnectKeyboard;
}

static ScanCallbacks* globalScanCallbacks = nullptr;

// =========================================================================================
// ULTRA-FAST HOST RECONNECTION & LINK-LAYER SUBSYSTEM (OS-Level Speed Architecture)
// =========================================================================================

/**
 * @brief Background daemon maintaining active reconnection with bonded HID peripherals.
 * Implements 30ms 50%-duty-cycle scanning to reliably catch peripheral advertisements
 * without exhausting controller radio scheduler resources.
 * Uses FreeRTOS Task Notifications for 0ms instant wakeups upon peripheral disconnects.
 */
void startHostReconnectTask() {
    if (hostScanTaskHandle != NULL) return; // Daemon already active
    xTaskCreate([](void* param) {
        logPrint("[BLE Host] Host Reconnect Daemon started (Instant Wakeup Mode).");
        while (true) {
            bool needMouse = (targetMouseMac.length() > 0) && !mouseConnected;
            bool needKb = (targetKeyboardMac.length() > 0) && !kbConnected;

            if (!needMouse && !needKb) {
                // Both peripherals connected: Stop radio scanner to reserve 100% bandwidth for HID traffic.
                NimBLEScan* pScan = NimBLEDevice::getScan();
                if (pScan && pScan->isScanning()) {
                    pScan->stop();
                }
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
                continue;
            }

            if (isConnectingToMouse || isConnectingToKeyboard || doConnectMouse || doConnectKeyboard || isAnyPcHandshaking()) {
                NimBLEScan* pScan = NimBLEDevice::getScan();
                if (pScan && pScan->isScanning()) {
                    pScan->stop();
                }
                vTaskDelay(pdMS_TO_TICKS(50));
                continue;
            }

            if (!isScanningForMice) {
                bool webMode = isWebServiceModeActive();
                static bool s_lastScanWebMode = false;
                NimBLEScan* pScan = NimBLEDevice::getScan();
                if (pScan && pScan->isScanning() && s_lastScanWebMode != webMode) {
                    pScan->stop();
                }
                if (pScan && !pScan->isScanning()) {
                    if (!globalScanCallbacks) globalScanCallbacks = new ScanCallbacks();
                    pScan->setAdvertisedDeviceCallbacks(globalScanCallbacks, false);
                    pScan->setActiveScan(true);
                    // Non-harmonic 33.75ms (54) avoids 30.00ms (itvl=24) phase lock with Windows BLE links;
                    // lighter duty cycle in Web Service Mode keeps >=81% airtime free for SCAN_RSP & CONNECT_IND.
                    pScan->setInterval(webMode ? 96 : 54);
                    pScan->setWindow(webMode ? 18 : 24);
                    pScan->setDuplicateFilter(false);
                    pScan->start(0, false);  // Continuous non-blocking asynchronous scan
                    s_lastScanWebMode = webMode;
                }
            }

            // Quick 20ms task yield before next evaluation cycle
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        hostScanTaskHandle = NULL;
        vTaskDelete(NULL);
    }, "hostScanDaemon", 4096, NULL, 1, &hostScanTaskHandle);
}

// Callback for BLE Mouse Connection Status
class MouseCallbacks : public NimBLEClientCallbacks {
    void onConnect(NimBLEClient* pClient) {
        logPrint("[BLE Host] Connected to mouse!");
    }
    void onDisconnect(NimBLEClient* pClientArg) {
        logPrint("[BLE Host] Disconnected from mouse!");
        mouseConnected = false;
        isCalibrated = false;
        // Shift PCs to standby profile when mouse is disconnected
        updateKvmPowerAndRateProfiles("", true);
        // Do not clear isConnectingToMouse or wake scan daemon prematurely while connectToMouse() owns the task!
        if (!s_mouseTaskRunning) {
            isConnectingToMouse = false;
            if (hostScanTaskHandle != NULL) {
                xTaskNotifyGive(hostScanTaskHandle);
            }
        }
    }
    bool onConnParamsUpdateRequest(NimBLEClient* pClient, const ble_gap_upd_params* params) {
        logPrint("[BLE Host] Mouse requested params: itvl_min=%d (%.2f ms), itvl_max=%d (%.2f ms), lat=%d, to=%d",
                 params->itvl_min, params->itvl_min * 1.25f,
                 params->itvl_max, params->itvl_max * 1.25f,
                 params->latency, params->supervision_timeout * 10);
        // Scenario B: Enforce strict 7.50ms Turbo (itvl 6..6) so controller cannot pick 11.25ms (itvl 9)
        ble_gap_upd_params* mutableParams = const_cast<ble_gap_upd_params*>(params);
        mutableParams->itvl_min = 6;
        mutableParams->itvl_max = 6;
        mutableParams->latency = 44;
        mutableParams->supervision_timeout = 216;
        logPrint("[BLE Host] Enforced strict 7.50 ms Turbo for Mouse (itvl: 6..6, lat: 44, to: 2160 ms)");
        updateSmartAccumulatorProfile();
        return true;
    }
};

// Callback for BLE Keyboard Connection Status
class KeyboardClientCallbacks : public NimBLEClientCallbacks {
    void onConnect(NimBLEClient* pClient) {
        logPrint("[BLE Host] Connected to Keyboard!");
    }
    void onDisconnect(NimBLEClient* pClientArg) {
        logPrint("[BLE Host] Disconnected from Keyboard!");
        kbConnected = false;
        resetKeyboardPressedState();
        pKbLedChar = nullptr;
        pKbBootLedChar = nullptr;
        // Do not clear isConnectingToKeyboard or wake scan daemon prematurely while connectToKeyboard() owns the task!
        if (!s_kbTaskRunning) {
            isConnectingToKeyboard = false;
            if (hostScanTaskHandle != NULL) {
                xTaskNotifyGive(hostScanTaskHandle);
            }
        }
    }
    bool onConnParamsUpdateRequest(NimBLEClient* pClient, const ble_gap_upd_params* params) {
        logPrint("[BLE Host] Keyboard requested params: itvl_min=%d (%.2f ms), itvl_max=%d (%.2f ms), lat=%d, to=%d",
                 params->itvl_min, params->itvl_min * 1.25f,
                 params->itvl_max, params->itvl_max * 1.25f,
                 params->latency, params->supervision_timeout * 10);
        return true;
    }
};

// Returns true for transient / retryable link errors (OS-style backoff recovery)
inline bool isTransientConnectionError(int err) {
    // 525 (HCI 0x0D): Limited Resources (peripheral busy finishing channel switch / buffer teardown)
    // 574 (HCI 0x3E): Connection Failed to be Established (RF packet miss / anchor collision)
    // 524 (HCI 0x0C): Command Disallowed (HCI controller busy transitioning)
    // 523 (HCI 0x0B): Connection Already Exists (half-open link handle clearing)
    return (err == 525 || err == 574 || err == 524 || err == 523);
}

/**
 * @brief Establishes Direct Link-Layer connection to the target bonded keyboard.
 * Replicates OS-level (Windows/macOS) connection speed by:
 * 1. Initializing connection parameters directly at 7.5ms (Connection Interval = 6).
 * 2. Avoiding manual scan stops that delay HCI packets.
 * 3. Preserving RAM GATT cache (deleteAttributes = false).
 * 4. Using asynchronous Write-Without-Response (response = false) for CCCD subscriptions.
 */
bool connectToKeyboard() {
    if (isScanningForMice) return false;
    if (targetKeyboardMac.length() == 0 && !advKbDevice) return false;

    if (!s_kbConnMutex) {
        s_kbConnMutex = xSemaphoreCreateMutex();
    }
    if (!s_centralGapMutex) {
        s_centralGapMutex = xSemaphoreCreateMutex();
    }
    if (!s_kbConnMutex || xSemaphoreTake(s_kbConnMutex, 0) != pdTRUE) {
        return false; // Another connectToKeyboard() task is already active
    }

    isConnectingToKeyboard = true;
    if (!s_centralGapMutex || xSemaphoreTake(s_centralGapMutex, pdMS_TO_TICKS(35000)) != pdTRUE) {
        isConnectingToKeyboard = false;
        xSemaphoreGive(s_kbConnMutex);
        return false;
    }

    s_kbTaskRunning = true;
    bool relaxedMouse = false;

    auto finishKbConnect = [&](bool ok, bool wakeDaemon) -> bool {
        s_kbTaskRunning = false;
        isConnectingToKeyboard = false;
        xSemaphoreGive(s_centralGapMutex);
        xSemaphoreGive(s_kbConnMutex);
        if (relaxedMouse) {
            ble_gap_upd_params turboParams = {};
            turboParams.itvl_min = 6;
            turboParams.itvl_max = 6;
            turboParams.latency = 44;
            turboParams.supervision_timeout = 216;
            for (int mTry = 0; mTry < 8; mTry++) {
                if (!mouseConnected || !pMouseClient || !pMouseClient->isConnected()) break;
                uint16_t mConn = pMouseClient->getConnId();
                int uRc = ble_gap_update_params(mConn, &turboParams);
                if (uRc == 0) {
                    logPrint("[BLE Host] Restored 7.50ms Turbo for Mouse after Keyboard connect (conn: %d)", mConn);
                    break;
                }
                if (uRc == BLE_HS_EALREADY || uRc == BLE_HS_EBUSY) {
                    vTaskDelay(pdMS_TO_TICKS(300));
                    continue;
                }
                break;
            }
        }
        // Now that isConnectingToKeyboard is false, restore 7.50ms Turbo on active-layout Windows/macOS PCs
        if (!isHostConnectingPeripheral()) {
            updateKvmPowerAndRateProfiles("", true);
            checkAndResumeAdvertising();
        }
        updateSmartAccumulatorProfile();
        if (wakeDaemon && (!kbConnected || !mouseConnected)) {
            startHostReconnectTask();
            if (hostScanTaskHandle != NULL) {
                xTaskNotifyGive(hostScanTaskHandle);
            }
        }
        return ok;
    };

    if (!pKbClient) {
        pKbClient = NimBLEDevice::createClient();
        pKbClient->setClientCallbacks(new KeyboardClientCallbacks());
        pKbClient->setConnectTimeout(5);
    }
    // Flexible initial connection interval (24..40 -> 30..50ms) for 100% reliable connection without slot collision.
    // MX KEYS S autonomously sends L2CAP Connection Parameter Update Request right after pairing and encryption complete.
    pKbClient->setConnectionParams(24, 40, 0, 216, 24, 4);

    if (pKbClient->isConnected()) {
        kbConnected = true;
        return finishKbConnect(true, false);
    }

    NimBLEScan* pScan = NimBLEDevice::getScan();
    if (pScan && pScan->isScanning()) {
        pScan->stop();
    }
    if (ble_gap_disc_active()) {
        ble_gap_disc_cancel();
    }
    if (NimBLEDevice::getAdvertising() && NimBLEDevice::getAdvertising()->isAdvertising()) {
        NimBLEDevice::getAdvertising()->stop();
        logPrint("[BLE Host] Advertising STOPPED");
    }
    if (ble_gap_adv_active()) {
        ble_gap_adv_stop();
    }
    if (ble_gap_conn_active()) {
        logPrint("[BLE Host] Lingering connection attempt detected, cancelling...");
        ble_gap_conn_cancel();
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    // Dynamic Yield: Shift PCs AND already-connected Mouse out of 7.5ms while connecting keyboard
    // so ESP32-S3 controller never hits two-7.5ms-link rc=525 collisions during ble_gap_connect!
    if (mouseConnected && pMouseClient && pMouseClient->isConnected()) {
        pMouseClient->updateConnParams(16, 24, 10, 216);
        relaxedMouse = true;
    }
    updateKvmPowerAndRateProfiles("", true);
    vTaskDelay(pdMS_TO_TICKS(650));

    logPrint("[BLE Host GAP Status] conn_active=%d, disc_active=%d, adv_active=%d",
             ble_gap_conn_active(), ble_gap_disc_active(), ble_gap_adv_active());

    NimBLEAdvertisedDevice* targetKbAdv = advKbDevice;
    advKbDevice = nullptr;

    NimBLEAddress kbAddr;
    uint8_t kbAddrType = BLE_ADDR_PUBLIC;
    bool hasExactAddrType = false;
    if (targetKbAdv) {
        kbAddr = targetKbAdv->getAddress();
        kbAddrType = targetKbAdv->getAddressType();
        rememberPeripheralAddrType(kbAddr.toString().c_str(), kbAddrType);
        hasExactAddrType = true;
    } else if (targetKeyboardMac.length() > 0) {
        kbAddrType = resolveBestBleAddrType(targetKeyboardMac, hasExactAddrType);
        kbAddr = NimBLEAddress(targetKeyboardMac.c_str(), kbAddrType);
    }

    // Direct Link-Layer Connection with OS-level adaptive retry for transient link states (rc=525, 574, etc.)
    bool connRes = false;
    const int MAX_CONNECT_RETRIES = 12;
    for (int retry = 0; retry < MAX_CONNECT_RETRIES && !connRes; retry++) {
        if (retry > 0) {
            logPrint("[BLE Host] Retrying Keyboard connection (attempt %d/%d)...", retry + 1, MAX_CONNECT_RETRIES);
        }
        logPrint("[BLE Host] Direct Link-Layer Connecting to Keyboard: %s (Type: %d)...", 
                 kbAddr.toString().c_str(), kbAddrType);
        
        // Fast-path: connect via advertised device object (synchronized timing anchor point)
        if (targetKbAdv && retry == 0) {
            connRes = pKbClient->connect(targetKbAdv, false);
        } else {
            connRes = pKbClient->connect(kbAddr, false);
        }

        if (!connRes) {
            int err = pKbClient ? pKbClient->getLastError() : -1;
            if (isTransientConnectionError(err) && retry + 1 < MAX_CONNECT_RETRIES) {
                // Non-harmonic prime backoff (65ms + retry*25ms) prevents lock-step collisions with 7.5ms PC intervals
                uint32_t backoffMs = 65 + (retry * 25);
                logPrint("[BLE Host] Keyboard busy / transient link state (rc=%d: %s), waiting %ums before retry...",
                         err, NimBLEUtils::returnCodeToString(err), backoffMs);
                vTaskDelay(pdMS_TO_TICKS(backoffMs));
            } else if (!hasExactAddrType && targetKeyboardMac.length() > 0) {
                // Fallback to alternate address type once if address type was heuristic
                uint8_t altType = (kbAddrType == BLE_ADDR_PUBLIC) ? BLE_ADDR_RANDOM : BLE_ADDR_PUBLIC;
                connRes = pKbClient->connect(NimBLEAddress(targetKeyboardMac.c_str(), altType), false);
                break;
            } else {
                break;
            }
        }
    }

    if (targetKbAdv) {
        delete targetKbAdv;
        targetKbAdv = nullptr;
    }

    if (!connRes) {
        int errCode = pKbClient ? pKbClient->getLastError() : -1;
        logPrint("[BLE Host] Keyboard connection attempt failed: rc=%d (%s)", 
                 errCode, NimBLEUtils::returnCodeToString(errCode));
        vTaskDelay(pdMS_TO_TICKS(1500));
        return finishKbConnect(false, true);
    }

    vTaskDelay(pdMS_TO_TICKS(150));
    logPrint("[BLE Host] Connected to Keyboard! Securing connection (Pairing)...");
    bool kbSecured = false;
    for (int secRetry = 0; secRetry < 6 && !kbSecured; secRetry++) {
        if (!pKbClient->isConnected()) {
            break;
        }
        ble_gap_conn_desc d;
        if (ble_gap_conn_find(pKbClient->getConnId(), &d) == 0 && d.sec_state.encrypted) {
            kbSecured = true;
            break;
        }
        if (pKbClient->secureConnection()) {
            kbSecured = true;
            break;
        }
        int err = pKbClient->getLastError();
        logPrint("[BLE Host] Keyboard secureConnection attempt %d/6 failed: rc=%d (%s).",
                 secRetry + 1, err, NimBLEUtils::returnCodeToString(err));
        // Stop immediately if link already closed or SMP rejected passkey / timed out (rc >= 0x500 or BLE_HS_ENOTCONN / BLE_HS_ETIMEOUT)
        if (!pKbClient->isConnected() || err == BLE_HS_ENOTCONN || err == BLE_HS_ETIMEOUT || err >= 0x500) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(350));
    }

    if (!kbSecured) {
        bool shouldAbortPairing = false;
        bool wasPinAttempt = handleWebKbPairFailure(shouldAbortPairing);
        if (pKbClient->isConnected()) {
            pKbClient->disconnect();
        }
        if (shouldAbortPairing) {
            logPrint("[BLE Host] ⛔ Keyboard pairing aborted after 3 failed PIN attempts! Unbinding target keyboard.");
            NimBLEDevice::deleteBond(kbAddr);
            doConnectKeyboard = false;
            saveKeyboardToNvsLayout("", "");
            vTaskDelay(pdMS_TO_TICKS(400));
            return finishKbConnect(false, false);
        }
        logPrint("[BLE Host] ❌ Keyboard link encryption FAILED!%s",
                 wasPinAttempt ? " Waiting before next PIN attempt..." : " Re-attempting cleanly...");
        vTaskDelay(pdMS_TO_TICKS(wasPinAttempt ? 800 : 500));
        return finishKbConnect(false, targetKeyboardMac.length() > 0);
    }
    logPrint("[BLE Host] Keyboard connection secured!");

    // GATT Service Discovery & subscription
    NimBLERemoteService* pService = pKbClient->getService(hidServiceUUID);
    if (pService != nullptr) {
        std::vector<NimBLERemoteCharacteristic*>* pChars = pService->getCharacteristics(false);
        if (pChars == nullptr || pChars->empty()) {
            pChars = pService->getCharacteristics(true);
        }
        int subCount = 0;
        if (pChars != nullptr) {
            for (auto &pChar : *pChars) {
                if (KEYBOARD_LOG) logPrint("[BLE KB Char] UUID: %s | Notify: %d | Write: %d | WriteNR: %d",
                         pChar->getUUID().toString().c_str(),
                         pChar->canNotify(), pChar->canWrite(), pChar->canWriteNoResponse());

                if (pChar->canNotify()) {
                    // Async subscribe (response=false) completes in 0ms without blocking FreeRTOS queue
                    pChar->subscribe(true, keyboardNotifyCallback, false);
                    subCount++;
                }
                
                if (pChar->canWrite() || pChar->canWriteNoResponse()) {
                    if (pChar->getUUID() == NimBLEUUID((uint16_t)0x2A32)) {
                        pKbBootLedChar = pChar;
                        logPrint("[BLE Host] Identified Boot Output (0x2A32) for Keyboard LEDs!");
                    } else if (pChar->getUUID() == NimBLEUUID((uint16_t)0x2A4D)) {
                        NimBLERemoteDescriptor* pDesc = pChar->getDescriptor(NimBLEUUID((uint16_t)0x2908));
                        if (pDesc != nullptr) {
                            std::string descVal = pDesc->readValue();
                            if (descVal.length() >= 2) {
                                uint8_t repId = (uint8_t)descVal[0];
                                uint8_t repType = (uint8_t)descVal[1];
                                logPrint("[BLE Host] Report (0x2A4D) -> ID: %d, Type: %d (1=In, 2=Out, 3=Feat)", repId, repType);
                                if (repType == 2 && repId == 1) { // Standard Keyboard Output Report (LEDs)
                                    pKbLedChar = pChar;
                                    logPrint("[BLE Host] *** MATCH! Selected Standard Keyboard Output Report (ID 1) for LEDs! ***");
                                }
                            }
                        }
                    }
                }
            }
        }

        kbConnected = true;
        ble_gap_set_prefered_le_phy(pKbClient->getConnId(), BLE_GAP_LE_PHY_2M_MASK | BLE_GAP_LE_PHY_1M_MASK, BLE_GAP_LE_PHY_2M_MASK | BLE_GAP_LE_PHY_1M_MASK, 0);
        checkAndLogPhyStatus(pKbClient->getConnId(), "Keyboard");
        pKbClient->updateConnParams(16, 20, 20, 210);
        logPrint("[BLE Host] Keyboard FULLY CONNECTED & READY (%d active chars)!", subCount);
        notifyWebKbPairSuccess();
        return finishKbConnect(true, false);
    } else {
        logPrint("[BLE Host] HID Service 0x1812 not found on Keyboard.");
        if (pKbClient->isConnected()) {
            pKbClient->disconnect();
        }
        return finishKbConnect(false, true);
    }
}

class FastMouseProbeCallbacks : public NimBLEAdvertisedDeviceCallbacks {
    void onResult(NimBLEAdvertisedDevice* advertisedDevice) override {
        if (!advertisedDevice || advDevice != nullptr || targetMouseMac.length() == 0) return;
        String devMac = advertisedDevice->getAddress().toString().c_str();
        if (devMac.equals(targetMouseMac)) {
            rememberPeripheralAddrType(devMac, advertisedDevice->getAddressType());
            advDevice = new NimBLEAdvertisedDevice(*advertisedDevice);
            logPrint("[BLE Host] Fast probe scan found mouse: %s (name: %s)!",
                     devMac.c_str(), advertisedDevice->getName().c_str());
            NimBLEDevice::getScan()->stop();
        }
    }
};
static FastMouseProbeCallbacks* s_fastMouseProbeCbs = nullptr;

bool connectToMouse() {
    if (isScanningForMice) return false;
    if (targetMouseMac.length() == 0 && !advDevice) return false;

    if (!s_mouseConnMutex) {
        s_mouseConnMutex = xSemaphoreCreateMutex();
    }
    if (!s_centralGapMutex) {
        s_centralGapMutex = xSemaphoreCreateMutex();
    }
    if (!s_mouseConnMutex || xSemaphoreTake(s_mouseConnMutex, 0) != pdTRUE) {
        return false;
    }

    isConnectingToMouse = true;
    if (!s_centralGapMutex || xSemaphoreTake(s_centralGapMutex, pdMS_TO_TICKS(35000)) != pdTRUE) {
        isConnectingToMouse = false;
        xSemaphoreGive(s_mouseConnMutex);
        return false;
    }

    s_mouseTaskRunning = true;

    auto finishMouseConnect = [&](bool ok, bool wakeDaemon) -> bool {
        s_mouseTaskRunning = false;
        isConnectingToMouse = false;
        xSemaphoreGive(s_centralGapMutex);
        xSemaphoreGive(s_mouseConnMutex);
        // Clear isConnectingToMouse BEFORE updating PC rate profiles & advertising so Windows PCs enter 7.50ms Turbo!
        if (ok && mouseConnected && !isCalibrated) {
            scheduleBootCalibration();
            if (!isCalibrated && !isHostConnectingPeripheral()) {
                updateKvmPowerAndRateProfiles("", true);
            }
        } else if (!isHostConnectingPeripheral()) {
            updateKvmPowerAndRateProfiles("", true);
        }
        if (!isHostConnectingPeripheral()) {
            checkAndResumeAdvertising();
        }
        updateSmartAccumulatorProfile();
        if (wakeDaemon && (!kbConnected || !mouseConnected)) {
            startHostReconnectTask();
            if (hostScanTaskHandle != NULL) {
                xTaskNotifyGive(hostScanTaskHandle);
            }
        }
        return ok;
    };

    if (!pMouseClient) {
        pMouseClient = NimBLEDevice::createClient();
        pMouseClient->setClientCallbacks(new MouseCallbacks());
        pMouseClient->setConnectTimeout(2);
    }
    // Scenario A: Flexible initial connection interval (15..30ms) for 100% reliable connection without slot collision.
    // MX Master 3S autonomously sends L2CAP Connection Parameter Update Request to 7.50ms (min=6, max=6, lat=44)
    // right after pairing and encryption complete.
    pMouseClient->setConnectionParams(12, 24, 0, 216, 16, 4);

    if (pMouseClient->isConnected()) {
        mouseConnected = true;
        return finishMouseConnect(true, false);
    }

    bool knownExactMouseType = false;
    if (targetMouseMac.length() > 0) {
        resolveBestBleAddrType(targetMouseMac, knownExactMouseType);
    }

    NimBLEScan* pScan = NimBLEDevice::getScan();
    if (pScan && pScan->isScanning()) {
        pScan->stop();
    }
    if (ble_gap_disc_active()) {
        ble_gap_disc_cancel();
    }
    if (NimBLEDevice::getAdvertising() && NimBLEDevice::getAdvertising()->isAdvertising()) {
        NimBLEDevice::getAdvertising()->stop();
        logPrint("[BLE Host] Advertising STOPPED");
    }
    if (ble_gap_adv_active()) {
        ble_gap_adv_stop();
    }
    if (ble_gap_conn_active()) {
        logPrint("[BLE Host] Lingering connection attempt detected, cancelling...");
        ble_gap_conn_cancel();
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    if (!advDevice && !knownExactMouseType && targetMouseMac.length() > 0) {
        logPrint("[BLE Host] Performing targeted fast probe scan for mouse (%s)...", targetMouseMac.c_str());
        if (pScan) {
            vTaskDelay(pdMS_TO_TICKS(20));
            if (!s_fastMouseProbeCbs) {
                s_fastMouseProbeCbs = new FastMouseProbeCallbacks();
            }
            pScan->setAdvertisedDeviceCallbacks(s_fastMouseProbeCbs, false);
            pScan->setActiveScan(true);
            pScan->setInterval(48); // 30ms interval
            pScan->setWindow(36);   // 22.5ms window for fast immediate catch
            pScan->setDuplicateFilter(false);
            pScan->start(2, false); // Stops immediately in <100ms via FastMouseProbeCallbacks once targetMouseMac is seen!
            pScan->clearResults();

            if (globalScanCallbacks) {
                pScan->setAdvertisedDeviceCallbacks(globalScanCallbacks, false);
            }
        }
    }

    // Dynamic Yield: Shift PCs AND already-connected Keyboard out of tight intervals while connecting mouse
    updateKvmPowerAndRateProfiles("", true);
    vTaskDelay(pdMS_TO_TICKS(650));

    logPrint("[BLE Host GAP Status] conn_active=%d, disc_active=%d, adv_active=%d",
             ble_gap_conn_active(), ble_gap_disc_active(), ble_gap_adv_active());

    NimBLEAddress mouseAddr;
    uint8_t mouseAddrType = BLE_ADDR_PUBLIC;
    bool hasExactMouseAddrType = false;
    NimBLEAdvertisedDevice* targetAdv = advDevice; // Keep pointer for direct connect
    advDevice = nullptr; // Clear global ownership

    if (targetAdv) {
        mouseAddr = targetAdv->getAddress();
        mouseAddrType = targetAdv->getAddressType();
        rememberPeripheralAddrType(mouseAddr.toString().c_str(), mouseAddrType);
        hasExactMouseAddrType = true;
    } else if (targetMouseMac.length() > 0) {
        mouseAddrType = resolveBestBleAddrType(targetMouseMac, hasExactMouseAddrType);
        mouseAddr = NimBLEAddress(targetMouseMac.c_str(), mouseAddrType);
    }

    // Direct Link-Layer Connection with OS-level adaptive phase-sliding retry for transient link states (rc=525, 574, etc.)
    bool connRes = false;
    const int MAX_CONNECT_RETRIES = 12;
    for (int retry = 0; retry < MAX_CONNECT_RETRIES && !connRes; retry++) {
        if (retry > 0) {
            logPrint("[BLE Host] Retrying Mouse connection (attempt %d/%d)...", retry + 1, MAX_CONNECT_RETRIES);
        }
        logPrint("[BLE Host] Direct Link-Layer Connecting to Mouse: %s (Type: %d)...", 
                 mouseAddr.toString().c_str(), mouseAddrType);
        
        // Fast-path: connect via advertised device object (synchronized timing anchor point)
        if (targetAdv && retry == 0) {
            connRes = pMouseClient->connect(targetAdv, false);
        } else {
            connRes = pMouseClient->connect(mouseAddr, false);
        }
        if (!connRes) {
            int err = pMouseClient ? pMouseClient->getLastError() : -1;
            if (isTransientConnectionError(err) && retry + 1 < MAX_CONNECT_RETRIES) {
                // Non-harmonic prime backoff (65ms + retry*25ms) prevents lock-step collisions with 7.5ms PC intervals
                uint32_t backoffMs = 65 + (retry * 25);
                logPrint("[BLE Host] Mouse busy / transient link state (rc=%d: %s), waiting %ums before retry...",
                         err, NimBLEUtils::returnCodeToString(err), backoffMs);
                vTaskDelay(pdMS_TO_TICKS(backoffMs));
            } else if (!hasExactMouseAddrType && targetMouseMac.length() > 0) {
                // Fallback to alternate address type once if address type was heuristic
                uint8_t altType = (mouseAddrType == BLE_ADDR_PUBLIC) ? BLE_ADDR_RANDOM : BLE_ADDR_PUBLIC;
                connRes = pMouseClient->connect(NimBLEAddress(targetMouseMac.c_str(), altType), false);
                break;
            } else {
                break;
            }
        }
    }

    if (targetAdv) {
        delete targetAdv;
        targetAdv = nullptr;
    }

    if (!connRes) {
        int errCode = pMouseClient ? pMouseClient->getLastError() : -1;
        logPrint("[BLE Host] Connection attempt failed: rc=%d (%s)", 
                 errCode, NimBLEUtils::returnCodeToString(errCode));
        vTaskDelay(pdMS_TO_TICKS(1500));
        return finishMouseConnect(false, true);
    }

    bool wasMouseBonded = NimBLEDevice::isBonded(mouseAddr) ||
                          (targetMouseMac.length() > 0 && (
                              NimBLEDevice::isBonded(NimBLEAddress(targetMouseMac.c_str(), BLE_ADDR_RANDOM)) ||
                              NimBLEDevice::isBonded(NimBLEAddress(targetMouseMac.c_str(), BLE_ADDR_PUBLIC))));

    logPrint("[BLE Host] Connected to mouse! Securing connection (Pairing)...");
    bool mouseSecured = false;
    for (int secRetry = 0; secRetry < 6 && !mouseSecured; secRetry++) {
        if (!pMouseClient->isConnected()) {
            break;
        }
        ble_gap_conn_desc d;
        if (ble_gap_conn_find(pMouseClient->getConnId(), &d) == 0 && d.sec_state.encrypted) {
            mouseSecured = true;
            break;
        }
        if (pMouseClient->secureConnection()) {
            mouseSecured = true;
            break;
        }
        int err = pMouseClient->getLastError();
        logPrint("[BLE Host] Mouse secureConnection attempt %d/6 failed: rc=%d (%s).",
                 secRetry + 1, err, NimBLEUtils::returnCodeToString(err));
        if (!pMouseClient->isConnected() || err == BLE_HS_ENOTCONN || err == BLE_HS_ETIMEOUT || err >= 0x500) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(350));
    }

    if (!mouseSecured) {
        logPrint("[BLE Host] ❌ Mouse link encryption FAILED! Disconnecting to re-attempt cleanly...");
        if (pMouseClient->isConnected()) {
            pMouseClient->disconnect();
        }
        vTaskDelay(pdMS_TO_TICKS(500));
        return finishMouseConnect(false, true);
    }
    logPrint("[BLE Host] Mouse connection secured!");

    NimBLERemoteService* pService = pMouseClient->getService(hidServiceUUID);
    if (pService != nullptr) {
        std::vector<NimBLERemoteCharacteristic*>* pChars = pService->getCharacteristics(true);
        if (pChars != nullptr) {
            if (!wasMouseBonded) {
                // Complete standard HOGP Host enumeration (HID Info 0x2A4A, Protocol Mode 0x2A4E, Report Map 0x2A4B)
                // on initial pairing so Logitech MX Master 3S exits fast-blink pairing mode immediately without a 26s drop!
                for (auto &pChar : *pChars) {
                    NimBLEUUID cu = pChar->getUUID();
                    if ((cu == NimBLEUUID((uint16_t)0x2A4A) || cu == NimBLEUUID((uint16_t)0x2A4B) || cu == NimBLEUUID((uint16_t)0x2A4E)) && pChar->canRead()) {
                        std::string val = pChar->readValue();
                        logPrint("[BLE Host] HOGP pairing init read %s (%u bytes)", cu.toString().c_str(), (unsigned)val.length());
                    }
                }
            }
            for (auto &pChar : *pChars) {
                if (pChar->getUUID() == reportCharUUID) {
                    if (pChar->canNotify()) {
                        pChar->subscribe(true, MouseNotifyCallback, true); // Synchronous: waits for ATT_WRITE_RSP confirmation
                        logPrint("[BLE Host] Subscribed to HID report (Acknowledged)!");
                    }
                }
            }
        }
        ble_gap_set_prefered_le_phy(pMouseClient->getConnId(), BLE_GAP_LE_PHY_2M_MASK | BLE_GAP_LE_PHY_1M_MASK, BLE_GAP_LE_PHY_2M_MASK | BLE_GAP_LE_PHY_1M_MASK, 0);
        checkAndLogPhyStatus(pMouseClient->getConnId(), "Mouse");
        // Scenario B: Explicitly ensure mouse is at 7.50ms Turbo (itvl 6..6, lat 44)
        ble_gap_conn_desc mouseDesc;
        if (ble_gap_conn_find(pMouseClient->getConnId(), &mouseDesc) == 0 && mouseDesc.conn_itvl != 6) {
            logPrint("[BLE Host] Explicitly enforcing 7.50ms Turbo for Mouse (current itvl: %d)...", mouseDesc.conn_itvl);
            pMouseClient->updateConnParams(6, 6, 44, 216);
        }
    } else {
        if (pMouseClient->isConnected()) {
            pMouseClient->disconnect();
        }
        return finishMouseConnect(false, true);
    }
    mouseConnected = true;
    return finishMouseConnect(true, !kbConnected);
}

uint16_t getBleMouseConnItvl() {
    if (pMouseClient && pMouseClient->isConnected()) {
        ble_gap_conn_desc d;
        if (ble_gap_conn_find(pMouseClient->getConnId(), &d) == 0) {
            return d.conn_itvl;
        }
    }
    return 6; // default 7.50ms
}

void disconnectMouse() {
    if (pMouseClient && pMouseClient->isConnected()) {
        pMouseClient->disconnect();
    }
}

void disconnectKeyboard() {
    if (pKbClient && pKbClient->isConnected()) {
        pKbClient->disconnect();
    }
}

void triggerDeviceDiscoveryScan() {
    scannedMiceDoc.clear();
    scannedMiceDoc.to<JsonArray>();

    isScanningForMice = true;

    disconnectMouse();
    disconnectKeyboard();
    delay(200);

    NimBLEScan* pScan = NimBLEDevice::getScan();
    if (pScan) {
        if (pScan->isScanning()) {
            pScan->stop();
            delay(100);
        }
        pScan->setAdvertisedDeviceCallbacks(new ScanCallbacks(), true);
        pScan->setActiveScan(true);
        pScan->setInterval(100);
        pScan->setWindow(99);

        logPrint("[BLE Scan] Starting 5-second active discovery scan for devices...");
        pScan->start(5, false);
        pScan->clearResults();
    }
    isScanningForMice = false;
    logPrint("[BLE Scan] Discovery scan complete! Discovered %d BLE devices.", (int)scannedMiceDoc.as<JsonArray>().size());

    String jsonStr;
    serializeJson(scannedMiceDoc, jsonStr);
    sendConfigResponse("MICE " + jsonStr);
}

uint16_t getBleMouseConnHandle() {
    return (mouseConnected && pMouseClient && pMouseClient->isConnected()) ? pMouseClient->getConnId() : BLE_HS_CONN_HANDLE_NONE;
}

uint16_t getBleKeyboardConnHandle() {
    return (kbConnected && pKbClient && pKbClient->isConnected()) ? pKbClient->getConnId() : BLE_HS_CONN_HANDLE_NONE;
}

