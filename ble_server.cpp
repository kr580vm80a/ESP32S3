#include "ble_server.h"
#include "ble_central.h"
#include "hid_descriptors.h"
#include "kvm_config.h"
#include "cursor_engine.h"
#include "keyboard_engine.h"
#include "cmd_processor.h"
#include "logi_bolt.h"
#include "usb_manager.h"
#include "usb_device_engine.h"
#include "led_indicator.h"
#include "log_manager.h"
#include <esp_mac.h>
#include "nimble/nimble/host/services/gatt/include/services/gatt/ble_svc_gatt.h"
#include "nimble/nimble/host/services/gap/include/services/gap/ble_svc_gap.h"

bool isAnyPcHandshaking() {
    uint32_t now = millis();
    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
        if (kvmClients[i].active && kvmClients[i].isHandshaking) {
            uint32_t startMs = kvmClients[i].handshakeStartMs;
            // Failsafe Watchdog: if handshake has taken > 3500ms, unlock it to prevent deadlock
            if (startMs > 0 && (int32_t)(now - startMs) > 3500) {
                kvmClients[i].isHandshaking = false;
                logPrint("[BLE Watchdog] Handshake timeout for %s -> Failsafe unlocked", kvmClients[i].mac.c_str());
            } else {
                return true;
            }
        }
    }
    // Also pause active Central scanning during initial GATT discovery for Non-KVM / Web Bluetooth clients
    for (int i = 0; i < MAX_NON_KVM_CLIENTS; i++) {
        if (nonKvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE && !nonKvmClients[i].isWebConfig) {
            uint32_t startMs = nonKvmClients[i].connectedTimeMs;
            int32_t ageMs = (int32_t)(now - startMs);
            if (startMs > 0 && ageMs >= 0 && ageMs <= 3500) {
                return true;
            }
        }
    }
    return false;
}

bool isMacInActiveLayout(const String& mac) {
    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].mac.equals(mac)) return true;
    }
    return false;
}

bool isKnownKvmClient(const String& mac) {
    if (mac.length() == 0) return false;
    if (targetMouseMac.length() > 0 && mac.equals(targetMouseMac)) return false;
    if (targetKeyboardMac.length() > 0 && mac.equals(targetKeyboardMac)) return false;
    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
        if (kvmClients[i].mac.equals(mac)) return true;
    }
    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].mac.equals(mac)) return true;
    }
    if (NimBLEDevice::isBonded(NimBLEAddress(mac.c_str()))) {
        return true;
    }
    return false;
}

int getActiveLayoutPcCount() {
    String distinctMacs[MAX_SUPPORTED_KVM_CLIENTS];
    int count = 0;
    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].mac.length() == 0) continue;
        bool found = false;
        for (int k = 0; k < count; k++) {
            if (distinctMacs[k].equals(monitors[i].mac)) {
                found = true;
                break;
            }
        }
        if (!found && count < MAX_SUPPORTED_KVM_CLIENTS) {
            distinctMacs[count++] = monitors[i].mac;
        }
    }
    return count;
}

int getConnectedLayoutPcCount() {
    String distinctMacs[MAX_SUPPORTED_KVM_CLIENTS];
    int count = 0;
    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].mac.length() == 0) continue;
        bool found = false;
        for (int k = 0; k < count; k++) {
            if (distinctMacs[k].equals(monitors[i].mac)) {
                found = true;
                break;
            }
        }
        if (!found && count < MAX_SUPPORTED_KVM_CLIENTS) {
            distinctMacs[count++] = monitors[i].mac;
        }
    }

    int connectedCount = 0;
    for (int k = 0; k < count; k++) {
        bool isConnected = false;
        if (usb_manager_is_pc_connected() &&
            (distinctMacs[k].equals("USB") ||
             (usb_device_get_bound_mac().length() > 0 && usb_device_get_bound_mac().equals(distinctMacs[k])))) {
            isConnected = true;
        } else {
            for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                if (kvmClients[i].active && kvmClients[i].mac.equals(distinctMacs[k])) {
                    isConnected = true;
                    break;
                }
            }
        }
        if (isConnected) {
            connectedCount++;
        }
    }
    return connectedCount;
}

static int collectLayoutBleMacsByOs(int targetOs, String outMacs[], int maxCount) {
    int count = 0;
    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].mac.length() == 0 || monitors[i].mac.equals("USB")) continue;
        if (targetOs >= 0 && monitors[i].os != targetOs) continue;
        bool found = false;
        for (int k = 0; k < count; k++) {
            if (outMacs[k].equals(monitors[i].mac)) {
                found = true;
                break;
            }
        }
        if (!found && count < maxCount) {
            outMacs[count++] = monitors[i].mac;
        }
    }
    return count;
}

int getLayoutBlePcCountByOs(int targetOs) {
    String distinctMacs[MAX_SUPPORTED_KVM_CLIENTS];
    return collectLayoutBleMacsByOs(targetOs, distinctMacs, MAX_SUPPORTED_KVM_CLIENTS);
}

int getConnectedLayoutBlePcCountByOs(int targetOs) {
    String distinctMacs[MAX_SUPPORTED_KVM_CLIENTS];
    int count = collectLayoutBleMacsByOs(targetOs, distinctMacs, MAX_SUPPORTED_KVM_CLIENTS);
    int connectedCount = 0;
    for (int k = 0; k < count; k++) {
        for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
            if (kvmClients[i].active && kvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE &&
                kvmClients[i].mac.equals(distinctMacs[k])) {
                connectedCount++;
                break;
            }
        }
    }
    return connectedCount;
}

String getKvmClientNameByMac(const String& mac) {
    if (mac.length() == 0) return "";
    String found = "";
    bool locked = lockKvmClients(100);
    for (int k = 0; k < MAX_SUPPORTED_KVM_CLIENTS; k++) {
        if (kvmClients[k].mac.equals(mac)) {
            found = kvmClients[k].name;
            break;
        }
    }
    if (locked) unlockKvmClients();
    return found;
}

const char* getOsDisplayName(int os) {
    if (os == OS_MAC) return "macOS";
    if (os == OS_ANDROID) return "Android";
    return "Windows";
}

bool isForeignUsbOverrideActive() {
    if (!usb_manager_is_pc_connected()) return false;
    if (monitorCount == 0) return true;
    if (usb_device_get_bound_mac().length() > 0) return false;
    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].mac.equals("USB")) {
            return false;
        }
    }
    return true;
}

bool isBoundlessModeActive() {
    if (isForeignUsbOverrideActive()) return true;
    if (monitorCount == 0) return true;
    if (getActiveLayoutPcCount() <= 1) return true;

    // Count layout PCs that are fully ready for HID input (USB-C bound, or BLE active + HID subscribed)
    String distinctMacs[MAX_SUPPORTED_KVM_CLIENTS];
    int count = 0;
    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].mac.length() == 0) continue;
        bool found = false;
        for (int k = 0; k < count; k++) {
            if (distinctMacs[k].equals(monitors[i].mac)) {
                found = true;
                break;
            }
        }
        if (!found && count < MAX_SUPPORTED_KVM_CLIENTS) {
            distinctMacs[count++] = monitors[i].mac;
        }
    }

    int readyCount = 0;
    for (int k = 0; k < count; k++) {
        bool isReady = false;
        if (usb_manager_is_pc_connected() &&
            (distinctMacs[k].equals("USB") ||
             (usb_device_get_bound_mac().length() > 0 && usb_device_get_bound_mac().equals(distinctMacs[k])))) {
            isReady = true;
        } else {
            for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                if (kvmClients[i].active && kvmClients[i].hidSubscribed && kvmClients[i].mac.equals(distinctMacs[k])) {
                    isReady = true;
                    break;
                }
            }
        }
        if (isReady) {
            readyCount++;
        }
    }
    return (readyCount <= 1);
}

void disconnectNonLayoutClients();

bool isConfigModeActive() {
    uint32_t lastAct = lastConfigActivityTime;
    uint32_t now = millis();
    return isWebBleAuthenticated || (lastAct > 0 && (int32_t)(now - lastAct) < 60000);
}

static bool g_webServiceActive = false;
static volatile bool s_advSyncPending = false;
static volatile uint32_t g_webServiceStartTime = 0;
static bool g_webClientConnected = false;
static uint16_t g_webClientConnHandle = BLE_HS_CONN_HANDLE_NONE;
static SemaphoreHandle_t s_webBleTxMutex = nullptr;
static String g_activeAdvExcludedMac = "";
static String g_activeAdvWhitelistSig = "";

bool isWebServiceModeActive() {
    return g_webServiceActive;
}

bool isActiveWebClientConn(uint16_t connHandle) {
    return g_webServiceActive && g_webClientConnected &&
           g_webClientConnHandle != BLE_HS_CONN_HANDLE_NONE &&
           g_webClientConnHandle == connHandle;
}

uint16_t getWebClientConnHandle() {
    if (!g_webServiceActive || !g_webClientConnected) {
        return BLE_HS_CONN_HANDLE_NONE;
    }
    return g_webClientConnHandle;
}

static bool sendWebBlePayloadUnlocked(const uint8_t* data, size_t len, uint32_t interChunkDelayMs, uint16_t overrideConnHandle) {
    if (!data || len == 0 || !configTxChar) return false;

    uint16_t targetConn = (overrideConnHandle != BLE_HS_CONN_HANDLE_NONE) ? overrideConnHandle : getWebClientConnHandle();
    if (targetConn == BLE_HS_CONN_HANDLE_NONE) return false;

    ble_gap_conn_desc desc;
    if (ble_gap_conn_find(targetConn, &desc) != 0) return false;

    uint16_t peerMtu = pServer ? pServer->getPeerMTU(targetConn) : 23;
    size_t maxChunk = (peerMtu > 23) ? min((size_t)(peerMtu - 3), (size_t)240) : 20;
    uint16_t valHandle = configTxChar->getHandle();

    // Keep >= 6 NimBLE msys1 mbufs free so ble_hs_hci.c mem_split_frag & HID reports never deadlock on BLE_HS_ENOMEM,
    // while still allowing log downloads when 6-7 BLE links are active simultaneously
    const int MIN_FREE_MSYS_MBUFS = 6;

    for (size_t offset = 0; offset < len; offset += maxChunk) {
        size_t sliceLen = min(maxChunk, len - offset);
        bool sent = false;

        for (int attempt = 0; attempt < 120; attempt++) {
            if (overrideConnHandle == BLE_HS_CONN_HANDLE_NONE) {
                uint16_t activeWeb = getWebClientConnHandle();
                if (activeWeb == BLE_HS_CONN_HANDLE_NONE || activeWeb != targetConn) {
                    return false;
                }
            }
            if (ble_gap_conn_find(targetConn, &desc) != 0) {
                return false;
            }

            if (os_msys_num_free() < MIN_FREE_MSYS_MBUFS) {
                lastConfigActivityTime = millis();
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }

            os_mbuf* om = ble_hs_mbuf_from_flat(data + offset, sliceLen);
            if (!om) {
                lastConfigActivityTime = millis();
                vTaskDelay(pdMS_TO_TICKS(12));
                continue;
            }

            // ble_gatts_notify_custom always consumes/frees om even when returning an error
            int rc = ble_gatts_notify_custom(targetConn, valHandle, om);
            if (rc == 0) {
                sent = true;
                break;
            }
            if (rc == BLE_HS_ENOMEM || rc == BLE_HS_EBUSY || rc == BLE_HS_EAGAIN) {
                lastConfigActivityTime = millis();
                vTaskDelay(pdMS_TO_TICKS(12));
                continue;
            }
            logPrint("[BLE WEB TX ERROR] conn %d notify failed (rc=%d)", targetConn, rc);
            return false;
        }

        if (!sent) {
            logPrint("[BLE WEB TX ERROR] conn %d TX buffer congested timeout (free mbufs: %d)", targetConn, os_msys_num_free());
            return false;
        }

        lastConfigActivityTime = millis();
        if (interChunkDelayMs > 0) {
            vTaskDelay(pdMS_TO_TICKS(interChunkDelayMs));
        }
    }
    return true;
}

bool sendWebBlePayload(const uint8_t* data, size_t len, uint32_t interChunkDelayMs, uint16_t overrideConnHandle) {
    if (!data || len == 0 || !configTxChar) return false;
    if (s_webBleTxMutex && xSemaphoreTake(s_webBleTxMutex, pdMS_TO_TICKS(5000)) != pdTRUE) {
        return false;
    }
    bool ok = sendWebBlePayloadUnlocked(data, len, interChunkDelayMs, overrideConnHandle);
    if (s_webBleTxMutex) {
        xSemaphoreGive(s_webBleTxMutex);
    }
    return ok;
}

String getActiveAdvExcludedMac() {
    return g_activeAdvExcludedMac;
}

String getActiveWhitelistSummary() {
    if (g_webServiceActive) {
        return "OPEN (Web Service & New Device Pairing Mode)";
    }
    if (g_activeAdvWhitelistSig.length() > 0) {
        return "ACTIVE LAYOUT ONLY [" + g_activeAdvWhitelistSig + "]";
    }
    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    if (!adv || !adv->isAdvertising()) {
        return "ADVERTISING OFF (All layout PCs connected or no BLE PCs in layout)";
    }
    return "LOCKED";
}

static int buildDesiredLayoutWhitelist(String allowedMacs[], int maxAllowed, String& outExcludedMac, String& outSig) {
    outExcludedMac = "";
    if (!g_webServiceActive && usb_manager_is_pc_connected() && usb_device_get_bound_mac().length() > 0) {
        outExcludedMac = usb_device_get_bound_mac();
    }

    int allowedCount = 0;
    outSig = "";

    for (int i = 0; i < monitorCount; i++) {
        const String& mac = monitors[i].mac;
        if (mac.length() != 17) continue;
        if (mac.equals("USB")) continue;
        if (outExcludedMac.length() > 0 && mac.equals(outExcludedMac)) continue;
        if (targetMouseMac.length() > 0 && mac.equals(targetMouseMac)) continue;
        if (targetKeyboardMac.length() > 0 && mac.equals(targetKeyboardMac)) continue;

        bool duplicate = false;
        for (int k = 0; k < allowedCount; k++) {
            if (allowedMacs[k].equals(mac)) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate && allowedCount < maxAllowed) {
            allowedMacs[allowedCount++] = mac;
            if (outSig.length() > 0) outSig += ",";
            outSig += mac;
        }
    }
    return allowedCount;
}

static void syncBleWhitelist(NimBLEAdvertising* pAdvertising) {
    // 1. Clear current NimBLE hardware whitelist while advertising is stopped
    while (NimBLEDevice::getWhiteListCount() > 0) {
        NimBLEAddress addr = NimBLEDevice::getWhiteListAddress(0);
        if (!NimBLEDevice::whiteListRemove(addr)) {
            break;
        }
    }

    // 2. Collect ONLY BLE PC MACs belonging to the current active layout (minus any USB-C bound PC)
    String allowedMacs[16];
    String excludedMac = "";
    String desiredSig = "";
    int allowedCount = buildDesiredLayoutWhitelist(allowedMacs, 16, excludedMac, desiredSig);

    int numBonds = NimBLEDevice::getNumBonds();
    int addedToWl = 0;
    for (int i = 0; i < allowedCount; i++) {
        NimBLEAddress resolvedAddr(allowedMacs[i].c_str(), BLE_ADDR_PUBLIC);
        for (int b = 0; b < numBonds; b++) {
            NimBLEAddress bondAddr = NimBLEDevice::getBondedAddress(b);
            if (String(bondAddr.toString().c_str()).equals(allowedMacs[i])) {
                resolvedAddr = bondAddr; // Preserves exact BLE_ADDR_PUBLIC or BLE_ADDR_RANDOM from bond
                break;
            }
        }
        if (NimBLEDevice::whiteListAdd(resolvedAddr)) {
            addedToWl++;
        }
    }

    g_activeAdvExcludedMac = excludedMac;
    g_activeAdvWhitelistSig = desiredSig;

    if (addedToWl > 0) {
        // Hardware Filter Accept List: controller ignores scan & connect requests from all non-layout / foreign PCs!
        pAdvertising->setScanFilter(true, true);
        logPrint("[BLE Whitelist] 🛡️ Layout Filter ACTIVE: Allowed [%s] (%d PC)%s",
                 desiredSig.c_str(), addedToWl,
                 excludedMac.length() > 0 ? (" | USB-Excluded: " + excludedMac).c_str() : "");
    } else {
        pAdvertising->setScanFilter(true, true);
    }
}

void startHidAdvertising() {
    NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
    if (!pAdvertising) return;
    if (pAdvertising->isAdvertising()) {
        pAdvertising->stop();
        logPrint("[BLE Server] Advertising STOPPED");
    }
    pAdvertising->reset();
    ble_gap_adv_rsp_set_data(NULL, 0);

    String devName = getFullBleDeviceName();
    ble_svc_gap_device_name_set(devName.c_str());
    ble_svc_gap_device_appearance_set(HID_MOUSE);

    pAdvertising->setName(devName.c_str());
    pAdvertising->setAppearance(HID_MOUSE); // 0x03C2 Mouse Appearance to enable macOS 7.5ms low latency mode
    pAdvertising->removeServices();
    if (hidDevice && hidDevice->hidService()) {
        pAdvertising->addServiceUUID(hidDevice->hidService()->getUUID());
    }
    pAdvertising->setScanResponse(false);
    syncBleWhitelist(pAdvertising);
    pAdvertising->start();
    logPrint("[BLE Server] Advertising '%s' HID Combo (Whitelist Locked to Active Layout)", devName.c_str());
}

void startWebAdvertising() {
    NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
    if (!pAdvertising) return;
    if (pAdvertising->isAdvertising()) {
        pAdvertising->stop();
        logPrint("[BLE Server] Advertising STOPPED");
    }
    pAdvertising->reset();
    g_activeAdvExcludedMac = "";
    g_activeAdvWhitelistSig = "";
    pAdvertising->setScanFilter(false, false); // Open whitelist so Web Browser AND brand-new smartphones/PCs can pair via BOOT 2s!

    String devName = getFullBleDeviceName();
    ble_svc_gap_device_name_set(devName.c_str());
    ble_svc_gap_device_appearance_set(HID_MOUSE);

    // Primary Adv (<= 31 bytes): Flags (3) + Appearance HID_MOUSE 0x03C2 (4) + Service 0x1812 (4) + Name (<= 20)
    // Explicit non-zero HID_MOUSE (0x03C2 -> CoD 0x0580) forces Android/Samsung btif_dm (if (cod != 0)) to overwrite
    // any stale Keyboard DevClass (0x0540) in bt_config.conf, while 0x2A4B/0x2A32 READ_ENC prevents unencrypted HID
    // report map inspection before SMP completes — ensuring Samsung prompts for PIN 123456 just like Windows & macOS!
    NimBLEAdvertisementData advData;
    advData.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
    advData.setAppearance(HID_MOUSE);
    advData.setCompleteServices(NimBLEUUID((uint16_t)0x1812));
    advData.setName(devName.c_str());

    // Scan Response (18 bytes <= 31): 128-bit CONFIG_SERVICE_UUID for Web Bluetooth service filter
    NimBLEAdvertisementData scanData;
    scanData.setCompleteServices(NimBLEUUID(CONFIG_SERVICE_UUID));

    pAdvertising->setAdvertisementData(advData);
    pAdvertising->setScanResponseData(scanData);
    pAdvertising->setScanResponse(true);
    pAdvertising->start();
    logPrint("[BLE Server] 🟣 Web Service & New Device Pairing Mode ACTIVE as '%s' (Whitelist OPEN)!", devName.c_str());
}

void refreshBleDeviceName() {
    String devName = getFullBleDeviceName();
    ble_svc_gap_device_name_set(devName.c_str());
    logPrint("[BLE Server] Device name updated -> '%s'", devName.c_str());
    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    if (adv && adv->isAdvertising()) {
        adv->stop();
    }
}

void activateWebServiceMode() {
    if (g_webServiceActive && g_webClientConnected) {
        logPrint("[BLE Server] 🟣 Web client already connected. Holding connection & ensuring open pairing advertising.");
        checkAndResumeAdvertising();
        return;
    }
    g_webServiceActive = true;
    g_webServiceStartTime = millis();
    g_webClientConnected = false;
    g_webClientConnHandle = BLE_HS_CONN_HANDLE_NONE;
    lastConfigActivityTime = 0;
    led_indicator_set_web_service_active(true);
    startWebAdvertising();
}

void deactivateWebServiceMode(bool notifyClient) {
    if (!g_webServiceActive) return;
    uint16_t prevWebConn = (notifyClient && g_webClientConnected) ? g_webClientConnHandle : BLE_HS_CONN_HANDLE_NONE;
    if (prevWebConn != BLE_HS_CONN_HANDLE_NONE) {
        const char* offMsg = "WEB_SERVICE_OFF\n";
        sendWebBlePayload((const uint8_t*)offMsg, strlen(offMsg), 0, prevWebConn);
    }
    log_manager_set_ble_live(false);
    resetBleCommandReceiver(true);
    g_webServiceActive = false;
    g_webClientConnected = false;
    g_webClientConnHandle = BLE_HS_CONN_HANDLE_NONE;
    g_webServiceStartTime = 0;
    lastConfigActivityTime = 0;
    isWebBleAuthenticated = false;
    currentAuthNonce = "";
    for (int i = 0; i < MAX_NON_KVM_CLIENTS; i++) {
        nonKvmClients[i].isWebConfig = false;
    }
    led_indicator_set_web_service_active(false);
    logPrint("[BLE Server] ⚪ Web Service Mode DEACTIVATED. Resuming HID mode.");
    updateKvmPowerAndRateProfiles("", true);
    checkAndResumeAdvertising();
    ejectUsbBoundBleClient();
}

void checkWebServiceTimeout() {
    if (!g_webServiceActive) return;

    if (!g_webClientConnected) {
        bool pairingCandidateActive = false;
        for (int i = 0; i < MAX_NON_KVM_CLIENTS; i++) {
            if (nonKvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE && !nonKvmClients[i].isWebConfig) {
                pairingCandidateActive = true;
                break;
            }
        }
        if (pairingCandidateActive) {
            return; // Hold Web Service Mode open while a new smartphone/PC is entering its pairing PIN
        }
        uint32_t startMs = g_webServiceStartTime;
        uint32_t now = millis();
        if (startMs > 0 && (int32_t)(now - startMs) >= 60000) {
            logPrint("[BLE Server] ⏳ Web Service 60s timeout expired with no browser connection.");
            deactivateWebServiceMode();
        }
    } else {
        // Connected mode: hold connection indefinitely while web page is open.
        // Inactivity watchdog: if no BLE command/ping received for 30s (e.g. browser closed/refreshed without clean disconnect), shut down.
        // Read lastConfigActivityTime BEFORE millis() and use signed diff to prevent cross-core/cross-task uint32_t underflow!
        uint32_t lastAct = lastConfigActivityTime;
        uint32_t now = millis();
        if (lastAct > 0 && (int32_t)(now - lastAct) >= 30000) {
            logPrint("[BLE Server] ⏳ Web client heartbeat lost (>30s no activity). Shutting down Web Service.");
            deactivateWebServiceMode();
        }
    }
}

void ejectUsbBoundBleClient() {
    if (g_webServiceActive) return; // Hold USB-bound PC ejection while Web Service Mode is active to prevent reconnect storm
    if (!usb_manager_is_pc_connected()) return;
    String boundMac = usb_device_get_bound_mac();
    if (boundMac.length() == 0) return;

    // 1. Update advertising & hardware whitelist FIRST so the disconnected PC cannot bounce back
    checkAndResumeAdvertising();

    // 2. Defer the BLE disconnect slightly (80ms) so it never executes inside a NimBLE GAP/GATT callback
    static volatile bool s_ejectTaskActive = false;
    if (s_ejectTaskActive) return;
    s_ejectTaskActive = true;

    if (xTaskCreate([](void* param) {
        vTaskDelay(pdMS_TO_TICKS(80));
        if (!g_webServiceActive && usb_manager_is_pc_connected()) {
            String bMac = usb_device_get_bound_mac();
            NimBLEServer* srv = NimBLEDevice::getServer();
            if (srv && bMac.length() > 0) {
                for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                    if (kvmClients[i].active && kvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE &&
                        kvmClients[i].mac.equals(bMac)) {
                        if (g_webServiceActive && kvmClients[i].conn_id == g_webClientConnHandle) continue;
                        logPrint("[BLE Server] 🔌 Ejecting redundant BLE connection for USB-C PC %s (conn: %d) -> 1000Hz Wired USB active & Whitelist locked",
                                 kvmClients[i].mac.c_str(), kvmClients[i].conn_id);
                        srv->disconnect(kvmClients[i].conn_id);
                    }
                }
            }
        }
        s_ejectTaskActive = false;
        vTaskDelete(NULL);
    }, "usbBleEjectTask", 3072, NULL, 1, NULL) != pdPASS) {
        s_ejectTaskActive = false;
    }
}

void disconnectNonLayoutClients() {
    NimBLEServer* srv = NimBLEDevice::getServer();
    if (!srv) return;
    static uint32_t s_lastEjectMs[16] = {0};
    uint32_t now = millis();

    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
        if (kvmClients[i].active && kvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE) {
            uint16_t cid = kvmClients[i].conn_id;
            if (g_webServiceActive && cid == g_webClientConnHandle) continue;
            if (targetMouseMac.length() > 0 && kvmClients[i].mac.equals(targetMouseMac)) continue;
            if (targetKeyboardMac.length() > 0 && kvmClients[i].mac.equals(targetKeyboardMac)) continue;
            if (!isMacInActiveLayout(kvmClients[i].mac)) {
                if (cid < 16 && (now - s_lastEjectMs[cid] < 600)) continue;
                if (cid < 16) s_lastEjectMs[cid] = now;
                logPrint("[BLE Server] ✂ Ejecting non-layout PC %s (conn: %d) -> Not in active layout",
                         kvmClients[i].mac.c_str(), cid);
                srv->disconnect(cid);
            }
        }
    }
    for (int i = 0; i < MAX_NON_KVM_CLIENTS; i++) {
        uint16_t cid = nonKvmClients[i].conn_id;
        if (cid != BLE_HS_CONN_HANDLE_NONE && !nonKvmClients[i].isWebConfig) {
            if (!isMacInActiveLayout(nonKvmClients[i].mac)) {
                if (cid < 16 && (now - s_lastEjectMs[cid] < 600)) continue;
                if (cid < 16) s_lastEjectMs[cid] = now;
                srv->disconnect(cid);
            }
        }
    }
}

static SemaphoreHandle_t g_advMutex = NULL;

void checkAndResumeAdvertising() {
    if (g_advMutex == NULL) {
        g_advMutex = xSemaphoreCreateMutex();
    }
    if (xSemaphoreTake(g_advMutex, pdMS_TO_TICKS(250)) != pdTRUE) {
        s_advSyncPending = true;
        return; // Defer sync to main loop checkWebGracePeriod()
    }
    s_advSyncPending = false;

    if (isHostConnectingPeripheral()) {
        s_advSyncPending = true;
        xSemaphoreGive(g_advMutex);
        return; // Do not resume advertising while a peripheral connection/handshake is in progress!
    }

    if (g_webServiceActive) {
        // Keep open advertising running throughout Web Service Mode — even while Web Browser is connected —
        // so the user can discover and pair brand-new smartphones/PCs simultaneously (up to 8 total BLE links).
        NimBLEServer* srv = NimBLEDevice::getServer();
        bool hasConnSlot = !srv || (srv->getConnectedCount() < 8);
        NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
        if (hasConnSlot) {
            if (adv && !adv->isAdvertising()) {
                startWebAdvertising();
            }
        } else if (adv && adv->isAdvertising()) {
            adv->stop();
        }
        xSemaphoreGive(g_advMutex);
        return;
    }

    int activeCount = 0;
    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
        if (kvmClients[i].active) activeCount++;
    }

    int maxAllowedPcConnections = max(2, 8 - (targetMouseMac.length() > 0 ? 1 : 0) - (targetKeyboardMac.length() > 0 ? 1 : 0));
    int layoutPcs = getActiveLayoutPcCount();
    int connectedLayoutPcs = getConnectedLayoutPcCount();

    bool mouseReady = (targetMouseMac.length() == 0) || mouseConnected || logi_bolt_is_mouse_connected();
    bool kbReady = (targetKeyboardMac.length() == 0) || kbConnected;
    bool allLayoutConnected = (layoutPcs > 0) && (connectedLayoutPcs >= layoutPcs);

    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    String allowedBleMacs[16];
    String desiredExcludedMac = "";
    String desiredWhitelistSig = "";
    int allowedBleCount = buildDesiredLayoutWhitelist(allowedBleMacs, 16, desiredExcludedMac, desiredWhitelistSig);

    // 1. If all layout PCs are already connected OR there are zero BLE PCs in the active layout:
    //    Stop advertising immediately and eject any non-layout BLE PCs.
    if (allLayoutConnected || allowedBleCount == 0) {
        if ((adv && adv->isAdvertising()) || ble_gap_adv_active()) {
            if (adv && adv->isAdvertising()) {
                adv->stop();
            } else {
                ble_gap_adv_stop();
            }
            g_activeAdvExcludedMac = "";
            g_activeAdvWhitelistSig = "";
            if (allLayoutConnected) {
                logPrint("[BLE Server] Advertising STOPPED. 🛑 All layout PCs (%d/%d) connected (Mouse: %d, KB: %d)",
                         connectedLayoutPcs, layoutPcs,
                         (mouseConnected || logi_bolt_is_mouse_connected()) ? 1 : 0,
                         kbConnected ? 1 : 0);
            } else {
                logPrint("[BLE Server] Advertising STOPPED. 🛑 No BLE PCs assigned in active layout (Hold BOOT 2s to pair/configure)");
            }
        }
        disconnectNonLayoutClients();
    } else if (activeCount < maxAllowedPcConnections) {
        // 2. Waiting for active-layout BLE PCs: lock hardware Whitelist strictly to active-layout MACs FIRST,
        //    then eject any connected non-layout PCs so they cannot bounce back!
        if (adv && (!adv->isAdvertising() ||
                    !g_activeAdvExcludedMac.equals(desiredExcludedMac) ||
                    !g_activeAdvWhitelistSig.equals(desiredWhitelistSig))) {
            logPrint("[BLE Server] Advertising active (PCs: %d/%d [Layout: %d/%d] | Mouse: %d | KB: %d | Allowed: [%s])",
                     activeCount, maxAllowedPcConnections, connectedLayoutPcs, layoutPcs,
                     (mouseConnected || logi_bolt_is_mouse_connected()) ? 1 : 0,
                     kbConnected ? 1 : 0,
                     desiredWhitelistSig.c_str());
            startHidAdvertising();
        }
        disconnectNonLayoutClients();
    } else {
        if (adv && adv->isAdvertising()) {
            adv->stop();
            g_activeAdvExcludedMac = "";
            g_activeAdvWhitelistSig = "";
            logPrint("[BLE Server] Advertising STOPPED. All %d connection slots full", activeCount);
        }
        disconnectNonLayoutClients();
    }
    xSemaphoreGive(g_advMutex);
}

void markClientAsWebConfig(uint16_t connHandle) {
    if (g_webServiceActive) {
        bool wasConnected = g_webClientConnected;
        g_webClientConnected = true;
        if (connHandle != BLE_HS_CONN_HANDLE_NONE) {
            g_webClientConnHandle = connHandle;
        }
        lastConfigActivityTime = millis();
        if (!wasConnected) {
            logPrint("[BLE Server] 🟣 Web Browser active on conn %d (Holding Web Service session & keeping pairing advertising OPEN)", connHandle);
            if (connHandle != BLE_HS_CONN_HANDLE_NONE && pServer) {
                ble_gap_conn_desc d;
                if (ble_gap_conn_find(connHandle, &d) == 0 && d.sec_state.encrypted && d.conn_itvl > 12) {
                    pServer->updateConnParams(connHandle, 6, 12, 0, 600);
                }
            }
            checkAndResumeAdvertising();
        }
    }
    for (int i = 0; i < MAX_NON_KVM_CLIENTS; i++) {
        if (nonKvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE && 
            (nonKvmClients[i].conn_id == connHandle || connHandle == BLE_HS_CONN_HANDLE_NONE)) {
            if (!nonKvmClients[i].isWebConfig) {
                nonKvmClients[i].isWebConfig = true;
                logPrint("[BLE Server] 🟣 Client %s (conn: %d) identified as Web Configurator (Holding connection indefinitely)",
                         nonKvmClients[i].mac.c_str(), nonKvmClients[i].conn_id);
            }
        }
    }
}

void checkWebGracePeriod() {
    NimBLEServer* pServer = NimBLEDevice::getServer();
    if (!pServer) return;

    if (s_advSyncPending && !isHostConnectingPeripheral()) {
        checkAndResumeAdvertising();
    }

    if (g_webServiceActive && !isHostConnectingPeripheral()) {
        NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
        if (adv && !adv->isAdvertising() && pServer->getConnectedCount() < 8) {
            checkAndResumeAdvertising();
        }
    }

    // Proactive SMP Security Request + Stuck half-open handshake watchdog for already-bonded KVM PCs:
    // 1) If a bonded PC opens an ACL link (e.g. Windows reconnecting while Web BLE tab is open) and hasn't started encryption
    //    within 1s, send an SMP Security Request (startSecurity) so the OS immediately encrypts with its stored LTK.
    // 2) If it still stalls unencrypted for >= 6s (outside Web Service Mode), reset the half-open link for a clean reconnect.
    static uint32_t s_secReqHandshakeTag[MAX_SUPPORTED_KVM_CLIENTS] = {0};
    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
        if (kvmClients[i].active && !kvmClients[i].hidSubscribed &&
            kvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE && kvmClients[i].handshakeStartMs > 0) {
            uint32_t hsStart = kvmClients[i].handshakeStartMs;
            int32_t connAgeSigned = (int32_t)(millis() - hsStart);
            if (connAgeSigned < 0) continue;
            uint32_t connAge = (uint32_t)connAgeSigned;
            ble_gap_conn_desc d;
            if (ble_gap_conn_find(kvmClients[i].conn_id, &d) == 0) {
                bool isBondedPeer = NimBLEDevice::isBonded(NimBLEAddress(d.peer_ota_addr)) ||
                                    NimBLEDevice::isBonded(NimBLEAddress(d.peer_id_addr));
                if (isBondedPeer && !d.sec_state.encrypted) {
                    if (connAge >= 1000 && connAge < 6000 &&
                        s_secReqHandshakeTag[i] != hsStart) {
                        s_secReqHandshakeTag[i] = hsStart;
                        int secRc = NimBLEDevice::startSecurity(kvmClients[i].conn_id);
                        logPrint("[BLE Security] 🔐 Requested encryption for bonded PC %s (conn: %d, rc=%d)",
                                 kvmClients[i].mac.c_str(), kvmClients[i].conn_id, secRc);
                    } else if (!g_webServiceActive && connAge >= 6000) {
                        logPrint("[BLE Watchdog] ⚡ Bonded PC %s (conn: %d) stuck unencrypted for %lus -> Resetting half-open link for clean reconnect!",
                                 kvmClients[i].mac.c_str(), kvmClients[i].conn_id, (unsigned long)(connAge / 1000));
                        kvmClients[i].handshakeStartMs = millis();
                        pServer->disconnect(kvmClients[i].conn_id);
                    }
                }
            }
        }
    }

    if (monitorCount == 0) return; // Allow unconfigured setup
    for (int i = 0; i < MAX_NON_KVM_CLIENTS; i++) {
        if (nonKvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE) {
            // Safety check: if device is a known KVM client or is bonded/authenticated, do NOT disconnect it!
            if (isKnownKvmClient(nonKvmClients[i].mac) || NimBLEDevice::isBonded(NimBLEAddress(nonKvmClients[i].mac.c_str()))) {
                nonKvmClients[i].conn_id = BLE_HS_CONN_HANDLE_NONE;
                nonKvmClients[i].mac = "";
                nonKvmClients[i].connectedTimeMs = 0;
                nonKvmClients[i].isWebConfig = false;
                continue;
            }
            uint32_t connMs = nonKvmClients[i].connectedTimeMs;
            int32_t elapsed = (int32_t)(millis() - connMs);
            if (!nonKvmClients[i].isWebConfig && connMs > 0 && elapsed >= 45000) { // 45 seconds to allow user to enter PIN
                logPrint("[BLE Server] ⛔ REJECTED: Unknown device %s is NOT a KVM client and no Web Config / Pairing activity after 45s! Disconnecting...",
                         nonKvmClients[i].mac.c_str());
                pServer->disconnect(nonKvmClients[i].conn_id);
                nonKvmClients[i].conn_id = BLE_HS_CONN_HANDLE_NONE;
                nonKvmClients[i].mac = "";
                nonKvmClients[i].connectedTimeMs = 0;
                nonKvmClients[i].isWebConfig = false;
            }
        }
    }
}

// --- Asynchronous BLE Link Metrics & PHY Status Logger ---
void checkAndLogPhyStatus(uint16_t connHandle, const char* deviceLabel) {
    if (connHandle == BLE_HS_CONN_HANDLE_NONE) return;
    struct PhyCheckParams {
        uint16_t handle;
        char label[32];
    };
    PhyCheckParams* params = new PhyCheckParams();
    params->handle = connHandle;
    strncpy(params->label, deviceLabel, sizeof(params->label) - 1);
    params->label[sizeof(params->label) - 1] = '\0';

    xTaskCreate([](void* param) {
        PhyCheckParams* p = (PhyCheckParams*)param;
        vTaskDelay(pdMS_TO_TICKS(1500));
        uint8_t txPhy = 0, rxPhy = 0;
        ble_gap_read_le_phy(p->handle, &txPhy, &rxPhy);
        if (txPhy != 2 && rxPhy != 2) {
            ble_gap_set_prefered_le_phy(p->handle, BLE_GAP_LE_PHY_2M_MASK, BLE_GAP_LE_PHY_2M_MASK, 0);
            vTaskDelay(pdMS_TO_TICKS(1500));
            ble_gap_read_le_phy(p->handle, &txPhy, &rxPhy);
        }
        ble_gap_conn_desc desc;
        if (ble_gap_conn_find(p->handle, &desc) == 0) {
            logPrint("[BLE SERVER] LINK METRICS %s (conn: %d) -> Itvl: %.2f ms (itvl: %d) | Latency: %d | Timeout: %d ms | TX: %s | RX: %s",
                     p->label, p->handle,
                     desc.conn_itvl * 1.25f, desc.conn_itvl,
                     desc.conn_latency,
                     desc.supervision_timeout * 10,
                     txPhy == 2 ? "2M (⚡)" : (txPhy == 1 ? "1M" : "CODED"),
                     rxPhy == 2 ? "2M (⚡)" : (rxPhy == 1 ? "1M" : "CODED"));
        }
        delete p;
        vTaskDelete(NULL);
    }, "phyCheckTask", 4096, params, 1, NULL);
}

/**
 * @brief Dynamic Link Optimization Subsystem ("Active Turbo + Background Standby")
 * When mouse is active (BLE or Logi Bolt), connected PCs are kept in Permanent Turbo (Latency 0)
 * to eliminate switch lag and ensure instantaneous 32ms/87ms border crossings.
 * When mouse is disconnected, PCs are shifted to Standby (Windows Latency 4, macOS Latency 22)
 * to conserve host battery and keep radio airtime 100% free for peripheral pairing/reconnection.
 */
static SemaphoreHandle_t s_rateProfileMutex = nullptr;

void updateKvmPowerAndRateProfiles(String activeMac, bool force) {
    NimBLEServer* pServer = NimBLEDevice::getServer();
    if (!pServer) return;

    if (!s_rateProfileMutex) {
        s_rateProfileMutex = xSemaphoreCreateMutex();
    }
    bool rateLocked = (s_rateProfileMutex && !xPortInIsrContext() &&
                       xSemaphoreTake(s_rateProfileMutex, pdMS_TO_TICKS(1500)) == pdTRUE);

    bool isMouseActive = mouseConnected || logi_bolt_is_mouse_connected();
    bool isPeripheralConnecting = isHostConnectingPeripheral();

    // ESP32-S3 handles 1 active macOS link at 7.5ms during ble_gap_connect,
    // but >= 2 simultaneous 7.5ms links cause persistent rc=525 (Limited Resources) collisions.
    bool yieldMacForPeripheral = isPeripheralConnecting && (getConnectedLayoutBlePcCountByOs(OS_MAC) >= 2);

    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
        if (!kvmClients[i].active || kvmClients[i].conn_id == BLE_HS_CONN_HANDLE_NONE) continue;

        String clientMac = kvmClients[i].mac;
        if (targetMouseMac.length() > 0 && clientMac.equals(targetMouseMac)) continue;
        if (targetKeyboardMac.length() > 0 && clientMac.equals(targetKeyboardMac)) continue;

        // Detect OS type from monitor configuration
        int clientOs = OS_WINDOWS;
        for (int m = 0; m < monitorCount; m++) {
            if (monitors[m].mac.equals(clientMac)) {
                clientOs = monitors[m].os;
                break;
            }
        }

        bool inLayout = (monitorCount == 0) || isMacInActiveLayout(clientMac);
        bool isUsbHost = (usb_device_is_connected() && clientMac.length() > 0 && clientMac.equals(usb_device_get_bound_mac()));
        bool shouldBeTurbo = isMouseActive && !isUsbHost && inLayout && ((clientOs == OS_MAC && !yieldMacForPeripheral) || !isPeripheralConnecting);

        uint16_t minItvl;
        uint16_t maxItvl;
        uint16_t timeout;
        uint16_t targetLatency;

        if (isActiveWebClientConn(kvmClients[i].conn_id)) {
            // Keep active Web BLE client at fast interval so log downloads & config transfers never stall in Standby
            minItvl = 6;
            maxItvl = 12;
            timeout = (clientOs == OS_MAC) ? 216 : 600;
            targetLatency = 0;
        } else if (!inLayout) {
            // Deep Standby for PCs outside the active layout (100.00..125.00 ms, Latency: 10, Timeout: 6000 ms)
            // Keeps Windows/macOS connected without spamming radio time slots (transmits ~1 packet per 1.1s)
            minItvl = 80;
            maxItvl = 100;
            timeout = 600;
            targetLatency = 10;
        } else if (!shouldBeTurbo) {
            // Idle Standby while mouse is disconnected OR while dialing a peripheral:
            // Temporarily freeing 7.5ms slots prevents ESP32 controller rc=525 collisions during ble_gap_connect!
            if (clientOs == OS_MAC) {
                if (yieldMacForPeripheral) {
                    // Temporarily step macOS to Apple-compliant 15..30ms when >= 2 MacBooks are connected over BLE
                    minItvl = 12;
                    maxItvl = 24;
                    timeout = 216;
                    targetLatency = 4;
                } else {
                    // Normal idle or single MacBook: macOS native 7.5ms / Latency 44 (~337ms wake)
                    minItvl = 6;
                    maxItvl = 6;
                    timeout = 216;
                    targetLatency = 44;
                }
            } else {
                // Windows stays in 30ms Standby (itvl 24..24, Latency 4, Timeout 6000ms), 100% freeing the radio
                // schedule for ESP32 central role to connect mouse and keyboard without rc=525 collision!
                minItvl = 24;
                maxItvl = 24;
                timeout = 600;
                targetLatency = 4;
            }
        } else {
            // Rate Profiles for Active Layout PCs when mouse is ACTIVE:
            // Logitech MX Master 3S standard across both Mac and Windows:
            // Itvl: 7.50 ms (itvl 6), Latency: 44. Mac Timeout: 2160 ms (216), Win Timeout: 6000 ms (600).
            minItvl = 6;
            maxItvl = 6;
            timeout = (clientOs == OS_MAC) ? 216 : 600;
            targetLatency = 44;
        }

        // Check real hardware link state from NimBLE connection descriptor
        ble_gap_conn_desc desc;
        bool hasDesc = (ble_gap_conn_find(kvmClients[i].conn_id, &desc) == 0);
        if (!hasDesc || !desc.sec_state.encrypted) {
            // Link not yet encrypted (pairing or SMP handshake in progress) - never send LLCP param update!
            // Prevents status=35 transaction collision and Windows HidBthLe 5s descriptor timeout.
            continue;
        }

        // Debounce: If a param update for this exact target mode was sent recently, don't spam while waiting for host ack
        uint32_t lastUpd = kvmClients[i].lastParamUpdateMs;
        if (!force && kvmClients[i].isTurbo == shouldBeTurbo && lastUpd > 0 && (int32_t)(millis() - lastUpd) < 1200) {
            continue;
        }
        bool alreadyTarget = hasDesc &&
                      ((!inLayout && desc.conn_latency >= 30) ||
                       (desc.conn_latency == targetLatency &&
                        desc.conn_itvl >= minItvl && desc.conn_itvl <= maxItvl));
        kvmClients[i].isTurbo = shouldBeTurbo;
        if (!alreadyTarget) {
            kvmClients[i].lastParamUpdateMs = millis();
            pServer->updateConnParams(kvmClients[i].conn_id, minItvl, maxItvl, targetLatency, timeout);
            logPrint("[BLE Server] %s for %s PC: %s (Target: %.2f ms, Latency: %d)",
                    !inLayout ? "DEEP Standby💤" : (shouldBeTurbo ? "Enforcing TURBO⚡" : "Idle Standby💤"),
                    clientOs == OS_MAC ? "macOS" : "Windows",
                    clientMac.c_str(), minItvl * 1.25f, targetLatency);
            vTaskDelay(pdMS_TO_TICKS(100)); // Stagger connection updates to avoid L2CAP signaling collisions
        }
    }
    if (rateLocked) {
        xSemaphoreGive(s_rateProfileMutex);
    }
    updateSmartAccumulatorProfile();
}

class ServerCallbacks : public NimBLEServerCallbacks {
    uint32_t onPassKeyRequest() override {
        return g_blePairingPin;
    }
    void onConnUpdate(NimBLEServer* pServer, ble_gap_conn_desc* desc) override {
        for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
            if (kvmClients[i].conn_id == desc->conn_handle) {
                kvmClients[i].lastParamUpdateMs = 0;
                break;
            }
        }
        String peerMac = NimBLEAddress(desc->peer_ota_addr).toString().c_str();
        NimBLEAddress idAddr(desc->peer_id_addr);
        String idMac = idAddr.toString().c_str();
        String effectiveMac = (idMac.length() > 0 && idMac != "00:00:00:00:00:00") ? idMac : peerMac;

        bool isBonded = desc->sec_state.bonded ||
                        NimBLEDevice::isBonded(NimBLEAddress(desc->peer_ota_addr)) ||
                        NimBLEDevice::isBonded(NimBLEAddress(desc->peer_id_addr));

        bool inLayout = (monitorCount == 0) || isMacInActiveLayout(peerMac) || isMacInActiveLayout(effectiveMac);
        int pOs = OS_WINDOWS;
        for (int m = 0; m < monitorCount; m++) {
            if (monitors[m].mac.equals(peerMac) || monitors[m].mac.equals(effectiveMac)) {
                pOs = monitors[m].os;
                break;
            }
        }
        bool isTurboDesc = (pOs == OS_MAC) ? (desc->conn_itvl <= 8 && desc->conn_latency <= 44)
                                            : (desc->conn_itvl <= 8 && desc->conn_latency <= 44);
        const char* mode = (!isBonded) ? "PAIRING / UNBONDED (🔒)" :
                           ((!inLayout) ? "DEEP STANDBY (💤)" :
                           (isTurboDesc ? "ACTIVE TURBO (⚡)" : "BACKGROUND STANDBY (💤)"));
        logPrint("[BLE Server] Connection Metrics Applied -> PC: %s (conn: %d) | Itvl: %.2f ms (itvl: %d) | Latency: %d | Timeout: %d ms -> %s",
                 peerMac.c_str(), desc->conn_handle,
                 desc->conn_itvl * 1.25f, desc->conn_itvl,
                 desc->conn_latency,
                 desc->supervision_timeout * 10,
                 mode);

        updateSmartAccumulatorProfile();

        if (isHostConnectingPeripheral()) {
            return; // Never trigger LLCP Turbo re-assertion while a peripheral connection is in progress!
        }
        // Keep the link responsive during initial BLE bonding / PIN entry.
        // The normal profile is negotiated sequentially after authentication completes.
        if (!isBonded) {
            logPrint("[BLE Server] Peer %s is unbonded / pairing in progress. Keeping connection parameters untouched.", effectiveMac.c_str());
            return;
        }

        static uint32_t lastReassertTime[16] = {0};
        static volatile uint32_t s_demoteTaskMask = 0;
        static volatile uint32_t s_reTurboTaskMask = 0;
        uint16_t handle = desc->conn_handle;
        uint32_t now = millis();

        if (!inLayout && !isActiveWebClientConn(handle)) {
            // Non-layout PC: if connected with fast interval AND low latency (e.g. Windows default itvl 6, lat 0..4), demote to Deep Standby.
            // Do NOT fight macOS native hardware-subrated Latency 44 (~337ms effective wake interval), which AppleBluetoothHIDDriver enforces.
            if (desc->conn_itvl < 80 && desc->conn_latency < 30 && handle < 16 &&
                !(s_demoteTaskMask & (1UL << handle)) && (now - lastReassertTime[handle] > 5000)) {
                lastReassertTime[handle] = now;
                s_demoteTaskMask |= (1UL << handle);
                logPrint("[BLE Server] Non-Layout PC %s is in fast mode (itvl: %d, lat: %d). Demoting to Deep Standby...",
                         peerMac.c_str(), desc->conn_itvl, desc->conn_latency);
                if (xTaskCreate([](void* param) {
                    uint16_t connId = (uint16_t)(uintptr_t)param;
                    vTaskDelay(pdMS_TO_TICKS(1500));
                    NimBLEServer* pServer = NimBLEDevice::getServer();
                    if (pServer) {
                        ble_gap_conn_desc d;
                        if (ble_gap_conn_find(connId, &d) == 0 && d.conn_latency < 30) {
                            pServer->updateConnParams(connId, 80, 100, 10, 600);
                        }
                    }
                    if (connId < 16) s_demoteTaskMask &= ~(1UL << connId);
                    vTaskDelete(NULL);
                }, "deepStbyDemoteTask", 4096, (void*)(uintptr_t)handle, 1, NULL) != pdPASS) {
                    s_demoteTaskMask &= ~(1UL << handle);
                }
            }
            return;
        }

        bool isMouseActive = mouseConnected || logi_bolt_is_mouse_connected();
        String boundUsbMac = usb_device_get_bound_mac();
        bool isUsbHost = (usb_device_is_connected() && boundUsbMac.length() > 0 &&
                          (effectiveMac.equals(boundUsbMac) || peerMac.equals(boundUsbMac)));
        bool shouldBeTurbo = !isUsbHost && isMouseActive && inLayout;

        bool isSubOptimal = (pOs == OS_MAC) ? (desc->conn_itvl > 8)
                                            : (desc->conn_itvl > 9 || desc->conn_latency < 20);

        if (shouldBeTurbo && isSubOptimal && !isActiveWebClientConn(handle) && handle < 16 &&
            !(s_reTurboTaskMask & (1UL << handle)) &&
            (lastReassertTime[handle] == 0 || (int32_t)(now - lastReassertTime[handle]) > 2500)) {
            lastReassertTime[handle] = now;
            s_reTurboTaskMask |= (1UL << handle);
            logPrint("[BLE Server] Active PC %s in Sub-Optimal Mode (itvl: %d, latency: %d, shouldBeTurbo=1). Scheduling TURBO re-assertion...",
                     effectiveMac.c_str(), desc->conn_itvl, desc->conn_latency);
            if (xTaskCreate([](void* param) {
                uint16_t connId = (uint16_t)(uintptr_t)param;
                vTaskDelay(pdMS_TO_TICKS(1500));
                NimBLEServer* pServer = NimBLEDevice::getServer();
                if (pServer) {
                    ble_gap_conn_desc d;
                    if (ble_gap_conn_find(connId, &d) == 0) {
                        String pMac = NimBLEAddress(d.peer_ota_addr).toString().c_str();
                        String idM = NimBLEAddress(d.peer_id_addr).toString().c_str();
                        String effM = (idM.length() > 0 && idM != "00:00:00:00:00:00") ? idM : pMac;
                        int pcOs = OS_WINDOWS;
                        for (int m = 0; m < monitorCount; m++) {
                            if (monitors[m].mac.equals(effM) || monitors[m].mac.equals(pMac)) {
                                pcOs = monitors[m].os;
                                break;
                            }
                        }
                        if (pcOs == OS_MAC && d.conn_itvl > 8) {
                            pServer->updateConnParams(connId, 6, 6, 44, 216);
                            logPrint("[BLE Server] Re-asserted macOS TURBO for conn %d (Target: 7.50 ms, Latency: 44 ⚡)!", connId);
                        } else if (pcOs == OS_WINDOWS && (d.conn_itvl > 9 || d.conn_latency < 20)) {
                            pServer->updateConnParams(connId, 6, 6, 44, 600);
                            logPrint("[BLE Server] Re-asserted Windows TURBO for conn %d (Target: 7.50 ms, Latency: 44 ⚡)!", connId);
                        }
                    }
                }
                if (connId < 16) s_reTurboTaskMask &= ~(1UL << connId);
                vTaskDelete(NULL);
            }, "reTurboTask", 4096, (void*)(uintptr_t)desc->conn_handle, 1, NULL) != pdPASS) {
                s_reTurboTaskMask &= ~(1UL << handle);
            }
        }
    }
    void onConnect(NimBLEServer* pServer, ble_gap_conn_desc* desc) {
        String peerMac = NimBLEAddress(desc->peer_ota_addr).toString().c_str();
        NimBLEAddress idAddr(desc->peer_id_addr);
        String idMac = idAddr.toString().c_str();
        String effectiveMac = (idMac.length() > 0 && idMac != "00:00:00:00:00:00") ? idMac : peerMac;

        bool isPeripheral = (targetMouseMac.length() > 0 && (effectiveMac.equals(targetMouseMac) || peerMac.equals(targetMouseMac))) ||
                            (targetKeyboardMac.length() > 0 && (effectiveMac.equals(targetKeyboardMac) || peerMac.equals(targetKeyboardMac)));
        if (isPeripheral) {
            logPrint("[BLE Server] Peripheral (%s) connected. Skipping kvmClients registration.", effectiveMac.c_str());
            return;
        }

        logPrint("[BLE Server] PC Connected! MAC: %s (ID: %s, conn_handle: %d | itvl: %d | latency: %d | timeout: %d)",
                  peerMac.c_str(), effectiveMac.c_str(), desc->conn_handle, desc->conn_itvl, desc->conn_latency, desc->supervision_timeout);

        // Save connection
        bool isBondedPeer = NimBLEDevice::isBonded(NimBLEAddress(desc->peer_ota_addr)) ||
                            NimBLEDevice::isBonded(NimBLEAddress(desc->peer_id_addr));
        bool isLayoutPc = isMacInActiveLayout(peerMac) || isMacInActiveLayout(effectiveMac);
        bool isKnownPc = isLayoutPc || isKnownKvmClient(peerMac) || isKnownKvmClient(effectiveMac) || isBondedPeer;

        if (isKnownPc) {
            bool locked = lockKvmClients(200);
            bool updated = false;
            for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                if (kvmClients[i].mac.equals(effectiveMac) || kvmClients[i].mac.equals(peerMac)) {
                    kvmClients[i].conn_id = desc->conn_handle;
                    kvmClients[i].mac = effectiveMac;
                    kvmClients[i].active = true;
                    kvmClients[i].isTurbo = false;
                    kvmClients[i].hidSubscribed = false;
                    kvmClients[i].isHandshaking = true;
                    kvmClients[i].handshakeStartMs = millis();
                    updated = true;
                    break;
                }
            }
            if (!updated) {
                for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                    if (kvmClients[i].mac.length() == 0) {
                        kvmClients[i].conn_id = desc->conn_handle;
                        kvmClients[i].mac = effectiveMac;
                        kvmClients[i].name = "Paired Device";
                        kvmClients[i].active = true;
                        kvmClients[i].isTurbo = false;
                        kvmClients[i].hidSubscribed = false;
                        kvmClients[i].isHandshaking = true;
                        kvmClients[i].handshakeStartMs = millis();
                        break;
                    }
                }
            }
            if (locked) unlockKvmClients();
            if (monitorCount > 0 && !isLayoutPc && isBondedPeer) {
                static volatile uint32_t s_initDeepStbyMask = 0;
                uint16_t connHandle = desc->conn_handle;
                if (connHandle < 16 && !(s_initDeepStbyMask & (1UL << connHandle))) {
                    s_initDeepStbyMask |= (1UL << connHandle);
                    logPrint("[BLE Server] 💤 Background KVM PC %s (conn: %d) connected (not in active layout). Scheduling Deep Standby.", effectiveMac.c_str(), connHandle);
                    if (xTaskCreate([](void* p) {
                        uint16_t h = (uint16_t)(uintptr_t)p;
                        vTaskDelay(pdMS_TO_TICKS(1200)); // Allow pairing/encryption and initial link exchange to complete
                        NimBLEServer* srv = NimBLEDevice::getServer();
                        if (srv && !isActiveWebClientConn(h)) {
                            ble_gap_conn_desc d;
                            if (ble_gap_conn_find(h, &d) == 0 && d.conn_latency < 30) {
                                srv->updateConnParams(h, 80, 100, 10, 600);
                                logPrint("[BLE Server] 💤 Deep Standby applied to conn %d (Target: 100.00..125.00 ms, Latency: 10)", h);
                            }
                        }
                        if (h < 16) s_initDeepStbyMask &= ~(1UL << h);
                        vTaskDelete(NULL);
                    }, "deepStbyTask", 4096, (void*)(uintptr_t)connHandle, 1, NULL) != pdPASS) {
                        s_initDeepStbyMask &= ~(1UL << connHandle);
                    }
                }
            }

            // If already verified as USB-bound PC, eject redundant BLE link immediately;
            // otherwise wait until HID subscription completes (onBleClientHidSubscribed) to run Echo Probe.
            if (usb_device_get_bound_mac().equals(effectiveMac)) {
                int pcOs = OS_WINDOWS;
                for (int m = 0; m < monitorCount; m++) {
                    if (monitors[m].mac.equals(effectiveMac) || monitors[m].mac.equals(peerMac)) {
                        pcOs = monitors[m].os;
                        break;
                    }
                }
                usb_device_on_ble_connect(effectiveMac, pcOs);
            }
        } else {
            // Non-KVM Client (Candidate Web Bluetooth Configurator) - do NOT pollute kvmClients!
            bool slotted = false;
            // Remove from nonKvmClients if it was placed there during initial onConnect
            for (int i = 0; i < MAX_NON_KVM_CLIENTS; i++) {
                if (nonKvmClients[i].conn_id == BLE_HS_CONN_HANDLE_NONE || nonKvmClients[i].mac.equals(peerMac)) {
                    nonKvmClients[i].conn_id = desc->conn_handle;
                    nonKvmClients[i].mac = peerMac;
                    nonKvmClients[i].connectedTimeMs = millis();
                    nonKvmClients[i].isWebConfig = false;
                    slotted = true;
                    break;
                }
            }
            if (!slotted) {
                nonKvmClients[0].conn_id = desc->conn_handle;
                nonKvmClients[0].mac = peerMac;
                nonKvmClients[0].connectedTimeMs = millis();
                nonKvmClients[0].isWebConfig = false;
            }
            logPrint("[BLE Server] ⏳ Non-KVM Client %s (conn: %d) connected. Starting 45s Web Config & Pairing Grace Period...", effectiveMac.c_str(), desc->conn_handle);
        }

        // Note: Do NOT lock firstConnectedPcMac here in onConnect before encryption & HID subscription!
        // Whichever active-layout PC finishes HID subscription first (onBleClientHidSubscribed) will calibrate immediately.

        // Do not update connection parameters immediately in onConnect to prevent sch_prog.c assertion
        checkAndResumeAdvertising();
    }

    void onDisconnect(NimBLEServer* pServer, ble_gap_conn_desc* desc) {
        String peerMac = NimBLEAddress(desc->peer_ota_addr).toString().c_str();
        NimBLEAddress idAddr(desc->peer_id_addr);
        String idMac = idAddr.toString().c_str();
        String effectiveMac = (idMac.length() > 0 && idMac != "00:00:00:00:00:00") ? idMac : peerMac;
        logPrint("[BLE Server] PC Disconnected! MAC: %s (ID: %s, conn_handle: %d)",
                 peerMac.c_str(), effectiveMac.c_str(), desc->conn_handle);

        bool isTheWebClient = (g_webClientConnHandle != BLE_HS_CONN_HANDLE_NONE && desc->conn_handle == g_webClientConnHandle);

        // Check if disconnected client was a non-KVM / Web client
        for (int i = 0; i < MAX_NON_KVM_CLIENTS; i++) {
            if (nonKvmClients[i].conn_id == desc->conn_handle ||
                nonKvmClients[i].mac.equals(peerMac) ||
                nonKvmClients[i].mac.equals(effectiveMac)) {
                if (nonKvmClients[i].isWebConfig) {
                    isTheWebClient = true;
                }
                nonKvmClients[i].conn_id = BLE_HS_CONN_HANDLE_NONE;
                nonKvmClients[i].mac = "";
                nonKvmClients[i].connectedTimeMs = 0;
                nonKvmClients[i].isWebConfig = false;
                break;
            }
        }

        if (isTheWebClient) {
            isWebBleAuthenticated = false; // Reset Web Bluetooth authorization on web client disconnect
            currentAuthNonce = "";
            logPrint("[BLE Server] 🟣 Web client (conn: %d) disconnected. Turning OFF Web Service.", desc->conn_handle);
            deactivateWebServiceMode();
        }

        for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
            if (kvmClients[i].conn_id == desc->conn_handle ||
                kvmClients[i].mac.equals(effectiveMac) ||
                kvmClients[i].mac.equals(peerMac)) {
                kvmClients[i].conn_id = BLE_HS_CONN_HANDLE_NONE;
                kvmClients[i].active = false;
                kvmClients[i].isTurbo = false;
                kvmClients[i].hidSubscribed = false;
                kvmClients[i].isHandshaking = false;
            }
        }

        String boundUsbMac = usb_device_get_bound_mac();
        bool isStillUsbConnected = usb_manager_is_pc_connected() &&
                                   boundUsbMac.length() > 0 &&
                                   (boundUsbMac.equals(effectiveMac) || boundUsbMac.equals(peerMac));

        if (!isStillUsbConnected) {
            // If the disconnected PC was the current active PC (or pending boot calibration target), failover to an HID-ready PC!
            bool wasCurrentActive = (monitorCount > 0 && currentMonitorIndex >= 0 && currentMonitorIndex < monitorCount &&
                                     (monitors[currentMonitorIndex].mac.equals(effectiveMac) ||
                                      monitors[currentMonitorIndex].mac.equals(peerMac)));
            bool wasPendingCalib  = (!isCalibrated &&
                                     (firstConnectedPcMac.equals(effectiveMac) || firstConnectedPcMac.equals(peerMac)));
            if (wasCurrentActive || wasPendingCalib) {
                isCalibrated = false;
                firstConnectedPcMac = "";
                // Check if any other PC is connected via USB first
                if (usb_manager_is_pc_connected() && boundUsbMac.length() > 0 &&
                    isMacInActiveLayout(boundUsbMac)) {
                    firstConnectedPcMac = boundUsbMac;
                } else {
                    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                        if (kvmClients[i].active && kvmClients[i].hidSubscribed &&
                            !kvmClients[i].mac.equals(effectiveMac) &&
                            !kvmClients[i].mac.equals(peerMac) &&
                            isMacInActiveLayout(kvmClients[i].mac)) {
                            firstConnectedPcMac = kvmClients[i].mac;
                            break;
                        }
                    }
                }
                if (firstConnectedPcMac.length() > 0) {
                    scheduleBootCalibration();
                    logPrint("[FAILOVER] Current PC %s disconnected! Switched control to active PC %s (Cursor at %ld, %ld)",
                             effectiveMac.c_str(), firstConnectedPcMac.c_str(), virtualX, virtualY);
                } else if (wasCurrentActive) {
                    logPrint("[FAILOVER] Current PC %s disconnected and no other active PC available.", effectiveMac.c_str());
                }
            }
            updateKvmPowerAndRateProfiles((isCalibrated && monitorCount > 0 && currentMonitorIndex >= 0 && currentMonitorIndex < monitorCount)
                                          ? monitors[currentMonitorIndex].mac : "");
        } else {
            logPrint("[BLE Server] PC %s BLE disconnected, but USB-C connection is ACTIVE (1000Hz). Preserving active control!", effectiveMac.c_str());
            updateKvmPowerAndRateProfiles(monitors[currentMonitorIndex].mac);
        }
        checkAndResumeAdvertising();
    }
};

class SecurityCallbacks : public NimBLESecurityCallbacks {
    uint32_t onPassKeyRequest() override {
        logPrint("[BLE Security] >>> onPassKeyRequest: Providing 6-digit BLE Pairing PIN <<<");
        return g_blePairingPin;
    }
    void onPassKeyNotify(uint32_t pass_key) override {
        logPrint("[BLE Security] =========================================");
        logPrint("[BLE Security] >>> TYPE THIS PASSKEY ON KEYBOARD: %06lu <<<", (unsigned long)pass_key);
        logPrint("[BLE Security] >>> AND PRESS ENTER ON MX KEYS S <<<");
        logPrint("[BLE Security] =========================================");
        notifyWebKbPasskeyPrompt(pass_key);
    }
    bool onConfirmPIN(uint32_t pass_key) override {
        logPrint("[BLE Security] =========================================");
        logPrint("[BLE Security] >>> onConfirmPIN: %06lu (auto-confirmed) <<<", (unsigned long)pass_key);
        logPrint("[BLE Security] =========================================");
        return true;
    }
    bool onSecurityRequest() override {
        logPrint("[BLE Security] onSecurityRequest -> Accepted");
        return true;
    }
    void onAuthenticationComplete(ble_gap_conn_desc* desc) override {
        String peerMac = NimBLEAddress(desc->peer_ota_addr).toString().c_str();
        logPrint("[BLE Security] Auth Complete for %s (conn: %d) | Encrypted: %d | Authenticated: %d | Bonded: %d",
                  peerMac.c_str(), desc->conn_handle, desc->sec_state.encrypted, desc->sec_state.authenticated, desc->sec_state.bonded);

        if (!desc->sec_state.bonded) {
            NimBLEAddress idAddr(desc->peer_id_addr);
            String idMac = idAddr.toString().c_str();
            String effMac = (idMac.length() > 0 && idMac != "00:00:00:00:00:00") ? idMac : peerMac;
            bool isProtectedDevice = isKnownKvmClient(peerMac) || isKnownKvmClient(effMac) ||
                                     (targetMouseMac.length() > 0 && (effMac.equals(targetMouseMac) || peerMac.equals(targetMouseMac))) ||
                                     (targetKeyboardMac.length() > 0 && (effMac.equals(targetKeyboardMac) || peerMac.equals(targetKeyboardMac)));
            if (!desc->sec_state.encrypted) {
                logPrint("[BLE Security] Handshake aborted before encryption for %s (conn: %d) -> Preserving NVS bonds.",
                         effMac.c_str(), desc->conn_handle);
            } else if (!isProtectedDevice) {
                logPrint("[BLE Security] Bonding incomplete (Bonded: 0) for %s! Clearing stale bond key to allow fresh pairing...", peerMac.c_str());
                NimBLEDevice::deleteBond(desc->peer_ota_addr);
            }
        } else {
            NimBLEAddress idAddr(desc->peer_id_addr);
            String idMac = idAddr.toString().c_str();
            String effectiveMac = (idMac.length() > 0 && idMac != "00:00:00:00:00:00") ? idMac : peerMac;

            bool isPeripheral = (targetMouseMac.length() > 0 && (effectiveMac.equals(targetMouseMac) || peerMac.equals(targetMouseMac))) ||
                                (targetKeyboardMac.length() > 0 && (effectiveMac.equals(targetKeyboardMac) || peerMac.equals(targetKeyboardMac)));
            if (isPeripheral) {
                logPrint("[BLE Security] Peripheral (%s) authenticated. Skipping kvmClients registration.", effectiveMac.c_str());
                return;
            }

            // Automatically register newly paired device into kvmClients (defer NVS save by 50ms into pcLinkSetupTask
            // so NimBLE ble_sm_persist_keys() has resolved any temporary RPA into the permanent Identity MAC).
            bool alreadyKvm = false;
            bool newlyRegistered = false;
            bool locked = lockKvmClients(200);
            for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                if ((desc->conn_handle != BLE_HS_CONN_HANDLE_NONE && kvmClients[i].conn_id == desc->conn_handle) ||
                    kvmClients[i].mac.equals(effectiveMac) ||
                    kvmClients[i].mac.equals(peerMac)) {
                    kvmClients[i].conn_id = desc->conn_handle;
                    if (!effectiveMac.equals(peerMac) || kvmClients[i].mac.length() == 0) {
                        kvmClients[i].mac = effectiveMac;
                    }
                    kvmClients[i].active = true;
                    alreadyKvm = true;
                    break;
                }
            }
            if (!alreadyKvm) {
                for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                    if (kvmClients[i].mac.length() == 0) {
                        kvmClients[i].conn_id = desc->conn_handle;
                        kvmClients[i].mac = effectiveMac;
                        kvmClients[i].name = "Paired Device";
                        kvmClients[i].active = true;
                        kvmClients[i].isTurbo = false;
                        newlyRegistered = true;
                        break;
                    }
                }
            }
            if (locked) unlockKvmClients();
            if (!alreadyKvm && !newlyRegistered) {
                logPrint("[BLE Security] ⚠️ All %d KVM client slots are full! Delete an unused client in Web UI before pairing %s.",
                         MAX_SUPPORTED_KVM_CLIENTS, effectiveMac.c_str());
                NimBLEDevice::deleteBond(desc->peer_id_addr);
                NimBLEDevice::deleteBond(desc->peer_ota_addr);
                return;
            }
            if (g_webServiceActive && !g_webClientConnected) {
                g_webServiceStartTime = millis(); // Refresh 60s window after successful pairing
            }

            for (int i = 0; i < MAX_NON_KVM_CLIENTS; i++) {
                if (nonKvmClients[i].conn_id == desc->conn_handle || 
                    nonKvmClients[i].mac.equals(peerMac) || 
                    nonKvmClients[i].mac.equals(effectiveMac)) {
                    nonKvmClients[i].conn_id = BLE_HS_CONN_HANDLE_NONE;
                    nonKvmClients[i].mac = "";
                    nonKvmClients[i].connectedTimeMs = 0;
                    nonKvmClients[i].isWebConfig = false;
                    break;
                }
            }

            int activeLayoutConnectedCount = 0;
            for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                if (kvmClients[i].active && isMacInActiveLayout(kvmClients[i].mac)) activeLayoutConnectedCount++;
            }
            if (!isCalibrated && activeLayoutConnectedCount == 1 && isMacInActiveLayout(effectiveMac)) {
                firstConnectedPcMac = effectiveMac;
                scheduleBootCalibration();
            }

            // Note: Do NOT call ble_svc_gatt_changed(0x0001, 0xffff) on routine reconnects!
            // Our GATT table is static; sending Service Changed (0x2A05) mid-subscribe causes Windows BthLEEnum
            // to tear down and invalidate HidBthLe's cached HID report handles.

            // Unified, sequential Link Setup Pipeline:
            // 1) Wait for initial GATT/HID handshake to settle
            // 2) Exclusively negotiate 2M PHY (avoids concurrent LLCP collisions)
            // 3) Enforce 7.50ms Rate Profile on quiet Link Layer
            // 4) Verify actual link interval and auto-reassert if suboptimal (guarded per conn_handle)
            static volatile uint32_t s_pcLinkSetupMask = 0;
            uint16_t setupHandle = desc->conn_handle;
            if (setupHandle < 16 && !(s_pcLinkSetupMask & (1UL << setupHandle))) {
                struct PcLinkSetupParams {
                    uint16_t connHandle;
                    String mac;
                    bool isNewPair;
                };
                PcLinkSetupParams* setupParams = new PcLinkSetupParams{setupHandle, effectiveMac, newlyRegistered};
                s_pcLinkSetupMask |= (1UL << setupHandle);

                if (xTaskCreate([](void* p) {
                    PcLinkSetupParams* params = (PcLinkSetupParams*)p;
                    uint16_t connHandle = params->connHandle;
                    String peerMac = params->mac;
                    bool isNewPair = params->isNewPair;
                    delete params;

                    // Wait 50ms so ble_sm_persist_keys() finishes resolving any temporary RPA into permanent peer_id_addr
                    vTaskDelay(pdMS_TO_TICKS(50));
                    ble_gap_conn_desc idDesc;
                    if (ble_gap_conn_find(connHandle, &idDesc) == 0) {
                        String idMacNow = NimBLEAddress(idDesc.peer_id_addr).toString().c_str();
                        if (idMacNow.length() > 0 && idMacNow != "00:00:00:00:00:00") {
                            peerMac = idMacNow;
                        }
                    }

                    int idSlot = -1;
                    int connSlot = -1;
                    bool needSave = isNewPair;
                    bool locked = lockKvmClients(200);
                    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                        if (kvmClients[i].mac.equals(peerMac)) idSlot = i;
                        if (kvmClients[i].conn_id == connHandle) connSlot = i;
                    }
                    if (idSlot >= 0 && connSlot >= 0 && idSlot != connSlot) {
                        kvmClients[idSlot].conn_id = connHandle;
                        kvmClients[idSlot].active = true;
                        kvmClients[connSlot] = KVMClient();
                        needSave = true;
                    } else if (connSlot >= 0 && !kvmClients[connSlot].mac.equals(peerMac)) {
                        kvmClients[connSlot].mac = peerMac;
                        needSave = true;
                    }
                    if (locked) unlockKvmClients();
                    if (needSave) {
                        logPrint("[BLE Security] 📱 Newly paired device %s persisted to NVS!", peerMac.c_str());
                        saveKvmClientsToPreferences();
                    }

                    // Step 1: Wait for initial encryption & GATT/HID service discovery to settle
                    vTaskDelay(pdMS_TO_TICKS(1750));

                    // Step 2: Request 2M PHY exclusively if not already 2M
                    uint8_t txPhy = 0, rxPhy = 0;
                    ble_gap_read_le_phy(connHandle, &txPhy, &rxPhy);
                    if (txPhy != 2 || rxPhy != 2) {
                        ble_gap_set_prefered_le_phy(connHandle, BLE_GAP_LE_PHY_2M_MASK, BLE_GAP_LE_PHY_2M_MASK, 0);
                        // Give controller time to complete LL_PHY_REQ / LL_PHY_UPDATE_IND cleanly
                        vTaskDelay(pdMS_TO_TICKS(1200));
                        ble_gap_read_le_phy(connHandle, &txPhy, &rxPhy);
                    }

                    // Step 3: Log PHY & link status
                    ble_gap_conn_desc d;
                    if (ble_gap_conn_find(connHandle, &d) == 0) {
                        logPrint("[BLE SERVER] LINK METRICS %s (conn: %d) -> Itvl: %.2f ms (itvl: %d) | Latency: %d | Timeout: %d ms | TX: %s | RX: %s",
                                 peerMac.c_str(), connHandle,
                                 d.conn_itvl * 1.25f, d.conn_itvl,
                                 d.conn_latency,
                                 d.supervision_timeout * 10,
                                 txPhy == 2 ? "2M (⚡)" : (txPhy == 1 ? "1M" : "CODED"),
                                 rxPhy == 2 ? "2M (⚡)" : (rxPhy == 1 ? "1M" : "CODED"));
                    }

                    // Step 4: Ensure LL channel is completely quiet before initiating connection parameter update
                    vTaskDelay(pdMS_TO_TICKS(400));

                    // Step 5: Enforce connection interval profile (force = true)
                    updateKvmPowerAndRateProfiles(peerMac, true);

                    // Step 6: Verification & Delayed Re-assertion watchdog
                    vTaskDelay(pdMS_TO_TICKS(5000));
                    if (ble_gap_conn_find(connHandle, &d) == 0) {
                        bool inLayout = (monitorCount == 0) || isMacInActiveLayout(peerMac);
                        bool isMouseActive = mouseConnected || logi_bolt_is_mouse_connected();
                        bool isUsbHost = (usb_device_is_connected() && peerMac.length() > 0 && peerMac.equals(usb_device_get_bound_mac()));
                        bool isPeripheralConnecting = isHostConnectingPeripheral();
                        bool shouldBeTurbo = isMouseActive && !isUsbHost && inLayout && !isPeripheralConnecting;
                        if (shouldBeTurbo && d.conn_itvl > 8) {
                            int pcOs = OS_WINDOWS;
                            for (int m = 0; m < monitorCount; m++) {
                                if (monitors[m].mac.equals(peerMac)) {
                                    pcOs = monitors[m].os;
                                    break;
                                }
                            }
                            NimBLEServer* srv = NimBLEDevice::getServer();
                            if (srv) {
                                if (pcOs == OS_MAC) {
                                    srv->updateConnParams(connHandle, 6, 6, 44, 216);
                                    logPrint("[BLE Server] Re-asserted macOS TURBO for conn %d (Target: 7.50 ms, Latency: 44 ⚡)!", connHandle);
                                } else if (pcOs == OS_WINDOWS) {
                                    srv->updateConnParams(connHandle, 6, 9, 44, 600);
                                    logPrint("[BLE Server] Re-asserted Windows TURBO for conn %d (Target: 7.50 ms, Latency: 44, ⚡)!", connHandle);
                                }
                            }
                        }
                    }

                    if (connHandle < 16) s_pcLinkSetupMask &= ~(1UL << connHandle);
                    vTaskDelete(NULL);
                }, "pcLinkSetupTask", 6144, setupParams, 1, NULL) != pdPASS) {
                    s_pcLinkSetupMask &= ~(1UL << setupHandle);
                    delete setupParams;
                }
            }
        }

        checkAndResumeAdvertising();
    }
};

String getMonDisplayName(int idx) {
    return monitors[idx].name;
}

int getActiveClientOs() {
    if (isForeignUsbOverrideActive()) {
        int uOs = usb_device_get_detected_os();
        return (uOs >= 0) ? uOs : OS_WINDOWS;
    }
    if (monitorCount > 0 && currentMonitorIndex < monitorCount) {
        return monitors[currentMonitorIndex].os;
    }
    return OS_WINDOWS;
}

uint16_t getTargetConnHandle(const String& targetMac) {
    if (targetMac.equals("USB")) {
        if (usb_manager_is_pc_connected()) {
            return CONN_HANDLE_USB_DEVICE;
        }
        return BLE_HS_CONN_HANDLE_NONE;
    }

    // 1. If physical USB-C cable is connected, check if targetMac is bound to USB
    if (usb_manager_is_pc_connected()) {
        String boundMac = usb_device_get_bound_mac();
        if (boundMac.length() > 0 && boundMac.equals(targetMac)) {
            return CONN_HANDLE_USB_DEVICE;
        }
    }

    // 2. Check if target MAC has an active AND HID-subscribed BLE connection
    //    (Never switch cursor or route HID packets onto a half-open unencrypted/unsubscribed link!)
    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
        if (kvmClients[i].active && kvmClients[i].hidSubscribed &&
            kvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE && kvmClients[i].mac.equals(targetMac)) {
            return kvmClients[i].conn_id;
        }
    }

    return BLE_HS_CONN_HANDLE_NONE;
}

// Send HID report directly to target connection handle
void sendHidReport(NimBLECharacteristic* pChar, uint16_t connHandle, const uint8_t* report, size_t length) {
    if (!pChar || !report || length == 0 || connHandle == BLE_HS_CONN_HANDLE_NONE) return;
    if (connHandle == CONN_HANDLE_USB_DEVICE) {
        if (pChar == keyboardInputChar && length >= 8) {
            usb_device_send_keyboard(report);
        } else if (pChar == mediaInputChar && length > 0) {
            uint16_t usage = (length >= 2) ? (uint16_t)(report[0] | (report[1] << 8)) : (uint16_t)report[0];
            usb_device_send_consumer(usage);
        } else if (pChar == macAbsInputChar && length >= 5) {
            usb_device_send_mac_abs(report);
        } else if (pChar == absInputChar && length >= 4) {
            usb_device_send_win_abs(report);
        }
        return;
    }
    os_mbuf *om = ble_hs_mbuf_from_flat(report, length);
    if (!om) return;
    int rc = ble_gatts_notify_custom(connHandle, pChar->getHandle(), om);
    if (rc != 0) {
        logPrint("[BLE NOTIFY ERROR] Char handle %d, conn %d, rc: %d", pChar->getHandle(), connHandle, rc);
    }
}

void checkKeepAlive() {
    static uint32_t lastKeepAliveCheck = 0;
    if (millis() - lastKeepAliveCheck < KEEPALIVE_INTERVAL_MS) return;
    lastKeepAliveCheck = millis();

    String currentActiveMac = "";
    if (monitorCount > 0 && currentMonitorIndex >= 0 && currentMonitorIndex < monitorCount) {
        currentActiveMac = monitors[currentMonitorIndex].mac;
    }

    String handledMacs[MAX_SUPPORTED_KVM_CLIENTS];
    int handledCount = 0;

    int keepAliveCandidates = 0;

    uint32_t lastUserAct = g_lastUserActivityMs;
    int32_t userIdleMs = (int32_t)(millis() - lastUserAct);

    // Foreign Boundless USB-C PC Keep-Alive (when foreign PC is connected via USB and idle >= 60s)
    if (g_foreignKeepAlive) {
        keepAliveCandidates++;
        if (isForeignUsbOverrideActive() && userIdleMs >= (int32_t)KEEPALIVE_INTERVAL_MS) {
            logPrint("[KeepAlive] Sending %ds micro-jiggle to Foreign USB-C PC (Idle)", KEEPALIVE_INTERVAL_SEC);
            sendRelative12Bit(CONN_HANDLE_USB_DEVICE, 1, 0);
            delay(10); // Allow host OS to register +1 before sending -1 compensation
            sendRelative12Bit(CONN_HANDLE_USB_DEVICE, -1, 0);
        }
    }

    for (int i = 0; i < monitorCount; i++) {
        if (monitors[i].keepAlive && monitors[i].mac.length() > 0) {
            keepAliveCandidates++;
            String targetMac = monitors[i].mac;

            // Do not send keepAlive if cursor is on this PC and user was active within last interval
            bool isCurrentActive = false;
            if (!isForeignUsbOverrideActive() && currentActiveMac.length() > 0) {
                if (targetMac.equals(currentActiveMac)) {
                    isCurrentActive = true;
                } else if (usb_manager_is_pc_connected()) {
                    String boundMac = usb_device_get_bound_mac();
                    if (boundMac.length() > 0) {
                        if (targetMac.equals("USB") && currentActiveMac.equals(boundMac)) {
                            isCurrentActive = true;
                        } else if (currentActiveMac.equals("USB") && targetMac.equals(boundMac)) {
                            isCurrentActive = true;
                        }
                    }
                }
            }
            if (isCurrentActive && userIdleMs < (int32_t)KEEPALIVE_INTERVAL_MS) {
                continue;
            }

            // Check if we already handled this MAC in this cycle
            bool alreadyDone = false;
            for (int h = 0; h < handledCount; h++) {
                if (handledMacs[h].equals(targetMac)) {
                    alreadyDone = true;
                    break;
                }
            }
            if (alreadyDone) continue;
            if (handledCount < MAX_SUPPORTED_KVM_CLIENTS) {
                handledMacs[handledCount++] = targetMac;
            }

            uint16_t connHandle = getTargetConnHandle(targetMac);
            if (connHandle != BLE_HS_CONN_HANDLE_NONE) {
                logPrint("[KeepAlive] Sending %ds micro-jiggle to %s (conn: %d%s)", KEEPALIVE_INTERVAL_SEC, targetMac.c_str(), connHandle, isCurrentActive ? ", Active Idle" : "");
                sendRelative12Bit(connHandle, 1, 0);
                delay(10); // Allow host OS to register +1 before sending -1 compensation
                sendRelative12Bit(connHandle, -1, 0);
            }
        }
    }

    if (keepAliveCandidates == 0 && monitorCount > 0) {
        static uint32_t lastNoticeMs = 0;
        if (millis() - lastNoticeMs > 60000 || lastNoticeMs == 0) {
            lastNoticeMs = millis();
            logPrint("[KeepAlive] Inactive: All %d monitors have KeepAlive DISABLED (0). Turn ON coffee cup icon in Web UI", monitorCount);
        }
    }
}

class HidInputCallbacks : public NimBLECharacteristicCallbacks {
    void onSubscribe(NimBLECharacteristic* pCharacteristic, ble_gap_conn_desc* desc, uint16_t subValue) override {
        if (!desc) return;
        String peerMac = NimBLEAddress(desc->peer_ota_addr).toString().c_str();
        NimBLEAddress idAddr(desc->peer_id_addr);
        String idMac = idAddr.toString().c_str();
        String effectiveMac = (idMac.length() > 0 && idMac != "00:00:00:00:00:00") ? idMac : peerMac;

        logPrint("[BLE HID] Client %s (conn: %d) subscribed to char %s (subValue: %d)",
                 effectiveMac.c_str(), desc->conn_handle, pCharacteristic->getUUID().toString().c_str(), subValue);

        if (subValue > 0) {
            onBleClientHidSubscribed(effectiveMac, pCharacteristic);
        }
    }
};

void printBondedDevices() {
    int numBonds = NimBLEDevice::getNumBonds();
    logPrint("[BLE NVS BONDS] Saved bonded devices count: %d", numBonds);
    for (int i = 0; i < numBonds; i++) {
        NimBLEAddress bondAddr = NimBLEDevice::getBondedAddress(i);
        String mac = bondAddr.toString().c_str();
        String devName = "";
        if (targetMouseMac.length() > 0 && mac.equals(targetMouseMac)) {
            devName = targetMouseName.length() > 0 ? targetMouseName : "BLE Mouse";
        } else if (targetKeyboardMac.length() > 0 && mac.equals(targetKeyboardMac)) {
            devName = targetKeyboardName.length() > 0 ? targetKeyboardName : "BLE Keyboard";
        } else {
            devName = getKvmClientNameByMac(mac);
        }
        logPrint("  -> #%d: MAC %s %s", i + 1, mac.c_str(), devName.c_str());
    }
}

void initBleServer() {
    if (!s_webBleTxMutex) {
        s_webBleTxMutex = xSemaphoreCreateMutex();
    }
    logPrint("[BLE] Initializing NimBLE...");
    uint8_t customMac[6];
    esp_read_mac(customMac, ESP_MAC_BT);
    customMac[5] += 0; // Increment to present fresh identity to PCs to reload new 12-bit Logitech HID descriptor
    esp_base_mac_addr_set(customMac);
    logPrint("[BLE] Custom Base MAC: %02x:%02x:%02x:%02x:%02x:%02x",
             customMac[0], customMac[1], customMac[2], customMac[3], customMac[4], customMac[5]);

    NimBLEDevice::init(getFullBleDeviceName().c_str());
    NimBLEDevice::setMTU(512);
    NimBLEDevice::setSecurityAuth(true, true, true); // (bonding=true, mitm=true -> Enforces 6-digit PIN passkey, sc=true)
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY); // Display Only: Prompts PC/Smartphone for PIN entry
    NimBLEDevice::setSecurityPasskey(g_blePairingPin);
    NimBLEDevice::setSecurityCallbacks(new SecurityCallbacks());
    NimBLEDevice::setSecurityInitKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
    NimBLEDevice::setSecurityRespKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
    
    printBondedDevices();
    syncOrphanBonds();
    
    // Setup BLE Server (Peripheral)
    pServer = NimBLEDevice::createServer();
    pServer->advertiseOnDisconnect(false); // Prevent NimBLE from auto-starting unfiltered advertising after disconnect!
    pServer->setCallbacks(new ServerCallbacks());
    hidDevice = new NimBLEHIDDevice(pServer);
    keyboardInputChar = hidDevice->inputReport(1); // Report ID 1: Standard Keyboard (6KRO)
    keyboardOutputChar = hidDevice->outputReport(1); // Report ID 1: Keyboard LEDs (Output)
    keyboardOutputChar->setCallbacks(new KeyboardOutputCallbacks());
    NimBLECharacteristic* bootOutputChar = hidDevice->bootOutput(); // UUID 0x2A32 (Boot Keyboard Output)
    bootOutputChar->setCallbacks(new KeyboardOutputCallbacks());
    inputChar = hidDevice->inputReport(2);         // Report ID 2: Relative Mouse
    absInputChar = hidDevice->inputReport(3);      // Report ID 3: Absolute Mouse / Pointer
    macAbsInputChar = hidDevice->inputReport(5);   // Report ID 5: macOS / iPadOS Digitizer
    mediaInputChar = hidDevice->inputReport(4);    // Report ID 4: Media / Consumer Keys

    HidInputCallbacks* hidCallbacks = new HidInputCallbacks();
    inputChar->setCallbacks(hidCallbacks);
    absInputChar->setCallbacks(hidCallbacks);
    macAbsInputChar->setCallbacks(hidCallbacks);
    
    hidDevice->manufacturer()->setValue("Logitech");
    hidDevice->pnp(0x01, 0x046d, 0xc52b, 0x0100);
    hidDevice->hidInfo(0x00, 0x01);
    
    hidDevice->reportMap((uint8_t*)hidReportMap, sizeof(hidReportMap));
    hidDevice->startServices();
    
    // Setup Custom Config Service ("ESP32 KVM Server")
    NimBLEService* pConfigService = pServer->createService(CONFIG_SERVICE_UUID);
    configTxChar = pConfigService->createCharacteristic(
                      CONFIG_TX_UUID,
                      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
                   );
    configTxChar->setCallbacks(new ConfigTxCallbacks());
    configRxChar = pConfigService->createCharacteristic(
                      CONFIG_RX_UUID,
                      NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
                   );
    configRxChar->setCallbacks(new ConfigRxCallbacks());
    pConfigService->start();
    pServer->start(); // Register GATT table while radio is idle (before hostScanDaemon starts GAP scanning)

    checkAndResumeAdvertising();
}
