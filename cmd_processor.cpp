#include "cmd_processor.h"
#include "kvm_config.h"
#include "usb_manager.h"
#include "ble_server.h"
#include "ble_central.h"
#include "logi_bolt.h"
#include "usb_device_engine.h"
#include "log_manager.h"
#include <ArduinoJson.h>
#include <nvs.h>
#include "mbedtls/sha256.h"

static const size_t BLE_RX_BUFFER_MAX_BYTES = 32768;
static String bleRxBuffer = "";
static SemaphoreHandle_t s_bleCmdMutex = nullptr;
static volatile uint16_t s_lastBleRxConnHandle = BLE_HS_CONN_HANDLE_NONE;

static bool lockBleCmdMutex(uint32_t timeoutMs = 1000) {
    if (!s_bleCmdMutex) {
        s_bleCmdMutex = xSemaphoreCreateMutex();
    }
    if (!s_bleCmdMutex) return false;
    return (xSemaphoreTake(s_bleCmdMutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE);
}

static void unlockBleCmdMutex() {
    if (s_bleCmdMutex) {
        xSemaphoreGive(s_bleCmdMutex);
    }
}

void resetBleCommandReceiver(bool clearQueue) {
    if (lockBleCmdMutex()) {
        bleRxBuffer = "";
        if (clearQueue) {
            bleCmdQueue.clear();
        }
        unlockBleCmdMutex();
    }
}

void enqueueBleCommand(const String& cmd) {
    if (lockBleCmdMutex()) {
        bleCmdQueue.push_back(cmd);
        unlockBleCmdMutex();
    }
}

bool dequeueBleCommand(String& outCmd) {
    bool hasCmd = false;
    if (lockBleCmdMutex(50)) {
        if (!bleCmdQueue.empty()) {
            outCmd = bleCmdQueue.front();
            bleCmdQueue.erase(bleCmdQueue.begin());
            hasCmd = true;
        }
        unlockBleCmdMutex();
    }
    return hasCmd;
}

void ConfigTxCallbacks::onSubscribe(NimBLECharacteristic* pCharacteristic, ble_gap_conn_desc* desc, uint16_t subValue) {
    if (!isWebServiceModeActive()) return;
    // Do NOT call markClientAsWebConfig on subValue > 0: NimBLE automatically replays stored NVS CCCDs
    // whenever any previously-used bonded PC reconnects, which would falsely claim the Web session and stop advertising!
    if (subValue == 0 && desc && isActiveWebClientConn(desc->conn_handle)) {
        logPrint("[BLE Server] 🟣 Web client (conn: %d) unsubscribed from Config TX notifications.", desc->conn_handle);
        deactivateWebServiceMode();
    }
}

void ConfigRxCallbacks::onWrite(NimBLECharacteristic* pCharacteristic, ble_gap_conn_desc* desc) {
    uint16_t connHandle = desc ? desc->conn_handle : BLE_HS_CONN_HANDLE_NONE;
    if (connHandle != BLE_HS_CONN_HANDLE_NONE) {
        s_lastBleRxConnHandle = connHandle;
    }
    if (isWebServiceModeActive()) {
        markClientAsWebConfig(connHandle);
    }
    std::string rxValue = pCharacteristic->getValue();
    if (rxValue.length() > 0) {
        bool overflowed = false;
        if (lockBleCmdMutex()) {
            if (bleRxBuffer.length() + rxValue.length() > BLE_RX_BUFFER_MAX_BYTES) {
                bleRxBuffer = "";
                overflowed = true;
            } else {
                bleRxBuffer.concat(rxValue.data(), rxValue.length());
                while (bleRxBuffer.indexOf('\n') != -1) {
                    int newlineIdx = bleRxBuffer.indexOf('\n');
                    String completeCmd = bleRxBuffer.substring(0, newlineIdx);
                    bleRxBuffer = bleRxBuffer.substring(newlineIdx + 1);
                    completeCmd.trim();
                    if (completeCmd.length() > 0) {
                        bleCmdQueue.push_back(completeCmd);
                    }
                }
            }
            unlockBleCmdMutex();
        }
        if (overflowed) {
            logPrint("[BLE RX ERROR] Command buffer overflow (>%u bytes), resetting!", (unsigned)BLE_RX_BUFFER_MAX_BYTES);
            sendConfigResponse("ERROR_SAVE PAYLOAD_TOO_LARGE");
        }
    }
}

String calculateSha256(const String& input) {
    uint8_t hash[32];
    mbedtls_sha256((const unsigned char*)input.c_str(), input.length(), hash, 0);
    char hexStr[65];
    for (int i = 0; i < 32; i++) {
        sprintf(&hexStr[i * 2], "%02x", hash[i]);
    }
    hexStr[64] = '\0';
    return String(hexStr);
}

void sendConfigResponse(const String& response) {
    bool hasNewline = response.endsWith("\n");
    const String* toSend = &response;
    String withNl;
    if (!hasNewline) {
        if (withNl.reserve(response.length() + 1)) {
            withNl = response;
            withNl += '\n';
            toSend = &withNl;
        }
    }

    // Write atomically under s_logMutex so logPrint() on Core 0/1 never splices inside CONFIG JSON over USB Serial
    if (toSend == &withNl || hasNewline) {
        serialWriteLocked((const uint8_t*)toSend->c_str(), toSend->length());
    } else {
        serialWriteLocked((const uint8_t*)response.c_str(), response.length());
        const uint8_t nl = '\n';
        serialWriteLocked(&nl, 1);
    }

    if (isWebServiceModeActive() && getWebClientConnHandle() != BLE_HS_CONN_HANDLE_NONE) {
        size_t len = toSend->length();
        if (!response.equals("PONG") && !response.equals("PONG\n")) {
            logPrint("[BLE TX] Sending %d bytes to Web conn %d...", (int)len, getWebClientConnHandle());
        }
        bool ok = sendWebBlePayload((const uint8_t*)toSend->c_str(), len, 20);
        if (ok && toSend != &withNl && !hasNewline) {
            const uint8_t nl = '\n';
            ok = sendWebBlePayload(&nl, 1, 0);
        }
        if (!ok) {
            logPrint("[BLE TX ERROR] Failed sending full %d-byte response to Web client; terminating frame.", (int)len);
            const uint8_t abortNl = '\n';
            sendWebBlePayload(&abortNl, 1, 0);
        }
    }
}

void processCommand(String input, bool isBleSource) {
    input.trim();
    if (input.length() == 0) return;

    lastConfigActivityTime = millis();

    if (input.equalsIgnoreCase("CLOSE_WEB")) {
        log_manager_set_ble_live(false);
        logPrint("[BLE Server] 🟣 Web client sent CLOSE_WEB. Shutting down Web Service.");
        sendConfigResponse("OK_DISCONNECTED");
        isWebBleAuthenticated = false;
        currentAuthNonce = "";
        deactivateWebServiceMode(false);
        return;
    }

    // Web Bluetooth Authorization Check (Challenge-Response SHA-256)
    if (isBleSource) {
        if (!isWebServiceModeActive()) {
            logPrint("[BLE AUTH] Rejected '%s': Web Service Mode is OFF (Hold BOOT button for 2s).", input.c_str());
            if (s_lastBleRxConnHandle != BLE_HS_CONN_HANDLE_NONE) {
                const char* msg = "ERROR_WEB_DISABLED Hold BOOT button for 2s to enable Web Service Mode\n";
                sendWebBlePayload((const uint8_t*)msg, strlen(msg), 0, s_lastBleRxConnHandle);
            }
            return;
        }
    }

    if (input.equals("PING")) {
        sendConfigResponse("PONG");
        return;
    }

    if (isBleSource) {

        if (input.equals("GET_CHALLENGE")) {
            resetBleCommandReceiver(false);
            char nonceBuf[17];
            uint32_t r1 = esp_random();
            uint32_t r2 = esp_random();
            snprintf(nonceBuf, sizeof(nonceBuf), "%08lx%08lx", (unsigned long)r1, (unsigned long)r2);
            currentAuthNonce = String(nonceBuf);
            logPrint("[BLE AUTH] Issued new Challenge Nonce: %s", currentAuthNonce.c_str());
            sendConfigResponse("CHALLENGE " + currentAuthNonce);
            return;
        }

        if (input.startsWith("AUTH_RESPONSE ") || input.startsWith("AUTH_HASH ")) {
            String clientHash = input.substring(input.indexOf(' ') + 1);
            clientHash.trim();
            clientHash.toLowerCase();

            if (currentAuthNonce.length() > 0) {
                String expectedHash = calculateSha256(g_webBlePassphrase + ":" + currentAuthNonce);
                expectedHash.toLowerCase();

                if (g_webBlePassphrase.length() == 0 || clientHash.equals(expectedHash)) {
                    isWebBleAuthenticated = true;
                    currentAuthNonce = ""; // Invalidate nonce immediately to prevent replay attacks
                    logPrint("[BLE AUTH] Challenge-Response SHA-256 verified successfully!");
                    sendConfigResponse("OK_AUTH");
                    return;
                } else {
                    isWebBleAuthenticated = false;
                    currentAuthNonce = "";
                    logPrint("[BLE AUTH ERROR] Signature verification failed (Received: %s, Expected: %s)", clientHash.c_str(), expectedHash.c_str());
                    sendConfigResponse("ERROR_AUTH Invalid signature");
                    return;
                }
            } else {
                logPrint("[BLE AUTH ERROR] Received AUTH_RESPONSE without active challenge nonce");
                sendConfigResponse("ERROR_AUTH No active challenge. Send 'GET_CHALLENGE'");
                return;
            }
        }

        if (input.equalsIgnoreCase("AUTH_STATUS")) {
            sendConfigResponse(isWebBleAuthenticated ? "AUTH_OK" : "AUTH_REQUIRED");
            return;
        }

        if (!isWebBleAuthenticated) {
            logPrint("[BLE AUTH] Rejected unauthorized command '%s'. Authentication required.", input.c_str());
            sendConfigResponse("ERROR_UNAUTHORIZED Authentication required. Request challenge via 'GET_CHALLENGE'");
            return;
        }
    }

    if (input.startsWith("SAVE_CONFIG ")) {
        String payload = input.substring(12);
        payload.trim();
        
        int expectedLen = -1;
        String jsonStr = payload;

        int spaceIdx = payload.indexOf(' ');
        if (spaceIdx > 0 && !payload.startsWith("{") && !payload.startsWith("[")) {
            String lenHeader = payload.substring(0, spaceIdx);
            expectedLen = lenHeader.toInt();
            jsonStr = payload.substring(spaceIdx + 1);
            jsonStr.trim();
        }

        if (expectedLen > 0 && (int)jsonStr.length() != expectedLen) {
            logPrint("[SAVE CONFIG ERROR] Byte-length mismatch: received %d, expected %d", (int)jsonStr.length(), expectedLen);
            sendConfigResponse("ERROR_SAVE BAD_LENGTH");
            return;
        }

        if (jsonStr.startsWith("{") || jsonStr.startsWith("[")) {
            scheduleSaveConfig(jsonStr);
        } else {
            sendConfigResponse("ERROR_SAVE BAD_JSON");
        }
    } else if (input == "GET_CONFIG") {
        String unifiedJson;
        String cfgErr;
        if (!buildConfigJson(unifiedJson, cfgErr)) {
            sendConfigResponse("ERROR_CONFIG " + (cfgErr.length() > 0 ? cfgErr : String("READ_FAILED")));
        } else {
            char hdr[32];
            int hdrLen = snprintf(hdr, sizeof(hdr), "CONFIG %u ", (unsigned)unifiedJson.length());
            String framedResp;
            if (hdrLen > 0 && framedResp.reserve((size_t)hdrLen + unifiedJson.length() + 1)) {
                framedResp.concat(hdr, (unsigned int)hdrLen);
                framedResp += unifiedJson;
                framedResp += '\n';
                unifiedJson = ""; // Free raw JSON buffer immediately before TX
                sendConfigResponse(framedResp);
            } else {
                sendConfigResponse("ERROR_CONFIG NO_MEMORY");
            }
        }
    } else if (input == "SCAN_DEVICES") {
        triggerDeviceDiscoveryScan();
    } else if (input.startsWith("BIND_MOUSE ")) {
        String param = input.substring(11);
        param.trim();
        String mac = param;
        String name = "BLE Mouse";
        int spaceIdx = param.indexOf(' ');
        if (spaceIdx != -1) {
            mac = param.substring(0, spaceIdx);
            name = param.substring(spaceIdx + 1);
            name.trim();
        }
        saveMouseToNvsLayout(mac, name);
        sendConfigResponse("OK_BIND_MOUSE " + targetMouseMac);

        disconnectMouse();
        if (targetMouseMac.length() > 0) {
            doConnectMouse = true;
        }
    } else if (input == "UNBIND_MOUSE") {
        saveMouseToNvsLayout("", "");
        disconnectMouse();
        sendConfigResponse("OK_UNBIND_MOUSE");
    } else if (input == "GET_TARGET_MOUSE") {
        sendConfigResponse("TARGET_MOUSE " + targetMouseMac);
    } else if (input.startsWith("BIND_KEYBOARD ")) {
        String param = input.substring(14);
        param.trim();
        String mac = param;
        String name = "Logitech MX Keys S";
        int spaceIdx = param.indexOf(' ');
        if (spaceIdx != -1) {
            mac = param.substring(0, spaceIdx);
            name = param.substring(spaceIdx + 1);
            name.trim();
        }
        resetWebKbPairingAttempts();
        saveKeyboardToNvsLayout(mac, name);
        sendConfigResponse("OK_BIND_KEYBOARD " + targetKeyboardMac);

        disconnectKeyboard();
        if (targetKeyboardMac.length() > 0) {
            doConnectKeyboard = true;
        }
    } else if (input == "UNBIND_KEYBOARD") {
        resetWebKbPairingAttempts();
        saveKeyboardToNvsLayout("", "");
        disconnectKeyboard();
        sendConfigResponse("OK_UNBIND_KEYBOARD");
    } else if (input == "GET_TARGET_KEYBOARD") {
        sendConfigResponse("TARGET_KEYBOARD " + targetKeyboardMac);
    } else if (input.startsWith("DUMP")) {
        preferences.begin(NVS_NAMESPACE, true);
        int actId = preferences.getInt(NVS_KEY_ACT_LAYOUT_ID, 1);
        String mMac = preferences.isKey(NVS_KEY_MOUSE_MAC) ? preferences.getString(NVS_KEY_MOUSE_MAC, "") : String("");
        String mName = preferences.isKey(NVS_KEY_MOUSE_NAME) ? preferences.getString(NVS_KEY_MOUSE_NAME, "") : String("");
        String kMac = preferences.isKey(NVS_KEY_KB_MAC) ? preferences.getString(NVS_KEY_KB_MAC, "") : String("");
        String kName = preferences.isKey(NVS_KEY_KB_NAME) ? preferences.getString(NVS_KEY_KB_NAME, "") : String("");
        preferences.end();

        nvs_stats_t nvsStats = {};
        bool hasNvsStats = (nvs_get_stats(NULL, &nvsStats) == ESP_OK);

        size_t cfgFileSize = 0;
        String cfgStatus = "";
        String layJson = "[]";
        String cliJson = "[]";
        readConfigFileSummary(cfgFileSize, cfgStatus, layJson, cliJson);

        logPrint("--- [NVS & LITTLEFS CONFIG DUMP] ---");
        if (hasNvsStats) {
            logPrint("NVS Partition Entries: %u/%u used (%u free) | Namespaces: %u",
                     (unsigned)nvsStats.used_entries, (unsigned)nvsStats.total_entries,
                     (unsigned)nvsStats.free_entries, (unsigned)nvsStats.namespace_count);
        }
        logPrint("NVS Namespace: '%s'", NVS_NAMESPACE);
        logPrint("  %s: %d | name: 'esp %s' | lock: %u | langSwitch: %u | textConv: %d | usbKA: %d | log: %d | edgeTrans: '%s'",
                 NVS_KEY_ACT_LAYOUT_ID, actId,
                 g_deviceNameSuffix.c_str(), (unsigned)g_lockMode, (unsigned)g_languageSwitch,
                 g_textConverterEnabled ? 1 : 0, g_foreignKeepAlive ? 1 : 0, g_littleFsLogEnabled ? 1 : 0,
                 g_edgeTransition.c_str());
        logPrint("  %s: '%s' (%s)", NVS_KEY_MOUSE_MAC, mMac.c_str(), mName.c_str());
        logPrint("  %s: '%s' (%s)", NVS_KEY_KB_MAC, kMac.c_str(), kName.c_str());
        logPrint("  security: blePin=%s | webPass=%s",
                 (g_blePairingPin == DEFAULT_BLE_PAIRING_PIN) ? "DEFAULT" : "CUSTOM",
                 g_webBlePassphrase.equals(DEFAULT_WEB_BLE_AUTH_PASSPHRASE) ? "DEFAULT" : "CUSTOM");
        logPrint("LittleFS '/config.json': Status=%s | Size=%u bytes", cfgStatus.c_str(), (unsigned)cfgFileSize);
        logPrint("  layouts (len %d): %s", layJson.length(), layJson.c_str());
        logPrint("  clients (len %d): %s", cliJson.length(), cliJson.c_str());
        printBondedDevices();
        logPrint("--- [END NVS & LITTLEFS CONFIG DUMP] ---");

        logPrint("--- [CONNECTED DEVICES STATUS] ---");
        logPrint("[KVM Cursor Mode] %s | Foreign KeepAlive: %s",
                 isForeignUsbOverrideActive() ? "BOUNDLESS (Foreign USB-C Override 1000Hz)" :
                 (isBoundlessModeActive() ? "BOUNDLESS (1:1 Direct Pass-Through)" : "MULTI-PC VIRTUAL DESKTOP (Borders Active)"),
                 g_foreignKeepAlive ? "ON" : "OFF");

        // 1. USB-C PC Connection
        if (usb_device_is_connected()) {
            int uOs = usb_device_get_detected_os();
            const char* osStr = getOsDisplayName(uOs);
            String boundMac = usb_device_get_bound_mac();
            String boundName = getKvmClientNameByMac(boundMac);
            String boundDesc = boundMac.length() > 0
                ? (boundName.length() > 0 ? (boundMac + " (" + boundName + ")") : boundMac)
                : "None (Foreign Direct)";
            String wlExcl = getActiveAdvExcludedMac();
            logPrint("[USB-C PC] Connected (1000Hz HID, Latency: 0) | Bound MAC: %s | Detected OS: %s | BLE Ejected / Whitelist Locked: %s",
                     boundDesc.c_str(), osStr,
                     boundMac.length() > 0 ? "YES (Radio Slot Freed)" : (wlExcl.length() > 0 ? wlExcl.c_str() : "NO"));
        } else {
            logPrint("[USB-C PC] Disconnected");
        }

        // 2. Logitech Bolt USB Receiver
        if (logi_bolt_is_device_attached()) {
            bool boltMouse = logi_bolt_is_mouse_connected();
            bool boltKb = logi_bolt_is_keyboard_connected();
            logPrint("[Logi Bolt Dongle] Attached (Host Port) | Mouse: %s | Keyboard: %s",
                     boltMouse ? "Connected (Wireless)" : "Disconnected",
                     boltKb ? "Connected (Wireless)" : "Disconnected");
        } else {
            logPrint("[Logi Bolt Dongle] Not attached");
        }

        // 3. BLE Peripherals (Mouse & Keyboard)
        logPrint("[BLE Peripherals]");
        uint16_t mHandle = getBleMouseConnHandle();
        if (mHandle != BLE_HS_CONN_HANDLE_NONE) {
            ble_gap_conn_desc mDesc;
            if (ble_gap_conn_find(mHandle, &mDesc) == 0) {
                uint8_t txPhy = 0, rxPhy = 0;
                ble_gap_read_le_phy(mHandle, &txPhy, &rxPhy);
                logPrint("  Mouse: %s ('%s') | conn: %d | Itvl: %.2f ms (%d) | Latency: %d | Timeout: %d ms | PHY: TX %s / RX %s | Sec: Enc=%d, Bond=%d",
                         targetMouseMac.c_str(), targetMouseName.c_str(), mHandle,
                         mDesc.conn_itvl * 1.25f, mDesc.conn_itvl,
                         mDesc.conn_latency,
                         mDesc.supervision_timeout * 10,
                         txPhy == 2 ? "2M" : (txPhy == 1 ? "1M" : "CODED"),
                         rxPhy == 2 ? "2M" : (rxPhy == 1 ? "1M" : "CODED"),
                         mDesc.sec_state.encrypted, mDesc.sec_state.bonded);
            } else {
                logPrint("  Mouse: %s ('%s') | conn: %d | Connected", targetMouseMac.c_str(), targetMouseName.c_str(), mHandle);
            }
        } else {
            logPrint("  Mouse: %s ('%s') | Disconnected", 
                     targetMouseMac.length() > 0 ? targetMouseMac.c_str() : "None",
                     targetMouseName.length() > 0 ? targetMouseName.c_str() : "");
        }

        uint16_t kHandle = getBleKeyboardConnHandle();
        if (kHandle != BLE_HS_CONN_HANDLE_NONE) {
            ble_gap_conn_desc kDesc;
            if (ble_gap_conn_find(kHandle, &kDesc) == 0) {
                uint8_t txPhy = 0, rxPhy = 0;
                ble_gap_read_le_phy(kHandle, &txPhy, &rxPhy);
                logPrint("  Keyboard: %s ('%s') | conn: %d | Itvl: %.2f ms (%d) | Latency: %d | Timeout: %d ms | PHY: TX %s / RX %s | Sec: Enc=%d, Bond=%d",
                         targetKeyboardMac.c_str(), targetKeyboardName.c_str(), kHandle,
                         kDesc.conn_itvl * 1.25f, kDesc.conn_itvl,
                         kDesc.conn_latency,
                         kDesc.supervision_timeout * 10,
                         txPhy == 2 ? "2M" : (txPhy == 1 ? "1M" : "CODED"),
                         rxPhy == 2 ? "2M" : (rxPhy == 1 ? "1M" : "CODED"),
                         kDesc.sec_state.encrypted, kDesc.sec_state.bonded);
            } else {
                logPrint("  Keyboard: %s ('%s') | conn: %d | Connected", targetKeyboardMac.c_str(), targetKeyboardName.c_str(), kHandle);
            }
        } else {
            logPrint("  Keyboard: %s ('%s') | Disconnected", 
                     targetKeyboardMac.length() > 0 ? targetKeyboardMac.c_str() : "None",
                     targetKeyboardName.length() > 0 ? targetKeyboardName.c_str() : "");
        }

        // 4. BLE PC Clients
        logPrint("[BLE Whitelist] %s", getActiveWhitelistSummary().c_str());
        logPrint("[BLE PC Clients]");
        int connectedPcCount = 0;
        for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
            if (kvmClients[i].active && kvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE) {
                connectedPcCount++;
                ble_gap_conn_desc cDesc;
                bool hasDesc = (ble_gap_conn_find(kvmClients[i].conn_id, &cDesc) == 0);
                uint8_t txPhy = 0, rxPhy = 0;
                ble_gap_read_le_phy(kvmClients[i].conn_id, &txPhy, &rxPhy);
                bool inLayout = isMacInActiveLayout(kvmClients[i].mac);

                if (hasDesc) {
                    logPrint("  PC #%d: %s | conn: %d | Layout: %s | Mode: %s | Itvl: %.2f ms (%d) | Latency: %d | Timeout: %d ms | PHY: TX %s / RX %s | Sec: Enc=%d, Bond=%d",
                             i + 1, kvmClients[i].mac.c_str(), kvmClients[i].conn_id,
                             inLayout ? "ACTIVE" : "NON-LAYOUT",
                             kvmClients[i].isTurbo ? "TURBO ⚡" : "STANDBY",
                             cDesc.conn_itvl * 1.25f, cDesc.conn_itvl,
                             cDesc.conn_latency,
                             cDesc.supervision_timeout * 10,
                             txPhy == 2 ? "2M" : (txPhy == 1 ? "1M" : "CODED"),
                             rxPhy == 2 ? "2M" : (rxPhy == 1 ? "1M" : "CODED"),
                             cDesc.sec_state.encrypted, cDesc.sec_state.bonded);
                } else {
                    logPrint("  PC #%d: %s | conn: %d | Layout: %s | Mode: %s",
                             i + 1, kvmClients[i].mac.c_str(), kvmClients[i].conn_id,
                             inLayout ? "ACTIVE" : "NON-LAYOUT",
                             kvmClients[i].isTurbo ? "TURBO ⚡" : "STANDBY");
                }
            }
        }
        if (connectedPcCount == 0) {
            logPrint("  None connected");
        }

        // 5. Non-KVM / Web Bluetooth Clients
        for (int i = 0; i < MAX_NON_KVM_CLIENTS; i++) {
            if (nonKvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE) {
                ble_gap_conn_desc nDesc;
                bool hasDesc = (ble_gap_conn_find(nonKvmClients[i].conn_id, &nDesc) == 0);
                if (hasDesc) {
                    logPrint("  Non-KVM: %s | conn: %d (%s) | Itvl: %.2f ms | Latency: %d | Timeout: %d ms",
                             nonKvmClients[i].mac.c_str(), nonKvmClients[i].conn_id,
                             nonKvmClients[i].isWebConfig ? "Web Config" : "Other",
                             nDesc.conn_itvl * 1.25f, nDesc.conn_latency, nDesc.supervision_timeout * 10);
                } else {
                    logPrint("  Non-KVM: %s | conn: %d (%s)",
                             nonKvmClients[i].mac.c_str(), nonKvmClients[i].conn_id,
                             nonKvmClients[i].isWebConfig ? "Web Config" : "Other");
                }
            }
        }
        logPrint("--- [END CONNECTED DEVICES STATUS] ---");
    } else if (input.startsWith("SYNC_TIME ")) {
        String msStr = input.substring(10);
        msStr.trim();
        uint32_t msOfDay = (uint32_t)strtoul(msStr.c_str(), nullptr, 10);
        log_manager_sync_time_ms(msOfDay);
        sendConfigResponse("OK_SYNC_TIME");
    } else if (input.startsWith("LIVE_LOG ")) {
        String mode = input.substring(9);
        mode.trim();
        bool enable = mode.equalsIgnoreCase("ON") || mode.equals("1");
        if (!enable) {
            log_manager_set_ble_live(false);
        }
        sendConfigResponse(enable ? "OK_LIVE_LOG ON" : "OK_LIVE_LOG OFF");
        if (enable) {
            if (isBleSource) {
                log_manager_set_ble_live(true);
            } else {
                log_manager_send_uart_tail();
            }
        }
    } else if (input == "GET_LOGS_LIST") {
        size_t totalB = 0, usedB = 0;
        std::vector<LogFileEntry> files = log_manager_list_files(&totalB, &usedB);
        JsonDocument doc;
        doc["current"] = log_manager_get_current_name();
        doc["usedKb"] = (uint32_t)((usedB + 1023) / 1024);
        doc["totalKb"] = (uint32_t)(totalB / 1024);
        JsonArray arr = doc["files"].to<JsonArray>();
        for (const auto& f : files) {
            JsonObject obj = arr.add<JsonObject>();
            obj["name"] = f.name;
            obj["size"] = (uint32_t)f.size;
        }
        String out;
        serializeJson(doc, out);
        sendConfigResponse("LOGS_LIST " + out);
    } else if (input.startsWith("GET_LOG_FILE ")) {
        String fname = input.substring(13);
        fname.trim();
        log_manager_stream_web_file(fname, isBleSource);
    } else if (input.startsWith("DELETE_LOG_FILE ")) {
        String fname = input.substring(16);
        fname.trim();
        if (log_manager_delete_file(fname)) {
            sendConfigResponse("OK_DELETE_LOG " + fname);
        } else {
            sendConfigResponse("LOG_ERROR Failed to delete " + fname);
        }
    } else if (input.equalsIgnoreCase("CLEAR_LOGS")) {
        int deleted = log_manager_clear_all();
        sendConfigResponse("OK_CLEAR_LOGS " + String(deleted));
    } else if (!isBleSource && (input.startsWith("TIME ") || input.startsWith("time "))) {
        String tStr = input.substring(5);
        tStr.trim();
        int c1 = tStr.indexOf(':');
        if (c1 > 0) {
            int hh = tStr.substring(0, c1).toInt();
            int c2 = tStr.indexOf(':', c1 + 1);
            int mm = (c2 > c1) ? tStr.substring(c1 + 1, c2).toInt() : tStr.substring(c1 + 1).toInt();
            int ss = (c2 > c1) ? tStr.substring(c2 + 1).toInt() : 0;
            if (hh >= 0 && hh < 24 && mm >= 0 && mm < 60 && ss >= 0 && ss < 60) {
                uint32_t msOfDay = (uint32_t)(hh * 3600UL + mm * 60UL + ss) * 1000UL;
                log_manager_sync_time_ms(msOfDay);
                logPrint("[LOGGER] Wall-clock time set manually -> %02d:%02d:%02d", hh, mm, ss);
            }
        }
    } else if (!isBleSource && input.equalsIgnoreCase("LOGS")) {
        log_manager_print_uart_list();
    } else if (!isBleSource && (input.equalsIgnoreCase("LOG") || input.startsWith("LOG ") || input.startsWith("log "))) {
        String sel = (input.length() > 3) ? input.substring(4) : "";
        log_manager_dump_uart_file(sel);
    } else if (input.startsWith("CLEAR_BONDS")) {
        int count = NimBLEDevice::getNumBonds();
        logPrint("[BLE] CLEAR_BONDS requested. Found %d bonded device(s).", count);

        // 1. Disconnect all active BLE PC clients and peripherals to flush connection handles
        NimBLEServer* pServer = NimBLEDevice::getServer();
        if (pServer) {
            for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
                if (kvmClients[i].active && kvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE) {
                    logPrint("[BLE]   -> Disconnecting PC %s (conn: %d)", kvmClients[i].mac.c_str(), kvmClients[i].conn_id);
                    pServer->disconnect(kvmClients[i].conn_id);
                    kvmClients[i].active = false;
                    kvmClients[i].conn_id = BLE_HS_CONN_HANDLE_NONE;
                }
            }
        }
        disconnectMouse();
        disconnectKeyboard();
        vTaskDelay(pdMS_TO_TICKS(100));

        // 2. Wipe NimBLE NVS security bond database cleanly
        NimBLEDevice::deleteAllBonds();

        logPrint("[BLE] ✅ CLEAR_BONDS complete! Deleted %d bond(s). Restarting ESP32 in 500ms...", count);
        log_manager_flush_sync();
        char bondMsg[48];
        int bondMsgLen = snprintf(bondMsg, sizeof(bondMsg), "OK_CLEAR_BONDS %d\n", count);
        if (bondMsgLen > 0) {
            serialWriteLocked((const uint8_t*)bondMsg, (size_t)bondMsgLen);
        }
        vTaskDelay(pdMS_TO_TICKS(500));
        esp_restart();
    }
}
