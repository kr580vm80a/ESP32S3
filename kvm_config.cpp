#include "kvm_config.h"
#include "ble_server.h"
#include "usb_manager.h"
#include "usb_device_engine.h"
#include "cursor_engine.h"
#include "log_manager.h"

static String pendingSaveJson = "";
static bool doSaveConfig = false;

String readNvsBlob(Preferences &pref, const char *key, const String &fallback) {
    if (!pref.isKey(key)) {
        return fallback;
    }
    size_t len = pref.getBytesLength(key);
    if (len > 0) {
        char *buf = (char *)malloc(len + 1);
        if (buf) {
            pref.getBytes(key, buf, len);
            buf[len] = '\0';
            String res = String(buf);
            free(buf);
            return res;
        }
    }
    return fallback;
}

void saveMouseToNvsLayout(String mac, String name) {
    mac.toLowerCase();
    targetMouseMac = mac;
    targetMouseName = name;
    preferences.begin(NVS_NAMESPACE, false);
    preferences.putString(NVS_KEY_MOUSE_MAC, targetMouseMac);
    preferences.putString(NVS_KEY_MOUSE_NAME, targetMouseName);
    preferences.end();
    logPrint("[NVS] Persisted mouse (%s, '%s') to granular NVS keys.", targetMouseMac.c_str(), targetMouseName.c_str());
}

void saveKeyboardToNvsLayout(String mac, String name) {
    mac.toLowerCase();
    targetKeyboardMac = mac;
    targetKeyboardName = name;
    preferences.begin(NVS_NAMESPACE, false);
    preferences.putString(NVS_KEY_KB_MAC, targetKeyboardMac);
    preferences.putString(NVS_KEY_KB_NAME, targetKeyboardName);
    preferences.end();
    logPrint("[NVS] Persisted keyboard (%s, '%s') to granular NVS keys.", targetKeyboardMac.c_str(), targetKeyboardName.c_str());
}

void saveKvmClientsToPreferences() {
    bool fsLocked = log_manager_lock_flash(500);
    preferences.begin(NVS_NAMESPACE, false);
    JsonDocument doc;
    JsonArray docClients = doc.to<JsonArray>();

    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
        String mac = kvmClients[i].mac;
        if (mac.length() == 0)
            continue;
        JsonObject client = docClients.add<JsonObject>();
        client["mac"] = mac;
        client["name"] = (kvmClients[i].name.length() > 0) ? kvmClients[i].name : "Paired Device";
    }

    String clientsJson;
    serializeJson(doc, clientsJson);
    String curClients = readNvsBlob(preferences, NVS_KEY_CLIENTS, "");
    if (!curClients.equals(clientsJson)) {
        preferences.putBytes(NVS_KEY_CLIENTS, clientsJson.c_str(), clientsJson.length() + 1);
    }
    preferences.end();
    if (fsLocked) {
        log_manager_unlock_flash();
    }

    logPrint("[NVS] 💾 Successfully saved %d KVM client(s) to preferences (%d bytes): %s",
             docClients.size(), clientsJson.length() + 1, clientsJson.c_str());
}

void syncOrphanBonds() {
    int numBonds = NimBLEDevice::getNumBonds();
    for (int b = numBonds - 1; b >= 0; b--) {
        NimBLEAddress bondAddr = NimBLEDevice::getBondedAddress(b);
        String mac = bondAddr.toString().c_str();
        if (targetMouseMac.length() > 0 && mac.equals(targetMouseMac))
            continue;
        if (targetKeyboardMac.length() > 0 && mac.equals(targetKeyboardMac))
            continue;
        bool found = false;
        for (int k = 0; k < MAX_SUPPORTED_KVM_CLIENTS; k++) {
            if (kvmClients[k].mac.equals(mac)) {
                found = true;
                break;
            }
        }
        if (!found) {
            NimBLEDevice::deleteBond(bondAddr);
            logPrint("[BLE SYNC]   -> Deleted orphan bond: %s", mac.c_str());
        }
    }
}

String buildConfigJson() {
    preferences.begin(NVS_NAMESPACE, true);
    int activeLayoutId = preferences.getInt(NVS_KEY_ACT_LAYOUT_ID, 1);
    String mouseMac = preferences.getString(NVS_KEY_MOUSE_MAC, targetMouseMac);
    String mouseName = preferences.getString(NVS_KEY_MOUSE_NAME, targetMouseName);
    String kbMac = preferences.getString(NVS_KEY_KB_MAC, targetKeyboardMac);
    String kbName = preferences.getString(NVS_KEY_KB_NAME, targetKeyboardName);
    String layoutsJson = readNvsBlob(preferences, NVS_KEY_LAYOUTS, "[]");
    String clientsJson = readNvsBlob(preferences, NVS_KEY_CLIENTS, "[]");
    preferences.end();

    JsonDocument doc;
    doc["activeLayoutId"] = activeLayoutId;
    doc["edgeTrans"] = g_edgeTransition;
    doc["langSwitch"] = g_languageSwitch;
    doc["textConv"] = g_textConverterEnabled ? 1 : 0;
    doc["usbKA"] = g_foreignKeepAlive ? 1 : 0;
    doc["log"] = g_littleFsLogEnabled ? 1 : 0;
    doc["name"] = g_deviceNameSuffix.length() > 0 ? g_deviceNameSuffix : BLE_DEVICE_NAME_DEFAULT_SUFFIX;
    doc["lock"] = g_lockMode;
    deserializeJson(doc["layouts"], layoutsJson);
    if (!doc["layouts"].is<JsonArray>()) {
        doc["layouts"].to<JsonArray>();
    }

    deserializeJson(doc["clients"], clientsJson);
    if (!doc["clients"].is<JsonArray>()) {
        doc["clients"].to<JsonArray>();
    }

    doc["mouseMac"] = mouseMac;
    doc["mouseName"] = mouseName;
    doc["keyboardMac"] = kbMac;
    doc["keyboardName"] = kbName;

    // Update connected status for clients based on live kvmClients[] and USB-C bound state
    String usbBoundMac = usb_manager_is_pc_connected() ? usb_device_get_bound_mac() : "";
    JsonArray clientsArr = doc["clients"].as<JsonArray>();
    for (JsonObject c : clientsArr) {
        String cMac = c["mac"] | "";
        c["connected"] = (usbBoundMac.length() > 0 && cMac.equals(usbBoundMac)) ? 1 : 0;
    }
    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
        bool isClientActive = kvmClients[i].active ||
                              (usbBoundMac.length() > 0 && kvmClients[i].mac.equals(usbBoundMac));
        if (isClientActive && kvmClients[i].mac.length() > 0) {
            String activeMac = kvmClients[i].mac;
            bool exists = false;
            for (JsonObject c : clientsArr) {
                String cMac = c["mac"] | "";
                if (cMac.equals(activeMac)) {
                    c["connected"] = 1;
                    exists = true;
                    break;
                }
            }
            if (!exists) {
                JsonObject clientObj = clientsArr.add<JsonObject>();
                clientObj["mac"] = activeMac;
                clientObj["name"] = kvmClients[i].name.length() > 0 ? kvmClients[i].name : "Detected Device";
                clientObj["connected"] = 1;
            }
        }
    }

    String unifiedJson;
    serializeJson(doc, unifiedJson);
    return unifiedJson;
}

void loadConfiguration() {
    preferences.begin(NVS_NAMESPACE, true);
    targetMouseMac = preferences.getString(NVS_KEY_MOUSE_MAC, "");
    targetMouseName = preferences.getString(NVS_KEY_MOUSE_NAME, "");
    targetKeyboardMac = preferences.getString(NVS_KEY_KB_MAC, "");
    targetKeyboardName = preferences.getString(NVS_KEY_KB_NAME, "");

    int activeLayoutId = preferences.getInt(NVS_KEY_ACT_LAYOUT_ID, 1);
    g_textConverterEnabled = preferences.getBool(NVS_KEY_TEXT_CONV, true);
    g_languageSwitch = preferences.getUChar(NVS_KEY_LANG_SWITCH, 0);
    g_edgeTransition = preferences.getString(NVS_KEY_EDGE_TRANS, "");
    g_foreignKeepAlive = preferences.getBool(NVS_KEY_FOREIGN_KA, false);
    g_littleFsLogEnabled = preferences.getBool(NVS_KEY_LOG_FS, true);
    g_deviceNameSuffix = preferences.getString(NVS_KEY_DEV_NAME, BLE_DEVICE_NAME_DEFAULT_SUFFIX);
    if (g_deviceNameSuffix.length() == 0)
        g_deviceNameSuffix = BLE_DEVICE_NAME_DEFAULT_SUFFIX;
    g_lockMode = preferences.getUChar(NVS_KEY_LOCK_MODE, 0);
    String layoutsJson = readNvsBlob(preferences, NVS_KEY_LAYOUTS, "[]");
    String clientsJson = readNvsBlob(preferences, NVS_KEY_CLIENTS, "[]");
    preferences.end();

    JsonDocument docLayouts;
    deserializeJson(docLayouts, layoutsJson);

    JsonArray screens;
    if (docLayouts.is<JsonArray>() && docLayouts.size() > 0) {
        JsonObject activeLayout = docLayouts[0].as<JsonObject>();
        for (JsonObject l : docLayouts.as<JsonArray>()) {
            int lId = l["id"] | 0;
            if (lId == activeLayoutId) {
                activeLayout = l;
                break;
            }
        }
        screens = activeLayout["screens"].as<JsonArray>();
    }

    monitorCount = 0;
    if (screens) {
        for (JsonObject screen : screens) {
            int defId = monitorCount + 1;
            monitors[monitorCount].id = screen["id"] | defId;
            monitors[monitorCount].name = screen["name"] | "";
            monitors[monitorCount].x = screen["x"] | 0;
            monitors[monitorCount].y = screen["y"] | 0;
            monitors[monitorCount].width = screen["width"] | 1920;
            monitors[monitorCount].height = screen["height"] | 1080;
            monitors[monitorCount].mac = screen["mac"] | "";
            monitors[monitorCount].os = screen["os"] | OS_WINDOWS;
            monitors[monitorCount].scale = screen["scale"] | 100;
            monitors[monitorCount].isPrimary = (screen["isPrimary"] == 1);
            monitors[monitorCount].keepAlive = screen["keepAlive"] | 0;
            monitorCount++;
        }
    }

    JsonDocument docClients;
    deserializeJson(docClients, clientsJson);

    int clientCount = 0;
    if (docClients.is<JsonArray>()) {
        KVMClient kvmClientsOld[MAX_SUPPORTED_KVM_CLIENTS];
        for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++)
            kvmClientsOld[i] = kvmClients[i];

        for (JsonObject client : docClients.as<JsonArray>()) {
            if (clientCount >= MAX_SUPPORTED_KVM_CLIENTS)
                break;
            String mac = client["mac"] | "";
            if (mac.length() == 0)
                continue;
            if (targetMouseMac.length() > 0 && mac.equals(targetMouseMac))
                continue;
            if (targetKeyboardMac.length() > 0 && mac.equals(targetKeyboardMac))
                continue;
            uint16_t conn_id = BLE_HS_CONN_HANDLE_NONE;
            bool active = false;
            bool isTurbo = false;
            bool hidSubscribed = false;
            uint8_t ledState = 0;
            uint32_t lastParamUpdateMs = 0;
            for (int k = 0; k < MAX_SUPPORTED_KVM_CLIENTS; k++) {
                if (kvmClientsOld[k].mac.equals(mac)) {
                    conn_id = kvmClientsOld[k].conn_id;
                    active = kvmClientsOld[k].active;
                    isTurbo = kvmClientsOld[k].isTurbo;
                    hidSubscribed = kvmClientsOld[k].hidSubscribed;
                    ledState = kvmClientsOld[k].ledState;
                    lastParamUpdateMs = kvmClientsOld[k].lastParamUpdateMs;
                    break;
                }
            }
            kvmClients[clientCount].mac = mac;
            kvmClients[clientCount].name = client["name"] | "";
            kvmClients[clientCount].conn_id = conn_id;
            kvmClients[clientCount].active = active;
            kvmClients[clientCount].isTurbo = isTurbo;
            kvmClients[clientCount].hidSubscribed = hidSubscribed;
            kvmClients[clientCount].ledState = ledState;
            kvmClients[clientCount].lastParamUpdateMs = lastParamUpdateMs;
            clientCount++;
        }
        int i = clientCount;
        while (i < MAX_SUPPORTED_KVM_CLIENTS) {
            kvmClients[i].mac = "";
            kvmClients[i].name = "";
            kvmClients[i].conn_id = BLE_HS_CONN_HANDLE_NONE;
            kvmClients[i].active = false;
            kvmClients[i].isTurbo = false;
            kvmClients[i].hidSubscribed = false;
            kvmClients[i].isHandshaking = false;
            kvmClients[i].ledState = 0;
            kvmClients[i].lastParamUpdateMs = 0;
            i++;
        }
    }
    for (int k = 0; k < MAX_SUPPORTED_KVM_CLIENTS; k++)
        logPrint("    -> %s PC", kvmClients[k].mac.c_str());
    logPrint("Loaded %d monitors, %d KVM PC clients from granular NVS. Mouse: %s (%s) | Keyboard: %s (%s)",
             monitorCount, clientCount, targetMouseMac.c_str(), targetMouseName.c_str(), targetKeyboardMac.c_str(), targetKeyboardName.c_str());
    for (int m = 0; m < monitorCount; m++) {
        logPrint("    -> Mon #%d [%s]: MAC=%s, OS=%s, KeepAlive=%s%s",
                 monitors[m].id,
                 monitors[m].name.length() > 0 ? monitors[m].name.c_str() : "Display",
                 monitors[m].mac.c_str(),
                 monitors[m].os == OS_WINDOWS ? "Win" : (monitors[m].os == OS_MAC ? "Mac" : "Android"),
                 monitors[m].keepAlive ? "ON" : "OFF",
                 monitors[m].isPrimary ? " [Primary]" : "");
    }
    usb_device_check_detection();
    rebuildMacEdgeListRoutes();
    log_manager_set_flash_enabled(g_littleFsLogEnabled);
}

void saveConfiguration(const String &jsonString) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, jsonString);
    if (err || !doc.is<JsonObject>()) {
        logPrint("[NVS ERROR] saveConfiguration failed: Invalid JSON or not an object!");
        return;
    }

    String layoutsJson = "";
    bool hasLayouts = doc["layouts"].is<JsonArray>();
    if (hasLayouts) {
        serializeJson(doc["layouts"], layoutsJson);
    }
    String clientsJson = "";
    bool hasClients = doc["clients"].is<JsonArray>();
    if (hasClients) {
        serializeJson(doc["clients"], clientsJson);
    }

    // Coordinate with LittleFS background flusher and skip unchanged NVS blobs so multi-link BLE ISRs never hit INT_WDT!
    bool fsLocked = log_manager_lock_flash(1000);
    preferences.begin(NVS_NAMESPACE, false);

    int actId = doc["activeLayoutId"] | 0;
    if (actId > 0 && preferences.getInt(NVS_KEY_ACT_LAYOUT_ID, -1) != actId) {
        preferences.putInt(NVS_KEY_ACT_LAYOUT_ID, actId);
    }
    if (!doc["textConv"].isNull()) {
        g_textConverterEnabled = (doc["textConv"] == 1);
        if (!preferences.isKey(NVS_KEY_TEXT_CONV) || preferences.getBool(NVS_KEY_TEXT_CONV, true) != g_textConverterEnabled) {
            preferences.putBool(NVS_KEY_TEXT_CONV, g_textConverterEnabled);
        }
    }
    if (!doc["langSwitch"].isNull()) {
        g_languageSwitch = (uint8_t)(doc["langSwitch"] | 0);
        if (!preferences.isKey(NVS_KEY_LANG_SWITCH) || preferences.getUChar(NVS_KEY_LANG_SWITCH, 0) != g_languageSwitch) {
            preferences.putUChar(NVS_KEY_LANG_SWITCH, g_languageSwitch);
        }
    }
    if (!doc["edgeTrans"].isNull()) {
        g_edgeTransition = doc["edgeTrans"].as<String>();
        if (preferences.getString(NVS_KEY_EDGE_TRANS, "") != g_edgeTransition) {
            preferences.putString(NVS_KEY_EDGE_TRANS, g_edgeTransition);
        }
    }
    if (!doc["usbKA"].isNull()) {
        g_foreignKeepAlive = (doc["usbKA"] == 1);
        if (!preferences.isKey(NVS_KEY_FOREIGN_KA) || preferences.getBool(NVS_KEY_FOREIGN_KA, false) != g_foreignKeepAlive) {
            preferences.putBool(NVS_KEY_FOREIGN_KA, g_foreignKeepAlive);
        }
    }
    if (!doc["log"].isNull()) {
        g_littleFsLogEnabled = (doc["log"] == 1);
        if (!preferences.isKey(NVS_KEY_LOG_FS) || preferences.getBool(NVS_KEY_LOG_FS, true) != g_littleFsLogEnabled) {
            preferences.putBool(NVS_KEY_LOG_FS, g_littleFsLogEnabled);
        }
    }
    if (!doc["name"].isNull()) {
        String newName = doc["name"].as<String>();
        g_deviceNameSuffix = newName.length() == 0 ? BLE_DEVICE_NAME_DEFAULT_SUFFIX : newName;
        if (preferences.getString(NVS_KEY_DEV_NAME, "") != g_deviceNameSuffix) {
            preferences.putString(NVS_KEY_DEV_NAME, g_deviceNameSuffix);
        }
    }
    if (!doc["lock"].isNull()) {
        g_lockMode = (uint8_t)(doc["lock"] | 0);
        if (!preferences.isKey(NVS_KEY_LOCK_MODE) || preferences.getUChar(NVS_KEY_LOCK_MODE, 0) != g_lockMode) {
            preferences.putUChar(NVS_KEY_LOCK_MODE, g_lockMode);
        }
    }
    if (hasLayouts) {
        String curLayouts = readNvsBlob(preferences, NVS_KEY_LAYOUTS, "");
        if (!curLayouts.equals(layoutsJson)) {
            preferences.putBytes(NVS_KEY_LAYOUTS, layoutsJson.c_str(), layoutsJson.length() + 1);
            vTaskDelay(1);
        }
    }
    if (hasClients) {
        String curClients = readNvsBlob(preferences, NVS_KEY_CLIENTS, "");
        if (!curClients.equals(clientsJson)) {
            preferences.putBytes(NVS_KEY_CLIENTS, clientsJson.c_str(), clientsJson.length() + 1);
            vTaskDelay(1);
        }
    }
    String mac = doc["mouseMac"] | "";
    if (mac.length() > 0) {
        targetMouseMac = mac;
        if (preferences.getString(NVS_KEY_MOUSE_MAC, "") != targetMouseMac) {
            preferences.putString(NVS_KEY_MOUSE_MAC, targetMouseMac);
        }
    }
    String name = doc["mouseName"] | "";
    name.trim();
    if (name.length() > 0) {
        targetMouseName = name;
        if (preferences.getString(NVS_KEY_MOUSE_NAME, "") != targetMouseName) {
            preferences.putString(NVS_KEY_MOUSE_NAME, targetMouseName);
        }
    }
    String kbMac = doc["keyboardMac"] | "";
    if (kbMac.length() > 0) {
        targetKeyboardMac = kbMac;
        if (preferences.getString(NVS_KEY_KB_MAC, "") != targetKeyboardMac) {
            preferences.putString(NVS_KEY_KB_MAC, targetKeyboardMac);
        }
    }
    String kbName = doc["keyboardName"] | "";
    kbName.trim();
    if (kbName.length() > 0) {
        targetKeyboardName = kbName;
        if (preferences.getString(NVS_KEY_KB_NAME, "") != targetKeyboardName) {
            preferences.putString(NVS_KEY_KB_NAME, targetKeyboardName);
        }
    }
    preferences.end();
    if (fsLocked) {
        log_manager_unlock_flash();
    }
    logPrint("[NVS] Configuration successfully saved to granular NVS keys!");
}

void scheduleSaveConfig(const String &json) {
    pendingSaveJson = json;
    doSaveConfig = true;
}

void executePendingSave() {
    if (doSaveConfig && pendingSaveJson.length() > 0) {
        doSaveConfig = false;
        JsonDocument doc;
        if (!deserializeJson(doc, pendingSaveJson)) {
            String prevActiveMac = (monitorCount > 0 && currentMonitorIndex >= 0 && currentMonitorIndex < monitorCount)
                                       ? monitors[currentMonitorIndex].mac
                                       : "";
            String prevDevName = g_deviceNameSuffix;
            saveConfiguration(pendingSaveJson);
            loadConfiguration();
            syncOrphanBonds();
            onLayoutConfigurationUpdated(prevActiveMac);
            sendConfigResponse("OK_SAVE");
            if (!prevDevName.equals(g_deviceNameSuffix)) {
                refreshBleDeviceName();
            }
            updateKvmPowerAndRateProfiles("", true);
            checkAndResumeAdvertising();
        }
        pendingSaveJson = "";
    }
}
