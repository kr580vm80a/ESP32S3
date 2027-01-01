#include "kvm_config.h"
#include "ble_server.h"
#include "usb_manager.h"
#include "usb_device_engine.h"
#include "cursor_engine.h"
#include "log_manager.h"
#include "led_indicator.h"
#include <LittleFS.h>
#include <sys/stat.h>

static const char* CONFIG_FS_PATH     = "/config.json";
static const char* CONFIG_FS_TMP_PATH = "/config.tmp";

static SemaphoreHandle_t s_configMutex = nullptr;
static String pendingSaveJson = "";
static volatile bool doSaveConfig = false;

static bool lockConfigMutex(uint32_t timeoutMs = 3000) {
    if (!s_configMutex) {
        s_configMutex = xSemaphoreCreateMutex();
    }
    if (!s_configMutex) return false;
    return (xSemaphoreTake(s_configMutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE);
}

static void unlockConfigMutex() {
    if (s_configMutex) {
        xSemaphoreGive(s_configMutex);
    }
}

// Silent POSIX stat() check on mounted LittleFS ("/littlefs/...") to avoid vfs_api.cpp open() ESP_LOGE noise
static bool fsFileExistsSilent(const char* relPath) {
    if (!relPath || !log_manager_is_fs_mounted()) return false;
    char fullPath[64];
    snprintf(fullPath, sizeof(fullPath), "/littlefs%s%s", (relPath[0] == '/') ? "" : "/", relPath);
    struct stat st;
    return (stat(fullPath, &st) == 0);
}

// Silent NVS string getter to avoid Preferences.cpp NOT_FOUND ESP_LOGE noise when key hasn't been written yet
static String nvsGetStringSilent(const char* key, const String& defaultVal = "") {
    return preferences.isKey(key) ? preferences.getString(key, defaultVal) : defaultVal;
}

// Called inside log_manager_init() right after LittleFS mounts (before any concurrent tasks access FS)
void recoverPendingConfigFileOnBoot() {
    if (!log_manager_is_fs_mounted()) return;
    if (!fsFileExistsSilent(CONFIG_FS_TMP_PATH)) return;

    if (fsFileExistsSilent(CONFIG_FS_PATH)) {
        LittleFS.remove(CONFIG_FS_TMP_PATH);
        return;
    }

    // /config.json is missing while /config.tmp exists: verify /config.tmp and promote if valid JSON
    File tmp = LittleFS.open(CONFIG_FS_TMP_PATH, FILE_READ);
    bool validTmp = false;
    if (tmp) {
        size_t sz = tmp.size();
        if (sz > 2 && sz <= 65536) {
            char* buf = (char*)malloc(sz + 1);
            if (buf) {
                size_t rd = tmp.readBytes(buf, sz);
                buf[rd] = '\0';
                JsonDocument doc;
                DeserializationError err = deserializeJson(doc, buf, rd);
                if (!err && doc.is<JsonObject>()) {
                    validTmp = true;
                }
                free(buf);
            }
        }
        tmp.close();
    }

    if (validTmp && LittleFS.rename(CONFIG_FS_TMP_PATH, CONFIG_FS_PATH)) {
        Serial.println("[CONFIG] Recovered verified /config.tmp -> /config.json on boot!");
    } else {
        LittleFS.remove(CONFIG_FS_TMP_PATH);
    }
}

// Caller must hold s_configMutex
static bool readConfigJsonDocUnlocked(JsonDocument& outDoc, bool* outExisted = nullptr, size_t* outSize = nullptr, String* outErr = nullptr) {
    if (outExisted) *outExisted = false;
    if (outSize) *outSize = 0;
    if (outErr) *outErr = "";

    if (!log_manager_is_fs_mounted()) {
        if (outErr) *outErr = "FS_NOT_MOUNTED";
        return false;
    }

    bool fsLocked = log_manager_lock_flash(2000);
    if (!fsLocked) {
        if (outErr) *outErr = "FS_LOCK_TIMEOUT";
        return false;
    }

    if (!fsFileExistsSilent(CONFIG_FS_PATH)) {
        log_manager_unlock_flash();
        return false;
    }

    if (outExisted) *outExisted = true;
    File f = LittleFS.open(CONFIG_FS_PATH, FILE_READ);
    if (!f) {
        log_manager_unlock_flash();
        if (outErr) *outErr = "OPEN_FAILED";
        return false;
    }

    size_t sz = f.size();
    if (outSize) *outSize = sz;
    if (sz == 0 || sz > 65536) {
        f.close();
        log_manager_unlock_flash();
        if (outErr) *outErr = (sz == 0) ? "EMPTY_FILE" : "FILE_TOO_LARGE";
        return false;
    }

    char* buf = (char*)malloc(sz + 1);
    if (!buf) {
        f.close();
        log_manager_unlock_flash();
        if (outErr) *outErr = "NO_MEMORY";
        return false;
    }

    size_t rd = f.readBytes(buf, sz);
    f.close();
    log_manager_unlock_flash();
    buf[rd] = '\0';

    if (rd != sz) {
        free(buf);
        if (outErr) *outErr = "READ_INCOMPLETE";
        return false;
    }

    DeserializationError err = deserializeJson(outDoc, buf, rd);
    free(buf);
    if (err || !outDoc.is<JsonObject>()) {
        if (outErr) *outErr = err ? String(err.c_str()) : String("NOT_OBJECT");
        logPrint("[CONFIG ERROR] Failed to parse %s (%u bytes): %s",
                 CONFIG_FS_PATH, (unsigned)sz, err ? err.c_str() : "not an object");
        return false;
    }
    return true;
}

// Caller must hold s_configMutex
static bool writeConfigFileAtomicUnlocked(const String& newJson, String& outError) {
    outError = "";
    if (!log_manager_is_fs_mounted()) {
        outError = "FS_NOT_MOUNTED";
        return false;
    }

    bool fsLocked = log_manager_lock_flash(2500);
    if (!fsLocked) {
        outError = "FS_LOCK_TIMEOUT";
        return false;
    }

    const size_t targetLen = newJson.length();
    const uint8_t* targetBytes = (const uint8_t*)newJson.c_str();
    uint8_t chunkBuf[512];

    // 1. Byte-for-byte comparison with current /config.json to skip unnecessary flash erases
    if (fsFileExistsSilent(CONFIG_FS_PATH)) {
        File cur = LittleFS.open(CONFIG_FS_PATH, FILE_READ);
        if (cur) {
            if (cur.size() == targetLen) {
                bool identical = true;
                size_t pos = 0;
                while (pos < targetLen) {
                    size_t toRead = (targetLen - pos > sizeof(chunkBuf)) ? sizeof(chunkBuf) : (targetLen - pos);
                    size_t rd = cur.read(chunkBuf, toRead);
                    if (rd != toRead || memcmp(chunkBuf, targetBytes + pos, toRead) != 0) {
                        identical = false;
                        break;
                    }
                    pos += toRead;
                }
                cur.close();
                if (identical) {
                    log_manager_unlock_flash();
                    logPrint("[CONFIG] %s unchanged (%u bytes) -> skipped flash write.", CONFIG_FS_PATH, (unsigned)targetLen);
                    return true;
                }
            } else {
                cur.close();
            }
        }
    }

    // 2. Ensure sufficient free space in LittleFS
    size_t totalBytes = LittleFS.totalBytes();
    size_t usedBytes = LittleFS.usedBytes();
    size_t freeBytes = (totalBytes > usedBytes) ? (totalBytes - usedBytes) : 0;
    if (freeBytes < targetLen + 4096) {
        log_manager_unlock_flash();
        outError = "FS_FULL";
        logPrint("[CONFIG ERROR] Not enough LittleFS space (%u free, need %u)!", (unsigned)freeBytes, (unsigned)(targetLen + 4096));
        return false;
    }

    // 3. Write new content to /config.tmp
    if (fsFileExistsSilent(CONFIG_FS_TMP_PATH)) {
        LittleFS.remove(CONFIG_FS_TMP_PATH);
    }
    File tmp = LittleFS.open(CONFIG_FS_TMP_PATH, FILE_WRITE);
    if (!tmp) {
        log_manager_unlock_flash();
        outError = "TMP_OPEN_FAILED";
        return false;
    }
    size_t written = tmp.write(targetBytes, targetLen);
    tmp.flush();
    tmp.close();
    if (written != targetLen) {
        LittleFS.remove(CONFIG_FS_TMP_PATH);
        log_manager_unlock_flash();
        outError = "WRITE_INCOMPLETE";
        logPrint("[CONFIG ERROR] Incomplete write to %s (%u/%u bytes)!", CONFIG_FS_TMP_PATH, (unsigned)written, (unsigned)targetLen);
        return false;
    }

    // 4. Read-back verification (byte-for-byte) of /config.tmp before replacing /config.json
    File verify = LittleFS.open(CONFIG_FS_TMP_PATH, FILE_READ);
    if (!verify || verify.size() != targetLen) {
        if (verify) verify.close();
        LittleFS.remove(CONFIG_FS_TMP_PATH);
        log_manager_unlock_flash();
        outError = "VERIFY_SIZE_MISMATCH";
        return false;
    }
    size_t vPos = 0;
    bool verifyOk = true;
    while (vPos < targetLen) {
        size_t toRead = (targetLen - vPos > sizeof(chunkBuf)) ? sizeof(chunkBuf) : (targetLen - vPos);
        size_t rd = verify.read(chunkBuf, toRead);
        if (rd != toRead || memcmp(chunkBuf, targetBytes + vPos, toRead) != 0) {
            verifyOk = false;
            break;
        }
        vPos += toRead;
    }
    verify.close();
    if (!verifyOk) {
        LittleFS.remove(CONFIG_FS_TMP_PATH);
        log_manager_unlock_flash();
        outError = "VERIFY_FAILED";
        logPrint("[CONFIG ERROR] Read-back verification FAILED for %s!", CONFIG_FS_TMP_PATH);
        return false;
    }

    // 5. Replace /config.json with verified /config.tmp
    bool renamed = LittleFS.rename(CONFIG_FS_TMP_PATH, CONFIG_FS_PATH);
    if (!renamed && fsFileExistsSilent(CONFIG_FS_PATH)) {
        LittleFS.remove(CONFIG_FS_PATH);
        renamed = LittleFS.rename(CONFIG_FS_TMP_PATH, CONFIG_FS_PATH);
    }
    log_manager_unlock_flash();

    if (!renamed) {
        outError = "RENAME_FAILED";
        logPrint("[CONFIG ERROR] Failed to rename %s -> %s!", CONFIG_FS_TMP_PATH, CONFIG_FS_PATH);
        return false;
    }

    logPrint("[CONFIG] 💾 Atomically saved & verified %s (%u bytes)", CONFIG_FS_PATH, (unsigned)targetLen);
    return true;
}

bool readConfigFileSummary(size_t& outSize, String& outStatus, String& outLayoutsJson, String& outClientsJson) {
    outSize = 0;
    outLayoutsJson = "[]";
    outClientsJson = "[]";
    if (!lockConfigMutex(2000)) {
        outStatus = "MUTEX_BUSY";
        return false;
    }
    JsonDocument doc;
    bool existed = false;
    String parseErr = "";
    bool ok = readConfigJsonDocUnlocked(doc, &existed, &outSize, &parseErr);
    unlockConfigMutex();

    if (!existed) {
        outStatus = (parseErr.length() > 0) ? parseErr : "MISSING";
        return false;
    }
    if (!ok) {
        outStatus = "INVALID (" + parseErr + ")";
        return false;
    }
    outStatus = "VALID";
    if (doc["layouts"].is<JsonArray>()) {
        outLayoutsJson = "";
        serializeJson(doc["layouts"], outLayoutsJson);
    }
    if (doc["clients"].is<JsonArray>()) {
        outClientsJson = "";
        serializeJson(doc["clients"], outClientsJson);
    }
    return true;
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
    if (!lockConfigMutex(3000)) {
        logPrint("[CONFIG ERROR] saveKvmClientsToPreferences timed out waiting for config mutex!");
        return;
    }

    JsonDocument fileDoc;
    if (!readConfigJsonDocUnlocked(fileDoc) || !fileDoc["layouts"].is<JsonArray>()) {
        fileDoc.to<JsonObject>();
        fileDoc["layouts"].to<JsonArray>();
    }
    JsonArray docClients = fileDoc["clients"].to<JsonArray>();
    bool clientsLocked = lockKvmClients(300);
    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
        String mac = kvmClients[i].mac;
        if (mac.length() == 0) continue;
        JsonObject client = docClients.add<JsonObject>();
        client["mac"] = mac;
        client["name"] = (kvmClients[i].name.length() > 0) ? kvmClients[i].name : "Paired Device";
    }
    if (clientsLocked) unlockKvmClients();

    String newFileJson;
    serializeJson(fileDoc, newFileJson);
    String errStr = "";
    bool ok = writeConfigFileAtomicUnlocked(newFileJson, errStr);
    unlockConfigMutex();

    if (ok) {
        logPrint("[CONFIG] 💾 Saved %d KVM client(s) to %s", (int)docClients.size(), CONFIG_FS_PATH);
    } else {
        logPrint("[CONFIG ERROR] Failed saving KVM clients to %s: %s", CONFIG_FS_PATH, errStr.c_str());
    }
}

void syncOrphanBonds() {
    int numBonds = NimBLEDevice::getNumBonds();
    for (int b = numBonds - 1; b >= 0; b--) {
        NimBLEAddress bondAddr = NimBLEDevice::getBondedAddress(b);
        String mac = bondAddr.toString().c_str();
        if (targetMouseMac.length() > 0 && mac.equals(targetMouseMac)) continue;
        if (targetKeyboardMac.length() > 0 && mac.equals(targetKeyboardMac)) continue;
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

bool buildConfigJson(String& outJson, String& outError) {
    outJson = "";
    outError = "";

    if (!lockConfigMutex(3000)) {
        outError = "MUTEX_TIMEOUT";
        logPrint("[CONFIG ERROR] GET_CONFIG failed: config mutex timeout!");
        return false;
    }

    if (!log_manager_lock_flash(2500)) {
        unlockConfigMutex();
        outError = "NVS_LOCK_TIMEOUT";
        logPrint("[CONFIG ERROR] GET_CONFIG failed: NVS flash lock timeout!");
        return false;
    }

    if (!preferences.begin(NVS_NAMESPACE, true)) {
        log_manager_unlock_flash();
        unlockConfigMutex();
        outError = "NVS_OPEN_FAILED";
        logPrint("[CONFIG ERROR] GET_CONFIG failed: cannot open NVS namespace '%s'!", NVS_NAMESPACE);
        return false;
    }

    int activeLayoutId = preferences.getInt(NVS_KEY_ACT_LAYOUT_ID, 1);
    String mouseMac = nvsGetStringSilent(NVS_KEY_MOUSE_MAC, targetMouseMac);
    String mouseName = nvsGetStringSilent(NVS_KEY_MOUSE_NAME, targetMouseName);
    String kbMac = nvsGetStringSilent(NVS_KEY_KB_MAC, targetKeyboardMac);
    String kbName = nvsGetStringSilent(NVS_KEY_KB_NAME, targetKeyboardName);
    preferences.end();
    log_manager_unlock_flash();

    JsonDocument doc;
    bool fileExisted = false;
    size_t fileSize = 0;
    String fileErr = "";
    bool readOk = readConfigJsonDocUnlocked(doc, &fileExisted, &fileSize, &fileErr);
    unlockConfigMutex();

    if (!readOk) {
        if (fileExisted || fileErr.length() > 0) {
            outError = (fileErr.length() > 0) ? fileErr : String("FS_READ_FAILED");
            logPrint("[CONFIG ERROR] GET_CONFIG aborted to protect layout: failed reading %s (%s)",
                     CONFIG_FS_PATH, outError.c_str());
            return false;
        }
        doc.to<JsonObject>();
    }

    doc["activeLayoutId"] = activeLayoutId;
    doc["edgeTrans"] = g_edgeTransition;
    doc["langSwitch"] = g_languageSwitch;
    doc["textConv"] = g_textConverterEnabled ? 1 : 0;
    doc["usbKA"] = g_foreignKeepAlive ? 1 : 0;
    doc["log"] = g_littleFsLogEnabled ? 1 : 0;
    doc["name"] = g_deviceNameSuffix.length() > 0 ? g_deviceNameSuffix : BLE_DEVICE_NAME_DEFAULT_SUFFIX;
    doc["lock"] = g_lockMode;

    if (!doc["layouts"].is<JsonArray>()) {
        doc["layouts"].to<JsonArray>();
    }
    if (!doc["clients"].is<JsonArray>()) {
        doc["clients"].to<JsonArray>();
    }

    doc["mouseMac"] = mouseMac;
    doc["mouseName"] = mouseName;
    doc["keyboardMac"] = kbMac;
    doc["keyboardName"] = kbName;

    // Snapshot kvmClients[] safely across Core 0 / Core 1 before mutating JsonDocument
    struct ClientSnap {
        String mac;
        String name;
        bool active;
    };
    ClientSnap snaps[MAX_SUPPORTED_KVM_CLIENTS];
    int snapCount = 0;
    bool clientsLocked = lockKvmClients(300);
    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
        if (kvmClients[i].mac.length() > 0) {
            snaps[snapCount].mac = kvmClients[i].mac;
            snaps[snapCount].name = kvmClients[i].name;
            snaps[snapCount].active = kvmClients[i].active;
            snapCount++;
        }
    }
    if (clientsLocked) unlockKvmClients();

    // Update active status for clients based on live kvmClients[] and USB-C bound state
    String usbBoundMac = usb_manager_is_pc_connected() ? usb_device_get_bound_mac() : "";
    JsonArray clientsArr = doc["clients"].as<JsonArray>();
    for (JsonObject c : clientsArr) {
        String cMac = c["mac"] | "";
        c["active"] = (usbBoundMac.length() > 0 && cMac.equals(usbBoundMac)) ? 1 : 0;
    }
    for (int i = 0; i < snapCount; i++) {
        const String& clientMac = snaps[i].mac;
        bool isClientActive = snaps[i].active ||
                              (usbBoundMac.length() > 0 && clientMac.equals(usbBoundMac));
        bool exists = false;
        for (JsonObject c : clientsArr) {
            String cMac = c["mac"] | "";
            if (cMac.equals(clientMac)) {
                if (isClientActive) {
                    c["active"] = 1;
                }
                exists = true;
                break;
            }
        }
        if (!exists) {
            JsonObject clientObj = clientsArr.add<JsonObject>();
            clientObj["mac"] = clientMac;
            clientObj["name"] = snaps[i].name.length() > 0 ? snaps[i].name : "Paired Device";
            clientObj["active"] = isClientActive ? 1 : 0;
        }
    }

    if (doc.overflowed()) {
        outError = "JSON_OVERFLOW";
        logPrint("[CONFIG ERROR] GET_CONFIG failed: JsonDocument overflowed in RAM!");
        return false;
    }

    size_t expectedLen = measureJson(doc);
    if (!outJson.reserve(expectedLen + 1)) {
        outError = "NO_MEMORY";
        logPrint("[CONFIG ERROR] GET_CONFIG failed: cannot allocate %u bytes for JSON output!", (unsigned)expectedLen);
        return false;
    }

    size_t writtenLen = serializeJson(doc, outJson);
    if (writtenLen != expectedLen || outJson.length() != expectedLen) {
        outJson = "";
        outError = "SERIALIZE_MISMATCH";
        logPrint("[CONFIG ERROR] GET_CONFIG failed: serializeJson length mismatch (%u vs %u)!",
                 (unsigned)outJson.length(), (unsigned)expectedLen);
        return false;
    }
    return true;
}

void loadConfiguration() {
    preferences.begin(NVS_NAMESPACE, true);
    targetMouseMac = nvsGetStringSilent(NVS_KEY_MOUSE_MAC, "");
    targetMouseName = nvsGetStringSilent(NVS_KEY_MOUSE_NAME, "");
    targetKeyboardMac = nvsGetStringSilent(NVS_KEY_KB_MAC, "");
    targetKeyboardName = nvsGetStringSilent(NVS_KEY_KB_NAME, "");

    int activeLayoutId = preferences.getInt(NVS_KEY_ACT_LAYOUT_ID, 1);
    g_textConverterEnabled = preferences.getBool(NVS_KEY_TEXT_CONV, true);
    g_languageSwitch = preferences.getUChar(NVS_KEY_LANG_SWITCH, 0);
    g_edgeTransition = nvsGetStringSilent(NVS_KEY_EDGE_TRANS, "");
    g_foreignKeepAlive = preferences.getBool(NVS_KEY_FOREIGN_KA, false);
    g_littleFsLogEnabled = preferences.getBool(NVS_KEY_LOG_FS, true);
    g_deviceNameSuffix = nvsGetStringSilent(NVS_KEY_DEV_NAME, BLE_DEVICE_NAME_DEFAULT_SUFFIX);
    if (g_deviceNameSuffix.length() == 0) {
        g_deviceNameSuffix = BLE_DEVICE_NAME_DEFAULT_SUFFIX;
    }
    g_lockMode = preferences.getUChar(NVS_KEY_LOCK_MODE, 0);

    uint32_t savedPin = preferences.isKey(NVS_KEY_BLE_PIN)
                            ? preferences.getUInt(NVS_KEY_BLE_PIN, DEFAULT_BLE_PAIRING_PIN)
                            : DEFAULT_BLE_PAIRING_PIN;
    g_blePairingPin = (savedPin <= 999999UL) ? savedPin : DEFAULT_BLE_PAIRING_PIN;

    String savedWebPass = nvsGetStringSilent(NVS_KEY_WEB_PASS, DEFAULT_WEB_BLE_AUTH_PASSPHRASE);
    g_webBlePassphrase = (savedWebPass.length() > 0) ? savedWebPass : String(DEFAULT_WEB_BLE_AUTH_PASSPHRASE);
    preferences.end();

    if (NimBLEDevice::getInitialized()) {
        NimBLEDevice::setSecurityPasskey(g_blePairingPin);
    }

    JsonDocument fileDoc;
    bool fileExisted = false;
    size_t fileSize = 0;
    if (lockConfigMutex(2500)) {
        readConfigJsonDocUnlocked(fileDoc, &fileExisted, &fileSize);
        unlockConfigMutex();
    }

    JsonArray layoutsArr = fileDoc["layouts"].as<JsonArray>();
    JsonArray screens;
    if (layoutsArr && layoutsArr.size() > 0) {
        JsonObject activeLayout = layoutsArr[0].as<JsonObject>();
        for (JsonObject l : layoutsArr) {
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
            if (monitorCount >= MAX_MONITORS) break;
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

    JsonArray clientsArr = fileDoc["clients"].as<JsonArray>();
    int clientCount = 0;
    KVMClient kvmClientsOld[MAX_SUPPORTED_KVM_CLIENTS];
    bool clientsLocked = lockKvmClients(300);
    for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
        kvmClientsOld[i] = kvmClients[i];
    }

    if (clientsArr) {
        for (JsonObject client : clientsArr) {
            if (clientCount >= MAX_SUPPORTED_KVM_CLIENTS) break;
            String mac = client["mac"] | "";
            if (mac.length() == 0) continue;
            if (targetMouseMac.length() > 0 && mac.equals(targetMouseMac)) continue;
            if (targetKeyboardMac.length() > 0 && mac.equals(targetKeyboardMac)) continue;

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
    }
    for (int i = clientCount; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
        kvmClients[i].mac = "";
        kvmClients[i].name = "";
        kvmClients[i].conn_id = BLE_HS_CONN_HANDLE_NONE;
        kvmClients[i].active = false;
        kvmClients[i].isTurbo = false;
        kvmClients[i].hidSubscribed = false;
        kvmClients[i].isHandshaking = false;
        kvmClients[i].ledState = 0;
        kvmClients[i].lastParamUpdateMs = 0;
    }
    if (clientsLocked) unlockKvmClients();

    for (int k = 0; k < MAX_SUPPORTED_KVM_CLIENTS; k++) {
        if (kvmClients[k].mac.length() > 0) {
            logPrint("    -> %s PC", kvmClients[k].mac.c_str());
        }
    }
    logPrint("Loaded %d monitors, %d KVM PC clients from %s (%s, %u bytes). Mouse: %s (%s) | Keyboard: %s (%s)",
             monitorCount, clientCount, CONFIG_FS_PATH,
             fileExisted ? "OK" : "empty/new", (unsigned)fileSize,
             targetMouseMac.c_str(), targetMouseName.c_str(),
             targetKeyboardMac.c_str(), targetKeyboardName.c_str());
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

bool saveConfiguration(const String& jsonString, String& outError) {
    outError = "";
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, jsonString);
    if (err || !doc.is<JsonObject>()) {
        outError = "BAD_JSON";
        logPrint("[CONFIG ERROR] saveConfiguration failed: Invalid JSON (%s)!", err ? err.c_str() : "not an object");
        return false;
    }

    bool hasNewBlePin = false;
    uint32_t parsedBlePin = DEFAULT_BLE_PAIRING_PIN;
    if (!doc["blePin"].isNull()) {
        String pinStr = doc["blePin"].as<String>();
        pinStr.trim();
        if (pinStr.length() > 0) {
            if (pinStr.length() != 6) {
                outError = "INVALID_BLE_PIN";
                logPrint("[CONFIG ERROR] saveConfiguration rejected blePin: must be 6 digits!");
                return false;
            }
            for (size_t i = 0; i < 6; i++) {
                if (pinStr[i] < '0' || pinStr[i] > '9') {
                    outError = "INVALID_BLE_PIN";
                    logPrint("[CONFIG ERROR] saveConfiguration rejected blePin: non-digit character!");
                    return false;
                }
            }
            parsedBlePin = (uint32_t)strtoul(pinStr.c_str(), nullptr, 10);
            hasNewBlePin = true;
        }
    }

    bool hasNewWebPass = false;
    String parsedWebPass = "";
    if (!doc["webPass"].isNull()) {
        parsedWebPass = doc["webPass"].as<String>();
        if (parsedWebPass.length() > 0) {
            if (parsedWebPass.length() < 4 || parsedWebPass.length() > 64 ||
                parsedWebPass.indexOf('\n') != -1 || parsedWebPass.indexOf('\r') != -1) {
                outError = "INVALID_WEB_PASS";
                logPrint("[CONFIG ERROR] saveConfiguration rejected webPass: invalid length/format!");
                return false;
            }
            hasNewWebPass = true;
        }
    }

    if (!lockConfigMutex(4000)) {
        outError = "MUTEX_TIMEOUT";
        return false;
    }

    bool hasLayouts = doc["layouts"].is<JsonArray>();
    bool hasClients = doc["clients"].is<JsonArray>();
    if (hasLayouts || hasClients) {
        JsonDocument fileDoc;
        if (!hasLayouts || !hasClients) {
            readConfigJsonDocUnlocked(fileDoc);
        }
        if (hasLayouts) {
            fileDoc["layouts"] = doc["layouts"];
        } else if (!fileDoc["layouts"].is<JsonArray>()) {
            fileDoc["layouts"].to<JsonArray>();
        }
        if (hasClients) {
            fileDoc["clients"] = doc["clients"];
        } else if (!fileDoc["clients"].is<JsonArray>()) {
            fileDoc["clients"].to<JsonArray>();
        }

        String configFileJson;
        serializeJson(fileDoc, configFileJson);
        if (!writeConfigFileAtomicUnlocked(configFileJson, outError)) {
            unlockConfigMutex();
            return false;
        }
    }

    if (!log_manager_lock_flash(2500)) {
        outError = "NVS_LOCK_TIMEOUT";
        unlockConfigMutex();
        logPrint("[CONFIG ERROR] saveConfiguration failed: NVS flash lock timeout!");
        return false;
    }

    if (!preferences.begin(NVS_NAMESPACE, false)) {
        log_manager_unlock_flash();
        outError = "NVS_OPEN_FAILED";
        unlockConfigMutex();
        logPrint("[CONFIG ERROR] saveConfiguration failed: Failed to open NVS namespace '%s'!", NVS_NAMESPACE);
        return false;
    }

    bool nvsOk = true;
    const char* failedKey = nullptr;

    int actId = doc["activeLayoutId"] | 0;
    if (actId > 0 && preferences.getInt(NVS_KEY_ACT_LAYOUT_ID, -1) != actId) {
        if (preferences.putInt(NVS_KEY_ACT_LAYOUT_ID, actId) == 0) {
            nvsOk = false;
            failedKey = NVS_KEY_ACT_LAYOUT_ID;
        }
    }
    if (nvsOk && !doc["textConv"].isNull()) {
        g_textConverterEnabled = (doc["textConv"] == 1);
        if (!preferences.isKey(NVS_KEY_TEXT_CONV) || preferences.getBool(NVS_KEY_TEXT_CONV, true) != g_textConverterEnabled) {
            if (preferences.putBool(NVS_KEY_TEXT_CONV, g_textConverterEnabled) == 0) {
                nvsOk = false;
                failedKey = NVS_KEY_TEXT_CONV;
            }
        }
    }
    if (nvsOk && !doc["langSwitch"].isNull()) {
        g_languageSwitch = (uint8_t)(doc["langSwitch"] | 0);
        if (!preferences.isKey(NVS_KEY_LANG_SWITCH) || preferences.getUChar(NVS_KEY_LANG_SWITCH, 0) != g_languageSwitch) {
            if (preferences.putUChar(NVS_KEY_LANG_SWITCH, g_languageSwitch) == 0) {
                nvsOk = false;
                failedKey = NVS_KEY_LANG_SWITCH;
            }
        }
    }
    if (nvsOk && !doc["edgeTrans"].isNull()) {
        g_edgeTransition = doc["edgeTrans"].as<String>();
        if (!preferences.isKey(NVS_KEY_EDGE_TRANS) || preferences.getString(NVS_KEY_EDGE_TRANS, "") != g_edgeTransition) {
            size_t written = preferences.putString(NVS_KEY_EDGE_TRANS, g_edgeTransition);
            bool ok = (g_edgeTransition.length() > 0)
                ? (written == g_edgeTransition.length())
                : (preferences.isKey(NVS_KEY_EDGE_TRANS) && preferences.getString(NVS_KEY_EDGE_TRANS, "_err") == "");
            if (!ok) {
                nvsOk = false;
                failedKey = NVS_KEY_EDGE_TRANS;
            }
        }
    }
    if (nvsOk && !doc["usbKA"].isNull()) {
        g_foreignKeepAlive = (doc["usbKA"] == 1);
        if (!preferences.isKey(NVS_KEY_FOREIGN_KA) || preferences.getBool(NVS_KEY_FOREIGN_KA, false) != g_foreignKeepAlive) {
            if (preferences.putBool(NVS_KEY_FOREIGN_KA, g_foreignKeepAlive) == 0) {
                nvsOk = false;
                failedKey = NVS_KEY_FOREIGN_KA;
            }
        }
    }
    if (nvsOk && !doc["log"].isNull()) {
        g_littleFsLogEnabled = (doc["log"] == 1);
        if (!preferences.isKey(NVS_KEY_LOG_FS) || preferences.getBool(NVS_KEY_LOG_FS, true) != g_littleFsLogEnabled) {
            if (preferences.putBool(NVS_KEY_LOG_FS, g_littleFsLogEnabled) == 0) {
                nvsOk = false;
                failedKey = NVS_KEY_LOG_FS;
            }
        }
    }
    if (nvsOk && !doc["name"].isNull()) {
        String newName = doc["name"].as<String>();
        g_deviceNameSuffix = newName.length() == 0 ? BLE_DEVICE_NAME_DEFAULT_SUFFIX : newName;
        if (preferences.getString(NVS_KEY_DEV_NAME, "") != g_deviceNameSuffix) {
            if (preferences.putString(NVS_KEY_DEV_NAME, g_deviceNameSuffix) != g_deviceNameSuffix.length()) {
                nvsOk = false;
                failedKey = NVS_KEY_DEV_NAME;
            }
        }
    }
    if (nvsOk && !doc["lock"].isNull()) {
        g_lockMode = (uint8_t)(doc["lock"] | 0);
        if (!preferences.isKey(NVS_KEY_LOCK_MODE) || preferences.getUChar(NVS_KEY_LOCK_MODE, 0) != g_lockMode) {
            if (preferences.putUChar(NVS_KEY_LOCK_MODE, g_lockMode) == 0) {
                nvsOk = false;
                failedKey = NVS_KEY_LOCK_MODE;
            }
        }
    }
    String mac = doc["mouseMac"] | "";
    if (nvsOk && mac.length() > 0) {
        targetMouseMac = mac;
        if (preferences.getString(NVS_KEY_MOUSE_MAC, "") != targetMouseMac) {
            if (preferences.putString(NVS_KEY_MOUSE_MAC, targetMouseMac) != targetMouseMac.length()) {
                nvsOk = false;
                failedKey = NVS_KEY_MOUSE_MAC;
            }
        }
    }
    String name = doc["mouseName"] | "";
    name.trim();
    if (nvsOk && name.length() > 0) {
        targetMouseName = name;
        if (preferences.getString(NVS_KEY_MOUSE_NAME, "") != targetMouseName) {
            if (preferences.putString(NVS_KEY_MOUSE_NAME, targetMouseName) != targetMouseName.length()) {
                nvsOk = false;
                failedKey = NVS_KEY_MOUSE_NAME;
            }
        }
    }
    String kbMac = doc["keyboardMac"] | "";
    if (nvsOk && kbMac.length() > 0) {
        targetKeyboardMac = kbMac;
        if (preferences.getString(NVS_KEY_KB_MAC, "") != targetKeyboardMac) {
            if (preferences.putString(NVS_KEY_KB_MAC, targetKeyboardMac) != targetKeyboardMac.length()) {
                nvsOk = false;
                failedKey = NVS_KEY_KB_MAC;
            }
        }
    }
    String kbName = doc["keyboardName"] | "";
    kbName.trim();
    if (nvsOk && kbName.length() > 0) {
        targetKeyboardName = kbName;
        if (preferences.getString(NVS_KEY_KB_NAME, "") != targetKeyboardName) {
            if (preferences.putString(NVS_KEY_KB_NAME, targetKeyboardName) != targetKeyboardName.length()) {
                nvsOk = false;
                failedKey = NVS_KEY_KB_NAME;
            }
        }
    }
    if (nvsOk && hasNewBlePin) {
        g_blePairingPin = parsedBlePin;
        if (!preferences.isKey(NVS_KEY_BLE_PIN) || preferences.getUInt(NVS_KEY_BLE_PIN, DEFAULT_BLE_PAIRING_PIN) != g_blePairingPin) {
            if (preferences.putUInt(NVS_KEY_BLE_PIN, g_blePairingPin) == 0) {
                nvsOk = false;
                failedKey = NVS_KEY_BLE_PIN;
            }
        }
        if (nvsOk && NimBLEDevice::getInitialized()) {
            NimBLEDevice::setSecurityPasskey(g_blePairingPin);
            logPrint("[SECURITY] Updated BLE Pairing PIN in NVS & active NimBLE stack.");
        }
    }
    if (nvsOk && hasNewWebPass) {
        g_webBlePassphrase = parsedWebPass;
        if (!preferences.isKey(NVS_KEY_WEB_PASS) || preferences.getString(NVS_KEY_WEB_PASS, "") != g_webBlePassphrase) {
            if (preferences.putString(NVS_KEY_WEB_PASS, g_webBlePassphrase) != g_webBlePassphrase.length()) {
                nvsOk = false;
                failedKey = NVS_KEY_WEB_PASS;
            }
        }
        if (nvsOk) {
            logPrint("[SECURITY] Updated Web Bluetooth access password in NVS.");
        }
    }
    preferences.end();
    log_manager_unlock_flash();
    unlockConfigMutex();

    if (!nvsOk) {
        outError = "NVS_WRITE_FAILED";
        logPrint("[CONFIG ERROR] Failed to persist NVS key '%s'!", failedKey ? failedKey : "unknown");
        return false;
    }

    logPrint("[CONFIG] Scalar settings synced to NVS!");
    return true;
}

void scheduleSaveConfig(const String& json) {
    pendingSaveJson = json;
    doSaveConfig = true;
}

void executePendingSave() {
    if (!doSaveConfig) return;
    doSaveConfig = false;
    String jsonToSave = pendingSaveJson;
    pendingSaveJson = "";
    if (jsonToSave.length() == 0) {
        sendConfigResponse("ERROR_SAVE EMPTY_PAYLOAD");
        return;
    }

    String prevActiveMac = (monitorCount > 0 && currentMonitorIndex >= 0 && currentMonitorIndex < monitorCount)
                               ? monitors[currentMonitorIndex].mac
                               : "";
    String prevDevName = g_deviceNameSuffix;
    String errReason = "";
    if (!saveConfiguration(jsonToSave, errReason)) {
        sendConfigResponse("ERROR_SAVE " + (errReason.length() > 0 ? errReason : String("WRITE_FAILED")));
        return;
    }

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

void performFactoryReset() {
    logPrint("[FACTORY RESET] ⚠️ Initiating full Factory Reset (NVS + /config.json + BLE bonds + logs)...");
    led_indicator_set_boot_override(BOOT_LED_OFF);
    led_indicator_loop();

    // Prevent checkAndResumeAdvertising() and HostReconnectTask from restarting advertising/reconnects during wipe
    monitorCount = 0;
    targetMouseMac = "";
    targetKeyboardMac = "";
    doConnectMouse = false;
    doConnectKeyboard = false;

    if (isWebServiceModeActive()) {
        deactivateWebServiceMode();
    }
    NimBLEDevice::stopAdvertising();

    // 1. Disconnect all active BLE PC clients and peripherals
    NimBLEServer* srv = NimBLEDevice::getServer();
    if (srv) {
        bool locked = lockKvmClients(300);
        for (int i = 0; i < MAX_SUPPORTED_KVM_CLIENTS; i++) {
            if (kvmClients[i].active && kvmClients[i].conn_id != BLE_HS_CONN_HANDLE_NONE) {
                srv->disconnect(kvmClients[i].conn_id);
                kvmClients[i].active = false;
                kvmClients[i].conn_id = BLE_HS_CONN_HANDLE_NONE;
            }
        }
        if (locked) unlockKvmClients();
    }
    disconnectMouse();
    disconnectKeyboard();
    vTaskDelay(pdMS_TO_TICKS(100));

    // 2. Delete all NimBLE BLE bonds
    int bondCount = NimBLEDevice::getNumBonds();
    NimBLEDevice::deleteAllBonds();
    logPrint("[FACTORY RESET] Deleted %d BLE bond(s).", bondCount);

    // 3. Clear NVS kvm_config namespace (resets blePin -> 123456 and webPass -> "esp32s3" defaults)
    g_blePairingPin = DEFAULT_BLE_PAIRING_PIN;
    g_webBlePassphrase = DEFAULT_WEB_BLE_AUTH_PASSPHRASE;
    bool cfgLocked = lockConfigMutex(3000);
    bool fsLocked = log_manager_lock_flash(2500);
    if (preferences.begin(NVS_NAMESPACE, false)) {
        preferences.clear();
        preferences.end();
        logPrint("[FACTORY RESET] Cleared NVS namespace '%s'.", NVS_NAMESPACE);
    }
    if (fsLocked) log_manager_unlock_flash();

    // 4. Unmount & format entire LittleFS partition (/config.json + all logs) and clear kvm_logs NVS index
    bool fmtOk = log_manager_factory_reset_storage();
    if (cfgLocked) unlockConfigMutex();

    logPrint("[FACTORY RESET] LittleFS format %s & log counter reset. Rebooting ESP32 in 500ms...",
             fmtOk ? "OK" : "FAILED");

    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
}
