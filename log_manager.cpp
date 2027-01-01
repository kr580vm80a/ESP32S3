#include "log_manager.h"
#include "kvm_types.h"
#include "kvm_config.h"
#include "ble_server.h"
#include <LittleFS.h>
#include <Preferences.h>
#include <algorithm>
#include <sys/time.h>
#include "esp_system.h"
#include "esp_attr.h"
#include "esp_rom_crc.h"
#include "esp_heap_caps.h"
#include "mbedtls/base64.h"

static const char* LOG_NVS_NAMESPACE = "kvm_logs";
static const char* LOG_NVS_KEY_IDX   = "logIdx";

static const size_t RING_BUFFER_PSRAM_SIZE = 65536; // 64 KB PSRAM non-blocking ring buffer
static const size_t RING_BUFFER_DRAM_SIZE  = 16384; // 16 KB DRAM fallback
static const size_t MAX_LOG_FILE_BYTES     = 256 * 1024; // 256 KB max per session file before rollover
static const size_t MIN_FREE_FS_BYTES      = 384 * 1024; // Keep >= 384 KB free for LittleFS wear-leveling
static const int    MAX_LOG_FILES          = 30;         // Keep up to 30 recent session logs

static char*  s_ringBuf  = nullptr;
static size_t s_ringSize = 0;
static volatile size_t s_ringHead = 0; // Write index
static volatile size_t s_ringTail = 0; // Read index
static volatile size_t s_ringUsed = 0; // Pending bytes in RAM
static portMUX_TYPE s_ringMux = portMUX_INITIALIZER_UNLOCKED;

// Dedicated non-blocking ring buffer for Web BLE Live Log streaming
static const size_t BLE_LIVE_PSRAM_SIZE = 16384;
static const size_t BLE_LIVE_DRAM_SIZE  = 4096;
static char*  s_bleLiveBuf  = nullptr;
static size_t s_bleLiveSize = 0;
static volatile size_t s_bleLiveHead = 0;
static volatile size_t s_bleLiveTail = 0;
static volatile size_t s_bleLiveUsed = 0;
static volatile bool   s_bleLiveEnabled = false;
static volatile bool   s_isStreamingFile = false;

// Real wall-clock time state (survives esp_restart() via RTC and brief EN/Serial Monitor resets via SRAM .noinit)
static const uint32_t RTC_SYNC_MAGIC = 0x54494D45; // 'TIME'
static const uint64_t NOINIT_CLK_MAGIC = 0x4B564D5F54494D45ULL; // 'KVM_TIME'
static const time_t   BASE_DAY_EPOCH = 1728000000; // Exact multiple of 86400s
RTC_NOINIT_ATTR static uint32_t s_rtcSyncMagic;

struct NoInitClockSnapshot {
    uint64_t magic;
    uint32_t msOfDay;
    uint32_t crc;
};
__NOINIT_ATTR static NoInitClockSnapshot s_noinitClock;
static volatile bool s_wallClockSynced = false;

static void saveNoInitClockSnapshot(uint32_t msOfDay) {
    NoInitClockSnapshot snap;
    snap.magic = NOINIT_CLK_MAGIC;
    snap.msOfDay = msOfDay % 86400000UL;
    snap.crc = esp_rom_crc32_le(0, (const uint8_t*)&snap, offsetof(NoInitClockSnapshot, crc));
    s_noinitClock = snap;
}

static bool tryRestoreNoInitClockSnapshot(uint32_t& outMsOfDay) {
    NoInitClockSnapshot snap = s_noinitClock;
    if (snap.magic != NOINIT_CLK_MAGIC || snap.msOfDay >= 86400000UL) return false;
    uint32_t expectedCrc = esp_rom_crc32_le(0, (const uint8_t*)&snap, offsetof(NoInitClockSnapshot, crc));
    if (snap.crc != expectedCrc) return false;
    outMsOfDay = snap.msOfDay;
    return true;
}

static SemaphoreHandle_t s_fsMutex = nullptr;
static bool   s_fsMounted = false;
static bool   s_sessionFileCreated = false;
static int    s_currentIdx = 1;
static String s_currentName = "";
static size_t s_currentFileSize = 0;

static const char* resetReasonToStr(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON:   return "POWERON";
        case ESP_RST_EXT:       return "EXT_PIN";
        case ESP_RST_SW:        return "SW_REBOOT";
        case ESP_RST_PANIC:     return "PANIC_CRASH";
        case ESP_RST_INT_WDT:   return "INT_WDT";
        case ESP_RST_TASK_WDT:  return "TASK_WDT";
        case ESP_RST_WDT:       return "OTHER_WDT";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        case ESP_RST_SDIO:      return "SDIO";
        default:                return "UNKNOWN";
    }
}

static String makeLogName(int idx) {
    char buf[20];
    if (idx < 1 || idx > 9999) idx = 1;
    snprintf(buf, sizeof(buf), "log_%04d.txt", idx);
    return String(buf);
}

static int parseLogIndex(const String& filename) {
    String clean = filename;
    if (clean.startsWith("/")) clean = clean.substring(1);
    if (!clean.startsWith("log_") || !clean.endsWith(".txt") || clean.length() != 12) {
        return -1;
    }
    for (int i = 4; i < 8; i++) {
        if (!isDigit(clean[i])) return -1;
    }
    int idx = clean.substring(4, 8).toInt();
    return (idx >= 1 && idx <= 9999) ? idx : -1;
}

static int computeAgeRank(int fileIdx, int activeIdx) {
    if (fileIdx < 1 || activeIdx < 1) return 99999;
    return (activeIdx - fileIdx + 9999) % 9999;
}

// Must be called while holding s_fsMutex
static std::vector<LogFileEntry> collectLogFilesUnlocked(size_t* outTotalBytes, size_t* outUsedBytes) {
    std::vector<LogFileEntry> list;
    if (!s_fsMounted) {
        if (outTotalBytes) *outTotalBytes = 0;
        if (outUsedBytes) *outUsedBytes = 0;
        return list;
    }

    if (outTotalBytes) *outTotalBytes = LittleFS.totalBytes();
    if (outUsedBytes)  *outUsedBytes  = LittleFS.usedBytes();

    File root = LittleFS.open("/");
    if (!root || !root.isDirectory()) return list;

    File file = root.openNextFile();
    while (file) {
        if (!file.isDirectory()) {
            String fname = String(file.name());
            if (fname.startsWith("/")) fname = fname.substring(1);
            int idx = parseLogIndex(fname);
            if (idx > 0) {
                LogFileEntry entry;
                entry.name = fname;
                entry.size = file.size();
                entry.index = idx;
                entry.ageRank = computeAgeRank(idx, s_currentIdx);
                list.push_back(entry);
            }
        }
        file = root.openNextFile();
    }

    std::sort(list.begin(), list.end(), [](const LogFileEntry& a, const LogFileEntry& b) {
        return a.ageRank < b.ageRank;
    });
    return list;
}

// Must be called while holding s_fsMutex
static void pruneOldLogsUnlocked() {
    if (!s_fsMounted) return;
    size_t totalB = 0, usedB = 0;
    std::vector<LogFileEntry> files = collectLogFilesUnlocked(&totalB, &usedB);

    while (files.size() > 1) {
        bool tooManyFiles = ((int)files.size() > MAX_LOG_FILES);
        bool lowSpace = (totalB > MIN_FREE_FS_BYTES) && ((totalB - usedB) < MIN_FREE_FS_BYTES);
        if (!tooManyFiles && !lowSpace) break;

        // Oldest file is at the back (highest ageRank)
        LogFileEntry oldest = files.back();
        if (oldest.name.equals(s_currentName)) break;

        String fullPath = "/" + oldest.name;
        if (LittleFS.remove(fullPath)) {
            if (usedB >= oldest.size) usedB -= oldest.size;
        }
        files.pop_back();
    }
}

static int advanceAndSaveNextLogIndex() {
    Preferences logPrefs;
    logPrefs.begin(LOG_NVS_NAMESPACE, false);
    int prevIdx = logPrefs.getInt(LOG_NVS_KEY_IDX, 0);
    int nextIdx = (prevIdx >= 1 && prevIdx < 9999) ? (prevIdx + 1) : 1;
    logPrefs.putInt(LOG_NVS_KEY_IDX, nextIdx);
    logPrefs.end();
    return nextIdx;
}

// Must be called while holding s_fsMutex
static void createSessionFileUnlocked(esp_reset_reason_t reason) {
    if (!s_fsMounted || s_sessionFileCreated) return;
    s_currentIdx = advanceAndSaveNextLogIndex();
    s_currentName = makeLogName(s_currentIdx);
    s_currentFileSize = 0;

    String curPath = "/" + s_currentName;
    File f = LittleFS.open(curPath, FILE_WRITE);
    if (f) {
        char hdr[160];
        snprintf(hdr, sizeof(hdr),
                 "=== SESSION %s | Firmware v%d | Reset Reason: %s (%d) ===\n",
                 s_currentName.c_str(), FIRMWARE_VERSION, resetReasonToStr(reason), (int)reason);
        s_currentFileSize = f.print(hdr);
        f.close();
    }
    s_sessionFileCreated = true;
    pruneOldLogsUnlocked();
}

// Must be called while holding s_fsMutex
static void drainRingToFlashUnlocked() {
    if (!s_fsMounted || !s_ringBuf || !g_littleFsLogEnabled || !s_sessionFileCreated) return;

    static char chunk[1024];
    while (true) {
        size_t toWrite = 0;
        portENTER_CRITICAL(&s_ringMux);
        if (s_ringUsed > 0) {
            toWrite = (s_ringUsed < sizeof(chunk)) ? s_ringUsed : sizeof(chunk);
            size_t firstPart = s_ringSize - s_ringTail;
            if (toWrite <= firstPart) {
                memcpy(chunk, s_ringBuf + s_ringTail, toWrite);
                s_ringTail = (s_ringTail + toWrite) % s_ringSize;
            } else {
                memcpy(chunk, s_ringBuf + s_ringTail, firstPart);
                memcpy(chunk + firstPart, s_ringBuf, toWrite - firstPart);
                s_ringTail = toWrite - firstPart;
            }
            s_ringUsed -= toWrite;
        }
        portEXIT_CRITICAL(&s_ringMux);

        if (toWrite == 0) break;

        // Rollover to a new log_XXXX.txt if single session file exceeds 256 KB
        if (s_currentFileSize + toWrite > MAX_LOG_FILE_BYTES) {
            String prevName = s_currentName;
            s_currentIdx = advanceAndSaveNextLogIndex();
            s_currentName = makeLogName(s_currentIdx);
            s_currentFileSize = 0;

            String newPath = "/" + s_currentName;
            File rollFile = LittleFS.open(newPath, FILE_WRITE);
            if (rollFile) {
                char hdr[128];
                snprintf(hdr, sizeof(hdr), "=== SESSION CONTINUED %s (Rollover from %s) | Firmware v%d ===\n",
                         s_currentName.c_str(), prevName.c_str(), FIRMWARE_VERSION);
                s_currentFileSize += rollFile.print(hdr);
                rollFile.close();
            }
            pruneOldLogsUnlocked();
        }

        String curPath = "/" + s_currentName;
        File f = LittleFS.open(curPath, FILE_APPEND);
        if (f) {
            size_t written = f.write((const uint8_t*)chunk, toWrite);
            f.close();
            s_currentFileSize += written;
        }
    }
}

static void pushToBleLiveUnlocked(const char* data, size_t len) {
    if (!s_bleLiveBuf || s_bleLiveSize == 0 || len == 0 || len > s_bleLiveSize) return;
    if (s_bleLiveUsed + len > s_bleLiveSize) {
        size_t drop = (s_bleLiveUsed + len) - s_bleLiveSize;
        s_bleLiveTail = (s_bleLiveTail + drop) % s_bleLiveSize;
        s_bleLiveUsed -= drop;
    }
    size_t firstPart = s_bleLiveSize - s_bleLiveHead;
    if (len <= firstPart) {
        memcpy(s_bleLiveBuf + s_bleLiveHead, data, len);
        s_bleLiveHead = (s_bleLiveHead + len) % s_bleLiveSize;
    } else {
        memcpy(s_bleLiveBuf + s_bleLiveHead, data, firstPart);
        memcpy(s_bleLiveBuf, data + firstPart, len - firstPart);
        s_bleLiveHead = len - firstPart;
    }
    s_bleLiveUsed += len;
}

static void drainBleLiveStream() {
    if (!s_bleLiveEnabled || s_isStreamingFile) return;
    if (!isWebServiceModeActive() || getWebClientConnHandle() == BLE_HS_CONN_HANDLE_NONE) {
        portENTER_CRITICAL(&s_ringMux);
        s_bleLiveEnabled = false;
        s_bleLiveHead = 0;
        s_bleLiveTail = 0;
        s_bleLiveUsed = 0;
        portEXIT_CRITICAL(&s_ringMux);
        return;
    }

    // Pop complete '\n'-terminated batches (up to 460 bytes, >= max 414-byte LIVE line)
    // so sendWebBlePayload's mutex keeps every line atomic and never splices responses mid-line!
    static uint8_t outChunk[460];
    int sentBatches = 0;
    while (s_bleLiveEnabled && !s_isStreamingFile && sentBatches < 6) {
        size_t toSend = 0;
        portENTER_CRITICAL(&s_ringMux);
        if (s_bleLiveUsed > 0) {
            size_t maxInspect = (s_bleLiveUsed < sizeof(outChunk)) ? s_bleLiveUsed : sizeof(outChunk);
            size_t lastNewlineLen = 0;
            for (size_t k = 0; k < maxInspect; k++) {
                if (s_bleLiveBuf[(s_bleLiveTail + k) % s_bleLiveSize] == '\n') {
                    lastNewlineLen = k + 1;
                }
            }
            toSend = (lastNewlineLen > 0) ? lastNewlineLen : maxInspect;
            size_t firstPart = s_bleLiveSize - s_bleLiveTail;
            if (toSend <= firstPart) {
                memcpy(outChunk, s_bleLiveBuf + s_bleLiveTail, toSend);
                s_bleLiveTail = (s_bleLiveTail + toSend) % s_bleLiveSize;
            } else {
                memcpy(outChunk, s_bleLiveBuf + s_bleLiveTail, firstPart);
                memcpy(outChunk + firstPart, s_bleLiveBuf, toSend - firstPart);
                s_bleLiveTail = toSend - firstPart;
            }
            s_bleLiveUsed -= toSend;
        }
        portEXIT_CRITICAL(&s_ringMux);

        if (toSend == 0) break;

        if (!sendWebBlePayload(outChunk, toSend, 16)) {
            break;
        }
        sentBatches++;
    }
}

static void logFlushTask(void* pvParameters) {
    uint32_t lastFsFlushCheckMs = 0;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(50));

        if (s_bleLiveEnabled && !s_isStreamingFile) {
            drainBleLiveStream();
        }

        if (s_wallClockSynced) {
            struct timeval tv;
            gettimeofday(&tv, NULL);
            uint32_t curMs = (uint32_t)((tv.tv_sec % 86400) * 1000UL + (tv.tv_usec / 1000UL));
            saveNoInitClockSnapshot(curMs);
        }

        uint32_t now = millis();
        if (now - lastFsFlushCheckMs < 1000) continue;
        lastFsFlushCheckMs = now;

        if (!s_fsMounted || !s_fsMutex) continue;

        size_t pending = 0;
        portENTER_CRITICAL(&s_ringMux);
        pending = s_ringUsed;
        portEXIT_CRITICAL(&s_ringMux);

        if (pending == 0) continue;

        // Defer Flash write while mouse/keyboard is actively moving (unless RAM ring is >75% full)
        uint32_t idleMs = now - g_lastUserActivityMs;
        if (idleMs < 300 && pending < (s_ringSize * 3 / 4)) {
            continue;
        }

        if (xSemaphoreTake(s_fsMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            drainRingToFlashUnlocked();
            xSemaphoreGive(s_fsMutex);
        }
    }
}

void log_manager_append_chunk(const char* data, size_t len, bool isFirst, bool isLast) {
    if (!data && !isLast) return;

    portENTER_CRITICAL(&s_ringMux);
    size_t fsNeeded = len + (isLast ? 1 : 0);
    if (g_littleFsLogEnabled && s_ringBuf && fsNeeded > 0 && fsNeeded <= s_ringSize) {
        // Drop oldest unread bytes in ring buffer only if overflow occurs
        if (s_ringUsed + fsNeeded > s_ringSize) {
            size_t drop = (s_ringUsed + fsNeeded) - s_ringSize;
            s_ringTail = (s_ringTail + drop) % s_ringSize;
            s_ringUsed -= drop;
        }
        if (len > 0) {
            size_t firstPart = s_ringSize - s_ringHead;
            if (len <= firstPart) {
                memcpy(s_ringBuf + s_ringHead, data, len);
                s_ringHead = (s_ringHead + len) % s_ringSize;
            } else {
                memcpy(s_ringBuf + s_ringHead, data, firstPart);
                memcpy(s_ringBuf, data + firstPart, len - firstPart);
                s_ringHead = len - firstPart;
            }
        }
        if (isLast) {
            s_ringBuf[s_ringHead] = '\n';
            s_ringHead = (s_ringHead + 1) % s_ringSize;
        }
        s_ringUsed += fsNeeded;
    }

    size_t bleNeeded = (isFirst ? 5 : 0) + len + (isLast ? 1 : 0);
    if (s_bleLiveEnabled && s_bleLiveBuf && bleNeeded > 0 && bleNeeded <= s_bleLiveSize) {
        if (isFirst) pushToBleLiveUnlocked("LIVE ", 5);
        if (len > 0) pushToBleLiveUnlocked(data, len);
        if (isLast) pushToBleLiveUnlocked("\n", 1);
    }
    portEXIT_CRITICAL(&s_ringMux);
}

void log_manager_append_line(const char* line) {
    if (!line) return;
    size_t len = strlen(line);
    if (len == 0) return;
    log_manager_append_chunk(line, len, true, true);
}

void log_manager_sync_time_ms(uint32_t msOfDay) {
    msOfDay %= 86400000UL;
    struct timeval tv;
    tv.tv_sec  = BASE_DAY_EPOCH + (time_t)(msOfDay / 1000UL);
    tv.tv_usec = (suseconds_t)((msOfDay % 1000UL) * 1000UL);
    settimeofday(&tv, NULL);
    s_rtcSyncMagic = RTC_SYNC_MAGIC;
    saveNoInitClockSnapshot(msOfDay);
    s_wallClockSynced = true;
}

bool log_manager_is_time_synced() {
    return s_wallClockSynced;
}

void log_manager_format_timestamp(char* outBuf, size_t outSize) {
    if (s_wallClockSynced) {
        struct timeval tv;
        gettimeofday(&tv, NULL);
        uint32_t secOfDay = (uint32_t)(tv.tv_sec % 86400);
        unsigned long hh = secOfDay / 3600;
        unsigned long mm = (secOfDay % 3600) / 60;
        unsigned long ss = secOfDay % 60;
        unsigned long ms = (unsigned long)(tv.tv_usec / 1000);
        snprintf(outBuf, outSize, "%02lu:%02lu:%02lu.%03lu ", hh, mm, ss, ms);
    } else {
        unsigned long ms = millis();
        snprintf(outBuf, outSize, "%02lu:%02lu:%02lu.%03lu ",
                 (ms / 3600000) % 24, (ms / 60000) % 60, (ms / 1000) % 60, ms % 1000);
    }
}

void log_manager_set_ble_live(bool enable) {
    if (!enable) {
        portENTER_CRITICAL(&s_ringMux);
        s_bleLiveEnabled = false;
        s_bleLiveHead = 0;
        s_bleLiveTail = 0;
        s_bleLiveUsed = 0;
        portEXIT_CRITICAL(&s_ringMux);
        return;
    }

    // Flush RAM ring to active session file and preload the recent ~2 KB tail BEFORE enabling s_bleLiveEnabled
    log_manager_flush_sync();

    portENTER_CRITICAL(&s_ringMux);
    s_bleLiveEnabled = false;
    s_bleLiveHead = 0;
    s_bleLiveTail = 0;
    s_bleLiveUsed = 0;
    portEXIT_CRITICAL(&s_ringMux);

    if (s_fsMounted && s_sessionFileCreated && s_currentName.length() > 0 && s_fsMutex && xSemaphoreTake(s_fsMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
        File f = LittleFS.open("/" + s_currentName, FILE_READ);
        if (f) {
            size_t sz = f.size();
            const size_t maxTail = 2048;
            bool skipPartial = false;
            if (sz > maxTail) {
                f.seek(sz - maxTail);
                skipPartial = true;
            }
            String tailText = f.readString();
            f.close();

            int pos = 0;
            if (skipPartial) {
                int nl = tailText.indexOf('\n');
                pos = (nl >= 0) ? (nl + 1) : tailText.length();
            }
            while (pos < (int)tailText.length()) {
                int nl = tailText.indexOf('\n', pos);
                String ln = (nl >= 0) ? tailText.substring(pos, nl) : tailText.substring(pos);
                pos = (nl >= 0) ? (nl + 1) : tailText.length();
                ln.replace("\r", "");
                if (ln.length() > 0) {
                    portENTER_CRITICAL(&s_ringMux);
                    pushToBleLiveUnlocked("LIVE ", 5);
                    pushToBleLiveUnlocked(ln.c_str(), ln.length());
                    pushToBleLiveUnlocked("\n", 1);
                    portEXIT_CRITICAL(&s_ringMux);
                }
            }
        }
        xSemaphoreGive(s_fsMutex);
    }

    portENTER_CRITICAL(&s_ringMux);
    s_bleLiveEnabled = true;
    portEXIT_CRITICAL(&s_ringMux);
}

bool log_manager_is_ble_live() {
    return s_bleLiveEnabled;
}

size_t log_manager_ble_live_free_bytes() {
    portENTER_CRITICAL(&s_ringMux);
    size_t freeBytes = (s_bleLiveBuf && s_bleLiveSize > s_bleLiveUsed) ? (s_bleLiveSize - s_bleLiveUsed) : 0;
    portEXIT_CRITICAL(&s_ringMux);
    return freeBytes;
}

void log_manager_send_uart_tail() {
    log_manager_flush_sync();
    if (!s_fsMounted || !s_sessionFileCreated || s_currentName.length() == 0 || !s_fsMutex) return;
    if (xSemaphoreTake(s_fsMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
        File f = LittleFS.open("/" + s_currentName, FILE_READ);
        if (f) {
            size_t sz = f.size();
            const size_t maxTail = 2048;
            bool skipPartial = false;
            if (sz > maxTail) {
                f.seek(sz - maxTail);
                skipPartial = true;
            }
            String tailText = f.readString();
            f.close();

            int pos = 0;
            if (skipPartial) {
                int nl = tailText.indexOf('\n');
                pos = (nl >= 0) ? (nl + 1) : tailText.length();
            }
            while (pos < (int)tailText.length()) {
                int nl = tailText.indexOf('\n', pos);
                String ln = (nl >= 0) ? tailText.substring(pos, nl) : tailText.substring(pos);
                pos = (nl >= 0) ? (nl + 1) : tailText.length();
                ln.replace("\r", "");
                if (ln.length() > 0) {
                    Serial.print("LIVE ");
                    Serial.println(ln);
                }
            }
        }
        xSemaphoreGive(s_fsMutex);
    }
}

void log_manager_init() {
    esp_reset_reason_t reason = esp_reset_reason();
    uint32_t snapMs = 0;
    if ((reason == ESP_RST_SW || reason == ESP_RST_DEEPSLEEP) && s_rtcSyncMagic == RTC_SYNC_MAGIC) {
        s_wallClockSynced = true;
    } else if (tryRestoreNoInitClockSnapshot(snapMs)) {
        // Survived brief EN/RTS pulse (e.g. VS Code Serial Monitor restart) while 3.3V stayed powered
        log_manager_sync_time_ms((snapMs + (uint32_t)millis()) % 86400000UL);
    } else {
        s_rtcSyncMagic = 0;
        memset(&s_noinitClock, 0, sizeof(s_noinitClock));
        s_wallClockSynced = false;
    }

    // 1. Allocate PSRAM ring buffers first so early boot logs are captured immediately
    s_ringBuf = (char*)heap_caps_malloc(RING_BUFFER_PSRAM_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_ringBuf) {
        s_ringSize = RING_BUFFER_PSRAM_SIZE;
    } else {
        s_ringBuf = (char*)malloc(RING_BUFFER_DRAM_SIZE);
        s_ringSize = s_ringBuf ? RING_BUFFER_DRAM_SIZE : 0;
    }

    s_bleLiveBuf = (char*)heap_caps_malloc(BLE_LIVE_PSRAM_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_bleLiveBuf) {
        s_bleLiveSize = BLE_LIVE_PSRAM_SIZE;
    } else {
        s_bleLiveBuf = (char*)malloc(BLE_LIVE_DRAM_SIZE);
        s_bleLiveSize = s_bleLiveBuf ? BLE_LIVE_DRAM_SIZE : 0;
    }

    s_fsMutex = xSemaphoreCreateMutex();

    // Load persisted LittleFS logging toggle before deciding whether to create a new session log file
    Preferences cfgPrefs;
    cfgPrefs.begin(NVS_NAMESPACE, true);
    g_littleFsLogEnabled = cfgPrefs.getBool(NVS_KEY_LOG_FS, true);
    cfgPrefs.end();

    // 2. Mount LittleFS on default "spiffs" partition (try without format first to protect /config.json)
    bool formattedNow = false;
    bool mounted = LittleFS.begin(false);
    if (!mounted) {
        Serial.println("[LOGGER WARNING] LittleFS mount failed! Formatting partition (first boot or corrupted FS)...");
        mounted = LittleFS.begin(true);
        formattedNow = mounted;
    }
    if (mounted) {
        s_fsMounted = true;
        recoverPendingConfigFileOnBoot();
        if (g_littleFsLogEnabled) {
            createSessionFileUnlocked(reason);
            drainRingToFlashUnlocked();
        } else {
            Preferences logPrefs;
            logPrefs.begin(LOG_NVS_NAMESPACE, true);
            int prevIdx = logPrefs.getInt(LOG_NVS_KEY_IDX, 1);
            logPrefs.end();
            s_currentIdx = (prevIdx >= 1 && prevIdx <= 9999) ? prevIdx : 1;
            s_currentName = "";
            s_sessionFileCreated = false;
        }

        // Low-priority background flusher on Core 1 (Priority 1 vs KVM Engine Priority 10, 8KB stack for LittleFS VFS)
        xTaskCreatePinnedToCore(logFlushTask, "log_flush", 8192, NULL, 1, NULL, 1);

        if (formattedNow) {
            logPrint("[LOGGER WARNING] ⚠️ LittleFS partition was FORMATTED on boot!");
        }
        logPrint("[LOGGER] LittleFS mounted (%u/%u KB used). Flash Logging: %s | Session: %s (Reset: %s)",
                 (unsigned)(LittleFS.usedBytes() / 1024),
                 (unsigned)(LittleFS.totalBytes() / 1024),
                 g_littleFsLogEnabled ? "ON" : "OFF",
                 s_sessionFileCreated ? s_currentName.c_str() : "NONE",
                 resetReasonToStr(reason));
    } else {
        Serial.println("[LOGGER ERROR] Failed to mount LittleFS partition!");
    }
}

bool log_manager_is_fs_mounted() {
    return s_fsMounted;
}

void log_manager_set_flash_enabled(bool enable) {
    g_littleFsLogEnabled = enable;
    if (!enable) {
        portENTER_CRITICAL(&s_ringMux);
        s_ringHead = 0;
        s_ringTail = 0;
        s_ringUsed = 0;
        portEXIT_CRITICAL(&s_ringMux);
        return;
    }
    if (s_fsMounted && !s_sessionFileCreated && s_fsMutex && xSemaphoreTake(s_fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
        createSessionFileUnlocked(esp_reset_reason());
        xSemaphoreGive(s_fsMutex);
    }
}

void log_manager_flush_sync() {
    if (!s_fsMounted || !s_fsMutex) return;
    if (xSemaphoreTake(s_fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
        drainRingToFlashUnlocked();
        xSemaphoreGive(s_fsMutex);
    }
}

bool log_manager_lock_flash(uint32_t timeoutMs) {
    if (!s_fsMutex) return false;
    return (xSemaphoreTake(s_fsMutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE);
}

void log_manager_unlock_flash() {
    if (s_fsMutex) {
        xSemaphoreGive(s_fsMutex);
    }
}

String log_manager_get_current_name() {
    return s_currentName;
}

std::vector<LogFileEntry> log_manager_list_files(size_t* outTotalBytes, size_t* outUsedBytes) {
    log_manager_flush_sync();
    std::vector<LogFileEntry> res;
    if (!s_fsMounted || !s_fsMutex) return res;
    if (xSemaphoreTake(s_fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
        res = collectLogFilesUnlocked(outTotalBytes, outUsedBytes);
        xSemaphoreGive(s_fsMutex);
    }
    return res;
}

static bool sendDirectLine(const char* data, size_t len, bool isBleSource) {
    if (isBleSource) {
        return sendWebBlePayload((const uint8_t*)data, len, 14);
    } else {
        Serial.write((const uint8_t*)data, len);
        return true;
    }
}

void log_manager_stream_web_file(const String& requestedName, bool isBleSource) {
    log_manager_flush_sync();

    String clean = requestedName;
    clean.trim();
    if (clean.startsWith("/")) clean = clean.substring(1);

    if (parseLogIndex(clean) < 0 || !s_fsMounted || !s_fsMutex) {
        String err = "LOG_ERROR Invalid log filename\n";
        sendDirectLine(err.c_str(), err.length(), isBleSource);
        return;
    }

    if (xSemaphoreTake(s_fsMutex, pdMS_TO_TICKS(2000)) != pdTRUE) {
        String err = "LOG_ERROR Filesystem busy\n";
        sendDirectLine(err.c_str(), err.length(), isBleSource);
        return;
    }

    String fullPath = "/" + clean;
    if (!LittleFS.exists(fullPath)) {
        xSemaphoreGive(s_fsMutex);
        String err = "LOG_ERROR File not found: " + clean + "\n";
        sendDirectLine(err.c_str(), err.length(), isBleSource);
        return;
    }

    File f = LittleFS.open(fullPath, FILE_READ);
    if (!f) {
        xSemaphoreGive(s_fsMutex);
        String err = "LOG_ERROR Cannot open file\n";
        sendDirectLine(err.c_str(), err.length(), isBleSource);
        return;
    }

    size_t totalSize = f.size();
    s_isStreamingFile = true;

    // Fit each Base64 LOG_DATA line cleanly inside a single GATT notification PDU for the active Web client's MTU
    size_t rawChunkSize = 384;
    if (isBleSource) {
        uint16_t webConn = getWebClientConnHandle();
        uint16_t peerMtu = (pServer && webConn != BLE_HS_CONN_HANDLE_NONE) ? pServer->getPeerMTU(webConn) : 247;
        size_t maxGattPayload = (peerMtu > 23) ? min((size_t)(peerMtu - 3), (size_t)240) : 20;
        // "LOG_DATA " (9) + base64 (4 * ceil(raw/3)) + "\n" (1) <= maxGattPayload
        if (maxGattPayload >= 26) {
            size_t maxB64Quad = (maxGattPayload - 10) / 4;
            rawChunkSize = min((size_t)168, maxB64Quad * 3);
        } else {
            rawChunkSize = 12;
        }
    }

    char hdr[80];
    int hdrLen = snprintf(hdr, sizeof(hdr), "LOG_BEGIN %s %u\n", clean.c_str(), (unsigned)totalSize);
    bool streamOk = sendDirectLine(hdr, hdrLen, isBleSource);

    // Read LittleFS in 4 KB blocks to minimize SPI Flash cache stalls while BLE radio is active on Core 0
    static uint8_t fsBlockBuf[4096];
    static unsigned char b64Buf[520];
    static char lineBuf[540];
    uint32_t chunkCount = 0;

    while (streamOk && f.available()) {
        size_t blockBytes = f.read(fsBlockBuf, sizeof(fsBlockBuf));
        if (blockBytes == 0) break;

        for (size_t offset = 0; offset < blockBytes; offset += rawChunkSize) {
            if (isBleSource && getWebClientConnHandle() == BLE_HS_CONN_HANDLE_NONE) {
                streamOk = false;
                break;
            }

            size_t n = min(rawChunkSize, blockBytes - offset);
            size_t olen = 0;
            if (mbedtls_base64_encode(b64Buf, sizeof(b64Buf) - 1, &olen, fsBlockBuf + offset, n) == 0 && olen > 0) {
                b64Buf[olen] = '\0';
                int lineLen = snprintf(lineBuf, sizeof(lineBuf), "LOG_DATA %s\n", (const char*)b64Buf);
                if (!sendDirectLine(lineBuf, lineLen, isBleSource)) {
                    streamOk = false;
                    break;
                }
            }

            chunkCount++;
            if (!isBleSource && (chunkCount % 6 == 0)) {
                lastConfigActivityTime = millis();
                vTaskDelay(1); // Keep watchdog & KVM tasks responsive during large UART bursts
            }
        }
    }

    f.close();
    xSemaphoreGive(s_fsMutex);

    if (streamOk) {
        char ftr[64];
        int ftrLen = snprintf(ftr, sizeof(ftr), "LOG_END %s\n", clean.c_str());
        sendDirectLine(ftr, ftrLen, isBleSource);
    } else if (isBleSource) {
        logPrint("[LOGGER] BLE log transfer '%s' aborted (sent %u chunks)", clean.c_str(), (unsigned)chunkCount);
    }
    s_isStreamingFile = false;
}

void log_manager_print_uart_list() {
    size_t totalB = 0, usedB = 0;
    std::vector<LogFileEntry> files = log_manager_list_files(&totalB, &usedB);

    Serial.printf("\n=== ESP32 SESSION LOGS (%d file%s | %u / %u KB used) ===\n",
                  (int)files.size(), files.size() == 1 ? "" : "s",
                  (unsigned)(usedB / 1024), (unsigned)(totalB / 1024));
    for (size_t i = 0; i < files.size(); i++) {
        const char* tag = (i == 0 && files[i].name.equals(s_currentName)) ? " [ACTIVE]" :
                          (i == 1 ? " [PREV]" : "");
        Serial.printf("  %-14s  %7u bytes%s\n",
                      files[i].name.c_str(), (unsigned)files[i].size, tag);
    }
    Serial.println("Commands: LOG PREV | LOG <number/name> | CLEAR_LOGS");
    Serial.println("==========================================================\n");
}

void log_manager_dump_uart_file(const String& selector) {
    size_t totalB = 0, usedB = 0;
    std::vector<LogFileEntry> files = log_manager_list_files(&totalB, &usedB);
    if (files.empty()) {
        Serial.println("[LOGGER] No log files found.");
        return;
    }

    String sel = selector;
    sel.trim();
    String targetName = "";

    if (sel.length() == 0 || sel.equalsIgnoreCase("CUR") || sel.equalsIgnoreCase("CURRENT") || sel.equalsIgnoreCase("ACTIVE")) {
        targetName = files[0].name;
    } else if (sel.equalsIgnoreCase("PREV") || sel.equalsIgnoreCase("LAST")) {
        targetName = (files.size() >= 2) ? files[1].name : files[0].name;
    } else {
        bool allDigits = true;
        for (size_t i = 0; i < sel.length(); i++) {
            if (!isDigit(sel[i])) { allDigits = false; break; }
        }
        if (allDigits) {
            targetName = makeLogName(sel.toInt());
        } else {
            String clean = sel;
            if (clean.startsWith("/")) clean = clean.substring(1);
            if (!clean.endsWith(".txt")) clean += ".txt";
            if (!clean.startsWith("log_")) clean = "log_" + clean;
            targetName = clean;
        }
    }

    if (xSemaphoreTake(s_fsMutex, pdMS_TO_TICKS(2000)) != pdTRUE) {
        Serial.println("[LOGGER ERROR] Filesystem busy.");
        return;
    }

    String fullPath = "/" + targetName;
    if (!LittleFS.exists(fullPath)) {
        xSemaphoreGive(s_fsMutex);
        Serial.printf("[LOGGER] File '%s' not found. Type LOGS to list available files.\n", targetName.c_str());
        return;
    }

    File f = LittleFS.open(fullPath, FILE_READ);
    if (!f) {
        xSemaphoreGive(s_fsMutex);
        Serial.printf("[LOGGER ERROR] Failed to open '%s'.\n", targetName.c_str());
        return;
    }

    Serial.printf("\n=== BEGIN %s (%u bytes) ===\n", targetName.c_str(), (unsigned)f.size());
    uint8_t buf[512];
    uint32_t chunks = 0;
    while (f.available()) {
        size_t n = f.read(buf, sizeof(buf));
        if (n == 0) break;
        Serial.write(buf, n);
        if (++chunks % 8 == 0) vTaskDelay(1);
    }
    f.close();
    xSemaphoreGive(s_fsMutex);
    Serial.printf("\n=== END %s ===\n\n", targetName.c_str());
}

bool log_manager_delete_file(const String& filename) {
    log_manager_flush_sync();
    String clean = filename;
    clean.trim();
    if (clean.startsWith("/")) clean = clean.substring(1);
    if (parseLogIndex(clean) < 0 || !s_fsMounted || !s_fsMutex) return false;

    bool ok = false;
    if (xSemaphoreTake(s_fsMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
        String fullPath = "/" + clean;
        if (LittleFS.exists(fullPath)) {
            ok = LittleFS.remove(fullPath);
        }
        if (ok && clean.equals(s_currentName)) {
            // Recreate active session file with clean header so ongoing logging continues seamlessly
            File f = LittleFS.open(fullPath, FILE_WRITE);
            if (f) {
                char hdr[96];
                snprintf(hdr, sizeof(hdr), "=== SESSION %s (Reset) | Firmware v%d ===\n",
                         s_currentName.c_str(), FIRMWARE_VERSION);
                s_currentFileSize = f.print(hdr);
                f.close();
            } else {
                s_currentFileSize = 0;
            }
        }
        xSemaphoreGive(s_fsMutex);
    }
    return ok;
}

int log_manager_clear_all() {
    if (!s_fsMounted || !s_fsMutex) return 0;

    // Discard any unflushed RAM bytes prior to clear
    portENTER_CRITICAL(&s_ringMux);
    s_ringHead = 0;
    s_ringTail = 0;
    s_ringUsed = 0;
    portEXIT_CRITICAL(&s_ringMux);

    int deletedCount = 0;
    if (xSemaphoreTake(s_fsMutex, pdMS_TO_TICKS(2000)) == pdTRUE) {
        size_t totalB = 0, usedB = 0;
        std::vector<LogFileEntry> files = collectLogFilesUnlocked(&totalB, &usedB);
        for (const auto& entry : files) {
            if (LittleFS.remove("/" + entry.name)) {
                deletedCount++;
            }
        }

        // Reset index counter to 1 for fresh log_0001.txt
        Preferences logPrefs;
        logPrefs.begin(LOG_NVS_NAMESPACE, false);
        logPrefs.putInt(LOG_NVS_KEY_IDX, 1);
        logPrefs.end();

        s_currentIdx = 1;
        s_currentName = makeLogName(1);
        s_currentFileSize = 0;

        File f = LittleFS.open("/" + s_currentName, FILE_WRITE);
        if (f) {
            char hdr[96];
            snprintf(hdr, sizeof(hdr), "=== SESSION %s (Logs Cleared) | Firmware v%d ===\n",
                     s_currentName.c_str(), FIRMWARE_VERSION);
            s_currentFileSize = f.print(hdr);
            f.close();
        }
        xSemaphoreGive(s_fsMutex);
    }
    return deletedCount;
}

bool log_manager_factory_reset_storage() {
    g_littleFsLogEnabled = false;
    s_bleLiveEnabled = false;

    portENTER_CRITICAL(&s_ringMux);
    s_ringHead = 0;
    s_ringTail = 0;
    s_ringUsed = 0;
    s_bleLiveHead = 0;
    s_bleLiveTail = 0;
    s_bleLiveUsed = 0;
    portEXIT_CRITICAL(&s_ringMux);

    bool locked = (s_fsMutex && xSemaphoreTake(s_fsMutex, pdMS_TO_TICKS(3000)) == pdTRUE);
    if (s_fsMounted) {
        LittleFS.end();
        s_fsMounted = false;
    }
    s_sessionFileCreated = false;
    s_currentIdx = 0;
    s_currentName = "";
    s_currentFileSize = 0;

    bool formatted = LittleFS.format();

    Preferences logPrefs;
    if (logPrefs.begin(LOG_NVS_NAMESPACE, false)) {
        logPrefs.clear();
        logPrefs.end();
    }

    if (locked) {
        xSemaphoreGive(s_fsMutex);
    }
    return formatted;
}
