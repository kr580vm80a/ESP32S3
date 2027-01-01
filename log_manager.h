#pragma once

#include <Arduino.h>
#include <vector>

struct LogFileEntry {
    String name;      // e.g. "log_0015.txt"
    size_t size;      // File size in bytes
    int index;        // Numeric index 1..9999
    int ageRank;      // 0 = current active session, 1 = previous, etc.
};

// Initialize PSRAM ring buffer, mount LittleFS, open new log_XXXX.txt session, and start background flush task
void log_manager_init();

// Non-blocking (< 2 us) thread-safe append to RAM ring buffer (adds trailing '\n')
void log_manager_append_line(const char* line);
void log_manager_append_chunk(const char* data, size_t len, bool isFirst, bool isLast);

// Synchronously flush all pending RAM ring buffer data to LittleFS (safe to call before reboot or log download)
void log_manager_flush_sync();
bool log_manager_is_fs_mounted();
bool log_manager_lock_flash(uint32_t timeoutMs = 1000);
void log_manager_unlock_flash();
void log_manager_set_flash_enabled(bool enable);

// List all log files sorted newest-first (ageRank ascending)
std::vector<LogFileEntry> log_manager_list_files(size_t* outTotalBytes = nullptr, size_t* outUsedBytes = nullptr);

// Current session log filename (e.g. "log_0015.txt")
String log_manager_get_current_name();

// Stream a log file via UART (raw text) or Web Serial / Web BLE (framed Base64 chunks)
void log_manager_stream_web_file(const String& requestedName, bool isBleSource);
void log_manager_dump_uart_file(const String& selector);
void log_manager_print_uart_list();

// Delete a single log file, clear all log files, or format LittleFS + reset log NVS counter for Factory Reset
bool log_manager_delete_file(const String& filename);
int log_manager_clear_all();
bool log_manager_factory_reset_storage();

// Real-time wall clock (HH:MM:SS.mmm without date) & BLE Live Log stream controls
void log_manager_sync_time_ms(uint32_t msOfDay);
bool log_manager_is_time_synced();
void log_manager_format_timestamp(char* outBuf, size_t outSize);
void log_manager_set_ble_live(bool enable);
bool log_manager_is_ble_live();
size_t log_manager_ble_live_free_bytes();
void log_manager_send_uart_tail();
