#pragma once

#include "kvm_types.h"

void initBleServer();
void checkAndLogPhyStatus(uint16_t connHandle, const char* deviceLabel);
void activateWebServiceMode();
void deactivateWebServiceMode(bool notifyClient = true);
bool isWebServiceModeActive();
bool isActiveWebClientConn(uint16_t connHandle);
uint16_t getWebClientConnHandle();
bool sendWebBlePayload(const uint8_t* data, size_t len, uint32_t interChunkDelayMs = 20, uint16_t overrideConnHandle = BLE_HS_CONN_HANDLE_NONE);
void checkWebServiceTimeout();
bool isMacInActiveLayout(const String& mac);
void printBondedDevices();
void ejectUsbBoundBleClient();
void refreshBleDeviceName();
String getActiveAdvExcludedMac();
String getActiveWhitelistSummary();
