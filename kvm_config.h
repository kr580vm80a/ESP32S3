#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include "kvm_types.h"

void recoverPendingConfigFileOnBoot();
bool readConfigFileSummary(size_t& outSize, String& outStatus, String& outLayoutsJson, String& outClientsJson);
void loadConfiguration();
bool saveConfiguration(const String& jsonString, String& outError);
bool buildConfigJson(String& outJson, String& outError);
void saveKvmClientsToPreferences();
void saveMouseToNvsLayout(String mac, String name);
void saveKeyboardToNvsLayout(String mac, String name);
void syncOrphanBonds();
void executePendingSave();
void scheduleSaveConfig(const String& json);
void performFactoryReset();
