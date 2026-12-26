#pragma once
#include "WiFi.h"
struct WiFiManager { bool autoConnect(const char*, const char*) { return true; } void resetSettings() {} };
