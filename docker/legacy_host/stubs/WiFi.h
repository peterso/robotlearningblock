#pragma once
#include "Arduino.h"
#define WL_CONNECTED 3
#define WIFI_STA 1
struct WiFiStub {
  int status() { return WL_CONNECTED; }
  void begin(const char*, const char*) {}
  void mode(int) {}
  String macAddress() { return "02:00:00:00:00:01"; }
  String localIP() { return "127.0.0.1"; }
};
extern WiFiStub WiFi;
