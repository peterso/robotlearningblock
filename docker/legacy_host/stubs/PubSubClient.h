// MQTT stand-in: nothing leaves the process, messages are kept in memory.
#pragma once
#include "WiFiClient.h"
struct PubSubClient {
  explicit PubSubClient(WiFiClient&) {}
  bool connected() { return true; }
  bool connect(const char*) { return true; }
  int state() { return 0; }
  void loop() {}
  void subscribe(const char*) {}
  void publish(const char*, const char* p) { sim::mqtt.push_back(p); }
  void setServer(const char*, int) {}
  template <typename F> void setCallback(F) {}
  void setBufferSize(int) {}
};
