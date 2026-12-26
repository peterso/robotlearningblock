// I2C stand-in: a PbHub at 0x61. Registers are channel base (0x40..0x80, 0xA0) + operation.
#pragma once
#include "Arduino.h"
struct WireStub {
  void begin() {}
  void beginTransmission(int addr) { addr_ = addr; tx_.clear(); }
  void write(int v) { tx_.push_back(static_cast<uint8_t>(v)); }
  void endTransmission();
  void requestFrom(int addr, int n);
  int available() { return static_cast<int>(rx_.size()); }
  int read() { if (rx_.empty()) return -1; int v = rx_.front(); rx_.erase(rx_.begin()); return v; }
  int addr_ = 0; std::vector<uint8_t> tx_, rx_;
};
extern WireStub Wire;
