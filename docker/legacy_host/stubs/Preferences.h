#pragma once
#include "Arduino.h"
struct Preferences {
  std::map<std::string, unsigned> v;
  void begin(const char*, bool) {}
  void end() {}
  void clear() { v.clear(); }
  void remove(const char* k) { v.erase(k); }
  unsigned getUInt(const char* k, unsigned d) { return v.count(k) ? v[k] : d; }
  void putUInt(const char* k, unsigned x) { v[k] = x; }
};
