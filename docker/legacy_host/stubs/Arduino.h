// Small Arduino/M5StickC Plus stand-in with a virtual clock, just large enough to
// compile the legacy sketch (arduino/iot-task-board-m5stickcplus) unmodified on a PC.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

typedef uint8_t byte;
#define IRAM_ATTR
#define HIGH 1
#define LOW 0
#define OUTPUT 1

// ---- virtual clock: time advances only through delay() and simulated bus traffic ----
namespace sim {
extern unsigned long long now_us;
extern bool timer_enabled;
extern void (*timer_isr)();
extern unsigned long timer_period_us;
void advance_us(unsigned long us);
extern bool btn_a, btn_b;
extern int channel_a[6], channel_b[6], analog[6];
extern std::vector<std::string> serial_lines;
extern std::vector<std::string> mqtt;
}
inline unsigned long millis() { return static_cast<unsigned long>(sim::now_us / 1000ULL); }
inline void delay(unsigned long ms) { sim::advance_us(ms * 1000UL); }

// ---- String ----
class String {
 public:
  String(const char* s = "") : s_(s ? s : "") {}
  String(const std::string& s) : s_(s) {}
  const char* c_str() const { return s_.c_str(); }
  unsigned int length() const { return static_cast<unsigned int>(s_.size()); }
  bool reserve(unsigned int n) { s_.reserve(n); return true; }
  bool concat(const char* s) { s_ += s; return true; }
  bool concat(char c) { s_ += c; return true; }
  bool startsWith(const String& p) const { return s_.compare(0, p.s_.size(), p.s_) == 0; }
  String& operator=(const char* s) { s_ = s ? s : ""; return *this; }
  char operator[](unsigned int i) const { return s_[i]; }
  std::string s_;
};
inline String operator+(const String& a, const String& b) { return String(a.s_ + b.s_); }
inline String operator+(const String& a, const char* b) { return String(a.s_ + b); }
inline String operator+(const char* a, const String& b) { return String(a + b.s_); }
inline String operator+(const String& a, int b) { return String(a.s_ + std::to_string(b)); }

template <typename T> inline T sim_arg(T v) { return v; }
inline const char* sim_arg(const String& s) { return s.c_str(); }

struct SerialStub {
  void begin(long) {}
  template <typename... A> void printf(const char* f, const A&... a) {
    char b[1024];
    std::snprintf(b, sizeof(b), f, sim_arg(a)...);
    sim::serial_lines.push_back(b);
  }
  void print(const String& s) { sim::serial_lines.push_back(s.s_); }
  void print(int v) { sim::serial_lines.push_back(std::to_string(v)); }
  void println() { print(""); }
  template <typename T> void println(const T& v) { print(v); }
};
extern SerialStub Serial;

// ---- ESP32 timer ----
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL_ISR(m) (void)(m)
#define portEXIT_CRITICAL_ISR(m) (void)(m)
struct hw_timer_t { unsigned divider; };
inline hw_timer_t* timerBegin(int, unsigned div, bool) { static hw_timer_t t; t.divider = div; return &t; }
inline void timerAttachInterrupt(hw_timer_t*, void (*f)(), bool) { sim::timer_isr = f; }
inline void timerAlarmWrite(hw_timer_t* t, unsigned long ticks, bool) { sim::timer_period_us = ticks * t->divider / 80; }
inline void timerAlarmEnable(hw_timer_t*) { sim::timer_enabled = true; }
inline void timerAlarmDisable(hw_timer_t*) { sim::timer_enabled = false; }

// ---- misc ----
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
long random(long lo, long hi);
inline long map(long x, long a, long b, long c, long d) { return (x - a) * (d - c) / (b - a) + c; }
using std::abs;
using std::round;
