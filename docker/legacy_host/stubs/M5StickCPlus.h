#pragma once
#include "Arduino.h"
enum { WHITE, BLACK, GREEN, RED, YELLOW, BLUE };
struct LcdStub {
  template <typename... A> void printf(const char*, const A&...) {}
  template <typename... A> void drawCircle(A...) {}
  template <typename... A> void fillCircle(A...) {}
  template <typename... A> void fillRect(A...) {}
  template <typename... A> void fillTriangle(A...) {}
  template <typename... A> void setTextColor(A...) {}
  void fillScreen(int) {}
  void print(const char*) {}
  void setCursor(int, int) {}
  void setRotation(int) {}
  void setTextSize(int) {}
};
struct ButtonStub {
  bool* state;
  uint8_t read() { return *state; }
  uint8_t isPressed() { return *state; }
};
struct AxpStub {
  float GetBatVoltage() { return 4.0F; }
  float GetBatCurrent() { return 0.0F; }
  float GetVBusVoltage() { return 5.0F; }
  float GetTempInAXP192() { return 30.0F; }
};
struct ImuStub {
  void Init() {}
  void getGyroData(float*, float*, float*) {}
  void getAccelData(float* x, float* y, float* z) { *x = 0; *y = 0; *z = 1; }
  void getAhrsData(float*, float*, float*) {}
  void getTempData(float*) {}
};
struct M5Stub {
  LcdStub Lcd; ButtonStub BtnA{&sim::btn_a}; ButtonStub BtnB{&sim::btn_b}; AxpStub Axp; ImuStub Imu;
  void begin(bool, bool, bool) {}
  int config() { return 0; }   // used by the Plus2 sketch
};
extern M5Stub M5;
