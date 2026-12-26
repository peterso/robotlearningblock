// The parts of M5StickCPlus2.h that the Plus2 sketch uses.
#pragma once
#include "M5StickCPlus.h"
struct Button2Stub {
  bool* state;
  bool before = false, pressed = false;
  void update() { pressed = *state && !before; before = *state; }
  bool wasPressed() { return pressed; }
  bool isPressed() { return *state; }
};
struct Power2Stub {
  int getBatteryVoltage() { return 4000; }
  int getBatteryCurrent() { return 0; }
  int getBatteryLevel() { return 100; }
  bool isCharging() { return false; }
};
struct Imu2Stub {
  struct Axes { float x, y, z; };
  struct Data { Axes accel{0, 0, 1}, gyro{0, 0, 0}; };
  int update() { return 1; }
  Data getImuData() { return {}; }
};
struct StickCP2Stub {
  LcdStub Display; Button2Stub BtnA{&sim::btn_a}; Button2Stub BtnB{&sim::btn_b}; Power2Stub Power; Imu2Stub Imu;
  void begin(int) {}
  void update() { BtnA.update(); BtnB.update(); }
};
extern StickCP2Stub StickCP2;
