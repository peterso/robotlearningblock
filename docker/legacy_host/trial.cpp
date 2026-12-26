// Simulated trials on the legacy TBv2023 sketches. The sketch is included unmodified.
#ifdef PLUS2
#include "M5StickCPlus2.h"
#else
#include "M5StickCPlus.h"
#endif
#include "HTTPUpdate.h"
#include "Wire.h"

namespace sim {
unsigned long long now_us = 0;
bool timer_enabled = false;
void (*timer_isr)() = nullptr;
unsigned long timer_period_us = 5;
bool btn_a = false, btn_b = false;
// channel_a/b: digital level on IO0/IO1, analog: 12-bit value on IO0
int channel_a[6], channel_b[6], analog[6];
std::vector<std::string> serial_lines, mqtt;
void advance_us(unsigned long us) {
  static unsigned long rest = 0;
  now_us += us;
  if (!timer_enabled || timer_isr == nullptr) { rest = 0; return; }
  rest += us;
  for (; rest >= timer_period_us; rest -= timer_period_us) timer_isr();
}
int channel_of(int reg) { return (reg & 0xF0) == 0xA0 ? 5 : ((reg >> 4) - 4); }
}
SerialStub Serial; M5Stub M5; WireStub Wire; WiFiStub WiFi; HTTPUpdateStub httpUpdate;
#ifdef PLUS2
StickCP2Stub StickCP2;
#endif
long random(long lo, long hi) { return lo + std::rand() % (hi - lo); }
void WireStub::endTransmission() { sim::advance_us(500); }
void WireStub::requestFrom(int, int n) {
  sim::advance_us(500);
  rx_.clear();
  const int reg = tx_.empty() ? 0 : tx_[0], c = sim::channel_of(reg);
  switch (reg & 0x0F) {
    case 4: rx_.push_back(static_cast<uint8_t>(sim::channel_a[c])); break;
    case 5: rx_.push_back(static_cast<uint8_t>(sim::channel_b[c])); break;
    case 6: rx_.push_back(sim::analog[c] & 0xFF); rx_.push_back(sim::analog[c] >> 8); break;
    default: break;
  }
  rx_.resize(n);
}

// Prototypes that the Arduino IDE generates by itself
void connectWiFi(); void reconnect(); void subscribeToCommand(); void home_screen();
void handleOtaUpdate(char* topic, byte* payload, unsigned int length);
#ifdef PLUS2
void turn_LED_on(); void turn_LED_off(); void blink_LED(); void update_inputs();
#endif
#include SKETCH
#ifdef PLUS2   // this sketch counts in milliseconds with millis(), from startTime
static const double UNIT = 1e3;
static double start_time() { return startTime / 1e3; }
#else
static const double UNIT = 1e6;
static double start_time() { return (sim::now_us - usecCount) / 1e6; }
#endif
#ifdef SHIPPED_2023   // tag vRobothon2023: these three intermediate times did not exist yet
static const int TS_fader_mid = -1, TS_angle_door = -1;
#define TS_cableWrapProbeStow TS_cableWrap
#define STATED_CABLE_WRAP -1
#else
#define STATED_CABLE_WRAP TS_cableWrap
#endif

enum { BLUE_CH = 0, POST1 = 1, POST2 = 2, PROBE = 3, DOOR = 4, FADER = 5 };
static void start_state() {   // TBv2023 start state; buttons and probe contacts are active low
  sim::channel_a[BLUE_CH] = 1; sim::channel_b[BLUE_CH] = 1;
  sim::channel_a[POST1] = 0; sim::channel_a[POST2] = 0;
  sim::channel_a[PROBE] = 1; sim::channel_b[PROBE] = 1;
  sim::analog[DOOR] = 4000; sim::analog[FADER] = 0;
}
static void run_for(double s) {
  const unsigned long long end = sim::now_us + static_cast<unsigned long long>(s * 1e6);
  while (sim::now_us < end) loop();
}
static void tap(int* pin) { *pin = 0; run_for(0.2); *pin = 1; }
static void press_start() { sim::btn_a = true; run_for(0.1); sim::btn_a = false; }
static void reset_board() {
  start_state(); run_for(0.1);
  sim::btn_b = true; run_for(0.1); sim::btn_b = false; run_for(0.1);
}
static double t0 = 0;
static double ref() { return sim::now_us / 1e6 - t0; }
static void wait_until(double s) { if (s > ref()) run_for(s - ref()); }

// Runs T1..T6 at the given fractions of the total time; prints reference and measured times.
static void complete_trial(double total, bool red_first) {
  const double f[8] = {0.10, 0.20, 0.30, 0.45, 0.55, 0.62, 0.90, 1.0};
  double r[9];
  reset_board();
  while (trialRunning == 0) { press_start(); }
  t0 = start_time();
  if (red_first) { wait_until(0.03 * total); tap(&sim::channel_b[BLUE_CH]);
    std::printf("RED_FIRST running=%d completed=%d\n", trialRunning, trialCompletedLatch); }
  wait_until(f[0] * total); r[0] = ref(); tap(&sim::channel_a[BLUE_CH]);
  wait_until(f[1] * total); r[1] = ref(); sim::analog[FADER] = FADERSP;
  wait_until(f[2] * total); r[2] = ref(); sim::analog[FADER] = faderGoal2;
  wait_until(f[3] * total); r[3] = ref(); sim::channel_b[PROBE] = 0;
  wait_until(f[4] * total); r[4] = ref(); sim::analog[DOOR] = 1500;
  wait_until(f[5] * total); r[5] = ref(); sim::channel_b[PROBE] = 1; sim::channel_a[PROBE] = 0;
  wait_until(f[5] * total + 0.05 * total); sim::channel_a[PROBE] = 1;
  r[8] = ref(); sim::channel_a[POST1] = 1; sim::channel_a[POST2] = 1;
  wait_until(f[6] * total); r[6] = ref(); sim::channel_b[PROBE] = 0;
  wait_until(f[7] * total); r[7] = ref(); tap(&sim::channel_b[BLUE_CH]);
  const double m[9] = {TS_button / UNIT, TS_fader_mid / UNIT, TS_fader / UNIT, TS_probeGoal / UNIT,
                       TS_angle_door / UNIT, TS_angle / UNIT, TS_cableWrapProbeStow / UNIT, trialTime / UNIT,
                       STATED_CABLE_WRAP / UNIT};
  const char* n[9] = {"T1_button", "T2_slider_mid", "T2_slider_goal", "T3_probe_plug",
                      "T4_door", "T4_circuit", "T5_wrap_and_stow", "T6_total",
                      "T5_cable_wrapped"};
  for (int i = 0; i < 9; i++) if (m[i] >= 0) std::printf("STEP %.0f %s ref=%.3f measured=%.3f\n", total, n[i], r[i], m[i]);
  std::printf("TRIAL %.0f points=%d completed=%d running=%d\n", total, ptsCollected, trialCompletedLatch, trialRunning);
}

int main() {
  std::srand(1);
  start_state();
  sim::btn_a = true;   // button A held at power-up: local mode, no Wi-Fi
  setup();
  sim::btn_a = false;
  run_for(0.2);
  complete_trial(57, false);
  complete_trial(20, false);
  complete_trial(30, true);

  // wrong start states
  reset_board(); sim::analog[DOOR] = 1500; press_start(); run_for(0.5);
  std::printf("WRONG_START door_open running=%d\n", trialRunning);
  reset_board(); sim::analog[FADER] = 800; press_start(); run_for(0.5);
  std::printf("WRONG_START slider_moved running=%d\n", trialRunning);

  // a missing step: the 10 minute limit must stop the clock
  reset_board(); press_start(); t0 = start_time();
  wait_until(5); tap(&sim::channel_a[BLUE_CH]);
  wait_until(620);
  std::printf("LIMIT running=%d completed=%d stopped_at=%.3f\n", trialRunning, trialCompletedLatch, trialTime / UNIT);

  // how far is the second slider goal from the first one?
  int solved = 0; const int n = 500;
  for (int i = 0; i < n; i++) {
    reset_board(); press_start(); run_for(0.1); tap(&sim::channel_a[BLUE_CH]);
    sim::analog[FADER] = FADERSP - FADERTOLERANCE + 1; run_for(1.0);
    solved += faderLatch;
    sim::btn_a = true; sim::channel_b[BLUE_CH] = 0; run_for(0.1); sim::btn_a = false; sim::channel_b[BLUE_CH] = 1;
  }
  std::printf("SLIDER_WITHOUT_MOVING solved=%d of=%d\n", solved, n);

  // the same telemetry function that the board uses on line, kept in memory
  publish_telemetry();
  std::printf("TELEMETRY %s\n", sim::mqtt.back().c_str());
  return 0;
}
