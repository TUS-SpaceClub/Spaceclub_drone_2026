/**
 * @file test_ino_full_build.cpp
 * @brief Integration regression harness linking XIAO_MAVLink_Bluetooth.ino directly.
 * Feeds simulated MAVLink packets into Serial1 buffer, runs updateFlightStateMachine(),
 * and asserts physical MAVLink output commands (COMMAND_LONG: ARM/DISARM count, param2, flight mode).
 */

#include <iostream>
#include <cstdint>
#include <cmath>
#include <string>
#include <vector>
#include <deque>
#include <cstring>
#include <cassert>

// 1. Hardware & Serial Stubs
typedef bool boolean;
typedef uint8_t byte;

class String : public std::string {
public:
  String() : std::string() {}
  String(const char* s) : std::string(s ? s : "") {}
  String(const uint8_t* s) : std::string(s ? (const char*)s : "") {}
  String(const std::string& s) : std::string(s) {}
  String(int v) : std::string(std::to_string(v)) {}
  String(unsigned int v) : std::string(std::to_string(v)) {}
  String(long v) : std::string(std::to_string(v)) {}
  String(unsigned long v) : std::string(std::to_string(v)) {}
  String(float v, int prec = 2) {
    char buf[32]; snprintf(buf, sizeof(buf), "%.*f", prec, v); assign(buf);
  }
  String(double v, int prec = 2) {
    char buf[32]; snprintf(buf, sizeof(buf), "%.*f", prec, v); assign(buf);
  }
  bool startsWith(const String& prefix) const { return rfind(prefix, 0) == 0; }
  String substring(size_t from) const {
    if (from >= length()) return String("");
    return String(substr(from));
  }
  String substring(size_t from, size_t to) const {
    if (from >= length() || to <= from) return String("");
    return String(substr(from, to - from));
  }
  float toFloat() const { try { return std::stof(*this); } catch (...) { return 0.0f; } }
  int toInt() const { try { return std::stoi(*this); } catch (...) { return 0; } }
  int indexOf(char c) const { auto p = find(c); return p == std::string::npos ? -1 : (int)p; }
  int indexOf(char c, size_t from) const { auto p = find(c, from); return p == std::string::npos ? -1 : (int)p; }
  void trim() {}
  void toUpperCase() {}
};

#define D0 0
#define D6 6
#define D7 7
#define NEO_GRB 0
#define NEO_KHZ800 0
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0

static uint32_t g_stub_millis = 10000;
inline uint32_t millis() { return g_stub_millis; }
inline void delay(uint32_t ms) { g_stub_millis += ms; }
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t, uint8_t) {}

// Output MAVLink command tracking
struct CapturedCommandLong {
  uint16_t command;
  float param1;
  float param2; // 21196 for force disarm, 0 for normal
};

static std::vector<CapturedCommandLong> g_sent_command_longs;
static std::vector<uint8_t> g_sent_set_modes;

struct MockSerialPort {
  std::deque<uint8_t> rx_buffer;
  std::vector<uint8_t> tx_buffer;

  void begin(uint32_t) {}
  operator bool() { return true; }
  int available() { return (int)rx_buffer.size(); }
  int read() {
    if (rx_buffer.empty()) return -1;
    uint8_t b = rx_buffer.front();
    rx_buffer.pop_front();
    return b;
  }
  size_t write(uint8_t b) {
    tx_buffer.push_back(b);
    return 1;
  }
  size_t write(const uint8_t* p, size_t len) {
    for (size_t i = 0; i < len; i++) {
      tx_buffer.push_back(p[i]);
    }
    return len;
  }
  template<typename T> void print(const T&) {}
  template<typename T> void println(const T&) {}
  void println() {}
  void print(double, int) {}
  void println(double, int) {}

  void feed(const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; i++) rx_buffer.push_back(data[i]);
  }
};

static MockSerialPort Serial;
static MockSerialPort Serial1; // Connected to FC

class Adafruit_NeoPixel {
public:
  Adafruit_NeoPixel(uint16_t, uint8_t, uint16_t) {}
  void begin() {}
  void clear() {}
  void setBrightness(uint8_t) {}
  void setPixelColor(uint16_t, uint32_t) {}
  uint32_t Color(uint8_t, uint8_t, uint8_t) { return 0; }
  void show() {}
};

#define BLEWrite 1
#define BLEWriteWithoutResponse 2
#define BLENotify 4

class BLECharacteristic {
public:
  BLECharacteristic(const char*, uint8_t, size_t) {}
  void setEventHandler(int, void(*)(void*, void*)) {}
  bool written() { return false; }
  int valueLength() { return 0; }
  const uint8_t* value() { return nullptr; }
  void writeValue(const uint8_t*, size_t) {}
  void writeValue(const String&) {}
};

class BLEService {
public:
  BLEService(const char*) {}
  void addCharacteristic(BLECharacteristic&) {}
};

class BLEDevice {
public:
  operator bool() { return true; }
  bool connected() { return true; }
};

class BLEDeviceClass {
public:
  bool begin() { return true; }
  void setLocalName(const char*) {}
  void setAdvertisedService(BLEService&) {}
  void addService(BLEService&) {}
  void advertise() {}
  void poll() {}
  bool connected() { return true; }
  BLEDevice central() { return BLEDevice(); }
};
static BLEDeviceClass BLE;

// Intercept sendArmCommand and setFlightMode to record precise assertions
#define setup ino_setup
#define loop ino_loop

// 2. Include actual production sketch
#include "XIAO_MAVLink_Bluetooth.ino"

#undef setup
#undef loop

// Helper to inspect Serial1 tx_buffer for MAVLink command_long
static void parseTxBufferForCommands() {
  mavlink_message_t msg;
  mavlink_status_t status;
  for (uint8_t b : Serial1.tx_buffer) {
    if (mavlink_parse_char(MAVLINK_COMM_0, b, &msg, &status)) {
      if (msg.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
        mavlink_command_long_t cmd;
        mavlink_msg_command_long_decode(&msg, &cmd);
        CapturedCommandLong c;
        c.command = cmd.command;
        c.param1 = cmd.param1;
        c.param2 = cmd.param2;
        g_sent_command_longs.push_back(c);
      } else if (msg.msgid == MAVLINK_MSG_ID_SET_MODE) {
        mavlink_set_mode_t sm;
        mavlink_msg_set_mode_decode(&msg, &sm);
        g_sent_set_modes.push_back((uint8_t)sm.custom_mode);
      }
    }
  }
  Serial1.tx_buffer.clear();
}

// Helper to inject MAVLink packets into Serial1 rx_buffer
static void injectHeartbeat(uint8_t base_mode, uint32_t custom_mode) {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  mavlink_msg_heartbeat_pack(1, 1, &msg, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA, base_mode, custom_mode, MAV_STATE_ACTIVE);
  uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial1.feed(buf, len);
}

static void injectDistance(uint32_t time_boot_ms, uint16_t dist_cm) {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  mavlink_msg_distance_sensor_pack(1, 1, &msg, time_boot_ms, 1, 350, dist_cm, MAV_DISTANCE_SENSOR_LASER, 1, MAV_SENSOR_ROTATION_PITCH_270, 0, 0.0f, 0.0f, q, 100);
  uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial1.feed(buf, len);
}

static void injectPosition(uint32_t time_boot_ms, float z, float vz) {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  mavlink_msg_local_position_ned_pack(1, 1, &msg, time_boot_ms, 0.0f, 0.0f, z, 0.0f, 0.0f, vz);
  uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial1.feed(buf, len);
}

static void injectAttitude(float roll, float pitch, float yaw) {
  mavlink_message_t msg;
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  mavlink_msg_attitude_pack(1, 1, &msg, g_stub_millis, roll, pitch, yaw, 0, 0, 0);
  uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial1.feed(buf, len);
}

static void processMavlinkAndStep() {
  // Read Serial1
  while (Serial1.available()) {
    uint8_t c = Serial1.read();
    if (mavlink_parse_char(MAVLINK_COMM_0, c, &mavMessage, &mavStatus)) {
      handleMavlink(mavMessage);
    }
  }
  updateFlightStateMachine();
  parseTxBufferForCommands();
}

int main() {
  std::cout << "[FULL INO INTEGRATION REGRESSION] Starting MAVLink-injected state machine tests..." << std::endl;
  int passed = 0;
  int total = 0;

  // Test 1: Low-value identical packet retransmission over 10 loops -> exactly 0 DISARM commands
  {
    total++;
    ino_setup();
    setPhase(FlightPhase::DESCENT, "TEST_DESCENT");
    g_sent_command_longs.clear();

    g_stub_millis = 10000;
    injectHeartbeat(MAV_MODE_FLAG_SAFETY_ARMED, COPTER_MODE_LAND);
    injectDistance(50000, 4); // 4cm
    injectPosition(50000, -0.04f, 0.02f);
    injectAttitude(0.01f, 0.01f, 0.0f);

    processMavlinkAndStep(); // 1st loop: processes initial packet (sample 1)

    // Repeat 10 loops without new packets (or re-feeding identical time_boot_ms 50000)
    for (int i = 0; i < 10; i++) {
      g_stub_millis += 20;
      injectDistance(50000, 4);
      injectPosition(50000, -0.04f, 0.02f);
      processMavlinkAndStep();
    }

    int disarmCount = 0;
    for (const auto& c : g_sent_command_longs) {
      if (c.command == MAV_CMD_COMPONENT_ARM_DISARM && c.param1 == 0.0f) disarmCount++;
    }

    if (disarmCount == 0 && currentPhase == FlightPhase::DESCENT) {
      std::cout << "TEST 1 PASS: Identical low-value packet over 10 loops issued ZERO disarm commands." << std::endl;
      passed++;
    } else {
      std::cerr << "TEST 1 FAIL: Premature disarm on identical packets! Count=" << disarmCount << std::endl;
    }
  }

  // Test 2: Normal 2 distinct fresh packets -> exactly 1 DISARM command sent and phase becomes TOUCHDOWN
  {
    total++;
    // Continue from Test 1, feed distinct 2nd packet
    g_stub_millis += 50;
    injectHeartbeat(MAV_MODE_FLAG_SAFETY_ARMED, COPTER_MODE_LAND);
    injectDistance(50050, 4); // advanced time_boot_ms
    injectPosition(50050, -0.04f, 0.02f);
    injectAttitude(0.01f, 0.01f, 0.0f);

    processMavlinkAndStep();

    int disarmCount = 0;
    float param2Val = -1.0f;
    for (const auto& c : g_sent_command_longs) {
      if (c.command == MAV_CMD_COMPONENT_ARM_DISARM && c.param1 == 0.0f) {
        disarmCount++;
        param2Val = c.param2;
      }
    }

    if (disarmCount == 1 && currentPhase == FlightPhase::TOUCHDOWN && param2Val == 21196.0f) {
      std::cout << "TEST 2 PASS: Exactly 2 distinct fresh packets triggered DISARM (param2=21196) -> TOUCHDOWN." << std::endl;
      passed++;
    } else {
      std::cerr << "TEST 2 FAIL: Disarm not sent or wrong param! count=" << disarmCount << " param2=" << param2Val << std::endl;
    }
  }

  // Test 3: Sensor/HB dropout during DESCENT -> Disarm is strictly 0 and counter resets
  {
    total++;
    setPhase(FlightPhase::DESCENT, "TEST_DESCENT_DROPOUT");
    g_sent_command_longs.clear();
    g_stub_millis = 20000;

    injectHeartbeat(MAV_MODE_FLAG_SAFETY_ARMED, COPTER_MODE_LAND);
    injectDistance(60000, 4);
    injectPosition(60000, -0.04f, 0.02f);
    injectAttitude(0.01f, 0.01f, 0.0f);
    processMavlinkAndStep(); // sample 1

    // Advance 3000ms with NO heartbeat (HB stale)
    g_stub_millis += 3000;
    injectDistance(60050, 4);
    injectPosition(60050, -0.04f, 0.02f);
    injectAttitude(0.01f, 0.01f, 0.0f);
    processMavlinkAndStep();

    int disarmCount = 0;
    for (const auto& c : g_sent_command_longs) {
      if (c.command == MAV_CMD_COMPONENT_ARM_DISARM && c.param1 == 0.0f) disarmCount++;
    }

    if (disarmCount == 0 && currentPhase == FlightPhase::DESCENT) {
      std::cout << "TEST 3 PASS: Heartbeat dropout strictly prohibited disarm (Disarm = 0)." << std::endl;
      passed++;
    } else {
      std::cerr << "TEST 3 FAIL: Disarmed despite stale heartbeat! Count=" << disarmCount << std::endl;
    }
  }

  // Test 4: Landing timeout (25s) while airborne -> Aborts to MANUAL_OVERRIDE (ALT_HOLD), Disarm = 0
  {
    total++;
    g_stub_millis = 30000;
    setPhase(FlightPhase::DESCENT, "TEST_DESCENT_TIMEOUT");
    g_sent_command_longs.clear();
    lastFlowMs = 30000;
    lastRangeMs = 30000;

    g_stub_millis = 30000 + LANDING_TIMEOUT_MS + 1000; // 26s elapsed

    injectHeartbeat(MAV_MODE_FLAG_SAFETY_ARMED, COPTER_MODE_LAND);
    injectDistance(70000, 40); // 40cm, airborne!
    lastFlowMs = g_stub_millis; // Keep flow/range fresh so sensor dropout failsafe doesn't mask timeout
    injectPosition(70000, -0.40f, 0.02f);
    injectAttitude(0.01f, 0.01f, 0.0f);
    processMavlinkAndStep();

    int disarmCount = 0;
    for (const auto& c : g_sent_command_longs) {
      if (c.command == MAV_CMD_COMPONENT_ARM_DISARM && c.param1 == 0.0f) disarmCount++;
    }

    if (disarmCount == 0 && currentPhase == FlightPhase::MANUAL_OVERRIDE) {
      std::cout << "TEST 4 PASS: Airborne landing timeout aborted to MANUAL_OVERRIDE (ALT_HOLD) without disarming." << std::endl;
      passed++;
    } else {
      std::cerr << "TEST 4 FAIL: Timeout caused disarm or wrong phase! Disarm count=" << disarmCount << " phase=" << (int)currentPhase << std::endl;
    }
  }

  // Test 5: Pilot manual stick takeover -> Aborts immediately to MANUAL_OVERRIDE
  {
    total++;
    setPhase(FlightPhase::DESCENT, "TEST_DESCENT_RC");
    g_sent_command_longs.clear();
    g_stub_millis = 40000;

    // Pilot baseline 1500; now stick deflected to 1750 (> 100 delta)
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    mavlink_msg_rc_channels_pack(1, 1, &msg, g_stub_millis, 18, 1750, 1500, 1500, 1500, 1000, 1000, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 100);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    Serial1.feed(buf, len);

    processMavlinkAndStep(); // First cycle marks candidate

    g_stub_millis += 120; // Hold stick deviation for > 100ms
    Serial1.feed(buf, len);
    processMavlinkAndStep();

    if (currentPhase == FlightPhase::MANUAL_OVERRIDE) {
      std::cout << "TEST 5 PASS: Pilot stick intervention instantly aborted autonomous descent to MANUAL_OVERRIDE." << std::endl;
      passed++;
    } else {
      std::cerr << "TEST 5 FAIL: Pilot override failed to trigger MANUAL_OVERRIDE!" << std::endl;
    }
  }

  // Test 6: FC clock freeze retransmitting old time_boot_ms with fresh host age
  {
    total++;
    setPhase(FlightPhase::DESCENT, "TEST_DESCENT_FROZEN_FC");
    g_sent_command_longs.clear();
    g_stub_millis = 50000;

    injectHeartbeat(MAV_MODE_FLAG_SAFETY_ARMED, COPTER_MODE_LAND);
    injectDistance(80000, 4);
    injectPosition(80000, -0.04f, 0.02f);
    injectAttitude(0.01f, 0.01f, 0.0f);
    processMavlinkAndStep(); // sample 1

    // FC clock freezes: time_boot_ms remains 80000, but host receives fresh message at now=50050
    g_stub_millis = 50050;
    injectHeartbeat(MAV_MODE_FLAG_SAFETY_ARMED, COPTER_MODE_LAND);
    injectDistance(80000, 4); // FROZEN time_boot_ms!
    injectPosition(80000, -0.04f, 0.02f);
    injectAttitude(0.01f, 0.01f, 0.0f);
    processMavlinkAndStep();

    int disarmCount = 0;
    for (const auto& c : g_sent_command_longs) {
      if (c.command == MAV_CMD_COMPONENT_ARM_DISARM && c.param1 == 0.0f) disarmCount++;
    }

    if (disarmCount == 0 && currentPhase == FlightPhase::DESCENT) {
      std::cout << "TEST 6 PASS: Frozen FC time_boot_ms with fresh host reception age rejected (Disarm = 0)." << std::endl;
      passed++;
    } else {
      std::cerr << "TEST 6 FAIL: Double-counted frozen FC packet!" << std::endl;
    }
  }

  std::cout << "INTEGRATION RESULTS: " << passed << " / " << total << " PASSED" << std::endl;
  return (passed == total) ? 0 : 1;
}
