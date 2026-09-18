#include <Arduino.h>
#include <ArduinoBLE.h>
#include <Adafruit_NeoPixel.h>
#include "src/common/mavlink.h"

// BLE Service and Characteristics (Nordic UART UUIDs)
BLEService uartService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
BLEStringCharacteristic txChar("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", BLENotify, 128);
BLEStringCharacteristic rxChar("6E400002-B5A3-F393-E0A9-E50E24DCCA9E", BLEWriteWithoutResponse | BLEWrite, 20);

// Competition-practice horizontal circle controller for XIAO nRF52840.
// This is deliberately separate from xiao_rc_trigger_autopilot.
// D6 (TX) -> FC RX, D7 (RX) -> FC TX, GND -> GND.
// Power wiring must follow the verified airframe power design.

// Keep this at 0 until every propeller-off test in README.md has passed.
#ifndef ENABLE_CIRCLE_FLIGHT
#define ENABLE_CIRCLE_FLIGHT 1
#endif

static constexpr uint8_t CIRCLE_LAPS = 1;            // regulation scores up to 2
static constexpr float CIRCLE_RADIUS_M = 1.70f;      // regulation margin above about 1.5 m
static constexpr bool CIRCLE_TO_PILOT_RIGHT = true;

static_assert(CIRCLE_LAPS >= 1 && CIRCLE_LAPS <= 2,
              "CIRCLE_LAPS must be 1 or 2");
static_assert(CIRCLE_RADIUS_M >= 1.50f,
              "Regulation practice radius must be at least 1.5 m");

static const uint32_t USB_BAUD_RATE = 115200;
static const uint32_t FC_BAUD_RATE = 115200;
static const uint8_t XIAO_SYSTEM_ID = 201;
static const uint8_t XIAO_COMPONENT_ID = MAV_COMP_ID_ONBOARD_COMPUTER;

static const uint32_t COPTER_MODE_STABILIZE = 0;
static const uint32_t COPTER_MODE_ALT_HOLD = 2;
static const uint32_t COPTER_MODE_LOITER = 5;
static const uint32_t COPTER_MODE_LOITER = 5;
static const uint32_t COPTER_MODE_FLOWHOLD = 22;
static const uint32_t COPTER_MODE_GUIDED = 4;

// Configure the three-position switch as Stabilize / AltHold / AltHold.
// The lower PWM range is a trigger read by XIAO, not a Loiter selection.
static const uint8_t MODE_SWITCH_CHANNEL = 6;
static const uint16_t MODE_SWITCH_TRIGGER_MIN_US = 1750;
static const uint16_t MODE_SWITCH_RESET_MAX_US = 1700;
static const uint16_t MODE_SWITCH_STABILIZE_MAX_US = 1300;
static const uint32_t MODE_SWITCH_RESET_CONFIRM_MS = 500;
static const uint32_t MODE_SWITCH_TRIGGER_CONFIRM_MS = 1000;

static const uint8_t STATUS_LED_PIN = D0;
static const uint8_t STATUS_LED_BRIGHTNESS = 100;
static const uint32_t LED_HALF_PERIOD_MS = 250;   // green: 2 Hz
static const uint32_t LED_REFRESH_INTERVAL_MS = 500;
Adafruit_NeoPixel statusLed(1, STATUS_LED_PIN, NEO_GRB + NEO_KHZ800);

static const uint8_t MIN_FLOW_QUALITY = 35;
static const uint16_t START_MIN_ALTITUDE_CM = 50;
static const uint16_t START_MAX_ALTITUDE_CM = 200;
static const uint16_t FLIGHT_MIN_ALTITUDE_CM = 35;
static const uint16_t FLIGHT_MAX_ALTITUDE_CM = 250;
static const float START_MAX_HORIZONTAL_SPEED_M_S = 0.50f;
static const float START_MAX_VERTICAL_SPEED_M_S = 0.30f;
static const float FLIGHT_MAX_HORIZONTAL_SPEED_M_S = 1.50f;
static const float FLIGHT_MAX_VERTICAL_SPEED_M_S = 0.80f;
static const float START_MAX_TILT_DEG = 15.0f;
static const float FLIGHT_MAX_TILT_DEG = 25.0f;

static const uint32_t ENTRY_HOLD_MS = 3000;
static const uint32_t EXIT_HOLD_MS = 3000;
static const uint32_t BENCH_GREEN_MS = 8000;
static const uint32_t TARGET_INTERVAL_MS = 100;
static const uint32_t GUIDED_MODE_TIMEOUT_MS = 5000;
static const uint32_t HEARTBEAT_TIMEOUT_MS = 2500;
static const uint32_t SENSOR_TIMEOUT_MS = 1000;
static const uint32_t RC_TIMEOUT_MS = 500;
static const uint32_t BAD_SENSOR_GRACE_MS = 1500;
static const uint32_t MOTION_LIMIT_GRACE_MS = 1500;
static const uint16_t RC_OVERRIDE_THRESHOLD_US = 100;
static const uint32_t RC_OVERRIDE_CONFIRM_MS = 100;
static const uint32_t ALT_HOLD_RETRY_MS = 1200;
static const uint8_t ALT_HOLD_MAX_ATTEMPTS = 3;

static const float MAX_TRACKING_ERROR_M = 1.50f;
static const float MAX_HEIGHT_ERROR_M = 0.80f;
static const float MAX_RADIAL_ERROR_M = 1.20f;
static const float FINAL_POSITION_TOLERANCE_M = 0.60f;
static const float FINAL_HEIGHT_TOLERANCE_M = 0.30f;
static const float FINAL_ORBIT_MIN_RAD_PER_LAP = 5.20f;
static const float FINAL_ORBIT_MAX_RAD_PER_LAP = 7.50f;
static const float TWO_PI_F = 6.28318530718f;

mavlink_message_t mavMessage;
mavlink_status_t mavStatus;

uint8_t fcSystemId = 0;
uint8_t fcComponentId = 0;
uint8_t fcBaseMode = 0;
uint32_t fcCustomMode = COPTER_MODE_STABILIZE;
uint32_t heartbeatSequence = 0;
uint32_t modeRequestSequence = 0;
bool fcFailsafe = false;

float localX = 0.0f;
float localY = 0.0f;
float localZ = 0.0f;
float velocityX = 0.0f;
float velocityY = 0.0f;
float velocityZ = 0.0f;
float rollRad = 0.0f;
float pitchRad = 0.0f;
float actualYawRad = 0.0f;
uint8_t flowQuality = 0;
uint16_t distanceCm = 0;
uint16_t rangeMinCm = 0;
uint16_t rangeMaxCm = 0;
bool positionFinite = false;
float battery_voltage_v = 0.0f; // ADDED FOR BLE GUI
float baroAlt = 0.0f;           // ADDED FOR BARO ALT
String rejectReason = "NONE";
uint32_t lastBleSendMs = 0;     // ADDED FOR BLE GUI

uint16_t rcPwm[18] = {0};
uint16_t rcBaseline[4] = {1500, 1500, 1500, 1500};

uint32_t lastHeartbeatMs = 0;
uint32_t lastPositionMs = 0;
uint32_t lastFlowMs = 0;
uint32_t lastRangeMs = 0;
uint32_t lastRcMs = 0;
uint32_t lastAttitudeMs = 0;
uint32_t lastPositionBootMs = 0;
uint32_t lastAttitudeBootMs = 0;
uint32_t lastTelemetryRequestMs = 0;
uint32_t triggerResetSinceMs = 0;
uint32_t triggerHighSinceMs = 0;
uint32_t rcOverrideCandidateMs = 0;
uint32_t sensorUnsafeSinceMs = 0;
uint32_t motionUnsafeSinceMs = 0;
uint32_t stateStartedMs = 0;
uint32_t circleStartedMs = 0;
uint32_t lastTargetMs = 0;
uint32_t altHoldRequestMs = 0;

float startX = 0.0f;
float startY = 0.0f;
float startZ = 0.0f;
float initialYawRad = 0.0f;
float centerX = 0.0f;
float centerY = 0.0f;
float forwardN = 1.0f;
float forwardE = 0.0f;
float rightN = 0.0f;
float rightE = 1.0f;
float targetX = 0.0f;
float targetY = 0.0f;
float targetZ = 0.0f;
float targetVx = 0.0f;
float targetVy = 0.0f;

bool orbitObservationStarted = false;
float lastOrbitRawAngle = 0.0f;
float actualOrbitAngle = 0.0f;
float maxTrackingError = 0.0f;
float maxHeightError = 0.0f;
float maxRadialError = 0.0f;

bool telemetryRequested = false;
bool triggerArmed = false;
bool autonomousControlActive = false;
bool forceRedLed = false;
bool benchRun = false;
uint8_t altHoldAttempts = 0;
uint8_t renderedLedState = 255;
uint8_t renderedLedMode = 255;
uint32_t lastLedWriteMs = 0;

enum class CircleState : uint8_t {
  IDLE,
  WAIT_GUIDED,
  BENCH_ACTIVE,
  ENTRY_HOLD,
  CIRCLE,
  EXIT_HOLD,
  WAIT_ALT_HOLD,
  COMPLETE,
  ABORTED,
  RETURN_FAILED
};

CircleState circleState = CircleState::IDLE;

bool fresh(uint32_t timestamp, uint32_t timeoutMs)
{
  return timestamp != 0 && (uint32_t)(millis() - timestamp) < timeoutMs;
}

float wrapAngle(float angle)
{
  return atan2f(sinf(angle), cosf(angle));
}

bool fcFresh() { return fresh(lastHeartbeatMs, HEARTBEAT_TIMEOUT_MS); }
bool fcArmed() { return (fcBaseMode & MAV_MODE_FLAG_SAFETY_ARMED) != 0; }
bool fcInGuided() { return fcCustomMode == COPTER_MODE_GUIDED; }
bool isHoverMode() { return isHoverMode() || fcCustomMode == COPTER_MODE_LOITER; }
bool isHoverMode() { return isHoverMode() || fcCustomMode == COPTER_MODE_LOITER || fcCustomMode == COPTER_MODE_FLOWHOLD; }

bool rcFresh()
{
  if (!fresh(lastRcMs, RC_TIMEOUT_MS)) return false;
  for (uint8_t index = 0; index < 4; index++) {
    if (rcPwm[index] < 800 || rcPwm[index] > 2200) return false;
  }
  const uint16_t switchPwm = rcPwm[MODE_SWITCH_CHANNEL - 1];
  return switchPwm >= 800 && switchPwm <= 2200;
}

bool rangeReady()
{
  if (!fresh(lastRangeMs, SENSOR_TIMEOUT_MS)) return false;
  if (rangeMinCm == 0 || rangeMaxCm == 0) return distanceCm > 0;
  return distanceCm >= rangeMinCm && distanceCm <= rangeMaxCm;
}

bool attitudeReady()
{
  return fresh(lastAttitudeMs, SENSOR_TIMEOUT_MS) &&
         isfinite(rollRad) && isfinite(pitchRad) && isfinite(actualYawRad);
}

bool sensorsReady()
{
  return fcFresh() && !fcFailsafe && positionFinite &&
         fresh(lastPositionMs, SENSOR_TIMEOUT_MS) &&
         fresh(lastFlowMs, SENSOR_TIMEOUT_MS) &&
         flowQuality >= MIN_FLOW_QUALITY && rangeReady() && attitudeReady();
}

float tiltDeg()
{
  const float rollDeg = fabsf(rollRad) * 57.2957795f;
  const float pitchDeg = fabsf(pitchRad) * 57.2957795f;
  return rollDeg > pitchDeg ? rollDeg : pitchDeg;
}

bool stateActive()
{
  return circleState != CircleState::IDLE &&
         circleState != CircleState::COMPLETE &&
         circleState != CircleState::ABORTED;
}

bool motionActive()
{
  return circleState == CircleState::BENCH_ACTIVE ||
         circleState == CircleState::ENTRY_HOLD ||
         circleState == CircleState::CIRCLE ||
         circleState == CircleState::EXIT_HOLD;
}

void updateLed()
{
  uint8_t desiredState = 1;
  const bool greenBlinkMode = !forceRedLed && autonomousControlActive &&
                              fcFresh() && fcInGuided();
  if (greenBlinkMode) {
    desiredState = ((millis() / LED_HALF_PERIOD_MS) % 2U) == 0U ? 2 : 0;
  }

  const uint8_t desiredMode = greenBlinkMode ? 1 : 0;
  if (desiredMode != renderedLedMode) {
    renderedLedMode = desiredMode;
    if (Serial) Serial.println(greenBlinkMode ?
      "[LED] GREEN_BLINK_2HZ" : "[LED] RED_SOLID");
  }

  if (desiredState == renderedLedState &&
      (uint32_t)(millis() - lastLedWriteMs) < LED_REFRESH_INTERVAL_MS) return;
  renderedLedState = desiredState;
  lastLedWriteMs = millis();
  if (desiredState == 1) {
    statusLed.setPixelColor(0, statusLed.Color(255, 0, 0));
  } else if (desiredState == 2) {
    statusLed.setPixelColor(0, statusLed.Color(0, 255, 0));
  } else {
    statusLed.setPixelColor(0, 0);
  }
  statusLed.show();
}

void writeMavlink(const mavlink_message_t &message)
{
  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &message);
  Serial1.write(buffer, length);
}

void sendCommandLong(uint16_t command, float p1 = 0, float p2 = 0)
{
  if (fcSystemId == 0) return;
  // Hard whitelist: never arm, take off, land, terminate or drive motors.
  if (command != MAV_CMD_DO_SET_MODE && command != MAV_CMD_SET_MESSAGE_INTERVAL) return;
  mavlink_message_t message;
  mavlink_msg_command_long_pack(
    XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &message,
    fcSystemId, fcComponentId, command, 0,
    p1, p2, 0, 0, 0, 0, 0);
  writeMavlink(message);
}

void sendCompanionHeartbeat()
{
  mavlink_message_t message;
  mavlink_msg_heartbeat_pack(
    XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &message,
    MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID,
    0, 0, MAV_STATE_ACTIVE);
  writeMavlink(message);
}

void requestMessageInterval(uint16_t message_id, int32_t interval_us)
{
  mavlink_message_t msg;
  // 正しいMAVLink仕様: COMMAND_LONG (511: MAV_CMD_SET_MESSAGE_INTERVAL) を送信する
  mavlink_msg_command_long_pack(
      XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &msg,
      fcSystemId, fcComponentId, 
      511, // MAV_CMD_SET_MESSAGE_INTERVAL
      0, // confirmation
      message_id, // param1: Message ID
      interval_us, // param2: Interval in us
      0, 0, 0, 0, 0); // param3-7 unused
  writeMavlink(msg);
}

void requestTelemetry()
{
  mavlink_message_t msg;
  // 全てのストリーム（MAV_DATA_STREAM_ALL = 0）を10Hzで要求する（最も確実な古いMAVLink1形式）
  mavlink_msg_request_data_stream_pack(
      XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &msg,
      fcSystemId, fcComponentId, 
      0,    // req_stream_id: 0 = ALL
      10,   // req_message_rate: 10 Hz
      1     // start_stop: 1 = start
  );
  writeMavlink(msg);

  lastTelemetryRequestMs = millis();
  telemetryRequested = true;
  Serial.println("[REQUEST] Sent REQUEST_DATA_STREAM (ALL, 10Hz) - The most universally supported method!");
}

void sendGuidedMode()
{
  sendCommandLong(MAV_CMD_DO_SET_MODE,
                  (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                  (float)COPTER_MODE_GUIDED);
}

void sendHoverMode()
{
  sendCommandLong(MAV_CMD_DO_SET_MODE,
                  (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                  (float)COPTER_MODE_ALT_HOLD);
}

void setState(CircleState state, const char *label)
{
  circleState = state;
  stateStartedMs = millis();
  Serial.print("[CIRCLE] ");
  Serial.println(label);
}

void captureRcBaseline()
{
  for (uint8_t index = 0; index < 4; index++) rcBaseline[index] = rcPwm[index];
  rcOverrideCandidateMs = 0;
  Serial.print("[RC BASELINE] ");
  Serial.print(rcBaseline[0]); Serial.print(',');
  Serial.print(rcBaseline[1]); Serial.print(',');
  Serial.print(rcBaseline[2]); Serial.print(',');
  Serial.println(rcBaseline[3]);
}

int8_t movedStickIndex()
{
  if (!rcFresh()) return -1;
  for (uint8_t index = 0; index < 4; index++) {
    const uint16_t difference = rcPwm[index] > rcBaseline[index]
      ? rcPwm[index] - rcBaseline[index]
      : rcBaseline[index] - rcPwm[index];
    if (difference >= RC_OVERRIDE_THRESHOLD_US) return (int8_t)index;
  }
  return -1;
}

void beginAltHoldReturn(const char *reason)
{
  if (circleState == CircleState::WAIT_ALT_HOLD ||
      circleState == CircleState::RETURN_FAILED) return;
  autonomousControlActive = false;
  triggerArmed = false;
  triggerResetSinceMs = 0;
  triggerHighSinceMs = 0;
  forceRedLed = true;
  renderedLedState = 255;
  renderedLedMode = 255;
  updateLed();
  altHoldAttempts = 1;
  altHoldRequestMs = millis();
  modeRequestSequence = heartbeatSequence;
  if (fcFresh() && rcFresh() && !fcFailsafe &&
      (fcInGuided() || isHoverMode()) &&
      rcPwm[MODE_SWITCH_CHANNEL - 1] > MODE_SWITCH_STABILIZE_MAX_US) {
    sendHoverMode();
  }
  setState(CircleState::WAIT_ALT_HOLD, reason);
}

void evaluateStickIntervention()
{
  if (!(motionActive() || circleState == CircleState::WAIT_GUIDED)) {
    rcOverrideCandidateMs = 0;
    return;
  }
  const int8_t movedIndex = movedStickIndex();
  if (movedIndex < 0) {
    rcOverrideCandidateMs = 0;
    return;
  }
  if (rcOverrideCandidateMs == 0) {
    rcOverrideCandidateMs = millis();
    return;
  }
  if ((uint32_t)(millis() - rcOverrideCandidateMs) >= RC_OVERRIDE_CONFIRM_MS) {
    Serial.print("[RC OVERRIDE] CH");
    Serial.print(movedIndex + 1);
    Serial.println(" moved");
    beginAltHoldReturn("RC_OVERRIDE_ALT_HOLD");
  }
}

bool startConditionsReady()
{
#if ENABLE_CIRCLE_FLIGHT == 0
  rejectReason = "ENABLE_CIRCLE_FLIGHT is 0";
  Serial.println("[START REJECT] " + rejectReason);
  return false;
#endif
  if (!fcArmed()) {
    rejectReason = "FC is not armed";
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  if (!isHoverMode()) {
    rejectReason = "FC is not in AltHold";
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  if (!rcFresh()) {
    rejectReason = "RC signal lost (Timeout)";
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  if (!fcFresh()) {
    rejectReason = "MAVLink Heartbeat lost";
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  if (fcFailsafe) {
    rejectReason = "FC Failsafe active";
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  if (!positionFinite) {
    rejectReason = "Position is NaN/Inf";
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  if (!fresh(lastPositionMs, SENSOR_TIMEOUT_MS)) {
    rejectReason = "Position data timeout";
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  if (!fresh(lastFlowMs, SENSOR_TIMEOUT_MS)) {
    rejectReason = "Flow data timeout";
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  if (flowQuality < MIN_FLOW_QUALITY) {
    rejectReason = "Flow Qual < " + String(MIN_FLOW_QUALITY);
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  if (!rangeReady()) {
    rejectReason = "Rangefinder timeout";
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  if (!attitudeReady()) {
    rejectReason = "Attitude timeout";
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  if ((-localZ * 100.0f) < START_MIN_ALTITUDE_CM || (-localZ * 100.0f) > START_MAX_ALTITUDE_CM) {
    rejectReason = "Altitude must be 0.5-2.0m";
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  if (hypotf(velocityX, velocityY) > START_MAX_HORIZONTAL_SPEED_M_S ||
      fabsf(velocityZ) > START_MAX_VERTICAL_SPEED_M_S) {
    rejectReason = "Hover speed too high";
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  if (tiltDeg() > START_MAX_TILT_DEG) {
    rejectReason = "Vehicle not level";
    Serial.println("[START REJECT] " + rejectReason);
    return false;
  }
  rejectReason = "NONE";
  return true;
}

bool benchConditionsReady()
{
  if (!fcFresh() || !rcFresh() || fcFailsafe) return false;
  if (fcArmed() || !isHoverMode()) return false;
  // Bench test is intentionally permitted close to the floor.
  return distanceCm <= 25;
}

void startFlightCircle()
{
  if (!startConditionsReady()) {
    triggerArmed = false;
    triggerHighSinceMs = 0;
    return;
  }
  benchRun = false;
  autonomousControlActive = false;
  forceRedLed = false;
  sensorUnsafeSinceMs = 0;
  motionUnsafeSinceMs = 0;
  captureRcBaseline();
  modeRequestSequence = heartbeatSequence;
  sendGuidedMode();
  setState(CircleState::WAIT_GUIDED, "GUIDED_REQUESTED");
}

void startBenchCircle()
{
  if (!benchConditionsReady()) {
    Serial.println("[BENCH REJECT] disarmed AltHold, fresh RC/FC and <=25cm required");
    triggerArmed = false;
    triggerHighSinceMs = 0;
    return;
  }
  benchRun = true;
  autonomousControlActive = false;
  forceRedLed = false;
  captureRcBaseline();
  modeRequestSequence = heartbeatSequence;
  sendGuidedMode();
  setState(CircleState::WAIT_GUIDED, "BENCH_GUIDED_REQUESTED");
}

void updateModeSwitchTrigger()
{
  if (!fcFresh() || fcFailsafe || !rcFresh() || stateActive()) {
    triggerHighSinceMs = 0;
    triggerResetSinceMs = 0;
    if (!fcFresh() || !rcFresh() || fcFailsafe) triggerArmed = false;
    return;
  }
  const uint16_t modePwm = rcPwm[MODE_SWITCH_CHANNEL - 1];
  if (modePwm <= MODE_SWITCH_RESET_MAX_US) {
    triggerHighSinceMs = 0;
    if (triggerResetSinceMs == 0) triggerResetSinceMs = millis();
    if ((uint32_t)(millis() - triggerResetSinceMs) >= MODE_SWITCH_RESET_CONFIRM_MS) {
      triggerArmed = true;
      forceRedLed = false;
    }
    return;
  }
  triggerResetSinceMs = 0;
  if (modePwm < MODE_SWITCH_TRIGGER_MIN_US || !triggerArmed ||
      !isHoverMode()) {
    triggerHighSinceMs = 0;
    return;
  }
  if (triggerHighSinceMs == 0) {
    triggerHighSinceMs = millis();
    Serial.println("[TRIGGER] lower switch; checking stable AltHold for 1s");
    return;
  }
  if ((uint32_t)(millis() - triggerHighSinceMs) <
      MODE_SWITCH_TRIGGER_CONFIRM_MS) return;
  if (fcArmed()) startFlightCircle(); else startBenchCircle();
}

void evaluateModeSwitchIntervention()
{
  if (!stateActive() || !rcFresh()) return;
  const uint16_t modePwm = rcPwm[MODE_SWITCH_CHANNEL - 1];
  if (modePwm > MODE_SWITCH_RESET_MAX_US) return;
  if (modePwm <= MODE_SWITCH_STABILIZE_MAX_US) {
    autonomousControlActive = false;
    forceRedLed = true;
    benchRun = false;
    triggerArmed = false;
    setState(CircleState::ABORTED, "MODE_SWITCH_STABILIZE");
    return;
  }
  if (circleState != CircleState::WAIT_ALT_HOLD &&
      circleState != CircleState::RETURN_FAILED) {
    beginAltHoldReturn("MODE_SWITCH_ALT_HOLD");
  }
}

void defineCircleGeometry()
{
  startX = localX;
  startY = localY;
  startZ = localZ;
  initialYawRad = actualYawRad;
  forwardN = cosf(initialYawRad);
  forwardE = sinf(initialYawRad);
  rightN = -sinf(initialYawRad);
  rightE = cosf(initialYawRad);
  const float direction = CIRCLE_TO_PILOT_RIGHT ? 1.0f : -1.0f;
  centerX = startX + direction * CIRCLE_RADIUS_M * rightN;
  centerY = startY + direction * CIRCLE_RADIUS_M * rightE;
  targetX = startX;
  targetY = startY;
  targetZ = startZ;
  targetVx = 0;
  targetVy = 0;
  orbitObservationStarted = false;
  actualOrbitAngle = 0;
  maxTrackingError = 0;
  maxHeightError = 0;
  maxRadialError = 0;
  Serial.print("[GEOMETRY] radius_m="); Serial.print(CIRCLE_RADIUS_M, 2);
  Serial.print(" laps="); Serial.println(CIRCLE_LAPS);
}

void calculatePolygonTarget(uint32_t elapsedMs)
{
  static constexpr uint8_t CIRCLE_SEGMENTS = 8;
  static constexpr uint32_t SEGMENT_DURATION_MS = 2500; // 2.5s per stop-and-go point

  uint32_t segmentIndex = elapsedMs / SEGMENT_DURATION_MS;
  // For Figure 8, one lap is 16 segments (two circles)
  uint32_t lapSegmentIndex = segmentIndex % 16;
  bool isRightCircle = (lapSegmentIndex < CIRCLE_SEGMENTS);

  float targetSegment = (float)(lapSegmentIndex + 1);
  if (!isRightCircle) {
    targetSegment -= CIRCLE_SEGMENTS;
  }

  const float direction = isRightCircle ? 1.0f : -1.0f;
  const float angle = direction * targetSegment * (TWO_PI_F / CIRCLE_SEGMENTS);

  // Center of the current circle
  float curCenterX = startX + CIRCLE_RADIUS_M * rightN * direction;
  float curCenterY = startY + CIRCLE_RADIUS_M * rightE * direction;

  // Radial vector from center to start point
  float curRadialN = -rightN * direction;
  float curRadialE = -rightE * direction;

  const float cosine = cosf(angle);
  const float sine = sinf(angle);

  targetX = curCenterX + CIRCLE_RADIUS_M * (curRadialN * cosine + forwardN * sine * direction);
  targetY = curCenterY + CIRCLE_RADIUS_M * (curRadialE * cosine + forwardE * sine * direction);
  targetZ = startZ;

  // Set feedforward velocity to 0 to force the PID controller to stop at the vertex
  targetVx = 0.0f;
  targetVy = 0.0f;
}

void sendTarget()
{
  if (benchRun || !fcFresh() || !fcArmed() || !fcInGuided() ||
      !rcFresh() || !sensorsReady() || !autonomousControlActive ||
      !motionActive() || rcOverrideCandidateMs != 0) return;
  mavlink_message_t message;
  // 2496 = use XYZ position, XYZ velocity and yaw; ignore acceleration/yaw-rate.
  static const uint16_t positionVelocityYawMask = 2496;
  mavlink_msg_set_position_target_local_ned_pack(
    XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &message,
    millis(), fcSystemId, fcComponentId,
    MAV_FRAME_LOCAL_NED, positionVelocityYawMask,
    targetX, targetY, targetZ,
    targetVx, targetVy, 0,
    0, 0, 0,
    initialYawRad, 0);
  writeMavlink(message);
  lastTargetMs = millis();
}

void refreshTarget()
{
  if ((uint32_t)(millis() - lastTargetMs) >= TARGET_INTERVAL_MS) sendTarget();
}

void observeOrbitPosition()
{
  if (circleState != CircleState::CIRCLE || !positionFinite) return;
  const float relN = localX - centerX;
  const float relE = localY - centerY;
  const float relForward = relN * forwardN + relE * forwardE;
  const float relRight = relN * rightN + relE * rightE;
  const float direction = CIRCLE_TO_PILOT_RIGHT ? 1.0f : -1.0f;
  const float rawAngle = atan2f(relForward * direction, -relRight * direction);
  if (!orbitObservationStarted) {
    orbitObservationStarted = true;
    lastOrbitRawAngle = rawAngle;
  } else {
    actualOrbitAngle += wrapAngle(rawAngle - lastOrbitRawAngle) * direction;
    lastOrbitRawAngle = rawAngle;
  }
  const float tracking = hypotf(localX - targetX, localY - targetY);
  const float height = fabsf(localZ - startZ);
  const float radial = fabsf(hypotf(relN, relE) - CIRCLE_RADIUS_M);
  if (tracking > maxTrackingError) maxTrackingError = tracking;
  if (height > maxHeightError) maxHeightError = height;
  if (radial > maxRadialError) maxRadialError = radial;
}

bool circleVerified()
{
  const float expected = TWO_PI_F * CIRCLE_LAPS;
  const float finalPositionError = hypotf(localX - startX, localY - startY);
  const float finalHeightError = fabsf(localZ - startZ);
  const float minimumAngle = FINAL_ORBIT_MIN_RAD_PER_LAP * CIRCLE_LAPS;
  const float maximumAngle = FINAL_ORBIT_MAX_RAD_PER_LAP * CIRCLE_LAPS;
  Serial.print("[VERIFY] orbit_rad="); Serial.print(actualOrbitAngle, 2);
  Serial.print(" expected="); Serial.print(expected, 2);
  Serial.print(" final_xy_m="); Serial.print(finalPositionError, 2);
  Serial.print(" final_z_m="); Serial.print(finalHeightError, 2);
  Serial.print(" max_track_m="); Serial.print(maxTrackingError, 2);
  Serial.print(" max_radial_m="); Serial.println(maxRadialError, 2);
  return orbitObservationStarted &&
         actualOrbitAngle >= minimumAngle && actualOrbitAngle <= maximumAngle &&
         finalPositionError <= FINAL_POSITION_TOLERANCE_M &&
         finalHeightError <= FINAL_HEIGHT_TOLERANCE_M &&
         maxTrackingError <= MAX_TRACKING_ERROR_M &&
         maxHeightError <= MAX_HEIGHT_ERROR_M &&
         maxRadialError <= MAX_RADIAL_ERROR_M;
}

void updateCircle()
{
  if (!stateActive()) return;
  evaluateModeSwitchIntervention();
  if (!stateActive()) return;
  const uint32_t nowMs = millis();
  const uint32_t stateElapsedMs = nowMs - stateStartedMs;

  if (!fcFresh()) {
    beginAltHoldReturn("FC_TIMEOUT");
    return;
  }
  if (fcFailsafe) {
    autonomousControlActive = false;
    forceRedLed = true;
    benchRun = false;
    setState(CircleState::RETURN_FAILED, "FC_FAILSAFE_PILOT_REQUIRED");
    return;
  }

  if (circleState == CircleState::WAIT_ALT_HOLD ||
      circleState == CircleState::RETURN_FAILED) {
    if (heartbeatSequence != modeRequestSequence &&
        isHoverMode()) {
      autonomousControlActive = false;
      benchRun = false;
      forceRedLed = true;
      setState(CircleState::COMPLETE, "ALT_HOLD_CONFIRMED");
    } else if (heartbeatSequence != modeRequestSequence &&
               !fcInGuided() && !isHoverMode()) {
      autonomousControlActive = false;
      benchRun = false;
      forceRedLed = true;
      setState(CircleState::ABORTED, "PILOT_MODE_OVERRIDE");
    } else if (circleState == CircleState::WAIT_ALT_HOLD &&
               (uint32_t)(nowMs - altHoldRequestMs) >= ALT_HOLD_RETRY_MS) {
      if (altHoldAttempts < ALT_HOLD_MAX_ATTEMPTS && rcFresh() &&
          rcPwm[MODE_SWITCH_CHANNEL - 1] > MODE_SWITCH_STABILIZE_MAX_US) {
        altHoldAttempts++;
        altHoldRequestMs = nowMs;
        sendHoverMode();
        Serial.println("[CIRCLE] retrying AltHold; no LAND fallback");
      } else {
        setState(CircleState::RETURN_FAILED,
                 "RETURN_UNCONFIRMED_PILOT_REQUIRED");
      }
    }
    return;
  }

  if (circleState != CircleState::WAIT_GUIDED && !fcInGuided()) {
    autonomousControlActive = false;
    forceRedLed = true;
    benchRun = false;
    setState(CircleState::ABORTED, "PILOT_MODE_OVERRIDE");
    return;
  }
  if (benchRun && fcArmed()) {
    beginAltHoldReturn("BENCH_ARMED_ABORT");
    return;
  }
  if (!benchRun && !fcArmed()) {
    beginAltHoldReturn("DISARMED");
    return;
  }

  if (circleState == CircleState::WAIT_GUIDED) {
    if (fcInGuided() && heartbeatSequence != modeRequestSequence) {
      if (!rcFresh() || (!benchRun && !sensorsReady())) {
        beginAltHoldReturn("GUIDED_ADMISSION_LOST");
        return;
      }
      autonomousControlActive = true;
      if (benchRun) {
        setState(CircleState::BENCH_ACTIVE, "BENCH_GREEN_MOVE_STICK");
      } else {
        if ((-localZ * 100.0f) < START_MIN_ALTITUDE_CM ||
            (-localZ * 100.0f) > START_MAX_ALTITUDE_CM ||
            hypotf(velocityX, velocityY) > START_MAX_HORIZONTAL_SPEED_M_S ||
            fabsf(velocityZ) > START_MAX_VERTICAL_SPEED_M_S ||
            tiltDeg() > START_MAX_TILT_DEG) {
          beginAltHoldReturn("GUIDED_HOVER_LOST");
          return;
        }
        defineCircleGeometry();
        setState(CircleState::ENTRY_HOLD, "ENTRY_HOLD_3S");
        sendTarget();
      }
    } else if (!isHoverMode() && !fcInGuided()) {
      autonomousControlActive = false;
      forceRedLed = true;
      setState(CircleState::ABORTED, "PILOT_MODE_OVERRIDE");
    } else if (stateElapsedMs >= GUIDED_MODE_TIMEOUT_MS) {
      beginAltHoldReturn("GUIDED_TIMEOUT");
    }
    return;
  }

  if (circleState == CircleState::BENCH_ACTIVE) {
    if (stateElapsedMs >= BENCH_GREEN_MS) beginAltHoldReturn("BENCH_COMPLETE");
    return;
  }

  if (circleState == CircleState::ENTRY_HOLD) {
    targetX = startX; targetY = startY; targetZ = startZ;
    targetVx = 0; targetVy = 0;
    refreshTarget();
    if (stateElapsedMs >= ENTRY_HOLD_MS) {
      circleStartedMs = nowMs;
      orbitObservationStarted = false;
      actualOrbitAngle = 0;
      setState(CircleState::CIRCLE, "CLOCKWISE_CIRCLE_START");
    }
    return;
  }

  if (circleState == CircleState::CIRCLE) {
    static constexpr uint8_t CIRCLE_SEGMENTS = 8;
    static constexpr uint32_t SEGMENT_DURATION_MS = 2500;
    const uint32_t durationMs = SEGMENT_DURATION_MS * CIRCLE_SEGMENTS * CIRCLE_LAPS;
    const uint32_t elapsedMs = nowMs - circleStartedMs;

    calculatePolygonTarget(elapsedMs);
    refreshTarget();
    if (elapsedMs >= durationMs) {
      targetX = startX; targetY = startY; targetZ = startZ;
      targetVx = 0; targetVy = 0;
      setState(CircleState::EXIT_HOLD, "CIRCLE_DONE_EXIT_HOLD_3S");
      sendTarget();
    }
    return;
  }

  if (circleState == CircleState::EXIT_HOLD) {
    targetX = startX; targetY = startY; targetZ = startZ;
    targetVx = 0; targetVy = 0;
    refreshTarget();
    if (stateElapsedMs >= EXIT_HOLD_MS) {
      if (circleVerified()) {
        Serial.println("[CIRCLE] VERIFIED_ONE_OR_MORE_FULL_LAPS");
        beginAltHoldReturn("CIRCLE_COMPLETE_ALT_HOLD");
      } else {
        beginAltHoldReturn("CIRCLE_NOT_VERIFIED_ALT_HOLD");
      }
    }
  }
}

void checkSafety()
{
  if (!(motionActive() || circleState == CircleState::WAIT_GUIDED)) {
    sensorUnsafeSinceMs = 0;
    motionUnsafeSinceMs = 0;
    return;
  }
  if (!fcFresh() || !rcFresh() || fcFailsafe) {
    beginAltHoldReturn("LINK_OR_FC_UNSAFE");
    return;
  }
  if (benchRun) return;
  if (!sensorsReady()) {
    if (sensorUnsafeSinceMs == 0) sensorUnsafeSinceMs = millis();
    if ((uint32_t)(millis() - sensorUnsafeSinceMs) >= BAD_SENSOR_GRACE_MS)
      beginAltHoldReturn("SENSOR_FAIL_ALT_HOLD");
    return;
  }
  sensorUnsafeSinceMs = 0;

  // The circle origin is captured only after a new Guided heartbeat. While
  // waiting, revalidation in updateCircle() checks the live hover conditions;
  // do not compare against the still-uninitialised startZ here.
  if (circleState == CircleState::WAIT_GUIDED) {
    motionUnsafeSinceMs = 0;
    return;
  }

  const bool outsideMotionLimits =
    (-localZ * 100.0f) < FLIGHT_MIN_ALTITUDE_CM ||
    (-localZ * 100.0f) > FLIGHT_MAX_ALTITUDE_CM ||
    fabsf(localZ - startZ) > MAX_HEIGHT_ERROR_M ||
    hypotf(velocityX, velocityY) > FLIGHT_MAX_HORIZONTAL_SPEED_M_S ||
    fabsf(velocityZ) > FLIGHT_MAX_VERTICAL_SPEED_M_S ||
    tiltDeg() > FLIGHT_MAX_TILT_DEG ||
    (circleState == CircleState::CIRCLE &&
     hypotf(localX - targetX, localY - targetY) > MAX_TRACKING_ERROR_M);
  if (!outsideMotionLimits) {
    motionUnsafeSinceMs = 0;
    return;
  }
  if (motionUnsafeSinceMs == 0) motionUnsafeSinceMs = millis();
  if ((uint32_t)(millis() - motionUnsafeSinceMs) >= MOTION_LIMIT_GRACE_MS)
    beginAltHoldReturn("MOTION_LIMIT_ALT_HOLD");
}

void storeRcChannels(const mavlink_rc_channels_t &channels)
{
  rcPwm[0] = channels.chan1_raw; rcPwm[1] = channels.chan2_raw;
  rcPwm[2] = channels.chan3_raw; rcPwm[3] = channels.chan4_raw;
  rcPwm[4] = channels.chan5_raw; rcPwm[5] = channels.chan6_raw;
  rcPwm[6] = channels.chan7_raw; rcPwm[7] = channels.chan8_raw;
  rcPwm[8] = channels.chan9_raw; rcPwm[9] = channels.chan10_raw;
  rcPwm[10] = channels.chan11_raw; rcPwm[11] = channels.chan12_raw;
  rcPwm[12] = channels.chan13_raw; rcPwm[13] = channels.chan14_raw;
  rcPwm[14] = channels.chan15_raw; rcPwm[15] = channels.chan16_raw;
  rcPwm[16] = channels.chan17_raw; rcPwm[17] = channels.chan18_raw;
}

void handleMavlink(const mavlink_message_t &message)
{
  if (message.msgid != MAVLINK_MSG_ID_HEARTBEAT &&
      message.msgid != MAVLINK_MSG_ID_LOCAL_POSITION_NED &&
      message.msgid != MAVLINK_MSG_ID_ATTITUDE &&
      message.msgid != MAVLINK_MSG_ID_VFR_HUD &&
      message.msgid != MAVLINK_MSG_ID_OPTICAL_FLOW &&
      message.msgid != MAVLINK_MSG_ID_DISTANCE_SENSOR &&
      message.msgid != MAVLINK_MSG_ID_RC_CHANNELS &&
      message.msgid != MAVLINK_MSG_ID_SYS_STATUS &&
      message.msgid != MAVLINK_MSG_ID_COMMAND_ACK &&
      message.msgid != MAVLINK_MSG_ID_STATUSTEXT) {
    return;
  }
  switch (message.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
      mavlink_heartbeat_t heartbeat;
      mavlink_msg_heartbeat_decode(&message, &heartbeat);
      
      // Strict filter REMOVED to allow any FC or firmware to connect
      
      if (fcSystemId != 0 && message.sysid != fcSystemId) return;
      fcSystemId = message.sysid;
      fcComponentId = message.compid;
      fcBaseMode = heartbeat.base_mode;
      fcCustomMode = heartbeat.custom_mode;
      lastHeartbeatMs = millis();
      heartbeatSequence++;
      fcFailsafe = heartbeat.system_status == MAV_STATE_CRITICAL ||
                   heartbeat.system_status == MAV_STATE_EMERGENCY ||
                   heartbeat.system_status == MAV_STATE_FLIGHT_TERMINATION;
      if (!telemetryRequested ||
          (uint32_t)(millis() - lastTelemetryRequestMs) >= 10000)
        requestTelemetry();
      break;
    }
    case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
      mavlink_local_position_ned_t position;
      mavlink_msg_local_position_ned_decode(&message, &position);
      positionFinite = isfinite(position.x) && isfinite(position.y) &&
        isfinite(position.z) && isfinite(position.vx) &&
        isfinite(position.vy) && isfinite(position.vz);
      if (!positionFinite) { lastPositionMs = 0; return; }
      if (lastPositionMs && position.time_boot_ms == lastPositionBootMs) return;
      lastPositionBootMs = position.time_boot_ms;
      localX = position.x; localY = position.y; localZ = position.z;
      velocityX = position.vx; velocityY = position.vy; velocityZ = position.vz;
      lastPositionMs = millis();
      observeOrbitPosition();
      break;
    }
    case MAVLINK_MSG_ID_ATTITUDE: {
      mavlink_attitude_t attitude;
      mavlink_msg_attitude_decode(&message, &attitude);
      if (!isfinite(attitude.roll) || !isfinite(attitude.pitch) ||
          !isfinite(attitude.yaw)) { lastAttitudeMs = 0; return; }
      if (lastAttitudeMs && attitude.time_boot_ms == lastAttitudeBootMs) return;
      lastAttitudeBootMs = attitude.time_boot_ms;
      rollRad = attitude.roll;
      pitchRad = attitude.pitch;
      actualYawRad = wrapAngle(attitude.yaw);
      lastAttitudeMs = millis();
      break;
    }
    case MAVLINK_MSG_ID_OPTICAL_FLOW: {
      mavlink_optical_flow_t flow;
      mavlink_msg_optical_flow_decode(&message, &flow);
      flowQuality = flow.quality;
      lastFlowMs = millis();
      break;
    }
    case MAVLINK_MSG_ID_DISTANCE_SENSOR: {
      mavlink_distance_sensor_t range;
      mavlink_msg_distance_sensor_decode(&message, &range);
      if (range.orientation != MAV_SENSOR_ROTATION_PITCH_270) return;
      distanceCm = range.current_distance;
      rangeMinCm = range.min_distance;
      rangeMaxCm = range.max_distance;
      lastRangeMs = millis();
      break;
    }
    case MAVLINK_MSG_ID_RC_CHANNELS: {
      mavlink_rc_channels_t channels;
      mavlink_msg_rc_channels_decode(&message, &channels);
      if (channels.chancount < MODE_SWITCH_CHANNEL) return;
      storeRcChannels(channels);
      lastRcMs = millis();
      evaluateModeSwitchIntervention();
      evaluateStickIntervention();
      break;
    }
    case MAVLINK_MSG_ID_SYS_STATUS: {
      mavlink_sys_status_t sys_status;
      mavlink_msg_sys_status_decode(&message, &sys_status);
      battery_voltage_v = sys_status.voltage_battery / 1000.0f;
      break;
    }
    case MAVLINK_MSG_ID_VFR_HUD: {
      mavlink_vfr_hud_t vfr;
      mavlink_msg_vfr_hud_decode(&message, &vfr);
      baroAlt = vfr.alt;
      break;
    }
    case MAVLINK_MSG_ID_COMMAND_ACK: {
      mavlink_command_ack_t ack;
      mavlink_msg_command_ack_decode(&message, &ack);
      if ((ack.target_system && ack.target_system != XIAO_SYSTEM_ID) ||
          (ack.target_component && ack.target_component != XIAO_COMPONENT_ID)) return;
      Serial.print("[ACK] command="); Serial.print(ack.command);
      Serial.print(" result="); Serial.println(ack.result);
      if (ack.command == MAV_CMD_DO_SET_MODE &&
          ack.result != MAV_RESULT_ACCEPTED && ack.result != MAV_RESULT_IN_PROGRESS) {
        if (circleState == CircleState::WAIT_GUIDED)
          beginAltHoldReturn("GUIDED_REJECTED");
        else if (circleState == CircleState::WAIT_ALT_HOLD)
          Serial.println("[MODE] AltHold rejected; pilot select Stabilize");
      }
      break;
    }
    case MAVLINK_MSG_ID_STATUSTEXT: {
      mavlink_statustext_t statusText;
      mavlink_msg_statustext_decode(&message, &statusText);
      char text[51];
      memcpy(text, statusText.text, 50);
      text[50] = '\0';
      Serial.print("[FC] "); Serial.println(text);
      break;
    }
  }
}

void printStatus()
{
  if (!Serial) return;
  Serial.print("[STATUS] mode="); Serial.print(fcCustomMode);
  Serial.print(" armed="); Serial.print(fcArmed() ? 1 : 0);
  Serial.print(" rc6="); Serial.print(rcPwm[5]);
  Serial.print(" range_cm="); Serial.print(distanceCm);
  Serial.print(" quality="); Serial.print(flowQuality);
  Serial.print(" state="); Serial.print((uint8_t)circleState);
  Serial.print(" trigger="); Serial.print(triggerArmed ? "ready" : "locked");
  Serial.print(" target_xy="); Serial.print(targetX, 2);
  Serial.print(','); Serial.print(targetY, 2);
  Serial.print(" actual_xy="); Serial.print(localX, 2);
  Serial.print(','); Serial.print(localY, 2);
  Serial.print(" orbit_deg="); Serial.println(actualOrbitAngle * 57.2957795f, 1);
}

void setup()
{
  Serial.begin(USB_BAUD_RATE);
  statusLed.begin();
  statusLed.setBrightness(STATUS_LED_BRIGHTNESS);
  statusLed.clear();
  statusLed.show();
  updateLed();

  if (!BLE.begin()) {
    Serial.println("BLE start failed!");
  } else {
    BLE.setLocalName("Drone_XIAO_1");
    BLE.setAdvertisedService(uartService);
    uartService.addCharacteristic(txChar);
    uartService.addCharacteristic(rxChar);
    BLE.addService(uartService);
    BLE.advertise();
    Serial.println("BLE Started!");
  }

  const uint32_t usbWaitStartedMs = millis();
  while (!Serial && (uint32_t)(millis() - usbWaitStartedMs) < 3000) {}
  Serial1.begin(FC_BAUD_RATE);

  Serial.println();
  Serial.println("XIAO regulation horizontal-circle practice v1 started.");
  Serial.println("Separate from judging-video yaw demo. PC/BLE not required in flight.");
#if ENABLE_CIRCLE_FLIGHT == 0
  Serial.println("SAFE DEFAULT: ENABLE_CIRCLE_FLIGHT=0; armed flight is disabled.");
#else
  Serial.println("WARNING: ENABLE_CIRCLE_FLIGHT=1; real circle flight is enabled.");
#endif
  Serial.println("Switch: Stabilize / AltHold / AltHold-trigger. Radius 1.70m, lap 12s.");
  Serial.println("Manual takeoff -> stable AltHold -> lower switch -> Guided circle -> AltHold.");
  Serial.println("Stick >=100us for 100ms -> red LED and AltHold request.");
  Serial.println("No automatic ARM/TAKEOFF/LAND and no motor commands.");
}

void loop()
{
  BLE.poll();

  if (rxChar.written()) {
    String cmd = rxChar.value();
    Serial.print("[BLE_CMD] "); Serial.println(cmd);
    if (cmd == "CIRCLE") {
      if (fcArmed()) startFlightCircle(); else startBenchCircle();
    }
  }

  // 10Hz BLE Telemetry TX
  if (millis() - lastBleSendMs >= 100) {
    lastBleSendMs = millis();
    BLEDevice central = BLE.central();
    if (central && central.connected()) {
      String modeStr = "UNKNOWN";
      if (fcCustomMode == COPTER_MODE_STABILIZE) modeStr = "STB";
      else if (fcCustomMode == COPTER_MODE_ALT_HOLD) modeStr = "ALT";
      else if (fcCustomMode == COPTER_MODE_LOITER) modeStr = "LOI";
      else if (fcCustomMode == COPTER_MODE_LOITER) modeStr = "LOI";
      else if (fcCustomMode == COPTER_MODE_FLOWHOLD) modeStr = "FLW";
      else if (fcCustomMode == COPTER_MODE_GUIDED) modeStr = "GUI";
      
      // timeMs, rollRad, pitchRad, yawRad, X, Y, Alt, state, armed, mode, failsafe, flowQual, rejectReason
      String out = String(millis()) + "," +
                   String(rollRad, 2) + "," + 
                   String(pitchRad, 2) + "," + 
                   String(actualYawRad, 2) + "," + 
                   String(localX, 2) + "," + 
                   String(localY, 2) + "," + 
                   String(-localZ, 2) + "," + 
                   String((uint8_t)circleState) + "," +
                   String(fcArmed() ? 1 : 0) + "," +
                   modeStr + "," +
                   String(fcFailsafe ? 1 : 0) + "," +
                   String(flowQuality) + "," +
                   rejectReason;
      txChar.writeValue(out);
    }
  }

  for (uint16_t bytes = 0; bytes < 512 && Serial1.available() > 0; bytes++) {
    const uint8_t value = Serial1.read();
    if (mavlink_parse_char(MAVLINK_COMM_0, value, &mavMessage, &mavStatus))
      handleMavlink(mavMessage);
  }

  static uint32_t lastCompanionHeartbeatMs = 0;
  if ((uint32_t)(millis() - lastCompanionHeartbeatMs) >= 1000) {
    lastCompanionHeartbeatMs = millis();
    sendCompanionHeartbeat();
  }
  static uint32_t lastStatusMs = 0;
  if ((uint32_t)(millis() - lastStatusMs) >= 1000) {
    lastStatusMs = millis();
    printStatus();
  }

  updateModeSwitchTrigger();
  evaluateModeSwitchIntervention();
  checkSafety();
  updateCircle();
  updateLed();
}
