// 【重要】2026年 飛行ロボコン（ヒコロボ）本番で使用した最終コード（22位獲得！）
#include <Arduino.h>
#include <ArduinoBLE.h>
#include <Adafruit_NeoPixel.h>
#include "src/common/mavlink.h"

// BLE Service and Characteristics (Nordic UART UUIDs)
BLEService uartService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
BLEStringCharacteristic txChar("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", BLENotify, 128);
BLEStringCharacteristic rxChar("6E400002-B5A3-F393-E0A9-E50E24DCCA9E", BLEWriteWithoutResponse | BLEWrite, 20);

#ifndef ENABLE_CIRCLE_FLIGHT
#define ENABLE_CIRCLE_FLIGHT 1
#endif

// --- Maneuver 1: Horizontal Circle (閾ｪ蜍墓ｰｴ蟷ｳ譌句屓) ---
static constexpr float M1_RADIUS = 1.7f;
static constexpr uint32_t M1_LAP_MS = 11000; // 邏・1 m/s (10.6m / 11s)
static constexpr uint8_t M1_LAPS = 2;        // 2蜻ｨ (貅轤ｹ迯ｲ蠕礼畑)
static constexpr uint32_t M1_DURATION_MS = M1_LAP_MS * M1_LAPS;

// --- Maneuver 2: Figure 8 (閾ｪ蜍募・縺ｮ蟄鈴｣幄｡・ ---
// 螟ｧ莨壹Ν繝ｼ繝ｫ縲悟承譌句屓1蜻ｨ 竊・蟾ｦ譌句屓1蜻ｨ縲阪↓蜴ｳ蟇・↓貅匁侠縺励◆謗･蜀・ｻ碁％
static constexpr float M2_RADIUS = 1.7f; 
static constexpr uint32_t M2_LAP_MS = 11000; // 邏・1 m/s
static constexpr uint8_t M2_LAPS = 2;        // 蜿ｳ1蜻ｨ + 蟾ｦ1蜻ｨ
static constexpr uint32_t M2_DURATION_MS = M2_LAP_MS * M2_LAPS;

// --- Maneuver 3: Climbing Circle (閾ｪ蜍穂ｸ頑・譌句屓) ---
// 螟ｧ莨壹Ν繝ｼ繝ｫ貅匁侠・壻ｽ守ｩｺ2蜻ｨ 竊・荳頑・1蜻ｨ 竊・鬮倡ｩｺ2蜻ｨ 縺ｮ蜷郁ｨ・蜻ｨ
static constexpr float M3_RADIUS = 1.7f;
static constexpr float M3_CLIMB_HEIGHT = 2.0f; // 2.0m荳頑・ (遒ｺ螳溘↓3m繝昴・繝ｫ繧定ｶ翫∴繧九◆繧・
static constexpr uint32_t M3_LAP_MS = 11000;   // 邏・1 m/s
static constexpr uint8_t M3_LAPS = 5;          // 蜷郁ｨ・蜻ｨ
static constexpr uint32_t M3_DURATION_MS = M3_LAP_MS * M3_LAPS;

static const uint32_t USB_BAUD_RATE = 115200;
static const uint32_t FC_BAUD_RATE = 115200;
static const uint8_t XIAO_SYSTEM_ID = 201;
static const uint8_t XIAO_COMPONENT_ID = MAV_COMP_ID_ONBOARD_COMPUTER;

static const uint32_t COPTER_MODE_STABILIZE = 0;
static const uint32_t COPTER_MODE_ALT_HOLD = 2;
static const uint32_t COPTER_MODE_LOITER = 5;
static const uint32_t COPTER_MODE_GUIDED = 4;

static const uint8_t MODE_SWITCH_CHANNEL = 6;
static const uint16_t MODE_SWITCH_TRIGGER_MIN_US = 1750;
static const uint16_t MODE_SWITCH_RESET_MAX_US = 1700;
static const uint16_t MODE_SWITCH_STABILIZE_MAX_US = 1300;
static const uint32_t MODE_SWITCH_RESET_CONFIRM_MS = 500;
static const uint32_t MODE_SWITCH_TRIGGER_CONFIRM_MS = 0;

static const uint8_t STATUS_LED_PIN = D0;
static const uint8_t STATUS_LED_BRIGHTNESS = 100;
static const uint32_t LED_HALF_PERIOD_MS = 250;
static const uint32_t LED_REFRESH_INTERVAL_MS = 500;
Adafruit_NeoPixel statusLed(1, STATUS_LED_PIN, NEO_GRB + NEO_KHZ800);

static const uint32_t ENTRY_HOLD_MS = 3000;
static const uint32_t EXIT_HOLD_MS = 3000;
static const uint32_t BENCH_GREEN_MS = 8000;
static const uint32_t TARGET_INTERVAL_MS = 100;
static const uint32_t GUIDED_MODE_TIMEOUT_MS = 5000;
static const uint32_t HEARTBEAT_TIMEOUT_MS = 2500;
static const uint32_t SENSOR_TIMEOUT_MS = 1000;
static const uint32_t RC_TIMEOUT_MS = 500;
static const uint16_t RC_OVERRIDE_THRESHOLD_US = 100;
static const uint32_t RC_OVERRIDE_CONFIRM_MS = 100;
static const uint32_t ALT_HOLD_RETRY_MS = 1200;
static const uint8_t ALT_HOLD_MAX_ATTEMPTS = 3;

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
float battery_voltage_v = 0.0f;
float baroAlt = 0.0f;
String rejectReason = "NONE";
uint32_t lastBleSendMs = 0;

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
float forwardN = 1.0f;
float forwardE = 0.0f;
float rightN = 0.0f;
float rightE = 1.0f;
float targetX = 0.0f;
float targetY = 0.0f;
float targetZ = 0.0f;
float targetVx = 0.0f;
float targetVy = 0.0f;

// NEW: Maneuver Sequence Counter
uint8_t maneuverSequence = 0;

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
  CIRCLE, // Represents the active maneuver state
  EXIT_HOLD,
  WAIT_ALT_HOLD,
  COMPLETE,
  ABORTED,
  RETURN_FAILED
};

CircleState circleState = CircleState::IDLE;

bool fresh(uint32_t timestamp, uint32_t timeoutMs) {
  return timestamp != 0 && (uint32_t)(millis() - timestamp) < timeoutMs;
}

float wrapAngle(float angle) {
  return atan2f(sinf(angle), cosf(angle));
}

bool fcFresh() { return fresh(lastHeartbeatMs, HEARTBEAT_TIMEOUT_MS); }
bool fcArmed() { return (fcBaseMode & MAV_MODE_FLAG_SAFETY_ARMED) != 0; }
bool fcInGuided() { return fcCustomMode == COPTER_MODE_GUIDED; }
bool isHoverMode() { return fcCustomMode == COPTER_MODE_ALT_HOLD || fcCustomMode == COPTER_MODE_LOITER; }

bool rcFresh() {
  if (!fresh(lastRcMs, RC_TIMEOUT_MS)) return false;
  for (uint8_t index = 0; index < 4; index++) {
    if (rcPwm[index] < 800 || rcPwm[index] > 2200) return false;
  }
  const uint16_t switchPwm = rcPwm[MODE_SWITCH_CHANNEL - 1];
  return switchPwm >= 800 && switchPwm <= 2200;
}

bool stateActive() {
  return circleState != CircleState::IDLE &&
         circleState != CircleState::COMPLETE &&
         circleState != CircleState::ABORTED;
}

bool motionActive() {
  return circleState == CircleState::BENCH_ACTIVE ||
         circleState == CircleState::ENTRY_HOLD ||
         circleState == CircleState::CIRCLE ||
         circleState == CircleState::EXIT_HOLD;
}

void updateLed() {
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

void writeMavlink(const mavlink_message_t &message) {
  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &message);
  Serial1.write(buffer, length);
}

void sendCommandLong(uint16_t command, float p1 = 0, float p2 = 0) {
  if (fcSystemId == 0) return;
  if (command != MAV_CMD_DO_SET_MODE && command != MAV_CMD_SET_MESSAGE_INTERVAL) return;
  mavlink_message_t message;
  mavlink_msg_command_long_pack(
    XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &message,
    fcSystemId, fcComponentId, command, 0,
    p1, p2, 0, 0, 0, 0, 0);
  writeMavlink(message);
}

void sendCompanionHeartbeat() {
  mavlink_message_t message;
  mavlink_msg_heartbeat_pack(
    XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &message,
    MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID,
    0, 0, MAV_STATE_ACTIVE);
  writeMavlink(message);
}

void requestTelemetry() {
  mavlink_message_t msg;
  mavlink_msg_request_data_stream_pack(
      XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &msg,
      fcSystemId, fcComponentId, 
      0, 10, 1);
  writeMavlink(msg);
  lastTelemetryRequestMs = millis();
  telemetryRequested = true;
  Serial.println("[REQUEST] Sent REQUEST_DATA_STREAM (ALL, 10Hz)");
}

void sendGuidedMode() {
  sendCommandLong(MAV_CMD_DO_SET_MODE,
                  (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                  (float)COPTER_MODE_GUIDED);
}

void sendHoverMode() {
  sendCommandLong(MAV_CMD_DO_SET_MODE,
                  (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                  (float)COPTER_MODE_LOITER);
}

void setState(CircleState state, const char *label) {
  circleState = state;
  stateStartedMs = millis();
  Serial.print("[CIRCLE] ");
  Serial.println(label);
}

void captureRcBaseline() {
  for (uint8_t index = 0; index < 4; index++) rcBaseline[index] = rcPwm[index];
  rcOverrideCandidateMs = 0;
  Serial.print("[RC BASELINE] ");
  Serial.print(rcBaseline[0]); Serial.print(',');
  Serial.print(rcBaseline[1]); Serial.print(',');
  Serial.print(rcBaseline[2]); Serial.print(',');
  Serial.println(rcBaseline[3]);
}

int8_t movedStickIndex() {
  if (!rcFresh()) return -1;
  for (uint8_t index = 0; index < 4; index++) {
    const uint16_t difference = rcPwm[index] > rcBaseline[index]
      ? rcPwm[index] - rcBaseline[index]
      : rcBaseline[index] - rcPwm[index];
    if (difference >= RC_OVERRIDE_THRESHOLD_US) return (int8_t)index;
  }
  return -1;
}

void beginAltHoldReturn(const char *reason) {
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

void evaluateStickIntervention() {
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

bool startConditionsReady() {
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
  
  // ALL OTHER SAFETY CHECKS REMOVED (TRUST THE PILOT)
  rejectReason = "NONE";
  return true;
}

bool benchConditionsReady() {
  if (!fcFresh() || !rcFresh() || fcFailsafe) return false;
  if (fcArmed() || !isHoverMode()) return false;
  return true; // No constraints for bench run either!
}

void startFlightCircle() {
  if (!startConditionsReady()) {
    triggerArmed = false;
    triggerHighSinceMs = 0;
    return;
  }
  
  // ADVANCE MANEUVER SEQUENCE (1->2->3->1...)
  maneuverSequence++;
  if (maneuverSequence > 3) maneuverSequence = 1;
  
  benchRun = false;
  autonomousControlActive = false;
  forceRedLed = false;
  sensorUnsafeSinceMs = 0;
  motionUnsafeSinceMs = 0;
  captureRcBaseline();
  modeRequestSequence = heartbeatSequence;
  sendGuidedMode();
  
  String label = "GUIDED_REQUESTED_SEQ_" + String(maneuverSequence);
  setState(CircleState::WAIT_GUIDED, label.c_str());
}

void startBenchCircle() {
  if (!benchConditionsReady()) {
    Serial.println("[BENCH REJECT] disarmed AltHold, fresh RC/FC required");
    triggerArmed = false;
    triggerHighSinceMs = 0;
    return;
  }
  
  // ADVANCE MANEUVER SEQUENCE (1->2->3->1...)
  maneuverSequence++;
  if (maneuverSequence > 3) maneuverSequence = 1;

  benchRun = true;
  autonomousControlActive = false;
  forceRedLed = false;
  captureRcBaseline();
  modeRequestSequence = heartbeatSequence;
  sendGuidedMode();
  
  String label = "BENCH_GUIDED_REQUESTED_SEQ_" + String(maneuverSequence);
  setState(CircleState::WAIT_GUIDED, label.c_str());
}

void updateModeSwitchTrigger() {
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
  if (modePwm < MODE_SWITCH_TRIGGER_MIN_US || !triggerArmed || !isHoverMode()) {
    triggerHighSinceMs = 0;
    return;
  }
  if (triggerHighSinceMs == 0) {
    triggerHighSinceMs = millis();
    return;
  }
  if ((uint32_t)(millis() - triggerHighSinceMs) < MODE_SWITCH_TRIGGER_CONFIRM_MS) return;
  if (fcArmed()) startFlightCircle(); else startBenchCircle();
}

void evaluateModeSwitchIntervention() {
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

void defineManeuverGeometry() {
  startX = localX;
  startY = localY;
  startZ = localZ; // Base altitude exactly at the moment of entry!
  initialYawRad = actualYawRad;
  forwardN = cosf(initialYawRad);
  forwardE = sinf(initialYawRad);
  rightN = -sinf(initialYawRad);
  rightE = cosf(initialYawRad);
  
  targetX = startX;
  targetY = startY;
  targetZ = startZ;
  targetVx = 0;
  targetVy = 0;
  
  Serial.print("[GEOMETRY] Sequence="); Serial.println(maneuverSequence);
}

void calculateManeuverTarget(uint32_t elapsedMs) {
  float deltaForward = 0.0f;
  float deltaRight = 0.0f;
  float targetZLocal = startZ;
  
  if (maneuverSequence == 1) { 
    // 1: Horizontal Circle (豌ｴ蟷ｳ譌句屓) - 2 Laps
    float progress = (float)elapsedMs / M1_LAP_MS;
    float theta = 2.0f * PI * progress;
    deltaForward = M1_RADIUS * sinf(theta);
    deltaRight   = M1_RADIUS - M1_RADIUS * cosf(theta); // Start at origin, circle right
  } 
  else if (maneuverSequence == 2) { 
    // 2: Figure 8 (閾ｪ蜍募・縺ｮ蟄鈴｣幄｡・ - Rule compliant: 1 Right Circle, then 1 Left Circle
    float progress = (float)elapsedMs / M2_LAP_MS;
    if (progress < 1.0f) {
      // 1蜻ｨ逶ｮ・壼承譌句屓 (譎りｨ亥屓繧・
      float theta = 2.0f * PI * progress;
      deltaForward = M2_RADIUS * sinf(theta);
      deltaRight   = M2_RADIUS - M2_RADIUS * cosf(theta);
    } else {
      // 2蜻ｨ逶ｮ・壼ｷｦ譌句屓 (蜿肴凾險亥屓繧・
      float theta = 2.0f * PI * (progress - 1.0f); // 0 to 2*PI
      deltaForward = M2_RADIUS * sinf(theta);
      deltaRight   = -M2_RADIUS + M2_RADIUS * cosf(theta); // Start at origin, circle left
    }
  } 
  else if (maneuverSequence == 3) { 
    // 3: Climbing Circle (閾ｪ蜍穂ｸ頑・譌句屓) - Rule compliant: 5 Laps
    float progressTotalLap = (float)elapsedMs / M3_LAP_MS;
    float theta = 2.0f * PI * progressTotalLap;
    deltaForward = M3_RADIUS * sinf(theta);
    deltaRight   = M3_RADIUS - M3_RADIUS * cosf(theta);
    
    // Altitude logic based on rules (NED Z is negative upwards)
    if (progressTotalLap <= 2.0f) {
      // Laps 1-2: Stay low (below 3m)
      targetZLocal = startZ;
    } else if (progressTotalLap <= 3.0f) {
      // Lap 3: Spiral climb to cross the 3m mark
      float climbProgress = progressTotalLap - 2.0f; // 0.0 to 1.0
      targetZLocal = startZ - (M3_CLIMB_HEIGHT * climbProgress);
    } else {
      // Laps 4-5: Stay high (above 3m)
      targetZLocal = startZ - M3_CLIMB_HEIGHT;
    }
  }
  
  // Transform Local Forward/Right to global NED N/E based on entry heading
  targetX = startX + deltaForward * forwardN + deltaRight * rightN;
  targetY = startY + deltaForward * forwardE + deltaRight * rightE;
  targetZ = targetZLocal;
  
  targetVx = 0.0f;
  targetVy = 0.0f;
}

void sendTarget() {
  if (benchRun || !fcFresh() || !fcArmed() || !fcInGuided() ||
      !rcFresh() || !autonomousControlActive ||
      !motionActive() || rcOverrideCandidateMs != 0) return;
  mavlink_message_t message;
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

void refreshTarget() {
  if ((uint32_t)(millis() - lastTargetMs) >= TARGET_INTERVAL_MS) sendTarget();
}

void updateCircle() {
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
    if (heartbeatSequence != modeRequestSequence && isHoverMode()) {
      autonomousControlActive = false;
      benchRun = false;
      forceRedLed = true;
      setState(CircleState::COMPLETE, "ALT_HOLD_CONFIRMED");
    } else if (heartbeatSequence != modeRequestSequence && !fcInGuided() && !isHoverMode()) {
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
        Serial.println("[MANEUVER] retrying AltHold; no LAND fallback");
      } else {
        setState(CircleState::RETURN_FAILED, "RETURN_UNCONFIRMED_PILOT_REQUIRED");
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
      if (!rcFresh()) {
        beginAltHoldReturn("GUIDED_ADMISSION_LOST");
        return;
      }
      autonomousControlActive = true;
      if (benchRun) {
        setState(CircleState::BENCH_ACTIVE, "BENCH_GREEN_MOVE_STICK");
      } else {
        defineManeuverGeometry();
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
      setState(CircleState::CIRCLE, "MANEUVER_START");
    }
    return;
  }

  if (circleState == CircleState::CIRCLE) {
    const uint32_t elapsedMs = nowMs - circleStartedMs;
    calculateManeuverTarget(elapsedMs);
    refreshTarget();
    
    uint32_t maxDuration = 0;
    if (maneuverSequence == 1) maxDuration = M1_DURATION_MS;
    else if (maneuverSequence == 2) maxDuration = M2_DURATION_MS;
    else if (maneuverSequence == 3) maxDuration = M3_DURATION_MS;
    
    if (elapsedMs >= maxDuration) {
      // 蜍穂ｽ懷ｮ御ｺ・よ怙蠕後・菴咲ｽｮ繧堤ｶｭ謖√＠縺ｪ縺後ｉ邨ゆｺ・ｾ・ｩ溽憾諷九∈縲・      setState(CircleState::EXIT_HOLD, "MANEUVER_DONE_EXIT_HOLD_3S");
      sendTarget();
    }
    return;
  }

  if (circleState == CircleState::EXIT_HOLD) {
    // 邨ゆｺ・ｽ咲ｽｮ繧堤ｶｭ謖・    refreshTarget();
    if (stateElapsedMs >= EXIT_HOLD_MS) {
      beginAltHoldReturn("MANEUVER_COMPLETE_ALT_HOLD");
    }
  }
}

void checkSafety() {
  if (!(motionActive() || circleState == CircleState::WAIT_GUIDED)) {
    sensorUnsafeSinceMs = 0;
    motionUnsafeSinceMs = 0;
    return;
  }
  if (!fcFresh() || !rcFresh() || fcFailsafe) {
    beginAltHoldReturn("LINK_OR_FC_UNSAFE");
    return;
  }
  // Trust the pilot! No motion limits or sensor limits applied during maneuver.
  sensorUnsafeSinceMs = 0;
  motionUnsafeSinceMs = 0;
}

void storeRcChannels(const mavlink_rc_channels_t &channels) {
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

void handleMavlink(const mavlink_message_t &message) {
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

void printStatus() {
  if (!Serial) return;
  Serial.print("[STATUS] seq="); Serial.print(maneuverSequence);
  Serial.print(" mode="); Serial.print(fcCustomMode);
  Serial.print(" armed="); Serial.print(fcArmed() ? 1 : 0);
  Serial.print(" state="); Serial.print((uint8_t)circleState);
  Serial.print(" trigger="); Serial.print(triggerArmed ? "ready" : "locked");
  Serial.print(" target_xy="); Serial.print(targetX, 2);
  Serial.print(','); Serial.print(targetY, 2);
  Serial.print(" target_z="); Serial.print(targetZ, 2);
  Serial.print(" actual_xy="); Serial.print(localX, 2);
  Serial.print(','); Serial.println(localY, 2);
}

void setup() {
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
  Serial.println("XIAO Maneuver Sequence started (Competition Rules Compliant).");
  Serial.println("WARNING: ALL SAFETY CHECKS REMOVED. Pilot trust enabled.");
  Serial.println("Seq 1: Horizontal Circle (2 Laps)");
  Serial.println("Seq 2: Figure 8 (Right 1 Lap -> Left 1 Lap)");
  Serial.println("Seq 3: Climbing Circle (Low 2 Laps -> Climb 1 Lap -> High 2 Laps)");
}

void loop() {
  BLE.poll();
  if (rxChar.written()) {
    String cmd = rxChar.value();
    Serial.print("[BLE_CMD] "); Serial.println(cmd);
    if (cmd == "CIRCLE") {
      if (fcArmed()) startFlightCircle(); else startBenchCircle();
    }
  }

  if (millis() - lastBleSendMs >= 100) {
    lastBleSendMs = millis();
    BLEDevice central = BLE.central();
    if (central && central.connected()) {
      String modeStr = "UNKNOWN";
      if (fcCustomMode == COPTER_MODE_STABILIZE) modeStr = "STB";
      else if (fcCustomMode == COPTER_MODE_ALT_HOLD) modeStr = "ALT";
      else if (fcCustomMode == COPTER_MODE_LOITER) modeStr = "LOI";
      else if (fcCustomMode == COPTER_MODE_GUIDED) modeStr = "GUI";
      
      String out = String(millis()) + "," +
                   String(maneuverSequence) + "," + 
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

