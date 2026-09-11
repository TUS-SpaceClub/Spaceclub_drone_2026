#include <Arduino.h>
#include <ArduinoBLE.h>
#include <Adafruit_NeoPixel.h>
#include <MAVLink_common.h>

// ================================================================
// STAGED SAFETY SWITCHES
// GUIDED test: permits only a disarmed mode change to GUIDED.
// Flight commands: permits ARM, TAKEOFF, MOVE, LAND and DISARM.
// ================================================================
#define ENABLE_GUIDED_MODE_TEST 1
#define ENABLE_FLIGHT_COMMANDS 0
// Airborne judging demo. This never arms or takes off automatically.
#define ENABLE_HANDS_OFF_DEMO 1

// Change this four-digit code before enabling flight commands.
static const char UNLOCK_CODE[] = "7352";

static const uint32_t USB_BAUD_RATE = 115200;
static const uint32_t FC_BAUD_RATE = 115200;
static const uint8_t XIAO_SYSTEM_ID = 200;
static const uint8_t XIAO_COMPONENT_ID = MAV_COMP_ID_ONBOARD_COMPUTER;

// ArduCopter custom mode numbers.
static const uint32_t COPTER_MODE_AUTO_VALUE = 3;
static const uint32_t COPTER_MODE_GUIDED_VALUE = 4;
static const uint32_t COPTER_MODE_ALT_HOLD_VALUE = 2;
static const uint32_t COPTER_MODE_LAND_VALUE = 9;

// External WS2812B status LED on XIAO D0.
static const uint8_t STATUS_LED_PIN = D0;
static const uint8_t STATUS_LED_COUNT = 1;
static const uint8_t STATUS_LED_BRIGHTNESS = 100;
// 250 ms ON + 250 ms OFF = two complete flashes per second (2 Hz).
static const uint32_t STATUS_LED_HALF_PERIOD_MS = 250;

Adafruit_NeoPixel statusLed(
  STATUS_LED_COUNT,
  STATUS_LED_PIN,
  NEO_GRB + NEO_KHZ800
);

// Conservative indoor prototype limits.
static const float MIN_TAKEOFF_ALT_M = 0.30f;
static const float MAX_TAKEOFF_ALT_M = 1.00f;
static const float MAX_HORIZONTAL_OFFSET_M = 1.00f;
static const float MAX_VERTICAL_OFFSET_M = 0.50f;
static const uint8_t MIN_FLOW_QUALITY = 30;

static const uint32_t FC_HEARTBEAT_TIMEOUT_MS = 2500;
static const uint32_t POSITION_TIMEOUT_MS = 1000;
static const uint32_t FLOW_TIMEOUT_MS = 1000;
static const uint32_t RANGE_TIMEOUT_MS = 1000;
static const uint32_t BAD_SENSOR_GRACE_MS = 1500;

// RC manual-intervention detection. This assumes the usual ArduCopter
// mapping: CH1=roll, CH2=pitch, CH3=throttle, CH4=yaw.
static const uint32_t RC_INPUT_TIMEOUT_MS = 500;
static const uint16_t RC_OVERRIDE_THRESHOLD_US = 100;
static const uint32_t RC_OVERRIDE_CONFIRM_MS = 100;
static const uint32_t RC_OVERRIDE_RETRY_MS = 400;
static const uint8_t RC_OVERRIDE_MAX_ATTEMPTS = 3;

// Hands-off judging demo: begin from a stable manual AltHold hover, keep the
// captured position, yaw right/left, then return control in AltHold.
static const uint16_t DEMO_AIRBORNE_MIN_CM = 40;
static const uint16_t DEMO_AIRBORNE_MAX_CM = 120;
static const float DEMO_MAX_HORIZONTAL_SPEED_M_S = 0.40f;
static const float DEMO_MAX_VERTICAL_SPEED_M_S = 0.25f;
static const float DEMO_YAW_ANGLE_DEG = 35.0f;
// 35 degrees at 7 deg/s takes about 5 seconds.
static const float DEMO_YAW_RATE_DEG_S = 7.0f;
static const uint32_t DEMO_FIRST_HOVER_MS = 5000;
static const uint32_t DEMO_RIGHT_TURN_MS = 5000;
static const uint32_t DEMO_LEFT_TURN_MS = 5000;
// The separate hands-off judging clip does not require one minute of flight.
static const uint32_t DEMO_AIRBORNE_DURATION_MS = 20000;
static const uint32_t DEMO_MODE_TIMEOUT_MS = 5000;
static const uint32_t DEMO_HOLD_TARGET_INTERVAL_MS = 500;

// Nordic UART Service (NUS)
BLEService uartService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
BLEStringCharacteristic rxCharacteristic(
  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E",
  BLEWrite | BLEWriteWithoutResponse,
  32
);
BLECharacteristic txCharacteristic(
  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E",
  BLENotify,
  20
);

mavlink_message_t mavMessage;
mavlink_status_t mavStatus;

uint8_t fcSystemId = 0;
uint8_t fcComponentId = 0;
uint8_t fcBaseMode = 0;
uint32_t fcCustomMode = 0;

float localX = 0.0f;
float localY = 0.0f;
float localZ = 0.0f;
float velocityX = 0.0f;
float velocityY = 0.0f;
float velocityZ = 0.0f;
float flowCompX = 0.0f;
float flowCompY = 0.0f;
uint8_t flowQuality = 0;
uint16_t distanceCm = 0;
uint16_t rangeMinCm = 0;
uint16_t rangeMaxCm = 0;

uint32_t lastHeartbeatMs = 0;
uint32_t lastPositionMs = 0;
uint32_t lastFlowMs = 0;
uint32_t lastRangeMs = 0;
uint32_t lastRcChannelsMs = 0;
uint32_t lastTelemetryRequestMs = 0;
uint32_t unsafeSinceMs = 0;
uint32_t rcOverrideCandidateMs = 0;
uint32_t manualOverrideRequestMs = 0;

uint16_t rcStickPwm[4] = {1500, 1500, 1000, 1500};
uint16_t rcBaselinePwm[4] = {1500, 1500, 1000, 1500};

bool bleConnected = false;
bool telemetryRequested = false;
bool sessionUnlocked = false;
bool autonomousControlActive = false;
bool failsafeTriggered = false;
bool rcBaselineValid = false;
bool manualInterventionLatched = false;
bool manualOverridePending = false;
bool forceRedLed = false;
bool benchOverrideActive = false;
uint8_t manualOverrideAttempts = 0;
uint8_t renderedLedState = 255;

enum class DemoState : uint8_t {
  IDLE,
  BENCH_WAIT_GUIDED,
  BENCH_ACTIVE,
  WAIT_GUIDED,
  HOVER_STABLE,
  HOLD_RIGHT,
  HOLD_LEFT,
  FINAL_HOVER,
  WAIT_ALT_HOLD,
  LANDING,
  COMPLETE,
  ABORTED
};

DemoState demoState = DemoState::IDLE;
uint32_t demoStateStartedMs = 0;
uint32_t demoAirborneStartedMs = 0;
uint32_t lastDemoDisarmRequestMs = 0;
uint32_t lastDemoHoldTargetMs = 0;
float demoHoldX = 0.0f;
float demoHoldY = 0.0f;
float demoHoldZ = 0.0f;

bool elapsedLessThan(uint32_t timestamp, uint32_t limitMs)
{
  return timestamp != 0 && (uint32_t)(millis() - timestamp) < limitMs;
}

bool fcFresh()
{
  return elapsedLessThan(lastHeartbeatMs, FC_HEARTBEAT_TIMEOUT_MS);
}

bool positionFresh()
{
  return elapsedLessThan(lastPositionMs, POSITION_TIMEOUT_MS);
}

bool flowFreshAndUsable()
{
  return elapsedLessThan(lastFlowMs, FLOW_TIMEOUT_MS) &&
         flowQuality >= MIN_FLOW_QUALITY;
}

bool rangeFreshAndValid()
{
  if (!elapsedLessThan(lastRangeMs, RANGE_TIMEOUT_MS)) {
    return false;
  }

  if (rangeMinCm == 0 || rangeMaxCm == 0) {
    return distanceCm > 0;
  }

  return distanceCm >= rangeMinCm && distanceCm <= rangeMaxCm;
}

bool rcInputFresh()
{
  if (!elapsedLessThan(lastRcChannelsMs, RC_INPUT_TIMEOUT_MS)) {
    return false;
  }

  for (uint8_t index = 0; index < 4; index++) {
    if (rcStickPwm[index] < 800 || rcStickPwm[index] > 2200) {
      return false;
    }
  }
  return true;
}

bool fcArmed()
{
  return (fcBaseMode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
}

bool fcInGuided()
{
  return fcCustomMode == COPTER_MODE_GUIDED_VALUE;
}

bool fcInAuto()
{
  return fcCustomMode == COPTER_MODE_AUTO_VALUE;
}

bool autonomousCommandsEnabled()
{
  return ENABLE_FLIGHT_COMMANDS || ENABLE_HANDS_OFF_DEMO;
}

bool demoIsRunning()
{
  return demoState != DemoState::IDLE &&
         demoState != DemoState::COMPLETE &&
         demoState != DemoState::ABORTED;
}

void updateStatusLed()
{
  // State 0: off, 1: solid red, 2: green.
  uint8_t desiredState = 1;

  if (!forceRedLed && !manualInterventionLatched &&
      fcFresh() && (fcInGuided() || fcInAuto())) {
    const bool greenOn =
      ((millis() / STATUS_LED_HALF_PERIOD_MS) % 2U) == 0U;
    desiredState = greenOn ? 2 : 0;
  }

  if (desiredState == renderedLedState) {
    return;
  }

  renderedLedState = desiredState;
  if (desiredState == 1) {
    statusLed.setPixelColor(0, statusLed.Color(255, 0, 0));
  } else if (desiredState == 2) {
    statusLed.setPixelColor(0, statusLed.Color(0, 255, 0));
  } else {
    statusLed.setPixelColor(0, 0);
  }
  statusLed.show();
}

bool sensorsReady()
{
  return fcFresh() && positionFresh() &&
         flowFreshAndUsable() && rangeFreshAndValid();
}

void writeMavlinkMessage(const mavlink_message_t &message)
{
  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  uint16_t length = mavlink_msg_to_send_buffer(buffer, &message);
  Serial1.write(buffer, length);
}

void sendTextPacket(const String &text)
{
  if (!bleConnected || !txCharacteristic.subscribed()) {
    return;
  }

  uint8_t length = min((int)text.length(), 20);
  txCharacteristic.writeValue(
    reinterpret_cast<const uint8_t *>(text.c_str()), length
  );
}

void sendFloat3Packet(uint8_t packetType, float a, float b, float c)
{
  if (!bleConnected || !txCharacteristic.subscribed()) {
    return;
  }

  uint8_t packet[13];
  packet[0] = packetType;
  memcpy(packet + 1, &a, sizeof(float));
  memcpy(packet + 5, &b, sizeof(float));
  memcpy(packet + 9, &c, sizeof(float));
  txCharacteristic.writeValue(packet, sizeof(packet));
}

void sendDistancePacket()
{
  if (!bleConnected || !txCharacteristic.subscribed()) {
    return;
  }

  uint8_t packet[3] = {
    'D',
    (uint8_t)(distanceCm & 0xFF),
    (uint8_t)((distanceCm >> 8) & 0xFF)
  };
  txCharacteristic.writeValue(packet, sizeof(packet));
}

void sendFlowPacket()
{
  if (!bleConnected || !txCharacteristic.subscribed()) {
    return;
  }

  uint8_t packet[10];
  packet[0] = 'F';
  memcpy(packet + 1, &flowCompX, sizeof(float));
  memcpy(packet + 5, &flowCompY, sizeof(float));
  packet[9] = flowQuality;
  txCharacteristic.writeValue(packet, sizeof(packet));
}

void sendStatusPacket()
{
  if (!bleConnected || !txCharacteristic.subscribed()) {
    return;
  }

  uint16_t flags = 0;
  if (fcFresh()) flags |= (1U << 0);
  if (positionFresh()) flags |= (1U << 1);
  if (flowFreshAndUsable()) flags |= (1U << 2);
  if (rangeFreshAndValid()) flags |= (1U << 3);
  if (fcArmed()) flags |= (1U << 4);
  if (sessionUnlocked) flags |= (1U << 5);
  if (autonomousCommandsEnabled()) flags |= (1U << 6);
  if (autonomousControlActive) flags |= (1U << 7);
  if (fcInGuided()) flags |= (1U << 8);
  if (ENABLE_HANDS_OFF_DEMO) flags |= (1U << 9);
  if (demoIsRunning()) flags |= (1U << 10);
  if (rcInputFresh()) flags |= (1U << 11);
  if (manualInterventionLatched) flags |= (1U << 12);

  uint8_t packet[10];
  packet[0] = 'S';
  memcpy(packet + 1, &flags, sizeof(flags));
  memcpy(packet + 3, &fcCustomMode, sizeof(fcCustomMode));
  memcpy(packet + 7, &distanceCm, sizeof(distanceCm));
  packet[9] = flowQuality;
  txCharacteristic.writeValue(packet, sizeof(packet));
}

void sendCommandLong(
  uint16_t command,
  float p1 = 0, float p2 = 0, float p3 = 0, float p4 = 0,
  float p5 = 0, float p6 = 0, float p7 = 0)
{
  if (fcSystemId == 0) {
    return;
  }

  mavlink_message_t message;
  mavlink_msg_command_long_pack(
    XIAO_SYSTEM_ID,
    XIAO_COMPONENT_ID,
    &message,
    fcSystemId,
    fcComponentId,
    command,
    0,
    p1, p2, p3, p4, p5, p6, p7
  );
  writeMavlinkMessage(message);
}

void requestMessageInterval(uint32_t messageId, uint32_t intervalUs)
{
  sendCommandLong(
    MAV_CMD_SET_MESSAGE_INTERVAL,
    (float)messageId,
    (float)intervalUs
  );
}

void requestTelemetry()
{
  requestMessageInterval(MAVLINK_MSG_ID_LOCAL_POSITION_NED, 200000);
  requestMessageInterval(MAVLINK_MSG_ID_OPTICAL_FLOW, 200000);
  requestMessageInterval(MAVLINK_MSG_ID_DISTANCE_SENSOR, 200000);
  requestMessageInterval(MAVLINK_MSG_ID_RC_CHANNELS, 50000);
  lastTelemetryRequestMs = millis();
  telemetryRequested = true;
  Serial.println("[REQUEST] position/flow/distance at 5 Hz, RC at 20 Hz");
}

void sendCompanionHeartbeat()
{
  mavlink_message_t message;
  mavlink_msg_heartbeat_pack(
    XIAO_SYSTEM_ID,
    XIAO_COMPONENT_ID,
    &message,
    MAV_TYPE_ONBOARD_CONTROLLER,
    MAV_AUTOPILOT_INVALID,
    0,
    0,
    MAV_STATE_ACTIVE
  );
  writeMavlinkMessage(message);
}

void sendGuidedMode()
{
  sendCommandLong(
    MAV_CMD_DO_SET_MODE,
    (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    (float)COPTER_MODE_GUIDED_VALUE
  );
}

void sendAltHoldMode()
{
  sendCommandLong(
    MAV_CMD_DO_SET_MODE,
    (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    (float)COPTER_MODE_ALT_HOLD_VALUE
  );
}

void sendLand()
{
  sendCommandLong(MAV_CMD_NAV_LAND);
  autonomousControlActive = false;
  Serial.println("[CONTROL] LAND sent");
}

void sendRelativePositionTarget(uint8_t frame, float x, float y, float up)
{
  mavlink_message_t message;
  const uint16_t positionOnlyMask = 3576;

  // MAVLink LOCAL_NED uses positive Z downward, while the BLE command uses
  // positive 'up' for readability. Therefore z = -up.
  mavlink_msg_set_position_target_local_ned_pack(
    XIAO_SYSTEM_ID,
    XIAO_COMPONENT_ID,
    &message,
    millis(),
    fcSystemId,
    fcComponentId,
    frame,
    positionOnlyMask,
    x, y, -up,
    0, 0, 0,
    0, 0, 0,
    0, 0
  );
  writeMavlinkMessage(message);
  autonomousControlActive = true;
}

void sendLocalPositionTarget(float north, float east, float down)
{
  mavlink_message_t message;
  const uint16_t positionOnlyMask = 3576;

  mavlink_msg_set_position_target_local_ned_pack(
    XIAO_SYSTEM_ID,
    XIAO_COMPONENT_ID,
    &message,
    millis(),
    fcSystemId,
    fcComponentId,
    MAV_FRAME_LOCAL_NED,
    positionOnlyMask,
    north, east, down,
    0, 0, 0,
    0, 0, 0,
    0, 0
  );
  writeMavlinkMessage(message);
  autonomousControlActive = true;
}

void refreshDemoHoldTarget()
{
  if ((uint32_t)(millis() - lastDemoHoldTargetMs) <
      DEMO_HOLD_TARGET_INTERVAL_MS) {
    return;
  }

  lastDemoHoldTargetMs = millis();
  sendLocalPositionTarget(demoHoldX, demoHoldY, demoHoldZ);
}

void sendRelativeYaw(float angleDegrees, float direction, float yawRateDegS)
{
  sendCommandLong(
    MAV_CMD_CONDITION_YAW,
    angleDegrees,
    yawRateDegS,
    direction,
    1.0f
  );
  autonomousControlActive = true;
}

String commandField(const String &command, int fieldIndex)
{
  int start = 0;
  for (int index = 0; index < fieldIndex; index++) {
    start = command.indexOf(',', start);
    if (start < 0) return "";
    start++;
  }

  int end = command.indexOf(',', start);
  if (end < 0) end = command.length();
  return command.substring(start, end);
}

bool parseFloatField(const String &command, int index, float &result)
{
  String field = commandField(command, index);
  if (field.length() == 0) return false;

  char *endPointer = nullptr;
  result = strtof(field.c_str(), &endPointer);
  return endPointer != field.c_str() && *endPointer == '\0' && isfinite(result);
}

void rejectCommand(const char *reason)
{
  String reply = "A,REJECT,";
  reply += reason;
  sendTextPacket(reply);
  Serial.print("[REJECT] ");
  Serial.println(reason);
}

bool requireFlightPermission()
{
  if (!ENABLE_FLIGHT_COMMANDS) {
    rejectCommand("DISABLED");
    return false;
  }
  if (!sessionUnlocked) {
    rejectCommand("LOCKED");
    return false;
  }
  if (!sensorsReady()) {
    rejectCommand("SENSORS");
    return false;
  }
  return true;
}

bool requireGuidedTestPermission()
{
  if (!ENABLE_GUIDED_MODE_TEST && !ENABLE_FLIGHT_COMMANDS) {
    rejectCommand("DISABLED");
    return false;
  }
  if (!sessionUnlocked) {
    rejectCommand("LOCKED");
    return false;
  }
  if (!sensorsReady()) {
    rejectCommand("SENSORS");
    return false;
  }
  return true;
}

bool probablyLanded()
{
  return rangeFreshAndValid() && distanceCm <= 20 &&
         fabsf(velocityX) < 0.10f &&
         fabsf(velocityY) < 0.10f &&
         fabsf(velocityZ) < 0.10f;
}

void setDemoState(DemoState state, const char *label)
{
  demoState = state;
  demoStateStartedMs = millis();

  String reply = "A,DEMO,";
  reply += label;
  sendTextPacket(reply);
  Serial.print("[DEMO] ");
  Serial.println(label);
}

void captureRcBaseline()
{
  for (uint8_t index = 0; index < 4; index++) {
    rcBaselinePwm[index] = rcStickPwm[index];
  }
  rcBaselineValid = true;
  rcOverrideCandidateMs = 0;

  Serial.print("[RC BASELINE] roll=");
  Serial.print(rcBaselinePwm[0]);
  Serial.print(" pitch=");
  Serial.print(rcBaselinePwm[1]);
  Serial.print(" throttle=");
  Serial.print(rcBaselinePwm[2]);
  Serial.print(" yaw=");
  Serial.println(rcBaselinePwm[3]);
}

int8_t movedRcStickIndex()
{
  if (!rcBaselineValid || !rcInputFresh()) {
    return -1;
  }

  for (uint8_t index = 0; index < 4; index++) {
    const uint16_t difference =
      rcStickPwm[index] > rcBaselinePwm[index]
        ? rcStickPwm[index] - rcBaselinePwm[index]
        : rcBaselinePwm[index] - rcStickPwm[index];
    if (difference >= RC_OVERRIDE_THRESHOLD_US) {
      return (int8_t)index;
    }
  }
  return -1;
}

void triggerRcManualIntervention(uint8_t channelIndex)
{
  if (manualInterventionLatched) {
    return;
  }

  manualInterventionLatched = true;
  forceRedLed = true;
  manualOverridePending = true;
  manualOverrideAttempts = 1;
  manualOverrideRequestMs = millis();
  sessionUnlocked = false;

  // Turn red immediately instead of waiting for the next FC heartbeat.
  renderedLedState = 255;
  updateStatusLed();

  sendAltHoldMode();
  setDemoState(DemoState::ABORTED, "RC_OVERRIDE_ALT_HOLD");
  Serial.print("[RC OVERRIDE] stick channel ");
  Serial.print(channelIndex + 1);
  Serial.println(" moved: AltHold requested, LED forced red");
}

void evaluateRcManualIntervention()
{
  if (!demoIsRunning() || (!fcArmed() && !benchOverrideActive) ||
      !autonomousControlActive || manualInterventionLatched) {
    rcOverrideCandidateMs = 0;
    return;
  }

  const int8_t movedIndex = movedRcStickIndex();
  if (movedIndex < 0) {
    rcOverrideCandidateMs = 0;
    return;
  }

  const uint32_t nowMs = millis();
  if (rcOverrideCandidateMs == 0) {
    rcOverrideCandidateMs = nowMs;
    return;
  }

  if ((uint32_t)(nowMs - rcOverrideCandidateMs) >=
      RC_OVERRIDE_CONFIRM_MS) {
    triggerRcManualIntervention((uint8_t)movedIndex);
  }
}

void updateManualOverrideTransition()
{
  if (!manualOverridePending) {
    return;
  }

  if ((!fcArmed() && !benchOverrideActive) ||
      (!fcInGuided() && !fcInAuto())) {
    manualOverridePending = false;
    autonomousControlActive = false;
    benchOverrideActive = false;
    if (fcCustomMode == COPTER_MODE_ALT_HOLD_VALUE) {
      sendTextPacket("A,MANUAL,ALT_HOLD_CONFIRMED");
      Serial.println("[RC OVERRIDE] AltHold confirmed");
    } else {
      sendTextPacket("A,MANUAL,MODE_CONFIRMED");
      Serial.println("[RC OVERRIDE] pilot-selected manual mode confirmed");
    }
    return;
  }

  if ((uint32_t)(millis() - manualOverrideRequestMs) <
      RC_OVERRIDE_RETRY_MS) {
    return;
  }

  if (manualOverrideAttempts < RC_OVERRIDE_MAX_ATTEMPTS) {
    manualOverrideAttempts++;
    manualOverrideRequestMs = millis();
    sendAltHoldMode();
    Serial.println("[RC OVERRIDE] retrying AltHold request");
    return;
  }

  if (benchOverrideActive) {
    manualOverridePending = false;
    autonomousControlActive = false;
    benchOverrideActive = false;
    sessionUnlocked = false;
    setDemoState(DemoState::ABORTED, "BENCH_ALT_HOLD_FAILED");
    Serial.println("[RC OVERRIDE] bench AltHold change was not confirmed");
    return;
  }

  // If the FC will not leave Guided/Auto in flight, request LAND instead of
  // silently continuing after the pilot has intervened.
  manualOverridePending = false;
  sendLand();
  failsafeTriggered = true;
  setDemoState(DemoState::LANDING, "RC_OVERRIDE_MODE_FAILED_LAND");
  Serial.println("[RC OVERRIDE] AltHold not confirmed: LAND requested");
}

void stopDemoForManualOverride()
{
  autonomousControlActive = false;
  benchOverrideActive = false;
  sessionUnlocked = false;
  setDemoState(DemoState::ABORTED, "MANUAL");
  Serial.println("[DEMO] pilot mode override accepted");
}

void requestDemoLanding(const char *reason)
{
  sendLand();
  setDemoState(DemoState::LANDING, reason);
}

void startHandsOffDemo()
{
  if (!ENABLE_HANDS_OFF_DEMO) {
    rejectCommand("DEMO_DISABLED");
    return;
  }
  if (!sessionUnlocked) {
    rejectCommand("LOCKED");
    return;
  }
  if (!sensorsReady()) {
    rejectCommand("SENSORS");
    return;
  }
  if (!rcInputFresh()) {
    rejectCommand("RC_DATA");
    return;
  }
  if (!fcArmed()) {
    rejectCommand("NOT_ARMED");
    return;
  }
  if (fcCustomMode != COPTER_MODE_ALT_HOLD_VALUE) {
    rejectCommand("START_IN_ALT_HOLD");
    return;
  }
  if (distanceCm < DEMO_AIRBORNE_MIN_CM ||
      distanceCm > DEMO_AIRBORNE_MAX_CM) {
    rejectCommand("ALTITUDE_40_120CM");
    return;
  }
  if (hypotf(velocityX, velocityY) > DEMO_MAX_HORIZONTAL_SPEED_M_S ||
      fabsf(velocityZ) > DEMO_MAX_VERTICAL_SPEED_M_S) {
    rejectCommand("HOVER_NOT_STABLE");
    return;
  }
  if (demoIsRunning()) {
    rejectCommand("DEMO_RUNNING");
    return;
  }

  failsafeTriggered = false;
  manualInterventionLatched = false;
  forceRedLed = false;
  benchOverrideActive = false;
  manualOverridePending = false;
  manualOverrideAttempts = 0;
  demoAirborneStartedMs = 0;
  lastDemoDisarmRequestMs = 0;
  lastDemoHoldTargetMs = 0;
  demoHoldX = localX;
  demoHoldY = localY;
  demoHoldZ = localZ;
  captureRcBaseline();
  sendGuidedMode();
  setDemoState(DemoState::WAIT_GUIDED, "AIRBORNE_GUIDED");
}

void startBenchOverrideTest()
{
  if (!ENABLE_HANDS_OFF_DEMO) {
    rejectCommand("DEMO_DISABLED");
    return;
  }
  if (!sessionUnlocked) {
    rejectCommand("LOCKED");
    return;
  }
  if (!sensorsReady() || !rcInputFresh()) {
    rejectCommand("SENSORS_OR_RC");
    return;
  }
  if (fcArmed()) {
    rejectCommand("DISARM_REQUIRED");
    return;
  }
  if (fcCustomMode != COPTER_MODE_ALT_HOLD_VALUE) {
    rejectCommand("START_IN_ALT_HOLD");
    return;
  }
  if (!probablyLanded()) {
    rejectCommand("NOT_LANDED");
    return;
  }
  if (demoIsRunning()) {
    rejectCommand("DEMO_RUNNING");
    return;
  }

  failsafeTriggered = false;
  manualInterventionLatched = false;
  manualOverridePending = false;
  forceRedLed = false;
  benchOverrideActive = true;
  captureRcBaseline();
  sendGuidedMode();
  setDemoState(DemoState::BENCH_WAIT_GUIDED, "BENCH_GUIDED");
}

void abortHandsOffDemo()
{
  if (!demoIsRunning()) {
    rejectCommand("NO_DEMO");
    return;
  }

  if (fcArmed() || benchOverrideActive) {
    manualInterventionLatched = true;
    forceRedLed = true;
    manualOverridePending = true;
    manualOverrideAttempts = 1;
    manualOverrideRequestMs = millis();
    renderedLedState = 255;
    updateStatusLed();
    sendAltHoldMode();
    setDemoState(DemoState::ABORTED, "ABORT_ALT_HOLD");
  } else {
    autonomousControlActive = false;
    sessionUnlocked = false;
    setDemoState(DemoState::ABORTED, "ABORTED");
  }
}

void updateHandsOffDemo()
{
  if (!demoIsRunning()) {
    return;
  }

  const uint32_t nowMs = millis();
  const uint32_t stateElapsedMs = nowMs - demoStateStartedMs;

  if (failsafeTriggered && demoState != DemoState::LANDING) {
    setDemoState(DemoState::LANDING, "FAILSAFE_LAND");
  }

  switch (demoState) {
    case DemoState::BENCH_WAIT_GUIDED:
      if (fcArmed()) {
        benchOverrideActive = false;
        sessionUnlocked = false;
        setDemoState(DemoState::ABORTED, "BENCH_ARMED_ABORT");
      } else if (fcInGuided()) {
        autonomousControlActive = true;
        setDemoState(DemoState::BENCH_ACTIVE, "BENCH_MOVE_STICK");
      } else if (fcCustomMode != COPTER_MODE_ALT_HOLD_VALUE) {
        stopDemoForManualOverride();
      } else if (stateElapsedMs >= DEMO_MODE_TIMEOUT_MS) {
        benchOverrideActive = false;
        sessionUnlocked = false;
        setDemoState(DemoState::ABORTED, "MODE_TIMEOUT");
      }
      break;

    case DemoState::BENCH_ACTIVE:
      if (fcArmed()) {
        benchOverrideActive = false;
        autonomousControlActive = false;
        sessionUnlocked = false;
        sendAltHoldMode();
        setDemoState(DemoState::ABORTED, "BENCH_ARMED_ABORT");
      } else if (!fcInGuided()) {
        stopDemoForManualOverride();
      }
      break;

    case DemoState::WAIT_GUIDED:
      if (!fcArmed()) {
        autonomousControlActive = false;
        sessionUnlocked = false;
        setDemoState(DemoState::ABORTED, "DISARMED");
      } else if (fcInGuided()) {
        sendLocalPositionTarget(demoHoldX, demoHoldY, demoHoldZ);
        demoAirborneStartedMs = nowMs;
        setDemoState(DemoState::HOVER_STABLE, "HOVER_STABLE");
      } else if (fcCustomMode != COPTER_MODE_ALT_HOLD_VALUE) {
        stopDemoForManualOverride();
      } else if (stateElapsedMs >= DEMO_MODE_TIMEOUT_MS) {
        autonomousControlActive = false;
        sessionUnlocked = false;
        setDemoState(DemoState::ABORTED, "MODE_TIMEOUT");
      }
      break;

    case DemoState::HOVER_STABLE:
      refreshDemoHoldTarget();
      if (!fcArmed()) {
        setDemoState(DemoState::ABORTED, "DISARMED");
      } else if (!fcInGuided()) {
        stopDemoForManualOverride();
      } else if (stateElapsedMs >= DEMO_FIRST_HOVER_MS) {
        sendRelativeYaw(
          DEMO_YAW_ANGLE_DEG,
          1.0f,
          DEMO_YAW_RATE_DEG_S
        );
        setDemoState(DemoState::HOLD_RIGHT, "TURN_RIGHT");
      }
      break;

    case DemoState::HOLD_RIGHT:
      refreshDemoHoldTarget();
      if (!fcArmed()) {
        setDemoState(DemoState::ABORTED, "DISARMED");
      } else if (!fcInGuided()) {
        stopDemoForManualOverride();
      } else if (stateElapsedMs >= DEMO_RIGHT_TURN_MS) {
        sendRelativeYaw(
          DEMO_YAW_ANGLE_DEG,
          -1.0f,
          DEMO_YAW_RATE_DEG_S
        );
        setDemoState(DemoState::HOLD_LEFT, "TURN_LEFT");
      }
      break;

    case DemoState::HOLD_LEFT:
      refreshDemoHoldTarget();
      if (!fcArmed()) {
        setDemoState(DemoState::ABORTED, "DISARMED");
      } else if (!fcInGuided()) {
        stopDemoForManualOverride();
      } else if (stateElapsedMs >= DEMO_LEFT_TURN_MS) {
        setDemoState(DemoState::FINAL_HOVER, "FINAL_HOVER");
      }
      break;

    case DemoState::FINAL_HOVER:
      refreshDemoHoldTarget();
      if (!fcArmed()) {
        setDemoState(DemoState::ABORTED, "DISARMED");
      } else if (!fcInGuided()) {
        stopDemoForManualOverride();
      } else if (demoAirborneStartedMs != 0 &&
                 (uint32_t)(nowMs - demoAirborneStartedMs) >=
                   DEMO_AIRBORNE_DURATION_MS) {
        forceRedLed = true;
        manualOverrideAttempts = 1;
        manualOverrideRequestMs = nowMs;
        renderedLedState = 255;
        updateStatusLed();
        sendAltHoldMode();
        setDemoState(DemoState::WAIT_ALT_HOLD, "COMPLETE_ALT_HOLD");
      }
      break;

    case DemoState::WAIT_ALT_HOLD:
      if (!fcArmed()) {
        autonomousControlActive = false;
        sessionUnlocked = false;
        forceRedLed = false;
        setDemoState(DemoState::COMPLETE, "COMPLETE_DISARMED");
      } else if (fcCustomMode == COPTER_MODE_ALT_HOLD_VALUE) {
        autonomousControlActive = false;
        sessionUnlocked = false;
        forceRedLed = false;
        setDemoState(DemoState::COMPLETE, "ALT_HOLD_CONFIRMED");
      } else if (!fcInGuided() && !fcInAuto()) {
        forceRedLed = false;
        stopDemoForManualOverride();
      } else if ((uint32_t)(nowMs - manualOverrideRequestMs) >=
                 RC_OVERRIDE_RETRY_MS) {
        if (manualOverrideAttempts < RC_OVERRIDE_MAX_ATTEMPTS) {
          manualOverrideAttempts++;
          manualOverrideRequestMs = nowMs;
          sendAltHoldMode();
          Serial.println("[DEMO] retrying final AltHold request");
        } else {
          forceRedLed = false;
          requestDemoLanding("ALT_HOLD_FAILED_LAND");
        }
      }
      break;

    case DemoState::LANDING:
      if (!fcArmed()) {
        autonomousControlActive = false;
        sessionUnlocked = false;
        setDemoState(DemoState::COMPLETE, "COMPLETE");
      } else if (probablyLanded() &&
                 (lastDemoDisarmRequestMs == 0 ||
                  (uint32_t)(nowMs - lastDemoDisarmRequestMs) >= 2000)) {
        lastDemoDisarmRequestMs = nowMs;
        sendCommandLong(MAV_CMD_COMPONENT_ARM_DISARM, 0.0f);
        Serial.println("[DEMO] landed: DISARM requested");
      }
      break;

    case DemoState::IDLE:
    case DemoState::COMPLETE:
    case DemoState::ABORTED:
      break;
  }
}

void handleBleCommand()
{
  if (!rxCharacteristic.written()) return;

  String command = rxCharacteristic.value();
  command.trim();
  command.toUpperCase();
  Serial.print("[BLE COMMAND] ");
  Serial.println(command);

  String name = commandField(command, 0);

  if (name == "PING") {
    sendTextPacket("A,PONG");
  } else if (name == "STATUS") {
    sendStatusPacket();
  } else if (name == "LOCK") {
    if (demoIsRunning()) {
      abortHandsOffDemo();
    }
    sessionUnlocked = false;
    sendTextPacket("A,LOCKED");
  } else if (name == "UNLOCK") {
    String code = commandField(command, 1);
    if (!ENABLE_GUIDED_MODE_TEST && !ENABLE_FLIGHT_COMMANDS &&
        !ENABLE_HANDS_OFF_DEMO) {
      rejectCommand("DISABLED");
    } else if (code != UNLOCK_CODE) {
      rejectCommand("BAD_CODE");
    } else if (fcArmed()) {
      rejectCommand("ALREADY_ARMED");
    } else if (!sensorsReady()) {
      rejectCommand("SENSORS");
    } else {
      sessionUnlocked = true;
      failsafeTriggered = false;
      if (ENABLE_HANDS_OFF_DEMO) {
        sendTextPacket("A,UNLOCKED,DEMO");
      } else if (ENABLE_FLIGHT_COMMANDS) {
        sendTextPacket("A,UNLOCKED");
      } else {
        sendTextPacket("A,UNLOCKED,GUIDED_ONLY");
      }
    }
  } else if (name == "DEMO_START") {
    startHandsOffDemo();
  } else if (name == "DEMO_BENCH") {
    startBenchOverrideTest();
  } else if (name == "DEMO_ABORT") {
    abortHandsOffDemo();
  } else if (name == "GUIDED") {
    if (!requireGuidedTestPermission()) return;
    if (fcArmed()) {
      rejectCommand("MODE_WHILE_ARMED");
      return;
    }
    sendGuidedMode();
    sendTextPacket("A,SENT,GUIDED");
  } else if (name == "ARM") {
    if (!requireFlightPermission()) return;
    if (!fcInGuided()) {
      rejectCommand("NOT_GUIDED");
      return;
    }
    sendCommandLong(MAV_CMD_COMPONENT_ARM_DISARM, 1.0f);
    sendTextPacket("A,SENT,ARM");
  } else if (name == "TAKEOFF") {
    float altitude = 0.0f;
    if (!requireFlightPermission()) return;
    if (!parseFloatField(command, 1, altitude)) {
      rejectCommand("BAD_NUMBER");
      return;
    }
    if (!fcArmed() || !fcInGuided()) {
      rejectCommand("NOT_READY");
      return;
    }
    if (altitude < MIN_TAKEOFF_ALT_M || altitude > MAX_TAKEOFF_ALT_M) {
      rejectCommand("ALT_LIMIT");
      return;
    }
    sendCommandLong(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, altitude);
    autonomousControlActive = true;
    sendTextPacket("A,SENT,TAKEOFF");
  } else if (name == "MOVE_NED" || name == "MOVE_BODY") {
    float x = 0.0f;
    float y = 0.0f;
    float up = 0.0f;
    if (!requireFlightPermission()) return;
    if (!fcArmed() || !fcInGuided()) {
      rejectCommand("NOT_READY");
      return;
    }
    if (!parseFloatField(command, 1, x) ||
        !parseFloatField(command, 2, y) ||
        !parseFloatField(command, 3, up)) {
      rejectCommand("BAD_NUMBER");
      return;
    }
    if (hypotf(x, y) > MAX_HORIZONTAL_OFFSET_M ||
        fabsf(up) > MAX_VERTICAL_OFFSET_M) {
      rejectCommand("MOVE_LIMIT");
      return;
    }

    uint8_t frame = name == "MOVE_BODY"
      ? MAV_FRAME_BODY_OFFSET_NED
      : MAV_FRAME_LOCAL_OFFSET_NED;
    sendRelativePositionTarget(frame, x, y, up);
    sendTextPacket("A,SENT,MOVE");
  } else if (name == "LAND") {
    if (!autonomousCommandsEnabled() || fcSystemId == 0) {
      rejectCommand("DISABLED");
      return;
    }
    if (!sessionUnlocked) {
      rejectCommand("LOCKED");
      return;
    }
    sendLand();
    sendTextPacket("A,SENT,LAND");
  } else if (name == "DISARM") {
    if (!requireFlightPermission()) return;
    if (!probablyLanded()) {
      rejectCommand("NOT_LANDED");
      return;
    }
    sendCommandLong(MAV_CMD_COMPONENT_ARM_DISARM, 0.0f);
    autonomousControlActive = false;
    sendTextPacket("A,SENT,DISARM");
  } else {
    sendTextPacket("A,UNKNOWN");
  }
}

void bleConnectHandler(BLEDevice central)
{
  bleConnected = true;
  failsafeTriggered = false;
  Serial.print("[BLE] connected: ");
  Serial.println(central.address());
}

void bleDisconnectHandler(BLEDevice central)
{
  bleConnected = false;
  sessionUnlocked = false;
  Serial.print("[BLE] disconnected: ");
  Serial.println(central.address());

  if (benchOverrideActive) {
    benchOverrideActive = false;
    autonomousControlActive = false;
    manualInterventionLatched = true;
    forceRedLed = true;
    sendAltHoldMode();
    setDemoState(DemoState::ABORTED, "BENCH_BLE_LOST_ALT_HOLD");
    return;
  }

  if (autonomousCommandsEnabled() && fcArmed() &&
      autonomousControlActive) {
    sendLand();
    if (demoIsRunning()) {
      setDemoState(DemoState::LANDING, "BLE_LOST_LAND");
    }
    failsafeTriggered = true;
    Serial.println("[FAILSAFE] BLE lost: LAND requested");
  }
}

void handleMavlinkMessage(const mavlink_message_t &message)
{
  switch (message.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
      mavlink_heartbeat_t heartbeat;
      mavlink_msg_heartbeat_decode(&message, &heartbeat);

      // Ignore companion/GCS heartbeats; lock on to an ArduPilot autopilot.
      if (heartbeat.autopilot != MAV_AUTOPILOT_ARDUPILOTMEGA) return;

      fcSystemId = message.sysid;
      fcComponentId = message.compid;
      fcBaseMode = heartbeat.base_mode;
      fcCustomMode = heartbeat.custom_mode;
      lastHeartbeatMs = millis();

      if (!telemetryRequested ||
          (uint32_t)(millis() - lastTelemetryRequestMs) > 10000) {
        requestTelemetry();
      }
      break;
    }

    case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
      if (fcSystemId != 0 && message.sysid != fcSystemId) return;
      mavlink_local_position_ned_t position;
      mavlink_msg_local_position_ned_decode(&message, &position);
      localX = position.x;
      localY = position.y;
      localZ = position.z;
      velocityX = position.vx;
      velocityY = position.vy;
      velocityZ = position.vz;
      lastPositionMs = millis();
      sendFloat3Packet('P', localX, localY, localZ);
      sendFloat3Packet('V', velocityX, velocityY, velocityZ);
      break;
    }

    case MAVLINK_MSG_ID_OPTICAL_FLOW: {
      if (fcSystemId != 0 && message.sysid != fcSystemId) return;
      mavlink_optical_flow_t flow;
      mavlink_msg_optical_flow_decode(&message, &flow);
      flowCompX = flow.flow_comp_m_x;
      flowCompY = flow.flow_comp_m_y;
      flowQuality = flow.quality;
      lastFlowMs = millis();
      sendFlowPacket();
      break;
    }

    case MAVLINK_MSG_ID_DISTANCE_SENSOR: {
      if (fcSystemId != 0 && message.sysid != fcSystemId) return;
      mavlink_distance_sensor_t range;
      mavlink_msg_distance_sensor_decode(&message, &range);

      // Rotation 25 is downward-facing. Ignore any other rangefinder.
      if (range.orientation != MAV_SENSOR_ROTATION_PITCH_270) return;

      distanceCm = range.current_distance;
      rangeMinCm = range.min_distance;
      rangeMaxCm = range.max_distance;
      lastRangeMs = millis();
      sendDistancePacket();
      break;
    }

    case MAVLINK_MSG_ID_RC_CHANNELS: {
      if (fcSystemId != 0 && message.sysid != fcSystemId) return;
      mavlink_rc_channels_t channels;
      mavlink_msg_rc_channels_decode(&message, &channels);
      if (channels.chancount < 4) return;

      rcStickPwm[0] = channels.chan1_raw;
      rcStickPwm[1] = channels.chan2_raw;
      rcStickPwm[2] = channels.chan3_raw;
      rcStickPwm[3] = channels.chan4_raw;
      lastRcChannelsMs = millis();
      evaluateRcManualIntervention();
      break;
    }

    case MAVLINK_MSG_ID_COMMAND_ACK: {
      mavlink_command_ack_t ack;
      mavlink_msg_command_ack_decode(&message, &ack);
      String reply = "A,ACK,";
      reply += String(ack.command);
      reply += ',';
      reply += String(ack.result);
      sendTextPacket(reply);
      Serial.print("[COMMAND_ACK] command=");
      Serial.print(ack.command);
      Serial.print(" result=");
      Serial.println(ack.result);
      break;
    }

    case MAVLINK_MSG_ID_STATUSTEXT: {
      mavlink_statustext_t statusText;
      mavlink_msg_statustext_decode(&message, &statusText);
      char text[51];
      memcpy(text, statusText.text, 50);
      text[50] = '\0';
      Serial.print("[FC] ");
      Serial.println(text);
      break;
    }
  }
}

void checkAutonomousFailsafe()
{
  if (!autonomousCommandsEnabled() || !fcArmed() ||
      !autonomousControlActive ||
      failsafeTriggered) {
    unsafeSinceMs = 0;
    return;
  }

  if (bleConnected && sensorsReady()) {
    unsafeSinceMs = 0;
    return;
  }

  if (unsafeSinceMs == 0) {
    unsafeSinceMs = millis();
    return;
  }

  if ((uint32_t)(millis() - unsafeSinceMs) >= BAD_SENSOR_GRACE_MS) {
    sendLand();
    sessionUnlocked = false;
    failsafeTriggered = true;
    Serial.println("[FAILSAFE] telemetry unsafe: LAND requested");
  }
}

void setup()
{
  Serial.begin(USB_BAUD_RATE);

  statusLed.begin();
  statusLed.setBrightness(STATUS_LED_BRIGHTNESS);
  statusLed.clear();
  statusLed.show();
  updateStatusLed();

  uint32_t startTime = millis();
  while (!Serial && (uint32_t)(millis() - startTime) < 3000) {
  }

  // XIAO nRF52840 hardware Serial1: D6=TX, D7=RX.
  Serial1.begin(FC_BAUD_RATE);

  Serial.println();
  Serial.println("XIAO safe MAVLink autopilot bridge started.");
  Serial.println("D6=TX, D7=RX, FC baud=115200");
#if ENABLE_HANDS_OFF_DEMO
  Serial.println("WARNING: hands-off judging demo is ENABLED");
  Serial.println("DEMO: start armed in AltHold at 0.4-1.2m; no auto arm/takeoff");
  Serial.println("DEMO: hold/right yaw/left yaw/hold for 20s, then AltHold");
  Serial.println("RC override: stick movement -> AltHold and immediate red LED");
#elif ENABLE_FLIGHT_COMMANDS
  Serial.println("WARNING: flight commands are ENABLED");
#elif ENABLE_GUIDED_MODE_TEST
  Serial.println("TEST MODE: disarmed GUIDED mode change only");
  Serial.println("ARM, TAKEOFF, MOVE, LAND and DISARM remain disabled");
#else
  Serial.println("SAFE MODE: flight commands are compile-time disabled");
#endif

  if (!BLE.begin()) {
    Serial.println("[BLE] start failed");
    while (1) {
    }
  }

  BLE.setLocalName("Drone_XIAO_1");
  BLE.setDeviceName("Drone_XIAO_1");
  BLE.setAdvertisedService(uartService);
  uartService.addCharacteristic(rxCharacteristic);
  uartService.addCharacteristic(txCharacteristic);
  BLE.addService(uartService);
  BLE.setEventHandler(BLEConnected, bleConnectHandler);
  BLE.setEventHandler(BLEDisconnected, bleDisconnectHandler);

  const uint8_t readyPacket[] = {'R'};
  txCharacteristic.writeValue(readyPacket, sizeof(readyPacket));
  BLE.advertise();
  Serial.println("[BLE] advertising as Drone_XIAO_1");
}

void loop()
{
  BLE.poll();
  handleBleCommand();

  while (Serial1.available() > 0) {
    uint8_t byteValue = Serial1.read();
    if (mavlink_parse_char(
          MAVLINK_COMM_0, byteValue, &mavMessage, &mavStatus)) {
      handleMavlinkMessage(mavMessage);
    }
  }

  static uint32_t lastCompanionHeartbeatMs = 0;
  if ((uint32_t)(millis() - lastCompanionHeartbeatMs) >= 1000) {
    lastCompanionHeartbeatMs = millis();
    sendCompanionHeartbeat();
  }

  static uint32_t lastStatusMs = 0;
  if ((uint32_t)(millis() - lastStatusMs) >= 1000) {
    lastStatusMs = millis();
    sendStatusPacket();
  }

  updateManualOverrideTransition();
  checkAutonomousFailsafe();
  updateHandsOffDemo();
  updateStatusLed();
}
