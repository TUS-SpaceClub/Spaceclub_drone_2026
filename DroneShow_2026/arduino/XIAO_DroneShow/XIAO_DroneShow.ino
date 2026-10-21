#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <MAVLink_common.h>

// XIAO nRF52840 -> MicoAir405v2 UART2
// D6 (TX) -> FC RX, D7 (RX) -> FC TX, GND -> GND
static const uint32_t USB_BAUD_RATE = 115200;
static const uint32_t FC_BAUD_RATE = 115200;
static const uint8_t XIAO_SYSTEM_ID = 200;
static const uint8_t XIAO_COMPONENT_ID = MAV_COMP_ID_ONBOARD_COMPUTER;

// ArduCopter custom-mode numbers.
static const uint32_t COPTER_MODE_STABILIZE = 0;
static const uint32_t COPTER_MODE_ALT_HOLD = 2;
static const uint32_t COPTER_MODE_GUIDED = 4;

// FLTMODE_CH=6 is used as both the normal flight-mode channel and the demo
// trigger. Configure both the middle and lower switch positions as AltHold.
// This lets the lower position trigger XIAO without briefly putting the FC in
// Loiter before the safety checks have passed.
static const uint8_t MODE_SWITCH_CHANNEL = 6;
static const uint16_t MODE_SWITCH_TRIGGER_MIN_US = 1750;
static const uint16_t MODE_SWITCH_RESET_MAX_US = 1700;
static const uint16_t MODE_SWITCH_STABILIZE_MAX_US = 1300;
static const uint32_t MODE_SWITCH_RESET_CONFIRM_MS = 500;
// Wait for the FC to finish applying the lower-position AltHold selection
// before XIAO requests Guided. Without this delay, the RC mode handler can
// overwrite a just-accepted Guided request with AltHold a fraction later.
static const uint32_t MODE_SWITCH_TRIGGER_CONFIRM_MS = 1000;

// External WS2812B: D0 -> DIN, 3V3/5V -> VCC, GND -> GND.
static const uint8_t STATUS_LED_PIN = D0;
static const uint8_t STATUS_LED_BRIGHTNESS = 100;
static const uint32_t LED_HALF_PERIOD_MS = 250;
Adafruit_NeoPixel statusLed(1, STATUS_LED_PIN, NEO_GRB + NEO_KHZ800);

// Demo admission limits.
static const uint8_t MIN_FLOW_QUALITY = 30;
static const uint16_t DEMO_MIN_ALTITUDE_CM = 40;
static const uint16_t DEMO_MAX_ALTITUDE_CM = 180;
static const float DEMO_MAX_HORIZONTAL_SPEED_M_S = 0.40f;
static const float DEMO_MAX_VERTICAL_SPEED_M_S = 0.25f;

// Demo: 5 s hover, 5 s right yaw, 5 s left yaw, 5 s hover.
static const float DEMO_YAW_ANGLE_DEG = 35.0f;
static const float DEMO_YAW_RATE_DEG_S = 7.0f;
static const uint32_t DEMO_STAGE_MS = 5000;
static const uint32_t DEMO_TOTAL_MS = 20000;
static const uint32_t HOLD_TARGET_INTERVAL_MS = 100;
static const float YAW_ENDPOINT_TOLERANCE_DEG = 12.0f;
static const float MAX_POSITION_ERROR_M = 0.60f;
static const float MAX_HEIGHT_ERROR_M = 0.40f;
static const uint32_t GUIDED_MODE_TIMEOUT_MS = 5000;

// Freshness, stick intervention and return-to-manual limits.
static const uint32_t HEARTBEAT_TIMEOUT_MS = 2500;
static const uint32_t SENSOR_TIMEOUT_MS = 1000;
static const uint32_t RC_TIMEOUT_MS = 500;
static const uint32_t BAD_SENSOR_GRACE_MS = 1500;
// CH1-CH4 must move at least this far from the values captured when the
// hands-off sequence starts. Require the displacement for 100 ms so one noisy
// RC sample cannot cancel the test, while pilot takeover remains effectively
// immediate (normally 100-150 ms at the requested 20 Hz RC update rate).
static const uint16_t RC_OVERRIDE_THRESHOLD_US = 120;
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
bool positionFinite = false;
float actualYawRad = 0.0f;
float initialYawRad = 0.0f;
float targetYawRad = 0.0f;
uint32_t lastAttitudeMs = 0;
uint32_t lastAttitudeBootMs = 0;
uint32_t lastPositionBootMs = 0;

float localX = 0.0f;
float localY = 0.0f;
float localZ = 0.0f;
float velocityX = 0.0f;
float velocityY = 0.0f;
float velocityZ = 0.0f;
uint8_t flowQuality = 0;
uint16_t distanceCm = 0;
uint16_t rangeMinCm = 0;
uint16_t rangeMaxCm = 0;

uint16_t rcPwm[18] = {0};
uint16_t rcBaseline[4] = {1500, 1500, 1500, 1500};

uint32_t lastHeartbeatMs = 0;
uint32_t lastPositionMs = 0;
uint32_t lastFlowMs = 0;
uint32_t lastRangeMs = 0;
uint32_t lastRcMs = 0;
uint32_t lastTelemetryRequestMs = 0;
uint32_t triggerResetSinceMs = 0;
uint32_t triggerHighSinceMs = 0;
uint32_t rcOverrideCandidateMs = 0;
uint32_t unsafeSinceMs = 0;
uint32_t stateStartedMs = 0;
uint32_t demoStartedMs = 0;
uint32_t lastHoldTargetMs = 0;
uint32_t altHoldRequestMs = 0;

float holdX = 0.0f;
float holdY = 0.0f;
float holdZ = 0.0f;

bool telemetryRequested = false;
bool triggerArmed = false;
bool autonomousControlActive = false;
bool forceRedLed = false;
bool benchRun = false;
uint8_t altHoldAttempts = 0;
uint8_t renderedLedState = 255;

enum class DemoState : uint8_t {
  IDLE,
  WAIT_GUIDED,
  BENCH_ACTIVE,
  HOVER_FIRST,
  TURN_RIGHT,
  TURN_LEFT,
  HOVER_FINAL,
  WAIT_ALT_HOLD,
  COMPLETE,
  ABORTED,
  RETURN_FAILED
};

DemoState demoState = DemoState::IDLE;

bool fresh(uint32_t timestamp, uint32_t timeoutMs)
{
  return timestamp != 0 && (uint32_t)(millis() - timestamp) < timeoutMs;
}

bool fcFresh()
{
  return fresh(lastHeartbeatMs, HEARTBEAT_TIMEOUT_MS);
}

bool fcArmed()
{
  return (fcBaseMode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
}

bool fcInGuided()
{
  return fcCustomMode == COPTER_MODE_GUIDED;
}

bool rcFresh()
{
  if (!fresh(lastRcMs, RC_TIMEOUT_MS)) return false;
  for (uint8_t index = 0; index < 4; index++) {
    if (rcPwm[index] < 800 || rcPwm[index] > 2200) return false;
  }
  return rcPwm[MODE_SWITCH_CHANNEL - 1] >= 800 &&
         rcPwm[MODE_SWITCH_CHANNEL - 1] <= 2200;
}

bool rangeReady()
{
  if (!fresh(lastRangeMs, SENSOR_TIMEOUT_MS)) return false;
  if (rangeMinCm == 0 || rangeMaxCm == 0) return distanceCm > 0;
  return distanceCm >= rangeMinCm && distanceCm <= rangeMaxCm;
}

bool sensorsReady()
{
  return fcFresh() && !fcFailsafe && positionFinite &&
         fresh(lastPositionMs, SENSOR_TIMEOUT_MS) &&
         fresh(lastFlowMs, SENSOR_TIMEOUT_MS) &&
         flowQuality >= MIN_FLOW_QUALITY && rangeReady();
}

bool attitudeReady()
{
  return fresh(lastAttitudeMs, SENSOR_TIMEOUT_MS) && isfinite(actualYawRad);
}

float wrapAngle(float angle)
{
  return atan2f(sinf(angle), cosf(angle));
}

float yawErrorDeg()
{
  return wrapAngle(targetYawRad - actualYawRad) * 57.2957795f;
}

bool demoRunning()
{
  return demoState != DemoState::IDLE &&
         demoState != DemoState::COMPLETE &&
         demoState != DemoState::ABORTED;
}

bool demoMotionActive()
{
  return demoState == DemoState::BENCH_ACTIVE ||
         demoState == DemoState::HOVER_FIRST ||
         demoState == DemoState::TURN_RIGHT ||
         demoState == DemoState::TURN_LEFT ||
         demoState == DemoState::HOVER_FINAL;
}

void updateLed()
{
  // RC6 upper and middle: solid red.
  // RC6 lower (>=1750 us): green, 250 ms on / 250 ms off = 2 Hz.
  // A stick takeover or safety abort overrides RC6 and forces solid red.
  uint8_t desiredState = 1;
  if (!forceRedLed && rcFresh() &&
      rcPwm[MODE_SWITCH_CHANNEL - 1] >= MODE_SWITCH_TRIGGER_MIN_US) {
    const bool greenOn = ((millis() / LED_HALF_PERIOD_MS) % 2U) == 0U;
    desiredState = greenOn ? 2 : 0;
  }

  if (desiredState == renderedLedState) return;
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

void writeMavlink(const mavlink_message_t &message)
{
  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &message);
  Serial1.write(buffer, length);
}

void sendCommandLong(
  uint16_t command,
  float p1 = 0, float p2 = 0, float p3 = 0, float p4 = 0,
  float p5 = 0, float p6 = 0, float p7 = 0)
{
  if (fcSystemId == 0) return;
  // This sketch never arms, takes off, lands, or directly drives motors.
  if (command != MAV_CMD_DO_SET_MODE && command != MAV_CMD_SET_MESSAGE_INTERVAL) return;

  mavlink_message_t message;
  mavlink_msg_command_long_pack(
    XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &message,
    fcSystemId, fcComponentId, command, 0,
    p1, p2, p3, p4, p5, p6, p7
  );
  writeMavlink(message);
}

void sendCompanionHeartbeat()
{
  mavlink_message_t message;
  mavlink_msg_heartbeat_pack(
    XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &message,
    MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID,
    0, 0, MAV_STATE_ACTIVE
  );
  writeMavlink(message);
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
  requestMessageInterval(MAVLINK_MSG_ID_ATTITUDE, 100000);
  lastTelemetryRequestMs = millis();
  telemetryRequested = true;
  Serial.println("[REQUEST] position/flow/range 5Hz, RC 20Hz, attitude 10Hz");
}

void sendGuidedMode()
{
  sendCommandLong(
    MAV_CMD_DO_SET_MODE,
    (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    (float)COPTER_MODE_GUIDED
  );
}

void sendAltHoldMode()
{
  sendCommandLong(
    MAV_CMD_DO_SET_MODE,
    (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    (float)COPTER_MODE_ALT_HOLD
  );
}

void sendHoldTarget()
{
  if (benchRun || !fcFresh() || !fcArmed() || !fcInGuided() ||
      !rcFresh() || !sensorsReady() || !attitudeReady() ||
      !autonomousControlActive || !demoMotionActive() || rcOverrideCandidateMs != 0) return;
  mavlink_message_t message;
  // Position + absolute yaw together. Never resend position-only packets:
  // Copter 4.7.1 resets AutoYaw when both yaw fields are ignored.
  const uint16_t positionYawMask = 2552; // ignore velocity, acceleration, yaw rate
  mavlink_msg_set_position_target_local_ned_pack(
    XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &message,
    millis(), fcSystemId, fcComponentId,
    MAV_FRAME_LOCAL_NED, positionYawMask,
    holdX, holdY, holdZ,
    0, 0, 0,
    0, 0, 0,
    targetYawRad, 0
  );
  writeMavlink(message);
  lastHoldTargetMs = millis();
}

void refreshHoldTarget()
{
  if ((uint32_t)(millis() - lastHoldTargetMs) >=
      HOLD_TARGET_INTERVAL_MS) {
    sendHoldTarget();
  }
}

void setState(DemoState state, const char *label)
{
  demoState = state;
  stateStartedMs = millis();
  Serial.print("[DEMO] ");
  Serial.println(label);
}

void captureRcBaseline()
{
  for (uint8_t index = 0; index < 4; index++) {
    rcBaseline[index] = rcPwm[index];
  }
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
    const uint16_t difference =
      rcPwm[index] > rcBaseline[index]
        ? rcPwm[index] - rcBaseline[index]
        : rcBaseline[index] - rcPwm[index];
    if (difference >= RC_OVERRIDE_THRESHOLD_US) return (int8_t)index;
  }
  return -1;
}

void beginAltHoldReturn(const char *reason)
{
  if (demoState == DemoState::WAIT_ALT_HOLD || demoState == DemoState::RETURN_FAILED) return;
  autonomousControlActive = false;
  triggerArmed = false;
  triggerResetSinceMs = 0;
  triggerHighSinceMs = 0;
  forceRedLed = true;
  renderedLedState = 255;
  updateLed();
  altHoldAttempts = 1;
  altHoldRequestMs = millis();
  modeRequestSequence = heartbeatSequence;
  // Do not overwrite the FC's own radio/EKF failsafe mode.
  if (fcFresh() && rcFresh() && !fcFailsafe &&
      (fcInGuided() || fcCustomMode == COPTER_MODE_ALT_HOLD) &&
      rcPwm[5] > MODE_SWITCH_STABILIZE_MAX_US) {
    sendAltHoldMode();
  }
  setState(DemoState::WAIT_ALT_HOLD, reason);
}

void evaluateStickIntervention()
{
  if (!(demoMotionActive() || demoState == DemoState::WAIT_GUIDED)) {
    rcOverrideCandidateMs = 0;
    return;
  }

  const int8_t movedIndex = movedStickIndex();
  if (movedIndex < 0) {
    rcOverrideCandidateMs = 0;
    return;
  }

  const uint32_t nowMs = millis();
  if (rcOverrideCandidateMs == 0) {
    rcOverrideCandidateMs = nowMs;
    return;
  }
  if ((uint32_t)(nowMs - rcOverrideCandidateMs) <
      RC_OVERRIDE_CONFIRM_MS) return;

  // Confirmed pilot takeover. Stop further target packets first, force the
  // status LED red, then request AltHold from the FC. Mode confirmation is
  // still checked from a later FC heartbeat by updateDemo().
  autonomousControlActive = false;
  forceRedLed = true;
  renderedLedState = 255;
  updateLed();
  Serial.print("[RC OVERRIDE] CH");
  Serial.print(movedIndex + 1);
  Serial.println(" moved -> requesting AltHold");
  beginAltHoldReturn("RC_OVERRIDE_ALT_HOLD");
}

bool startConditionsReady()
{
  if (!fcArmed()) {
    Serial.println("[START REJECT] FC is not armed");
    return false;
  }
  if (fcCustomMode != COPTER_MODE_ALT_HOLD) {
    Serial.println("[START REJECT] FC is not in AltHold");
    return false;
  }
  if (!sensorsReady() || !rcFresh() || !attitudeReady()) {
    Serial.println("[START REJECT] telemetry/sensor/RC is not ready");
    return false;
  }
  if (distanceCm < DEMO_MIN_ALTITUDE_CM ||
      distanceCm > DEMO_MAX_ALTITUDE_CM) {
    Serial.println("[START REJECT] altitude must be 40-180cm");
    return false;
  }
  if (hypotf(velocityX, velocityY) > DEMO_MAX_HORIZONTAL_SPEED_M_S ||
      fabsf(velocityZ) > DEMO_MAX_VERTICAL_SPEED_M_S) {
    Serial.println("[START REJECT] hover is not stable");
    return false;
  }
  return true;
}

void startDemoFromAltHoldSwitch()
{
  // Consume this trigger. It cannot be rearmed until CH6 returns below 1700us.
  triggerArmed = false;
  triggerResetSinceMs = 0;
  triggerHighSinceMs = 0;

  if (!startConditionsReady()) {
    autonomousControlActive = false;
    forceRedLed = true;
    Serial.println("[START REJECT] staying in AltHold");
    return;
  }

  holdX = localX;
  holdY = localY;
  holdZ = localZ;
  initialYawRad = actualYawRad;
  targetYawRad = initialYawRad;
  lastHoldTargetMs = 0;
  unsafeSinceMs = 0;
  forceRedLed = false;
  benchRun = false;
  captureRcBaseline();
  modeRequestSequence = heartbeatSequence;
  sendGuidedMode();
  setState(DemoState::WAIT_GUIDED, "RC6_TRIGGER_GUIDED");
}

bool probablyLanded()
{
  return rangeReady() && distanceCm <= 20 &&
         fabsf(velocityX) < 0.10f &&
         fabsf(velocityY) < 0.10f &&
         fabsf(velocityZ) < 0.10f;
}

void startBenchFromAltHoldSwitch()
{
  triggerArmed = false;
  triggerResetSinceMs = 0;
  triggerHighSinceMs = 0;

  if (!fcFresh() || !rcFresh() || fcFailsafe || !probablyLanded()) {
    autonomousControlActive = false;
    forceRedLed = true;
    Serial.println("[BENCH REJECT] FC/RC/landed check failed");
    return;
  }

  // DISARMED bench test: do not request Guided. Keep the lower-switch LED
  // indication active until CH1-CH4 is deliberately moved. This isolates the
  // stick-abort/LED logic from flight-mode and optical-flow admission checks.
  benchRun = true;
  autonomousControlActive = true;
  forceRedLed = false;
  unsafeSinceMs = 0;
  captureRcBaseline();
  setState(DemoState::BENCH_ACTIVE, "BENCH_LED_TEST_MOVE_CH1_TO_CH4");
}

void updateModeSwitchTrigger()
{
  if (!fcFresh() || fcFailsafe || !rcFresh() || demoRunning()) {
    triggerHighSinceMs = 0;
    triggerResetSinceMs = 0;
    if (!fcFresh() || !rcFresh() || fcFailsafe) triggerArmed = false;
    return;
  }

  const uint16_t modePwm = rcPwm[MODE_SWITCH_CHANNEL - 1];

  if (modePwm <= MODE_SWITCH_RESET_MAX_US) {
    triggerHighSinceMs = 0;
    if (triggerResetSinceMs == 0) triggerResetSinceMs = millis();
    if ((uint32_t)(millis() - triggerResetSinceMs) >=
        MODE_SWITCH_RESET_CONFIRM_MS) {
      triggerArmed = true;
      forceRedLed = false;
    }
    return;
  }

  triggerResetSinceMs = 0;
  if (modePwm < MODE_SWITCH_TRIGGER_MIN_US || !triggerArmed ||
      fcCustomMode != COPTER_MODE_ALT_HOLD) {
    triggerHighSinceMs = 0;
    return;
  }

  if (triggerHighSinceMs == 0) {
    triggerHighSinceMs = millis();
    Serial.println("[TRIGGER] lower switch detected; waiting for AltHold to settle");
    return;
  }

  if ((uint32_t)(millis() - triggerHighSinceMs) <
      MODE_SWITCH_TRIGGER_CONFIRM_MS) {
    return;
  }

  if (fcArmed()) {
    startDemoFromAltHoldSwitch();
  } else {
    startBenchFromAltHoldSwitch();
  }
}

void evaluateModeSwitchIntervention()
{
  if (!demoRunning() || !rcFresh()) {
    return;
  }

  const uint16_t modePwm = rcPwm[MODE_SWITCH_CHANNEL - 1];
  if (modePwm > MODE_SWITCH_RESET_MAX_US) return;

  // The upper position is Stabilize. Let the FC obey that direct pilot mode
  // request instead of overriding it with an AltHold command.
  if (modePwm <= MODE_SWITCH_STABILIZE_MAX_US) {
    autonomousControlActive = false;
    forceRedLed = true;
    benchRun = false;
    triggerArmed = false;
    triggerResetSinceMs = 0;
    setState(DemoState::ABORTED, "MODE_SWITCH_STABILIZE");
    return;
  }

  // The middle position is AltHold. Request it immediately so the pilot does
  // not have to wait for the next FC heartbeat to cancel the demo.
  if (demoState != DemoState::WAIT_ALT_HOLD && demoState != DemoState::RETURN_FAILED)
    beginAltHoldReturn("MODE_SWITCH_ALT_HOLD");
}

// Timed trajectory: 5s hold, 5s right ramp, 5s left ramp, 5s hold.
// SET_POSITION_TARGET_LOCAL_NED has no COMMAND_ACK. Validate actual attitude;
// mode ACKs are diagnostic, and only a new heartbeat confirms a mode change.
bool yawEndpointReached(float desiredOffsetDeg, const char *label)
{
  const float goal = wrapAngle(initialYawRad + desiredOffsetDeg * 0.01745329252f);
  const float error = wrapAngle(goal - actualYawRad) * 57.2957795f;
  Serial.print("[YAW CHECK] "); Serial.print(label);
  Serial.print(" error_deg="); Serial.println(error, 2);
  if (!attitudeReady() || fabsf(error) > YAW_ENDPOINT_TOLERANCE_DEG) {
    beginAltHoldReturn("YAW_NOT_REACHED_ALT_HOLD");
    return false;
  }
  return true;
}

void updateDemo()
{
  if (!demoRunning()) return;
  evaluateModeSwitchIntervention();
  if (!demoRunning()) return;

  const uint32_t nowMs = millis();
  const uint32_t stateElapsedMs = nowMs - stateStartedMs;

  // No control packets based on stale mode/arming data.
  if (!fcFresh()) {
    beginAltHoldReturn("FC_TIMEOUT");
    return;
  }
  if (fcFailsafe) {
    autonomousControlActive = false;
    forceRedLed = true;
    triggerArmed = false;
    benchRun = false;
    setState(DemoState::RETURN_FAILED, "FC_FAILSAFE_PILOT_REQUIRED");
    return;
  }

  if (demoState == DemoState::WAIT_ALT_HOLD ||
      demoState == DemoState::RETURN_FAILED) {
    if (heartbeatSequence != modeRequestSequence &&
        fcCustomMode == COPTER_MODE_ALT_HOLD) {
      autonomousControlActive = false;
      benchRun = false;
      forceRedLed = true;
      setState(DemoState::COMPLETE, "ALT_HOLD_CONFIRMED");
    } else if (heartbeatSequence != modeRequestSequence &&
               !fcInGuided() && fcCustomMode != COPTER_MODE_ALT_HOLD) {
      autonomousControlActive = false;
      benchRun = false;
      forceRedLed = true;
      setState(DemoState::ABORTED, "PILOT_MODE_OVERRIDE");
    } else if (demoState == DemoState::WAIT_ALT_HOLD &&
               (uint32_t)(nowMs - altHoldRequestMs) >= ALT_HOLD_RETRY_MS) {
      if (altHoldAttempts < ALT_HOLD_MAX_ATTEMPTS && rcFresh() &&
          rcPwm[5] > MODE_SWITCH_STABILIZE_MAX_US) {
        altHoldAttempts++;
        altHoldRequestMs = nowMs;
        sendAltHoldMode();
        Serial.println("[DEMO] retrying AltHold; no LAND fallback");
      } else {
        setState(DemoState::RETURN_FAILED, "RETURN_UNCONFIRMED_PILOT_REQUIRED");
      }
    }
    return;
  }

  // A known FC mode change overrides our demo. Do not re-enter Guided.
  if (!benchRun && demoState != DemoState::WAIT_GUIDED && !fcInGuided()) {
    autonomousControlActive = false;
    forceRedLed = true;
    benchRun = false;
    setState(DemoState::ABORTED, "PILOT_MODE_OVERRIDE");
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

  if (demoState == DemoState::WAIT_GUIDED) {
    if (fcInGuided() && heartbeatSequence != modeRequestSequence) {
      // Revalidate AFTER the potentially multi-second mode transition.
      if (!sensorsReady() || !rcFresh() || (!benchRun && !attitudeReady())) {
        beginAltHoldReturn("GUIDED_ADMISSION_LOST");
        return;
      }
      if (!benchRun && (distanceCm < DEMO_MIN_ALTITUDE_CM ||
          distanceCm > DEMO_MAX_ALTITUDE_CM ||
          hypotf(velocityX, velocityY) > DEMO_MAX_HORIZONTAL_SPEED_M_S ||
          fabsf(velocityZ) > DEMO_MAX_VERTICAL_SPEED_M_S)) {
        beginAltHoldReturn("GUIDED_HOVER_LOST");
        return;
      }
      autonomousControlActive = true;
      if (benchRun) {
        setState(DemoState::BENCH_ACTIVE, "BENCH_MOVE_STICK");
      } else {
        // Use the current pose, not a pre-switch snapshot that the pilot left.
        holdX = localX; holdY = localY; holdZ = localZ;
        initialYawRad = actualYawRad; targetYawRad = initialYawRad;
        demoStartedMs = nowMs;
        setState(DemoState::HOVER_FIRST, "HOVER_FIRST");
        sendHoldTarget();
      }
    } else if (fcCustomMode != COPTER_MODE_ALT_HOLD && !fcInGuided()) {
      autonomousControlActive = false;
      forceRedLed = true;
      setState(DemoState::ABORTED, "PILOT_MODE_OVERRIDE");
    } else if (stateElapsedMs >= GUIDED_MODE_TIMEOUT_MS) {
      beginAltHoldReturn("GUIDED_TIMEOUT");
    }
    return;
  }
  if (demoState == DemoState::BENCH_ACTIVE) return;

  // Endpoint checks prevent an unmoving/wrong-way craft being called complete.
  const uint32_t elapsed = nowMs - demoStartedMs;
  if (demoState == DemoState::HOVER_FIRST && elapsed >= DEMO_STAGE_MS) {
    if (!yawEndpointReached(0, "HOVER")) return;
    setState(DemoState::TURN_RIGHT, "TURN_RIGHT");
  }
  if (demoState == DemoState::TURN_RIGHT && elapsed >= 2 * DEMO_STAGE_MS) {
    if (!yawEndpointReached(DEMO_YAW_ANGLE_DEG, "RIGHT")) return;
    setState(DemoState::TURN_LEFT, "TURN_LEFT");
  }
  if (demoState == DemoState::TURN_LEFT && elapsed >= 3 * DEMO_STAGE_MS) {
    if (!yawEndpointReached(0, "LEFT")) return;
    setState(DemoState::HOVER_FINAL, "HOVER_FINAL");
  }
  if (elapsed >= DEMO_TOTAL_MS) {
    if (!yawEndpointReached(0, "FINAL")) return;
    beginAltHoldReturn("DEMO_COMPLETE_ALT_HOLD");
    return;
  }

  float offsetDeg = 0;
  if (elapsed >= DEMO_STAGE_MS && elapsed < 2 * DEMO_STAGE_MS) {
    offsetDeg = (elapsed - DEMO_STAGE_MS) * 0.001f * DEMO_YAW_RATE_DEG_S;
  } else if (elapsed >= 2 * DEMO_STAGE_MS && elapsed < 3 * DEMO_STAGE_MS) {
    offsetDeg = DEMO_YAW_ANGLE_DEG -
                (elapsed - 2 * DEMO_STAGE_MS) * 0.001f * DEMO_YAW_RATE_DEG_S;
  }
  targetYawRad = wrapAngle(initialYawRad + offsetDeg * 0.01745329252f);
  refreshHoldTarget();
}

void checkSensorFailsafe()
{
  if (!(demoMotionActive() || demoState == DemoState::WAIT_GUIDED)) {
    unsafeSinceMs = 0;
    return;
  }
  // Stale RC/heartbeat is never excused by the sensor-quality grace period.
  if (!fcFresh() || !rcFresh() || fcFailsafe) {
    beginAltHoldReturn("LINK_OR_FC_UNSAFE");
    return;
  }
  // The disarmed bench test validates only RC takeover, LED indication and
  // the AltHold request path. Do not end it because flight sensors are stale.
  if (benchRun) {
    unsafeSinceMs = 0;
    return;
  }
  if (!benchRun && !attitudeReady()) {
    beginAltHoldReturn("ATTITUDE_UNSAFE");
    return;
  }
  if (!benchRun && demoState != DemoState::WAIT_GUIDED && positionFinite) {
    if (hypotf(localX - holdX, localY - holdY) > MAX_POSITION_ERROR_M ||
        fabsf(localZ - holdZ) > MAX_HEIGHT_ERROR_M ||
        (rangeReady() && (distanceCm < DEMO_MIN_ALTITUDE_CM ||
                         distanceCm > DEMO_MAX_ALTITUDE_CM))) {
      beginAltHoldReturn("POSITION_OR_HEIGHT_LIMIT");
      return;
    }
  }
  if (sensorsReady()) {
    unsafeSinceMs = 0;
    return;
  }
  // Targets are already inhibited by sendHoldTarget while sensors are unsafe.
  if (unsafeSinceMs == 0) unsafeSinceMs = millis();
  if ((uint32_t)(millis() - unsafeSinceMs) >= BAD_SENSOR_GRACE_MS) {
    beginAltHoldReturn("SENSOR_FAIL_ALT_HOLD");
  }
}

void storeRcChannels(const mavlink_rc_channels_t &channels)
{
  rcPwm[0] = channels.chan1_raw;
  rcPwm[1] = channels.chan2_raw;
  rcPwm[2] = channels.chan3_raw;
  rcPwm[3] = channels.chan4_raw;
  rcPwm[4] = channels.chan5_raw;
  rcPwm[5] = channels.chan6_raw;
  rcPwm[6] = channels.chan7_raw;
  rcPwm[7] = channels.chan8_raw;
  rcPwm[8] = channels.chan9_raw;
  rcPwm[9] = channels.chan10_raw;
  rcPwm[10] = channels.chan11_raw;
  rcPwm[11] = channels.chan12_raw;
  rcPwm[12] = channels.chan13_raw;
  rcPwm[13] = channels.chan14_raw;
  rcPwm[14] = channels.chan15_raw;
  rcPwm[15] = channels.chan16_raw;
  rcPwm[16] = channels.chan17_raw;
  rcPwm[17] = channels.chan18_raw;
}

void handleMavlink(const mavlink_message_t &message)
{
  if (message.msgid != MAVLINK_MSG_ID_HEARTBEAT &&
      (fcSystemId == 0 || message.sysid != fcSystemId ||
       message.compid != fcComponentId)) return;
  switch (message.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
      mavlink_heartbeat_t heartbeat;
      mavlink_msg_heartbeat_decode(&message, &heartbeat);
      if (heartbeat.autopilot != MAV_AUTOPILOT_ARDUPILOTMEGA ||
          message.compid != MAV_COMP_ID_AUTOPILOT1) return;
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
          (uint32_t)(millis() - lastTelemetryRequestMs) >= 10000) {
        requestTelemetry();
      }
      break;
    }

    case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
      if (fcSystemId != 0 && message.sysid != fcSystemId) return;
      mavlink_local_position_ned_t position;
      mavlink_msg_local_position_ned_decode(&message, &position);
      positionFinite = isfinite(position.x) && isfinite(position.y) &&
        isfinite(position.z) && isfinite(position.vx) &&
        isfinite(position.vy) && isfinite(position.vz);
      if (!positionFinite) { lastPositionMs = 0; return; }
      if (lastPositionMs && position.time_boot_ms == lastPositionBootMs) return;
      lastPositionBootMs = position.time_boot_ms;
      localX = position.x;
      localY = position.y;
      localZ = position.z;
      velocityX = position.vx;
      velocityY = position.vy;
      velocityZ = position.vz;
      lastPositionMs = millis();
      break;
    }

    case MAVLINK_MSG_ID_ATTITUDE: {
      mavlink_attitude_t attitude;
      mavlink_msg_attitude_decode(&message, &attitude);
      if (!isfinite(attitude.yaw)) { lastAttitudeMs = 0; return; }
      if (lastAttitudeMs && attitude.time_boot_ms == lastAttitudeBootMs) return;
      lastAttitudeBootMs = attitude.time_boot_ms;
      actualYawRad = wrapAngle(attitude.yaw);
      lastAttitudeMs = millis();
      break;
    }

    case MAVLINK_MSG_ID_OPTICAL_FLOW: {
      if (fcSystemId != 0 && message.sysid != fcSystemId) return;
      mavlink_optical_flow_t flow;
      mavlink_msg_optical_flow_decode(&message, &flow);
      flowQuality = flow.quality;
      lastFlowMs = millis();
      break;
    }

    case MAVLINK_MSG_ID_DISTANCE_SENSOR: {
      if (fcSystemId != 0 && message.sysid != fcSystemId) return;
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
      if (fcSystemId != 0 && message.sysid != fcSystemId) return;
      mavlink_rc_channels_t channels;
      mavlink_msg_rc_channels_decode(&message, &channels);
      if (channels.chancount < MODE_SWITCH_CHANNEL) return;
      storeRcChannels(channels);
      lastRcMs = millis();
      evaluateModeSwitchIntervention();
      evaluateStickIntervention();
      break;
    }

    case MAVLINK_MSG_ID_COMMAND_ACK: {
      mavlink_command_ack_t ack;
      mavlink_msg_command_ack_decode(&message, &ack);
      if ((ack.target_system && ack.target_system != XIAO_SYSTEM_ID) ||
          (ack.target_component && ack.target_component != XIAO_COMPONENT_ID)) return;
      Serial.print("[ACK] command=");
      Serial.print(ack.command);
      Serial.print(" result=");
      Serial.println(ack.result);
      if (ack.command == MAV_CMD_DO_SET_MODE &&
          ack.result != MAV_RESULT_ACCEPTED && ack.result != MAV_RESULT_IN_PROGRESS) {
        if (demoState == DemoState::WAIT_GUIDED)
          beginAltHoldReturn("GUIDED_REJECTED");
        else if (demoState == DemoState::WAIT_ALT_HOLD)
          Serial.println("[MODE] return rejected; pilot may select Stabilize");
      }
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

void printStatus()
{
  if (!Serial) return;
  Serial.print("[STATUS] mode=");
  Serial.print(fcCustomMode);
  Serial.print(" armed=");
  Serial.print(fcArmed() ? 1 : 0);
  Serial.print(" rc6=");
  Serial.print(rcPwm[5]);
  Serial.print(" distance=");
  Serial.print(distanceCm);
  Serial.print("cm quality=");
  Serial.print(flowQuality);
  Serial.print(" trigger=");
  Serial.print(triggerArmed ? "ready" : "locked");
  Serial.print(" demo=");
  Serial.print(demoRunning() ? "running" : "idle");
  Serial.print(" state="); Serial.print((uint8_t)demoState);
  Serial.print(" fc_fresh="); Serial.print(fcFresh());
  Serial.print(" yaw_actual_deg=");
  if (attitudeReady()) Serial.print(actualYawRad * 57.2957795f, 2);
  else Serial.print("NA");
  Serial.print(" yaw_target_deg="); Serial.print(targetYawRad * 57.2957795f, 2);
  Serial.print(" yaw_error_deg=");
  if (attitudeReady()) Serial.println(yawErrorDeg(), 2);
  else Serial.println("NA");
}

void setup()
{
  Serial.begin(USB_BAUD_RATE);

  statusLed.begin();
  statusLed.setBrightness(STATUS_LED_BRIGHTNESS);
  statusLed.clear();
  statusLed.show();
  // Startup self-test: red 0.5 s, green 0.5 s, then normal RC6 display.
  statusLed.setPixelColor(0, statusLed.Color(255, 0, 0));
  statusLed.show();
  delay(500);
  statusLed.setPixelColor(0, statusLed.Color(0, 255, 0));
  statusLed.show();
  delay(500);
  statusLed.clear();
  statusLed.show();
  renderedLedState = 255;
  updateLed();

  // A bounded wait keeps USB serial convenient without blocking PC-free flight.
  const uint32_t usbWaitStartedMs = millis();
  while (!Serial && (uint32_t)(millis() - usbWaitStartedMs) < 3000) {
  }

  Serial1.begin(FC_BAUD_RATE);

  Serial.println();
  Serial.println("XIAO RC-switch hands-off demo v2 POSITION_YAW started.");
  Serial.println("PC/BLE is not required during flight.");
  Serial.println("FLTMODE_CH=6, middle=AltHold, lower=AltHold trigger required.");
  Serial.println("AltHold hover -> lower RC6 trigger -> Guided 20s -> AltHold.");
  Serial.println("CH1-CH4 movement >=120us for 100ms -> AltHold request and red LED.");
  Serial.println("When DISARMED, lower RC6 starts a persistent LED/stick-abort bench test without Guided.");
  Serial.println("Position + yaw targets at 10Hz; no CONDITION_YAW ACK 115 expected.");
  Serial.println("No automatic ARM/TAKEOFF/LAND. RETURN_UNCONFIRMED requires pilot takeover.");
}

void loop()
{
  for (uint16_t bytes = 0; bytes < 512 && Serial1.available() > 0; bytes++) {
    const uint8_t value = Serial1.read();
    if (mavlink_parse_char(
          MAVLINK_COMM_0, value, &mavMessage, &mavStatus)) {
      handleMavlink(mavMessage);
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
    printStatus();
  }

  updateModeSwitchTrigger();
  evaluateModeSwitchIntervention();
  checkSensorFailsafe();
  updateDemo();
  updateLed();
}
