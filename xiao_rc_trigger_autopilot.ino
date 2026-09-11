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
static const uint32_t COPTER_MODE_LAND = 9;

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

// External WS2812B status LED on D0.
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
static const uint32_t HOLD_TARGET_INTERVAL_MS = 500;
static const uint32_t GUIDED_MODE_TIMEOUT_MS = 5000;

// Freshness, stick intervention and return-to-manual limits.
static const uint32_t HEARTBEAT_TIMEOUT_MS = 2500;
static const uint32_t SENSOR_TIMEOUT_MS = 1000;
static const uint32_t RC_TIMEOUT_MS = 500;
static const uint32_t BAD_SENSOR_GRACE_MS = 1500;
static const uint16_t RC_OVERRIDE_THRESHOLD_US = 100;
static const uint32_t RC_OVERRIDE_CONFIRM_MS = 100;
static const uint32_t ALT_HOLD_RETRY_MS = 400;
static const uint8_t ALT_HOLD_MAX_ATTEMPTS = 3;

mavlink_message_t mavMessage;
mavlink_status_t mavStatus;

uint8_t fcSystemId = 0;
uint8_t fcComponentId = 0;
uint8_t fcBaseMode = 0;
uint32_t fcCustomMode = COPTER_MODE_STABILIZE;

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
  LANDING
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
  return fcFresh() && fresh(lastPositionMs, SENSOR_TIMEOUT_MS) &&
         fresh(lastFlowMs, SENSOR_TIMEOUT_MS) &&
         flowQuality >= MIN_FLOW_QUALITY && rangeReady();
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
  uint8_t desiredState = 1; // solid red
  if (!forceRedLed && autonomousControlActive && fcFresh() && fcInGuided()) {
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
  lastTelemetryRequestMs = millis();
  telemetryRequested = true;
  Serial.println("[REQUEST] position/flow/range 5Hz, RC 20Hz");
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

void sendLandMode()
{
  sendCommandLong(MAV_CMD_NAV_LAND);
  autonomousControlActive = false;
  forceRedLed = true;
  demoState = DemoState::LANDING;
  stateStartedMs = millis();
  Serial.println("[FAILSAFE] LAND requested because AltHold was not confirmed");
}

void sendHoldTarget()
{
  mavlink_message_t message;
  const uint16_t positionOnlyMask = 3576;
  mavlink_msg_set_position_target_local_ned_pack(
    XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &message,
    millis(), fcSystemId, fcComponentId,
    MAV_FRAME_LOCAL_NED, positionOnlyMask,
    holdX, holdY, holdZ,
    0, 0, 0,
    0, 0, 0,
    0, 0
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

void sendRelativeYaw(float degrees, float direction)
{
  sendCommandLong(
    MAV_CMD_CONDITION_YAW,
    degrees,
    DEMO_YAW_RATE_DEG_S,
    direction,
    1.0f
  );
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
  forceRedLed = true;
  renderedLedState = 255;
  updateLed();
  altHoldAttempts = 1;
  altHoldRequestMs = millis();
  sendAltHoldMode();
  setState(DemoState::WAIT_ALT_HOLD, reason);
}

void evaluateStickIntervention()
{
  if (!demoMotionActive() || (!fcArmed() && !benchRun) ||
      !autonomousControlActive) {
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

  if ((uint32_t)(nowMs - rcOverrideCandidateMs) >=
      RC_OVERRIDE_CONFIRM_MS) {
    Serial.print("[RC OVERRIDE] CH");
    Serial.print(movedIndex + 1);
    Serial.println(" moved");
    beginAltHoldReturn("RC_OVERRIDE_ALT_HOLD");
  }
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
  if (!sensorsReady() || !rcFresh()) {
    Serial.println("[START REJECT] telemetry/sensor/RC is not ready");
    return false;
  }
  if (distanceCm < DEMO_MIN_ALTITUDE_CM ||
      distanceCm > DEMO_MAX_ALTITUDE_CM) {
    Serial.println("[START REJECT] altitude must be 40-120cm");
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
    sendAltHoldMode();
    Serial.println("[START REJECT] staying in AltHold");
    return;
  }

  holdX = localX;
  holdY = localY;
  holdZ = localZ;
  lastHoldTargetMs = 0;
  unsafeSinceMs = 0;
  forceRedLed = false;
  benchRun = false;
  captureRcBaseline();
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

  if (!sensorsReady() || !rcFresh() || !probablyLanded()) {
    autonomousControlActive = false;
    forceRedLed = true;
    sendAltHoldMode();
    Serial.println("[BENCH REJECT] sensors/RC/landed check failed");
    return;
  }

  benchRun = true;
  autonomousControlActive = false;
  forceRedLed = false;
  captureRcBaseline();
  sendGuidedMode();
  setState(DemoState::WAIT_GUIDED, "BENCH_GUIDED");
}

void updateModeSwitchTrigger()
{
  if (!rcFresh() || demoRunning()) return;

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
  if (!demoRunning() ||
      demoState == DemoState::WAIT_ALT_HOLD ||
      demoState == DemoState::LANDING) {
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
    setState(DemoState::ABORTED, "MODE_SWITCH_STABILIZE");
    return;
  }

  // The middle position is AltHold. Request it immediately so the pilot does
  // not have to wait for the next FC heartbeat to cancel the demo.
  beginAltHoldReturn("MODE_SWITCH_ALT_HOLD");
}

void updateDemo()
{
  if (!demoRunning()) return;

  const uint32_t nowMs = millis();
  const uint32_t stateElapsedMs = nowMs - stateStartedMs;

  switch (demoState) {
    case DemoState::WAIT_GUIDED:
      if (!fcArmed() && !benchRun) {
        autonomousControlActive = false;
        forceRedLed = true;
        setState(DemoState::ABORTED, "DISARMED");
      } else if (fcInGuided()) {
        autonomousControlActive = true;
        if (benchRun) {
          setState(DemoState::BENCH_ACTIVE, "BENCH_MOVE_STICK");
        } else {
          demoStartedMs = nowMs;
          sendHoldTarget();
          setState(DemoState::HOVER_FIRST, "HOVER_FIRST");
        }
      } else if (fcCustomMode != COPTER_MODE_ALT_HOLD) {
        autonomousControlActive = false;
        forceRedLed = false;
        setState(DemoState::ABORTED, "PILOT_MODE_OVERRIDE");
      } else if (stateElapsedMs >= GUIDED_MODE_TIMEOUT_MS) {
        autonomousControlActive = false;
        forceRedLed = true;
        setState(DemoState::ABORTED, "GUIDED_TIMEOUT");
      }
      break;

    case DemoState::BENCH_ACTIVE:
      if (fcArmed()) {
        beginAltHoldReturn("BENCH_ARMED_ABORT");
      } else if (!fcInGuided()) {
        autonomousControlActive = false;
        forceRedLed = false;
        benchRun = false;
        setState(DemoState::COMPLETE, "BENCH_MANUAL_MODE");
      }
      break;

    case DemoState::HOVER_FIRST:
      refreshHoldTarget();
      if (!fcArmed()) {
        autonomousControlActive = false;
        setState(DemoState::ABORTED, "DISARMED");
      } else if (!fcInGuided()) {
        autonomousControlActive = false;
        forceRedLed = false;
        setState(DemoState::ABORTED, "PILOT_MODE_OVERRIDE");
      } else if (stateElapsedMs >= DEMO_STAGE_MS) {
        sendRelativeYaw(DEMO_YAW_ANGLE_DEG, 1.0f);
        setState(DemoState::TURN_RIGHT, "TURN_RIGHT");
      }
      break;

    case DemoState::TURN_RIGHT:
      refreshHoldTarget();
      if (!fcArmed()) {
        autonomousControlActive = false;
        setState(DemoState::ABORTED, "DISARMED");
      } else if (!fcInGuided()) {
        autonomousControlActive = false;
        forceRedLed = false;
        setState(DemoState::ABORTED, "PILOT_MODE_OVERRIDE");
      } else if (stateElapsedMs >= DEMO_STAGE_MS) {
        sendRelativeYaw(DEMO_YAW_ANGLE_DEG, -1.0f);
        setState(DemoState::TURN_LEFT, "TURN_LEFT");
      }
      break;

    case DemoState::TURN_LEFT:
      refreshHoldTarget();
      if (!fcArmed()) {
        autonomousControlActive = false;
        setState(DemoState::ABORTED, "DISARMED");
      } else if (!fcInGuided()) {
        autonomousControlActive = false;
        forceRedLed = false;
        setState(DemoState::ABORTED, "PILOT_MODE_OVERRIDE");
      } else if (stateElapsedMs >= DEMO_STAGE_MS) {
        setState(DemoState::HOVER_FINAL, "HOVER_FINAL");
      }
      break;

    case DemoState::HOVER_FINAL:
      refreshHoldTarget();
      if (!fcArmed()) {
        autonomousControlActive = false;
        setState(DemoState::ABORTED, "DISARMED");
      } else if (!fcInGuided()) {
        autonomousControlActive = false;
        forceRedLed = false;
        setState(DemoState::ABORTED, "PILOT_MODE_OVERRIDE");
      } else if ((uint32_t)(nowMs - demoStartedMs) >= DEMO_TOTAL_MS) {
        beginAltHoldReturn("DEMO_COMPLETE_ALT_HOLD");
      }
      break;

    case DemoState::WAIT_ALT_HOLD:
      if (!fcArmed() && !benchRun) {
        autonomousControlActive = false;
        forceRedLed = false;
        setState(DemoState::COMPLETE, "COMPLETE_DISARMED");
      } else if (fcCustomMode == COPTER_MODE_ALT_HOLD) {
        autonomousControlActive = false;
        forceRedLed = false;
        benchRun = false;
        setState(DemoState::COMPLETE, "ALT_HOLD_CONFIRMED");
      } else if (!fcInGuided()) {
        autonomousControlActive = false;
        forceRedLed = false;
        benchRun = false;
        setState(DemoState::ABORTED, "PILOT_MODE_OVERRIDE");
      } else if ((uint32_t)(nowMs - altHoldRequestMs) >= ALT_HOLD_RETRY_MS) {
        if (altHoldAttempts < ALT_HOLD_MAX_ATTEMPTS) {
          altHoldAttempts++;
          altHoldRequestMs = nowMs;
          sendAltHoldMode();
          Serial.println("[DEMO] retrying AltHold");
        } else {
          sendLandMode();
        }
      }
      break;

    case DemoState::LANDING:
      if (!fcArmed()) {
        forceRedLed = false;
        benchRun = false;
        setState(DemoState::COMPLETE, "LAND_COMPLETE");
      }
      break;

    case DemoState::IDLE:
    case DemoState::COMPLETE:
    case DemoState::ABORTED:
      break;
  }
}

void checkSensorFailsafe()
{
  if (!demoMotionActive() || !fcArmed() || !autonomousControlActive) {
    unsafeSinceMs = 0;
    return;
  }

  if (sensorsReady() && rcFresh()) {
    unsafeSinceMs = 0;
    return;
  }

  if (unsafeSinceMs == 0) {
    unsafeSinceMs = millis();
    return;
  }

  if ((uint32_t)(millis() - unsafeSinceMs) >= BAD_SENSOR_GRACE_MS) {
    Serial.println("[FAILSAFE] sensor/RC data unsafe");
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
  switch (message.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
      mavlink_heartbeat_t heartbeat;
      mavlink_msg_heartbeat_decode(&message, &heartbeat);
      if (heartbeat.autopilot != MAV_AUTOPILOT_ARDUPILOTMEGA) return;

      fcSystemId = message.sysid;
      fcComponentId = message.compid;
      fcBaseMode = heartbeat.base_mode;
      fcCustomMode = heartbeat.custom_mode;
      lastHeartbeatMs = millis();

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
      localX = position.x;
      localY = position.y;
      localZ = position.z;
      velocityX = position.vx;
      velocityY = position.vy;
      velocityZ = position.vz;
      lastPositionMs = millis();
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
      Serial.print("[ACK] command=");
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

void printStatus()
{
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
  Serial.println(demoRunning() ? "running" : "idle");
}

void setup()
{
  Serial.begin(USB_BAUD_RATE);

  statusLed.begin();
  statusLed.setBrightness(STATUS_LED_BRIGHTNESS);
  statusLed.clear();
  statusLed.show();
  updateLed();

  // A bounded wait keeps USB serial convenient without blocking PC-free flight.
  const uint32_t usbWaitStartedMs = millis();
  while (!Serial && (uint32_t)(millis() - usbWaitStartedMs) < 3000) {
  }

  Serial1.begin(FC_BAUD_RATE);

  Serial.println();
  Serial.println("XIAO RC-switch hands-off demo started.");
  Serial.println("PC/BLE is not required during flight.");
  Serial.println("FLTMODE_CH=6, middle=AltHold, lower=AltHold trigger required.");
  Serial.println("AltHold hover -> lower RC6 trigger -> Guided 20s -> AltHold.");
  Serial.println("Stick intervention -> immediate AltHold and red LED.");
}

void loop()
{
  while (Serial1.available() > 0) {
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
  checkSensorFailsafe();
  updateDemo();
  updateLed();
}
