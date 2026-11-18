/**
 * @file XIAO_MAVLink_Bluetooth.ino
 * @brief Autonomous Companion Controller & Safety Supervisor for NTM Drone
 * 
 * Hardware:
 *  - Seeed Studio XIAO nRF52840 Sense
 *  - Serial1 (D6/TX, D7/RX) connected to Flight Controller TELEM port (115200 baud)
 *  - Onboard NeoPixel (D0) for mission status LED feedback
 *  - BLE Nordic UART Service (NUS) for Real-time Telemetry & Trajectory Commands
 * 
 * Supported Mission Flow & Flight Modes:
 *  1. STANDBY: Ground check in ALT_HOLD (FlowQuality >= 35, LiDAR > 0, Level <= 15 deg).
 *  2. ARMING: Triggered via BLE ("START"), RC transmitter switch, or Serial ('t').
 *  3. CLIMBING: Switch to GUIDED, climb smoothly to target altitude (0.75 m).
 *  4. LOITER_HOVER: Switch to LOITER (optical flow + LiDAR position hold).
 *  5. GUIDED_TRAJECTORY: Follow real-time NED setpoints streamed from GCS (Circle, Ellipse, Line).
 *  6. DESCENT: Switch to LAND mode, descend vertically at 0.3 m/s.
 *  7. TOUCHDOWN: Detect LiDAR <= 6.5 cm, execute instant DISARM (zero bounce/flip).
 *  8. COMPLETE: Mission finished safely on the ground.
 *
 * Safety Interventions:
 *  - Pilot RC stick movement (>= 100 us): Instantly aborts to manual ALT_HOLD.
 *  - BLE command "ABORT" or "LAND": Instantly aborts or commands immediate landing.
 *  - Sensor timeout (> 1.5 s) or tilt > 25 deg: Automatic failsafe landing.
 *  - Trajectory stream timeout (> 1.5 s): Automatic fallback to LOITER hover.
 */

#include <Arduino.h>
#include <ArduinoBLE.h>
#include <Adafruit_NeoPixel.h>
#include "src/common/mavlink.h"
#include "LandingSafetyLogic.h"

// =============================================================================
// Constants & Mission Configuration
// =============================================================================
static const uint32_t USB_BAUD_RATE           = 115200;
static const uint32_t FC_BAUD_RATE            = 115200;

static const uint8_t  XIAO_SYS_ID             = 1;
static const uint8_t  XIAO_COMP_ID            = MAV_COMP_ID_ONBOARD_COMPUTER;

// ArduPilot Copter Flight Modes
static const uint32_t COPTER_MODE_STABILIZE   = 0;
static const uint32_t COPTER_MODE_ALT_HOLD    = 2;
static const uint32_t COPTER_MODE_GUIDED      = 4;
static const uint32_t COPTER_MODE_LOITER      = 5;
static const uint32_t COPTER_MODE_LAND        = 9;
static const uint32_t COPTER_MODE_FLOWHOLD    = 22;

// Flight Mission Parameters
static const float    TARGET_ALTITUDE_M       = 0.75f;  // Target hover altitude (m)
static const float    CLIMB_SPEED_M_S         = 0.30f;  // Guided ascent speed (m/s)
static const uint32_t DEFAULT_HOVER_TIMEOUT_MS= 60000;  // Default hover ceiling if no GCS command (60s)
static const uint32_t TAKEOFF_TIMEOUT_MS      = 12000;  // Max climb duration before abort

// Safety Limits
static const uint8_t  MIN_FLOW_QUALITY        = 35;     // Min optical flow quality for takeoff
static const float    MAX_FLIGHT_TILT_DEG     = 25.0f;  // Max tilt allowed in flight before abort
static const uint32_t HEARTBEAT_TIMEOUT_MS    = HEARTBEAT_FRESHNESS_LIMIT_MS;   // FC connection timeout (2500ms)
static const uint32_t SENSOR_TIMEOUT_MS       = 1500;   // Flow & LiDAR data timeout
static const uint32_t RC_TIMEOUT_MS           = 500;    // Transmitter signal timeout
static const uint16_t RC_OVERRIDE_DELTA_US    = 100;    // Stick movement threshold for manual takeover
static const uint32_t TRAJECTORY_TIMEOUT_MS   = 1500;   // Timeout for streaming NED setpoints before falling back to LOITER

// Transmitter Switch Channel (CH6)
static const uint8_t  MODE_SWITCH_CHANNEL     = 6;
static const uint16_t SWITCH_TRIGGER_MIN_US   = 1750;
static const uint16_t SWITCH_RESET_MAX_US     = 1700;

// Status LED (Onboard NeoPixel on D0)
static const uint8_t  STATUS_LED_PIN          = D0;
static const uint8_t  STATUS_LED_BRIGHTNESS   = 80;
Adafruit_NeoPixel statusLed(1, STATUS_LED_PIN, NEO_GRB + NEO_KHZ800);

// =============================================================================
// State Machine Enumeration
// =============================================================================
enum class FlightPhase : uint8_t {
  STANDBY           = 0,  // On ground, monitoring pre-arm sensors in ALT_HOLD
  ARMING            = 1,  // Arm command sent, confirming motor spin
  CLIMBING          = 2,  // In GUIDED mode, ascending smoothly to 0.75m
  LOITER_HOVER      = 3,  // In LOITER mode, holding position via Optical Flow + LiDAR
  GUIDED_TRAJECTORY = 4,  // In GUIDED mode, tracking streaming setpoints from GCS
  DESCENT           = 5,  // In LAND mode, descending smoothly toward ground
  TOUCHDOWN         = 6,  // Ground contact detected (LiDAR <= 6.5cm), executing forced DISARM
  COMPLETE          = 7,  // Safe on ground, disarmed, mission finished
  MANUAL_OVERRIDE   = 8   // Pilot moved stick / ABORT received -> manual ALT_HOLD recovery
};

FlightPhase currentPhase = FlightPhase::STANDBY;

// =============================================================================
// Telemetry & State Variables
// =============================================================================
mavlink_message_t mavMessage;
mavlink_status_t  mavStatus;

uint8_t  fcSystemId     = 0;
uint8_t  fcComponentId  = 0;
uint8_t  fcBaseMode     = 0;
uint32_t fcCustomMode   = COPTER_MODE_STABILIZE;
bool     fcFailsafe     = false;

float    localX         = 0.0f;
float    localY         = 0.0f;
float    localZ         = 0.0f;
float    velocityX      = 0.0f;
float    velocityY      = 0.0f;
float    velocityZ      = 0.0f;
float    rollRad        = 0.0f;
float    pitchRad       = 0.0f;
float    yawRad         = 0.0f;
uint8_t  flowQuality    = 0;
uint16_t distanceCm     = 0;
float    batteryVoltage = 0.0f;
String   rejectReason   = "NONE";
LandingSafetyState landingSafetyState;

// Timers & Sequence tracking
uint32_t lastHeartbeatMs        = 0;
uint32_t lastPositionMs         = 0;
uint32_t posTimeBootMs          = 0;
uint32_t lastFlowMs             = 0;
uint32_t lastRangeMs            = 0;
uint32_t rangeTimeBootMs        = 0;
uint32_t lastRcMs               = 0;
uint32_t lastAttitudeMs         = 0;
uint32_t lastBleSendMs          = 0;
uint32_t lastTargetSendMs       = 0;
uint32_t phaseStartedMs         = 0;
uint32_t rcOverrideCandidateMs  = 0;
uint32_t sensorUnsafeSinceMs    = 0;
uint32_t lastTgtReceivedMs      = 0;

// Trajectory setpoint streamed from GCS (NED frame: X=North/Forward, Y=East/Right, Z=Down)
float    tgtPosX_ned            = 0.0f;
float    tgtPosY_ned            = 0.0f;
float    tgtPosZ_ned            = -0.75f;
float    tgtVx_ned              = 0.0f;
float    tgtVy_ned              = 0.0f;
float    tgtVz_ned              = 0.0f;
float    tgtYaw_rad             = 0.0f;

// Origin offset captured at takeoff
float    takeoffOriginX         = 0.0f;
float    takeoffOriginY         = 0.0f;

// RC Transmitter Baseline for Stick Intervention
uint16_t rcPwm[18]       = {0};
uint16_t rcBaseline[4]   = {1500, 1500, 1500, 1500};
bool     switchArmed     = false;

// =============================================================================
// Helper Functions: Checks & Validations
// =============================================================================
bool fresh(uint32_t timestamp, uint32_t timeoutMs) {
  uint32_t now = millis();
  if (timestamp == 0 || now < timestamp) return false; // Clock retrograde or not initialized
  return (uint32_t)(now - timestamp) < timeoutMs;
}

bool isArmed() {
  return (fcBaseMode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
}

float getAltitudeM() {
  if (fresh(lastRangeMs, SENSOR_TIMEOUT_MS) && distanceCm > 0) {
    return distanceCm * 0.01f;
  }
  return -localZ;
}

#ifndef RAD_TO_DEG
#define RAD_TO_DEG 57.29577951308232f
#endif

float getTiltDeg() {
  float rDeg = rollRad * RAD_TO_DEG;
  float pDeg = pitchRad * RAD_TO_DEG;
  return sqrtf(rDeg * rDeg + pDeg * pDeg);
}

bool isFcConnected() {
  return fresh(lastHeartbeatMs, HEARTBEAT_TIMEOUT_MS);
}

bool isRcFresh() {
  return fresh(lastRcMs, RC_TIMEOUT_MS);
}

bool isPreArmReady() {
  if (!isFcConnected()) {
    rejectReason = "FC Disconnected";
    return false;
  }
  if (fcFailsafe) {
    rejectReason = "FC Failsafe Active";
    return false;
  }
  if (!fresh(lastFlowMs, SENSOR_TIMEOUT_MS) || flowQuality < MIN_FLOW_QUALITY) {
    rejectReason = "Flow Qual < 35";
    return false;
  }
  if (!fresh(lastRangeMs, SENSOR_TIMEOUT_MS) || distanceCm == 0) {
    rejectReason = "LiDAR Range Invalid";
    return false;
  }
  if (getTiltDeg() > MAX_LEVEL_TILT_DEG) {
    rejectReason = "Vehicle Not Level";
    return false;
  }
  if (isArmed()) {
    rejectReason = "Already Armed";
    return false;
  }
  rejectReason = "READY";
  return true;
}

// =============================================================================
// BLE Service & Characteristics (Nordic UART Service)
// =============================================================================
BLEService        uartService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
BLECharacteristic rxChar("6E400002-B5A3-F393-E0A9-E50E24DCCA9E", BLEWrite | BLEWriteWithoutResponse, 64);
BLECharacteristic txChar("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", BLENotify, 64);

// =============================================================================
// MAVLink Output Helpers
// =============================================================================
void sendMavlink(mavlink_message_t &msg) {
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial1.write(buf, len);
}

void sendHeartbeat() {
  mavlink_message_t msg;
  mavlink_msg_heartbeat_pack(
    XIAO_SYS_ID, XIAO_COMP_ID, &msg,
    MAV_TYPE_ONBOARD_CONTROLLER,
    MAV_AUTOPILOT_INVALID,
    0, 0, MAV_STATE_ACTIVE
  );
  sendMavlink(msg);
}

void sendCommandLong(uint16_t command, float p1=0, float p2=0, float p3=0, float p4=0, float p5=0, float p6=0, float p7=0) {
  if (fcSystemId == 0) return;
  mavlink_message_t msg;
  mavlink_msg_command_long_pack(
    XIAO_SYS_ID, XIAO_COMP_ID, &msg,
    fcSystemId, fcComponentId,
    command, 0,
    p1, p2, p3, p4, p5, p6, p7
  );
  sendMavlink(msg);
}

void setFlightMode(uint32_t customMode) {
  sendCommandLong(
    MAV_CMD_DO_SET_MODE,
    (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    (float)customMode
  );
}

void sendArmCommand(bool arm) {
  sendCommandLong(
    MAV_CMD_COMPONENT_ARM_DISARM,
    arm ? 1.0f : 0.0f,
    arm ? 0.0f : 21196.0f // 21196 = force disarm on ground contact
  );
}

void requestDataStreams() {
  mavlink_message_t msg;
  mavlink_msg_request_data_stream_pack(
    XIAO_SYS_ID, XIAO_COMP_ID, &msg,
    fcSystemId, fcComponentId,
    0,  // MAV_DATA_STREAM_ALL
    10, // 10 Hz
    1   // Start
  );
  sendMavlink(msg);
}

void sendClimbSetpoint(float targetZ_ned, float vz_ned) {
  if (fcSystemId == 0) return;
  mavlink_message_t msg;
  // Use Position Z and Velocity Z; ignore X, Y position/velocity and accelerations
  // Mask: 0b0000110111110011 -> controls Z position and Z velocity
  static const uint16_t climbMask = 0b0000110111110011;
  mavlink_msg_set_position_target_local_ned_pack(
    XIAO_SYS_ID, XIAO_COMP_ID, &msg,
    millis(), fcSystemId, fcComponentId,
    MAV_FRAME_LOCAL_NED, climbMask,
    0.0f, 0.0f, targetZ_ned,
    0.0f, 0.0f, vz_ned,
    0.0f, 0.0f, 0.0f,
    yawRad, 0.0f
  );
  sendMavlink(msg);
}

void sendTrajectorySetpoint(float x_ned, float y_ned, float z_ned, float vx_ned, float vy_ned, float vz_ned, float yaw_rad) {
  if (fcSystemId == 0) return;
  mavlink_message_t msg;
  // Mask = 0b0000110111000000 (0x0DC0) -> controls Pos XYZ, Vel XYZ, Yaw
  static const uint16_t trajMask = 0x0DC0;
  mavlink_msg_set_position_target_local_ned_pack(
    XIAO_SYS_ID, XIAO_COMP_ID, &msg,
    millis(), fcSystemId, fcComponentId,
    MAV_FRAME_LOCAL_NED, trajMask,
    x_ned, y_ned, z_ned,
    vx_ned, vy_ned, vz_ned,
    0.0f, 0.0f, 0.0f,
    yaw_rad, 0.0f
  );
  sendMavlink(msg);
}

// =============================================================================
// Status LED Handler (NeoPixel on D0)
// =============================================================================
void updateStatusLed() {
  uint32_t now = millis();
  switch (currentPhase) {
    case FlightPhase::STANDBY:
      // Solid Cyan (Ready) or Slow Blink Yellow (Waiting for sensor checks)
      if (isPreArmReady()) {
        statusLed.setPixelColor(0, statusLed.Color(0, 150, 200)); // Cyan
      } else {
        bool blink = ((now / 500) % 2) == 0;
        statusLed.setPixelColor(0, blink ? statusLed.Color(200, 150, 0) : 0);
      }
      break;

    case FlightPhase::ARMING:
    case FlightPhase::CLIMBING:
      // Fast Blink Orange (Ascending in Guided)
      {
        bool blink = ((now / 150) % 2) == 0;
        statusLed.setPixelColor(0, blink ? statusLed.Color(255, 120, 0) : 0);
      }
      break;

    case FlightPhase::LOITER_HOVER:
      // Solid Vibrant Green (Optical Flow Loiter Hold)
      statusLed.setPixelColor(0, statusLed.Color(0, 255, 30));
      break;

    case FlightPhase::GUIDED_TRAJECTORY:
      // Pulsing Magenta (Tracking Active GCS Trajectory: Circle/Ellipse/Line)
      {
        uint8_t bright = (uint8_t)(120 + 100 * sinf(now * 0.008f));
        statusLed.setPixelColor(0, statusLed.Color(bright, 0, bright));
      }
      break;

    case FlightPhase::DESCENT:
      // Pulsing Amber (Descending in LAND)
      {
        uint8_t bright = (uint8_t)(100 + 100 * sinf(now * 0.006f));
        statusLed.setPixelColor(0, statusLed.Color(bright, bright / 2, 0));
      }
      break;

    case FlightPhase::TOUCHDOWN:
    case FlightPhase::COMPLETE:
      // Solid Calming Blue (Mission Accomplished)
      statusLed.setPixelColor(0, statusLed.Color(0, 50, 255));
      break;

    case FlightPhase::MANUAL_OVERRIDE:
    default:
      // Fast Flash Red (Pilot Takeover / Abort Alert)
      {
        bool blink = ((now / 100) % 2) == 0;
        statusLed.setPixelColor(0, blink ? statusLed.Color(255, 0, 0) : 0);
      }
      break;
  }
  statusLed.show();
}

// =============================================================================
// State Transition Handler
// =============================================================================
void setPhase(FlightPhase newPhase, const char *reason) {
  currentPhase = newPhase;
  phaseStartedMs = millis();
  if (newPhase == FlightPhase::DESCENT) {
    landingSafetyState.init(phaseStartedMs);
  }
  Serial.print("\n[PHASE] -> ");
  Serial.print(reason);
  Serial.print(" (time: ");
  Serial.print(millis() / 1000.0f, 2);
  Serial.println("s)");
}

void triggerAutonomousMission() {
  if (currentPhase != FlightPhase::STANDBY && currentPhase != FlightPhase::COMPLETE) {
    Serial.println("[START_REJECT] Mission already running or aborted.");
    return;
  }
  if (!isPreArmReady()) {
    Serial.print("[START_REJECT] Pre-arm conditions not satisfied: ");
    Serial.println(rejectReason);
    return;
  }

  // Capture RC Stick baseline for intervention detection
  if (isRcFresh()) {
    for (uint8_t i = 0; i < 4; i++) rcBaseline[i] = rcPwm[i];
  }

  // Step 1: Ensure FC is in ALT_HOLD before Arming
  Serial.println("[MISSION] Initializing Takeoff Sequence...");
  setFlightMode(COPTER_MODE_ALT_HOLD);
  delay(100);

  // Send ARM command
  Serial.println("[MISSION] Commanding Motor ARM in ALT_HOLD...");
  sendArmCommand(true);
  setPhase(FlightPhase::ARMING, "ARMING_IN_ALT_HOLD");
}

void abortToManual(const char *reason) {
  Serial.print("\n[ABORT] Manual Takeover Triggered: ");
  Serial.println(reason);
  setFlightMode(COPTER_MODE_ALT_HOLD);
  setPhase(FlightPhase::MANUAL_OVERRIDE, reason);
}

void commandImmediateLanding(const char *reason) {
  Serial.print("\n[LANDING] Commanding Immediate LAND Mode: ");
  Serial.println(reason);
  setFlightMode(COPTER_MODE_LAND);
  setPhase(FlightPhase::DESCENT, reason);
}

// =============================================================================
// Pilot Stick Intervention Check
// =============================================================================
void checkPilotIntervention() {
  // Only monitor during autonomous flight phases
  if (currentPhase != FlightPhase::CLIMBING &&
      currentPhase != FlightPhase::LOITER_HOVER &&
      currentPhase != FlightPhase::GUIDED_TRAJECTORY &&
      currentPhase != FlightPhase::DESCENT) {
    rcOverrideCandidateMs = 0;
    return;
  }

  if (!isRcFresh()) return;

  // Check if roll, pitch, throttle, or yaw stick deviated significantly from baseline
  bool stickMoved = false;
  for (uint8_t i = 0; i < 4; i++) {
    uint16_t diff = rcPwm[i] > rcBaseline[i] ? (rcPwm[i] - rcBaseline[i]) : (rcBaseline[i] - rcPwm[i]);
    if (diff >= RC_OVERRIDE_DELTA_US) {
      stickMoved = true;
      break;
    }
  }

  if (!stickMoved) {
    rcOverrideCandidateMs = 0;
    return;
  }

  if (rcOverrideCandidateMs == 0) {
    rcOverrideCandidateMs = millis();
    return;
  }

  // Stick moved consistently for >= 100 ms -> immediate abort to pilot control
  if (millis() - rcOverrideCandidateMs >= 100) {
    abortToManual("PILOT_RC_STICK_OVERRIDE");
  }
}

// =============================================================================
// Autonomous Flight State Machine
// =============================================================================
void updateFlightStateMachine() {
  uint32_t now = millis();

  // Detect retrograde clock jump and protect against uint32 underflow
  if (now < phaseStartedMs) {
    phaseStartedMs = now;
  }
  uint32_t phaseElapsed = (uint32_t)(now - phaseStartedMs);
  float currentAlt = getAltitudeM();

  // In-flight safety monitoring
  if (currentPhase == FlightPhase::CLIMBING ||
      currentPhase == FlightPhase::LOITER_HOVER ||
      currentPhase == FlightPhase::GUIDED_TRAJECTORY ||
      currentPhase == FlightPhase::DESCENT) {
    // Excessive tilt check
    if (getTiltDeg() > MAX_FLIGHT_TILT_DEG) {
      abortToManual("EXCESSIVE_TILT_LIMIT_EXCEEDED");
      return;
    }
    // Sensor dropout check
    if (!fresh(lastFlowMs, SENSOR_TIMEOUT_MS) || !fresh(lastRangeMs, SENSOR_TIMEOUT_MS)) {
      if (sensorUnsafeSinceMs == 0) sensorUnsafeSinceMs = now;
      if (now - sensorUnsafeSinceMs >= SENSOR_TIMEOUT_MS) {
        commandImmediateLanding("SENSOR_DROPOUT_FAILSAFE");
        return;
      }
    } else {
      sensorUnsafeSinceMs = 0;
    }
  }

  switch (currentPhase) {
    case FlightPhase::STANDBY:
      // Drone resting on ground; keep FC informed of our presence
      break;

    case FlightPhase::ARMING:
      // Wait for FC to confirm armed status
      if (isArmed()) {
        Serial.println("[MISSION] FC Armed confirmed! Switching to GUIDED for climb...");
        takeoffOriginX = localX;
        takeoffOriginY = localY;
        setFlightMode(COPTER_MODE_GUIDED);
        setPhase(FlightPhase::CLIMBING, "GUIDED_CLIMB_TO_0.75M");
      } else if (phaseElapsed >= 4000) {
        // Retry ARM command if not confirmed within 4s
        sendArmCommand(true);
        phaseStartedMs = now;
      }
      break;

    case FlightPhase::CLIMBING:
      // Stream Guided setpoints to ascend gently to TARGET_ALTITUDE_M (0.75 m)
      if (now - lastTargetSendMs >= 100) {
        lastTargetSendMs = now;
        sendClimbSetpoint(-TARGET_ALTITUDE_M, -CLIMB_SPEED_M_S);
      }

      // Check if target altitude reached
      if (currentAlt >= (TARGET_ALTITUDE_M - 0.08f)) {
        Serial.println("[MISSION] Target altitude (0.75m) reached! Transitioning to LOITER...");
        setFlightMode(COPTER_MODE_LOITER);
        setPhase(FlightPhase::LOITER_HOVER, "LOITER_OPTICAL_FLOW_HOVER");
      } else if (phaseElapsed >= TAKEOFF_TIMEOUT_MS) {
        Serial.println("[WARNING] Climb timeout reached. Forcing transition to LOITER...");
        setFlightMode(COPTER_MODE_LOITER);
        setPhase(FlightPhase::LOITER_HOVER, "LOITER_TIMEOUT_TRANSITION");
      }
      break;

    case FlightPhase::LOITER_HOVER:
      // Holding position and altitude autonomously using Optical Flow & LiDAR.
      // If GCS sends active trajectory target, switch to GUIDED_TRAJECTORY
      if (fresh(lastTgtReceivedMs, TRAJECTORY_TIMEOUT_MS)) {
        Serial.println("[MISSION] GCS Trajectory Target active. Switching to GUIDED...");
        setFlightMode(COPTER_MODE_GUIDED);
        setPhase(FlightPhase::GUIDED_TRAJECTORY, "GUIDED_TRAJECTORY_FOLLOWING");
      } else if (phaseElapsed >= DEFAULT_HOVER_TIMEOUT_MS) {
        Serial.println("[MISSION] Max hover ceiling reached. Transitioning to LAND...");
        setFlightMode(COPTER_MODE_LAND);
        setPhase(FlightPhase::DESCENT, "LAND_VERTICAL_DESCENT");
      }
      break;

    case FlightPhase::GUIDED_TRAJECTORY:
      // In GUIDED mode, relay GCS setpoints at 10Hz
      if (fresh(lastTgtReceivedMs, TRAJECTORY_TIMEOUT_MS)) {
        if (now - lastTargetSendMs >= 100) {
          lastTargetSendMs = now;
          // Apply takeoff origin offset so GCS targets are relative to takeoff position
          float cmdX = takeoffOriginX + tgtPosX_ned;
          float cmdY = takeoffOriginY + tgtPosY_ned;
          sendTrajectorySetpoint(cmdX, cmdY, tgtPosZ_ned, tgtVx_ned, tgtVy_ned, tgtVz_ned, tgtYaw_rad);
        }
      } else {
        // Stream stopped or lost -> fail-safe fallback to LOITER position hold
        Serial.println("[WARNING] Trajectory stream lost. Falling back to LOITER...");
        setFlightMode(COPTER_MODE_LOITER);
        setPhase(FlightPhase::LOITER_HOVER, "LOITER_STREAM_TIMEOUT_FALLBACK");
      }
      break;

    case FlightPhase::DESCENT: {
      // Build snapshot for functional landing safety evaluation
      LandingTelemetrySnapshot telem;
      telem.nowMs = now;
      telem.lastHeartbeatMs = lastHeartbeatMs;
      telem.armed = isArmed();
      telem.lastRangeMs = lastRangeMs;
      telem.rangeTimeBootMs = rangeTimeBootMs;
      telem.distanceCm = distanceCm;
      telem.lastPositionMs = lastPositionMs;
      telem.posTimeBootMs = posTimeBootMs;
      telem.localZ = localZ;
      telem.velocityZ = velocityZ;
      telem.lastAttitudeMs = lastAttitudeMs;
      telem.tiltDeg = getTiltDeg();

      LandingDecision decision = evaluateDescentSafety(telem, landingSafetyState);

      if (decision == LandingDecision::NATURAL_DISARM) {
        Serial.println("[TOUCHDOWN] FC disarm telemetry confirmed. Transitioning to TOUCHDOWN...");
        setPhase(FlightPhase::TOUCHDOWN, "FC_DISARMED_CONFIRMED");
      } else if (decision == LandingDecision::EXECUTE_DISARM) {
        Serial.print("[TOUCHDOWN] Multi-sensor ground contact confirmed (LiDAR: ");
        Serial.print(distanceCm);
        Serial.print(" cm, EKF alt: ");
        Serial.print((-localZ) * 100.0f, 1);
        Serial.println(" cm). Executing motor DISARM command...");
        sendArmCommand(false);
        setPhase(FlightPhase::TOUCHDOWN, "TOUCHDOWN_MULTI_SENSOR_DISARM");
      } else if (decision == LandingDecision::ABORT_TO_ALT_HOLD) {
        Serial.println("[WARNING] Landing timeout reached without confirmed touchdown. ABORTING to ALT_HOLD manual recovery (never disarm mid-air!)...");
        abortToManual("LANDING_TIMEOUT_NO_TOUCHDOWN");
      }
      break;
    }

    case FlightPhase::TOUCHDOWN: {
      // Build snapshot to verify disarm confirmation
      LandingTelemetrySnapshot telem;
      telem.nowMs = now;
      telem.lastHeartbeatMs = lastHeartbeatMs;
      telem.armed = isArmed();
      telem.lastRangeMs = lastRangeMs;
      telem.rangeTimeBootMs = rangeTimeBootMs;
      telem.distanceCm = distanceCm;
      telem.lastPositionMs = lastPositionMs;
      telem.posTimeBootMs = posTimeBootMs;
      telem.localZ = localZ;
      telem.velocityZ = velocityZ;
      telem.lastAttitudeMs = lastAttitudeMs;
      telem.tiltDeg = getTiltDeg();

      bool resendDisarm = false;
      bool confirmedComplete = evaluateTouchdownConfirmation(telem, landingSafetyState, resendDisarm);

      if (confirmedComplete) {
        Serial.println("[MISSION] Motor DISARM physically confirmed by FC. Switching to ALT_HOLD standby.");
        setFlightMode(COPTER_MODE_ALT_HOLD);
        setPhase(FlightPhase::COMPLETE, "MISSION_COMPLETED_SAFE_ON_GROUND");
      } else if (resendDisarm) {
        // Only resend disarm while ground contact remains physically valid and unexpired
        if (phaseElapsed >= 500 && (millis() % 250 < 20)) {
          sendArmCommand(false);
        }
      }
      break;
    }

    case FlightPhase::COMPLETE:
    case FlightPhase::MANUAL_OVERRIDE:
      // Idle states
      break;
  }
}

// =============================================================================
// MAVLink Message Parser
// =============================================================================
void handleMavlink(const mavlink_message_t &msg) {
  switch (msg.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
      mavlink_heartbeat_t hb;
      mavlink_msg_heartbeat_decode(&msg, &hb);
      if (fcSystemId != 0 && msg.sysid != fcSystemId) return;

      fcSystemId    = msg.sysid;
      fcComponentId = msg.compid;
      fcBaseMode    = hb.base_mode;
      fcCustomMode  = hb.custom_mode;
      lastHeartbeatMs = millis();
      break;
    }

    case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
      mavlink_local_position_ned_t pos;
      mavlink_msg_local_position_ned_decode(&msg, &pos);
      if (isfinite(pos.x) && isfinite(pos.y) && isfinite(pos.z) && isfinite(pos.vz)) {
        localX = pos.x; localY = pos.y; localZ = pos.z;
        velocityX = pos.vx; velocityY = pos.vy; velocityZ = pos.vz;
        posTimeBootMs = pos.time_boot_ms;
        lastPositionMs = millis();
      }
      break;
    }

    case MAVLINK_MSG_ID_ATTITUDE: {
      mavlink_attitude_t att;
      mavlink_msg_attitude_decode(&msg, &att);
      if (isfinite(att.roll) && isfinite(att.pitch) && isfinite(att.yaw)) {
        rollRad = att.roll;
        pitchRad = att.pitch;
        yawRad = att.yaw;
        lastAttitudeMs = millis();
      }
      break;
    }

    case MAVLINK_MSG_ID_OPTICAL_FLOW: {
      mavlink_optical_flow_t flow;
      mavlink_msg_optical_flow_decode(&msg, &flow);
      flowQuality = flow.quality;
      lastFlowMs = millis();
      break;
    }

    case MAVLINK_MSG_ID_DISTANCE_SENSOR: {
      mavlink_distance_sensor_t dist;
      mavlink_msg_distance_sensor_decode(&msg, &dist);
      if (dist.orientation == MAV_SENSOR_ROTATION_PITCH_270) {
        distanceCm = dist.current_distance;
        rangeTimeBootMs = dist.time_boot_ms;
        lastRangeMs = millis();
      }
      break;
    }

    case MAVLINK_MSG_ID_RC_CHANNELS: {
      mavlink_rc_channels_t rc;
      mavlink_msg_rc_channels_decode(&msg, &rc);
      rcPwm[0] = rc.chan1_raw;
      rcPwm[1] = rc.chan2_raw;
      rcPwm[2] = rc.chan3_raw;
      rcPwm[3] = rc.chan4_raw;
      rcPwm[5] = rc.chan6_raw;
      lastRcMs = millis();

      // Check transmitter physical switch (CH6)
      if (rcPwm[5] >= SWITCH_TRIGGER_MIN_US && !switchArmed) {
        switchArmed = true;
        Serial.println("[RC_SWITCH] Triggered! Starting autonomous mission...");
        triggerAutonomousMission();
      } else if (rcPwm[5] <= SWITCH_RESET_MAX_US) {
        switchArmed = false;
      }

      checkPilotIntervention();
      break;
    }

    case MAVLINK_MSG_ID_SYS_STATUS: {
      mavlink_sys_status_t sys;
      mavlink_msg_sys_status_decode(&msg, &sys);
      batteryVoltage = sys.voltage_battery / 1000.0f;
      break;
    }

    default:
      break;
  }
}

void setFlightParameter(const char *param_id, float param_val) {
  if (fcSystemId == 0) return;
  mavlink_message_t msg;
  char id_buf[17] = {0};
  strncpy(id_buf, param_id, 16);
  mavlink_msg_param_set_pack(
    XIAO_SYS_ID, XIAO_COMP_ID, &msg,
    fcSystemId, fcComponentId,
    id_buf,
    param_val,
    MAV_PARAM_TYPE_REAL32
  );
  sendMavlink(msg);
  Serial.print("[PARAM_SET] "); Serial.print(param_id);
  Serial.print(" = "); Serial.println(param_val, 3);
}

// =============================================================================
// BLE & Serial Command Dispatcher
// =============================================================================
void dispatchCommand(String cmd) {
  cmd.trim();
  String upperCmd = cmd;
  upperCmd.toUpperCase();

  if (upperCmd.startsWith("TGT ")) {
    // High-rate Trajectory Setpoint: TGT <X> <Y> <Z> <Vx> <Vy> <Vz> <Yaw>
    // Format: TGT 0.35 0.00 -0.75 0.00 0.15 0.00 0.00
    int idx[6];
    idx[0] = cmd.indexOf(' ', 4);
    for (int i = 1; i < 6; i++) {
      idx[i] = cmd.indexOf(' ', idx[i-1] + 1);
    }
    if (idx[0] > 0 && idx[5] > 0) {
      tgtPosX_ned = cmd.substring(4, idx[0]).toFloat();
      tgtPosY_ned = cmd.substring(idx[0] + 1, idx[1]).toFloat();
      tgtPosZ_ned = cmd.substring(idx[1] + 1, idx[2]).toFloat();
      tgtVx_ned   = cmd.substring(idx[2] + 1, idx[3]).toFloat();
      tgtVy_ned   = cmd.substring(idx[3] + 1, idx[4]).toFloat();
      tgtVz_ned   = cmd.substring(idx[4] + 1, idx[5]).toFloat();
      tgtYaw_rad  = cmd.substring(idx[5] + 1).toFloat();
      lastTgtReceivedMs = millis();
    }
    return; // Don't print spammy TGT to serial
  }

  Serial.print("[COMMAND] Received: ");
  Serial.println(cmd);

  if (upperCmd == "START" || upperCmd == "TAKEOFF" || upperCmd == "T") {
    triggerAutonomousMission();
  } else if (upperCmd == "LAND" || upperCmd == "LND" || upperCmd == "L") {
    commandImmediateLanding("COMMANDED_VIA_GCS");
  } else if (upperCmd == "ABORT" || upperCmd == "STOP" || upperCmd == "A") {
    abortToManual("COMMANDED_VIA_GCS");
  } else if (upperCmd.startsWith("CMD:") || upperCmd.startsWith("MANEUVER:")) {
    // Individual Maneuver Verification Commands:
    // CMD:HOVER, CMD:STEP1, CMD:HCIRCLE, CMD:VCIRCLE, CMD:SPIRAL, CMD:FIGURE8, CMD:DIAMOND
    String mName = upperCmd.substring(upperCmd.indexOf(':') + 1);
    mName.trim();
    Serial.print("[MANEUVER] Individual verification requested: ");
    Serial.println(mName);

    // Ensure we are armed and in flight or ready
    if (currentPhase == FlightPhase::LOITER_HOVER || currentPhase == FlightPhase::GUIDED_TRAJECTORY) {
      setFlightMode(COPTER_MODE_GUIDED);
      setPhase(FlightPhase::GUIDED_TRAJECTORY, ("MANEUVER_" + mName).c_str());
      // Latch current origin if not set
      if (takeoffOriginX == 0.0f && takeoffOriginY == 0.0f) {
        takeoffOriginX = localX;
        takeoffOriginY = localY;
      }
      Serial.print("ACK:MANEUVER_ACCEPTED:");
      Serial.println(mName);
      if (BLE.connected()) {
        String ackMsg = "ACK:" + mName + "\n";
        txChar.writeValue((const uint8_t*)ackMsg.c_str(), ackMsg.length());
      }
    } else {
      Serial.print("REJECT:MANEUVER_REQUIRES_AIRBORNE_HOVER (Current Phase: ");
      Serial.print((uint8_t)currentPhase);
      Serial.println(")");
      if (BLE.connected()) {
        String rejMsg = "REJECT:" + mName + ":NOT_HOVERING\n";
        txChar.writeValue((const uint8_t*)rejMsg.c_str(), rejMsg.length());
      }
    }
  } else if (upperCmd == "ALT" || upperCmd == "ALTHOLD") {
    setFlightMode(COPTER_MODE_ALT_HOLD);
  } else if (upperCmd == "LOI" || upperCmd == "LOITER") {
    setFlightMode(COPTER_MODE_LOITER);
    if (currentPhase == FlightPhase::GUIDED_TRAJECTORY) {
      setPhase(FlightPhase::LOITER_HOVER, "GCS_COMMANDED_LOITER");
    }
  } else if (upperCmd == "GUI" || upperCmd == "GUIDED") {
    setFlightMode(COPTER_MODE_GUIDED);
    if (currentPhase == FlightPhase::LOITER_HOVER) {
      setPhase(FlightPhase::GUIDED_TRAJECTORY, "GCS_COMMANDED_GUIDED");
    }
  } else if (upperCmd == "STB" || upperCmd == "STABILIZE") {
    setFlightMode(COPTER_MODE_STABILIZE);
  } else if (upperCmd.startsWith("SET_PARAM ") || upperCmd.startsWith("GAIN ")) {
    // Format: SET_PARAM <PARAM_NAME> <FLOAT_VALUE>
    int firstSpace = cmd.indexOf(' ');
    int secondSpace = cmd.indexOf(' ', firstSpace + 1);
    if (firstSpace > 0 && secondSpace > firstSpace) {
      String pName = cmd.substring(firstSpace + 1, secondSpace);
      pName.trim();
      float pVal = cmd.substring(secondSpace + 1).toFloat();
      setFlightParameter(pName.c_str(), pVal);
    }
  } else if (upperCmd.startsWith("LED ")) {
    // Format: LED <R> <G> <B>
    int s1 = cmd.indexOf(' ');
    int s2 = cmd.indexOf(' ', s1 + 1);
    int s3 = cmd.indexOf(' ', s2 + 1);
    if (s1 > 0 && s2 > s1 && s3 > s2) {
      uint8_t r = (uint8_t)cmd.substring(s1 + 1, s2).toInt();
      uint8_t g = (uint8_t)cmd.substring(s2 + 1, s3).toInt();
      uint8_t b = (uint8_t)cmd.substring(s3 + 1).toInt();
      statusLed.setPixelColor(0, statusLed.Color(r, g, b));
      statusLed.show();
      Serial.print("[LED] Set RGB: "); Serial.print(r); Serial.print(","); Serial.print(g); Serial.print(","); Serial.println(b);
    }
  } else if (upperCmd == "STATUS" || upperCmd == "?") {
    Serial.println("\n--- NTM DRONE AUTO TAKE-OFF/LANDING STATUS ---");
    Serial.print("Phase: "); Serial.println((uint8_t)currentPhase);
    Serial.print("Armed: "); Serial.println(isArmed() ? "YES" : "NO");
    Serial.print("Mode: "); Serial.println(fcCustomMode);
    Serial.print("Alt: "); Serial.print(getAltitudeM(), 2); Serial.println(" m");
    Serial.print("LiDAR: "); Serial.print(distanceCm); Serial.println(" cm");
    Serial.print("FlowQual: "); Serial.println(flowQuality);
    Serial.print("Tilt: "); Serial.print(getTiltDeg(), 1); Serial.println(" deg");
    Serial.print("Battery: "); Serial.print(batteryVoltage, 2); Serial.println(" V");
    Serial.print("Pre-arm: "); Serial.println(rejectReason);
    Serial.println("----------------------------------------------\n");
  }
}

// =============================================================================
// Setup & Loop
// =============================================================================
void setup() {
  Serial.begin(USB_BAUD_RATE);
  Serial1.begin(FC_BAUD_RATE);

  statusLed.begin();
  statusLed.setBrightness(STATUS_LED_BRIGHTNESS);
  statusLed.clear();
  statusLed.show();
  updateStatusLed();

  // Initialize BLE
  if (!BLE.begin()) {
    Serial.println("[ERROR] BLE initialization failed!");
  } else {
    BLE.setLocalName("Drone_XIAO_1");
    BLE.setAdvertisedService(uartService);
    uartService.addCharacteristic(txChar);
    uartService.addCharacteristic(rxChar);
    BLE.addService(uartService);
    BLE.advertise();
    Serial.println("[BLE] Started advertising as 'Drone_XIAO_1'");
  }

  uint32_t startWait = millis();
  while (!Serial && (millis() - startWait) < 2500) {}

  Serial.println("\n=======================================================");
  Serial.println(" XIAO Autonomous Trajectory & Safety Supervisor (v2.1)");
  Serial.println(" Real-time Trajectory Support: Guided NED Stream + Auto-Loiter Fallback");
  Serial.println(" Safe Touchdown: Instant DISARM on LiDAR <= 6.5 cm");
  Serial.println("=======================================================\n");
}

void loop() {
  BLE.poll();

  // 1. Process BLE incoming commands
  if (rxChar.written()) {
    String cmd = rxChar.value();
    dispatchCommand(cmd);
  }

  // 2. Process USB Serial incoming commands (Serial Monitor)
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 't' || c == 'T') dispatchCommand("START");
    else if (c == 'l' || c == 'L') dispatchCommand("LAND");
    else if (c == 'a' || c == 'A') dispatchCommand("ABORT");
    else if (c == '?') dispatchCommand("STATUS");
  }

  // 3. Process MAVLink stream from Flight Controller (Serial1)
  for (uint16_t b = 0; b < 512 && Serial1.available() > 0; b++) {
    uint8_t byteIn = Serial1.read();
    if (mavlink_parse_char(MAVLINK_COMM_0, byteIn, &mavMessage, &mavStatus)) {
      handleMavlink(mavMessage);
    }
  }

  // 4. Send Companion Heartbeat at 1 Hz & Request Data Streams
  static uint32_t lastHbMs = 0;
  if (millis() - lastHbMs >= 1000) {
    lastHbMs = millis();
    sendHeartbeat();
    if (fcSystemId != 0 && (millis() - lastPositionMs >= 3000)) {
      requestDataStreams();
    }
  }

  // 5. Update Autonomous State Machine
  updateFlightStateMachine();

  // 6. Update Status NeoPixel
  updateStatusLed();

  // 7. Stream Telemetry via BLE at 10 Hz (Compatible with drone_gcs_flight_check.py)
  if (millis() - lastBleSendMs >= 100) {
    lastBleSendMs = millis();
    BLEDevice central = BLE.central();
    if (central && central.connected()) {
      String modeStr = "UNKNOWN";
      if (fcCustomMode == COPTER_MODE_STABILIZE) modeStr = "STB";
      else if (fcCustomMode == COPTER_MODE_ALT_HOLD)  modeStr = "ALT";
      else if (fcCustomMode == COPTER_MODE_LOITER)    modeStr = "LOI";
      else if (fcCustomMode == COPTER_MODE_GUIDED)    modeStr = "GUI";
      else if (fcCustomMode == COPTER_MODE_LAND)      modeStr = "LND";
      else if (fcCustomMode == COPTER_MODE_FLOWHOLD)  modeStr = "FLW";

      // CSV Packet format:
      // timeMs, rollRad, pitchRad, yawRad, localX, localY, altitudeM, statePhase, isArmed, modeStr, failsafe, flowQuality, rejectReason
      String telemPacket = 
        String(millis()) + "," +
        String(rollRad, 2) + "," +
        String(pitchRad, 2) + "," +
        String(yawRad, 2) + "," +
        String(localX, 2) + "," +
        String(localY, 2) + "," +
        String(getAltitudeM(), 2) + "," +
        String((uint8_t)currentPhase) + "," +
        String(isArmed() ? 1 : 0) + "," +
        modeStr + "," +
        String(fcFailsafe ? 1 : 0) + "," +
        String(flowQuality) + "," +
        rejectReason;

      txChar.writeValue(telemPacket);
    }
  }
}
