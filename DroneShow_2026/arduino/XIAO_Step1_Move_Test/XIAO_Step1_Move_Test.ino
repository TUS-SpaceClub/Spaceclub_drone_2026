#include <Arduino.h>
#include <ArduinoBLE.h>
#include <Adafruit_NeoPixel.h>
#include "src/common/mavlink.h"

// ==============================================================================
// XIAO_Step1_Move_Test.ino
// 目的: CH6スイッチONで自動離陸(60cm) -> 5秒Loiter -> 前進50cm -> 3秒Loiter -> 後進50cm -> 自動着陸
// 安全機能: プロポスティック介入(250us以上)またはCH6 OFFで即座に手動AltHoldへ完全奪還
// 東京理科大学 宇宙クラブ ドローンプロジェクト
// ==============================================================================

// BLE UART Service & Characteristics
BLEService uartService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
BLEStringCharacteristic txChar("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", BLENotify, 128);
BLEStringCharacteristic rxChar("6E400002-B5A3-F393-E0A9-E50E24DCCA9E", BLEWriteWithoutResponse | BLEWrite, 20);

// Hardware UART Pins: D6 (TX) -> FC RX, D7 (RX) -> FC TX, GND -> GND
static const uint32_t USB_BAUD_RATE = 115200;
static const uint32_t FC_BAUD_RATE = 115200;
static const uint8_t XIAO_SYSTEM_ID = 255; // FCパラメータ MAV_GCS_SYSID (255) と一致させてRC Overrideを認可
static const uint8_t XIAO_COMPONENT_ID = MAV_COMP_ID_ONBOARD_COMPUTER;
static const char* BLE_DEVICE_NAME = "Drone_XIAO_1";

// ArduCopter Flight Mode Definitions
static const uint32_t COPTER_MODE_STABILIZE = 0;
static const uint32_t COPTER_MODE_ALT_HOLD  = 2;
static const uint32_t COPTER_MODE_GUIDED    = 4;
static const uint32_t COPTER_MODE_LOITER    = 5;
static const uint32_t COPTER_MODE_LAND      = 9;

// RC Channel Switch & Thresholds (CH6)
static const uint8_t MODE_SWITCH_CHANNEL = 6;
static const uint16_t MODE_SWITCH_TRIGGER_MIN_US = 1750; // CH6 ON (ユーザー実測値 2065)
static const uint16_t MODE_SWITCH_RESET_MAX_US   = 1400; // CH6 OFF

// WS2812B Status LED (Pin D0)
static const uint8_t STATUS_LED_PIN = D0;
static const uint8_t STATUS_LED_BRIGHTNESS = 100;
Adafruit_NeoPixel statusLed(1, STATUS_LED_PIN, NEO_GRB + NEO_KHZ800);

// Safety & Target Parameters
static const uint16_t TARGET_HOVER_ALT_CM   = 60;    // 目標ホバリング高度 60cm
static const uint16_t TAKEOFF_THROTTLE_PWM  = 1650;  // 自動上昇用スロットル (AltHold昇降速度 ~0.5m/s)
static const uint32_t TAKEOFF_TIMEOUT_MS    = 10000; // 離陸タイムアウト 10秒

// 横移動（前後移動）のパラメータ
static const uint32_t INITIAL_HOVER_MS      = 5000;  // 離陸直後の安定化ホバリング時間 (5秒)
static const uint32_t MOVE_FORWARD_MS       = 2000;  // 前進時間 (2.0秒)
static const uint16_t PITCH_FORWARD_PWM     = 1440;  // 前進ピッチPWM (中立1500から-60us、約30〜50cm移動)
static const uint32_t MID_HOVER_MS          = 3000;  // 折り返し地点での定点ホバリング時間 (3秒)
static const uint32_t MOVE_BACKWARD_MS      = 2000;  // 後進時間 (2.0秒)
static const uint16_t PITCH_BACKWARD_PWM    = 1560;  // 後進ピッチPWM (中立1500から+60us、元の位置へ復帰)
static const uint32_t FINAL_HOVER_MS        = 3000;  // 着陸直前の位置整定ホバリング時間 (3秒)

static const uint16_t TOUCHDOWN_ALT_CM      = 6;     // 接地検知高度 6cm以下でDISARM
static const uint32_t SENSOR_TIMEOUT_MS     = 1000;
static const uint32_t HEARTBEAT_TIMEOUT_MS  = 2500;
static const uint32_t RC_TIMEOUT_MS         = 500;
static const uint16_t RC_OVERRIDE_THRESHOLD_US = 250;// スティック意図的操作(250us以上)で即座に手動奪還

// State Machine for Autonomous Mission
enum class AutoState : uint8_t {
  STANDBY_GROUND,       // 地上待機 (CH6 OFF / AltHold)
  TAKEOFF_CLIMB,        // CH6 ON -> マイコン自動上昇中 (AltHold + RC Override 1650)
  HOVER_INITIAL,        // 60cm到達 -> 5秒間Loiter定点安定化
  MOVE_FORWARD,         // 前進 (Pitch 1440us で 2秒間移動)
  HOVER_MID,            // 前進完了 -> 3秒間Loiter定点保持
  MOVE_BACKWARD,        // 後進 (Pitch 1560us で 2秒間移動、原点復帰)
  HOVER_FINAL,          // 後進完了 -> 3秒間Loiter定点保持
  CONTROLLED_DESCENT,   // シーケンス完了 -> 自動着陸降下 (LAND)
  TOUCHDOWN_DISARM,     // 接地検知 -> 即座にモーター完全停止
  ABORT_MANUAL_OVERRIDE // スティック介入またはCH6 OFF -> 手動奪還 (AltHoldへ)
};

AutoState currentState = AutoState::STANDBY_GROUND;

mavlink_message_t mavMessage;
mavlink_status_t mavStatus;

uint8_t fcSystemId = 0;
uint8_t fcComponentId = 0;
uint8_t fcBaseMode = 0;
uint32_t fcCustomMode = COPTER_MODE_STABILIZE;
bool fcFailsafe = false;

float localX = 0.0f;
float localY = 0.0f;
float localZ = 0.0f;
float rollRad = 0.0f;
float pitchRad = 0.0f;
float actualYawRad = 0.0f;
uint8_t flowQuality = 0;
uint16_t distanceCm = 0;

uint16_t rcPwm[18] = {0};
uint16_t rcBaseline[4] = {1500, 1500, 1500, 1500};

uint32_t lastHeartbeatMs = 0;
uint32_t lastPositionMs = 0;
uint32_t lastFlowMs = 0;
uint32_t lastRangeMs = 0;
uint32_t lastRcMs = 0;
uint32_t lastAttitudeMs = 0;
uint32_t stateStartedMs = 0;
uint32_t lastBleSendMs = 0;
uint32_t lastHeartbeatSendMs = 0;
uint32_t lastTelemetryRequestMs = 0;
uint32_t lastRcOverrideSendMs = 0;
bool telemetryRequested = false;

bool fcFresh() { return lastHeartbeatMs && (millis() - lastHeartbeatMs < HEARTBEAT_TIMEOUT_MS); }
bool fcArmed() { return (fcBaseMode & MAV_MODE_FLAG_SAFETY_ARMED) != 0; }
bool rcFresh() { return lastRcMs && (millis() - lastRcMs < RC_TIMEOUT_MS); }
bool isSwitchTriggerOn() { return rcFresh() && (rcPwm[MODE_SWITCH_CHANNEL - 1] >= MODE_SWITCH_TRIGGER_MIN_US); }
bool isSwitchReset()     { return rcFresh() && (rcPwm[MODE_SWITCH_CHANNEL - 1] <= MODE_SWITCH_RESET_MAX_US); }

void writeMavlink(const mavlink_message_t &message)
{
  uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
  const uint16_t length = mavlink_msg_to_send_buffer(buffer, &message);
  Serial1.write(buffer, length);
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

void requestTelemetry()
{
  if (fcSystemId == 0) return;
  mavlink_message_t msg;
  mavlink_msg_request_data_stream_pack(
      XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &msg,
      fcSystemId, fcComponentId, 
      0,    // ALL
      10,   // 10 Hz
      1     // start
  );
  writeMavlink(msg);
  lastTelemetryRequestMs = millis();
  telemetryRequested = true;
  Serial.println("[REQUEST] Sent REQUEST_DATA_STREAM (ALL, 10Hz) to FC");
}

void sendCommandLong(uint16_t command, float p1 = 0, float p2 = 0)
{
  if (fcSystemId == 0) return;
  mavlink_message_t message;
  mavlink_msg_command_long_pack(
    XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &message,
    fcSystemId, fcComponentId, command, 0,
    p1, p2, 0, 0, 0, 0, 0);
  writeMavlink(message);
}

void setFlightMode(uint32_t modeNumber, const char* label)
{
  Serial.print("[MODE REQUEST] "); Serial.print(label);
  Serial.print(" ("); Serial.print(modeNumber); Serial.println(")");
  sendCommandLong(MAV_CMD_DO_SET_MODE,
                  (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                  (float)modeNumber);
}

void sendDisarm()
{
  Serial.println("[SAFETY] Disarming motors...");
  sendCommandLong(MAV_CMD_COMPONENT_ARM_DISARM, 0.0f, 21196.0f);
}

// RC Override (Pitch / Throttle 等のチャネル指定送信)
// 65535 = パススルー (プロポの値を維持)
void sendRcChannelsOverride(uint16_t rollPwm, uint16_t pitchPwm, uint16_t throttlePwm, uint16_t yawPwm)
{
  if (fcSystemId == 0) return;
  mavlink_message_t msg;
  mavlink_msg_rc_channels_override_pack(
    XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &msg,
    fcSystemId, fcComponentId,
    rollPwm, pitchPwm, throttlePwm, yawPwm,
    65535, 65535, 65535, 65535,
    65535, 65535, 65535, 65535,
    65535, 65535, 65535, 65535,
    65535, 65535
  );
  writeMavlink(msg);
}

void releaseRcOverride()
{
  if (fcSystemId == 0) return;
  mavlink_message_t msg;
  mavlink_msg_rc_channels_override_pack(
    XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &msg,
    fcSystemId, fcComponentId,
    0, 0, 0, 0,
    0, 0, 0, 0,
    0, 0, 0, 0,
    0, 0, 0, 0,
    0, 0
  );
  writeMavlink(msg);
}

void changeState(AutoState newState, const char* label)
{
  currentState = newState;
  stateStartedMs = millis();
  Serial.print("[STATE CHANGE] -> "); Serial.println(label);
}

void updateLed()
{
  switch (currentState) {
    case AutoState::STANDBY_GROUND:
      statusLed.setPixelColor(0, statusLed.Color(0, 0, 255)); // 青常時点灯: 地上待機 (CH6 OFF)
      break;
    case AutoState::TAKEOFF_CLIMB:
      // オレンジ高速点滅 (4Hz): 自動上昇中
      if (((millis() / 125) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(255, 140, 0));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::HOVER_INITIAL:
    case AutoState::HOVER_MID:
    case AutoState::HOVER_FINAL:
      // 緑点滅 (2Hz): Loiterオプティカルフロー定点保持中
      if (((millis() / 250) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(0, 255, 0));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::MOVE_FORWARD:
      // マゼンタ点灯: 前進中！
      statusLed.setPixelColor(0, statusLed.Color(255, 0, 255));
      break;
    case AutoState::MOVE_BACKWARD:
      // 白点灯: 後進中！
      statusLed.setPixelColor(0, statusLed.Color(255, 255, 255));
      break;
    case AutoState::CONTROLLED_DESCENT:
      // 黄色点滅 (2Hz): 自動着陸降下中 (LAND)
      if (((millis() / 250) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(255, 255, 0));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::ABORT_MANUAL_OVERRIDE:
      // 赤高速点滅 (5Hz): パイロット手動介入 / 緊急奪還中！
      if (((millis() / 100) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(255, 0, 0));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::TOUCHDOWN_DISARM:
      statusLed.setPixelColor(0, statusLed.Color(0, 255, 255)); // シアン点灯: 接地・停止
      break;
  }
  statusLed.show();
}

void captureRcBaseline()
{
  for (uint8_t i = 0; i < 4; i++) rcBaseline[i] = rcPwm[i];
}

bool checkStickIntervention()
{
  if (!rcFresh()) return false;
  // 上昇中はスロットル以外の水平操作 (Roll, Pitch, Yaw) で介入判定
  // 水平移動中・ホバリング中・着陸中は全軸で介入判定
  for (uint8_t i = 0; i < 4; i++) {
    if (currentState == AutoState::TAKEOFF_CLIMB && i == 2) continue;
    uint16_t diff = rcPwm[i] > rcBaseline[i] ? (rcPwm[i] - rcBaseline[i]) : (rcBaseline[i] - rcPwm[i]);
    if (diff >= RC_OVERRIDE_THRESHOLD_US) return true;
  }
  return false;
}

void processMissionStateMachine()
{
  // 【最優先安全機能①】CH6スイッチがOFFに戻されたら、即座に自動シーケンスを解除して手動AltHoldへ
  if (currentState != AutoState::STANDBY_GROUND && currentState != AutoState::TOUCHDOWN_DISARM && currentState != AutoState::ABORT_MANUAL_OVERRIDE) {
    if (isSwitchReset()) {
      Serial.println("[SAFETY OVERRIDE] CH6 turned OFF! Aborting to AltHold manual control.");
      releaseRcOverride();
      setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
      changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
      return;
    }
  }

  // 【最優先安全機能②】操縦者がプロポのスティックを操作したら、即座に手動奪還
  // (※各モード移行直後の800msはセトリングガード)
  bool inActiveFlight = (currentState != AutoState::STANDBY_GROUND &&
                         currentState != AutoState::TOUCHDOWN_DISARM &&
                         currentState != AutoState::ABORT_MANUAL_OVERRIDE);
  if (inActiveFlight && (millis() - stateStartedMs >= 800)) {
    if (checkStickIntervention()) {
      Serial.println("[SAFETY OVERRIDE] Pilot moved stick! Aborting to AltHold manual control.");
      releaseRcOverride();
      setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
      changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
      return;
    }
  }

  switch (currentState) {
    case AutoState::STANDBY_GROUND:
      // 地上でARMされ、CH6スイッチがONに倒されたら「自動垂直離陸」を開始！
      if (fcArmed() && isSwitchTriggerOn()) {
        Serial.println("[MISSION TRIGGER] CH6 ON detected! Starting Autonomous AltHold Takeoff...");
        captureRcBaseline();
        setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
        changeState(AutoState::TAKEOFF_CLIMB, "TAKEOFF_CLIMB");
      }
      break;

    case AutoState::TAKEOFF_CLIMB:
      // 10Hz で自動上昇用スロットル (1650us) を送信
      if (millis() - lastRcOverrideSendMs >= 100) {
        lastRcOverrideSendMs = millis();
        sendRcChannelsOverride(65535, 65535, TAKEOFF_THROTTLE_PWM, 65535);
      }
      // 目標高度 (TARGET_HOVER_ALT_CM = 60cm) 到達判定
      if (distanceCm >= TARGET_HOVER_ALT_CM) {
        Serial.print("[ALT REACHED] Reached "); Serial.print(distanceCm); Serial.println(" cm! Engaging LOITER...");
        releaseRcOverride();
        setFlightMode(COPTER_MODE_LOITER, "LOITER");
        captureRcBaseline();
        changeState(AutoState::HOVER_INITIAL, "HOVER_INITIAL");
      }
      else if (millis() - stateStartedMs >= TAKEOFF_TIMEOUT_MS) {
        Serial.println("[TIMEOUT] Takeoff climb timeout. Aborting to Land.");
        releaseRcOverride();
        setFlightMode(COPTER_MODE_LAND, "LAND");
        changeState(AutoState::CONTROLLED_DESCENT, "CONTROLLED_DESCENT");
      }
      break;

    case AutoState::HOVER_INITIAL:
      // 離陸直後の安定化ホバリング (5秒間)
      if (millis() - stateStartedMs >= INITIAL_HOVER_MS) {
        Serial.println("[INITIAL HOVER COMPLETE] Starting MOVE_FORWARD (50cm)...");
        captureRcBaseline();
        changeState(AutoState::MOVE_FORWARD, "MOVE_FORWARD");
      }
      break;

    case AutoState::MOVE_FORWARD:
      // 10Hz で前進ピッチPWM (1440us: 中立-60us) を送信
      if (millis() - lastRcOverrideSendMs >= 100) {
        lastRcOverrideSendMs = millis();
        sendRcChannelsOverride(65535, PITCH_FORWARD_PWM, 65535, 65535);
      }
      // 2秒間前進したら中立ホバリングへ
      if (millis() - stateStartedMs >= MOVE_FORWARD_MS) {
        Serial.println("[MOVE FORWARD COMPLETE] Stopping and holding position...");
        releaseRcOverride(); // ピッチ中立復帰 (Loiter定点保持)
        captureRcBaseline();
        changeState(AutoState::HOVER_MID, "HOVER_MID");
      }
      break;

    case AutoState::HOVER_MID:
      // 前進先での定点ホバリング (3秒間)
      if (millis() - stateStartedMs >= MID_HOVER_MS) {
        Serial.println("[MID HOVER COMPLETE] Starting MOVE_BACKWARD (Return)...");
        captureRcBaseline();
        changeState(AutoState::MOVE_BACKWARD, "MOVE_BACKWARD");
      }
      break;

    case AutoState::MOVE_BACKWARD:
      // 10Hz で後進ピッチPWM (1560us: 中立+60us) を送信
      if (millis() - lastRcOverrideSendMs >= 100) {
        lastRcOverrideSendMs = millis();
        sendRcChannelsOverride(65535, PITCH_BACKWARD_PWM, 65535, 65535);
      }
      // 2秒間後進したら原点ホバリングへ
      if (millis() - stateStartedMs >= MOVE_BACKWARD_MS) {
        Serial.println("[MOVE BACKWARD COMPLETE] Back to origin. Final hover...");
        releaseRcOverride(); // ピッチ中立復帰
        captureRcBaseline();
        changeState(AutoState::HOVER_FINAL, "HOVER_FINAL");
      }
      break;

    case AutoState::HOVER_FINAL:
      // 着陸前の整定ホバリング (3秒間)
      if (millis() - stateStartedMs >= FINAL_HOVER_MS) {
        Serial.println("[MISSION COMPLETE] Transitioning to Landing / Descent...");
        setFlightMode(COPTER_MODE_LAND, "LAND");
        changeState(AutoState::CONTROLLED_DESCENT, "CONTROLLED_DESCENT");
      }
      break;

    case AutoState::CONTROLLED_DESCENT:
      // 地面接近検知 (対地LiDAR <= TOUCHDOWN_ALT_CM = 6cm)
      if (distanceCm > 0 && distanceCm <= TOUCHDOWN_ALT_CM) {
        Serial.print("[TOUCHDOWN DETECTED] Ground clearance: "); Serial.print(distanceCm); Serial.println(" cm");
        sendDisarm();
        changeState(AutoState::TOUCHDOWN_DISARM, "TOUCHDOWN_DISARM");
      }
      break;

    case AutoState::TOUCHDOWN_DISARM:
      if (!fcArmed()) {
        changeState(AutoState::STANDBY_GROUND, "STANDBY_GROUND");
      }
      break;

    case AutoState::ABORT_MANUAL_OVERRIDE:
      if (!fcArmed()) {
        changeState(AutoState::STANDBY_GROUND, "STANDBY_GROUND");
      }
      break;
  }
}

void handleMavlink(const mavlink_message_t &msg)
{
  switch (msg.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
      mavlink_heartbeat_t hb;
      mavlink_msg_heartbeat_decode(&msg, &hb);
      fcSystemId = msg.sysid;
      fcComponentId = msg.compid;
      fcBaseMode = hb.base_mode;
      fcCustomMode = hb.custom_mode;
      lastHeartbeatMs = millis();
      fcFailsafe = (hb.system_status >= MAV_STATE_CRITICAL);
      if (!telemetryRequested || (millis() - lastTelemetryRequestMs >= 5000)) {
        requestTelemetry();
      }
      break;
    }
    case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
      mavlink_local_position_ned_t pos;
      mavlink_msg_local_position_ned_decode(&msg, &pos);
      localX = pos.x; localY = pos.y; localZ = pos.z;
      lastPositionMs = millis();
      break;
    }
    case MAVLINK_MSG_ID_DISTANCE_SENSOR: {
      mavlink_distance_sensor_t dist;
      mavlink_msg_distance_sensor_decode(&msg, &dist);
      distanceCm = dist.current_distance;
      lastRangeMs = millis();
      break;
    }
    case MAVLINK_MSG_ID_OPTICAL_FLOW: {
      mavlink_optical_flow_t flow;
      mavlink_msg_optical_flow_decode(&msg, &flow);
      flowQuality = flow.quality;
      lastFlowMs = millis();
      break;
    }
    case MAVLINK_MSG_ID_ATTITUDE: {
      mavlink_attitude_t att;
      mavlink_msg_attitude_decode(&msg, &att);
      rollRad = att.roll; pitchRad = att.pitch; actualYawRad = att.yaw;
      lastAttitudeMs = millis();
      break;
    }
    case MAVLINK_MSG_ID_RC_CHANNELS: {
      mavlink_rc_channels_t rc;
      mavlink_msg_rc_channels_decode(&msg, &rc);
      rcPwm[0] = rc.chan1_raw; rcPwm[1] = rc.chan2_raw;
      rcPwm[2] = rc.chan3_raw; rcPwm[3] = rc.chan4_raw;
      rcPwm[5] = rc.chan6_raw; // CH6
      lastRcMs = millis();
      break;
    }
    case MAVLINK_MSG_ID_STATUSTEXT: {
      mavlink_statustext_t st;
      mavlink_msg_statustext_decode(&msg, &st);
      char txt[51]; memcpy(txt, st.text, 50); txt[50] = '\0';
      Serial.print("[FC] "); Serial.println(txt);
      break;
    }
  }
}

void setup()
{
  Serial.begin(USB_BAUD_RATE);
  Serial1.begin(FC_BAUD_RATE);

  statusLed.begin();
  statusLed.setBrightness(STATUS_LED_BRIGHTNESS);
  statusLed.clear();
  statusLed.show();

  if (!BLE.begin()) {
    Serial.println("BLE initialization failed!");
  } else {
    BLE.setLocalName(BLE_DEVICE_NAME);
    BLE.setAdvertisedService(uartService);
    uartService.addCharacteristic(txChar);
    uartService.addCharacteristic(rxChar);
    BLE.addService(uartService);
    BLE.advertise();
    Serial.print("BLE Started: "); Serial.println(BLE_DEVICE_NAME);
  }

  Serial.println("=== XIAO Step 1: Autonomous Forward-Backward Move Test Ready ===");
}

void loop()
{
  BLE.poll();

  if (rxChar.written()) {
    String cmd = rxChar.value();
    cmd.trim(); cmd.toUpperCase();
    Serial.print("[BLE CMD] "); Serial.println(cmd);
    if (cmd == "ABORT" || cmd == "ALT" || cmd == "ALTHOLD") {
      releaseRcOverride();
      setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
      changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
    } else if (cmd == "LAND") {
      releaseRcOverride();
      setFlightMode(COPTER_MODE_LAND, "LAND");
      changeState(AutoState::CONTROLLED_DESCENT, "CONTROLLED_DESCENT");
    } else if (cmd == "DISARM") {
      releaseRcOverride();
      sendDisarm();
      changeState(AutoState::TOUCHDOWN_DISARM, "TOUCHDOWN_DISARM");
    }
  }

  while (Serial1.available()) {
    uint8_t byteIn = Serial1.read();
    if (mavlink_parse_char(MAVLINK_COMM_0, byteIn, &mavMessage, &mavStatus)) {
      handleMavlink(mavMessage);
    }
  }

  if (millis() - lastHeartbeatSendMs >= 1000) {
    lastHeartbeatSendMs = millis();
    sendCompanionHeartbeat();
  }

  processMissionStateMachine();
  updateLed();

  if (millis() - lastBleSendMs >= 100) {
    lastBleSendMs = millis();
    if (BLE.connected()) {
      char modeStr[4] = "UNK";
      if (fcCustomMode == COPTER_MODE_STABILIZE) strcpy(modeStr, "STB");
      else if (fcCustomMode == COPTER_MODE_ALT_HOLD) strcpy(modeStr, "ALT");
      else if (fcCustomMode == COPTER_MODE_LOITER) strcpy(modeStr, "LOI");
      else if (fcCustomMode == COPTER_MODE_LAND) strcpy(modeStr, "LND");

      char telemetryBuffer[128];
      snprintf(telemetryBuffer, sizeof(telemetryBuffer),
               "%d,%s,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%u,%d,%s,%d\n",
               fcArmed() ? 1 : 0,
               modeStr,
               localX,
               localY,
               distanceCm / 100.0f,
               actualYawRad * 57.2958f,
               rollRad * 57.2958f,
               pitchRad * 57.2958f,
               flowQuality,
               fcFailsafe ? 1 : 0,
               (currentState == AutoState::MOVE_FORWARD) ? "Fwd" :
               (currentState == AutoState::MOVE_BACKWARD) ? "Bwd" :
               (currentState == AutoState::HOVER_INITIAL || currentState == AutoState::HOVER_MID || currentState == AutoState::HOVER_FINAL) ? "Hov" : "Seq",
               (currentState == AutoState::TAKEOFF_CLIMB || currentState == AutoState::MOVE_FORWARD || currentState == AutoState::MOVE_BACKWARD) ? 1 : 0);
      txChar.writeValue(telemetryBuffer);
    }
  }
}
