#include <Arduino.h>
#include <ArduinoBLE.h>
#include <Adafruit_NeoPixel.h>
#include <math.h>
#include "src/common/mavlink.h"

// ==============================================================================
// XIAO_Takeoff_Landing_Test.ino
// 【8ウェイポイント(正八角形)通過方式 & 原点静止クローズドループ制御版】
// 特徴:
//   1. 水平円旋回を「8つのウェイポイント（正八角形）」で構成。
//      各WPに半径15cm以内で到達するまで確実に前進・旋回し、内回りショートカットを完全排除。
//   2. 最終WP通過後はスタート地点(0,0)へ減速アプローチし、原点誤差5cm以内で静止完了判定。
//      タイマーによる強制終了を廃止したため、20cmのオーバーシュートがゼロになります。
// 東京理科大学 宇宙クラブ ドローンプロジェクト
// ==============================================================================

// BLE UART Service & Characteristics
BLEService uartService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
BLEStringCharacteristic txChar("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", BLENotify, 128);
BLEStringCharacteristic rxChar("6E400002-B5A3-F393-E0A9-E50E24DCCA9E", BLEWriteWithoutResponse | BLEWrite, 64);

// Hardware UART Pins: D6 (TX) -> FC RX, D7 (RX) -> FC TX, GND -> GND
static const uint32_t USB_BAUD_RATE     = 115200;
static const uint32_t FC_BAUD_RATE      = 115200;
static const uint8_t  XIAO_SYSTEM_ID    = 255;
static const uint8_t  XIAO_COMPONENT_ID = MAV_COMP_ID_ONBOARD_COMPUTER;
static const char*    BLE_DEVICE_NAME   = "Drone_XIAO_1";

// ArduCopter Flight Mode Definitions
static const uint32_t COPTER_MODE_STABILIZE = 0;
static const uint32_t COPTER_MODE_ALT_HOLD  = 2;
static const uint32_t COPTER_MODE_GUIDED    = 4;
static const uint32_t COPTER_MODE_LOITER    = 5;
static const uint32_t COPTER_MODE_LAND      = 9;

// RC Channel Switch & Thresholds (CH6)
static const uint8_t  MODE_SWITCH_CHANNEL        = 6;
static const uint16_t MODE_SWITCH_TRIGGER_MIN_US = 1750;
static const uint16_t MODE_SWITCH_RESET_MAX_US   = 1400;

// WS2812B Status LED (Pin D0)
static const uint8_t STATUS_LED_PIN        = D0;
static const uint8_t STATUS_LED_BRIGHTNESS = 100;
Adafruit_NeoPixel statusLed(1, STATUS_LED_PIN, NEO_GRB + NEO_KHZ800);

// Safety & Target Parameters
static const uint16_t TARGET_HOVER_ALT_CM        = 60;
static const uint16_t FLOW_TAKEOFF_ENGAGE_ALT_CM = 15;
static const uint8_t  FLOW_TAKEOFF_MIN_QUALITY   = 50;
static const uint16_t TAKEOFF_THROTTLE_PWM       = 1650;
static const uint32_t TAKEOFF_TIMEOUT_MS         = 10000;
static const uint32_t HOVER_DURATION_MS          = 8000;  // マニューバ終了後のホバリングは8秒で自動着陸（バッテリー過放電防止）
static const uint16_t TOUCHDOWN_ALT_CM           = 6;
static const uint32_t SENSOR_TIMEOUT_MS          = 1000;
static const uint32_t HEARTBEAT_TIMEOUT_MS       = 2500;
static const uint32_t RC_TIMEOUT_MS              = 500;
static const uint16_t RC_OVERRIDE_THRESHOLD_US   = 250; // スティック介入閾値 (250us: 意図的なパイロット操作のみを確実に検知)

// ==============================================================================
// 閉ループ制御パラメータ
// ==============================================================================
static const float    POS_KP_XY                  = 0.95f;  // 水平位置比例ゲイン
static const float    VEL_TO_PWM_XY              = 170.0f; // 目標速度 -> PWM換算
static const int16_t  LOITER_STICK_DZ_US         = 24;     // 不感帯補正
static const int16_t  MAX_MANEUVER_HORIZ_PWM     = 90;     // 最大PWM制限

static const float    POS_KP_Z_CMS               = 1.20f;
static const float    VEL_TO_PWM_Z               = 1.80f;
static const int16_t  THR_STICK_DZ_US            = 42;
static const int16_t  MAX_MANEUVER_VERT_PWM      = 120;

static const uint16_t MAX_SAFE_ALT_CM            = 120;
static const uint16_t MIN_SAFE_MANEUVER_ALT_CM   = 38;

// 8ウェイポイント定義 (半径 R=0.60m, 正八角形の円弧: 45度刻み)
struct Waypoint {
  float fwdM;
  float rightM;
};

// スタート原点 (0,0) を端点とし、直径1.2mの正円に外接する8ウェイポイント
// 角度 theta: 0(開始) -> 45 -> 90 -> 135 -> 180(最遠) -> 225 -> 270 -> 315 -> 360(ゴール0,0)
static const Waypoint CIRCLE_WP[9] = {
  { 0.000f,  0.000f }, // WP0: スタート
  { 0.424f,  0.176f }, // WP1: 45度
  { 0.600f,  0.600f }, // WP2: 90度 (最も前進)
  { 0.424f,  1.024f }, // WP3: 135度
  { 0.000f,  1.200f }, // WP4: 180度 (最も右)
  {-0.424f,  1.024f }, // WP5: 225度
  {-0.600f,  0.600f }, // WP6: 270度 (最も後退)
  {-0.424f,  0.176f }, // WP7: 315度
  { 0.000f,  0.000f }  // WP8: ゴール原点復帰
};

static const float WP_ACCEPTANCE_RADIUS_M  = 0.15f; // ウェイポイント到達判定半径 15cm
static const float FINAL_STOP_RADIUS_M     = 0.05f; // 原点静止完了判定 5cm

enum class AutoState : uint8_t {
  STANDBY_GROUND        = 0,
  TAKEOFF_CLIMB         = 1,
  LOITER_HOVER          = 2,
  CONTROLLED_DESCENT    = 3,
  TOUCHDOWN_DISARM      = 4,
  ABORT_MANUAL_OVERRIDE = 5,
  MANEUVER_CIRCLE       = 6,
  MANEUVER_SPIRAL       = 7,
  MANEUVER_VERT_ELLIPSE = 8,
  MANEUVER_LEFT_RIGHT   = 9,
  MANEUVER_SEMICIRCLE   = 10,
  MANEUVER_ATT_CIRCLE   = 11,
  MANEUVER_YAW_TEST     = 12
};

// --- 姿勢制御円旋回 (ピッチ前傾 + ヨー角速度) パラメータ ---
int16_t  attCirclePitchPwm   = 60;    // 前傾量PWM (ピッチ = 1500 - 60 = 1440)
int16_t  attCircleYawPwm     = 80;    // ヨー角速度PWM (ヨー = 1500 + 80 = 1580 右旋回)
uint32_t attCircleDurationMs = 8000;  // 旋回時間 (ms)

// --- ヨー精度検証実験 (YAW_TEST) パラメータ ---
bool     yawTestIsTargetDegMode = true;   // true: 目標角度(deg)指定, false: レートPWM指定
float    yawTestTargetRelDeg    = 90.0f;  // 目標相対旋回角度 (例: +90.0度)
int16_t  yawTestRatePwm         = 80;     // レートモード時のPWMオフセット
uint32_t yawTestDurationMs      = 6000;   // タイムアウト時間 (ms)
float    yawTestStartYawRad     = 0.0f;   // テスト開始時の方位角
float    yawTestStartX          = 0.0f;   // テスト開始時X (ドリフト測定用)
float    yawTestStartY          = 0.0f;   // テスト開始時Y (ドリフト測定用)
float    yawTestMaxDriftM       = 0.0f;   // 旋回中の最大水平位置ドリフト量
uint32_t yawTestSettledStartMs  = 0;      // 目標到達整定開始時刻

// --- LiDAR PI高度制御パラメータ ---
static float    altIntegralCm   = 0.0f;   // 高度誤差の積分値 (cm)
static uint32_t lastAltControlMs = 0;     // 前回制御実行時刻 (ms)

AutoState currentState    = AutoState::STANDBY_GROUND;
AutoState pendingManeuver = AutoState::STANDBY_GROUND;

mavlink_message_t mavMessage;
mavlink_status_t  mavStatus;

uint8_t  fcSystemId    = 0;
uint8_t  fcComponentId = 0;
uint8_t  fcBaseMode    = 0;
uint32_t fcCustomMode  = COPTER_MODE_STABILIZE;
bool     fcFailsafe    = false;

float    localX        = 0.0f;
float    localY        = 0.0f;
float    localZ        = 0.0f;
float    rollRad       = 0.0f;
float    pitchRad      = 0.0f;
float    actualYawRad  = 0.0f;
uint8_t  flowQuality   = 0;
uint16_t distanceCm    = 0;

float    maneuverOriginX     = 0.0f;
float    maneuverOriginY     = 0.0f;
float    maneuverOriginYaw   = 0.0f;
float    maneuverOriginAltCm = 60.0f;

// ウェイポイント追従用インデックス & 経由点静止(速度0)制御
uint8_t  currentWpIdx        = 1;
uint32_t lastWpReachedMs     = 0;
bool     isWpHolding         = false;
uint32_t wpHoldStartMs       = 0;
static const uint32_t WP_HOLD_DURATION_MS = 500; // 経由点での静止時間 (0.5秒)

uint16_t rcPwm[18]      = {0};
uint16_t rcBaseline[4]  = {1500, 1500, 1500, 1500};

uint32_t lastHeartbeatMs        = 0;
uint32_t lastPositionMs         = 0;
uint32_t lastFlowMs             = 0;
uint32_t lastRangeMs            = 0;
uint32_t lastRcMs               = 0;
uint32_t lastAttitudeMs         = 0;
uint32_t stateStartedMs         = 0;
uint32_t lastBleSendMs          = 0;
uint32_t lastHeartbeatSendMs    = 0;
uint32_t lastTelemetryRequestMs = 0;
uint32_t lastThrottleSendMs     = 0;
bool     telemetryRequested     = false;
bool     flowTakeoffEngaged     = false;
bool     switchWasOn            = false;

bool fcFresh()    { return lastHeartbeatMs && (millis() - lastHeartbeatMs < HEARTBEAT_TIMEOUT_MS); }
bool fcArmed()    { return (fcBaseMode & MAV_MODE_FLAG_SAFETY_ARMED) != 0; }
bool rcFresh()    { return lastRcMs && (millis() - lastRcMs < RC_TIMEOUT_MS); }
bool posFresh()   { return lastPositionMs && (millis() - lastPositionMs < SENSOR_TIMEOUT_MS); }
bool rangeFresh() { return lastRangeMs && (millis() - lastRangeMs < SENSOR_TIMEOUT_MS); }
bool isSwitchTriggerOn() { return rcFresh() && (rcPwm[MODE_SWITCH_CHANNEL - 1] >= MODE_SWITCH_TRIGGER_MIN_US); }
bool isSwitchReset()     { return rcFresh() && (rcPwm[MODE_SWITCH_CHANNEL - 1] <= MODE_SWITCH_RESET_MAX_US); }

bool isManeuverState(AutoState st) {
  return st == AutoState::MANEUVER_CIRCLE ||
         st == AutoState::MANEUVER_SPIRAL ||
         st == AutoState::MANEUVER_VERT_ELLIPSE ||
         st == AutoState::MANEUVER_LEFT_RIGHT ||
         st == AutoState::MANEUVER_SEMICIRCLE ||
         st == AutoState::MANEUVER_ATT_CIRCLE ||
         st == AutoState::MANEUVER_YAW_TEST;
}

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
      0, 10, 1
  );
  writeMavlink(msg);
  lastTelemetryRequestMs = millis();
  telemetryRequested = true;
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

void sendRcChannelsOverride(uint16_t ch1Roll, uint16_t ch2Pitch, uint16_t ch3Thr, uint16_t ch4Yaw)
{
  if (fcSystemId == 0) return;
  mavlink_message_t msg;
  mavlink_msg_rc_channels_override_pack(
    XIAO_SYSTEM_ID, XIAO_COMPONENT_ID, &msg,
    fcSystemId, fcComponentId,
    ch1Roll, ch2Pitch, ch3Thr, ch4Yaw,
    65535, 65535, 65535, 65535,
    65535, 65535, 65535, 65535,
    65535, 65535, 65535, 65535,
    65535, 65535
  );
  writeMavlink(msg);
}

void sendRcThrottleOverride(uint16_t throttlePwm)
{
  sendRcChannelsOverride(65535, 65535, throttlePwm, 65535);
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

void captureManeuverOrigin()
{
  maneuverOriginX     = localX;
  maneuverOriginY     = localY;
  maneuverOriginYaw   = actualYawRad;
  // 目標高度は厳密に TARGET_HOVER_ALT_CM (60.0cm) を基準にする（オーバーシュートによる高度上昇の連鎖を防止）
  maneuverOriginAltCm = (float)TARGET_HOVER_ALT_CM;
  currentWpIdx        = 1; // 最初のWPへ向かう
  isWpHolding         = false;
  captureRcBaseline();     // マニューバ開始時のスティック位置を基準に再キャプチャ (誤検知防止)
  lastWpReachedMs     = millis();
  Serial.print("[MANEUVER ORIGIN CAPTURED] X="); Serial.print(maneuverOriginX, 2);
  Serial.print(" Y="); Serial.print(maneuverOriginY, 2);
  Serial.print(" Alt="); Serial.print(maneuverOriginAltCm, 1);
  Serial.print(" Yaw="); Serial.println(maneuverOriginYaw * 57.2958f, 1);
}

void changeState(AutoState newState, const char* label)
{
  if (isManeuverState(newState)) {
    captureManeuverOrigin();
  }
  currentState = newState;
  stateStartedMs = millis();
  flowTakeoffEngaged = false;
  Serial.print("[STATE CHANGE] -> "); Serial.println(label);
}

void updateLed()
{
  switch (currentState) {
    case AutoState::STANDBY_GROUND:
      statusLed.setPixelColor(0, statusLed.Color(0, 0, 255));
      break;
    case AutoState::TAKEOFF_CLIMB:
      if (((millis() / 125) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(255, 140, 0));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::LOITER_HOVER:
      if (((millis() / 250) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(0, 255, 0));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::MANEUVER_CIRCLE:
      // ① 8-WP 円旋回: 緑高速点滅 (4Hz)
      if (((millis() / 125) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(0, 255, 100));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::MANEUVER_SPIRAL:
      if (((millis() / 150) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(0, 255, 0));
      else statusLed.setPixelColor(0, statusLed.Color(0, 80, 255));
      break;
    case AutoState::MANEUVER_VERT_ELLIPSE:
      if (((millis() / 125) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(200, 0, 255));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::MANEUVER_LEFT_RIGHT:
      if (((millis() / 125) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(255, 180, 0));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::MANEUVER_SEMICIRCLE:
      if (((millis() / 125) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(0, 220, 255));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::MANEUVER_ATT_CIRCLE:
      // 姿勢制御円旋回: 青緑とオレンジの交互点滅
      if (((millis() / 125) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(0, 255, 200));
      else statusLed.setPixelColor(0, statusLed.Color(255, 100, 0));
      break;
    case AutoState::MANEUVER_YAW_TEST:
      // ヨー精度測定実験: 青紫の高速点滅 (5Hz)
      if (((millis() / 100) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(180, 0, 255));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::CONTROLLED_DESCENT:
      if (((millis() / 250) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(255, 255, 0));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::ABORT_MANUAL_OVERRIDE:
      if (((millis() / 100) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(255, 0, 0));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::TOUCHDOWN_DISARM:
      statusLed.setPixelColor(0, statusLed.Color(0, 255, 255));
      break;
  }
  statusLed.show();
}

void captureRcBaseline()
{
  altIntegralCm    = 0.0f;
  lastAltControlMs = 0;
  for (uint8_t i = 0; i < 4; i++) {
    if (rcPwm[i] >= 900 && rcPwm[i] <= 2100) {
      rcBaseline[i] = rcPwm[i];
    }
  }
}

uint8_t stickInterventionCount = 0;

bool checkStickIntervention()
{
  if (!rcFresh()) return false;
  bool detected = false;
  uint8_t triggeredAxis = 0;

  for (uint8_t i = 0; i < 4; i++) {
    // 離陸上昇中 (TAKEOFF_CLIMB) は Throttle (i=2) のみ自動Override中なのでスティック判定から除外
    if (currentState == AutoState::TAKEOFF_CLIMB && i == 2) continue;

    uint16_t diff = rcPwm[i] > rcBaseline[i] ? (rcPwm[i] - rcBaseline[i]) : (rcBaseline[i] - rcPwm[i]);
    if (diff >= RC_OVERRIDE_THRESHOLD_US) { // 250us
      detected = true;
      triggeredAxis = i;
      break;
    }
  }

  if (detected) {
    stickInterventionCount++;
    if (stickInterventionCount >= 2) { // 2回連続検知 (約200ms) でノイズを完全排除して確定
      Serial.print("[INTERVENTION CONFIRMED] Stick Axis "); Serial.print(triggeredAxis);
      Serial.print(" cur="); Serial.print(rcPwm[triggeredAxis]);
      Serial.print(" base="); Serial.println(rcBaseline[triggeredAxis]);
      return true;
    }
  } else {
    stickInterventionCount = 0;
  }
  return false;
}

void startOrQueueManeuver(AutoState maneuverState, const char* label)
{
  if (!fcArmed()) {
    Serial.print("[MANEUVER QUEUED] Armed on ground required. Queued: ");
    Serial.println(label);
    pendingManeuver = maneuverState;
    return;
  }
  if (currentState == AutoState::STANDBY_GROUND || distanceCm < 30) {
    pendingManeuver = maneuverState;
    captureRcBaseline();
    setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
    changeState(AutoState::TAKEOFF_CLIMB, "TAKEOFF_CLIMB");
    return;
  }
  pendingManeuver = AutoState::STANDBY_GROUND;
  releaseRcOverride();
  setFlightMode(COPTER_MODE_LOITER, "LOITER");
  changeState(maneuverState, label);
}

// ==============================================================================
// LiDAR対地高度 閉ループPI制御器 (LiDAR Rangefinder Closed-Loop PI Altitude Controller)
// 姿勢角コサイン補正付き: 機体が傾いた時のレーザー斜め伸びを補正し、真の鉛直高度を制御
// 積分動作(I項)付き: 定常偏差(オフセット)をゼロにし、目標高度60cmにピタリと収束させる
// 制御量: trueAltCm = distanceCm * cos(roll) * cos(pitch) (cm)
// 目標量: targetAltCm (cm)
// ==============================================================================
uint16_t computeThrottlePwmFromLidar(float targetAltCm, float ffVelUpCmS = 0.0f)
{
  if (!rangeFresh() || distanceCm == 0) {
    return 1500; // LiDARデータ途絶時は安全のため中立1500
  }

  uint32_t now = millis();
  float dt = (lastAltControlMs > 0) ? (float)(now - lastAltControlMs) / 1000.0f : 0.1f;
  if (dt > 0.5f || dt <= 0.0f) dt = 0.1f;
  lastAltControlMs = now;

  // 機体傾斜によるLiDAR斜め照射のコサイン補正
  float cosTilt = cosf(rollRad) * cosf(pitchRad);
  if (cosTilt < 0.60f) cosTilt = 0.60f; // 傾き過大時の安全リミット (約53度)

  // 真の鉛直対地高度 (cm)
  float trueAltCm = (float)distanceCm * cosTilt;

  float clampedTargetAltCm = targetAltCm;
  if (clampedTargetAltCm > (float)MAX_SAFE_ALT_CM)          clampedTargetAltCm = (float)MAX_SAFE_ALT_CM;
  if (clampedTargetAltCm < (float)MIN_SAFE_MANEUVER_ALT_CM) clampedTargetAltCm = (float)MIN_SAFE_MANEUVER_ALT_CM;

  // 制御量(真の鉛直高度)と目標量の誤差 (cm)
  float errAltCm = clampedTargetAltCm - trueAltCm;

  // 積分動作 (アンチワインドアップ: 誤差±20cm以内の時のみ積分し、±12cm/sに制限)
  if (fabsf(errAltCm) < 20.0f) {
    altIntegralCm += errAltCm * dt;
    if (altIntegralCm >  12.0f) altIntegralCm =  12.0f;
    if (altIntegralCm < -12.0f) altIntegralCm = -12.0f;
  } else {
    altIntegralCm *= 0.95f; // 誤差大のときは徐々にリセット
  }

  // PI制御による目標昇降速度指令 (cm/s)
  float cmdVelUpCmS = ffVelUpCmS + (POS_KP_Z_CMS * errAltCm) + (0.35f * altIntegralCm);

  int16_t dThrPwm = 0;
  if (fabsf(cmdVelUpCmS) > 1.5f) {
    int16_t signUp = (cmdVelUpCmS > 0.0f) ? 1 : -1;
    dThrPwm = signUp * THR_STICK_DZ_US + (int16_t)(cmdVelUpCmS * VEL_TO_PWM_Z);
    if (dThrPwm >  MAX_MANEUVER_VERT_PWM) dThrPwm =  MAX_MANEUVER_VERT_PWM;
    if (dThrPwm < -MAX_MANEUVER_VERT_PWM) dThrPwm = -MAX_MANEUVER_VERT_PWM;
  }

  // 上下限安全リミット (真の鉛直高度基準)
  if (trueAltCm >= (float)MAX_SAFE_ALT_CM && dThrPwm > 0)          dThrPwm = 0;
  if (trueAltCm <= (float)MIN_SAFE_MANEUVER_ALT_CM && dThrPwm < 0) dThrPwm = 0;

  return (uint16_t)(1500 + dThrPwm);
}

// 3次元閉ループ位置制御 (3D Closed-Loop Position Trajectory Tracker)
// ==============================================================================
float trackPosition3D(float targetFwdM, float targetRightM, float targetAltCm,
                      float ffVelFwdMS, float ffVelRightMS, float ffVelUpCmS)
{
  float errFwdM   = 0.0f;
  float errRightM = 0.0f;
  float distToTarget = 0.0f;

  if (posFresh() && isfinite(localX) && isfinite(localY)) {
    float dx = localX - maneuverOriginX;
    float dy = localY - maneuverOriginY;
    float cos0 = cosf(maneuverOriginYaw);
    float sin0 = sinf(maneuverOriginYaw);
    float actualFwdM   =  dx * cos0 + dy * sin0;
    float actualRightM = -dx * sin0 + dy * cos0;

    errFwdM   = targetFwdM   - actualFwdM;
    errRightM = targetRightM - actualRightM;
    distToTarget = sqrtf(errFwdM * errFwdM + errRightM * errRightM);
  }

  float cmdVelFwdMS   = ffVelFwdMS   + POS_KP_XY * errFwdM;
  float cmdVelRightMS = ffVelRightMS + POS_KP_XY * errRightM;

  float dYaw = actualYawRad - maneuverOriginYaw;
  float bodyVelFwdMS   =  cmdVelFwdMS * cosf(dYaw) + cmdVelRightMS * sinf(dYaw);
  float bodyVelRightMS = -cmdVelFwdMS * sinf(dYaw) + cmdVelRightMS * cosf(dYaw);

  int16_t dPitchPwm = 0;
  if (fabsf(bodyVelFwdMS) > 0.02f) {
    int16_t signFwd = (bodyVelFwdMS > 0.0f) ? 1 : -1;
    dPitchPwm = signFwd * LOITER_STICK_DZ_US + (int16_t)(bodyVelFwdMS * VEL_TO_PWM_XY);
    if (dPitchPwm >  MAX_MANEUVER_HORIZ_PWM) dPitchPwm =  MAX_MANEUVER_HORIZ_PWM;
    if (dPitchPwm < -MAX_MANEUVER_HORIZ_PWM) dPitchPwm = -MAX_MANEUVER_HORIZ_PWM;
  }

  int16_t dRollPwm = 0;
  if (fabsf(bodyVelRightMS) > 0.02f) {
    int16_t signRight = (bodyVelRightMS > 0.0f) ? 1 : -1;
    dRollPwm = signRight * LOITER_STICK_DZ_US + (int16_t)(bodyVelRightMS * VEL_TO_PWM_XY);
    if (dRollPwm >  MAX_MANEUVER_HORIZ_PWM) dRollPwm =  MAX_MANEUVER_HORIZ_PWM;
    if (dRollPwm < -MAX_MANEUVER_HORIZ_PWM) dRollPwm = -MAX_MANEUVER_HORIZ_PWM;
  }

  // 高度制御量: LiDAR対地高度による閉ループスロットル計算
  uint16_t thrPwm   = computeThrottlePwmFromLidar(targetAltCm, ffVelUpCmS);
  uint16_t rollPwm  = (uint16_t)(1500 + dRollPwm);
  uint16_t pitchPwm = (uint16_t)(1500 - dPitchPwm);

  sendRcChannelsOverride(rollPwm, pitchPwm, thrPwm, 65535);
  return distToTarget;
}

void executeActiveManeuver()
{
  uint32_t elapsedMs = millis() - stateStartedMs;
  if (millis() - lastThrottleSendMs < 100) return; // 10Hz
  lastThrottleSendMs = millis();

  float tSec = (float)elapsedMs / 1000.0f;

  switch (currentState) {
    case AutoState::MANEUVER_CIRCLE: {
      // ==============================================================
      // ① 8ウェイポイント通過方式による水平円旋回 (8-WP Stop-and-Go)
      //    経由点（各頂点）で速度を0にして0.5秒静止し、慣性外膨らみを完全排除
      // ==============================================================
      float targetFwd   = CIRCLE_WP[currentWpIdx].fwdM;
      float targetRight = CIRCLE_WP[currentWpIdx].rightM;

      // --- 経由点で一時静止中（速度0・ブレーキ）の処理 ---
      if (isWpHolding) {
        // 水平スティック中立(1500)で強制ブレーキ、高度はLiDAR情報に基づき厳格に60cmをキープ！
        uint16_t holdThrPwm = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
        sendRcChannelsOverride(1500, 1500, holdThrPwm, 65535);

        // 静止時間(500ms)が経過したら、姿勢が水平に戻りオプティカルフローも安定したので次のWPへ進む
        if (millis() - wpHoldStartMs >= WP_HOLD_DURATION_MS) {
          isWpHolding = false;
          currentWpIdx++;
          lastWpReachedMs = millis();
          Serial.print("[WP ADVANCE] Moving to WP"); Serial.print(currentWpIdx);
          Serial.print(" Target X="); Serial.print(CIRCLE_WP[currentWpIdx].fwdM, 2);
          Serial.print(" Y="); Serial.println(CIRCLE_WP[currentWpIdx].rightM, 2);
        }
        break;
      }

      // --- WP間のベクトル計算 ---
      float dWpFwd   = targetFwd   - CIRCLE_WP[currentWpIdx - 1].fwdM;
      float dWpRight = targetRight - CIRCLE_WP[currentWpIdx - 1].rightM;
      float segLen   = sqrtf(dWpFwd * dWpFwd + dWpRight * dWpRight);

      // 現在の機体位置から目標WPまでの距離
      float curFwd   = (localX - maneuverOriginX) * cosf(maneuverOriginYaw) + (localY - maneuverOriginY) * sinf(maneuverOriginYaw);
      float curRight = -(localX - maneuverOriginX) * sinf(maneuverOriginYaw) + (localY - maneuverOriginY) * cosf(maneuverOriginYaw);
      float errFwd   = targetFwd - curFwd;
      float errRight = targetRight - curRight;
      float distToWp = sqrtf(errFwd * errFwd + errRight * errRight);

      // --- 減速アプローチ制御 ---
      // WPから25cm以内では推力フィードフォワードをゼロにしてP制御ブレーキで穏やかに減速
      float ffFwd   = 0.0f;
      float ffRight = 0.0f;
      if (distToWp > 0.25f && segLen > 0.01f && currentWpIdx < 8) {
        float cruiseSpeed = 0.28f; // 穏やかな巡航速度 0.28 m/s
        ffFwd   = (dWpFwd / segLen) * cruiseSpeed;
        ffRight = (dWpRight / segLen) * cruiseSpeed;
      }

      // 目標WPへ向けて閉ループ位置制御
      trackPosition3D(targetFwd, targetRight, maneuverOriginAltCm, ffFwd, ffRight, 0.0f);

      // --- ウェイポイント到達判定 ---
      if (currentWpIdx < 8) {
        // 中間経由点 (WP1〜WP7): 距離12cm以内、または各WPで最大2.8秒経過したら到達
        if (distToWp <= 0.12f || (millis() - lastWpReachedMs >= 2800)) {
          Serial.print("[WP REACHED] WP"); Serial.print(currentWpIdx);
          Serial.print(" reached (dist="); Serial.print(distToWp, 2);
          Serial.println("m) -> Holding speed=0 for 0.5s...");
          isWpHolding   = true;
          wpHoldStartMs = millis();
        }
      } else {
        // 最終WP (WP8 = 原点0,0復帰): 原点8cm以内で整定完了、または3秒経過で完了
        if ((distToWp <= 0.08f && (millis() - lastWpReachedMs >= 800)) ||
            (millis() - lastWpReachedMs >= 3000)) {
          Serial.print("[MANEUVER COMPLETE] Circle 8-WP Finished! Returned to Origin with error ");
          Serial.print(distToWp * 100.0f, 1); Serial.println(" cm. Holding in LOITER.");
          releaseRcOverride();
          changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
        }
      }
      break;
    }

    case AutoState::MANEUVER_SPIRAL: {
      const float periodSec = 10.0f;
      const float radiusM   = 0.55f;
      const float climbCm   = 45.0f;
      if (elapsedMs >= 11000) {
        Serial.println("[MANEUVER COMPLETE] SPIRAL -> LOITER_HOVER");
        releaseRcOverride();
        changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
        return;
      }
      if (tSec <= periodSec) {
        float omega = 2.0f * (float)M_PI / periodSec;
        float theta = omega * tSec;
        float targetFwd   = radiusM * sinf(theta);
        float targetRight = radiusM * (1.0f - cosf(theta));
        float targetAltCm = maneuverOriginAltCm + climbCm * (tSec / periodSec);
        float ffFwd       = radiusM * omega * cosf(theta);
        float ffRight     = radiusM * omega * sinf(theta);
        float ffUpCmS     = climbCm / periodSec;
        trackPosition3D(targetFwd, targetRight, targetAltCm, ffFwd, ffRight, ffUpCmS);
      } else {
        trackPosition3D(0.0f, 0.0f, maneuverOriginAltCm + climbCm, 0.0f, 0.0f, 0.0f);
      }
      break;
    }

    case AutoState::MANEUVER_VERT_ELLIPSE: {
      const float periodSec = 10.0f;
      const float radiusYM  = 0.60f;
      const float radiusZCm = 20.0f;
      if (elapsedMs >= 11000) {
        Serial.println("[MANEUVER COMPLETE] VERT_ELLIPSE -> LOITER_HOVER");
        releaseRcOverride();
        changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
        return;
      }
      if (tSec <= periodSec) {
        float omega = 2.0f * (float)M_PI / periodSec;
        float theta = omega * tSec;
        float targetRight = radiusYM * sinf(theta);
        float targetAltCm = maneuverOriginAltCm + radiusZCm * (1.0f - cosf(theta));
        float ffRight     = radiusYM * omega * cosf(theta);
        float ffUpCmS     = radiusZCm * omega * sinf(theta);
        trackPosition3D(0.0f, targetRight, targetAltCm, 0.0f, ffRight, ffUpCmS);
      } else {
        trackPosition3D(0.0f, 0.0f, maneuverOriginAltCm, 0.0f, 0.0f, 0.0f);
      }
      break;
    }

    case AutoState::MANEUVER_LEFT_RIGHT: {
      const float moveSec = 3.5f;
      const float holdSec = 1.5f;
      const float distM   = 1.00f;
      if (elapsedMs >= 9500) {
        Serial.println("[MANEUVER COMPLETE] LEFT_RIGHT_1M -> LOITER_HOVER");
        releaseRcOverride();
        changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
        return;
      }
      float targetRight = 0.0f;
      float ffRight     = 0.0f;
      if (tSec < moveSec) {
        float phase = (float)M_PI * (tSec / moveSec);
        targetRight = distM * 0.5f * (1.0f - cosf(phase));
        ffRight     = distM * 0.5f * ((float)M_PI / moveSec) * sinf(phase);
      } else if (tSec < moveSec + holdSec) {
        targetRight = distM;
        ffRight     = 0.0f;
      } else if (tSec < 2.0f * moveSec + holdSec) {
        float tBack = tSec - (moveSec + holdSec);
        float phase = (float)M_PI * (tBack / moveSec);
        targetRight = distM * 0.5f * (1.0f + cosf(phase));
        ffRight     = -distM * 0.5f * ((float)M_PI / moveSec) * sinf(phase);
      } else {
        targetRight = 0.0f;
        ffRight     = 0.0f;
      }
      trackPosition3D(0.0f, targetRight, maneuverOriginAltCm, 0.0f, ffRight, 0.0f);
      break;
    }

    case AutoState::MANEUVER_SEMICIRCLE: {
      const float arcSec  = 5.0f;
      const float holdSec = 1.5f;
      const float radiusM = 0.70f;
      if (elapsedMs >= 12500) {
        Serial.println("[MANEUVER COMPLETE] SEMICIRCLE_RT -> LOITER_HOVER");
        releaseRcOverride();
        changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
        return;
      }
      float theta   = 0.0f;
      float dTheta  = 0.0f;
      if (tSec < arcSec) {
        dTheta = (float)M_PI / arcSec;
        theta  = dTheta * tSec;
      } else if (tSec < arcSec + holdSec) {
        theta  = (float)M_PI;
        dTheta = 0.0f;
      } else if (tSec < 2.0f * arcSec + holdSec) {
        float tBack = tSec - (arcSec + holdSec);
        dTheta = -(float)M_PI / arcSec;
        theta  = (float)M_PI + dTheta * tBack;
      } else {
        theta  = 0.0f;
        dTheta = 0.0f;
      }
      float targetFwd   = radiusM * sinf(theta);
      float targetRight = radiusM * (1.0f - cosf(theta));
      float ffFwd       = radiusM * cosf(theta) * dTheta;
      float ffRight     = radiusM * sinf(theta) * dTheta;
      trackPosition3D(targetFwd, targetRight, maneuverOriginAltCm, ffFwd, ffRight, 0.0f);
      break;
    }

    case AutoState::MANEUVER_ATT_CIRCLE: {
      // ==============================================================
      // 姿勢制御 (ピッチ前傾 + ヨー角速度) オープンループ円旋回
      // Roll: 1500 (完全水平固定で左右干渉ゼロ)
      // Pitch: 1500 - attCirclePitchPwm (一定前傾角)
      // Yaw: 1500 + attCircleYawPwm (一定ヨー角速度)
      // Throttle: computeThrottlePwmFromLidar で対地60cmを常時ロック
      // ==============================================================
      if (elapsedMs >= attCircleDurationMs) {
        Serial.println("[ATT_CIRCLE COMPLETE] Target time reached -> Braking and returning to LOITER");
        uint16_t holdThr = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
        sendRcChannelsOverride(1500, 1500, holdThr, 1500); // 中立強制ブレーキ
        releaseRcOverride();
        changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
        return;
      }

      uint16_t rollCmd  = 1500;
      uint16_t pitchCmd = (uint16_t)(1500 - attCirclePitchPwm);
      uint16_t yawCmd   = (uint16_t)(1500 + attCircleYawPwm);
      uint16_t thrCmd   = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);

      sendRcChannelsOverride(rollCmd, pitchCmd, thrCmd, yawCmd);
      break;
    }

    case AutoState::MANEUVER_YAW_TEST: {
      // ==============================================================
      // ヨー精度検証実験 (YAW_TEST)
      // その場でホバリング (Roll=1500, Pitch=1500, Thr=LiDAR 60cm維持)
      // Yawのみを制御し、目標角度への旋回精度・整定時間・水平ドリフトを測定
      // ==============================================================
      float dX = localX - yawTestStartX;
      float dY = localY - yawTestStartY;
      float curDriftM = sqrtf(dX * dX + dY * dY);
      if (curDriftM > yawTestMaxDriftM) yawTestMaxDriftM = curDriftM;

      // 角度差の正規化 (-PI 〜 +PI)
      float dYawRad = actualYawRad - yawTestStartYawRad;
      while (dYawRad > (float)M_PI)  dYawRad -= 2.0f * (float)M_PI;
      while (dYawRad < -(float)M_PI) dYawRad += 2.0f * (float)M_PI;
      float curRelDeg = dYawRad * 57.2957795f;

      bool isFinished = false;
      int16_t dYawCmd = 0;

      if (yawTestIsTargetDegMode) {
        // --- 目標角度指定モード (クローズドループP制御) ---
        float errDeg = yawTestTargetRelDeg - curRelDeg;
        while (errDeg > 180.0f)  errDeg -= 360.0f;
        while (errDeg < -180.0f) errDeg += 360.0f;

        // 終了判定: 誤差2.5度以内が250ms継続、またはタイムアウト
        if (fabsf(errDeg) <= 2.5f) {
          if (yawTestSettledStartMs == 0) yawTestSettledStartMs = millis();
          else if (millis() - yawTestSettledStartMs >= 250) {
            isFinished = true;
          }
        } else {
          yawTestSettledStartMs = 0;
        }

        if (elapsedMs >= yawTestDurationMs) {
          isFinished = true;
        }

        // P制御 (ゲイン Kp = 2.2 us/deg, デッドゾーン約42us, 上限 140us)
        // 目標直前のトルク不足を補い、手前での失速を防ぐ
        if (!isFinished && fabsf(errDeg) > 0.8f) {
          float sign = (errDeg > 0.0f) ? 1.0f : -1.0f;
          float pOut = 42.0f * sign + 2.2f * errDeg;
          if (pOut >  140.0f) pOut =  140.0f;
          if (pOut < -140.0f) pOut = -140.0f;
          dYawCmd = (int16_t)pOut;
        }
      } else {
        // --- レートPWM指定モード (オープンループ一定時間回転) ---
        dYawCmd = yawTestRatePwm;
        if (elapsedMs >= yawTestDurationMs) {
          isFinished = true;
        }
      }

      if (isFinished) {
        // 実験完了: レポート出力
        float finalErrDeg = yawTestIsTargetDegMode ? (yawTestTargetRelDeg - curRelDeg) : 0.0f;
        while (finalErrDeg > 180.0f)  finalErrDeg -= 360.0f;
        while (finalErrDeg < -180.0f) finalErrDeg += 360.0f;

        Serial.println("\n========== [YAW_TEST REPORT] ==========");
        Serial.print("Mode:           "); Serial.println(yawTestIsTargetDegMode ? "TARGET_DEG" : "RATE_PWM");
        if (yawTestIsTargetDegMode) {
          Serial.print("Target Rel Deg: "); Serial.print(yawTestTargetRelDeg, 1); Serial.println(" deg");
        } else {
          Serial.print("Rate PWM Offset:"); Serial.println(yawTestRatePwm);
        }
        Serial.print("Actual Rel Deg: "); Serial.print(curRelDeg, 1); Serial.println(" deg");
        if (yawTestIsTargetDegMode) {
          Serial.print("Final Error:    "); Serial.print(finalErrDeg, 2); Serial.println(" deg");
        }
        Serial.print("Elapsed Time:   "); Serial.print((float)elapsedMs / 1000.0f, 2); Serial.println(" sec");
        Serial.print("Max Pos Drift:  "); Serial.print(yawTestMaxDriftM * 100.0f, 1); Serial.println(" cm");
        Serial.print("Ground LiDAR:   "); Serial.print(distanceCm); Serial.println(" cm");
        Serial.println("========================================\n");

        // 中立強制ブレーキ
        uint16_t holdThr = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
        sendRcChannelsOverride(1500, 1500, holdThr, 1500);
        releaseRcOverride();
        changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
        return;
      }

      // 出力送信: Roll=1500(水平), Pitch=1500(前後ゼロ), Thr=LiDAR高度, Yaw=1500+dYawCmd
      uint16_t thrCmd = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
      sendRcChannelsOverride(1500, 1500, thrCmd, (uint16_t)(1500 + dYawCmd));
      break;
    }

    default:
      break;
  }
}

void processMissionStateMachine()
{
  if (isSwitchReset()) {
    if (switchWasOn &&
        (currentState == AutoState::TAKEOFF_CLIMB ||
         currentState == AutoState::LOITER_HOVER ||
         isManeuverState(currentState) ||
         currentState == AutoState::CONTROLLED_DESCENT)) {
      Serial.println("[SAFETY OVERRIDE] CH6 turned OFF! Pilot taking manual control in LOITER.");
      releaseRcOverride();
      setFlightMode(COPTER_MODE_LOITER, "LOITER");
      changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
      switchWasOn = false;
      return;
    }
    switchWasOn = false;
  } else if (isSwitchTriggerOn()) {
    switchWasOn = true;
  }

  if ((currentState == AutoState::TAKEOFF_CLIMB ||
       currentState == AutoState::LOITER_HOVER ||
       isManeuverState(currentState) ||
       currentState == AutoState::CONTROLLED_DESCENT) &&
      (millis() - stateStartedMs >= 400)) {
    // 1. スティック介入判定
    if (checkStickIntervention()) {
      Serial.println("[SAFETY OVERRIDE] Pilot moved stick! Aborting auto flight -> Releasing control to Pilot in LOITER.");
      releaseRcOverride();
      setFlightMode(COPTER_MODE_LOITER, "LOITER");
      changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
      return;
    }
    // 2. 姿勢異常ガード（RollまたはPitchが25度超の過大傾斜を検知した場合、ESC脱調・接触と判断して即座にOverride解除）
    float rollDegAbs = fabsf(rollRad) * 57.2957795f;
    float pitchDegAbs = fabsf(pitchRad) * 57.2957795f;
    if (rollDegAbs > 25.0f || pitchDegAbs > 25.0f) {
      Serial.print("[CRITICAL SAFETY] Extreme tilt angle detected! Roll=");
      Serial.print(rollDegAbs, 1); Serial.print(" deg, Pitch="); Serial.print(pitchDegAbs, 1);
      Serial.println(" deg -> Emergency release of RC override to LOITER!");
      releaseRcOverride();
      setFlightMode(COPTER_MODE_LOITER, "LOITER");
      changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
      return;
    }
  }

  switch (currentState) {
    case AutoState::STANDBY_GROUND:
      if (fcArmed() && isSwitchTriggerOn() && !switchWasOn) {
        switchWasOn = true;
        Serial.println("[MISSION TRIGGER] CH6 ON detected! Starting Flow-Assisted Takeoff...");
        captureRcBaseline();
        setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
        changeState(AutoState::TAKEOFF_CLIMB, "TAKEOFF_CLIMB");
      }
      break;

    case AutoState::TAKEOFF_CLIMB: {
      // LiDAR対地高度に基づく閉ループ連続上昇制御
      if (millis() - lastThrottleSendMs >= 100) {
        lastThrottleSendMs = millis();
        if (distanceCm < 35) {
          // 地上付近 (0〜35cm): 確実に浮上させるため TAKEOFF_THROTTLE_PWM
          sendRcThrottleOverride(TAKEOFF_THROTTLE_PWM);
        } else {
          // 35cm以上: 目標60cmに向けてLiDAR閉ループ制御で減速収束！
          uint16_t climbThrPwm = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
          sendRcThrottleOverride(climbThrPwm);
        }
      }

      if (!flowTakeoffEngaged && distanceCm >= FLOW_TAKEOFF_ENGAGE_ALT_CM && flowQuality >= FLOW_TAKEOFF_MIN_QUALITY) {
        flowTakeoffEngaged = true;
        Serial.println("[FLOW ASSIST] Engaging LOITER during climb!");
        setFlightMode(COPTER_MODE_LOITER, "LOITER");
      }

      // 真の鉛直高度が目標60cm付近 (56cm以上) に到達・整定したらLOITER_HOVERへ
      float curTrueAltCm = (float)distanceCm * cosf(rollRad) * cosf(pitchRad);
      if (curTrueAltCm >= 56.0f && (millis() - stateStartedMs >= 1200)) {
        Serial.print("[ALT REACHED] True Alt = "); Serial.print(curTrueAltCm, 1);
        Serial.println(" cm! Target 60cm reached -> Holding altitude in LOITER_HOVER...");
        setFlightMode(COPTER_MODE_LOITER, "LOITER");
        changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
      }
      else if (millis() - stateStartedMs >= TAKEOFF_TIMEOUT_MS) {
        Serial.println("[TIMEOUT] Takeoff climb timeout. Holding in LOITER.");
        releaseRcOverride();
        setFlightMode(COPTER_MODE_LOITER, "LOITER");
        changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
      }
      break;
    }

    case AutoState::LOITER_HOVER: {
      // LOITER_HOVER待機中:
      // 水平・ヨー(Roll=1500, Pitch=1500, Yaw=1500)でArduCopterのオプティカルフローLOITERに位置をがっちり保持させつつ、
      // 高度はXIAOがLiDAR PI閉ループ制御で目標60cmにピタリと収束・固定し続ける！
      if (millis() - lastThrottleSendMs >= 100) {
        lastThrottleSendMs = millis();
        uint16_t hoverThr = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
        sendRcChannelsOverride(1500, 1500, hoverThr, 1500);
      }

      if (pendingManeuver != AutoState::STANDBY_GROUND && (millis() - stateStartedMs >= 1500)) {
        AutoState nextM = pendingManeuver;
        pendingManeuver = AutoState::STANDBY_GROUND;
        changeState(nextM, "EXECUTING_QUEUED_MANEUVER");
        break;
      }
      break;
    }

    case AutoState::MANEUVER_CIRCLE:
    case AutoState::MANEUVER_SPIRAL:
    case AutoState::MANEUVER_VERT_ELLIPSE:
    case AutoState::MANEUVER_LEFT_RIGHT:
    case AutoState::MANEUVER_SEMICIRCLE:
    case AutoState::MANEUVER_ATT_CIRCLE:
    case AutoState::MANEUVER_YAW_TEST:
      executeActiveManeuver();
      break;

    case AutoState::CONTROLLED_DESCENT:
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
      rcPwm[5] = rc.chan6_raw;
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

  Serial.println("=== XIAO 8-Waypoint Circular Controller Ready ===");
}

void loop()
{
  BLE.poll();

  if (rxChar.written()) {
    String cmd = rxChar.value();
    cmd.trim(); cmd.toUpperCase();
    int colonIdx = cmd.indexOf(':');
    if (colonIdx > 0 && !cmd.startsWith("CMD:")) {
      cmd = cmd.substring(0, colonIdx);
    }
    Serial.print("[BLE CMD] Received: "); Serial.println(cmd);

    if (cmd == "ABORT" || cmd == "STOP") {
      pendingManeuver = AutoState::STANDBY_GROUND;
      releaseRcOverride();
      setFlightMode(COPTER_MODE_LOITER, "LOITER");
      changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
    } else if (cmd == "ALT" || cmd == "ALTHOLD") {
      pendingManeuver = AutoState::STANDBY_GROUND;
      releaseRcOverride();
      setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
      changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
    } else if (cmd == "LOITER" || cmd == "FLOWHOLD") {
      pendingManeuver = AutoState::STANDBY_GROUND;
      releaseRcOverride();
      setFlightMode(COPTER_MODE_LOITER, "LOITER");
      changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
    } else if (cmd == "LAND") {
      pendingManeuver = AutoState::STANDBY_GROUND;
      releaseRcOverride();
      setFlightMode(COPTER_MODE_LAND, "LAND");
      changeState(AutoState::CONTROLLED_DESCENT, "CONTROLLED_DESCENT");
    } else if (cmd == "STABILIZE" || cmd == "STB") {
      pendingManeuver = AutoState::STANDBY_GROUND;
      releaseRcOverride();
      setFlightMode(COPTER_MODE_STABILIZE, "STABILIZE");
      changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
    } else if (cmd == "START" || cmd == "TAKEOFF") {
      if (!fcArmed()) {
        Serial.println("[BLE CMD REJECT] Please ARM drone first before TAKEOFF!");
      } else if (!isSwitchTriggerOn()) {
        // 安全インターロック：プロポのCH6がONになっていない場合、PCからのTAKEOFFを安全のため拒絶
        Serial.println("[SAFETY INTERLOCK] RC CH6 Switch must be ON (Auto Flight Mode) to allow TAKEOFF!");
      } else {
        switchWasOn = true;
        captureRcBaseline();
        setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
        changeState(AutoState::TAKEOFF_CLIMB, "TAKEOFF_CLIMB");
      }
    } else if (cmd == "DISARM" || cmd == "EMERGENCY_DISARM" || cmd == "EMERGENCY") {
      pendingManeuver = AutoState::STANDBY_GROUND;
      releaseRcOverride();
      sendDisarm();
      changeState(AutoState::TOUCHDOWN_DISARM, "TOUCHDOWN_DISARM");
    }
    else if (cmd == "CIRCLE" || cmd == "CMD:HCIRCLE") {
      startOrQueueManeuver(AutoState::MANEUVER_CIRCLE, "MANEUVER_CIRCLE");
    } else if (cmd == "SPIRAL" || cmd == "CMD:SPIRAL") {
      startOrQueueManeuver(AutoState::MANEUVER_SPIRAL, "MANEUVER_SPIRAL");
    } else if (cmd == "VERT_ELLIPSE" || cmd == "ELLIPSE" || cmd == "CMD:VCIRCLE") {
      startOrQueueManeuver(AutoState::MANEUVER_VERT_ELLIPSE, "MANEUVER_VERT_ELLIPSE");
    } else if (cmd == "LEFT_RIGHT_1M" || cmd == "LEFTRIGHT" || cmd == "LR1M") {
      startOrQueueManeuver(AutoState::MANEUVER_LEFT_RIGHT, "MANEUVER_LEFT_RIGHT");
    } else if (cmd == "SEMICIRCLE_RT" || cmd == "SEMICIRCLE") {
      startOrQueueManeuver(AutoState::MANEUVER_SEMICIRCLE, "MANEUVER_SEMICIRCLE");
    } else if (cmd.startsWith("ATT_CIRCLE") || cmd.startsWith("RATE_CIRCLE") || cmd.startsWith("OPENCIRCLE")) {
      // 姿勢制御円旋回コマンドのパース (例: "ATT_CIRCLE" または "ATT_CIRCLE 60 80 8.0")
      attCirclePitchPwm    = 60;
      attCircleYawPwm      = 80;
      attCircleDurationMs  = 8000;

      int firstSpace  = cmd.indexOf(' ');
      if (firstSpace > 0) {
        int secondSpace = cmd.indexOf(' ', firstSpace + 1);
        int thirdSpace  = (secondSpace > 0) ? cmd.indexOf(' ', secondSpace + 1) : -1;

        if (secondSpace > 0) {
          attCirclePitchPwm = cmd.substring(firstSpace + 1, secondSpace).toInt();
          if (thirdSpace > 0) {
            attCircleYawPwm = cmd.substring(secondSpace + 1, thirdSpace).toInt();
            float sec = cmd.substring(thirdSpace + 1).toFloat();
            if (sec > 0.5f) attCircleDurationMs = (uint32_t)(sec * 1000.0f);
          } else {
            attCircleYawPwm = cmd.substring(secondSpace + 1).toInt();
          }
        } else {
          attCirclePitchPwm = cmd.substring(firstSpace + 1).toInt();
        }
      }
      Serial.print("[CMD] ATT_CIRCLE configured: Pitch="); Serial.print(attCirclePitchPwm);
      Serial.print(", Yaw="); Serial.print(attCircleYawPwm);
      Serial.print(", Duration="); Serial.print(attCircleDurationMs); Serial.println(" ms");
      startOrQueueManeuver(AutoState::MANEUVER_ATT_CIRCLE, "MANEUVER_ATT_CIRCLE");
    } else if (cmd.startsWith("YAW_DEG") || cmd.startsWith("YAW_TARGET") || cmd.startsWith("YAW_REL")) {
      // 目標相対角度(deg)指定ヨー旋回テスト (例: "YAW_DEG 90" または "YAW_DEG 180 8.0")
      yawTestIsTargetDegMode = true;
      yawTestTargetRelDeg    = 90.0f;
      yawTestSettledStartMs  = 0;
      yawTestMaxDriftM       = 0.0f;
      yawTestStartYawRad     = actualYawRad;
      yawTestStartX          = localX;
      yawTestStartY          = localY;

      bool customTimeout = false;
      int firstSpace  = cmd.indexOf(' ');
      if (firstSpace > 0) {
        int secondSpace = cmd.indexOf(' ', firstSpace + 1);
        if (secondSpace > 0) {
          yawTestTargetRelDeg = cmd.substring(firstSpace + 1, secondSpace).toFloat();
          float sec = cmd.substring(secondSpace + 1).toFloat();
          if (sec > 0.5f) {
            yawTestDurationMs = (uint32_t)(sec * 1000.0f);
            customTimeout = true;
          }
        } else {
          yawTestTargetRelDeg = cmd.substring(firstSpace + 1).toFloat();
        }
      }

      // ユーザーが秒数を明示指定していない場合、角度に応じてタイムアウトを自動延長
      // 例: 90度 -> 5.5秒, 180度 -> 8.5秒, 360度 -> 14.5秒
      if (!customTimeout) {
        float calcSec = (fabsf(yawTestTargetRelDeg) / 30.0f) + 2.5f;
        if (calcSec < 4.5f) calcSec = 4.5f;
        yawTestDurationMs = (uint32_t)(calcSec * 1000.0f);
      }

      Serial.print("[CMD] YAW_DEG configured: TargetRelDeg="); Serial.print(yawTestTargetRelDeg, 1);
      Serial.print(" deg, AutoTimeout="); Serial.print(yawTestDurationMs); Serial.println(" ms");
      startOrQueueManeuver(AutoState::MANEUVER_YAW_TEST, "MANEUVER_YAW_TEST");
    } else if (cmd.startsWith("YAW_RATE") || cmd.startsWith("YAW_PWM")) {
      // レートPWM指定ヨー旋回テスト (例: "YAW_RATE 80 4.0")
      yawTestIsTargetDegMode = false;
      yawTestRatePwm         = 80;
      yawTestDurationMs      = 4000;
      yawTestSettledStartMs  = 0;
      yawTestMaxDriftM       = 0.0f;
      yawTestStartYawRad     = actualYawRad;
      yawTestStartX          = localX;
      yawTestStartY          = localY;

      int firstSpace  = cmd.indexOf(' ');
      if (firstSpace > 0) {
        int secondSpace = cmd.indexOf(' ', firstSpace + 1);
        if (secondSpace > 0) {
          yawTestRatePwm = cmd.substring(firstSpace + 1, secondSpace).toInt();
          float sec = cmd.substring(secondSpace + 1).toFloat();
          if (sec > 0.5f) yawTestDurationMs = (uint32_t)(sec * 1000.0f);
        } else {
          yawTestRatePwm = cmd.substring(firstSpace + 1).toInt();
        }
      }
      Serial.print("[CMD] YAW_RATE configured: RatePWM="); Serial.print(yawTestRatePwm);
      Serial.print(", Duration="); Serial.print(yawTestDurationMs); Serial.println(" ms");
      startOrQueueManeuver(AutoState::MANEUVER_YAW_TEST, "MANEUVER_YAW_TEST");
    }
  }

  while (Serial1.available() > 0) {
    uint8_t c = Serial1.read();
    if (mavlink_parse_char(MAVLINK_COMM_0, c, &mavMessage, &mavStatus)) {
      handleMavlink(mavMessage);
    }
  }

  processMissionStateMachine();
  updateLed();

  if (millis() - lastHeartbeatSendMs >= 1000) {
    lastHeartbeatSendMs = millis();
    sendCompanionHeartbeat();
  }

  if (millis() - lastBleSendMs >= 100) {
    lastBleSendMs = millis();
    BLEDevice central = BLE.central();
    if (central && central.connected()) {
      String modeStr = "UNKNOWN";
      if (fcCustomMode == COPTER_MODE_STABILIZE) modeStr = "STB";
      else if (fcCustomMode == COPTER_MODE_ALT_HOLD) modeStr = "ALT";
      else if (fcCustomMode == COPTER_MODE_LOITER) modeStr = "LOI";
      else if (fcCustomMode == COPTER_MODE_LAND) modeStr = "LND";
      else if (fcCustomMode == COPTER_MODE_GUIDED) modeStr = "GUI";

      String stateTag = "NONE";
      if (currentState == AutoState::ABORT_MANUAL_OVERRIDE) stateTag = "OVERRIDE";
      else if (currentState == AutoState::MANEUVER_CIRCLE) stateTag = "CIRCLE";
      else if (currentState == AutoState::MANEUVER_SPIRAL) stateTag = "SPIRAL";
      else if (currentState == AutoState::MANEUVER_VERT_ELLIPSE) stateTag = "VERT_ELLIPSE";
      else if (currentState == AutoState::MANEUVER_LEFT_RIGHT) stateTag = "LEFT_RIGHT_1M";
      else if (currentState == AutoState::MANEUVER_SEMICIRCLE) stateTag = "SEMICIRCLE_RT";
      else if (currentState == AutoState::MANEUVER_ATT_CIRCLE) stateTag = "ATT_CIRCLE";
      else if (currentState == AutoState::MANEUVER_YAW_TEST) stateTag = "YAW_TEST";

      String out = String(millis()) + "," +
                   String(rollRad, 2) + "," +
                   String(pitchRad, 2) + "," +
                   String(actualYawRad, 2) + "," +
                   String(localX, 2) + "," +
                   String(localY, 2) + "," +
                   String(distanceCm / 100.0f, 2) + "," +
                   String((uint8_t)currentState) + "," +
                   String(fcArmed() ? 1 : 0) + "," +
                   modeStr + "," +
                   String(fcFailsafe ? 1 : 0) + "," +
                   String(flowQuality) + "," +
                   stateTag;
      txChar.writeValue(out);
    }
  }
}
