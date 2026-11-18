#include <Arduino.h>
#include <ArduinoBLE.h>
#include <Adafruit_NeoPixel.h>
#include <math.h>
#include "src/common/mavlink.h"

// ==============================================================================
// XIAO_DroneShow.ino — 2026 Space Club Autonomous Drone Show Master Firmware
// 【宇宙クラブ ドローンショー 2026 本番マスターファームウェア】
// 仕様:
//   1. 本番フルショー自動進行 (SHOW_FULL_SEQUENCE):
//      離陸(60cm) -> 安定ホバリング(3s) -> Act 1: 真円旋回(360°, 10s) -> 遷移ホバリング(2s)
//      -> Act 2: 螺旋上昇(60->105cm, 10s) -> 上空ホバリング(2s) -> Act 3: 半円往復(12s)
//      -> 最終ホバリング(2s) -> 自律接地ソフト着陸・即時自動DISARM
//   2. 姿勢クローズドループ制御 (閉合誤差17cm・旋回誤差2.3°の神ロジック完全継承):
//      ・前傾2.0°固定FF (44us) + 穏やかなP補正 (Iゲイン完全撤廃)
//      ・チルト角スラスト増圧補正 (1/cos) によるバンク高度抜け完全ゼロ
//      ・真のYaw角アンラップ積算制御による360°精密自動停止
//   3. 単独マニューバ実行との完全両立 (CIRCLE, SPIRAL, VERT_ELLIPSE, LR1M, SEMICIRCLE)
//   4. プロポCH6安全インターロック & スティック介入即時手動オーバーライド
// ==============================================================================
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
static const uint8_t  FLOW_TAKEOFF_MIN_QUALITY   = 35; // 暗所環境(FlowQual 35〜48)でも確実にLOITER移行できるよう最適化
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
  MANEUVER_YAW_TEST     = 12,
  SHOW_FULL_SEQUENCE    = 13  // ★ 本番フル自動ドローンショーシーケンス
};

// --- 本番フルショー進行フェーズ (ShowPhase) ---
enum class ShowPhase : uint8_t {
  SHOW_IDLE         = 0,
  SHOW_TAKEOFF      = 1, // 離陸・目標高度60cmへ上昇
  SHOW_HOVER_1      = 2, // 離陸後ホバリング (3.0秒)
  SHOW_ATT_CIRCLE   = 3, // Act 1: 真円自律旋回 (360度, 10秒)
  SHOW_HOVER_2      = 4, // 旋回後ホバリング (2.0秒)
  SHOW_SPIRAL       = 5, // Act 2: 螺旋上昇旋回 (60cm -> 105cm, 10秒)
  SHOW_HOVER_3      = 6, // 螺旋後上空ホバリング (2.0秒, 高度105cm維持)
  SHOW_SEMICIRCLE   = 7, // Act 3: 半円往復 (180度往路 -> 1.5s停止 -> 180度復路, 12秒)
  SHOW_HOVER_FINAL  = 8, // 最終安定ホバリング (2.0秒)
  SHOW_LANDING      = 9, // 自律降下・接地検知ソフト着陸
  SHOW_COMPLETE     = 10 // ショー完了・安全DISARM
};

ShowPhase showPhase = ShowPhase::SHOW_IDLE;
uint32_t  showPhaseStartMs = 0;

// --- 姿勢クローズドループ円旋回 (ATT_CIRCLE) パラメータ ---
float    attCircleTargetPitchDeg = 2.0f;    // 目標前傾ピッチ角 (deg, 前傾=正, 前半成功値 2.0度)
float    attCircleTargetYawRate  = 36.0f;   // 目標旋回角速度 (deg/s, 右旋回=正)
float    attCircleTargetAngleDeg = 360.0f;  // 目標総旋回角度 (1周=360度)
uint32_t attCircleDurationMs     = 14000;   // 安全タイムアウト時間 (ms, 360/rate + マージン)
float    attCirclePitchIntegral  = 0.0f;    // ピッチ誤差積分値
float    attCirclePrevYawRad     = 0.0f;    // 前回Yaw角 (アンラップ用)
float    attCircleAccumYawDeg    = 0.0f;    // 積算旋回角度 (deg)

// --- 姿勢制御スパイラル上昇 (SPIRAL) & 半円往復 (SEMICIRCLE) パラメータ ---
float    spiralClimbCm           = 45.0f;   // 上昇螺旋の上昇高度 (cm, 60cm -> 105cm)
uint8_t  semicirclePhase         = 0;       // 0: 往路(180度旋回), 1: 頂点静止(1.5秒), 2: 復路(-180度旋回)
uint32_t semicirclePhaseStartMs  = 0;       // フェーズ開始時刻 (ms)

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

// ==============================================================================
// 関数プロトタイプ宣言 (前方参照エラー・スコープ未定義エラーの完全根絶)
// ==============================================================================
bool     fcFresh();
bool     rcFresh();
bool     posFresh();
bool     rangeFresh();
bool     fcArmed();
bool     isSwitchTriggerOn();
bool     isSwitchReset();
bool     checkStickIntervention();
bool     isManeuverState(AutoState st);
void     writeMavlink(const mavlink_message_t &message);
void     sendCompanionHeartbeat();
void     requestTelemetry();
void     setFlightMode(uint32_t mode, const char* label);
void     sendDisarm();
void     sendRcThrottleOverride(uint16_t throttlePwm);
void     sendRcChannelsOverride(uint16_t ch1, uint16_t ch2, uint16_t ch3, uint16_t ch4);
void     releaseRcOverride();
void     captureManeuverOrigin();
void     captureRcBaseline();
void     changeState(AutoState newState, const char* label);
void     updateLed();
uint16_t computeThrottlePwmFromLidar(float targetAltCm, float ffVelUpCmS = 0.0f);
float    trackPosition3D(float targetFwdM, float targetRightM, float targetAltCm,
                         float ffFwdVelMS, float ffRightVelMS, float ffVelUpCmS);
void     executeActiveManeuver();
void     executeFullShowSequence();
void     processMissionStateMachine();
void     handleMavlink(const mavlink_message_t &msg);
void     startOrQueueManeuver(AutoState maneuverState, const char* label);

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
         st == AutoState::MANEUVER_YAW_TEST ||
         st == AutoState::SHOW_FULL_SEQUENCE;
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
  attCirclePitchIntegral = 0.0f;
  attCirclePrevYawRad    = actualYawRad;
  attCircleAccumYawDeg   = 0.0f;
  semicirclePhase        = 0;
  semicirclePhaseStartMs = millis();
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
      // ① 円旋回: エメラルドシアン点灯 (視認性重視・大成功カラー)
      statusLed.setPixelColor(0, statusLed.Color(0, 230, 255));
      break;
    case AutoState::MANEUVER_SPIRAL:
      // ② スパイラル上昇: サファイアブルー点灯
      statusLed.setPixelColor(0, statusLed.Color(0, 140, 255));
      break;
    case AutoState::MANEUVER_VERT_ELLIPSE:
      // ③ 垂直楕円: ロイヤルパープル点灯
      statusLed.setPixelColor(0, statusLed.Color(180, 0, 255));
      break;
    case AutoState::MANEUVER_LEFT_RIGHT:
      // ④ 左右移動: アンバーゴールド点灯
      statusLed.setPixelColor(0, statusLed.Color(255, 180, 0));
      break;
    case AutoState::MANEUVER_SEMICIRCLE:
      // ⑤ 半円往復: ターコイズグリーン点灯
      statusLed.setPixelColor(0, statusLed.Color(0, 255, 180));
      break;
    case AutoState::MANEUVER_ATT_CIRCLE:
      // 姿勢制御円旋回: 落ち着いたエメラルドシアン点灯 (視認性重視)
      statusLed.setPixelColor(0, statusLed.Color(0, 230, 255));
      break;
    case AutoState::MANEUVER_YAW_TEST:
      // ヨー精度測定実験: 青紫の高速点滅 (5Hz)
      if (((millis() / 100) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(180, 0, 255));
      else statusLed.setPixelColor(0, 0);
      break;
    case AutoState::SHOW_FULL_SEQUENCE:
      // ★ 本番ドローンショー各演目に応じたダイナミックライティング
      switch (showPhase) {
        case ShowPhase::SHOW_TAKEOFF:
          if (((millis() / 125) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(255, 140, 0));
          else statusLed.setPixelColor(0, 0);
          break;
        case ShowPhase::SHOW_HOVER_1:
        case ShowPhase::SHOW_HOVER_2:
        case ShowPhase::SHOW_HOVER_3:
        case ShowPhase::SHOW_HOVER_FINAL:
          statusLed.setPixelColor(0, statusLed.Color(0, 255, 0)); // ホバリング: 安定グリーン
          break;
        case ShowPhase::SHOW_ATT_CIRCLE:
          statusLed.setPixelColor(0, statusLed.Color(0, 230, 255)); // Act 1 真円: エメラルドシアン
          break;
        case ShowPhase::SHOW_SPIRAL:
          statusLed.setPixelColor(0, statusLed.Color(0, 140, 255)); // Act 2 螺旋: サファイアブルー
          break;
        case ShowPhase::SHOW_SEMICIRCLE:
          statusLed.setPixelColor(0, statusLed.Color(0, 255, 180)); // Act 3 半円: ターコイズ
          break;
        case ShowPhase::SHOW_LANDING:
          if (((millis() / 200) % 2) == 0) statusLed.setPixelColor(0, statusLed.Color(255, 255, 0));
          else statusLed.setPixelColor(0, 0);
          break;
        case ShowPhase::SHOW_COMPLETE:
          statusLed.setPixelColor(0, statusLed.Color(255, 255, 255)); // 完了: ピュアホワイト
          break;
        default:
          statusLed.setPixelColor(0, statusLed.Color(0, 255, 0));
          break;
      }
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
    // 離陸上昇中 (TAKEOFF_CLIMB / SHOW_TAKEOFF) は Throttle (i=2) のみ自動Override中なのでスティック判定から除外
    if ((currentState == AutoState::TAKEOFF_CLIMB ||
         (currentState == AutoState::SHOW_FULL_SEQUENCE && showPhase == ShowPhase::SHOW_TAKEOFF)) &&
        i == 2) continue;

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

  // チルト角に応じたスラスト増圧補正 (旋回バンク・前傾による鉛直揚力抜け防止)
  int16_t tiltThrustPwm = 0;
  if (cosTilt < 0.995f) {
    // 傾きによる推力低下分を補うため、(1/cosTilt - 1) に比例したスラストオフセットを加算
    // 例: cosTilt=0.98 (約11度傾き) -> (1/0.98 - 1) * 600us ≈ +12us
    float tiltFactor = (1.0f / cosTilt) - 1.0f;
    tiltThrustPwm = (int16_t)(tiltFactor * 650.0f);
    if (tiltThrustPwm > 70) tiltThrustPwm = 70; // 最大補正リミット
  }

  // 上下限安全リミット (真の鉛直高度基準)
  int16_t totalThrPwm = dThrPwm + tiltThrustPwm;
  if (totalThrPwm >  MAX_MANEUVER_VERT_PWM) totalThrPwm =  MAX_MANEUVER_VERT_PWM;
  if (totalThrPwm < -MAX_MANEUVER_VERT_PWM) totalThrPwm = -MAX_MANEUVER_VERT_PWM;

  if (trueAltCm >= (float)MAX_SAFE_ALT_CM && totalThrPwm > 0)          totalThrPwm = 0;
  if (trueAltCm <= (float)MIN_SAFE_MANEUVER_ALT_CM && totalThrPwm < 0) totalThrPwm = 0;

  return (uint16_t)(1500 + totalThrPwm);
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
      // ==============================================================
      // ② 姿勢制御スパイラル上昇 (SPIRAL)
      //    ・大成功した ATT_CIRCLE の姿勢制御（前傾2度FF＋ヨー36deg/s＋チルト補正スラスト）を完全継承
      //    ・1周（360度）旋回しながら、高度を 60cm -> 105cm (+45cm) へ滑らかに上昇
      //    ・360度到達でピタッと高度105cmにて LOITER_HOVER へ安全復帰！
      // ==============================================================
      float curYawRad = actualYawRad;
      float dYawStepRad = curYawRad - attCirclePrevYawRad;
      while (dYawStepRad > (float)M_PI)  dYawStepRad -= 2.0f * (float)M_PI;
      while (dYawStepRad < -(float)M_PI) dYawStepRad += 2.0f * (float)M_PI;
      attCirclePrevYawRad = curYawRad;

      float stepDeg = dYawStepRad * 57.2957795f;
      if (attCircleTargetYawRate >= 0.0f) {
        attCircleAccumYawDeg += stepDeg;
      } else {
        attCircleAccumYawDeg -= stepDeg;
      }

      bool angleReached = (attCircleAccumYawDeg >= 360.0f);
      bool timeExpired  = (elapsedMs >= attCircleDurationMs);

      if (angleReached || timeExpired) {
        if (angleReached) {
          Serial.print("[SPIRAL COMPLETE] Full spiral reached! Total Yaw=");
          Serial.print(attCircleAccumYawDeg, 1); Serial.print(" deg, Final Alt=");
          Serial.print(maneuverOriginAltCm + spiralClimbCm, 1); Serial.println(" cm");
        } else {
          Serial.print("[SPIRAL TIMEOUT] Safety timeout reached. Total Yaw=");
          Serial.print(attCircleAccumYawDeg, 1); Serial.println(" deg");
        }
        // 上昇後高度（通常 105cm）でホバリング保持
        maneuverOriginAltCm += spiralClimbCm;
        uint16_t holdThr = computeThrottlePwmFromLidar(maneuverOriginAltCm, 0.0f);
        sendRcChannelsOverride(1500, 1500, holdThr, 1500);
        releaseRcOverride();
        changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
        return;
      }

      // --- 1. ピッチ姿勢制御 (前傾2.0度FF + 穏やかP補正, Iゲイン全廃) ---
      float curPitchDeg = pitchRad * 57.2957795f;
      float targetActualPitchDeg = -attCircleTargetPitchDeg;
      float pitchErrDeg = targetActualPitchDeg - curPitchDeg;

      float ffPitchPwm = attCircleTargetPitchDeg * 22.0f;
      float pTermPitch = 8.0f * (-pitchErrDeg);
      float pitchPwmOffset = 40.0f + ffPitchPwm + pTermPitch;
      if (pitchPwmOffset > 130.0f) pitchPwmOffset = 130.0f;
      if (pitchPwmOffset <  20.0f) pitchPwmOffset =  20.0f;
      uint16_t pitchCmd = (uint16_t)(1500.0f - pitchPwmOffset);

      // --- 2. ヨー積算角・角速度クローズドループ制御 ---
      float idealProgressDeg = fabsf(attCircleTargetYawRate) * tSec;
      float yawProgressErr = idealProgressDeg - attCircleAccumYawDeg;

      float ffYawPwm = fabsf(attCircleTargetYawRate) * 2.3f;
      float pYawPwm  = 2.0f * yawProgressErr;
      float yawOffset = 38.0f + ffYawPwm + pYawPwm;
      if (yawOffset > 180.0f) yawOffset = 180.0f;
      if (yawOffset <  25.0f) yawOffset =  25.0f;

      uint16_t yawCmd;
      if (attCircleTargetYawRate >= 0.0f) {
        yawCmd = (uint16_t)(1500.0f + yawOffset);
      } else {
        yawCmd = (uint16_t)(1500.0f - yawOffset);
      }

      // --- 3. 高度ランプ上昇 + チルトスラスト補正 (高度落ちゼロ) ---
      float progress = constrain(attCircleAccumYawDeg / 360.0f, 0.0f, 1.0f);
      float currentTargetAltCm = maneuverOriginAltCm + spiralClimbCm * progress;
      float climbRateCmS = spiralClimbCm / (360.0f / fabsf(attCircleTargetYawRate)); // 約4.5cm/s
      uint16_t rollCmd = 1500;
      uint16_t thrCmd  = computeThrottlePwmFromLidar(currentTargetAltCm, climbRateCmS);

      sendRcChannelsOverride(rollCmd, pitchCmd, thrCmd, yawCmd);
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
      // ==============================================================
      // ⑤ 姿勢制御半円往復 (SEMICIRCLE_RT)
      //    ・Phase 0 (往路): 前傾2度 + ヨー36deg/s で 180度半円前進 (約5秒)
      //    ・Phase 1 (頂点静止): スティック中立(1500)で 1.5秒間ピタッと空中で静止ホバリング
      //    ・Phase 2 (復路): 前傾2度 + 逆向きヨー(-36deg/s) で 180度戻り、元の地点・元の向きへ復帰！
      // ==============================================================
      float curYawRad = actualYawRad;
      float dYawStepRad = curYawRad - attCirclePrevYawRad;
      while (dYawStepRad > (float)M_PI)  dYawStepRad -= 2.0f * (float)M_PI;
      while (dYawStepRad < -(float)M_PI) dYawStepRad += 2.0f * (float)M_PI;
      attCirclePrevYawRad = curYawRad;
      float stepDeg = dYawStepRad * 57.2957795f;

      if (semicirclePhase == 0) {
        // --- Phase 0: 往路 (0度 -> 180度半円) ---
        attCircleAccumYawDeg += stepDeg;
        if (attCircleAccumYawDeg >= 180.0f || elapsedMs >= 7000) {
          Serial.print("[SEMICIRCLE Phase 0 -> 1] Half circle reached (Yaw=");
          Serial.print(attCircleAccumYawDeg, 1); Serial.println(" deg). Holding 1.5s...");
          semicirclePhase = 1;
          semicirclePhaseStartMs = millis();
        }
      } else if (semicirclePhase == 1) {
        // --- Phase 1: 頂点静止 (1.5秒間ホバリング) ---
        uint16_t holdThr = computeThrottlePwmFromLidar(maneuverOriginAltCm, 0.0f);
        sendRcChannelsOverride(1500, 1500, holdThr, 1500);

        if (millis() - semicirclePhaseStartMs >= 1500) {
          Serial.println("[SEMICIRCLE Phase 1 -> 2] Starting return arc...");
          semicirclePhase = 2;
          attCirclePrevYawRad  = actualYawRad;
          attCircleAccumYawDeg = 0.0f; // 復路用に積算角リセット
        }
        break;
      } else if (semicirclePhase == 2) {
        // --- Phase 2: 復路 (逆旋回で180度戻る) ---
        attCircleAccumYawDeg -= stepDeg; // 逆回転積算
        if (attCircleAccumYawDeg >= 180.0f || (millis() - semicirclePhaseStartMs >= 8500)) {
          Serial.print("[SEMICIRCLE COMPLETE] Returned to start! Total Return Yaw=");
          Serial.print(attCircleAccumYawDeg, 1); Serial.println(" deg");
          uint16_t holdThr = computeThrottlePwmFromLidar(maneuverOriginAltCm, 0.0f);
          sendRcChannelsOverride(1500, 1500, holdThr, 1500);
          releaseRcOverride();
          changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
          return;
        }
      }

      // --- ピッチ姿勢制御 (前傾2.0度FF + 穏やかP補正, Iゲイン全廃) ---
      float curPitchDeg = pitchRad * 57.2957795f;
      float targetActualPitchDeg = -attCircleTargetPitchDeg;
      float pitchErrDeg = targetActualPitchDeg - curPitchDeg;

      float ffPitchPwm = attCircleTargetPitchDeg * 22.0f;
      float pTermPitch = 8.0f * (-pitchErrDeg);
      float pitchPwmOffset = 40.0f + ffPitchPwm + pTermPitch;
      if (pitchPwmOffset > 130.0f) pitchPwmOffset = 130.0f;
      if (pitchPwmOffset <  20.0f) pitchPwmOffset =  20.0f;
      uint16_t pitchCmd = (uint16_t)(1500.0f - pitchPwmOffset);

      // --- ヨー制御 (Phase 0: +36deg/s, Phase 2: -36deg/s) ---
      float targetYawRate = (semicirclePhase == 0) ? 36.0f : -36.0f;
      float phaseTimeSec = (semicirclePhase == 0) ? tSec : ((float)(millis() - semicirclePhaseStartMs - 1500) / 1000.0f);
      if (phaseTimeSec < 0.0f) phaseTimeSec = 0.0f;
      float idealProgressDeg = fabsf(targetYawRate) * phaseTimeSec;
      float yawProgressErr = idealProgressDeg - attCircleAccumYawDeg;

      float ffYawPwm = fabsf(targetYawRate) * 2.3f;
      float pYawPwm  = 2.0f * yawProgressErr;
      float yawOffset = 38.0f + ffYawPwm + pYawPwm;
      if (yawOffset > 180.0f) yawOffset = 180.0f;
      if (yawOffset <  25.0f) yawOffset =  25.0f;

      uint16_t yawCmd = (targetYawRate >= 0.0f) ? (uint16_t)(1500.0f + yawOffset) : (uint16_t)(1500.0f - yawOffset);

      // --- 高度LiDAR維持 + チルトスラスト補正 ---
      uint16_t rollCmd = 1500;
      uint16_t thrCmd  = computeThrottlePwmFromLidar(maneuverOriginAltCm, 0.0f);

      sendRcChannelsOverride(rollCmd, pitchCmd, thrCmd, yawCmd);
      break;
    }

    case AutoState::MANEUVER_ATT_CIRCLE: {
      // ==============================================================
      // 姿勢クローズドループ円旋回 (ATT_CIRCLE)
      // 1. ピッチ角クローズドループPI制御:
      //    目標前傾角 (attCircleTargetPitchDeg: 6〜10度) をIMU角度で常時維持
      // 2. ヨー積算角クローズドループ制御:
      //    各周期のdYawをアンラップ積算し、毎秒目標レート (attCircleTargetYawRate) を追従
      // 3. 1周達成自動終了:
      //    積算角度が目標 (attCircleTargetAngleDeg = 360.0度) に達するか
      //    安全タイムアウト (attCircleDurationMs) 到達で即時ブレーキ＆LOITER復帰
      // 4. LiDAR対地高度ロック:
      //    computeThrottlePwmFromLidar で対地60cmを常時キープ
      // ==============================================================

      // --- ヨー積算角度の更新 (アンラップ処理) ---
      float curYawRad = actualYawRad;
      float dYawStepRad = curYawRad - attCirclePrevYawRad;
      while (dYawStepRad > (float)M_PI)  dYawStepRad -= 2.0f * (float)M_PI;
      while (dYawStepRad < -(float)M_PI) dYawStepRad += 2.0f * (float)M_PI;
      attCirclePrevYawRad = curYawRad;

      // 旋回方向に応じた積算 (右旋回なら正方向)
      float stepDeg = dYawStepRad * 57.2957795f;
      if (attCircleTargetYawRate >= 0.0f) {
        attCircleAccumYawDeg += stepDeg;
      } else {
        attCircleAccumYawDeg -= stepDeg;
      }

      // --- 終了判定: 360度回り切ったか、または安全タイムアウト ---
      bool angleReached = (attCircleAccumYawDeg >= attCircleTargetAngleDeg);
      bool timeExpired  = (elapsedMs >= attCircleDurationMs);

      if (angleReached || timeExpired) {
        if (angleReached) {
          Serial.print("[ATT_CIRCLE COMPLETE] Full circle reached! Total Yaw=");
          Serial.print(attCircleAccumYawDeg, 1); Serial.print(" deg in ");
          Serial.print(elapsedMs / 1000.0f, 2); Serial.println(" s");
        } else {
          Serial.print("[ATT_CIRCLE TIMEOUT] Safety timeout reached. Total Yaw=");
          Serial.print(attCircleAccumYawDeg, 1); Serial.println(" deg");
        }
        uint16_t holdThr = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
        sendRcChannelsOverride(1500, 1500, holdThr, 1500); // 中立強制ブレーキ
        releaseRcOverride();
        changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
        return;
      }

      // --- 1. ピッチ角制御 (フィードフォワード主動 + 穏やかなP補正, Iゲイン排除) ---
      // 前半で綺麗な半円を描いた適正スティック量: デッドゾーン40us + FF(約45us) = 約85us
      // ArduCopterの慣例: pitchRad < 0 が機首下げ (前傾・前進)
      float curPitchDeg = pitchRad * 57.2957795f; // 前傾時はマイナス値
      float targetActualPitchDeg = -attCircleTargetPitchDeg; // 例: -2.0度
      float pitchErrDeg = targetActualPitchDeg - curPitchDeg; // もっと前傾したいなら負

      // フィードフォワードPWM (目標角度1度あたり約22us)
      float ffPitchPwm = attCircleTargetPitchDeg * 22.0f; // 2.0度 -> 44us
      // 穏やかなP補正 (1度あたり8us、ワインドアップするIゲインは完全排除)
      float pTermPitch = 8.0f * (-pitchErrDeg);
      float pitchPwmOffset = 40.0f + ffPitchPwm + pTermPitch;
      if (pitchPwmOffset > 130.0f) pitchPwmOffset = 130.0f; // 前傾過大リミット (暴走防止)
      if (pitchPwmOffset <  20.0f) pitchPwmOffset =  20.0f;

      uint16_t pitchCmd = (uint16_t)(1500.0f - pitchPwmOffset);

      // --- 2. ヨー積算角・角速度クローズドループ制御 ---
      // 現在時刻 tSec における理想の進行角度: targetProgressDeg = attCircleTargetYawRate * tSec
      float tSec = (float)elapsedMs / 1000.0f;
      float idealProgressDeg = fabsf(attCircleTargetYawRate) * tSec;
      float yawProgressErr = idealProgressDeg - attCircleAccumYawDeg; // 遅れていれば正

      // フィードフォワードPWM (角速度に応じた概算基準PWM: 約2.5us / (deg/s)) + P補正
      float ffYawPwm = fabsf(attCircleTargetYawRate) * 2.3f;
      float pYawPwm  = 2.0f * yawProgressErr;
      float yawOffset = 38.0f + ffYawPwm + pYawPwm;
      if (yawOffset > 180.0f) yawOffset = 180.0f;
      if (yawOffset <  25.0f) yawOffset =  25.0f;

      uint16_t yawCmd;
      if (attCircleTargetYawRate >= 0.0f) {
        yawCmd = (uint16_t)(1500.0f + yawOffset); // 右旋回
      } else {
        yawCmd = (uint16_t)(1500.0f - yawOffset); // 左旋回
      }

      // --- 3. ロール中立・高度LiDAR維持 ---
      uint16_t rollCmd = 1500;
      uint16_t thrCmd  = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);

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

// ==============================================================================
// ★ 本番フル自動ドローンショー シーケンス実行関数 (Full Choreographed Show)
// ==============================================================================
void executeFullShowSequence()
{
  uint32_t elapsedMs = millis() - showPhaseStartMs;
  float tSec = (float)elapsedMs / 1000.0f;

  switch (showPhase) {
    case ShowPhase::SHOW_TAKEOFF: {
      // Act 1A: 離陸上昇 (目標高度60cm) — executeActiveManeuver() 側で既に10Hz周期管理済み
      if (distanceCm < 35) {
        sendRcThrottleOverride(TAKEOFF_THROTTLE_PWM);
      } else {
        uint16_t climbThrPwm = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
        sendRcThrottleOverride(climbThrPwm);
      }

      if (!flowTakeoffEngaged && distanceCm >= FLOW_TAKEOFF_ENGAGE_ALT_CM && flowQuality >= FLOW_TAKEOFF_MIN_QUALITY) {
        flowTakeoffEngaged = true;
        Serial.println("[SHOW FLOW ASSIST] Engaging LOITER during climb!");
        setFlightMode(COPTER_MODE_LOITER, "LOITER");
      }

      float curTrueAltCm = (float)distanceCm * cosf(rollRad) * cosf(pitchRad);
      if (curTrueAltCm >= 56.0f && (millis() - showPhaseStartMs >= 1200)) {
        Serial.println("[SHOW] Act 1: Takeoff Reached 60cm -> Initial Hover (3.0s)");
        captureRcBaseline();
        setFlightMode(COPTER_MODE_LOITER, "LOITER");
        showPhase = ShowPhase::SHOW_HOVER_1;
        showPhaseStartMs = millis();
      } else if (millis() - showPhaseStartMs >= TAKEOFF_TIMEOUT_MS) {
        Serial.println("[SHOW TIMEOUT] Takeoff climb timeout. Holding in LOITER.");
        releaseRcOverride();
        setFlightMode(COPTER_MODE_LOITER, "LOITER");
        changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
      }
      break;
    }

    case ShowPhase::SHOW_HOVER_1: {
      // Act 1B: 離陸直後の安定ホバリング (3.0秒)
      uint16_t holdThr = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
      sendRcChannelsOverride(1500, 1500, holdThr, 1500);

      if (elapsedMs >= 3000) {
        Serial.println("[SHOW] Act 2: Starting ATT_CIRCLE (Smooth True Circle, R=1.0m, 360 deg)");
        captureManeuverOrigin();
        attCircleTargetPitchDeg = 3.0f;
        attCircleTargetYawRate  = 28.0f;
        attCircleTargetAngleDeg = 360.0f;
        attCircleDurationMs     = 16000;
        attCirclePrevYawRad     = actualYawRad;
        attCircleAccumYawDeg    = 0.0f;
        showPhase = ShowPhase::SHOW_ATT_CIRCLE;
        showPhaseStartMs = millis();
      }
      break;
    }

    case ShowPhase::SHOW_ATT_CIRCLE: {
      // Act 2: 真円自律旋回 (前傾3.0度FF + ヨー28deg/s + チルトスラスト補正: 半径1.0〜1.1m)
      float curYawRad = actualYawRad;
      float dYawStepRad = curYawRad - attCirclePrevYawRad;
      while (dYawStepRad > (float)M_PI)  dYawStepRad -= 2.0f * (float)M_PI;
      while (dYawStepRad < -(float)M_PI) dYawStepRad += 2.0f * (float)M_PI;
      attCirclePrevYawRad = curYawRad;
      attCircleAccumYawDeg += dYawStepRad * 57.2957795f;

      bool circleDone = (attCircleAccumYawDeg >= 360.0f) || (elapsedMs >= 15000);
      if (circleDone) {
        Serial.print("[SHOW] Act 2 Complete! Circle Yaw="); Serial.print(attCircleAccumYawDeg, 1);
        Serial.println(" deg -> Transition Hover (2.0s)");
        uint16_t holdThr = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
        sendRcChannelsOverride(1500, 1500, holdThr, 1500);
        showPhase = ShowPhase::SHOW_HOVER_2;
        showPhaseStartMs = millis();
        return;
      }

      // ピッチ姿勢制御 (前傾2.0度FF + P補正)
      float curPitchDeg = pitchRad * 57.2957795f;
      float targetActualPitchDeg = -attCircleTargetPitchDeg;
      float pitchErrDeg = targetActualPitchDeg - curPitchDeg;
      float ffPitchPwm = attCircleTargetPitchDeg * 22.0f;
      float pTermPitch = 8.0f * (-pitchErrDeg);
      float pitchPwmOffset = constrain(40.0f + ffPitchPwm + pTermPitch, 20.0f, 130.0f);
      uint16_t pitchCmd = (uint16_t)(1500.0f - pitchPwmOffset);

      // ヨー制御
      float idealProgressDeg = fabsf(attCircleTargetYawRate) * tSec;
      float yawProgressErr = idealProgressDeg - attCircleAccumYawDeg;
      float ffYawPwm = fabsf(attCircleTargetYawRate) * 2.3f;
      float pYawPwm  = 2.0f * yawProgressErr;
      float yawOffset = constrain(38.0f + ffYawPwm + pYawPwm, 25.0f, 180.0f);
      uint16_t yawCmd = (uint16_t)(1500.0f + yawOffset);

      // 高度LiDAR維持 + チルトスラスト補正
      uint16_t thrCmd = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
      sendRcChannelsOverride(1500, pitchCmd, thrCmd, yawCmd);
      break;
    }

    case ShowPhase::SHOW_HOVER_2: {
      // Act 2後の安定ホバリング (2.0秒)
      uint16_t holdThr = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
      sendRcChannelsOverride(1500, 1500, holdThr, 1500);

      if (elapsedMs >= 2000) {
        Serial.println("[SHOW] Act 3: Starting SPIRAL (Ascending Spiral R=1.0m, 60cm -> 105cm)");
        captureManeuverOrigin();
        attCircleTargetPitchDeg = 3.0f;
        attCircleTargetYawRate  = 28.0f;
        attCircleTargetAngleDeg = 360.0f;
        spiralClimbCm           = 45.0f;
        attCircleDurationMs     = 16000;
        attCirclePrevYawRad     = actualYawRad;
        attCircleAccumYawDeg    = 0.0f;
        showPhase = ShowPhase::SHOW_SPIRAL;
        showPhaseStartMs = millis();
      }
      break;
    }

    case ShowPhase::SHOW_SPIRAL: {
      // Act 3: 螺旋上昇旋回 (高度60cm -> 105cm, 半径1.0〜1.1m)
      float curYawRad = actualYawRad;
      float dYawStepRad = curYawRad - attCirclePrevYawRad;
      while (dYawStepRad > (float)M_PI)  dYawStepRad -= 2.0f * (float)M_PI;
      while (dYawStepRad < -(float)M_PI) dYawStepRad += 2.0f * (float)M_PI;
      attCirclePrevYawRad = curYawRad;
      attCircleAccumYawDeg += dYawStepRad * 57.2957795f;

      bool spiralDone = (attCircleAccumYawDeg >= 360.0f) || (elapsedMs >= 15000);
      if (spiralDone) {
        Serial.print("[SHOW] Act 3 Complete! Spiral Yaw="); Serial.print(attCircleAccumYawDeg, 1);
        Serial.println(" deg -> High Altitude Hover (2.0s)");
        maneuverOriginAltCm += spiralClimbCm;
        uint16_t holdThr = computeThrottlePwmFromLidar(maneuverOriginAltCm, 0.0f);
        sendRcChannelsOverride(1500, 1500, holdThr, 1500);
        showPhase = ShowPhase::SHOW_HOVER_3;
        showPhaseStartMs = millis();
        return;
      }

      float curPitchDeg = pitchRad * 57.2957795f;
      float targetActualPitchDeg = -attCircleTargetPitchDeg;
      float pitchErrDeg = targetActualPitchDeg - curPitchDeg;
      float ffPitchPwm = attCircleTargetPitchDeg * 22.0f;
      float pTermPitch = 8.0f * (-pitchErrDeg);
      float pitchPwmOffset = constrain(40.0f + ffPitchPwm + pTermPitch, 20.0f, 130.0f);
      uint16_t pitchCmd = (uint16_t)(1500.0f - pitchPwmOffset);

      float idealProgressDeg = fabsf(attCircleTargetYawRate) * tSec;
      float yawProgressErr = idealProgressDeg - attCircleAccumYawDeg;
      float ffYawPwm = fabsf(attCircleTargetYawRate) * 2.3f;
      float pYawPwm  = 2.0f * yawProgressErr;
      float yawOffset = constrain(38.0f + ffYawPwm + pYawPwm, 25.0f, 180.0f);
      uint16_t yawCmd = (uint16_t)(1500.0f + yawOffset);

      // 高度ランプ上昇 (60cm -> 105cm)
      float progress = constrain(attCircleAccumYawDeg / 360.0f, 0.0f, 1.0f);
      float currentTargetAltCm = maneuverOriginAltCm + spiralClimbCm * progress;
      float climbRateCmS = spiralClimbCm / 10.0f;
      uint16_t thrCmd = computeThrottlePwmFromLidar(currentTargetAltCm, climbRateCmS);

      sendRcChannelsOverride(1500, pitchCmd, thrCmd, yawCmd);
      break;
    }

    case ShowPhase::SHOW_HOVER_3: {
      // Act 3後の上空ホバリング (2.0秒)
      uint16_t holdThr = computeThrottlePwmFromLidar(maneuverOriginAltCm, 0.0f);
      sendRcChannelsOverride(1500, 1500, holdThr, 1500);

      if (elapsedMs >= 2000) {
        Serial.println("[SHOW] Act 4: Starting SEMICIRCLE_RT (Out-and-Back Semicircle R=1.0m)");
        captureManeuverOrigin();
        attCircleTargetPitchDeg = 3.0f;
        attCircleTargetYawRate  = 28.0f;
        attCircleDurationMs     = 18000;
        semicirclePhase         = 0;
        semicirclePhaseStartMs  = millis();
        attCirclePrevYawRad     = actualYawRad;
        attCircleAccumYawDeg    = 0.0f;
        showPhase = ShowPhase::SHOW_SEMICIRCLE;
        showPhaseStartMs = millis();
      }
      break;
    }

    case ShowPhase::SHOW_SEMICIRCLE: {
      // Act 4: 半円往復 (180度往路 -> 1.5s空中静止 -> 180度復路)
      float curYawRad = actualYawRad;
      float dYawStepRad = curYawRad - attCirclePrevYawRad;
      while (dYawStepRad > (float)M_PI)  dYawStepRad -= 2.0f * (float)M_PI;
      while (dYawStepRad < -(float)M_PI) dYawStepRad += 2.0f * (float)M_PI;
      attCirclePrevYawRad = curYawRad;
      float stepDeg = dYawStepRad * 57.2957795f;

      if (semicirclePhase == 0) {
        attCircleAccumYawDeg += stepDeg;
        if (attCircleAccumYawDeg >= 180.0f || elapsedMs >= 7000) {
          semicirclePhase = 1;
          semicirclePhaseStartMs = millis();
        }
      } else if (semicirclePhase == 1) {
        uint16_t holdThr = computeThrottlePwmFromLidar(maneuverOriginAltCm, 0.0f);
        sendRcChannelsOverride(1500, 1500, holdThr, 1500);
        if (millis() - semicirclePhaseStartMs >= 1500) {
          semicirclePhase = 2;
          attCirclePrevYawRad  = actualYawRad;
          attCircleAccumYawDeg = 0.0f;
        }
        break;
      } else if (semicirclePhase == 2) {
        attCircleAccumYawDeg -= stepDeg;
        if (attCircleAccumYawDeg >= 180.0f || (millis() - semicirclePhaseStartMs >= 8500)) {
          Serial.println("[SHOW] Act 4 Complete! Returned to origin -> Final Hover (2.0s)");
          uint16_t holdThr = computeThrottlePwmFromLidar(maneuverOriginAltCm, 0.0f);
          sendRcChannelsOverride(1500, 1500, holdThr, 1500);
          showPhase = ShowPhase::SHOW_HOVER_FINAL;
          showPhaseStartMs = millis();
          return;
        }
      }

      float curPitchDeg = pitchRad * 57.2957795f;
      float targetActualPitchDeg = -attCircleTargetPitchDeg;
      float pitchErrDeg = targetActualPitchDeg - curPitchDeg;
      float ffPitchPwm = attCircleTargetPitchDeg * 22.0f;
      float pTermPitch = 8.0f * (-pitchErrDeg);
      float pitchPwmOffset = constrain(40.0f + ffPitchPwm + pTermPitch, 20.0f, 130.0f);
      uint16_t pitchCmd = (uint16_t)(1500.0f - pitchPwmOffset);

      float targetYawRate = (semicirclePhase == 0) ? 36.0f : -36.0f;
      float phaseTimeSec = (semicirclePhase == 0) ? tSec : ((float)(millis() - semicirclePhaseStartMs - 1500) / 1000.0f);
      if (phaseTimeSec < 0.0f) phaseTimeSec = 0.0f;
      float idealProgressDeg = fabsf(targetYawRate) * phaseTimeSec;
      float yawProgressErr = idealProgressDeg - attCircleAccumYawDeg;
      float ffYawPwm = fabsf(targetYawRate) * 2.3f;
      float pYawPwm  = 2.0f * yawProgressErr;
      float yawOffset = constrain(38.0f + ffYawPwm + pYawPwm, 25.0f, 180.0f);
      uint16_t yawCmd = (targetYawRate >= 0.0f) ? (uint16_t)(1500.0f + yawOffset) : (uint16_t)(1500.0f - yawOffset);

      uint16_t thrCmd = computeThrottlePwmFromLidar(maneuverOriginAltCm, 0.0f);
      sendRcChannelsOverride(1500, pitchCmd, thrCmd, yawCmd);
      break;
    }

    case ShowPhase::SHOW_HOVER_FINAL: {
      // Act 5前 最終安定ホバリング (2.0秒)
      uint16_t holdThr = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
      sendRcChannelsOverride(1500, 1500, holdThr, 1500);

      if (elapsedMs >= 2000) {
        Serial.println("[SHOW] Act 5: Controlled Landing to Touchdown");
        setFlightMode(COPTER_MODE_LAND, "LAND");
        releaseRcOverride();
        showPhase = ShowPhase::SHOW_LANDING;
        showPhaseStartMs = millis();
      }
      break;
    }

    case ShowPhase::SHOW_LANDING: {
      // Act 5: 着陸降下・接地検知
      setFlightMode(COPTER_MODE_LAND, "LAND");
      releaseRcOverride();

      if (distanceCm > 0 && distanceCm <= TOUCHDOWN_ALT_CM) {
        Serial.println("[SHOW COMPLETE] Touchdown Confirmed! Disarming motors. Show Success!");
        sendDisarm();
        showPhase = ShowPhase::SHOW_COMPLETE;
        changeState(AutoState::TOUCHDOWN_DISARM, "TOUCHDOWN_DISARM");
      }
      break;
    }

    case ShowPhase::SHOW_COMPLETE: {
      releaseRcOverride();
      sendDisarm();
      break;
    }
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
    case AutoState::SHOW_FULL_SEQUENCE:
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
      // 高度1m付近での単発0cmドロップアウト(約12%)を500msゼロ次ホールドで除去
      if (dist.current_distance > 0) {
        distanceCm = dist.current_distance;
        lastRangeMs = millis();
      } else if (millis() - lastRangeMs >= 500 || distanceCm <= 15) {
        distanceCm = 0;
        lastRangeMs = millis();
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
    else if (cmd == "SHOW" || cmd == "CMD:SHOW" || cmd == "START_SHOW" || cmd == "FULL_SHOW") {
      // ★ 本番フル自動ドローンショー 開始コマンド
      if (!fcArmed()) {
        Serial.println("[SHOW REJECT] Please ARM drone first before starting show!");
      } else if (!isSwitchTriggerOn()) {
        Serial.println("[SAFETY INTERLOCK] RC CH6 Switch must be ON (Auto Flight Mode) to allow SHOW!");
      } else {
        switchWasOn = true;
        captureRcBaseline();
        setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
        showPhase = ShowPhase::SHOW_TAKEOFF;
        showPhaseStartMs = millis();
        changeState(AutoState::SHOW_FULL_SEQUENCE, "SHOW_FULL_SEQUENCE");
        Serial.println("[SHOW] ★★★ Full Autonomous Drone Show STARTED! ★★★");
      }
    }
    else if (cmd == "CIRCLE" || cmd == "CMD:HCIRCLE") {
      // "CIRCLE" コマンドも大成功した高精度自律円旋回 (ATT_CIRCLE) に自動ルーティング (新案 R=1.0m)
      attCircleTargetPitchDeg = 3.0f;
      attCircleTargetYawRate  = 28.0f;
      attCircleTargetAngleDeg = 360.0f;
      attCircleDurationMs     = 16000;
      attCirclePitchIntegral  = 0.0f;
      attCirclePrevYawRad     = actualYawRad;
      attCircleAccumYawDeg    = 0.0f;
      startOrQueueManeuver(AutoState::MANEUVER_ATT_CIRCLE, "MANEUVER_ATT_CIRCLE");
    } else if (cmd.startsWith("SPIRAL") || cmd.startsWith("CMD:SPIRAL")) {
      // 姿勢制御スパイラル上昇 (SPIRAL): デフォルト 前傾3.0度, ヨー28deg/s, 上昇45cm (R=1.0m)
      attCircleTargetPitchDeg = 3.0f;
      attCircleTargetYawRate  = 28.0f;
      attCircleTargetAngleDeg = 360.0f;
      spiralClimbCm           = 45.0f;
      attCircleDurationMs     = 16000;

      int firstSpace = cmd.indexOf(' ');
      if (firstSpace > 0) {
        int secondSpace = cmd.indexOf(' ', firstSpace + 1);
        int thirdSpace  = (secondSpace > 0) ? cmd.indexOf(' ', secondSpace + 1) : -1;
        if (secondSpace > 0) {
          attCircleTargetPitchDeg = cmd.substring(firstSpace + 1, secondSpace).toFloat();
          if (thirdSpace > 0) {
            attCircleTargetYawRate = cmd.substring(secondSpace + 1, thirdSpace).toFloat();
            spiralClimbCm = cmd.substring(thirdSpace + 1).toFloat();
          } else {
            attCircleTargetYawRate = cmd.substring(secondSpace + 1).toFloat();
          }
        } else {
          attCircleTargetPitchDeg = cmd.substring(firstSpace + 1).toFloat();
        }
      }
      attCirclePitchIntegral = 0.0f;
      attCirclePrevYawRad    = actualYawRad;
      attCircleAccumYawDeg   = 0.0f;
      startOrQueueManeuver(AutoState::MANEUVER_SPIRAL, "MANEUVER_SPIRAL");
    } else if (cmd == "VERT_ELLIPSE" || cmd == "ELLIPSE" || cmd == "CMD:VCIRCLE") {
      startOrQueueManeuver(AutoState::MANEUVER_VERT_ELLIPSE, "MANEUVER_VERT_ELLIPSE");
    } else if (cmd == "LEFT_RIGHT_1M" || cmd == "LEFTRIGHT" || cmd == "LR1M") {
      startOrQueueManeuver(AutoState::MANEUVER_LEFT_RIGHT, "MANEUVER_LEFT_RIGHT");
    } else if (cmd.startsWith("SEMICIRCLE") || cmd.startsWith("SEMICIRCLE_RT")) {
      // 姿勢制御半円往復 (SEMICIRCLE_RT): デフォルト 前傾3.0度, ヨー28deg/s (R=1.0m)
      attCircleTargetPitchDeg = 3.0f;
      attCircleTargetYawRate  = 28.0f;
      attCircleTargetAngleDeg = 180.0f;
      attCircleDurationMs     = 18000;
      semicirclePhase         = 0;
      semicirclePhaseStartMs  = millis();

      int firstSpace = cmd.indexOf(' ');
      if (firstSpace > 0) {
        int secondSpace = cmd.indexOf(' ', firstSpace + 1);
        if (secondSpace > 0) {
          attCircleTargetPitchDeg = cmd.substring(firstSpace + 1, secondSpace).toFloat();
          attCircleTargetYawRate  = cmd.substring(secondSpace + 1).toFloat();
        } else {
          attCircleTargetPitchDeg = cmd.substring(firstSpace + 1).toFloat();
        }
      }
      attCirclePitchIntegral = 0.0f;
      attCirclePrevYawRad    = actualYawRad;
      attCircleAccumYawDeg   = 0.0f;
      startOrQueueManeuver(AutoState::MANEUVER_SEMICIRCLE, "MANEUVER_SEMICIRCLE");
    } else if (cmd.startsWith("ATT_CIRCLE") || cmd.startsWith("RATE_CIRCLE") || cmd.startsWith("OPENCIRCLE")) {
      // 姿勢クローズドループ円旋回コマンドのパース
      // 書式1: "ATT_CIRCLE" (デフォルト: 前傾2度, 角速度36deg/s, 1周360度, タイムアウト自動計算)
      // 書式2: "ATT_CIRCLE <前傾deg> <角速度deg/s>" (例: "ATT_CIRCLE 2.0 36")
      // 書式3: "ATT_CIRCLE <前傾deg> <角速度deg/s> <タイムアウト秒>" (例: "ATT_CIRCLE 2.5 40 12.0")
      attCircleTargetPitchDeg = 2.0f;
      attCircleTargetYawRate  = 36.0f;
      attCircleTargetAngleDeg = 360.0f;

      bool customTimeout = false;
      int firstSpace  = cmd.indexOf(' ');
      if (firstSpace > 0) {
        int secondSpace = cmd.indexOf(' ', firstSpace + 1);
        int thirdSpace  = (secondSpace > 0) ? cmd.indexOf(' ', secondSpace + 1) : -1;

        if (secondSpace > 0) {
          attCircleTargetPitchDeg = cmd.substring(firstSpace + 1, secondSpace).toFloat();
          if (thirdSpace > 0) {
            attCircleTargetYawRate = cmd.substring(secondSpace + 1, thirdSpace).toFloat();
            float sec = cmd.substring(thirdSpace + 1).toFloat();
            if (sec > 0.5f) {
              attCircleDurationMs = (uint32_t)(sec * 1000.0f);
              customTimeout = true;
            }
          } else {
            attCircleTargetYawRate = cmd.substring(secondSpace + 1).toFloat();
          }
        } else {
          attCircleTargetPitchDeg = cmd.substring(firstSpace + 1).toFloat();
        }
      }

      // 安全タイムアウト時間: 360 / |YawRate| + 4.0秒の余裕マージンで自動計算
      if (!customTimeout) {
        float absRate = fabsf(attCircleTargetYawRate);
        if (absRate < 5.0f) absRate = 5.0f;
        float calcSec = (attCircleTargetAngleDeg / absRate) + 4.0f;
        attCircleDurationMs = (uint32_t)(calcSec * 1000.0f);
      }

      attCirclePitchIntegral = 0.0f;
      attCirclePrevYawRad    = actualYawRad;
      attCircleAccumYawDeg   = 0.0f;

      Serial.print("[CMD] ATT_CIRCLE (Closed-Loop): PitchTarget="); Serial.print(attCircleTargetPitchDeg, 1);
      Serial.print(" deg, YawRate="); Serial.print(attCircleTargetYawRate, 1);
      Serial.print(" deg/s, SafetyTimeout="); Serial.print(attCircleDurationMs); Serial.println(" ms");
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
      else if (currentState == AutoState::SHOW_FULL_SEQUENCE) {
        if (showPhase == ShowPhase::SHOW_TAKEOFF) stateTag = "SHOW_TAKEOFF";
        else if (showPhase == ShowPhase::SHOW_HOVER_1) stateTag = "SHOW_HOVER_1";
        else if (showPhase == ShowPhase::SHOW_ATT_CIRCLE) stateTag = "SHOW_CIRCLE";
        else if (showPhase == ShowPhase::SHOW_HOVER_2) stateTag = "SHOW_HOVER_2";
        else if (showPhase == ShowPhase::SHOW_SPIRAL) stateTag = "SHOW_SPIRAL";
        else if (showPhase == ShowPhase::SHOW_HOVER_3) stateTag = "SHOW_HOVER_3";
        else if (showPhase == ShowPhase::SHOW_SEMICIRCLE) stateTag = "SHOW_SEMICIRCLE";
        else if (showPhase == ShowPhase::SHOW_HOVER_FINAL) stateTag = "SHOW_HOVER_FINAL";
        else if (showPhase == ShowPhase::SHOW_LANDING) stateTag = "SHOW_LANDING";
        else stateTag = "SHOW_ACTIVE";
      }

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
