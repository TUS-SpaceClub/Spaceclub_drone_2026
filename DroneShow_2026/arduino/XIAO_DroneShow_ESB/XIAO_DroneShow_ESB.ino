#include <Arduino.h>
#include "ShowEffects.h"

// --- 2.4GHz ESB (Enhanced ShockBurst) Radio Configuration ---
static const uint8_t  ESB_CHANNEL_OFFSET = 77;         // 2400 + 77 = 2477 MHz (Cleanest Band)
static const uint32_t ESB_BASE_ADDR      = 0x53504143; // 'S','P','A','C'
static const uint8_t  ESB_PREFIX_ADDR    = 0x45;       // 'E' (SPACE)
static uint8_t esb_rx_packet[160] __attribute__((aligned(4)));
static uint8_t esb_tx_packet[160] __attribute__((aligned(4)));

void esb_start_rx() {
  NRF_RADIO->EVENTS_READY = 0;
  NRF_RADIO->EVENTS_END = 0;
  NRF_RADIO->PACKETPTR = (uint32_t)esb_rx_packet;
  NRF_RADIO->TASKS_RXEN = 1;
  while (NRF_RADIO->EVENTS_READY == 0);
  NRF_RADIO->TASKS_START = 1;
}

void esb_send_packet(const uint8_t* data, uint8_t len) {
  if (len > 120) len = 120;
  NRF_RADIO->EVENTS_DISABLED = 0;
  NRF_RADIO->TASKS_DISABLE = 1;
  while (NRF_RADIO->EVENTS_DISABLED == 0);

  esb_tx_packet[0] = len;
  memcpy(&esb_tx_packet[1], data, len);

  NRF_RADIO->PACKETPTR = (uint32_t)esb_tx_packet;
  NRF_RADIO->EVENTS_READY = 0;
  NRF_RADIO->EVENTS_END = 0;
  NRF_RADIO->TASKS_TXEN = 1;
  while (NRF_RADIO->EVENTS_READY == 0);
  NRF_RADIO->TASKS_START = 1;
  while (NRF_RADIO->EVENTS_END == 0);

  NRF_RADIO->EVENTS_DISABLED = 0;
  NRF_RADIO->TASKS_DISABLE = 1;
  while (NRF_RADIO->EVENTS_DISABLED == 0);

  esb_start_rx();
}

void init_esb_radio() {
  // Start 32MHz Crystal Oscillator (HFXO) - mandatory for accurate RF PLL lock
  NRF_CLOCK->EVENTS_HFCLKSTARTED = 0;
  NRF_CLOCK->TASKS_HFCLKSTART = 1;
  while (NRF_CLOCK->EVENTS_HFCLKSTARTED == 0);

  NRF_RADIO->POWER = 1;
  NRF_RADIO->FREQUENCY = ESB_CHANNEL_OFFSET;
  NRF_RADIO->MODE = RADIO_MODE_MODE_Nrf_1Mbit;
  NRF_RADIO->TXPOWER = RADIO_TXPOWER_TXPOWER_Pos8dBm;
  NRF_RADIO->BASE0 = ESB_BASE_ADDR;
  NRF_RADIO->PREFIX0 = ESB_PREFIX_ADDR;
  NRF_RADIO->TXADDRESS = 0;
  NRF_RADIO->RXADDRESSES = (1 << 0);
  NRF_RADIO->PCNF0 = (0 << RADIO_PCNF0_S0LEN_Pos) |
                     (8 << RADIO_PCNF0_LFLEN_Pos) |
                     (0 << RADIO_PCNF0_S1LEN_Pos);
  NRF_RADIO->PCNF1 = (RADIO_PCNF1_WHITEEN_Disabled << RADIO_PCNF1_WHITEEN_Pos) |
                     (RADIO_PCNF1_ENDIAN_Little << RADIO_PCNF1_ENDIAN_Pos) |
                     (4 << RADIO_PCNF1_BALEN_Pos) |
                     (0 << RADIO_PCNF1_STATLEN_Pos) |
                     (128 << RADIO_PCNF1_MAXLEN_Pos);
  NRF_RADIO->CRCCNF = (RADIO_CRCCNF_LEN_Two << RADIO_CRCCNF_LEN_Pos);
  NRF_RADIO->CRCINIT = 0xFFFF;
  NRF_RADIO->CRCPOLY = 0x11021;
  esb_start_rx();
}
#include <Adafruit_NeoPixel.h>
#include <math.h>
#include "src/common/mavlink.h"

// ==============================================================================
// XIAO_DroneShow_ESB.ino — 2026 Space Club Autonomous Drone Show Firmware
// 【宇宙クラブ ドローンショー 2026 本番用ファームウェア (2.4GHz ESB 通信版)】
// 仕様:
//   1. 本番フルショー自動進行 (SHOW_FULL_SEQUENCE / 121.03秒タイムライン):
//      ・曲開始8.518秒後(SHOW押下)に即離陸(80cm) -> ホバリング(〜16.70s)
//      -> 円旋回16s(〜33.06s) -> らせん上昇80->140cm(〜49.43s) -> 鉄琴ホバリング(〜65.79s)
//      -> 演目①(パターン1:16s円 / 2:垂直sin波 / 3:垂直8の字, 〜82.15s)
//      -> 8s時計回り(〜90.335s) -> 8s後退+左ヨー反時計回り(〜98.52s)
//      -> らせん降下140->55cm(〜114.88s) -> 着陸・DISARM(〜120.03s) -> 地上消灯(〜121.03s)
//   2. 16-LED (WS2812B D0ピン): ShowEffects.h (50fps, 輝度0.65) を音楽時刻に同期再生
//   3. 目標半径・速度閉ループ制御 + LiDAR対地高度PID + チルト角スラスト補正 + ヨー整定
//   4. 安全機能: CH6スイッチOFF緊急解除 / 過大傾斜(25°超)緊急解除
//      ※ ショー中のホバリング(SHOW_HOVER_1 / SHOW_HOVER_GLOCK)は位置修正のスティック介入を許可
// 東京理科大学 宇宙クラブ ドローンプロジェクト
// ==============================================================================

// Hardware UART Pins: D6 (TX) -> FC RX, D7 (RX) -> FC TX, GND -> GND
static const uint32_t USB_BAUD_RATE     = 115200;
static const uint32_t FC_BAUD_RATE      = 115200;
static const uint8_t  XIAO_SYSTEM_ID    = 255;
static const uint8_t  XIAO_COMPONENT_ID = MAV_COMP_ID_ONBOARD_COMPUTER;

// ArduCopter Flight Mode Definitions
static const uint32_t COPTER_MODE_STABILIZE = 0;
static const uint32_t COPTER_MODE_ALT_HOLD  = 2;
static const uint32_t COPTER_MODE_GUIDED    = 4;
static const uint32_t COPTER_MODE_LOITER    = 5;
static const uint32_t COPTER_MODE_LAND      = 9;
static const uint32_t COPTER_MODE_FLIP      = 14;

// RC Channel Switch & Thresholds (CH6)
static const uint8_t  MODE_SWITCH_CHANNEL        = 6;
static const uint16_t MODE_SWITCH_TRIGGER_MIN_US = 1750;
static const uint16_t MODE_SWITCH_RESET_MAX_US   = 1400;

// WS2812B Status LED (Pin D0)
static const uint8_t STATUS_LED_PIN        = D0;
static const uint8_t NUM_STATUS_LEDS       = 16;
static const uint8_t STATUS_LED_BRIGHTNESS = 100;
Adafruit_NeoPixel statusLed(NUM_STATUS_LEDS, STATUS_LED_PIN, NEO_GRB + NEO_KHZ800);

// Safety & Target Parameters
static const uint16_t TARGET_HOVER_ALT_CM        = 80; // ホバリング目標高度 80cm
static const uint16_t FLOW_TAKEOFF_ENGAGE_ALT_CM = 15;
static const uint8_t  FLOW_TAKEOFF_MIN_QUALITY   = 35; // 暗所環境(FlowQual 35〜48)でも確実にLOITER移行できるよう最適化
uint16_t takeoffThrottlePwm = 1700; // 離陸初期固定PWM (ESBコマンド TK_PWM で変更可)
static const uint32_t TAKEOFF_TIMEOUT_MS         = 10000;
static const uint32_t HOVER_DURATION_MS          = 8000;  // (未使用: 以前は8秒後自動着陸用、現在はLOITER_HOVERを維持)
static const uint16_t TOUCHDOWN_ALT_CM           = 6;
static const uint32_t SENSOR_TIMEOUT_MS          = 1000;
static const uint32_t HEARTBEAT_TIMEOUT_MS       = 2500;
static const uint32_t RC_TIMEOUT_MS              = 500;
static const uint16_t RC_OVERRIDE_THRESHOLD_US   = 250; // (未使用: 実際の介入判定は checkStickIntervention() 内の 100us/200us を使用)

// ==============================================================================
// 閉ループ制御パラメータ
// ==============================================================================
static const float    POS_KP_XY                  = 0.95f;  // 水平位置比例ゲイン
static const float    VEL_TO_PWM_XY              = 170.0f; // 目標速度 -> PWM換算
static const int16_t  LOITER_STICK_DZ_US         = 24;     // 不感帯補正
static const int16_t  MAX_MANEUVER_HORIZ_PWM     = 90;     // 最大PWM制限

float                 posKpZ                     = 2.60f; // 高度Pゲイン (ESBコマンド Z_PID で変更可)
static const float    VEL_TO_PWM_Z               = 2.00f; // 昇降速度->PWM変換感度 (旧: 1.80f)
static const int16_t  THR_STICK_DZ_US            = 42;
int16_t               maxManeuverVertPwm         = 280;   // 最大PWM制限 (ESBコマンド Z_MAX で変更可, 最大1780)

static const uint16_t MAX_SAFE_ALT_CM            = 160;   // 80cmホバリング+60cm上昇に余裕を持たせる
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
  SHOW_FULL_SEQUENCE    = 13, // ★ 本番フル自動ドローンショーシーケンス
  MANEUVER_RETURN_ORIGIN = 14, // ★ 原点（開始位置・ホーム）自動復帰
  MANEUVER_FLIP          = 15  // ★ ArduCopter FLIPモードによる自動宙返り
};

// --- 宙返り (FLIP) 状態管理変数 ---
uint8_t  flipPhase          = 0;     // 0: ALT_HOLD切替待機, 1: FLIP実行中, 2: 復帰整定
uint32_t flipPhaseStartMs   = 0;
bool     flipModeEntered    = false;
float    flipReturnAltCm    = 120.0f;

// --- 本番フルショー進行フェーズ (ShowPhase: 121.03秒 最終確定版) ---
enum class ShowPhase : uint8_t {
  SHOW_IDLE         = 0,
  SHOW_WAIT_GROUND  = 1,  // 0〜8.52秒: 地上で待機 (冒頭8カウント消灯)
  SHOW_TAKEOFF      = 2,  // 8.52〜16.70秒前半: 離陸上昇 (80cm)
  SHOW_HOVER_1      = 3,  // 8.52〜16.70秒後半: 離陸後ホバリング
  SHOW_ATT_CIRCLE   = 4,  // 16.70〜33.06秒: 円旋回 (R=1.0m, 16.36秒1周, 80cm)
  SHOW_SPIRAL       = 5,  // 33.06〜49.43秒: らせん上昇・前半/後半 (80cm -> 140cm, 16.37秒1周)
  SHOW_HOVER_GLOCK  = 6,  // 49.43〜65.79秒: ホバリングしてLEDで魅せる + ホバリング継続 (140cm)
  SHOW_CIRCLE_2     = 7,  // 65.79〜82.15秒: 円旋回① (パターン1: 16秒円 / パターン2: 垂直sin波2波長往復 / パターン3: 垂直8の字)
  SHOW_CIRCLE_3_CW  = 8,  // 82.15〜90.335秒: 円旋回②前半 (8秒円旋回・時計回りに1周)
  SHOW_CIRCLE_3_CCW = 9,  // 90.335〜98.52秒: 円旋回②後半 (8秒円旋回・反時計回りに1周)
  SHOW_SPIRAL_DOWN  = 10, // 98.52〜114.88秒: らせん降下 (140cm -> 55cm, 16.36秒1周)
  SHOW_LANDING      = 11, // 114.88〜120.03秒: 着陸 (55cm -> 接地)
  SHOW_COMPLETE     = 12  // 120.03〜121.03秒: 地上で静止・約120.03秒から消灯
};

ShowPhase showPhase       = ShowPhase::SHOW_IDLE;
uint8_t   showPatternMode = 1; // 65.79〜82.15秒のパターン選択 (1: 16秒円旋回, 2: 垂直sin波2波長往復, 3: 垂直8の字)
uint32_t  showStartMs      = 0; // 曲開始 (SHOW開始) の絶対基準時刻
uint32_t  showPhaseStartMs = 0;
bool      ledTestActive    = false; // 地上LED単体テスト (SHOW演出50fps再生)
uint32_t  ledTestStartMs   = 0;

// --- ホーム（離陸原点）および原点復帰用パラメータ ---
float    homeOriginX          = 0.0f;
float    homeOriginY          = 0.0f;
float    homeOriginYaw        = 0.0f;
uint32_t returnSettledStartMs = 0;

// --- 姿勢クローズドループ円旋回 (ATT_CIRCLE / SPIRAL) パラメータ ---
float    targetCircleRadiusM     = 1.0f;    // 目標旋回半径 (m)
float    targetCirclePeriodS     = 8.0f;    // 1周にかかる時間 (秒, 正=右旋回, 負=左旋回)
float    attCircleTargetPitchDeg = 2.0f;    // 半円往復(SEMICIRCLE)用の目標前傾ピッチ角 (※ショー本番は速度閉ループ制御を使用)
float    attCircleTargetYawRate  = 45.0f;   // 目標旋回角速度 (deg/s, 右旋回=正)
float    attCircleTargetAngleDeg = 360.0f;  // 目標総旋回角度 (1周=360度)
uint32_t attCircleDurationMs     = 14000;   // 安全タイムアウト時間 (ms, 360/rate + マージン)
float    attCirclePitchIntegral  = 0.0f;    // ピッチ誤差積分値
float    attCirclePrevYawRad     = 0.0f;    // 前回Yaw角 (アンラップ用)
float    attCircleAccumYawDeg    = 0.0f;    // 積算旋回角度 (deg)
bool     isYawAligning           = false;   // 旋回終了後・開始前ヨー角への整定フェーズ中フラグ
uint32_t yawAlignStartMs         = 0;       // ヨー整定開始時刻 (ms)
uint32_t yawAlignSettledMs       = 0;       // ±2度以内到達時刻 (ms)

// --- スパイラル上昇 (SPIRAL) & 半円往復 (SEMICIRCLE) パラメータ ---
float    spiralClimbCm           = 60.0f;   // 上昇螺旋の上昇高度 (cm, デフォルト 80cm -> 140cm)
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

// --- LiDAR PID高度制御パラメータ ---
static float    altIntegralCm        = 0.0f;  // 高度誤差の積分値 (cm)
static float    prevTrueAltCm        = 0.0f;  // 前回真の鉛直高度 (D項微分計算用)
static float    filteredClimbRateCmS = 0.0f;  // ローパス済み昇降速度 (cm/s)
static uint32_t lastAltControlMs     = 0;     // 前回制御実行時刻 (ms)
float           posKiZ               = 0.90f; // 高度Iゲイン (ESBコマンド Z_PID で変更可)
float           posKdZ               = 0.60f; // 高度Dゲイン (ESBコマンド Z_PID で変更可)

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
uint16_t computeThrottlePwmFromLidar(float targetAltCm, float ffVelUpCmS);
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
float    localVx       = 0.0f;
float    localVy       = 0.0f;
float    rollRad       = 0.0f;
float    pitchRad      = 0.0f;
float    actualYawRad  = 0.0f;
uint8_t  flowQuality   = 0;
uint16_t distanceCm    = 0;

float    maneuverOriginX     = 0.0f;
float    maneuverOriginY     = 0.0f;
float    maneuverOriginYaw   = 0.0f;
float    maneuverOriginAltCm = 80.0f;

// ウェイポイント追従用インデックス & 経由点静止(速度0)制御
uint8_t  currentWpIdx        = 1;
uint32_t lastWpReachedMs     = 0;
bool     isWpHolding         = false;
uint32_t wpHoldStartMs       = 0;
static const uint32_t WP_HOLD_DURATION_MS = 500; // 経由点での静止時間 (0.5秒)

uint16_t rcPwm[18]      = {0};
uint16_t rcBaseline[4]  = {1500, 1500, 1500, 1500};

// 直近でFCへ送信したRC Override指令PWM (0 = Overrideなし / 解除中)
uint16_t lastCmdRollPwm  = 0;
uint16_t lastCmdPitchPwm = 0;
uint16_t lastCmdThrPwm   = 0;
uint16_t lastCmdYawPwm   = 0;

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
uint32_t lowFlowStartMs         = 0;
bool     flowFailsafeHoverActive = false;
uint32_t flowFailsafeStartMs    = 0;
float    flowFailsafeAltCm      = 80.0f;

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
         st == AutoState::MANEUVER_RETURN_ORIGIN ||
         st == AutoState::MANEUVER_FLIP ||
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

uint32_t rcAxisReleasedMs[4] = {0, 0, 0, 0};

void sendRcChannelsOverride(uint16_t ch1Roll, uint16_t ch2Pitch, uint16_t ch3Thr, uint16_t ch4Yaw)
{
  uint16_t newRoll  = (ch1Roll  == 0 || ch1Roll  == 65535) ? 0 : ch1Roll;
  uint16_t newPitch = (ch2Pitch == 0 || ch2Pitch == 65535) ? 0 : ch2Pitch;
  uint16_t newThr   = (ch3Thr   == 0 || ch3Thr   == 65535) ? 0 : ch3Thr;
  uint16_t newYaw   = (ch4Yaw   == 0 || ch4Yaw   == 65535) ? 0 : ch4Yaw;
  uint32_t now = millis();
  if (lastCmdRollPwm  != 0 && newRoll  == 0) rcAxisReleasedMs[0] = now;
  if (lastCmdPitchPwm != 0 && newPitch == 0) rcAxisReleasedMs[1] = now;
  if (lastCmdThrPwm   != 0 && newThr   == 0) rcAxisReleasedMs[2] = now;
  if (lastCmdYawPwm   != 0 && newYaw   == 0) rcAxisReleasedMs[3] = now;
  lastCmdRollPwm  = newRoll;
  lastCmdPitchPwm = newPitch;
  lastCmdThrPwm   = newThr;
  lastCmdYawPwm   = newYaw;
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
  sendRcChannelsOverride(0, 0, throttlePwm, 0);
}

void releaseRcOverride()
{
  lastCmdRollPwm  = 0;
  lastCmdPitchPwm = 0;
  lastCmdThrPwm   = 0;
  lastCmdYawPwm   = 0;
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
  // 目標高度は厳密に TARGET_HOVER_ALT_CM (80.0cm) を基準にする（オーバーシュートによる高度上昇の連鎖を防止）
  maneuverOriginAltCm = (float)TARGET_HOVER_ALT_CM;
  currentWpIdx        = 1; // 最初のWPへ向かう
  isWpHolding         = false;
  attCirclePitchIntegral = 0.0f;
  attCirclePrevYawRad    = actualYawRad;
  attCircleAccumYawDeg   = 0.0f;
  isYawAligning          = false;
  yawAlignStartMs        = 0;
  yawAlignSettledMs      = 0;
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
  if (newState == AutoState::STANDBY_GROUND || newState == AutoState::TOUCHDOWN_DISARM ||
      newState == AutoState::ABORT_MANUAL_OVERRIDE || newState == AutoState::CONTROLLED_DESCENT) {
    lowFlowStartMs          = 0;
    flowFailsafeHoverActive = false;
  }
  if (newState == AutoState::STANDBY_GROUND || newState == AutoState::TOUCHDOWN_DISARM) {
    altIntegralCm        = 0.0f;
    prevTrueAltCm        = 0.0f;
    filteredClimbRateCmS = 0.0f;
    lastAltControlMs     = 0;
  }
  if (newState == AutoState::TAKEOFF_CLIMB) {
    homeOriginX   = localX;
    homeOriginY   = localY;
    homeOriginYaw = actualYawRad;
  }
  if (newState == AutoState::MANEUVER_RETURN_ORIGIN) {
    returnSettledStartMs = 0;
  } else if (isManeuverState(newState)) {
    captureManeuverOrigin();
  } else if (newState == AutoState::LOITER_HOVER) {
    captureRcBaseline();
  }
  currentState = newState;
  stateStartedMs = millis();
  flowTakeoffEngaged = false;
  Serial.print("[STATE CHANGE] -> "); Serial.println(label);
}

void updateShowChoreographyLed(double t)
{
  // WS2812B_Music_Show 確定版レンダラー (ShowEffects.h / 50fps / 輝度 0.65) をそのまま使用
  LedShow::Rgb frame[LedShow::kLedCount];
  LedShow::renderFrame(t, frame, 0.65);
  for (uint8_t i = 0; i < LedShow::kLedCount && i < NUM_STATUS_LEDS; i++) {
    statusLed.setPixelColor(i, frame[i].r, frame[i].g, frame[i].b);
  }
  // nRF52840版Adafruit_NeoPixelはNRF_PWM0のEasyDMA + Mbed malloc/yieldを使用するためnoInterrupts()禁止
  statusLed.show();
}

void updateLed()
{
  static uint32_t lastLedUpdateMs = 0;
  static uint32_t lastShownColor  = 0xFFFFFFFF;
  static bool     fullShowBrightness = false;

  if (currentState != AutoState::STANDBY_GROUND || fcArmed()) {
    ledTestActive = false;
  }

  bool isShowLedPlaying = (currentState == AutoState::SHOW_FULL_SEQUENCE) ||
                          (currentState == AutoState::STANDBY_GROUND && ledTestActive);
  uint32_t intervalMs = isShowLedPlaying ? 20 : 50; // ショー・LEDテスト中は50fps (20ms)
  if (millis() - lastLedUpdateMs < intervalMs) return;
  lastLedUpdateMs = millis();

  if (isShowLedPlaying) {
    double tShow = 0.0;
    if (currentState == AutoState::SHOW_FULL_SEQUENCE) {
      tShow = (double)(millis() - showStartMs) / 1000.0;
    } else {
      tShow = LedShow::kLedStart + (double)(millis() - ledTestStartMs) / 1000.0;
      if (tShow >= LedShow::kDuration) {
        ledTestActive = false;
      }
    }
    if (currentState == AutoState::SHOW_FULL_SEQUENCE || ledTestActive) {
      if (!fullShowBrightness) {
        // ShowEffects.h側の輝度(0.65)を二重減光しないようフルスケール(255)に設定
        statusLed.setBrightness(255);
        fullShowBrightness = true;
      }
      updateShowChoreographyLed(tShow);
      lastShownColor = 0xFFFFFFFE; // ショー/テスト終了後に通常状態色へ戻るようリセット
      return;
    }
  }

  if (fullShowBrightness) {
    statusLed.setBrightness(STATUS_LED_BRIGHTNESS);
    fullShowBrightness = false;
    lastShownColor = 0xFFFFFFFF;
  }

  uint32_t c = 0;
  switch (currentState) {
    case AutoState::STANDBY_GROUND:
      c = statusLed.Color(0, 0, 255);
      break;
    case AutoState::TAKEOFF_CLIMB:
      if (((millis() / 150) % 2) == 0) c = statusLed.Color(255, 140, 0);
      break;
    case AutoState::LOITER_HOVER:
      if (((millis() / 250) % 2) == 0) c = statusLed.Color(0, 255, 0);
      break;
    case AutoState::MANEUVER_CIRCLE:
      c = statusLed.Color(0, 230, 255);
      break;
    case AutoState::MANEUVER_SPIRAL:
      c = statusLed.Color(0, 140, 255);
      break;
    case AutoState::MANEUVER_VERT_ELLIPSE:
      c = statusLed.Color(180, 0, 255);
      break;
    case AutoState::MANEUVER_LEFT_RIGHT:
      c = statusLed.Color(255, 180, 0);
      break;
    case AutoState::MANEUVER_SEMICIRCLE:
      c = statusLed.Color(0, 255, 180);
      break;
    case AutoState::MANEUVER_ATT_CIRCLE:
      c = statusLed.Color(0, 230, 255);
      break;
    case AutoState::MANEUVER_YAW_TEST:
      if (((millis() / 150) % 2) == 0) c = statusLed.Color(180, 0, 255);
      break;
    case AutoState::MANEUVER_RETURN_ORIGIN:
      if (((millis() / 200) % 2) == 0) c = statusLed.Color(255, 255, 255); // 原点復帰中: 白色点滅
      break;
    case AutoState::SHOW_FULL_SEQUENCE:
      return; // 上の isShowLedPlaying ブロックで処理済み

    case AutoState::CONTROLLED_DESCENT:
      if (((millis() / 250) % 2) == 0) c = statusLed.Color(255, 255, 0);
      break;
    case AutoState::ABORT_MANUAL_OVERRIDE:
      if (((millis() / 200) % 2) == 0) c = statusLed.Color(255, 0, 0);
      break;
    case AutoState::TOUCHDOWN_DISARM:
      c = statusLed.Color(0, 255, 255);
      break;
  }

  // 色が変化したときだけWS2812Bへ送信する
  if (c != lastShownColor) {
    lastShownColor = c;
    statusLed.fill(c, 0, NUM_STATUS_LEDS);
    statusLed.show();
  }
}

uint8_t stickInterventionCount = 0;

void captureRcBaseline()
{
  stickInterventionCount = 0;
  for (uint8_t i = 0; i < 4; i++) {
    bool isOverridden = (i == 0 && lastCmdRollPwm  != 0) ||
                        (i == 1 && lastCmdPitchPwm != 0) ||
                        (i == 2 && lastCmdThrPwm   != 0) ||
                        (i == 3 && lastCmdYawPwm   != 0);
    if (!isOverridden && rcPwm[i] >= 1350 && rcPwm[i] <= 1650) {
      rcBaseline[i] = rcPwm[i];
    } else if (i != 2) {
      rcBaseline[i] = 1500;
    }
  }
}

bool checkStickIntervention()
{
  if (!rcFresh()) return false;
  bool detected = false;
  uint8_t triggeredAxis = 0;
  uint16_t maxDiff = 0;

  for (uint8_t i = 0; i < 4; i++) {
    // スロットル軸 (i=2) はLiDAR/PI閉ループ制御のためスティック介入判定から除外
    if (i == 2) continue;

    // XIAOが現在RC Overrideを送信中の軸はArduPilotのRC_CHANNELSが指令値で上書きされるため除外
    // （非Override軸＝0で解放した軸は生のスティック入力がそのまま見えるため即座に検知可能）
    bool isOverridden = (i == 0 && lastCmdRollPwm  != 0) ||
                        (i == 1 && lastCmdPitchPwm != 0) ||
                        (i == 3 && lastCmdYawPwm   != 0);
    if (isOverridden) continue;
    // Override解放直後600msはArduPilot側のRC_CHANNELSテレメトリ反映遅れによる誤検知を防ぐ
    if (rcAxisReleasedMs[i] != 0 && (millis() - rcAxisReleasedMs[i] < 600)) continue;

    if (rcPwm[i] < 900 || rcPwm[i] > 2100) continue;

    uint16_t diffBase = rcPwm[i] > rcBaseline[i] ? (rcPwm[i] - rcBaseline[i]) : (rcBaseline[i] - rcPwm[i]);
    uint16_t diff1500 = rcPwm[i] > 1500 ? (rcPwm[i] - 1500) : (1500 - rcPwm[i]);
    uint16_t diff = (diffBase < diff1500) ? diffBase : diff1500;

    if (diff >= 100) { // 中立から100us以上のスティック操作で即検知
      detected = true;
      triggeredAxis = i;
      maxDiff = diff;
      break;
    }
  }

  if (detected) {
    stickInterventionCount++;
    if (maxDiff >= 200 || stickInterventionCount >= 2) {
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
// 積分動作(I項)付き: 定常偏差(オフセット)をゼロにし、指定した目標高度(targetAltCm)にピタリと収束させる
// 制御量: trueAltCm = distanceCm * cos(roll) * cos(pitch) (cm)
// 目標量: targetAltCm (cm)
// ==============================================================================
uint16_t computeThrottlePwmFromLidar(float targetAltCm, float ffVelUpCmS)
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

  // 昇降速度の算出 (D項: ローパス+クランプでLiDAR単発スパイクによる誤ブレーキを防止)
  if (prevTrueAltCm > 0.0f) {
    float rawClimbCmS = constrain((trueAltCm - prevTrueAltCm) / dt, -120.0f, 120.0f);
    filteredClimbRateCmS = 0.55f * rawClimbCmS + 0.45f * filteredClimbRateCmS;
  } else {
    filteredClimbRateCmS = 0.0f;
  }
  float climbRateActCmS = filteredClimbRateCmS;
  prevTrueAltCm = trueAltCm;

  // 積分動作 (アンチワインドアップ: 誤差±30cm以内の時のみ積分し、±45cmに拡大して沈み込みを抑制)
  if (fabsf(errAltCm) < 30.0f) {
    altIntegralCm += errAltCm * dt;
    if (altIntegralCm >  45.0f) altIntegralCm =  45.0f;
    if (altIntegralCm < -45.0f) altIntegralCm = -45.0f;
  } else {
    altIntegralCm *= 0.95f; // 誤差大のときは徐々にリセット
  }

  // PID制御による目標昇降速度指令 (cm/s)
  float cmdVelUpCmS = ffVelUpCmS + (posKpZ * errAltCm) + (posKiZ * altIntegralCm) - (posKdZ * climbRateActCmS);

  // 沈み込み抑制: 急降下しすぎて目標高度を大きく下回るのを防ぐため降下速度指令を制限
  if (currentState == AutoState::TAKEOFF_CLIMB ||
      (currentState == AutoState::SHOW_FULL_SEQUENCE && showPhase == ShowPhase::SHOW_TAKEOFF)) {
    if (cmdVelUpCmS < -5.0f) cmdVelUpCmS = -5.0f; // 離陸中は急ブレーキによる沈み込みを防止
  } else {
    if (cmdVelUpCmS < -25.0f) cmdVelUpCmS = -25.0f; // 通常飛行中の降下は穏やかに制限
  }

  // 目標付近での±42usバタつきを防ぐため、低速域は不感帯オフセットを滑らかに補間
  int16_t dThrPwm = 0;
  if (fabsf(cmdVelUpCmS) > 0.8f) {
    float dzWeight = constrain(fabsf(cmdVelUpCmS) / 15.0f, 0.0f, 1.0f);
    int16_t dzOffset = (int16_t)((cmdVelUpCmS > 0.0f ? 1.0f : -1.0f) * (float)THR_STICK_DZ_US * dzWeight);
    dThrPwm = dzOffset + (int16_t)(cmdVelUpCmS * VEL_TO_PWM_Z);
    if (dThrPwm >  maxManeuverVertPwm) dThrPwm =  maxManeuverVertPwm;
    if (dThrPwm < -maxManeuverVertPwm) dThrPwm = -maxManeuverVertPwm;
  }

  // チルト角に応じたスラスト増圧補正 (旋回バンク・前傾による鉛直揚力抜け防止)
  int16_t tiltThrustPwm = 0;
  if (cosTilt < 0.995f) {
    // 傾きによる推力低下分を補うため、(1/cosTilt - 1) に比例したスラストオフセットを加算
    // 例: cosTilt=0.98 (約11度傾き) -> (1/0.98 - 1) * 650us ≈ +13us
    float tiltFactor = (1.0f / cosTilt) - 1.0f;
    tiltThrustPwm = (int16_t)(tiltFactor * 650.0f);
    if (tiltThrustPwm > 70) tiltThrustPwm = 70; // 最大補正リミット
  }

  // 上下限安全リミット (真の鉛直高度基準)
  int16_t totalThrPwm = dThrPwm + tiltThrustPwm;
  if (totalThrPwm >  maxManeuverVertPwm) totalThrPwm =  maxManeuverVertPwm;
  if (totalThrPwm < -maxManeuverVertPwm) totalThrPwm = -maxManeuverVertPwm;

  if (trueAltCm >= (float)MAX_SAFE_ALT_CM && totalThrPwm > 0)          totalThrPwm = 0;
  if (trueAltCm <= (float)MIN_SAFE_MANEUVER_ALT_CM && totalThrPwm < 0) totalThrPwm = 0;

  return (uint16_t)(1500 + totalThrPwm);
}

// 旋回終了後、開始前のヨー角 (maneuverOriginYaw) へピタリと戻すクローズドループ整定
// ==============================================================================
bool runYawAlignToOriginStep(float targetAltCm)
{
  float yawErrRad = maneuverOriginYaw - actualYawRad;
  while (yawErrRad > (float)M_PI)  yawErrRad -= 2.0f * (float)M_PI;
  while (yawErrRad < -(float)M_PI) yawErrRad += 2.0f * (float)M_PI;
  float yawErrDeg = yawErrRad * 57.2957795f;

  uint32_t alignElapsedMs = millis() - yawAlignStartMs;
  if (fabsf(yawErrDeg) <= 2.0f) {
    if (yawAlignSettledMs == 0) yawAlignSettledMs = millis();
    if (millis() - yawAlignSettledMs >= 200) {
      Serial.print("[YAW ALIGN COMPLETE] Returned to origin Yaw! err=");
      Serial.print(yawErrDeg, 1); Serial.println(" deg");
      return true;
    }
  } else {
    yawAlignSettledMs = 0;
  }

  if (alignElapsedMs >= 1500) {
    Serial.print("[YAW ALIGN TIMEOUT] Final err=");
    Serial.print(yawErrDeg, 1); Serial.println(" deg");
    return true;
  }

  uint16_t holdThr = computeThrottlePwmFromLidar(targetAltCm, 0.0f);
  uint16_t yawCmd  = 0;
  if (fabsf(yawErrDeg) > 2.0f) {
    float pYaw = 38.0f + 2.5f * fabsf(yawErrDeg);
    if (pYaw > 120.0f) pYaw = 120.0f;
    yawCmd = (yawErrDeg >= 0.0f) ? (uint16_t)(1500.0f + pYaw) : (uint16_t)(1500.0f - pYaw);
  }
  sendRcChannelsOverride(0, 0, holdThr, yawCmd);
  return false;
}

// 目標水平前進速度 (m/s) に応じた LOITER Pitch PWM 計算 (実測FF + オプティカルフロー速度P制御)
// ==============================================================================
uint16_t computePitchCmdFromTargetSpeed(float targetSpeedMS, bool reverse = false)
{
  float actualSpeedMS = 0.0f;
  if (posFresh() && isfinite(localVx) && isfinite(localVy)) {
    actualSpeedMS = sqrtf(localVx * localVx + localVy * localVy);
  }
  float speedErrMS = targetSpeedMS - actualSpeedMS;
  float ffOffset   = 40.0f + targetSpeedMS * 137.0f; // 40us(不感帯) + 137us/(m/s)
  // FlowQual < 45 時はノイズによるピッチ暴れを防ぐため速度Pゲインを抑制しFF主体にする
  float speedKp    = (flowQuality < 45) ? 15.0f : 65.0f;
  float pOffset    = speedKp * speedErrMS;             // オプティカルフロー速度フィードバック
  float pitchPwmOffset = ffOffset + pOffset;
  if (pitchPwmOffset > 220.0f) pitchPwmOffset = 220.0f;
  if (pitchPwmOffset <  20.0f) pitchPwmOffset =  20.0f;
  return reverse ? (uint16_t)(1500.0f + pitchPwmOffset) : (uint16_t)(1500.0f - pitchPwmOffset);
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

  sendRcChannelsOverride(rollPwm, pitchPwm, thrPwm, 0); // Yawは非Override（緊急停止用）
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
        // 水平スティック中立(1500)で強制ブレーキ、高度はLiDAR情報に基づき目標高度(80cm)をキープ！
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
      // ② 目標半径・速度制御スパイラル上昇 (SPIRAL)
      //    ・オプティカルフロー前進速度閉ループ (targetCircleRadiusM, targetCirclePeriodS) + ヨー角速度閉ループ制御
      //    ・1周（360度）旋回しながら、基準高度(80cm)から +spiralClimbCm (デフォルト +60cm -> 140cm) へ滑らかに上昇
      //    ・360度到達(予測ヨーブレーキ適用)で開始前Yawへ整定後、LOITER_HOVER へ安全復帰！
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

      if (isYawAligning) {
        if (runYawAlignToOriginStep(maneuverOriginAltCm)) {
          Serial.println("[SPIRAL] Yaw aligned -> Holding in LOITER_HOVER (no auto return-to-home)");
          uint16_t holdThr = computeThrottlePwmFromLidar(maneuverOriginAltCm, 0.0f);
          sendRcChannelsOverride(0, 0, holdThr, 0);
          changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
        }
        return;
      }

      // 予測ヨーブレーキ: 停止後の空走量 (角速度 * 0.235s) を差し引いた角度で旋回を止め、その後元のヨー角へ整定
      float yawBrakeLeadDeg = fabsf(attCircleTargetYawRate) * 0.235f;
      if (yawBrakeLeadDeg > 18.0f) yawBrakeLeadDeg = 18.0f;
      bool angleReached = (attCircleAccumYawDeg >= (360.0f - yawBrakeLeadDeg));
      bool timeExpired  = (elapsedMs >= attCircleDurationMs);

      if (angleReached || timeExpired) {
        if (angleReached) {
          Serial.print("[SPIRAL COMPLETE] Full spiral reached! Total Yaw=");
          Serial.print(attCircleAccumYawDeg, 1); Serial.print(" deg -> Aligning to origin Yaw...");
          Serial.print(" Final Alt="); Serial.print(maneuverOriginAltCm + spiralClimbCm, 1); Serial.println(" cm");
        } else {
          Serial.print("[SPIRAL TIMEOUT] Safety timeout reached. Total Yaw=");
          Serial.print(attCircleAccumYawDeg, 1); Serial.println(" deg -> Aligning to origin Yaw...");
        }
        maneuverOriginAltCm += spiralClimbCm;
        isYawAligning     = true;
        yawAlignStartMs   = millis();
        yawAlignSettledMs = 0;
        uint16_t holdThr  = computeThrottlePwmFromLidar(maneuverOriginAltCm, 0.0f);
        sendRcChannelsOverride(0, 0, holdThr, 0);
        return;
      }

      // --- 1. 目標半径・周期に基づく前進速度制御 (オプティカルフロー速度閉ループ) ---
      float periodAbsS = fabsf(targetCirclePeriodS);
      if (periodAbsS < 6.0f) periodAbsS = 6.0f;
      float targetSpeedMS = targetCircleRadiusM * ((2.0f * (float)M_PI) / periodAbsS);
      if (targetSpeedMS > 1.35f) targetSpeedMS = 1.35f;
      uint16_t pitchCmd = computePitchCmdFromTargetSpeed(targetSpeedMS);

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
      float climbRateCmS = spiralClimbCm / (360.0f / fabsf(attCircleTargetYawRate)); // 目標上昇速度 (デフォルト: 60cm/8s = 7.5cm/s)
      uint16_t rollCmd = 0; // Rollは非Override（プロポ介入即検知用）
      uint16_t thrCmd  = computeThrottlePwmFromLidar(currentTargetAltCm, climbRateCmS);

      sendRcChannelsOverride(rollCmd, pitchCmd, thrCmd, yawCmd);
      break;
    }

    case AutoState::MANEUVER_VERT_ELLIPSE: {
      const float periodSec = 10.0f;
      const float radiusYM  = 0.35f; // 左右振幅35cm (横幅70cm)
      const float radiusZCm = 30.0f; // 上下振幅30cm (基準80cm: 80cm -> 140cm)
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
      //    ・Phase 0 (往路): 前傾 attCircleTargetPitchDeg + ヨー +36deg/s で 180度半円前進 (約5秒)
      //    ・Phase 1 (頂点静止): Roll/Pitch/Yaw非Override + LiDAR高度維持で 1.5秒間空中で静止ホバリング
      //    ・Phase 2 (復路): 前傾 attCircleTargetPitchDeg + 逆向きヨー(-36deg/s) で 180度戻り、元の向きへ復帰！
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
        sendRcChannelsOverride(0, 0, holdThr, 0);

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
          sendRcChannelsOverride(0, 0, holdThr, 0);
          releaseRcOverride();
          changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
          return;
        }
      }

      // --- ピッチ姿勢制御 (attCircleTargetPitchDeg FF + 穏やかP補正, Iゲイン全廃) ---
      float curPitchDeg = pitchRad * 57.2957795f;
      float targetActualPitchDeg = -attCircleTargetPitchDeg;
      float pitchErrDeg = targetActualPitchDeg - curPitchDeg;

      float ffPitchPwm = attCircleTargetPitchDeg * 22.0f;
      float pTermPitch = 8.0f * (-pitchErrDeg);
      float pitchPwmOffset = 40.0f + ffPitchPwm + pTermPitch;
      if (pitchPwmOffset > 220.0f) pitchPwmOffset = 220.0f;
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
      // 目標半径・速度制御円旋回 (ATT_CIRCLE)
      // 1. 前進速度クローズドループ制御:
      //    targetCircleRadiusM と targetCirclePeriodS から目標接線速度を算出し、
      //    computePitchCmdFromTargetSpeed() (オプティカルフロー速度P+FF) で維持
      // 2. ヨー積算角クローズドループ制御:
      //    各周期のdYawをアンラップ積算し、目標角速度 (attCircleTargetYawRate) を追従
      // 3. 1周達成自動終了:
      //    予測ヨーブレーキ位置 (360度付近) または安全タイムアウト (attCircleDurationMs) 到達で
      //    開始前Yawへ整定 (runYawAlignToOriginStep) 後、LOITER_HOVER へ復帰
      // 4. LiDAR対地高度ロック (Rollは非Override):
      //    computeThrottlePwmFromLidar で目標高度 (TARGET_HOVER_ALT_CM = 80cm) を常時キープ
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

      if (isYawAligning) {
        if (runYawAlignToOriginStep((float)TARGET_HOVER_ALT_CM)) {
          Serial.println("[ATT_CIRCLE] Yaw aligned -> Holding in LOITER_HOVER (no auto return-to-home)");
          maneuverOriginAltCm = (float)TARGET_HOVER_ALT_CM;
          uint16_t holdThr = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
          sendRcChannelsOverride(0, 0, holdThr, 0);
          changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
        }
        return;
      }

      // --- 終了判定: 予測ヨーブレーキ (角速度 * 0.235s) を差し引いた角度で停止し、元のヨー角(360°)へ整定 ---
      float yawBrakeLeadDeg = fabsf(attCircleTargetYawRate) * 0.235f;
      if (yawBrakeLeadDeg > 18.0f) yawBrakeLeadDeg = 18.0f;
      bool angleReached = (attCircleAccumYawDeg >= (attCircleTargetAngleDeg - yawBrakeLeadDeg));
      bool timeExpired  = (elapsedMs >= attCircleDurationMs);

      if (angleReached || timeExpired) {
        if (angleReached) {
          Serial.print("[ATT_CIRCLE COMPLETE] Full circle reached! Total Yaw=");
          Serial.print(attCircleAccumYawDeg, 1); Serial.print(" deg in ");
          Serial.print(elapsedMs / 1000.0f, 2); Serial.println(" s -> Aligning to origin Yaw...");
        } else {
          Serial.print("[ATT_CIRCLE TIMEOUT] Safety timeout reached. Total Yaw=");
          Serial.print(attCircleAccumYawDeg, 1); Serial.println(" deg -> Aligning to origin Yaw...");
        }
        isYawAligning     = true;
        yawAlignStartMs   = millis();
        yawAlignSettledMs = 0;
        uint16_t holdThr = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
        sendRcChannelsOverride(0, 0, holdThr, 0); // 中立ブレーキ＆整定開始
        return;
      }

      // --- 1. 目標半径・周期に基づく前進速度制御 (オプティカルフロー速度閉ループ) ---
      float periodAbsS = fabsf(targetCirclePeriodS);
      if (periodAbsS < 6.0f) periodAbsS = 6.0f;
      float targetSpeedMS = targetCircleRadiusM * ((2.0f * (float)M_PI) / periodAbsS);
      if (targetSpeedMS > 1.35f) targetSpeedMS = 1.35f;
      uint16_t pitchCmd = computePitchCmdFromTargetSpeed(targetSpeedMS);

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

      // --- 3. ロール非Override（プロポ介入即検知）・高度LiDAR維持 ---
      uint16_t rollCmd = 0;
      uint16_t thrCmd  = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);

      sendRcChannelsOverride(rollCmd, pitchCmd, thrCmd, yawCmd);
      break;
    }

    case AutoState::MANEUVER_YAW_TEST: {
      // ==============================================================
      // ヨー精度検証実験 (YAW_TEST)
      // その場でホバリング (Roll/Pitch=0度姿勢指令, Thr=LiDAR 80cm維持)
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
        sendRcChannelsOverride(0, 0, holdThr, 0);
        releaseRcOverride();
        changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
        return;
      }

      // 出力送信: Roll=0(水平), Pitch=0(前後ゼロ), Thr=LiDAR高度, Yaw=1500+dYawCmd
      uint16_t thrCmd = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
      sendRcChannelsOverride(0, 0, thrCmd, (uint16_t)(1500 + dYawCmd));
      break;
    }

    case AutoState::MANEUVER_RETURN_ORIGIN: {
      // 開始原点 (0, 0, maneuverOriginAltCm) へ閉ループ位置制御で復帰
      float distToOrigin = trackPosition3D(0.0f, 0.0f, maneuverOriginAltCm, 0.0f, 0.0f, 0.0f);
      if (distToOrigin <= 0.12f) {
        if (returnSettledStartMs == 0) returnSettledStartMs = millis();
        if (millis() - returnSettledStartMs >= 400) {
          Serial.print("[RETURN COMPLETE] Returned to origin! err=");
          Serial.print(distToOrigin * 100.0f, 1); Serial.println(" cm -> LOITER_HOVER");
          uint16_t holdThr = computeThrottlePwmFromLidar(maneuverOriginAltCm, 0.0f);
          sendRcChannelsOverride(0, 0, holdThr, 0);
          releaseRcOverride();
          changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
          return;
        }
      } else {
        returnSettledStartMs = 0;
      }
      if (elapsedMs >= 6000) {
        Serial.print("[RETURN TIMEOUT] Holding in LOITER_HOVER. err=");
        Serial.print(distToOrigin * 100.0f, 1); Serial.println(" cm");
        uint16_t holdThr = computeThrottlePwmFromLidar(maneuverOriginAltCm, 0.0f);
        sendRcChannelsOverride(0, 0, holdThr, 0);
        releaseRcOverride();
        changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
        return;
      }
      break;
    }

    case AutoState::MANEUVER_FLIP: {
      // ==============================================================
      // ArduCopter 標準 FLIP (Mode 14) による自動宙返りシーケンス
      //   Phase 0: LOITER -> ALT_HOLD へ切替 (ArduCopter仕様: LOITERから直接FLIP不可)
      //   Phase 1: FLIP モード発動 (スロットル1500固定でドロップ防止、完了まで待機)
      //   Phase 2: ALT_HOLD で 0.8秒 水平整定 -> FlowQual良好なら LOITER_HOVER へ復帰
      // ==============================================================
      uint32_t now = millis();
      uint32_t phaseMs = now - flipPhaseStartMs;

      if (flipPhase == 0) {
        // ALT_HOLD 切替＆水平・中立スロットル保持
        sendRcChannelsOverride(0, 0, 1500, 0);
        if ((fcCustomMode == COPTER_MODE_ALT_HOLD && phaseMs >= 200) || phaseMs >= 500) {
          Serial.println("[FLIP] ALT_HOLD ready -> Engaging COPTER_MODE_FLIP (Mode 14)!");
          setFlightMode(COPTER_MODE_FLIP, "FLIP");
          flipPhase = 1;
          flipPhaseStartMs = now;
          flipModeEntered = false;
        }
      } else if (flipPhase == 1) {
        sendRcChannelsOverride(0, 0, 1500, 0);
        if (fcCustomMode == COPTER_MODE_FLIP) {
          flipModeEntered = true;
        }
        bool flipCompleted = (flipModeEntered && fcCustomMode != COPTER_MODE_FLIP && phaseMs >= 300);
        bool flipTimeout   = (phaseMs >= 3000);
        if (flipCompleted || flipTimeout) {
          if (flipCompleted) {
            Serial.println("[FLIP] Flip completed! Stabilizing in ALT_HOLD for 0.8s...");
          } else {
            Serial.println("[FLIP] Flip timeout/rejected -> Recovering in ALT_HOLD...");
            setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
          }
          flipPhase = 2;
          flipPhaseStartMs = now;
        }
      } else {
        // Phase 2: 水平整定 (LiDAR高度維持)
        uint16_t holdThr = computeThrottlePwmFromLidar(flipReturnAltCm, 0.0f);
        sendRcChannelsOverride(0, 0, holdThr, 0);
        if (phaseMs >= 800) {
          if (flowQuality >= 35) {
            Serial.println("[FLIP] Recovery settled -> Returning to LOITER_HOVER.");
            setFlightMode(COPTER_MODE_LOITER, "LOITER");
            changeState(AutoState::LOITER_HOVER, "LOITER_HOVER");
          } else {
            Serial.println("[FLIP] Low FlowQual after flip -> Releasing to Pilot in ALT_HOLD.");
            releaseRcOverride();
            setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
            changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
          }
        }
      }
      break;
    }

    case AutoState::SHOW_FULL_SEQUENCE: {
      executeFullShowSequence();
      break;
    }

    default:
      break;
  }
}

// ==============================================================================
// ★ 本番フル自動ドローンショー シーケンス実行関数 (121.03秒 最終確定版)
// ==============================================================================
static const float SHOW_GEOFENCE_SOFT_M = 1.45f; // この半径を超えたら原点方向へ引き戻し開始
static const float SHOW_GEOFENCE_HARD_M = 1.75f; // この半径に達したら旋回を止めて原点へ戻す

void applyShowGeofence(uint16_t &rollCmd, uint16_t &pitchCmd, uint16_t &yawCmd)
{
  if (!posFresh() || !isfinite(localX) || !isfinite(localY)) return;

  float dx = homeOriginX - localX;
  float dy = homeOriginY - localY;
  float distFromHome = sqrtf(dx * dx + dy * dy);
  if (distFromHome <= SHOW_GEOFENCE_SOFT_M) return;

  float bodyFwd   =  dx * cosf(actualYawRad) + dy * sinf(actualYawRad);
  float bodyRight = -dx * sinf(actualYawRad) + dy * cosf(actualYawRad);
  float ux = bodyFwd / distFromHome;
  float uy = bodyRight / distFromHome;

  float pullSpeedMS = constrain((distFromHome - SHOW_GEOFENCE_SOFT_M) * 1.2f, 0.15f, 0.55f);
  int16_t pullPitch = (int16_t)(ux * pullSpeedMS * VEL_TO_PWM_XY);
  if (fabsf(ux) > 0.10f) pullPitch += (ux > 0.0f) ? LOITER_STICK_DZ_US : -LOITER_STICK_DZ_US;
  int16_t pullRoll = (int16_t)(uy * pullSpeedMS * VEL_TO_PWM_XY);
  if (fabsf(uy) > 0.10f) pullRoll += (uy > 0.0f) ? LOITER_STICK_DZ_US : -LOITER_STICK_DZ_US;

  pullPitch = constrain(pullPitch, -MAX_MANEUVER_HORIZ_PWM, MAX_MANEUVER_HORIZ_PWM);
  pullRoll  = constrain(pullRoll,  -MAX_MANEUVER_HORIZ_PWM, MAX_MANEUVER_HORIZ_PWM);

  uint16_t homeRoll  = (uint16_t)(1500 + pullRoll);
  uint16_t homePitch = (uint16_t)(1500 - pullPitch);

  if (distFromHome >= SHOW_GEOFENCE_HARD_M) {
    rollCmd  = homeRoll;
    pitchCmd = homePitch;
    yawCmd   = 0;
  } else {
    float w = constrain((distFromHome - SHOW_GEOFENCE_SOFT_M) / (SHOW_GEOFENCE_HARD_M - SHOW_GEOFENCE_SOFT_M), 0.0f, 1.0f);
    float basePitch = (pitchCmd == 0) ? 1500.0f : (float)pitchCmd;
    rollCmd  = (uint16_t)(1500 + (int16_t)((float)pullRoll * w));
    pitchCmd = (uint16_t)(basePitch * (1.0f - w) + (float)homePitch * w);
  }
}

void runShowCircleStep(float startAltCm, float climbCm, float periodS, float radiusM,
                       uint32_t phaseElapsedMs, float dir = 1.0f, bool reversePitch = false)
{
  float curYawRad = actualYawRad;
  float dYawStepRad = curYawRad - attCirclePrevYawRad;
  while (dYawStepRad > (float)M_PI)  dYawStepRad -= 2.0f * (float)M_PI;
  while (dYawStepRad < -(float)M_PI) dYawStepRad += 2.0f * (float)M_PI;
  attCirclePrevYawRad = curYawRad;
  attCircleAccumYawDeg += dYawStepRad * 57.2957795f;

  float absProgressDeg = attCircleAccumYawDeg * dir; // dir=+1: 時計回り, dir=-1: 反時計回り
  if (absProgressDeg < 0.0f) absProgressDeg = 0.0f;

  float yawRateDegS = 360.0f / fmaxf(1.0f, periodS);
  float yawBrakeLeadDeg = yawRateDegS * 0.22f;
  if (!isYawAligning && absProgressDeg >= (360.0f - yawBrakeLeadDeg)) {
    isYawAligning = true;
    yawAlignStartMs = millis();
    yawAlignSettledMs = 0;
  }

  if (isYawAligning) {
    runYawAlignToOriginStep(startAltCm + climbCm);
    return;
  }

  float targetSpeedMS = (2.0f * (float)M_PI * radiusM) / fmaxf(1.0f, periodS);
  uint16_t pitchCmd = computePitchCmdFromTargetSpeed(targetSpeedMS, reversePitch);

  float tSec = (float)phaseElapsedMs / 1000.0f;
  float idealProgressDeg = yawRateDegS * tSec;
  float yawProgressErr = idealProgressDeg - absProgressDeg;
  float ffYawPwm = yawRateDegS * 2.3f;
  float pYawPwm  = 2.0f * yawProgressErr;
  float yawOffset = constrain(38.0f + ffYawPwm + pYawPwm, 25.0f, 180.0f);
  uint16_t yawCmd = (dir >= 0.0f) ? (uint16_t)(1500.0f + yawOffset) : (uint16_t)(1500.0f - yawOffset);

  float progress = constrain(absProgressDeg / 360.0f, 0.0f, 1.0f);
  float currentTargetAltCm = startAltCm + climbCm * progress;
  float ffVelUpCmS = (climbCm / fmaxf(1.0f, periodS)) * (climbCm >= 0.0f ? 1.5f : 1.0f);
  uint16_t thrCmd = computeThrottlePwmFromLidar(currentTargetAltCm, ffVelUpCmS);

  uint16_t rollCmd = 0;
  applyShowGeofence(rollCmd, pitchCmd, yawCmd);
  sendRcChannelsOverride(rollCmd, pitchCmd, thrCmd, yawCmd);
}

void executeFullShowSequence()
{
  uint32_t now = millis();
  uint32_t showElapsedMs = now - showStartMs;
  uint32_t elapsedMs = now - showPhaseStartMs;
  float tSec = (float)elapsedMs / 1000.0f;

  switch (showPhase) {
    case ShowPhase::SHOW_WAIT_GROUND: {
      // 0〜8.52秒待機用フェーズ (通常SHOWコマンド時は8.518秒同期でSHOW_TAKEOFF/HOVER_1へ直接移行)
      releaseRcOverride();
      if (showElapsedMs >= 8520) {
        Serial.println("[SHOW 8.52s] Takeoff Climb to 80cm");
        captureRcBaseline();
        flowTakeoffEngaged = false;
        setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
        showPhase = ShowPhase::SHOW_TAKEOFF;
        showPhaseStartMs = now;
      }
      break;
    }

    case ShowPhase::SHOW_TAKEOFF: {
      // 8.52〜16.70秒前半: 離陸上昇 (目標高度80cm)
      float curTrueAltCm = (float)distanceCm * cosf(rollRad) * cosf(pitchRad);
      if (distanceCm < 25) {
        sendRcThrottleOverride(takeoffThrottlePwm);
      } else {
        float ffTakeoffCmS = constrain(((float)TARGET_HOVER_ALT_CM - curTrueAltCm) * 0.45f, 0.0f, 18.0f);
        uint16_t climbThrPwm = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, ffTakeoffCmS);
        sendRcThrottleOverride(climbThrPwm);
      }

      if (!flowTakeoffEngaged && distanceCm >= FLOW_TAKEOFF_ENGAGE_ALT_CM && flowQuality >= FLOW_TAKEOFF_MIN_QUALITY) {
        flowTakeoffEngaged = true;
        Serial.println("[SHOW FLOW ASSIST] Engaging LOITER during climb!");
        setFlightMode(COPTER_MODE_LOITER, "LOITER");
      }

      if (showElapsedMs >= 16700) {
        captureRcBaseline();
        setFlightMode(COPTER_MODE_LOITER, "LOITER");
        captureManeuverOrigin();
        targetCircleRadiusM = 1.0f;
        targetCirclePeriodS = 16.36f;
        attCirclePitchIntegral = 0.0f;
        isYawAligning = false;
        Serial.println("[SHOW 16.70s] Starting Circle (R=1.0m, 16.36s, 80cm)");
        showPhase = ShowPhase::SHOW_ATT_CIRCLE;
        showPhaseStartMs = now;
      } else if (curTrueAltCm >= (float)(TARGET_HOVER_ALT_CM - 6) && elapsedMs >= 1200) {
        Serial.println("[SHOW] Reached 80cm -> Hover until 16.70s");
        captureRcBaseline();
        setFlightMode(COPTER_MODE_LOITER, "LOITER");
        showPhase = ShowPhase::SHOW_HOVER_1;
        showPhaseStartMs = now;
      } else if (elapsedMs >= TAKEOFF_TIMEOUT_MS) {
        Serial.println("[SHOW TIMEOUT] Takeoff climb timeout. Holding in LOITER.");
        releaseRcOverride();
        setFlightMode(COPTER_MODE_LOITER, "LOITER");
        changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
      }
      break;
    }

    case ShowPhase::SHOW_HOVER_1: {
      // 8.52〜16.70秒後半: 80cmホバリング
      uint16_t holdThr = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
      sendRcChannelsOverride(0, 0, holdThr, 0);

      if (showElapsedMs >= 16700) {
        Serial.println("[SHOW 16.70s] Starting Circle (R=1.0m, 16.36s, 80cm)");
        captureManeuverOrigin();
        targetCircleRadiusM = 1.0f;
        targetCirclePeriodS = 16.36f;
        attCirclePitchIntegral = 0.0f;
        isYawAligning = false;
        showPhase = ShowPhase::SHOW_ATT_CIRCLE;
        showPhaseStartMs = now;
      }
      break;
    }

    case ShowPhase::SHOW_ATT_CIRCLE: {
      // 16.70〜33.06秒: 円旋回 (R=1.0m, 16.36秒1周, 高度80cm)
      runShowCircleStep(80.0f, 0.0f, 16.36f, 1.0f, elapsedMs, 1.0f);
      if (showElapsedMs >= 33060) {
        Serial.println("[SHOW 33.06s] Starting Ascending Spiral (80cm -> 140cm, 16.37s)");
        captureManeuverOrigin();
        attCirclePitchIntegral = 0.0f;
        isYawAligning = false;
        showPhase = ShowPhase::SHOW_SPIRAL;
        showPhaseStartMs = now;
      }
      break;
    }

    case ShowPhase::SHOW_SPIRAL: {
      // 33.06〜49.43秒: らせん上昇・前半/後半 (80cm -> 140cm, 目標R=1.25mで実測約1.0m, 16.37秒1周)
      runShowCircleStep(80.0f, 60.0f, 16.37f, 1.25f, elapsedMs, 1.0f);
      if (showElapsedMs >= 49430) {
        Serial.println("[SHOW 49.43s] Stationary Hover for Glockenspiel & Blue Glow (49.43-65.79s)");
        maneuverOriginAltCm = 140.0f;
        isYawAligning = false;
        showPhase = ShowPhase::SHOW_HOVER_GLOCK;
        showPhaseStartMs = now;
      }
      break;
    }

    case ShowPhase::SHOW_HOVER_GLOCK: {
      // 49.43〜65.79秒: ホーム原点へゆっくり戻しつつホバリングしてLEDで魅せる
      maneuverOriginX = homeOriginX;
      maneuverOriginY = homeOriginY;
      trackPosition3D(0.0f, 0.0f, 140.0f, 0.0f, 0.0f, 0.0f);

      if (showElapsedMs >= 65790) {
        Serial.print("[SHOW 65.79s] Starting Act (65.79-82.15s) Pattern ");
        Serial.println(showPatternMode);
        captureManeuverOrigin();
        maneuverOriginAltCm = 140.0f;
        attCirclePitchIntegral = 0.0f;
        isYawAligning = false;
        showPhase = ShowPhase::SHOW_CIRCLE_2;
        showPhaseStartMs = now;
      }
      break;
    }

    case ShowPhase::SHOW_CIRCLE_2: {
      // 65.79〜82.15秒 (16.36秒): パターン1 / 2 / 3
      const float durS = 16.36f;
      const float halfS = 8.18f;
      if (showPatternMode == 2) {
        // パターン2: 垂直平面のsin波を2波長進む (65.79-73.97s) -> 折り返してsin波を2波長進む (73.97-82.15s)
        const float spanRightM = 0.90f; // 横移動幅 0.9m
        const float waveAmpCm  = 24.0f; // 上下振幅 +/-24cm (140cm基準)
        float targetRight = 0.0f, ffRight = 0.0f;
        float u = 0.0f;
        if (tSec < halfS) {
          u = constrain(tSec / halfS, 0.0f, 1.0f);
          targetRight = spanRightM * 0.5f * (1.0f - cosf((float)M_PI * u));
          ffRight     = spanRightM * 0.5f * ((float)M_PI / halfS) * sinf((float)M_PI * u);
        } else {
          u = constrain((tSec - halfS) / halfS, 0.0f, 1.0f);
          targetRight = spanRightM * 0.5f * (1.0f + cosf((float)M_PI * u));
          ffRight     = -spanRightM * 0.5f * ((float)M_PI / halfS) * sinf((float)M_PI * u);
        }
        // 半区間ごとに2波長 (4*pi*u)
        float omegaZ = 4.0f * (float)M_PI / halfS;
        float phaseZ = 4.0f * (float)M_PI * u;
        float targetAlt = 140.0f + waveAmpCm * sinf(phaseZ);
        float ffUpCmS   = waveAmpCm * omegaZ * cosf(phaseZ);
        trackPosition3D(0.0f, targetRight, targetAlt, 0.0f, ffRight, ffUpCmS);
      } else if (showPatternMode == 3) {
        // パターン3: 垂直平面の8の字・前半 (65.79-73.97s) / 後半 (73.97-82.15s)
        const float radiusYM  = 0.65f; // 左右振幅 65cm (横幅 1.3m)
        const float radiusZCm = 26.0f; // 上下振幅 26cm (高さ 52cm)
        float omega = 2.0f * (float)M_PI / durS;
        float theta = omega * constrain(tSec, 0.0f, durS);
        float targetRight = radiusYM * sinf(theta);
        float targetAlt   = 140.0f + radiusZCm * sinf(2.0f * theta);
        float ffRight     = radiusYM * omega * cosf(theta);
        float ffUpCmS     = radiusZCm * (2.0f * omega) * cosf(2.0f * theta);
        trackPosition3D(0.0f, targetRight, targetAlt, 0.0f, ffRight, ffUpCmS);
      } else {
        // パターン1 (デフォルト): 16秒円旋回の前半・後半 (R=1.0m, 16.36秒1周, 高度140cm)
        runShowCircleStep(140.0f, 0.0f, durS, 1.0f, elapsedMs, 1.0f);
      }

      if (showElapsedMs >= 82150) {
        Serial.println("[SHOW 82.15s] Starting 8s Circle CW (82.15-90.335s)");
        captureManeuverOrigin();
        maneuverOriginAltCm = 140.0f;
        attCirclePitchIntegral = 0.0f;
        isYawAligning = false;
        showPhase = ShowPhase::SHOW_CIRCLE_3_CW;
        showPhaseStartMs = now;
      }
      break;
    }

    case ShowPhase::SHOW_CIRCLE_3_CW: {
      // 82.15〜90.335秒 (8.185秒): 8秒円旋回・時計回りに1周 (R=1.0m, 高度140cm)
      runShowCircleStep(140.0f, 0.0f, 8.185f, 1.0f, elapsedMs, 1.0f);
      if (showElapsedMs >= 90335) {
        Serial.println("[SHOW 90.335s] Starting 8s Circle CCW (90.335-98.52s)");
        captureManeuverOrigin();
        maneuverOriginAltCm = 140.0f;
        attCirclePitchIntegral = 0.0f;
        isYawAligning = false;
        showPhase = ShowPhase::SHOW_CIRCLE_3_CCW;
        showPhaseStartMs = now;
      }
      break;
    }

    case ShowPhase::SHOW_CIRCLE_3_CCW: {
      // 90.335〜98.52秒 (8.185秒): 後退(バック)+左ヨーによる同一円上の反時計回り1周 (R=1.0m, 高度140cm)
      runShowCircleStep(140.0f, 0.0f, 8.185f, 1.0f, elapsedMs, -1.0f, true);
      if (showElapsedMs >= 98520) {
        Serial.println("[SHOW 98.52s] Starting Descending Spiral (140cm -> 55cm, 16.36s)");
        captureManeuverOrigin();
        maneuverOriginAltCm = 140.0f;
        attCirclePitchIntegral = 0.0f;
        isYawAligning = false;
        showPhase = ShowPhase::SHOW_SPIRAL_DOWN;
        showPhaseStartMs = now;
      }
      break;
    }

    case ShowPhase::SHOW_SPIRAL_DOWN: {
      // 98.52〜114.88秒 (16.36秒): らせん降下 (140cm -> 55cm, 目標R=1.25mで実測約1.0m, 16.36秒1周)
      runShowCircleStep(140.0f, -85.0f, 16.36f, 1.25f, elapsedMs, 1.0f);
      if (showElapsedMs >= 114880) {
        Serial.println("[SHOW 114.88s] Controlled Landing to Touchdown");
        setFlightMode(COPTER_MODE_LAND, "LAND");
        releaseRcOverride();
        showPhase = ShowPhase::SHOW_LANDING;
        showPhaseStartMs = now;
      }
      break;
    }

    case ShowPhase::SHOW_LANDING: {
      // 114.88〜120.03秒: 着陸降下・接地検知
      setFlightMode(COPTER_MODE_LAND, "LAND");
      releaseRcOverride();

      if ((distanceCm > 0 && distanceCm <= TOUCHDOWN_ALT_CM) || showElapsedMs >= 120030) {
        Serial.println("[SHOW 120.03s] Touchdown / Disarm -> Ground Stationary & LED Off");
        sendDisarm();
        showPhase = ShowPhase::SHOW_COMPLETE;
        showPhaseStartMs = now;
      }
      break;
    }

    case ShowPhase::SHOW_COMPLETE: {
      // 120.03〜121.03秒+: 地上で静止・DISARM・約120.03秒から消灯
      releaseRcOverride();
      sendDisarm();
      if (showElapsedMs >= 121200) {
        changeState(AutoState::TOUCHDOWN_DISARM, "TOUCHDOWN_DISARM");
      }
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
      (millis() - stateStartedMs >= 100)) {
    // 1. スティック介入判定
    // ※ 本番SHOWのホバリング中 (SHOW_HOVER_1 / SHOW_HOVER_GLOCK) は位置ズレ修正のスティック操作を許可し、
    //    赤点滅(ABORT)にせずショー＆LEDを継続する (緊急停止はCH6 OFFで即発動)
    bool isShowHover = (currentState == AutoState::SHOW_FULL_SEQUENCE) &&
                       (showPhase == ShowPhase::SHOW_HOVER_1 || showPhase == ShowPhase::SHOW_HOVER_GLOCK);
    if (isShowHover) {
      stickInterventionCount = 0;
    } else if (checkStickIntervention()) {
      Serial.println("[SAFETY OVERRIDE] Pilot moved stick! Aborting auto flight -> Releasing control to Pilot in LOITER.");
      releaseRcOverride();
      setFlightMode(COPTER_MODE_LOITER, "LOITER");
      changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
      return;
    }
    // 2. 姿勢異常ガード（RollまたはPitchが25度超の過大傾斜を検知した場合、ESC脱調・接触と判断して即座にOverride解除）
    //    ※ 宙返り(MANEUVER_FLIP)実行中のみ除外
    float rollDegAbs = fabsf(rollRad) * 57.2957795f;
    float pitchDegAbs = fabsf(pitchRad) * 57.2957795f;
    if (currentState != AutoState::MANEUVER_FLIP && (rollDegAbs > 25.0f || pitchDegAbs > 25.0f)) {
      Serial.print("[CRITICAL SAFETY] Extreme tilt angle detected! Roll=");
      Serial.print(rollDegAbs, 1); Serial.print(" deg, Pitch="); Serial.print(pitchDegAbs, 1);
      Serial.println(" deg -> Emergency release of RC override to LOITER!");
      releaseRcOverride();
      setFlightMode(COPTER_MODE_LOITER, "LOITER");
      changeState(AutoState::ABORT_MANUAL_OVERRIDE, "ABORT_MANUAL_OVERRIDE");
      return;
    }

    // 3. 低FlowQualityフェイルセーフ: FlowQual < 25 が1.0秒継続したら ALT_HOLD で2秒水平静止 -> LAND 自動着陸
    bool canFlowFs = (distanceCm >= 25) &&
                     (currentState != AutoState::MANEUVER_FLIP) &&
                     (currentState == AutoState::LOITER_HOVER || isManeuverState(currentState)) &&
                     !(currentState == AutoState::SHOW_FULL_SEQUENCE &&
                       (showPhase == ShowPhase::SHOW_WAIT_GROUND ||
                        showPhase == ShowPhase::SHOW_LANDING ||
                        showPhase == ShowPhase::SHOW_COMPLETE));
    if (canFlowFs && lastFlowMs > 0 && flowQuality < 25) {
      if (lowFlowStartMs == 0) {
        lowFlowStartMs = millis();
      } else if (!flowFailsafeHoverActive && (millis() - lowFlowStartMs >= 1000)) {
        flowFailsafeHoverActive = true;
        flowFailsafeStartMs = millis();
        flowFailsafeAltCm = constrain((float)distanceCm * cosf(rollRad) * cosf(pitchRad), 40.0f, (float)MAX_SAFE_ALT_CM);
        Serial.println("[SAFETY FLOW_FS] FlowQual < 25 for 1.0s! Switching to ALT_HOLD hover (2.0s) -> LAND.");
        setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD_FLOW_FS");
        sendRcChannelsOverride(0, 0, computeThrottlePwmFromLidar(flowFailsafeAltCm, 0.0f), 0);
      }
    } else if (!flowFailsafeHoverActive) {
      lowFlowStartMs = 0;
    }
  }

  if (flowFailsafeHoverActive) {
    if (millis() - lastThrottleSendMs >= 100) {
      lastThrottleSendMs = millis();
      uint16_t holdThr = computeThrottlePwmFromLidar(flowFailsafeAltCm, 0.0f);
      sendRcChannelsOverride(0, 0, holdThr, 0);
    }
    if (millis() - flowFailsafeStartMs >= 2000) {
      Serial.println("[SAFETY FLOW_FS] 2.0s ALT_HOLD complete -> Auto LAND.");
      flowFailsafeHoverActive = false;
      lowFlowStartMs = 0;
      pendingManeuver = AutoState::STANDBY_GROUND;
      releaseRcOverride();
      setFlightMode(COPTER_MODE_LAND, "LAND");
      changeState(AutoState::CONTROLLED_DESCENT, "CONTROLLED_DESCENT");
    }
    return;
  }

  switch (currentState) {
    case AutoState::STANDBY_GROUND:
      // ※ 本番SHOWの「0〜8.518秒地上待機」を確実に行うため、CH6 ONのみでの自動離陸は行わず
      //    GCSからの TAKEOFF または SHOW コマンドを待機する (飛行中のCH6 OFF緊急介入は有効)
      break;

    case AutoState::TAKEOFF_CLIMB: {
      // LiDAR対地高度に基づく閉ループ連続上昇制御
      if (millis() - lastThrottleSendMs >= 100) {
        lastThrottleSendMs = millis();
        if (distanceCm < 25) {
          // 地上付近 (0〜25cm): 確実に浮上させるため takeoffThrottlePwm
          sendRcThrottleOverride(takeoffThrottlePwm);
        } else {
          // 25cm以上: 目標高度(TARGET_HOVER_ALT_CM=80cm)に向けてLiDAR閉ループ制御で減速収束！
          float curAltCm = (float)distanceCm * cosf(rollRad) * cosf(pitchRad);
          float ffTakeoffCmS = constrain(((float)TARGET_HOVER_ALT_CM - curAltCm) * 0.45f, 0.0f, 18.0f);
          uint16_t climbThrPwm = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, ffTakeoffCmS);
          sendRcThrottleOverride(climbThrPwm);
        }
      }

      if (!flowTakeoffEngaged && distanceCm >= FLOW_TAKEOFF_ENGAGE_ALT_CM && flowQuality >= FLOW_TAKEOFF_MIN_QUALITY) {
        flowTakeoffEngaged = true;
        Serial.println("[FLOW ASSIST] Engaging LOITER during climb!");
        setFlightMode(COPTER_MODE_LOITER, "LOITER");
      }

      // 真の鉛直高度が目標80cm付近 (74cm以上) に到達・整定したらLOITER_HOVERへ
      float curTrueAltCm = (float)distanceCm * cosf(rollRad) * cosf(pitchRad);
      if (curTrueAltCm >= (float)(TARGET_HOVER_ALT_CM - 6) && (millis() - stateStartedMs >= 1200)) {
        Serial.print("[ALT REACHED] True Alt = "); Serial.print(curTrueAltCm, 1);
        Serial.println(" cm! Target 80cm reached -> Holding altitude in LOITER_HOVER...");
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
      // 水平・ヨー中立でArduCopterのオプティカルフローLOITERに位置を保持させつつ、
      // 高度はXIAOがLiDAR PI閉ループ制御で目標高度(80cm)に収束・固定し続ける！
      if (millis() - lastThrottleSendMs >= 100) {
        lastThrottleSendMs = millis();
        uint16_t hoverThr = computeThrottlePwmFromLidar((float)TARGET_HOVER_ALT_CM, 0.0f);
        sendRcChannelsOverride(0, 0, hoverThr, 0);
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
    case AutoState::MANEUVER_RETURN_ORIGIN:
    case AutoState::MANEUVER_FLIP:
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
      localVx = pos.vx; localVy = pos.vy;
      lastPositionMs = millis();
      break;
    }
    case MAVLINK_MSG_ID_DISTANCE_SENSOR: {
      mavlink_distance_sensor_t dist;
      mavlink_msg_distance_sensor_decode(&msg, &dist);
      // 高度1m付近での瞬間0cmドロップアウトをゼロ次ホールドで除去 (飛行中は1200msまで維持)
      uint32_t rangeHoldMs = (distanceCm > 30) ? 1200 : 500;
      if (dist.current_distance > 0) {
        distanceCm = dist.current_distance;
        lastRangeMs = millis();
      } else if (millis() - lastRangeMs >= rangeHoldMs || distanceCm <= 15) {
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

  init_esb_radio();
  Serial.println("=== 2.4GHz ESB Radio Ready (2477MHz, +8dBm, 1Mbps) ===");

  Serial.println("=== XIAO DroneShow ESB Controller Ready ===");
}

String lastRxCmd = "";
uint32_t lastRxCmdMs = 0;

void loop()
{
  if (NRF_RADIO->EVENTS_END) {
    NRF_RADIO->EVENTS_END = 0;
    if (NRF_RADIO->CRCSTATUS == 1) {
      uint8_t rlen = esb_rx_packet[0];
      if (rlen > 0 && rlen <= 128) {
        char cmdbuf[130];
        memcpy(cmdbuf, &esb_rx_packet[1], rlen);
        cmdbuf[rlen] = '\0';
        String cmd = String(cmdbuf);
        cmd.trim(); cmd.toUpperCase();
        int colonIdx = cmd.indexOf(':');
        if (colonIdx > 0 && !cmd.startsWith("CMD:")) {
          cmd = cmd.substring(0, colonIdx);
        }
        // バースト再送された同一コマンドの重複実行を防止 (80ms以内の同一コマンドをスキップ)
        if (cmd == lastRxCmd && (millis() - lastRxCmdMs < 80)) {
          NRF_RADIO->TASKS_START = 1;
          return;
        }
        lastRxCmd = cmd;
        lastRxCmdMs = millis();
        Serial.print("[ESB CMD] Received: "); Serial.println(cmd);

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
        Serial.println("[ESB CMD REJECT] Please ARM drone first before TAKEOFF!");
      } else if (!isSwitchTriggerOn()) {
        // 安全インターロック：プロポのCH6がONになっていない場合、PCからのTAKEOFFを安全のため拒絶
        Serial.println("[SAFETY INTERLOCK] RC CH6 Switch must be ON (Auto Flight Mode) to allow TAKEOFF!");
      } else {
        switchWasOn = true;
        captureRcBaseline();
        setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
        changeState(AutoState::TAKEOFF_CLIMB, "TAKEOFF_CLIMB");
      }
    } else if (cmd == "FLIP" || cmd == "CMD:FLIP") {
      if (!fcArmed()) {
        Serial.println("[FLIP REJECT] Please ARM drone first!");
      } else if (!isSwitchTriggerOn()) {
        Serial.println("[SAFETY INTERLOCK] RC CH6 Switch must be ON to allow FLIP!");
      } else if (distanceCm < 120) {
        Serial.print("[FLIP REJECT] Altitude too low ("); Serial.print(distanceCm);
        Serial.println(" cm). Climb to >= 120 cm before FLIP!");
      } else {
        pendingManeuver = AutoState::STANDBY_GROUND;
        flipPhase = 0;
        flipPhaseStartMs = millis();
        flipModeEntered = false;
        flipReturnAltCm = constrain((float)distanceCm * cosf(rollRad) * cosf(pitchRad), 100.0f, (float)MAX_SAFE_ALT_CM);
        Serial.print("[CMD] FLIP accepted at alt="); Serial.print(distanceCm); Serial.println(" cm -> Switching to ALT_HOLD...");
        setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
        sendRcChannelsOverride(0, 0, 1500, 0);
        changeState(AutoState::MANEUVER_FLIP, "MANEUVER_FLIP");
      }
    } else if (cmd == "DISARM" || cmd == "EMERGENCY_DISARM" || cmd == "EMERGENCY") {
      pendingManeuver = AutoState::STANDBY_GROUND;
      releaseRcOverride();
      sendDisarm();
      changeState(AutoState::TOUCHDOWN_DISARM, "TOUCHDOWN_DISARM");
    }
    else if (cmd == "SHOW" || cmd == "SHOW1" || cmd == "SHOW2" || cmd == "SHOW3" ||
             cmd == "CMD:SHOW" || cmd == "CMD:SHOW1" || cmd == "CMD:SHOW2" || cmd == "CMD:SHOW3" ||
             cmd == "START_SHOW" || cmd == "FULL_SHOW") {
      // ★ 本番フル自動ドローンショー 開始コマンド (曲開始8.52秒後の離陸ボタン押下で即離陸し、121.03秒タイムラインへ完全同期)
      if (!fcArmed()) {
        Serial.println("[SHOW REJECT] Please ARM drone first before starting show!");
      } else if (!isSwitchTriggerOn()) {
        Serial.println("[SAFETY INTERLOCK] RC CH6 Switch must be ON (Auto Flight Mode) to allow SHOW!");
      } else {
        if (cmd.endsWith("2")) showPatternMode = 2;
        else if (cmd.endsWith("3")) showPatternMode = 3;
        else showPatternMode = 1;

        switchWasOn = true;
        captureRcBaseline();
        uint32_t now = millis();
        showStartMs = now - (uint32_t)(LedShow::kLedStart * 1000.0 + 0.5); // 曲開始8.518秒(8カウント明け)を起点に同期
        showPhaseStartMs = now;
        if (currentState == AutoState::STANDBY_GROUND || distanceCm < 30) {
          flowTakeoffEngaged = false;
          setFlightMode(COPTER_MODE_ALT_HOLD, "ALT_HOLD");
          showPhase = ShowPhase::SHOW_TAKEOFF;
        } else {
          setFlightMode(COPTER_MODE_LOITER, "LOITER");
          showPhase = ShowPhase::SHOW_HOVER_1;
        }
        changeState(AutoState::SHOW_FULL_SEQUENCE, "SHOW_FULL_SEQUENCE");
        Serial.print("[SHOW] ★★★ Show Takeoff STARTED at 8.52s sync (121.03s Final, Pattern ");
        Serial.print(showPatternMode);
        Serial.println(") ★★★");
      }
    }
    else if (cmd == "CIRCLE" || cmd == "CMD:HCIRCLE") {
      // 目標半径制御 円旋回: デフォルト 半径1.0m, 1周8秒
      targetCircleRadiusM     = 1.0f;
      targetCirclePeriodS     = 8.0f;
      attCircleTargetYawRate  = 360.0f / targetCirclePeriodS;
      attCircleTargetAngleDeg = 360.0f;
      attCircleDurationMs     = 12000;
      attCirclePitchIntegral  = 0.0f;
      attCirclePrevYawRad     = actualYawRad;
      attCircleAccumYawDeg    = 0.0f;
      startOrQueueManeuver(AutoState::MANEUVER_ATT_CIRCLE, "MANEUVER_ATT_CIRCLE");
    } else if (cmd.startsWith("SPIRAL") || cmd.startsWith("CMD:SPIRAL")) {
      // 目標半径制御 スパイラル上昇: "SPIRAL <半径m> <1周秒s> <上昇cm>" (デフォルト: 1.0m, 8秒, 60cm)
      targetCircleRadiusM     = 1.0f;
      targetCirclePeriodS     = 8.0f;
      attCircleTargetAngleDeg = 360.0f;
      spiralClimbCm           = 60.0f;

      int firstSpace = cmd.indexOf(' ');
      if (firstSpace > 0) {
        int secondSpace = cmd.indexOf(' ', firstSpace + 1);
        int thirdSpace  = (secondSpace > 0) ? cmd.indexOf(' ', secondSpace + 1) : -1;
        if (secondSpace > 0) {
          targetCircleRadiusM = cmd.substring(firstSpace + 1, secondSpace).toFloat();
          if (thirdSpace > 0) {
            targetCirclePeriodS = cmd.substring(secondSpace + 1, thirdSpace).toFloat();
            spiralClimbCm       = cmd.substring(thirdSpace + 1).toFloat();
          } else {
            targetCirclePeriodS = cmd.substring(secondSpace + 1).toFloat();
          }
        } else {
          targetCircleRadiusM = cmd.substring(firstSpace + 1).toFloat();
        }
      }
      if (targetCircleRadiusM < 0.3f) targetCircleRadiusM = 0.3f;
      if (targetCircleRadiusM > 2.5f) targetCircleRadiusM = 2.5f;
      if (fabsf(targetCirclePeriodS) < 6.0f) targetCirclePeriodS = (targetCirclePeriodS < 0.0f) ? -6.0f : 6.0f;
      if (fabsf(targetCirclePeriodS) > 30.0f) targetCirclePeriodS = (targetCirclePeriodS < 0.0f) ? -30.0f : 30.0f;

      attCircleTargetYawRate = 360.0f / targetCirclePeriodS;
      attCircleDurationMs    = (uint32_t)((fabsf(targetCirclePeriodS) + 4.0f) * 1000.0f);
      attCirclePitchIntegral = 0.0f;
      attCirclePrevYawRad    = actualYawRad;
      attCircleAccumYawDeg   = 0.0f;
      Serial.print("[CMD] SPIRAL: Radius="); Serial.print(targetCircleRadiusM, 2);
      Serial.print("m, Period="); Serial.print(targetCirclePeriodS, 1);
      Serial.print("s, Climb="); Serial.print(spiralClimbCm, 0); Serial.println("cm");
      startOrQueueManeuver(AutoState::MANEUVER_SPIRAL, "MANEUVER_SPIRAL");
    } else if (cmd == "HOME" || cmd == "RETURN" || cmd == "RTH") {
      // いつでも離陸・ホーム原点 (homeOriginX, homeOriginY) へ戻るコマンド
      maneuverOriginX     = homeOriginX;
      maneuverOriginY     = homeOriginY;
      maneuverOriginYaw   = homeOriginYaw;
      maneuverOriginAltCm = (float)TARGET_HOVER_ALT_CM;
      Serial.print("[CMD] HOME/RETURN -> Target Origin X="); Serial.print(maneuverOriginX, 2);
      Serial.print(" Y="); Serial.println(maneuverOriginY, 2);
      startOrQueueManeuver(AutoState::MANEUVER_RETURN_ORIGIN, "MANEUVER_RETURN_ORIGIN");
    } else if (cmd == "VERT_ELLIPSE" || cmd == "ELLIPSE" || cmd == "CMD:VCIRCLE") {
      startOrQueueManeuver(AutoState::MANEUVER_VERT_ELLIPSE, "MANEUVER_VERT_ELLIPSE");
    } else if (cmd == "LEFT_RIGHT_1M" || cmd == "LEFTRIGHT" || cmd == "LR1M") {
      startOrQueueManeuver(AutoState::MANEUVER_LEFT_RIGHT, "MANEUVER_LEFT_RIGHT");
    } else if (cmd.startsWith("SEMICIRCLE") || cmd.startsWith("SEMICIRCLE_RT")) {
      // 姿勢制御半円往復 (SEMICIRCLE_RT): デフォルト 前傾3.0度 (※ヨーは±36deg/s固定)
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
      // 目標半径制御 円旋回コマンド:
      // 書式1: "ATT_CIRCLE" (デフォルト: 半径1.0m, 1周8秒)
      // 書式2: "ATT_CIRCLE <半径m> <1周秒s>" (例: "ATT_CIRCLE 1.0 8")
      targetCircleRadiusM     = 1.0f;
      targetCirclePeriodS     = 8.0f;
      attCircleTargetAngleDeg = 360.0f;

      bool customTimeout = false;
      int firstSpace  = cmd.indexOf(' ');
      if (firstSpace > 0) {
        int secondSpace = cmd.indexOf(' ', firstSpace + 1);
        int thirdSpace  = (secondSpace > 0) ? cmd.indexOf(' ', secondSpace + 1) : -1;

        if (secondSpace > 0) {
          targetCircleRadiusM = cmd.substring(firstSpace + 1, secondSpace).toFloat();
          if (thirdSpace > 0) {
            targetCirclePeriodS = cmd.substring(secondSpace + 1, thirdSpace).toFloat();
            float sec = cmd.substring(thirdSpace + 1).toFloat();
            if (sec > 0.5f) {
              attCircleDurationMs = (uint32_t)(sec * 1000.0f);
              customTimeout = true;
            }
          } else {
            targetCirclePeriodS = cmd.substring(secondSpace + 1).toFloat();
          }
        } else {
          targetCircleRadiusM = cmd.substring(firstSpace + 1).toFloat();
        }
      }
      if (targetCircleRadiusM < 0.3f) targetCircleRadiusM = 0.3f;
      if (targetCircleRadiusM > 2.5f) targetCircleRadiusM = 2.5f;
      if (fabsf(targetCirclePeriodS) < 6.0f) targetCirclePeriodS = (targetCirclePeriodS < 0.0f) ? -6.0f : 6.0f;
      if (fabsf(targetCirclePeriodS) > 30.0f) targetCirclePeriodS = (targetCirclePeriodS < 0.0f) ? -30.0f : 30.0f;

      attCircleTargetYawRate = 360.0f / targetCirclePeriodS;

      // 安全タイムアウト時間: |1周秒| + 4.0秒
      if (!customTimeout) {
        attCircleDurationMs = (uint32_t)((fabsf(targetCirclePeriodS) + 4.0f) * 1000.0f);
      }

      attCirclePitchIntegral = 0.0f;
      attCirclePrevYawRad    = actualYawRad;
      attCircleAccumYawDeg   = 0.0f;

      Serial.print("[CMD] ATT_CIRCLE: Radius="); Serial.print(targetCircleRadiusM, 2);
      Serial.print("m, Period="); Serial.print(targetCirclePeriodS, 1);
      Serial.print("s, SafetyTimeout="); Serial.print(attCircleDurationMs); Serial.println(" ms");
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
    } else if (cmd.startsWith("Z_PID")) {
      // 高度PIDリアルタイム変更: "Z_PID <Kp> <Ki> <Kd>" (例: "Z_PID 2.6 0.9 0.4")
      int s1 = cmd.indexOf(' ');
      if (s1 > 0) {
        int s2 = cmd.indexOf(' ', s1 + 1);
        int s3 = (s2 > 0) ? cmd.indexOf(' ', s2 + 1) : -1;
        if (s2 > 0 && s3 > 0) {
          posKpZ = constrain(cmd.substring(s1 + 1, s2).toFloat(), 0.5f, 5.0f);
          posKiZ = constrain(cmd.substring(s2 + 1, s3).toFloat(), 0.0f, 2.0f);
          posKdZ = constrain(cmd.substring(s3 + 1).toFloat(), 0.0f, 1.5f);
        } else if (s2 > 0) {
          posKpZ = constrain(cmd.substring(s1 + 1, s2).toFloat(), 0.5f, 5.0f);
          posKiZ = constrain(cmd.substring(s2 + 1).toFloat(), 0.0f, 2.0f);
        } else {
          posKpZ = constrain(cmd.substring(s1 + 1).toFloat(), 0.5f, 5.0f);
        }
      }
      Serial.print("[ESB TUNING] Z_PID Kp="); Serial.print(posKpZ, 2);
      Serial.print(" Ki="); Serial.print(posKiZ, 2);
      Serial.print(" Kd="); Serial.println(posKdZ, 2);
    } else if (cmd.startsWith("TK_PWM")) {
      // 離陸初期固定PWMリアルタイム変更: "TK_PWM <pwm>" (例: "TK_PWM 1670")
      int s1 = cmd.indexOf(' ');
      if (s1 > 0) {
        takeoffThrottlePwm = (uint16_t)constrain(cmd.substring(s1 + 1).toInt(), 1550, 1750);
      }
      Serial.print("[ESB TUNING] takeoffThrottlePwm="); Serial.println(takeoffThrottlePwm);
    } else if (cmd.startsWith("Z_MAX")) {
      // 垂直最大PWMオフセット変更: "Z_MAX <offset>" (例: "Z_MAX 250" -> 上限1750)
      int s1 = cmd.indexOf(' ');
      if (s1 > 0) {
        maxManeuverVertPwm = (int16_t)constrain(cmd.substring(s1 + 1).toInt(), 120, 320);
      }
      Serial.print("[ESB TUNING] maxManeuverVertPwm="); Serial.println(maxManeuverVertPwm);
    } else if (cmd.startsWith("LED_TEST")) {
      // 地上LED単体テスト: プロペラを回さずにShowEffects.hを50fps再生 (トグル / ON / OFF)
      if (cmd == "LED_TEST OFF" || cmd == "LED_TEST 0") {
        ledTestActive = false;
        Serial.println("[CMD] LED_TEST OFF");
      } else if (currentState == AutoState::STANDBY_GROUND && !fcArmed()) {
        ledTestActive = (cmd == "LED_TEST ON" || cmd == "LED_TEST 1") ? true : !ledTestActive;
        if (ledTestActive) {
          ledTestStartMs = millis();
          Serial.println("[CMD] LED_TEST ON (50fps ShowEffects playback from kLedStart)");
        } else {
          Serial.println("[CMD] LED_TEST OFF");
        }
      } else {
        ledTestActive = false;
        Serial.println("[CMD] LED_TEST ignored (not in STANDBY_GROUND / disarmed)");
      }
    }
    }
    }
    NRF_RADIO->TASKS_START = 1;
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
    String modeStr = "UNKNOWN";
      if (fcCustomMode == COPTER_MODE_STABILIZE) modeStr = "STB";
      else if (fcCustomMode == COPTER_MODE_ALT_HOLD) modeStr = "ALT";
      else if (fcCustomMode == COPTER_MODE_LOITER) modeStr = "LOI";
      else if (fcCustomMode == COPTER_MODE_LAND) modeStr = "LND";
      else if (fcCustomMode == COPTER_MODE_GUIDED) modeStr = "GUI";
      else if (fcCustomMode == COPTER_MODE_FLIP) modeStr = "FLP";

      String stateTag = "NONE";
      if (currentState == AutoState::ABORT_MANUAL_OVERRIDE) stateTag = "OVERRIDE";
      else if (currentState == AutoState::MANEUVER_CIRCLE) stateTag = "CIRCLE";
      else if (currentState == AutoState::MANEUVER_SPIRAL) stateTag = "SPIRAL";
      else if (currentState == AutoState::MANEUVER_VERT_ELLIPSE) stateTag = "VERT_ELLIPSE";
      else if (currentState == AutoState::MANEUVER_LEFT_RIGHT) stateTag = "LEFT_RIGHT_1M";
      else if (currentState == AutoState::MANEUVER_SEMICIRCLE) stateTag = "SEMICIRCLE_RT";
      else if (currentState == AutoState::MANEUVER_ATT_CIRCLE) stateTag = "ATT_CIRCLE";
      else if (currentState == AutoState::MANEUVER_YAW_TEST) stateTag = "YAW_TEST";
      else if (currentState == AutoState::MANEUVER_RETURN_ORIGIN) stateTag = "RETURN";
      else if (currentState == AutoState::MANEUVER_FLIP) stateTag = "FLIP";
      else if (currentState == AutoState::SHOW_FULL_SEQUENCE) {
        if (showPhase == ShowPhase::SHOW_WAIT_GROUND) stateTag = "SHOW_WAIT";
        else if (showPhase == ShowPhase::SHOW_TAKEOFF) stateTag = "SHOW_TAKEOFF";
        else if (showPhase == ShowPhase::SHOW_HOVER_1) stateTag = "SHOW_HOVER_1";
        else if (showPhase == ShowPhase::SHOW_ATT_CIRCLE) stateTag = "SHOW_CIRCLE_1";
        else if (showPhase == ShowPhase::SHOW_SPIRAL) stateTag = "SHOW_SPIRAL_UP";
        else if (showPhase == ShowPhase::SHOW_HOVER_GLOCK) stateTag = "SHOW_GLOCK";
        else if (showPhase == ShowPhase::SHOW_CIRCLE_2) stateTag = "SHOW_CIRCLE_2";
        else if (showPhase == ShowPhase::SHOW_CIRCLE_3_CW) stateTag = "SHOW_CW_8S";
        else if (showPhase == ShowPhase::SHOW_CIRCLE_3_CCW) stateTag = "SHOW_CCW_8S";
        else if (showPhase == ShowPhase::SHOW_SPIRAL_DOWN) stateTag = "SHOW_SPIRAL_DN";
        else if (showPhase == ShowPhase::SHOW_LANDING) stateTag = "SHOW_LANDING";
        else if (showPhase == ShowPhase::SHOW_COMPLETE) stateTag = "SHOW_COMPLETE";
        else stateTag = "SHOW_ACTIVE";
      }

      String out = String(millis()) + "," +
                   String(rollRad, 3) + "," +
                   String(pitchRad, 3) + "," +
                   String(actualYawRad, 3) + "," +
                   String(localX, 2) + "," +
                   String(localY, 2) + "," +
                   String(distanceCm / 100.0f, 2) + "," +
                   String((uint8_t)currentState) + "," +
                   String(fcArmed() ? 1 : 0) + "," +
                   modeStr + "," +
                   String(fcFailsafe ? 1 : 0) + "," +
                   String(flowQuality) + "," +
                   stateTag + "," +
                   String(lastCmdRollPwm) + "," +
                   String(lastCmdPitchPwm) + "," +
                   String(lastCmdThrPwm) + "," +
                   String(lastCmdYawPwm);
      esb_send_packet((const uint8_t*)out.c_str(), out.length());
  }
}
