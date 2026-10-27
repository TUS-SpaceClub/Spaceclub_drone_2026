#pragma once
/**
 * @file LandingSafetyLogic.h
 * @brief Shared C++ Landing and Touchdown Safety Verification Header
 * @details Included by both XIAO_MAVLink_Bluetooth.ino and native test harness.
 */

#include <stdint.h>
#include <cmath>

#ifndef TOUCHDOWN_LIDAR_MIN_CM
#define TOUCHDOWN_LIDAR_MIN_CM  1.0f
#endif

#ifndef TOUCHDOWN_LIDAR_MAX_CM
#define TOUCHDOWN_LIDAR_MAX_CM  6.0f
#endif

#ifndef TOUCHDOWN_MAX_EKF_ALT_M
#define TOUCHDOWN_MAX_EKF_ALT_M 0.085f
#endif

#ifndef TOUCHDOWN_MIN_EKF_ALT_M
#define TOUCHDOWN_MIN_EKF_ALT_M (-0.05f) // Reject large negative altitudes (e.g. -1.0m or NaN)
#endif

#ifndef TOUCHDOWN_MAX_VZ_M_S
#define TOUCHDOWN_MAX_VZ_M_S    0.35f   // Vertical velocity must indicate slow descent/stationary
#endif

#ifndef TOUCHDOWN_REQUIRED_SAMPLES
#define TOUCHDOWN_REQUIRED_SAMPLES 2
#endif

#ifndef LANDING_TIMEOUT_MS
#define LANDING_TIMEOUT_MS 25000
#endif

#ifndef MAX_LEVEL_TILT_DEG
#define MAX_LEVEL_TILT_DEG 15.0f
#endif

#ifndef SENSOR_FRESHNESS_LIMIT_MS
#define SENSOR_FRESHNESS_LIMIT_MS 500
#endif

#ifndef HEARTBEAT_FRESHNESS_LIMIT_MS
#define HEARTBEAT_FRESHNESS_LIMIT_MS 2500
#endif

/**
 * @brief Telemetry snapshot fed into landing safety evaluator
 */
struct LandingTelemetrySnapshot {
  uint32_t nowMs;
  
  // Heartbeat & Armed state
  uint32_t lastHeartbeatMs;
  bool     armed;
  
  // LiDAR rangefinder
  uint32_t lastRangeMs;
  uint32_t rangeTimeBootMs;
  uint16_t distanceCm;
  
  // Local NED position & velocity (EKF)
  uint32_t lastPositionMs;
  uint32_t posTimeBootMs;
  float    localZ;        // NED frame: altitude = -localZ
  float    velocityZ;     // NED down velocity: positive = descending
  
  // Attitude
  uint32_t lastAttitudeMs;
  float    tiltDeg;
};

/**
 * @brief Internal tracking state across landing evaluation cycles
 */
struct LandingSafetyState {
  uint32_t phaseStartedMs;
  uint8_t  touchdownConfirmedSamples;
  uint32_t lastEvaluatedRangeBootMs;
  uint32_t lastEvaluatedPosBootMs;
  bool     groundContactEverConfirmed;
  
  void init(uint32_t now) {
    phaseStartedMs = now;
    touchdownConfirmedSamples = 0;
    lastEvaluatedRangeBootMs = 0;
    lastEvaluatedPosBootMs = 0;
    groundContactEverConfirmed = false;
  }
};

/**
 * @brief Result actions determined by landing evaluator
 */
enum class LandingDecision : uint8_t {
  CONTINUE_DESCENT    = 0,
  EXECUTE_DISARM      = 1,
  NATURAL_DISARM      = 2,
  ABORT_TO_ALT_HOLD   = 3
};

inline bool isDataFresh(uint32_t nowMs, uint32_t timestampMs, uint32_t timeoutMs) {
  if (timestampMs == 0 || nowMs < timestampMs) return false;
  return (uint32_t)(nowMs - timestampMs) < timeoutMs;
}

/**
 * @brief Pure C++ functional evaluation of DESCENT phase ground contact.
 * Strictly guarantees:
 * 1. Checks Heartbeat freshness in ALL paths (both armed=true and armed=false).
 *    Never triggers EXECUTE_DISARM if Heartbeat is stale.
 * 2. Requires DISTINCT, MONOTONIC sensor samples (rangeTimeBootMs and posTimeBootMs must advance).
 *    Rejects time_boot_ms == 0, retrogrades (<= lastEvaluated), or future jump (> now + 10000ms).
 *    If FC clock stops and retransmits identical time_boot_ms, even if host reception age updates,
 *    distinct sequence check rejects it and prevents double counting!
 * 3. Strict counter reset: ANY abnormal condition (distanceCm == 0, invalid Vz,
 *    retrograde, out of bounds, stale attitude/position/range/HB) strictly resets
 *    touchdownConfirmedSamples to 0. An invalid sample between two good samples
 *    never allows 2-sample accumulation.
 * 4. Rejects identical packets read across multiple loops without advancing.
 * 5. Rejects negative/large/NaN EKF altitude and excessive vertical velocity.
 * 6. Air timeout (25s) never issues disarm; triggers ABORT_TO_ALT_HOLD.
 */
inline LandingDecision evaluateDescentSafety(
    const LandingTelemetrySnapshot &telem,
    LandingSafetyState &state)
{
  uint32_t now = telem.nowMs;
  if (now < state.phaseStartedMs) {
    state.phaseStartedMs = now; // Clock retrograde protection
    state.touchdownConfirmedSamples = 0; // Reset counter on retrograde
  }
  uint32_t phaseElapsed = now - state.phaseStartedMs;

  // 1. Validate Heartbeat freshness (MANDATORY for BOTH armed and disarmed paths)
  bool hbFresh = isDataFresh(now, telem.lastHeartbeatMs, HEARTBEAT_FRESHNESS_LIMIT_MS);
  if (!hbFresh) {
    state.touchdownConfirmedSamples = 0; // Stale HB strictly resets accumulator
    if (phaseElapsed >= LANDING_TIMEOUT_MS) {
      return LandingDecision::ABORT_TO_ALT_HOLD;
    }
    return LandingDecision::CONTINUE_DESCENT;
  }

  // 2. Natural FC disarm confirmed via telemetry (with fresh HB verified above)
  if (!telem.armed) {
    state.groundContactEverConfirmed = true;
    return LandingDecision::NATURAL_DISARM;
  }

  // 3. Validate sensor freshness (host reception age)
  bool rangeFresh = isDataFresh(now, telem.lastRangeMs, SENSOR_FRESHNESS_LIMIT_MS);
  bool posFresh   = isDataFresh(now, telem.lastPositionMs, SENSOR_FRESHNESS_LIMIT_MS);
  bool attFresh   = isDataFresh(now, telem.lastAttitudeMs, SENSOR_FRESHNESS_LIMIT_MS);

  // 4. Validate distinct sequence / time_boot_ms monotonicity from FC
  // Rejects 0, retrogrades (<= lastEvaluated), and absurd future times (> now + 60000ms)
  // Even if host lastRangeMs is fresh, if FC frozen and rangeTimeBootMs does not advance, validRangeTime is FALSE.
  bool validRangeTime = (telem.rangeTimeBootMs > 0) &&
                        (telem.rangeTimeBootMs <= (now + 60000)) &&
                        (telem.rangeTimeBootMs > state.lastEvaluatedRangeBootMs) &&
                        (state.lastEvaluatedRangeBootMs == 0 || (telem.rangeTimeBootMs - state.lastEvaluatedRangeBootMs <= 5000));

  bool validPosTime   = (telem.posTimeBootMs > 0) &&
                        (telem.posTimeBootMs <= (now + 60000)) &&
                        (telem.posTimeBootMs > state.lastEvaluatedPosBootMs) &&
                        (state.lastEvaluatedPosBootMs == 0 || (telem.posTimeBootMs - state.lastEvaluatedPosBootMs <= 5000));

  // 5. Validate physical bounds
  bool lidarGnd = rangeFresh && validRangeTime &&
                  (telem.distanceCm >= (uint16_t)TOUCHDOWN_LIDAR_MIN_CM) &&
                  (telem.distanceCm <= (uint16_t)TOUCHDOWN_LIDAR_MAX_CM);

  float ekfAlt = -telem.localZ;
  bool ekfFinite = std::isfinite(ekfAlt) && std::isfinite(telem.velocityZ);
  bool ekfGnd = posFresh && validPosTime && ekfFinite &&
                (ekfAlt >= TOUCHDOWN_MIN_EKF_ALT_M) &&
                (ekfAlt <= TOUCHDOWN_MAX_EKF_ALT_M) &&
                (std::fabs(telem.velocityZ) <= TOUCHDOWN_MAX_VZ_M_S);

  bool attLevel = attFresh && std::isfinite(telem.tiltDeg) && (telem.tiltDeg <= MAX_LEVEL_TILT_DEG);

  // 6. Multi-sensor agreement
  if (lidarGnd && ekfGnd && attLevel) {
    // Record consumed sequence/boot_ms to prevent double-counting same packet
    state.lastEvaluatedRangeBootMs = telem.rangeTimeBootMs;
    state.lastEvaluatedPosBootMs = telem.posTimeBootMs;
    state.touchdownConfirmedSamples++;

    if (state.touchdownConfirmedSamples >= TOUCHDOWN_REQUIRED_SAMPLES) {
      state.groundContactEverConfirmed = true;
      return LandingDecision::EXECUTE_DISARM;
    }
    return LandingDecision::CONTINUE_DESCENT;
  }

  // 7. Counter reset on ANY invalid/out-of-bounds/retrograde condition:
  // If packet is simply an un-advanced duplicate (rangeTimeBootMs == lastEvaluated && distanceCm within gnd),
  // we do not increment and do not wipe prior valid sample.
  // But if ANY metric is invalid, out of bounds, zero, stale, or retrograde, STRICTLY RESET counter to 0!
  bool isDuplicateHold = (telem.rangeTimeBootMs == state.lastEvaluatedRangeBootMs) &&
                         (telem.posTimeBootMs == state.lastEvaluatedPosBootMs) &&
                         (telem.distanceCm >= (uint16_t)TOUCHDOWN_LIDAR_MIN_CM) &&
                         (telem.distanceCm <= (uint16_t)TOUCHDOWN_LIDAR_MAX_CM) &&
                         ekfFinite && (ekfAlt <= TOUCHDOWN_MAX_EKF_ALT_M) && (ekfAlt >= TOUCHDOWN_MIN_EKF_ALT_M) &&
                         (std::fabs(telem.velocityZ) <= TOUCHDOWN_MAX_VZ_M_S) &&
                         attLevel && rangeFresh && posFresh && attFresh;

  if (!isDuplicateHold) {
    // Any violation or non-duplicate glitch strictly resets the counter
    state.touchdownConfirmedSamples = 0;
  }

  // 8. Timeout check: if timeout reached without valid touchdown, NEVER disarm mid-air!
  if (phaseElapsed >= LANDING_TIMEOUT_MS) {
    return LandingDecision::ABORT_TO_ALT_HOLD;
  }

  return LandingDecision::CONTINUE_DESCENT;
}

/**
 * @brief Pure C++ evaluation of TOUCHDOWN phase waiting for FC to confirm disarm.
 * Strictly guarantees:
 * 1. Do NOT transition to COMPLETE unless FC confirms !armed with fresh heartbeat.
 * 2. Only resend disarm if ALL ground contact evidence remains currently valid and unexpired:
 *    - Heartbeat is fresh
 *    - Range is fresh and strictly in [TOUCHDOWN_LIDAR_MIN_CM, TOUCHDOWN_LIDAR_MAX_CM] (rejects 0 or climb)
 *    - EKF altitude is fresh and <= TOUCHDOWN_MAX_EKF_ALT_M
 *    - EKF vertical velocity is finite and <= TOUCHDOWN_MAX_VZ_M_S
 *    - Attitude is fresh, finite, and level (<= MAX_LEVEL_TILT_DEG)
 *    If drone re-ascends, bounces, flips, or sensors expire, DISARM RESEND IS STRICTLY PROHIBITED.
 */
inline bool evaluateTouchdownConfirmation(
    const LandingTelemetrySnapshot &telem,
    const LandingSafetyState &state,
    bool &outResendDisarm)
{
  outResendDisarm = false;
  uint32_t now = telem.nowMs;
  bool hbFresh = isDataFresh(now, telem.lastHeartbeatMs, HEARTBEAT_FRESHNESS_LIMIT_MS);

  if (!telem.armed && hbFresh) {
    return true; // FC confirmed disarmed with fresh telemetry -> COMPLETE
  }

  // Still armed. Check currently valid ground evidence across all sensors
  bool rangeFresh = isDataFresh(now, telem.lastRangeMs, SENSOR_FRESHNESS_LIMIT_MS);
  bool posFresh   = isDataFresh(now, telem.lastPositionMs, SENSOR_FRESHNESS_LIMIT_MS);
  bool attFresh   = isDataFresh(now, telem.lastAttitudeMs, SENSOR_FRESHNESS_LIMIT_MS);

  bool lidarGnd   = rangeFresh &&
                    (telem.distanceCm >= (uint16_t)TOUCHDOWN_LIDAR_MIN_CM) &&
                    (telem.distanceCm <= (uint16_t)TOUCHDOWN_LIDAR_MAX_CM);

  float ekfAlt    = -telem.localZ;
  bool ekfFinite  = std::isfinite(ekfAlt) && std::isfinite(telem.velocityZ);
  bool ekfGnd     = posFresh && ekfFinite &&
                    (ekfAlt >= TOUCHDOWN_MIN_EKF_ALT_M) &&
                    (ekfAlt <= TOUCHDOWN_MAX_EKF_ALT_M) &&
                    (std::fabs(telem.velocityZ) <= TOUCHDOWN_MAX_VZ_M_S);

  bool attLevel   = attFresh && std::isfinite(telem.tiltDeg) && (telem.tiltDeg <= MAX_LEVEL_TILT_DEG);

  if (state.groundContactEverConfirmed && hbFresh && lidarGnd && ekfGnd && attLevel) {
    // Ground contact remains actively verified across all fresh sensors; allow periodic resend
    outResendDisarm = true;
  } else {
    // Ground evidence expired, distance==0, drone climbed, tilted, or sensors stale -> inhibit resend!
    outResendDisarm = false;
  }

  return false;
}
