#include <iostream>
#include <cstdint>
#include <cmath>
#include <string>
#include <vector>
#include <cassert>
#include <limits>

// DIRECT INCLUSION OF SHARED PRODUCTION SAFETY HEADER
#include "LandingSafetyLogic.h"

int main() {
  std::cout << "[DIRECT C++ REGRESSION] Starting LandingSafetyLogic verification..." << std::endl;
  int passed = 0;
  int total = 0;

  // Case 1: Same packet read across 10 consecutive loops (same rangeTimeBootMs / posTimeBootMs)
  {
    total++;
    LandingSafetyState state;
    state.init(10000);

    LandingTelemetrySnapshot telem;
    telem.nowMs = 10000;
    telem.lastHeartbeatMs = 10000;
    telem.armed = true;
    telem.lastRangeMs = 10000;
    telem.rangeTimeBootMs = 50000;
    telem.distanceCm = 4;
    telem.lastPositionMs = 10000;
    telem.posTimeBootMs = 50000;
    telem.localZ = -0.04f;
    telem.velocityZ = 0.05f;
    telem.lastAttitudeMs = 10000;
    telem.tiltDeg = 2.0f;

    // Loop 1: processes packet
    LandingDecision d1 = evaluateDescentSafety(telem, state);
    int sampleAfterL1 = state.touchdownConfirmedSamples;

    // Loops 2 through 10: same packet repeated without new boot_ms
    int disarmCount = 0;
    for (int i = 0; i < 9; i++) {
      telem.nowMs += 20; // 20ms loop tick
      LandingDecision d = evaluateDescentSafety(telem, state);
      if (d == LandingDecision::EXECUTE_DISARM) disarmCount++;
    }

    if (sampleAfterL1 == 1 && state.touchdownConfirmedSamples == 1 && disarmCount == 0 && d1 == LandingDecision::CONTINUE_DESCENT) {
      std::cout << "CASE 1 PASS: Same packet over 10 loops does NOT increment sample counter (Disarm = 0)." << std::endl;
      passed++;
    } else {
      std::cerr << "CASE 1 FAIL: Double-counted identical packet! Samples=" << (int)state.touchdownConfirmedSamples << " Disarms=" << disarmCount << std::endl;
    }
  }

  // Case 2: 1-frame low glitch followed by normal airborne data
  {
    total++;
    LandingSafetyState state;
    state.init(10000);

    LandingTelemetrySnapshot telem;
    telem.nowMs = 10000;
    telem.lastHeartbeatMs = 10000;
    telem.armed = true;
    telem.lastRangeMs = 10000;
    telem.rangeTimeBootMs = 50100;
    telem.distanceCm = 3; // 3cm glitch
    telem.lastPositionMs = 10000;
    telem.posTimeBootMs = 50100;
    telem.localZ = -0.03f;
    telem.velocityZ = 0.02f;
    telem.lastAttitudeMs = 10000;
    telem.tiltDeg = 1.0f;

    LandingDecision d1 = evaluateDescentSafety(telem, state);

    // Next frame: back to airborne (40cm)
    telem.nowMs += 50;
    telem.lastRangeMs = telem.nowMs;
    telem.rangeTimeBootMs = 50150;
    telem.distanceCm = 40;
    telem.lastPositionMs = telem.nowMs;
    telem.posTimeBootMs = 50150;
    telem.localZ = -0.40f;
    telem.lastAttitudeMs = telem.nowMs;

    LandingDecision d2 = evaluateDescentSafety(telem, state);

    if (d1 == LandingDecision::CONTINUE_DESCENT && d2 == LandingDecision::CONTINUE_DESCENT && state.touchdownConfirmedSamples == 0) {
      std::cout << "CASE 2 PASS: 1-frame glitch rejected without disarm and counter reset to 0." << std::endl;
      passed++;
    } else {
      std::cerr << "CASE 2 FAIL: 1-frame glitch caused unsafe state or disarm!" << std::endl;
    }
  }

  // Case 3: Stale attitude / stale position / stale range resets counter
  {
    total++;
    LandingSafetyState state;
    state.init(10000);

    LandingTelemetrySnapshot telem;
    telem.nowMs = 10000;
    telem.lastHeartbeatMs = 10000;
    telem.armed = true;
    telem.lastRangeMs = 10000;
    telem.rangeTimeBootMs = 50200;
    telem.distanceCm = 4;
    telem.lastPositionMs = 10000;
    telem.posTimeBootMs = 50200;
    telem.localZ = -0.04f;
    telem.velocityZ = 0.02f;
    telem.lastAttitudeMs = 10000;
    telem.tiltDeg = 2.0f;

    evaluateDescentSafety(telem, state); // sample 1 accumulated

    // Now attitude becomes stale (> 500ms)
    telem.nowMs = 10600;
    telem.lastRangeMs = 10600;
    telem.rangeTimeBootMs = 50250;
    telem.lastPositionMs = 10600;
    telem.posTimeBootMs = 50250;
    // lastAttitudeMs remains 10000 (600ms old!)

    LandingDecision d = evaluateDescentSafety(telem, state);

    if (d == LandingDecision::CONTINUE_DESCENT && state.touchdownConfirmedSamples == 0) {
      std::cout << "CASE 3 PASS: Stale attitude/position resets counter to 0 (Disarm = 0)." << std::endl;
      passed++;
    } else {
      std::cerr << "CASE 3 FAIL: Stale attitude was ignored!" << std::endl;
    }
  }

  // Case 4: Negative huge altitude, NaN altitude, or excessive downward velocity
  {
    total++;
    LandingSafetyState state;
    state.init(10000);

    LandingTelemetrySnapshot telem;
    telem.nowMs = 10000;
    telem.lastHeartbeatMs = 10000;
    telem.armed = true;
    telem.lastRangeMs = 10000;
    telem.rangeTimeBootMs = 50300;
    telem.distanceCm = 4;
    telem.lastPositionMs = 10000;
    telem.posTimeBootMs = 50300;
    telem.localZ = 2.5f; // alt = -2.5m (abnormal negative huge altitude)
    telem.velocityZ = 0.02f;
    telem.lastAttitudeMs = 10000;
    telem.tiltDeg = 2.0f;

    LandingDecision d_neg = evaluateDescentSafety(telem, state);

    // Test NaN
    telem.rangeTimeBootMs = 50350;
    telem.posTimeBootMs = 50350;
    telem.localZ = std::numeric_limits<float>::quiet_NaN();
    LandingDecision d_nan = evaluateDescentSafety(telem, state);

    // Test excessive velocity (falling too fast, 0.8 m/s down)
    telem.rangeTimeBootMs = 50400;
    telem.posTimeBootMs = 50400;
    telem.localZ = -0.04f;
    telem.velocityZ = 0.80f; // > 0.35 m/s threshold
    LandingDecision d_vel = evaluateDescentSafety(telem, state);

    if (d_neg == LandingDecision::CONTINUE_DESCENT &&
        d_nan == LandingDecision::CONTINUE_DESCENT &&
        d_vel == LandingDecision::CONTINUE_DESCENT &&
        state.touchdownConfirmedSamples == 0) {
      std::cout << "CASE 4 PASS: Negative huge altitude, NaN altitude, and high Vz all rejected (Disarm = 0)." << std::endl;
      passed++;
    } else {
      std::cerr << "CASE 4 FAIL: Abnormal altitude/velocity accepted!" << std::endl;
    }
  }

  // Case 5: Clock stoppage / retrograde jump
  {
    total++;
    LandingSafetyState state;
    state.init(20000);

    LandingTelemetrySnapshot telem;
    telem.nowMs = 20000;
    telem.lastHeartbeatMs = 20000;
    telem.armed = true;
    telem.lastRangeMs = 20000;
    telem.rangeTimeBootMs = 60000;
    telem.distanceCm = 4;
    telem.lastPositionMs = 20000;
    telem.posTimeBootMs = 60000;
    telem.localZ = -0.04f;
    telem.velocityZ = 0.02f;
    telem.lastAttitudeMs = 20000;
    telem.tiltDeg = 2.0f;

    // Jump nowMs backwards (retrograde clock)
    telem.nowMs = 15000;
    LandingDecision d = evaluateDescentSafety(telem, state);

    if (d == LandingDecision::CONTINUE_DESCENT && state.touchdownConfirmedSamples == 0) {
      std::cout << "CASE 5 PASS: Retrograde clock fails closed (Disarm = 0)." << std::endl;
      passed++;
    } else {
      std::cerr << "CASE 5 FAIL: Retrograde clock triggered unsafe decision!" << std::endl;
    }
  }

  // Case 6: Airborne timeout (25s) never issues disarm; triggers ABORT_TO_ALT_HOLD
  {
    total++;
    LandingSafetyState state;
    state.init(1000);

    LandingTelemetrySnapshot telem;
    telem.nowMs = 1000 + LANDING_TIMEOUT_MS + 500; // 26.5s elapsed
    telem.lastHeartbeatMs = telem.nowMs;
    telem.armed = true;
    telem.lastRangeMs = telem.nowMs;
    telem.rangeTimeBootMs = 70000;
    telem.distanceCm = 35; // 35cm, in mid-air!
    telem.lastPositionMs = telem.nowMs;
    telem.posTimeBootMs = 70000;
    telem.localZ = -0.35f;
    telem.velocityZ = 0.05f;
    telem.lastAttitudeMs = telem.nowMs;
    telem.tiltDeg = 2.0f;

    LandingDecision d = evaluateDescentSafety(telem, state);

    if (d == LandingDecision::ABORT_TO_ALT_HOLD) {
      std::cout << "CASE 6 PASS: Airborne landing timeout triggers ABORT_TO_ALT_HOLD (never disarms mid-air)." << std::endl;
      passed++;
    } else {
      std::cerr << "CASE 6 FAIL: Timeout did not trigger ABORT_TO_ALT_HOLD! Decision=" << (int)d << std::endl;
    }
  }

  // Case 7: Stale heartbeat with armed=false is NOT accepted as natural disarm
  {
    total++;
    LandingSafetyState state;
    state.init(10000);

    LandingTelemetrySnapshot telem;
    telem.nowMs = 15000;
    telem.lastHeartbeatMs = 11000; // 4000ms old (> 2500ms timeout!)
    telem.armed = false;          // reports disarmed, but telemetry is stale!
    telem.lastRangeMs = 15000;
    telem.rangeTimeBootMs = 80000;
    telem.distanceCm = 30;
    telem.lastPositionMs = 15000;
    telem.posTimeBootMs = 80000;
    telem.localZ = -0.30f;
    telem.velocityZ = 0.0f;
    telem.lastAttitudeMs = 15000;
    telem.tiltDeg = 2.0f;

    LandingDecision d = evaluateDescentSafety(telem, state);

    if (d == LandingDecision::CONTINUE_DESCENT) {
      std::cout << "CASE 7 PASS: Stale heartbeat with !armed rejected as natural disarm (Disarm = 0)." << std::endl;
      passed++;
    } else {
      std::cerr << "CASE 7 FAIL: Accepted stale !armed! Decision=" << (int)d << std::endl;
    }
  }

  // Case 8: Armed=true with STALE heartbeat never triggers EXECUTE_DISARM
  {
    total++;
    LandingSafetyState state;
    state.init(10000);

    LandingTelemetrySnapshot telem;
    telem.nowMs = 10000;
    telem.lastHeartbeatMs = 5000; // 5000ms old (> 2500ms timeout!)
    telem.armed = true;
    telem.lastRangeMs = 10000;
    telem.rangeTimeBootMs = 85000;
    telem.distanceCm = 4;
    telem.lastPositionMs = 10000;
    telem.posTimeBootMs = 85000;
    telem.localZ = -0.04f;
    telem.velocityZ = 0.05f;
    telem.lastAttitudeMs = 10000;
    telem.tiltDeg = 2.0f;

    LandingDecision d = evaluateDescentSafety(telem, state);

    if (d == LandingDecision::CONTINUE_DESCENT && state.touchdownConfirmedSamples == 0) {
      std::cout << "CASE 8 PASS: Armed with stale Heartbeat strictly rejects disarm (Disarm = 0)." << std::endl;
      passed++;
    } else {
      std::cerr << "CASE 8 FAIL: Stale Heartbeat permitted disarm or sample accumulation!" << std::endl;
    }
  }

  // Case 9: Intermediate invalid / retrograde packet strictly resets counter (No 1 -> bad -> 1 pass)
  {
    total++;
    LandingSafetyState state;
    state.init(10000);

    LandingTelemetrySnapshot telem;
    telem.nowMs = 10000;
    telem.lastHeartbeatMs = 10000;
    telem.armed = true;
    telem.lastRangeMs = 10000;
    telem.rangeTimeBootMs = 86000;
    telem.distanceCm = 4;
    telem.lastPositionMs = 10000;
    telem.posTimeBootMs = 86000;
    telem.localZ = -0.04f;
    telem.velocityZ = 0.05f;
    telem.lastAttitudeMs = 10000;
    telem.tiltDeg = 2.0f;

    // Sample 1: valid
    LandingDecision d1 = evaluateDescentSafety(telem, state);
    int s1 = state.touchdownConfirmedSamples;

    // Frame 2: invalid LiDAR distance == 0 (bad frame)
    telem.nowMs = 10050;
    telem.lastHeartbeatMs = 10050;
    telem.lastRangeMs = 10050;
    telem.rangeTimeBootMs = 86050;
    telem.distanceCm = 0; // ZERO DISTANCE
    telem.lastPositionMs = 10050;
    telem.posTimeBootMs = 86050;
    telem.lastAttitudeMs = 10050;

    LandingDecision d2 = evaluateDescentSafety(telem, state);
    int s2 = state.touchdownConfirmedSamples;

    // Frame 3: valid again (should only reach sample 1, NEVER trigger disarm!)
    telem.nowMs = 10100;
    telem.lastHeartbeatMs = 10100;
    telem.lastRangeMs = 10100;
    telem.rangeTimeBootMs = 86100;
    telem.distanceCm = 4;
    telem.lastPositionMs = 10100;
    telem.posTimeBootMs = 86100;
    telem.lastAttitudeMs = 10100;

    LandingDecision d3 = evaluateDescentSafety(telem, state);
    int s3 = state.touchdownConfirmedSamples;

    if (s1 == 1 && s2 == 0 && s3 == 1 && d3 == LandingDecision::CONTINUE_DESCENT) {
      std::cout << "CASE 9 PASS: Intervening invalid/zero sample resets counter; subsequent single valid does NOT disarm (Disarm = 0)." << std::endl;
      passed++;
    } else {
      std::cerr << "CASE 9 FAIL: Counter was not reset! s1=" << s1 << " s2=" << s2 << " s3=" << s3 << std::endl;
    }
  }

  // Case 10: Initial sample time 0 or abnormal future jump rejected
  {
    total++;
    LandingSafetyState state;
    state.init(10000);

    LandingTelemetrySnapshot telem;
    telem.nowMs = 10000;
    telem.lastHeartbeatMs = 10000;
    telem.armed = true;
    telem.lastRangeMs = 10000;
    telem.rangeTimeBootMs = 0; // ZERO time_boot_ms
    telem.distanceCm = 4;
    telem.lastPositionMs = 10000;
    telem.posTimeBootMs = 0;
    telem.localZ = -0.04f;
    telem.velocityZ = 0.05f;
    telem.lastAttitudeMs = 10000;
    telem.tiltDeg = 2.0f;

    LandingDecision d_zero = evaluateDescentSafety(telem, state);

    // Abnormal future jump (> 5000ms jump from prior)
    state.lastEvaluatedRangeBootMs = 10000;
    state.lastEvaluatedPosBootMs = 10000;
    telem.rangeTimeBootMs = 99999999;
    telem.posTimeBootMs = 99999999;
    LandingDecision d_future = evaluateDescentSafety(telem, state);

    if (d_zero == LandingDecision::CONTINUE_DESCENT &&
        d_future == LandingDecision::CONTINUE_DESCENT &&
        state.touchdownConfirmedSamples == 0) {
      std::cout << "CASE 10 PASS: Sample time 0 and abnormal future jumps strictly rejected (Disarm = 0)." << std::endl;
      passed++;
    } else {
      std::cerr << "CASE 10 FAIL: Accepted invalid time_boot_ms!" << std::endl;
    }
  }

  // Case 11: Genuine 2 distinct fresh samples triggers EXECUTE_DISARM
  {
    total++;
    LandingSafetyState state;
    state.init(10000);

    LandingTelemetrySnapshot telem;
    telem.nowMs = 10000;
    telem.lastHeartbeatMs = 10000;
    telem.armed = true;
    telem.lastRangeMs = 10000;
    telem.rangeTimeBootMs = 90000;
    telem.distanceCm = 4;
    telem.lastPositionMs = 10000;
    telem.posTimeBootMs = 90000;
    telem.localZ = -0.04f;
    telem.velocityZ = 0.05f;
    telem.lastAttitudeMs = 10000;
    telem.tiltDeg = 2.0f;

    LandingDecision d1 = evaluateDescentSafety(telem, state);

    // Sample 2 (distinct time_boot_ms and fresh nowMs)
    telem.nowMs = 10050;
    telem.lastHeartbeatMs = 10050;
    telem.lastRangeMs = 10050;
    telem.rangeTimeBootMs = 90050; // advanced!
    telem.lastPositionMs = 10050;
    telem.posTimeBootMs = 90050;  // advanced!
    telem.lastAttitudeMs = 10050;

    LandingDecision d2 = evaluateDescentSafety(telem, state);

    if (d1 == LandingDecision::CONTINUE_DESCENT && d2 == LandingDecision::EXECUTE_DISARM && state.groundContactEverConfirmed) {
      std::cout << "CASE 11 PASS: Genuine 2 distinct fresh samples successfully trigger EXECUTE_DISARM." << std::endl;
      passed++;
    } else {
      std::cerr << "CASE 11 FAIL: Genuine touchdown failed to trigger disarm!" << std::endl;
    }
  }

  // Case 12: TOUCHDOWN resend strictly prohibited on range==0, high altitude, high Vz, or stale attitude
  {
    total++;
    LandingSafetyState state;
    state.init(10000);
    state.groundContactEverConfirmed = true;

    LandingTelemetrySnapshot telem;
    telem.nowMs = 10100;
    telem.lastHeartbeatMs = 10100;
    telem.armed = true; // still armed
    telem.lastRangeMs = 10100;
    telem.rangeTimeBootMs = 90100;
    telem.distanceCm = 0; // range 0!
    telem.lastPositionMs = 10100;
    telem.posTimeBootMs = 90100;
    telem.localZ = -0.04f;
    telem.velocityZ = 0.05f;
    telem.lastAttitudeMs = 10100;
    telem.tiltDeg = 2.0f;

    bool resend0 = false;
    evaluateTouchdownConfirmation(telem, state, resend0);

    // High altitude (re-ascended to 25cm)
    telem.distanceCm = 4;
    telem.localZ = -0.25f;
    bool resendHighAlt = false;
    evaluateTouchdownConfirmation(telem, state, resendHighAlt);

    // High vertical velocity (falling/rising 0.6 m/s)
    telem.localZ = -0.04f;
    telem.velocityZ = 0.60f;
    bool resendHighVz = false;
    evaluateTouchdownConfirmation(telem, state, resendHighVz);

    // Stale attitude (600ms old)
    telem.velocityZ = 0.05f;
    telem.lastAttitudeMs = 9500;
    bool resendStaleAtt = false;
    evaluateTouchdownConfirmation(telem, state, resendStaleAtt);

    if (!resend0 && !resendHighAlt && !resendHighVz && !resendStaleAtt) {
      std::cout << "CASE 12 PASS: Disarm resend strictly prohibited on range=0, high alt, high Vz, or stale attitude (Resend = 0)." << std::endl;
      passed++;
    } else {
      std::cerr << "CASE 12 FAIL: Resend permitted under invalid physical conditions!" << std::endl;
    }
  }

  // Case 13: TOUCHDOWN phase: delayed disarm confirmation strictly requires fresh telemetry !armed
  {
    total++;
    LandingSafetyState state;
    state.init(10000);
    state.groundContactEverConfirmed = true;

    LandingTelemetrySnapshot telem;
    telem.nowMs = 10100;
    telem.lastHeartbeatMs = 10100;
    telem.armed = true; // still armed
    telem.lastRangeMs = 10100;
    telem.rangeTimeBootMs = 90100;
    telem.distanceCm = 4;
    telem.lastPositionMs = 10100;
    telem.posTimeBootMs = 90100;
    telem.localZ = -0.04f;
    telem.velocityZ = 0.05f;
    telem.lastAttitudeMs = 10100;
    telem.tiltDeg = 2.0f;

    bool resend = false;
    bool complete1 = evaluateTouchdownConfirmation(telem, state, resend);

    // Telemetry updates to disarmed with fresh HB
    telem.armed = false;
    bool complete2 = evaluateTouchdownConfirmation(telem, state, resend);

    if (!complete1 && complete2) {
      std::cout << "CASE 13 PASS: COMPLETE phase transition strictly gated on telemetry !armed." << std::endl;
      passed++;
    } else {
      std::cerr << "CASE 13 FAIL: Disarm confirmation gate violated!" << std::endl;
    }
  }

  std::cout << "DIRECT REGRESSION RESULTS: " << passed << " / " << total << " PASSED" << std::endl;
  return (passed == total) ? 0 : 1;
}
