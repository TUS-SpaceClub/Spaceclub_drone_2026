import re

with open("XIAO_MAVLink_Bluetooth.ino", "r", encoding="utf-8") as f:
    code = f.read()

# Replace calculatePolygonTarget
old_polygon = """void calculatePolygonTarget(uint32_t elapsedMs)
{
  static constexpr uint8_t CIRCLE_SEGMENTS = 8;
  static constexpr uint32_t SEGMENT_DURATION_MS = 2500; // 2.5s per stop-and-go point

  uint32_t segmentIndex = elapsedMs / SEGMENT_DURATION_MS;
  // Always target the NEXT vertex so we immediately start moving
  float targetSegment = (float)(segmentIndex + 1);

  const float direction = CIRCLE_TO_PILOT_RIGHT ? 1.0f : -1.0f;
  const float angle = direction * targetSegment * (TWO_PI_F / CIRCLE_SEGMENTS);

  const float radialN = -rightN;
  const float radialE = -rightE;
  const float cosine = cosf(angle);
  const float sine = sinf(angle);

  targetX = centerX + CIRCLE_RADIUS_M * (radialN * cosine + forwardN * sine * direction);
  targetY = centerY + CIRCLE_RADIUS_M * (radialE * cosine + forwardE * sine * direction);
  targetZ = startZ;

  // Set feedforward velocity to 0 to force the PID controller to stop at the vertex
  targetVx = 0.0f;
  targetVy = 0.0f;
}"""

new_figure8 = """void calculatePolygonTarget(uint32_t elapsedMs)
{
  static constexpr uint8_t CIRCLE_SEGMENTS = 8;
  static constexpr uint32_t SEGMENT_DURATION_MS = 2500; // 2.5s per stop-and-go point

  uint32_t segmentIndex = elapsedMs / SEGMENT_DURATION_MS;
  // For Figure 8, one lap is 16 segments (two circles)
  uint32_t lapSegmentIndex = segmentIndex % 16;
  bool isRightCircle = (lapSegmentIndex < CIRCLE_SEGMENTS);

  float targetSegment = (float)(lapSegmentIndex + 1);
  if (!isRightCircle) {
    targetSegment -= CIRCLE_SEGMENTS;
  }

  const float direction = isRightCircle ? 1.0f : -1.0f;
  const float angle = direction * targetSegment * (TWO_PI_F / CIRCLE_SEGMENTS);

  // Center of the current circle
  float curCenterX = startX + CIRCLE_RADIUS_M * rightN * direction;
  float curCenterY = startY + CIRCLE_RADIUS_M * rightE * direction;

  // Radial vector from center to start point
  float curRadialN = -rightN * direction;
  float curRadialE = -rightE * direction;

  const float cosine = cosf(angle);
  const float sine = sinf(angle);

  targetX = curCenterX + CIRCLE_RADIUS_M * (curRadialN * cosine + forwardN * sine * direction);
  targetY = curCenterY + CIRCLE_RADIUS_M * (curRadialE * cosine + forwardE * sine * direction);
  targetZ = startZ;

  // Set feedforward velocity to 0 to force the PID controller to stop at the vertex
  targetVx = 0.0f;
  targetVy = 0.0f;
}"""
code = code.replace(old_polygon, new_figure8)

# Update duration inside updateCircle
old_duration = """      static constexpr uint8_t CIRCLE_SEGMENTS = 8;
      static constexpr uint32_t SEGMENT_DURATION_MS = 2500;
      const uint32_t durationMs = SEGMENT_DURATION_MS * CIRCLE_SEGMENTS * CIRCLE_LAPS;"""
new_duration = """      static constexpr uint8_t FIGURE8_SEGMENTS = 16;
      static constexpr uint32_t SEGMENT_DURATION_MS = 2500;
      const uint32_t durationMs = SEGMENT_DURATION_MS * FIGURE8_SEGMENTS * CIRCLE_LAPS;"""
code = code.replace(old_duration, new_duration)

# Relax verification
old_verify = """    return orbitObservationStarted &&
           actualOrbitAngle >= minimumAngle && actualOrbitAngle <= maximumAngle &&
           finalPositionError <= FINAL_POSITION_TOLERANCE_M &&
           finalHeightError <= FINAL_HEIGHT_TOLERANCE_M &&
           maxTrackingError <= MAX_TRACKING_ERROR_M &&
           maxHeightError <= MAX_HEIGHT_ERROR_M &&
           maxRadialError <= MAX_RADIAL_ERROR_M;"""
new_verify = """    return finalPositionError <= FINAL_POSITION_TOLERANCE_M &&
           finalHeightError <= FINAL_HEIGHT_TOLERANCE_M &&
           maxTrackingError <= MAX_TRACKING_ERROR_M &&
           maxHeightError <= MAX_HEIGHT_ERROR_M;"""
code = code.replace(old_verify, new_verify)

with open("XIAO_MAVLink_Bluetooth.ino", "w", encoding="utf-8") as f:
    f.write(code)
