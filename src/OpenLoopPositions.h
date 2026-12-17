#pragma once
#include <Servo.h>
#include <Config.h>

struct OpenLoopPositions {
  static constexpr bool enableServo1 = false; // Temporary single-servo bench test.
  Servo first, second;
  bool uav = false;
  bool moving = true;
  uint32_t startedMs = 0;

  bool begin() {
    if (enableServo1) first.attach(36, 400, 2500);
    second.attach(37, 400, 2500);
    select(false);
    return (!enableServo1 || first.attached()) && second.attached();
  }

  void select(bool air) {
    using namespace itc::config;
    uav = air;
    if (enableServo1) first.writeMicroseconds(air ? SERVO1_POSITION_UAV_US : SERVO1_POSITION_USV_US);
    second.writeMicroseconds(air ? SERVO2_POSITION_UAV_US : SERVO2_POSITION_USV_US);
    startedMs = millis();
    moving = true;
  }

  // Never move on an invalid link or a high-throttle switch change.
  // A low throttle observation after travel releases the output inhibit.
  void update(bool air, bool allowed) {
    if (!allowed) return;
    if (air != uav) select(air);
    if (millis() - startedMs >= itc::config::SERVO_TRAVEL_MS) moving = false;
  }
};
OpenLoopPositions positions;
