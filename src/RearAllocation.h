#pragma once
namespace rear {
using namespace itc;
namespace cfg = itc::config;
// Thrust [N] -> DShot command with the measured curve in Control.cpp. 0 = motor off.
uint16_t commandFromThrust(double newtons) {
  if (newtons < 0.02) return 0;
  uint16_t low = 48, high = cfg::FLIGHT_MAX_COMMAND;
  if (thrustFromDshot(high) <= newtons) return high;
  while (high - low > 1) {
    const uint16_t middle = (low + high) / 2;
    if (thrustFromDshot(middle) < newtons) low = middle;
    else high = middle;
  }
  return high;
}

// Thrust from the measured rotor speed, the same model as estimateRotorEffort().
double thrustFromErpm(uint32_t erpm) {
  const double omega = erpm * (6.283185307179586 / (60.0 * cfg::MOTOR_POLE_PAIRS));
  return cfg::ROTOR_THRUST_PER_RAD_S_SQ * omega * omega;
}

// Surge X and yaw moment N -> rear thrusts. N = b*(T_RL - T_RR), N > 0 turns right.
// The motors only push forward, so a moment N needs  |N|/b <= X <= 2*T_max - |N|/b
// (one motor at 0 or at the maximum, the other one pushing the difference).
//  - Heading priority (CAT_HEADING_PRIORITY): N is kept (up to b*T_max) and X is moved
//    into that band; the speed controller gets the closest possible surge.
//  - Surge priority: X is kept and N is limited instead.
// Both controllers are told what was really applied (commit), so neither builds up a
// wrong estimate when the allocation gives it less (or more) than it asked for.
void allocateRear(double surge, double yaw, double& rl, double& rr) {
  const double tMax = cfg::CAT_THRUST_MAX_N, b = cfg::CAT_LEVER_ARM_M;
  surge = constrain(surge, 0.0, 2 * tMax);
  if (cfg::CAT_HEADING_PRIORITY) {
    yaw = constrain(yaw, -b * tMax, b * tMax);       // largest moment possible at all
    const double band = fabs(yaw) / b;               // thrust difference the moment needs
    surge = constrain(surge, band, 2 * tMax - band); // speed gets what is left
  } else {
    const double yawMax = b * min(surge, 2 * tMax - surge);
    yaw = constrain(yaw, -yawMax, yawMax);
  }
  rl = constrain(surge / 2 + yaw / (2 * b), 0.0, tMax);
  rr = constrain(surge / 2 - yaw / (2 * b), 0.0, tMax);
}

} // namespace rear
