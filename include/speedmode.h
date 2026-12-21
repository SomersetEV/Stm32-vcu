/*
 * This file is part of the ZombieVerter project.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef SPEEDMODE_H
#define SPEEDMODE_H

#include <stdint.h>

// Speed-mode throttle (throtmode = 1): the pedal sets a motor speed setpoint
// from 0 to spdmax (spdmaxrev in reverse), and a PI loop with feed-forward on
// measured speed gives the torque request. The request then goes through the
// existing chain in ProcessThrottle unchanged: the governor as a hard
// backstop, the voltage, current and temperature derates, and RampThrottle.
//
// Torque mode (throtmode = 0, the default) is untouched: Step() returns the
// torque-mode request it is given, bit for bit, and PostChain() does nothing.
//
// Plain C++ on Param and Throttle only, so the host tests and the
// software-in-the-loop harness run the same code as the firmware.
namespace SpeedMode {

// Why the loop is not running this tick (bits 4-7 of the flags byte).
enum ExitReason {
  EXIT_NONE = 0,      // running (or in torque mode)
  EXIT_BRAKE = 1,     // brake pressed: torque mode's brake regen path
  EXIT_PEDAL = 2,     // pedal fault: zero torque
  EXIT_NEUTRAL = 3,   // neutral or park: zero torque
  EXIT_DIRCHANGE = 4, // direction changed while moving: zero torque until the
                      // motor is below MODE_CHANGE_RPM
  EXIT_STALE = 5,     // no 0x1DA speed for more than STALE_TICKS: zero torque
  EXIT_NOTRUN = 6     // left MOD_RUN (Exit() from Ms10Task)
};

// Bits 0-3 of the flags byte.
enum Flag {
  FLAG_ZERO_FADE = 1, // fading to torque mode's off-pedal request near zero
  FLAG_WINDUP = 2,    // the chain cut the request; integrator back-calculated
  FLAG_MODE_HELD = 4, // a throtmode change waits for standstill, pedal at 0
  FLAG_SPEED_MODE = 8 // speed mode in effect (throtmode as applied)
};

const int STALE_TICKS = 5;      // 50 ms without a speed frame
const int MODE_CHANGE_RPM = 50; // throtmode changes only below this
// A chain cut larger than rounding sets FLAG_WINDUP. Back-calculation holds
// the request only ki x error above the cut, so the cut stays small.
const float WINDUP_EPS_PCT = 0.001f;

// One tick's inputs, gathered by ProcessThrottle (or the harness).
struct Input {
  float pedalPct;   // pedal after calibration and deadband, 0-100 %
  bool pedalValid;  // false when GetUserThrottleCommand found a pedal fault
  bool brake;       // brake input
  int dir;          // Param::dir: 1 forward, -1 reverse, 0 neutral, 2 park
  int speed;        // motor speed magnitude, rpm
  float torqueSpnt; // the request torque mode would send (incl. brake regen)
};

// Runs once per 10 ms tick in run mode, before the governor. Applies a
// pending throtmode change when allowed, then returns the request for the
// chain: torque mode's request, the speed loop's, or zero on an exit.
float Step(const Input &in);

// Runs after the whole chain with the final request (potnom). Corrects the
// integrator by the difference between what the chain let through and what
// the loop asked for (anti-windup by back-calculation). What the integrator
// cannot take, because it reached its clamp, lowers the setpoint instead (never
// below the measured speed): after a derate, the governor or RampThrottle lets
// go, the machine re-accelerates at spdrampup instead of stepping to the old
// setpoint.
void PostChain(float finalSpnt);

// Ends the loop: integrator reset, zero output on the next Step until it
// re-enters. Ms10Task calls Exit(EXIT_NOTRUN) outside run mode.
void Exit(int reason);

// The inverter's speed frame arrived (LeafINV::DecodeCAN, 0x1DA). Speed
// mode treats an inverter that never calls this as stale and stays out.
void NotifySpeedFrame();

// Back to power-on state (host tests).
void Reset();

// True when 0x4A4 and 0x4A5 go out: speed mode in effect, or throtmode set
// to 1 and the change still held.
bool Logging();

// State, for logging (0x4A4, 0x4A5, spot values) and tests only.
extern int mode;          // throtmode as applied: 0 torque, 1 speed
extern float rpmTarget;   // pedal x spdmax, clamped to revlim, rpm
extern float rpmSp;       // setpoint after the ramp, rpm
extern float spdFiltered; // speed after the spdflt filter, rpm
extern float integral;    // %
extern float piOut;       // PI + feed-forward after the output clamp, %
extern float fadeWeight;  // 0 = all PI, 1 = all torque mode's request
extern uint8_t flags;     // Flag bits | exit reason << 4
extern int exitReason;

} // namespace SpeedMode

#endif // SPEEDMODE_H
