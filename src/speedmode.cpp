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

#include "speedmode.h"
#include "my_math.h"
#include "params.h"
#include "throttle.h"

namespace SpeedMode {

int mode = 0;
float rpmTarget = 0;
float rpmSp = 0;
float spdFiltered = 0;
float integral = 0;
float piOut = 0;
float fadeWeight = 0;
uint8_t flags = 0;
int exitReason = EXIT_NONE;

static volatile int ticksSinceSpeed = 1000; // no speed frame yet: stale
static bool needsInit = true; // next running tick starts from measured speed
static bool running = false;  // the loop produced this tick's request
static float lastOut = 0;     // request given to the chain this tick
static float lastLo = 0;      // output clamp this tick
static float lastHi = 0;
static float lastKp = 0;
static int lastDir = 0;      // last driving direction, 1 or -1
static bool dirHold = false; // a direction change waits for standstill
static uint8_t heldFlag = 0;
static float easeFrom = 0;  // request that reached the inverter last tick
static bool easing = false; // the request was slowed near zero last tick

// The regen limit torque mode uses at zero pedal (CalcThrottle): regenmax,
// faded to 0 from regenrpm down to regenendrpm, none below 100 rpm, and none
// in reverse unless revRegen is on.
static float RegenLimit(int speed, bool forward) {
  float lim;
  if (speed < 100 || speed < Throttle::regenendRpm)
    lim = 0;
  else if (speed < Throttle::regenRpm)
    lim = utils::changeFloat(speed, Throttle::regenendRpm, Throttle::regenRpm,
                             0, Throttle::regenmax);
  else
    lim = Throttle::regenmax;
  if (!forward && Param::GetInt(Param::revRegen) == 0)
    lim = 0;
  return lim;
}

static float Clamp(float v, float lo, float hi) { return MAX(lo, MIN(hi, v)); }

// Closes the driveline gap gently: while the request is within band of zero it
// moves by at most step a tick. In the gap the motor is off the driveline and
// far lighter, so the full gain hunts from one face to the other.
static float EaseThroughZero(float want, float band, float step) {
  float from = easeFrom;
  if (from > band && want < band)
    from = band; // straight to the band's edge, then slowly
  else if (from < -band && want > -band)
    from = -band;
  else if (ABS(from) > band)
    return want; // stays outside the band
  return Clamp(want, from - step, from + step);
}

static void Publish() {
  flags = heldFlag | (mode == 1 ? FLAG_SPEED_MODE : 0) |
          (fadeWeight > 0 ? FLAG_ZERO_FADE : 0) | (flags & FLAG_WINDUP) |
          (uint8_t)(exitReason << 4);
  if (mode != 1)
    return;
  Param::SetFloat(Param::spdtgt, rpmTarget);
  Param::SetFloat(Param::spdsp, rpmSp);
  Param::SetFloat(Param::spdint, integral);
  Param::SetFloat(Param::spdout, piOut);
}

static void StopLoop(int reason) {
  exitReason = reason;
  integral = 0;
  piOut = 0;
  fadeWeight = 0;
  needsInit = true;
  running = false;
  easeFrom = 0;
  easing = false;
}

float Step(const Input &in) {
  if (ticksSinceSpeed < 1000)
    ticksSinceSpeed = ticksSinceSpeed + 1;
  flags = 0;
  heldFlag = 0;

  // A throtmode change takes effect only at standstill with the pedal at 0.
  int want = Param::GetInt(Param::throtmode);
  if (want != mode) {
    if (in.speed < MODE_CHANGE_RPM && in.pedalValid && in.pedalPct <= 0.0f) {
      mode = want;
      StopLoop(EXIT_NONE);
    } else {
      heldFlag = FLAG_MODE_HELD;
    }
  }

  if (mode != 1) {
    Publish();
    return in.torqueSpnt; // torque mode, unchanged
  }

  bool forward = in.dir == 1;
  bool driving = in.dir == 1 || in.dir == -1;
  // A change of driving direction, also through neutral, holds zero torque
  // until the motor is nearly stopped: speed mode sees only |speed|, so it
  // must not start a loop in the new direction while rolling the old way.
  if (driving && lastDir != 0 && in.dir != lastDir)
    dirHold = true;
  if (driving)
    lastDir = in.dir;
  if (dirHold && in.speed < MODE_CHANGE_RPM)
    dirHold = false;

  int reason = EXIT_NONE;
  if (!driving)
    reason = EXIT_NEUTRAL;
  else if (!in.pedalValid)
    reason = EXIT_PEDAL;
  else if (ticksSinceSpeed > STALE_TICKS)
    reason = EXIT_STALE;
  else if (dirHold)
    reason = EXIT_DIRCHANGE;
  else if (in.brake)
    reason = EXIT_BRAKE;

  if (reason != EXIT_NONE) {
    StopLoop(reason);
    rpmTarget = 0;
    lastOut = reason == EXIT_BRAKE ? in.torqueSpnt : 0.0f;
    easeFrom = lastOut; // exits themselves are never slowed
    Publish();
    return lastOut;
  }
  exitReason = EXIT_NONE;

  float zeroRpm = Param::GetFloat(Param::spdzero);
  bool nearZero = in.pedalPct <= 0.0f && rpmSp < zeroRpm;
  if (!nearZero && fadeWeight >= 1.0f)
    needsInit = true; // pedal back after a full fade: start again bumpless

  if (needsInit) {
    spdFiltered = (float)in.speed;
    rpmSp = (float)in.speed;
    integral = 0;
    fadeWeight = 0;
    needsInit = false;
  }

  // Setpoint from the pedal, then the ramp, which does most of the smoothing.
  float spdMax = Param::GetFloat(forward ? Param::spdmax : Param::spdmaxrev);
  rpmTarget =
      Clamp(in.pedalPct * spdMax * 0.01f, 0.0f, (float)Throttle::speedLimit);
  float up = Param::GetFloat(Param::spdrampup) * 0.01f; // rpm per 10 ms
  float dn = Param::GetFloat(Param::spdrampdn) * 0.01f;
  if (rpmSp < rpmTarget)
    rpmSp = MIN(rpmSp + up, rpmTarget);
  else
    rpmSp = MAX(rpmSp - dn, rpmTarget);

  // The governor's filter, with its own coefficient.
  spdFiltered =
      IIRFILTERF(spdFiltered, (float)in.speed, Param::GetInt(Param::spdflt));
  float err = rpmSp - spdFiltered;

  float kp = Param::GetFloat(Param::spdkp) * 0.01f;         // % per rpm
  float ki = Param::GetFloat(Param::spdki) * 0.01f * 0.01f; // % per rpm, tick
  float ff = Param::GetFloat(Param::spdff) * 0.001f;        // % per rpm
  lastKp = kp;
  lastLo = RegenLimit(in.speed, forward);
  lastHi = forward ? Throttle::throtmax : Throttle::throtmaxRev;

  // Frozen while fading to the off-pedal request, and while easing.
  if (fadeWeight <= 0.0f && !easing)
    integral = Clamp(integral + ki * err, lastLo, lastHi);
  piOut = Clamp(kp * err + integral + ff * rpmSp, lastLo, lastHi);

  float band = Param::GetFloat(Param::spdease);
  easing = false;
  if (band > 0.0f) {
    float step = Param::GetFloat(Param::spdeaserate) * 0.01f; // % per 10 ms
    float eased = Clamp(EaseThroughZero(piOut, band, step), lastLo, lastHi);
    easing = eased != piOut;
    piOut = eased;
  }

  // Near zero with the pedal up: hand over to torque mode's off-pedal request
  // over spdzerofade, so the loop never fights to hold 0 rpm through backlash.
  if (nearZero) {
    float fadeMs = Param::GetFloat(Param::spdzerofade);
    fadeWeight = fadeMs <= 0.0f ? 1.0f : MIN(1.0f, fadeWeight + 10.0f / fadeMs);
  } else {
    fadeWeight = 0;
  }
  if (fadeWeight >= 1.0f)
    integral = 0;

  lastOut = piOut + fadeWeight * (in.torqueSpnt - piOut);
  running = true;
  easeFrom = lastOut;
  Publish();
  return lastOut;
}

void PostChain(float finalSpnt) {
  if (mode != 1 || !running)
    return;
  easeFrom = finalSpnt;
  if (fadeWeight > 0.0f)
    return;
  float cut = finalSpnt - lastOut;
  if (ABS(cut) > WINDUP_EPS_PCT)
    flags |= FLAG_WINDUP;
  float wanted = integral + cut;
  integral = Clamp(wanted, lastLo, lastHi);
  float residual = wanted - integral; // below 0: the integrator hit its floor
  if (residual < 0.0f && lastKp > 0.0f && spdFiltered < rpmSp)
    rpmSp = MAX(spdFiltered, rpmSp + residual / lastKp);
  Publish();
}

void Exit(int reason) {
  if (mode != 1)
    return;
  StopLoop(reason);
  Publish();
}

void NotifySpeedFrame() { ticksSinceSpeed = 0; }

bool Logging() { return mode == 1 || Param::GetInt(Param::throtmode) == 1; }

void Reset() {
  mode = 0;
  rpmTarget = rpmSp = spdFiltered = integral = piOut = fadeWeight = 0;
  flags = 0;
  heldFlag = 0;
  exitReason = EXIT_NONE;
  ticksSinceSpeed = 1000;
  needsInit = true;
  running = false;
  lastOut = lastLo = lastHi = lastKp = 0;
  lastDir = 0;
  dirHold = false;
  easeFrom = 0;
  easing = false;
}

} // namespace SpeedMode
