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

// Host tests for speed mode (throtmode = 1). The torque-mode golden test is
// TestGovernorGolden in test_throttle.cpp, which runs first; the governor is
// untouched, and TestTorqueModeUnchanged shows speed mode passes torque mode's
// request through bit for bit.

#include "govlog.h"
#include "my_math.h"
#include "params.h"
#include "speedmode.h"
#include "test_list.h"
#include "throttle.h"
#include <cstring>

using namespace std;

static SpeedMode::Input In(float pedal, int speed, float torque = 0,
                           int dir = 1, bool brake = false, bool valid = true) {
  SpeedMode::Input in;
  in.pedalPct = pedal;
  in.pedalValid = valid;
  in.brake = brake;
  in.dir = dir;
  in.speed = speed;
  in.torqueSpnt = torque;
  return in;
}

// One tick as ProcessThrottle runs it: speed frame, Step, a chain that cuts
// the request to chainMax (a derate), PostChain. Returns Step's request.
static float Tick(const SpeedMode::Input &in, float chainMax = 1000.0f,
                  bool frame = true) {
  if (frame)
    SpeedMode::NotifySpeedFrame();
  float out = SpeedMode::Step(in);
  SpeedMode::PostChain(MIN(out, chainMax));
  return out;
}

static void SmParams(int throtmode) {
  Param::SetInt(Param::throtmode, throtmode);
  Param::SetInt(Param::spdmax, 3000);
  Param::SetInt(Param::spdmaxrev, 1000);
  Param::SetInt(Param::spdrampup, 1500);
  Param::SetInt(Param::spdrampdn, 2000);
  Param::SetFloat(Param::spdkp, 2);
  Param::SetFloat(Param::spdki, 1);
  Param::SetFloat(Param::spdff, 0);
  Param::SetInt(Param::spdflt, 4);
  Param::SetInt(Param::spdzero, 150);
  Param::SetInt(Param::spdzerofade, 300);
  Param::SetFloat(Param::spdease, 0);
  Param::SetFloat(Param::spdeaserate, 30);
  Param::SetInt(Param::revRegen, 0);
  Throttle::throtmax = 100;
  Throttle::throtmaxRev = 30;
  Throttle::regenmax = -10;
  Throttle::regenRpm = 1500;
  Throttle::regenendRpm = 100;
  Throttle::speedLimit = 2200;
}

// Speed mode in effect: entered at standstill with the pedal at 0.
static void SmSetup() {
  SpeedMode::Reset();
  SmParams(1);
  Tick(In(0, 0));
}

static void TestTorqueModeUnchanged() {
  SpeedMode::Reset();
  SmParams(0);
  bool same = true;
  for (int i = 0; i < 400; i++) {
    float t = (float)((i * 37) % 230) - 110.3f + 0.001f * i;
    SpeedMode::Input in = In((float)(i % 101), (i * 53) % 4000, t,
                             (i % 7 == 0) ? 0 : 1, i % 11 == 0, i % 13 != 0);
    float out = Tick(in, (float)(i % 50), i % 3 != 0);
    same = same && memcmp(&out, &t, sizeof(float)) == 0;
  }
  ASSERT(same && SpeedMode::mode == 0 &&
         !(SpeedMode::flags & SpeedMode::FLAG_SPEED_MODE));
}

static void TestSetpointRampsAtSpdrampup() {
  SmSetup();
  // Pedal 50 % of spdmax 3000 is 1500 rpm; 1500 rpm/s is 15 rpm per tick.
  bool exact = true;
  for (int i = 1; i <= 50; i++) {
    Tick(In(50, 0));
    float want = 15.0f * i;
    exact = exact && SpeedMode::rpmSp > want - 0.01f &&
            SpeedMode::rpmSp < want + 0.01f;
  }
  ASSERT(exact && SpeedMode::rpmTarget == 1500);
}

static void TestSetpointClampedToRevlim() {
  SmSetup();
  Tick(In(100, 0)); // 3000 rpm asked, revlim 2200
  ASSERT(SpeedMode::rpmTarget == 2200);
}

static void TestOutputInsideClamp() {
  SmSetup();
  bool inside = true;
  // Pedal steps and speeds far either side of the setpoint, forward.
  for (int i = 0; i < 600; i++) {
    int speed = (i / 50) % 2 ? 2600 : 400 + (i % 50) * 10;
    float pedal = (i / 100) % 2 ? 0.0f : 80.0f;
    if (pedal == 0.0f && i % 100 == 0)
      continue;
    Tick(In(pedal, speed));
    float lo;
    if (speed < 100 || speed < Throttle::regenendRpm)
      lo = 0;
    else if (speed < Throttle::regenRpm)
      lo = utils::changeFloat(speed, Throttle::regenendRpm, Throttle::regenRpm,
                              0, Throttle::regenmax);
    else
      lo = Throttle::regenmax;
    inside = inside && SpeedMode::piOut <= Throttle::throtmax + 1e-4f &&
             SpeedMode::piOut >= lo - 1e-4f &&
             SpeedMode::integral <= Throttle::throtmax + 1e-4f &&
             SpeedMode::integral >= lo - 1e-4f;
  }
  // Reverse: throtmaxRev, and no regen with revRegen off.
  bool rev = true;
  SmSetup();
  for (int i = 0; i < 200; i++) {
    Tick(In(i < 100 ? 100.0f : 0.0f, i < 100 ? 200 : 900, 0, -1));
    rev =
        rev && SpeedMode::piOut <= 30.0f + 1e-4f && SpeedMode::piOut >= -1e-4f;
  }
  ASSERT(inside && rev);
}

static void TestAntiWindupUnderDerate() {
  SmSetup();
  // Setpoint 2200 rpm, shaft held at 1000 rpm, a derate cutting the request
  // to 20 % for 5 s, then released.
  bool windupFlag = true;
  for (int i = 0; i < 500; i++) {
    Tick(In(100, 1000), 20.0f);
    if (i > 200)
      windupFlag =
          windupFlag && (SpeedMode::flags & SpeedMode::FLAG_WINDUP) != 0;
  }
  float held = SpeedMode::integral;
  float out = Tick(In(100, 1000)); // released
  ASSERT(windupFlag && held <= 20.0f + 1e-3f && out <= 20.0f + 30.0f &&
         !(SpeedMode::flags & SpeedMode::FLAG_WINDUP));
}

static void TestSetpointWaitsUnderCut() {
  SmSetup();
  // A derate to zero at 1000 rpm, setpoint 2200: the integrator reaches its
  // floor (the regen limit, -6.4 % at 1000 rpm) and the rest of the cut holds
  // the setpoint down to where P cancels it: 1000 + 6.4 / 0.02 = 1321 rpm.
  for (int i = 0; i < 500; i++)
    Tick(In(100, 1000), 0.0f);
  float heldSp = SpeedMode::rpmSp;
  float out = Tick(In(100, 1000)); // released: no step, then the ramp
  ASSERT(heldSp > 1300.0f && heldSp < 1340.0f && ABS(out) < 0.5f &&
         SpeedMode::rpmSp <= heldSp + 15.0f + 0.01f);
}

// Builds up some integral, then checks one exit.
static bool ExitCase(SpeedMode::Input in, int reason, float want,
                     bool frame = true) {
  SmSetup();
  for (int i = 0; i < 300; i++)
    Tick(In(60, 1200));
  bool hadIntegral = SpeedMode::integral > 1.0f;
  float out = Tick(in, 1000.0f, frame);
  return hadIntegral && out == want && SpeedMode::integral == 0 &&
         SpeedMode::exitReason == reason && (SpeedMode::flags >> 4) == reason;
}

static void TestExitsResetIntegralAndZeroTorque() {
  bool brake = ExitCase(In(60, 1200, -7.5f, 1, true), SpeedMode::EXIT_BRAKE,
                        -7.5f); // torque mode's brake regen path
  bool pedal =
      ExitCase(In(60, 1200, 33, 1, false, false), SpeedMode::EXIT_PEDAL, 0);
  bool neutral = ExitCase(In(60, 1200, 33, 0), SpeedMode::EXIT_NEUTRAL, 0);
  bool park = ExitCase(In(60, 1200, 33, 2), SpeedMode::EXIT_NEUTRAL, 0);
  bool dirChange = ExitCase(In(60, 1200, 33, -1), SpeedMode::EXIT_DIRCHANGE, 0);
  // ... held while rolling, through neutral too, released below 50 rpm
  float held = Tick(In(60, 600, 33, -1));
  Tick(In(60, 500, 33, 0));
  float heldN = Tick(In(60, 400, 33, -1));
  bool stillHeld = held == 0 && heldN == 0 &&
                   SpeedMode::exitReason == SpeedMode::EXIT_DIRCHANGE;
  Tick(In(60, 40, 33, -1));
  bool released = SpeedMode::exitReason == SpeedMode::EXIT_NONE;
  SmSetup(); // forward, then neutral, then reverse while moving
  for (int i = 0; i < 50; i++)
    Tick(In(60, 1200));
  Tick(In(60, 1200, 0, 0));
  Tick(In(60, 1200, 33, -1));
  bool viaNeutral = SpeedMode::exitReason == SpeedMode::EXIT_DIRCHANGE;

  // Stale: no speed frame for more than STALE_TICKS ticks.
  SmSetup();
  for (int i = 0; i < 300; i++)
    Tick(In(60, 1200));
  bool staleBefore = true;
  for (int i = 0; i < SpeedMode::STALE_TICKS - 1; i++)
    staleBefore = staleBefore && Tick(In(60, 1200), 1000.0f, false) != 0.0f;
  float out = 1;
  for (int i = 0; i < 2; i++)
    out = Tick(In(60, 1200, 33), 1000.0f, false);
  bool stale = staleBefore && out == 0 && SpeedMode::integral == 0 &&
               SpeedMode::exitReason == SpeedMode::EXIT_STALE;

  // Leaving run mode.
  SmSetup();
  for (int i = 0; i < 300; i++)
    Tick(In(60, 1200));
  SpeedMode::Exit(SpeedMode::EXIT_NOTRUN);
  bool notrun = SpeedMode::integral == 0 &&
                SpeedMode::exitReason == SpeedMode::EXIT_NOTRUN;

  ASSERT(brake && pedal && neutral && park && dirChange && stillHeld &&
         released && viaNeutral && stale && notrun);
}

static void TestReentryStartsFromMeasuredSpeed() {
  SmSetup();
  for (int i = 0; i < 300; i++)
    Tick(In(60, 1200));
  Tick(In(60, 1200, -5, 1, true)); // brake
  Tick(In(60, 900));               // brake released at 900 rpm
  ASSERT(SpeedMode::rpmSp > 900.0f && SpeedMode::rpmSp <= 915.0f &&
         SpeedMode::exitReason == SpeedMode::EXIT_NONE);
}

static void TestModeChangeOnlyAtStandstill() {
  SpeedMode::Reset();
  SmParams(0);
  Tick(In(0, 1000, 5)); // torque mode, moving
  Param::SetInt(Param::throtmode, 1);
  float moving = Tick(In(0, 1000, 5));
  bool refused = SpeedMode::mode == 0 && moving == 5.0f &&
                 (SpeedMode::flags & SpeedMode::FLAG_MODE_HELD);
  float pedalDown = Tick(In(20, 10, 5));
  bool refusedPedal = SpeedMode::mode == 0 && pedalDown == 5.0f &&
                      (SpeedMode::flags & SpeedMode::FLAG_MODE_HELD);
  // Standstill, pedal up: torque mode asks 0 there (no regen under 100 rpm).
  float accepted = Tick(In(0, 0, 0));
  bool noStep = SpeedMode::mode == 1 && ABS(accepted) < 0.01f &&
                !(SpeedMode::flags & SpeedMode::FLAG_MODE_HELD) &&
                (SpeedMode::flags & SpeedMode::FLAG_SPEED_MODE);
  ASSERT(refused && refusedPedal && noStep);
}

static void TestZeroFadeToOffPedalRequest() {
  SmSetup();
  for (int i = 0; i < 300; i++)
    Tick(In(10, 300)); // 300 rpm asked
  // Pedal up: the setpoint ramps to 0 at 20 rpm per tick, passes spdzero
  // (150 rpm), and the request fades to torque mode's (-3 %) over 300 ms.
  int fadeStart = -1, fadeEnd = -1;
  float out = 0;
  for (int i = 0; i < 100; i++) {
    out = Tick(In(0, 140, -3));
    if (fadeStart < 0 && (SpeedMode::flags & SpeedMode::FLAG_ZERO_FADE))
      fadeStart = i;
    if (fadeEnd < 0 && SpeedMode::fadeWeight >= 1.0f)
      fadeEnd = i;
  }
  ASSERT(fadeStart >= 0 && fadeEnd - fadeStart >= 29 &&
         fadeEnd - fadeStart <= 31 && out == -3.0f && SpeedMode::integral == 0);
}

// Speed swinging either side of a 1500 rpm setpoint, so the request keeps
// crossing zero. Records each tick's request.
static void CrossZero(float band, float *out, int n) {
  SmSetup();
  Param::SetFloat(Param::spdkp, 14);
  Param::SetInt(Param::spdflt, 0);
  Param::SetFloat(Param::spdease, band);
  for (int i = 0; i < 200; i++) // the shaft follows the ramp: no integral
    Tick(In(50, (int)SpeedMode::rpmSp));
  for (int i = 0; i < n; i++)
    out[i] = Tick(In(50, (i / 40) % 2 ? 1450 : 1550));
}

static void TestEaseSlowsOnlyNearZero() {
  static float off[400], on[400];
  CrossZero(0, off, 400);
  CrossZero(2, on, 400);
  // Off: a full step across zero in one tick. On: no tick that starts or ends
  // inside the band moves more than the rate past the band's edge, the request
  // still reaches both sides, and it is unlimited outside the band.
  float biggestOff = 0;
  bool slow = true, pos = false, neg = false, fast = false;
  for (int i = 1; i < 400; i++) {
    biggestOff = MAX(biggestOff, ABS(off[i] - off[i - 1]));
    float a = on[i - 1], b = on[i];
    if (ABS(a) <= 2.0f)
      slow = slow && ABS(b - a) <= 0.3f + 1e-3f;
    slow = slow && !(a > 2.0f && b < 2.0f - 0.301f) &&
           !(a < -2.0f && b > -2.0f + 0.301f);
    pos = pos || b > 2.0f;
    neg = neg || b < -2.0f;
    fast = fast || ABS(b - a) > 1.0f;
  }
  ASSERT(biggestOff > 8.0f && slow && pos && neg && fast);
}

static void TestEaseNeverSlowsExitsOrLimits() {
  bool ok = true;
  const int reasons[] = {SpeedMode::EXIT_PEDAL, SpeedMode::EXIT_NEUTRAL,
                         SpeedMode::EXIT_BRAKE};
  for (int c = 0; c < 3; c++) {
    SmSetup();
    Param::SetFloat(Param::spdease, 20); // widest band, slowest rate
    Param::SetFloat(Param::spdeaserate, 1);
    for (int i = 0; i < 3000; i++)
      Tick(In(60, 1200));
    bool driving = SpeedMode::piOut > 5.0f;
    float out = Tick(In(60, 1200, -7.5f, c == 1 ? 0 : 1, c == 2, c != 0));
    ok = ok && driving && SpeedMode::exitReason == reasons[c] &&
         out == (c == 2 ? -7.5f : 0.0f);
    // Back in: the request starts again from what the exit sent, slowly
    float again = Tick(In(60, 1200));
    ok = ok && ABS(again - out) <= 0.011f;
  }
  // The regen taper still wins: at 90 rpm no regen is allowed
  SmSetup();
  Param::SetFloat(Param::spdease, 20);
  Param::SetFloat(Param::spdeaserate, 1);
  for (int i = 0; i < 1500; i++)
    Tick(In(20, 1500));
  bool regen = SpeedMode::piOut < -2.0f;
  ok = ok && regen && Tick(In(20, 90)) >= 0.0f;
  ASSERT(ok);
}

static void TestSpeedLogFrames() {
  SmSetup();
  for (int i = 0; i < 20; i++)
    Tick(In(50, 0));
  uint8_t d[8];
  GovLog::Pack4A4(d);
  int target = d[0] | (d[1] << 8);
  int sp = d[2] | (d[3] << 8);
  int16_t integ = (int16_t)(d[4] | (d[5] << 8));
  int16_t out = (int16_t)(d[6] | (d[7] << 8));
  bool f4 = target == 1500 && sp == 300 &&
            integ == GovLog::SatS16(SpeedMode::integral * 100) &&
            out == GovLog::SatS16(SpeedMode::piOut * 100);
  GovLog::Pack4A5(d);
  bool f5 = (d[0] | (d[1] << 8)) == 2 * 32 && (d[2] | (d[3] << 8)) == 32 &&
            (d[4] | (d[5] << 8)) == 0 && d[6] == 1 && d[7] == SpeedMode::flags;
  ASSERT(f4 && f5);
}

void SpeedModeTest::RunTest() {
  TestTorqueModeUnchanged();
  TestSetpointRampsAtSpdrampup();
  TestSetpointClampedToRevlim();
  TestOutputInsideClamp();
  TestAntiWindupUnderDerate();
  TestSetpointWaitsUnderCut();
  TestExitsResetIntegralAndZeroTorque();
  TestReentryStartsFromMeasuredSpeed();
  TestModeChangeOnlyAtStandstill();
  TestZeroFadeToOffPedalRequest();
  TestEaseSlowsOnlyNearZero();
  TestEaseNeverSlowsExitsOrLimits();
  TestSpeedLogFrames();
  SpeedMode::Reset();
  Param::SetInt(Param::throtmode, 0);
}
