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

#include "chargers/CayenneCharger.h"
#include "chargers/Foccci.h"
#include "errormessage.h"
#include "test_list.h"
#include "vag_hvk.h"
#include <cstring>
#include <map>

using namespace std;

static map<int, int> errorCount;

// Stand-in for the error log, counts what the drivers report
void ErrorMessage::Post(ERROR_MESSAGE_NUM err) { errorCount[err]++; }

namespace {
class FakeCan : public CanHardware {
public:
  void SetBaudrate(enum baudrates) {}
  void Send(uint32_t id, uint32_t data[2], uint8_t len, bool) {
    count[id]++;
    length[id] = len;
    memcpy(last[id].b, data, 8);
  }
  void ConfigureFilters() {}
  struct Frame {
    uint8_t b[8];
  };
  map<uint32_t, int> count;
  map<uint32_t, int> length;
  map<uint32_t, Frame> last;
};

struct Bench {
  FakeCan can;
  CayenneCharger chg{}; // zeroed, like the static object in the firmware
  bool charging = false;
  bool talking = true;
  bool fault = false;
  int error = 0; // HVLM_ChargerErrorStatus
  int pilot = 0; // LAD_CP_Erkennung, 1=detected
  int mode = 1;
  int tick = 0;

  Bench(int chgInterface = ChargeInterfaces::Foccci) {
    errorCount.clear();
    Param::SetInt(Param::interface, chgInterface);
    Param::SetInt(Param::ShuntType, 1);
    Param::SetInt(Param::Inverter, 0);
    Param::SetInt(Param::opmode, MOD_OFF);
    Param::SetInt(Param::Voltspnt, 395);
    Param::SetInt(Param::Pwrspnt, 12000);
    Param::SetFloat(Param::BMS_ChargeLim, 100);
    Param::SetFloat(Param::udc, 350);
    Param::SetFloat(Param::idc, 0);
    chg.SetCanInterface(&can);
  }

  void Lad01(int m, int acV, int hvV, int hvIraw, int temp = 60) {
    uint8_t b[8] = {0};
    b[1] = (m << 4) | ((acV & 1) << 7);
    b[2] = acV >> 1;
    b[3] = hvV & 0xFF;
    b[4] = ((hvV >> 8) & 3) | ((hvIraw & 0x3F) << 2);
    b[5] = (hvIraw >> 6) & 0xF;
    b[6] = temp;
    Decode(0x564, b);
  }

  void Lad02(bool chargerFault) {
    uint8_t b[8] = {0};
    b[2] = 68; // 6800W, as in the e-Golf charge log
    b[4] = pilot << 3;
    b[7] = chargerFault ? 0x80 : 0;
    Decode(0x67E, b);
  }

  void Hvlm04() {
    uint8_t b[8] = {0};
    b[4] = (error & 3) << 6;
    b[5] = (error >> 2) & 1;
    Decode(0x53C, b);
  }

  void Decode(int id, uint8_t *b) {
    uint32_t d[2];
    memcpy(d, b, 8);
    chg.DecodeCAN(id, d);
  }

  // Runs the driver as stm32_vcu.cpp does
  void Run(int ticks, bool runCh = true, bool acReq = true) {
    for (int i = 0; i < ticks; i++, tick++) {
      if (talking && tick % 10 == 0) {
        Lad01(mode, 230, 350, 510 + 50);
        Lad02(fault);
        Hvlm04();
      }
      if (tick % 2 == 0)
        charging = chg.ControlCharge(runCh, acReq);
      Param::SetInt(Param::opmode, charging ? MOD_CHARGE : MOD_OFF);
      chg.Task100Ms();
      VagHvk::Task100Ms();
    }
  }

  int RequestedRaw() { // HVEM_SollStrom_HV, 0.2A/bit, offset -204.4A
    return (can.last[0x552].b[4] >> 1) | ((can.last[0x552].b[5] & 0xF) << 7);
  }

  int RequestedAmps() { return (RequestedRaw() - 1022) / 5; }

  int BatteryLimitAmps() { // BMS_02 maximum charge current, 1A/bit
    uint8_t *b = can.last[0x1A1].b;
    return (b[2] >> 7) | (b[3] << 1) | ((b[4] & 3) << 9);
  }
};
} // namespace

static void TestWakeSentOncePerSecondWhileChargeWanted() {
  Bench b;
  b.Run(100);
  ASSERT(b.can.count[0x570] == 10 && b.can.last[0x570].b[0] == 0xFF);
}

static void TestNoWakeWithoutChargeRequest() {
  Bench b;
  b.Run(100, true, false);
  ASSERT(b.can.count[0x570] == 0);
}

static void TestNoWakeWhileDriving() {
  Bench b;
  b.chg.ControlCharge(true, true);
  Param::SetInt(Param::opmode, MOD_RUN);
  for (int i = 0; i < 50; i++) {
    b.chg.Task100Ms();
    VagHvk::Task100Ms();
  }
  ASSERT(b.can.count[0x570] == 0);
}

static void TestNoLockOrFlapMessages() {
  Bench b;
  b.Run(100);
  b.chg.Task200Ms();
  ASSERT(b.can.count[0x184] == 0 && b.can.count[0x583] == 0 &&
         b.can.count[0x17B] == 0);
}

static void TestCurrentRoundsDown() {
  Bench b;
  Param::SetInt(Param::Pwrspnt, 350 * 16 - 10); // 15.97A
  b.Run(60);
  ASSERT(b.RequestedAmps() == 15);
}

static void TestCurrentRequestIsCappedAndReported() {
  Bench b;
  b.Run(60);
  ASSERT(b.RequestedAmps() == 32 && Param::GetInt(Param::ChgIreq) == 32);
}

static void TestCurrentRequestScaling() {
  Bench b;
  b.Run(20, true, false);               // no charge request
  bool zero = b.RequestedRaw() == 1022; // 0A, not -204.4A
  Param::SetInt(Param::Pwrspnt, 350 * 10 + 10);
  b.Run(60);
  // (10A + 204.4A) / 0.2A
  ASSERT(zero && b.RequestedRaw() == 1072 && b.BatteryLimitAmps() == 10 &&
         Param::GetInt(Param::ChgIreq) == 10);
}

static void TestCurrentTapersButKeeps1A() {
  Bench b;
  Param::SetFloat(Param::udc, 394.5f);
  b.Run(60);
  ASSERT(b.RequestedAmps() == 1);
}

static void TestFaultWhileStartingOnlyHoldsCurrent() {
  Bench b;
  b.fault = true;
  b.Run(100);
  bool held = b.charging && b.RequestedAmps() == 0;
  b.fault = false;
  b.Run(60);
  ASSERT(held && b.charging && b.RequestedAmps() == 32);
}

static void TestLastingFaultStopsChargeUntilRequestRemoved() {
  Bench b;
  b.Run(250);
  bool was = b.charging;
  b.fault = true;
  b.Run(30);
  bool stopped = !b.charging;
  b.fault = false;
  b.Run(100);
  bool latched = !b.charging;
  b.Run(4, true, false);
  b.Run(4);
  ASSERT(was && stopped && latched && b.charging &&
         errorCount[ERR_CHGFAULT] > 0);
}

static void TestErrorStatusOnlyWarns() {
  bool ok = true;
  for (int error = 1; error <= 3; error++) {
    Bench b;
    b.error = error;
    b.Run(100);
    // Current is requested straight away, the warning waits for the start
    ok = ok && b.RequestedAmps() == 32 && errorCount.empty();
    b.Run(400);
    ok = ok && b.charging && b.RequestedAmps() == 32 &&
         Param::GetInt(Param::ChgErr) == error && errorCount[ERR_CHGWARN] > 0 &&
         errorCount[ERR_CHGFAULT] == 0;
  }
  ASSERT(ok);
}

static void TestFailModeStopsCharge() {
  Bench b;
  b.Run(250);
  bool was = b.charging;
  b.mode = 5;
  b.Run(80);
  ASSERT(was && !b.charging && b.RequestedAmps() == 0 &&
         errorCount[ERR_CHGFAULT] > 0);
}

static void TestSilentChargerStopsCharge() {
  Bench b;
  b.Run(250);
  bool was = b.charging;
  b.talking = false;
  b.Run(80);
  ASSERT(was && !b.charging && Param::GetInt(Param::ChgState) == 8 &&
         errorCount[ERR_CANTIMEOUT] > 0);
}

static void TestHealthyChargeKeepsRunning() {
  Bench b;
  b.Run(5000);
  ASSERT(b.charging && b.RequestedAmps() == 32 && errorCount.empty());
}

static void TestWarnsWhenChargerNeverStarts() {
  Bench b;
  b.mode = 0; // stays in standby
  b.Run(250);
  ASSERT(b.charging && errorCount[ERR_CHGWARN] > 0);
}

static void TestInitValuesAreIgnored() {
  Bench b;
  Param::SetInt(Param::ShuntType, 0);
  Param::SetFloat(Param::udc, 0);
  b.Lad01(7, 510, 1022, 1022, 254);
  bool ignored = Param::GetInt(Param::udc) == 0 &&
                 Param::GetInt(Param::idc) == 0 &&
                 Param::GetInt(Param::AC_Volts) == 0;
  b.Lad01(1, 230, 359, 510 + 94);
  ASSERT(ignored && Param::GetInt(Param::udc) == 359 &&
         Param::GetInt(Param::idc) == 18 &&
         Param::GetInt(Param::AC_Volts) == 230);
}

static void TestStatusIsPublished() {
  Bench b;
  b.Run(20);
  bool ok = Param::GetInt(Param::ChgState) == 1 &&
            Param::GetInt(Param::ChgPilot) == 0 &&
            Param::GetInt(Param::ChgPwrAvail) == 6800;
  b.pilot = 1;
  b.Run(20);
  ok = ok && Param::GetInt(Param::ChgPilot) == 1;
  b.talking = false; // a silent charger must not show a detected pilot
  b.Run(80);
  ASSERT(ok && Param::GetInt(Param::ChgPilot) == 0);
}

static void TestFoccciGoingQuietEndsAcCharge() {
  FakeCan can;
  FoccciClass foccci;
  foccci.SetCanInterface(&can);
  Param::SetInt(Param::opmode, MOD_CHARGE);
  uint8_t b[8] = {0, 32, 0, 3, 2, 1, 0, 0}; // 32A, AC ready, plugged in
  uint32_t d[2];
  memcpy(d, b, 8);

  bool steady = true;
  for (int i = 0; i < 100; i++) {
    foccci.DecodeCAN(0x357, d);
    foccci.Task100Ms();
    steady = steady && foccci.ACRequest(true);
  }
  steady = steady && Param::GetInt(Param::PilotLim) == 32;

  for (int i = 0; i < 20; i++)
    foccci.Task100Ms();
  bool ended = !foccci.ACRequest(true) && Param::GetInt(Param::PilotLim) == 0;

  foccci.DecodeCAN(0x357, d);
  ASSERT(steady && ended && foccci.ACRequest(true));
}

void CayenneTest::RunTest() {
  TestWakeSentOncePerSecondWhileChargeWanted();
  TestNoWakeWithoutChargeRequest();
  TestNoWakeWhileDriving();
  TestNoLockOrFlapMessages();
  TestCurrentRoundsDown();
  TestCurrentRequestIsCappedAndReported();
  TestCurrentRequestScaling();
  TestCurrentTapersButKeeps1A();
  TestFaultWhileStartingOnlyHoldsCurrent();
  TestLastingFaultStopsChargeUntilRequestRemoved();
  TestErrorStatusOnlyWarns();
  TestFailModeStopsCharge();
  TestSilentChargerStopsCharge();
  TestHealthyChargeKeepsRunning();
  TestWarnsWhenChargerNeverStarts();
  TestInitValuesAreIgnored();
  TestStatusIsPublished();
  TestFoccciGoingQuietEndsAcCharge();
}
