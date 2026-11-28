/*
 * This file is part of the ZombieVerter project.
 *
 * Copyright (C) 2020 Johannes Huebner <dev@johanneshuebner.com>
 *               2021-2022 Damien Maguire <info@evbmw.com>
 * Yes I'm really writing software now........run.....run away.......
 *               2024-     Tom de Bree <Tom@voltinflux.com>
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

#include "leafinv.h"
#include "NissLeafMng.h"
#include "my_fp.h"
#include "my_math.h"
#include "params.h"
#include "stm32_can.h"
#include "utils.h"

// Fault clear over diagnostic CAN, the same way Leafspy clears DTCs.
// At full charge the inverter can latch a fault (0x1DA byte 6) ~0.3-1.5s
// after it powers up. When that happens at standstill we ask it to clear its
// fault codes. Each outcome is posted once per key cycle to the error log:
//   INVFAULT   startup fault seen, clear requests starting
//   INVCLRACK  inverter accepted the clear request
//   INVCLRNAK  inverter rejected the clear request
//   INVCLRDONE error bit dropped after the clear request
#define INV_DIAG_REQ 0x784          // diagnostic request to inverter (MC)
#define INV_DIAG_RESP 0x78C         // diagnostic response from inverter
#define INV_SILENT_TICKS 100        // 0x1DA absent 1s = inverter powered off
#define INV_CLR_WINDOW_TICKS 1000   // only clear in first 10s after power-up
#define INV_FAULT_DEBOUNCE 20       // error must persist 200ms
#define INV_CLR_STEP_TICKS 10       // 100ms between session and clear request
#define INV_CLR_WAIT_TICKS 100      // wait 1s for the error to drop
#define INV_CLR_MAX_ATTEMPTS 3      // clear attempts per inverter power-up
#define INV_CLR_MAX_RPM 100         // only clear below this motor speed

#define POSTED_FAULT 0x01
#define POSTED_ACK 0x02
#define POSTED_NAK 0x04
#define POSTED_DONE 0x08

/*Info on running Leaf Gen 2 PDM
IDs required :
0x1D4 VCM (10ms)
0x1DB LBC (10ms)
0x1DC LBC (10ms)
0x1F2 VCM (10ms)
0x50B VCM (100ms)
0x55B LBC (100ms)
0x59E LBC (500ms)
0x5BC LBC (100ms)
PDM sends:
0x390 (100ms)
0x393 (100ms)
0x679 on evse plug insert

*/

void LeafINV::SetCanInterface(CanHardware *c) {
  NissLeafMng::SetCanInterface(
      c); // set Leaf VCM messages on same bus as Inverter
  can = c;

  can->RegisterUserMessage(0x1DA); // Leaf inv msg
  can->RegisterUserMessage(0x55A); // Leaf inv msg
  can->RegisterUserMessage(INV_DIAG_RESP); // Leaf inv diagnostic response
}

void LeafINV::DecodeCAN(int id, uint32_t data[2]) {
  uint8_t *bytes =
      (uint8_t *)data; // arrgghhh this converts the two 32bit array into bytes.
                       // See comments are useful:)

  if (id == 0x1DA) // THIS MSG CONTAINS INV VOLTAGE, MOTOR SPEED AND ERROR STATE
  {
    voltage = (bytes[0] * 2); // MEASURED VOLTAGE FROM LEAF INVERTER

    if (Param::GetInt(Param::ShuntType) == 0 &&
        voltage <
            420) // Only populate if no shunt is used and voltage is under 420
    {
      Param::SetFloat(Param::udc, voltage);
    }

    int16_t parsed_speed = (bytes[4] << 7) | bytes[5] >> 1;
    if (parsed_speed > 0x3fff)
      parsed_speed -= 0x7fff; // 15 bit signed conversion
    // speed = (parsed_speed == 0x7fff ? 0 : parsed_speed);//LEAF MOTOR RPM
    speed = parsed_speed;
    error = (bytes[6] & 0xb0) != 0x00; // INVERTER ERROR STATE
    rxCount++;

  } else if (id == 0x55A) // THIS MSG CONTAINS INV TEMP AND MOTOR TEMP
  {
    inv_temp = fahrenheit_to_celsius(bytes[2]);   // INVERTER TEMP
    motor_temp = fahrenheit_to_celsius(bytes[1]); // MOTOR TEMP
  } else if (id == INV_DIAG_RESP) // single frame diagnostic response
  {
    // 0x7F 0x14 0x78 is "response pending", the real answer follows
    if (bytes[1] == 0x7F && bytes[3] == 0x78)
      return;
    diagNrc = bytes[1] == 0x7F ? bytes[3] : 0;
    diagReply = bytes[1] == 0x7F ? 0x7F : bytes[1];
  }
}

void LeafINV::SendDiag(uint8_t len, uint8_t b1, uint8_t b2, uint8_t b3,
                       uint8_t b4) {
  // Callers pass 0xFF for unused bytes, frames are padded with 0xFF
  uint8_t bytes[8] = {len, b1, b2, b3, b4, 0xFF, 0xFF, 0xFF};
  can->Send(INV_DIAG_REQ, (uint32_t *)bytes, 8);
}

// ErrorMessage::UnpostAll() runs every 10ms in run mode, so guard each entry
// here or it would be posted every tick and flood the 4 entry error log.
void LeafINV::PostOnce(uint8_t bit, ERROR_MESSAGE_NUM msg) {
  if (!(postedMask & bit)) {
    postedMask |= bit;
    ErrorMessage::Post(msg);
  }
}

void LeafINV::ClearFaultTask10Ms() {
  // Restart the clear window each time the inverter starts talking again
  uint32_t rx = rxCount;
  if (rx != lastRxCount) {
    lastRxCount = rx;
    if (silentTicks >= INV_SILENT_TICKS) {
      wakeTicks = 0;
      clrAttempts = 0;
      faultTicks = 0;
    }
    silentTicks = 0;
  } else if (silentTicks < 0xFFFF) {
    silentTicks++;
  }
  if (wakeTicks < 0xFFFF)
    wakeTicks++;

  // Handle any diagnostic reply
  uint8_t reply = diagReply;
  if (reply != 0) {
    diagReply = 0;
    if (reply == 0x54) {
      PostOnce(POSTED_ACK, ERR_INVCLRACK);
    } else if (reply == 0x7F) {
      PostOnce(POSTED_NAK, ERR_INVCLRNAK);
      if (diagNrc == 0x11 || diagNrc == 0x12)
        useUdsClear = !useUdsClear; // try the other clear format next time
    }
  }

  if (stepTicks > 0) {
    stepTicks--;
    return;
  }

  switch (clrStep) {
  case 0: // idle, watch for the startup fault
    if (error && silentTicks < INV_SILENT_TICKS) {
      if (faultTicks < 0xFFFF)
        faultTicks++;
    } else {
      faultTicks = 0;
    }
    if (faultTicks >= INV_FAULT_DEBOUNCE && wakeTicks < INV_CLR_WINDOW_TICKS &&
        ABS(speed) < INV_CLR_MAX_RPM && clrAttempts < INV_CLR_MAX_ATTEMPTS) {
      PostOnce(POSTED_FAULT, ERR_INVFAULT);
      clearing = true;
      clrStep = 1;
    }
    break;

  case 1: // start diagnostic session
    SendDiag(0x02, 0x10, 0xC0, 0xFF, 0xFF);
    stepTicks = INV_CLR_STEP_TICKS;
    clrStep = 2;
    break;

  case 2: // clear all DTCs
    if (useUdsClear)
      SendDiag(0x04, 0x14, 0xFF, 0xFF, 0xFF);
    else
      SendDiag(0x03, 0x14, 0xFF, 0x00, 0xFF);
    stepTicks = INV_CLR_WAIT_TICKS;
    clrStep = 3;
    break;

  case 3: // did the fault clear?
  default:
    clrAttempts++;
    faultTicks = 0;
    if (!error) {
      PostOnce(POSTED_DONE, ERR_INVCLRDONE);
      clearing = false;
      clrStep = 0;
    } else if (clrAttempts < INV_CLR_MAX_ATTEMPTS) {
      clrStep = 1; // try again
    } else {
      clearing = false; // give up until the inverter is next powered up
      clrStep = 0;
    }
    break;
  }
}

void LeafINV::SetTorque(float torquePercent) {
  final_torque_request = (torquePercent * 2047) / 100.0f;

  if (Param::GetInt(Param::reversemotor) == 1) {
    final_torque_request *= -1; // reverse torque request to flip motor rotation
  }

  Param::SetInt(Param::torque,
                final_torque_request); // post processed final torque value sent
                                       // to inv to web interface
}

void LeafINV::Task10Ms() // ONLY RAN IN RUNMODE
{
  ClearFaultTask10Ms();

  // Hold zero torque while clearing so the motor can't lurch when the fault
  // drops with the throttle pressed
  NissLeafMng::Task10Ms(
      clearing ? 0 : final_torque_request); // This is only called when in run
                                            // mode, send torque request with it
}

void LeafINV::Task100Ms() // Always ran
{
  if (Param::GetInt(Param::opmode) != MOD_RUN) {
    // New key cycle: start the fault clear logic afresh
    silentTicks = INV_SILENT_TICKS; // treat the next 0x1DA as a power-up
    wakeTicks = 0;
    faultTicks = 0;
    stepTicks = 0;
    clrStep = 0;
    clrAttempts = 0;
    postedMask = 0;
    clearing = false;
  }

  // Inverter calling of 100ms VCM task takes precedences over PDM
  NissLeafMng::Task100Ms();
}

int8_t LeafINV::fahrenheit_to_celsius(uint16_t fahrenheit) {
  int16_t result = ((int16_t)fahrenheit - 32) * 5 / 9;
  if (result < -128)
    return -128;
  if (result > 127)
    return 127;
  return result;
}
