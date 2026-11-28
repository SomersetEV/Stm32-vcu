/*
 * This file is part of the ZombieVeter project.
 *
 * Copyright (C) 2020 Johannes Huebner <dev@johanneshuebner.com>
 *               2021-2022 Damien Maguire <info@evbmw.com>
 * Yes I'm really writing software now........run.....run away.......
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

#ifndef LEAFINV_H
#define LEAFINV_H

#include "errormessage.h"
#include "inverter.h"
#include "my_fp.h"
#include <stdint.h>

class LeafINV : public Inverter {
public:
  void DecodeCAN(int id, uint32_t data[2]);
  void Task10Ms();
  void Task100Ms();
  static bool ControlCharge(bool RunCh);
  void SetTorque(float torque);
  float GetMotorTemperature() { return motor_temp; }
  float GetInverterTemperature() { return inv_temp; }
  float GetInverterVoltage() { return voltage; }
  float GetMotorSpeed() { return speed; }
  int GetInverterState() { return error; }
  void SetCanInterface(CanHardware *c);

private:
  uint8_t nissan_crc(uint8_t *data);
  static int8_t fahrenheit_to_celsius(uint16_t fahrenheit);
  void ClearFaultTask10Ms();
  void SendDiag(uint8_t len, uint8_t b1, uint8_t b2, uint8_t b3, uint8_t b4);
  void PostOnce(uint8_t bit, ERROR_MESSAGE_NUM msg);
  uint32_t lastRecv;
  int16_t speed;
  int16_t inv_temp;
  int16_t motor_temp;
  bool error;
  uint16_t voltage;
  int16_t final_torque_request;

  // Fault clear over diagnostic CAN (see ClearFaultTask10Ms)
  volatile uint32_t rxCount;   // 0x1DA frames received
  volatile uint8_t diagReply;  // last 0x78C service byte, 0 = none
  volatile uint8_t diagNrc;    // negative response code if diagReply = 0x7F
  uint32_t lastRxCount;
  uint16_t silentTicks; // 10ms ticks since last 0x1DA
  uint16_t wakeTicks;   // 10ms ticks since inverter started talking
  uint16_t faultTicks;
  uint16_t stepTicks;
  uint8_t clrStep;
  uint8_t clrAttempts;
  uint8_t postedMask; // error log entries already posted this key cycle
  bool clearing;
  bool useUdsClear;
};

#endif // LEAFINV_H
