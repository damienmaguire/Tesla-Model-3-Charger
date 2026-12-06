/*
 * This file is part of the stm32-template project.
 *
 * Copyright (C) 2020 Johannes Huebner <dev@johanneshuebner.com>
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
#include <stdint.h>
#include <libopencm3/stm32/usart.h>
#include <libopencm3/stm32/timer.h>
#include <libopencm3/stm32/rtc.h>
#include <libopencm3/stm32/can.h>
#include <libopencm3/stm32/iwdg.h>
#include <libopencm3/stm32/crc.h>
#include "stm32_can.h"
#include "terminal.h"
#include "params.h"
#include "hwdefs.h"
#include "digio.h"
#include "hwinit.h"
#include "anain.h"
#include "param_save.h"
#include "my_math.h"
#include "errormessage.h"
#include "printf.h"
#include "stm32scheduler.h"
#include "PCSCan.h"

static Stm32Scheduler* scheduler;
static Can* can;
static uint32_t startTime;
static bool CAN_Enable=false;
static uint8_t PreChTmr=30;//precharge delay of 3 seconds before light off dcdc during charge mode.
static uint16_t ChgPower=0;
static uint8_t pwrDntmr=10;
static bool ZeroPower=false;
static bool DcdcRestarting=false;//true while DcdcRecovery() is holding the DC-DC switched off on purpose
//Why the charger last went to STOP. Shown in the spot value "laststop".
enum stopreasons { STOP_NONE, STOP_ENABLE, STOP_UNPLUG, STOP_OVERV, STOP_TIMEOUT, STOP_FAULT, STOP_NOCUR, STOP_ACLIVE };
static uint8_t stopReason=STOP_NONE;
static uint16_t recoverTmr=0;   //counts 100 ms steps while the inputs are good again after a stop
static uint8_t restartCnt=0;    //how many automatic restarts have been done since the cable was plugged in
static uint16_t runTicks=0;     //counts 100 ms steps of steady charging
static uint16_t noCurTicks=0;   //counts 100 ms steps of "should be charging, but current is ~0"
static uint16_t acWaitTmr=0;    //counts 100 ms steps in STOP while we wait for the AC mains to actually go away

//These two values are unmeasured guesses, not taken from a car or a bench test. They are fixed in the
//code (not parameters) to keep the param list small.
//AC_DEAD_VOLTS: below this, we treat the mains as gone.
//AC_DEAD_WAIT_TICKS: if the mains is still present, or uac is stale, after this many 100 ms steps (10 s)
//we give up and do not restart automatically (see STOP_ACLIVE).
static const float AC_DEAD_VOLTS = 50.0f;
static const uint16_t AC_DEAD_WAIT_TICKS = 100;
static const uint16_t AC_FRESH_10MS = 100;   //1 s: message 0x264 normally arrives every 100 ms

//A simple "input filter". An input only changes its filtered state after the raw input has disagreed with it
//for several readings in a row. One noisy reading (a spike on a long wire, a contact bounce) is ignored.
//This runs once every 100 ms, so "5" below means 0.5 seconds.
struct InputFilter
{
   bool state;      //the filtered (trusted) value
   uint8_t count;   //how many readings in a row have disagreed with it
};

static bool Filter(InputFilter& f, bool raw, uint8_t readingsToTurnOn, uint8_t readingsToTurnOff)
{
   if (raw == f.state)
   {
      f.count = 0;
   }
   else
   {
      f.count++;
      if (f.count >= (raw ? readingsToTurnOn : readingsToTurnOff))
      {
         f.state = raw;
         f.count = 0;
      }
   }
   return f.state;
}

static void EvseRead()
{
   const int threshProxType1 = 2200;
   const int threshProx = 3700;
   const int thresh13A = 3200;
   const int thresh20A = 2800;
   const int thresh32A = 1800;
   const int thresh63A = 1000;
   int val = AnaIn::cablelim.Get();

   if (timer_get_flag(TIM3, TIM_SR_CC2IF))
   {
      //Pilot signal: its duty cycle (in percent) tells us how much current the charging station allows.
      //The standard (IEC 61851 / SAE J1772) says: between 10% and 85% duty, amps = duty% x 0.6
      //(for example 26.7% = 16 A, 53.3% = 32 A). Above 85% duty it becomes amps = (duty% - 64) x 2.5.
      //The old code used x 0.6667 which over-reported the limit by about 11%.
      float duty = timer_get_ic_value(TIM3, TIM_IC2) / 10.0f;
      float evselim;
      if (duty > 85.0f)
         evselim = (duty - 64.0f) * 2.5f;
      else
         evselim = duty * 0.6f;
      Param::SetFloat(Param::evselim, evselim);
   }
   else
   {
      //If no PWM detected, set limit to 0
      Param::SetInt(Param::evselim, 0);
   }

   //Cable plug (proximity) detection. First work out what the voltage on the proximity pin says right now...
   static InputFilter proxFilter = { false, 0 };
   bool rawProx = false;
   int rawLim = -1;    //-1 means "this reading does not tell us the cable rating, keep the old one"
   bool manual = false;

   if (Param::GetInt(Param::inputype) == INP_TYPE2)
   {
      if (val > threshProx)
      {
         rawProx = false;
      }
      else
      {
         rawProx = true;

         if (val > thresh13A)
         {
            rawLim = 13;
         }
         else if (val > thresh20A)
         {
            rawLim = 20;
         }
         else if (val > thresh32A)
         {
            rawLim = 32;
         }
         else if (val > thresh63A)
         {
            rawLim = 63;
         }
      }
   }
   else if (Param::GetInt(Param::inputype) == INP_TYPE1)
   {
      if (val > threshProxType1)
      {
         rawProx = false;
      }
      else
      {
         rawProx = true;
         rawLim = 40;
      }
   }
   else
   {
      manual = true;
      Param::SetInt(Param::proximity, 0);
      Param::SetInt(Param::cablelim, 32);
   }

   //...then only believe a change after it has lasted 3 readings in a row (0.3 s), so a short spike on the proximity
   //wire can no longer look like "plug pulled" and stop the charge. A real unplug is still noticed within 0.3 s.
   if (!manual)
   {
      bool prox = Filter(proxFilter, rawProx, 3, 3);
      Param::SetInt(Param::proximity, prox);

      if (!prox)
         Param::SetInt(Param::cablelim, 0);
      else if (rawLim >= 0)
         Param::SetInt(Param::cablelim, rawLim);
   }
}

static void DisableAll()
{
   DigIo::hvena_out.Clear();
   DigIo::acpres_out.Clear();
   DigIo::evseact_out.Clear();
   DigIo::pcsena_out.Clear();
   DigIo::dcdcena_out.Set();
   DigIo::chena_out.Set();
   CAN_Enable=false;
}

//Drop to J1772 state B: turn the EVSE pilot off (evseact_out, PB15) and clear "AC present"
//(acpres_out, PA3). The charging station should then stop delivering mains. This must happen
//before we take the PCS enable or CAN down, otherwise the PCS can see AC still present (or
//come back) at the wrong time and raise alert 73 (unexpectedAcInputVoltage).
//Always set ZeroPower first, so we also stop asking for charge current.
static void DropToStateB()
{
   ZeroPower=true;
   DigIo::evseact_out.Clear();
   DigIo::acpres_out.Clear();
   acWaitTmr=0;   //start the 10 s "wait for AC to go" window from this moment
}

//True when we have a fresh AC voltage reading from the PCS (message 0x264, less than 1 s old)
//and it is below 50 V. A stale uac must not be treated as "AC is gone" — it may just be an old
//value from before we dropped to state B.
static bool AcConfirmedGone()
{
   return PCSCan::UacAge10ms() <= AC_FRESH_10MS && Param::GetFloat(Param::uac) < AC_DEAD_VOLTS;
}

static bool IsEvseInput()
{
   enum inputs input = (enum inputs)Param::GetInt(Param::inputype);
   return input == INP_TYPE1 || input == INP_TYPE2 || input == INP_TYPE2_3P || input == INP_TYPE2_AUTO;
}

static bool CheckStartCondition()
{
   return (IsEvseInput() && Param::GetBool(Param::proximity) && Param::Get(Param::cablelim) > FP_FROMFLT(1.4) && Param::GetBool(Param::enable)) ||
         (!IsEvseInput() && Param::GetBool(Param::enable));

}

//Over-voltage check: is the pack voltage above the limit "udclim"?
//The PCS only tells us its HV voltage about once every 2 seconds. The old code counted 100 ms steps, so ONE
//reading above the limit was counted as 2 s worth and stopped the charge, and the charge then stayed stopped.
//Now we only count NEW readings (not the same old one again), and it takes 3 new readings above the limit in a
//row (roughly 4-6 s) to stop. One reading at or below the limit starts the count again. If no good reading has
//arrived for 5 s we cannot judge, so nothing changes.
static uint16_t overVoltLastSeq = 0;
static uint8_t overVoltHits = 0;

static void ResetVoltageCheck()
{
   overVoltHits = 0;
   overVoltLastSeq = PCSCan::HvSeq();
}

static bool CheckVoltage()
{
   if (PCSCan::HvAge10ms() > 500) return false;

   uint16_t seq = PCSCan::HvSeq();
   if (seq != overVoltLastSeq)
   {
      overVoltLastSeq = seq;
      if (Param::GetFloat(Param::udc) > Param::GetFloat(Param::udclim))
      {
         if (overVoltHits < 255) overVoltHits++;
      }
      else
      {
         overVoltHits = 0;
      }
   }

   return overVoltHits >= 3;
}

static bool CheckChargerFaults()
{
    return 0;
}

//"The charger is running, below the HV cut-off, but not delivering current."
//Used to restart a charge that has quietly stopped (the original "a few hundred Wh then no current" fault).
//Returns true once that has lasted for nocurT seconds (default 30). Setting nocurT to 0 turns this off.
//We only count when all of these are true:
//- the charger is enabled and the cable is still plugged in (or we are on a manual input)
//- the charging station is allowing current (at least 6 A on the pilot). On a manual input there is no pilot, so this is skipped.
//- we have a fresh pack voltage that is still at least 5 V below udclim, so an end-of-charge taper is not mistaken for a stall
//- we are asking for at least a little power (pacspnt at least 0.2 kW)
//- both the DC output current (idc) and the AC line current (iac) are near zero (below 0.5 A). If either is above that, we are still charging.
static bool CheckNoCurrent()
{
   int limit = Param::GetInt(Param::nocurT);
   if (limit <= 0)
   {
      noCurTicks = 0;
      return false;
   }

   bool chargerOn = !DigIo::chena_out.Get() && !ZeroPower;
   bool plugged = !IsEvseInput() || Param::GetBool(Param::proximity);
   bool evseOk = !IsEvseInput() || Param::GetFloat(Param::evselim) >= 6.0f;
   bool hvFresh = PCSCan::HvAge10ms() <= 500;
   bool belowCutoff = hvFresh && (Param::GetFloat(Param::udc) < (Param::GetFloat(Param::udclim) - 5.0f));
   bool wantPower = Param::GetFloat(Param::pacspnt) >= 0.2f;
   bool haveCurrent = (Param::GetFloat(Param::idc) > 0.5f) || (Param::GetFloat(Param::iac) > 0.5f);

   if (chargerOn && plugged && evseOk && belowCutoff && wantPower && !haveCurrent)
   {
      if (noCurTicks < 60000) noCurTicks++;
   }
   else
   {
      noCurTicks = 0;
   }

   return noCurTicks >= (uint16_t)(limit * 10);
}


static bool CheckUnplugged()
{
   return IsEvseInput() && !Param::GetBool(Param::proximity);
}


static bool CheckTimeout()
{
   uint32_t now = rtc_get_counter_val();
   uint32_t timeout = Param::GetInt(Param::timelim);


   timeout *= 60;

   return timeout > 0 && (now - startTime) > timeout;
}

static bool CheckDelay()
{
   uint32_t now = rtc_get_counter_val();
   int32_t start = Param::GetInt(Param::timedly) * 60;   //signed on purpose: the default of -1 means "no delay"
   if(start<60)
   {
       return 1;
   }
   else
   {
       return (int32_t)(now - startTime) > start;
   }

}




static void PCSEnable()
{
 static InputFilter enableFilter = { false, 0 };
 static InputFilter driveFilter = { false, 0 };
 //Charge enable: on after 2 readings (0.2 s), off after 5 readings (0.5 s).
 bool enable = Filter(enableFilter, DigIo::enable_in.Get(), 2, 5);
 Param::SetInt(Param::enable, enable);
 //Drive enable: same. A single noisy reading used to shut the whole PCS down and restart it straight away.
 bool Drv_en = Filter(driveFilter, DigIo::d2_in.Get(), 2, 5);
 Param::SetInt(Param::Drive_En, Drv_en);

}


static void ChargerStateMachine()
{
   static states state = OFF;
   uint8_t activate = Param::GetInt(Param::activate);
   uint8_t PCS_CHG_Status=Param::GetInt(Param::CHG_STAT);

  // if (!Param::GetBool(Param::enable) && !Param::GetBool(Param::Drive_En))
  // {
   //   state = OFF;
  // }

   switch (state)
   {
      default:
      case OFF:
         Param::SetInt(Param::opmode, 0);
         DisableAll();
         PreChTmr=Param::GetInt(Param::PreChT)*10;//reset precharge tmer
         pwrDntmr=10;//reset powerdown timer
         ZeroPower=true;//charger power =0 in off.
         recoverTmr=0;
         ResetVoltageCheck();//forget any earlier over-voltage readings
         runTicks=0;
         if (CheckUnplugged()) restartCnt=0;//new cable plugged in later: allow automatic restarts again
         noCurTicks=0;
         acWaitTmr=0;
         if (CheckStartCondition())
         {
            startTime = rtc_get_counter_val();
            state = WAITSTART;
         }
        if(Param::GetBool(Param::Drive_En)) state = DRIVE;
         break;
      case WAITSTART:
         if (CheckDelay()) state = ENABLE;
         if (CheckUnplugged()) state = OFF;
         break;
      case ENABLE:
         DigIo::hvena_out.Set();
         PreChTmr--;//decrement precharge timer
         if(PreChTmr==0)
         {
         DigIo::pcsena_out.Set();
         CAN_Enable=true;
         state = ACTIVATE;
         }
         break;
      case DRIVE:
         ZeroPower=true;//charger powe =0 in drive.
         DigIo::pcsena_out.Set();
         DigIo::chena_out.Set();//charger off
         Param::SetInt(Param::opmode, 2);
         if (DcdcRestarting)
            DigIo::dcdcena_out.Set();//DC-DC is being restarted (see DcdcRecovery), keep its enable line off for now
         else
            DigIo::dcdcena_out.Clear();
         CAN_Enable=true;
         if (!Param::GetBool(Param::Drive_En)) state = OFF;
         break;
      case ACTIVATE:
         Param::SetInt(Param::opmode, 1);
         startTime = rtc_get_counter_val();
         if (activate & 1)
            DigIo::chena_out.Clear();
         else
            DigIo::chena_out.Set();
         if (activate & 2)
            DigIo::dcdcena_out.Clear();
         else
            DigIo::dcdcena_out.Set();
         state = EVSEACTIVATE;
         break;
      case EVSEACTIVATE:
          if(PCS_CHG_Status==3)//Activate EVSE when PCS enters wait for AC state.
          {
         DigIo::evseact_out.Set();
         DigIo::acpres_out.Set();
         ZeroPower=false;//release zero charger power clamp
          }
         if (PCS_CHG_Status==6)//PCS is charging
         {
            if (runTicks<65535) runTicks++;
            if (runTicks>=3000) restartCnt=0;//5 minutes of steady charging: forget earlier automatic restarts
         }
         else
         {
            runTicks=0;
         }
         if (CheckVoltage())
         {
             //Pack voltage over the limit. This is the normal "battery full" end of a charge, so it stays stopped
             //(it is not restarted automatically) until the cable is pulled or the enable input is cycled.
             DropToStateB();
             stopReason=STOP_OVERV;
             state = STOP;
         }
         else if (CheckTimeout())
         {
             DropToStateB();
             stopReason=STOP_TIMEOUT;
             state = STOP;
         }

         if (CheckUnplugged())
         {
            DropToStateB();
            if (state != STOP) stopReason=STOP_UNPLUG;
            state = STOP;
         }
         if (CheckChargerFaults())
         {
            DropToStateB();
            if (state != STOP) stopReason=STOP_FAULT;
            state = STOP;
         }
         if (!Param::GetBool(Param::enable))
         {
            //The enable input has been low for 0.5 s (it is filtered, see PCSEnable).
            DropToStateB();
            if (state != STOP) stopReason=STOP_ENABLE;
            state = STOP;
         }
         if (state == EVSEACTIVATE && CheckNoCurrent())
         {
            //Charge has been sitting below the HV cut-off with essentially no current for nocurT seconds.
            //Drop to J1772 state B first, ask the PCS to shut down over CAN (charger and DC-DC pins off,
            //so 0x22A is a shutdown request), keep CAN running so we can see uac go away, then do a
            //complete clean start once AC is confirmed gone (at least 3 s, see pwrDntmr).
            DropToStateB();
            stopReason=STOP_NOCUR;
            pwrDntmr=30;
            DigIo::chena_out.Set();
            DigIo::dcdcena_out.Set();
            state = STOP;
         }
         break;
      case STOP:
         {
         ZeroPower=true;
         if(pwrDntmr!=0) pwrDntmr--;
         if(acWaitTmr<65535) acWaitTmr++;

         //Keep the PCS awake and CAN running until we have a fresh uac below 50 V (the mains has
         //actually gone after we dropped to J1772 state B), and the minimum power-down wait has
         //finished (1 s, or 3 s for a no-current stop). If AC is still present, or uac is stale,
         //after 10 s we give up: no automatic restart. This also applies to a manual (non-EVSE)
         //input: we only auto-restart if AC is confirmed gone.
         //Once DisableAll() has run, CAN is off and uac will go stale, so we must not re-check
         //AC or we would wrongly raise STOP_ACLIVE in the middle of a restart wait.
         if (CAN_Enable)
         {
            bool minWaitDone = (pwrDntmr==0);
            bool acGone = AcConfirmedGone();
            bool acTimeout = (acWaitTmr>=AC_DEAD_WAIT_TICKS) && !acGone;
            bool restartable = (stopReason==STOP_ENABLE || stopReason==STOP_UNPLUG || stopReason==STOP_NOCUR);
            if (minWaitDone && (acGone || acTimeout))
            {
               if (acTimeout && restartable)
                  stopReason=STOP_ACLIVE; //AC never went away (or uac went stale); do not restart automatically
               DisableAll();
               Param::SetInt(Param::opmode, 0);
            }
         }

         if (!CAN_Enable)
         {
            if (CheckUnplugged())
            {
               state = OFF;
            }
            else if ((stopReason==STOP_ENABLE || stopReason==STOP_UNPLUG || stopReason==STOP_NOCUR) && restartCnt<5 && CheckStartCondition())
            {
               //The charge was stopped because the enable input or the plug signal dropped out, or because
               //current disappeared while we were still below the HV cut-off, the mains has gone, and the
               //inputs are good again. Once everything has been good for 5 s, go back to OFF, which starts
               //a complete clean start-up (HV on, precharge wait, PCS enable, CAN, charge). Not more than
               //5 times per cable plug-in. Over-voltage, the time limit, and "AC still live" are
               //deliberately not restarted automatically.
               recoverTmr++;
               if (recoverTmr>=50)
               {
                  recoverTmr=0;
                  restartCnt++;
                  state = OFF;
               }
            }
            else
            {
               recoverTmr=0;
            }
         }

         }
         break;
   }

   Param::SetInt(Param::laststop, stopReason);
   Param::SetInt(Param::chgrestart, restartCnt);
   Param::SetFloat(Param::zerocur, noCurTicks / 10.0f);   //seconds of "should be charging, but current is ~0"
   Param::SetInt(Param::state, state);
}


//Restart the DC-DC converter when it has dropped out or the PCS reports it as faulted.
//Before, once the PCS latched a DC-DC fault (for example after a sudden HV voltage dip on hard
//acceleration or regen) we kept asking it to run and it stayed off until the car was switched off
//and on again. The PCS can also drop out without setting a fault bit, and just sit in Idle or Shutdown.
//Now, if the DC-DC is enabled and should be running:
//- a reported fault lasting 1 s, or
//- the DC-DC not running for 2 s, including a missing 0x224 status message,
//  (which states count as "fault" and "running" is explained in handle224 in PCSCan.cpp),
//starts the same restart: switch the DC-DC off for 3 s (enable line and CAN request together, like
//the real car's HV controller does), switch it back on, and wait 10 s before judging it again.
//After we first ask it to run we also wait 10 s, so start-up and precharge are not mistaken for a drop-out.
//This runs in drive mode, and also while charging if the DC-DC is part of the "activate" setting.
//At most 5 restarts in a row are tried (spot value dcdcretry); the count is cleared after 60 s of
//healthy running, or when we leave drive or charge. The 1 s / 2 s / 3 s / 10 s timings are educated
//guesses, not measured on a car. They are fixed in the code, not parameters, to keep the param list small.
static void DcdcRecovery()
{
   enum { RC_WATCH, RC_OFF, RC_WAIT };
   const uint8_t maxRetries = 5;
   const uint16_t graceTicks = 100;     //10 s after we first ask the DC-DC to run
   const uint16_t faultNeed = 10;       //1 s of a reported fault
   const uint16_t dropoutNeed = 20;     //2 s of "not running" with no fault
   static uint8_t rc = RC_WATCH;
   static uint16_t timer = 0;
   static uint16_t faultTicks = 0;
   static uint16_t healthyTicks = 0;
   static uint16_t grace = 0;
   static uint8_t retries = 0;
   static bool wasWatching = false;

   uint8_t st = Param::GetInt(Param::state);
   bool dcdcWanted = (Param::GetInt(Param::activate) & 2) != 0;
   bool shouldWatch = CAN_Enable && dcdcWanted && (st == DRIVE || st == EVSEACTIVATE);

   if (!shouldWatch)
   {
      //Not in drive or charge, or the DC-DC is not part of "activate": nothing to watch.
      rc = RC_WATCH;
      faultTicks = 0;
      healthyTicks = 0;
      grace = 0;
      retries = 0;
      wasWatching = false;
      DcdcRestarting = false;
      Param::SetInt(Param::dcdcretry, 0);
      return;
   }

   if (!wasWatching)
   {
      //Just started asking the DC-DC to run (entered drive, or started a charge with the DC-DC on).
      wasWatching = true;
      grace = graceTicks;
      rc = RC_WATCH;
      faultTicks = 0;
      healthyTicks = 0;
   }

   if (DcdcRestarting && st == EVSEACTIVATE)
      DigIo::dcdcena_out.Set();//keep the enable line off while we restart, also in charge mode

   switch (rc)
   {
      case RC_WATCH:
         if (grace > 0)
         {
            grace--;
            faultTicks = 0;
         }
         else if (PCSCan::DcdcFault() || !PCSCan::DcdcRunning())
         {
            healthyTicks = 0;
            if (faultTicks < 1000) faultTicks++;
         }
         else
         {
            faultTicks = 0;
            if (healthyTicks < 1000) healthyTicks++;
            if (healthyTicks >= 600) retries = 0;   //60 s of good health: forget earlier restarts
         }
         {
            uint16_t need = PCSCan::DcdcFault() ? faultNeed : dropoutNeed;
            if (grace == 0 && faultTicks >= need && retries < maxRetries)
            {
               retries++;
               faultTicks = 0;
               timer = 30;
               DcdcRestarting = true;
               DigIo::dcdcena_out.Set();               //DC-DC off (the CAN request follows this pin automatically)
               rc = RC_OFF;
            }
         }
         break;
      case RC_OFF:
         if (--timer == 0)
         {
            DcdcRestarting = false;
            DigIo::dcdcena_out.Clear();             //DC-DC on again
            timer = 100;
            rc = RC_WAIT;
         }
         break;
      case RC_WAIT:
         if (--timer == 0)
         {
            rc = RC_WATCH;                          //if it is still down we will notice and try again
         }
         break;
   }
   Param::SetInt(Param::dcdcretry, retries);
}

uint16_t ChgPwrRamp()
{
uint8_t Charger_state=Param::GetInt(Param::CHG_STAT);
uint16_t Charger_Pwr_Max=Param::GetInt(Param::pacspnt)*1000;
if(Charger_state!=6) ChgPower=0; //Set power =0 unless charger is enabled.
if(ZeroPower) ChgPower=0;
else
{
if(ChgPower<Charger_Pwr_Max)ChgPower+=10;
if(ChgPower>Charger_Pwr_Max)ChgPower-=10;
}

return ChgPower;
}


static void Ms10Task(void)
{
    PCSCan::Tick10ms();   //keeps the age of the PCS HV reading up to date (runs whether or not CAN is enabled)

    if(CAN_Enable)
    {
    //Send 10ms PCS CAN when enabled.
    PCSCan::Msg13D();
    PCSCan::Msg22A();
    PCSCan::Msg3B2();

    }

}

static void Ms50Task(void)
{
    if(CAN_Enable)
    {
    //Send 50ms PCS CAN when enabled.
    PCSCan::Msg545();
    }
}

//sample 100ms task
static void Ms100Task(void)
{
   DigIo::led_out.Toggle();
   //The boot loader enables the watchdog, we have to reset it
   //at least every 2s or otherwise the controller is hard reset.
   iwdg_reset();
   //Calculate CPU load. Don't be surprised if it is zero.
   float cpuLoad = scheduler->GetCpuLoad() / 10.0f;
   //This sets a fixed point value WITHOUT calling the parm_Change() function
   Param::SetFloat(Param::cpuload, cpuLoad);
   //Set timestamp of error message
   ErrorMessage::SetTime(rtc_get_counter_val());
   Param::SetInt(Param::uptime, rtc_get_counter_val());
   Param::SetFloat(Param::uaux, AnaIn::uaux.Get() / 223.418f);
   Param::SetFloat(Param::hvage, PCSCan::HvAge10ms() / 100.0f);   //seconds since the PCS last gave us a good HV voltage
   EvseRead();
   //ResetValuesInOffMode();
   PCSEnable();
  // CalcAcCurrentLimit();
   ChargerStateMachine();
   DcdcRecovery();
   PCSCan::AlertHandler();


    if(CAN_Enable)
    {
//Send 100ms PCS CAN when enabled.
   PCSCan::Msg20A();
   PCSCan::Msg212();
   PCSCan::Msg21D();
   PCSCan::Msg232();
   PCSCan::Msg23D();
   PCSCan::Msg25D();
   PCSCan::Msg2B2(ChgPwrRamp());
   PCSCan::Msg321();
   PCSCan::Msg333();
   PCSCan::Msg3A1();
    }

}





/** This function is called when the user changes a parameter */
void Param::Change(Param::PARAM_NUM paramNum)
{

   switch (paramNum)
   {


      default:
         //Handle general parameter changes here. Add paramNum labels for handling specific parameters
         break;
   }
}

static void CanCallback(uint32_t id, uint32_t data[2]) //This is where we go when a defined CAN message is received.
{
    switch (id)
    {
    case 0x204:
        PCSCan::handle204(data);//
        break;
    case 0x224:
        PCSCan::handle224(data);//
        break;
    case 0x264:
        PCSCan::handle264(data);//
        break;
    case 0x2A4:
        PCSCan::handle2A4(data);//
        break;
    case 0x2C4:
        PCSCan::handle2C4(data);//
        break;
    case 0x3A4:
        PCSCan::handle3A4(data);//
        break;
    case 0x424:
        PCSCan::handle424(data);//
        break;
    case 0x504:
        PCSCan::handle504(data);//
        break;
    case 0x76C:
        PCSCan::handle76C(data);//
        break;
    default:


        break;
    }
}


//Whichever timer(s) you use for the scheduler, you have to
//implement their ISRs here and call into the respective scheduler
extern "C" void tim2_isr(void)
{
   scheduler->Run();
}

extern "C" int main(void)
{
   extern const TERM_CMD termCmds[];

   clock_setup(); //Must always come first
   rtc_setup();
   ANA_IN_CONFIGURE(ANA_IN_LIST);
   DIG_IO_CONFIGURE(DIG_IO_LIST);
   AnaIn::Start(); //Starts background ADC conversion via DMA
   write_bootloader_pininit(); //Instructs boot loader to initialize certain pins
   gpio_primary_remap(AFIO_MAPR_SWJ_CFG_JTAG_OFF_SW_ON, AFIO_MAPR_CAN1_REMAP_PORTB);
   tim_setup(); //Use timer3 for sampling pilot PWM
   nvic_setup(); //Set up some interrupts
   parm_load(); //Load stored parameters
   Param::Change(Param::idckp); //Call callback once for parameter propagation
   Param::Change(Param::idclim); //Call callback once for parameter propagation


   Stm32Scheduler s(TIM2); //We never exit main so it's ok to put it on stack
   scheduler = &s;
   //Initialize CAN1, including interrupts. Clock must be enabled in clock_setup()
   Can c(CAN1, Can::Baud500, true);
   c.SetNodeId(5);
   //store a pointer for easier access
   can = &c;

    // Set up CAN  callback and messages to listen for
    c.SetReceiveCallback(CanCallback);
    c.RegisterUserMessage(0x204);//PCS Charge Status
    c.RegisterUserMessage(0x224);//PCS DCDC Status
    c.RegisterUserMessage(0x264);//PCS Chg Line Status
    c.RegisterUserMessage(0x2A4);//PCS Temps
    c.RegisterUserMessage(0x2C4);//PCS Logging
    c.RegisterUserMessage(0x3A4);//PCS Alert Matrix
    c.RegisterUserMessage(0x424);//PCS Alert Log
    c.RegisterUserMessage(0x504);//PCS Boot ID
    c.RegisterUserMessage(0x76C);//PCS Debug output





   Terminal t3(USART3, termCmds);

   //Up to four tasks can be added to each timer scheduler
   //AddTask takes a function pointer and a calling interval in milliseconds.
   //The longest interval is 655ms due to hardware restrictions
   //You have to enable the interrupt (int this case for TIM2) in nvic_setup()
   //There you can also configure the priority of the scheduler over other interrupts
    s.AddTask(Ms100Task, 100);
    s.AddTask(Ms50Task, 50);
    s.AddTask(Ms10Task, 10);

   //backward compatibility, version 4 was the first to support the "stream" command
   Param::SetInt(Param::version, 4);

   //In version 1.11 this changed from mV to V
   if (Param::GetInt(Param::udcspnt) > 420)
   {
      Param::SetFloat(Param::udcspnt, Param::GetFloat(Param::udcspnt) / 1000);
   }

   //Now all our main() does is running the terminal
   //All other processing takes place in the scheduler or other interrupt service routines
   //The terminal has lowest priority, so even loading it down heavily will not disturb
   //our more important processing routines.
   while(1)
   {
      t3.Run();
   }


   return 0;
}

