#include "PCSCan.h"
#include <libopencm3/stm32/rtc.h>


//Private helper functions of this file. They are declared here (not in PCSCan.h) so that
//only this file knows about them, which also keeps the compiler from warning about unused functions.
static uint8_t CalcPCSChecksum(uint8_t *bytes, uint16_t id);
static float ProcessTemps(uint16_t InVal);
static void ProcessCANRat(uint16_t AlertCANId,uint8_t AlertRxError);

bool mux3b2=true;
bool mux545=true;
//--- Length (DLC) of message 0x2B2: we ask the PCS which length it wants, using its own alert 0x1E ---
//Very old PCS firmware wants 3 bytes, the 2019 family (Damien's units) wants 5, and the 2026 firmware Ian decoded wants 7.
//We start at 5 (as V1.02 did) and move one step at a time, only when the PCS complains about the length:
//    Short2B2 = true                    -> send 3 bytes (old layout)
//    Short2B2 = false, Long2B2 = false  -> send 5 bytes (old layout, the start-up default, same as V1.02)
//    Long2B2  = true                    -> send 7 bytes (NEW layout, see Msg2B2) and "newer PCS" mode, see below
//The 3 and 5 byte modes are exactly the same as V1.02. The 7 byte mode is only ever reached after the PCS has said
//"too short" to a 5 byte 0x2B2, so an older PCS (which never says that) never leaves the V1.02 behaviour.
bool Short2B2=false;
bool Long2B2=false;
static bool Rejected7=false;             //Set if a PCS said "too long" to our 7 byte frame. We then never try 7 again until power-up.
static const uint16_t AGE_NEVER_DLC = 6000;
static const uint16_t DLC_SETTLE_10MS = 200;   //2 s. After the length was changed, ignore further length alerts for 2 s
                                               //(alerts that were already on their way were caused by the OLD length).
static uint16_t dlcAge10ms = AGE_NEVER_DLC;    //time since the 0x2B2 length last changed (counted by Tick10ms)
bool GotDCI=false;
uint16_t PCS_Power_Req=0;
uint16_t DCDCSpnt=0;
float DCDCAmps=0;
float ACLim=0;
float ACPwr=0;
float ACVolts=0;
float ACAmps=0;
uint16_t HVVolts=375;  //Last good HV (DC link) voltage in whole volts. This is echoed back to the PCS in message 0x22A.
                       //375 V is only a starting value used until the first real reading arrives.

//--- HV reading freshness bookkeeping (see handle2C4) ---
//The PCS only reports its HV voltage about once every 2 seconds, so we keep track of how old the
//last good reading is. Ages are counted in 10 ms steps by PCSCan::Tick10ms().
static const uint16_t AGE_NEVER = 6000;      //60 s: also used as the "no reading yet" value and as the ceiling
static uint16_t hvAge10ms = AGE_NEVER;       //age of the last accepted HV reading
static uint16_t hvSeq = 0;                   //goes up by one for every accepted HV reading (lets main.cpp spot new readings)
static float    hvMux4 = 0;                  //last HV reading from the "page 4" frame, used to sanity check "page 6"
static uint16_t hvMux4Age10ms = AGE_NEVER;   //age of that page 4 reading
static uint16_t lvAge10ms = AGE_NEVER;       //age of the last good 12 V reading from the PCS itself

//--- DC-DC status (message 0x224) bookkeeping ---
static uint16_t dcdcAge10ms = AGE_NEVER;     //time since the last 0x224 message
static bool     dcdcFaultNow = false;        //true while the PCS says its DC-DC is faulted
static bool     dcdcRunningNow = false;      //true while the last 0x224 message says the DC-DC is running (see handle224)
static uint16_t acAge10ms = AGE_NEVER;       //time since the last 0x264 message (AC line voltage, uac)
float LVVolts=0;
float DCDCPwr=0;
int16_t TempLocal=0;
uint16_t AmbTemp=0;
uint16_t ATemp=0;
uint16_t BTemp=0;
uint16_t CTemp=0;
uint16_t DCDCTemp=0;
uint16_t DCDCBTemp=0;
uint8_t ACILim=0;
uint8_t Count545=0;
uint8_t Count3A1=0;
float ChgPavail=0;
float IOut_PhA=0;
float IOut_PhB=0;
float IOut_PhC=0;
float IOut_Total=0;
uint8_t PCSGrid=0;
uint8_t PCS_HW=0;
uint8_t PCS_CHG_STAT=0;
uint8_t mux2C4=0;
uint8_t mux76C=0;
uint8_t PCSBootId=0;
uint8_t PCSAlertPage=0;
uint8_t PCSAlertId=0;
uint8_t PCSAlertSource=0;
uint8_t PCS_AlertCnt=0;
uint16_t AlertCANId=0;
uint8_t AlertRxError=0;
static uint8_t pcs_alert_matrix[10]= {0,0,0,0,0,0,0,0,0,0};

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
///////PCS CAN Messages To Receive
///////////////////////////////////////////////////////////////////////////

void PCSCan::handle204(uint32_t data[2])  //PCS charge status, sent every 100 ms by every PCS firmware decoded so far (2019 and 2026).
                                          //Power,Amps,PCS config,grid stat
{
    uint8_t* bytes = (uint8_t*)data;      //byte 0 bits 4,5 = charge enable state. 0=standby, 1=blocked, 2=enabled, 3=faulted.
                                          //byte 0 bits 6,7 = grid config. 0=none, 1=single phase, 2=three phase, 3=three phase delta


    PCS_HW=(bytes[7]>>3)&0x03;            //byte 7 bits 3,4 = HW type. 0=48A single phase , 1=32A single phase, 2=Three phase.
    Param::SetInt(Param::PCS_Type, PCS_HW);
    if(PCS_HW==0)Param::SetInt(Param::hwaclim,48);
    if(PCS_HW==1)Param::SetInt(Param::hwaclim,32);
    if(PCS_HW==2)Param::SetInt(Param::hwaclim,16);

    PCS_CHG_STAT=(bytes[0])&0x0f;          //byte 0 bits 0-3 = charger main state. 0=init, 1=idle, 2=startup, 3=wait for line voltage
                                          //4=qualify line config, 5=config, 6=enable (charging), 7=shutdown, 8=faulted, 9=clear faults
                                          //(the logs in CAN_Logs/ go 1, 2, 3, 4, 5, 6 when a charge starts)
    Param::SetInt(Param::CHG_STAT, PCS_CHG_STAT);

    //byte 0 bits 4,5 = charge enable state. Display only: nothing in the controller acts on it.
    //In the logs it reads 2 (enabled) all the time the main state is 6, and 3 (faulted) with main state 8.
    Param::SetInt(Param::ChgEnStat, (bytes[0]>>4) & 0x03);

    ChgPavail=bytes[3]*0.1f;                      //byte 3 = available charger power x 0.1 in kw.
    Param::SetFloat(Param::CHGPAvail, ChgPavail);

    PCSGrid=(bytes[0]>>6)&0x3;                   //byte 0 bits 6,7 = grid config. 0=none, 1=single phase, 2=three phase, 3=three phase delta
    Param::SetInt(Param::GridCFG, PCSGrid);
}

void PCSCan::handle224(uint32_t data[2])  //DC-DC status, sent by the PCS every 100 ms

//How message 0x224 is laid out (bit 0 = lowest bit of byte 0, the frame is little endian):
//  bits 0-1    status field A  0=off, 1=active, 2=failed (gave up after too many retries)   -> spot value DCDCStA
//  bits 2-3    status field B  same meaning                                                 -> DCDCStB
//  bits 4-5    status field C  same meaning                                                 -> DCDCStC
//  bits 6-9    coarse state from the public Tesla CAN database (0=Idle, 1=12vChg ... 6=Error) -> DCDCState
//  bits 10-14  the DC-DC converter's own state machine step, 0 to 17                       -> DCDCSub
//  bit  15     the PCS's own "DC-DC faulted" summary flag                                  -> DCDCFault
//  bits 16-27  DC-DC output current, 0.1 A steps                                           -> idcdc
//  bits 29-40  a current LIMIT, 0.1 A steps (about 220 A while running)                    -> idcdclim
//Where this comes from:
//  - Bits 0-5, 10-14, 15 and 29-40 come from Ian's static reverse engineering of the gen1 PCS firmware images
//    (December 2026). That means reading the firmware code, not watching a running unit. The bit positions are
//    certain for those images; the MEANING of the three status fields and of the 29-40 value is his best reading.
//  - On Ian's images bits 6-9 and 16-27 are never filled in (always 0). But the older PCS logs in CAN_Logs/2019M3RHD
//    and CAN_Logs/2022 DO fill them in: bits 6-9 read 1 while the DC-DC is running and 6 after a fault, and bits 16-27
//    move between about 4.5 A and 17.1 A while bits 29-40 sit at 220.0. So both are decoded: on a newer PCS the old
//    fields simply read 0, on an older PCS they still work as before. This keeps the widest compatibility.
//Example from Damien's idle unit (CAN_Logs/pcs_msgs_only.csv): 00 04 00 00 00 00 10 08 = DCDCSub 1 (idle), all else 0.
//Example from a running 2020 unit (CAN_Logs/2022): 44 08 37 00 13 01 10 08 = DCDCSub 2, field B active,
//  DCDCState 1, idcdc 5.5 A, idcdclim 220.0 A.
//This function only READS the message. The values below feed the DC-DC restart logic in main.cpp (DcdcFault/DcdcRunning).
{
    uint8_t* bytes = (uint8_t*)data;
    uint16_t word = bytes[1]<<8 | bytes[0];   //first 16 bits: status fields, states and fault flag

    DCDCAmps = (((bytes[3]<<8 | bytes[2])&0xFFF)*0.1f);//bits 16-27: DC-DC output current, 12 bit unsigned, 0.1 A steps (older PCS only)
    Param::SetFloat(Param::idcdc, DCDCAmps);
    DCDCPwr=DCDCAmps*LVVolts;
    Param::SetFloat(Param::powerdcdc, DCDCPwr);

    //bits 29-40: 12 bit unsigned, 0.1 A steps. Starts at bit 5 of byte 3 and runs to bit 0 of byte 5.
    uint32_t limRaw = ((uint32_t)bytes[3] >> 5) | ((uint32_t)bytes[4] << 3) | ((uint32_t)bytes[5] << 11);
    Param::SetFloat(Param::idcdclim, (limRaw & 0xFFF) * 0.1f);

    //The three 2 bit status fields (0=off, 1=active, 2=failed). Display only.
    Param::SetInt(Param::DCDCStA, word & 0x3);
    Param::SetInt(Param::DCDCStB, (word>>2) & 0x3);
    Param::SetInt(Param::DCDCStC, (word>>4) & 0x3);

    uint8_t dcdcState = (word>>6) & 0x0F;      //bits 6-9: coarse state (public CAN database). Older PCS only, reads 0 on newer firmware
    uint8_t dcdcSub   = (word>>10) & 0x1F;     //bits 10-14: the converter's real state machine step (see DSUBS in param_prj.h)
    bool    dcdcFltBit = (word>>15) & 1;       //bit 15: the PCS's own "DC-DC faulted" summary flag
    //--- What the DC-DC restart logic in main.cpp sees (version 1.03.D3) ---
    //V1.02 only counted the DC-DC as running in DCDCState 4 ("HV active"). No log we have ever shows 4: a running DC-DC
    //shows DCDCState 1 and step 2 on older PCS firmware, and DCDCState is always 0 on newer firmware. So V1.02 could
    //switch a healthy DC-DC off and on up to 5 times. It is now judged on the state machine step (bits 10-14) instead.
    //  FAULT (restart after 1 s): bit 15 set, or any status field = 2 (the PCS gave up), or step 16 or 17
    //                             (fault hold / fault latched in Ian's decode).
    //  RUNNING (leave it alone):   steps 2 to 10 with no fault. Step 2 with status field B = 1 is what every running
    //                             DC-DC in the logs shows. Steps 3 to 10 are the other "output active" steps in Ian's
    //                             decode; they are not in any log, so we leave them alone rather than risk switching off
    //                             a working converter. DCDCState 1 or 4 (public CAN database) also counts as running.
    //  NOT RUNNING (restart after 2 s): everything else, for example step 1 (idle), 12 (mode change, passes back to idle),
    //                             or 13 to 15. Note: the older PCS logs show step 13 (with DCDCState 6 "Error") for exactly
    //                             1 s every time the DC-DC starts up, just before step 2. So 13 is NOT treated as a fault
    //                             (1 s would be too tight); if it lasts 2 s it is still restarted.
    uint8_t stA = word & 0x3, stB = (word>>2) & 0x3, stC = (word>>4) & 0x3;
    dcdcFaultNow = dcdcFltBit || stA == 2 || stB == 2 || stC == 2 || dcdcSub == 16 || dcdcSub == 17;
    dcdcRunningNow = !dcdcFaultNow && ((dcdcSub >= 2 && dcdcSub <= 10) || dcdcState == 1 || dcdcState == 4);
    dcdcAge10ms = 0;
    Param::SetInt(Param::DCDCState, dcdcState);
    Param::SetInt(Param::DCDCSub, dcdcSub);
    Param::SetInt(Param::DCDCFault, dcdcFltBit);
}

void PCSCan::handle264(uint32_t data[2])  //PCS Chg Line Status

{
  uint8_t* bytes = (uint8_t*)data;//

  ACLim = (((bytes[5]<<8 | bytes[4])&0x3ff)*0.1f);
  ACPwr = ((bytes[3])*.1f);
  ACVolts = (((bytes[1]<<8 | bytes[0])&0x3FFF)*0.0333f);
  ACAmps = ((((bytes[2]<<8 | bytes[1])>>6)&0x1FF)*0.1f);//line current. 9 bit unsigned int in bits 14-22. scale 0.1. (The old decode started one bit too late.)

  Param::SetFloat(Param::powerac, ACPwr);
  Param::SetFloat(Param::uac, ACVolts);
  Param::SetFloat(Param::iac, ACAmps);
  Param::SetFloat(Param::ChgACLim, ACLim);
  acAge10ms = 0;

}

void PCSCan::handle2A4(uint32_t data[2])  //PCS Temps

{
    uint8_t* bytes = (uint8_t*)data;
                                        //PCS_ambientTemp bits 44 to 54 x 0.1
                                        //PCS_chgPhATemp bits 0-10 x0.1
                                        //PCS_chgPhbTemp bits 11-21 x0.1
                                        //PCS_chgPhcTemp bits 22-32 x0.1
                                        //DCDC Temp bits 33-43 x0.1

    ATemp=((bytes[1]<<8 | bytes[0]));
    BTemp=((bytes[2]<<8 | bytes[1])>>3);
    CTemp=((bytes[4]<<15 | bytes[3]<<7 | bytes[2]>>1)>>5);
    DCDCTemp=((bytes[5]<<8 | bytes[4])>>1);
    DCDCBTemp=(((bytes[7]<<8| bytes[6])>>7)&0x1FF)*0.293542;
    AmbTemp=((bytes[6]<<8 | bytes[5])>>4);
    Param::SetFloat(Param::ChgATemp, ProcessTemps(ATemp));
    Param::SetFloat(Param::ChgBTemp, ProcessTemps(BTemp));
    Param::SetFloat(Param::ChgCTemp, ProcessTemps(CTemp));
    Param::SetFloat(Param::DCDCTemp, ProcessTemps(DCDCTemp));
    Param::SetFloat(Param::DCDCBTemp, DCDCBTemp);
    Param::SetFloat(Param::PCSAmbTemp, ProcessTemps(AmbTemp));

}


//A plausible HV battery voltage. 550 V is the "not available" marker in the Tesla CAN database,
//and anything negative or above it cannot be a real reading.
static bool HvPlausible(float volts)
{
    return volts >= 0.0f && volts < 550.0f;
}

//Store a new good HV reading and mark it as brand new.
static void AcceptHv(float volts)
{
    HVVolts = (uint16_t)(volts + 0.5f);   //round to the nearest whole volt
    hvAge10ms = 0;
    hvSeq++;
    Param::SetFloat(Param::udc, volts);
}

void PCSCan::handle2C4(uint32_t data[2])  //PCS Logging
//The PCS sends this message every 100 ms, but it rotates through about 20 different "pages".
//Only the low 5 bits of byte 0 say which page it is. The top 3 bits of byte 0 belong to the 12 V
//reading and change whenever the 12 V changes, so they must be ignored when picking the page.
//(The old code compared the whole byte with 0xC6/0xE6, so about 1 page in 7 was thrown away and,
//when the 12 V moved, the HV reading could stop updating altogether.)
//Each page therefore only comes round about every 2 seconds.

{
    uint8_t* bytes = (uint8_t*)data;
    mux2C4 = bytes[0] & 0x1F;

    if (mux2C4 == 0x04)    //Page 4: HV voltage. This is the one page that carries a valid HV reading on every PCS firmware we have logs for.
    {
        float hv = ((((bytes[7]<<8 | bytes[6])>>3)&0xFFF)*0.146484f); //measured hv voltage. 12 bit unsigned int in bits 51-62. scale 0.146484.
        if (HvPlausible(hv))
        {
            hvMux4 = hv;
            hvMux4Age10ms = 0;
            AcceptHv(hv);
        }
        if (lvAge10ms > 500)   //No good 12 V reading from the PCS for 5 s: use our own 12 V measurement instead.
        {
            LVVolts = Param::GetFloat(Param::uaux);
        }
    }
    else if (mux2C4 == 0x06)    //Page 6: on newer PCS firmware this holds the 12 V and HV readings, on older firmware it holds other data.
    {
        float lv = (((bytes[1]<<8 | bytes[0])>>5)&0x3FF)*0.0390625f; //measured lv voltage. 10 bit unsigned int in bits 5-14. scale 0.0390625.
        if (lv >= 8.0f && lv <= 18.0f)   //Only believe this page if the 12 V value looks like a real 12 V system.
        {
            LVVolts = lv;
            lvAge10ms = 0;
            //The HV value on this page is an extra reading about 0.2 s after the page 4 one. Only use it if it agrees with
            //the page 4 reading within 5 V, so a different page layout can never feed us rubbish. (On the 2019 PCS
            //firmware this page holds other data that looks like 357 V when the pack is really at 371 V.)
            float hv = ((bytes[3]<<8 | bytes[2])&0xFFF)*0.146484f; //measured hv voltage. 12 bit unsigned int in bits 16-27. scale 0.146484.
            float diff = hv - hvMux4;
            if (diff < 0.0f) diff = -diff;
            if (HvPlausible(hv) && hvMux4Age10ms < 300 && diff <= 5.0f)
            {
                AcceptHv(hv);
            }
        }
    }
    Param::SetFloat(Param::ulv, LVVolts);

    if(mux2C4==0x00)                    //Calculate total DC output current from all 3 charger modules.
    {
      IOut_PhA=((bytes[4]))*0.1f;
      GotDCI=true;
    }
    else if(mux2C4==0x01)
    {
      IOut_PhB=((bytes[4]))*0.1f;
      GotDCI=true;
    }
    else if(mux2C4==0x02)
    {
      IOut_PhC=((bytes[4]))*0.1f;
      GotDCI=true;
    }

    IOut_Total=IOut_PhA+IOut_PhB+IOut_PhC;
    Param::SetFloat(Param::idc, IOut_Total);

}

void PCSCan::handle3A4(uint32_t data[2])  //PCS Alert Matrix

{//0=None, 1=CP_MIA, 2=BMS_MIA, 3=HVP_MIA, 4=UNEX_AC, 5=CHG_VRAT, 6=DCDC_VRAT, 7=VCF_MIA, 8=CAN_RAT, 9=UI_MIA
    uint8_t* bytes = (uint8_t*)data;
    PCSAlertPage = bytes[0]&0xf;



}

void PCSCan::handle424(uint32_t data[2])  //PCS Alert Log

{
    uint8_t* bytes = (uint8_t*)data;
    PCSAlertId=bytes[0];
    if(Param::GetBool(Param::AlertLog))
    {
    pcs_alert_matrix[PCS_AlertCnt]=PCSAlertId;
    PCS_AlertCnt++;
    if(PCS_AlertCnt>=10)PCS_AlertCnt=0;//the log holds 10 entries (0-9), so wrap BEFORE writing a 11th one past the end
    Param::SetInt(Param::PCSAlertCnt, PCS_AlertCnt);
    }

    if(PCSAlertId==0x1E)    //0x1E = Alert30= CAN rationality.
    {
    AlertCANId=((bytes[4]<<8 | bytes[3]));//Grab the CAN ID from the alert.
    AlertRxError=(bytes[2]&0x07);//Grab the alert detail
    ProcessCANRat(AlertCANId,AlertRxError);//call processing routine.
    }

}

void PCSCan::handle504(uint32_t data[2])  //PCS Boot ID

{
    uint8_t* bytes = (uint8_t*)data;
    PCSBootId=bytes[7];
    Param::SetInt(Param::PCSBoot, PCSBootId);

}

void PCSCan::handle76C(uint32_t data[2])  //PCS Debug output

{
    uint8_t* bytes = (uint8_t*)data;//Mux id in byte 0.
                                        //Mux 0x0C(12) = chg phase A outputs
                                        //Mux 0x16(22) = chg phase B outputs
                                        //Mux 0x20(32) = chg phase C outputs
                                        //IOout=bytes 2,3 14 bit unsigned scale 0.0025
    mux76C=(bytes[0]);
    if(!GotDCI)
    {
    if(mux76C==0x0C)                    //Calculate total DC output current from all 3 charger modules.
    {
      IOut_PhA=((bytes[2]<<8 | bytes[1])&0x3ff)*0.0025f;
    }
    else if(mux76C==0x16)
    {
      IOut_PhB=((bytes[2]<<8 | bytes[1])&0x3ff)*0.0025f;
    }
    else if(mux76C==0x20)
    {
      IOut_PhC=((bytes[2]<<8 | bytes[1])&0x3ff)*0.0025f;
    }

    IOut_Total=IOut_PhA+IOut_PhB+IOut_PhC;
    Param::SetFloat(Param::idc, IOut_Total);
    }
}

///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
///////PCS CAN Messages to Send
///////////////////////////////////////////////////////////////////////////////////////


//Call this every 10 ms. It makes the "age" counters grow.
void PCSCan::Tick10ms()
{
    if (hvAge10ms < AGE_NEVER) hvAge10ms++;
    if (hvMux4Age10ms < AGE_NEVER) hvMux4Age10ms++;
    if (lvAge10ms < AGE_NEVER) lvAge10ms++;
    if (dcdcAge10ms < AGE_NEVER) dcdcAge10ms++;
    if (acAge10ms < AGE_NEVER) acAge10ms++;
    if (dlcAge10ms < AGE_NEVER_DLC) dlcAge10ms++;
}

uint16_t PCSCan::HvAge10ms()
{
    return hvAge10ms;
}

//True when the PCS reports a DC-DC fault in a recent 0x224 message (less than 1 s old).
bool PCSCan::DcdcFault()
{
    return dcdcFaultNow && dcdcAge10ms < 100;
}

//True when the last 0x224 message is less than 1 s old and says the DC-DC is running (see handle224 for which states count).
//Any other state, or a missing 0x224, means the converter is not actually supporting the 12 V system.
bool PCSCan::DcdcRunning()
{
    return dcdcAge10ms < 100 && dcdcRunningNow;
}

uint16_t PCSCan::HvSeq()
{
    return hvSeq;
}

uint16_t PCSCan::UacAge10ms()
{
    return acAge10ms;
}

void PCSCan::Msg13D()//Required by post 2020 firmwares. Mirrors some content in 0x23D.
{
   ACILim=Param::GetInt(Param::iaclim)*2;
   uint8_t bytes[6];
  if(!DigIo::chena_out.Get()) bytes[0]=0x05;//Set charger enabled.
  if(DigIo::chena_out.Get()) bytes[0]=0x0A;//Set charger disabled
   bytes[1]=ACILim; //charge current limit. gain 0.5. 0x40 = 64 dec =32A. Populate AC lim in here.
   bytes[2]=0XAA;
   bytes[3]=0X1A;
   bytes[4]=0xFF;
   bytes[5]=0x02;
   Can::GetInterface(0)->Send(0x13D, (uint32_t*)bytes,6);
}


void PCSCan::Msg20A()
{  //HVP contactor state. Static msg.
   uint8_t bytes[6];
   bytes[0]=0xF6;
   bytes[1]=0x15;
   bytes[2]=0x09;
   bytes[3]=0x82;
   bytes[4]=0x18;
   bytes[5]=0x01;
   Can::GetInterface(0)->Send(0x20A, (uint32_t*)bytes,6);
}

void PCSCan::Msg212()
{  //BMS status. Static msg
   uint8_t bytes[8];
   bytes[0]=0xB9;
   bytes[1]=0x1C;
   bytes[2]=0x94;
   bytes[3]=0xAD;
   bytes[4]=0xC3;
   bytes[5]=0x15;
   bytes[6]=0x06;
   bytes[7]=0x63;
   Can::GetInterface(0)->Send(0x212, (uint32_t*)bytes,8);
}


void PCSCan::Msg21D()
{
   //CP EVSE Status. Populate with Cable lim and pilot lim? I think PCS does not care about Limits here in certain frimware.
   uint8_t bytes[8];
   bytes[0]=0x2D;//2D FOR EU TYPE 2, 5D FOR US TYPE 1 INPUTS
   bytes[1]=Param::GetInt(Param::evselim)*2;//pilot current. 8 bits. scale 0.5.
   bytes[2]=0x00;
   bytes[3]=Param::GetInt(Param::cablelim);//cable current limit. scale 1. 7 bits. 0x20=32Amps
   bytes[4]=0x80;
   bytes[5]=0x00;
   bytes[6]=0x60;
   bytes[7]=0x10;
   Can::GetInterface(0)->Send(0x21D, (uint32_t*)bytes,8);
}

//Pick the HV voltage that we report to the PCS in message 0x22A.
//If a faster HV measurement from somewhere else is mapped onto the "udcext" spot value (for example the
//inverter or BMS DC bus voltage via the CAN map, see the terminal "can rx" command) and CAN messages are
//still arriving, that is used. Otherwise it is the last good reading the PCS itself gave us.
static uint16_t HvForPcs()
{
   float ext = Param::GetFloat(Param::udcext);
   if (ext >= 50.0f && HvPlausible(ext))
   {
      //The CAN driver keeps the time of the last mapped message in whole seconds, so "1" means at most about 1-2 s old.
      uint32_t sinceRx = rtc_get_counter_val() - Can::GetInterface(0)->GetLastRxTimestamp();
      if (sinceRx <= 1) return (uint16_t)(ext + 0.5f);
   }
   return HVVolts;
}

void PCSCan::Msg22A()
{
   //HVP PCS control.
   //What we tell the PCS here now follows what the two enable pins are really doing, so the message and the
   //pins can never disagree. (The old code used the "activate" parameter, which in drive mode claimed the
   //charger was enabled although its pin was off, and could not show a DC-DC restart.)
   //Both pins are active low: pin low = enabled.
   uint16_t hv = HvForPcs();   //the HV voltage we report: external if available, otherwise the PCS's own reading
   bool chargerOn = !DigIo::chena_out.Get();
   bool dcdcOn = !DigIo::dcdcena_out.Get();
   uint8_t control = 0x0;                  //bits 0-1: 0 = shutdown, 1 = support (run)
   if (chargerOn || dcdcOn) control |= 0x1;
   if (chargerOn) control |= 0x4;          //bit 2: charger hardware enabled
   if (dcdcOn) control |= 0x8;             //bit 3: DC-DC hardware enabled
   uint8_t bytes[4];
   bytes[0]=0x00;//precharge request voltage. 16 bit signed int. scale 0.1. Bytes 0 and 1.
   bytes[1]=0x00;
   bytes[2]=(hv&0xF)<<4 | control;
   bytes[3]=(hv>>4)&0x7F;//HV voltage is an 11 bit number in bits 20-30, so only 7 bits go in this byte. 0x177 = 375v.
   Can::GetInterface(0)->Send(0x22A, (uint32_t*)bytes,4);
}

void PCSCan::Msg232()
{
   //BMS Contactor request.Static msg.
   uint8_t bytes[8];
   bytes[0]=0x0A;
   bytes[1]=0x02;
   bytes[2]=0xD5;
   bytes[3]=0x09;
   bytes[4]=0xCB;
   bytes[5]=0x04;
   bytes[6]=0x00;
   bytes[7]=0x00;
   Can::GetInterface(0)->Send(0x232, (uint32_t*)bytes,8);

}

void PCSCan::Msg23D()
{
   //CP Charge Status
   uint8_t bytes[4];
   ACILim=Param::GetInt(Param::iaclim)*2;
  if(!DigIo::chena_out.Get()) bytes[0]=0x05;//Set charger enabled.
  if(DigIo::chena_out.Get()) bytes[0]=0x0A;//Set charger disabled
   bytes[1]=ACILim; //charge current limit. gain 0.5. 0x40 = 64 dec =32A. Populate AC lim in here.
   bytes[2]=0xFF;//Internal max current limit.
   bytes[3]=0x0F;
   Can::GetInterface(0)->Send(0x23D, (uint32_t*)bytes,4);
}

void PCSCan::Msg25D()
{
   //CP Status. Only byte 0 bits 0 and 1 are important to the PCS
   uint8_t bytes[8];
   bytes[0]=0xD9; //D9 FOR EURO. D8 FOR US. 0=US Tesla , 1=Euro IEC , 2=GB, 3=IEC CCS. Must match PCS type!
   bytes[1]=0x8C;
   bytes[2]=0x01;
   bytes[3]=0xB5;
   bytes[4]=0x4A;
   bytes[5]=0xC1;
   bytes[6]=0x0A;
   bytes[7]=0xE0;
   Can::GetInterface(0)->Send(0x25D, (uint32_t*)bytes,8);
}

void PCSCan::Msg2B2(uint16_t Charger_Power)
{
   //Charge Power Request
   PCS_Power_Req=Charger_Power;//Param::GetFloat(Param::pacspnt)*1000.0f;
   uint8_t bytes[8];//Very old firmware wants dlc=3, the 2019 family (Damien's units) wants dlc=5, the 2026 firmware wants dlc=7.
                    //A missmatch here will trigger a can rationality error, which is how we find out (see ProcessCANRat).
   if(Long2B2)
   {
      //NEW 7 byte layout, only used once the PCS has told us (by alert) that it wants 7 bytes.
      //Taken from Ian's decode of the PCS firmware, so please confirm it on a newer PCS. Differences to the 3/5 byte layout:
      // - power is a signed 16 bit number in steps of 2 W (the 3/5 byte layout uses 1 W). A newer PCS would read
      //   a 1 W step number as half the power. [confirmed in the firmware code; "W" is inferred]
      // - the charge enable flag is bit 0 of byte 2 (the 3/5 byte layout uses bit 1, 0x02). [confirmed in the firmware code;
      //   that 1 means "enabled" is inferred]
      uint16_t raw=(uint16_t)((PCS_Power_Req+1)/2);   //watts to 2 W steps, rounded
      if(raw>32767) raw=32767;                         //signed 16 bit: never let the sign bit get set
      bytes[0]=raw & 0xFF;
      bytes[1]=raw >> 8;
      if(DigIo::chena_out.Get()) bytes[2]=0x00;//Set charger disabled.
      else bytes[2]=0x01;//Set charger enabled.
      bytes[3]=0x00;
      bytes[4]=0x00;
      bytes[5]=0x00;
      bytes[6]=0x00;
      Param::SetInt(Param::dlc2b2, 7);
      Can::GetInterface(0)->Send(0x2B2, (uint32_t*)bytes, 7);
      return;
   }
   bytes[0]=PCS_Power_Req & 0xFF;//KW scale 0.001 16 bit unsigned in bytes 0 and 1. e.g. 0x0578 = 1400 dec = 1400Watts=1.4kW.
   bytes[1]=PCS_Power_Req >> 8;
   //Byte 2 is the charge enable flag (0x02 = charger enabled), as in the original Arduino sketch. (Ian's decode of the 2019
   //firmware reads bit 0 of byte 2, not bit 1, and a logged PCS charged with byte 2 = 0, so this byte may be ignored.)
   //The old code wrote the 0x02 into byte 0 instead (which overwrote the low byte of the power request, so the
   //request only changed in steps of 256 W) and left byte 2 unset when charging.
   if(DigIo::chena_out.Get()) bytes[2]=0x00;//Set charger disabled.
   else bytes[2]=0x02;//Set charger enabled.
   bytes[3]=0x00;
   bytes[4]=0x00;
   Param::SetInt(Param::dlc2b2, Short2B2 ? 3 : 5);
   Can::GetInterface(0)->Send(0x2B2, (uint32_t*)bytes, Short2B2 ? 3 : 5);
}

void PCSCan::Msg321()
{
   uint8_t bytes[8];//VCFront sensors. Static.
   bytes[0]=0x2C;
   bytes[1]=0xB6;
   bytes[2]=0xA8;
   bytes[3]=0x7F;
   bytes[4]=0x02;
   bytes[5]=0x7F;
   bytes[6]=0x00;
   bytes[7]=0x00;
   Can::GetInterface(0)->Send(0x321, (uint32_t*)bytes,8);
}

void PCSCan::Msg333()
{

   uint8_t bytes[8];//UI charge request message. Can be used as an ac current limit.
   bytes[0]=0x04;//leaving at 48A for now.
   bytes[1]=0x30;//byte one. 7 bits scale 1. 0x30=48A.
   bytes[2]=0x29;
   bytes[3]=0x07;
   bytes[4]=0x00;//Only sent in "newer PCS" mode (see Msg2B2): the newer PCS firmware wants 5 bytes here and throws a 4 byte frame
                 //away. The 5th byte is not used by it, so zero is sent. [length confirmed in the firmware code]
   Can::GetInterface(0)->Send(0x333, (uint32_t*)bytes,Long2B2 ? 5 : 4);
}

void PCSCan::Msg3A1()
{
   //12 V target in units of 0.01 V. Rounded, and limited to what fits in 11 bits.
   DCDCSpnt=(uint16_t)(Param::GetFloat(Param::udcdc)*100.0f + 0.5f);
   if(DCDCSpnt>2047) DCDCSpnt=2047;
   uint8_t bytes[8];//VCFront vehicle status
   bytes[0]=0x09;//This message contains the 12v dcdc target setpoint. bits 16-26 as an 11bit unsigned int. scale 0.01
   bytes[1]=0x62;
   bytes[2]=DCDCSpnt & 0xFF;//78 , d gives us a 14v target.
   //The top 3 bits of the setpoint go in the low 3 bits of this byte, the other bits of the byte are fixed flags (0x98).
   //The old code OR-ed in 0x99, which also forced the lowest setpoint bit on: any target between 12.00 V and 12.79 V
   //was sent as 14.56 V to 15.35 V. Targets from 13.00 V up were not affected.
   bytes[3]=((DCDCSpnt >> 8) & 0x07) | 0x98;
   bytes[4]=0x08;
   bytes[5]=0x2C;
   //Byte 6: rolling message counter (0-15) in the top 4 bits, as the real car sends it. The 0x2 in the low 4 bits is a fixed flag.
   bytes[6]=(Count3A1<<4)|0x02;
   //Byte 7: checksum, same method as 0x545. The old fixed value (0x5A) was only correct for a different setpoint,
   //so the PCS may have been ignoring this message and using its own default 12 V target. NOTE: now that the
   //checksum is right, the PCS may start following the "udcdc" parameter, so check the 12 V output after updating.
   bytes[7]=CalcPCSChecksum((uint8_t*)bytes, 0x3A1);
   Can::GetInterface(0)->Send(0x3A1, (uint32_t*)bytes,8);
   Count3A1++;
   if(Count3A1>0x0F) Count3A1=0;
}

void PCSCan::Msg3B2()
{
   uint8_t bytes[8];//This msg changed drastically between 2019 and 2020-2021 model firmwares. PCS pays close attention to these two muxes.
                    //In "newer PCS" mode (see Msg2B2) only the first 7 bytes are sent: the newer firmware wants 7 and
                    //only uses byte 2 of this message. The bytes themselves are the same in both modes.
    if(mux3b2)//BMS log2 message
    {
   bytes[0]=0xE5;//mux 5=charging.
   bytes[1]=0x0D;
   bytes[2]=0xEB;
   bytes[3]=0xFF;
   bytes[4]=0x0C;
   bytes[5]=0x66;
   bytes[6]=0xBB;
   bytes[7]=0x11;
   Can::GetInterface(0)->Send(0x3B2, (uint32_t*)bytes,Long2B2 ? 7 : 8);
   mux3b2=false;
    }
    else
    {
   bytes[0]=0xE3;//mux 3=charge termination
   bytes[1]=0x5D;
   bytes[2]=0xFB;
   bytes[3]=0xFF;
   bytes[4]=0x0C;
   bytes[5]=0x66;
   bytes[6]=0xBB;
   bytes[7]=0x06;
   Can::GetInterface(0)->Send(0x3B2, (uint32_t*)bytes,Long2B2 ? 7 : 8);
   mux3b2=true;
    }
}

void PCSCan::Msg545()
{
   uint8_t bytes[8];
    if(mux545)//VCFront
    {
   bytes[0]=0x14;
   bytes[1]=0x00;
   bytes[2]=0x3F;
   bytes[3]=0x70;
   bytes[4]=0x9F;
   bytes[5]=0x01;
   bytes[6]=(Count545<<4)|0xA;
   bytes[7]=CalcPCSChecksum((uint8_t*)bytes, 0x545);
   Can::GetInterface(0)->Send(0x545, (uint32_t*)bytes,8);
   mux545=false;
    }
    else
    {
   bytes[0]=0x03;
   bytes[1]=0x19;
   bytes[2]=0x64;
   bytes[3]=0x32;
   bytes[4]=0x19;
   bytes[5]=0x00;
   bytes[6]=(Count545<<4);
   bytes[7]=CalcPCSChecksum((uint8_t*)bytes, 0x545);
   Can::GetInterface(0)->Send(0x545, (uint32_t*)bytes,8);
   mux545=true;
    }
        Count545++;
        if(Count545>0x0F) Count545=0;
}

void PCSCan::AlertHandler()  //Alert handler

{
    Param::SetInt(Param::PCSAlerts, pcs_alert_matrix[Param::GetInt(Param::Alerts)]);
    if(!Param::GetBool(Param::AlertLog))
    {
       PCS_AlertCnt=0;
       Param::SetInt(Param::PCSAlertCnt, PCS_AlertCnt);
       for(int i=0; i<10; i++)pcs_alert_matrix[i]=0;//Clear log and counter when PCS alert logging disabled
    }

}

static uint8_t CalcPCSChecksum(uint8_t *bytes, uint16_t id)
{
   uint16_t checksum_calc=0;
   for(int b=0; b<7; b++)
   {
      checksum_calc = checksum_calc + bytes[b];
   }
   checksum_calc += id + (id >> 8);
   checksum_calc &= 0xFF;

   return (uint8_t)checksum_calc;
}


//Turn one raw 11 bit temperature field from message 0x2A4 into degrees C.
//The field is a signed 11 bit number, 0.1 C per step, with an offset of +40 C (so a raw 0 means 40.0 C).
//(The old version only looked at 10 bits and subtracted 1023 instead of 1024 for negative raw values, so every
//temperature below 40 C was 0.1 C too high, and it threw away the fraction by rounding to whole degrees.)
static float ProcessTemps(uint16_t InVal)
{
    int16_t raw = InVal & 0x7FF;          //keep the 11 bits of this field
    if (raw & 0x400) raw -= 0x800;        //bit 10 is the sign bit: make it a proper negative number
    return raw * 0.1f + 40.0f;
}

static void ProcessCANRat(uint16_t AlertCANId,uint8_t AlertRxError)
{
        switch (AlertCANId)
    {
    case 0x2B2:
    //AlertRxError 2 = the PCS says our 0x2B2 is too long, 1 = too short. Confirmed in both the 2019 and 2026 PCS firmware
    //(Ian's decode). The V1.02 comments had these two the wrong way round, but its actions were already right.
    //A 2019 family PCS (Damien's units) wants 5 bytes: it rejects a shorter frame with one "too short" alert, and still
    //uses a longer frame but raises one "too long" alert. So it stays at 5 here and never asks for 7.
    if(AlertRxError==0x2)
    {
        if(Long2B2)                        //7 bytes was too long for this PCS: go back to the 5 byte V1.02 behaviour
        {
            Long2B2=false;
            Rejected7=true;                //and never try 7 again, so we can not flip between 5 and 7 forever
            dlcAge10ms=0;
        }
        else if(!Rejected7 || dlcAge10ms>=DLC_SETTLE_10MS)
        {
            Short2B2=true;                 //msg 0x2B2 is too long so change to short (same as V1.02).
        }                                  //(Only after a failed try at 7 do we wait out the settle time first, so one
                                           //late alert about the 7 byte frame can not also push us down to 3.)
    }
    if(AlertRxError==0x1)
    {
        if(Short2B2)
        {
            Short2B2=false;                //msg 0x2B2 is too short so change to long (same as V1.02).
            dlcAge10ms=0;
        }
        else if(!Long2B2 && !Rejected7 && dlcAge10ms>=DLC_SETTLE_10MS)
        {
            Long2B2=true;                  //Already at 5 and still "too short": this is a 2026 family PCS, move to 7.
            dlcAge10ms=0;                  //If it still says "too short" at 7 we simply stay at 7 (we never go beyond it).
        }
    }
    break;

    default:

    break;
    }
}
