#ifndef PCSCan_h
#define PCSCan_h

/*  This library supports the messages for the Tesla Model 3 PCS

*/

#include <stdint.h>
#include "stm32_can.h"
#include "params.h"
#include "digio.h"


class PCSCan
{

public:
    static		void Msg13D();
    static		void Msg20A();
    static		void Msg212();
    static		void Msg21D();
    static		void Msg22A();
    static		void Msg232();
    static		void Msg23D();
    static		void Msg25D();
    static		void Msg2B2(uint16_t Charger_Power);
    static		void Msg321();
    static		void Msg333();
    static		void Msg3A1();
    static		void Msg3B2();
    static		void Msg545();

    static void handle204(uint32_t data[2]);
    static void handle224(uint32_t data[2]);
    static void handle264(uint32_t data[2]);
    static void handle2A4(uint32_t data[2]);
    static void handle2C4(uint32_t data[2]);
    static void handle3A4(uint32_t data[2]);
    static void handle424(uint32_t data[2]);
    static void handle504(uint32_t data[2]);
    static void handle76C(uint32_t data[2]);
    static void AlertHandler();

    //How old the last good PCS HV reading is, in units of 10 ms (stops counting at 60 s).
    static uint16_t HvAge10ms();
    //True when the PCS says its DC-DC converter is faulted (based on a recent 0x224 message).
    static bool DcdcFault();
    //True when a recent 0x224 message says the DC-DC is in "HV active" (state 4), i.e. it is actually running.
    static bool DcdcHvActive();
    //Goes up by one every time a new good HV reading arrives, so callers can tell new readings from old ones.
    static uint16_t HvSeq();
    //How old the last AC voltage (uac) reading is, in units of 10 ms (stops counting at 60 s).
    //uac comes from PCS message 0x264, which normally arrives every 100 ms.
    static uint16_t UacAge10ms();
    //Call every 10 ms to keep the age counters running.
    static void Tick10ms();



private:

};

#endif /* PCSCan_h */
