// HOST TEST STUB for stm32_can.h: records every frame the firmware asks the CAN driver to send.
#ifndef STUB_STM32_CAN_H
#define STUB_STM32_CAN_H
#include <stdint.h>
class Can
{
public:
    static Can* GetInterface(int index);
    void Send(uint32_t canId, uint32_t data[2], uint8_t len);
    uint32_t GetLastRxTimestamp();
};
#endif
