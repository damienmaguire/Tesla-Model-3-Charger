// HOST TEST STUB for digio.h: the two enable pins PCSCan.cpp reads (and main.cpp's DC-DC restart code sets). Pin level is set by the harness.
#ifndef STUB_DIGIO_H
#define STUB_DIGIO_H
struct StubPin { bool level; bool Get() { return level; } void Set() { level = true; } void Clear() { level = false; } };
class DigIo
{
public:
    static StubPin chena_out;     // active low: low = charger enabled
    static StubPin dcdcena_out;   // active low: low = DC-DC enabled
};
#endif
