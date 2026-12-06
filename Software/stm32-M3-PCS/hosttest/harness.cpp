// Host harness for the real PCSCan.cpp (compiled unmodified, once from master and once from the branch).
// It drives the same TX calls main.cpp makes, on the same 10/50/100 ms cadence, feeds in PCS alert frames,
// and prints EVERY transmitted frame as: time_ms  ID  DLC  bytes(only the DLC bytes that go on the wire)
// so that the master and branch outputs can be compared with plain diff.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <string>
#include "PCSCan.h"

StubPin DigIo::chena_out = {true};
StubPin DigIo::dcdcena_out = {true};
const char* errorListString = "";          // used only by the parameter table text
void Param::Change(Param::PARAM_NUM) {}    // the firmware's own handler does nothing
static uint32_t g_ms = 0;
uint32_t rtc_get_counter_val(void) { return g_ms / 1000; }
static Can theCan;
Can* Can::GetInterface(int) { return &theCan; }
uint32_t Can::GetLastRxTimestamp() { return 0; }
static FILE* g_out;
// counts per DLC used for 0x2B2, for the summary
static int g_last2B2dlc = 0;
void Can::Send(uint32_t id, uint32_t data[2], uint8_t len)
{
    uint8_t* b = (uint8_t*)data;
    fprintf(g_out, "%7u %03X %u", g_ms, id, len);
    for (int i = 0; i < len; i++) fprintf(g_out, " %02X", b[i]);
    fprintf(g_out, "\n");
    if (id == 0x2B2) g_last2B2dlc = len;
}

// externally visible state in the firmware under test
extern bool Short2B2;
#ifdef BRANCH
extern bool Long2B2;
#endif

static uint16_t g_power = 0;   // what ChgPwrRamp() would return, W
static uint16_t g_target = 0;

// ---- helpers that mimic main.cpp's scheduler -------------------------------------------------------------
static void step10()  // one 10 ms tick
{
    PCSCan::Tick10ms();
    PCSCan::Msg13D(); PCSCan::Msg22A(); PCSCan::Msg3B2();
    if ((g_ms % 50) == 0) PCSCan::Msg545();
    if ((g_ms % 100) == 0)
    {
        PCSCan::AlertHandler();
        PCSCan::Msg20A(); PCSCan::Msg212(); PCSCan::Msg21D(); PCSCan::Msg232(); PCSCan::Msg23D(); PCSCan::Msg25D();
        if (g_power < g_target) g_power += 10;       // same slow ramp as ChgPwrRamp()
        if (g_power > g_target) g_power -= 10;
        PCSCan::Msg2B2(g_power);
        PCSCan::Msg321(); PCSCan::Msg333(); PCSCan::Msg3A1();
    }
    g_ms += 10;
}

static void alert(uint16_t id, uint8_t type, uint8_t alertNo = 0x1E)
{
    uint8_t b[8] = {alertNo, 0, type, (uint8_t)(id & 0xFF), (uint8_t)(id >> 8), 0, 0, 0};
    uint32_t d[2]; memcpy(d, b, 8);
    fprintf(g_out, "# t=%u RX 0x424 alert %02X type=%u id=%03X\n", g_ms, alertNo, type, id);
    PCSCan::handle424(d);
}

// A model PCS that expects 0x2B2 with length E (0 = never complains). It complains the way the real one does:
// type 1 = too short, type 2 = too long, first complaint 'lat' ms after the first wrong frame, then every 'rep' ms
// while frames stay wrong (rep=0: complains once only). Optionally it also complains about 0x333/0x3B2.
struct PcsModel { int E; int lat; int rep; bool other; int wrongSince; int lastAlert; };
static void pcsModel(PcsModel& m)
{
    if (!m.E) return;
    if (g_last2B2dlc == 0) return;
    if (g_last2B2dlc == m.E) { m.wrongSince = -1; return; }
    if (m.wrongSince < 0) { m.wrongSince = g_ms; m.lastAlert = -1; }
    bool due = (m.lastAlert < 0) ? ((int)g_ms - m.wrongSince >= m.lat) : (m.rep && (int)g_ms - m.lastAlert >= m.rep);
    if (due) { m.lastAlert = g_ms; alert(0x2B2, g_last2B2dlc < m.E ? 1 : 2); }
}

// ---- 0x224 (DC-DC status) frames taken from real logs in CAN_Logs/ ----------------------------------------------
// Used two ways: (1) fed in every 100 ms during the TX scenarios when PCS_FEED224=1, to prove the 0x224 decode cannot
// change anything we transmit; (2) the "dcdc224" scenario prints what the firmware decodes from each one.
struct Frame224 { const char* src; uint8_t b[8]; int A, B, C, st, sub, flt; double amps, lim; int fault, running; };
static const Frame224 g224[] = {
    // The last two columns are what the DC-DC restart logic should see on this branch: fault? running?
    // source                                         payload                                   A  B  C  st sub flt  idcdc  idcdclim fault run (expected)
    {"Damien idle unit pcs_msgs_only.csv, 1st frame", {0x00,0x00,0x00,0x00,0x00,0x00,0x10,0x08}, 0, 0, 0, 0,  0, 0,  0.0,   0.0, 0, 0},
    {"Damien idle unit pcs_msgs_only.csv, 182 of 183",{0x00,0x04,0x00,0x00,0x00,0x00,0x10,0x08}, 0, 0, 0, 0,  1, 0,  0.0,   0.0, 0, 0},
    {"2019M3RHD 3phase_charging.csv, running",        {0x44,0x08,0x00,0x00,0x13,0x01,0x10,0x08}, 0, 1, 0, 1,  2, 0,  0.0, 220.0, 0, 1},
    {"2022 2020_pcs_failV4.csv, running 5.5 A",       {0x44,0x08,0x37,0x00,0x13,0x01,0x10,0x08}, 0, 1, 0, 1,  2, 0,  5.5, 220.0, 0, 1},
    {"2022 2020_pcs_failV4.csv, running 17.1 A",      {0x44,0x08,0xAB,0x00,0x13,0x11,0x10,0x08}, 0, 1, 0, 1,  2, 0, 17.1, 220.0, 0, 1},
    {"2022 2020_pcs_failV4.csv, start-up step 13",    {0x84,0x35,0x00,0x00,0x00,0x10,0x10,0x08}, 0, 1, 0, 6, 13, 0,  0.0,   0.0, 0, 0},
    // synthetic frames built from Ian's layout (not seen in a log)
    {"synthetic: step 17, bit 15, fields 2/2/2",       {0x2A,0xC4,0x00,0x00,0x00,0x00,0x00,0x00}, 2, 2, 2, 0, 17, 1,  0.0,   0.0, 1, 0},
    {"synthetic: limit field all ones (409.5 A)",      {0x00,0x00,0x00,0xE0,0xFF,0x01,0x00,0x00}, 0, 0, 0, 0,  0, 0,  0.0, 409.5, 0, 0},
    {"synthetic: current field all ones, no spill",    {0x00,0x00,0xFF,0x0F,0x00,0x00,0x00,0x00}, 0, 0, 0, 0,  0, 0, 409.5,  0.0, 0, 0},
    {"synthetic: step 16 (fault hold), no bit 15",     {0x00,0x40,0x00,0x00,0x00,0x00,0x00,0x00}, 0, 0, 0, 0, 16, 0,  0.0,   0.0, 1, 0},
    {"synthetic: step 12 (mode change)",               {0x00,0x30,0x00,0x00,0x00,0x00,0x00,0x00}, 0, 0, 0, 0, 12, 0,  0.0,   0.0, 0, 0},
    {"synthetic: step 2 but field B failed, no bit 15",{0x08,0x08,0x00,0x00,0x00,0x00,0x00,0x00}, 0, 2, 0, 0,  2, 0,  0.0,   0.0, 1, 0},
    {"synthetic: step 5 (output ramp), field A on",    {0x01,0x14,0x00,0x00,0x00,0x00,0x00,0x00}, 1, 0, 0, 0,  5, 0,  0.0,   0.0, 0, 1},
};
static const int N224 = sizeof(g224) / sizeof(g224[0]);
static bool g_feed224 = false;
static int g_224idx = 0;
static void feed224()
{
    uint32_t d[2]; memcpy(d, g224[g_224idx].b, 8);
    PCSCan::handle224(d);
    g_224idx = (g_224idx + 1) % N224;
}

static void setPins(bool chg, bool dcdc) { DigIo::chena_out.level = !chg; DigIo::dcdcena_out.level = !dcdc; }

// ---- scenarios -------------------------------------------------------------------------------------------
static void runModel(int E, int lat, int rep, int secs, bool otherAlerts)
{
    PcsModel m = {E, lat, rep, otherAlerts, -1, -1};
    setPins(false, true);
    for (int t = 0; t < secs * 100; t++)
    {
        // exercise the inputs: charger enable on/off, DC-DC on/off, power target, 12 V setpoint
        if (t == 0) g_target = 0;
        if (t == 300) { setPins(true, true);  g_target = 3000; }
        if (t == 900) { g_target = 11000; }
        if (t == 1500) { setPins(false, true); g_target = 0; }
        if (t == 1800) { setPins(true, false); g_target = 6600; }
        if (t == 2400) { setPins(true, true); }
        if (t == 2700) { Param::SetFloat(Param::udcdc, 13.5f); Param::SetInt(Param::iaclim, 16); }
        if (otherAlerts && t % 97 == 50) { alert(0x3B2, 2); alert(0x333, 1); alert(0x20A, 1); alert(0x2B2, 1, 0x05); alert(0x2B2, 2, 0x21); }
        if (g_feed224 && t % 10 == 5) feed224();
        step10();
        pcsModel(m);
    }
}

int main(int argc, char** argv)
{
    std::string sc = argc > 1 ? argv[1] : "";
    g_out = argc > 2 ? fopen(argv[2], "w") : stdout;
    Param::LoadDefaults();
    g_feed224 = getenv("PCS_FEED224") && atoi(getenv("PCS_FEED224")) == 1;
    // a few RX frames first so the HV value path is the same too (page 4 HV reading ~371 V)
    { uint8_t b[8] = {0x04,0,0,0,0,0, 0xD0, 0x13}; uint32_t d[2]; memcpy(d,b,8); PCSCan::handle2C4(d); }

    if (sc == "none5")        runModel(5, 0, 0, 40, false);          // old/middle unit that wants 5: never complains
    else if (sc == "want3")   runModel(3, 100, 100, 40, false);      // old unit that wants 3: complains at 5, repeats
    else if (sc == "want3once") runModel(3, 150, 0, 40, false);      // complains only once
    else if (sc == "want3dups") runModel(3, 20, 10, 40, false);      // complains very often (stale duplicates in flight)
    else if (sc == "want3other") runModel(3, 100, 100, 40, true);    // plus unrelated alerts (other IDs / other alert numbers)
    else if (sc == "none5other") runModel(5, 0, 0, 40, true);
    else if (sc == "three_to_five")                                   // forced 5->3, then a unit that wants 5: "3 -> 5" case
    {
        PcsModel m = {5, 100, 100, false, -1, -1};
        setPins(true, true); g_target = 6600;
        for (int t = 0; t < 4000; t++) { if (t == 500) alert(0x2B2, 2); if (t == 2000) alert(0x2B2, 2); step10(); pcsModel(m); }
    }
    else if (sc == "want7")     runModel(7, 100, 100, 40, false);    // NEW unit: wants 7
    else if (sc == "want7once") runModel(7, 150, 0, 40, false);      // new unit complaining once only
    else if (sc == "want7dups") runModel(7, 20, 10, 40, false);      // new unit complaining very often
    else if (sc == "want7other")runModel(7, 100, 100, 40, true);
    else if (sc == "want6")     runModel(6, 100, 100, 40, false);    // odd unit: wants 6 (never reachable)
    else if (sc == "want8")     runModel(8, 100, 100, 40, false);    // odd unit: wants 8
    else if (sc == "want4")     runModel(4, 100, 100, 40, false);    // odd unit: wants 4 (V1.02 already flips 3<->5)
    else if (sc == "want7_then5")                                     // wants 7, later it is swapped for one that wants 5
    {
        PcsModel m = {7, 100, 100, false, -1, -1};
        setPins(true, true); g_target = 6600;
        for (int t = 0; t < 6000; t++) { if (t == 2000) { m.E = 5; m.wrongSince = -1; } step10(); pcsModel(m); }
    }
    else if (sc == "want7_stale")                                     // wants 7 but a late duplicate 'too long' arrives right after we reach 7
    {
        PcsModel m = {7, 100, 100, false, -1, -1};
        setPins(true, true); g_target = 6600;
        bool done = false;
        for (int t = 0; t < 3000; t++)
        {
            step10(); pcsModel(m);
            if (!done && g_last2B2dlc == 7) { done = true; alert(0x2B2, 1); alert(0x2B2, 1); }   // late 'too short' duplicates caused by the 5 byte frames
        }
    }
    else if (sc == "rand")      // random alert storms (any type, any ID); used to check "never leaves {3,5,7}" and no crash
    {
        srand(argc > 3 ? atoi(argv[3]) : 1);
        setPins(true, true); g_target = 6600;
        for (int t = 0; t < 200000; t++)
        {
            if (rand() % 40 == 0) alert(0x2B2, rand() % 4, 0x1E);
            if (rand() % 400 == 0) alert(0x3B2, rand() % 4, 0x1E);
            step10();
            if (!(g_last2B2dlc == 3 || g_last2B2dlc == 5 || g_last2B2dlc == 7 || g_last2B2dlc == 0)) { printf("BAD DLC %d\n", g_last2B2dlc); return 1; }
        }
        printf("rand ok seed=%d final2B2dlc=%d\n", argc > 3 ? atoi(argv[3]) : 1, g_last2B2dlc);
    }
    else if (sc == "temps")   // feed 0x2A4 frames with known temperatures, print what the firmware decodes (ChgATemp = field 0 ... PCSAmbTemp = field 4)
    {
        const double tests[] = {-30.0, -5.0, 0.0, 20.0, 20.3, 25.0, 39.9, 40.0, 41.3, 60.0, 85.0, 105.0, 130.0};
        fprintf(g_out, "# true_C  decoded_A  decoded_B  decoded_C  decoded_DCDC  decoded_Amb   (all five fields carry the same temperature)\n");
        for (unsigned i = 0; i < sizeof(tests)/sizeof(tests[0]); i++)
        {
            int raw = (int)((tests[i] - 40.0) * 10.0 + (tests[i] >= 40.0 ? 0.5 : -0.5)); // 0.1 C steps, offset +40 C
            uint64_t f = (uint64_t)(raw & 0x7FF), w = 0;
            for (int k = 0; k < 5; k++) w |= f << (11 * k);
            uint8_t b[8]; for (int k = 0; k < 8; k++) b[k] = (w >> (8 * k)) & 0xFF;
            uint32_t d[2]; memcpy(d, b, 8);
            PCSCan::handle2A4(d);
            fprintf(g_out, "%7.1f  %9.3f  %9.3f  %9.3f  %12.3f  %11.3f\n", tests[i], Param::GetFloat(Param::ChgATemp), Param::GetFloat(Param::ChgBTemp),
                    Param::GetFloat(Param::ChgCTemp), Param::GetFloat(Param::DCDCTemp), Param::GetFloat(Param::PCSAmbTemp));
        }
    }
    else if (sc == "dcdc224")   // feed each 0x224 frame, print what the firmware decodes
    {
        // Columns common to V1.02 and the branch come first (they must not change), then what the DC-DC restart logic sees.
        // That part is meant to differ from V1.02 since 1.03.D3 (see handle224), so the branch checks it against the table.
        int bad = 0;
        for (int i = 0; i < N224; i++)
        {
            const Frame224& f = g224[i];
            uint32_t d[2]; memcpy(d, f.b, 8);
            PCSCan::handle224(d);
            fprintf(g_out, "%-48s st=%d sub=%2d flt=%d idcdc=%6.2f", f.src, Param::GetInt(Param::DCDCState),
                    Param::GetInt(Param::DCDCSub), Param::GetInt(Param::DCDCFault), Param::GetFloat(Param::idcdc));
#ifndef BRANCH
            fprintf(g_out, " | V1.02 restart logic sees: fault=%d running(HV active)=%d", PCSCan::DcdcFault(), PCSCan::DcdcHvActive());
#else
            int A = Param::GetInt(Param::DCDCStA), B = Param::GetInt(Param::DCDCStB), C = Param::GetInt(Param::DCDCStC);
            double lim = Param::GetFloat(Param::idcdclim);
            bool ok = A == f.A && B == f.B && C == f.C && Param::GetInt(Param::DCDCState) == f.st && Param::GetInt(Param::DCDCSub) == f.sub
                   && Param::GetInt(Param::DCDCFault) == f.flt && fabs(Param::GetFloat(Param::idcdc) - f.amps) < 0.05 && fabs(lim - f.lim) < 0.05
                   && (int)PCSCan::DcdcFault() == f.fault && (int)PCSCan::DcdcRunning() == f.running;
            if (!ok) bad++;
            fprintf(g_out, " | A=%d B=%d C=%d idcdclim=%6.2f restart logic sees: fault=%d running=%d  %s", A, B, C, lim,
                    PCSCan::DcdcFault(), PCSCan::DcdcRunning(), ok ? "PASS" : "FAIL");
#endif
            fprintf(g_out, "\n");
        }
#ifdef BRANCH
        fprintf(g_out, "# %d of %d frames decoded as expected\n", N224 - bad, N224);
        if (bad) return 1;
#endif
    }
    else { fprintf(stderr, "unknown scenario\n"); return 2; }
    return 0;
}
