// Host replay test for the DC-DC restart logic (DcdcRecovery in main.cpp).
// The run script copies the REAL DcdcRecovery() function out of main.cpp into dcdc_recovery.inc, and this file
// compiles it together with the REAL PCSCan.cpp. Then 0x224 messages from the CAN_Logs/ files are fed in with
// their real timing (or made-up sequences), the 10 ms and 100 ms tasks are run just like main.cpp does, and every
// DC-DC restart is printed. Nothing here touches hardware and nothing is transmitted.
//
// Usage: restart_replay log <file.csv> [stop_s]     replay one log; stop_s = when the logged controller stopped
//                                                   asking for the DC-DC (we stop watching there)
//        restart_replay synth <name>                one of the made-up sequences below
//        restart_replay chg204 <file.csv>           (branch only) print the 0x204 main / enable states seen
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>
#include "PCSCan.h"

StubPin DigIo::chena_out = {true};
StubPin DigIo::dcdcena_out = {true};
const char* errorListString = "";
void Param::Change(Param::PARAM_NUM) {}
static uint32_t g_ms = 0;
uint32_t rtc_get_counter_val(void) { return g_ms / 1000; }
static Can theCan;
Can* Can::GetInterface(int) { return &theCan; }
uint32_t Can::GetLastRxTimestamp() { return 0; }
void Can::Send(uint32_t, uint32_t*, uint8_t) {}

// The things main.cpp's DcdcRecovery() uses from the rest of main.cpp:
static bool CAN_Enable = false;
static bool DcdcRestarting = false;
#include "dcdc_recovery.inc"

struct Rx { uint32_t ms; uint8_t b[8]; };

static bool parseLine(const char* line, uint32_t want, uint32_t& tus, uint8_t b[8])
{
    // SavvyCAN GVRET csv: Time Stamp,ID,Extended,Dir,Bus,LEN,D1..D8
    char buf[256]; strncpy(buf, line, 255); buf[255] = 0;
    char* f[16]; int n = 0;
    for (char* p = strtok(buf, ","); p && n < 16; p = strtok(NULL, ",")) f[n++] = p;
    if (n < 14) return false;
    if (strtoul(f[1], NULL, 16) != want) return false;
    tus = strtoul(f[0], NULL, 10);
    for (int i = 0; i < 8; i++) b[i] = (uint8_t)strtoul(f[6 + i], NULL, 16);
    return true;
}

static std::vector<Rx> loadLog(const char* file, uint32_t id)
{
    std::vector<Rx> v; FILE* fp = fopen(file, "r"); if (!fp) { perror(file); exit(2); }
    char line[512]; uint32_t t0 = 0; bool first = true;
    while (fgets(line, sizeof line, fp))
    {
        uint32_t t; Rx r;
        if (!parseLine(line, id, t, r.b)) continue;
        if (first) { t0 = t; first = false; }
        r.ms = (t - t0) / 1000;
        v.push_back(r);
    }
    fclose(fp); return v;
}

// Run the replay: frames are delivered at their time, the DC-DC is "wanted" (drive mode, activate includes the DC-DC)
// from 0 ms until stopMs. Prints each restart and returns how many there were.
static int run(const std::vector<Rx>& v, uint32_t stopMs, uint32_t endMs)
{
    Param::SetInt(Param::activate, 2);        // bit 1 = the DC-DC is part of "activate"
    Param::SetInt(Param::state, DRIVE);
    CAN_Enable = true;
    size_t i = 0; int restarts = 0; bool wasRestarting = false;
    for (g_ms = 0; g_ms <= endMs; g_ms += 10)
    {
        while (i < v.size() && v[i].ms <= g_ms) { uint32_t d[2]; memcpy(d, v[i].b, 8); PCSCan::handle224(d); i++; }
        PCSCan::Tick10ms();
        if (g_ms == stopMs) Param::SetInt(Param::state, OFF);   // controller stops asking for the DC-DC
        if (g_ms % 100 == 0)
        {
            DcdcRecovery();
            if (DcdcRestarting && !wasRestarting)
            {
                restarts++;
                printf("    RESTART %d at %.1f s (DCDCSub=%d DCDCState=%d DCDCFault=%d)\n", restarts, g_ms / 1000.0,
                       Param::GetInt(Param::DCDCSub), Param::GetInt(Param::DCDCState), Param::GetInt(Param::DCDCFault));
            }
            wasRestarting = DcdcRestarting;
        }
    }
    printf("    restarts=%d dcdcretry=%d\n", restarts, Param::GetInt(Param::dcdcretry));
    return restarts;
}

// Made-up sequences, built from real frames seen in the logs.
static const uint8_t RUN[8]   = {0x44,0x08,0x37,0x00,0x13,0x01,0x10,0x08};  // running, step 2 (2020 log)
static const uint8_t IDLE[8]  = {0x00,0x04,0x00,0x00,0x00,0x00,0x00,0x08};  // idle, step 1 (2020 log)
static const uint8_t S13[8]   = {0x84,0x35,0x00,0x00,0x00,0x10,0x10,0x08};  // step 13 / DCDCState 6 (2020 log start-up)
static const uint8_t FLT17[8] = {0x2A,0xC4,0x00,0x00,0x00,0x00,0x00,0x00};  // step 17, bit 15, fields failed (synthetic)
static const uint8_t S12[8]   = {0x00,0x30,0x00,0x00,0x00,0x00,0x00,0x00};  // step 12 (synthetic)
static const uint8_t BFAIL[8] = {0x08,0x08,0x00,0x00,0x00,0x00,0x00,0x00};  // step 2, field B = 2 failed, no bit 15 (synthetic)

struct Seg { const uint8_t* f; int ms; };   // f = NULL means no 0x224 at all for that time
static std::vector<Rx> build(const std::vector<Seg>& segs, uint32_t& total)
{
    std::vector<Rx> v; uint32_t t = 0;
    for (const Seg& s : segs) for (int k = 0; k < s.ms; k += 100, t += 100) if (s.f) { Rx r; r.ms = t; memcpy(r.b, s.f, 8); v.push_back(r); }
    total = t; return v;
}

int main(int argc, char** argv)
{
    Param::LoadDefaults();
    std::string mode = argc > 1 ? argv[1] : "";
    if (mode == "log" && argc > 2)
    {
        std::vector<Rx> v = loadLog(argv[2], 0x224);
        uint32_t end = v.empty() ? 0 : v.back().ms;
        uint32_t stop = argc > 3 ? (uint32_t)(atof(argv[3]) * 1000) : end + 1000;
        printf("  %s: %zu x 0x224 over %.1f s, DC-DC wanted until %.1f s\n", argv[2], v.size(), end / 1000.0, stop / 1000.0);
        run(v, stop, end);
        return 0;
    }
    if (mode == "synth" && argc > 2)
    {
        std::string s = argv[2]; std::vector<Seg> segs;
        if (s == "healthy_with_13_blip") segs = {{RUN, 30000}, {S13, 1000}, {RUN, 30000}};   // PCS passes step 13 for 1 s mid-run
        else if (s == "healthy_with_12_blip") segs = {{RUN, 30000}, {S12, 500}, {RUN, 30000}};
        else if (s == "fault_latched")  segs = {{RUN, 30000}, {FLT17, 90000}};      // real fault: bit 15, step 17, stays
        else if (s == "silent_dropout") segs = {{RUN, 30000}, {IDLE, 90000}};       // falls back to idle, no fault bit
        else if (s == "stuck_13")       segs = {{RUN, 30000}, {S13, 90000}};        // older unit stuck in step 13
        else if (s == "field_failed")   segs = {{RUN, 30000}, {BFAIL, 90000}};      // status field B = 2, no bit 15
        else if (s == "status_lost")    segs = {{RUN, 30000}, {NULL, 90000}};       // 0x224 stops arriving
        else { fprintf(stderr, "unknown sequence\n"); return 2; }
        uint32_t total; std::vector<Rx> v = build(segs, total);
        printf("  %s (%.0f s)\n", s.c_str(), total / 1000.0);
        run(v, total + 1000, total);
        return 0;
    }
#ifdef BRANCH
    if (mode == "chg204" && argc > 2)
    {
        std::vector<Rx> v = loadLog(argv[2], 0x204);
        int lastM = -1, lastE = -1, n = 0;
        printf("  %s:", argv[2]);
        for (const Rx& r : v)
        {
            uint32_t d[2]; memcpy(d, r.b, 8); PCSCan::handle204(d);
            int m = Param::GetInt(Param::CHG_STAT), e = Param::GetInt(Param::ChgEnStat);
            if (m != lastM || e != lastE) { if (n) printf(" x%d ->", n); printf(" CHG_STAT %d/ChgEnStat %d", m, e); lastM = m; lastE = e; n = 0; }
            n++;
        }
        printf(" x%d\n", n);
        return 0;
    }
#endif
    fprintf(stderr, "usage: see top of file\n"); return 2;
}
