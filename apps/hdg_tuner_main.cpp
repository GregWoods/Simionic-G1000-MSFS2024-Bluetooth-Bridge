// hdg_tuner: measures the MSFS heading bug to tune knob acceleration (#53).
//
// [W] Watch - run it next to the bridge and turn the HDG knob. Each turn (ended by a pause) is printed with
//     the degrees the bug moved, so you can compare it with the detents turned and the clicks the bridge
//     printed (press C in the bridge). Uses native SimConnect only, so the bridge keeps running.
// [B] Burst - sends HEADING_BUG_INC/DEC through the FSUIPC WASM module (the same path the bridge uses) at
//     several spacings, and checks how many arrived. Shows whether MSFS drops repeats sent quickly.
//     Close the bridge first: both would use the WASM module at once.
//
// The heading bug moves 1 degree per HEADING_BUG_INC/DEC, so degrees = steps that arrived.

#include <Windows.h>
#include <conio.h>
#include <SimConnect.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "WASMIF.h"

using Clock = std::chrono::steady_clock;

enum : SIMCONNECT_DATA_DEFINITION_ID { DEF_HDG_BUG = 1 };
enum : SIMCONNECT_DATA_REQUEST_ID { REQ_HDG_BUG = 1 };

static HANDLE g_sim = NULL;
static bool g_haveBug = false;
static double g_bug = 0.0;              // Latest heading bug (degrees)
static Clock::time_point g_bugTime;     // When it last changed
static bool g_quit = false;

static void CALLBACK dispatch(SIMCONNECT_RECV* pData, DWORD, void*) {
    switch (pData->dwID) {
        case SIMCONNECT_RECV_ID_SIMOBJECT_DATA: {
            auto* p = (SIMCONNECT_RECV_SIMOBJECT_DATA*)pData;
            if (p->dwRequestID == REQ_HDG_BUG) {
                g_bug = *(double*)&p->dwData;
                g_bugTime = Clock::now();
                g_haveBug = true;
            }
            break;
        }
        case SIMCONNECT_RECV_ID_QUIT:
            g_quit = true;
            break;
    }
}

// Handle pending SimConnect messages
static void pump() {
    if (g_sim) SimConnect_CallDispatch(g_sim, dispatch, nullptr);
}

// Wait while handling SimConnect messages
static void wait_ms(int ms) {
    auto end = Clock::now() + std::chrono::milliseconds(ms);
    while (Clock::now() < end) {
        pump();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

// Signed change from a to b on the 0-360 compass (-180..180)
static double compass_delta(double a, double b) {
    double d = std::fmod(b - a + 540.0, 360.0) - 180.0;
    return d;
}

static bool connect_sim() {
    std::cout << "Connecting to MSFS..." << std::flush;
    for (int i = 0; i < 100 && !g_sim; i++) {
        if (FAILED(SimConnect_Open(&g_sim, "HDG tuner", NULL, 0, 0, 0))) {
            g_sim = NULL;
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
        }
    }
    if (!g_sim) {
        std::cout << " failed. Is MSFS running?\n";
        return false;
    }
    SimConnect_AddToDataDefinition(g_sim, DEF_HDG_BUG, "AUTOPILOT HEADING LOCK DIR", "Degrees", SIMCONNECT_DATATYPE_FLOAT64);
    // Every frame, but only when the value changed
    SimConnect_RequestDataOnSimObject(g_sim, REQ_HDG_BUG, DEF_HDG_BUG, SIMCONNECT_OBJECT_ID_USER,
                                      SIMCONNECT_PERIOD_SIM_FRAME, SIMCONNECT_DATA_REQUEST_FLAG_CHANGED);
    std::cout << " connected.\nWaiting for the heading bug (be in a flight, in the cockpit)..." << std::flush;
    for (int i = 0; i < 300 && !g_haveBug && !g_quit; i++) wait_ms(100);
    if (!g_haveBug) {
        std::cout << " no data. Load a flight and try again.\n";
        return false;
    }
    std::cout << " " << (int)std::lround(g_bug) << " deg.\n";
    return true;
}

// ---------------------------------------------------------------------------------------------------- watch
static void watch_mode() {
    std::cout << "\n=== WATCH ===\n"
                 "Turn the HDG knob; a pause of 0.7 s ends a turn. Press any key to stop.\n"
                 "Suggested: 3 slow and 3 fast half turns each way. A half turn is 16 detents, so\n"
                 "a perfect result is 16 deg each time. With C on in the bridge, compare with its clicks.\n\n";

    struct Turn { double degrees; double seconds; };
    std::vector<Turn> turns;

    double last = g_bug;
    bool turning = false;
    double turnDegrees = 0;
    Clock::time_point turnStart, lastChange;

    while (!_kbhit() && !g_quit) {
        pump();
        if (g_bug != last) {
            double d = compass_delta(last, g_bug);
            last = g_bug;
            auto now = g_bugTime;
            if (!turning) {
                turning = true;
                turnDegrees = 0;
                turnStart = now;
            }
            turnDegrees += d;
            lastChange = now;
        }
        if (turning && Clock::now() - lastChange > std::chrono::milliseconds(700)) {
            turning = false;
            double secs = std::chrono::duration<double>(lastChange - turnStart).count();
            turns.push_back({turnDegrees, secs});
            char line[160];
            std::snprintf(line, sizeof(line), "Turn %2zu: %+5.0f deg in %5.2f s  (%5.1f deg/s)\n",
                          turns.size(), turnDegrees, secs, secs > 0 ? std::fabs(turnDegrees) / secs : 0.0);
            std::cout << line;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    if (_kbhit()) _getch();
    std::cout << "Stopped after " << turns.size() << " turn(s).\n";
}

// ---------------------------------------------------------------------------------------------------- burst
static WASMIF* g_wasm = nullptr;
static std::array<char, MAX_CALC_CODE_SIZE> g_code{};

static void send_code(const std::string& code) {
    strncpy_s(g_code.data(), g_code.size(), code.c_str(), _TRUNCATE);
    g_wasm->executeCalclatorCode(g_code.data());
}

static bool start_wasm() {
    if (g_wasm && g_wasm->isRunning()) return true;
    if (!g_wasm) {
        g_wasm = WASMIF::GetInstance();
        g_wasm->setSimConfigConnection(SIMCONNECT_OPEN_CONFIGINDEX_LOCAL);
    }
    std::cout << "Starting the WASM connection..." << std::flush;
    for (int i = 0; i < 20 && !g_wasm->isRunning(); i++) {
        g_wasm->start();
        wait_ms(500);
    }
    if (!g_wasm->isRunning()) {
        std::cout << " failed. Is the FSUIPC WASM module installed?\n";
        return false;
    }
    wait_ms(2000); // Let WAPI finish its set-up
    std::cout << " ok.\n";
    return true;
}

// Sends `count` x `event` (one calc code each, `spacing_ms` apart), or all in one calc code if packed.
// Returns the degrees the bug moved, measured after things settle.
static double run_burst(const std::string& event, int count, int spacing_ms, bool packed) {
    wait_ms(300);
    double before = g_bug;
    const std::string one = "(>K:" + event + ")";
    if (packed) {
        std::string all;
        for (int i = 0; i < count; i++) all += one + " ";
        send_code(all);
    } else {
        for (int i = 0; i < count; i++) {
            send_code(one);
            if (spacing_ms > 0) wait_ms(spacing_ms); else pump();
        }
    }
    wait_ms(1500);
    return compass_delta(before, g_bug);
}

static void burst_mode() {
    std::cout << "\n=== BURST ===\n"
                 "Close the bridge first (both would use the WASM module).\n"
                 "Sends HEADING_BUG_INC then _DEC, 20 each, at several spacings. Press Enter to start, any other key to cancel.\n";
    int ch = _getch();
    if (ch != '\r') return;
    if (!start_wasm()) return;

    const int N = 20;
    const int spacings[] = {0, 5, 10, 20, 50};
    std::cout << "\n spacing   | INC: sent  arrived | DEC: sent  arrived\n"
                 "-----------+--------------------+--------------------\n";
    auto row = [&](const std::string& label, int spacing, bool packed) {
        double up = run_burst("HEADING_BUG_INC", N, spacing, packed);
        double down = run_burst("HEADING_BUG_DEC", N, spacing, packed);
        char line[160];
        std::snprintf(line, sizeof(line), " %-9s |      %3d      %3.0f  |      %3d      %3.0f%s\n",
                      label.c_str(), N, up, N, -down,
                      (std::lround(up) != N || std::lround(-down) != N) ? "   <-- dropped" : "");
        std::cout << line;
    };
    for (int s : spacings) row(std::to_string(s) + " ms", s, false);
    row("1 call", 0, true);
    std::cout << "\n'0 ms' is what the bridge does today for a multi-step turn. '1 call' sends all steps\n"
                 "in one calculator code. If only the spaced rows arrive in full, the bridge needs spacing.\n";
}

// ---------------------------------------------------------------------------------------------------- main
int main() {
    std::cout << "HDG tuner - measures the MSFS heading bug to tune knob acceleration\n\n";
    if (!connect_sim()) {
        std::cout << "Press any key to exit.\n";
        _getch();
        return 1;
    }
    while (!g_quit) {
        std::cout << "\n[W] Watch knob turns   [B] Burst test (MSFS drop check)   [Q] Quit\n> " << std::flush;
        while (!_kbhit() && !g_quit) wait_ms(20);
        if (g_quit) break;
        int ch = toupper(_getch());
        std::cout << (char)ch << "\n";
        if (ch == 'W') watch_mode();
        else if (ch == 'B') burst_mode();
        else if (ch == 'Q') break;
    }
    if (g_quit) std::cout << "MSFS closed.\n";
    if (g_wasm) g_wasm->end();
    if (g_sim) SimConnect_Close(g_sim);
    return 0;
}
