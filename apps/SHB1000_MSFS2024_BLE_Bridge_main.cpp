#include <array>
#include <cstring>
#include <functional>
#include <iomanip>
#include <iostream>
#include <string>
#include <fstream>
#include <cctype>
#include <filesystem>
#include <unordered_map>
#include <unordered_set>
#include <algorithm>
#include <optional>
#include <vector>
#include <memory>
#include <mutex>
#include <condition_variable>
#include <deque>
#include <thread>
#include <chrono>
#include <atomic>
#include <conio.h>
#include <iostream>
#include <fstream>
#include <string>
#include <unordered_map>
#include <map>
#include <Windows.h>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <future>
#include <cmath>

#include "simpleble/SimpleBLE.h"
#include "simpleble/Config.h"
#include "WASMIF.h"

#include <set>
#include <winrt/Windows.Foundation.h>
#include <winrt/Windows.Devices.Bluetooth.Advertisement.h>

#include <fstream>
#include <nlohmann/json.hpp>
#include <vector>

using json = nlohmann::json;

#ifndef NOMINMAX
#define NOMINMAX
#endif

// Application version
static const std::string APP_VERSION = "1.08.1";

// --- ORBIT LOGIC ---
static std::atomic<bool> g_orbit_active{false};
static std::atomic<bool> g_orbit_evaluation_pending{false};
// Orbit center: the aircraft position at the moment the orbit was engaged (only used on the SimConnect thread)
static double g_orbit_center_lat = 0.0;
static double g_orbit_center_lon = 0.0;
static auto g_last_orbit_time = std::chrono::steady_clock::now();
// -------------------

// --- GGGD ALARM STATE ---
static std::atomic<bool> g_air_alarm_triggered{true};
static std::atomic<bool> g_ground_alarm_triggered{true};
// ------------------------

// Configuration of filenames (default)
constexpr const char* CONFIG_FILENAME = "SHB1000.config";             // HARD CODE filename for general settings
std::string KNOWN_DEVICES_FILENAME = "SHB1000_known_devices.config";  // Variable for the configuration of known devices, pre-assigned with DEFAULT
std::string COMMANDS_FILENAME = "SHB1000_commands.map";               // Variable for the configuration of commands, pre-assigned with DEFAULT - use get/set_commands_filename()

// Folder the config and map files are read from and written to (the executable's folder, set in main)
static std::filesystem::path g_config_dir;

// Resolves a config/map filename against the executable's folder (absolute paths are kept as they are),
// so the app works no matter which working directory it was started from (shortcut, exe.xml, ...)
static std::filesystem::path config_path(const std::string& filename) {
    std::filesystem::path p = std::filesystem::u8path(filename);
    if (p.is_absolute() || g_config_dir.empty()) return p;
    return g_config_dir / p;
}

// Returns the folder that contains the running executable
static std::filesystem::path get_executable_dir() {
    std::wstring buffer(MAX_PATH, L'\0');
    while (true) {
        DWORD len = GetModuleFileNameW(nullptr, buffer.data(), static_cast<DWORD>(buffer.size()));
        if (len == 0) return {};
        if (len < buffer.size()) {
            buffer.resize(len);
            return std::filesystem::path(buffer).parent_path();
        }
        buffer.resize(buffer.size() * 2); // Path was truncated, try again with a bigger buffer
    }
}

std::atomic<bool> g_discoveryFinished{false}; // Is only set to true when the setup dialog is finished
std::atomic<bool> initialBrightnessSet{false};  // If the brightness of the backlight has been initially set
std::atomic<bool> g_print_commands_to_console{false}; // If true, ble commands and mappings are printed to std::cout

std::atomic<bool> g_trigger_auto_reconnect{false}; // Trigger flag for auto-reconnect
std::atomic<bool> g_reconnect_in_progress{false};  // A fast reconnect (R or automatic) is running
std::atomic<long long> g_last_reconnect_end{0};    // steady_clock ticks when the last fast reconnect finished

struct HardwareDevice {
    std::string instrument; // PFD, MFD, RADIO
    std::string type;       // SHB1000, SH100AP
    std::string position;   // left, right, center
    std::string ble_name;   // Bluetooth name (e.g. "SHB1000")
    std::string address;    // AA:BB:CC:DD:EE:FF
    std::string last_connected; // Timestamp of the last connection
    bool auto_reconnect;     // Should the device automatically be reconnected in this role?
};

// JSON (de)serialisation for HardwareDevice. Keep save and load in one place so the keys can't drift.
// The Bluetooth name is stored under "name"; "ble_name" is also accepted when loading.
static void to_json(json& j, const HardwareDevice& dev) {
    j = json{
        {"instrument", dev.instrument},
        {"type", dev.type},
        {"position", dev.position},
        {"name", dev.ble_name},
        {"address", dev.address},
        {"last_connected", dev.last_connected},
        {"auto_reconnect", dev.auto_reconnect}
    };
}

static void from_json(const json& j, HardwareDevice& dev) {
    auto safeString = [&](const char* key, const std::string& fallback) {
        return (j.contains(key) && j[key].is_string()) ? j[key].get<std::string>() : fallback;
    };
    dev.instrument     = safeString("instrument", "UNKNOWN");
    dev.type           = safeString("type", "UNKNOWN");
    dev.position       = safeString("position", "none");
    dev.ble_name       = safeString("name", safeString("ble_name", "Unknown"));
    dev.address        = safeString("address", "");
    dev.last_connected = safeString("last_connected", "never");
    dev.auto_reconnect = j.value("auto_reconnect", false);
}

// List of known devices
// g_knownDevices and lastSessionDevices are used by the main/console thread and the BLE callback threads,
// so every access must hold g_devicesMutex. Never wait for user input while holding it.
// Lock order (if more than one is needed): g_consoleMutex -> g_ble.m -> g_devicesMutex
static std::recursive_mutex g_devicesMutex;
static std::vector<HardwareDevice> g_knownDevices;

// Fast-turn history: the last 5 packets per role and knob direction, for map lines marked "fast"
// (BLE threads, guarded by g_inputTimesMutex)
struct TurnPacket {
    std::chrono::steady_clock::time_point time;
    int clicks;     // Clicks (repeated bytes) in this packet
    int multiplier; // Steps per click this packet was counted with
};
static std::mutex g_inputTimesMutex;
static std::unordered_map<std::string, std::deque<TurnPacket>> last_input_times;

// This vector holds the snapshot of the last successful connection (guarded by g_devicesMutex)
std::map<std::string, std::string> lastSessionDevices; // Key: Role, Value: MAC

// Returns the current role (PFD, MFD, RADIO) of a device, or "" if the MAC is unknown
static std::string find_role_for_mac(const std::string& cleanMac) {
    std::lock_guard<std::recursive_mutex> lock(g_devicesMutex);
    for (const auto& dev : g_knownDevices) {
        if (dev.address == cleanMac) return dev.instrument;
    }
    return "";
}

// New structure for the global hardware settings from [Settings]
struct AircraftHistoryEntry {
    std::string map_id;
    std::string last_used;
};

// Converts a backlight level 0 (off) ... 4 (full) into the byte the bezel expects (0x40 = off ... 0x00 = full)
static uint8_t level_to_brightness_byte(int level) {
    level = std::clamp(level, 0, 4);
    return static_cast<uint8_t>((4 - level) * 0x10);
}

struct GlobalSettings {
    std::string device_map_file;        // Specifies the file of the last know devices (with their roles etc.)
    std::string default_map_id = "std_g1000";
    std::map<std::string, std::string> map_definitions;
    std::map<std::string, std::string> map_names; // Maps map_id to user friendly name
    std::map<std::string, AircraftHistoryEntry> aircraft_history;
    int scan_timeout_sec;               // Timeout for Bluetooth scanning in seconds - not used
    std::string characteristicUUID;                 // Bluetooth data characteristic UUID for button data
    std::string lightBrightnessCharacteristicUUID;  // Bluetooth data characteristic UUID for backlight control
    uint8_t defaultBrightness = 0x00;   // Default backlight byte (0x00 = level 4, fully on) - converted from the 0-4 level in the config
    // For rotary encoder acceleration (only map lines marked "fast"). Off by default: measured in MSFS with
    // hdg_tuner, a fast half turn of HDG still delivers ~15 of its 17 clicks once every byte of a packet is
    // counted, so x2 overshoots (27-32 deg) while one step per click is close (~15 deg). Set
    // fastTurnSensitivity1 (e.g. 40 = 25 clicks/s) to turn it on for the "fast" lines.
    int fastTurnSensitivity1 = 0;   // Average ms per click at or below which a turn is fast; 0 = off
    int fastTurnSensitivity2 = 0;   // Optional second, faster band (ms per click); 0 = off
    int fastTurnIncrements1 = 2;    // Steps per click for a fast turn
    int fastTurnIncrements2 = 3;    // Steps per click in the second band
    int newTurnPause = 500;         // Pause in ms, after which a turn is considered new
    // Bounce filter (fast lines only): at speed the encoder sometimes reports 1-2 clicks the wrong way mid-turn
    // (5-10% of fast-turn clicks). A real reversal needs a stop first, which takes well over this window.
    int bounceMaxClicks = 2;        // At most this many opposite clicks are ignored ...
    int bounceWindowMs = 150;       // ... when they arrive within this time of a fast click the other way
    int stepSpacingMs = 5;          // Pause between the steps of one input (ms), so multi-step turns move smoothly
    
    // For orbit feature
    double orbitRadius = 5.0;            // NM distance to trigger orbit
    double orbitHeadingCorrectionFar = 60.0; // Degrees to add to bearing when dist > orbitRadius
    double orbitHeadingCorrectionNear = 85.0; // Degrees to add to bearing when dist <= orbitRadius

    bool refuel_reminder = false;            // Feature flag for the GGGD audio reminder

    int longPressDelayMs = 2000;            // Wait time in milliseconds to trigger a configure long-press command
};
static GlobalSettings g_settings;
static std::mutex g_consoleMutex;

// Globals for interactive aircraft map prompt
static std::mutex g_pending_aircraft_mutex;
static std::string g_pending_new_aircraft;
static std::string g_suggested_map_id;
static std::atomic<bool> g_interactive_prompt_active{false};
static std::string g_current_aircraft_title; // Use get/set_current_aircraft_title()

// g_current_aircraft_title and COMMANDS_FILENAME are written on the SimConnect thread and read on the console threads
static std::mutex g_mapSelectionMutex;
static std::string get_current_aircraft_title() {
    std::lock_guard<std::mutex> lock(g_mapSelectionMutex);
    return g_current_aircraft_title;
}
static void set_current_aircraft_title(const std::string& title) {
    std::lock_guard<std::mutex> lock(g_mapSelectionMutex);
    g_current_aircraft_title = title;
}
static std::string get_commands_filename() {
    std::lock_guard<std::mutex> lock(g_mapSelectionMutex);
    return COMMANDS_FILENAME;
}
static void set_commands_filename(const std::string& filename) {
    std::lock_guard<std::mutex> lock(g_mapSelectionMutex);
    COMMANDS_FILENAME = filename;
}

// Sets g_interactive_prompt_active for as long as it lives, so the global hotkeys (S, M, 0-4)
// don't fire while the user is typing an answer. Restores the previous value on every exit path.
class InteractivePromptGuard {
public:
    InteractivePromptGuard() : previous_(g_interactive_prompt_active.exchange(true)) {}
    ~InteractivePromptGuard() { g_interactive_prompt_active = previous_; }
    InteractivePromptGuard(const InteractivePromptGuard&) = delete;
    InteractivePromptGuard& operator=(const InteractivePromptGuard&) = delete;
private:
    bool previous_;
};

// One line of the command map
struct MapEntry {
    std::string command;
    bool fast = false; // Line ends in the "fast" flag: fast-turn acceleration and bounce filter on
};
// Structure for the commands: Key (e.g. "PFD_C0") -> Command
using CommandMap = std::unordered_map<std::string, MapEntry>;
// The active command map. load_command_map() (SimConnect/console threads) builds a new map and swaps it in,
// while on_packet() (BLE threads) reads it - so it's published as an immutable snapshot under a mutex.
static std::mutex g_commandMapMutex;
static std::shared_ptr<const CommandMap> g_commandMaps = std::make_shared<const CommandMap>();

static std::shared_ptr<const CommandMap> get_command_map() {
    std::lock_guard<std::mutex> lock(g_commandMapMutex);
    return g_commandMaps;
}

// Long press tracking, one state per device (MAC), so holding buttons on two bezels doesn't interfere.
// Written by BLE callback threads and read by the long-press timer threads, so guarded by g_longPressMutex.
struct LongPressState {
    bool active = false;
    int token = 0;              // Incremented on every press/release; a timer only fires if its token is still current
    uint8_t byte = 0;           // Which byte is being held
    std::string short_cmd;      // To execute if released early (can be empty if only _L is configured)
    std::string role;           // To use for logging
};
static std::mutex g_longPressMutex;
static std::unordered_map<std::string, LongPressState> g_longPress; // Key: device MAC

// Stores the active Bluetooth connections to send commands (such as lights)
static std::map<std::string, SimpleBLE::Peripheral> g_activePeripherals;
// Backlight byte chosen for the bezels (config default or the 0-4 keys); restored after an identify-flash
// and when the simulator connects again
static std::atomic<uint8_t> g_currentBrightness{0x00};
// Set by the SimPing heartbeat: is the simulator (WASM module) connected? The backlights are off while it isn't.
static std::atomic<bool> g_simConnected{false};

// The backlight byte the bezels should show right now: the chosen brightness, or OFF while the sim isn't connected
static uint8_t backlight_target() {
    return g_simConnected ? g_currentBrightness.load() : level_to_brightness_byte(0);
}

static WASMIF* wasmPtr = nullptr;

// Buffer for WASM commands for the Sim
static std::array<char, MAX_CALC_CODE_SIZE> ccode{};

nlohmann::json g_master_config_json; // Global holder so we can rewrite aircraft updates without wiping comments
void save_master_config(); // Forward declaration
void save_known_devices(); // Forward declaration
bool load_command_map(const std::string& filename); // Forward declaration
void update_last_session_snapshot(); // Forward declaration
static void play_toggle_beep(bool is_swapped, int count = 1, bool is_long = false); // Forward declaration
static void play_gggd_sequence(); // Forward declaration

// --- NATIVE SIMCONNECT FOR A-VARS ---
#include <SimConnect.h>
HANDLE g_hSimConnectNative = NULL;

// Simulator reconnect requests (see #55):
// - g_request_native_reset: the native SimConnect thread closes its connection and opens a new one
//   (set on SIMCONNECT_RECV_ID_QUIT, or by the user with R).
// - g_request_wasm_restart: the heartbeat thread stops the FSUIPC WAPI connection and starts it again.
//   WAPI only notices a lost sim when MSFS sends QUIT; after an unclean exit (crash, hang, killed) it would
//   keep reporting isRunning() forever. So whenever the native connection is lost, WAPI is restarted too.
std::atomic<bool> g_request_native_reset{false};
std::atomic<bool> g_request_wasm_restart{false};
enum DATA_DEFINE_ID { DEFINITION_AIRCRAFT_TITLE = 1, DEFINITION_ORBIT_DATA = 2 };
// REQUEST_AIRCRAFT_TITLE_AUTO: re-query after an "aircraft loaded"/"flight started" event; ignored if the title didn't change
enum DATA_REQUEST_ID { REQUEST_AIRCRAFT_TITLE = 1, REQUEST_ORBIT_DATA = 2, REQUEST_AIRCRAFT_TITLE_AUTO = 3 };
enum EVENT_ID { EVENT_SIM_RATE_INCR = 1, EVENT_SIM_RATE_DECR = 2, EVENT_AIRCRAFT_LOADED = 3, EVENT_SIM_START = 4 };

struct AircraftData {
    char title[256];
};

#pragma pack(push, 1) // Ensure no padding is added so SimConnect bytes match exactly
struct OrbitData {
    int32_t autopilot_master;
    int32_t autopilot_hdg_lock;
    double plane_latitude;     // Degrees
    double plane_longitude;    // Degrees
    double heading_true;       // Degrees
    double heading_magnetic;   // Degrees
    int32_t sim_on_ground;
    double flaps_left_percent;
    double radio_altitude;
    double velocity_body_z;
    double vertical_speed;
    int32_t simulation_rate;
};
#pragma pack(pop)

// Global storage for the latest fetched orbit data
static std::mutex g_orbitDataMutex;
static OrbitData g_latestOrbitData = {};

// Great-circle distance (NM) and initial true bearing (degrees, 0-360) from point 1 to point 2
static void distance_and_bearing(double lat1_deg, double lon1_deg, double lat2_deg, double lon2_deg,
                                 double& out_distance_nm, double& out_bearing_true_deg) {
    constexpr double PI = 3.14159265358979323846;
    constexpr double DEG2RAD = PI / 180.0;
    constexpr double EARTH_RADIUS_NM = 3440.065;

    double lat1 = lat1_deg * DEG2RAD, lat2 = lat2_deg * DEG2RAD;
    double dlat = lat2 - lat1;
    double dlon = (lon2_deg - lon1_deg) * DEG2RAD;

    double a = std::sin(dlat / 2) * std::sin(dlat / 2) +
               std::cos(lat1) * std::cos(lat2) * std::sin(dlon / 2) * std::sin(dlon / 2);
    out_distance_nm = 2.0 * EARTH_RADIUS_NM * std::atan2(std::sqrt(a), std::sqrt(1.0 - a));

    double y = std::sin(dlon) * std::cos(lat2);
    double x = std::cos(lat1) * std::sin(lat2) - std::sin(lat1) * std::cos(lat2) * std::cos(dlon);
    out_bearing_true_deg = std::fmod(std::atan2(y, x) / DEG2RAD + 360.0, 360.0);
}
static std::atomic<bool> g_orbitDataReady{false};

// --- SIM RATE CONTROLLER LOGIC ---
struct SimRateControlConfig {
    bool enabled = true;
    char activation_hotkey = 'x';
    int sampling_interval_ms = 100;
    size_t window_size = 15;
    double deadband_threshold = 1.5;
    double trend_damping_ratio = 0.7;
    int cooldown_downshift_ms = 2000;
    int cooldown_rearm_upshift_ms = 20000;
    int cooldown_evaluation_delay_ms = 3500;
    bool console_telemetry_logging = true;
};

class SimRateController {
private:
    SimRateControlConfig config;
    std::vector<double> rolling_array;
    size_t array_index = 0;
    std::atomic<bool> system_active{false};

    // Used by the telemetry thread, the console thread and BLE threads: all state below is guarded by mtx
    // (system_active and current_sim_rate are atomics, because the reset thread in deactivate reads them unlocked)
    std::mutex mtx;
    
    enum State { STABLE, UNSTABLE };
    State current_state = STABLE;
    
    double last_peak_amplitude = 0.0;
    std::atomic<int> current_sim_rate{1};
    
    using time_point = std::chrono::steady_clock::time_point;
    time_point last_downshift_time;
    time_point last_unstable_time;
    time_point last_upshift_time;
    bool in_downshift_cooldown = false;
    
    // Latency locks
    bool waiting_for_upshift_ack = false;
    int expected_sim_rate_after_upshift = 1;

    double getPeakAmplitude() const {
        double peak = 0.0;
        for (double val : rolling_array) {
            peak = std::max(peak, std::abs(val));
        }
        return peak;
    }

    bool isBouncing() const {
        bool has_positive = false;
        bool has_negative = false;
        for (double val : rolling_array) {
            if (val > 0.0) has_positive = true;
            if (val < 0.0) has_negative = true;
        }
        return has_positive && has_negative;
    }

    void downshiftSimRate() {
        if (current_sim_rate > 1) { // Block downshift if rate is already 1x or below (0x)
            last_peak_amplitude = getPeakAmplitude();
            last_downshift_time = std::chrono::steady_clock::now();
            in_downshift_cooldown = true;
            
            if (g_hSimConnectNative) {
                SimConnect_TransmitClientEvent(g_hSimConnectNative, SIMCONNECT_OBJECT_ID_USER, EVENT_SIM_RATE_DECR, 0, SIMCONNECT_GROUP_PRIORITY_HIGHEST, SIMCONNECT_EVENT_FLAG_GROUPID_IS_PRIORITY);
            }
        }
    }

    void upshiftSimRate() {
        if (waiting_for_upshift_ack) {
            return; // Hard lock: block entirely until previous request resolves
        }
        
        if (current_sim_rate < 16) {
            auto now = std::chrono::steady_clock::now();
            auto elapsed_upshift_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_upshift_time).count();
            
            // Double fail-safe gate to absolutely guarantee no multi-fires
            if (elapsed_upshift_ms >= config.cooldown_rearm_upshift_ms) {
                last_upshift_time = now; // Instantly lock out the next 20 seconds
                waiting_for_upshift_ack = true; // Lock out further attempts until the sim responds
                expected_sim_rate_after_upshift = current_sim_rate * 2;
                
                if (g_hSimConnectNative) {
                    SimConnect_TransmitClientEvent(g_hSimConnectNative, SIMCONNECT_OBJECT_ID_USER, EVENT_SIM_RATE_INCR, 0, SIMCONNECT_GROUP_PRIORITY_HIGHEST, SIMCONNECT_EVENT_FLAG_GROUPID_IS_PRIORITY);
                }
            }
        }
    }

public:
    SimRateController(const SimRateControlConfig& cfg) : config(cfg) {
        if (config.window_size % 2 == 0) {
            config.window_size += 1; 
        }
        rolling_array.resize(config.window_size, 0.0);
    }

    // Caller must hold mtx
    void deactivate_locked() {
        if (!system_active) return;
        system_active = false;
        std::fill(rolling_array.begin(), rolling_array.end(), 0.0);
        current_state = STABLE;
        in_downshift_cooldown = false;

        std::thread([this]() {
            int attempt = 0;
            while (!system_active && attempt < 20) {
                if (current_sim_rate == 1) {
                    break;
                }
                if (g_hSimConnectNative) {
                    if (current_sim_rate > 1) {
                        SimConnect_TransmitClientEvent(g_hSimConnectNative, SIMCONNECT_OBJECT_ID_USER, EVENT_SIM_RATE_DECR, 0, SIMCONNECT_GROUP_PRIORITY_HIGHEST, SIMCONNECT_EVENT_FLAG_GROUPID_IS_PRIORITY);
                    } else if (current_sim_rate < 1) {
                        SimConnect_TransmitClientEvent(g_hSimConnectNative, SIMCONNECT_OBJECT_ID_USER, EVENT_SIM_RATE_INCR, 0, SIMCONNECT_GROUP_PRIORITY_HIGHEST, SIMCONNECT_EVENT_FLAG_GROUPID_IS_PRIORITY);
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                attempt++;
            }
        }).detach();
    }

    void deactivate() {
        std::lock_guard<std::mutex> lock(mtx);
        deactivate_locked();
    }

    void toggleActive() {
        std::lock_guard<std::mutex> lock(mtx);
        if (system_active) {
             deactivate_locked();
        } else {
             system_active = true;
             // Reset timers to strictly enforce initial waits when (re)activated
             auto now = std::chrono::steady_clock::now();
             last_unstable_time = now;
             last_upshift_time = now;
        }
    }

    bool isActive() const { return system_active; }
    void processTelemetry(double v_speed_fps, int sim_rate) {
        std::lock_guard<std::mutex> lock(mtx);
        current_sim_rate = sim_rate;
        auto now = std::chrono::steady_clock::now();
        
        // Release the network latency lock if the SimRate has caught up
        if (waiting_for_upshift_ack && current_sim_rate >= expected_sim_rate_after_upshift) {
            waiting_for_upshift_ack = false;
        }

        double filtered_y = 0.0;
        if (std::abs(v_speed_fps) >= config.deadband_threshold) {
            filtered_y = v_speed_fps;
        }

        rolling_array[array_index] = filtered_y;
        array_index = (array_index + 1) % config.window_size;

        if (!system_active) return; // Keep array primed, but skip actions
        if (config.enabled == false) return; // Feature globally disabled

        bool bouncing = isBouncing();
        double current_peak = getPeakAmplitude();
        bool is_quiet = (current_peak == 0.0);
        
        // Strict stability: Must have no sign changes AND be within deadband (all 0.0)
        State new_state = is_quiet ? STABLE : UNSTABLE;
        current_state = new_state;

        // CRITICAL: Always keep tracking instability even during bypasses so the 
        // 20-second cooldown timer starts perfectly from the last unquiet moment!
        if (current_state == UNSTABLE) {
            last_unstable_time = now;
        }

        // CRITICAL: Always keep tracking instability even during bypasses so the 
        // 20-second cooldown timer starts perfectly from the last unquiet moment!
        if (new_state == UNSTABLE) {
            last_unstable_time = now;
        }

        std::string action = "NONE";
        
        auto elapsed_since_last_upshift = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_upshift_time).count();
        if (waiting_for_upshift_ack) {
            action = "AWAITING SIM ACK";
        }
        else if (elapsed_since_last_upshift < config.cooldown_evaluation_delay_ms) {
            // Suspend telemetry evaluations completely to let physics settle
            // Bypasses all downshift and upshift evaluations strictly
            action = "SETTLING EVAL DELAY";
        }
        else if (in_downshift_cooldown) {
            auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_downshift_time).count();
            if (elapsed_ms >= config.cooldown_downshift_ms) {
                in_downshift_cooldown = false;
                
                double new_peak = getPeakAmplitude();
                if (new_peak >= (last_peak_amplitude * config.trend_damping_ratio)) {
                    if (current_sim_rate > 1) { // Apply floor safety here too
                        downshiftSimRate();
                        action = "DOWNSHIFT (SUSTAINED)";
                    } else {
                        action = "FLOOR (AT 1X)";
                    }
                } else {
                    action = "HOLD (DECAYING)";
                }
            } else {
                action = "COOLDOWN";
            }
        } 
        else {
            if (new_state == UNSTABLE && current_sim_rate > 1) {
                // If the instability is purely sustained/constant extreme vertical speed but not bouncing,
                // we might want to still step down or treat it as unstable
                downshiftSimRate();
                action = "INITIAL DOWNSHIFT";
            } 
            else if (new_state == UNSTABLE && current_sim_rate <= 1) {
                // Instability detected but we are already at the floor
                action = "FLOOR (AT 1X)";
            }
            else if (new_state == STABLE) {
                auto stable_duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_unstable_time).count();
                // Instead of relying purely on current_state == STABLE which can flip in 100ms, use the strict time-differential since last upshift.
                if (stable_duration_ms >= config.cooldown_rearm_upshift_ms &&
                    elapsed_since_last_upshift >= config.cooldown_rearm_upshift_ms) {
                    
                    if (current_sim_rate < 16) {
                        upshiftSimRate();
                        action = "UPSHIFT";
                    }
                }
            }
        }
        
        current_state = new_state;

        if (config.console_telemetry_logging) {
            std::lock_guard<std::mutex> lock(g_consoleMutex);
            std::string state_str_display = (current_state == UNSTABLE) ? (bouncing ? "BOUNCING " : "UNSTABLE ") : "STABLE   ";
            std::cout << "[" << std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() << "] "
                      << "| SimRate: " << current_sim_rate.load() << "x "
                      << "| Raw_Y: " << std::fixed << std::setprecision(2) << std::showpos << v_speed_fps << std::noshowpos
                      << " | Filtered_Y: " << std::showpos << filtered_y << std::noshowpos
                      << " | Array_State: " << state_str_display
                      << " | Peak_Amp: " << current_peak
                      << " | Action: " << action 
                      << "\r" << std::flush;
        }
    }
};

static SimRateControlConfig g_simRateConfig;
static SimRateController* g_simRateController = nullptr;
// ---------------------------------

static std::vector<std::string> tokenize_string(const std::string& str) {
    std::vector<std::string> tokens;
    std::string current_token;
    for (char c : str) {
        if (std::isalnum(static_cast<unsigned char>(c))) {
            current_token += std::tolower(static_cast<unsigned char>(c));
        } else if (!current_token.empty()) {
            tokens.push_back(current_token);
            current_token.clear();
        }
    }
    if (!current_token.empty()) {
        tokens.push_back(current_token);
    }
    return tokens;
}

static int calculate_similarity_score(const std::string& str1, const std::string& str2) {
    auto tokens1 = tokenize_string(str1);
    auto tokens2 = tokenize_string(str2);
    
    std::unordered_set<std::string> set1(tokens1.begin(), tokens1.end());
    int score = 0;
    for (const auto& t : tokens2) {
        if (set1.count(t)) {
            score++;
        }
    }
    return score;
}

static std::string suggest_map_for_title(const std::string& newTitle, std::string& outSimilarAircraft) {
    std::string best_map_id = g_settings.default_map_id;
    int highest_score = 0;
    std::string best_last_used = "";

    outSimilarAircraft = "";

    for (const auto& [title, entry] : g_settings.aircraft_history) {
        int score = calculate_similarity_score(newTitle, title);
        if (score > highest_score || (score == highest_score && score > 0 && entry.last_used > best_last_used)) {
            highest_score = score;
            best_map_id = entry.map_id;
            best_last_used = entry.last_used;
            outSimilarAircraft = title;
        }
    }

    // fallback to default if no useful match
    if (highest_score == 0) {
        outSimilarAircraft = "";
        best_map_id = g_settings.default_map_id;
    }
    return best_map_id;
}

void CALLBACK MyNativeDispatchProc(SIMCONNECT_RECV* pData, DWORD cbData, void* pContext) {
    switch (pData->dwID) {
        case SIMCONNECT_RECV_ID_SIMOBJECT_DATA: {
            SIMCONNECT_RECV_SIMOBJECT_DATA* pObjData = (SIMCONNECT_RECV_SIMOBJECT_DATA*)pData;
            if (pObjData->dwRequestID == REQUEST_AIRCRAFT_TITLE || pObjData->dwRequestID == REQUEST_AIRCRAFT_TITLE_AUTO) {
                AircraftData* pAircraftData = (AircraftData*)&pObjData->dwData;
                std::string title = pAircraftData->title;
                // Automatic re-query after a sim event: nothing to do if it's still the same aircraft
                if (pObjData->dwRequestID == REQUEST_AIRCRAFT_TITLE_AUTO && title == get_current_aircraft_title()) {
                    break;
                }
                set_current_aircraft_title(title);
                std::string map_id = g_settings.default_map_id;

                bool is_new_aircraft = false;
                auto it = g_settings.aircraft_history.find(title);
                if (it != g_settings.aircraft_history.end()) {
                    map_id = it->second.map_id;
                } else {
                    is_new_aircraft = true;
                }

                if (is_new_aircraft) {
                    // Start interactive suggestion process
                    std::string similar_title;
                    std::string suggested_map = suggest_map_for_title(title, similar_title);
                    
                    {
                        std::lock_guard<std::mutex> lock(g_pending_aircraft_mutex);
                        g_pending_new_aircraft = title;
                        g_suggested_map_id = suggested_map;
                    }
                    
                    {
                        std::lock_guard<std::mutex> lock(g_consoleMutex);
                        std::cout << "\n[SIMCONNECT] Newly discovered Aircraft: " << title;
                        std::cout << "\n[SIMCONNECT] Waiting for user input via console...\n";
                    }
                    
                    // Temporarily load suggested map or default so it's not entirely empty
                    auto map_it = g_settings.map_definitions.find(suggested_map);
                    if (map_it != g_settings.map_definitions.end()) {
                        set_commands_filename(map_it->second);
                        load_command_map(map_it->second);
                    }
                } else {
                    // Normal known aircraft update path
                    // Update timestamp
                    auto now = std::chrono::system_clock::now();
                    std::time_t now_c = std::chrono::system_clock::to_time_t(now);
                    std::tm bt{};
                    localtime_s(&bt, &now_c);
                    std::stringstream ss;
                    ss << std::put_time(&bt, "%Y-%m-%dT%H:%M:%S");
                    
                    g_settings.aircraft_history[title] = {map_id, ss.str()};
                    save_master_config(); // Save right away

                    // Match with map filenames
                    auto map_it = g_settings.map_definitions.find(map_id);
                    if (map_it != g_settings.map_definitions.end()) {
                        set_commands_filename(map_it->second);
                    }

                    {
                        std::lock_guard<std::mutex> lock(g_consoleMutex);
                        std::cout << "\n[SIMCONNECT] Currently used Aircraft: " << title;
                        std::cout << "\n[SIMCONNECT] Auto loaded Map ID: " << map_id << " (" << get_commands_filename() << ")\n";
                        std::cout << "PRESS 'M' TO RELOAD MAP | 'R' TO RECONNECT | 'S' TO SWAP ROLES | 'L' TO ASSIGN ROLES | '?' FOR AIRCRAFT | 'Q' TO QUIT" << std::endl;
                    }
                    
                    load_command_map(get_commands_filename());
                }
            } else if (pObjData->dwRequestID == REQUEST_ORBIT_DATA) {
                OrbitData* pOrbitData = (OrbitData*)&pObjData->dwData;
                {
                    // Only hold the mutex while copying, so the SimRate telemetry thread is never blocked by the logic below
                    std::lock_guard<std::mutex> lock(g_orbitDataMutex);
                    g_latestOrbitData = *pOrbitData;
                    g_orbitDataReady = true;
                }
                {
                    // Output debug logs as requested
                    auto t = std::time(nullptr);
                    std::tm tm{};
                    localtime_s(&tm, &t);
                    std::ostringstream oss;
                    oss << std::put_time(&tm, "%H:%M:%S");
                    std::string timestamp = oss.str();

                    // Distance and bearing from the aircraft to the orbit center (the point where the orbit was engaged)
                    double orbit_distance_nm = 0.0;
                    double orbit_bearing_true = 0.0;
                    if (g_orbit_active) {
                        distance_and_bearing(pOrbitData->plane_latitude, pOrbitData->plane_longitude,
                                             g_orbit_center_lat, g_orbit_center_lon,
                                             orbit_distance_nm, orbit_bearing_true);
                    }
                    bool dist_above_orbit = (orbit_distance_nm > g_settings.orbitRadius);

                    // --- GGGD Alarm Logic ---
                    if (g_settings.refuel_reminder) {
                        // Rule A: Airborne Armed Reset (Anti-Spam Filter)
                        // Rearm the alarms only when at a safe altitude AND the aircraft is clean (flaps retracted)
                        if (pOrbitData->radio_altitude > 500.0 && pOrbitData->flaps_left_percent < 5.0) {
                            g_air_alarm_triggered = false;
                            g_ground_alarm_triggered = false;
                        }

                        // Rule B: In-Air Approach Trigger (Primary Alarm)
                        if (pOrbitData->flaps_left_percent > 95.0 && pOrbitData->sim_on_ground == 0) {
                            if (!g_air_alarm_triggered) {
                                play_gggd_sequence();
                                g_air_alarm_triggered = true;
                            }
                        }

                        // Rule C: On-Ground Failsafe Trigger (Secondary Alarm)
                        if (pOrbitData->sim_on_ground == 1 && std::abs(pOrbitData->velocity_body_z) < 0.1 && pOrbitData->flaps_left_percent < 5.0) {
                            if (!g_ground_alarm_triggered && g_air_alarm_triggered) {
                                play_gggd_sequence();
                                g_ground_alarm_triggered = true;
                            }
                        }
                    }
                    // ------------------------

                    // This data is polled ~10x per second (for the SimRate controller), so only print the status
                    // while an orbit is flying, and then at most once per second
                    static auto s_last_orbit_print = std::chrono::steady_clock::time_point{};
                    auto print_now = std::chrono::steady_clock::now();
                    if (g_print_commands_to_console && g_orbit_active && print_now - s_last_orbit_print >= std::chrono::seconds(1)) {
                        s_last_orbit_print = print_now;
                        std::cout << "[" << timestamp << "] [ORBIT] AP_MASTER=" << pOrbitData->autopilot_master 
                                  << " | AP_HDG=" << pOrbitData->autopilot_hdg_lock
                                  << " | DIST=" << orbit_distance_nm 
                                  << " | BRG(T)=" << orbit_bearing_true 
                                  << " | >" << g_settings.orbitRadius << "NM=" << (dist_above_orbit ? "true" : "false") << std::endl;
                    }

                    if (g_orbit_evaluation_pending) {
                        g_orbit_evaluation_pending = false;
                        if (pOrbitData->autopilot_master == 0) {
                            play_toggle_beep(false, 1, true);
                            std::cout << "\n[SYSTEM] Cannot engage Orbit Function: Autopilot is OFF." << std::endl;
                        } else if (pOrbitData->autopilot_hdg_lock == 0) {
                            play_toggle_beep(false, 1, true);
                            std::cout << "\n[SYSTEM] Cannot engage Orbit Function: Autopilot HDG mode is disabled." << std::endl;
                        } else {
                            // Orbit around the current position
                            g_orbit_center_lat = pOrbitData->plane_latitude;
                            g_orbit_center_lon = pOrbitData->plane_longitude;
                            g_orbit_active = true;
                            play_toggle_beep(g_orbit_active);
                            std::cout << "\n[SYSTEM] Orbit Function successfully engaged! (ON)" << std::endl;
                        }
                    } else if (g_orbit_active) {
                        if (pOrbitData->autopilot_master == 0) {
                            g_orbit_active = false;
                            play_toggle_beep(g_orbit_active, 3);
                            std::cout << "\n[SYSTEM] AFK Orbit Function disengaged: Autopilot was turned OFF." << std::endl;
                        } else if (pOrbitData->autopilot_hdg_lock == 0) {
                            g_orbit_active = false;
                            play_toggle_beep(g_orbit_active, 3);
                            std::cout << "\n[SYSTEM] AFK Orbit Function disengaged: Autopilot HDG mode was disabled." << std::endl;
                        } else {
                            double correction = dist_above_orbit ? g_settings.orbitHeadingCorrectionFar : g_settings.orbitHeadingCorrectionNear;
                            // The heading bug is magnetic: convert the true bearing using the current magnetic variation
                            double magnetic_variation = pOrbitData->heading_true - pOrbitData->heading_magnetic;
                            if (magnetic_variation > 180.0) magnetic_variation -= 360.0;   // e.g. true 2 / mag 358
                            if (magnetic_variation < -180.0) magnetic_variation += 360.0;
                            double bearing_magnetic = orbit_bearing_true - magnetic_variation;
                            double target_heading = bearing_magnetic + correction;
                            target_heading = std::fmod((target_heading + 360.0), 360.0);
                            if (target_heading < 0.0) target_heading += 360.0;
                            
                            int rounded_heading = static_cast<int>(std::round(target_heading));
                            
                            // Only print when the heading actually changes (it's re-sent ~10x per second)
                            static int s_last_printed_heading = -1;
                            if (g_print_commands_to_console && rounded_heading != s_last_printed_heading) {
                                s_last_printed_heading = rounded_heading;
                                std::cout << "[" << timestamp << "] [ORBIT] -> New HDG: " << rounded_heading << " (Correction: +" << correction << "\370)" << std::endl;
                            }

                            if (wasmPtr && wasmPtr->isRunning()) {
                                char code[128];
                                snprintf(code, sizeof(code), "%d (>K:HEADING_BUG_SET)", rounded_heading);
                                wasmPtr->executeCalclatorCode(code);
                            }
                        }
                    }
                }
            }
            break;
        }
        case SIMCONNECT_RECV_ID_EVENT_FILENAME:   // "AircraftLoaded" (comes with the .air file name)
        case SIMCONNECT_RECV_ID_EVENT: {          // "SimStart" (a flight was loaded and is starting)
            SIMCONNECT_RECV_EVENT* pEvent = (SIMCONNECT_RECV_EVENT*)pData;
            if (pEvent->uEventID == EVENT_AIRCRAFT_LOADED || pEvent->uEventID == EVENT_SIM_START) {
                // The user aircraft may have changed (e.g. career mode: the menu aircraft is replaced by the flight's
                // aircraft). Ask again - but only after setup; the initial check after setup covers the time before.
                if (g_discoveryFinished && g_hSimConnectNative) {
                    SimConnect_RequestDataOnSimObject(g_hSimConnectNative, REQUEST_AIRCRAFT_TITLE_AUTO, DEFINITION_AIRCRAFT_TITLE, SIMCONNECT_OBJECT_ID_USER, SIMCONNECT_PERIOD_ONCE);
                }
            }
            break;
        }
        case SIMCONNECT_RECV_ID_QUIT: {
            // Don't drop the handle here (we are inside CallDispatch): the native thread closes it properly
            std::cout << "\n[SIMCONNECT] Simulator closed. Waiting for it to start again..." << std::endl;
            g_request_native_reset = true;
            break;
        }
    }
}

class WASMIFGuard {
public:
    explicit WASMIFGuard(WASMIF* p) : p_(p) {}
    ~WASMIFGuard() { if (p_) p_->end(); }
    WASMIFGuard(const WASMIFGuard&) = delete;
    WASMIFGuard& operator=(const WASMIFGuard&) = delete;
private:
    WASMIF* p_;
};


// Forward declarations for various functions
static void interactive_map_selection(const std::string& aircraft_title);
// for the packet handler
// Shared connected-device record
struct ConnectedDevice {
    SimpleBLE::Peripheral p;              // The Bluetooth device
    SimpleBLE::BluetoothUUID service_uuid; // The service (general)
    SimpleBLE::BluetoothUUID char_uuid;    // The characteristic (for light & buttons)
    bool used_indicate;
};

// Runtime context for shutdown across normal path and console-close handler
struct BleRuntime {
    std::mutex m;
    std::atomic_bool shuttingDown{false};
    std::optional<SimpleBLE::Adapter> adapter;
    std::unordered_map<std::string, ConnectedDevice> connected; // mac -> device
};
static BleRuntime g_ble;

// Configuration for Combo 
const std::chrono::milliseconds COMBO_WINDOW(250);
std::atomic<uint8_t> pending_first_key(0x00); 
std::atomic<std::chrono::steady_clock::rep> first_key_time_ticks{0}; // steady_clock ticks of the first combo key (BLE threads)
std::atomic<bool> combo_active_block(false);

// Beep() is synchronous and can take seconds, so all sounds are played one after another on a single
// audio worker thread. Callers (SimConnect callback, BLE callbacks, console) only queue them and never block.
static void enqueue_sound(std::function<void()> sound) {
    static std::mutex queue_mutex;
    static std::condition_variable queue_cv;
    static std::deque<std::function<void()>> queue;
    static std::once_flag worker_started;

    std::call_once(worker_started, []() {
        std::thread([]() {
            while (true) {
                std::function<void()> next;
                {
                    std::unique_lock<std::mutex> lock(queue_mutex);
                    queue_cv.wait(lock, []() { return !queue.empty(); });
                    next = std::move(queue.front());
                    queue.pop_front();
                }
                next(); // Play without holding the lock
            }
        }).detach();
    });

    {
        std::lock_guard<std::mutex> lock(queue_mutex);
        queue.push_back(std::move(sound));
    }
    queue_cv.notify_one();
}

// Beep routine extracted to allow passing the toggle state (queued, returns immediately)
static void play_toggle_beep(bool is_swapped, int count, bool is_long) {
    int duration = is_long ? 900 : 150;
    int frequency = is_swapped ? 800 : 1600;

    enqueue_sound([frequency, duration, count]() {
        for (int i = 0; i < count; ++i) {
            Beep(frequency, duration);
            if (i < count - 1) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
    });
}

static void play_gggd_sequence_blocking();

// GGGD Alarm Audio Sequence (queued, returns immediately)
static void play_gggd_sequence() {
    enqueue_sound(play_gggd_sequence_blocking);
}

static void play_gggd_sequence_blocking() {
    auto play_morse_G = [](int freq) {
        Beep(freq, 350); // Dash
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        Beep(freq, 350); // Dash
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        Beep(freq, 120); // Dot
    };

    auto play_morse_D_modified = [](int freq) {
        Beep(freq, 580); // X-Long Dash
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        Beep(freq, 120); // Dot
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        Beep(freq, 120); // Dot
    };

    // Block 1: "Go"
    play_morse_G(784); // G5
    std::this_thread::sleep_for(std::chrono::milliseconds(250));

    // Block 2: "Get"
    play_morse_G(1175); // D6
    std::this_thread::sleep_for(std::chrono::milliseconds(250));

    // Block 3: "Gas"
    play_morse_G(1047); // C6
    std::this_thread::sleep_for(std::chrono::milliseconds(250));

    // Block 4: "Dude"
    play_morse_D_modified(1047); // C6
}

// Role Switch Helper
static void perform_role_switch(bool play_beep = true) {
    static bool g_role_swapped_state = false;
    g_role_swapped_state = !g_role_swapped_state;

    {
        // Lock the device list so that on_packet does not read it at the same time
        std::lock_guard<std::recursive_mutex> lock(g_devicesMutex);

        // Step 1: Mark intention for ALL active devices (even if temporarly disconnected)
        for (auto& dev : g_knownDevices) {
            if (dev.instrument == "PFD") {
                dev.instrument = "TEMP_MFD";
            } else if (dev.instrument == "MFD") {
                dev.instrument = "TEMP_PFD";
            }
        }

        // Step 2: "Washing" - Finalize all temporary labels
        for (auto& dev : g_knownDevices) {
            if (dev.instrument == "TEMP_MFD") {
                dev.instrument = "MFD";
                std::cout << "[SWITCH] " << dev.ble_name << " [" << dev.address << "] is now MFD" << std::endl;
            } else if (dev.instrument == "TEMP_PFD") {
                dev.instrument = "PFD";
                std::cout << "[SWITCH] " << dev.ble_name << " [" << dev.address << "] is now PFD" << std::endl;
            }
        }
    }

    // Save the new roles explicitly so it's not lost on restart
    save_known_devices();


    // Acoustic feedback & log
    {
        std::lock_guard<std::mutex> lock(g_consoleMutex);
        if (play_beep) {
            play_toggle_beep(g_role_swapped_state);
        }
        std::cout << "[SYSTEM] Role switch performed.\n" << std::endl;
        update_last_session_snapshot(); // Synchronize snapshot for reconnect
    }
}

void on_packet(const SimpleBLE::ByteArray& data, const std::string& address);
// for the fast reconnect function
void trigger_fast_reconnect(bool all_devices);
// for brightness control
static void send_brightness_to_all(uint8_t level, bool remember = true);


// Helper function: Simulates keyboard inputs in the console for pre-assignment
void inject_default_input(const std::string& text) {
    HANDLE hInput = GetStdHandle(STD_INPUT_HANDLE);
    if (hInput == INVALID_HANDLE_VALUE) return;

    for (char c : text) {
        INPUT_RECORD ir[2]; // We send two events: Key down & Key up

        // 1. Press key (Key Down)
        ir[0].EventType = KEY_EVENT;
        ir[0].Event.KeyEvent.bKeyDown = TRUE;
        ir[0].Event.KeyEvent.wRepeatCount = 1;
        ir[0].Event.KeyEvent.wVirtualKeyCode = 0;
        ir[0].Event.KeyEvent.wVirtualScanCode = 0;
        ir[0].Event.KeyEvent.uChar.AsciiChar = c;
        ir[0].Event.KeyEvent.dwControlKeyState = 0;

        // 2. Release key (Key Up)
        ir[1] = ir[0];
        ir[1].Event.KeyEvent.bKeyDown = FALSE;

        DWORD written;
        // We write both events (2) into the buffer
        WriteConsoleInputA(hInput, ir, 2, &written);
    }
}

// Helper function: Trims whitespace
static std::string trim(std::string s) {
    auto isspace2 = [](unsigned char ch){ return std::isspace(ch) != 0; };
    size_t start = 0;
    while (start < s.size() && isspace2(static_cast<unsigned char>(s[start]))) ++start;
    size_t end = s.size();
    while (end > start && isspace2(static_cast<unsigned char>(s[end - 1]))) --end;
    return s.substr(start, end - start);
}

// Helper function: Converts a string to lowercase
static std::string to_lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
    return s;
}

// Rewrites aircraft histories while preserving the rest of the generic JSON config
void save_master_config() {
    if (g_master_config_json.is_null()) return;

    for (const auto& [title, entry] : g_settings.aircraft_history) {
        g_master_config_json["aircraft_history"][title]["map_id"] = entry.map_id;
        g_master_config_json["aircraft_history"][title]["last_used"] = entry.last_used;
    }

    // Ensure SimRateControl block is populated in the JSON output, particularly helpful on first run
    nlohmann::json s_json;
    s_json["enabled"] = g_simRateConfig.enabled;
    s_json["activation_hotkey"] = std::string(1, g_simRateConfig.activation_hotkey);
    s_json["sampling_interval_ms"] = g_simRateConfig.sampling_interval_ms;
    s_json["window_size"] = g_simRateConfig.window_size;
    s_json["deadband_threshold"] = g_simRateConfig.deadband_threshold;
    s_json["trend_damping_ratio"] = g_simRateConfig.trend_damping_ratio;
    s_json["cooldown_downshift_ms"] = g_simRateConfig.cooldown_downshift_ms;
    s_json["cooldown_rearm_upshift_ms"] = g_simRateConfig.cooldown_rearm_upshift_ms;
    s_json["cooldown_evaluation_delay_ms"] = g_simRateConfig.cooldown_evaluation_delay_ms;
    s_json["console_telemetry_logging"] = g_simRateConfig.console_telemetry_logging;
    g_master_config_json["SimRateControl"] = s_json;

    std::ofstream file(config_path(CONFIG_FILENAME));
    if (file.is_open()) {
        file << g_master_config_json.dump(2);
    }
}

// Loads the Master Config with general settings (e.g. file paths etc.)
bool load_master_config(const std::string& filename) {
    try {
        std::ifstream file(config_path(filename));
        if (!file.is_open()) {
            std::cerr << "[ERROR] Master config not found: " << config_path(filename).u8string() << std::endl;
            return false;
        }

        nlohmann::json j;
        file >> j;
        g_master_config_json = j;

        // Apply file paths from 'general' section
        if (j.contains("general")) {
            std::string temp_device = j["general"].value("device_map_file", "");
            if (!temp_device.empty()) {
                g_settings.device_map_file = temp_device;
                KNOWN_DEVICES_FILENAME = temp_device; // Update global default
            }

            g_settings.default_map_id = j["general"].value("default_map_id", "std_g1000");
            g_settings.refuel_reminder = j["general"].value("refuel_reminder", false);
        }

        // Apply SimRateControl from config
        if (j.contains("SimRateControl")) {
            auto& s_json = j["SimRateControl"];
            g_simRateConfig.enabled = s_json.value("enabled", true);
            
            std::string hotkey_str = s_json.value("activation_hotkey", "x");
            if (!hotkey_str.empty()) g_simRateConfig.activation_hotkey = std::tolower(hotkey_str[0]);
            
            g_simRateConfig.sampling_interval_ms = s_json.value("sampling_interval_ms", 100);
            g_simRateConfig.window_size = s_json.value("window_size", 15);
            g_simRateConfig.deadband_threshold = s_json.value("deadband_threshold", 1.5);
            g_simRateConfig.trend_damping_ratio = s_json.value("trend_damping_ratio", 0.7);
            g_simRateConfig.cooldown_downshift_ms = s_json.value("cooldown_downshift_ms", 2000);
            g_simRateConfig.cooldown_rearm_upshift_ms = s_json.value("cooldown_rearm_upshift_ms", 20000);
            g_simRateConfig.cooldown_evaluation_delay_ms = s_json.value("cooldown_evaluation_delay_ms", 2000);
            g_simRateConfig.console_telemetry_logging = s_json.value("console_telemetry_logging", true);
        } else {
            // Write defaults to global JSON so it gets persisted next time save_master_config is called
            nlohmann::json s_json;
            s_json["enabled"] = g_simRateConfig.enabled;
            s_json["activation_hotkey"] = std::string(1, g_simRateConfig.activation_hotkey);
            s_json["sampling_interval_ms"] = g_simRateConfig.sampling_interval_ms;
            s_json["window_size"] = g_simRateConfig.window_size;
            s_json["deadband_threshold"] = g_simRateConfig.deadband_threshold;
            s_json["trend_damping_ratio"] = g_simRateConfig.trend_damping_ratio;
            s_json["cooldown_downshift_ms"] = g_simRateConfig.cooldown_downshift_ms;
            s_json["cooldown_rearm_upshift_ms"] = g_simRateConfig.cooldown_rearm_upshift_ms;
            s_json["cooldown_evaluation_delay_ms"] = g_simRateConfig.cooldown_evaluation_delay_ms;
            s_json["console_telemetry_logging"] = g_simRateConfig.console_telemetry_logging;
            
            g_master_config_json["SimRateControl"] = s_json;
            // Optionally force an immediate save here: save_master_config(); 
        }
        
        // Apply maps dictionary
        g_settings.map_definitions.clear();
        g_settings.map_names.clear();
        if (j.contains("maps") && j["maps"].is_array()) {
            for (const auto& item : j["maps"]) {
                std::string id = item.value("id", "");
                std::string filepath = item.value("file", "");
                std::string mapName = item.value("name", id);
                if (!id.empty() && !filepath.empty()) {
                    g_settings.map_definitions[id] = filepath;
                    g_settings.map_names[id] = mapName;
                }
            }
        }
        
        // Apply aircraft history
        g_settings.aircraft_history.clear();
        if (j.contains("aircraft_history")) {
            for (auto& el : j["aircraft_history"].items()) {
                g_settings.aircraft_history[el.key()] = {
                    el.value().value("map_id", g_settings.default_map_id),
                    el.value().value("last_used", "")
                };
            }
        }

        // Apply UUIDs from the 'SHB1000' section
        if (j.contains("devices") && j["devices"].contains("SHB1000")) {
            auto& shb = j["devices"]["SHB1000"];
            g_settings.characteristicUUID = shb.value("characteristicUUID", "");
            g_settings.lightBrightnessCharacteristicUUID = shb.value("lightBrightnessCharacteristicUUID", "");
            g_settings.defaultBrightness = level_to_brightness_byte(shb.value("defaultBrightness", 4));
            g_currentBrightness = g_settings.defaultBrightness; // Until something else is sent
            
            // Load values for brisk / fast turning (if present in config, otherwise fallback)
            g_settings.fastTurnSensitivity1 = shb.value("fastTurnSensitivity1", g_settings.fastTurnSensitivity1);
            g_settings.fastTurnSensitivity2 = shb.value("fastTurnSensitivity2", g_settings.fastTurnSensitivity2);
            g_settings.fastTurnIncrements1 = shb.value("fastTurnIncrements1", g_settings.fastTurnIncrements1);
            g_settings.fastTurnIncrements2 = shb.value("fastTurnIncrements2", g_settings.fastTurnIncrements2);
            g_settings.newTurnPause = shb.value("newTurnPause", g_settings.newTurnPause);
            g_settings.bounceMaxClicks = shb.value("bounceMaxClicks", g_settings.bounceMaxClicks);
            g_settings.bounceWindowMs = shb.value("bounceWindowMs", g_settings.bounceWindowMs);
            g_settings.stepSpacingMs = shb.value("stepSpacingMs", g_settings.stepSpacingMs);
            
            g_settings.orbitRadius = shb.value("orbitRadius", g_settings.orbitRadius);
            g_settings.orbitHeadingCorrectionFar = shb.value("orbitHeadingCorrectionFar", g_settings.orbitHeadingCorrectionFar);
            g_settings.orbitHeadingCorrectionNear = shb.value("orbitHeadingCorrectionNear", g_settings.orbitHeadingCorrectionNear);
            g_settings.longPressDelayMs = shb.value("longPressDelayMs", g_settings.longPressDelayMs);
        }

        std::cout << "[OK] Master config loaded."<< std::endl;
        std::cout << "[INFO] Device config: " << g_settings.device_map_file << std::endl;
        return true;

    } catch (const nlohmann::json::parse_error& e) {
        std::cerr << "[CRITICAL] JSON parse error in " << filename << ": " << e.what() << std::endl;
        return false;
    }
}

// Convert input to canonical MAC "aa:bb:cc:dd:ee:ff" (lowercase).
// Accepts formats like "AA:BB:CC:DD:EE:FF", "aa-bb-cc-dd-ee-ff", or "AABBCCDDEEFF".
static void canonicalize_mac(const std::string& raw, std::string& out) {
    out = to_lower(raw);
    out.erase(std::remove(out.begin(), out.end(), ':'), out.end());
    out.erase(std::remove(out.begin(), out.end(), '-'), out.end());
    out = trim(out);
}

// Loads the known devices from the JSON file to facilitate connection and role assignment
bool load_known_devices(const std::string& filename) {
    std::ifstream file(config_path(filename));
    if (!file.is_open()) return false;

    try {
        json j;
        file >> j;

        std::vector<HardwareDevice> loaded;
        for (const auto& item : j["devices"]) {
            loaded.push_back(item.get<HardwareDevice>());
        }
        std::lock_guard<std::recursive_mutex> lock(g_devicesMutex);
        g_knownDevices = std::move(loaded);
    } catch (json::parse_error& e) {
        std::cerr << "JSON Error: " << e.what() << std::endl;
        return false;
    }
    return true;
}

// Loads the command mapping from the config file to translate button/dial codes to sim commands
bool load_command_map(const std::string& filename) {
    std::ifstream file(config_path(filename));
    std::string line;

    if (!file.is_open()) {
        std::cerr << "Error: Could not open " << filename << "!" << std::endl;
        return false;
    }

    // Parse into a new map; the current one stays in use until the new one is complete
    auto newMap = std::make_shared<CommandMap>();

    while (std::getline(file, line)) {
        // Ignore comments and empty lines
        if (line.empty() || line[0] == '#' || line[0] == ';' || line[0] == '[') continue; // Also ignore header lines in the new format if any remain

        // Parse command lines (Format: PFD_4A = "Command")
        size_t delimiter = line.find('=');
        if (delimiter != std::string::npos) {
            std::string keyStr = line.substr(0, delimiter);
            std::string command = line.substr(delimiter + 1);

            // 1. Helper function for trimming (remove spaces front/back)
            auto trim = [](std::string& s) {
                size_t first = s.find_first_not_of(" \t\r\n");
                if (first == std::string::npos) { s = ""; return; }
                size_t last = s.find_last_not_of(" \t\r\n");
                s = s.substr(first, (last - first + 1));
            };

            trim(keyStr);
            trim(command);

            // Convert key to upper case for case-insensitive lookup
            std::transform(keyStr.begin(), keyStr.end(), keyStr.begin(),
                [](unsigned char c){ return std::toupper(c); });

            // 2. Remove quotes, if present. Flags may follow the closing quote, e.g.
            //    PFD_44 = "(>K:HEADING_BUG_INC)" fast
            bool quoted = false;
            bool fast = false;
            if (command.size() >= 2 && command.front() == '"') {
                size_t closing = command.find('"', 1);
                if (closing != std::string::npos) {
                    std::string flags = command.substr(closing + 1);
                    command = command.substr(1, closing - 1);
                    trim(command); // In case there were still spaces inside the quotes
                    quoted = true;

                    size_t comment = flags.find('#');
                    if (comment != std::string::npos) flags = flags.substr(0, comment);
                    std::istringstream flagStream(flags);
                    std::string flag;
                    while (flagStream >> flag) {
                        if (to_lower(flag) == "fast") {
                            fast = true;
                        } else {
                            std::cerr << "[WARNING] " << filename << ": unknown flag '" << flag << "' on " << keyStr
                                      << " (expected: fast) - ignored." << std::endl;
                        }
                    }
                }
            }

            // An unquoted "unassigned" placeholder means "no mapping" - don't send it to the sim
            if (!quoted && to_lower(command) == "unassigned") {
                continue;
            }
            
            // 3. Save into the map
            // We use the full string as key, e.g. "PFD_C0" or "PFD_C0_L"
            if (!keyStr.empty() && !command.empty()) {
                (*newMap)[keyStr] = MapEntry{command, fast};
            }
        }
    }
    const size_t entries = newMap->size();
    {
        std::lock_guard<std::mutex> lock(g_commandMapMutex);
        g_commandMaps = std::move(newMap);
    }
    std::cout << "[OK] Command mapping successfully loaded. Entries: " << entries << std::endl;
    return true;
}

// Saves the current known devices (with their roles etc.) into the JSON file
void save_known_devices() {
    // 1. Get and format current time (YYYY-MM-DDTHH:MM:SS)
    auto now = std::chrono::system_clock::now();
    std::time_t now_c = std::chrono::system_clock::to_time_t(now);
    std::tm bt{};
    localtime_s(&bt, &now_c); // Uses the local time of your PC

    std::stringstream ss;
    ss << std::put_time(&bt, "%Y-%m-%dT%H:%M:%S");
    std::string timestamp = ss.str();

    // 2. Build JSON structure
    nlohmann::json j;
    j["devices"] = nlohmann::json::array();

    {
        std::lock_guard<std::recursive_mutex> lock(g_devicesMutex);
        for (const auto& dev : g_knownDevices) {
            j["devices"].push_back(dev);
        }
    }

    // KNOWN_DEVICES_FILENAME is the file the devices were loaded from (device_map_file, or the default if not configured)
    std::ofstream file(config_path(KNOWN_DEVICES_FILENAME));
    if (file.is_open()) {
        file << j.dump(2); // Save with 2 spaces indentation
        std::lock_guard<std::mutex> lock(g_consoleMutex);
        std::cout << "[OK] Current device configuration file (" << KNOWN_DEVICES_FILENAME << ") updated." << std::endl;
    }
}

// Function for a snapshot of the connected devices at the end of the discovery phase
void update_last_session_snapshot() {
    std::cout << "[INFO] Creating a snapshot for fast reconnect:" << std::endl;

    // Copy the connected MACs first (g_activePeripherals is guarded by g_ble.m)
    std::vector<std::string> connectedMacs;
    {
        std::lock_guard<std::mutex> lock(g_ble.m);
        for (auto const& [key, peripheral] : g_activePeripherals) {
            auto& p = const_cast<SimpleBLE::Peripheral&>(peripheral);
            std::string cleanMac;
            canonicalize_mac(p.address(), cleanMac);
            connectedMacs.push_back(cleanMac);
        }
    }

    std::lock_guard<std::recursive_mutex> lock(g_devicesMutex);
    // Keep the bezels already in the snapshot even if they are disconnected right now (e.g. a role swap while one
    // is lost): otherwise a lost bezel would drop out of the snapshot and never be looked for again.
    for (auto const& [role, mac] : lastSessionDevices) {
        if (std::find(connectedMacs.begin(), connectedMacs.end(), mac) == connectedMacs.end()) {
            connectedMacs.push_back(mac);
        }
    }
    lastSessionDevices.clear();
    for (const auto& cleanMac : connectedMacs) {
        // We search for the actual role in the g_knownDevices list,
        std::string realRole = find_role_for_mac(cleanMac); // Here we get "PFD", "MFD" etc.
        if (realRole.empty()) realRole = "Unknown";

        lastSessionDevices[realRole] = cleanMac;
        std::cout << "  -> Role: " << realRole << " | MAC: " << cleanMac << std::endl;
    }
}

// Helper function: Sends commands to the Sim safely with a mutex lock
// in case Bluetooth data arrives faster than SimConnect can process it
static void send_calc_code_safely(const std::string& code) {
    if (!wasmPtr || code.empty() || !wasmPtr->isRunning()) return;
    
    // Use a mutex lock in case Bluetooth data arrives faster than SimConnect processes it
    static std::mutex sendMutex;
    std::lock_guard<std::mutex> lock(sendMutex);

    strncpy_s(ccode.data(), ccode.size(), code.c_str(), _TRUNCATE);
    wasmPtr->executeCalclatorCode(ccode.data());
}

// Sends a command `steps` times, stepSpacingMs apart. MSFS takes every repeat even back to back, but then the
// whole movement lands in one frame (the heading bug jumps); a few ms between steps makes it move like a knob.
static void send_steps(const std::string& code, int steps) {
    for (int i = 0; i < steps; ++i) {
        if (i > 0 && g_settings.stepSpacingMs > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(g_settings.stepSpacingMs));
        }
        send_calc_code_safely(code);
    }
}

// Clears the fast-turn history of one input (guarded, BLE threads)
static void reset_input_history(const std::string& inputKey) {
    std::lock_guard<std::mutex> lock(g_inputTimesMutex);
    last_input_times.erase(inputKey);
}

// Fast-turn acceleration, for map lines marked "fast". Records a packet of `clicks` clicks of one knob direction
// and returns how many steps to send for it.
// Speed is the average time per click over the knob's last few packets - not the packet size: the bezel bunches
// clicks unevenly, so even slow turns arrive in packets of 3-5. The first packet of a turn can't be timed, so it
// counts x1; once a later packet shows the turn is fast, the steps the earlier packets missed are added
// (catch-up), so a fast turn doesn't feel like it ramps up.
struct TurnSteps {
    int steps;      // Total to send: multiplier x clicks + catch_up
    int multiplier; // Steps per click for this packet
    int catch_up;   // Extra steps for earlier packets of this turn
};
static TurnSteps record_fast_turn(const std::string& inputKey, int clicks, std::chrono::steady_clock::time_point now) {
    std::lock_guard<std::mutex> lock(g_inputTimesMutex);
    auto& history = last_input_times[inputKey];

    // A pause longer than newTurnPause starts a new turn
    if (!history.empty() &&
        std::chrono::duration_cast<std::chrono::milliseconds>(now - history.back().time).count() > g_settings.newTurnPause) {
        history.clear();
    }
    history.push_back(TurnPacket{now, clicks, 1});
    if (history.size() > 5) history.pop_front();

    int multiplier = 1;
    if (history.size() >= 2) {
        // The clicks of the first packet in the window arrived before its timestamp, so they don't count
        int later_clicks = 0;
        for (size_t i = 1; i < history.size(); i++) later_clicks += history[i].clicks;
        double avg_ms = std::chrono::duration<double, std::milli>(history.back().time - history.front().time).count()
                      / later_clicks;
        if (avg_ms > 0 && g_settings.fastTurnSensitivity2 > 0 && avg_ms <= g_settings.fastTurnSensitivity2) {
            multiplier = g_settings.fastTurnIncrements2;
        } else if (avg_ms > 0 && g_settings.fastTurnSensitivity1 > 0 && avg_ms <= g_settings.fastTurnSensitivity1) {
            multiplier = g_settings.fastTurnIncrements1;
        }
    }
    history.back().multiplier = multiplier;

    int catch_up = 0;
    for (size_t i = 0; i + 1 < history.size(); i++) {
        if (history[i].multiplier < multiplier) {
            catch_up += (multiplier - history[i].multiplier) * history[i].clicks;
            history[i].multiplier = multiplier;
        }
    }
    return TurnSteps{multiplier * clicks + catch_up, multiplier, catch_up};
}

// Bounce filter, for map lines marked "fast": a few clicks against a knob that is turning fast the other way
// right now are encoder bounce, not a reversal. Knob directions come in pairs (e.g. HDG 0x44 / 0x45), so the
// other direction is byte ^ 1. Only fast lines keep a history, and a multiplier > 1 means that turn is fast.
static bool is_turn_bounce(const std::string& role, uint8_t rawByte, int clicks, std::chrono::steady_clock::time_point now) {
    if (clicks > g_settings.bounceMaxClicks) return false;
    std::lock_guard<std::mutex> lock(g_inputTimesMutex);
    auto it = last_input_times.find(role + "_" + std::to_string(rawByte ^ 1));
    if (it == last_input_times.end() || it->second.empty()) return false;
    const TurnPacket& last = it->second.back();
    return last.multiplier > 1 &&
           std::chrono::duration_cast<std::chrono::milliseconds>(now - last.time).count() <= g_settings.bounceWindowMs;
}

static void handle_input(const std::string& cleanMac, const std::string& role, uint8_t rawByte, int clicks);

// Handler for incoming Bluetooth packets from the devices.
// Every byte counts: a fast knob turn batches several clicks into one notification, each repeating the knob's
// code (e.g. 27 27 27 27). A run of the same byte is handled as one input with a click count.
void on_packet(const SimpleBLE::ByteArray& bytes, const std::string& devTag) {
    if (bytes.empty()) return;

    // 1. Normalize MAC
    std::string cleanMac;
    canonicalize_mac(devTag, cleanMac);

    // Deactivate eXcellerate on any input
    if (g_simRateController && g_simRateController->isActive()) {
        g_simRateController->deactivate();
        std::cout << "\n[SYSTEM] SimRate Auto-Correction deactivated by device input.\n";
    }

    // 1. Find out which ROLE this MAC currently has (e.g. "PFD")
    std::string role = find_role_for_mac(cleanMac);
    if (role.empty()) return;

    size_t i = 0;
    while (i < bytes.size()) {
        size_t j = i;
        while (j < bytes.size() && bytes[j] == bytes[i]) j++;
        handle_input(cleanMac, role, (uint8_t)bytes[i], (int)(j - i));
        i = j;
    }
}

// Handles one input: `clicks` repeats of the same byte from one packet
static void handle_input(const std::string& cleanMac, const std::string& role, uint8_t rawByte, int clicks) {
    const auto now = std::chrono::steady_clock::now();

    // --- Generic Long Press Evaluation (Release check) ---
    // Evaluated unconditionally before mapping checks since release bytes might not be mapped
    {
        bool released = false;
        LongPressState released_state;
        {
            std::lock_guard<std::mutex> lock(g_longPressMutex);
            auto it = g_longPress.find(cleanMac);
            if (it != g_longPress.end() && it->second.active && rawByte == (uint8_t)(it->second.byte + 1)) {
                it->second.active = false;
                it->second.token++; // Invalidate timer thread
                released = true;
                released_state = it->second;
            }
        }
        if (released && !released_state.short_cmd.empty()) {
            if (g_print_commands_to_console) {
                std::cout << "[COMMAND] " << released_state.role << " mapped byte 0x" << std::hex << std::uppercase << (int)released_state.byte << std::nouppercase << std::dec << " (short press) to: " << released_state.short_cmd << "\n";
            }
            send_calc_code_safely(released_state.short_cmd);
        }
    }

    std::stringstream key_stream;
    key_stream << role << "_" << std::hex << std::uppercase << std::setw(2) << std::setfill('0') << (int)rawByte;
    std::string shortKey = key_stream.str();
    std::string longKey = shortKey + "_L";
    
    if (g_print_commands_to_console) {
        std::cout << "[DEBUG] Looking for key: '" << shortKey << "'" << (clicks > 1 ? " x" + std::to_string(clicks) : "") << std::endl;
    }

    std::string command = "";
    bool has_short_command = false;
    bool fast = false; // The short command's line is marked "fast"
    const auto commandMap = get_command_map(); // Snapshot: stays valid even if the map is reloaded meanwhile
    auto itShort = commandMap->find(shortKey);
    if (itShort != commandMap->end()) {
        command = itShort->second.command;
        fast = itShort->second.fast;
        has_short_command = true;
    }

    std::string longCommand = "";
    bool has_long_command = false;
    auto itLong = commandMap->find(longKey);
    if (itLong != commandMap->end()) {
        longCommand = itLong->second.command;
        has_long_command = true;
    }

    // Wrong-way clicks while this knob turns fast the other way (checked before the history reset below,
    // which would otherwise clear the other direction's history for odd bytes)
    if (fast && is_turn_bounce(role, rawByte, clicks, now)) {
        if (g_print_commands_to_console) {
            std::cout << "[COMMAND] " << role << " byte 0x" << std::hex << std::uppercase << (int)rawByte << std::nouppercase << std::dec
                      << " x" << clicks << " ignored (bounce during fast turn)\n";
        }
        return;
    }

    // Fast-turn acceleration must only apply to encoders, not buttons.
    // A button sends its release byte (press byte + 1) before it can be pressed again; an encoder turn doesn't.
    // So any byte B ends the acceleration history of B-1: pressing a toggle twice quickly never accelerates,
    // while continuous encoder turns still do.
    if (rawByte > 0) {
        reset_input_history(role + "_" + std::to_string(rawByte - 1));
    }

    if (has_short_command || has_long_command) {
            
            // One step per click; lines marked "fast" accelerate fast turns
            int repetitions = clicks;
            std::string steps_detail; // For the console, e.g. " (x6: 3 clicks, fast x2)"
            if (fast) {
                TurnSteps t = record_fast_turn(role + "_" + std::to_string(rawByte), clicks, now);
                repetitions = t.steps;
                if (t.steps > 1) {
                    steps_detail = " (x" + std::to_string(t.steps) + ": " + std::to_string(clicks) + (clicks > 1 ? " clicks" : " click")
                                 + (t.multiplier > 1 ? ", fast x" + std::to_string(t.multiplier) : "")
                                 + (t.catch_up > 0 ? ", +" + std::to_string(t.catch_up) + " catch-up" : "") + ")";
                }
            } else if (clicks > 1) {
                steps_detail = " (x" + std::to_string(clicks) + ")";
            }

            // COMBO LOGIC for 0x5E (FLC) and 0x5A (VS)
            if (rawByte == 0x5E || rawByte == 0x5A) {
                uint8_t pending = pending_first_key.load();
                if (pending == 0) {
                    // No key waiting
                    pending_first_key.store(rawByte);
                    first_key_time_ticks = std::chrono::steady_clock::now().time_since_epoch().count();
                    
                    // Launch timeout worker
                    std::thread([rawByte, command, repetitions, role, steps_detail]() {
                        std::this_thread::sleep_for(COMBO_WINDOW);
                        if (pending_first_key.load() == rawByte) {
                            // Timeout expired
                            pending_first_key.store(0x00);
                            
                            // Send delayed command
                            if (g_print_commands_to_console) {
                                auto now_sys = std::chrono::system_clock::now();
                                auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now_sys.time_since_epoch()) % 1000;
                                auto now_time_t = std::chrono::system_clock::to_time_t(now_sys);
                                std::tm now_tm;
                                localtime_s(&now_tm, &now_time_t);

                                std::cout << "[" << std::put_time(&now_tm, "%H:%M:%S") << "." << std::setfill('0') << std::setw(3) << now_ms.count() << "] "
                                          << "[COMMAND] " << role << " mapped byte 0x" << std::hex << std::uppercase << (int)rawByte << std::nouppercase << std::dec << " to: " << command;
                                std::cout << steps_detail;
                                std::cout << "\n";
                            }
                            send_steps(command, repetitions);
                        }
                    }).detach();
                    return; // Halt execution
                } else {
                    // A key is already waiting
                    if ((pending == 0x5E && rawByte == 0x5A) || (pending == 0x5A && rawByte == 0x5E)) {
                        std::chrono::steady_clock::time_point first_key_time{std::chrono::steady_clock::duration(first_key_time_ticks.load())};
                        auto delta = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - first_key_time);
                        if (delta <= COMBO_WINDOW) {
                            // Combo Detected!
                            pending_first_key.store(0x00);
                            combo_active_block.store(true);
                            
                            // Safety cooldown to reset combo block after release bytes arrive
                            std::thread([]() {
                                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                                combo_active_block.store(false);
                            }).detach();

                            perform_role_switch(true);
                            return; // Halt execution
                        }
                    }
                }
            }

            // Ignoring Release Bytes if Combo activated
            if ((rawByte == 0x5F || rawByte == 0x5B) && combo_active_block.load()) {
                return;
            }

            // --- Generic Long Press Evaluation (Press check) ---
            if (has_long_command) {
                int token;
                {
                    std::lock_guard<std::mutex> lock(g_longPressMutex);
                    auto& state = g_longPress[cleanMac];
                    state.byte = rawByte;
                    state.short_cmd = command; // Can be empty if only _l is configured
                    state.role = role;
                    state.active = true;
                    token = ++state.token;
                }

                std::thread([token, rawByte, longCommand, role, cleanMac]() {
                    std::this_thread::sleep_for(std::chrono::milliseconds(g_settings.longPressDelayMs));
                    bool fire = false;
                    {
                        std::lock_guard<std::mutex> lock(g_longPressMutex);
                        auto it = g_longPress.find(cleanMac);
                        if (it != g_longPress.end() && it->second.active && it->second.token == token) {
                            it->second.active = false; // Timer expired, consumed long press
                            fire = true;
                        }
                    }
                    if (fire) {
                        send_calc_code_safely(longCommand);
                        if (g_print_commands_to_console) {
                            std::cout << "\n[COMMAND] " << role << " Long press 0x" << std::hex << std::uppercase << (int)rawByte << std::nouppercase << std::dec << " detected! Executing: " << longCommand << "\n";
                        }
                    }
                }).detach();
                return; // Halt execution for the short command! Handled on release or timeout.
            }

            if (has_short_command) {
                if (g_print_commands_to_console) {
                    // Formatting rawByte as hex
                    std::cout << "[COMMAND] " << role << " mapped byte 0x" << std::hex << std::uppercase << (int)rawByte << std::nouppercase << std::dec << " to: " << command;
                    std::cout << steps_detail;
                    std::cout << "\n";
                }
                // Send the command once per step
                send_steps(command, repetitions);
            }
        }
}

// Helper function: Finds the Bluetooth service UUID a desired characteristic UUID runs on for a particular peripheral
// Important in case we know the characteristic UUID (e.g. from the config) but not the service UUID (because it might have changed with a firmware update etc.)
static bool find_characteristic(SimpleBLE::Peripheral& p,
                         const std::string& desired_lower,
                         SimpleBLE::BluetoothUUID& out_service,
                         SimpleBLE::BluetoothUUID& out_char) {
    try {
        for (auto& service : p.services()) {
            for (auto& chr : service.characteristics()) {
                if (to_lower(chr.uuid()) == desired_lower) {
                    out_service = service.uuid();
                    out_char    = chr.uuid();
                    return true;
                }
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "Service discovery failed on " << p.identifier()
                  << ": " << e.what() << std::endl;
    }
    return false;
}

// Extra teardown helpers to ensure clean disconnects on WinRT
static void clear_adapter_callbacks(SimpleBLE::Adapter& adapter) {
    adapter.set_callback_on_scan_found({});
    adapter.set_callback_on_scan_updated({});
    adapter.set_callback_on_scan_start({});
    adapter.set_callback_on_scan_stop({});
}

// Function to cleanly tear down the Bluetooth connection without crashing the application
static void safe_unsubscribe_and_disconnect(SimpleBLE::Peripheral& p,
                                            const SimpleBLE::BluetoothUUID& service_uuid,
                                            const SimpleBLE::BluetoothUUID& characteristic_uuid) {
    try { p.unsubscribe(service_uuid, characteristic_uuid); } catch (...) {}
    std::this_thread::sleep_for(std::chrono::milliseconds(100)); // let CCCD write flush
    try { p.disconnect(); } catch (...) {}
    std::this_thread::sleep_for(std::chrono::milliseconds(300)); // settle time
}

// As the name implies: Gracefully shutdown of Bluetooth connections and WASMIF session with the Sim
static void graceful_shutdown() {
    bool expected = false;
    if (!g_ble.shuttingDown.compare_exchange_strong(expected, true)) {
        return; // already running
    }

    std::optional<SimpleBLE::Adapter> localAdapter;
    std::unordered_map<std::string, ConnectedDevice> localConnected;
    std::map<std::string, SimpleBLE::Peripheral> localActivePeripherals;

    {
        std::lock_guard<std::mutex> lk(g_ble.m);
        localAdapter = g_ble.adapter;
        localConnected.swap(g_ble.connected); // take ownership of current set
        localActivePeripherals.swap(g_activePeripherals); // take ownership of active peripherals
        g_ble.adapter.reset();
    }

    for (auto& kv : localConnected) {
        auto& cd = kv.second;
        safe_unsubscribe_and_disconnect(cd.p, cd.service_uuid, cd.char_uuid);
    }

    localActivePeripherals.clear(); // clear any remaining references so destructors run safely before process exit
    localConnected.clear(); // perform actual cleanup locally

    if (localAdapter) {
        clear_adapter_callbacks(localAdapter.value());
    }

    // Attempt to end WASMIF session as well
    if (wasmPtr) {
        try { wasmPtr->end(); } catch (...) {}
    }
}

// Console control handler: handle close, Ctrl+C, shutdown
static BOOL WINAPI ConsoleCtrlHandler(DWORD type) {
    switch (type) {
        case CTRL_C_EVENT:
        case CTRL_BREAK_EVENT:
        case CTRL_CLOSE_EVENT:
        case CTRL_LOGOFF_EVENT:
        case CTRL_SHUTDOWN_EVENT:
            graceful_shutdown();
            Sleep(200); // brief pause to help OS tear down links
            return TRUE;
        default:
            return FALSE;
    }
}

// Flashes a bezel's backlight on a background thread until stop() is called (or the object is destroyed),
// so the user can see which bezel a setup prompt is about. Afterwards the backlight is set back to restore_level.
class BacklightIdentifyBlinker {
public:
    BacklightIdentifyBlinker(SimpleBLE::Peripheral p, SimpleBLE::BluetoothUUID s_uuid, SimpleBLE::BluetoothUUID light_uuid,
                             uint8_t restore_level)
        : p_(p), s_uuid_(s_uuid), light_uuid_(light_uuid), restore_level_(restore_level) {
        thread_ = std::thread([this]() { run(); });
    }
    ~BacklightIdentifyBlinker() { stop(); }
    BacklightIdentifyBlinker(const BacklightIdentifyBlinker&) = delete;
    BacklightIdentifyBlinker& operator=(const BacklightIdentifyBlinker&) = delete;

    // Stops flashing, waits for the thread (so nobody else writes to the device meanwhile) and restores the backlight
    void stop() {
        stop_ = true;
        if (thread_.joinable()) thread_.join();
    }

private:
    // Sleeps up to ms, returning early (false) once stop() was requested
    bool wait(int ms) {
        for (int waited = 0; waited < ms; waited += 50) {
            if (stop_) return false;
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        return !stop_;
    }

    void write_level(uint8_t level) {
        SimpleBLE::ByteArray data;
        data.push_back(level);
        p_.write_request(s_uuid_, light_uuid_, data);
    }

    void run() {
        try {
            while (!stop_) {
                write_level(level_to_brightness_byte(4)); // ON (full)
                if (!wait(500)) break;
                write_level(level_to_brightness_byte(0)); // OFF
                if (!wait(500)) break;
            }
            write_level(restore_level_); // Back to the configured brightness
        } catch (const std::exception& e) {
            std::cerr << "[BLINK] Error while blinking: " << e.what() << std::endl;
            // Don't leave the backlight dark (or at full) - one more try at restoring it
            try { write_level(restore_level_); } catch (...) {}
        }
    }

    SimpleBLE::Peripheral p_;
    SimpleBLE::BluetoothUUID s_uuid_;
    SimpleBLE::BluetoothUUID light_uuid_;
    uint8_t restore_level_;
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

// Scan, identify and connect to all target devices
int ble_run_session_scan_until_all_addresses(
    const std::unordered_set<std::string>& target_macs,
    const std::string& desired_char_lower,
    std::function<void(const SimpleBLE::ByteArray&, const std::string&)> on_packet,
    bool is_reconnect = false) {
    
    auto adapters = SimpleBLE::Adapter::get_adapters();
    if (adapters.empty()) {
        std::cerr << "[ERROR] No Bluetooth adapter found." << std::endl;
        return -1;
    }

    // We take the first adapter directly
    SimpleBLE::Adapter adapter = adapters[0];

    // IMPORTANT: No & before adapter! We assign the object directly.
    g_ble.adapter = adapter; 
    g_ble.shuttingDown = false;


    // 1. Container for found, relevant devices
    // Filled by the scan callback (BLE thread) while this thread checks progress, so it is guarded by a mutex
    std::mutex found_mutex;
    std::vector<SimpleBLE::Peripheral> found_candidates;
    size_t found_target_count = 0; // How many of target_macs have been found

    // Extract unique device types from known devices for dynamic matching
    std::vector<std::string> valid_types;
    {
        std::lock_guard<std::recursive_mutex> lock(g_devicesMutex);
        for (const auto& dev : g_knownDevices) {
            if (!dev.type.empty() && dev.type != "UNKNOWN" && dev.type != "unknown") {
                if (std::find(valid_types.begin(), valid_types.end(), dev.type) == valid_types.end()) {
                    valid_types.push_back(dev.type);
                }
            }
        }
    }
    // Fallback if config has no valid types listed
    if (valid_types.empty()) {
        valid_types.push_back("SHB");
        valid_types.push_back("SH100");
    }

    // 2. Scan callback: Only check MACs, don't query names
    // SimpleBLE reports a device as "found" only once, on its first advertisement. On Windows that first packet often
    // has no name yet (the name arrives later in a scan response), so the same check also runs on every "updated"
    // report - otherwise a bezel whose name arrived late would never be matched.
    auto on_scan_result = [&, valid_types](SimpleBLE::Peripheral p, bool first_seen) {
        std::string raw_addr = p.address();
        std::string clean_addr;
        canonicalize_mac(raw_addr, clean_addr); // Compress MAC to "aabbccddeeff" for matching

        // Debug: Show EVERYTHING Windows finds (once per device)
        if (first_seen) {
            std::lock_guard<std::mutex> lock(g_consoleMutex);
            std::cout << "[INFO] Found: " << (p.identifier().empty() ? "BLE Device" : p.identifier()) 
                      << " | MAC: " << raw_addr << std::endl;
        }

        std::lock_guard<std::mutex> found_lock(found_mutex);
        if (target_macs.count(clean_addr)) {
            // Check if we already have the MAC in the array to avoid duplicates
            auto it = std::find_if(found_candidates.begin(), found_candidates.end(),
                [&clean_addr](SimpleBLE::Peripheral& existing) {
                    std::string existing_clean;
                    canonicalize_mac(existing.address(), existing_clean);
                    return existing_clean == clean_addr;
                });

            if (it == found_candidates.end()) {
                found_candidates.push_back(p);
                found_target_count++;
                std::cout << "  >>> MATCH! Device found in list and added." << std::endl;
            }
        } 
        // On startup, also admit devices showing matching identifiers, even if unknown to config yet.
        // Not on reconnect: there we only look for the lost devices, and unknown devices would have no role anyway.
        else if (!is_reconnect) {
            bool matched_type = false;
            for (const auto& vt : valid_types) {
                if (p.identifier().find(vt) == 0) {
                    matched_type = true;
                    break;
                }
            }

            if (matched_type) {
                auto it = std::find_if(found_candidates.begin(), found_candidates.end(),
                    [&clean_addr](SimpleBLE::Peripheral& existing) {
                        std::string existing_clean;
                        canonicalize_mac(existing.address(), existing_clean);
                        return existing_clean == clean_addr;
                    });

                if (it == found_candidates.end()) {
                    found_candidates.push_back(p);
                    std::cout << "  >>> [*NEW*] Discovered UNKNOWN but matching device: " << p.identifier() << " [" << raw_addr << "]" << std::endl;
                }
            }
        }
    };
    adapter.set_callback_on_scan_found([on_scan_result](SimpleBLE::Peripheral p) { on_scan_result(p, true); });
    adapter.set_callback_on_scan_updated([on_scan_result](SimpleBLE::Peripheral p) { on_scan_result(p, false); });

    // Default 10 seconds, in reconnect only 1 second
    int scan_duration_ms = is_reconnect ? 1000 : 10000;
    int attempts = 0;
    int max_attempts = is_reconnect ? 10 : 2; // 10 attempts on reconnect, 2 on startup

    // Scanning is done when all target MACs are found. Unknown devices don't count towards that,
    // so a nearby second bezel can't end the scan before the wanted device is seen.
    // If we have no known devices at all (first run), stop as soon as any matching new device is found.
    auto scan_complete = [&]() {
        std::lock_guard<std::mutex> found_lock(found_mutex);
        if (!target_macs.empty()) return found_target_count >= target_macs.size();
        return !found_candidates.empty();
    };

    std::cout << "\n[INFO] Start scan for " << target_macs.size() << " known devices..." << std::endl;
    std::cout << "----------------------------------------------------" << std::endl;

    while (!scan_complete() && attempts < max_attempts) {
        attempts++;
        if (attempts > 1) std::cout << "[RETRY] Starting attempt " << attempts << "..." << std::endl;
        // Only the actual scan process is repeated
        adapter.scan_for(scan_duration_ms); 
        
        // Short pause between attempts so the hardware can "breathe"
        if (!scan_complete() && attempts < max_attempts) {
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
        }
    }

    // Scanning is over: drop the callbacks (they reference locals of this function) and take the results
    adapter.set_callback_on_scan_found({});
    adapter.set_callback_on_scan_updated({});
    {
        std::lock_guard<std::mutex> found_lock(found_mutex);
        // Barrier: a callback still running has finished; found_candidates is only used by this thread from here on
    }

    // If there are still no candidates, back out completely and repeat with the long scan
    if (found_candidates.empty()) {
        std::cout << "[WARNING] Nothing found even after " << attempts << " attempts." << std::endl;
        return 42; 
    }

    int connectedCount = 0;
    std::string mac;
    SimpleBLE::BluetoothUUID service_uuid, char_uuid;


    if (is_reconnect) {     // In case of a fast reconnect
        for (auto& p : found_candidates) {
            std::string clean_addr;
            canonicalize_mac(p.address(), clean_addr);

            // --- THE SHORTCUT (FAST-LANE) ---
            // 1. Get role from the snapshot (lastSessionDevices)
            std::string role = "";
            {
                std::lock_guard<std::recursive_mutex> lock(g_devicesMutex);
                for (auto const& [r, m] : lastSessionDevices) {
                    if (m == clean_addr) { role = r; break; }
                }
            }

            if (!role.empty()) {
                std::cout << "[FAST] Auto-Match: " << role << " (" << clean_addr << ")" << std::endl;
                
                // 2. Direct setup (Connect + Callbacks + Map-entry)
                // Here we use the code that normally only comes after 'cin'
                try {
                    if (p.is_connected()) 
                    {std::cout << " [OK] " << p.identifier() << " [" << clean_addr << "] IS already connected as " << role << "!" << std::endl;}
                    else {std::cout << " [NO] P was not yet connected." << std::endl;};
                    if (!p.is_connected()) p.connect();

                    std::cout << " [OK] " << p.identifier() << " [" << clean_addr << "] should be connected as " << role << " again." << std::endl;

                    if (!find_characteristic(p, desired_char_lower, service_uuid, char_uuid)) {
                        std::cout << "   [!] No matching characteristic found. Skipping." << std::endl;
                        p.disconnect();
                        continue;
                    }

                 // --- SUBSCRIBE & REGISTER (PFD or MFD) ---
                bool subscribed = false;
                bool used_indicate = false;
                auto devTag = p.address();

                // Check capabilities
                bool can_indicate = false, can_notify = false;
                for (auto& s : p.services()) {
                    if (s.uuid() != service_uuid) continue;
                    for (auto& chr : s.characteristics()) {
                        if (chr.uuid() == char_uuid) { can_indicate = chr.can_indicate(); can_notify = chr.can_notify(); break; }
                    }
                }

                if (can_indicate) {
                    p.indicate(service_uuid, char_uuid, [on_packet, devTag](SimpleBLE::ByteArray b) { on_packet(b, devTag); });
                    subscribed = true; used_indicate = true;
                } else {
                    p.notify(service_uuid, char_uuid, [on_packet, devTag](SimpleBLE::ByteArray b) { on_packet(b, devTag); });
                    subscribed = true;
                }

                if (subscribed) {
                    std::lock_guard<std::mutex> lk(g_ble.m);
                    // 1. Data logic (Map for button presses)
                    g_ble.connected.emplace(clean_addr, ConnectedDevice{p, service_uuid, char_uuid, used_indicate});
                    // 2. Light control (Map for write access)
                    g_activePeripherals.insert_or_assign(clean_addr, p);
                    
                    std::cout << "   [OK] " << (used_indicate ? "Indication" : "Notification") << " active." << std::endl;
                    connectedCount++;
                }


                } catch (const std::exception& e) {
                    std::cerr << "   [ERROR] Communication with " << p.address() << " failed: " << e.what() << std::endl;
                }                    

            }
        }
    if (!connectedCount == 0) {
        std::cout << "[SYSTEM] Reconnect finished." << std::endl;
        
        // After a reconnect, reset the brightness of the backlighting.
        // Give a short pause so that the callbacks and internal BLE states are finished.
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        initialBrightnessSet = true;
        send_brightness_to_all(backlight_target(), false); // Chosen brightness, or OFF while the sim isn't connected
    }
    else {
        std::cout << "[SYSTEM] Reconnect attempt was unfortunately unsuccessful."<< std::endl;
    }
    } 
    else {   // --- THE NORMAL WAY (Program start) ---
        // The setup asks for keys like P/M/A and y/n - suppress the global hotkeys meanwhile
        InteractivePromptGuard promptGuard;

        // --- IDENTIFICATION & ASSIGNMENT ---
        // Known devices are connected straight to their saved role; only unknown ones are asked about.
        std::cout << "----------------------------------------------------" << std::endl;
        std::cout << "\n[INFO] Starting identification of " << found_candidates.size() << " candidates...\n";

        for (auto& p : found_candidates) {
            std::string mac;
            canonicalize_mac(p.address(), mac);

            std::cout << "Checking device: " << p.identifier() << " [" << p.address() << "]" << std::endl;

            try {
                if (!p.is_connected()) p.connect();

//                SimpleBLE::BluetoothUUID service_uuid, char_uuid;
                if (!find_characteristic(p, desired_char_lower, service_uuid, char_uuid)) {
                    std::cout << "   [!] No matching characteristic found. Skipping." << std::endl;
                    p.disconnect();
                    continue;
                }

                // --- Role from the saved config (if this bezel is already known) ---
                char knownChoice = 0;
                bool knownAutoReconnect = false;
                {
                    std::lock_guard<std::recursive_mutex> knownRoleLock(g_devicesMutex);
                    for (const auto& dev : g_knownDevices) {
                        std::string cleanDevAddr;
                        canonicalize_mac(dev.address, cleanDevAddr);

                        if (cleanDevAddr == mac) { // 'mac' is the already cleaned MAC of the current device
                            if (dev.instrument == "PFD") knownChoice = 'P';
                            else if (dev.instrument == "MFD") knownChoice = 'M';
                            else if (dev.instrument == "RADIO") knownChoice = 'A';
                            knownAutoReconnect = dev.auto_reconnect;
                            break;
                        }
                    }
                }

                char choice;
                if (knownChoice != 0 && knownAutoReconnect) {
                    // Known bezel set to auto-reconnect: no flashing, no question - use the saved role
                    choice = knownChoice;
                    std::cout << "   -> Known device, using saved role." << std::endl;
                } else {
                    // --- IDENTIFICATION: flash the backlight until the role is chosen (Background) ---
                    std::cout << "   -> The BACKLIGHT of this bezel is now flashing (not the small Bluetooth LED)." << std::endl;
                    BacklightIdentifyBlinker blinker(p, service_uuid,
                                                     SimpleBLE::BluetoothUUID(g_settings.lightBrightnessCharacteristicUUID),
                                                     g_settings.defaultBrightness);

                    std::cout << "\n>>> Choose role for " << p.identifier() << " [" << mac << "]:" << std::endl;
                    std::cout << "(P)FD, (M)FD, R(A)dio, S(K)IP? : ";

                    // Known but not set to auto-reconnect: pre-type the saved role as the proposal
                    if (knownChoice != 0) inject_default_input(std::string(1, knownChoice));

                    std::string input;
                    std::getline(std::cin, input);
                    blinker.stop(); // Answered: stop flashing before we continue talking to the device

                    char fallback = (knownChoice != 0) ? knownChoice : 'K';
                    choice = input.empty() ? fallback : static_cast<char>(std::toupper(static_cast<unsigned char>(input[0])));
                }


                if (choice == 'P' || choice == 'M' || choice == 'A') {
                    std::string role = (choice == 'P') ? "PFD" : (choice == 'M') ? "MFD" : "RADIO";
                    
                    // Look for existing device in g_knownDevices or add as new
                    bool found = false;
        
                    // Helper function to provide current timestamp
                    auto getCurrentTimestamp = []() {
                        auto now = std::chrono::system_clock::now();
                        std::time_t now_c = std::chrono::system_clock::to_time_t(now);
                        std::tm bt{};
                        localtime_s(&bt, &now_c);
                        std::stringstream ss;
                        ss << std::put_time(&bt, "%Y-%m-%dT%H:%M:%S");
                        return ss.str();
                    };

                    std::lock_guard<std::recursive_mutex> devicesLock(g_devicesMutex);
                    for (auto& dev : g_knownDevices) {
                        std::string cleanDevAddr;
                        canonicalize_mac(dev.address, cleanDevAddr);

                        if (cleanDevAddr == mac) {
                            dev.instrument = role;
                            dev.address = mac;
                            // ONLY update if p.identifier() is NOT empty
                            std::string scannedName = p.identifier();
                            if (!scannedName.empty()) {
                                dev.ble_name = scannedName;
                            } 
                            // If dev.ble_name is STILL empty (even after the Load function), 
                            // THEN set to "Unknown"
                            if (dev.ble_name.empty()) {
                                dev.ble_name = "Unknown";
                            }
                            // Update timestamp for this device
                            dev.last_connected = getCurrentTimestamp(); 
                            found = true;
                            break;
                        }
                    }

                    if (!found) {
                        // If a completely new device is found, it also gets the current time
                        std::string scannedName = p.identifier();

                        // Use the known type the BLE name starts with (e.g. "SHB1000"), else the BLE name itself
                        std::string devType = scannedName.empty() ? "UNKNOWN" : scannedName;
                        for (const auto& vt : valid_types) {
                            if (!scannedName.empty() && scannedName.rfind(vt, 0) == 0) {
                                devType = vt;
                                break;
                            }
                        }

                        HardwareDevice newDev;
                        newDev.instrument     = role;
                        newDev.type           = devType;
                        newDev.position       = "none";
                        newDev.ble_name       = scannedName.empty() ? "Unknown" : scannedName;
                        newDev.address        = mac;
                        newDev.last_connected = getCurrentTimestamp();
                        newDev.auto_reconnect = true;
                        g_knownDevices.push_back(newDev);
                    }

                    std::cout << "[OK] " << p.identifier() << " [" << mac << "] was registered as " << role << "." << std::endl;
                } else {
                    std::cout << " [SKIP] " << p.identifier() << " [" << mac << "] is ignored." << std::endl;
                    p.disconnect();
                    continue; // Skip to next loop iteration
                }
                // -----------------------------------------------------

                // --- SUBSCRIBE & REGISTER (PFD or MFD) ---
                bool subscribed = false;
                bool used_indicate = false;
                auto devTag = p.address();

                // Check Capabilities
                bool can_indicate = false, can_notify = false;
                for (auto& s : p.services()) {
                    if (s.uuid() != service_uuid) continue;
                    for (auto& chr : s.characteristics()) {
                        if (chr.uuid() == char_uuid) { can_indicate = chr.can_indicate(); can_notify = chr.can_notify(); break; }
                    }
                }

                if (can_indicate) {
                    p.indicate(service_uuid, char_uuid, [on_packet, devTag](SimpleBLE::ByteArray b) { on_packet(b, devTag); });
                    subscribed = true; used_indicate = true;
                } else {
                    p.notify(service_uuid, char_uuid, [on_packet, devTag](SimpleBLE::ByteArray b) { on_packet(b, devTag); });
                    subscribed = true;
                }

                if (subscribed) {
                    std::lock_guard<std::mutex> lk(g_ble.m);
                    // 1. Data logic (Map for button presses)
                    g_ble.connected.emplace(mac, ConnectedDevice{p, service_uuid, char_uuid, used_indicate});
                    // 2. Light control (Map for write access)
                    g_activePeripherals.insert_or_assign(mac, p);
                    
                    std::cout << "[OK] Button monitoring (via " << (used_indicate ? "Indication" : "Notification") << ") activated." << std::endl;
                    connectedCount++;
                }

            } catch (const std::exception& e) {
                std::cerr << "   [ERROR] Communication with " << p.address() << " failed: " << e.what() << std::endl;
            }
        }
        if (connectedCount == 0) {
            std::cout << "\n[INFO] No devices assigned. Ending session." << std::endl;
            return 0;
        }
        else {
            std::cout << "\n[INFO] " << connectedCount << " devices successfully connected and assigned.\n" << std::endl;
        }
    }   // End of Normal Way (Program start)

    // Set flag that discovery phase is over (important for logic in on_packet)
    g_discoveryFinished = true; 

    // Save Known Devices to file only if it is NOT an in-flight fast reconnect
    // The snapshot of connected devices is also not updated during reconnect
    if(!is_reconnect) {
        // --- Save configuration permanently now ---
        save_known_devices(); 

        // Create a snapshot of connected devices at end of discovery phase (for a possible fast reconnect)
        update_last_session_snapshot();
    }

    // A fast reconnect only redoes the scan/connect/subscribe step. It is called from the console loop below
    // (key R or auto-reconnect), so return to that loop instead of starting another, nested copy of it.
    if (is_reconnect) {
        return connectedCount;
    }

    // Initial backlight setting
    bool anyConnected;
    {
        std::lock_guard<std::mutex> lk(g_ble.m);
        anyConnected = !g_ble.connected.empty();
    }
    if (!initialBrightnessSet && g_discoveryFinished && anyConnected) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
       
        // Set the flag first, so a sim connecting right now also turns the lights on (heartbeat thread)
        initialBrightnessSet = true;
        send_brightness_to_all(backlight_target(), false); // Config brightness, or OFF while the sim isn't connected
        {
            std::lock_guard<std::mutex> lock(g_consoleMutex);
            if (g_simConnected) std::cout << "\n[INFO] Brightness set from config." << std::endl;
            else std::cout << "\n[INFO] Backlights stay OFF until the simulator is connected." << std::endl;
            std::cout << "Press [1] Low ... [4] High for Backlight, [0]/[^] OFF.\n" << std::endl;
        }
    }

    std::cout << "----------------------------------------------------" << std::endl;
    std::cout << "[OK] SETUP COMPLETED!" << std::endl;
    if (wasmPtr && !wasmPtr->isRunning()) {
        std::cout << "BUT: [INFO] Simulator connection still pending. Retrying in the background..." << std::endl;
    }
    std::cout << "----------------------------------------------------\n" << std::endl;

    // --- PHASE 3: WAIT LOOP FOR RECONNECT OR QUIT ---
    std::cout << "PRESS 'H' FOR HELP | 'M' TO RELOAD MAP | 'A' TO ASSIGN MAP | 'R' TO RECONNECT | 'S' TO SWAP ROLES | 'L' TO ASSIGN ROLES | 'C' TO TOGGLE CMD PRINT | '?' FOR AIRCRAFT | 'Q' TO QUIT\n" << std::endl;

    while (!g_ble.shuttingDown) {
        // Check for pending aircraft to prompt
        std::string current_pending_aircraft;
        std::string current_suggested_map;
        {
            std::lock_guard<std::mutex> lock(g_pending_aircraft_mutex);
            if (!g_pending_new_aircraft.empty()) {
                current_pending_aircraft = g_pending_new_aircraft;
                current_suggested_map = g_suggested_map_id;
            }
        }

        if (!current_pending_aircraft.empty()) {
            std::string display_name = current_suggested_map;
            auto name_it = g_settings.map_names.find(current_suggested_map);
            if (name_it != g_settings.map_names.end() && !name_it->second.empty()) {
                display_name = name_it->second;
            }
            
            bool valid_input = false;
            g_interactive_prompt_active = true;
            while (!valid_input && !g_ble.shuttingDown) {
                {
                    std::lock_guard<std::mutex> cout_lock(g_consoleMutex);
                    std::cout << "\n==========================================================\n";
                    std::cout << "NEW AIRCRAFT DETECTED: \"" << current_pending_aircraft << "\"\n";
                    std::cout << "There is no mapping assigned to this variant yet.\n";
                    std::cout << "Suggestion: Apply the '" << display_name << "' command map.\n";
                    std::cout << "Press [Y] (and Enter) to ACCEPT, or [N] for other options.\n";
                    std::cout << "==========================================================\n> ";
                }

                // Pre-fill 'Y' using the Windows API buffer injection
                inject_default_input("Y");

                std::string input;
                std::getline(std::cin, input);

                char ch = input.empty() ? 'Y' : std::toupper(input[0]);

                if (ch == 'Y') {
                    valid_input = true;
                    // ACCEPT
                    {
                        std::lock_guard<std::mutex> lock(g_consoleMutex);
                        std::cout << "[SYSTEM] Assigned '" << current_suggested_map << "' to '" << current_pending_aircraft << "'.\n";
                    }

                    // Save 
                    auto now = std::chrono::system_clock::now();
                    std::time_t now_c = std::chrono::system_clock::to_time_t(now);
                    std::tm bt{};
                    localtime_s(&bt, &now_c);
                    std::stringstream ss;
                    ss << std::put_time(&bt, "%Y-%m-%dT%H:%M:%S");

                    g_settings.aircraft_history[current_pending_aircraft] = {current_suggested_map, ss.str()};
                    save_master_config(); 

                } else if (ch == 'N') {
                    valid_input = true;
                    interactive_map_selection(current_pending_aircraft);
                } else {
                    std::lock_guard<std::mutex> lock(g_consoleMutex);
                    std::cout << "[ERROR] Invalid input. Please enter 'Y' or 'N'.\n";
                }
            }
            g_interactive_prompt_active = false;

            // Clear prompt state - unless a different aircraft was detected while the prompt was open,
            // then keep that one so it is asked for next
            {
                std::lock_guard<std::mutex> lock(g_pending_aircraft_mutex);
                if (g_pending_new_aircraft == current_pending_aircraft) {
                    g_pending_new_aircraft.clear();
                    g_suggested_map_id.clear();
                }
            }

            continue; // Re-evaluate loop
        }

        if (_kbhit()) {
            char ch = _getch();

            if (std::tolower(ch) == g_simRateConfig.activation_hotkey) {
                if (g_simRateController) {
                    g_simRateController->toggleActive();
                    std::cout << "\n[SYSTEM] SimRate Auto-Correction is now " 
                              << (g_simRateController->isActive() ? "ACTIVE" : "INACTIVE") << "\n";
                }
                continue;
            }

            if (ch == '-') {
                if (g_simRateController && g_simRateController->isActive()) {
                    g_simRateController->deactivate();
                    std::cout << "\n[SYSTEM] SimRate Auto-Correction is now INACTIVE\n";
                }
                continue;
            }

            if (ch == 'a' || ch == 'A') {
                const std::string aircraftTitle = get_current_aircraft_title();
                if (aircraftTitle.empty()) {
                    std::cout << "\n[SYSTEM] No aircraft loaded yet. Cannot assign map.\n";
                    continue;
                }
                
                g_interactive_prompt_active = true;
                std::cout << "\n[SYSTEM] Re-assign command map for '" << aircraftTitle << "'? [Y/N] (timeouts in 5s)...";
                
                int wait_ms = 5000;
                bool confirmed = false;
                bool answered = false;
                
                while(wait_ms > 0 && !g_ble.shuttingDown) {
                    if (_kbhit()) {
                        char ans = std::toupper(_getch());
                        if (ans == 'Y') { confirmed = true; answered = true; break; }
                        if (ans == 'N' || ans == 27) { confirmed = false; answered = true; break; } // 27 = ESC
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    wait_ms -= 100;
                }
                
                if (!answered) {
                    std::cout << " Timeout.\n[SYSTEM] Current map assignment kept.\n";
                } else if (!confirmed) {
                    std::cout << " Cancelled.\n[SYSTEM] Current map assignment kept.\n";
                } else {
                    std::cout << " Y\n";
                    interactive_map_selection(aircraftTitle);
                }
                
                g_interactive_prompt_active = false;
                continue;
            }

            if (ch == 'o' || ch == 'O') {
                if (g_orbit_active) {
                    g_orbit_active = false;
                    play_toggle_beep(g_orbit_active);
                    std::cout << "\n[SYSTEM] Orbit Function is now OFF." << std::endl;
                } else {
                    if (!g_hSimConnectNative) {
                        play_toggle_beep(false, 1, true);
                        std::cout << "\n[SYSTEM] Cannot engage Orbit Function: No active SIM connection." << std::endl;
                    } else {
                        std::cout << "\n[SYSTEM] Checking conditions to engage Orbit Function..." << std::endl;
                        g_orbit_evaluation_pending = true;
                        SimConnect_RequestDataOnSimObject(g_hSimConnectNative, REQUEST_ORBIT_DATA, DEFINITION_ORBIT_DATA, SIMCONNECT_OBJECT_ID_USER, SIMCONNECT_PERIOD_ONCE);
                    }
                }
            }

            if (ch == 'l' || ch == 'L') {
                g_interactive_prompt_active = true;
                std::cout << "\n--- Manual Role Assignment ---\n";
                bool changed = false;
                std::vector<HardwareDevice> devicesCopy;
                {
                    std::lock_guard<std::recursive_mutex> lock(g_devicesMutex);
                    devicesCopy = g_knownDevices;
                }
                for (auto& dev : devicesCopy) {
                    if (dev.address.empty()) continue;

                    // Flash this bezel's backlight while asking about it, so it's clear which one is meant
                    std::optional<BacklightIdentifyBlinker> blinker;
                    {
                        std::string cleanAddr;
                        canonicalize_mac(dev.address, cleanAddr);
                        std::optional<ConnectedDevice> connected;
                        {
                            std::lock_guard<std::mutex> lk(g_ble.m);
                            auto it = g_ble.connected.find(cleanAddr);
                            if (it != g_ble.connected.end()) connected = it->second;
                        }
                        if (connected && connected->p.is_connected()) {
                            blinker.emplace(connected->p, connected->service_uuid,
                                            SimpleBLE::BluetoothUUID(g_settings.lightBrightnessCharacteristicUUID),
                                            backlight_target());
                        }
                    }

                    std::cout << "Device: " << dev.ble_name << " [" << dev.address << "] is currently: " << dev.instrument << "\n";
                    std::cout << (blinker ? "   -> The BACKLIGHT of this bezel is now flashing.\n"
                                          : "   -> (Not connected right now, so it can't flash.)\n");
                    std::cout << "Enter new role (P=PFD, M=MFD, R=RADIO), or any other key to keep: ";

                    // Wait (no timeout) for a key, so the bezel keeps flashing until a choice is made.
                    // Leave early only on shutdown, or when a bezel dropped and needs reconnecting
                    // (the reconnect runs in the console loop, which this prompt is blocking).
                    char choice = 0;
                    bool aborted = false;
                    while (true) {
                        if (g_ble.shuttingDown || g_trigger_auto_reconnect) { aborted = true; break; }
                        if (_kbhit()) {
                            int key = _getch();
                            if (key == 0 || key == 0xE0) { _getch(); continue; } // F-key/arrow: drop its 2nd byte, keep waiting
                            choice = static_cast<char>(std::toupper(key));
                            std::cout << choice << "\n";
                            break;
                        }
                        std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    }
                    if (blinker) blinker->stop(); // Stop flashing and restore the backlight
                    if (aborted) {
                        if (!g_ble.shuttingDown) std::cout << "\n[INFO] A device needs reconnecting - role assignment interrupted.\n";
                        break;
                    }

                    if (choice == 'P' || choice == 'M' || choice == 'R') {
                         if (choice == 'P') dev.instrument = "PFD";
                         else if (choice == 'M') dev.instrument = "MFD";
                         else if (choice == 'R') dev.instrument = "RADIO";
                         changed = true;

                         // Apply to the shared list (by address; the list may have changed meanwhile)
                         std::lock_guard<std::recursive_mutex> lock(g_devicesMutex);
                         for (auto& known : g_knownDevices) {
                             if (known.address == dev.address) known.instrument = dev.instrument;
                         }
                    }
                    std::cout << " -> Final role: " << dev.instrument << "\n\n";
                }
                if (changed) {
                    save_known_devices();
                    update_last_session_snapshot();
                    std::cout << "[OK] Roles updated and saved.\n";
                } else {
                    std::cout << "[OK] No changes made.\n";
                }
                g_interactive_prompt_active = false;
            }

            if (ch == 'h' || ch == 'H') {
                std::lock_guard<std::mutex> lock(g_consoleMutex);
                std::cout << "\n--- Console Shortcuts Quick Reference ---\n";
                std::cout << "  [O]     : Toggle Orbit Function on/off.\n";
                std::cout << "  [H]     : Show this Help menu.\n";
                std::cout << "  [Y]/[N] : Respond to prompts (e.g. Map Assignment).\n";
                std::cout << "  [1]-[4] : Adjust Backlight Brightness ([0] for OFF).\n";
                std::cout << "  [A]     : Manually Assign a new Command Map for the current aircraft.\n";
                std::cout << "  [M]     : Reload Command Map and recheck current aircraft.\n";
                std::cout << "  [R]     : Force Reconnect to Simionic Bezels and MSFS.\n";
                std::cout << "  [S]     : Swap the roles of your devices (PFD <-> MFD).\n";
                std::cout << "  [L]     : Assign Roles to your known devices.\n";
                std::cout << "  [C]     : Toggle Command output printing in the console.\n";
                std::cout << "  [?]     : Determine currently connected aircraft name.\n";
                std::cout << "  [Q]     : Quit the application gracefully.\n";
                std::cout << "-----------------------------------------\n";
            }

            if (ch == 'c' || ch == 'C') {
                g_print_commands_to_console = !g_print_commands_to_console;
                if (g_print_commands_to_console) {
                    std::cout << "\n[CONSOLE] Command printing enabled." << std::endl;
                } else {
                    std::cout << "\n[CONSOLE] Command printing disabled." << std::endl;
                }
            }

            if (ch == 'r' || ch == 'R') {
                std::cout << "\n[RECONNECT] Starting fast reconnect attempt..." << std::endl;
                // Simulator too: close and reopen the native SimConnect connection, which also restarts WAPI
                std::cout << "[RECONNECT] Reconnecting to the simulator..." << std::endl;
                g_request_native_reset = true;
                g_request_wasm_restart = true; // In case the native connection isn't open right now
                // We stay in the main loop and only call the fast logic
                trigger_fast_reconnect(true);
            }

            if (ch == '?') {
                if (g_hSimConnectNative) {
                    std::cout << "\n[SIMCONNECT] Requesting current aircraft..." << std::endl;
                    SimConnect_RequestDataOnSimObject(g_hSimConnectNative, REQUEST_AIRCRAFT_TITLE, DEFINITION_AIRCRAFT_TITLE, SIMCONNECT_OBJECT_ID_USER, SIMCONNECT_PERIOD_ONCE);
                } else {
                    std::cout << "\n[SIMCONNECT] Not connected to simulator natively yet." << std::endl;
                }
            }

            if (ch == 'q' || ch == 'Q') {
                std::cout << "\n[QUIT] Exiting program..." << std::endl;
                graceful_shutdown();
                break;
            }
        }
        
        if (g_hSimConnectNative) {
            auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration_cast<std::chrono::milliseconds>(now - g_last_orbit_time).count() >= 500) {
                // Request this data fast (every 500ms instead of 5s) because we want GGGD telemetry to be responsive.
                SimConnect_RequestDataOnSimObject(g_hSimConnectNative, REQUEST_ORBIT_DATA, DEFINITION_ORBIT_DATA, SIMCONNECT_OBJECT_ID_USER, SIMCONNECT_PERIOD_ONCE);
                g_last_orbit_time = now;
            }
        }

        if (g_trigger_auto_reconnect) {
            g_trigger_auto_reconnect = false;
            std::cout << "\n[AUTO-RECONNECT] Looking for missing bezel(s)..." << std::endl;
            trigger_fast_reconnect(false);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    return 0;
}

// Disconnects peripherals in the background and waits (up to timeout) until every disconnect() has returned.
// A bezel only advertises again once it is really disconnected, so scanning before that would miss it.
static void disconnect_and_wait(const std::vector<SimpleBLE::Peripheral>& peripherals, std::chrono::milliseconds timeout) {
    if (peripherals.empty()) return;
    auto done = std::make_shared<std::atomic<int>>(0);
    for (const auto& peripheral : peripherals) {
        // Detached: a WinRT disconnect can hang, and must not hold up the console loop for good
        std::thread([p = peripheral, done]() mutable {
            try {
                if (p.is_connected()) p.disconnect();
            } catch (...) {}
            (*done)++;
        }).detach();
    }
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (*done < (int)peripherals.size() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (*done < (int)peripherals.size()) {
        std::cout << "[RECONNECT] A disconnect is still pending - searching anyway." << std::endl;
    }
}

// Function to trigger a fast reconnect to Bluetooth devices based on the session snapshot.
// all_devices = true (key R): drop and reconnect every bezel. false (automatic): only look for the bezels
// that are not connected, and leave the working ones alone.
// Called from the console loop; returns to it once the reconnect attempt is finished.
void trigger_fast_reconnect(bool all_devices) {
    // Copy the snapshot (guarded by g_devicesMutex)
    std::map<std::string, std::string> snapshot;
    {
        std::lock_guard<std::recursive_mutex> lock(g_devicesMutex);
        snapshot = lastSessionDevices;
    }
    if (snapshot.empty()) return;

    g_reconnect_in_progress = true;

    // 1. Take the connections to be replaced out of the shared maps, so we have room for the new objects
    std::vector<SimpleBLE::Peripheral> oldPeripherals;
    std::unordered_set<std::string> macsToFind;
    {
        std::lock_guard<std::mutex> lk(g_ble.m);
        for (auto const& [role, mac] : snapshot) {
            if (!all_devices && g_ble.connected.count(mac)) continue; // Still connected: leave it alone
            macsToFind.insert(mac);
            auto it = g_activePeripherals.find(mac);
            if (it != g_activePeripherals.end()) {
                oldPeripherals.push_back(it->second);
                g_activePeripherals.erase(it);
            }
            g_ble.connected.erase(mac);
        }
    }

    if (!macsToFind.empty()) {
        if (!oldPeripherals.empty()) {
            std::cout << "[RECONNECT] Disconnecting " << oldPeripherals.size() << " old connection(s)..." << std::endl;
            disconnect_and_wait(oldPeripherals, std::chrono::seconds(5));
        }

        // A short pause (0.5s) for the Bluetooth stack
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        std::cout << "[RECONNECT] Starting targeted search for reconnect..." << std::endl;
        ble_run_session_scan_until_all_addresses(
            macsToFind,
            g_settings.characteristicUUID, // UUID from global config
            on_packet,                      // Callback handler
            true                            // Is Fast Reconnect: only reconnects, then returns
        );

        // Say which bezels are still missing; the health check keeps looking for them
        std::vector<std::string> missing;
        {
            std::lock_guard<std::mutex> lk(g_ble.m);
            for (auto const& [role, mac] : snapshot) {
                if (!g_ble.connected.count(mac)) missing.push_back(role + " (" + mac + ")");
            }
        }
        for (const auto& m : missing) {
            std::cout << "[RECONNECT] Not found: " << m << ". Will keep trying in the background." << std::endl;
        }
    }

    g_last_reconnect_end = std::chrono::steady_clock::now().time_since_epoch().count();
    g_reconnect_in_progress = false;
}

// Helper function: Send backlight brightness level to all connected devices
// remember = false sends the level without making it the chosen brightness (e.g. OFF while the sim is away)
static void send_brightness_to_all(uint8_t level, bool remember) {
    if (remember) g_currentBrightness = level;
    SimpleBLE::ByteArray data;
    data.push_back(level); 

    // We use g_ble.connected as all info (p, service, char) is stored there.
    // Copy it under the lock, then write without holding it (BLE writes can take a while)
    std::vector<std::pair<std::string, ConnectedDevice>> devices;
    {
        std::lock_guard<std::mutex> lk(g_ble.m);
        for (auto& [mac, device] : g_ble.connected) devices.push_back({mac, device});
    }
    for (auto& [mac, device] : devices) {
        if (!device.p.is_connected()) continue;
        
        try {
            device.p.write_request(
                device.service_uuid, 
                SimpleBLE::BluetoothUUID(g_settings.lightBrightnessCharacteristicUUID), // from the settings of the config
                data
            );
        } catch (const std::exception& e) {
            std::cerr << "[LIGHT] Error on " << mac << ": " << e.what() << std::endl;
        }
    }
}

// ----------------------------------------------------
// -------------- MAIN FUNCTION -----------------------
static void interactive_map_selection(const std::string& aircraft_title) {
    std::vector<std::pair<std::string, std::string>> available_maps;
    for (const auto& [id, file] : g_settings.map_definitions) {
        std::string nice_name = id;
        auto nm_it = g_settings.map_names.find(id);
        if (nm_it != g_settings.map_names.end() && !nm_it->second.empty()) {
            nice_name = nm_it->second;
        }
        available_maps.push_back({id, nice_name});
    }

    bool valid_map_selected = false;
    while (!valid_map_selected && !g_ble.shuttingDown) {
        {
            std::lock_guard<std::mutex> lock(g_consoleMutex);
            std::cout << "\n--- Available Command Maps ---\n";
            for (size_t i = 0; i < available_maps.size(); ++i) {
                std::cout << "[" << (i + 1) << "] " << available_maps[i].second << " (" << available_maps[i].first << ")\n";
            }
            std::cout << "Enter the number of the map to assign to '" << aircraft_title << "': ";
        }

        std::string num_input;
        std::getline(std::cin, num_input);

        try {
            size_t choice = std::stoull(num_input);
            if (choice > 0 && choice <= available_maps.size()) {
                valid_map_selected = true;
                std::string selected_map_id = available_maps[choice - 1].first;
                
                {
                    std::lock_guard<std::mutex> lock(g_consoleMutex);
                    std::cout << "[SYSTEM] Assigned '" << selected_map_id << "' to '" << aircraft_title << "'.\n";
                }

                auto now = std::chrono::system_clock::now();
                std::time_t now_c = std::chrono::system_clock::to_time_t(now);
                std::tm bt{};
                localtime_s(&bt, &now_c);
                std::stringstream ss;
                ss << std::put_time(&bt, "%Y-%m-%dT%H:%M:%S");

                g_settings.aircraft_history[aircraft_title] = {selected_map_id, ss.str()};
                save_master_config(); 

                auto map_it = g_settings.map_definitions.find(selected_map_id);
                if (map_it != g_settings.map_definitions.end()) {
                    set_commands_filename(map_it->second);
                    load_command_map(map_it->second);
                }
            } else {
                std::lock_guard<std::mutex> lock(g_consoleMutex);
                std::cout << "[ERROR] Invalid selection. Please choose a number between 1 and " << available_maps.size() << ".\n";
            }
        } catch (...) {
            std::lock_guard<std::mutex> lock(g_consoleMutex);
            std::cout << "[ERROR] Invalid input. Please enter a valid number.\n";
        }
    }
}

int main(int argc, char* argv[]) {

    std::unordered_set<std::string> knownDevices_macs;    // List of MACs we loaded from the new JSON config


    // Sets the console to UTF-8 encoding keyboard encoding
    SetConsoleOutputCP(CP_UTF8);
    SetConsoleCP(CP_UTF8);

    // Set process priority to elevated
    SetPriorityClass(GetCurrentProcess(), ABOVE_NORMAL_PRIORITY_CLASS);

    std::cout << "[INFO]: Program start! [Vers. " << APP_VERSION << "]" << std::endl; 

    // Read and write all config/map files next to the executable, independent of the working directory
    g_config_dir = get_executable_dir();
    std::cout << "[INFO] Config folder: " << g_config_dir.u8string() << std::endl;

    // Ensure teardown runs on console close / Ctrl+C
    SetConsoleCtrlHandler(ConsoleCtrlHandler, TRUE);

    // Load hardware (MACs, roles) first
   try {
    // 0. Load general settings (e.g. names of other config files, Default Brightness, Characteristic UUID etc.)
    if (!load_master_config(CONFIG_FILENAME)) {
        std::cerr << "[FATAL]: The main configuration could not be loaded." << std::endl;
        // --- INSERT CODE HERE ---
        std::cout << "Press [Enter] to exit the program..." << std::endl;
        std::cin.ignore(); // Clears the buffer
        std::cin.get();    // Waits for the enter key to be pressed
        // ------------------------------
        return -1;
    }

    // 1. Load hardware (MACs, roles)
    if (!load_known_devices(KNOWN_DEVICES_FILENAME)) {
        std::cerr << "[FATAL]: Hardware configuration could not be loaded." << std::endl;
        return -1;
    } else {
        // Create MAC list from the loaded hardware devices (for the scan)
        std::cout << "[OK] Device config loaded. Number of device types: " << count_if(g_knownDevices.begin(), g_knownDevices.end(), [](const auto& dev) { return !dev.address.empty(); })  << std::endl;
        for (const auto& dev : g_knownDevices) {
            if (!dev.address.empty()) {
                // We add the MAC. If it is capitalized/lowercase in the config,
                // we should normalize it here (e.g. all to lowercase), 
                // so that the comparison in the scanner works safely.
                std::string mac = dev.address;
                canonicalize_mac(dev.address, mac); // Ensure again that it is in the correct format
                knownDevices_macs.insert(mac);
                std::cout << "[INFO] Last known device: " << dev.instrument 
                        << " | MAC: " << dev.address 
                        << " | last seen: " << dev.last_connected << std::endl;
            }
        }
    }

    // 2. Load commands (Hex-to-SimConnect)
    if (!load_command_map(get_commands_filename())) {
        std::cerr << "[WARNING] Commands could not be loaded. Functionality limited." << std::endl;
    }

    } catch (const std::exception& e) {
        std::cerr << "[CRITICAL ERROR] Exception caught: " << e.what() << std::endl;
        std::system("pause");
        return -1;
    }


    // WinRT teardown robustness between runs
    SimpleBLE::Config::WinRT::experimental_use_own_mta_apartment = true;
    SimpleBLE::Config::WinRT::experimental_reinitialize_winrt_apartment_on_main_thread = true;

    // SimConnect / WASM init (Non-blocking)
    wasmPtr = WASMIF::GetInstance();
    WASMIFGuard guard(wasmPtr);
    wasmPtr->setSimConfigConnection(SIMCONNECT_OPEN_CONFIGINDEX_LOCAL);
    wasmPtr->start();

    std::cout << "[INFO] Starting WASM connection to simulator in background..." << std::endl;

    // >>> NATIVE SIMCONNECT THREAD <<<
    std::thread nativeSimConnectThread([&]() {
        bool initial_aircraft_check_done = false;

        while (!g_ble.shuttingDown) {
            if (g_hSimConnectNative == NULL) {
                g_request_native_reset = false; // Nothing to reset - a request must not close the next new connection
                if (SUCCEEDED(SimConnect_Open(&g_hSimConnectNative, "BLE Bridge Native", NULL, 0, 0, 0))) {
                    SimConnect_AddToDataDefinition(g_hSimConnectNative, DEFINITION_AIRCRAFT_TITLE, "TITLE", NULL, SIMCONNECT_DATATYPE_STRING256);
                    SimConnect_AddToDataDefinition(g_hSimConnectNative, DEFINITION_ORBIT_DATA, "AUTOPILOT MASTER", "Bool", SIMCONNECT_DATATYPE_INT32);
                    SimConnect_AddToDataDefinition(g_hSimConnectNative, DEFINITION_ORBIT_DATA, "AUTOPILOT HEADING LOCK", "Bool", SIMCONNECT_DATATYPE_INT32);
                    SimConnect_AddToDataDefinition(g_hSimConnectNative, DEFINITION_ORBIT_DATA, "PLANE LATITUDE", "Degrees", SIMCONNECT_DATATYPE_FLOAT64);
                    SimConnect_AddToDataDefinition(g_hSimConnectNative, DEFINITION_ORBIT_DATA, "PLANE LONGITUDE", "Degrees", SIMCONNECT_DATATYPE_FLOAT64);
                    SimConnect_AddToDataDefinition(g_hSimConnectNative, DEFINITION_ORBIT_DATA, "PLANE HEADING DEGREES TRUE", "Degrees", SIMCONNECT_DATATYPE_FLOAT64);
                    SimConnect_AddToDataDefinition(g_hSimConnectNative, DEFINITION_ORBIT_DATA, "PLANE HEADING DEGREES MAGNETIC", "Degrees", SIMCONNECT_DATATYPE_FLOAT64);
                    SimConnect_AddToDataDefinition(g_hSimConnectNative, DEFINITION_ORBIT_DATA, "SIM ON GROUND", "Bool", SIMCONNECT_DATATYPE_INT32);
                    SimConnect_AddToDataDefinition(g_hSimConnectNative, DEFINITION_ORBIT_DATA, "TRAILING EDGE FLAPS LEFT PERCENT", "Percent", SIMCONNECT_DATATYPE_FLOAT64);
                    SimConnect_AddToDataDefinition(g_hSimConnectNative, DEFINITION_ORBIT_DATA, "PLANE ALT ABOVE GROUND", "Feet", SIMCONNECT_DATATYPE_FLOAT64);
                    SimConnect_AddToDataDefinition(g_hSimConnectNative, DEFINITION_ORBIT_DATA, "VELOCITY BODY Z", "Feet per second", SIMCONNECT_DATATYPE_FLOAT64);
                    SimConnect_AddToDataDefinition(g_hSimConnectNative, DEFINITION_ORBIT_DATA, "VERTICAL SPEED", "Feet per minute", SIMCONNECT_DATATYPE_FLOAT64);
                    SimConnect_AddToDataDefinition(g_hSimConnectNative, DEFINITION_ORBIT_DATA, "SIMULATION RATE", "Number", SIMCONNECT_DATATYPE_INT32);
                    
                    SimConnect_MapClientEventToSimEvent(g_hSimConnectNative, EVENT_SIM_RATE_INCR, "SIM_RATE_INCR");
                    SimConnect_MapClientEventToSimEvent(g_hSimConnectNative, EVENT_SIM_RATE_DECR, "SIM_RATE_DECR");

                    // Re-check the aircraft whenever MSFS loads a different one or starts a flight
                    SimConnect_SubscribeToSystemEvent(g_hSimConnectNative, EVENT_AIRCRAFT_LOADED, "AircraftLoaded");
                    SimConnect_SubscribeToSystemEvent(g_hSimConnectNative, EVENT_SIM_START, "SimStart");
                    
                    std::cout << "[INFO] Native SimConnect connection established for A-Vars and Events." << std::endl;
                    initial_aircraft_check_done = false;
                }
            }
            if (g_hSimConnectNative) {
                HRESULT hr = SimConnect_CallDispatch(g_hSimConnectNative, MyNativeDispatchProc, NULL);
                
                bool reset_requested = g_request_native_reset.exchange(false);
                if (FAILED(hr) || reset_requested) {
                    if (FAILED(hr)) {
                        std::cout << "\n[SIMCONNECT] Native connection lost! Will attempt to reconnect..." << std::endl;
                    }
                    HANDLE h = g_hSimConnectNative;
                    g_hSimConnectNative = NULL;
                    SimConnect_Close(h);
                    // The WASM (WAPI) connection went with it, even if WAPI hasn't noticed: restart that too
                    g_request_wasm_restart = true;
                } else {
                    // Periodic refresh of Orbit Data to drive SimRate tracking
                    SimConnect_RequestDataOnSimObject(g_hSimConnectNative, REQUEST_ORBIT_DATA, DEFINITION_ORBIT_DATA, SIMCONNECT_OBJECT_ID_USER, SIMCONNECT_PERIOD_ONCE);
                    
                    // Trigger auto load the very first time the plane fully connects
                    if (g_discoveryFinished && !initial_aircraft_check_done) {
                        initial_aircraft_check_done = true;
                        std::cout << "\n[SIMCONNECT] Auto-requesting current aircraft to load mapping..." << std::endl;
                        SimConnect_RequestDataOnSimObject(g_hSimConnectNative, REQUEST_AIRCRAFT_TITLE, DEFINITION_AIRCRAFT_TITLE, SIMCONNECT_OBJECT_ID_USER, SIMCONNECT_PERIOD_ONCE);
                    }
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100)); // Base SimConnect loop rate
        }
        if (g_hSimConnectNative) {
            SimConnect_Close(g_hSimConnectNative);
            g_hSimConnectNative = NULL;
        }
    });
    nativeSimConnectThread.detach();

    // >>> SIM RATE MONITORING THREAD <<<
    g_simRateController = new SimRateController(g_simRateConfig);
    std::thread simRateTelemetryThread([&]() {
        while (!g_ble.shuttingDown) {
            if (g_simRateController && g_hSimConnectNative && g_orbitDataReady) {
                // Safely extract the latest values
                double v_speed_fpm;
                int s_rate;
                {
                    std::lock_guard<std::mutex> lock(g_orbitDataMutex);
                    v_speed_fpm = g_latestOrbitData.vertical_speed;
                    s_rate = g_latestOrbitData.simulation_rate;
                }
                
                // Convert Feet Per Minute to Feet Per Second to match array sensitivity expectations
                double v_speed_fps = v_speed_fpm / 60.0;
                
                // Run the rolling array logic (which handles its own deadband & state)
                g_simRateController->processTelemetry(v_speed_fps, s_rate);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(g_simRateConfig.sampling_interval_ms)); // Polling rate
        }
    });
    simRateTelemetryThread.detach();

    // >>> HEARTBEAT THREAD <<<
    std::thread heartbeatThread([&]() {
        bool was_connected = false;
        int check_counter = 0;

        while (!g_ble.shuttingDown) {
            std::this_thread::sleep_for(std::chrono::seconds(1));

            // Restart WAPI when asked (sim lost or R). Done only here, so start() never runs from two threads.
            bool start_now = false;
            if (wasmPtr && g_request_wasm_restart.exchange(false)) {
                if (wasmPtr->isRunning()) {
                    wasmPtr->end(); // WAPI's worker sees this within ~0.5 s, closes its connection and exits
                    for (int i = 0; i < 40 && wasmPtr->isRunning(); i++) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    }
                    // The worker clears its connection a moment before it marks itself finished; a start()
                    // in that gap would open a connection with no worker serving it
                    std::this_thread::sleep_for(std::chrono::milliseconds(250));
                }
                if (wasmPtr->isRunning()) {
                    std::cout << "\n[SimPing] WASM connection did not close; will retry." << std::endl;
                    g_request_wasm_restart = true;
                } else {
                    start_now = true;
                }
            }

            if (wasmPtr) {
                if (wasmPtr->isRunning()) {
                    if (!was_connected) {
                        std::cout << "\n[OK] Connection to simulator (WASM module) established!" << std::endl;
                        was_connected = true;
                        g_simConnected = true;
                        // Backlights back on to the chosen brightness (only once setup has set them up -
                        // before that the start-up code does it, and setup prompts may be flashing a bezel)
                        if (initialBrightnessSet) {
                            send_brightness_to_all(backlight_target(), false);
                            std::cout << "[LIGHT] Simulator connected - backlights back on." << std::endl;
                        }
                    }
                    // Keep the line active by querying a common variable every 5 seconds
                    if (check_counter % 5 == 0) {
                        wasmPtr->getLvar("VerticalSpeed");
                    }
                } else {
                    if (was_connected) {
                        std::cout << "\n[SimPing] Lost Connection. Trying to reconnect..." << std::endl;
                        was_connected = false;
                        g_simConnected = false;
                        if (initialBrightnessSet) {
                            send_brightness_to_all(backlight_target(), false); // OFF, keeping the chosen brightness
                            std::cout << "[LIGHT] Simulator not connected - backlights OFF." << std::endl;
                        }
                    }
                    
                    // Periodically try to restart / notify user we are still looking
                    if ((check_counter % 10 == 0 || start_now) && !was_connected) {
                        if (g_discoveryFinished) {
                            std::cout << "[SimPing] Waiting for MSFS to start (FSUIPC WASM module needed)..." << std::endl;
                        }
                        wasmPtr->start();
                    }
                }
            }
            check_counter++;
        }
    });
    heartbeatThread.detach(); 
    // >>> END HEARTBEAT <<<

    // >>> BLE DEVICE HEALTH CHECK THREAD <<<
    // Every 2 s: ping the connected bezels and drop any that stopped responding. Then, if a bezel of this session
    // isn't connected (just lost, or missed by an earlier reconnect), ask the console loop to look for it:
    // straight away after a loss, then with growing pauses (5 s ... 60 s) while it stays missing.
    std::thread bleHealthCheckThread([&]() {
        int retry_delay_s = 0; // Pause after the last reconnect before searching again for a missing bezel
        while (true) {
            std::this_thread::sleep_for(std::chrono::seconds(2));
            if (g_ble.shuttingDown) break;

            // Only check connected devices if setup is complete
            if (!g_discoveryFinished) {
                continue;
            }
            // A reconnect is due or running: wait for its result
            if (g_trigger_auto_reconnect || g_reconnect_in_progress) {
                continue;
            }

            std::vector<std::pair<std::string, SimpleBLE::Peripheral>> peripherals_to_check;
            {
                std::lock_guard<std::mutex> lock(g_ble.m);
                for (auto& [mac, device] : g_ble.connected) {
                    peripherals_to_check.push_back({mac, device.p});
                }
            }

            std::vector<SimpleBLE::Peripheral> lost;
            for (auto& [mac, p] : peripherals_to_check) {
                bool ok = p.is_connected();
                if (ok) {
                    try {
                        // Attempt to read the Generic Device Name (Service 1800, Characteristic 2A00)
                        // Throws if device disconnected abruptly or response times out
                        p.read("00001800-0000-1000-8000-00805f9b34fb", "00002a00-0000-1000-8000-00805f9b34fb");
                    } catch (const std::exception&) {
                        ok = false;
                        std::lock_guard<std::mutex> lock(g_consoleMutex);
                        std::cout << "\n[BLE-PING] Device " << p.identifier() << " [" << mac << "] stopped responding!" << std::endl;
                    }
                } else {
                    std::lock_guard<std::mutex> lock(g_consoleMutex);
                    std::cout << "\n[BLE-PING] Device " << p.identifier() << " [" << mac << "] is no longer connected!" << std::endl;
                }
                if (!ok) {
                    // Drop only this bezel; the others keep working while it is looked for
                    {
                        std::lock_guard<std::mutex> lock(g_ble.m);
                        g_ble.connected.erase(mac);
                        g_activePeripherals.erase(mac);
                    }
                    lost.push_back(p);
                }
            }
            for (auto& peripheral : lost) {
                std::thread([p = peripheral]() mutable {
                    try { if (p.is_connected()) p.disconnect(); } catch (...) {}
                }).detach();
            }

            // Is any bezel of this session missing?
            std::vector<std::string> snapshotMacs;
            {
                std::lock_guard<std::recursive_mutex> lock(g_devicesMutex);
                for (auto const& [role, mac] : lastSessionDevices) snapshotMacs.push_back(mac);
            }
            bool any_missing = false;
            {
                std::lock_guard<std::mutex> lock(g_ble.m);
                for (const auto& mac : snapshotMacs) {
                    if (!g_ble.connected.count(mac)) { any_missing = true; break; }
                }
            }
            if (!any_missing) {
                retry_delay_s = 0;
                continue;
            }

            if (!lost.empty()) {
                // Just lost: search straight away (this also ends a role-assignment prompt, which blocks the loop)
                g_trigger_auto_reconnect = true;
                retry_delay_s = 5;
                continue;
            }
            // Still missing from before: retry later, but don't break into a setup prompt for it
            if (g_interactive_prompt_active) {
                continue;
            }
            auto since_last = std::chrono::steady_clock::now().time_since_epoch()
                            - std::chrono::steady_clock::duration(g_last_reconnect_end.load());
            if (since_last >= std::chrono::seconds(retry_delay_s)) {
                g_trigger_auto_reconnect = true;
                retry_delay_s = (retry_delay_s == 0) ? 5 : (std::min)(retry_delay_s * 2, 60);
            }
        }
    });
    bleHealthCheckThread.detach();
    // >>> END BLE HEALTH CHECK <<<

    // >>> COMBINED THREAD: ROLE SWITCH & LIGHT CONTROL <<<
    std::thread lightControlThread([&]() {
        bool s_was_pressed = false;
        bool m_was_pressed = false;

        DWORD myPid = GetCurrentProcessId();
        HWND hConsole = GetConsoleWindow();

        while (true) {
            HWND hForeground = GetForegroundWindow();
            DWORD foregroundProcessId = 0;
            GetWindowThreadProcessId(hForeground, &foregroundProcessId);

            // Focus check
            if ((foregroundProcessId == myPid || hForeground == hConsole || (hConsole && hForeground == GetParent(hConsole))) && !g_interactive_prompt_active) {
                
                // 1. ROLE SWITCH (Key 'S')
                bool s_is_down = (GetAsyncKeyState('S') & 0x8000) != 0;
                if (s_is_down && !s_was_pressed) {
                    perform_role_switch(true);
                }
                s_was_pressed = s_is_down;

                // 2. RELOAD COMMAND MAP (Key 'M')
                bool m_is_down = (GetAsyncKeyState('M') & 0x8000) != 0;
                if (m_is_down && !m_was_pressed) {
                    {
                        std::lock_guard<std::mutex> lock(g_consoleMutex);
                        if (g_hSimConnectNative) {
                            std::cout << "\n[SYSTEM] Re-querying current aircraft and reloading command map..." << std::endl;
                            SimConnect_RequestDataOnSimObject(g_hSimConnectNative, REQUEST_AIRCRAFT_TITLE, DEFINITION_AIRCRAFT_TITLE, SIMCONNECT_OBJECT_ID_USER, SIMCONNECT_PERIOD_ONCE);
                        } else {
                            // Find user friendly name for the current file
                            const std::string commandsFile = get_commands_filename();
                            std::string map_friendly_name = commandsFile;
                            for (const auto& [id, file] : g_settings.map_definitions) {
                                if (file == commandsFile) {
                                    auto name_it = g_settings.map_names.find(id);
                                    if (name_it != g_settings.map_names.end()) {
                                        map_friendly_name = name_it->second;
                                    }
                                    break;
                                }
                            }

                            if (load_command_map(commandsFile)) {
                                std::cout << "[SYSTEM] Command map (" << map_friendly_name << ") reloaded successfully." << std::endl;
                            } else {
                                std::cout << "[SYSTEM] Error reloading command map (" << map_friendly_name << ")." << std::endl;
                            }
                        }
                    }
                }
                m_was_pressed = m_is_down;

                // 3. BRIGHTNESS (0-4)
                int targetLevel = -1;
                if ((GetAsyncKeyState(VK_OEM_5) & 0x8000) || (GetAsyncKeyState('0') & 0x8000)) targetLevel = 0;
                else if (GetAsyncKeyState('1') & 0x8000) targetLevel = 1;
                else if (GetAsyncKeyState('2') & 0x8000) targetLevel = 2;
                else if (GetAsyncKeyState('3') & 0x8000) targetLevel = 3;
                else if (GetAsyncKeyState('4') & 0x8000) targetLevel = 4;

                if (targetLevel >= 0) {
                    uint8_t targetVal = level_to_brightness_byte(targetLevel);
                    send_brightness_to_all(targetVal);
                    {
                        std::lock_guard<std::mutex> lock(g_consoleMutex);
                        std::cout << "[LIGHT] Brightness set to 0x" << std::hex << (int)targetVal << std::dec << "." << std::endl;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(400));
                }
            } else {
                s_was_pressed = false;
                m_was_pressed = false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    });
    lightControlThread.detach();

    int result = 42; // Our "Magic Code" for the reconnect
    while (result == 42) {
        result = ble_run_session_scan_until_all_addresses(
            knownDevices_macs,
            g_settings.characteristicUUID,
            on_packet,
            false // is_reconnect = false for the first run            
        );

        if (result == 42) {
            std::cout << "\n[RECONNECT] Restarting BLE system...\n" << std::endl;
            
            // Important: Reset global flag
            g_ble.shuttingDown = false; 
            g_discoveryFinished = false;

            // Short pause for the Windows Bluetooth stack
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
    }

    return result; // Only here does the program actually end
}
