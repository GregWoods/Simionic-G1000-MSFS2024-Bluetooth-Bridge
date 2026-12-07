# Simionic SHB1000 Garmin G1000 MSFS2024 Bluetooth Bridge

Bridges Simionic G1000 hardware bezels to Microsoft Flight Simulator via Bluetooth LE, enabling direct button and encoder input without an iPad.

## Quick Start

### Prerequisites

- **Operating System: Windows 10 or 11 (64-Bit)**\
as the application exclusively targets x64 architecture.\
Obviously, if you download the code and compile it yourself, you can migrate as you please.
- **Bluetooth Adapter**\
Your PC must be able to do Bluetooth.
- **FSUIPC WASM Module**\
Allows manipulation of steering variables directly in MSFS. Download free at FSUIPC.com
- **Microsoft Flight Simulator (MSFS):**\
MSFS (2020 or 2024) must be installed and running.
- **Simionic Bezel Hardware:**\
The corresponding external hardware device (like the Simionic SHB1000) powered on and within Bluetooth range.

### Install
1. **System Preparation**
    1. Enable Bluetooth: Ensure the PC’s Bluetooth receiver is turned on.
    1. Install FSUIPC WASM Module: Your app uses the FSUIPC WAPI to talk to MSFS.
        * Download the FSUIPC WASM module (found on the FSUIPC.com download page).
        * Extract the fsuipc-lvar-module folder into the MSFS Community folder.
1. **Download and Extract this App**
    1. Go to the Releases section on the right side (need to be logged-in). 
    1. Download the standalone .zip file containing the Release build.
    1. Extract the .zip file to a permanent location on the PC\
    (e.g., C:\MSFS_Tools\BLE_Bridge\).
    **Important:** Ensure the .exe, .config, and .map files are all together in the exact same folder.
1. **First Time Setup & Connection**
    1. **Power on the Simionic Bezel**: Turn on your SHB1000 hardware.
       * Ensure it is not actively connected to an iPad or an other Bluetooth device (the bezel can only handle one connection).
   1. **Run this Bridge App**: Double-click *SHB1000_MSFS2024_BLE_Bridge.exe*
       * Note: Windows Defender SmartScreen might show a "Windows protected your PC" popup because the .exe is new and unsigned. Click More info -> **Run anyway**.
       * A black command shell window will open, indicating it is scanning for the Simionic SHB1000 device.
1. **Connect to the Simulator**
    1. Launch Microsoft Flight Simulator.
    1. Once the simulator reaches the main menu, *SHB1000_MSFS2024_BLE_Bridge.exe* will automatically connect to SimConnect and the WASM interface.
    1. Load into a flight with a Garmin G1000 in the cockpit (e.g. a Cesna 172 Skyhawk).\
       Test the connection by turning an encoder (e.g. the ALT) or pressing a button (e.g. the center CDI) on the Simionic bezel; the corresponding action will execute in the virtual cockpit.

## Usage / Slim-Doc

1. **Recognizing your Bezel**
    * **First Time**\
      When you run the app for the first time, it will scan for devices with *"SHB1000"* in their bluetooth device name.\
      If a device gets found, it will prompt you how you would like to connect the device:
      "**(P)FD, (M)FD, R(A)dio, S(K)IP?**"\
      In case there are several devices within range, you will get prompted for each one, so you can make one your PFD and the second one your MFD.\
      To facilitate identifying the physical device you are prompted for the relevant device will blink its backlight a couple of times.
    * **Next Time**\
      Next time the scan process will be quicker as the app has saved the MAC address(es) of you bezel(s) and what role (PFD, MFD) you connected it as.\
      It will use the last known role as the default so you only need to hit **[Enter]** at the prompt.
1. **Brightness of Backlight**
    * To adjust the brightness level of the bezel backlight, simply\
      Press **[1]** for **Low** ... **[4]** for **High**, and **[0]** or **[^]** (left of the 1) for **OFF**.
1. **Reconnect**
    * The app every so often checks if it is still connected to a) the simulator and b) the bezel.\
      Should either connection have gone lost in thin air, it automatically tries to reconnect.\
      Usually, you won't even notice the brief disconnect.\
      If you do, howeveer, you can also trigger the reconnect by hitting the **[R]** key on the app console.\
      **Note**: This needs to happen on the app console, NOT in the sim cockpit.\
      So you need to e.g. **[Alt]+[Tab]** out of the sim over the the bridg app real quick, hit **[R]** and tab back into the cockpit.
1. **Garmin Profiles**
    * **Determin Model**\
      The app will upon every start-up determin, which model airplane you are already sitting in and try to load the corresponding Garmin command map.\
      Should you not yet be in a cockpit, you can always trigger this manually by hitting the **[?]** key on the app console window. The app will then tell you the currently active model variant aircraft.\
      **Note**: From MSFS and the bridg app point of view, a passenger version Cesna 172 Skyhawk is different from a skydive, or cargo.
    * **Command Maps**\
      Depending on the plane version, different command maps are used to account for the Garmin model contained in the sim.\
      Currently, there are two command maps enclosed in the release:
      1. Standard Garmin G1000 (e.g. in C172 Skyhawks)
      2. G1000NXi with separate GMC 710 (e.g. in C208 Grand Caravan)
    * **Automatically Assigning Maps to Unknown Aircraft**\
      When you load an aircraft variant the bridge app hasn't seen before, it will intelligently compare the new aircraft's name to the planes in your history. If it finds a similar name, it will suggest a map assignment and pause with an interactive prompt:
      ```text
      Suggestion: Apply the 'Cessna 208 Cargo' command map.
      Press [Y] (and Enter) to ACCEPT, or [N] for other options.
      ```
      * If you press **[Y]**, the map is permanently assigned to this variant.
      * If you press **[N]**, the app will display a numbered list of all available command maps so you can manually select the correct one.
    * **Manually Assigning a Map**\
      If you realize an aircraft is using the wrong map, or if you skipped the prompt, you can manually re-assign the map at any time. Just press **[A]** on the app console. This will temporarily pause background inputs and let you choose a different map for your current aircraft from the menu.
    * **Reload Command Map**\
      If for some reason you feel the Garmin on your desk does not properly steer the Garmin in the sim, you might want to reload the Garmin Command Map once more.\
      Hit **[M]** on the app consol to trigger a reload of the configured map. This will, incidentally, also trigger a recheck which aircraft you are in. So if, for example, you flew the last mission in a Cesna 172 Skyhawk and are now in the cockpit of a C208 Grand Caravan, simply **[Alt]+[Tab]** over to the bridg app, hit the **[M]** key and **[Alt]+[Tab]** back into the cockpit.
1. **Swap Roles**
    * If you have two SHB bezels, one to use as your PFD, the other as MFD and you just happened to place them on your desk in the other order (left/right) you can simply swap their roles by hitting the **[S]** key.\
    The PFD then becomes MFD and vice versa.\
    You can also apply this trick if you only have one bezel.\
    Hitting the **[S]** key will allow you to steer the cockpit's MFD using the same bezel. Don't forget to swap back to bring it back into PFD mode...\
    Needless to say, this only swaps the button input, but NOT what you see on a screen you might have plugged into the bezel...
1. **Assign Roles Manually**
    * If a hardware device somehow lost its role (e.g., after an unexpected reconnection) or you want to explicitly overwrite its persistent assignment without swapping, you can press **[L]**.
      The application will loop over all known devices and prompt you to enforce a new role (`P=PFD`, `M=MFD`, `R=RADIO`). While it asks about a bezel, that bezel's backlight flashes so you can tell which one it is. Your choice will be immediately saved.
    * While the simulator isn't connected (the `[SimPing]` messages), the bezel backlights are switched OFF. They come back on at your chosen brightness (the config default, or what you last set with [1]-[4]) as soon as the simulator connects again.
    * At start-up, known bezels with `"auto_reconnect": true` in `SHB1000_known_devices.config` (the default for bezels the app has saved) are connected straight to their saved role without asking. New bezels, and known ones with `"auto_reconnect": false`, flash their backlight and ask for a role.
1. **Print Commands to Console**
    * By default, the bridge silently passes button inputs from the bezel directly to the simulator.
    * If you want to see which buttons emit which hex-code byte and which MSFS command they map to, you can press **[C]** on the app console. This will toggle command printing on or off.
1. **Console Shortcuts Quick Reference**
    * **[H]**: Show **H**elp menu with this list.
    * **[Y]** / **[N]**: Respond to prompts (e.g. Map Assignment).
    * **[1] - [4]** / **[0]**: Adjust Backlight Brightness.
    * **[A]**: Manually **A**ssign a new Command Map for the current aircraft.
    * **[M]**: Reload Command **M**ap and recheck current aircraft.
    * **[O]**: Toggle the **O**rbiter function securely from the console.
    * **[R]**: Force **R**econnect to Simionic Bezels and MSFS.
    * **[S]**: **S**wap the roles of your devices (PFD <-> MFD).
    * **[C]**: Toggle **C**ommand output printing in the console.
    * **[X]**: Toggle the e**X**cellerate SimRate auto-correction (auto-speed up/down based on vertical speed stability).
    * **[-]**: Explicitly turn OFF eXcellerate. NOTE: The eXcellerate function will also automatically be turned OFF (and the SimRate returns to 1x securely) as soon as any input is registered from the bezel (button push, dial turn).
    * **[?]**: Determine currently connected aircraft name.
    * **[Q]**: **Q**uit the application gracefully.

1. **New Features in Recent Versions**
    * **Go Get Gas, Dude! (GGGD) Alarm**: A short acoustic reminder pattern chiming when configuring the aircraft for final approach to remind the pilot in a career setting to use keyboard commands to buy virtual fuel before touching down. This feature acts entirely transparently of virtual sim fuel tanks. It is optional and can be switched off in `SHB1000.config` using the `"refuel_reminder"` property inside the `"general"` block.
    * **Long Press Support (introduced in v1.0.5)**: A long press of buttons is now supported. Alternative commands for a long press can be configured in the `.map` files. The hex key for a long press command must be the button code with the suffix `_L` (or `_l`, e.g., `PFD_4A_L = ...`).
    * **Command Maps syntax**: Mapping files use a simple `PREFIX_CODE = "Command"` format, where the prefix determines the active role (e.g. `PFD_C0`, `MFD_C0`). This is a recent architecture overhaul to allow very simple swapping of device roles on the fly!
    * **Knob acceleration (`fast` flag)**: Every knob click is one step in the sim. A line ending in `fast` (after the closing quote, e.g. `PFD_44 = "(>K:HEADING_BUG_INC)" fast`) marks the knob for acceleration: once `fastTurnSensitivity1` is set (e.g. 40 = 25+ clicks/s), each click of a fast turn counts `fastTurnIncrements1` steps, and stray wrong-way clicks during a fast turn (encoder bounce) are ignored. Acceleration is off by default: measured in MSFS, a fast half turn still delivers about 15 of its 17 clicks, so one step per click is closest. The supplied maps mark HDG and CRS, so turning it on only needs the config value.
    * **VS/FLC Combo to Swap Displays**: You can now swap the roles of your bezels (PFD <-> MFD) directly from the hardware! Simply press the **VS** and **FLC** buttons simultaneously on the bezel. A short high-pitch confirm beep will sound on success.
    * **Orbiter Function**: Need a break while sightseeing? We introduced an "Orbiter" feature. While flying with Autopilot and HDG mode engaged, press **NAV** and **HDG** simultaneously. The AP will fly a continuous circle (orbit) around the point where you engaged it. The bridge app will calculate the wind correction and continuously feed shifting heading commands to MSFS. Press the combo again, or hit HDG or AP buttons to disengage. It provides varied audio beeps so you know when engagement succeeded, failed, or canceled.
    * **eXcellerate (Auto SimRate Controller)**: Dynamically adjusts your Simulator Rate based on the vertical speed. It watches for stable cruising periods automatically speeding you up (up to maximum allowed rate 16x) and will forcefully drop you down to 1x the moment turbulence or other severe altitude fluctuations occur. You can configure aggressiveness, window-sizes and cooldown periods from the `SHB1000.config`. Toggle on/off by pressing **[X]** in the console. Furthermore, any interaction with the bezel device, or pressing **[-]**, immediately turns the function off and securely returns the simulation to 1x.
    * **Toggle Help**: Added a simple console command (**[H]**) to show the help menu inline without searching for the docs.

1. **Quit and Autostart**
    * **Ending the Bridge**\
      When you are done flying for the day and like to quit the bridge app as well, simply hit **[Q]** on its consol. The app like then gracefully shut down.\
      Should this for some reason not work, you obviously can always kill the process in the task manager. Simply look for the EXE's name under Tasks and (right click) end the task.
    * **Autostart**\
      You can also make the bridge app start automatically when you start MSFS.\
      How exactly this is done would exceed the scope of this documentation. But it's not rocket science. Simply ask Gemini in "AI Mode" "How can I make my G1000 bridge app start automatically when I start MSFS2024?". They will tell you exactly how to do it. And if you like, you can do the same for ending it. Ask Gemini how to do it and tell them there is a funktion that gracefully shuts down the app when hitting **[Q]**.
1. **For PROs - Working on the Config Files**
   This app comes preconfigured and deliberately takes care of many things as a "learning" from your actions. But it is also open for tweaking its behavior by directly amending the config files.\
   If you feel so enclined, here is what you can do (might want to copy/paste the files you used so far as a backup somewhere in case you want to roll-back your changes):
    * **Base Configuration**\
      The base configuration of the bridge app is done in the file "**SHB1000.config**". This is the only filename that is hard coded into the app and therefore needs to have specifically this name.\
      There are 4 sections in this JSON format file:
      1. "**general**"
          It defines the highest level behavior of the app.\
          How long until the scan for bluetooth devices times out.\
          What is the file called, that containes the log of the last connected devices for easier connection the next time around.\
          Which command map should be the default one to use.      
      1. "**devices**"
      It defines configuration(s) for different on desk sim devices.\
      Currently, it only holds the config for the SHB1000 Garmin devices from Simionic. But you can also add e.g. their radio device or who knows what else might work.
          Section name ("SHB1000") is also (part of the) bluetooth name the app will scan for and try to connect if configured in this file.\
          The UUID of the bluetooth service data is exchanged on.\
          The UUID of the bluetooth characteristic data is exchanged in.\
          The UUID of the bluetooth characteristic one can set the brightness of the backlight.\
          The default brightness of the backlight.\
          For knobs marked `fast` in the map: the average time per click (in milliseconds) at or below which a turn counts as fast (`fastTurnSensitivity1`, default 0 = off; 40 = 25 clicks/s).\
          How many steps each click of a fast turn equals (`fastTurnIncrements1`, default 2).\
          An optional second, faster band (`fastTurnSensitivity2`, 0 = off) and its steps per click (`fastTurnIncrements2`).\
          How long a pause needs to be (in milliseconds) so an input is interpreted as a new turn signal (`newTurnPause`).\
          Bounce filter for `fast` knobs: up to `bounceMaxClicks` (default 2) wrong-way clicks are ignored when they arrive within `bounceWindowMs` (default 150) of a fast click the other way.\
          The pause between the steps of one input (`stepSpacingMs`, default 5 ms). MSFS takes repeats sent back to back, but they then land in one frame and e.g. the heading bug jumps; a few ms between steps makes it move like a real knob.\
          The radius (in NM) used by the Orbiter function (`orbitRadius`).\
          The heading correction angle (in degrees) when far from the orbit center (`orbitHeadingCorrectionFar`).\
          The heading correction angle (in degrees) when near the orbit center (`orbitHeadingCorrectionNear`).\
          An optional "Go Get Gas, Dude!" flag (`refuel_reminder`) to softly chime when on final approach to remind the pilot to refuel the aircraft via a macro. (False by default).
      1. "**maps**"
      This section is a list of configurations for different Garmin device command maps.\
      Currently, there are two maps supplied with the project. For a standard Garmin G1000 as it is e.g. built into the Cesna C172 Skyhawks of MSFS2024, and the newer version G1000 NXi with a cenrtal GMC 710 panel as it can be found in the sim of the Cessna 208 Grand Caravan.\
          The user friendly name of the command map as it will be displayed on the screen.\
          The physical file name of the command map on the hard disk.\
          The logical ID for internal handling in the app.
       1. "**aircraft_history**"
      This section logs which type and variant aircraft has been flown while running the bridge app and which command map has been used.\
      If a model/variant is flownd for the first time but should use a different map than the default one, this currently still needs to be reconfigured manually here.\
          The section name is the aircraft model and variant as it comes automatically via the bridge from MSFS.\
          The logical map ID of the command map to be used in this model aircraft.\
          The timestamp when an aircraft of this type was last used with the bridge app.   
    * **Known Devices**\
      "**SHB1000_known_devices.config**" holds information regarding which physical bluetooth sim devices have been used by the bridge app.\
      The shall make the scan and connect easier as the app can look for known devices you own rather than needing to perform a general scan all the time.\
      There will be one entry for each device ever connected to your bridge app.\
      The file comes preconfigured with 3 datasets for the three most intuitive roles: One each for PFD, MFD, and RADIO (as Simionic also offers the later).
      1. "**devices**"
          There is an attribute holding the MAC address of the device you connected via the bridge.\
          What type the device was (usually I guess it will be an SHB1000 G1000 bezel - but could also be the radio - or who knows what else).\
          What instrument it was used for (PFD, MFD etc.).\
          Whether it was positioned on the left or right side. Important if you have two bezels and use one as PFD, the other as MFD and you sometimes fly as captain and some times as first officer.\
          The timestamp when the device was last connected.\
          Whether you would like the bridge app to automatically reconnect it in case it ever goes missing (true I guess in most cases).


## Building from Source

### Prerequisites

- **Visual Studio 2022** with "Desktop development with C++" workload (includes CMake and Ninja)
- **MSFS SDK** - In MSFS, enable Developer Mode, and download the SDK. Install to default location (`C:/MSFS 2024 SDK`)
- **Bluetooth adapter** on your PC

### Clone and Build

```
# Clone with submodules
git clone --recurse-submodules https://github.com/GregWoods/Simionic-G1000-MSFS2024-Bluetooth-Bridge.git
cd Simionic-G1000-MSFS2024-Bluetooth-Bridge

# If you already cloned without submodules:
git submodule update --init --recursive
```

Open "x64 Native Tools Command Prompt for VS 2022" and run:

```
# Configure
cmake --preset debug

# Build
cmake --build --preset debug
```

### Run

```
# Main bridge application (requires MSFS running)
build\debug\SHB1000_MSFS2024_BLE_Bridge.exe

# BLE scanner utility - discover nearby Bluetooth LE devices
build\debug\ble_scanner.exe
```

Use `ble_scanner` first to verify your Bluetooth adapter works and to find your G1000 bezel's device info.

### Troubleshooting

**Bluetooth adapter not found?** Verify you built 64-bit:
```
dumpbin /headers build\debug\SHB1000_MSFS2024_BLE_Bridge.exe | findstr /C:"machine"
```

**CMake can't find SimConnect?** Ensure the SDK is installed at `C:/MSFS 2024 SDK`. If installed elsewhere, update `SIMCONNECT_SDK_ROOT` in `CMakePresets.json`.

### Development in VS2022

1. Open the folder in VS2022 (File > Open > Folder)
2. VS will auto-detect CMakePresets.json
3. Select "debug" or "release" preset from the configuration dropdown
4. Build with Ctrl+Shift+B, debug with F5

If CMake doesn't activate: Tools > Options > CMake > check "Use CMake when both CMakeLists.txt and solution are present"

## Background

The Simionic G1000 bezels normally work in two modes:
- **iPad mode**: Bezel sends inputs to iPad via BLE, iPad displays G1000 and relays to MSFS.\
  VR users experience noticeable latency and not all functionality is supported by the Simionic app.
- **LCD mode**: Special Simionic screen with USB serial.\
  Extra hardware cost and shipping one piece around the world from China.

This project enables a **third option**: The bezels sends Bluetooth BLE input signals directly to this bridge app, which updates MSFS via SimConnect/HVars with minimal latency.\
Of course you can still stick an iPad with the *DeskSpace* display export app installed, or a regular 10'' portable monitor into the bezel for maximum emergence.

## Kudos
Kudos to [GregWoods](https://github.com/GregWoods) for the original idea and project.\
You find it linked above as the root of this fork.
