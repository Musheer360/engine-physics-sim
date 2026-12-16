# 1:1 Multi-Engine Physics & Acoustic Simulator

A Windows C++20 simulator with eight engine configurations. Cylinder and crank dynamics, 1D gas propagation and acoustic excitation run at 96 kHz. The stereo mixer runs at 48 kHz and WASAPI handles playback at the endpoint rate. Direct3D 11 draws the engine, gas paths, scope, spectrum and instruments procedurally. There are no runtime recordings, meshes, textures or fonts.

[Engineering review and measurements](ENGINEERING.md) | [Test results](tests/results) | [Model parameters](src/engine_spec.h)

The name describes the project's aim. Public ratings anchor the models. Intermediate reference points, some effective geometry, acoustic gains and damage thresholds remain estimates.

## Engines

| Key | Engine | Firing sequence | Limit setting in RPM | Options |
|---|---|---|---|---|
| F1 | Porsche 911 GT3 992 | 1-6-2-4-3-5 | 9,000 | Individual throttles, VarioCam, exhaust flaps |
| F2 | Toyota Supra A80 2JZ-GTE | 1-5-3-6-2-4 | 6,800 / 7,200 | Sequential turbo, recirculating relief or Stage-2 surge |
| F3 | Suzuki Hayabusa Gen 3 | 1-2-4-3 | 11,000 | SRAD and 299 km/h governor |
| F4 | Maruti Suzuki Swift K12N | 1-3-4-2 | 6,250 | Dual VVT, staggered fuel cut |
| F5 | Royal Enfield Interceptor 650 | 1-2 at 270/450 degrees | 7,500 | Air/oil cooling, twin silencers |
| F6 | Hero Splendor Plus | Single, once per 720 degrees | 8,800 | Air cooling, four speeds |
| F7 | Dodge Challenger SRT Hellcat | 1-8-4-3-6-5-7-2 | 6,200 / 6,500 | 2.38 L or Redeye 2.70 L supercharger on the simulated six-speed |
| F8 | Lamborghini Aventador SVJ | 1-12-4-9-2-11-6-7-3-10-5-8 | 8,700 | 6.5 L NA 60° V12, Dual-VVT, 3-stage VIS, 7-speed ISR, active exhaust |

## Build and run

Use Windows x64, AVX2/FMA, Direct3D 11 and Python with Zig. In the project directory, activate the local environment if present. To install the tested versions in a new environment, run the following commands.

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install ziglang==0.15.2 numpy scipy
.\build.ps1
.\GT3PhysicsSim.exe
```

For the whole test suite run `.\verify.ps1 -Live`. Omit `-Live` for headless execution. The live test opens the app, plays the scenarios and records a short device-rate WAV in `tests/tmp_live`. Offline WAVs and traces are regenerated in `tests/captures`. The WAV and BMP files are ignored by Git.

For the dyno and road test alone, run

```powershell
python -m ziglang c++ -std=c++20 -O3 -mavx2 -mfma -DNDEBUG -Wall -Wextra -Wno-unused-parameter -Isrc tests\validate_physics.cpp -o validate_physics.exe
.\validate_physics.exe
```

## Driving, gearboxes, starters and damage

Each of the eight vehicles models its real OEM transmission (`src/transmission_acoustics.h`) and 12V starter motor (`src/starter_acoustics.h` & `src/engine_spec.h`) with zero static assets:
- **Transmissions & shifting:** Exact gear/head/drop/hypoid/sprocket tooth counts, per-gear & coast-flank decel mesh whine, enclosed chaincase acoustics (`Splendor`), temperature-dependent Petrov wet-clutch oil drag (`N → 1` clunk on `Hayabusa`, `RE 650`, `Splendor`), two-stage mechanical shift linkages & synchro chirps (`GT3 GC4.90`, `Supra V160`, `Hellcat TR-6060`, `Swift 5MT`), neutral countershaft rollover chatter (silencing when the clutch is pressed; Stage-2 SMF vs Stock DMF on `Supra`), 1-DOF driveline backlash thud, and clutchless **50 ms Corsa ISR hydraulic tunnel slam + WOT spark-cut shotgun crack** on `Aventador SVJ` plus **48 ms bidirectional S.I.R.S. quickshifter** on rolling shifts for `Hayabusa`.
- **12V Starter electromechanics & acoustics:** Real linear DC back-EMF, battery SOC/ESR voltage droop (supercapacitor-stiff on `SVJ`), unilateral ORC/sprag reflected armature inertia, two-stage solenoid Bendix clacks on cars (`Denso PMGR` on `GT3`, `Nippondenso OSGR` on `Supra 2JZ` & `Hellcat V8`, `Suzuki PMGR` on `Swift`, `Bosch/SEG 2.2 kW` on `SVJ`) vs. zero-bendix one-way sprag/idler/chain cranking on motorcycles (`Hayabusa`, `270°/450°` `RE 650`, `0.5×` `Splendor`), authentic seized-engine single solenoid click without crank rotation, and post-catch ORC/sprag freewheel spin-down.

Auto Drive starts cold with ignition off, cranks, settles into a 2.8 s neutral idle, performs two crisp neutral rev blips with lift-off decay, settles back to idle for 1.8 s, launches hard, pulls every gear right to ~97% redline and top gear deep toward real Vmax/governor, holds for four seconds, then brakes firmly with aggressive heel-toe rev-matched downshifts back to neutral. Dyno Hold, Dyno Sweep and Auto Drive protect against new damage. The dyno overlay uses stock reference points in both boost modes.

In Free Rev and Drive Manual, damage is enabled by default. Press **D** (or click the **`[D] DMG`** button in the status bar) to toggle it. Watch the readout under the engine for coolant or head temperature, oil temperature and pressure, piston clearance, clutch temperature, battery charge, intake air temperature (with stationary intercooler/airbox heat soak and ECU high-IAT/overheat/knock spark retard), synchro wear and warnings. A seized or broken engine cannot crank or start a dyno pull and displays procedural thermal/fracture cutaway cues. A broken blower belt winds down smoothly to natural aspiration. A burned clutch glows on the flywheel/clutch drum and transmits only a fraction of its prior torque, and stripped gears are tracked independently per gear. **RESET ENGINE** or **Backspace** repairs all damage. Disabling damage preserves existing failures while protecting the starter and battery. Live **Altitude (`0–4,000 m`)**, **Ambient Temp (`-10..+45°C`)**, **Humidity (`10–95%`)** and **Road Grade (`-10..+12%`)** sliders are available in the **`SOUND`** tab.

## Controls

| Input | Action |
|---|---|
| **`F1` – `F8`** (or click top cards) | Switch Engine (`GT3` / `Supra 2JZ` / `Hayabusa` / `Swift K12N` / `RE 650` / `Splendor` / `Hellcat V8` / `SVJ V12`) |
| **`SPACE` / `W` / `Up`** (or drag bar) | Throttle pedal |
| **`S` / `Down`** (or drag bar) | Brake pedal |
| **`C` / `Shift`** (or drag bar) | Clutch pedal (hold `>55%` to shift in `CLUTCH: MANUAL`; clutchless on `F8 SVJ ISR` and rolling `F3 Hayabusa` quickshifts) |
| **`E` / `Q`** or **`1`–`7`**, **`N` / `0`** | Shift Up / Down / Direct Gear (`1`–`7` on SVJ) / Neutral |
| **`A`** (or **`AUTO DRIVE`** button) | Start real-life Cold-Start Auto Drive (`Off -> Ign -> Starter -> N -> Max -> Hold -> N`) |
| **`Tab`** | Cycle modes (`Free Rev` / `Drive Manual` / `Auto Drive` / `Dyno Hold`) |
| **`Enter`** | Start/Stop Auto Drive (in Auto Drive) or Start Automated WOT Dyno Pull |
| **`F11` / `Alt+Enter`** (or **`FULL`** btn) | Toggle Borderless Fullscreen (`Esc` exits fullscreen first) |
| **`D`** (or click **`[D] DMG`**) | Toggle mechanical damage (preserves existing failures) |
| **`SOUND` tab sliders** | Live Altitude (`0–4,000 m`), Ambient Temp (`-10..+45°C`), Humidity (`10–95%`), Road Grade (`-10..+12%`) & `ISA RESET` |
| **`I`** / **`K`** | Hold 12V Starter / Toggle Ignition On-Off |
| **`X`** / **`G`** | Cycle Exhaust Valve (or Supra Boost / Hellcat Stock-Redeye Pulley) / Toggle Final Drive Ratio |
| **`M`** / **`V`** / **`R`** / **`Backspace`** | Cycle Mic Position / Toggle Full Engine vs. Cyl Zoom / Record device-rate stereo WAV / Reset |
