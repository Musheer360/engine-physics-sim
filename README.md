# 1:1 Multi-Engine Physics & Acoustic Simulator

A native Windows C++20, hardware-accelerated, **zero-static-asset** 1:1 Internal Combustion Engine Physics & Real-Time Acoustic Simulator featuring **7 researched real-world engines** (4 global icons + 3 Indian icons), Direct3D 11 + 4× MSAA Ange-inspired low-key silhouette visuals, and native 48 kHz IEEE-Float WASAPI audio computed live at 96 kHz with AVX2+FMA3.

> **Zero static media assets:** No `.wav`, `.mp3`, `.png`, `.jpg`, `.obj`, or `.ttf` files are used at runtime. Every sound sample is synthesized from 96,000 Hz 1D compressible pipe wave propagation, Levine-Schwinger open-pipe radiation, turbulent eddy micro-jitter, AVX2 2,048-tap FIR spatial convolution, and mechanical/turbo acoustics. Every cylinder bore, piston, forged H-beam conrod, orthographic crankshaft, glowing exhaust header, turbo impeller, oscilloscope, FFT, dyno curve, and HUD glyph is rendered procedurally on the GPU.

---

## Researched 1:1 Engine Library (`src/engine_spec.h`)

| Key | Engine | Layout & Firing | Bore × Stroke (Disp.) | Conrod / CR | Idle / Redline | Gearbox & Final | Verified Sim Output (Factory Spec) |
|---|---|---|---|---|---|---|---|
| **`F1`** | **Porsche 911 GT3 (992)** | 4.0L Flat-6 (`1-6-2-4-3-5`) | `102.0 × 81.5 mm` (`3,996 cc`) | `140.0 mm` / `13.3:1` | `850` / `9,000 RPM` | 6-Spd (`4.30` / `3.97`) | `485 PS` (`510 PS`) / `451 Nm` (`470 Nm`) — `0–100: 3.45 s` |
| **`F2`** | **Toyota Supra MK4 (`2JZ-GTE`)** | 3.0L Twin-Turbo I6 (`1-5-3-6-2-4`) | `86.0 × 86.0 mm` (`2,997 cc`) | `142.0 mm` / `8.5:1` | `720` / `7,200 RPM` | V160 6-Spd (`3.133` / `3.266`) | Stock: `328 PS` (`328 PS`) / `441 Nm` (`440 Nm`) — `0–100: 5.16 s`<br>Stage-2 (+1.32b): `569 PS / 640 Nm` |
| **`F3`** | **Suzuki Hayabusa Gen 3** | 1.34L Hyperbike I4 (`1-2-4-3`) | `81.0 × 65.0 mm` (`1,340 cc`) | `119.5 mm` / `12.5:1` | `1,150` / `11,000 RPM` | 6-Spd (`3.811` total) | `192 PS` (`190 PS`) / `138 Nm` (`150 Nm`) — `0–100: 3.66 s` |
| **`F4`** | **Maruti Suzuki Swift `K12N`** *(India)* | 1.2L DualJet Dual-VVT I4 (`1-3-4-2`) | `73.0 × 71.5 mm` (`1,197 cc`) | `137.5 mm` / `12.0:1` | `750` / `6,500 RPM` | 5-Spd (`4.388` / `4.687`) | `90.7 PS` (`89.7 PS`) / `113 Nm` (`113 Nm`) — `0–100: 9.71 s` |
| **`F5`** | **Royal Enfield Interceptor 650** *(India)* | 648cc 270° Parallel-Twin (`1-2`) | `78.0 × 67.8 mm` (`648 cc`) | `124.5 mm` / `9.5:1` | `1,200` / `7,500 RPM` | 6-Spd (`5.195` total) | `46.9 PS` (`47.6 PS`) / `52.7 Nm` (`52.3 Nm`) — `0–100: 5.89 s` |
| **`F6`** | **Hero Splendor Plus** *(India)* | 97.2cc Air-Cooled 2V Single (`0.5×`) | `50.0 × 49.5 mm` (`97.2 cc`) | `94.2 mm` / `9.9:1` | `1,400` / `8,800 RPM` | 4-Spd (`11.698` total) | `7.91 PS` (`8.02 PS`) / `7.83 Nm` (`8.05 Nm`) — `0–60: 7.68 s` |
| **`F7`** | **Dodge Challenger SRT Hellcat** | 6.2L Supercharged Cross-Plane HEMI V8 (`1-8-4-3-6-5-7-2`) | `103.9 × 90.9 mm` (`6,166 cc`) | `157.5 mm` / `9.5:1` | `620` / `6,200 RPM` | TR-6060 6-Spd (`3.70` / `3.90`) | Stock (11.6 psi): `722 PS` (`727 PS`) / `972 Nm` (`881 Nm`) — `0–100: 3.53 s`<br>Redeye (14.8 psi): `803 PS / 1,076 Nm` |

---

## Core Physics, Driving & Acoustic Features

- **NASA Glenn 7-Coefficient Thermochemistry (`src/thermodynamics.h`)**: Official CEA polynomials (`200–6,000 K`) for real-gas $c_p(T), \gamma(T), R$, Woschni (1967) wall heat transfer, Wiebe combustion heat release, and Chen-Flynn + Stribeck friction.
- **96 kHz AVX2+FMA3 1D Acoustic-Convective Pipe Solver (`src/gas_dynamics_1d.h`)**: Staggered pressure/velocity wave cells, unconditionally stable implicit backward-Euler thermal advection, pleated air-filter damping, 3D collector scattering, Stefan-Boltzmann glowing stainless headers, and Levine-Schwinger monopole radiation (supports both dual-bank and true single-bank single-cylinder exhausts).
- **Thermodynamic Twin-Turbo (`2JZ-GTE`) & Belt-Driven IHI 2.38L Twin-Screw Supercharger (`Hellcat V8`)**:
  - Supra 2JZ: Exhaust-driven shaft inertia spool up to `165,000 RPM`, wastegate boost control (`Stock` / `Stage-2`), 1×/2× synchronous shaft-order jet-turbine whistle, sequential Turbo #2 shimmer, 6-blade BPF sheen, compressor suction rush, and resonant charge-pipe BOV / Stage-2 `STUTUTUTU` surge flutter.
  - Challenger Hellcat: Crankshaft belt-driven `3`-lobe male / `5`-lobe female helical screw (`2.443:1` stock / `2.74:1` Redeye pulley up to `17,000 RPM`), electronic bypass valve, real `~77–105 PS` parasitic crankshaft drive load, dual air-to-water intercooler bricks, and 1:1 locked 3:5 lobe-pass harmonic cascade (`1×–6× f_LPF`) shaped through cast-aluminum housing formants & helical inlet-air shear!
- **Real-Life Throttle Actuation Physics (`DBW` vs. Mechanical Cable)**:
  - Per-engine ECU/APPS transport latency (`0 ms` mechanical cable on Supra/RE 650/Splendor vs. `8–18 ms` Bosch/SRT DBW on GT3/Hayabusa/Hellcat/Swift), OEM progressive pedal-to-plate mapping (`p^1.18–p^1.48`), intake-vacuum aerodynamic butterfly suction resistance, asymmetric return-spring 2nd-order plate inertia, biomechanical foot/twist-grip keyboard travel, and a live dual-layer HUD `PED` vs. `PLT` gauge.
- **Full Interactive Clutch & Manual Transmission (`src/engine_physics.h`)**:
  - Progressive S-curve friction bite zone (`12%–88%` slip launches, `>88%` disengaged, `<12%` locked).
  - **`CLUTCH: MANUAL` / `CLUTCH: AUTO`** toggle: shifting into gear without clutching in Manual mode plays computed metallic brass-synchro grind audio and flashes a warning banner; shifting with clutch plays a crisp shift-fork click.
  - Real-ECU coast-down idle control (integrator freeze + velocity-gated electronic decel dashpot + rate-aware DFCO catch — zero stalls on neutral redline drops).
- **Real-Life Cold-Start `AUTO DRIVE` Mode**:
  - Starts from a completely dead cold engine (`0 RPM`, `IGNITION: OFF`) -> switches `IGNITION: ON` (fuel pump prime) -> holds the 12V planetary starter (`CRANKING...`) -> settles at idle -> clutch-bite launch into 1st -> full-throttle upshifts to top gear (`4th`/`5th`/`6th`) -> `4.0 s` top-gear cruise hold -> braking & heel-toe rev-matched downshifts all the way back to Neutral (`0 km/h` idle).
- **Automated Live WOT Dyno Pull**: Sweeps `1,600 RPM -> Redline` on an inertia-scaled eddy-current dyno and plots simulated torque (Nm) and power (PS) directly over factory reference curves.
- **Borderless Fullscreen Mode**: Instant zero-flicker toggle via **`F11`**, **`Alt + Enter`**, or the top-bar **`FULL [F11]`** button.

---

## Build & Run

Requires Windows 10/11 (x86_64 with AVX2+FMA3), Direct3D 11 GPU, and Python with `ziglang` (`pip install ziglang`):

```powershell
.\build.ps1
.\GT3PhysicsSim.exe
```

To run the 6-engine headless physics, dyno curve, redline-drop, and acceleration validation suite:

```powershell
python -m ziglang c++ -std=c++20 -O3 -mavx2 -mfma -DNDEBUG -Isrc tests\validate_physics.cpp -o validate_physics.exe
.\validate_physics.exe
```

---

## Controls

| Input | Action |
|---|---|
| **`F1` – `F7`** (or click top cards) | Switch Engine (`GT3` / `Supra 2JZ` / `Hayabusa` / `Swift K12N` / `RE 650` / `Splendor` / `Hellcat V8`) |
| **`SPACE` / `W` / `Up`** (or drag bar) | Throttle pedal |
| **`S` / `Down`** (or drag bar) | Brake pedal |
| **`C` / `Shift`** (or drag bar) | Clutch pedal (hold `>55%` to shift in `CLUTCH: MANUAL`) |
| **`E` / `Q`** or **`1`–`6`**, **`N` / `0`** | Shift Up / Down / Direct Gear / Neutral |
| **`A`** (or **`AUTO DRIVE`** button) | Start real-life Cold-Start Auto Drive (`Off -> Ign -> Starter -> N -> Max -> Hold -> N`) |
| **`Tab`** | Cycle modes (`Free Rev` / `Drive Manual` / `Auto Drive` / `Dyno Hold`) |
| **`Enter`** | Start/Stop Auto Drive (in Auto Drive) or Start Automated WOT Dyno Pull |
| **`F11` / `Alt+Enter`** (or **`FULL`** btn) | Toggle Borderless Fullscreen (`Esc` exits fullscreen first) |
| **`I`** / **`K`** | Hold 12V Starter / Toggle Ignition On-Off |
| **`X`** / **`G`** | Cycle Exhaust Valve (or Supra Boost / Hellcat Stock-Redeye Pulley) / Toggle Final Drive Ratio |
| **`M`** / **`V`** / **`R`** / **`Backspace`** | Cycle Mic Position / Toggle Full Engine vs. Cyl Zoom / Record 48 kHz WAV / Reset |
