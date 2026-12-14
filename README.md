# 1:1 Multi-Engine Physics & Acoustic Simulator

A native Windows C++20, hardware-accelerated, **zero-static-asset** 1:1 Internal Combustion Engine Physics & Real-Time Acoustic Simulator featuring **7 researched real-world engines** (4 global icons + 3 Indian icons), Direct3D 11 + 4× MSAA Ange-inspired low-key silhouette visuals, and native 48 kHz IEEE-Float WASAPI audio computed live at 96 kHz with AVX2+FMA3.

> **Zero static media assets:** No `.wav`, `.mp3`, `.png`, `.jpg`, `.obj`, or `.ttf` files are used at runtime. Every sound sample is synthesized from 96,000 Hz 1D compressible pipe wave propagation, Levine-Schwinger open-pipe radiation, turbulent eddy micro-jitter, AVX2 2,048-tap FIR spatial convolution, and mechanical/turbo acoustics. Every cylinder bore, piston, forged H-beam conrod, orthographic crankshaft, glowing exhaust header, turbo impeller, oscilloscope, FFT, dyno curve, and HUD glyph is rendered procedurally on the GPU.

---

## Researched 1:1 Engine Library (`src/engine_spec.h`)

| Key | Engine | Layout & Firing | Bore × Stroke (Disp.) | Conrod / CR | Idle / Redline | Gearbox & Final | Verified Sim Output (Factory Spec) |
|---|---|---|---|---|---|---|---|
| **`F1`** | **Porsche 911 GT3 (992)** | 4.0L Flat-6 (`1-6-2-4-3-5`) | `102.0 × 81.5 mm` (`3,996 cc`) | `140.0 mm` / `13.3:1` | `850` / `9,000 RPM` | 6-Spd (`3.97` / `4.30`) | `510.4 PS` (`510 PS`) / `483.0 Nm` (`470 Nm`, `2.9%` RMS) — `0–100: 4.19 s` |
| **`F2`** | **Toyota Supra MK4 (`2JZ-GTE`)** | 3.0L Twin-Turbo I6 (`1-5-3-6-2-4`) | `86.0 × 86.0 mm` (`2,997 cc`) | `142.0 mm` / `8.5:1` | `720` / `6,800` (`7,200` Stg-2) | V160 6-Spd (`3.133` / `3.266`) | Stock: `337.5 PS` (`328 PS`) / `432.4 Nm` (`440 Nm`, `2.8%` RMS) — `0–100: 6.64 s`<br>Stage-2 (`+1.28 bar`): `477.6 PS / 557.0 Nm` |
| **`F3`** | **Suzuki Hayabusa Gen 3** | 1.34L Hyperbike I4 (`1-2-4-3`) | `81.0 × 65.0 mm` (`1,340 cc`) | `119.5 mm` / `12.5:1` | `1,150` / `11,000 RPM` | 6-Spd (`3.811` total) | `197.7 PS` (`190 PS`) / `152.6 Nm` (`150 Nm`, `8.5%` RMS) — `0–100: 3.45 s` |
| **`F4`** | **Maruti Suzuki Swift `K12N`** *(India)* | 1.2L DualJet Dual-VVT I4 (`1-3-4-2`) | `73.0 × 71.5 mm` (`1,197 cc`) | `137.5 mm` / `12.0:1` | `750` / `6,250 RPM` | 5-Spd (`4.388` / `4.687`) | `88.6 PS` (`89.7 PS`) / `115.8 Nm` (`113 Nm`, `2.9%` RMS) — `0–100: 11.53 s` |
| **`F5`** | **Royal Enfield Interceptor 650** *(India)* | 648cc 270° Parallel-Twin (`1-2`) | `78.0 × 67.8 mm` (`648 cc`) | `122.0 mm` / `9.5:1` | `1,200` / `7,500 RPM` | 6-Spd (`5.195` total) | `47.7 PS` (`47.6 PS`) / `52.1 Nm` (`52.3 Nm`, `3.7%` RMS) — `0–100: 7.43 s` |
| **`F6`** | **Hero Splendor Plus** *(India)* | 97.2cc Air-Cooled 2V Single (`0.5×`) | `50.0 × 49.5 mm` (`97.2 cc`) | `94.0 mm` / `9.9:1` | `1,400` / `8,800 RPM` | 4-Spd (`11.698` total) | `8.1 PS` (`8.02 PS`) / `8.0 Nm` (`8.05 Nm`, `5.7%` RMS) — `0–60: 10.27 s` |
| **`F7`** | **Dodge Challenger SRT Hellcat** | 6.2L Supercharged Cross-Plane HEMI V8 (`1-8-4-3-6-5-7-2`) | `103.9 × 90.9 mm` (`6,166 cc`) | `157.5 mm` / `9.5:1` | `620` / `6,200` (`6,500` Redeye) | TR-6060 6-Spd (`3.70` / `3.90`) | Stock (`11.6 psi`): `726.8 PS` @ 6k / `736.7 PS` @ 6.2k (`727 PS`) / `871.8 Nm` (`881 Nm`, `1.6%` RMS) — `0–100: 4.43 s`<br>Redeye (`14.9 psi`, `2.70L`): `806.5 PS / 950.1 Nm` |

---

## Core Physics, Driving & Acoustic Features

- **NASA Glenn 7-Coefficient Thermochemistry (`src/thermodynamics.h`)**: Official CEA polynomials (`200–6,000 K`) tabulated at 1 K resolution with exact integrated sensible internal energy $u(T)$ and enthalpy $h(T)$, intake-port burned-gas EGR species conservation, Woschni (1967) wall heat transfer active through combustion & expansion until EVO, Wiebe combustion heat release, and Chen-Flynn + Stribeck friction.
- **96 kHz AVX2+FMA3 Conservative 1D Acoustic-Convective Pipe Solver (`src/gas_dynamics_1d.h`)**: Single-pass register-pipelined AVX2+FMA3 staggered wave solver with exact conservative upwind mass & enthalpy continuity (`0.0%` mass loss), full Galilean nonlinear advection, dynamic local Mach-0.95 velocity clamping, 2× substepped 24-cell exhaust primaries (`CFL < 0.52` at Mach 0.95 & 1,500 K), AVX2 Dittus-Boelter isochoric wall heat exchange, Stefan-Boltzmann glowing stainless headers, pre-turbine nozzle EMP restriction, active exhaust valves, and Levine-Schwinger open-end radiation (rounded intake bellmouth vs. sharp unflanged tailpipe).
- **Zero-Asset 48 kHz AVX2 Physical Acoustic Convolver & Lock-Free WASAPI Host (`src/acoustic_convolver.h`, `src/audio_wasapi.h`)**: 2,048-tap stereo FIR spatial radiation with flat broadband passband, pure all-pass fractional ITD stereo delay (0.00 dB L/R comb notch), pre-LPF passband normalization, and 25 ms click-free valve/mic crossfading; driven by a P-Core 0 MMCSS `Pro Audio` wait-free triple-buffered WASAPI host supporting 44.1 / 48 / 96 / 192 kHz DACs with zero dropped edge triggers.
- **Thermodynamic Twin-Turbo (`2JZ-GTE`) & Belt-Driven IHI 2.38L / 2.70L Twin-Screw Supercharger (`Hellcat V8`)**:
  - Supra 2JZ: Exhaust-driven shaft inertia spool with pre-turbine nozzle EMP, wastegate boost control (`Stock` / `Stage-2`), 1×/2× synchronous shaft-order jet-turbine whistle, sequential Turbo #2 shimmer, 6-blade BPF sheen, compressor suction rush, and Cytomic TPT-SVF Helmholtz charge-pipe compressor-surge flutter (`STUTUTUTU`) / Strouhal-swept BOV discharge.
  - Challenger Hellcat: Crankshaft belt-driven `3`-lobe male / `5`-lobe female helical screw (`2.443:1` stock 2.38L / `2.660:1` Redeye 2.70L pulley), electronic bypass valve with Strouhal decompression sigh & coast-down wind-down whine, real parasitic crankshaft compression load, dual air-to-water intercooler bricks, and 1:1 locked 3:5 lobe-pass harmonic cascade shaped through cast-aluminum housing formants & helical inlet-air shear.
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

To run the 7-engine headless physics, dyno curve, redline-drop, and acceleration validation suite:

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
