# 1:1 Multi-Engine Physics & Acoustic Simulator

A native Windows C++20, hardware-accelerated, **zero-static-asset** 1:1 Internal Combustion Engine Physics & Real-Time Acoustic Simulator featuring **7 researched real-world engines** (4 global icons + 3 Indian icons), Direct3D 11 + 4× MSAA Ange-inspired low-key silhouette visuals, and native 48 kHz IEEE-Float WASAPI audio computed live at 96 kHz with AVX2+FMA3.

> **Zero static media assets:** No `.wav`, `.mp3`, `.png`, `.jpg`, `.obj`, or `.ttf` files are used at runtime. Every sound sample is synthesized from 96,000 Hz 1D compressible pipe wave propagation, advective hot-gas Levine-Schwinger open-pipe radiation, hydrostatic gravity & ISO 9613-1 atmospheric propagation, 3-pocket helical Lysholm & Greitzer (1976) forced-induction ODEs, 79-tap Kaiser polyphase half-band FIR decimation, 100%-wet AVX2 2,048-tap spatial convolution + 4×4 Hadamard FDN, and 2× oversampled ADAA1 `tanh` saturation. Every cylinder bore, piston, forged H-beam conrod, orthographic crankshaft, glowing exhaust header, turbo impeller, supercharger rotor, oscilloscope, FFT, dyno curve, and HUD glyph is rendered procedurally on the GPU.

---

## Researched 1:1 Engine Library (`src/engine_spec.h`)

| Key | Engine | Layout & Firing | Bore × Stroke (Disp.) | Conrod / CR | Idle / Redline | Gearbox & Final | Verified Sim Output (Factory Spec) |
|---|---|---|---|---|---|---|---|
| **`F1`** | **Porsche 911 GT3 (992)** | 4.0L Flat-6 (`1-6-2-4-3-5`) | `102.0 × 81.5 mm` (`3,996 cc`) | `140.0 mm` / `13.3:1` | `850` / `9,000 RPM` | 6-Spd (`3.97` / `4.30`) | `519.6 PS` @ 8.4k (`510 PS`) / `474.1 Nm` @ 6.1k (`470 Nm`, `4.9%` RMS) — `0–100: 4.17 s` |
| **`F2`** | **Toyota Supra MK4 (`2JZ-GTE`)** | 3.0L Twin-Turbo I6 (`1-5-3-6-2-4`) | `86.0 × 86.0 mm` (`2,997 cc`) | `142.0 mm` / `8.5:1` | `720` / `6,800` (`7,200` Stg-2) | V160 6-Spd (`3.133` / `3.266`) | Stock: `336.9 PS` (`328 PS`) / `432.5 Nm` (`440 Nm`, `2.8%` RMS) — `0–100: 6.60 s`<br>Stage-2 (`+1.28 bar`): `477.0 PS / 556.7 Nm` |
| **`F3`** | **Suzuki Hayabusa Gen 3** | 1.34L Hyperbike I4 (`1-2-4-3`) | `81.0 × 65.0 mm` (`1,340 cc`) | `119.5 mm` / `12.5:1` | `1,150` / `11,000 RPM` | 6-Spd (`3.811` total) | `187.5 PS` @ 9.7k (`190 PS`) / `149.0 Nm` (`150 Nm`, `8.8%` RMS) — `0–100: 3.47 s` |
| **`F4`** | **Maruti Suzuki Swift `K12N`** *(India)* | 1.2L DualJet Dual-VVT I4 (`1-3-4-2`) | `73.0 × 71.5 mm` (`1,197 cc`) | `137.5 mm` / `12.0:1` | `750` / `6,250 RPM` | 5-Spd (`4.388` / `4.687`) | `88.8 PS` (`89.7 PS`) / `112.2 Nm` (`113 Nm`, `3.2%` RMS) — `0–100: 11.84 s` |
| **`F5`** | **Royal Enfield Interceptor 650** *(India)* | 648cc 270° Parallel-Twin (`1-2`) | `78.0 × 67.8 mm` (`648 cc`) | `122.0 mm` / `9.5:1` | `1,200` / `7,500 RPM` | 6-Spd (`5.195` total) | `47.4 PS` @ 7.25k (`47.6 PS`) / `48.2 Nm` (`52.3 Nm`, `4.9%` RMS) — `0–100: 7.94 s` |
| **`F6`** | **Hero Splendor Plus** *(India)* | 97.2cc Air-Cooled 2V Single (`0.5×`) | `50.0 × 49.5 mm` (`97.2 cc`) | `94.0 mm` / `9.9:1` | `1,400` / `8,800 RPM` | 4-Spd (`11.698` total) | `8.0 PS` (`8.02 PS`) / `7.7 Nm` (`8.05 Nm`, `5.2%` RMS) — `0–60: 11.14 s` |
| **`F7`** | **Dodge Challenger SRT Hellcat** | 6.2L Supercharged Cross-Plane HEMI V8 (`1-8-4-3-6-5-7-2`) | `103.9 × 90.9 mm` (`6,166 cc`) | `157.5 mm` / `9.5:1` | `620` / `6,200` (`6,500` Redeye) | TR-6060 6-Spd (`3.70` / `3.90`) | Stock (`11.6 psi`): `731.2 PS` @ 6k (`727 PS`) / `877.2 Nm` (`881 Nm`, `1.6%` RMS) — `0–100: 4.41 s`<br>Redeye (`14.9 psi`, `2.70L`): `808.5 PS / 952.4 Nm` |

---

## Core Physics, Driving & Acoustic Features

- **NASA Glenn 7-Coefficient Thermochemistry & Atmospheric Gravity (`src/thermodynamics.h`, `src/engine_spec.h`)**: Official CEA polynomials (`200–6,000 K`) tabulated at 1 K resolution with exact integrated sensible internal energy $u(T)$ and enthalpy $h(T)$, intake-port burned-gas EGR species conservation, Woschni (1967) wall heat transfer active through combustion & expansion until EVO, Wiebe combustion heat release, Chen-Flynn + Stribeck friction, piston gravity torque $m_r g \cos\psi$, ISA barometric altitude $P(z,g)$, road-grade climb load $mg\sin\theta$, Hayabusa SRAD ram-air recovery $\eta\frac{1}{2}\rho v^2$, and exact ISO 9613-1 $O_2/N_2$ atmospheric sound absorption $\alpha(f,T,\text{RH},P)$.
- **96 kHz AVX2+FMA3 Conservative 1D Acoustic-Convective Pipe Solver (`src/gas_dynamics_1d.h`)**: Single-pass register-pipelined AVX2+FMA3 staggered wave solver with exact conservative upwind mass & enthalpy continuity (`0.0%` mass loss), smooth 96 kHz boundary-layer thermal diffusion (zero 12 kHz stairstep spurs), full Galilean nonlinear advection, dynamic $\gamma_{\text{ex}}(T)$ & Mach-0.95 velocity clamping, 2× substepped 24-cell exhaust primaries, 2× substepped 32-cell tailpipes & 16-cell intake snorkels (`CFL < 0.50`), Stefan-Boltzmann glowing stainless headers, pre-turbine nozzle EMP restriction, active exhaust valves, and advective hot-gas mass-flux Levine-Schwinger open-end radiation with hot/cold acoustic impedance transmission and stack buoyancy draft (zero flow-reversal clicks).
- **Zero-Asset 96→48 kHz Mastering DSP, 100%-Wet Convolver & Sinc WASAPI Host (`src/acoustic_convolver.h`, `src/audio_wasapi.h`, `src/engine_physics.h`)**:
  - **79-tap Kaiser ($\beta=9.5$) SSE Polyphase Half-Band FIR Decimator** (`±0.00016 dB` passband, `-94.7 dB` stopband aliasing rejection).
  - **100%-Wet AVX2 2,048-Tap Physical Acoustic Convolver + 4×4 Hadamard FDN**: Exact broadband Parseval L/R energy normalization (`±0.1 dB`), ISO 9613-1 air absorption over mic distance, physical tailpipe-to-cabin propagation delay at $c_{\text{amb}}(T)$, open-air motorcycle rider routing, and 25 ms click-free valve/mic crossfading.
  - **True-RMS Active-Valve-Aware Bus Governor + 2 ms Lookahead Limiter + 2× OS ADAA1 `tanh` Saturator + 3 Hz Post-Saturation DC Blocker** (`0/71` clicks across 7.2M test samples, `16–24 kHz < -58 dB`, `|DC| < 0.0005`).
  - **16-Tap Kaiser Windowed-Sinc Polyphase WASAPI Resampler (`-97.4 dBc` image rejection)** running on P-Core 0 MMCSS `Pro Audio` wait-free triple buffers for 44.1 / 48 / 96 / 192 kHz DACs.
- **100% Physics-Driven Forced Induction (ZERO Electric Sine Oscillators, ZERO TV-Static Hiss)**:
  - **Supra `2JZ-GTE`**: Dual-shaft sequential CT12B #1/#2 inertia spool + **Greitzer (1976) 2-ODE charge-pipe compressor surge** (emergent `16–25 Hz` `STUTUTU` in Stage-2 when the blocked BOV traps boost against the closed 68 mm throttle!) + physical vacuum-diaphragm Stock Denso recirculating BOV + 6th-order Lighthill/Curle compressor aero whoosh.
  - **Challenger `Hellcat 6.2L V8`**: Belt-driven **3-Pocket Helical Lysholm Twin-Screw Thermodynamic ODE ($V_i=1.35$)** locked 1:1 to crankshaft phase (`2.443:1` stock 2.38L / `2.660:1` Redeye 2.70L) + compressible bypass recirculation + **1D Air-Catcher cold-air inlet duct** + cast-aluminum blower-lid modal cavities + real parasitic crankshaft compression load (`~80–105 hp`).
- **Authentic Valvetrain, Block, Clutch & Mechanical Acoustics**: 100%-firing cam lash-closing seating impulses & area-scaled soft-knee combustion block + piston-slap excitation filtered through 4th-order cast-aluminum cover LPFs; zero fake `29×` helical gear sine whine on street cars; flywheel torsion-damper clutch lockup stability (`100.0%` gear-3 lockup across all 7 engines); 4th-order 850 Hz boxer airbox diffraction crossover on GT3; BS6 staggered soft-cut rev limiter on Swift `K12N`.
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
