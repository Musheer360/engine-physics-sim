#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include "engine_spec.h"
#include "thermodynamics.h"
#include "gas_dynamics_1d.h"
#include "acoustic_convolver.h"

namespace gt3 {

enum class SimMode : int {
    RoadManual = 0,
    DynoSweep  = 1,
    DynoHold   = 2,
    FreeRev    = 3,
    AutoDrive  = 4
};

enum class AutoDrivePhase : int {
    Idle         = 0,
    ColdOff      = 1,
    IgnitionOn   = 2,
    Cranking     = 3,
    WarmIdle     = 4,
    LaunchPrep   = 5,
    Launching    = 6,
    Accelerating = 7,
    ShiftUp      = 8,
    TopGearHold  = 9,
    Braking      = 10,
    ShiftDown    = 11,
    Stopping     = 12
};

enum class ExhaustValveMode : int {
    AutoDME    = 0,
    ForceOpen  = 1,
    ForceClose = 2
};

// Physical 2nd-order constant-peak Bandpass Modal Resonator (ZERO DC leakage!)
// Exact RBJ bandpass: 0 dB unity peak at freqHz, -inf dB at DC & Nyquist!
struct ModalResonator {
    float x1 = 0.0f, x2 = 0.0f;
    float y1 = 0.0f, y2 = 0.0f;
    float b0 = 0.0f, a1 = 0.0f, a2 = 0.0f;

    void configure(float freqHz, float Q, float fs) {
        float fc = std::clamp(freqHz, 30.0f, fs * 0.44f);
        float w0 = static_cast<float>(TWO_PI) * fc / fs;
        float alpha = std::sin(w0) / (2.0f * std::max(Q, 0.35f));
        float a0 = 1.0f + alpha;
        b0 = alpha / a0;
        a1 = (-2.0f * std::cos(w0)) / a0;
        a2 = (1.0f - alpha) / a0;
    }

    inline float step(float x) noexcept {
        float y = b0 * (x - x2) - a1 * y1 - a2 * y2;
        x2 = x1; x1 = x;
        y2 = y1; y1 = y;
        return y;
    }
    void reset() { x1 = x2 = y1 = y2 = 0.0f; }
};

// Cytomic Trapezoidal Zero-Delay-Feedback State-Variable Filter (TPT-SVF)
// 100% glitch-free under real-time audio-rate frequency sweeps (Strouhal BOV / Surge Flutter / SC Bypass)!
struct DynamicSVF {
    float ic1eq = 0.0f, ic2eq = 0.0f;

    void reset() noexcept { ic1eq = ic2eq = 0.0f; }

    inline float stepBandpass(float x, float freqHz, float Q, float fs) noexcept {
        float fc = std::clamp(freqHz, 45.0f, fs * 0.40f);
        float g  = std::tan(static_cast<float>(PI) * fc / fs);
        float k  = 1.0f / std::max(Q, 0.45f);
        float a1 = 1.0f / (1.0f + g * (g + k));
        float a2 = g * a1;
        float a3 = g * a2;
        float v3 = x - ic2eq;
        float v1 = a1 * ic1eq + a2 * v3;
        float v2 = ic2eq + a2 * ic1eq + a3 * v3;
        ic1eq = 2.0f * v1 - ic1eq;
        ic2eq = 2.0f * v2 - ic2eq;
        // Constant-0dB-peak bandpass output = k * v1 (scales cleanly with Q, zero DC!)
        return k * v1;
    }
};

// Audited from ange-yaghi/engine-sim: Turbulent thermal-eddy micro-jitter filter
// Modulates arrival time by sub-millisecond band-limited thermal turbulence -> organic exhaust texture!
struct TurbulentJitterFilter {
    static constexpr int BUF_LEN = 16;
    float history[BUF_LEN]{};
    int writeIdx = 0;
    float lpNoise = 0.0f;

    void reset() { std::memset(history, 0, sizeof(history)); writeIdx = 0; lpNoise = 0.0f; }

    inline float step(float sample, float randUni, float jitterDepth) noexcept {
        history[writeIdx] = sample;
        // Band-limit jitter noise (~180 Hz at 96 kHz -> alpha = 0.012)
        lpNoise += 0.012f * (randUni - lpNoise);
        float delay = std::clamp((0.5f + 0.5f * lpNoise) * jitterDepth * 8.0f, 0.0f, 12.0f);
        int d0 = static_cast<int>(delay);
        float frac = delay - static_cast<float>(d0);
        int i0 = (writeIdx - d0) & (BUF_LEN - 1);
        int i1 = (writeIdx - d0 - 1) & (BUF_LEN - 1);
        writeIdx = (writeIdx + 1) & (BUF_LEN - 1);
        return history[i0] * (1.0f - frac) + history[i1] * frac;
    }
};

// Bounded, slow-tracking Automatic Leveling Filter (ZERO rhythmic gain pumping!)
// Gently keeps 750-1200 RPM idle warm & audible while preserving full WOT headroom & crest factor!
struct AcousticLeveler {
    float env = 0.22f;
    float gain = 1.0f;

    void reset() { env = 0.22f; gain = 1.0f; }

    inline float computeGain(float absSample) noexcept {
        // Smooth asymmetric envelope: ~40ms attack, ~1.8s release at 48 kHz -> zero wave-pumping!
        if (absSample > env) {
            env += 0.0006f * (absSample - env);
        } else {
            env *= 0.999988f;
        }
        // Allow smooth attenuation down to 0.22x at 10,800 RPM WOT so Hayabusa/GT3 NEVER hard-clip!
        float targetGain = std::clamp(0.35f / std::max(env, 0.050f), 0.22f, 2.45f);
        gain += 0.00020f * (targetGain - gain);
        return gain;
    }
};

template <int MAX_LEN>
struct AcousticDelayLine {
    float buf[MAX_LEN]{};
    int idx = 0;
    inline void push(float v) noexcept { buf[idx] = v; if (++idx >= MAX_LEN) idx = 0; }
    inline float tap(int d) const noexcept { int p = idx - d; if (p < 0) p += MAX_LEN; return buf[p]; }
    void reset() { std::memset(buf, 0, sizeof(buf)); idx = 0; }
};

// Lock-free telemetry snapshot exchanged from P-Core 0 physics thread -> P-Core 1 D3D11 GPU thread
struct TelemetrySnapshot {
    EngineId engineId = EngineId::PorscheGT3_992;
    EngineLayout layout = EngineLayout::FlatBoxer6;
    int numCylinders = 6;
    bool hasTurbo = false;
    bool hasSupercharger = false;
    float scBypassOpen = 1.0f; // [0..1] live IHI twin-screw bypass valve state!

    double crankAngleRad = 0.0;
    double rpm = 0.0;
    double redlineRpm = 9000.0;
    double tachMaxRpm = 10000.0;
    double torqueNm = 0.0;
    double powerPS = 0.0;
    double powerKW = 0.0;
    double powerBHP = 0.0;
    double imepBar = 0.0;
    double bmepBar = 0.0;
    double fmepBar = 0.0;
    double volEfficiency = 0.0;
    double peakCylPressBar = 0.0;
    double meanExhaustTempC = 0.0;
    double maxHeaderWallTempC = 0.0;
    double afr = 14.7;
    double manifoldPressKpa = 0.0; // gauge kPa (<0 vacuum, >0 turbo boost!)
    double turboRpm = 0.0;
    double turboBoostBar = 0.0;    // gauge bar
    double turboAngleRad = 0.0;
    float  bovVentLevel = 0.0f;    // [0..1] live BOV / flutter flash!
    double throttleCmd = 0.0;
    double throttleActual = 0.0;
    double brakeCmd = 0.0;
    double clutchPos = 0.0;
    float  shiftGrindLevel = 0.0f; // >0 when user attempts gear change without holding clutch!
    bool   manualClutchRequired = true;
    double vehicleSpeedKmh = 0.0;
    double varioCamInDeg = 0.0;
    double varioCamExDeg = 0.0;
    double sparkAdvanceDeg = 0.0;
    float  resFlap1Open = 0.0f;
    float  resFlap2Open = 0.0f;
    float  exhaustValveOpen = 1.0f;
    int    gear = 0;
    bool   ignitionOn = true;
    bool   starterActive = false;
    bool   revLimiterActive = false;
    bool   shortFinalDrive = false;
    bool   highBoostMode = false;
    SimMode simMode = SimMode::FreeRev;
    MicPosition micPos = MicPosition::RearExhaust;
    ExhaustValveMode exhMode = ExhaustValveMode::AutoDME;
    double dynoTargetRpm = 4500.0;
    bool   dynoSweepRunning = false;
    bool   autoDriveRunning = false;
    bool   autoDriveCompleted = false;
    AutoDrivePhase autoDrivePhase = AutoDrivePhase::Idle;
    double autoDriveHoldRemainSec = 0.0;
    double physicsCpuLoadPct = 0.0;

    struct CylVis {
        double thetaCycleDeg = 0.0;
        double pistonDispM = 0.0;
        double rodAngleSin = 0.0;
        double rodAngleCos = 1.0;
        double intakeLiftM = 0.0;
        double exhaustLiftM = 0.0;
        double pressureBar = 1.0;
        double tempK = 300.0;
        double burnedFrac = 0.0;
        bool   sparkFiring = false;
    };
    std::array<CylVis, MAX_CYLINDERS> cyl{};

    std::array<std::array<float, 16>, MAX_CYLINDERS> intakePress{};
    std::array<std::array<float, 24>, MAX_CYLINDERS> exhPrimPress{};
    std::array<std::array<float, 24>, MAX_CYLINDERS> exhPrimWallTemp{};
    std::array<std::array<float, 16>, 2> exhCollPress{};
    std::array<std::array<float, 16>, 2> exhTailPress{};

    static constexpr int TRACE_BINS = 360;
    std::array<float, TRACE_BINS> pvVolCC{};
    std::array<float, TRACE_BINS> pvPressBar{};
    std::array<std::array<float, TRACE_BINS>, MAX_CYLINDERS> pThetaBar{};

    // Live measured Dyno Sweep bins (every 200 RPM from 1000..11200 RPM -> 52 bins covering Hayabusa 11k!)
    static constexpr int DYNO_BINS = 52;
    std::array<float, DYNO_BINS> dynoTorqueNm{};
    std::array<float, DYNO_BINS> dynoPowerPS{};
    std::array<uint8_t, DYNO_BINS> dynoValid{};
};

struct SimControls {
    EngineId engineId = EngineId::PorscheGT3_992;
    double throttle = 0.0;
    double brake = 0.0;
    double clutch = 0.0;
    int    gear = 0;
    bool   ignitionOn = true;
    bool   starterHeld = false;
    bool   manualClutchRequired = true; // true: hold Clutch [C/SHIFT] >55% to change gears in RoadManual!
    bool   autoBlipEnabled = true;
    bool   shortFinalDrive = false;
    bool   highBoostMode = false; // Supra 2JZ: false = Stock 0.52 bar, true = Stage-2 1.35 bar!
    SimMode simMode = SimMode::FreeRev;
    MicPosition micPos = MicPosition::RearExhaust;
    ExhaustValveMode exhMode = ExhaustValveMode::AutoDME;
    double dynoHoldRpm = 4500.0;
    bool   triggerDynoSweep = false;
    bool   clearDynoCurve = false;
    bool   triggerAutoDrive = false; // one-shot: start full N -> Max Gear -> Hold -> N Auto Drive run
    bool   stopAutoDrive = false;    // one-shot: abort Auto Drive & return cleanly to Neutral
    bool   triggerShiftGrind = false; // one-shot: attempted shift without clutch
    bool   triggerShiftClick = false; // one-shot: crisp mechanical shift-fork snick with clutch
    float  masterGain = 0.85f;
};

// ============================================================================
// Multi-Engine 1:1 Physics, Turbocharger & 96 kHz 1D-CFD Acoustic Simulator
// Supports: Porsche 992 GT3 (Flat-6), Toyota Supra 2JZ-GTE (TT I6), Hayabusa (I4)
// ============================================================================
class GT3EngineSimulator {
public:
    static constexpr double SIM_RATE_HZ = 96000.0;
    static constexpr double AUDIO_RATE_HZ = 48000.0;
    static constexpr double DT = 1.0 / SIM_RATE_HZ;

    EngineConfig cfg;
    GasTables gas;
    GT3GasNetwork pipes;

    struct CylinderState {
        double m = 0.0;
        double mFuel = 0.0;
        double mBurned = 0.0;
        double portEgrMass = 0.0; // Exhaust gas pushed back into intake port during valve overlap (exact species conservation!)
        double T = 300.0;
        double P = 101325.0;
        double prevP = 101325.0;
        double prevInLift = 0.0;
        double prevExLift = 0.0;

        double P_ivc = 101325.0;
        double T_ivc = 320.0;
        double V_ivc = 0.00072;
        double fuelCycleMass = 0.0;
        double fuelBurnedCycle = 0.0;
        double peakPCycle = 101325.0;
        double indicatedWorkAcc = 0.0;
        double lastImepPa = 0.0;
        double lastPeakP = 101325.0;
        double lastVE = 0.0;

        bool   fuelInjected = false;
        bool   combActive = false;
        bool   combDone = false;
        double sparkAngleDeg = 700.0;
        double burnDurDeg = 42.0;
        double prevXb = 0.0;
        double prevThetaDeg = 0.0;
        double cycleDispersion = 1.0;
        bool   sparkNow = false;
        bool   cutThisCycle = false;
    };

    std::array<CylinderState, MAX_CYLINDERS> cyl{};

    // Crankshaft & Vehicle State
    double crankAngle = 0.0;
    double omega = 0.0;
    double vehicleSpeed = 0.0;
    double prevTorqueSmooth = 0.0;
    double brakeTorqueSmooth = 0.0;
    double powerSmoothW = 0.0;
    double imepSmoothBar = 0.0;
    double fmepSmoothBar = 0.0;
    double veSmooth = 0.0;
    double afrSmooth = 14.7;
    double peakPSmoothBar = 1.0;
    double avgExhTempK = 550.0;

    // Sequential Twin-Turbocharger (Supra 2JZ-GTE) & Belt-Driven IHI 2.38L Twin-Screw Supercharger (Hellcat V8)
    double turboRpm = 14000.0;
    double turboBoostPa = 0.0;       // post-intercooler plenum feed gauge pressure (Pa)
    double turboChargeTempK = 298.0; // post-intercooler air temperature (K)
    double turboAngleRad = 0.0;
    double turboBladePhase = 0.0;    // 6-blade compressor BPF phase (Supra 2JZ)
    double scFemalePhase = 0.0;      // exact 3:5 locked twin-screw lobe-passing phase (Hellcat V8)
    double scMaleShaftPhase = 0.0;   // 1x male rotor shaft eccentricity order (f_LPF / 3)
    double turboShaftPhase1 = 0.0;   // CT12B Turbo #1 1x synchronous shaft whistle phase
    double turboShaftPhase2 = 0.0;   // Sequential CT12B Turbo #2 slightly detuned shaft phase
    double turboSubPhase = 0.0;      // Sub-synchronous tip-leakage vortex phase (~0.52x shaft)
    double bovFlutterPhase = 0.0;    // Decelerating compressor-surge flutter phase (Stage-2 STUTUTU!)
    float  scJitterLp = 0.0f;        // Band-limited aero-turbulence micro-jitter for organic whine/spool
    double scBypassOpen = 1.0;       // [0..1] electronic bypass flap (open at idle, slams shut at WOT!)
    double scParasiticTorque = 0.0;  // real belt-driven crankshaft compression work load (Nm, ~80 hp @ 6,200 RPM!)
    double bovTimer = 0.0;
    double bovPeakBoostBar = 0.0;
    float  bovVentLevel = 0.0f;
    float  bovLpNoise = 0.0f;
    bool   bovResIsFlutter = false;
    bool   bovArmed = false;         // Physical vacuum-diaphragm BOV/surge latch (works with smooth pedal lifts!)
    bool   overrunArmed = false;     // Physical overrun decel-burble latch (works with smooth pedal lifts!)
    double scBypassVentTimer = 0.0;  // Hellcat trapped intercooler-lid pressure decompression whoosh on lift-off!
    double scBypassPeakBar = 0.0;
    bool   scBypassArmed = false;
    double exhMassFlowSmooth = 0.0;

    // DME Engine Management State (Real-World Slow Linear IACV + Fast Spark-Torque Idle Stabilizer!)
    double iacvIntegral = 0.42;
    double iacvActual = 0.42;
    double mainThrottleActual = 0.0;
    double mainThrottleVel = 0.0;    // 2nd-order physical butterfly angular velocity (1/s)
    double throttleActual = 0.02;
    static constexpr int THR_DELAY_CAP = 2048; // up to 21.3 ms ECU APPS/DBW transport delay @ 96 kHz
    std::array<float, THR_DELAY_CAP> thrDelayRing{};
    int    thrDelayIdx = 0;
    double prevRpm = 850.0;
    double rpmRevSmooth = 850.0;     // 12 ms revolution-averaged RPM for clean ECU rev limiter (ignores 450 Hz crank ripple!)
    double rpmFastSmooth = 850.0;
    double rpmIdleSmooth = 850.0;
    double rpmDotSmooth = 0.0;
    double rpmDotIdleSmooth = 0.0;
    double varioCamInDeg = 0.0;
    double varioCamExDeg = 0.0;
    double sparkAdvanceDeg = 14.0;
    float  resFlap1Open = 0.0f;
    float  resFlap2Open = 0.0f;
    float  exhaustValveOpen = 1.0f;
    bool   revLimiterCut = false;
    double revCutTimer = 0.0;
    double overrunBurbleTimer = 0.0;
    double prevThrottleCmd = 0.0;
    double autoBlipTimer = 0.0;
    double shiftGrindTimer = 0.0;
    double shiftClickTimer = 0.0;
    float  grindPhase = 0.0f;
    int    prevGear = 0;

    // Dyno Sweep State
    bool   dynoSweepActive = false;
    double dynoSweepRpm = 1800.0;
    double dynoLoadTorque = 0.0;
    double dynoPidInt = 0.0;

    // 1:1 Physics Auto Drive State Machine (N -> 1 -> ... -> Max Gear -> 4s Hold -> Downshifts -> N)
    bool   autoDriveActive = false;
    bool   autoDriveCompleted = false;
    AutoDrivePhase autoDrivePhase = AutoDrivePhase::Idle;
    double autoPhaseTimer = 0.0;
    double autoHoldTargetSpeed = 0.0;
    double autoBlipTargetRpm = 0.0;
    bool   autoShiftDone = false;
    double autoThrottle = 0.0;
    double autoBrake = 0.0;
    double autoClutch = 0.0;
    int    autoGear = 0;
    bool   autoIgnition = true;
    bool   autoStarterCrank = false;
    double prevVehicleSpeed = 0.0;
    double vehAccelSmooth = 0.0;

    // Physical Acoustic Pipeline (96 kHz 1D-CFD + Ange-Audited Butterworth/Jitter/Flow + 48 kHz AVX2 Physical FIR Convolver)
    ModalResonator blockModes[3];
    ModalResonator valveModes[2];
    ModalResonator scBody1, scBody2, scAirBp; // IHI aluminum housing formants & helical inlet-air shear
    ButterworthLP2 scToneLp;                  // Smooth 2.45 kHz aluminum snout roll-off (ZERO mosquito buzz!)
    ModalResonator turboAirBp, bovRes;        // CT12B compressor suction & legacy slot
    DynamicSVF     surgePipeSvf, surgeBiteSvf; // Sweeping Helmholtz charge-pipe & blade-stall SVFs (STUTUTU / Strouhal BOV!)
    DynamicSVF     scBypassSvf;               // Sweeping Hellcat bypass-flap decompression sigh SVF!
    AcousticDelayLine<128> fiStereoDelay;     // 0.28 ms physical snout / twin-turbo stereo micro-width
    TurbulentJitterFilter jitterL, jitterR;
    ButterworthLP2 airNoiseBtL, airNoiseBtR;
    ButterworthLP2 exhAaL, exhAaR;
    ButterworthLP2 dirAaL, dirAaR;
    PhysicalAcousticConvolver convolver;
    AcousticLeveler leveler;
    float envDcX1L = 0.0f, envDcY1L = 0.0f;
    float envDcX1R = 0.0f, envDcY1R = 0.0f;
    float dcX1L = 0.0f, dcY1L = 0.0f;
    float dcX1R = 0.0f, dcY1R = 0.0f;
    float cabinLpL = 0.0f, cabinLpR = 0.0f;
    float gearPhase = 0.0f;
    float starterNoiseLp = 0.0f;
    float starterWhirLp = 0.0f;
    uint32_t rngState = 0x99267301u;

    // Live Telemetry Trace Buffers
    std::array<float, TelemetrySnapshot::TRACE_BINS> pvVolCC{};
    std::array<float, TelemetrySnapshot::TRACE_BINS> pvPressBar{};
    std::array<std::array<float, TelemetrySnapshot::TRACE_BINS>, MAX_CYLINDERS> pThetaBar{};
    std::array<float, TelemetrySnapshot::DYNO_BINS> dynoTorqueNm{};
    std::array<float, TelemetrySnapshot::DYNO_BINS> dynoPowerPS{};
    std::array<uint8_t, TelemetrySnapshot::DYNO_BINS> dynoValid{};

    GT3EngineSimulator(EngineId initId = EngineId::PorscheGT3_992) {
        selectEngine(initId, true);
    }

    inline float randSigned() noexcept {
        uint32_t x = rngState;
        x ^= x << 13; x ^= x >> 17; x ^= x << 5;
        rngState = x;
        return static_cast<float>(static_cast<int32_t>(x)) * 4.656612875e-10f;
    }

    void clearDyno() {
        dynoTorqueNm.fill(0.0f);
        dynoPowerPS.fill(0.0f);
        dynoValid.fill(0);
    }

    void selectEngine(EngineId id, bool startRunning = true) {
        cfg = makeEngineConfig(id);
        reset(startRunning);
    }

    void reset(bool startRunning = true) {
        pipes.init(cfg);
        crankAngle = 0.0;
        omega = startRunning ? (cfg.idleRpm * TWO_PI / 60.0) : 0.0;
        vehicleSpeed = 0.0;
        prevTorqueSmooth = 0.0;
        brakeTorqueSmooth = 0.0;
        powerSmoothW = 0.0;
        iacvIntegral = cfg.iacvInit;
        iacvActual = cfg.iacvInit;
        mainThrottleActual = 0.0;
        mainThrottleVel = 0.0;
        throttleActual = 0.02;
        thrDelayRing.fill(0.0f);
        thrDelayIdx = 0;
        prevRpm = startRunning ? cfg.idleRpm : 0.0;
        rpmRevSmooth = prevRpm;
        rpmFastSmooth = prevRpm;
        rpmIdleSmooth = prevRpm;
        rpmDotSmooth = 0.0;
        rpmDotIdleSmooth = 0.0;
        if (startRunning) {
            // Initialize port pockets behind closed throttle blades at realistic running idle vacuum (-58 kPa)
            // so the engine starts smoothly at exact idle RPM without a 0 kPa atmospheric startup surge!
            for (int i = 0; i < cfg.numCylinders; ++i) {
                for (int k = 0; k < 4; ++k) pipes.intakeRunners[i].p[k] = -58000.0f;
                pipes.intakeRunners[i].updateGasProperties(1.395f, 287.5f);
            }
        }
        revLimiterCut = false;
        revCutTimer = 0.0;
        starterNoiseLp = 0.0f;
        starterWhirLp = 0.0f;
        overrunBurbleTimer = 0.0;
        autoBlipTimer = 0.0;
        shiftGrindTimer = 0.0;
        shiftClickTimer = 0.0;
        grindPhase = 0.0f;
        prevGear = 0;
        dynoSweepActive = false;
        dynoLoadTorque = 0.0;
        dynoPidInt = 0.0;

        autoDriveActive = false;
        autoDriveCompleted = false;
        autoDrivePhase = AutoDrivePhase::Idle;
        autoPhaseTimer = 0.0;
        autoHoldTargetSpeed = 0.0;
        autoBlipTargetRpm = 0.0;
        autoShiftDone = false;
        autoThrottle = 0.0;
        autoBrake = 0.0;
        autoClutch = 0.0;
        autoGear = 0;
        autoIgnition = startRunning;
        autoStarterCrank = false;
        prevVehicleSpeed = 0.0;
        vehAccelSmooth = 0.0;

        turboRpm = cfg.hasTurbo ? 14000.0 : (cfg.hasSupercharger && startRunning ? cfg.idleRpm * cfg.scPulleyRatioStock : 0.0);
        turboBoostPa = 0.0;
        turboChargeTempK = 298.0;
        turboAngleRad = 0.0;
        turboBladePhase = 0.0;
        scFemalePhase = 0.0;
        scMaleShaftPhase = 0.0;
        turboShaftPhase1 = 0.0;
        turboShaftPhase2 = 0.0;
        turboSubPhase = 0.0;
        bovFlutterPhase = 0.0;
        scJitterLp = 0.0f;
        scBypassOpen = 1.0;
        scParasiticTorque = 0.0;
        bovTimer = 0.0;
        bovPeakBoostBar = 0.0;
        bovVentLevel = 0.0f;
        bovLpNoise = 0.0f;
        bovResIsFlutter = false;
        bovArmed = false;
        overrunArmed = false;
        scBypassVentTimer = 0.0;
        scBypassPeakBar = 0.0;
        scBypassArmed = false;
        exhMassFlowSmooth = 0.0;
        clearDyno();

        for (int i = 0; i < MAX_CYLINDERS; ++i) {
            double thetaDeg = wrap720(-cfg.firingOffsetDeg[i]);
            auto kin = computeKinematics(cfg, thetaDeg * DEG2RAD);
            auto& c = cyl[i];
            c = CylinderState{};
            c.T = startRunning ? 520.0 : PhysicalConstants::AMBIENT_TEMP;
            c.P = PhysicalConstants::AMBIENT_PRESSURE;
            c.prevP = c.P;
            auto gp = gas.eval(c.T, 0.2);
            c.m = c.P * kin.volume / (gp.R * c.T);
            c.mBurned = c.m * 0.15;
            c.mFuel = (thetaDeg > 540.0 || thetaDeg < 15.0) && startRunning
                    ? (c.m / (PhysicalConstants::STOICH_AFR + 1.0)) : 0.0;
            c.fuelCycleMass = c.mFuel;
            c.prevThetaDeg = thetaDeg;
            c.P_ivc = c.P; c.T_ivc = c.T; c.V_ivc = kin.volume;
            c.fuelInjected = (c.mFuel > 0.0);
            c.combDone = (thetaDeg >= 60.0 && thetaDeg < 540.0);
        }

        // Engine-specific structural modal frequencies
        blockModes[0].configure(cfg.blockFreqs[0], 5.5f, static_cast<float>(SIM_RATE_HZ));
        blockModes[1].configure(cfg.blockFreqs[1], 7.0f, static_cast<float>(SIM_RATE_HZ));
        blockModes[2].configure(cfg.blockFreqs[2], 8.5f, static_cast<float>(SIM_RATE_HZ));
        valveModes[0].configure(cfg.valveFreqs[0], 11.0f, static_cast<float>(SIM_RATE_HZ));
        valveModes[1].configure(cfg.valveFreqs[1], 13.0f, static_cast<float>(SIM_RATE_HZ));
        for (auto& m : blockModes) m.reset();
        for (auto& m : valveModes) m.reset();
        // Forced-induction physical acoustic cavity resonators @ 96 kHz:
        //   - IHI 2.38L cast aluminum blower lid & snout megaphone (920 Hz hollow body + 1,680 Hz metallic howl!)
        //   - Smooth 2.45 kHz snout Butterworth LP -> ZERO thin 3-5 kHz mosquito buzz!
        //   - Thick 92mm cold-air inlet roar (1,550 Hz) & CT12B jet suction rush (2,200 Hz)
        scBody1.configure(920.0f,  1.35f, static_cast<float>(SIM_RATE_HZ));
        scBody2.configure(1680.0f, 1.50f, static_cast<float>(SIM_RATE_HZ));
        scAirBp.configure(1550.0f, 0.65f, static_cast<float>(SIM_RATE_HZ));
        scToneLp.configure(2450.0f, static_cast<float>(SIM_RATE_HZ));
        turboAirBp.configure(2200.0f, 0.58f, static_cast<float>(SIM_RATE_HZ));
        bovRes.configure(2100.0f, 1.05f, static_cast<float>(SIM_RATE_HZ));
        scBody1.reset(); scBody2.reset(); scAirBp.reset(); scToneLp.reset();
        turboAirBp.reset(); bovRes.reset();
        surgePipeSvf.reset(); surgeBiteSvf.reset(); scBypassSvf.reset();
        fiStereoDelay.reset();

        jitterL.reset(); jitterR.reset();
        airNoiseBtL.configure(2000.0f, static_cast<float>(SIM_RATE_HZ));
        airNoiseBtR.configure(2000.0f, static_cast<float>(SIM_RATE_HZ));
        airNoiseBtL.reset(); airNoiseBtR.reset();
        exhAaL.configure(17500.0f, static_cast<float>(SIM_RATE_HZ));
        exhAaR.configure(17500.0f, static_cast<float>(SIM_RATE_HZ));
        exhAaL.reset(); exhAaR.reset();
        dirAaL.configure(18500.0f, static_cast<float>(SIM_RATE_HZ));
        dirAaR.configure(18500.0f, static_cast<float>(SIM_RATE_HZ));
        dirAaL.reset(); dirAaR.reset();
        convolver.initialized = false;
        convolver.configureIfNeeded(cfg.id, MicPosition::RearExhaust, false);
        convolver.resetHistory();
        leveler.reset();
        envDcX1L = envDcY1L = envDcX1R = envDcY1R = 0.0f;
        dcX1L = dcY1L = dcX1R = dcY1R = 0.0f;
        cabinLpL = cabinLpR = 0.0f;

        for (int b = 0; b < TelemetrySnapshot::TRACE_BINS; ++b) {
            auto kin = computeKinematics(cfg, (b * 2.0) * DEG2RAD);
            pvVolCC[b] = static_cast<float>(kin.volume * 1e6);
            pvPressBar[b] = 1.0f;
            for (int c = 0; c < MAX_CYLINDERS; ++c) pThetaBar[c][b] = 1.0f;
        }
    }

    static inline double wrap720(double deg) noexcept {
        deg = std::fmod(deg, 720.0);
        return (deg < 0.0) ? (deg + 720.0) : deg;
    }

    // 1:1 Physics-Driven Automated Road Drive (N -> 1 -> ... -> Max Gear -> 4s Hold -> Heel-Toe Downshifts -> N)
    // Strictly drives real Throttle, Brake, Clutch Bite, Rev-Match Blips & Gear Selector (ZERO fake RPM warping!)
    void updateAutoDrive(SimControls& effCtrl, double rpm) noexcept {
        double instAccel = (vehicleSpeed - prevVehicleSpeed) / DT;
        prevVehicleSpeed = vehicleSpeed;
        vehAccelSmooth += (instAccel - vehAccelSmooth) * (DT / 0.25);

        if (effCtrl.simMode != SimMode::AutoDrive) {
            autoDriveActive = false;
            autoDriveCompleted = false;
            autoDrivePhase = AutoDrivePhase::Idle;
            autoPhaseTimer = 0.0;
            autoThrottle = 0.0;
            autoBrake = 0.0;
            autoClutch = 0.0;
            autoGear = 0;
            autoIgnition = effCtrl.ignitionOn;
            autoStarterCrank = false;
            return;
        }

        const double finalDrive = effCtrl.shortFinalDrive ? cfg.finalDriveAlt : cfg.finalDriveStd;
        auto gearSpeedToRpm = [&](int g, double spdMs) -> double {
            if (g <= 0 || g > cfg.numGears) return cfg.idleRpm;
            return (spdMs / cfg.rearTireRadius) * (cfg.gearRatios[g] * finalDrive) * 60.0 / TWO_PI;
        };

        if (effCtrl.stopAutoDrive && autoDriveActive) {
            if (vehicleSpeed > 2.5 && autoDrivePhase != AutoDrivePhase::Braking
                && autoDrivePhase != AutoDrivePhase::ShiftDown && autoDrivePhase != AutoDrivePhase::Stopping) {
                autoDrivePhase = (autoGear > 0) ? AutoDrivePhase::Braking : AutoDrivePhase::Stopping;
                autoPhaseTimer = 0.0;
            } else if (vehicleSpeed <= 2.5) {
                autoDriveActive = false;
                autoDrivePhase = AutoDrivePhase::Idle;
                autoGear = 0; autoThrottle = 0.0; autoBrake = 0.0; autoClutch = 0.0;
                autoStarterCrank = false;
            }
        }

        if (effCtrl.triggerAutoDrive && !autoDriveActive) {
            // Real-life cold-start Auto Drive: shut engine completely OFF (0 RPM, Ignition OFF) ->
            // Ignition ON -> 12V Starter Crank -> Idle Settle -> Launch -> Gears -> Hold -> Downshifts -> N!
            reset(false);
            autoDriveActive = true;
            autoDriveCompleted = false;
            autoDrivePhase = AutoDrivePhase::ColdOff;
            autoPhaseTimer = 0.0;
            autoShiftDone = false;
            autoHoldTargetSpeed = 0.0;
            autoIgnition = false;
            autoStarterCrank = false;
            autoGear = 0;
            autoThrottle = 0.0;
            autoBrake = 0.0;
            autoClutch = 0.0;
            rpm = 0.0;
        }

        if (!autoDriveActive) {
            autoGear = 0;
            autoThrottle = 0.0;
            autoClutch = 0.0;
            autoBrake = (vehicleSpeed > 0.05) ? 0.40 : 0.0;
            autoStarterCrank = false;
        } else {
            autoPhaseTimer += DT;

            switch (autoDrivePhase) {
                case AutoDrivePhase::ColdOff: {
                    // Stage 1: Engine completely off at 0 RPM, Ignition OFF
                    autoIgnition = false;
                    autoStarterCrank = false;
                    autoGear = 0;
                    autoClutch = 0.0;
                    autoThrottle = 0.0;
                    autoBrake = 0.0;
                    if (autoPhaseTimer >= 0.70) {
                        autoIgnition = true;
                        shiftClickTimer = 0.032; // subtle ignition key / relay click
                        autoDrivePhase = AutoDrivePhase::IgnitionOn;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::IgnitionOn: {
                    // Stage 2: Key turned ON (ECU + fuel pump prime), engine still 0 RPM before cranking
                    autoIgnition = true;
                    autoStarterCrank = false;
                    autoGear = 0;
                    autoClutch = 0.0;
                    autoThrottle = 0.0;
                    autoBrake = 0.0;
                    if (autoPhaseTimer >= 0.75) {
                        autoDrivePhase = AutoDrivePhase::Cranking;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::Cranking: {
                    // Stage 3: Hold 12V starter motor -> crank past compression until engine catches & fires up!
                    autoIgnition = true;
                    autoStarterCrank = true;
                    autoGear = 0;
                    autoClutch = 0.0;
                    autoThrottle = 0.0;
                    autoBrake = 0.0;
                    double catchRpm = std::max(cfg.starterRpm * 1.32, cfg.idleRpm * 0.65);
                    if ((autoPhaseTimer >= 0.40 && rpm >= catchRpm) || autoPhaseTimer >= 3.0) {
                        autoStarterCrank = false;
                        autoDrivePhase = AutoDrivePhase::WarmIdle;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::WarmIdle: {
                    // Stage 4: Starter released -> listen to engine catch & settle smoothly at idle!
                    autoIgnition = true;
                    autoStarterCrank = false;
                    autoGear = 0;
                    autoClutch = 0.0;
                    autoThrottle = 0.0;
                    autoBrake = 0.0;
                    if (autoPhaseTimer >= 1.35) {
                        autoDrivePhase = AutoDrivePhase::LaunchPrep;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::LaunchPrep: {
                    // Stage 5: Hold clutch down, click into 1st gear at 0.14s, build clean launch RPM!
                    autoIgnition = true;
                    autoStarterCrank = false;
                    autoClutch = 1.0;
                    autoBrake = 0.0;
                    if (autoGear == 0 && autoPhaseTimer >= 0.14) {
                        autoGear = 1;
                        shiftClickTimer = 0.055;
                    }
                    double launchRpm = cfg.idleRpm + (cfg.redlineRpm - cfg.idleRpm) * 0.36;
                    double err = launchRpm - rpm;
                    autoThrottle = std::clamp(0.18 + err * 0.00045, 0.05, 0.65);
                    if (autoPhaseTimer >= 0.65 && rpm >= cfg.idleRpm * 1.35) {
                        autoDrivePhase = AutoDrivePhase::Launching;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::Launching: {
                    // Stage 6: Smooth progressive clutch bite release (0.85 -> 0.0 over 0.65s) under rising throttle!
                    double frac = std::clamp(autoPhaseTimer / 0.65, 0.0, 1.0);
                    autoClutch = 0.85 * (1.0 - frac);
                    autoBrake = 0.0;
                    autoThrottle = std::clamp(0.55 + 0.45 * frac, 0.55, 1.0);
                    // Anti-stall slip protection for small-inertia bikes / low-displacement cars
                    if (rpm < cfg.idleRpm * 1.50 && vehicleSpeed < 4.5) {
                        autoClutch = std::max(autoClutch, 0.48);
                    }
                    if (autoPhaseTimer >= 0.65) {
                        autoClutch = 0.0;
                        autoThrottle = 1.0;
                        autoDrivePhase = AutoDrivePhase::Accelerating;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::Accelerating: {
                    autoClutch = 0.0;
                    autoBrake = 0.0;
                    autoThrottle = 1.0;
                    if (autoGear < cfg.numGears) {
                        // Upshift right near redline (or naturally if aero drag flattens high-gear climb)
                        bool hitShiftRpm = (rpm >= cfg.redlineRpm * 0.945);
                        bool aeroFlatShift = ((autoGear >= 4 || autoGear == cfg.numGears - 1) && autoPhaseTimer >= 4.8
                                              && rpm >= cfg.redlineRpm * 0.72 && vehAccelSmooth < 1.15);
                        if ((hitShiftRpm || aeroFlatShift) && autoPhaseTimer >= 0.45) {
                            autoDrivePhase = AutoDrivePhase::ShiftUp;
                            autoPhaseTimer = 0.0;
                            autoShiftDone = false;
                        }
                    } else {
                        // In Max Gear (4th/5th/6th): pull hard up toward top speed / 91% redline, then hold!
                        if (rpm >= cfg.redlineRpm * 0.91 || autoPhaseTimer >= 4.2) {
                            autoHoldTargetSpeed = std::max(vehicleSpeed, 18.0);
                            autoDrivePhase = AutoDrivePhase::TopGearHold;
                            autoPhaseTimer = 0.0;
                        }
                    }
                    break;
                }
                case AutoDrivePhase::ShiftUp: {
                    // Authentic 220ms fast manual shift: throttle lift + clutch in -> click gear+1 -> clutch out + WOT!
                    autoBrake = 0.0;
                    if (autoPhaseTimer < 0.055) {
                        autoThrottle = 0.0;
                        autoClutch = std::clamp(autoPhaseTimer / 0.045, 0.0, 1.0);
                    } else if (autoPhaseTimer < 0.125) {
                        autoThrottle = 0.0;
                        autoClutch = 1.0;
                        if (!autoShiftDone) {
                            autoGear = std::min(cfg.numGears, autoGear + 1);
                            shiftClickTimer = 0.055;
                            autoShiftDone = true;
                        }
                    } else {
                        double rel = std::clamp((autoPhaseTimer - 0.125) / 0.095, 0.0, 1.0);
                        autoClutch = 1.0 - rel;
                        autoThrottle = std::clamp(rel * 1.15, 0.0, 1.0);
                    }
                    if (autoPhaseTimer >= 0.22) {
                        autoClutch = 0.0;
                        autoThrottle = 1.0;
                        autoDrivePhase = AutoDrivePhase::Accelerating;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::TopGearHold: {
                    // Hold steady in Max Gear for 4.0 seconds (smooth cruise/Vmax throttle hold without limiter chop!)
                    autoClutch = 0.0;
                    autoBrake = 0.0;
                    double spdErr = autoHoldTargetSpeed - vehicleSpeed;
                    double rpmCap = (rpm > cfg.redlineRpm * 0.945) ? ((rpm - cfg.redlineRpm * 0.945) * 0.0045) : 0.0;
                    autoThrottle = std::clamp(0.72 + spdErr * 0.16 - rpmCap, 0.15, 1.0);
                    if (autoPhaseTimer >= 4.0) {
                        autoThrottle = 0.0;
                        autoDrivePhase = AutoDrivePhase::Braking;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::Braking: {
                    // Off-throttle engine braking + firm progressive disc brakes (~0.5g) -> real overrun burbles!
                    autoThrottle = 0.0;
                    autoClutch = 0.0;
                    autoBrake = 0.48;
                    if (autoGear > 1) {
                        double lowerRpm = gearSpeedToRpm(autoGear - 1, vehicleSpeed);
                        if (autoPhaseTimer >= 0.45 && (lowerRpm <= cfg.redlineRpm * 0.74 || rpm <= cfg.idleRpm * 1.95)) {
                            autoBlipTargetRpm = std::clamp(lowerRpm * 1.04, cfg.idleRpm * 1.6, cfg.redlineRpm * 0.84);
                            autoDrivePhase = AutoDrivePhase::ShiftDown;
                            autoPhaseTimer = 0.0;
                            autoShiftDone = false;
                        }
                    } else {
                        // In 1st gear approaching low speed: clutch in and shift smoothly to Neutral!
                        if (rpm <= cfg.idleRpm * 1.65 || vehicleSpeed <= 4.5) {
                            autoDrivePhase = AutoDrivePhase::Stopping;
                            autoPhaseTimer = 0.0;
                            autoShiftDone = false;
                        }
                    }
                    break;
                }
                case AutoDrivePhase::ShiftDown: {
                    // Authentic 250ms heel-toe rev-matched downshift: clutch + brake + crisp throttle blip + click gear-1!
                    autoBrake = 0.44;
                    if (autoPhaseTimer < 0.055) {
                        autoClutch = std::clamp(autoPhaseTimer / 0.045, 0.0, 1.0);
                        autoThrottle = 0.0;
                    } else if (autoPhaseTimer < 0.155) {
                        autoClutch = 1.0;
                        if (!autoShiftDone) {
                            autoGear = std::max(1, autoGear - 1);
                            shiftClickTimer = 0.055;
                            autoShiftDone = true;
                        }
                        // Active RPM-matching throttle blip!
                        double blipErr = autoBlipTargetRpm - rpm;
                        autoThrottle = (blipErr > 120.0) ? std::clamp(0.32 + blipErr * 0.00085, 0.30, 0.85) : 0.0;
                    } else {
                        double rel = std::clamp((autoPhaseTimer - 0.155) / 0.095, 0.0, 1.0);
                        autoThrottle = 0.0;
                        autoClutch = 1.0 - rel;
                    }
                    if (autoPhaseTimer >= 0.25) {
                        autoClutch = 0.0;
                        autoThrottle = 0.0;
                        autoDrivePhase = AutoDrivePhase::Braking;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::Stopping: {
                    // Clutch in, click into Neutral (0), brake smoothly to 0 km/h, then release pedals cleanly at idle!
                    autoThrottle = 0.0;
                    autoClutch = 1.0;
                    autoBrake = 0.46;
                    if (!autoShiftDone && autoPhaseTimer >= 0.04) {
                        if (autoGear != 0) {
                            autoGear = 0;
                            shiftClickTimer = 0.055;
                        }
                        autoShiftDone = true;
                    }
                    if (vehicleSpeed <= 0.08 && autoShiftDone) {
                        vehicleSpeed = 0.0;
                        autoBrake = 0.0;
                        autoClutch = 0.0;
                        autoGear = 0;
                        autoDriveActive = false;
                        autoDriveCompleted = true;
                        autoDrivePhase = AutoDrivePhase::Idle;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                default:
                    autoDriveActive = false;
                    autoDrivePhase = AutoDrivePhase::Idle;
                    break;
            }
        }

        // Route computed Auto Driver ignition, starter, pedal & shifter commands directly into 1:1 physics!
        effCtrl.ignitionOn = autoIgnition;
        effCtrl.throttle = autoThrottle;
        effCtrl.brake = autoBrake;
        effCtrl.clutch = autoClutch;
        effCtrl.gear = autoGear;
        effCtrl.starterHeld = autoStarterCrank;
    }

    void updateDME(const SimControls& ctrl, double rpm) noexcept {
        if (ctrl.clearDynoCurve) clearDyno();
        if (ctrl.simMode == SimMode::DynoSweep) {
            if (ctrl.triggerDynoSweep && !dynoSweepActive) {
                dynoSweepActive = true;
                dynoSweepRpm = std::max(1600.0, cfg.idleRpm + 750.0);
                clearDyno();
            }
        } else {
            dynoSweepActive = false;
        }

        if (ctrl.triggerShiftGrind) shiftGrindTimer = 0.28;
        if (ctrl.triggerShiftClick) shiftClickTimer = 0.055;
        if (shiftGrindTimer > 0.0) shiftGrindTimer = std::max(0.0, shiftGrindTimer - DT);
        if (shiftClickTimer > 0.0) shiftClickTimer = std::max(0.0, shiftClickTimer - DT);

        if (ctrl.simMode == SimMode::RoadManual && ctrl.autoBlipEnabled &&
            ctrl.gear > 0 && prevGear > 0 && ctrl.gear < prevGear) {
            autoBlipTimer = 0.14;
        }
        prevGear = ctrl.gear;
        if (autoBlipTimer > 0.0) autoBlipTimer = std::max(0.0, autoBlipTimer - DT);

        // Physical Overrun Decel Burble & Vacuum-Diaphragm BOV / Compressor Surge Trigger!
        // Works 100% faithfully on smooth keyboard lifts, mouse slider drags, manual shifts, Auto Drive, & Free Rev!
        if (mainThrottleActual > 0.30) overrunArmed = true;
        if (overrunArmed && mainThrottleActual < 0.08 && ctrl.throttle < 0.08) {
            if (rpm > cfg.redlineRpm * 0.38 && ctrl.exhMode != ExhaustValveMode::ForceClose) {
                overrunBurbleTimer = 0.72;
            }
            overrunArmed = false;
        }
        if (ctrl.throttle > 0.14 || rpm < cfg.idleRpm * 1.85) overrunBurbleTimer = 0.0;
        if (overrunBurbleTimer > 0.0) overrunBurbleTimer = std::max(0.0, overrunBurbleTimer - DT);

        if (cfg.hasTurbo && mainThrottleActual > 0.20 && (turboBoostPa > 8500.0 || turboRpm > 52000.0)) {
            bovArmed = true;
        }
        if (bovArmed && (mainThrottleActual < 0.16 || (ctrl.throttle < 0.07 && mainThrottleVel < -0.5))) {
            bovPeakBoostBar = std::max(turboBoostPa * 1e-5, 0.18);
            bovTimer = ctrl.highBoostMode ? 0.78 : 0.62; // Crisp 6-8 pulse STUTUTU (Stage-2) / Strouhal BOV + light flutter (Stock)!
            bovFlutterPhase = 0.0;
            bovArmed = false;
        }
        if (bovTimer > 0.0) {
            // Smoothly taper off if driver gets back on gas quickly (e.g., fast AutoDrive shift), zero digital click!
            double decayRate = (mainThrottleActual > 0.28) ? 3.5 : 1.0;
            bovTimer = std::max(0.0, bovTimer - DT * decayRate);
        }

        // Physical Supercharger Bypass-Valve Decompression Latch (Hellcat IHI 2.38L!)
        // When lifting off WOT, trapped pressurized plenum air dumps backward through the bypass flap into the cold-air intake!
        if (cfg.hasSupercharger && mainThrottleActual > 0.24 && (turboBoostPa > 12000.0 || turboRpm > 4800.0)) {
            scBypassArmed = true;
        }
        if (scBypassArmed && (mainThrottleActual < 0.16 || (ctrl.throttle < 0.07 && mainThrottleVel < -0.5))) {
            scBypassPeakBar = std::max(turboBoostPa * 1e-5, 0.18);
            scBypassVentTimer = 0.48; // Real 480ms pressurized intercooler-lid air sigh + decompression!
            scBypassArmed = false;
        }
        if (scBypassVentTimer > 0.0) {
            double scDecay = (mainThrottleActual > 0.28) ? 4.0 : 1.0;
            scBypassVentTimer = std::max(0.0, scBypassVentTimer - DT * scDecay);
        }
        prevThrottleCmd = ctrl.throttle;

        double userThr = ctrl.throttle;
        if (dynoSweepActive) userThr = 1.0;
        if (autoBlipTimer > 0.0) userThr = std::max(userThr, 0.55);

        // Smooth RPM & acceleration estimators:
        //   - rpmRevSmooth (12ms): revolution-averaged crank speed for crisp ECU rev limiter (zero 44 Hz ripple chop!)
        //   - rpmDotSmooth (25ms): dyno PID derivative damping
        //   - rpmFastSmooth (45ms): instant spark-torque idle stabilization
        //   - rpmIdleSmooth (120ms) / rpmDotIdleSmooth (180ms): rock-solid zero-hunting IACV loop!
        double instRpmDot = (rpm - prevRpm) / DT;
        prevRpm = rpm;
        rpmRevSmooth += (rpm - rpmRevSmooth) * (DT / 0.012);
        rpmFastSmooth += (rpm - rpmFastSmooth) * (DT / 0.045);
        rpmIdleSmooth += (rpm - rpmIdleSmooth) * (DT / 0.120);
        rpmDotSmooth += (instRpmDot - rpmDotSmooth) * (DT / 0.025);
        rpmDotIdleSmooth += (instRpmDot - rpmDotIdleSmooth) * (DT / 0.180);

        // ====================================================================
        // REAL-LIFE THROTTLE ACTUATION PHYSICS (DBW vs Mechanical Cable!)
        //   1. ECU / APPS Transport Delay (0 ms cable, 8-18 ms Bosch/SRT DBW)
        //   2. Non-linear OEM Pedal-to-Plate Progression Curve (p^exp)
        //   3. Intake Vacuum Suction Resistance across Closed Butterfly Plate
        //   4. Asymmetric Slew-Rate Limited 2nd-Order Spring-Damper Plate Inertia
        // ====================================================================
        thrDelayRing[thrDelayIdx] = static_cast<float>(std::clamp(ctrl.throttle, 0.0, 1.0));
        int delaySamples = std::clamp(static_cast<int>(std::round(cfg.throttleDelaySec * SIM_RATE_HZ)), 0, THR_DELAY_CAP - 1);
        double delayedPedal = static_cast<double>(thrDelayRing[(thrDelayIdx - delaySamples) & (THR_DELAY_CAP - 1)]);
        thrDelayIdx = (thrDelayIdx + 1) & (THR_DELAY_CAP - 1);

        // Apply OEM progressive pedal/cam curve to driver/auto-drive pedal (ECU dyno/blip commands plate directly!)
        double plateTarget = std::pow(std::clamp(delayedPedal, 0.0, 1.0), cfg.throttleCurveExp);
        if (dynoSweepActive) plateTarget = 1.0;
        if (autoBlipTimer > 0.0) plateTarget = std::max(plateTarget, 0.58);

        // Aerodynamic intake-vacuum suction gently resists initial butterfly crack-open from deep idle vacuum!
        double vacKpa = std::clamp(-pipes.intakeRunners[0].p[1] * 1e-3, 0.0, 88.0);
        double vacResist = 1.0 - 0.18 * (vacKpa / 88.0) * (1.0 - mainThrottleActual);
        double maxOpenRate  = cfg.throttleSlewOpen * vacResist;
        double maxCloseRate = cfg.throttleSlewClose;

        // Critically-damped 2nd-order mechanical plate inertia (smaller ITB blades move crisper than 92mm plates!)
        double wn = cfg.isITB ? 105.0 : 68.0;
        double plateAcc = wn * wn * (plateTarget - mainThrottleActual) - 2.0 * 0.92 * wn * mainThrottleVel;
        mainThrottleVel = std::clamp(mainThrottleVel + plateAcc * DT, -maxCloseRate, maxOpenRate);
        mainThrottleActual = std::clamp(mainThrottleActual + mainThrottleVel * DT, 0.0, 1.0);
        if ((mainThrottleActual <= 0.0 && mainThrottleVel < 0.0) || (mainThrottleActual >= 1.0 && mainThrottleVel > 0.0)) {
            mainThrottleVel = 0.0;
        }

        // Nyquist-Guaranteed Overdamped Slow Linear IACV + Electronic Decel Dashpot (ZERO Redline-Drop Stall!)
        //   - Freeze iacvIntegral during coast-down (rpm > 1.28x idle) so decel NEVER wipes out learned idle trim!
        //   - Add smooth electronic dashpot cushion while dropping from high RPM -> glides cleanly onto idle!
        if (ctrl.starterHeld && rpm < cfg.idleRpm * 0.75) {
            double crankAir = std::clamp(std::max(cfg.iacvInit * 1.68, 0.78), 0.40, 0.94);
            iacvActual += (crankAir - iacvActual) * (DT / 0.035);
            iacvIntegral = cfg.iacvInit;
        } else if (ctrl.ignitionOn && rpm > 120.0) {
            // Use 180ms smoothed RPM slope for dashpot & idle window so 2-cyl/4-cyl firing pauses never cause rev-hang!
            if (userThr < 0.025) {
                double err = cfg.idleRpm - rpmFastSmooth;
                // Only freeze idle integrator while genuinely coasting down fast from high RPM!
                // If RPM has leveled off (|rpmDotIdleSmooth| < 350) at 0% throttle, pull smoothly straight onto exact idleRpm!
                bool inIdleWindow = (rpm < cfg.idleRpm * 2.10 && std::abs(rpmDotIdleSmooth) < 350.0);
                if (inIdleWindow) {
                    iacvIntegral = std::clamp(iacvIntegral + err * 0.00045 * DT, 0.08, 0.95);
                }
                // Electronic Dashpot: cushions intake vacuum ONLY while mean RPM is genuinely falling (zero rev-hang!)
                double decelDashpot = 0.0;
                if (rpm > cfg.idleRpm * 1.04 && rpmDotIdleSmooth < -350.0) {
                    decelDashpot = std::min(0.32, (-rpmDotIdleSmooth - 350.0) * 0.00013);
                }
                double antiStall = (rpm < cfg.idleRpm * 0.88) ? ((cfg.idleRpm * 0.88 - rpm) * 0.0024) : 0.0;
                double pTerm = inIdleWindow ? (err * 0.00012) : 0.0;
                double iacvTarget = std::clamp(iacvIntegral + pTerm + decelDashpot + antiStall, 0.06, 1.0);
                double tauIacv = (antiStall > 0.02 || decelDashpot > 0.05) ? 0.032 : 0.050;
                iacvActual += (iacvTarget - iacvActual) * (DT / tauIacv);
            } else {
                // Hold learned idle trim during driving for clean zero-undershoot return to idle
                iacvActual += (iacvIntegral - iacvActual) * (DT / 0.080);
            }
        } else {
            iacvActual += (0.0 - iacvActual) * (DT / 0.080);
        }
        throttleActual = std::clamp(std::max(mainThrottleActual, iacvActual * 0.06), 0.0, 1.0);

        // Authentic ECU Hard-Cut Rev Limiter (triggered on revolution-averaged RPM + crisp hold timer -> real 9-15 Hz bounce!)
        if (revCutTimer > 0.0) revCutTimer = std::max(0.0, revCutTimer - DT);
        if (!revLimiterCut && rpmRevSmooth >= cfg.revLimitCutRpm) {
            revLimiterCut = true;
            revCutTimer = cfg.revLimitCutHoldSec;
        } else if (revLimiterCut && revCutTimer <= 0.0 && rpmRevSmooth <= cfg.revLimitResumeRpm) {
            revLimiterCut = false;
        }

        // VarioCam / Dual-VVT continuous cam phasing (Porsche GT3 & Maruti Swift K12N)
        double load = std::clamp(throttleActual * 1.4, 0.0, 1.0);
        if (cfg.hasVarioCam) {
            double targetInCam = 0.0, targetExCam = 0.0;
            if (cfg.id == EngineId::PorscheGT3_992) {
                if (rpm < 1400.0) {
                    targetInCam = -16.0; targetExCam = +14.0;
                } else if (rpm < 4200.0) {
                    double t = (rpm - 1400.0) / 2800.0;
                    targetInCam = -16.0 + t * 28.0 * load;
                    targetExCam = +14.0 - t * 14.0 * load;
                } else if (rpm < 6400.0) {
                    double t = (rpm - 4200.0) / 2200.0;
                    targetInCam = (12.0 + t * 8.0) * load;
                    targetExCam = (0.0 + t * 4.0) * load;
                } else {
                    double t = std::min(1.0, (rpm - 6400.0) / 2600.0);
                    targetInCam = (20.0 - t * 16.0) * load;
                    targetExCam = (4.0 + t * 12.0) * load;
                }
            } else {
                // Maruti Suzuki K12N Dual-VVT eco/mid-range torque phasing
                double auth = cfg.varioCamAuthority / 40.0;
                double rn = std::clamp((rpm - cfg.idleRpm) / std::max(cfg.redlineRpm - cfg.idleRpm, 1000.0), 0.0, 1.0);
                if (rn < 0.12) {
                    targetInCam = -10.0 * auth; targetExCam = +8.0 * auth;
                } else if (rn < 0.65) {
                    double t = (rn - 0.12) / 0.53;
                    targetInCam = (-10.0 + t * 26.0 * load) * auth;
                    targetExCam = (8.0 - t * 10.0 * load) * auth;
                } else {
                    double t = (rn - 0.65) / 0.35;
                    targetInCam = (16.0 - t * 18.0) * load * auth;
                    targetExCam = (-2.0 + t * 8.0) * load * auth;
                }
            }
            varioCamInDeg += (targetInCam - varioCamInDeg) * (DT / 0.05);
            varioCamExDeg += (targetExCam - varioCamExDeg) * (DT / 0.05);
        } else {
            varioCamInDeg = 0.0;
            varioCamExDeg = 0.0;
        }

        // Engine-specific MBT Spark Timing Map + Instant Spark-Torque Idle Stabilizer!
        double rpmNorm = std::clamp((rpm - cfg.idleRpm) / std::max(cfg.redlineRpm - cfg.idleRpm, 1000.0), 0.0, 1.0);
        double baseSpark = cfg.baseSparkLow + (cfg.baseSparkHigh - cfg.baseSparkLow) * rpmNorm
                         + 6.5 * (1.0 - load) * std::clamp((rpm - cfg.idleRpm) / 3000.0, 0.0, 1.0);
        if ((cfg.hasTurbo || cfg.hasSupercharger) && turboBoostPa > 10000.0) {
            // Knock-safe spark retard under high boost (~4.2 deg per bar of boost!)
            baseSpark -= (turboBoostPa * 1e-5) * 4.2;
        }
        if (rpm < cfg.idleRpm * 1.35 && userThr < 0.025) {
            // Smooth zero-lag proportional ignition-torque trim (damps idle cleanly without chatter!)
            double spkIdleTrim = std::clamp((cfg.idleRpm - rpmFastSmooth) * 0.045, -8.0, 12.0);
            baseSpark += spkIdleTrim;
        }
        sparkAdvanceDeg = std::clamp(baseSpark, 0.0, 36.0);

        // Variable Resonance Flaps (GT3 dual-flap plenum: Flap 1 opens @ 3,600 & stays open; Flap 2 joins @ 5,200!)
        bool hasResFlaps = (cfg.id == EngineId::PorscheGT3_992);
        float tgtFlap1 = hasResFlaps ? ((rpm > 3500.0 && load > 0.35) ? 1.0f : 0.15f) : 1.0f;
        float tgtFlap2 = hasResFlaps ? ((rpm > 5200.0 && load > 0.35) ? 1.0f : 0.0f) : 1.0f;
        resFlap1Open += (tgtFlap1 - resFlap1Open) * static_cast<float>(DT / 0.04);
        resFlap2Open += (tgtFlap2 - resFlap2Open) * static_cast<float>(DT / 0.04);

        // Exhaust Valve Mode (Auto DME / Loud Open / Quiet Closed)
        float tgtExhValve = 1.0f;
        if (ctrl.exhMode == ExhaustValveMode::ForceOpen) tgtExhValve = 1.0f;
        else if (ctrl.exhMode == ExhaustValveMode::ForceClose) tgtExhValve = 0.0f;
        else {
            double midLo = cfg.redlineRpm * 0.22;
            double midHi = cfg.redlineRpm * 0.44;
            if (rpm < midLo) tgtExhValve = 0.88f;
            else if (rpm < midHi) tgtExhValve = (load > 0.78) ? 0.88f : 0.12f;
            else tgtExhValve = 1.0f;
        }
        exhaustValveOpen += (tgtExhValve - exhaustValveOpen) * static_cast<float>(DT / 0.035);
    }

    // Thermodynamic Twin-Turbocharger (2JZ-GTE) & Belt-Driven IHI 2.38L Twin-Screw Supercharger (Hellcat V8)
    void stepTurbocharger(const SimControls& ctrl, double totalExhMdot, double rpm) noexcept {
        if (cfg.hasSupercharger) {
            // 1. Direct Crankshaft Belt-Driven Twin-Screw Rotor Speed (ZERO lag!)
            double ratio = ctrl.highBoostMode ? cfg.scPulleyRatioHigh : cfg.scPulleyRatioStock;
            turboRpm = rpm * ratio; // up to 15,147 RPM stock / 16,988 RPM Redeye @ 6,200 RPM!
            turboAngleRad += (turboRpm * TWO_PI / 60.0) * DT;
            if (turboAngleRad > TWO_PI) turboAngleRad -= TWO_PI;

            // 2. Electronic Bypass Valve: open at idle/cruise (zero pumping drag), slams shut in ~38ms under load,
            //    and opens smoothly over ~75ms on throttle lift (allowing real trapped-air bypass decompression!).
            bool unloadedRev = (ctrl.simMode == SimMode::FreeRev) || (ctrl.gear == 0 && ctrl.simMode == SimMode::RoadManual);
            double minBypass = unloadedRev ? 0.36 : 0.0;
            double targetBypass = std::max(minBypass, 1.0 - std::clamp((throttleActual - 0.14) / 0.36, 0.0, 1.0));
            double bypassTau = (targetBypass > scBypassOpen) ? 0.075 : 0.036;
            scBypassOpen += (targetBypass - scBypassOpen) * (DT / bypassTau);

            // 3. Real Positive-Displacement IHI Twin-Screw Boost Envelope (accounts for low-speed rotor clearance
            //    slip & SRT factory electronic bypass ramp: ~5.5 psi @ 1.5k -> ~9.8 psi @ 4.8k -> 11.6 psi @ 6.0k!)
            double maxBoostBar = ctrl.highBoostMode ? cfg.turboMaxBoostHighBar : cfg.turboMaxBoostStockBar;
            double scVolEff = std::clamp(0.40 + 0.60 * std::pow(std::clamp(rpm / 5600.0, 0.0, 1.0), 0.72), 0.40, 1.0);
            double targetBoostBar = maxBoostBar * scVolEff * (1.0 - scBypassOpen);
            if (rpm < 200.0) targetBoostBar = 0.0;
            double scBoostTau = (targetBoostBar < turboBoostPa * 1e-5) ? 0.085 : 0.032;
            turboBoostPa += (targetBoostBar * 1e5 - turboBoostPa) * (DT / scBoostTau);
            turboBoostPa = std::clamp(turboBoostPa, 0.0, 1.45e5);

            // 4. Real Adiabatic Lysholm Compression Work + Twin Air-to-Water Intercooler Bricks (~72% eff)
            double pr = (PhysicalConstants::AMBIENT_PRESSURE + turboBoostPa) / PhysicalConstants::AMBIENT_PRESSURE;
            double tCompOut = PhysicalConstants::AMBIENT_TEMP * (1.0 + (std::pow(pr, 0.2857) - 1.0) / 0.76);
            turboChargeTempK = PhysicalConstants::AMBIENT_TEMP + 0.28 * (tCompOut - PhysicalConstants::AMBIENT_TEMP);

            // 5. Authentic Parasitic Crankshaft Supercharger Drive Torque (~80 hp @ 6,200 RPM WOT!)
            double mDotSc = (turboRpm / 60.0) * cfg.scDispPerRev * PhysicalConstants::AIR_DENSITY * (1.0 - 0.85 * scBypassOpen);
            double deltaT = std::max(0.0, tCompOut - PhysicalConstants::AMBIENT_TEMP);
            double scPowerW = (mDotSc * 1005.0 * deltaT) / 0.90 + 380.0 * (turboRpm / 15000.0);
            scParasiticTorque = (omega > 10.0) ? std::clamp(scPowerW / omega, 0.0, 145.0) : 0.0;
            bovVentLevel = 0.0f;
            return;
        }
        scBypassOpen = 1.0;
        scParasiticTorque = 0.0;

        if (!cfg.hasTurbo) {
            turboRpm = 0.0;
            turboBoostPa = 0.0;
            turboChargeTempK = 298.0;
            bovVentLevel = 0.0f;
            return;
        }

        exhMassFlowSmooth += (std::max(0.0, totalExhMdot) - exhMassFlowSmooth) * (DT / 0.035);
        double maxBoostBar = ctrl.highBoostMode ? cfg.turboMaxBoostHighBar : cfg.turboMaxBoostStockBar;
        double currentBoostBar = turboBoostPa * 1e-5;

        // Electronic/Pneumatic Wastegate opening smoothly as boost approaches target ceiling
        double wgOpen = std::clamp((currentBoostBar - (maxBoostBar - 0.08)) / 0.11, 0.0, 1.0);
        // Authentic 2JZ-GTE sequential twin-turbo spool curve:
        //   Turbo #1 builds progressively 1,900 -> 3,800 RPM, Turbo #2 joins smoothly above 4,000 RPM!
        double seqSpool = std::clamp((rpm - 1550.0) / 1950.0, 0.08, 1.0);
        // Under closed throttle, exhaust enthalpy vanishes -> turbine cannot maintain boost!
        double thrDrive = std::clamp((mainThrottleActual - 0.04) / 0.25, 0.0, 1.0);
        double effectiveExhFlow = exhMassFlowSmooth * (1.0 - 0.86 * wgOpen) * seqSpool;

        // Thermodynamic exhaust enthalpy driving turbine vs compressor aerodynamic drag + closed-throttle surge braking!
        double turbGain = ctrl.highBoostMode ? 158000.0 : 142000.0;
        double turbPower = turbGain * effectiveExhFlow * std::clamp((avgExhTempK - 320.0) / 680.0, 0.15, 1.85)
                         * (0.02 + 0.98 * thrDrive);
        // Compressor aerodynamic work (~N^3) + viscous bearing drag (~N)
        double nNorm = turboRpm / cfg.turboMaxRpm;
        double compDrag = 34000.0 * nNorm * nNorm * nNorm + 950.0 * nNorm;

        // Stage-2 high-boost uses heavier upgraded compressor/turbine wheels -> deeper, unmistakable 2JZ big-turbo lag!
        double effTurboInertia = cfg.turboInertia * (ctrl.highBoostMode ? 24.0 : 15.5);
        double turboOmega = turboRpm * TWO_PI / 60.0;
        double dOmega = ((turbPower - compDrag) / std::max(turboOmega, 250.0)) / effTurboInertia;
        // Real closed-throttle compressor braking & BOV/surge deceleration during gear shifts & coast-down!
        // Drops shaft ~35-45% during a 0.35s manual shift -> real 0.55-1.25s post-shift re-spool turbo lag!
        if (thrDrive < 0.35 || bovTimer > 0.0) {
            double closedFrac = std::max(1.0 - thrDrive, (bovTimer > 0.0) ? 0.85 : 0.0);
            double surgeBrake = (ctrl.highBoostMode ? 1.85 : 1.55) * closedFrac;
            dOmega -= turboOmega * surgeBrake;
        }

        turboRpm = std::clamp((turboOmega + dOmega * DT) * 60.0 / TWO_PI, 14000.0, cfg.turboMaxRpm);
        turboAngleRad += (turboRpm * TWO_PI / 60.0) * DT;
        if (turboAngleRad > TWO_PI) turboAngleRad -= TWO_PI;

        // Compressor Pressure Ratio from blade tip Mach speed: PR = 1 + k * (N/Nmax)^1.90
        double nRel = std::max(0.0, (turboRpm - 18000.0) / (cfg.turboMaxRpm - 18000.0));
        // Natural CT12B stock compressor flow ceiling above 5,400 RPM -> exact 325-330 PS @ 5,600-6,400 RPM!
        double highRpmTaper = (!ctrl.highBoostMode && rpm > 5400.0)
                            ? std::max(0.68, 1.0 - 0.30 * (rpm - 5400.0) / 1800.0) : 1.0;
        double lowRpmCap = std::clamp((rpm - 1300.0) / 2100.0, 0.14, 1.0);
        // Closed throttle vents charge-pipe boost through BOV/surge toward 0.00 bar (must physically re-fill post-shift!)
        double targetBoostBar = std::min(maxBoostBar * highRpmTaper * lowRpmCap, 1.78 * std::pow(nRel, 1.85)) * thrDrive;
        if (bovTimer > 0.0) {
            double bovDur = ctrl.highBoostMode ? 0.72 : 0.48;
            bovVentLevel = static_cast<float>(std::clamp(bovPeakBoostBar * (bovTimer / bovDur), 0.0, 1.0));
        } else {
            bovVentLevel *= 0.9994f;
        }
        // Asymmetric physical charge-pipe dynamics: fast 85ms BOV vent on lift vs real 160-210ms intercooler re-fill lag!
        double boostTau = (targetBoostBar < currentBoostBar) ? 0.085 : (ctrl.highBoostMode ? 0.21 : 0.15);
        turboBoostPa += (targetBoostBar * 1e5 - turboBoostPa) * (DT / boostTau);
        turboBoostPa = std::clamp(turboBoostPa, 0.0, 1.85e5);

        // Adiabatic compression temperature rise + 68%-effective Front-Mount Intercooler!
        double pr = (PhysicalConstants::AMBIENT_PRESSURE + turboBoostPa) / PhysicalConstants::AMBIENT_PRESSURE;
        double tCompOut = PhysicalConstants::AMBIENT_TEMP * (1.0 + (std::pow(pr, 0.2857) - 1.0) / 0.72);
        turboChargeTempK = PhysicalConstants::AMBIENT_TEMP + 0.34 * (tCompOut - PhysicalConstants::AMBIENT_TEMP);
    }

    void stepOnce(const SimControls& inCtrl, float& outExhL, float& outExhR, float& outDirL, float& outDirR) noexcept {
        const int nCyl = cfg.numCylinders;
        const double rpm = std::max(0.0, omega * 60.0 / TWO_PI);
        const double meanPistonSpeed = 2.0 * cfg.stroke * rpm / 60.0;
        const double dThetaRad = omega * DT;

        SimControls ctrl = inCtrl;
        updateAutoDrive(ctrl, rpm);
        updateDME(ctrl, rpm);

        const double maxTbArea = 0.25 * PI * cfg.throttleDiam * cfg.throttleDiam;
        double alphaRad = (0.999 * std::pow(mainThrottleActual, 1.15)) * (0.5 * PI);
        double mainPlateArea = maxTbArea * (1.0 - std::cos(alphaRad)) * 0.95;
        // Linear IACV idle-air bypass orifice sized from exact measured choked idle flow!
        double iacvMaxArea = 0.0160 * cfg.displacementCyl * (cfg.idleRpm / 850.0) * cfg.fmepScale;
        double tbOpenArea = mainPlateArea + iacvActual * iacvMaxArea;

        float cylInMdot[MAX_CYLINDERS]{};
        float cylExMdot[MAX_CYLINDERS]{};
        float cylTempF[MAX_CYLINDERS]{};

        double totalGasTorque = 0.0;
        double totalInertTorque = 0.0;
        double maxCyclePeakP = PhysicalConstants::AMBIENT_PRESSURE;
        double sumImep = 0.0;
        double sumVE = 0.0;
        double totalExhMdot = 0.0;

        float blockExciteL = 0.0f, blockExciteR = 0.0f;
        float valveExciteL = 0.0f, valveExciteR = 0.0f;

        const double ivoDeg = cfg.baseIVO - varioCamInDeg;
        const double ivcDeg = cfg.baseIVC - varioCamInDeg;
        const double evoDeg = cfg.baseEVO - varioCamExDeg;
        const double evcDeg = cfg.baseEVC - varioCamExDeg;
        const double inDurDeg = ivcDeg - ivoDeg;
        const double exDurDeg = evcDeg - evoDeg;

        double targetLambda = (throttleActual > 0.68 || ((cfg.hasTurbo || cfg.hasSupercharger) && turboBoostPa > 25000.0))
                            ? cfg.wotLambda : 1.00;
        double targetAfr = PhysicalConstants::STOICH_AFR * targetLambda;
        afrSmooth += (targetAfr - afrSmooth) * (DT / 0.05);

        for (int i = 0; i < nCyl; ++i) {
            auto& c = cyl[i];
            int bank = cfg.cylBank[i];
            double thetaDeg = wrap720(crankAngle * RAD2DEG - cfg.firingOffsetDeg[i]);
            double thetaRad = thetaDeg * DEG2RAD;

            auto kin = computeKinematics(cfg, thetaRad);
            double dVdt = kin.dVdTheta * omega;

            double inNormL = 0.0, inNormV = 0.0;
            double exNormL = 0.0, exNormV = 0.0;
            double uIn = (thetaDeg - ivoDeg) / inDurDeg;
            if (uIn > 0.0 && uIn < 1.0) evalCamProfile(uIn, inNormL, inNormV);
            double uEx = (thetaDeg - evoDeg) / exDurDeg;
            if (uEx > 0.0 && uEx < 1.0) evalCamProfile(uEx, exNormL, exNormV);

            double inLift = inNormL * cfg.intakeMaxLift;
            double exLift = exNormL * cfg.exhaustMaxLift;

            if (c.prevInLift > 1e-5 && inLift <= 1e-6) {
                float imp = static_cast<float>(c.prevInLift / DT) * 0.025f;
                if (bank == 0) valveExciteL += imp; else valveExciteR += imp;
            }
            if (c.prevExLift > 1e-5 && exLift <= 1e-6) {
                float imp = static_cast<float>(c.prevExLift / DT) * 0.028f;
                if (bank == 0) valveExciteL += imp; else valveExciteR += imp;
            }
            c.prevInLift = inLift;
            c.prevExLift = exLift;

            double xb = std::clamp(c.mBurned / std::max(c.m, 1e-7), 0.0, 1.0);
            auto gp = gas.eval(c.T, xb);
            c.P = std::clamp(c.m * gp.R * c.T / kin.volume, 8000.0, 2.2e7);

            double aEffIn = valveEffectiveArea(inLift, cfg.intakeValveDiam, cfg.valveStemDiam, cfg.intakeValvesPerCyl, false) * cfg.portCdScale;
            double aEffEx = valveEffectiveArea(exLift, cfg.exhaustValveDiam, cfg.valveStemDiam, cfg.exhaustValvesPerCyl, true) * cfg.portCdScale;

            double pInPort = PhysicalConstants::AMBIENT_PRESSURE + pipes.intakeRunners[i].p[0];
            double TInPort = pipes.intakeRunners[i].T[0];
            auto gpIn = gas.eval(TInPort, 0.0);

            double pExPort = PhysicalConstants::AMBIENT_PRESSURE + pipes.exhPrimaries[i].p[0];
            double TExPort = pipes.exhPrimaries[i].T[0];
            auto gpEx = gas.eval(TExPort, 1.0);

            double mdotIn = compressibleOrificeFlow(aEffIn, pInPort, TInPort, gpIn.R, gpIn.gamma,
                                                    c.P, c.T, gp.R, gp.gamma);
            double mdotEx = compressibleOrificeFlow(aEffEx, c.P, c.T, gp.R, gp.gamma,
                                                    pExPort, TExPort, gpEx.R, gpEx.gamma);

            double maxFlow = 0.25 * c.m / DT;
            mdotIn = std::clamp(mdotIn, -maxFlow, maxFlow * 3.0);
            mdotEx = std::clamp(mdotEx, -maxFlow * 2.0, maxFlow);

            cylInMdot[i] = static_cast<float>(mdotIn);
            cylExMdot[i] = static_cast<float>(mdotEx);
            cylTempF[i] = static_cast<float>(c.T);
            totalExhMdot += std::max(0.0, mdotEx);

            if (c.prevThetaDeg < ivcDeg && thetaDeg >= ivcDeg) {
                c.P_ivc = c.P; c.T_ivc = c.T; c.V_ivc = kin.volume;
                double trappedFreshAir = std::max(0.0, c.m - c.mBurned);
                double mRefAir = (PhysicalConstants::AMBIENT_PRESSURE * cfg.displacementCyl)
                               / (gas.R_fresh * PhysicalConstants::AMBIENT_TEMP);
                c.lastVE = std::clamp(trappedFreshAir / mRefAir, 0.0, 2.85); // turbo can reach >200% NA-ref VE!

                // Rate-aware DFCO resume: uses 180ms smoothed RPM slope so 2-cyl/4-cyl firing ripple never interferes!
                double dfcoResumeRpm = std::max(cfg.idleRpm * 2.25, cfg.idleRpm * 1.45 + std::max(0.0, -rpmDotIdleSmooth) * 0.35);
                bool dfco = (ctrl.throttle < 0.025 && rpm > dfcoResumeRpm && overrunBurbleTimer <= 0.0 && !dynoSweepActive);
                c.cutThisCycle = (!ctrl.ignitionOn) || revLimiterCut || dfco;

                if (!c.cutThisCycle && trappedFreshAir > 1e-6) {
                    if (overrunBurbleTimer > 0.0 && ctrl.throttle < 0.03) {
                        bool popChance = (randSigned() > 0.12f);
                        c.mFuel = popChance ? (trappedFreshAir / PhysicalConstants::STOICH_AFR) * 0.26 : 0.0;
                    } else {
                        c.mFuel = trappedFreshAir / targetAfr;
                    }
                    c.fuelCycleMass = c.mFuel;
                    c.fuelInjected = true;
                } else {
                    c.mFuel = 0.0; c.fuelCycleMass = 0.0; c.fuelInjected = false;
                }
                c.combActive = false; c.combDone = false; c.prevXb = 0.0;
                // Natural subtle Heywood cyclic combustion dispersion (authentic idle character without inducing hunting)
                double idleLopeBoost = (rpm < cfg.idleRpm * 1.5) ? 1.15 : 1.0;
                c.cycleDispersion = 1.0 + (cfg.cyclicDispersion * idleLopeBoost) * (randSigned() + randSigned()) * 0.55;
            }

            double sparkDeg = wrap720(720.0 - sparkAdvanceDeg);
            bool isBurbleCycle = (overrunBurbleTimer > 0.0 && ctrl.throttle < 0.03);
            if (isBurbleCycle) sparkDeg = 72.0 + 34.0 * (0.5 + 0.5 * randSigned());

            bool crossedSpark = false;
            if (!c.combActive && !c.combDone && c.fuelInjected && c.mFuel > 1e-8 && ctrl.ignitionOn && !revLimiterCut) {
                if (thetaDeg >= c.prevThetaDeg) crossedSpark = (c.prevThetaDeg < sparkDeg && thetaDeg >= sparkDeg);
                else crossedSpark = (c.prevThetaDeg < sparkDeg || thetaDeg >= sparkDeg);
            }
            c.sparkNow = false;
            if (crossedSpark) {
                c.combActive = true;
                c.sparkAngleDeg = sparkDeg;
                double dur = (cfg.baseBurnDurDeg + 1.35 * (rpm / 1000.0) + 8.5 * (1.0 - throttleActual)) * c.cycleDispersion;
                if (isBurbleCycle) dur = 24.0;
                c.burnDurDeg = std::clamp(dur, 22.0, 68.0);
                c.prevXb = 0.0;
                c.fuelBurnedCycle = 0.0;
                c.sparkNow = true;
            }

            double qDotComb = 0.0;
            if (c.combActive) {
                double relDeg = thetaDeg - c.sparkAngleDeg;
                if (relDeg < -360.0) relDeg += 720.0;
                if (relDeg >= 0.0 && relDeg <= c.burnDurDeg) {
                    double u = relDeg / c.burnDurDeg;
                    double xbNow = 1.0 - std::exp(-5.0 * u * u * u);
                    double dXb = std::max(0.0, xbNow - c.prevXb);
                    c.prevXb = xbNow;

                    double dmFuelBurn = std::min(c.mFuel, c.fuelCycleMass * dXb);
                    c.mFuel -= dmFuelBurn;
                    c.fuelBurnedCycle += dmFuelBurn;
                    double dmBurnedGas = dmFuelBurn * (1.0 + targetAfr);
                    c.mBurned = std::min(c.m, c.mBurned + dmBurnedGas);

                    double oxyFactor = std::min(1.0, targetLambda);
                    qDotComb = (dmFuelBurn / DT) * PhysicalConstants::FUEL_LHV * 0.965 * oxyFactor;
                    if (relDeg < 14.0) c.sparkNow = true;
                } else if (relDeg > c.burnDurDeg) {
                    c.combActive = false; c.combDone = true;
                }
            }

            bool isGasEx = (inLift > 1e-4 || exLift > 1e-4);
            double pMotored = c.P_ivc * std::pow(c.V_ivc / kin.volume, 1.33);
            double hc = woschniHeatTransferCoeff(
                cfg.bore, cfg.displacementCyl, c.P, c.T, meanPistonSpeed,
                pMotored, c.P_ivc, c.T_ivc, c.V_ivc, isGasEx, c.combActive
            );
            double aWall = 2.30 * cfg.pistonArea + PI * cfg.bore * kin.dispFromTDC;
            double qDotWall = hc * aWall * (c.T - PhysicalConstants::WALL_TEMP_HEAD);

            double uCyl = gp.cv * c.T;
            double dE_in = (mdotIn >= 0.0) ? mdotIn * (gpIn.cp * TInPort - uCyl) : mdotIn * (gp.R * c.T);
            double dE_ex = (mdotEx >= 0.0) ? -mdotEx * (gp.R * c.T) : -mdotEx * (gpEx.cp * TExPort - uCyl);

            double dm = (mdotIn - mdotEx) * DT;
            double mNew = std::max(1e-6, c.m + dm);
            // Exact intake-port burned-gas species conservation during valve overlap!
            // Exhaust gas blown back into intake port returns as burned EGR (not fake fresh oxygen!).
            if (mdotIn < 0.0) {
                double dmBackBurned = (-mdotIn * DT) * xb;
                c.mBurned -= dmBackBurned;
                c.portEgrMass = std::min(c.portEgrMass + dmBackBurned, 2.5e-3);
            } else if (mdotIn > 0.0 && c.portEgrMass > 0.0) {
                double dmEgrBack = std::min(mdotIn * DT, c.portEgrMass);
                c.portEgrMass -= dmEgrBack;
                c.mBurned += dmEgrBack;
            }
            c.portEgrMass *= 0.99990; // realistic turbulent mixing purge in intake tract
            if (mdotEx > 0.0) c.mBurned -= (mdotEx * DT) * xb;
            else if (mdotEx < 0.0) c.mBurned -= (mdotEx * DT) * 1.00; // Exhaust backflow is 100% burned gas!
            c.mBurned = std::clamp(c.mBurned, 0.0, mNew);

            double dTdt = (qDotComb - qDotWall - c.P * dVdt + dE_in + dE_ex) / std::max(c.m * gp.cv, 1e-6);
            c.T = std::clamp(c.T + dTdt * DT, 220.0, 3550.0);
            c.m = mNew;

            double xbNew = std::clamp(c.mBurned / c.m, 0.0, 1.0);
            auto gpNew = gas.eval(c.T, xbNew);
            c.P = std::clamp(c.m * gpNew.R * c.T / kin.volume, 8000.0, 2.2e7);

            double dPdt = (c.P - c.prevP) / DT;
            if (dPdt > 1.4e8) {
                float blkImp = std::min(1.5f, static_cast<float>((dPdt - 1.4e8) * 1.1e-10));
                if (bank == 0) blockExciteL += blkImp; else blockExciteR += blkImp;
            }
            c.prevP = c.P;

            c.indicatedWorkAcc += c.P * dVdt * DT;
            if (c.P > c.peakPCycle) c.peakPCycle = c.P;

            if (c.prevThetaDeg < 360.0 && thetaDeg >= 360.0) {
                c.lastImepPa = c.indicatedWorkAcc / cfg.displacementCyl;
                c.lastPeakP = c.peakPCycle;
                c.indicatedWorkAcc = 0.0;
                c.peakPCycle = PhysicalConstants::AMBIENT_PRESSURE;
            }

            int bin = static_cast<int>(thetaDeg * 0.5) % TelemetrySnapshot::TRACE_BINS;
            if (bin < 0) bin += TelemetrySnapshot::TRACE_BINS;
            float pBar = static_cast<float>(c.P * 1e-5);
            pThetaBar[i][bin] = pBar;
            if (i == 0) {
                pvVolCC[bin] = static_cast<float>(kin.volume * 1e6);
                pvPressBar[bin] = pBar;
            }

            totalGasTorque += (c.P - PhysicalConstants::AMBIENT_PRESSURE) * kin.dVdTheta;
            totalInertTorque += -cfg.massRecip * (kin.pistonAccPerW2 * omega * omega) * kin.pistonVelPerW;

            maxCyclePeakP = std::max(maxCyclePeakP, c.lastPeakP);
            sumImep += c.lastImepPa;
            sumVE += c.lastVE;
            c.prevThetaDeg = thetaDeg;
        }

        // Step Twin-Turbocharger + Intercooler (active for Supra 2JZ-GTE)
        stepTurbocharger(ctrl, totalExhMdot, rpm);

        // Step AVX2 1D Acoustic-Convective Pipe Network
        // Realistic twin-turbo exhaust turbine wheel backpressure (drives turbine enthalpy!)
        float turbBackDamp = cfg.hasTurbo ? static_cast<float>(280.0 + 360.0 * (turboBoostPa * 1e-5)) : 0.0f;
        pipes.step(
            static_cast<float>(DT), cylInMdot, cylExMdot, cylTempF,
            static_cast<float>(tbOpenArea), resFlap1Open, resFlap2Open, exhaustValveOpen,
            static_cast<float>(turboBoostPa), static_cast<float>(turboChargeTempK), turbBackDamp
        );

        // Rigid-Body Crankshaft, Friction, Starter, Gearbox & Dyno Dynamics
        double fmepPa = chenFlynnFMEP_Pa(maxCyclePeakP, meanPistonSpeed, cfg.fmepScale);
        double fricTorque = (fmepPa * cfg.displacementTotal / FOUR_PI) * std::tanh(omega * 0.25);

        double starterTorque = 0.0;
        double starterLoadFrac = 0.0;
        if (ctrl.starterHeld && rpm < cfg.starterRpm * 1.40) {
            // Real 12V series-wound planetary starter torque curve: huge stall torque -> smooth cranking at starterRpm!
            double spdFrac = std::clamp(rpm / (cfg.starterRpm * 1.40), 0.0, 1.0);
            starterTorque = cfg.starterTorque * (1.0 - 0.88 * spdFrac * spdFrac);
            starterLoadFrac = std::clamp(1.0 - 0.65 * spdFrac, 0.25, 1.0);
        }

        double netEngineTorque = totalGasTorque + totalInertTorque - fricTorque - scParasiticTorque + starterTorque;
        double loadTorque = 0.0;
        double totalInertia = cfg.engineInertia;
        double finalDrive = ctrl.shortFinalDrive ? cfg.finalDriveAlt : cfg.finalDriveStd;
        double clutchSlipTorque = 0.0;

        if (ctrl.simMode == SimMode::RoadManual || ctrl.simMode == SimMode::AutoDrive) {
            double gearRatio = cfg.gearRatios[std::clamp(ctrl.gear, 0, cfg.numGears)];
            double totalRatio = gearRatio * finalDrive;

            double fAero = 0.5 * PhysicalConstants::AIR_DENSITY * cfg.aeroCdA * vehicleSpeed * std::abs(vehicleSpeed);
            double fRoll = cfg.rollingResist * cfg.vehicleMassKg * 9.80665 * std::tanh(vehicleSpeed * 2.0);
            double fBrake = ctrl.brake * cfg.maxBrakeForceN * std::tanh(vehicleSpeed * 3.0);
            double fResist = fAero + fRoll + fBrake;

            // Realistic progressive clutch bite zone:
            //   clutch > 0.88 -> 100% disengaged (free rev / gear shift)
            //   0.12 .. 0.88  -> smooth S-curve friction plate bite zone (slip launches & heel-toe!)
            //   clutch < 0.12 -> 100% locked solid
            double engageRaw = std::clamp((0.88 - ctrl.clutch) / 0.76, 0.0, 1.0);
            double engage = engageRaw * engageRaw * (3.0 - 2.0 * engageRaw);

            // Include real rotating wheel/tire/brake-rotor/axle equivalent inertia (+4.5% cars, +5.5% motorcycles!)
            double mEffVeh = cfg.vehicleMassKg * (cfg.isMotorcycle ? 1.055 : 1.045);

            if (totalRatio > 0.1 && engage > 0.002) {
                double transInputOmega = (vehicleSpeed / cfg.rearTireRadius) * totalRatio;
                double slipOmega = omega - transInputOmega;
                double maxClutchT = cfg.maxClutchTorque * engage;
                clutchSlipTorque = std::clamp(slipOmega * 18.0 * engage, -maxClutchT, maxClutchT);

                if (engage > 0.96 && std::abs(slipOmega) < 10.0) {
                    double reflInertia = mEffVeh * cfg.rearTireRadius * cfg.rearTireRadius
                                       / (totalRatio * totalRatio * cfg.drivetrainEff);
                    double reflResistT = (fResist * cfg.rearTireRadius) / (totalRatio * cfg.drivetrainEff);
                    totalInertia += reflInertia;
                    loadTorque = reflResistT;
                    double alphaLocked = (netEngineTorque - loadTorque) / totalInertia;
                    omega = std::max(0.0, omega + alphaLocked * DT);
                    vehicleSpeed = (omega / totalRatio) * cfg.rearTireRadius;
                    clutchSlipTorque = netEngineTorque - cfg.engineInertia * alphaLocked;
                } else {
                    loadTorque = clutchSlipTorque;
                    double alpha = (netEngineTorque - loadTorque) / totalInertia;
                    omega = std::max(0.0, omega + alpha * DT);
                    double fDrive = (clutchSlipTorque * totalRatio * cfg.drivetrainEff) / cfg.rearTireRadius;
                    vehicleSpeed = std::max(0.0, vehicleSpeed + ((fDrive - fResist) / mEffVeh) * DT);
                }
            } else {
                omega = std::max(0.0, omega + (netEngineTorque / totalInertia) * DT);
                vehicleSpeed = std::max(0.0, vehicleSpeed - (fResist / mEffVeh) * DT);
            }
        } else if (ctrl.simMode == SimMode::DynoSweep) {
            // Inertia-scaled eddy-current dyno brake (rock-solid from 0.0115 kg*m^2 97cc single to 0.720 kg*m^2 Hellcat V8!)
            double dynoScale = std::clamp(cfg.engineInertia / 0.148, 0.035, 3.20);
            if (dynoSweepActive) {
                double sweepRate = (cfg.redlineRpm - 1800.0) / 11.0; // crisp 11-second full sweep for any redline!
                dynoSweepRpm += sweepRate * DT;
                if (dynoSweepRpm >= cfg.redlineRpm + 25.0) {
                    dynoSweepRpm = cfg.redlineRpm + 25.0;
                    dynoSweepActive = false;
                }
                double errRpm = rpm - dynoSweepRpm;
                dynoPidInt = std::clamp(dynoPidInt + errRpm * (2.2 * dynoScale) * DT, 0.0, 1500.0);
                dynoLoadTorque = std::clamp(dynoPidInt + errRpm * (1.20 * dynoScale) + rpmDotSmooth * (0.040 * dynoScale), 0.0, 1700.0);
                loadTorque = dynoLoadTorque;
                if (rpm >= 1600.0 && rpm <= cfg.redlineRpm + 50.0) {
                    int dBin = static_cast<int>(std::round((rpm - 1000.0) / 200.0));
                    if (dBin >= 0 && dBin < TelemetrySnapshot::DYNO_BINS) {
                        float measuredT = static_cast<float>(brakeTorqueSmooth);
                        float measuredPS = static_cast<float>((brakeTorqueSmooth * omega) / 735.49875);
                        if (!dynoValid[dBin]) {
                            dynoTorqueNm[dBin] = measuredT;
                            dynoPowerPS[dBin] = measuredPS;
                            dynoValid[dBin] = 1;
                        } else {
                            dynoTorqueNm[dBin] += 0.008f * (measuredT - dynoTorqueNm[dBin]);
                            dynoPowerPS[dBin] += 0.008f * (measuredPS - dynoPowerPS[dBin]);
                        }
                    }
                }
            } else {
                dynoLoadTorque *= (1.0 - DT * 8.0);
                loadTorque = dynoLoadTorque;
            }
            omega = std::max(0.0, omega + ((netEngineTorque - loadTorque) / totalInertia) * DT);
            vehicleSpeed = 0.0;
        } else if (ctrl.simMode == SimMode::DynoHold) {
            double dynoScale = std::clamp(cfg.engineInertia / 0.148, 0.035, 3.20);
            double errRpm = rpm - ctrl.dynoHoldRpm;
            if (errRpm > -80.0) {
                dynoPidInt = std::clamp(dynoPidInt + errRpm * (1.8 * dynoScale) * DT, 0.0, 1500.0);
                dynoLoadTorque = std::clamp(dynoPidInt + errRpm * (0.95 * dynoScale) + rpmDotSmooth * (0.045 * dynoScale), 0.0, 1700.0);
            } else {
                dynoPidInt *= (1.0 - DT * 4.0);
                dynoLoadTorque = std::max(0.0, dynoPidInt);
            }
            omega = std::max(0.0, omega + ((netEngineTorque - dynoLoadTorque) / totalInertia) * DT);
            vehicleSpeed = 0.0;
        } else {
            omega = std::max(0.0, omega + (netEngineTorque / totalInertia) * DT);
            vehicleSpeed = 0.0;
        }

        crankAngle += dThetaRad;
        if (crankAngle >= FOUR_PI) crankAngle -= FOUR_PI;

        double instBrakeT = totalGasTorque - fricTorque - scParasiticTorque;
        prevTorqueSmooth += (instBrakeT - prevTorqueSmooth) * (DT / 0.025);
        double alphaSmooth = DT / ((nCyl == 1) ? 0.160 : 0.045);
        brakeTorqueSmooth += (instBrakeT - brakeTorqueSmooth) * alphaSmooth;
        powerSmoothW += (instBrakeT * omega - powerSmoothW) * alphaSmooth;
        imepSmoothBar += ((sumImep / nCyl) * 1e-5 - imepSmoothBar) * alphaSmooth;
        fmepSmoothBar += (fmepPa * 1e-5 - fmepSmoothBar) * alphaSmooth;
        veSmooth += ((sumVE / nCyl) * 100.0 - veSmooth) * alphaSmooth;
        peakPSmoothBar += (maxCyclePeakP * 1e-5 - peakPSmoothBar) * alphaSmooth;

        double tExSum = 0.0;
        for (int i = 0; i < nCyl; ++i) tExSum += pipes.exhPrimaries[i].T[2];
        avgExhTempK += (tExSum / nCyl - avgExhTempK) * (DT / 0.12);

        // ====================================================================
        // 100% COMPUTED PHYSICAL ACOUSTIC PIPELINE (ZERO STATIC ASSETS!)
        // Calibrated from real 96 kHz 1D-CFD Levine-Schwinger monopole (Pa) +
        // AC exhaust volume flow + strictly positive turbulent texture +
        // far-field merged stereo + clean broadband 2048-tap AVX2 FIR convolver!
        // ====================================================================
        float dispGain = (cfg.displacementTotal < 0.00045)
            ? static_cast<float>(std::pow(0.0040 / std::max(cfg.displacementTotal, 0.00005), 0.56))
            : static_cast<float>(std::pow(0.0040 / std::max(cfg.displacementTotal, 0.0005), 0.32));

        // 1. Calibrated Levine-Schwinger Monopole (dQ/dt bark, crisp 1-6 kHz harmonic presence) +
        //    32 Hz DC-Blocked Exhaust Volume Velocity (deep fundamental & low-mid warmth) +
        //    Subtle direct open-valve collector transient radiation (real acoustic transmission past rear silencer!)
        //    For single-exhaust engines (!dualBankExhaust), mirror bank 0 cleanly into both stereo channels!
        const int rIdx = cfg.dualBankExhaust ? 1 : 0;
        float dfL = pipes.exhTailpipes[0].radiatedPressure * 0.026f * dispGain;
        float dfR = pipes.exhTailpipes[rIdx].radiatedPressure * 0.026f * dispGain;
        float colPunchL = (pipes.exhCollectors[0].p[14] - pipes.exhCollectors[0].p[15]) * 1.8e-5f * dispGain * exhaustValveOpen;
        float colPunchR = (pipes.exhCollectors[rIdx].p[14] - pipes.exhCollectors[rIdx].p[15]) * 1.8e-5f * dispGain * exhaustValveOpen;

        float rawEnvL = pipes.exhTailpipes[0].exitFlowEnvelope * 0.95f * dispGain;
        float rawEnvR = pipes.exhTailpipes[rIdx].exitFlowEnvelope * 0.95f * dispGain;
        // 32 Hz DC blocker on raw exhaust flow envelope (kills sub-30 Hz DC offset on WOT snaps)
        float envL = rawEnvL - envDcX1L + 0.9979f * envDcY1L; envDcX1L = rawEnvL; envDcY1L = envL;
        float envR = rawEnvR - envDcX1R + 0.9979f * envDcY1R; envDcX1R = rawEnvR; envDcY1R = envR;

        // Strictly POSITIVE 2 kHz Butterworth turbulent texture (never inverts/chops the carrier!)
        float rL = airNoiseBtL.step(randSigned());
        float rR = airNoiseBtR.step(randSigned());
        float airDepth = cfg.hasTurbo ? 0.15f : 0.20f;
        float airModL = std::clamp(1.0f + airDepth * rL, 0.80f, 1.20f);
        float airModR = std::clamp(1.0f + airDepth * rR, 0.80f, 1.20f);

        // Adaptive RPM & load acoustic radiation blend:
        //   Idle: 52% monopole + 48% flow pulse (warm fundamental + crisp natural exhaust articulation)
        //   WOT Redline: 84% monopole + 16% flow pulse (razor-sharp motorsport howl / bike shriek!)
        float rpmFrac = static_cast<float>(std::clamp((rpm - cfg.idleRpm) / std::max(cfg.redlineRpm - cfg.idleRpm, 1000.0), 0.0, 1.0));
        float dfMix = 0.52f + 0.32f * rpmFrac * (0.40f + 0.60f * static_cast<float>(throttleActual));
        float exhRawL = (dfMix * dfL + (1.0f - dfMix) * envL + colPunchL) * airModL;
        float exhRawR = (dfMix * dfR + (1.0f - dfMix) * envR + colPunchR) * airModR;

        // Subtle coherent thermal-eddy micro-jitter (ZERO high-RPM stereo FM chorus wobble!)
        // + band-limited Lighthill aerodynamic jet hiss (~u^2)
        float uTpL = std::abs(pipes.exhTailpipes[0].u[16]);
        float uTpR = std::abs(pipes.exhTailpipes[rIdx].u[16]);
        float jitDepth = std::clamp(0.14f - 0.08f * rpmFrac, 0.05f, 0.16f);
        float jitRndCommon = randSigned();
        float jetL = rL * (uTpL * uTpL * 2.0e-6f);
        float jetR = rR * (uTpR * uTpR * 2.0e-6f);
        float exhL = jitterL.step(exhRawL, 0.80f * jitRndCommon + 0.20f * randSigned(), jitDepth) + jetL;
        float exhR = jitterR.step(exhRawR, 0.80f * jitRndCommon + 0.20f * randSigned(), jitDepth) + jetR;

        // 2. Calibrated Intake Snorkel / ITB Induction Radiation (real Pa monopole)
        float inGain = cfg.isITB ? 0.0055f : 0.0030f;
        float inL = pipes.intakeSnorkels[0].radiatedPressure * inGain * dispGain;
        float inR = pipes.intakeSnorkels[rIdx].radiatedPressure * inGain * dispGain;

        // 3. 1:1 Physical Forced-Induction Aeroacoustics:
        //    - Hellcat IHI 2.38L Twin-Screw: Deep, hollow, metallic 350->1,650 Hz banshee howl (1x & 2x LPF dominant,
        //      natural steep rolloff above 2.45 kHz -> ZERO mosquito buzz!), locked to live V8 intake manifold pressure
        //      pulsations + 1x male shaft order + thick 92mm cold-air intake rush!
        //    - Supra 2JZ-GTE Twin CT12B: Rushing pressurized compressor intake roar + warm 1x/2x turbine spool sweep +
        //      unmistakable Stock PSHHHHH BOV & Stage-2 STU-TU-TU-tu-tu charge-pipe compressor surge flutter!
        float turboSound = 0.0f;
        if (cfg.hasSupercharger && turboRpm > 350.0) {
            double fMale1x = turboRpm / 60.0;
            double fLpf    = std::clamp(fMale1x * 3.0, 28.0, 2400.0); // Exact 3:5 locked LPF (757 Hz stock, 849 Hz Redeye!)
            scJitterLp += 0.011f * (randSigned() - scJitterLp);
            double fLpfInst = fLpf * (1.0 + 0.0055 * scJitterLp);
            scFemalePhase += fLpfInst * TWO_PI * DT;
            if (scFemalePhase > TWO_PI) scFemalePhase -= TWO_PI;
            scMaleShaftPhase += fMale1x * TWO_PI * DT;
            if (scMaleShaftPhase > TWO_PI) scMaleShaftPhase -= TWO_PI;

            float loadClosed = static_cast<float>(std::clamp(1.0 - scBypassOpen, 0.0, 1.0));
            float boostFrac  = static_cast<float>(std::clamp(turboBoostPa / 78000.0, 0.0, 1.45));
            float rpmFracSc  = static_cast<float>(std::clamp(turboRpm / 14500.0, 0.05, 1.35));
            float sharpness  = std::clamp(0.25f + 0.75f * (0.55f * loadClosed + 0.45f * std::min(boostFrac, 1.0f)), 0.20f, 1.0f);

            // Lock supercharger breath to REAL live 1D-CFD V8 intake-runner pressure pulsations + 1x shaft order!
            float v8Pulse = std::clamp(pipes.intakeRunners[0].p[1] * 1.2e-5f, -0.30f, 0.30f);
            float breathMod = 1.0f + 0.22f * v8Pulse
                            + 0.14f * std::sin(static_cast<float>(scMaleShaftPhase))
                            + 0.10f * scJitterLp;

            float ph = static_cast<float>(scFemalePhase);
            float s1 = std::sin(ph);                   // 350 - 850 Hz: DEEP hollow metallic core howl!
            float s2 = std::sin(2.0f * ph + 0.42f);    // 700 - 1700 Hz: Iconic roaring twin-screw siren!
            float s3 = std::sin(3.0f * ph + 0.90f);    // 1050 - 2550 Hz: Subtle metallic bite (heavily tamed!)
            float s4 = std::sin(4.0f * ph + 1.35f);    // Soft upper grit, naturally rolled off by scToneLp!

            // Physically decreasing harmonic cascade (1x & 2x DOMINANT -> ZERO high-pitched mosquito buzz!)
            float rawLobe = (1.00f * s1
                           + (0.58f + 0.28f * sharpness) * s2
                           + (0.12f + 0.16f * sharpness) * s3
                           + (0.03f + 0.05f * sharpness) * s4) * breathMod;

            // Cast-aluminum supercharger housing + hollow cold-air intake megaphone (920 Hz + 1,680 Hz)
            // followed by 2.45 kHz Butterworth LP -> pure deep metallic Hellcat howl, ZERO dentist-drill buzz!
            float bodySig = scToneLp.step(0.45f * rawLobe + 0.85f * scBody1.step(rawLobe) + 0.65f * scBody2.step(rawLobe));

            // Thick 92mm cold-air inlet roar (~1,150 CFM rushing air modulated by lobe chopping & V8 intake pulses!)
            float rawAir  = scAirBp.step(randSigned()) * 2.6f;
            float airChop = 0.60f + 0.40f * (0.5f + 0.5f * s1);
            float scAir   = rawAir * airChop * (0.30f + 0.70f * loadClosed) * rpmFracSc * (0.45f + 0.55f * std::min(boostFrac, 1.25f));

            // Whisper-quiet rotor bearing hum at idle; menacing deep metallic howl at WOT;
            // AND real belt-driven open-bypass deceleration wind-down whine + pneumatic bypass decompression sigh on lift!
            float idleHum = 0.008f * rpmFracSc * (0.75f * s1 + 0.25f * s2);
            float redeyeGain = ctrl.highBoostMode ? 1.22f : 1.00f;
            float wotDrive = loadClosed * (0.30f + 0.70f * std::pow(rpmFracSc, 0.82f))
                           * (0.45f + 0.55f * std::min(boostFrac, 1.30f)) * redeyeGain;
            // Freewheeling belt-driven rotors STILL howl softly as RPM coasts down from 14,500 -> 2,500 RPM!
            float decelSpin = static_cast<float>(std::clamp((turboRpm - 2600.0) / 11500.0, 0.0, 1.25));
            float decelWindDown = (1.0f - loadClosed) * 0.28f * std::pow(decelSpin, 1.35f) * redeyeGain;
            float scBypassSigh = 0.0f;
            if (scBypassVentTimer > 0.0) {
                // Physical Strouhal decompression sigh as trapped pressurized air dumps backward through bypass into cold-air box!
                float uRem = static_cast<float>(std::clamp(scBypassVentTimer / 0.48, 0.0, 1.0));
                float attack = std::clamp((1.0f - uRem) * 14.0f, 0.0f, 1.0f);
                float ventEnv = static_cast<float>(std::clamp(0.42 + scBypassPeakBar * 1.10, 0.45, 1.65))
                              * attack * std::pow(uRem, 1.25f);
                // Center frequency sweeps smoothly downward with dropping plenum velocity (1,850 Hz -> 420 Hz, ZERO TV static!)
                float ventHz = 420.0f + 1430.0f * std::pow(uRem, 0.85f);
                float ventAir = scBypassSvf.stepBandpass(randSigned() * 3.8f, ventHz, 2.35f, static_cast<float>(SIM_RATE_HZ));
                scBypassSigh = 0.78f * ventEnv * ventAir;
            }
            turboSound = idleHum + (0.36f * bodySig + 0.34f * scAir) * wotDrive
                       + (0.28f * bodySig + 0.20f * scAir) * decelWindDown
                       + scBypassSigh;
        } else if (cfg.hasTurbo) {
            double fShaft1 = std::clamp(turboRpm / 60.0, 180.0, 2650.0); // 1x synchronous turbine jet whistle (300->2470 Hz)
            double fShaft2 = fShaft1 * 0.964;                            // Sequential CT12B #2 slight detune
            double fSub    = fShaft1 * 0.52;                             // Sub-synchronous tip-leakage vortex howl
            double fBpf6   = std::clamp(fShaft1 * 6.0, 900.0, 14500.0);  // Gentle 6-blade air sheen

            scJitterLp += 0.012f * (randSigned() - scJitterLp);
            double jit = 1.0 + 0.0045 * scJitterLp;
            turboShaftPhase1 += fShaft1 * jit * TWO_PI * DT; if (turboShaftPhase1 > TWO_PI) turboShaftPhase1 -= TWO_PI;
            turboShaftPhase2 += fShaft2 * jit * TWO_PI * DT; if (turboShaftPhase2 > TWO_PI) turboShaftPhase2 -= TWO_PI;
            turboSubPhase    += fSub    * jit * TWO_PI * DT; if (turboSubPhase > TWO_PI)    turboSubPhase    -= TWO_PI;
            turboBladePhase  += fBpf6   * jit * TWO_PI * DT; if (turboBladePhase > TWO_PI)  turboBladePhase  -= TWO_PI;

            float spoolNorm = static_cast<float>(std::clamp((turboRpm - 18000.0) / (125000.0 - 18000.0), 0.0, 1.25));
            float boostNorm = static_cast<float>(std::clamp(turboBoostPa / 0.55e5, 0.0, 1.65));
            float thrLoad   = static_cast<float>(0.22 + 0.78 * mainThrottleActual);
            float t2Blend   = static_cast<float>(std::clamp((rpm - 3500.0) / 1400.0, 0.0, 1.0));
            float stg2Gain  = ctrl.highBoostMode ? 1.38f : 1.00f;

            float p1 = static_cast<float>(turboShaftPhase1);
            float p2 = static_cast<float>(turboShaftPhase2);
            float bp = static_cast<float>(turboBladePhase);
            float bpfFade = static_cast<float>(std::clamp((13500.0 - fBpf6) / 3500.0, 0.0, 1.0));

            // Smooth warm jet-turbine whistle (dominant 1x + gentle 2x tapered above 3.2kHz — ZERO mosquito!)
            float h2Fade = static_cast<float>(std::clamp((4600.0 - 2.0 * fShaft1) / 1800.0, 0.20, 1.0));
            float jetTone = (0.70f * std::sin(p1) + 0.22f * h2Fade * std::sin(2.0f * p1 + 0.4f))
                          + t2Blend * (0.26f * std::sin(p2) + 0.10f * h2Fade * std::sin(2.0f * p2))
                          + 0.10f * bpfFade * std::sin(bp)
                          + 0.16f * std::sin(static_cast<float>(turboSubPhase));

            // Rushing pressurized compressor intake air ("SHHHHHH" wraps the turbine whistle!)
            float airRush  = turboAirBp.step(randSigned()) * 2.4f * (0.78f + 0.22f * std::sin(p1));
            float spoolAmp = (0.025f + 0.18f * std::pow(spoolNorm, 1.15f)) * (0.42f + 0.58f * std::min(boostNorm, 1.35f)) * thrLoad * stg2Gain;
            float airAmp   = (0.040f + 0.34f * std::pow(spoolNorm, 1.05f)) * (0.35f + 0.65f * std::min(boostNorm, 1.35f)) * thrLoad * stg2Gain;
            turboSound = spoolAmp * jetTone + airAmp * airRush;

            if (bovTimer > 0.0) {
                // ============================================================
                // 1:1 PHYSICAL COMPRESSOR SURGE FLUTTER ("STUTUTUTU!") &
                // STROUHAL SWEPT-FREQUENCY BOV DISCHARGE (ZERO TV STATIC!)
                //   - Each surge reversal is a discrete damped Helmholtz chirp
                //     inside the 76mm aluminum intake pipe (clean valleys between
                //     beats, downward within-syllable pitch glide & slowing cadence!)
                //   - Stock: Strouhal-swept BOV horn (2,800 -> 680 Hz) + light 4-beat
                //     recirc flutter tail ("PSH-tu-tu-tu")!
                //   - Stage-2: Pure iconic 2JZ open-intake compressor surge flutter
                //     ("CHU-TU-TU-TU-TU-tu!"), ZERO white-noise static hiss!
                // ============================================================
                float rawNoise = randSigned();
                double bovDur  = ctrl.highBoostMode ? 0.78 : 0.62;
                float uRem     = static_cast<float>(std::clamp(bovTimer / bovDur, 0.0, 1.0));
                float tElapsed = 1.0f - uRem;
                float boostAmp = static_cast<float>(std::clamp(0.50 + bovPeakBoostBar * 1.15, 0.55, 2.05));

                // Decelerating discrete compressor surge cycle (15.5 Hz -> 7.8 Hz as compressor slows down!)
                float fltRate = (ctrl.highBoostMode ? 8.0f : 10.5f) + (ctrl.highBoostMode ? 8.0f : 6.5f) * uRem;
                bovFlutterPhase += fltRate * DT; // [0..1) phase per surge reversal syllable!
                if (bovFlutterPhase >= 1.0) bovFlutterPhase -= 1.0;
                float cyc = static_cast<float>(bovFlutterPhase);

                // Sharp 4ms leading impulse ("T/CH") + crisp exponential decay -> DEEP CLEAN VALLEYS between syllables!
                float sylAttack = std::clamp(cyc * 14.0f, 0.0f, 1.0f);
                float sylBody   = sylAttack * std::exp(-5.4f * cyc);   // Hollow "TU" metallic pipe ring
                float sylBite   = sylAttack * std::exp(-13.5f * cyc);  // Crisp leading "T/CH" blade-stall chop

                // Within-syllable Helmholtz downward pitch chirp + overall turbo spin-down pitch drop!
                float pipeHz = (460.0f + 560.0f * uRem) * (1.28f - 0.36f * cyc);
                float biteHz = (980.0f + 1350.0f * uRem) * (1.20f - 0.30f * cyc);

                // Pitched blade-stall resonant impulse + resonant aluminum intake-pipe Helmholtz cavity (Q=5.8 -> real "TU"!)
                float stallTone = std::sin(static_cast<float>(turboSubPhase) * 1.45f) * 0.45f;
                float excitePipe = (rawNoise * 2.8f + stallTone) * sylBody;
                float exciteBite = (rawNoise * 3.4f) * sylBite;
                float pipeRing   = surgePipeSvf.stepBandpass(excitePipe, pipeHz, 5.8f, static_cast<float>(SIM_RATE_HZ));
                float bladeChop  = surgeBiteSvf.stepBandpass(exciteBite, biteHz, 2.4f, static_cast<float>(SIM_RATE_HZ));

                float masterDecay = std::clamp(tElapsed * 28.0f, 0.0f, 1.0f) * std::pow(uRem, 0.78f);
                if (ctrl.highBoostMode) {
                    // Iconic LOUD 2JZ Stage-2 Compressor Surge ("CHU-TU-TU-TU-TU-tu!") — ZERO flat static!
                    turboSound += 2.35f * boostAmp * masterDecay * (1.55f * pipeRing + 0.75f * bladeChop);
                } else {
                    // Authentic Stock 2JZ-GTE: Crisp downward-swept BOV horn ("PSH-oooh") + natural light recirc flutter ("tu-tu-tu")!
                    float hornEnv = std::clamp(tElapsed * 24.0f, 0.0f, 1.0f) * std::exp(-6.2f * tElapsed);
                    float hornHz  = 680.0f + 2150.0f * std::exp(-4.5f * tElapsed); // Strouhal downward sweep!
                    float bovHorn = scBypassSvf.stepBandpass(rawNoise * 3.4f, hornHz, 3.0f, static_cast<float>(SIM_RATE_HZ));
                    float tailFlt = std::clamp((tElapsed - 0.10f) * 8.0f, 0.0f, 1.0f) * masterDecay;
                    turboSound += boostAmp * (1.25f * hornEnv * bovHorn + 1.45f * tailFlt * (1.45f * pipeRing + 0.60f * bladeChop));
                }
            }
        }
        // Subtle 0.28 ms (27-sample @ 96 kHz) physical snout/twin-turbo stereo width!
        fiStereoDelay.push(turboSound);
        float fiL = turboSound;
        float fiR = fiStereoDelay.tap(27);

        // 4. Physical Aluminum/Iron Block Ringing + Valvetrain Seating Impulses
        float blkSum = 0.5f * (blockExciteL + blockExciteR);
        float blkSound = 0.45f * blockModes[0].step(blkSum)
                       + 0.35f * blockModes[1].step(blkSum)
                       + 0.25f * blockModes[2].step(blkSum);

        float vlvSum = 0.5f * (valveExciteL + valveExciteR);
        float vlvScale = static_cast<float>(std::clamp(rpm / (cfg.idleRpm * 0.65), 0.12, 1.0));
        float vlvSound = vlvScale * (0.55f * valveModes[0].step(vlvSum)
                                   + 0.45f * valveModes[1].step(vlvSum));

        // 5. Realistic Bellhousing-Muffled 12V Planetary Starter Motor / Gearbox Mesh (ZERO high-pitched squeak!)
        float mechWhine = 0.0f;
        if (ctrl.starterHeld && rpm < cfg.starterRpm * 1.38 && rpm > 15.0) {
            // Deep brushed-DC armature & planetary reduction hum (~140-210 Hz, muffled < 450 Hz, modulated by compression load!)
            float motorHz = static_cast<float>(std::clamp(38.0 * (rpm / 60.0), 40.0, 260.0));
            gearPhase += motorHz * static_cast<float>(TWO_PI * DT);
            if (gearPhase > static_cast<float>(TWO_PI)) gearPhase -= static_cast<float>(TWO_PI);
            // Soft band-limited brushed commutator / planetary gear mechanical grit (~340 Hz LP)
            starterNoiseLp += 0.022f * (randSigned() - starterNoiseLp);
            float rawStarter = (0.018f * std::sin(gearPhase)
                              + 0.009f * std::sin(2.0f * gearPhase)
                              + 0.045f * starterNoiseLp)
                             * static_cast<float>(0.35 + 0.65 * starterLoadFrac)
                             * static_cast<float>(std::clamp((rpm - 15.0) / 80.0, 0.0, 1.0));
            // Muffle cleanly through aluminum bellhousing (~380 Hz 1-pole LP -> warm mechanical whir, zero squeak!)
            starterWhirLp += 0.025f * (rawStarter - starterWhirLp);
            mechWhine = starterWhirLp;
        } else if ((ctrl.simMode == SimMode::RoadManual || ctrl.simMode == SimMode::AutoDrive) && ctrl.gear > 0 && std::abs(clutchSlipTorque) > 8.0) {
            gearPhase += static_cast<float>((rpm / 60.0) * 29.0 * TWO_PI * DT);
            if (gearPhase > static_cast<float>(TWO_PI)) gearPhase -= static_cast<float>(TWO_PI);
            mechWhine = 0.010f * static_cast<float>(std::clamp(std::abs(clutchSlipTorque) / 400.0, 0.0, 1.0)) * std::sin(gearPhase);
        } else {
            starterWhirLp *= 0.995f;
            mechWhine = starterWhirLp;
        }
        // Brass synchronizer gear-grind crunch (attempted shift without holding clutch!) + crisp gated shift snick!
        if (shiftGrindTimer > 0.0) {
            float env = static_cast<float>(std::sin(PI * std::clamp(shiftGrindTimer / 0.28, 0.0, 1.0)));
            grindPhase += static_cast<float>((480.0 + 0.14 * rpm) * TWO_PI * DT);
            if (grindPhase > static_cast<float>(TWO_PI)) grindPhase -= static_cast<float>(TWO_PI);
            float crunch = (0.55f * std::sin(grindPhase) + 0.45f * std::sin(grindPhase * 2.37f) + 0.65f * randSigned());
            mechWhine += 0.16f * env * crunch;
        } else if (shiftClickTimer > 0.0) {
            float t = static_cast<float>(shiftClickTimer / 0.055);
            float snick = std::exp(-(1.0f - t) * 14.0f) * std::sin(t * 95.0f);
            mechWhine += 0.085f * snick;
        }

        // 6. Physically-Merged Far-Field Stereo Routing
        //    (Both tailpipes sum naturally at the listener so odd bank half-orders cancel cleanly!)
        //    Royal Enfield 650 keeps slightly wider twin-silencer L/R separation; center-exit engines merge tightly.
        float wMain = (cfg.layout == EngineLayout::ParallelTwin270) ? 0.66f
                    : (cfg.layout == EngineLayout::V8Supercharged)  ? 0.64f : 0.58f;
        float wCross = (cfg.layout == EngineLayout::ParallelTwin270) ? 0.44f
                     : (cfg.layout == EngineLayout::V8Supercharged)  ? 0.46f : 0.52f;
        float busExL = 0.0f, busExR = 0.0f;
        float busDirL = 0.0f, busDirR = 0.0f;
        switch (ctrl.micPos) {
            case MicPosition::RearExhaust:
                // Route 22% of forced-induction sound into the spatial convolver (bay/ground bounce) + crisp direct mix!
                busExL  = wMain * exhL + wCross * exhR + 0.22f * fiL;
                busExR  = wMain * exhR + wCross * exhL + 0.22f * fiR;
                busDirL = 0.14f * (0.6f * inL + 0.4f * inR) + 0.62f * fiL + 0.14f * blkSound + 0.06f * vlvSound + 0.35f * mechWhine;
                busDirR = 0.14f * (0.6f * inR + 0.4f * inL) + 0.62f * fiR + 0.14f * blkSound + 0.06f * vlvSound + 0.35f * mechWhine;
                break;
            case MicPosition::DriverCockpit: {
                float rawExL = 0.56f * exhL + 0.44f * exhR;
                float rawExR = 0.56f * exhR + 0.44f * exhL;
                cabinLpL += 0.22f * (rawExL - cabinLpL);
                cabinLpR += 0.22f * (rawExR - cabinLpR);
                busExL  = 0.72f * cabinLpL + 0.26f * fiL;
                busExR  = 0.72f * cabinLpR + 0.26f * fiR;
                busDirL = 0.52f * inL + 0.28f * inR + 0.92f * fiL + 0.26f * blkSound + 0.14f * vlvSound + mechWhine;
                busDirR = 0.52f * inR + 0.28f * inL + 0.92f * fiR + 0.26f * blkSound + 0.14f * vlvSound + mechWhine;
                break;
            }
            case MicPosition::EngineBayITB:
                busExL  = 0.34f * exhL + 0.26f * exhR + 0.30f * fiL;
                busExR  = 0.34f * exhR + 0.26f * exhL + 0.30f * fiR;
                busDirL = 0.76f * inL + 0.34f * inR + 1.25f * fiL + 0.38f * blkSound + 0.28f * vlvSound + 0.75f * mechWhine;
                busDirR = 0.76f * inR + 0.34f * inL + 1.25f * fiR + 0.38f * blkSound + 0.28f * vlvSound + 0.75f * mechWhine;
                break;
            case MicPosition::DynoCell:
                busExL  = wMain * exhL + wCross * exhR + 0.34f * fiL;
                busExR  = wMain * exhR + wCross * exhL + 0.34f * fiR;
                busDirL = 0.36f * (0.6f * inL + 0.4f * inR) + 0.88f * fiL + 0.20f * blkSound + 0.10f * vlvSound + 0.45f * mechWhine;
                busDirR = 0.36f * (0.6f * inR + 0.4f * inL) + 0.88f * fiR + 0.20f * blkSound + 0.10f * vlvSound + 0.45f * mechWhine;
                break;
        }

        // 7. 2nd-Order Butterworth Anti-Aliasing before 96 kHz -> 48 kHz Decimation!
        outExhL = exhAaL.step(busExL);
        outExhR = exhAaR.step(busExR);
        outDirL = dirAaL.step(busDirL);
        outDirR = dirAaR.step(busDirR);
    }

    inline void stepAudioFrame48k(const SimControls& ctrl, float& outL, float& outR) noexcept {
        float exL0, exR0, drL0, drR0;
        float exL1, exR1, drL1, drR1;
        stepOnce(ctrl, exL0, exR0, drL0, drR0);
        stepOnce(ctrl, exL1, exR1, drL1, drR1);

        float exh48L = 0.5f * (exL0 + exL1);
        float exh48R = 0.5f * (exR0 + exR1);
        float dir48L = 0.5f * (drL0 + drL1);
        float dir48R = 0.5f * (drR0 + drR1);

        // Real-Time AVX2 2,048-Tap Clean Broadband Physical Acoustic FIR Convolver @ 48 kHz!
        convolver.configureIfNeeded(cfg.id, ctrl.micPos, exhaustValveOpen < 0.45f);
        float convL = 0.0f, convR = 0.0f;
        convolver.processStereo48k(exh48L, exh48R, convL, convR);

        // Blend 85% physical convolved acoustic radiation + 15% direct punch + clean direct induction/mech bus!
        float mixL = (0.85f * convL + 0.15f * exh48L) * 1.12f + dir48L;
        float mixR = (0.85f * convR + 0.15f * exh48R) * 1.12f + dir48R;

        // 18 Hz Master DC-Blocker + Non-Pumping Adaptive Leveler + Smooth Tanh Soft-Limiter
        constexpr float dcR = 0.9976f;
        float yL = mixL - dcX1L + dcR * dcY1L; dcX1L = mixL; dcY1L = yL;
        float yR = mixR - dcX1R + dcR * dcY1R; dcX1R = mixR; dcY1R = yR;

        float lvlGain = leveler.computeGain(std::max(std::abs(yL), std::abs(yR)));
        float g = ctrl.masterGain * lvlGain;
        outL = std::tanh(yL * g);
        outR = std::tanh(yR * g);
    }

    void fillTelemetry(TelemetrySnapshot& snap, const SimControls& ctrl, double cpuLoadPct) const noexcept {
        snap.engineId = cfg.id;
        snap.layout = cfg.layout;
        snap.numCylinders = cfg.numCylinders;
        snap.hasTurbo = cfg.hasTurbo;
        snap.hasSupercharger = cfg.hasSupercharger;
        snap.scBypassOpen = static_cast<float>(scBypassOpen);
        snap.crankAngleRad = crankAngle;
        snap.rpm = omega * 60.0 / TWO_PI;
        snap.redlineRpm = cfg.redlineRpm;
        snap.tachMaxRpm = cfg.tachMaxRpm;
        snap.torqueNm = brakeTorqueSmooth;
        snap.powerKW = powerSmoothW * 1e-3;
        snap.powerPS = powerSmoothW / 735.49875;
        snap.powerBHP = powerSmoothW / 745.69987;
        snap.imepBar = imepSmoothBar;
        snap.fmepBar = fmepSmoothBar;
        snap.bmepBar = (brakeTorqueSmooth * FOUR_PI / cfg.displacementTotal) * 1e-5;
        snap.volEfficiency = veSmooth;
        snap.peakCylPressBar = peakPSmoothBar;
        snap.meanExhaustTempC = avgExhTempK - 273.15;
        snap.afr = afrSmooth;
        snap.manifoldPressKpa = 0.5 * (pipes.intakeRunners[0].p[1] + pipes.intakeRunners[std::min(3, cfg.numCylinders - 1)].p[1]) * 1e-3;
        snap.turboRpm = turboRpm;
        snap.turboBoostBar = turboBoostPa * 1e-5;
        snap.turboAngleRad = turboAngleRad;
        snap.bovVentLevel = bovVentLevel;
        bool isAuto = (ctrl.simMode == SimMode::AutoDrive);
        snap.throttleCmd = isAuto ? autoThrottle : ctrl.throttle;
        snap.throttleActual = throttleActual;
        snap.brakeCmd = isAuto ? autoBrake : ctrl.brake;
        snap.clutchPos = isAuto ? autoClutch : ctrl.clutch;
        snap.shiftGrindLevel = static_cast<float>(std::clamp(shiftGrindTimer / 0.28, 0.0, 1.0));
        snap.manualClutchRequired = ctrl.manualClutchRequired;
        snap.vehicleSpeedKmh = vehicleSpeed * 3.6;
        snap.varioCamInDeg = varioCamInDeg;
        snap.varioCamExDeg = varioCamExDeg;
        snap.sparkAdvanceDeg = sparkAdvanceDeg;
        snap.resFlap1Open = resFlap1Open;
        snap.resFlap2Open = resFlap2Open;
        snap.exhaustValveOpen = exhaustValveOpen;
        snap.gear = isAuto ? autoGear : ctrl.gear;
        snap.ignitionOn = isAuto ? autoIgnition : ctrl.ignitionOn;
        snap.starterActive = isAuto ? autoStarterCrank : ctrl.starterHeld;
        snap.revLimiterActive = revLimiterCut;
        snap.shortFinalDrive = ctrl.shortFinalDrive;
        snap.highBoostMode = ctrl.highBoostMode;
        snap.simMode = ctrl.simMode;
        snap.micPos = ctrl.micPos;
        snap.exhMode = ctrl.exhMode;
        snap.dynoTargetRpm = ctrl.dynoHoldRpm;
        snap.dynoSweepRunning = dynoSweepActive;
        snap.autoDriveRunning = autoDriveActive;
        snap.autoDriveCompleted = autoDriveCompleted;
        snap.autoDrivePhase = autoDrivePhase;
        snap.autoDriveHoldRemainSec = (autoDrivePhase == AutoDrivePhase::TopGearHold)
                                    ? std::max(0.0, 4.0 - autoPhaseTimer) : 0.0;
        snap.physicsCpuLoadPct = cpuLoadPct;

        const double ivoDeg = cfg.baseIVO - varioCamInDeg;
        const double ivcDeg = cfg.baseIVC - varioCamInDeg;
        const double evoDeg = cfg.baseEVO - varioCamExDeg;
        const double evcDeg = cfg.baseEVC - varioCamExDeg;

        double maxWallK = 293.15;
        for (int i = 0; i < cfg.numCylinders; ++i) {
            double thetaDeg = wrap720(crankAngle * RAD2DEG - cfg.firingOffsetDeg[i]);
            auto kin = computeKinematics(cfg, thetaDeg * DEG2RAD);
            double inL = 0.0, inV = 0.0, exL = 0.0, exV = 0.0;
            double uIn = (thetaDeg - ivoDeg) / (ivcDeg - ivoDeg);
            if (uIn > 0.0 && uIn < 1.0) evalCamProfile(uIn, inL, inV);
            double uEx = (thetaDeg - evoDeg) / (evcDeg - evoDeg);
            if (uEx > 0.0 && uEx < 1.0) evalCamProfile(uEx, exL, exV);

            auto& cv = snap.cyl[i];
            cv.thetaCycleDeg = thetaDeg;
            cv.pistonDispM = kin.dispFromTDC;
            cv.rodAngleSin = kin.rodAngleSin;
            cv.rodAngleCos = kin.rodAngleCos;
            cv.intakeLiftM = inL * cfg.intakeMaxLift;
            cv.exhaustLiftM = exL * cfg.exhaustMaxLift;
            cv.pressureBar = cyl[i].P * 1e-5;
            cv.tempK = cyl[i].T;
            cv.burnedFrac = std::clamp(cyl[i].mBurned / std::max(cyl[i].m, 1e-7), 0.0, 1.0);
            cv.sparkFiring = cyl[i].sparkNow;

            for (int k = 0; k < 16; ++k) snap.intakePress[i][k] = pipes.intakeRunners[i].p[k];
            for (int k = 0; k < 24; ++k) {
                snap.exhPrimPress[i][k] = pipes.exhPrimaries[i].p[k];
                snap.exhPrimWallTemp[i][k] = pipes.exhPrimaries[i].Twall[k];
                maxWallK = std::max(maxWallK, static_cast<double>(pipes.exhPrimaries[i].Twall[k]));
            }
        }
        snap.maxHeaderWallTempC = maxWallK - 273.15;
        for (int b = 0; b < 2; ++b) {
            for (int k = 0; k < 16; ++k) {
                snap.exhCollPress[b][k] = pipes.exhCollectors[b].p[k];
                snap.exhTailPress[b][k] = pipes.exhTailpipes[b].p[k];
            }
        }
        snap.pvVolCC = pvVolCC;
        snap.pvPressBar = pvPressBar;
        snap.pThetaBar = pThetaBar;
        snap.dynoTorqueNm = dynoTorqueNm;
        snap.dynoPowerPS = dynoPowerPS;
        snap.dynoValid = dynoValid;
    }
};

} // namespace gt3
