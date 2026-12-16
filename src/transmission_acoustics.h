#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "engine_spec.h"
#include "acoustic_convolver.h"

namespace gt3 {

// ============================================================================
// 100%-Physics Real-Time Gearbox & Transmission Acoustics Engine (48 kHz)
//   ZERO static audio assets — first-principles kinematics, Petrov wet-clutch
//   oil drag, 2/3-stage shift modal mechanics, <=8.5 kHz complex-phasor mesh
//   synthesis, torque-ripple rollover chatter, and 1-DOF backlash deadband.
// ============================================================================

struct TxAudioOut {
    float shiftCabL     = 0.0f; // In-cabin console / paddle / CFRP tub shift impact (POST-firewall in m1)
    float shiftCabR     = 0.0f;
    float gearUnderL    = 0.0f; // Under-hood / case gear mesh, rollover, turret click (PRE-firewall in m1)
    float gearUnderR    = 0.0f;
    float tunnelBypassL = 0.0f; // Central tunnel structural whine bypass (F8 CFRP / F1 transaxle, POST-firewall in m1)
    float tunnelBypassR = 0.0f;
    float diffChainL    = 0.0f; // Rear hypoid/helical differential OR motorcycle roller chain / enclosed chaincase
    float diffChainR    = 0.0f;
    float lash          = 0.0f; // Driveline torque-reversal backlash thud (subframe / mount / swingarm)
};

// Fast alias-free complex-phasor oscillator (zero trig in inner 48 kHz loop!)
// Strictly fades all harmonics to zero before 8.5 kHz -> 0% ultra / 12 kHz risk.
struct FastPhasor48k {
    float c = 1.0f, s = 0.0f;
    float dc = 1.0f, ds = 0.0f;
    float fCached = 0.0f;
    float f1Fade = 0.0f, h2Fade = 0.0f, h3Fade = 0.0f;

    void reset() noexcept {
        c = 1.0f; s = 0.0f;
        dc = 1.0f; ds = 0.0f;
        fCached = 0.0f;
        f1Fade = h2Fade = h3Fade = 0.0f;
    }

    inline void setFreq(float freqHz) noexcept {
        fCached = std::clamp(freqHz, 0.0f, 12000.0f);
        float w = static_cast<float>(TWO_PI / 48000.0) * fCached;
        dc = std::cos(w);
        ds = std::sin(w);
        float invR = 0.5f * (3.0f - (c * c + s * s));
        c *= invR;
        s *= invR;
        f1Fade = std::clamp((8500.0f - fCached) * (1.0f / 1300.0f), 0.0f, 1.0f);
        h2Fade = std::clamp((7600.0f - 2.0f * fCached) * (1.0f / 1800.0f), 0.0f, 1.0f);
        h3Fade = std::clamp((6800.0f - 3.0f * fCached) * (1.0f / 1800.0f), 0.0f, 1.0f);
    }

    inline float step1() noexcept {
        float nc = c * dc - s * ds;
        float ns = s * dc + c * ds;
        c = nc; s = ns;
        return s;
    }

    inline float step2H(float h2Frac, float h3Frac = 0.0f) noexcept {
        float nc = c * dc - s * ds;
        float ns = s * dc + c * ds;
        c = nc; s = ns;
        float out = s * f1Fade;
        if (h2Frac > 0.001f && h2Fade > 0.001f) {
            out += (h2Frac * h2Fade) * (2.0f * s * c);
        }
        if (h3Frac > 0.001f && h3Fade > 0.001f) {
            out += (h3Frac * h3Fade) * (s * (3.0f - 4.0f * s * s));
        }
        return out;
    }
};

// Constant-peak RBJ 2nd-order Bandpass Modal Resonator @ 48 kHz with fast zero-bypass
struct TxModal48k {
    float x1 = 0.0f, x2 = 0.0f;
    float y1 = 0.0f, y2 = 0.0f;
    float b0 = 0.0f, a1 = 0.0f, a2 = 0.0f;

    void configure(float freqHz, float Q) noexcept {
        float fc = std::clamp(freqHz, 35.0f, 16000.0f);
        float w0 = static_cast<float>(TWO_PI / 48000.0) * fc;
        float alpha = std::sin(w0) / (2.0f * std::max(Q, 0.35f));
        float a0 = 1.0f + alpha;
        b0 = alpha / a0;
        a1 = (-2.0f * std::cos(w0)) / a0;
        a2 = (1.0f - alpha) / a0;
    }

    void reset() noexcept { x1 = x2 = y1 = y2 = 0.0f; }

    inline bool isSilent() const noexcept {
        return std::abs(y1) < 1e-11f && std::abs(y2) < 1e-11f && x1 == 0.0f && x2 == 0.0f;
    }

    inline float step(float x) noexcept {
        if (x == 0.0f && isSilent()) {
            y1 = y2 = 0.0f;
            return 0.0f;
        }
        float y = b0 * (x - x2) - a1 * y1 - a2 * y2;
        x2 = x1; x1 = x;
        y2 = y1; y1 = y;
        return y;
    }
};

// Cytomic TPT Zero-Delay-Feedback State-Variable Bandpass Filter @ 48 kHz
struct TxSvf48k {
    float ic1eq = 0.0f, ic2eq = 0.0f;
    float cK = 1.0f, cA1 = 0.5f, cA2 = 0.0f, cA3 = 0.0f, cNorm = 1.0f;

    void reset() noexcept { ic1eq = ic2eq = 0.0f; }

    inline void updateBandpass(float freqHz, float Q) noexcept {
        float fc = std::clamp(freqHz, 60.0f, 14000.0f);
        float w = static_cast<float>(PI / 48000.0) * fc;
        float g;
        if (w <= 1.0f) {
            float w2 = w * w;
            float w4 = w2 * w2;
            g = w * (945.0f - 105.0f * w2 + w4) / (945.0f - 420.0f * w2 + 15.0f * w4);
        } else {
            g = std::tan(w);
        }
        float qSafe = std::max(Q, 0.45f);
        cK  = 1.0f / qSafe;
        cA1 = 1.0f / (1.0f + g * (g + cK));
        cA2 = g * cA1;
        cA3 = g * cA2;
        cNorm = std::sqrt(48000.0f / std::max(static_cast<float>(PI) * fc * cK, 20.0f));
    }

    inline bool isSilent() const noexcept {
        return std::abs(ic1eq) < 1e-11f && std::abs(ic2eq) < 1e-11f;
    }

    inline float step(float x) noexcept {
        if (x == 0.0f && isSilent()) {
            ic1eq = ic2eq = 0.0f;
            return 0.0f;
        }
        float v3 = x - ic2eq;
        float v1 = cA1 * ic1eq + cA2 * v3;
        float v2 = ic2eq + cA2 * ic1eq + cA3 * v3;
        ic1eq = 2.0f * v1 - ic1eq;
        ic2eq = 2.0f * v2 - ic2eq;
        return cK * v1;
    }
};

// C1-continuous finite-width smooth bell pulse (16*u^2*(1-u)^2 on [0,1]): ZERO Dirac clicks, ZERO trig!
struct SmoothPulse48k {
    float phase = 1.0f;
    float inc = 0.0f;
    float amp = 0.0f;

    void reset() noexcept { phase = 1.0f; inc = 0.0f; amp = 0.0f; }

    inline void trigger(float widthMs, float peakAmp) noexcept {
        float samples = std::max(widthMs * 48.0f, 8.0f);
        phase = 0.0f;
        inc = 1.0f / samples;
        amp = peakAmp;
    }

    inline bool active() const noexcept { return phase < 1.0f; }

    inline float step() noexcept {
        if (phase >= 1.0f) return 0.0f;
        float u = phase;
        phase += inc;
        float om = 1.0f - u;
        return amp * (16.0f * u * u * om * om);
    }
};

struct TransmissionAcoustics {
    static constexpr double FS = 48000.0;
    static constexpr double DT48 = 1.0 / FS;

    // T1: Input-Shaft Kinematics & Petrov Wet-Clutch Viscous Drag State
    double transInputOmega = 0.0;
    double prevInputOmega  = 0.0;
    double dOmegaInDt      = 0.0;
    double cachedViscPow   = 1.0;

    // T2: 2/3-Stage Mechanical Shift FSM & 5-Mode Structural Resonator Bank
    TxModal48k shiftMode[5];
    TxSvf48k   synchroSvf;
    TxSvf48k   cableSvf;
    TxModal48k relayMode;
    ButterworthLP2 shiftLp;
    SmoothPulse48k pulseShiftLo;
    SmoothPulse48k pulseShiftHi;
    SmoothPulse48k pulseRelay;
    bool  shiftActive = false;
    bool  shiftIsN1 = false;
    bool  shiftStage2Done = false;
    bool  shiftMidDetentDone = false;
    bool  shiftRecoilDone = true;
    int   shiftFrom = 0;
    int   shiftTo = 0;
    float shiftTimer = 0.0f;
    float shiftGap = 0.056f;
    float shiftAmpS1 = 0.0f;
    float shiftImpactScale = 1.0f;
    double shiftDOmega = 0.0;
    double shiftOmegaSyncTarget = 0.0;
    int   synchroSub = 0;
    std::array<float, 5> curShiftW = { 0.4f, 0.4f, 0.4f, 0.4f, 0.3f };

    // T4: Continuous Per-Gear / Primary / Drop / Hypoid / Chain Mesh Engine
    FastPhasor48k phasorHead;
    FastPhasor48k phasorHeadSub;
    FastPhasor48k phasorGear;
    FastPhasor48k phasorDrop;
    FastPhasor48k phasorDiff;
    FastPhasor48k phasorFrontBevel;
    FastPhasor48k phasorEcc;
    FastPhasor48k phasorChainLoop;
    TxSvf48k      chainWhirSvf;
    TxModal48k    chainCaseMode[4]; // F6 Splendor pressed sheet-steel full chaincase modes!
    ButterworthLP2 gearCaseLp;
    ButterworthLP2 diffCaseLp;
    ButterworthLP2 tunnelCaseLp;
    float tMeshSmooth = 0.0f;
    float jitterLp = 0.0f;
    float roughLp = 0.0f;
    float gearScaleSmooth = 0.0f;
    float headGainSmooth = 0.0f;
    float diffGainSmooth = 0.0f;
    float dropGainSmooth = 0.0f;
    float frontGainSmooth = 0.0f;
    int   ctrlCounter = 0;

    // T5: Neutral Countershaft Rollover & Dry Twin-Plate Floater Chatter
    TxModal48k     rollMode[4];
    SmoothPulse48k pulseRoll;
    float prevAcT = 0.0f;
    float rollPeakAcT = 0.0f;
    float rollCooldown = 0.0f;
    float rollCurAmp = 0.0f;
    float floatCooldown = 0.0f;

    // T6: Driveline Backlash Deadband & Torque-Reversal Thud
    TxModal48k     lashModeLo;
    TxModal48k     lashModeHi;
    SmoothPulse48k pulseLash;
    double lashAngle = 0.0;
    double lashVel = 0.0;
    int    lashSide = 0;
    float  tLashSmooth = 0.0f;
    float  lashDebounce = 0.0f;
    float  lashHiCurFrac = 0.18f;

    // Deterministic RNG (independent from main engine rngState so steady-state audio stays bit-clean!)
    uint32_t txRng = 0x57A1B3C9u;

    // Diagnostic / Test Verification Telemetry
    int    lashImpactCount = 0;
    float  lastGearMeshSample = 0.0f;
    float  lastShiftImpactScale = 0.0f;
    double lastShiftEnergyJ = 0.0;
    float  lastRolloverOut = 0.0f;

    inline float randSigned() noexcept {
        uint32_t x = txRng;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        txRng = x;
        return static_cast<float>(static_cast<int32_t>(x)) * 4.656612875e-10f;
    }

    static inline bool lpActive(const ButterworthLP2& lp) noexcept {
        return std::abs(lp.y1) > 1e-11f || std::abs(lp.y2) > 1e-11f || lp.x1 != 0.0f || lp.x2 != 0.0f;
    }

    static inline float smoothstep(float e0, float e1, float x) noexcept {
        float t = std::clamp((x - e0) / std::max(e1 - e0, 1e-6f), 0.0f, 1.0f);
        return t * t * (3.0f - 2.0f * t);
    }

    void reset(const EngineConfig& cfg, bool startRunning, double initOmegaCrank) noexcept {
        const auto& gb = cfg.gearbox;
        transInputOmega = startRunning ? (initOmegaCrank / std::max(gb.primaryRatio, 1e-4)) : 0.0;
        prevInputOmega = transInputOmega;
        dOmegaInDt = 0.0;
        cachedViscPow = 1.0;

        for (int i = 0; i < 5; ++i) {
            shiftMode[i].configure(gb.shiftFreqHz[i], gb.shiftQ[i]);
            shiftMode[i].reset();
        }
        synchroSvf.reset();
        synchroSvf.updateBandpass(gb.synchroChirpHiHz, 2.8f);
        cableSvf.reset();
        cableSvf.updateBandpass(1600.0f, 1.1f);
        relayMode.configure(2150.0f, 6.5f);
        relayMode.reset();
        shiftLp.configure(8500.0f, static_cast<float>(FS));
        shiftLp.reset();
        pulseShiftLo.reset();
        pulseShiftHi.reset();
        pulseRelay.reset();

        shiftActive = false;
        shiftIsN1 = false;
        shiftStage2Done = false;
        shiftMidDetentDone = false;
        shiftRecoilDone = true;
        shiftFrom = 0;
        shiftTo = 0;
        shiftTimer = 0.0f;
        shiftGap = gb.shiftGapSec;
        shiftAmpS1 = 0.0f;
        shiftImpactScale = 1.0f;
        shiftDOmega = 0.0;
        shiftOmegaSyncTarget = 0.0;
        synchroSub = 0;
        curShiftW = gb.shiftS1W;

        phasorHead.reset();
        phasorHeadSub.reset();
        phasorGear.reset();
        phasorDrop.reset();
        phasorDiff.reset();
        phasorFrontBevel.reset();
        phasorEcc.reset();
        phasorChainLoop.reset();
        chainWhirSvf.reset();
        chainWhirSvf.updateBandpass(gb.chainWhirLoHz, 0.72f);
        // F6 Splendor pressed sheet-steel enclosed chaincase eigenmodes (345, 960, 1720, 3280 Hz)
        chainCaseMode[0].configure(345.0f, 3.5f);
        chainCaseMode[1].configure(960.0f, 5.5f);
        chainCaseMode[2].configure(1720.0f, 7.0f);
        chainCaseMode[3].configure(3280.0f, 8.5f);
        for (auto& m : chainCaseMode) m.reset();

        gearCaseLp.configure(gb.gearCaseLpHz, static_cast<float>(FS));
        diffCaseLp.configure(gb.diffCaseLpHz, static_cast<float>(FS));
        tunnelCaseLp.configure(gb.gearCaseLpHz, static_cast<float>(FS));
        gearCaseLp.reset();
        diffCaseLp.reset();
        tunnelCaseLp.reset();
        tMeshSmooth = 0.0f;
        jitterLp = 0.0f;
        roughLp = 0.0f;
        gearScaleSmooth = 0.0f;
        headGainSmooth = 0.0f;
        diffGainSmooth = 0.0f;
        dropGainSmooth = 0.0f;
        frontGainSmooth = 0.0f;
        ctrlCounter = 0;

        for (int i = 0; i < 4; ++i) {
            rollMode[i].configure(gb.rollFreqHz[i], gb.rollQ[i]);
            rollMode[i].reset();
        }
        pulseRoll.reset();
        prevAcT = 0.0f;
        rollPeakAcT = 0.0f;
        rollCooldown = 0.0f;
        rollCurAmp = 0.0f;
        floatCooldown = 0.0f;

        lashModeLo.configure(gb.lashLoHz, gb.lashLoQ);
        lashModeHi.configure(gb.lashHiHz, gb.lashHiQ);
        lashModeLo.reset();
        lashModeHi.reset();
        pulseLash.reset();
        lashAngle = 0.0;
        lashVel = 0.0;
        lashSide = 0;
        tLashSmooth = 0.0f;
        lashDebounce = 0.0f;
        lashHiCurFrac = gb.lashHiFrac;

        txRng = 0x57A1B3C9u;
        lashImpactCount = 0;
        lastGearMeshSample = 0.0f;
        lastShiftImpactScale = 0.0f;
        lastShiftEnergyJ = 0.0;
        lastRolloverOut = 0.0f;
    }

    // Trigger tiny ignition-key / ECU relay tick (separate from gearbox shift mechanics!)
    void triggerIgnitionRelay() noexcept {
        pulseRelay.trigger(1.2f, 0.14f);
    }

    // Trigger full 2/3-stage mechanical shift FSM from physics gear change or ISR/QS unlatch
    void triggerShift(
        const EngineConfig& cfg,
        int fromGear,
        int toGear,
        double vehicleSpeed,
        double finalDrive,
        double oilViscosityCst
    ) noexcept {
        const auto& gb = cfg.gearbox;
        if (fromGear == toGear) return;

        double omegaSyncNew = 0.0;
        if (toGear > 0 && toGear <= cfg.numGears) {
            omegaSyncNew = (vehicleSpeed / cfg.rearTireRadius)
                         * (cfg.gearRatios[toGear] * finalDrive)
                         / std::max(gb.primaryRatio, 1e-4);
        }

        shiftActive = true;
        shiftTimer = 0.0f;
        shiftFrom = fromGear;
        shiftTo = toGear;
        shiftIsN1 = (fromGear == 0 && toGear == 1 && vehicleSpeed < 1.5);
        shiftGap = shiftIsN1 ? gb.shiftGapN1Sec : gb.shiftGapSec;
        shiftStage2Done = false;
        shiftMidDetentDone = false;
        shiftRecoilDone = (gb.shiftRecoilGain <= 0.001f || toGear == 0);
        shiftOmegaSyncTarget = omegaSyncNew;

        shiftDOmega = std::abs(transInputOmega - omegaSyncNew);
        double dE = 0.5 * gb.inputShaftInertia * shiftDOmega * shiftDOmega;
        lastShiftEnergyJ = dE;

        double viscCoupling = gb.hasWetClutch
            ? std::pow(std::clamp(oilViscosityCst / 12.0, 0.70, 10.0), 0.14)
            : 1.0;
        float imp = static_cast<float>(std::clamp(
            std::sqrt(dE / std::max(gb.impactRefEnergyJ, 0.05)) * viscCoupling,
            0.30, 2.20
        ));
        if (gb.arch == GearboxArch::AutomatedSingleClutchISR) {
            imp = std::max(imp, 1.05f); // 60-bar hydraulic ISR actuator slam floor
        } else if (gb.hasSynchros) {
            imp = std::max(imp, 0.55f); // Mechanical gate / detent spring floor
        }
        shiftImpactScale = imp;
        lastShiftImpactScale = imp;

        // Stage 1 (t = 0): Unlatch / detent release / gate entry
        shiftAmpS1 = gb.shiftBusGain * (shiftIsN1 ? 0.78f : 0.88f);
        curShiftW = gb.shiftS1W;
        pulseShiftLo.trigger(gb.shiftPulseWidthLoMs, shiftAmpS1);
        pulseShiftHi.trigger(gb.shiftPulseWidthHiMs, shiftAmpS1);
        synchroSub = 0;
    }

    inline void fireLashImpact(
        const EngineConfig& cfg,
        double vImp,
        bool highBoostMode,
        double vehicleSpeed
    ) noexcept {
        const auto& gb = cfg.gearbox;
        float hbMult = (highBoostMode && gb.highBoostLashMult > 1.0f) ? gb.highBoostLashMult : 1.0f;
        float amp = std::clamp(
            static_cast<float>(std::sqrt(std::max(vImp, 0.0) / 5.0)) * gb.lashGain * hbMult * 1.65f,
            0.0f, 1.00f
        );
        if (amp < 0.005f) return;

        // Hellcat TR-6060 / 230mm LSD driveline lash frequency stiffens subtly with road speed
        if (cfg.id == EngineId::DodgeHellcat_62V8) {
            float fLo = gb.lashLoHz + 50.0f * std::clamp(static_cast<float>(vehicleSpeed) / 55.0f, 0.0f, 1.0f);
            lashModeLo.configure(fLo, gb.lashLoQ);
        }
        lashHiCurFrac = gb.lashHiFrac;
        pulseLash.trigger(2.8f, amp);
        ++lashImpactCount;

        // F6 Splendor enclosed sheet-steel chaincase slap on torque reversal!
        if (gb.hasEnclosedChaincase) {
            float slap = 0.35f * amp;
            chainCaseMode[0].step(slap * 0.65f);
            chainCaseMode[2].step(slap * 0.45f);
        }
    }

    TxAudioOut step48k(
        const EngineConfig& cfg,
        double omegaCrank,
        double vehicleSpeed,
        double clutchActual,
        double throttleActual,
        double instBrakeT,
        double prevTorqueSmooth,
        double clutchSlipTorque,
        double oilViscosityCst,
        int    actualGear,
        bool   shortFinalDrive,
        bool   highBoostMode
    ) noexcept {
        TxAudioOut out{};
        const auto& gb = cfg.gearbox;
        const double rpm = std::max(0.0, omegaCrank * (60.0 / TWO_PI));
        const double finalDrive = shortFinalDrive ? cfg.finalDriveAlt : cfg.finalDriveStd;
        const double engageRaw = std::clamp((0.88 - clutchActual) / 0.76, 0.0, 1.0);
        const double engage = engageRaw * engageRaw * (3.0 - 2.0 * engageRaw);
        const bool inGear = (actualGear >= 1 && actualGear <= cfg.numGears);
        const bool updateCtrl = (ctrlCounter == 0);
        if (++ctrlCounter >= 32) ctrlCounter = 0;

        // --------------------------------------------------------------------
        // T1: INPUT-SHAFT SPEED ODE & WET-CLUTCH PETROV VISCOUS OIL DRAG
        // --------------------------------------------------------------------
        if (updateCtrl && gb.hasWetClutch) {
            double viscRatio = std::clamp(oilViscosityCst / 12.0, 0.55, 12.0);
            cachedViscPow = std::pow(viscRatio, gb.wetClutchViscExp);
        }
        const double invPrim = 1.0 / std::max(gb.primaryRatio, 1e-4);
        const double omegaBasket = omegaCrank * invPrim;
        const double omegaSync = inGear
            ? ((vehicleSpeed / cfg.rearTireRadius) * (cfg.gearRatios[actualGear] * finalDrive) * invPrim)
            : 0.0;

        if (inGear && engage > 0.25) {
            transInputOmega += (omegaSync - transInputOmega) * (DT48 / 0.002);
        } else {
            double cPlate = engage * (gb.inputShaftInertia / 0.008);
            double cVisc = 0.0;
            if (gb.hasWetClutch) {
                double shearDenom = 1.0 + (omegaBasket / 320.0) * (omegaBasket / 320.0);
                cVisc = (1.0 - engage) * gb.wetClutchViscWarm * cachedViscPow / shearDenom;
            }
            double cTot = cPlate + cVisc + gb.inputChurnDrag;
            double omegaEq = (cTot > 1e-9) ? (((cPlate + cVisc) / cTot) * omegaBasket) : 0.0;
            double x = (cTot / std::max(gb.inputShaftInertia, 1e-5)) * DT48;
            double decay = (x < 0.05) ? (1.0 - x + 0.5 * x * x) : std::exp(-x);
            transInputOmega = omegaEq + (transInputOmega - omegaEq) * decay;
        }
        {
            double instD = (transInputOmega - prevInputOmega) * FS;
            prevInputOmega = transInputOmega;
            dOmegaInDt += (instD - dOmegaInDt) * (DT48 / 0.012);
        }

        // --------------------------------------------------------------------
        // T2: TWO/THREE-STAGE SHIFT MECHANICAL FSM & 5-MODE RESONATOR BANK
        // --------------------------------------------------------------------
        float shiftOut = 0.0f;
        if (shiftActive) {
            shiftTimer += static_cast<float>(DT48);

            // Neutral-pass star-wheel double detent on 1<->2 motorcycle dog boxes (F3, F5)
            if (gb.neutralBetween1And2 && !shiftMidDetentDone && !shiftStage2Done &&
                ((shiftFrom == 1 && shiftTo == 2) || (shiftFrom == 2 && shiftTo == 1)) &&
                shiftTimer >= 0.45f * shiftGap) {
                shiftMidDetentDone = true;
                curShiftW = { 0.0f, 0.15f, 0.55f, 0.45f, 0.35f };
                pulseShiftHi.trigger(gb.shiftPulseWidthHiMs * 0.85f, shiftAmpS1 * 0.55f);
            }

            // Stage 2: Sleeve / dog lockup
            if (!shiftStage2Done && shiftTimer >= shiftGap) {
                shiftStage2Done = true;
                if (shiftTo == 0) {
                    curShiftW = gb.shiftS1W;
                    pulseShiftLo.trigger(gb.shiftPulseWidthLoMs, shiftAmpS1 * 0.35f);
                    pulseShiftHi.trigger(gb.shiftPulseWidthHiMs, shiftAmpS1 * 0.35f);
                } else {
                    transInputOmega = shiftOmegaSyncTarget;
                    if (cfg.id == EngineId::SuzukiHayabusa_G3) {
                        if (!shiftIsN1 && shiftTo >= 1 && shiftTo <= 6 && gb.zOut[shiftTo] > 0) {
                            float fDog = 1420.0f * std::pow(34.0f / static_cast<float>(gb.zOut[shiftTo]), 0.65f);
                            shiftMode[3].configure(fDog, gb.shiftQ[3]);
                        } else {
                            shiftMode[3].configure(gb.shiftFreqHz[3], gb.shiftQ[3]);
                        }
                    }
                    float ampS2 = gb.shiftBusGain * gb.shiftS2Boost * shiftImpactScale;
                    curShiftW = shiftIsN1 ? gb.shiftN1W : gb.shiftS2W;
                    pulseShiftLo.trigger(gb.shiftPulseWidthLoMs, ampS2);
                    pulseShiftHi.trigger(gb.shiftPulseWidthHiMs, ampS2);
                }
            }

            // Stage 3: Post-lockup structural recoil (F8 AWD monocoque rebound, F5/F6 chain/dog recoil)
            if (shiftStage2Done && !shiftRecoilDone && shiftTimer >= shiftGap + gb.shiftRecoilDelaySec) {
                shiftRecoilDone = true;
                float ampS3 = gb.shiftBusGain * gb.shiftS2Boost * shiftImpactScale * gb.shiftRecoilGain;
                curShiftW = { 0.90f, 0.55f, 0.0f, 0.0f, 0.0f };
                pulseShiftLo.trigger(gb.shiftPulseWidthLoMs * 1.15f, ampS3);
            }

            // Baulk-ring brass/carbon synchro chirp during final 22 ms before Stage 2
            if (gb.hasSynchros && gb.synchroChirpGain > 0.001f && !shiftStage2Done &&
                shiftTo > 0 && shiftDOmega > 35.0) {
                float tStart = std::max(0.0f, shiftGap - 0.022f);
                if (shiftTimer >= tStart && shiftGap > tStart + 1e-4f) {
                    float u = std::clamp((shiftTimer - tStart) / (shiftGap - tStart), 0.0f, 1.0f);
                    if ((synchroSub++ & 7) == 0) {
                        float fChirp = gb.synchroChirpHiHz + (gb.synchroChirpLoHz - gb.synchroChirpHiHz) * u;
                        synchroSvf.updateBandpass(fChirp, 2.8f);
                    }
                    float win = 4.0f * u * (1.0f - u);
                    float angMom = static_cast<float>(std::min(1.0, gb.inputShaftInertia * shiftDOmega / 0.85));
                    shiftOut += synchroSvf.step(randSigned() * gb.synchroChirpGain * angMom * win * 3.2f);
                }
            }

            // Bowden cable PTFE sheath micro-rustle (F4 Swift)
            if (gb.cableRustleGain > 0.0001f && !shiftStage2Done && shiftGap > 0.005f) {
                float u = std::clamp(shiftTimer / shiftGap, 0.0f, 1.0f);
                float win = 4.0f * u * (1.0f - u);
                shiftOut += cableSvf.step(randSigned() * gb.cableRustleGain * win * 2.2f);
            }

            if (shiftStage2Done && shiftRecoilDone && shiftTimer > shiftGap + gb.shiftRecoilDelaySec + 0.14f) {
                shiftActive = false;
            }
        }

        // Step 5-mode structural shift bank (fast zero-bypass when silent!)
        {
            float pLo = pulseShiftLo.step();
            float pHi = pulseShiftHi.step();
            bool anyRing = (pLo != 0.0f) || (pHi != 0.0f)
                        || !shiftMode[0].isSilent() || !shiftMode[1].isSilent()
                        || !shiftMode[2].isSilent() || !shiftMode[3].isSilent()
                        || !shiftMode[4].isSilent();
            if (anyRing) {
                float nLo = (pLo != 0.0f) ? (pLo * (2.60f + 1.05f * randSigned())) : 0.0f;
                float nHi = (pHi != 0.0f) ? (pHi * (1.10f + 2.15f * randSigned())) : 0.0f;
                shiftOut += shiftMode[0].step(nLo * curShiftW[0])
                          + shiftMode[1].step(nLo * curShiftW[1])
                          + shiftMode[2].step(nHi * curShiftW[2])
                          + shiftMode[3].step(nHi * curShiftW[3])
                          + shiftMode[4].step(nHi * curShiftW[4]);
            }
            // Drain SVFs cleanly if still ringing
            if (!synchroSvf.isSilent() && (!shiftActive || shiftStage2Done)) shiftOut += synchroSvf.step(0.0f);
            if (!cableSvf.isSilent()   && (!shiftActive || shiftStage2Done)) shiftOut += cableSvf.step(0.0f);
        }

        // Subtle ignition key/ECU relay tick (separate from gearbox shift mechanics)
        float relayOut = 0.0f;
        {
            float pRel = pulseRelay.step();
            if (pRel != 0.0f || !relayMode.isSilent()) {
                relayOut = relayMode.step(pRel * (0.6f + 0.8f * randSigned()));
            }
        }

        if (shiftOut != 0.0f || lpActive(shiftLp)) {
            shiftOut = shiftLp.step(shiftOut);
            shiftOut = shiftOut / (1.0f + 0.45f * std::abs(shiftOut));
        }

        float shiftCabMono = shiftOut * gb.shiftCabinFrac + relayOut;
        float shiftUnderMono = shiftOut * (1.0f - gb.shiftCabinFrac);

        // --------------------------------------------------------------------
        // T4: CONTINUOUS PER-GEAR / PRIMARY / DROP / HYPOID / CHAIN MESH
        // --------------------------------------------------------------------
        float meshTorqueSrc = (inGear && engage > 0.05)
            ? static_cast<float>(clutchSlipTorque)
            : (gb.hasWetClutch ? static_cast<float>(instBrakeT) : 0.0f);
        tMeshSmooth += (meshTorqueSrc - tMeshSmooth) * static_cast<float>(DT48 / 0.008);

        const float coastFrac = std::clamp((-tMeshSmooth + 6.0f) * (1.0f / 12.0f), 0.0f, 1.0f);
        const float driveLoad = 0.25f + 0.75f * std::clamp(std::max(0.0f,  tMeshSmooth) / std::max(gb.torqueRefDriveNm, 4.0f), 0.0f, 1.0f);
        const float coastLoad = 0.45f + 0.55f * std::clamp(std::max(0.0f, -tMeshSmooth) / std::max(gb.torqueRefCoastNm, 2.0f), 0.0f, 1.0f);

        // Determine active continuous stages (DynoHold cars: ALL zero -> 0 cycles!)
        const bool headActive = (gb.zHeadIn > 0) && (
            (gb.hasWetClutch && rpm > 580.0) ||
            (gb.arch == GearboxArch::HelicalManualCountershaft && inGear && engage > 0.05 && rpm > 300.0)
        );
        const bool gearActive = inGear && (actualGear != gb.directDriveGear) && (engage > 0.05) &&
                                (gb.zIn[actualGear] > 0) && (gb.gearDriveGain > 0.0f || gb.gearCoastGain > 0.0f) &&
                                (transInputOmega > 15.0);
        const bool dropActive = (gb.zDropIn > 0) && inGear && (engage > 0.05) && (vehicleSpeed > 0.3);
        const bool diffActive = (gb.zFdRingStd > 0) && (vehicleSpeed > 0.3) &&
                                (gb.diffDriveGain > 0.0f || gb.diffCoastGain > 0.0f || gb.chainLinks > 0);
        const bool frontActive = (gb.zFrontBevelPin > 0) && (vehicleSpeed > 0.3);
        const bool anyMeshActive = headActive || gearActive || dropActive || diffActive || frontActive;

        float gearUnderMono = shiftUnderMono;
        float tunnelMono = 0.0f;
        float diffChainMono = 0.0f;
        float bikePrimMono = 0.0f;
        lastGearMeshSample = 0.0f;

        if (anyMeshActive) {
            jitterLp += 0.018f * (randSigned() - jitterLp);
            roughLp  += 0.065f * (randSigned() - roughLp);
            const float roughMod = std::clamp(0.78f + 0.55f * roughLp, 0.42f, 1.32f);

            if (updateCtrl) {
                const float jitter = 1.0f + 0.0007f * jitterLp;
                const float fCrank = static_cast<float>(rpm / 60.0);
                const float fIn    = static_cast<float>(transInputOmega / TWO_PI);
                const float fWheel = static_cast<float>((vehicleSpeed / cfg.rearTireRadius) / TWO_PI);

                phasorEcc.setFreq(std::max(fIn, 4.0f));

                if (headActive) {
                    float fHead = (gb.hasWetClutch ? fCrank : fIn) * static_cast<float>(gb.zHeadIn) * jitter;
                    phasorHead.setFreq(fHead);
                    if (gb.headSubOrderGain > 0.001f) phasorHeadSub.setFreq(0.5f * fHead);
                }
                if (gearActive) {
                    float fDriveShaft = (gb.arch == GearboxArch::HelicalManualCountershaft && gb.zHeadOut > 0)
                        ? (fIn * static_cast<float>(gb.zHeadIn) / static_cast<float>(gb.zHeadOut))
                        : fIn;
                    float fGear = fDriveShaft * static_cast<float>(gb.zIn[actualGear]) * jitter;
                    phasorGear.setFreq(fGear);
                }
                if (dropActive) {
                    float fDrop = (fIn / static_cast<float>(cfg.gearRatios[actualGear])) * static_cast<float>(gb.zDropIn) * jitter;
                    phasorDrop.setFreq(fDrop);
                }
                if (diffActive) {
                    double zRingEff = shortFinalDrive
                        ? static_cast<double>(gb.zFdRingAlt)
                        : ((cfg.id == EngineId::PorscheGT3_992)
                            ? (cfg.finalDriveStd * static_cast<double>(gb.zFdPinionStd))
                            : static_cast<double>(gb.zFdRingStd));
                    float fDiff = fWheel * static_cast<float>(zRingEff) * jitter;
                    phasorDiff.setFreq(fDiff);
                    if (gb.chainLinks > 0) {
                        phasorChainLoop.setFreq(fDiff / static_cast<float>(gb.chainLinks));
                        if (!gb.hasEnclosedChaincase) {
                            float vFrac = std::clamp(static_cast<float>(vehicleSpeed) / 45.0f, 0.0f, 1.0f);
                            float fWhir = gb.chainWhirLoHz + (gb.chainWhirHiHz - gb.chainWhirLoHz) * vFrac;
                            chainWhirSvf.updateBandpass(fWhir, 0.72f);
                        }
                    }
                }
                if (frontActive) {
                    // Haldex IV 36/11 front spiral bevel locked to road speed (~10.15/i_g * fCrank)
                    float fFront = fWheel * 36.0f * jitter;
                    phasorFrontBevel.setFreq(fFront);
                }
            }

            const float eccMod = 0.88f + 0.12f * phasorEcc.step1();
            const float engSmoothAlpha = static_cast<float>(DT48 / 0.004);

            // 1) Head pair / motorcycle straight-cut primary gear
            float targetHeadG = 0.0f;
            if (headActive) {
                float directUnload = (gb.arch == GearboxArch::HelicalManualCountershaft && actualGear == gb.directDriveGear) ? 0.25f : 1.0f;
                float gDrv = gb.headDriveGain * driveLoad;
                float gCst = gb.headCoastGain * coastLoad;
                targetHeadG = (gDrv + (gCst - gDrv) * coastFrac) * directUnload;
            }
            headGainSmooth += (targetHeadG - headGainSmooth) * engSmoothAlpha;
            if (headGainSmooth > 1e-6f) {
                float w = 0.72f * phasorHead.step2H(gb.headH2Frac);
                if (gb.headSubOrderGain > 0.001f) {
                    float subFade = std::clamp((8200.0f - phasorHeadSub.fCached) * (1.0f / 1200.0f), 0.0f, 1.0f);
                    w += gb.headSubOrderGain * subFade * phasorHeadSub.step1();
                }
                float sig = w * headGainSmooth * roughMod * eccMod;
                if (gb.hasWetClutch) bikePrimMono += sig;
                else gearUnderMono += sig;
            }

            // 2) Active per-gear mesh pair (strictly 0.0f in Direct Drive: F2 G5 & F7 G4!)
            float targetGearG = 0.0f;
            if (gearActive) {
                float gDrv = gb.gearDriveGain * driveLoad;
                float gCst = gb.gearCoastGain * coastLoad;
                targetGearG = (gDrv + (gCst - gDrv) * coastFrac) * gb.gearScale[actualGear] * static_cast<float>(engage);
            }
            if (inGear && actualGear == gb.directDriveGear) {
                gearScaleSmooth = 0.0f; // Direct lockup: zero countershaft gear mesh!
                lastGearMeshSample = 0.0f;
            } else {
                gearScaleSmooth += (targetGearG - gearScaleSmooth) * engSmoothAlpha;
                if (gearScaleSmooth > 1e-6f) {
                    float sig = phasorGear.step2H(gb.gearH2Frac, gb.gearH3Frac) * gearScaleSmooth * roughMod * eccMod;
                    lastGearMeshSample = sig;
                    gearUnderMono += sig;
                    if (gb.wTunnelBypass[1] > 0.01f) tunnelMono += sig;
                }
            }

            // 3) F8 SVJ 47/38 internal drop gear
            float targetDropG = 0.0f;
            if (dropActive) {
                float gDrv = gb.dropDriveGain * driveLoad;
                float gCst = gb.dropCoastGain * coastLoad;
                targetDropG = (gDrv + (gCst - gDrv) * coastFrac) * static_cast<float>(engage);
            }
            dropGainSmooth += (targetDropG - dropGainSmooth) * engSmoothAlpha;
            if (dropGainSmooth > 1e-6f) {
                float sig = phasorDrop.step2H(0.24f) * dropGainSmooth * roughMod * eccMod;
                gearUnderMono += sig;
                tunnelMono += sig * 1.15f;
            }

            // 4) Rear differential hypoid/helical OR motorcycle roller chain + enclosed chaincase
            float targetDiffG = 0.0f;
            if (diffActive) {
                float spdFade = std::clamp((static_cast<float>(vehicleSpeed) - 0.3f) / 3.0f, 0.0f, 1.0f);
                float gDrv = gb.diffDriveGain * driveLoad;
                float gCst = gb.diffCoastGain * coastLoad;
                targetDiffG = (gDrv + (gCst - gDrv) * coastFrac) * spdFade;
            }
            diffGainSmooth += (targetDiffG - diffGainSmooth) * engSmoothAlpha;
            if (diffGainSmooth > 1e-6f || (gb.chainLinks > 0 && vehicleSpeed > 0.3)) {
                float mLoop = (gb.chainLinks > 0) ? (1.0f + 0.18f * phasorChainLoop.step1()) : 1.0f;
                float tone = (diffGainSmooth > 1e-6f)
                    ? (phasorDiff.step2H(gb.diffH2Frac) * diffGainSmooth * roughMod * eccMod * mLoop)
                    : 0.0f;
                diffChainMono += tone;
                if (gb.wTunnelBypass[1] > 0.01f && gb.chainLinks == 0) tunnelMono += 0.65f * tone;

                // Motorcycle chain broadband whir OR F6 pressed sheet-steel enclosed chaincase
                if (gb.chainLinks > 0 && vehicleSpeed > 0.3 && gb.chainWhirGain > 0.0001f) {
                    float spdScale = std::clamp(static_cast<float>(vehicleSpeed) / 28.0f, 0.0f, 1.0f);
                    if (gb.hasEnclosedChaincase) {
                        // F6 Splendor pressed steel enclosure: tooth-wrap impact harmonics + slack-coast resonance (345/960/1720/3280 Hz!)
                        float encCoast = 0.45f + 2.85f * coastFrac;
                        float crest = (phasorDiff.s > 0.68f) ? ((phasorDiff.s - 0.68f) * 3.125f) : 0.0f;
                        float wrapRipple = crest * crest + 0.45f * randSigned();
                        float exc = wrapRipple * gb.chainWhirGain * spdScale * mLoop * encCoast * 6.2f;
                        float encSig = 0.62f * chainCaseMode[0].step(exc)
                                     + 0.28f * chainCaseMode[1].step(exc)
                                     + 0.36f * chainCaseMode[2].step(exc)
                                     + 0.24f * chainCaseMode[3].step(exc);
                        diffChainMono += encSig;
                    } else {
                        float whirDrive = randSigned() * chainWhirSvf.cNorm * gb.chainWhirGain * spdScale * mLoop * (0.65f + 0.55f * coastFrac) * 0.28f;
                        diffChainMono += chainWhirSvf.step(whirDrive);
                    }
                }
            }

            // 5) F8 SVJ Haldex Gen IV AWD front spiral bevel
            float targetFrontG = 0.0f;
            if (frontActive) {
                float spdFade = std::clamp((static_cast<float>(vehicleSpeed) - 0.3f) / 3.0f, 0.0f, 1.0f);
                float haldexDuty = (coastFrac > 0.5f) ? 0.28f : ((vehicleSpeed < 18.0 && tMeshSmooth > 150.0f) ? 0.42f : 0.18f);
                float gDrv = gb.frontBevelDriveGain * driveLoad;
                float gCst = gb.frontBevelCoastGain * coastLoad;
                targetFrontG = (gDrv + (gCst - gDrv) * coastFrac) * haldexDuty * spdFade;
            }
            frontGainSmooth += (targetFrontG - frontGainSmooth) * engSmoothAlpha;
            if (frontGainSmooth > 1e-6f) {
                float sig = phasorFrontBevel.step2H(0.28f) * frontGainSmooth * roughMod * eccMod;
                diffChainMono += sig;
                tunnelMono += sig * 0.90f;
            }
        } else {
            // Smoothly drain any residual mesh gain if just stopped
            gearScaleSmooth = 0.0f;
            headGainSmooth = 0.0f;
            diffGainSmooth = 0.0f;
            dropGainSmooth = 0.0f;
            frontGainSmooth = 0.0f;
            if (gb.hasEnclosedChaincase) {
                for (int i = 0; i < 4; ++i) {
                    if (!chainCaseMode[i].isSilent()) diffChainMono += 0.35f * chainCaseMode[i].step(0.0f);
                }
            }
        }

        // --------------------------------------------------------------------
        // T5: NEUTRAL COUNTERSHAFT ROLLOVER & DRY TWIN-PLATE FLOATER CHATTER
        // --------------------------------------------------------------------
        float rollOut = 0.0f;
        const bool rollPossible = (gb.rolloverGain > 1e-5f || gb.floaterChatterGain > 1e-5f) &&
                                  (rpm > 200.0 && rpm < std::max(static_cast<double>(gb.rolloverMaxRpm), 2100.0) + 100.0);
        if (rollPossible) {
            const float acT = static_cast<float>(instBrakeT - prevTorqueSmooth);
            const float spinGate = std::clamp(static_cast<float>((transInputOmega - 8.0) / 28.0), 0.0f, 1.0f);
            const float rpmRatio = std::clamp(static_cast<float>((gb.rolloverMaxRpm - rpm) / 550.0), 0.0f, 1.0f);
            const float rpmGate = rpmRatio * std::sqrt(rpmRatio);
            const float neutGate = (actualGear == 0) ? (1.0f - smoothstep(0.42f, 0.72f, static_cast<float>(clutchActual))) : 0.0f;
            const float lugGate = (actualGear >= 2 && rpm < 1650.0 && clutchActual < 0.25)
                ? (gb.rolloverLugScale * std::clamp(static_cast<float>((1650.0 - rpm) / 550.0), 0.0f, 1.0f)
                   * std::clamp(static_cast<float>(throttleActual * 2.0), 0.0f, 1.0f))
                : 0.0f;
            const float surgeBoost = (actualGear == 0 && dOmegaInDt > 140.0) ? 1.75f : 1.0f;
            const float hbMult = (gb.smfInHighBoost && highBoostMode) ? gb.highBoostRolloverMult : 1.0f;
            const float totalGate = (neutGate + lugGate) * spinGate * rpmGate;

            rollPeakAcT = std::max(rollPeakAcT, std::abs(acT));
            if (rollCooldown > 0.0f) rollCooldown -= static_cast<float>(DT48);
            bool zeroCross = (prevAcT * acT <= 0.0f) && (rollPeakAcT > 2.5f);
            if (totalGate > 0.01f && rollCooldown <= 0.0f && zeroCross) {
                float jitterAmp = 0.65f + 0.70f * std::abs(randSigned());
                float refScale = std::clamp(rollPeakAcT / std::max(gb.torqueRefDriveNm * 0.08f, 3.0f), 0.45f, 1.45f);
                rollCurAmp = gb.rolloverGain * hbMult * surgeBoost * totalGate * jitterAmp * refScale * 3.0f;
                pulseRoll.trigger(2.5f, std::min(rollCurAmp, 1.15f));
                // Stochastic oil-film backlash bounce spacing (~10..20 ms) prevents buzzing rattle & FFT spurs
                rollCooldown = 0.010f + 0.010f * std::abs(randSigned());
                rollPeakAcT = 0.0f;
            }
            prevAcT = acT;

            // Subtle dry twin-plate floater chatter (F7 Hellcat, F8 SVJ) — loudest at partial clutch slip
            float floatExc = 0.0f;
            if (gb.hasDryTwinPlate && gb.floaterChatterGain > 0.0001f && rpm < 2100.0 && clutchActual > 0.25) {
                if (floatCooldown > 0.0f) floatCooldown -= static_cast<float>(DT48);
                if (floatCooldown <= 0.0f) {
                    float slipWindow = 1.0f - std::abs(static_cast<float>(clutchActual) - 0.58f) * 1.6f;
                    float cluWeight = 0.18f + 0.82f * std::clamp(slipWindow, 0.0f, 1.0f);
                    float fGate = std::clamp(static_cast<float>((2100.0 - rpm) / 700.0), 0.0f, 1.0f);
                    floatExc = gb.floaterChatterGain * cluWeight * fGate * (0.6f + 0.8f * randSigned()) * 2.2f;
                    floatCooldown = 0.0055f + 0.0050f * std::abs(randSigned());
                }
            }

            float pRoll = pulseRoll.step();
            if (pRoll != 0.0f || floatExc != 0.0f ||
                !rollMode[0].isSilent() || !rollMode[1].isSilent() ||
                !rollMode[2].isSilent() || !rollMode[3].isSilent()) {
                float rDrive = pRoll * (0.72f + 0.45f * randSigned());
                rollOut = rollMode[0].step(rDrive * gb.rollW[0])
                        + rollMode[1].step((rDrive + floatExc) * gb.rollW[1])
                        + rollMode[2].step((rDrive + 0.8f * floatExc) * gb.rollW[2])
                        + rollMode[3].step(rDrive * gb.rollW[3]);
                rollOut = rollOut / (1.0f + 0.85f * std::abs(rollOut));
            }
        } else if (!rollMode[0].isSilent() || !rollMode[1].isSilent() ||
                   !rollMode[2].isSilent() || !rollMode[3].isSilent()) {
            rollOut = rollMode[0].step(0.0f) + rollMode[1].step(0.0f)
                    + rollMode[2].step(0.0f) + rollMode[3].step(0.0f);
        }
        lastRolloverOut = rollOut;
        gearUnderMono += rollOut;

        // --------------------------------------------------------------------
        // T6: DRIVELINE BACKLASH DEADBAND & TORQUE-REVERSAL THUD
        // --------------------------------------------------------------------
        if (lashDebounce > 0.0f) lashDebounce = std::max(0.0f, lashDebounce - static_cast<float>(DT48));
        if (inGear && engage > 0.15) {
            tLashSmooth += (static_cast<float>(clutchSlipTorque) - tLashSmooth) * static_cast<float>(DT48 / 0.003);
            double tEff = 0.0;
            if (tLashSmooth > gb.lashDeadzoneNm)       tEff = static_cast<double>(tLashSmooth) - gb.lashDeadzoneNm;
            else if (tLashSmooth < -gb.lashDeadzoneNm) tEff = static_cast<double>(tLashSmooth) + gb.lashDeadzoneNm;

            double accel = (tEff / std::max(static_cast<double>(gb.torqueRefDriveNm), 5.0)) * 380.0;
            lashVel = (lashVel + accel * DT48) * 0.9992;
            lashAngle += lashVel * DT48;

            const double thetaMax = std::max(gb.lashDeadbandRad, 0.004);
            if (lashAngle >= thetaMax) {
                lashAngle = thetaMax;
                if (lashSide != +1 && lashVel > 0.30 && lashDebounce <= 0.0f) {
                    fireLashImpact(cfg, lashVel, highBoostMode, vehicleSpeed);
                    lashDebounce = 0.048f;
                }
                lashSide = +1;
                lashVel = 0.0;
            } else if (lashAngle <= -thetaMax) {
                lashAngle = -thetaMax;
                if (lashSide != -1 && lashVel < -0.30 && lashDebounce <= 0.0f) {
                    fireLashImpact(cfg, -lashVel, highBoostMode, vehicleSpeed);
                    lashDebounce = 0.048f;
                }
                lashSide = -1;
                lashVel = 0.0;
            }
        } else {
            lashVel *= 0.99;
            tLashSmooth *= 0.995f;
        }

        float lashOut = 0.0f;
        {
            float pLash = pulseLash.step();
            if (pLash != 0.0f || !lashModeLo.isSilent() || !lashModeHi.isSilent()) {
                float dLo = pLash * (2.40f + 0.55f * randSigned());
                float dHi = pLash * lashHiCurFrac * (1.20f + 1.40f * randSigned());
                lashOut = lashModeLo.step(dLo) + lashModeHi.step(dHi);
                lashOut = lashOut / (1.0f + 0.65f * std::abs(lashOut));
            }
        }

        // --------------------------------------------------------------------
        // HOUSING RADIATION LP2 FILTERING & AMPLITUDE-ONLY STEREO PANNING
        // (Preserves +1.0 sub-bus stereo correlation — zero phase cancellation!)
        // --------------------------------------------------------------------
        float gearSum = gearUnderMono + bikePrimMono;
        float gearFilt = (gearSum != 0.0f || lpActive(gearCaseLp)) ? gearCaseLp.step(gearSum) : 0.0f;
        float diffFilt = (diffChainMono != 0.0f || lpActive(diffCaseLp)) ? diffCaseLp.step(diffChainMono) : 0.0f;
        float tunnelFilt = (tunnelMono != 0.0f || lpActive(tunnelCaseLp)) ? tunnelCaseLp.step(tunnelMono) : 0.0f;

        // Motorcycles: subtle RHS primary bias (0.45L/0.55R) and LHS chain/foot-shifter bias (0.56L/0.44R)
        const float pR = gb.primaryPanR;
        const float pL = 1.0f - pR;
        const float cL = gb.chainShiftPanL;
        const float cR = 1.0f - cL;

        out.shiftCabL     = shiftCabMono * (2.0f * cL);
        out.shiftCabR     = shiftCabMono * (2.0f * cR);
        out.gearUnderL    = gearFilt     * (2.0f * pL);
        out.gearUnderR    = gearFilt     * (2.0f * pR);
        out.tunnelBypassL = tunnelFilt   * (2.0f * pL);
        out.tunnelBypassR = tunnelFilt   * (2.0f * pR);
        out.diffChainL    = diffFilt     * (2.0f * cL);
        out.diffChainR    = diffFilt     * (2.0f * cR);
        out.lash          = lashOut;
        return out;
    }
};

} // namespace gt3
