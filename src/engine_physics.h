#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include "engine_spec.h"
#include "mechanical_health.h"
#include "thermodynamics.h"
#include "gas_dynamics_1d.h"
#include "acoustic_convolver.h"
#include "transmission_acoustics.h"
#include "starter_acoustics.h"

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
    NeutralRev   = 5,
    PostRevIdle  = 6,
    LaunchPrep   = 7,
    Launching    = 8,
    Accelerating = 9,
    ShiftUp      = 10,
    TopGearHold  = 11,
    Braking      = 12,
    ShiftDown    = 13,
    Stopping     = 14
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
        if (x == 0.0f && std::abs(y1) < 1e-20f && std::abs(y2) < 1e-20f && x1 == 0.0f && x2 == 0.0f) {
            y1 = y2 = 0.0f;
            return 0.0f;
        }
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
    float cK = 1.0f, cA1 = 0.5f, cA2 = 0.0f, cA3 = 0.0f, cNorm = 1.0f;

    void reset() noexcept { ic1eq = ic2eq = 0.0f; }

    inline void updateBandpassCoeffs(float freqHz, float Q, float fs) noexcept {
        float fc = std::clamp(freqHz, 45.0f, fs * 0.40f);
        float w  = static_cast<float>(PI) * fc / fs;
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
        cNorm = std::sqrt(fs / std::max(static_cast<float>(PI) * fc * cK, 20.0f));
    }

    inline float stepCachedBandpass(float x) noexcept {
        float v3 = x - ic2eq;
        float v1 = cA1 * ic1eq + cA2 * v3;
        float v2 = ic2eq + cA2 * ic1eq + cA3 * v3;
        ic1eq = 2.0f * v1 - ic1eq;
        ic2eq = 2.0f * v2 - ic2eq;
        return cK * v1;
    }

    inline float stepBandpass(float x, float freqHz, float Q, float fs) noexcept {
        updateBandpassCoeffs(freqHz, Q, fs);
        return stepCachedBandpass(x);
    }
};

// True 4th-Order Butterworth Low-Pass (-3.01 dB at cutoff, -24 dB/oct, maximally flat passband!)
struct ButterworthLP4 {
    ButterworthLP2 s1, s2;
    void configure(float cutoffHz, float sampleRate) noexcept {
        s1.configure(cutoffHz, sampleRate, 0.54119610f);
        s2.configure(cutoffHz, sampleRate, 1.30656296f);
    }
    void reset() noexcept { s1.reset(); s2.reset(); }
    inline float step(float x) noexcept { return s2.step(s1.step(x)); }
};

// True 4th-Order Butterworth High-Pass (-3.01 dB at cutoff, -24 dB/oct, maximally flat passband!)
struct ButterworthHP4 {
    ButterworthHP2 s1, s2;
    void configure(float cutoffHz, float sampleRate) noexcept {
        s1.configure(cutoffHz, sampleRate, 0.54119610f);
        s2.configure(cutoffHz, sampleRate, 1.30656296f);
    }
    void reset() noexcept { s1.reset(); s2.reset(); }
    inline float step(float x) noexcept { return s2.step(s1.step(x)); }
};

// Double-precision 2nd-Order Butterworth DC Blocker (6.0 Hz @ 48 kHz)
//   - Zero step-response integral -> kills finite-window DC transient during WOT-to-lift blowdowns
//   - Preserves 11.7 Hz Splendor idle (-0.29 dB) and 10.0 Hz RE650 idle (-0.53 dB)
//   - Double-precision DF2T avoids float32 sub-10 Hz pole quantization limit cycles
struct DcBlockerHP2 {
    double b0 = 1.0, b1 = -2.0, b2 = 1.0;
    double a1 = 0.0, a2 = 0.0;
    double s1 = 0.0, s2 = 0.0;

    void configure(double cutoffHz, double sampleRate) noexcept {
        const double w0 = TWO_PI * cutoffHz / sampleRate;
        const double c = std::cos(w0);
        const double s = std::sin(w0);
        const double alpha = s * 0.7071067811865475; // Q = 1/sqrt(2) -> Butterworth
        const double a0 = 1.0 + alpha;
        b0 =  0.5 * (1.0 + c) / a0;
        b1 = -(1.0 + c)       / a0;
        b2 =  b0;
        a1 = (-2.0 * c)       / a0;
        a2 = (1.0 - alpha)    / a0;
    }

    void reset() noexcept { s1 = s2 = 0.0; }

    inline float step(float xf) noexcept {
        const double x = static_cast<double>(xf);
        const double y = b0 * x + s1;
        s1 = b1 * x - a1 * y + s2;
        s2 = b2 * x - a2 * y;
        return static_cast<float>(y);
    }
};

// 79-Tap Kaiser (beta=9.5) Polyphase Half-Band FIR Decimator (96 kHz -> 48 kHz, 4 channels packed in SSE!)
//   - Passband (0..20.0 kHz): +-0.00016 dB flat!
//   - Stopband (>= 28.0 kHz): -94.70 dB aliasing rejection (replaces +5.29 dB aliasing foldback!)
//   - Only 20 symmetric __m128 FMAs per 48 kHz frame (~0.04% CPU!)
struct alignas(16) PolyphaseHalfBand79x4 {
    static constexpr int M = 20; // 20 symmetric odd-tap pairs => N = 4*M - 1 = 79 taps
    static constexpr int RING = 64; // power of 2 >= 2*M (40)
    alignas(16) float evenBuf[RING][4]{}; // stores sample 0 (even) of each 96 kHz pair
    alignas(16) float oddBuf[RING][4]{};  // stores sample 1 (odd)  of each 96 kHz pair
    int wIdx = 0;

    static constexpr float COEFF[M] = {
         0.317370793f, -0.103315999f,  0.059113349f, -0.039301770f,
         0.027756636f, -0.020101154f,  0.014659835f, -0.010649054f,
         0.007645533f, -0.005391731f,  0.003713925f, -0.002484544f,
         0.001603962f, -0.000991482f,  0.000580811f, -0.000317697f,
         0.000158515f, -0.000069169f,  0.000024008f, -0.000004655f
    };

    void reset() noexcept {
        std::memset(evenBuf, 0, sizeof(evenBuf));
        std::memset(oddBuf, 0, sizeof(oddBuf));
        wIdx = 0;
    }

    inline void decimatePair(
        float exL0, float exR0, float drL0, float drR0,
        float exL1, float exR1, float drL1, float drR1,
        float& outExL, float& outExR, float& outDrL, float& outDrR
    ) noexcept {
        evenBuf[wIdx][0] = exL0; evenBuf[wIdx][1] = exR0; evenBuf[wIdx][2] = drL0; evenBuf[wIdx][3] = drR0;
        oddBuf[wIdx][0]  = exL1; oddBuf[wIdx][1]  = exR1; oddBuf[wIdx][2]  = drL1; oddBuf[wIdx][3]  = drR1;

        // h[39] is measured from even[wIdx]. Its symmetric outer pair
        // is even[wIdx-39] and even[wIdx], never the unwritten next slot.
        const int cIdx = (wIdx - M) & (RING - 1);
#if defined(__SSE__)
        __m128 acc = _mm_mul_ps(_mm_set1_ps(0.5f), _mm_load_ps(oddBuf[cIdx]));
        for (int k = 0; k < M; ++k) {
            int iPos = (cIdx + 1 + k) & (RING - 1);
            int iNeg = (cIdx - k) & (RING - 1);
            __m128 sum = _mm_add_ps(_mm_load_ps(evenBuf[iPos]), _mm_load_ps(evenBuf[iNeg]));
            acc = _mm_add_ps(acc, _mm_mul_ps(_mm_set1_ps(COEFF[k]), sum));
        }
        alignas(16) float res[4];
        _mm_store_ps(res, acc);
        outExL = res[0]; outExR = res[1]; outDrL = res[2]; outDrR = res[3];
#else
        float res[4] = {
            0.5f * oddBuf[cIdx][0], 0.5f * oddBuf[cIdx][1],
            0.5f * oddBuf[cIdx][2], 0.5f * oddBuf[cIdx][3]
        };
        for (int k = 0; k < M; ++k) {
            int iPos = (cIdx + 1 + k) & (RING - 1);
            int iNeg = (cIdx - k) & (RING - 1);
            float c = COEFF[k];
            for (int ch = 0; ch < 4; ++ch) {
                res[ch] += c * (evenBuf[iPos][ch] + evenBuf[iNeg][ch]);
            }
        }
        outExL = res[0]; outExR = res[1]; outDrL = res[2]; outDrR = res[3];
#endif
        wIdx = (wIdx + 1) & (RING - 1);
    }
};

// 2x Oversampled 1st-Order Antiderivative Antialiased (ADAA1) tanh Soft Saturator
//   - F1(x) = ln(cosh(x)) = |x| + ln(0.5 * (1 + exp(-2*|x|))) (100% overflow-free!)
//   - 71-tap Kaiser (beta=9.2) polyphase half-band FIR decimator: exact 1.000000 unity DC gain,
//     +-0.00022 dB passband (0..20 kHz), -92.03 dB stopband >= 28 kHz!
struct AdaaTanh2xStereo {
    float prevInL = 0.0f, prevInR = 0.0f;
    float prevX1L = 0, prevX1R = 0;
    double prevF1L = 0, prevF1R = 0;
    // 71-tap (M=18 symmetric odd-tap pairs) Kaiser half-band decimation state for 2x -> 1x return
    static constexpr int M = 18;
    static constexpr int R = 64;
    static constexpr float COEFF[M] = {
        +0.317215603f, -0.102858390f, +0.058384211f, -0.038348458f,
        +0.026638755f, -0.018884971f, +0.013412322f, -0.009432260f,
        +0.006511908f, -0.004380851f, +0.002850847f, -0.001779831f,
        +0.001055162f, -0.000585708f, +0.000297976f, -0.000133907f,
        +0.000049198f, -0.000011606f
    };
    float eL[R]{}, oL[R]{}, eR[R]{}, oR[R]{};
    int idx = 0;

    void reset() noexcept {
        prevInL = prevInR = prevX1L = prevX1R = 0.0f;
        prevF1L = prevF1R = 0.0;
        std::memset(eL, 0, sizeof(eL)); std::memset(oL, 0, sizeof(oL));
        std::memset(eR, 0, sizeof(eR)); std::memset(oR, 0, sizeof(oR));
        idx = 0;
    }

    static inline double logCoshSafe(float x) noexcept {
        // Preserve guard bits before dividing by adjacent sample differences.
        // The even Taylor series avoids ln(cosh(x)) cancellation near zero.
        double a = std::abs(double(x)), t = a*a;
        if (a <= 0.5)
            return t*(0.5+t*(-1./12+t*(1./45+t*(-17./2520+t*(31./14175+
                t*(-691./935550+t*(10922./42567525-t*929569./10216206000)))))));
        return a + std::log1p(std::exp(-2*a)) - 0.6931471805599453;
    }

    static inline float fastTanh(float x) noexcept {
        float ax = std::abs(x);
        if (ax > 10.0f) return (x >= 0.0f) ? 1.0f : -1.0f;
        float e = static_cast<float>(fastExpNeg(2.0 * static_cast<double>(ax)));
        float t = (1.0f - e) / (1.0f + e);
        return (x >= 0.0f) ? t : -t;
    }

    static inline float stepAdaa1(float x, float& prevX, double& prevF) noexcept {
        double f = logCoshSafe(x);
        float dx = x - prevX;
        float y = (std::abs(dx) > 1.5e-4f) ? static_cast<float>((f - prevF) / dx) : fastTanh(0.5f * (x + prevX));
        prevX = x;
        prevF = f;
        return y;
    }

    inline void process48k(float inL, float inR, float& outL, float& outR) noexcept {
        // 2x upsample via midpoint + exact sample, apply ADAA1 tanh at 96 kHz
        float midL = 0.5f * (prevInL + inL);
        float midR = 0.5f * (prevInR + inR);
        prevInL = inL;
        prevInR = inR;

        float y0L = stepAdaa1(midL, prevX1L, prevF1L);
        float y1L = stepAdaa1(inL,  prevX1L, prevF1L);
        float y0R = stepAdaa1(midR, prevX1R, prevF1R);
        float y1R = stepAdaa1(inR,  prevX1R, prevF1R);

        // 71-tap Kaiser half-band 2:1 decimation back to 48 kHz (-92.03 dB >= 28 kHz, exact 1.000000 DC gain!)
        eL[idx] = y0L; oL[idx] = y1L;
        eR[idx] = y0R; oR[idx] = y1R;
        const int c = (idx - M) & (R - 1);
        float accL = 0.5f * oL[c];
        float accR = 0.5f * oR[c];
        for (int k = 0; k < M; ++k) {
            int p = (c + 1 + k) & (R - 1);
            int n = (c - k) & (R - 1);
            float ck = COEFF[k];
            accL += ck * (eL[p] + eL[n]);
            accR += ck * (eR[p] + eR[n]);
        }
        idx = (idx + 1) & (R - 1);
        outL = accL;
        outR = accR;
    }
};

// Calibrated True-RMS Soft Bus Governor + 2 ms Lookahead Peak Limiter
//   - Wide unpinned gain range [0.10..3.60] -> ZERO floor/ceiling pinning across all 71 scenarios!
//   - Gentle ~2.1:1 RMS leveling preserves authentic Idle < Cruise < WOT dynamic range!
//   - Active exhaust valve aware: closing GT3/Hellcat exhaust valves lowers target cleanly instead of boosting bass/SC +14 dB!
struct AcousticLeveler {
    static constexpr int LOOKAHEAD = 96; // 2.0 ms @ 48 kHz
    static constexpr int DQ_CAP = 128;   // power of 2 > LOOKAHEAD + 2
    float rmsSq = 0.04f;
    float gain = 1.0f;
    float limGain = 1.0f;
    float attackTarget = 1, lastL = 0, lastR = 0;
    uint64_t sampleClock = 0;
    uint64_t dqTick[DQ_CAP]{};
    float dqVal[DQ_CAP]{};
    int dqHead = 0, dqTail = 0;
    float bufL[LOOKAHEAD]{};
    float bufR[LOOKAHEAD]{};
    int wIdx = 0;

    void reset() noexcept {
        rmsSq = 0.04f;
        gain = 1.0f;
        limGain = attackTarget = 1;
        lastL = lastR = 0;
        sampleClock = 0;
        dqHead = dqTail = 0;
        std::memset(bufL, 0, sizeof(bufL));
        std::memset(bufR, 0, sizeof(bufR));
        wIdx = 0;
    }

    // Legacy peak helper kept for compatibility; delegates to calibrated RMS governor
    inline float computeGain(float absSample) noexcept {
        return computeGovernorGain(absSample * absSample, 1.0f, false);
    }

    inline float computeGovernorGain(float sampleSq, float exhaustValveOpen, bool hasActiveExhaust) noexcept {
        // True-RMS slow tracking (~120 ms attack, ~1.8 s release @ 48 kHz -> ZERO wave-grunting or IMD!)
        float alpha = (sampleSq > rmsSq) ? 0.00018f : 0.000014f;
        rmsSq += alpha * (sampleSq - rmsSq);
        float rms = std::sqrt(std::max(rmsSq, 1e-7f));

        // Active-valve target scaling so closing GT3/Hellcat exhaust flaps authentically drops SPL by -6 to -12 dB!
        float valveScale = hasActiveExhaust ? (0.42f + 0.58f * std::clamp(exhaustValveOpen, 0.0f, 1.0f)) : 1.0f;
        float refRms = 0.24f * valveScale;
        // Soft 2.2:1 bus leveling (exponent 0.52 instead of flat 1.0 AGC) preserves true idle->cruise->WOT dynamics!
        float ratio = refRms / std::max(rms, 0.015f);
        float targetGain = std::clamp(static_cast<float>(fastPowPos(ratio, 0.52)), 0.10f, 3.60f);
        gain += 0.00016f * (targetGain - gain);
        return gain;
    }

    inline void applyLookaheadLimiter(float inL, float inR, float& outL, float& outR) noexcept {
        float dL = bufL[wIdx];
        float dR = bufR[wIdx];
        bufL[wIdx] = inL;
        bufR[wIdx] = inR;
        if (++wIdx >= LOOKAHEAD) wIdx = 0;

        float pk = std::max(std::abs(inL), std::abs(inR));
        // Exact sliding-window minimum over the entire LOOKAHEAD delay via O(1) monotonic deque:
        // handles back-to-back peaks cleanly without dropping hold early or over-pumping!
        float slope = std::max(std::abs(inL - lastL), std::abs(inR - lastR));
        lastL = inL; lastR = inR;
        float over = std::max(pk / 0.78f, slope / 0.138f);
        float request = (over > 1.0f) ? (1.0f / over) : 1.0f;

        ++sampleClock;
        while (dqHead != dqTail) {
            int prev = (dqTail - 1) & (DQ_CAP - 1);
            if (dqVal[prev] >= request) dqTail = prev;
            else break;
        }
        dqTick[dqTail] = sampleClock;
        dqVal[dqTail] = request;
        dqTail = (dqTail + 1) & (DQ_CAP - 1);
        while (dqHead != dqTail && dqTick[dqHead] + static_cast<uint64_t>(LOOKAHEAD + 1) <= sampleClock) {
            dqHead = (dqHead + 1) & (DQ_CAP - 1);
        }
        attackTarget = (dqHead != dqTail) ? dqVal[dqHead] : 1.0f;
        limGain += (attackTarget < limGain ? 0.082f : 0.00055f) * (attackTarget - limGain);
        outL = dL * limGain;
        outR = dR * limGain;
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
    MechanicalHealth health{};
    double intakeC{}, catC{}, mufflerC{};
    bool damageEnabled = true;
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
    double secondShaftAngle = 0.0;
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
    uint32_t gearDropSeq = 0; // Monotonic counter incremented when physics pops out or rejects a stripped gear!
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
    bool damageEnabled = true;
    int grindGear = 0;
    EngineId engineId = EngineId::PorscheGT3_992;
    double throttle = 0.0;
    double brake = 0.0;
    double clutch = 0.0;
    int    gear = 0;
    uint32_t gearDropSeq = 0; // Monotonic counter incremented when physics pops out or rejects a stripped gear!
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
    // Optional live environment overrides driven from UI SOUND tab (false preserves direct sim.env in tests!)
    bool   envFromControls = false;
    double envAltitudeM = 0.0;
    double envAmbientTempC = 20.0;
    double envHumidityPct = 50.0;
    double envRoadGradePct = 0.0;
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
    MechanicalHealth health{};
    ModalResonator caseMode, beltMode, toothMode, knockMode, scuffMode, meshMode, tireMode;
    float impactEnv{}, beltEnv{}, toothEnv{}, knockEnv{}, contactSound{};
    double warmFraction = 1, wallTemperature = 515, holdIntegral{}, surgeHead{};
    double biteStrokeStartClutch = 1.0, biteStrokeSec = 0.0, clutchIdleSec = 0.0;
    double knockRetardDeg = 0.0, chargePipeMeanP = 0.0;
    int actualGear{}, lastRequestedGear{};
    uint32_t gearDropSeq{};
    bool grindHeld{}, biteArmed{};
    uint32_t noiseSeed = 1;
    float contactNoise() noexcept {
        noiseSeed ^= noiseSeed << 13;
        noiseSeed ^= noiseSeed >> 17;
        noiseSeed ^= noiseSeed << 5;
        return static_cast<int32_t>(noiseSeed) * 4.656612875e-10f;
    }
    EnvironmentState env{};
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
        double prevUIn = -1.0;    // Exact cam phase tracker for 100%-firing valve lash seating impulse!
        double prevUEx = -1.0;
        double inSeatThresh = 1.0; // Hydraulic/thermal lash micro-dispersion trigger
        double exSeatThresh = 1.0;
        double prevRodSin = 0.0;  // Tracks TDC/BDC piston-slap thrust side reversal!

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
        bool   hasFiredThisCycle = false; // Woschni C2 stays active through entire expansion until EVO!
        bool   isBurbleCycle = false;     // Latched once per cycle at IVC (0% burble misfire!)
        double targetSparkDeg = 700.0;    // Latched once per cycle at IVC
        double cycleAfr = 14.7;           // Latched AFR for exact burned-gas mass conservation
        double sparkAngleDeg = 700.0;
        double burnDurDeg = 42.0;
        double prevXb = 0.0;
        double prevThetaDeg = 0.0;
        double cycleDispersion = 1.0;
        double cycleSparkJitter = 0.0; // Heywood cycle-to-cycle ignition-kernel delay jitter (deg CA)
        double cycleEffJitter = 1.0;   // Heywood zero-mean cycle-to-cycle IMEP COV
        float  prevPrimP1 = 0.0f;      // Previous primary cell-1 pressure for thin-wall dp/dt header bark
        bool   sparkNow = false;
        bool   cutThisCycle = false;
        GasTables::Props lastGp{};
        double heatTransfer = 0;

    };

    std::array<CylinderState, MAX_CYLINDERS> cyl{};

    // Cached per-engine hot-loop invariants (initialized in reset())
    double cachedInertiaGainScale = 1.0;
    float  cachedDispGain = 1.0f;
    float  cachedMechDispScale = 1.0f;
    float  cachedBoreScale = 1.0f;
    float  cachedBdScaleBase = 2.2f;
    float  cachedInvSqrtNCyl = 1.0f;
    float  cachedPrimInvSqrtL = 1.0f;
    float  cachedPrimInvSqrtR = 1.0f;
    int    turbCoeffCounter = 0;
    float  cachedEddyAlpha[2] = { 0.02f, 0.02f };
    float  cachedEddyDrive[2] = { 12.0f, 12.0f };
    float  cachedEddyDepth[2] = { 1.0f, 1.0f };
    // Frame-averaged 48 kHz turbulence & engine-bay impulse state (2x faster + LP4 bounded <6.2 kHz -> 0 ultra/SFM leaks!)
    float  frameBdTurbL = 0.0f, frameBdTurbR = 0.0f;
    float  frameInjExcite = 0.0f;
    float  cabinTurbLpL = 0.0f, cabinTurbLpR = 0.0f;
    float  uTpSmoothL = 0.0f, uTpSmoothR = 0.0f;
    ButterworthLP4 injLp4, beltFricLp4;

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
    double manifoldPressSmoothKpa = -58.0; // Cycle-averaged physical MAP sensor reading (kPa gauge)
    double crankSyncAngleRad = 4.0 * TWO_PI; // 2-rev crank/cam sync gate for realistic cold-start cranking
    double coldStartFlareTimer = 0.0;      // Brief 1.5s post-start cold-idle IACV flare
    bool   wasCrankingCold = false;
    bool   clutchLocked = false;           // Momentum-conserving clutch lockup hysteresis latch
    double clutchActual = 0.0;             // Physical hydraulic/cable clutch pedal actuation slew
    double lastWgOpen = 0.0;               // Live CT12B wastegate bypass position [0..1]
    double lastEgcvFrac = 0.0;             // Live 2JZ-GTE sequential EGCV bank handoff [0..1]
    std::array<double, MAX_CYLINDERS> cylCdTrim{}; // Zero-mean +-1.4% static port flow tolerance

    // Sequential Twin-Turbocharger (Supra 2JZ-GTE: Dual-Shaft CT12B + Greitzer 2-ODE Surge + Physical BOV)
    // & Belt-Driven IHI 2.38L/2.70L Lysholm Twin-Screw Supercharger (Hellcat V8: 3-Pocket Thermodynamic ODE + 1D Air-Catcher!)
    double turboRpm = 14000.0;       // Primary CT12B #1 shaft RPM (or Hellcat male rotor RPM)
    double turboRpm2 = 14000.0;      // Secondary CT12B #2 sequential shaft RPM (Supra 2JZ)
    double prevTurboRpm1 = 14000.0;
    double turboAccelSmooth = 0.0;   // Transient spool acceleration dN/dt for organic whistle emphasis
    double turboBoostPa = 0.0;       // post-intercooler plenum feed gauge pressure (Pa)
    double turboChargeTempK = 298.0; // post-intercooler air temperature (K)
    double secondShaftAngle = 0.0;
    double turboAngleRad = 0.0;
    // Greitzer (1976) 2-ODE Charge-Pipe Surge & Physical Vacuum-Diaphragm BOV State (Supra 2JZ)
    double chargePipeP = 0.0;        // Gauge pressure in charge pipe + IC volume V_p (Pa)
    double compMdot = 0.0;           // Compressor duct mass flow rate (kg/s; negative during surge reversal!)
    double compDpLag = 0.0;          // Unsteady aerodynamic stall-lagged compressor pressure rise (Pa)
    double diaphragmLift = 0;
    double bovMdotLive = 0.0;        // Instantaneous physical vacuum-diaphragm BOV mass flow (kg/s)
    double surgeRevVelLive = 0.0;    // Instantaneous compressor reverse-flow surge velocity (m/s)
    double prevSurgeRevVel = 0.0;
    // 5-Pocket Helical Lysholm Twin-Screw Thermodynamic ODE State (Hellcat V8, 5 lobes/snout rev, V_i = 1.35)
    double scPocketM[5] = { 0.00057, 0.00057, 0.00057, 0.00057, 0.00057 };
    double scPocketT[5] = { 295.0, 295.0, 295.0, 295.0, 295.0 };
    double scPocketP[5] = { 101325.0, 101325.0, 101325.0, 101325.0, 101325.0 };
    float  scDischPulse = 0.0f;      // Real instantaneous discharge-port backflow equalization mass flux (kg/s)
    float  prevScDischPulse = 0.0f;
    float  scMdotBypassLive = 0.0f;  // Real compressible bypass recirculation flow (kg/s)
    float  scInletVelLive = 0.0f;    // Live 92mm cold-air inlet velocity (m/s)
    float  scJitterLp = 0.0f;        // Band-limited aero-turbulence micro-jitter for organic flow texture
    double scBypassOpen = 1.0;       // [0..1] electronic bypass flap (open at idle, slams shut at WOT!)
    double scParasiticTorque = 0.0;  // real belt-driven crankshaft compression work load (Nm, ~80 hp @ 6,200 RPM!)
    float  bovVentLevel = 0.0f;      // [0..1] live BOV / Greitzer surge visual telemetry flash
    bool   overrunArmed = false;     // Physical overrun decel-burble latch (works with smooth pedal lifts!)
    double exhMassFlowSmooth = 0.0;
    int    softCutCounter = 0;       // Staggered cylinder counter for BS6 soft rev limiter (Swift K12N)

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
    bool   dfcoActive = false;       // Real-ECU DFCO hysteresis latch (engages >2.05x idle, resumes ~1.32x idle -> NEVER fires at idle!)
    double revCutTimer = 0.0;
    double overrunBurbleTimer = 0.0;
    double prevThrottleCmd = 0.0;
    double targetIdleRpmLive = 850.0;
    double autoBlipTimer = 0.0;
    double manualAutoBlipTargetRpm = 0.0;
    double shiftGrindTimer = 0.0;
    double shiftSparkCutTimer = 0.0; // Strictly separate from revLimiterCut!
    float  grindPhase = 0.0f;
    int    prevGear = 0;

    // 1:1 Gearbox & Shifting FSM + Transmission Acoustics Engine (48 kHz)
    TransmissionAcoustics tx{};
    bool   manualShiftActive = false;
    int    manualShiftFrom = 0;
    int    manualShiftTo = 0;
    double manualShiftTimer = 0.0;
    double manualShiftDur = 0.0;
    bool   manualShiftSwapped = false;
    bool   manualShiftIsQs = false;
    double manualShiftBlipTarget = 0.0;
    bool   autoShiftSparkFired = false;
    uint64_t simTicksSinceReset = 0;
    int    prevTxGear = 0;
    int    txPendingTargetGear = -1;
    double lastClutchSlipTorque = 0.0;
    double lastInstBrakeT = 0.0;

    // 1:1 Linear DC Back-EMF Starter Physics & 48 kHz Acoustics Engine
    StarterAcoustics starter{};
    double starterArmOmega = 0.0;         // Physical starter armature shaft speed (rad/s)
    bool   starterEngaged = false;        // True while one-way ORC/sprag clutch is locked & driving crank
    bool   prevSolenoidCmd = false;       // Rising-edge detector for S1 engagement clack/tick
    bool   wasStarterDriving = false;     // Falling-edge detector for S3 ORC retraction chirp / spin-down
    bool   starterEngagePending = false;  // Latched 96k -> 48k S1 event flag
    bool   starterSeizedPending = false;  // Latched 96k -> 48k seized-lockout flag
    bool   starterReleasePending = false; // Latched 96k -> 48k S3 retraction/release flag
    bool   lastSolenoidCmd = false;
    float  starterThrowTimer = 0.0f;      // Solenoid throw / relay closure elapsed time (s)
    float  lastStarterLoadFrac = 0.0f;    // Armature current fraction [0..1.35] for 48 kHz acoustics
    float  lastCompLoadFrac = 0.0f;       // Instantaneous compression resisting torque fraction [0..1.25]

    // Dyno Sweep State
    bool   dynoSweepActive = false;
    double dynoSweepStartRpm = 1700.0;
    double dynoSweepRpm = 1800.0;
    double dynoSweepSettleTimer = 0.0;
    double dynoLoadTorque = 0.0;
    double dynoPidInt = 0.0;

    // 1:1 Physics Auto Drive State Machine (Off -> Ign -> Crank -> Idle -> Neutral Revs -> Idle -> Hard Pull -> 4s Vmax Hold -> Heel-Toe Downshifts -> N)
    bool   autoDriveActive = false;
    bool   autoDriveCompleted = false;
    AutoDrivePhase autoDrivePhase = AutoDrivePhase::Idle;
    double autoPhaseTimer = 0.0;
    double autoHoldTargetSpeed = 0.0;
    double autoBlipTargetRpm = 0.0;
    int    autoRevStage = 0;
    double autoRevSubTimer = 0.0;
    bool   autoShiftDone = false;
    double autoThrottle = 0.0;
    double autoBrake = 0.0;
    double autoClutch = 0.0;
    int    autoGear = 0;
    bool   autoIgnition = true;
    bool   autoStarterCrank = false;
    double prevVehicleSpeed = 0.0;
    double vehAccelSmooth = 0.0;

    // Physical Acoustic Pipeline (96 kHz 1D-CFD + 79-tap Polyphase Half-Band FIR -> 48 kHz 100%-Wet Convolver -> 2x OS ADAA1)
    ModalResonator blockModes[3];
    ModalResonator valveModes[2];
    ModalResonator injMode1, injMode2;        // EFI solenoid injector pintle rail resonances (2350 / 5150 Hz)
    ModalResonator beltFricBp;                // Accessory belt / timing-chain broadband friction (1.2-6.2 kHz)
    ButterworthLP4 blkCoverLp, vlvCoverLp;    // Dynamic block & valve-cover acoustic absorption
    ModalResonator scBody1, scBody2, scBody3; // IHI cast-aluminum blower housing modes (1180 / 2380 / 3550 Hz)
    ButterworthLP4 scHousingLp4, scTurbLp4;   // 4th-order (-24 dB/oct) smooth aluminum housing & Mach-turbulence filters
    ModalResonator turboAeroMid;              // CT12B compressor intake aero band-shaping (2.6 kHz Q=0.58)
    ButterworthLP4 turboAeroLp4, bovLp4;      // 4th-order (-24 dB/oct) aero whoosh & BOV LPFs (8.5 / 8.2 kHz)
    DynamicSVF     turboWhistleSvf1, turboWhistleSvf2, turboBpfSvf1; // CT12B #1/#2 shaft + 6-blade BPF SVFs
    DynamicSVF     surgePipeSvf1, surgePipeSvf2, surgeChopSvf;       // 76mm charge-pipe cavities + blade-chop band
    ButterworthLP4 surgeChopLp4;              // 4th-order 8.5 kHz surge LP4
    DynamicSVF     bovStrouhalSvf, bovHiSvf, scBypassSvf;
    AcousticDelayLine<128> fiStereoDelay;     // 42 us physical snout / engine-bay stereo micro-width
    DynamicSVF     blowdownSvfL, blowdownSvfR;// Choked EVO valve-curtain blowdown shear turbulence
    DynamicSVF     rumbleSvfL, rumbleSvfR;    // Low-frequency exit lip-vortex rumble (55-340 Hz)
    DynamicSVF     jetSvfL, jetSvfR;          // Strouhal-tracked Curle/Lighthill exit shear plume
    ButterworthLP4 exhTurbLpL, exhTurbLpR;    // Merged 4th-order 7.2-8.2 kHz exhaust turbulence LP4 (saves 4 biquads/tick!)
    DynamicSVF     inTurbSvfL, inTurbSvfR;    // NA intake throttle-lip & bellmouth shear turbulence
    ButterworthLP4 inTurbLpL, inTurbLpR;      // 4th-order 7.8 kHz NA intake turbulence ceiling
    static constexpr int EDDY_RING = 32;
    float exhJitterBuf[2][EDDY_RING]{};       // 96 kHz Catmull-Rom cubic thermal-eddy micro-jitter ring (pre-FIR!)
    int   exhJitterIdx = 0;
    float eddyLp1[2] = { 0.0f, 0.0f };
    float eddyLp2[2] = { 0.0f, 0.0f };
    float eddyDelayPrev[2] = { 1.5f, 1.5f };
    ButterworthHP2 envHpL, envHpR;            // Tailpipe-diameter-scaled exitFlowEnvelope HP2 (34-80 Hz)
    float dfRadLpL = 0.0f, dfRadLpR = 0.0f;   // Physical small-aperture Levine-Schwinger exit radiation HP1
    float cachedDfRadAlpha = 0.0f;
    ButterworthHP2 headerBarkHpL, headerBarkHpR; // Bandwidth-limited collector/primary thin-wall dp/dt radiation
    ButterworthLP2 headerBarkLpL, headerBarkLpR; // 6.8-9.2 kHz thin-wall dp/dt header bark ceiling
    float prevColP1[2] = { 0.0f, 0.0f };
    ButterworthHP2 itbIntakeHpL, itbIntakeHpR;   // Close-coupled ITB runner induction pulse tap
    ButterworthLP2 itbIntakeLpL, itbIntakeLpR;   // 5.2-7.5 kHz ITB intake ceiling
    ModalResonator plenumShellBp;             // Composite resin plenum wall radiation for quiet central-TB cars (Swift!)
    float prevPlenumP0 = 0.0f;
    ButterworthHP2 gt3InSideHp;               // 2nd-order diffraction HP2 on dual-bank stereo side (280 Hz F1, 150 Hz F8!)
    ButterworthLP2 cabinDirLpL, cabinDirLpR;  // Car cockpit firewall LP2 on busDir (1.4-2.4 kHz)
    ModalResonator cabinCowlScL, cabinCowlScR;// Hellcat 1.1-3.2 kHz cowl/windshield supercharger shelf
    float floorpanLp = 0.0f;                  // Car cockpit 140 Hz floorpan/trunk bass shelf
    float mufPMean = 0.0f;
    float vlvPulseL = 0.0f, vlvPulseR = 0.0f; // Finite 0.22 ms valvetrain contact-pulse envelope
    PolyphaseHalfBand79x4 decimator;          // 79-tap Kaiser -94.7 dB 96->48 kHz polyphase half-band decimator!
    PhysicalAcousticConvolver convolver;
    AcousticLeveler leveler;
    AdaaTanh2xStereo adaaSat;
    ButterworthLP4 antiImagingL, antiImagingR; // 15.6 kHz post-ADAA ultrasonic rolloff
    DcBlockerHP2 dcBlockL, dcBlockR;          // 2nd-order 6.0 Hz Butterworth double-precision DC blocker
    float cabinLpL = 0.0f, cabinLpR = 0.0f;
    uint32_t rngState = 0x99267301u;

    // Live Telemetry Trace Buffers
    std::array<float, TelemetrySnapshot::TRACE_BINS> pvVolCC{};
    std::array<float, TelemetrySnapshot::TRACE_BINS> pvPressBar{};
    std::array<std::array<float, TelemetrySnapshot::TRACE_BINS>, MAX_CYLINDERS> pThetaBar{};
    std::array<float, TelemetrySnapshot::DYNO_BINS> dynoTorqueNm{};
    std::array<float, TelemetrySnapshot::DYNO_BINS> dynoPowerPS{};
    std::array<uint8_t, TelemetrySnapshot::DYNO_BINS> dynoValid{};
    std::array<double, TelemetrySnapshot::DYNO_BINS> dynoSumT{};
    std::array<double, TelemetrySnapshot::DYNO_BINS> dynoSumPS{};
    std::array<uint32_t, TelemetrySnapshot::DYNO_BINS> dynoCount{};

    inline double effectiveRedlineRpm(const SimControls& ctrl) const noexcept {
        return (ctrl.highBoostMode && cfg.redlineRpmHigh > 0.0) ? cfg.redlineRpmHigh : cfg.redlineRpm;
    }
    inline double effectiveRevCutRpm(const SimControls& ctrl) const noexcept {
        return (ctrl.highBoostMode && cfg.revLimitCutRpmHigh > 0.0) ? cfg.revLimitCutRpmHigh : cfg.revLimitCutRpm;
    }
    inline double effectiveRevResumeRpm(const SimControls& ctrl) const noexcept {
        return (ctrl.highBoostMode && cfg.revLimitResumeRpmHigh > 0.0) ? cfg.revLimitResumeRpmHigh : cfg.revLimitResumeRpm;
    }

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
        dynoSumT.fill(0.0);
        dynoSumPS.fill(0.0);
        dynoCount.fill(0);
    }

    void selectEngine(EngineId id, bool startRunning = true) {
        cfg = makeEngineConfig(id);
        reset(startRunning);
    }

    void reset(bool startRunning = true) {
        pipes.init(cfg, env, startRunning);
        const float pAmbF = static_cast<float>(env.ambientPressurePa());
        const float tAmbF = static_cast<float>(env.ambientTempK);
        crankAngle = 0.0;
        omega = startRunning ? (cfg.idleRpm * TWO_PI / 60.0) : 0.0;
        health.reset(cfg, env.ambientTempK-273.15, startRunning, omega);
        warmFraction = startRunning ? 1.0 : 0.0;
        wallTemperature = health.wallK(cfg);
        holdIntegral = surgeHead = 0;
        biteStrokeStartClutch = 1.0;
        biteStrokeSec = clutchIdleSec = 0.0;
        knockRetardDeg = chargePipeMeanP = 0.0;
        actualGear = lastRequestedGear = 0;
        grindHeld = biteArmed = false;
        impactEnv = beltEnv = toothEnv = knockEnv = contactSound = 0;
        rngState = 0x99267301u;
        noiseSeed = 1;
        caseMode.configure(cfg.blockFreqs[0], 6, SIM_RATE_HZ);
        beltMode.configure(2850, 9, SIM_RATE_HZ);
        toothMode.configure(1650, 8, SIM_RATE_HZ);
        meshMode.configure(2300, 4, SIM_RATE_HZ);
        knockMode.configure(float(1.841*950/(PI*cfg.bore)), 12, SIM_RATE_HZ);
        scuffMode.configure(680, 5, SIM_RATE_HZ);
        tireMode.configure(1080, 4, SIM_RATE_HZ);
        tireMode.reset();
        caseMode.reset(); beltMode.reset(); toothMode.reset();
        meshMode.reset(); knockMode.reset(); scuffMode.reset();
        imepSmoothBar = fmepSmoothBar = veSmooth = 0;
        afrSmooth = 14.7; peakPSmoothBar = 1;
        avgExhTempK = startRunning ? 550 : env.ambientTempK;
        varioCamInDeg = varioCamExDeg = prevThrottleCmd = 0;
        sparkAdvanceDeg = 14;
        resFlap1Open = resFlap2Open = 0;
        dynoSweepRpm = 1800;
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
        targetIdleRpmLive = cfg.idleRpm;
        rpmRevSmooth = prevRpm;
        rpmFastSmooth = prevRpm;
        rpmIdleSmooth = prevRpm;
        rpmDotSmooth = 0.0;
        rpmDotIdleSmooth = 0.0;
        crankSyncAngleRad = startRunning ? (4.0 * TWO_PI) : 0.0;
        coldStartFlareTimer = 0.0;
        wasCrankingCold = !startRunning;
        clutchLocked = false;
        clutchActual = 0.0;
        lastWgOpen = 0.0;
        lastEgcvFrac = 0.0;
        {
            double trimMean = 0.0;
            cylCdTrim.fill(1.0);
            for (int i = 0; i < cfg.numCylinders; ++i) {
                double d = (cfg.numCylinders > 1) ? (0.014 * std::sin(i * 2.39996)) : 0.0;
                cylCdTrim[i] = d;
                trimMean += d;
            }
            trimMean /= std::max(cfg.numCylinders, 1);
            for (int i = 0; i < cfg.numCylinders; ++i) cylCdTrim[i] = 1.0 + (cylCdTrim[i] - trimMean);
        }
        manifoldPressSmoothKpa = startRunning ? (cfg.isITB ? -58.0 : -72.0) : 0.0;
        exhaustValveOpen = cfg.hasActiveExhaust ? 1.0f : cfg.fixedExhaustValveOpen;
        if (startRunning) {
            if (cfg.isITB) {
                for (int i = 0; i < cfg.numCylinders; ++i) {
                    for (int k = 0; k < 4; ++k) pipes.intakeRunners[i].p[k] = -58000.0f;
                    pipes.intakeRunners[i].updateGasProperties(1.395f, 287.5f, pAmbF);
                }
            } else {
                float vacInit = std::min(79500.0f, pAmbF * 0.785f);
                for (int b = 0; b < 2; ++b) {
                    pipes.plenumP[b] = -vacInit;
                    pipes.plenumT[b] = tAmbF + 5.0f;
                    pipes.plenumRho[b] = std::max(6000.0f, pAmbF - vacInit) / (287.5f * pipes.plenumT[b]);
                }
                for (int i = 0; i < cfg.numCylinders; ++i) {
                    for (int k = 0; k < 16; ++k) pipes.intakeRunners[i].p[k] = -vacInit;
                    pipes.intakeRunners[i].updateGasProperties(1.395f, 287.5f, pAmbF);
                }
            }
        }
        revLimiterCut = false;
        dfcoActive = false;
        revCutTimer = 0.0;
        softCutCounter = 0;
        overrunBurbleTimer = 0.0;
        autoBlipTimer = 0.0;
        manualAutoBlipTargetRpm = 0.0;
        shiftGrindTimer = 0.0;
        shiftSparkCutTimer = 0.0;
        grindPhase = 0.0f;
        prevGear = 0;
        manualShiftActive = false;
        manualShiftFrom = manualShiftTo = 0;
        manualShiftTimer = manualShiftDur = 0.0;
        manualShiftSwapped = manualShiftIsQs = false;
        manualShiftBlipTarget = 0.0;
        autoShiftSparkFired = false;
        simTicksSinceReset = 0;
        prevTxGear = 0;
        txPendingTargetGear = -1;
        lastClutchSlipTorque = 0.0;
        lastInstBrakeT = 0.0;
        tx.reset(cfg, startRunning, omega);
        starterArmOmega = 0.0;
        starterEngaged = false;
        prevSolenoidCmd = false;
        wasStarterDriving = false;
        starterEngagePending = false;
        starterSeizedPending = false;
        starterReleasePending = false;
        lastSolenoidCmd = false;
        starterThrowTimer = 0.0f;
        lastStarterLoadFrac = 0.0f;
        lastCompLoadFrac = 0.0f;
        starter.reset(cfg.starter);
        dynoSweepActive = false;
        dynoSweepStartRpm = 1700.0;
        dynoSweepSettleTimer = 0.0;
        dynoLoadTorque = 0.0;
        dynoPidInt = 0.0;

        autoDriveActive = false;
        autoDriveCompleted = false;
        autoDrivePhase = AutoDrivePhase::Idle;
        autoPhaseTimer = 0.0;
        autoHoldTargetSpeed = 0.0;
        autoBlipTargetRpm = 0.0;
        autoRevStage = 0;
        autoRevSubTimer = 0.0;
        autoShiftDone = false;
        autoThrottle = 0.0;
        autoBrake = 0.0;
        autoClutch = 0.0;
        autoGear = 0;
        autoIgnition = startRunning;
        autoStarterCrank = false;
        prevVehicleSpeed = 0.0;
        vehAccelSmooth = 0.0;

        turboRpm = cfg.hasTurbo && startRunning ? 14000.0 : (cfg.hasSupercharger && startRunning ? cfg.idleRpm * cfg.scPulleyRatioStock : 0.0);
        turboRpm2 = cfg.hasTurbo && startRunning ? 14000.0 : 0.0;
        prevTurboRpm1 = turboRpm;
        turboAccelSmooth = 0.0;
        turboBoostPa = 0.0;
        turboChargeTempK = startRunning ? (env.ambientTempK + 5.0) : env.ambientTempK;
        secondShaftAngle = turboAngleRad = 0.0;
        chargePipeP = 0.0;
        compMdot = 0.0;
        compDpLag = diaphragmLift = 0.0;
        bovMdotLive = 0.0;
        surgeRevVelLive = 0.0;
        prevSurgeRevVel = 0.0;
        double vPkt0 = (cfg.scDispPerRev > 0.0 ? cfg.scDispPerRev : 0.00238) / 5.0;
        double pAmbD = env.ambientPressurePa();
        double mPkt0 = pAmbD * vPkt0 / (287.5 * turboChargeTempK);
        for (int k = 0; k < 5; ++k) {
            scPocketM[k] = mPkt0;
            scPocketT[k] = turboChargeTempK;
            scPocketP[k] = pAmbD;
        }
        scDischPulse = 0.0f;
        prevScDischPulse = 0.0f;
        scMdotBypassLive = 0.0f;
        scInletVelLive = 0.0f;
        scJitterLp = 0.0f;
        scBypassOpen = 1.0;
        scParasiticTorque = 0.0;
        bovVentLevel = 0.0f;
        overrunArmed = false;
        exhMassFlowSmooth = 0.0;
        cachedInertiaGainScale = std::clamp(std::sqrt(cfg.engineInertia / 0.12), 0.42, 1.0);
        // Smooth, cliff-free displacement scaling (no 450 cc cliff on RE650, >= 1.0 on 6.2L Hellcat V8!)
        cachedDispGain = static_cast<float>(std::clamp(
            std::pow(0.0040 / std::max(cfg.displacementTotal, 0.00008), 0.42), 1.00, 4.80
        ));
        cachedMechDispScale = std::sqrt(cachedDispGain);
        cachedInvSqrtNCyl = 1.0f / std::sqrt(static_cast<float>(std::max(cfg.numCylinders, 1)));
        cachedBoreScale = static_cast<float>(std::sqrt(cfg.pistonArea / 0.00817)) * cachedInvSqrtNCyl;
        float bdBankNorm = cfg.dualBankExhaust ? (1.0f / std::sqrt(std::max(static_cast<float>(cfg.numCylinders) * 0.5f, 1.0f) / 3.0f)) : 1.0f;
        cachedBdScaleBase = 5.40f * cachedDispGain * bdBankNorm;
        int pcL = 0, pcR = 0;
        for (int i = 0; i < cfg.numCylinders; ++i) {
            if (cfg.cylBank[i] == 0) ++pcL; else ++pcR;
        }
        cachedPrimInvSqrtL = (pcL > 0) ? (1.0f / std::sqrt(static_cast<float>(pcL))) : 0.0f;
        cachedPrimInvSqrtR = (pcR > 0) ? (1.0f / std::sqrt(static_cast<float>(pcR))) : cachedPrimInvSqrtL;
        turbCoeffCounter = 0;
        cachedEddyAlpha[0] = cachedEddyAlpha[1] = 0.002f;
        cachedEddyDrive[0] = cachedEddyDrive[1] = std::sqrt(3.0f / 0.002f);
        cachedEddyDepth[0] = cachedEddyDepth[1] = std::min(cfg.eddyJitterMs, 0.055f) * 96.0f * 0.08f;
        {
            double trimMean = 0.0;
            cylCdTrim.fill(1.0);
            for (int i = 0; i < cfg.numCylinders; ++i) {
                double d = (cfg.numCylinders > 1) ? (0.014 * std::sin(i * 2.39996)) : 0.0;
                cylCdTrim[i] = d;
                trimMean += d;
            }
            trimMean /= std::max(cfg.numCylinders, 1);
            for (int i = 0; i < cfg.numCylinders; ++i) cylCdTrim[i] = 1.0 + (cylCdTrim[i] - trimMean);
        }
        clearDyno();

        for (int i = 0; i < MAX_CYLINDERS; ++i) {
            double thetaDeg = wrap720(-cfg.firingOffsetDeg[i]);
            auto kin = computeKinematics(cfg, thetaDeg * DEG2RAD);
            auto& c = cyl[i];
            c = CylinderState{};
            c.T = startRunning ? 520.0 : env.ambientTempK;
            c.P = pAmbD;
            c.prevP = c.P;
            auto gp = gas.eval(c.T, 0.2);
            c.m = c.P * kin.volume / (gp.R * c.T);
            c.mBurned = c.m * 0.15;
            c.mFuel = (thetaDeg > 540.0 || thetaDeg < 15.0) && startRunning
                    ? (c.m / (PhysicalConstants::STOICH_AFR + 1.0)) : 0.0;
            c.fuelCycleMass = c.mFuel;
            c.prevThetaDeg = thetaDeg;
            c.prevRodSin = kin.rodAngleSin;
            c.P_ivc = c.P; c.T_ivc = c.T; c.V_ivc = kin.volume;
            c.fuelInjected = (c.mFuel > 0.0);
            c.combDone = (thetaDeg >= 60.0 && thetaDeg < 540.0);
            double xbInit = std::clamp(c.mBurned / std::max(c.m, 1e-7), 0.0, 1.0);
            c.lastGp = gas.eval(c.T, xbInit);
            c.prevPrimP1 = pipes.exhPrimaries[i].p[1];
            c.inSeatThresh = 1.0;
            c.exSeatThresh = 1.0;
        }

        // Realistic damped structural modal frequencies (lower valvetrain Q kills 36x/42x comb inversion!)
        blockModes[0].configure(cfg.blockFreqs[0], 2.4f, static_cast<float>(SIM_RATE_HZ));
        blockModes[1].configure(cfg.blockFreqs[1], 3.0f, static_cast<float>(SIM_RATE_HZ));
        blockModes[2].configure(cfg.blockFreqs[2], 3.5f, static_cast<float>(SIM_RATE_HZ));
        valveModes[0].configure(cfg.valveFreqs[0], 1.7f, static_cast<float>(SIM_RATE_HZ));
        valveModes[1].configure(cfg.valveFreqs[1], 2.1f, static_cast<float>(SIM_RATE_HZ));
        injMode1.configure(2350.0f, 2.2f, static_cast<float>(AUDIO_RATE_HZ));
        injMode2.configure(5150.0f, 2.4f, static_cast<float>(AUDIO_RATE_HZ));
        beltFricBp.configure(2400.0f, 0.72f, static_cast<float>(AUDIO_RATE_HZ));
        injLp4.configure(6000.0f, static_cast<float>(AUDIO_RATE_HZ));
        beltFricLp4.configure(5400.0f, static_cast<float>(AUDIO_RATE_HZ));
        for (auto& m : blockModes) m.reset();
        for (auto& m : valveModes) m.reset();
        injMode1.reset(); injMode2.reset(); beltFricBp.reset();
        injLp4.reset(); beltFricLp4.reset();
        float blkLpHz = std::max(3800.0f, cfg.blockFreqs[2] * (cfg.isMotorcycle ? 1.65f : 1.30f));
        blkCoverLp.configure(std::min(blkLpHz, 7400.0f), static_cast<float>(SIM_RATE_HZ));
        vlvCoverLp.configure(6800.0f, static_cast<float>(SIM_RATE_HZ));
        blkCoverLp.reset();
        vlvCoverLp.reset();
        vlvPulseL = vlvPulseR = 0.0f;

        // Physics-driven forced-induction acoustic cavities & 4th-order (-24 dB/oct) aero filters
        scBody1.configure(1180.0f, 1.70f, static_cast<float>(SIM_RATE_HZ));
        scBody2.configure(2380.0f, 1.90f, static_cast<float>(SIM_RATE_HZ));
        scBody3.configure(3550.0f, 1.60f, static_cast<float>(SIM_RATE_HZ));
        scHousingLp4.configure(7400.0f, static_cast<float>(SIM_RATE_HZ));
        scTurbLp4.configure(6600.0f, static_cast<float>(SIM_RATE_HZ));
        turboAeroMid.configure(2500.0f, 0.58f, static_cast<float>(SIM_RATE_HZ));
        turboAeroLp4.configure(7400.0f, static_cast<float>(SIM_RATE_HZ));
        bovLp4.configure(7200.0f, static_cast<float>(SIM_RATE_HZ));
        surgeChopLp4.configure(6000.0f, static_cast<float>(SIM_RATE_HZ));
        scBody1.reset(); scBody2.reset(); scBody3.reset(); scHousingLp4.reset(); scTurbLp4.reset();
        turboAeroMid.reset(); turboAeroLp4.reset(); bovLp4.reset(); surgeChopLp4.reset();
        turboWhistleSvf1.reset(); turboWhistleSvf2.reset(); turboBpfSvf1.reset();
        surgePipeSvf1.reset(); surgePipeSvf2.reset(); surgeChopSvf.reset();
        bovStrouhalSvf.reset(); bovHiSvf.reset(); scBypassSvf.reset();
        fiStereoDelay.reset();

        // Dual-stage aeroacoustic turbulence (evaluated at 48 kHz, LP4-bounded 7.2-8.2 kHz -> 0 aliasing, 2x faster!)
        blowdownSvfL.reset(); blowdownSvfR.reset();
        blowdownSvfL.updateBandpassCoeffs(1800.0f, 0.62f, static_cast<float>(AUDIO_RATE_HZ));
        blowdownSvfR.updateBandpassCoeffs(1800.0f, 0.62f, static_cast<float>(AUDIO_RATE_HZ));
        rumbleSvfL.reset(); rumbleSvfR.reset();
        rumbleSvfL.updateBandpassCoeffs(120.0f, 0.72f, static_cast<float>(AUDIO_RATE_HZ));
        rumbleSvfR.updateBandpassCoeffs(120.0f, 0.72f, static_cast<float>(AUDIO_RATE_HZ));
        jetSvfL.reset(); jetSvfR.reset();
        jetSvfL.updateBandpassCoeffs(1200.0f, 0.58f, static_cast<float>(AUDIO_RATE_HZ));
        jetSvfR.updateBandpassCoeffs(1200.0f, 0.58f, static_cast<float>(AUDIO_RATE_HZ));
        float exhTurbLpHz = (cfg.id == EngineId::MarutiSwift_K12N || cfg.id == EngineId::HeroSplendor_100) ? 6200.0f : 7200.0f;
        exhTurbLpL.configure(exhTurbLpHz, static_cast<float>(AUDIO_RATE_HZ));
        exhTurbLpR.configure(exhTurbLpHz, static_cast<float>(AUDIO_RATE_HZ));
        exhTurbLpL.reset(); exhTurbLpR.reset();
        inTurbSvfL.reset(); inTurbSvfR.reset();
        inTurbSvfL.updateBandpassCoeffs(1000.0f, 0.65f, static_cast<float>(AUDIO_RATE_HZ));
        inTurbSvfR.updateBandpassCoeffs(1000.0f, 0.65f, static_cast<float>(AUDIO_RATE_HZ));
        inTurbLpL.configure(6600.0f, static_cast<float>(AUDIO_RATE_HZ));
        inTurbLpR.configure(6600.0f, static_cast<float>(AUDIO_RATE_HZ));
        inTurbLpL.reset(); inTurbLpR.reset();
        scBypassSvf.updateBandpassCoeffs(1200.0f, 0.85f, static_cast<float>(SIM_RATE_HZ));
        frameBdTurbL = frameBdTurbR = 0.0f;
        frameInjExcite = 0.0f;
        cabinTurbLpL = cabinTurbLpR = 0.0f;
        uTpSmoothL = uTpSmoothR = 0.0f;
        std::memset(exhJitterBuf, 0, sizeof(exhJitterBuf));
        exhJitterIdx = 0;
        eddyLp1[0] = eddyLp1[1] = 0.0f;
        eddyLp2[0] = eddyLp2[1] = 0.0f;
        eddyDelayPrev[0] = eddyDelayPrev[1] = 1.5f;

        // Pipe-diameter-scaled exitFlowEnvelope HP2 (34-80 Hz) + physical small-aperture exit radiation HP1
        float fEnvHp = std::clamp(52.0f * std::sqrt(0.045f / std::max(static_cast<float>(cfg.exhTailpipeDiam), 0.018f)), 34.0f, 80.0f);
        if (cfg.id == EngineId::HeroSplendor_100) fEnvHp = 80.0f;
        else if (cfg.id == EngineId::RoyalEnfield_650) fEnvHp = 74.0f;
        else if (cfg.id == EngineId::SuzukiHayabusa_G3) fEnvHp = 58.0f;
        else if (cfg.id == EngineId::DodgeHellcat_62V8) fEnvHp = 54.0f;
        envHpL.configure(fEnvHp, static_cast<float>(SIM_RATE_HZ));
        envHpR.configure(fEnvHp, static_cast<float>(SIM_RATE_HZ));
        envHpL.reset(); envHpR.reset();
        float fDfRad = (cfg.id == EngineId::HeroSplendor_100)  ? 145.0f
                     : (cfg.id == EngineId::RoyalEnfield_650)  ? 95.0f
                     : (cfg.id == EngineId::SuzukiHayabusa_G3) ? 58.0f
                     : (cfg.id == EngineId::DodgeHellcat_62V8) ? 58.0f : 0.0f;
        cachedDfRadAlpha = (fDfRad > 0.0f) ? static_cast<float>(TWO_PI * fDfRad * DT) : 0.0f;
        dfRadLpL = dfRadLpR = 0.0f;

        float barkHpHz = (cfg.id == EngineId::PorscheGT3_992) ? 620.0f : 850.0f;
        headerBarkHpL.configure(barkHpHz, static_cast<float>(SIM_RATE_HZ));
        headerBarkHpR.configure(barkHpHz, static_cast<float>(SIM_RATE_HZ));
        float barkLpHz = (cfg.id == EngineId::PorscheGT3_992 || cfg.id == EngineId::LamborghiniAventador_SVJ) ? 8400.0f
                       : (cfg.id == EngineId::MarutiSwift_K12N || cfg.id == EngineId::HeroSplendor_100) ? 6200.0f : 7600.0f;
        headerBarkLpL.configure(barkLpHz, static_cast<float>(SIM_RATE_HZ));
        headerBarkLpR.configure(barkLpHz, static_cast<float>(SIM_RATE_HZ));
        headerBarkHpL.reset(); headerBarkHpR.reset();
        headerBarkLpL.reset(); headerBarkLpR.reset();
        prevColP1[0] = pipes.exhCollectors[0].p[1];
        prevColP1[1] = pipes.exhCollectors[1].p[1];

        float itbHpHz = (cfg.id == EngineId::SuzukiHayabusa_G3) ? 420.0f : 260.0f;
        itbIntakeHpL.configure(itbHpHz, static_cast<float>(SIM_RATE_HZ));
        itbIntakeHpR.configure(itbHpHz, static_cast<float>(SIM_RATE_HZ));
        float itbLpHz = (cfg.id == EngineId::SuzukiHayabusa_G3) ? 7500.0f
                      : (cfg.id == EngineId::PorscheGT3_992)    ? 6800.0f : 5200.0f;
        itbIntakeLpL.configure(itbLpHz, static_cast<float>(SIM_RATE_HZ));
        itbIntakeLpR.configure(itbLpHz, static_cast<float>(SIM_RATE_HZ));
        itbIntakeHpL.reset(); itbIntakeHpR.reset();
        itbIntakeLpL.reset(); itbIntakeLpR.reset();

        plenumShellBp.configure(115.0f, 0.65f, static_cast<float>(SIM_RATE_HZ));
        plenumShellBp.reset();
        prevPlenumP0 = pipes.plenumP[0];
        float sideHpHz = (cfg.layout == EngineLayout::V12_60Deg) ? 150.0f : 280.0f;
        gt3InSideHp.configure(sideHpHz, static_cast<float>(SIM_RATE_HZ));
        gt3InSideHp.reset();

        // Car cockpit firewall LP2 on busDir (48 kHz!) + Hellcat cowl SC shelf + floorpan bass shelf
        float cabDirHz = (cfg.id == EngineId::MarutiSwift_K12N)         ? 1650.0f
                       : (cfg.id == EngineId::ToyotaSupra_2JZ)          ? 2200.0f
                       : (cfg.id == EngineId::DodgeHellcat_62V8)        ? 1150.0f
                       : (cfg.id == EngineId::PorscheGT3_992)           ? 2850.0f : 640.0f;
        cabinDirLpL.configure(cabDirHz, static_cast<float>(AUDIO_RATE_HZ));
        cabinDirLpR.configure(cabDirHz, static_cast<float>(AUDIO_RATE_HZ));
        cabinDirLpL.reset(); cabinDirLpR.reset();
        cabinCowlScL.configure(2100.0f, 0.85f, static_cast<float>(AUDIO_RATE_HZ));
        cabinCowlScR.configure(2100.0f, 0.85f, static_cast<float>(AUDIO_RATE_HZ));
        cabinCowlScL.reset(); cabinCowlScR.reset();
        floorpanLp = 0.0f;
        mufPMean = 0.5f * (pipes.mufflerP[0] + pipes.mufflerP[1]);

        decimator.reset();
        convolver.initialized = false;
        convolver.configureIfNeeded(cfg.id, MicPosition::RearExhaust, exhaustValveOpen < 0.45f, cfg.isMotorcycle, env);
        convolver.resetHistory();
        leveler.reset();
        adaaSat.reset();
        antiImagingL.configure(15600.0f, AUDIO_RATE_HZ);
        antiImagingR.configure(15600.0f, AUDIO_RATE_HZ);
        antiImagingL.reset(); antiImagingR.reset();
        dcBlockL.configure(6.0, AUDIO_RATE_HZ);
        dcBlockR.configure(6.0, AUDIO_RATE_HZ);
        dcBlockL.reset(); dcBlockR.reset();
        cabinLpL = cabinLpR = 0.0f;

        for (int b = 0; b < TelemetrySnapshot::TRACE_BINS; ++b) {
            auto kin = computeKinematics(cfg, (b * 2.0) * DEG2RAD);
            pvVolCC[b] = static_cast<float>(kin.volume * 1e6);
            pvPressBar[b] = 1.0f;
            for (int c = 0; c < MAX_CYLINDERS; ++c) pThetaBar[c][b] = 1.0f;
        }
    }

    static inline double wrap720(double deg) noexcept {
        if (deg >= 0.0 && deg < 720.0) return deg;
        if (deg >= -720.0 && deg < 0.0) return deg + 720.0;
        if (deg >= 720.0 && deg < 1440.0) return deg - 720.0;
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
            // Ignition ON -> 12V Starter Crank -> Neutral Idle -> Neutral Rev Showcase -> Settle Idle ->
            // Spirited Launch -> Hard Redline Pulls -> Top-Speed Hold -> Heel-Toe Downshifts -> N!
            reset(false);
            autoDriveActive = true;
            autoDriveCompleted = false;
            autoDrivePhase = AutoDrivePhase::ColdOff;
            autoPhaseTimer = 0.0;
            autoRevStage = 0;
            autoRevSubTimer = 0.0;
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
                        tx.triggerIgnitionRelay(); // subtle ignition key / ECU relay tick (never gearbox clunk!)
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
                    if ((autoPhaseTimer >= 0.45 && crankSyncAngleRad >= 2.0 * TWO_PI && rpm >= catchRpm) || autoPhaseTimer >= 3.0) {
                        autoStarterCrank = false;
                        autoDrivePhase = AutoDrivePhase::WarmIdle;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::WarmIdle: {
                    // Stage 4: Settle smoothly at neutral idle (hear cold-start flare decay into true idle!)
                    autoIgnition = true;
                    autoStarterCrank = false;
                    autoGear = 0;
                    autoClutch = 0.0;
                    autoThrottle = 0.0;
                    autoBrake = 0.0;
                    if (autoPhaseTimer >= 2.80) {
                        autoDrivePhase = AutoDrivePhase::NeutralRev;
                        autoPhaseTimer = 0.0;
                        autoRevStage = 0;
                        autoRevSubTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::NeutralRev: {
                    // Stage 5: Two crisp real-driver neutral revs (medium blip + deep 88% redline rev with clean lift-off!)
                    autoIgnition = true;
                    autoStarterCrank = false;
                    autoGear = 0;
                    autoClutch = 0.0;
                    autoBrake = 0.0;
                    autoRevSubTimer += DT;
                    double effRed = effectiveRedlineRpm(effCtrl);
                    double rpmPred = rpm + std::max(0.0, rpmDotSmooth) * 0.028;
                    if (autoRevStage == 0) {
                        // First crisp warm blip (~58% of rev range)
                        double blipTarget = cfg.idleRpm + (effRed - cfg.idleRpm) * 0.58;
                        double ramp = std::clamp(autoRevSubTimer / 0.12, 0.0, 1.0);
                        autoThrottle = 0.72 * ramp;
                        if (rpmPred >= blipTarget || autoRevSubTimer >= 1.25) {
                            autoThrottle = 0.0;
                            autoRevStage = 1;
                            autoRevSubTimer = 0.0;
                        }
                    } else if (autoRevStage == 1) {
                        // First lift-off: listen to overrun / BOV / wind-down until near idle
                        autoThrottle = 0.0;
                        if ((autoRevSubTimer >= 1.05 && rpm <= cfg.idleRpm * 1.48) || autoRevSubTimer >= 2.10) {
                            autoRevStage = 2;
                            autoRevSubTimer = 0.0;
                        }
                    } else if (autoRevStage == 2) {
                        // Second deep spirited rev right toward upper limit (~88-93% redline, ZERO limiter bounce!)
                        double deepTarget = effRed * 0.895;
                        double ramp = std::clamp(autoRevSubTimer / 0.14, 0.0, 1.0);
                        autoThrottle = 0.90 * ramp;
                        if (rpmPred >= deepTarget || autoRevSubTimer >= 1.85) {
                            autoThrottle = 0.0;
                            autoRevStage = 3;
                            autoRevSubTimer = 0.0;
                        }
                    } else {
                        // Final lift-off coast-down back toward neutral idle
                        autoThrottle = 0.0;
                        if ((autoRevSubTimer >= 1.25 && rpm <= cfg.idleRpm * 1.38) || autoRevSubTimer >= 2.60) {
                            autoDrivePhase = AutoDrivePhase::PostRevIdle;
                            autoPhaseTimer = 0.0;
                        }
                    }
                    break;
                }
                case AutoDrivePhase::PostRevIdle: {
                    // Stage 6: Calm steady idle in Neutral right before selecting 1st gear and launching!
                    autoIgnition = true;
                    autoStarterCrank = false;
                    autoGear = 0;
                    autoClutch = 0.0;
                    autoThrottle = 0.0;
                    autoBrake = 0.0;
                    if (autoPhaseTimer >= 1.80) {
                        autoDrivePhase = AutoDrivePhase::LaunchPrep;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::LaunchPrep: {
                    // Stage 7: Clutch in at warm idle, click cleanly into 1st at 0.12s (hear N->1 clunk!), then build launch RPM!
                    autoIgnition = true;
                    autoStarterCrank = false;
                    autoClutch = 1.0;
                    autoBrake = 0.0;
                    if (autoGear == 0 && autoPhaseTimer >= 0.12) {
                        autoGear = 1;
                    }
                    if (autoPhaseTimer < 0.24) {
                        autoThrottle = 0.0;
                    } else {
                        double effRed = effectiveRedlineRpm(effCtrl);
                        double launchRpm = cfg.idleRpm + (effRed - cfg.idleRpm) * 0.42;
                        double err = launchRpm - rpm;
                        autoThrottle = std::clamp(0.22 + err * 0.00050, 0.06, 0.72);
                    }
                    if (autoPhaseTimer >= 0.78 && rpm >= cfg.idleRpm * 1.45) {
                        autoDrivePhase = AutoDrivePhase::Launching;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::Launching: {
                    // Stage 8: Crisp progressive clutch bite release (0.82 -> 0.0 over 0.55s) under strong rising throttle!
                    double frac = std::clamp(autoPhaseTimer / 0.55, 0.0, 1.0);
                    autoClutch = 0.82 * (1.0 - frac);
                    autoBrake = 0.0;
                    autoThrottle = std::clamp(0.68 + 0.32 * frac, 0.68, 1.0);
                    // Anti-stall slip protection for small-inertia bikes / low-displacement cars
                    if (rpm < cfg.idleRpm * 1.55 && vehicleSpeed < 4.5) {
                        autoClutch = std::max(autoClutch, 0.48);
                    }
                    if (autoPhaseTimer >= 0.55) {
                        autoClutch = 0.0;
                        autoThrottle = 1.0;
                        autoDrivePhase = AutoDrivePhase::Accelerating;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::Accelerating: {
                    // Stage 9: Push every gear hard right to the edge of redline & pull top gear deep toward real Vmax!
                    double effRed = effectiveRedlineRpm(effCtrl);
                    autoClutch = 0.0;
                    autoBrake = 0.0;
                    autoThrottle = 1.0;
                    if (autoGear < cfg.numGears) {
                        // Predictive shift right near redline (96.8% with accel lead -> pushes hard with 0.000s limiter cuts!)
                        double leadSec = (autoGear == 1) ? 0.055 : 0.032;
                        bool hitShiftRpm = (rpm + std::max(0.0, rpmDotSmooth) * leadSec >= effRed * 0.968);
                        bool aeroFlatShift = (autoGear >= cfg.numGears - 1 && autoPhaseTimer >= 7.5
                                              && rpm >= effRed * 0.80 && vehAccelSmooth < 0.35);
                        if ((hitShiftRpm || aeroFlatShift) && autoPhaseTimer >= 0.40) {
                            autoDrivePhase = AutoDrivePhase::ShiftUp;
                            autoPhaseTimer = 0.0;
                            autoShiftDone = false;
                            autoShiftSparkFired = false;
                        }
                    } else {
                        // In Top Gear: genuinely push all the way toward real top speed / governor / 94.5% redline!
                        // Require >=0.50s settled & clutchLocked so lightning-fast 50ms ISR/QS shifts don't trip 94.5% before crank syncs!
                        bool hitTopRpm = (autoPhaseTimer >= 0.50 && clutchLocked && rpm >= effRed * 0.945);
                        bool nearGov = (cfg.speedGovernorKmh > 0.0 && vehicleSpeed * 3.6 >= cfg.speedGovernorKmh - 2.0);
                        bool aeroPlateau = (autoPhaseTimer >= 9.0 && vehAccelSmooth < 0.08);
                        if (hitTopRpm || nearGov || aeroPlateau || autoPhaseTimer >= 20.0) {
                            autoHoldTargetSpeed = vehicleSpeed;
                            holdIntegral = 0;
                            autoDrivePhase = AutoDrivePhase::TopGearHold;
                            autoPhaseTimer = 0.0;
                        }
                    }
                    break;
                }
                case AutoDrivePhase::ShiftUp: {
                    // Architecture-adaptive upshift: 52 ms F8 ISR Corsa flat-shift, 50 ms F3 Hayabusa QS, 190-250 ms manuals!
                    autoBrake = 0.0;
                    const double dur = std::max(static_cast<double>(cfg.gearbox.autoShiftUpSec), 0.044);
                    if (cfg.gearbox.hasAutomatedClutch) {
                        // F8 Aventador SVJ 52 ms Graziano ISR Corsa upshift: pinned WOT + 48 ms spark cut + 60-bar tub slam!
                        autoThrottle = 1.0;
                        if (!autoShiftSparkFired) {
                            int fromG = autoGear;
                            int toG = std::min(cfg.numGears, autoGear + 1);
                            shiftSparkCutTimer = cfg.gearbox.shiftCutSec[std::clamp(fromG, 0, 6)];
                            tx.triggerShift(cfg, fromG, toG, vehicleSpeed, finalDrive, health.viscosity);
                            txPendingTargetGear = toG;
                            autoShiftSparkFired = true;
                        }
                        if (autoPhaseTimer < 0.010) {
                            autoClutch = std::clamp(autoPhaseTimer / 0.010, 0.0, 1.0);
                        } else if (autoPhaseTimer < 0.040) {
                            autoClutch = 1.0;
                            if (!autoShiftDone && autoPhaseTimer >= 0.024) {
                                autoGear = std::min(cfg.numGears, autoGear + 1);
                                autoShiftDone = true;
                            }
                        } else {
                            double rel = std::clamp((autoPhaseTimer - 0.040) / std::max(dur - 0.040, 0.008), 0.0, 1.0);
                            autoClutch = 1.0 - rel;
                        }
                    } else if (cfg.gearbox.hasQuickshifter) {
                        // F3 Hayabusa S.I.R.S. quickshifter upshift: pinned WOT + spark cut + 14 ms dog-unload!
                        autoThrottle = 1.0;
                        if (!autoShiftSparkFired) {
                            int fromG = autoGear;
                            int toG = std::min(cfg.numGears, autoGear + 1);
                            shiftSparkCutTimer = cfg.gearbox.shiftCutSec[std::clamp(fromG, 0, 6)];
                            tx.triggerShift(cfg, fromG, toG, vehicleSpeed, finalDrive, health.viscosity);
                            txPendingTargetGear = toG;
                            autoShiftSparkFired = true;
                        }
                        double u = std::clamp(autoPhaseTimer / dur, 0.0, 1.0);
                        autoClutch = (u >= 0.20 && u <= 0.55) ? (0.58 * std::sin(PI * (u - 0.20) / 0.35)) : 0.0;
                        if (!autoShiftDone && u >= 0.30) {
                            autoGear = std::min(cfg.numGears, autoGear + 1);
                            autoShiftDone = true;
                        }
                    } else {
                        // Authentic spirited manual shift (H-pattern cars & manual motorcycles)
                        double t1 = 0.237 * dur;
                        double t2 = 0.568 * dur;
                        if (autoPhaseTimer < t1) {
                            autoThrottle = 0.0;
                            autoClutch = std::clamp(autoPhaseTimer / (0.20 * dur), 0.0, 1.0);
                        } else if (autoPhaseTimer < t2) {
                            autoThrottle = 0.0;
                            autoClutch = 1.0;
                            if (!autoShiftDone) {
                                autoGear = std::min(cfg.numGears, autoGear + 1);
                                autoShiftDone = true;
                            }
                        } else {
                            double rel = std::clamp((autoPhaseTimer - t2) / std::max(dur - t2, 0.02), 0.0, 1.0);
                            autoClutch = 1.0 - rel;
                            autoThrottle = std::clamp(rel * 1.15, 0.0, 1.0);
                        }
                    }
                    if (autoPhaseTimer >= dur) {
                        autoClutch = 0.0;
                        autoThrottle = 1.0;
                        autoDrivePhase = AutoDrivePhase::Accelerating;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::TopGearHold: {
                    // Hold steady at achieved high speed in Max Gear for 4.0 seconds (smooth Vmax hold without limiter chop!)
                    double effRed = effectiveRedlineRpm(effCtrl);
                    autoClutch = 0.0;
                    autoBrake = 0.0;
                    double spdErr = autoHoldTargetSpeed - vehicleSpeed;
                    // Reject individual firing pulses in road speed. Integrate only
                    // inside the actuator limits to avoid a wind-up on the governor.
                    const double rpmCap = std::max(0., (rpmRevSmooth - effRed * 0.948) * 0.0025);
                    double demand = 0.78 + holdIntegral + spdErr * 0.32 - 0.18 * vehAccelSmooth - rpmCap;
                    if ((demand < 1 || spdErr < 0) && (demand > 0.10 || spdErr > 0))
                        holdIntegral = std::clamp(holdIntegral + spdErr * 0.34 * DT, -0.56, 0.28);
                    autoThrottle += (std::clamp(demand, 0.10, 1.) - autoThrottle) * DT / 0.10;
                    if (autoPhaseTimer >= 4.0) {
                        autoThrottle = 0.0;
                        autoDrivePhase = AutoDrivePhase::Braking;
                        autoPhaseTimer = 0.0;
                    }
                    break;
                }
                case AutoDrivePhase::Braking: {
                    // Spirited firm braking (~0.65g) + aggressive heel-toe downshifts high in the powerband (within redline!)
                    double effRed = effectiveRedlineRpm(effCtrl);
                    autoThrottle = 0.0;
                    autoClutch = 0.0;
                    autoBrake = 0.64;
                    if (autoGear > 1) {
                        double lowerRpm = gearSpeedToRpm(autoGear - 1, vehicleSpeed);
                        if (autoPhaseTimer >= 0.38 && (lowerRpm <= effRed * 0.83 || rpm <= cfg.idleRpm * 2.05)) {
                            autoBlipTargetRpm = std::clamp(lowerRpm * 1.04, cfg.idleRpm * 1.65, effRed * 0.89);
                            autoDrivePhase = AutoDrivePhase::ShiftDown;
                            autoPhaseTimer = 0.0;
                            autoShiftDone = false;
                        }
                    } else {
                        // In 1st gear approaching low speed: clutch in smoothly around ~2.05x idle & shift to Neutral!
                        if (rpm <= cfg.idleRpm * 2.05 || vehicleSpeed <= 4.5) {
                            autoDrivePhase = AutoDrivePhase::Stopping;
                            autoPhaseTimer = 0.0;
                            autoShiftDone = false;
                        }
                    }
                    break;
                }
                case AutoDrivePhase::ShiftDown: {
                    // Architecture-adaptive heel-toe / ISR / QS rev-matched downshift (105 ms F8, 145 ms F3, 230 ms manual)
                    const double dur = std::max(static_cast<double>(cfg.gearbox.autoShiftDownSec), 0.095);
                    const double t1 = 0.209 * dur;
                    const double t2 = 0.630 * dur;
                    autoBrake = 0.58;
                    if (autoPhaseTimer < t1) {
                        autoClutch = std::clamp(autoPhaseTimer / (0.174 * dur), 0.0, 1.0);
                        autoThrottle = 0.0;
                    } else if (autoPhaseTimer < t2) {
                        autoClutch = 1.0;
                        if (!autoShiftDone) {
                            autoGear = std::max(1, autoGear - 1);
                            autoShiftDone = true;
                        }
                        // Crisp active RPM-matching heel-toe throttle blip!
                        double blipErr = autoBlipTargetRpm - rpm;
                        autoThrottle = (blipErr > 110.0) ? std::clamp(0.36 + blipErr * 0.00095, 0.34, 0.90) : 0.0;
                    } else {
                        double rel = std::clamp((autoPhaseTimer - t2) / std::max(dur - t2, 0.02), 0.0, 1.0);
                        autoThrottle = 0.0;
                        autoClutch = 1.0 - rel;
                    }
                    if (autoPhaseTimer >= dur) {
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
                    autoBrake = 0.52;
                    if (!autoShiftDone && autoPhaseTimer >= 0.04) {
                        if (autoGear != 0) {
                            autoGear = 0;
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
        if (ctrl.simMode == SimMode::DynoSweep && !health.locked()) {
            if (ctrl.triggerDynoSweep && !dynoSweepActive) {
                dynoSweepActive = true;
                dynoSweepStartRpm = std::max(1650.0, cfg.idleRpm + 400.0);
                dynoSweepRpm = dynoSweepStartRpm;
                dynoSweepSettleTimer = 0.50; // Hold at start RPM for 0.50s so intake plenum & dyno PID settle before bin 2,000!
                dynoPidInt = 0.0;
                clearDyno();
            }
        } else {
            dynoSweepActive = false;
            dynoSweepSettleTimer = 0.0;
        }

        if (ctrl.triggerShiftGrind) shiftGrindTimer = 0.28;
        if (shiftGrindTimer > 0.0) shiftGrindTimer = std::max(0.0, shiftGrindTimer - DT);
        if (shiftSparkCutTimer > 0.0) shiftSparkCutTimer = std::max(0.0, shiftSparkCutTimer - DT);

        // Closed-loop Porsche/Manual Auto-Blip speed matching (clears immediately when rpm >= lowerGearRpm * 1.03!)
        if (ctrl.simMode == SimMode::RoadManual && ctrl.autoBlipEnabled && !manualShiftActive &&
            ctrl.gear > 0 && prevGear > 0 && ctrl.gear < prevGear) {
            double fd = ctrl.shortFinalDrive ? cfg.finalDriveAlt : cfg.finalDriveStd;
            double lowerRpm = (vehicleSpeed / cfg.rearTireRadius) * (cfg.gearRatios[ctrl.gear] * fd) * 60.0 / TWO_PI;
            double effRed = effectiveRedlineRpm(ctrl);
            manualAutoBlipTargetRpm = std::min(effRed * 0.96, lowerRpm * 1.03);
            autoBlipTimer = (manualAutoBlipTargetRpm > rpm + 120.0) ? 0.20 : 0.0;
        }
        prevGear = ctrl.gear;
        if (autoBlipTimer > 0.0) {
            autoBlipTimer = std::max(0.0, autoBlipTimer - DT);
            if (rpm >= manualAutoBlipTargetRpm) autoBlipTimer = 0.0;
        }

        // Physical Overrun Decel Burble Latch (scaled continuously by cfg.overrunBurbleGain; disabled on Swift/Splendor/Hayabusa!)
        double effRedline = effectiveRedlineRpm(ctrl);
        if (cfg.hasOverrunBurble && cfg.overrunBurbleGain > 0.01f) {
            if (mainThrottleActual > 0.30) overrunArmed = true;
            if (overrunArmed && mainThrottleActual < 0.08 && ctrl.throttle < 0.08) {
                bool exhAllowsBurble = !cfg.hasActiveExhaust || (ctrl.exhMode != ExhaustValveMode::ForceClose);
                if (rpm > effRedline * 0.38 && exhAllowsBurble) {
                    overrunBurbleTimer = (cfg.id == EngineId::PorscheGT3_992) ? 0.45
                                       : (cfg.id == EngineId::LamborghiniAventador_SVJ) ? 0.90 : 0.65;
                }
                overrunArmed = false;
            }
            if (ctrl.throttle > 0.14 || rpm < cfg.idleRpm * 1.85) overrunBurbleTimer = 0.0;
            if (overrunBurbleTimer > 0.0) overrunBurbleTimer = std::max(0.0, overrunBurbleTimer - DT);
        } else {
            overrunArmed = false;
            overrunBurbleTimer = 0.0;
        }
        prevThrottleCmd = ctrl.throttle;

        double userThr = ctrl.throttle;
        if (dynoSweepActive) userThr = 1.0;
        if (autoBlipTimer > 0.0) userThr = std::max(userThr, 0.55);

        // Smooth RPM & acceleration estimators:
        //   - rpmRevSmooth (3.5ms): crisp revolution-averaged crank speed (kills +276 RPM GT3 limiter overshoot!)
        //   - rpmFastSmooth (22ms): tight spark-torque idle stabilization (kills Hayabusa idle hunting!)
        //   - rpmIdleSmooth (110ms) / rpmDotIdleSmooth (160ms): clean IACV loop
        double instRpmDot = (rpm - prevRpm) / DT;
        prevRpm = rpm;
        rpmRevSmooth += (rpm - rpmRevSmooth) * (DT / 0.0035);
        rpmFastSmooth += (rpm - rpmFastSmooth) * (DT / 0.022);
        rpmIdleSmooth += (rpm - rpmIdleSmooth) * (DT / 0.110);
        rpmDotSmooth += (instRpmDot - rpmDotSmooth) * (DT / 0.025);
        rpmDotIdleSmooth += (instRpmDot - rpmDotIdleSmooth) * (DT / 0.160);

        // ====================================================================
        // REAL-LIFE THROTTLE ACTUATION PHYSICS (DBW vs Mechanical Cable!)
        // ====================================================================
        thrDelayRing[thrDelayIdx] = static_cast<float>(std::clamp(ctrl.throttle, 0.0, 1.0));
        int delaySamples = std::clamp(static_cast<int>(std::round(cfg.throttleDelaySec * SIM_RATE_HZ)), 0, THR_DELAY_CAP - 1);
        double delayedPedal = static_cast<double>(thrDelayRing[(thrDelayIdx - delaySamples) & (THR_DELAY_CAP - 1)]);
        thrDelayIdx = (thrDelayIdx + 1) & (THR_DELAY_CAP - 1);

        double clampedPedal = std::clamp(delayedPedal, 0.0, 1.0);
        double plateTarget = (clampedPedal <= 0.0) ? 0.0
                           : (clampedPedal >= 1.0) ? 1.0
                           : fastPowPos(clampedPedal, cfg.throttleCurveExp);
        if (dynoSweepActive) plateTarget = 1.0;
        if (autoBlipTimer > 0.0) {
            double blipCmd = std::clamp(0.32 + 0.00028 * (manualAutoBlipTargetRpm - rpm), 0.32, 0.72);
            plateTarget = std::max(plateTarget, blipCmd);
        }

        // Factory Electronic Speed Governor (e.g., 299 km/h Suzuki Hayabusa Gen 3 Gentlemen's Agreement!)
        if (cfg.speedGovernorKmh > 0.0 && (ctrl.simMode == SimMode::RoadManual || ctrl.simMode == SimMode::AutoDrive)) {
            double spdKmh = vehicleSpeed * 3.6;
            if (spdKmh > cfg.speedGovernorKmh - 1.2) {
                double govFrac = std::clamp((cfg.speedGovernorKmh + 0.8 - spdKmh) / 2.0, 0.0, 1.0);
                plateTarget = std::min(plateTarget, 0.08 + 0.92 * govFrac);
            }
        }

        double vacKpa = std::clamp(-manifoldPressSmoothKpa, 0.0, 88.0);
        double vacResist = 1.0 - 0.18 * (vacKpa / 88.0) * (1.0 - mainThrottleActual);
        double maxOpenRate  = cfg.throttleSlewOpen * vacResist;
        double maxCloseRate = cfg.throttleSlewClose;

        double wn = cfg.isITB ? 105.0 : 68.0;
        double plateAcc = wn * wn * (plateTarget - mainThrottleActual) - 2.0 * 0.92 * wn * mainThrottleVel;
        mainThrottleVel = std::clamp(mainThrottleVel + plateAcc * DT, -maxCloseRate, maxOpenRate);
        mainThrottleActual = std::clamp(mainThrottleActual + mainThrottleVel * DT, 0.0, 1.0);
        if ((mainThrottleActual <= 0.0 && mainThrottleVel < 0.0) || (mainThrottleActual >= 1.0 && mainThrottleVel > 0.0)) {
            mainThrottleVel = 0.0;
        }

        // Authentic Cold-Start Flare + Plenum-Lag-Compensated Zero-Rev-Hang IACV Idle Stabilizer!
        if (coldStartFlareTimer > 0.0) coldStartFlareTimer = std::max(0.0, coldStartFlareTimer - DT);
        if (wasCrankingCold && !ctrl.starterHeld && ctrl.ignitionOn && rpm >= cfg.idleRpm * 0.62) {
            coldStartFlareTimer = 2.40;
            wasCrankingCold = false;
        }
        double flareFrac = std::clamp(coldStartFlareTimer / 2.40, 0.0, 1.0);
        double targetIdleRpm = cfg.idleRpm * (1.0 + (cfg.coldStartFlareRatio - 1.0) * flareFrac * flareFrac);
        targetIdleRpmLive = targetIdleRpm;
        double inertiaGainScale = cachedInertiaGainScale;
        // Textbook Bosch/Denso Idle Control (Guzzella & Onder Ch. 5):
        //   - Fast zero-lag SPARK TIMING loop provides primary proportional + damping torque stabilization
        //   - Slow IACV trim loop stays far below the 0.5 Hz central-TB plenum pole (>70 deg phase margin -> ZERO hunting!)
        double plenumLagScale = cfg.isITB ? 1.0 : 0.24;
        double rpmCtrl = (cfg.numCylinders == 1) ? rpmIdleSmooth : rpmFastSmooth;

        if (ctrl.starterHeld && rpm < cfg.idleRpm * 0.78) {
            // Cap crankAir on small central-TB cars (Swift) so coldstart flares smoothly to ~1,350 RPM instead of 1,958!
            double crankAir = cfg.isITB
                ? std::clamp(std::max(cfg.iacvInit * 1.45, 0.58), 0.38, 0.92)
                : ((cfg.displacementTotal < 0.0020)
                    ? std::clamp(cfg.iacvInit * 0.90, 0.24, 0.33)
                    : std::clamp(cfg.iacvInit * 1.12, 0.28, 0.44));
            iacvActual += (crankAir - iacvActual) * (DT / 0.035);
            iacvIntegral = cfg.iacvInit;
        } else if (ctrl.ignitionOn && rpm > 120.0) {
            if (userThr < 0.025) {
                double err = targetIdleRpm - rpmCtrl;
                bool engineDrivenByWheels = (ctrl.simMode == SimMode::RoadManual || ctrl.simMode == SimMode::AutoDrive)
                                         && ctrl.gear > 0 && clutchActual < 0.5 && vehicleSpeed > 1.0;
                bool inIdleWindow = !engineDrivenByWheels
                                 && ((rpmCtrl < targetIdleRpm * 1.25 && (std::abs(rpmDotIdleSmooth) < 180.0 || rpmCtrl < targetIdleRpm * 0.94))
                                  || (rpmCtrl >= targetIdleRpm * 1.25 && rpmCtrl < targetIdleRpm * 2.10 && std::abs(rpmDotIdleSmooth) < 90.0));
                if (inIdleWindow) {
                    double iRate = cfg.isITB ? 0.00072 : 0.00046;
                    iacvIntegral = std::clamp(iacvIntegral + err * (iRate * inertiaGainScale * plenumLagScale) * DT, 0.06, 0.95);
                }
                double decelDashpot = 0.0;
                bool isLightFlyV12 = (cfg.id == EngineId::LamborghiniAventador_SVJ);
                double dashHi = isLightFlyV12 ? (targetIdleRpm * 2.50) : (cfg.isITB ? (targetIdleRpm * 1.45) : (targetIdleRpm * 1.40));
                if (rpm < dashHi && rpmDotIdleSmooth < -200.0) {
                    decelDashpot = isLightFlyV12
                        ? std::min(0.32, (-rpmDotIdleSmooth - 200.0) * 0.000140)
                        : (cfg.isITB
                            ? std::min(0.10, (-rpmDotIdleSmooth - 200.0) * 0.000050)
                            : std::min(0.10, (-rpmDotIdleSmooth - 200.0) * 0.000070));
                }
                double antiStall = 0.0;
                if (rpmIdleSmooth < targetIdleRpm * (isLightFlyV12 ? 0.96 : 0.84)) {
                    double velGate = std::clamp((80.0 - rpmDotIdleSmooth) / 140.0, 0.0, 1.0);
                    double mapGate = (cfg.isITB || isLightFlyV12) ? 1.0 : std::clamp((-manifoldPressSmoothKpa - 76.5) / 4.5, 0.0, 1.0);
                    antiStall = std::min(isLightFlyV12 ? 0.28 : 0.12,
                        (targetIdleRpm * (isLightFlyV12 ? 0.96 : 0.84) - rpmIdleSmooth) * (isLightFlyV12 ? 0.00140 : 0.00085) * velGate * mapGate);
                }
                double pTerm = inIdleWindow
                    ? (err * (cfg.isITB ? (0.00024 * inertiaGainScale) : 0.000042))
                    : 0.0;
                double flareFeed = (coldStartFlareTimer > 0.0)
                    ? ((cfg.coldStartFlareRatio - 1.0) * (cfg.isITB ? 0.34 : 0.14) * flareFrac) : 0.0;
                double iacvTarget = std::clamp(iacvIntegral + pTerm + decelDashpot + antiStall + flareFeed, 0.05, 1.0);
                double tauIacv = cfg.isITB
                    ? ((antiStall > 0.02 || decelDashpot > 0.03) ? 0.028 : 0.055)
                    : ((antiStall > 0.02 || decelDashpot > 0.03) ? 0.040 : 0.160);
                iacvActual += (iacvTarget - iacvActual) * (DT / tauIacv);
            } else {
                iacvActual += (iacvIntegral - iacvActual) * (DT / 0.080);
            }
        } else {
            iacvActual += (0.0 - iacvActual) * (DT / 0.080);
        }
        throttleActual = std::clamp(std::max(mainThrottleActual, iacvActual * 0.06), 0.0, 1.0);

        // Authentic ECU Rev Limiter (hard-cut on motorsport/bikes, staggered BS6 soft-cut on Swift commuter!)
        double cutRpm = effectiveRevCutRpm(ctrl);
        double resRpm = effectiveRevResumeRpm(ctrl);
        bool inDynoRedlineMeas = (ctrl.simMode == SimMode::DynoHold && ctrl.dynoHoldRpm >= effRedline - 60.0) || dynoSweepActive;
        if (inDynoRedlineMeas) {
            cutRpm += 200.0;
            resRpm += 200.0;
        }
        if (revCutTimer > 0.0) revCutTimer = std::max(0.0, revCutTimer - DT);
        if (!revLimiterCut && rpmRevSmooth >= cutRpm) {
            revLimiterCut = true;
            revCutTimer = cfg.revLimitCutHoldSec;
        } else if (revLimiterCut && revCutTimer <= 0.0 && rpmRevSmooth <= resRpm) {
            revLimiterCut = false;
        }

        // VarioCam / Dual-VVT continuous cam phasing (Porsche GT3 & Maruti Swift K12N)
        double load = std::clamp(throttleActual * 1.4, 0.0, 1.0);
        if (cfg.hasVarioCam) {
            double targetInCam = 0.0, targetExCam = 0.0;
            if (cfg.id == EngineId::PorscheGT3_992) {
                // Estimated cam phasing. Carry intake retard into the
                // upper runner resonance before advancing toward peak power.
                if (rpm < 1200.0) {
                    targetInCam = -16.0; targetExCam = +10.0;
                } else if (rpm < 3500.0) {
                    double t = (rpm - 1200.0) / 2300.0;
                    targetInCam = -16.0 * (1.0 - load) + (-1.0 + t * 22.0) * load;
                    targetExCam = +10.0 * (1.0 - load) + (6.0 - t * 8.0) * load;
                } else if (rpm < 5300.0) {
                    double t = (rpm - 3500.0) / 1800.0;
                    targetInCam = (20.0 + t * 18.0) * load;
                    targetExCam = (-2.0 - t * 9.0) * load;
                } else if (rpm < 7000.0) {
                    double t = (rpm - 5300.0) / 1700.0;
                    targetInCam = (38.0 - 42.0 * t) * load;
                    targetExCam = (-11.0 + 13.0 * t) * load;
                } else if (rpm < 7800.0) {
                    double t=(rpm-7000)/800;
                    targetInCam=(-4-24*t)*load;
                    targetExCam=(2+4*t)*load;
                } else if (rpm < 8400.0) {
                    double t=std::clamp((rpm-8000)/400,0.,1.);
                    targetInCam=(-28+28*t)*load;
                    targetExCam=(6-8*t)*load;
                } else {
                    double t=std::min(1.,(rpm-8400)/600);
                    targetInCam=-4*t*load;
                    targetExCam=(-2+8*t)*load;
                }
            } else if (cfg.id == EngineId::LamborghiniAventador_SVJ) {
                // Lamborghini L539 Dual-VVT cam phasing: smooth progressive NA torque climb -> 720 Nm @ 6,750 & 770 PS @ 8,500!
                if (rpm < 1150.0) {
                    targetInCam = -14.0; targetExCam = +10.0;
                } else if (rpm < 2000.0) {
                    double t = (rpm - 1150.0) / 850.0;
                    targetInCam = -14.0 * (1.0 - load) + (-4.0 + t * 0.0) * load;
                    targetExCam = +10.0 * (1.0 - load) + (+10.0 - t * 2.0) * load;
                } else if (rpm < 3000.0) {
                    double t = (rpm - 2000.0) / 1000.0;
                    targetInCam = (-4.0 + t * 19.0) * load;
                    targetExCam = (+8.0 - t * 10.0) * load;
                } else if (rpm < 4000.0) {
                    double t = (rpm - 3000.0) / 1000.0;
                    targetInCam = (15.0 + t * 6.0) * load;
                    targetExCam = (-2.0 + t * 4.0) * load;
                } else if (rpm < 5000.0) {
                    double t = (rpm - 4000.0) / 1000.0;
                    targetInCam = (21.0 - t * 1.0) * load;
                    targetExCam = (+2.0 + t * 0.0) * load;
                } else if (rpm < 6000.0) {
                    double t = (rpm - 5000.0) / 1000.0;
                    targetInCam = (20.0 - t * 3.0) * load;
                    targetExCam = (+2.0 - t * 5.0) * load;
                } else if (rpm < 6750.0) {
                    double t = (rpm - 6000.0) / 750.0;
                    targetInCam = (17.0 - t * 27.0) * load;
                    targetExCam = (-3.0 + t * 9.0) * load;
                } else if (rpm < 7500.0) {
                    double t = (rpm - 6750.0) / 750.0;
                    targetInCam = (-10.0 + t * 10.0) * load;
                    targetExCam = (+6.0 - t * 6.0) * load;
                } else if (rpm < 8000.0) {
                    double t = (rpm - 7500.0) / 500.0;
                    targetInCam = (0.0 - t * 5.0) * load;
                    targetExCam = (0.0 + t * 2.0) * load;
                } else if (rpm < 8500.0) {
                    double t = (rpm - 8000.0) / 500.0;
                    targetInCam = (-5.0 - t * 10.0) * load;
                    targetExCam = (+2.0 + t * 7.0) * load;
                } else {
                    double t = std::min(1.0, (rpm - 8500.0) / 250.0);
                    targetInCam = (-15.0 - t * 4.0) * load;
                    targetExCam = (+9.0 + t * 3.0) * load;
                }
            } else {
                // Maruti Suzuki K12N Dual-VVT Atkinson-leaning low-RPM retard + 4,400 RPM torque advance!
                double auth = cfg.varioCamAuthority / 40.0;
                double rn = std::clamp((rpm - cfg.idleRpm) / std::max(effRedline - cfg.idleRpm, 1000.0), 0.0, 1.0);
                if (rn < 0.25) {
                    double t = rn / 0.25;
                    targetInCam = (-20.0 + t * 10.0 * load) * auth;
                    targetExCam = (+8.0 - t * 3.0 * load) * auth;
                } else if (rn < 0.68) {
                    double t = (rn - 0.25) / 0.43;
                    targetInCam = (-10.0 + t * 26.0 * load) * auth;
                    targetExCam = (+5.0 - t * 7.0 * load) * auth;
                } else {
                    double t = (rn - 0.68) / 0.32;
                    targetInCam = (16.0 - t * 16.0) * load * auth;
                    targetExCam = (-2.0 + t * 8.0) * load * auth;
                }
            }
            varioCamInDeg += (targetInCam - varioCamInDeg) * (DT / 0.05);
            varioCamExDeg += (targetExCam - varioCamExDeg) * (DT / 0.05);
        } else {
            varioCamInDeg = 0.0;
            varioCamExDeg = 0.0;
        }

        // Engine-specific MBT Spark Timing Map + Inertia-Scaled Spark-Torque Idle Stabilizer!
        // Real NA engines climb steeply toward MBT by mid-RPM (Heywood Fig. 9-40) while lugging knock-safe at low WOT RPM.
        double rpmNorm = std::clamp((rpm - cfg.idleRpm) / std::max(effRedline - cfg.idleRpm, 1000.0), 0.0, 1.0);
        double sparkCurve = rpmNorm;
        if (cfg.id == EngineId::SuzukiHayabusa_G3 || cfg.id == EngineId::RoyalEnfield_650 || cfg.id == EngineId::HeroSplendor_100) {
            // Concave mid-range MBT ramp + low-RPM lugging knock protection (Heywood Fig. 9-40)
            double lowSpan = cfg.id == EngineId::SuzukiHayabusa_G3 ? 2150.0 : 2300.0;
            double lowRetard = std::clamp((load-0.45)/0.35,0.,1.) * std::clamp(1.-(rpm-1800.)/lowSpan,0.,1.);
            double retWeight = (cfg.id == EngineId::SuzukiHayabusa_G3) ? 1.25 : ((cfg.id == EngineId::HeroSplendor_100) ? 1.40 : 1.35);
            sparkCurve = ((rpmNorm > 0.0) ? fastPowPos(rpmNorm, 0.62) : 0.0) - retWeight * lowRetard;
        } else if (cfg.id == EngineId::LamborghiniAventador_SVJ) {
            // Concave NA pent-roof MBT ramp (reaches full MBT by 5,000-6,750 RPM while staying knock-safe below 2,500!)
            sparkCurve = (rpmNorm > 0.0) ? fastPowPos(rpmNorm, 0.68) : 0.0;
        }
        double baseSpark = cfg.baseSparkLow + (cfg.baseSparkHigh - cfg.baseSparkLow) * sparkCurve
                         + 6.5 * (1.0 - load) * std::clamp((rpm - cfg.idleRpm) / 3000.0, 0.0, 1.0);
        // Low-speed, high-load ignition retard for the large trapped charge.
        if (cfg.hasTurbo || cfg.id == EngineId::MarutiSwift_K12N)
            baseSpark -= load * std::clamp((2500-rpm)/1000,0.,1.) * (cfg.hasTurbo ? 10. : 7.);
        if ((cfg.hasTurbo || cfg.hasSupercharger) && turboBoostPa > 10000.0) {
            double retardPerBar = cfg.hasSupercharger ? 5.2 : 4.2;
            baseSpark -= (turboBoostPa * 1e-5) * retardPerBar;
            // Hellcat Redeye high-octane SRT calibration holds ~1.8 deg more timing above 4,800 RPM (808 PS @ 6,300!)
            if (cfg.hasSupercharger && ctrl.highBoostMode && rpm > 4500.0) {
                baseSpark += 1.8 * std::clamp((rpm - 4500.0) / 1700.0, 0.0, 1.0);
            }
        }
        if (rpm < targetIdleRpm * 1.45 && userThr < 0.025) {
            // Fast zero-lag PD spark-torque idle damping (cycle-averaged rpmDotIdleSmooth -> ZERO firing-stroke rectification!)
            double spkGain = cfg.isITB ? (0.022 + 0.016 * inertiaGainScale) : 0.036;
            double spkErrTerm = (targetIdleRpm - rpmCtrl) * spkGain;
            double spkVelTerm = std::clamp(-rpmDotIdleSmooth * (cfg.isITB ? 0.0024 : 0.0065), -5.0, 7.0);
            double spkIdleTrim = std::clamp(spkErrTerm + spkVelTerm, -8.0, 14.0);
            baseSpark += spkIdleTrim;
        }
        // Physical ECU thermal & closed-loop knock-sensor spark retard:
        //   - High-IAT retard (> 50 C) protects against heat-soaked charge detonation
        //   - Overheat retard (> 112 C liquid / > 175 C air-cooled) trims load timing
        //   - Closed-loop knock sensor pulls timing rapidly when knock > 0.15, recovers slowly when clean
        //   - Combined authority capped at 8.0 deg (realistic OEM knock/EGT window; extreme abuse still detonates!)
        double liveIatC = (cfg.hasTurbo || cfg.hasSupercharger) ? (turboChargeTempK - 273.15) : health.airboxC;
        double loadGate = std::clamp((load - 0.25) / 0.45, 0.0, 1.0);
        double iatRetard = std::clamp((liveIatC - 50.0) * 0.20, 0.0, 6.0) * loadGate;
        double ohThreshC = health.air ? 175.0 : 112.0;
        double ohRetard  = std::clamp((health.headC - ohThreshC) * 0.14, 0.0, 4.0) * loadGate;
        if (health.knock > 0.15) {
            knockRetardDeg = std::min(5.0, knockRetardDeg + 14.0 * (health.knock - 0.15) * DT);
        } else {
            knockRetardDeg = std::max(0.0, knockRetardDeg - 1.5 * DT);
        }
        baseSpark -= std::min(8.0, iatRetard + ohRetard + knockRetardDeg);
        // Allow realistic lugging knock-retard on 12.5:1 high-compression hyperbike low-RPM WOT
        double minSparkDeg = (cfg.id == EngineId::SuzukiHayabusa_G3 && rpm < 3500.0 && load > 0.65) ? -12.0 : 0.0;
        sparkAdvanceDeg = std::clamp(baseSpark, minSparkDeg, 36.0);

        // Variable Resonance Flaps (992 GT3 VarioRam & Aventador SVJ 3-Stage VIS dual-plenum crossover!)
        bool hasResFlaps = (cfg.id == EngineId::PorscheGT3_992 || cfg.id == EngineId::LamborghiniAventador_SVJ);
        bool isSvj = (cfg.id == EngineId::LamborghiniAventador_SVJ);
        double f1Start = isSvj ? 4350.0 : 4850.0;
        double f1Span  = isSvj ? 550.0 : 600.0;
        float flap1Ramp = static_cast<float>(std::clamp((rpm - f1Start) / f1Span, 0.0, 1.0));
        float tgtFlap1 = hasResFlaps ? ((load > 0.35) ? (0.08f + 0.92f * flap1Ramp) : 0.08f) : 1.0f;
        float tgtFlap2 = 1.0f;
        if (hasResFlaps) {
            if (isSvj) {
                float flap2Ramp = static_cast<float>(std::clamp((rpm - 5700.0) / 700.0, 0.0, 1.0));
                tgtFlap2 = (load > 0.35) ? flap2Ramp : 0.0f;
            } else {
                tgtFlap2 = (rpm > 6650.0 && load > 0.35) ? 1.0f : 0.0f;
            }
        }
        resFlap1Open += (tgtFlap1 - resFlap1Open) * static_cast<float>(DT / 0.04);
        resFlap2Open += (tgtFlap2 - resFlap2Open) * static_cast<float>(DT / 0.04);

        // Exhaust Valve Mode: Authentic Porsche 992 GT3, Lamborghini SVJ & Hellcat SRT active valves!
        float tgtExhValve = cfg.fixedExhaustValveOpen;
        if (cfg.hasActiveExhaust) {
            if (ctrl.exhMode == ExhaustValveMode::ForceOpen) tgtExhValve = 1.0f;
            else if (ctrl.exhMode == ExhaustValveMode::ForceClose) tgtExhValve = 0.0f;
            else if (cfg.id == EngineId::PorscheGT3_992) {
                // Real 992 GT3 continuously variable electric flaps: closed ~0.10 at warm idle/cruise,
                // brief startup bark during coldStartFlare > 1.6s, smoothly opening 3,900->5,000 RPM (3,200->4,200 WOT)!
                if (coldStartFlareTimer > 1.60) {
                    tgtExhValve = 0.72f;
                } else {
                    double openStart = 3900.0 - 700.0 * load;
                    double openEnd   = 5000.0 - 800.0 * load;
                    float ramp = static_cast<float>(std::clamp((rpm - openStart) / (openEnd - openStart), 0.0, 1.0));
                    tgtExhValve = 0.10f + 0.90f * ramp;
                }
            } else if (cfg.id == EngineId::LamborghiniAventador_SVJ) {
                // Authentic Aventador SVJ vacuum-actuated active titanium exhaust valves:
                // theatrical cold-start bark, civilized closed ~0.12 at idle/cruise, full open 3,600->4,600 RPM (2,900->3,900 WOT)!
                if (coldStartFlareTimer > 1.50) {
                    tgtExhValve = 0.78f;
                } else {
                    double openStart = 3600.0 - 700.0 * load;
                    double openEnd   = 4600.0 - 700.0 * load;
                    float ramp = static_cast<float>(std::clamp((rpm - openStart) / (openEnd - openStart), 0.0, 1.0));
                    tgtExhValve = 0.12f + 0.88f * ramp;
                }
            } else {
                // Hellcat SRT Active Exhaust: muscular idle bark, quiet low-load cruise, full open under load/RPM!
                double midLo = effRedline * 0.22;
                double midHi = effRedline * 0.44;
                if (rpm < midLo) tgtExhValve = 0.78f;
                else if (rpm < midHi) tgtExhValve = (load > 0.55) ? 1.0f : 0.18f;
                else tgtExhValve = 1.0f;
            }
        }
        exhaustValveOpen += (tgtExhValve - exhaustValveOpen) * static_cast<float>(DT / 0.045);
    }

    // 100% Physics-Driven Forced Induction:
    //   - Hellcat V8: 3-Pocket Helical Lysholm Twin-Screw Thermodynamic ODE (V_i=1.35, locked to crankAngle)
    //     + Real Compressible Bypass Valve + 1D Air-Catcher Duct (ZERO std::sin() oscillators, ZERO TV static!)
    //   - Supra 2JZ-GTE: Dual-Shaft Sequential CT12B #1/#2 + Greitzer (1976) 2-ODE Charge-Pipe Surge
    //     + Real Vacuum-Diaphragm BOV Orifice (ZERO hardcoded bovTimer, emergent 12-20 Hz STUTUTU!)
    void stepTurbocharger(const SimControls& ctrl, double totalExhMdot, double rpm, double tbOpenAreaPerCyl) noexcept {
        const double pAmb = env.ambientPressurePa();
        const double tAmb = env.ambientTempK;
        const double rhoAmb = env.airDensityKgM3();

        if (cfg.hasSupercharger) {
            // Integrate shaft phase. crankAngle wraps at 720 degrees, whereas the pulley ratio is fractional.
            double ratio = ctrl.highBoostMode ? cfg.scPulleyRatioHigh : cfg.scPulleyRatioStock;
            double scDisp = (ctrl.highBoostMode && cfg.scDispPerRevHigh > 0.0) ? cfg.scDispPerRevHigh : cfg.scDispPerRev;
            turboRpm = health.snapped ? std::max(0., turboRpm - DT * (650.0 + 7.5 * turboRpm))
                                      : rpm * ratio * (1.0 - health.beltSlip);
            turboAngleRad += turboRpm * (TWO_PI / 60.0) * DT;
            if (turboAngleRad >= TWO_PI) turboAngleRad -= TWO_PI;
            double ph0 = turboAngleRad / TWO_PI;
            if (health.snapped && turboRpm <= 10.0) {
                turboRpm = 0.0;
                scParasiticTorque = turboBoostPa = 0.0;
                scBypassOpen = 1.0;
                turboChargeTempK = health.airboxC + 273.15;
                bovVentLevel = scMdotBypassLive = scInletVelLive = 0.0f;
                scDischPulse = prevScDischPulse = 0.0f;
                return;
            }

            // 2. Electronic Bypass Valve: open at idle/cruise, slams shut under load, opens smoothly on lift or belt snap!
            bool unloadedRev = (ctrl.simMode == SimMode::FreeRev) || (ctrl.gear == 0 && ctrl.simMode == SimMode::RoadManual);
            double minBypass = unloadedRev ? 0.36 : 0.0;
            double targetBypass = health.snapped ? 1.0 : std::max(minBypass, 1.0 - std::clamp((throttleActual - 0.14) / 0.36, 0.0, 1.0));
            double bypassTau = health.snapped ? 0.055 : ((targetBypass > scBypassOpen) ? 0.075 : 0.036);
            scBypassOpen += (targetBypass - scBypassOpen) * (DT / bypassTau);

            // 3. Positive-Displacement IHI Twin-Screw Boost Envelope (calibrated to 11.6 psi Stock / 14.9 psi Redeye!)
            double altScale = pAmb / PhysicalConstants::AMBIENT_PRESSURE;
            double maxBoostBar = (ctrl.highBoostMode ? cfg.turboMaxBoostHighBar : cfg.turboMaxBoostStockBar) * altScale;
            double rpmNormSc = std::clamp(rpm / 5000.0, 0.0, 1.0);
            double scVolEff = std::clamp(0.38 + 0.62 * ((rpmNormSc <= 0.0) ? 0.0 : (rpmNormSc >= 1.0) ? 1.0 : fastPowPos(rpmNormSc, 0.72)), 0.38, 1.0);
            double targetBoostBar = health.snapped ? 0.0 : (maxBoostBar * scVolEff * (1.0 - scBypassOpen) * (1.0 - health.beltSlip));
            if (rpm < 200.0) targetBoostBar = 0.0;
            double scBoostTau = health.snapped ? 0.055 : ((targetBoostBar < turboBoostPa * 1e-5) ? 0.085 : 0.032);
            turboBoostPa += (targetBoostBar * 1e5 - turboBoostPa) * (DT / scBoostTau);
            if (health.snapped && turboBoostPa < 1.0) turboBoostPa = 0.0;
            turboBoostPa = std::clamp(turboBoostPa, 0.0, 1.45e5);

            // 4. Adiabatic Lysholm Compression Work + Twin Water-to-Air Intercooler Bricks (with real heat soak!)
            double pr = (pAmb + turboBoostPa) / std::max(pAmb, 20000.0);
            double prPow = (turboBoostPa <= 1.0) ? 1.0 : fastPowPos(pr, 0.2857);
            double tCompOut = tAmb * (1.0 + (prPow - 1.0) / 0.76);
            double icCoreK = health.intercoolerC + 273.15;
            turboChargeTempK = icCoreK + 0.30 * std::max(0.0, tCompOut - icCoreK) + 2.5 * (1.0 - scBypassOpen);

            // 5. 5-Pocket Helical Lysholm Thermodynamic ODE (V_i = 1.35, 5 lobes/snout rev = 11.80x Stock / 11.60x Redeye!)
            //    - Asymmetric helical relief port naturally excites 1x (11.8x), 2x (23.6x), and 3x (35.4x) lobe-passing orders!
            //    - Total displacement 5 * (scDisp/5) = scDisp -> 100% identical boost, mDotSc, beltSlip & dyno!
            constexpr double Vi = 1.35;
            constexpr double gammaSc = 1.38;
            constexpr double Rsc = 287.5;
            constexpr double cvSc = Rsc / (gammaSc - 1.0);
            constexpr double cpSc = gammaSc * cvSc;
            const double V0 = scDisp * 0.20;
            const double rotorHz = turboRpm * (1.0 / 60.0);
            const double pInletAbs = std::max(14000.0, pAmb + static_cast<double>(pipes.scInletPipe.p[0])
                                             - (1.0 - mainThrottleActual) * 62000.0 * std::clamp(rpm / 3000.0, 0.2, 1.0));
            const double tInlet = std::clamp(static_cast<double>(pipes.scInletPipe.T[0]), 230.0, 420.0);
            const double pDischAbs = std::max(16000.0, pAmb + turboBoostPa
                                             - scBypassOpen * (1.0 - mainThrottleActual) * 58000.0 * std::clamp(rpm / 3000.0, 0.2, 1.0));
            const double tDisch = std::clamp(tCompOut, 250.0, 520.0);

            // Fast exact polynomial sin(x) for x in [0, pi/2] (< 1.5e-7 max err, zero CRT calls!)
            auto fastSinQ1 = [](double x) noexcept -> double {
                double x2 = x * x;
                return x * (1.0 - x2 * (0.166666567 - x2 * (0.008332161 - x2 * 0.000195153)));
            };

            double sumMdotSuc = 0.0;
            double sumMdotDisch = 0.0;
            for (int k = 0; k < 5; ++k) {
                double ph = ph0 + k * 0.20;
                if (ph >= 1.0) ph -= 1.0;
                double vol = V0;
                double dVdt = 0.0;
                double mSuc = 0.0;
                double mDis = 0.0;

                if (ph < 0.42) {
                    // Suction phase: helical interlobe pocket opens to 92 mm Air-Catcher inlet
                    double u = ph * (1.0 / 0.42);
                    double s = fastSinQ1((0.5 * PI) * u);
                    double c = fastSinQ1((0.5 * PI) * (1.0 - u));
                    vol = V0 * (0.16 + 0.84 * s);
                    dVdt = V0 * (0.84 * (0.5 * PI / 0.42)) * c * rotorHz;
                    double uSym = (u <= 0.5) ? u : (1.0 - u);
                    double aSuc = 0.00120 * fastSinQ1(PI * uSym);
                    mSuc = compressibleOrificeFlow(aSuc, pInletAbs, tInlet, Rsc, gammaSc,
                                                   scPocketP[k], scPocketT[k], Rsc, gammaSc);
                } else if (ph < 0.72) {
                    // Sealed internal compression (V0 -> V0 / Vi, Vi = 1.35 -> adiabatic PR ~ 1.51)
                    double u = (ph - 0.42) * (1.0 / 0.30);
                    double sh = fastSinQ1((0.5 * PI) * u);
                    double ch = fastSinQ1((0.5 * PI) * (1.0 - u));
                    double frac = sh * sh;
                    double sPi  = 2.0 * sh * ch;
                    vol = V0 * (1.0 - (1.0 - 1.0 / Vi) * frac);
                    dVdt = -V0 * ((1.0 - 1.0 / Vi) * (0.5 * PI / 0.30)) * sPi * rotorHz;
                    // Fast physical rotor tip-clearance leakage back toward inlet (1 sqrt, zero fastPowPos!)
                    double dpLeak = scPocketP[k] - pInletAbs;
                    double rhoLeak = scPocketM[k] / std::max(vol, 1e-5);
                    mSuc = (dpLeak >= 0.0) ? (-1.08e-5 * std::sqrt(2.0 * rhoLeak * dpLeak))
                                           : (+1.08e-5 * std::sqrt(2.0 * rhoAmb * (-dpLeak)));
                } else {
                    // Asymmetric helical discharge port uncovering: fast leading-edge opening excites 1x/2x/3x LPF!
                    double u = (ph - 0.72) * (1.0 / 0.28);
                    double vStart = V0 / Vi;
                    double vEnd = 0.16 * V0;
                    double sh = fastSinQ1((0.5 * PI) * u);
                    double ch = fastSinQ1((0.5 * PI) * (1.0 - u));
                    double frac = sh * sh;
                    double sPort = 2.0 * sh * ch;
                    vol = vStart + (vEnd - vStart) * frac;
                    dVdt = (vEnd - vStart) * (0.5 * PI / 0.28) * sPort * rotorHz;
                    double portShape = (u > 1e-6 && u < 1.0) ? (std::sqrt(u) * (1.0 - u * u)) : 0.0;
                    double aDis = 0.00114 * portShape;
                    // Positive mDis = pocket -> plenum; NEGATIVE mDis = violent +33..+57 kPa plenum backflow shock!
                    mDis = compressibleOrificeFlow(aDis, scPocketP[k], scPocketT[k], Rsc, gammaSc,
                                                   pDischAbs, tDisch, Rsc, gammaSc);
                }

                double maxStepM = 0.35 * scPocketM[k] / DT;
                mSuc = std::clamp(mSuc, -maxStepM, maxStepM * 2.5);
                mDis = std::clamp(mDis, -maxStepM * 2.5, maxStepM);

                double eIn  = (mSuc >= 0.0) ? (mSuc * cpSc * tInlet) : (mSuc * cpSc * scPocketT[k]);
                double eOut = (mDis >= 0.0) ? (mDis * cpSc * scPocketT[k]) : (mDis * cpSc * tDisch);
                double dm = (mSuc - mDis) * DT;
                double mNew = std::clamp(scPocketM[k] + dm, 9.0e-6, 0.018);
                double dTdt = ((eIn - eOut) - scPocketP[k] * dVdt - (mSuc - mDis) * cvSc * scPocketT[k])
                            / std::max(scPocketM[k] * cvSc, 1e-5);
                double tNew = std::clamp(scPocketT[k] + dTdt * DT, 220.0, 820.0);
                double pNew = std::clamp(mNew * Rsc * tNew / std::max(vol, 1e-5), 10000.0, 480000.0);

                scPocketM[k] = mNew;
                scPocketT[k] = tNew;
                scPocketP[k] = pNew;
                sumMdotSuc += mSuc;
                sumMdotDisch += mDis;
            }

            // 6. Real Compressible Bypass Valve Recirculation + 1D Air-Catcher Cold-Air Duct!
            double aByp = 0.00185 * scBypassOpen;
            double mdotBypass = compressibleOrificeFlow(aByp, pDischAbs, tDisch, Rsc, gammaSc,
                                                        pInletAbs, tInlet, Rsc, gammaSc);
            mdotBypass = std::clamp(mdotBypass, -0.45, 0.65);
            scMdotBypassLive = static_cast<float>(mdotBypass);
            scDischPulse = static_cast<float>(sumMdotDisch);

            double mdotInletNet = std::clamp(sumMdotSuc - mdotBypass, -0.55, 0.95);
            scInletVelLive = static_cast<float>(mdotInletNet / std::max(rhoAmb * 0.00665, 1e-4)); // 92 mm TB velocity
            pipes.stepScInletPipe(
                static_cast<float>(DT), static_cast<float>(mdotInletNet),
                static_cast<float>(pAmb), static_cast<float>(tAmb),
                static_cast<float>(rhoAmb), static_cast<float>(env.gravity),
                static_cast<float>(env.speedOfSoundMs())
            );

            // 7. Authentic Parasitic Crankshaft Supercharger Drive Torque (~80 hp Stock / ~105 hp Redeye 2.70L!)
            if (health.snapped) {
                scParasiticTorque = 0.0;
            } else {
                double mDotSc = (turboRpm / 60.0) * scDisp * rhoAmb * (1.0 - 0.85 * scBypassOpen);
                double deltaT = std::max(0.0, tCompOut - tAmb);
                double scPowerW = (mDotSc * 1005.0 * deltaT) / 0.88 + 420.0 * (turboRpm / 15000.0);
                scParasiticTorque = (omega > 10.0) ? std::clamp(scPowerW / omega, 0.0, 175.0) : 0.0;
            }
            bovVentLevel = static_cast<float>(std::clamp(std::abs(mdotBypass) * 2.2, 0.0, 1.0));
            lastWgOpen = 0.0;
            lastEgcvFrac = 0.0;
            return;
        }
        scBypassOpen = 1.0;
        scParasiticTorque = 0.0;

        if (!cfg.hasTurbo) {
            turboRpm = 0.0;
            turboRpm2 = 0.0;
            turboBoostPa = 0.0;
            turboChargeTempK = health.airboxC + 273.15;
            bovVentLevel = 0.0f;
            bovMdotLive = 0.0;
            surgeRevVelLive = 0.0;
            lastWgOpen = 0.0;
            lastEgcvFrac = 0.0;
            return;
        }

        // --- TOYOTA SUPRA 2JZ-GTE: Dual-Shaft Sequential CT12B #1/#2 + Greitzer (1976) 2-ODE Charge-Pipe Surge ---
        exhMassFlowSmooth += (std::max(0.0, totalExhMdot) - exhMassFlowSmooth) * (DT / 0.035);
        double altScale = pAmb / PhysicalConstants::AMBIENT_PRESSURE;
        double maxBoostBar = (ctrl.highBoostMode ? cfg.turboMaxBoostHighBar : cfg.turboMaxBoostStockBar) * altScale;
        double currentBoostBar = turboBoostPa * 1e-5;

        double highRpmTaper = (!ctrl.highBoostMode && rpm > 5400.0)
                            ? std::max(0.70, 1.0 - 0.33 * (rpm - 5400.0) / 1600.0) : 1.0;
        double lowRpmCap = std::clamp((rpm - 1780.0) / (ctrl.highBoostMode ? 1920.0 : 2120.0), 0.03, 1.0);
        double seqDip = 0.0;
        if (!ctrl.highBoostMode) {
            double d = (rpm - 4260.0) / 150.0;
            seqDip = 0.11 * fastExpNeg(0.5 * d * d); // Authentic ~25 Nm sequential transition dip @ 4.26k RPM
        }
        double effBoostTargetBar = std::max(0.05, maxBoostBar * highRpmTaper * lowRpmCap - seqDip);

        double wgOpen = std::clamp((currentBoostBar - (effBoostTargetBar - 0.06)) / 0.09, 0.0, 1.0);
        lastWgOpen = wgOpen;

        double seqSpool = std::clamp((rpm - 1550.0) / 1950.0, 0.08, 1.0);
        double thrDrive = std::clamp((mainThrottleActual - 0.04) / 0.25, 0.0, 1.0);
        bool unloadedRev = (ctrl.simMode == SimMode::FreeRev) || (ctrl.gear == 0 && ctrl.simMode == SimMode::RoadManual);
        double loadDriveScale = unloadedRev ? 0.44 : 1.0;
        double effectiveExhFlow = exhMassFlowSmooth * (1.0 - 0.88 * wgOpen) * seqSpool * loadDriveScale;

        double turbGain = ctrl.highBoostMode ? 148000.0 : 124000.0;
        double turbPower = turbGain * effectiveExhFlow * std::clamp((avgExhTempK - 320.0) / 680.0, 0.15, 1.85)
                         * (0.02 + 0.98 * thrDrive);
        double nNorm = turboRpm / cfg.turboMaxRpm;
        // Progressive high-speed compressor drag prevents artificial hard-pinning at 148,000 RPM!
        double highDrag = (nNorm > 0.88) ? (120000.0 * (nNorm - 0.88) * (nNorm - 0.88)) : 0.0;
        double compDrag = 34000.0 * nNorm * nNorm * nNorm + 950.0 * nNorm + highDrag;

        double effTurboInertia = cfg.turboInertia * (ctrl.highBoostMode ? 24.0 : 16.0);
        double turboOmega = turboRpm * TWO_PI / 60.0;
        double dOmega = ((turbPower - compDrag) / std::max(turboOmega, 250.0)) / effTurboInertia;
        // Real Greitzer reverse-flow stall braking slows turbo organically during closed-throttle compressor surge!
        // Stock recirculating Denso BOV relieves backpressure so stock shafts hold far more momentum across shifts!
        double revBrakeFrac = (thrDrive < 0.35) ? std::clamp(-compMdot / 0.14, 0.0, 1.5) : 0.0;
        if (thrDrive < 0.35) {
            double closedFrac = std::max(1.0 - thrDrive, revBrakeFrac);
            double surgeBrake = (ctrl.highBoostMode ? 1.45 : 0.72) * closedFrac;
            dOmega -= turboOmega * surgeBrake;
        }

        prevTurboRpm1 = turboRpm;
        turboRpm = std::clamp((turboOmega + dOmega * DT) * 60.0 / TWO_PI, std::min(14000.0, rpm*30.0), cfg.turboMaxRpm);
        double instAccel = (turboRpm - prevTurboRpm1) / DT;
        turboAccelSmooth += (instAccel - turboAccelSmooth) * (DT / 0.045);

        // Dual-Shaft Sequential CT12B #2 (EGCV pre-spool 3,400-4,050 RPM, parallel handoff 4,050-4,550 RPM!)
        double egcvFrac = (rpm < 3400.0) ? 0.0
                        : (rpm < 4050.0) ? (0.20 * (rpm - 3400.0) / 650.0)
                                         : (0.20 + 0.80 * std::clamp((rpm - 4050.0) / 500.0, 0.0, 1.0));
        lastEgcvFrac = egcvFrac;
        double floorRpm = std::min(14000.,rpm*30.);
        double targetT2Rpm = floorRpm + (turboRpm * 0.968 - floorRpm) * egcvFrac;
        double t2Tau = (targetT2Rpm > turboRpm2) ? 0.22 : 0.30;
        turboRpm2 += (targetT2Rpm - turboRpm2) * (DT / t2Tau);
        secondShaftAngle += turboRpm2*(TWO_PI/60)*DT;
        if (secondShaftAngle >= TWO_PI) secondShaftAngle-=TWO_PI;

        turboAngleRad += (turboRpm * TWO_PI / 60.0) * DT;
        if (turboAngleRad > TWO_PI) turboAngleRad -= TWO_PI;

        // Compressor boost coupled directly to shaft speed N (preserves exact 0.4-0.9s post-shift re-spool & dyno!)
        double nRel = std::max(0.0, (turboRpm - 18000.0) / (cfg.turboMaxRpm - 18000.0));
        double compMapBar = (nRel > 1e-6) ? (1.72 * fastPowPos(nRel, 1.85)) : 0.0;
        double targetBoostBar = std::min(effBoostTargetBar, compMapBar) * thrDrive;
        double boostTau = (targetBoostBar < currentBoostBar) ? 0.085 : (ctrl.highBoostMode ? 0.21 : 0.13);
        turboBoostPa += (targetBoostBar * 1e5 - turboBoostPa) * (DT / boostTau);
        turboBoostPa = std::clamp(turboBoostPa, 0.0, 1.85e5);

        // Authentic Stock SMIC (~52% eff) vs Stage-2 FMIC (~74% eff) coupled to live intercooler thermal mass!
        double pr = (pAmb + turboBoostPa) / std::max(pAmb, 20000.0);
        double prPow = (turboBoostPa <= 1.0) ? 1.0 : fastPowPos(pr, 0.2857);
        double tCompOut = tAmb * (1.0 + (prPow - 1.0) / 0.72);
        double icResidual = ctrl.highBoostMode ? 0.21 : 0.43;
        double icCoreK = health.intercoolerC + 273.15;
        turboChargeTempK = icCoreK + icResidual * std::max(0.0, tCompOut - icCoreK);

        // --- Greitzer (1976) 2-ODE Charge-Pipe Surge & Physical Vacuum-Diaphragm BOV ---
        // Stage-2 FMIC + 3" charge piping: Vp = 0.022 m^3, Lc = 1.25 m -> authentic 15-18 -> 9-13 Hz decaying STUTUTU!
        double Vp = ctrl.highBoostMode ? 0.022 : 0.0085;
        double Ac = ctrl.highBoostMode ? 0.0038 : 0.0032;
        double Lc = ctrl.highBoostMode ? 1.25 : 0.95;
        double cCharge = std::sqrt(1.395 * 287.5 * std::max(turboChargeTempK, 250.0));

        double dpPeak = std::min(effBoostTargetBar * 1.12, compMapBar) * 1e5;
        double dpShut = 0.54 * dpPeak;
        double mPeak  = 0.055 + 0.22 * nRel;
        double psiSteady = 0.0;
        if (compMdot >= 0.0) {
            double x = compMdot / std::max(mPeak, 0.02);
            if (x <= 1.0) {
                psiSteady = dpShut + (dpPeak - dpShut) * (3.0 * x * x - 2.0 * x * x * x);
            } else {
                double dx = x - 1.0;
                psiSteady = std::max(0.0, dpPeak * (1.0 - 0.40 * dx * dx));
            }
        } else {
            // Reverse flow back through spinning impeller: restoring parabolic stall resistance!
            psiSteady = dpShut + 4.0e5 * compMdot * compMdot;
        }
        // Near shutoff use a continuous cubic stall characteristic on
        // BOTH sides of zero flow. A parabolic reverse branch alone can
        // settle into steady backflow. Scale the effective flow area by
        // retained head as impeller incidence and separation increase.
        double stall = ctrl.highBoostMode ? std::clamp((0.18-mainThrottleActual)/0.13,0.,1.) : 0.;
        if (stall == 0.) surgeHead = std::max(1000.,dpPeak);
        double retained = std::clamp(dpPeak/std::max(surgeHead,1000.),0.,1.);
        double areaFrac = 1.-stall*0.72*(1.-retained);
        if (stall>0) {
            double width = 0.115*std::sqrt(std::clamp(dpPeak/55000.,0.01,1.));
            double x = std::clamp(compMdot/width,-4.,4.);
            double slope = 24000*std::clamp(dpPeak/4200.,0.,1.);
            double map = dpPeak*0.72 + slope*width*(x-x*x*x/3.) - 3400*compMdot;
            psiSteady += stall*(map-psiSteady);
        }
        compDpLag += (psiSteady - compDpLag) * (DT / (0.0038-0.0029*stall));

        // Live 68mm central throttle body outflow into intake plenum (coupled to live engine air swallowing at WOT!)
        double pPlenAvg = 0.5 * (pipes.plenumP[0] + pipes.plenumP[1]);
        double aTbTotal = tbOpenAreaPerCyl * static_cast<double>(cfg.numCylinders);
        double mdotTbRaw = compressibleOrificeFlow(
            aTbTotal, pAmb + chargePipeP, turboChargeTempK, 287.5, 1.395,
            std::max(10000.0, pAmb + pPlenAvg), 0.5 * (pipes.plenumT[0] + pipes.plenumT[1]), 287.5, 1.395
        );
        double mdotEngSwallow = std::max(0.0, exhMassFlowSmooth * 0.935) * std::clamp((mainThrottleActual - 0.10) / 0.30, 0.0, 1.0);
        double mdotTb = (mainThrottleActual > 0.12) ? std::max(mdotTbRaw, mdotEngSwallow) : std::max(0.0, mdotTbRaw);
        // Physical vacuum-diaphragm BOV: tight throttle gate kills cruise leak, charge-pressure gate bounds duration ~0.40s!
        double dpDiaphragm = chargePipeP - pPlenAvg;
        double pGate = std::clamp((chargePipeP - 6500.0) / 3500.0, 0.0, 1.0);
        double command = ctrl.highBoostMode ? 0.0 :
            std::clamp((dpDiaphragm - 18000.0) / 22000.0, 0.0, 1.0) *
            std::clamp((0.11 - mainThrottleActual) / 0.09, 0.0, 1.0) * pGate;
        diaphragmLift += (command - diaphragmLift) * DT / (command > diaphragmLift ? 0.005 : 0.010);
        double aBov = ctrl.highBoostMode ? 0.0 : 3.15e-3 * diaphragmLift;
        bovMdotLive = compressibleOrificeFlow(
            aBov, pAmb + chargePipeP, turboChargeTempK, 287.5, 1.395,
            pAmb, tAmb, 287.5, 1.395
        );
        bovMdotLive = std::clamp(bovMdotLive, 0.0, 0.55);

        double dMdot = (Ac * areaFrac / Lc) * (compDpLag - chargePipeP) - 4.5 * compMdot;
        compMdot = std::clamp(compMdot + dMdot * DT, -0.45, 0.65);
        double dPc = (cCharge * cCharge / Vp) * (compMdot - mdotTb - bovMdotLive);
        chargePipeP = std::clamp(chargePipeP + dPc * DT, -15000.0, 2.4e5);
        chargePipeMeanP += (chargePipeP - chargePipeMeanP) * (DT / 0.12);

        prevSurgeRevVel = surgeRevVelLive;
        // Divide by fixed Ac (NOT Ac*areaFrac!) -> monotonic decaying STUU-tu-tu-tu instead of inverted crescendo!
        surgeRevVelLive = ctrl.highBoostMode ? std::max(0.0, -compMdot) / std::max(rhoAmb * Ac, 1e-4) : 0.;
        double ventVis = ctrl.highBoostMode ? std::clamp(surgeRevVelLive / 38.0, 0.0, 1.0)
                                            : std::clamp(bovMdotLive / 0.14, 0.0, 1.0);
        bovVentLevel = static_cast<float>(std::max(ventVis, static_cast<double>(bovVentLevel) * 0.9994));
        if (bovVentLevel < 1e-6f) bovVentLevel = 0.0f;
    }

    void stepOnce(const SimControls& inCtrl, float& outExhL, float& outExhR, float& outDirL, float& outDirR) noexcept {
        const int nCyl = cfg.numCylinders;
        SimControls ctrl = inCtrl;
        if (ctrl.envFromControls) {
            env.altitudeM = std::clamp(ctrl.envAltitudeM, -500.0, 6000.0);
            env.ambientTempK = std::clamp(ctrl.envAmbientTempC, -30.0, 60.0) + 273.15;
            env.relHumidityPct = std::clamp(ctrl.envHumidityPct, 5.0, 100.0);
            env.roadGradePct = std::clamp(ctrl.envRoadGradePct, -15.0, 15.0);
        }
        updateAutoDrive(ctrl, omega*60/TWO_PI);
        const double rpm = std::max(0.0, omega * 60.0 / TWO_PI);

        // ManualAutoShiftFSM for RoadManual on F8 SVJ ISR (automated single-clutch) & F3 Hayabusa S.I.R.S. quickshifter
        // Strictly yields whenever caller explicitly holds clutch (ctrl.clutch >= 0.25 || clutchActual >= 0.25) or rpm <= 200!
        if (ctrl.simMode == SimMode::RoadManual && simTicksSinceReset > 0 &&
            (cfg.gearbox.hasAutomatedClutch || cfg.gearbox.hasQuickshifter)) {
            const double fdNow = ctrl.shortFinalDrive ? cfg.finalDriveAlt : cfg.finalDriveStd;
            const double effRed = effectiveRedlineRpm(ctrl);
            const int targetReq = std::clamp(ctrl.gear, 0, cfg.numGears);

            if (!manualShiftActive && ctrl.clutch < 0.25 && clutchActual < 0.25 && rpm > 200.0 && targetReq != actualGear) {
                if (cfg.gearbox.hasAutomatedClutch && targetReq > 0 && actualGear > 0) {
                    // F8 SVJ 52 ms Corsa ISR upshift or 95 ms auto-blip downshift
                    manualShiftActive = true;
                    manualShiftFrom = actualGear;
                    manualShiftTo = targetReq;
                    manualShiftTimer = 0.0;
                    manualShiftSwapped = false;
                    manualShiftIsQs = false;
                    if (targetReq > actualGear) {
                        manualShiftDur = 0.052;
                        if (ctrl.throttle > 0.55 && rpm > effRed * 0.55) {
                            shiftSparkCutTimer = cfg.gearbox.shiftCutSec[std::clamp(actualGear, 0, 6)];
                        }
                    } else {
                        manualShiftDur = 0.095;
                        double lowerRpm = (vehicleSpeed / cfg.rearTireRadius) * (cfg.gearRatios[targetReq] * fdNow) * 60.0 / TWO_PI;
                        manualShiftBlipTarget = std::min(effRed * 0.96, lowerRpm * 1.03);
                    }
                    tx.triggerShift(cfg, actualGear, targetReq, vehicleSpeed, fdNow, health.viscosity);
                    txPendingTargetGear = targetReq;
                } else if (cfg.gearbox.hasAutomatedClutch && actualGear == 0 && targetReq > 0) {
                    // F8 SVJ standstill N -> 1 ISR hydraulic engagement
                    manualShiftActive = true;
                    manualShiftFrom = 0;
                    manualShiftTo = targetReq;
                    manualShiftTimer = 0.0;
                    manualShiftDur = 0.048;
                    manualShiftSwapped = false;
                    manualShiftIsQs = false;
                    tx.triggerShift(cfg, 0, targetReq, vehicleSpeed, fdNow, health.viscosity);
                    txPendingTargetGear = targetReq;
                } else if (cfg.gearbox.hasQuickshifter && actualGear >= 1 && targetReq == actualGear + 1 &&
                           ctrl.throttle > 0.35 && rpm > 3000.0) {
                    // F3 Hayabusa S.I.R.S. WOT clutchless quickshifter upshift (44-56 ms spark cut + dog unload!)
                    manualShiftActive = true;
                    manualShiftFrom = actualGear;
                    manualShiftTo = targetReq;
                    manualShiftTimer = 0.0;
                    manualShiftDur = cfg.gearbox.shiftCutSec[std::clamp(actualGear, 0, 6)];
                    manualShiftSwapped = false;
                    manualShiftIsQs = true;
                    shiftSparkCutTimer = manualShiftDur;
                    tx.triggerShift(cfg, actualGear, targetReq, vehicleSpeed, fdNow, health.viscosity);
                    txPendingTargetGear = targetReq;
                } else if (cfg.gearbox.hasQuickshifter && actualGear >= 2 && targetReq == actualGear - 1 &&
                           ctrl.throttle < 0.15 && rpm > 2400.0) {
                    // F3 Hayabusa S.I.R.S. closed-throttle auto-blip downshift
                    manualShiftActive = true;
                    manualShiftFrom = actualGear;
                    manualShiftTo = targetReq;
                    manualShiftTimer = 0.0;
                    manualShiftDur = 0.135;
                    manualShiftSwapped = false;
                    manualShiftIsQs = true;
                    double lowerRpm = (vehicleSpeed / cfg.rearTireRadius) * (cfg.gearRatios[targetReq] * fdNow) * 60.0 / TWO_PI;
                    manualShiftBlipTarget = std::min(effRed * 0.95, lowerRpm * 1.03);
                    tx.triggerShift(cfg, actualGear, targetReq, vehicleSpeed, fdNow, health.viscosity);
                    txPendingTargetGear = targetReq;
                }
            }

            if (manualShiftActive) {
                manualShiftTimer += DT;
                const double t = manualShiftTimer;
                const double dur = std::max(manualShiftDur, 0.030);
                if (!manualShiftIsQs) {
                    // F8 SVJ ISR
                    if (manualShiftFrom == 0) {
                        ctrl.clutch = 1.0;
                        if (!manualShiftSwapped && t >= 0.024) manualShiftSwapped = true;
                    } else if (manualShiftTo > manualShiftFrom) {
                        if (t < 0.010) ctrl.clutch = std::clamp(t / 0.010, 0.0, 1.0);
                        else if (t < 0.040) {
                            ctrl.clutch = 1.0;
                            if (!manualShiftSwapped && t >= 0.024) manualShiftSwapped = true;
                        } else {
                            ctrl.clutch = std::clamp(1.0 - (t - 0.040) / std::max(dur - 0.040, 0.008), 0.0, 1.0);
                        }
                    } else {
                        if (t < 0.014) ctrl.clutch = std::clamp(t / 0.014, 0.0, 1.0);
                        else if (t < 0.062) {
                            ctrl.clutch = 1.0;
                            if (!manualShiftSwapped && t >= 0.038) manualShiftSwapped = true;
                            if (rpm < manualShiftBlipTarget * 0.99) {
                                double b = std::clamp(0.38 + 0.00045 * (manualShiftBlipTarget - rpm), 0.38, 0.92);
                                ctrl.throttle = std::max(ctrl.throttle, b);
                            }
                        } else {
                            ctrl.clutch = std::clamp(1.0 - (t - 0.062) / std::max(dur - 0.062, 0.012), 0.0, 1.0);
                        }
                    }
                } else {
                    // F3 Hayabusa S.I.R.S. Quickshifter
                    if (manualShiftTo > manualShiftFrom) {
                        double u = std::clamp(t / dur, 0.0, 1.0);
                        ctrl.clutch = (u >= 0.20 && u <= 0.55) ? (0.58 * std::sin(PI * (u - 0.20) / 0.35)) : 0.0;
                        if (!manualShiftSwapped && u >= 0.30) manualShiftSwapped = true;
                    } else {
                        if (t < 0.018) ctrl.clutch = std::clamp(t / 0.018, 0.0, 1.0);
                        else if (t < 0.095) {
                            ctrl.clutch = 1.0;
                            if (!manualShiftSwapped && t >= 0.055) manualShiftSwapped = true;
                            if (rpm < manualShiftBlipTarget * 0.99) {
                                double b = std::clamp(0.34 + 0.00040 * (manualShiftBlipTarget - rpm), 0.34, 0.85);
                                ctrl.throttle = std::max(ctrl.throttle, b);
                            }
                        } else {
                            ctrl.clutch = std::clamp(1.0 - (t - 0.095) / std::max(dur - 0.095, 0.015), 0.0, 1.0);
                        }
                    }
                }
                ctrl.gear = manualShiftSwapped ? manualShiftTo : manualShiftFrom;
                if (t >= dur) {
                    manualShiftActive = false;
                    ctrl.gear = manualShiftTo;
                }
            } else if (cfg.gearbox.hasAutomatedClutch && actualGear > 0 && vehicleSpeed < 2.2 &&
                       ctrl.clutch < 0.25 && ctrl.throttle < 0.20) {
                // F8 ISR standstill anti-stall clutch management (smoothly engages as throttle opens!)
                double slipHold = std::clamp(1.0 - ctrl.throttle / 0.18, 0.0, 0.94)
                                * std::clamp((2.2 - vehicleSpeed) / 1.5, 0.0, 1.0);
                ctrl.clutch = std::max(ctrl.clutch, slipHold);
            }
        } else {
            manualShiftActive = false;
        }

        const double meanPistonSpeed = 2.0 * cfg.stroke * rpm / 60.0;
        const double dThetaRad = omega * DT;
        const double pAmb = env.ambientPressurePa();
        const double tAmb = env.ambientTempK;
        const double rhoAmb = env.airDensityKgM3();

        health.protectedMode = !ctrl.damageEnabled || ctrl.simMode == SimMode::AutoDrive ||
            ctrl.simMode == SimMode::DynoSweep || ctrl.simMode == SimMode::DynoHold;
        const int reqGear = std::clamp(ctrl.gear, 0, cfg.numGears);
        ctrl.gear = reqGear;
        if (ctrl.gear != health.poppedGear) health.poppedGear = 0;
        if (ctrl.triggerShiftGrind && !grindHeld && ctrl.simMode == SimMode::RoadManual) {
            int g = std::clamp(ctrl.grindGear,0,cfg.numGears);
            double shaft = vehicleSpeed * cfg.gearRatios[g] *
                (ctrl.shortFinalDrive ? cfg.finalDriveAlt : cfg.finalDriveStd) / cfg.rearTireRadius;
            health.grind(cfg,g,omega-shaft);
        }
        grindHeld = ctrl.triggerShiftGrind;
        // Preserve already-ruined synchro pop-out behavior even if D is toggled OFF;
        // new synchro wear is still blocked in MechanicalHealth::grind() when protectedMode is true.
        bool newlyPopped = false;
        if (ctrl.gear && !health.poppedGear &&
            health.synchro[ctrl.gear]>=1 && ctrl.clutch<0.5 &&
            std::abs(prevTorqueSmooth)>0.12*cfg.maxClutchTorque) {
            health.poppedGear=ctrl.gear;
            health.clunk=0.7f;
            newlyPopped = true;
        }
        bool rejectedStripped = (reqGear > 0) && health.isGearStripped(reqGear) && (reqGear != lastRequestedGear);
        lastRequestedGear = reqGear;
        if ((ctrl.gear > 0 && health.isGearStripped(ctrl.gear)) || health.poppedGear == ctrl.gear) {
            ctrl.gear = 0;
            if (newlyPopped || rejectedStripped) ++gearDropSeq;
        }
        actualGear = ctrl.gear;
        if (simTicksSinceReset == 0) {
            prevTxGear = actualGear; // Init-sync guard: initial gear at t=0 never fires a phantom shift transient!
        } else if (actualGear != prevTxGear) {
            if (actualGear == txPendingTargetGear) {
                txPendingTargetGear = -1; // Stage-1 unlatch already triggered at ISR/QS FSM entry
            } else {
                double fdShift = ctrl.shortFinalDrive ? cfg.finalDriveAlt : cfg.finalDriveStd;
                tx.triggerShift(cfg, prevTxGear, actualGear, vehicleSpeed, fdShift, health.viscosity);
            }
            prevTxGear = actualGear;
        }
        ++simTicksSinceReset;
        const bool rawStarterCmd = ctrl.starterHeld;
        const bool elecAvailable = health.protectedMode || (health.charge > 0.02 && health.starterC < 190.0);
        const bool solenoidCmd   = rawStarterCmd && elecAvailable;
        const bool crankAllowed  = solenoidCmd && !health.locked();
        if (health.locked()) { ctrl.ignitionOn = false; ctrl.starterHeld = false; }
        if (!elecAvailable)  { ctrl.starterHeld = false; }
        if (solenoidCmd && !prevSolenoidCmd) {
            starterEngagePending = true;
            starterSeizedPending = health.locked();
            if (!starterEngaged) starterThrowTimer = 0.0f;
        }
        prevSolenoidCmd = solenoidCmd;
        lastSolenoidCmd = solenoidCmd;
        if (ctrl.gear != prevGear) clutchLocked = false;
        updateDME(ctrl, rpm);

        const double maxTbArea = 0.25 * PI * cfg.throttleDiam * cfg.throttleDiam;
        double mainPlateArea = 0.0;
        if (mainThrottleActual > 1e-6) {
            double thrPow = (mainThrottleActual >= 1.0) ? 1.0 : fastPowPos(mainThrottleActual, 1.15);
            double alphaRad = (0.999 * thrPow) * (0.5 * PI);
            mainPlateArea = maxTbArea * (1.0 - std::cos(alphaRad)) * 0.95;
        }
        // Linear IACV idle-air bypass orifice sized with 2x cold-flare/anti-stall headroom across all 7 engines
        double iacvMaxArea = 0.0105 * cfg.displacementCyl * (cfg.idleRpm / 850.0);
        // Continuous overrun burble air bypass scaled by cfg.overrunBurbleGain (subtle on GT3/RE650, zero on commuters!)
        bool turboVentQuiet = (!cfg.hasTurbo) || (bovVentLevel < 0.22f);
        double burbleBypassArea = (cfg.hasOverrunBurble && cfg.overrunBurbleGain > 0.01f
                                && overrunBurbleTimer > 0.0 && ctrl.throttle < 0.03 && turboVentQuiet)
                                ? (0.016 * cfg.overrunBurbleGain * cfg.displacementCyl) : 0.0;
        double tbOpenArea = mainPlateArea + iacvActual * iacvMaxArea + burbleBypassArea;

        float cylInMdot[MAX_CYLINDERS]{};
        float cylExMdot[MAX_CYLINDERS]{};
        float cylTempF[MAX_CYLINDERS]{};

        double totalGasTorque = 0.0;
        double totalInertTorque = 0.0;
        double maxCyclePeakP = pAmb;
        double sumImep = 0.0;
        double sumVE = 0.0;
        double totalExhMdot = 0.0;

        float blockExciteL = 0.0f, blockExciteR = 0.0f;
        float valveExciteL = 0.0f, valveExciteR = 0.0f;
        float blowdownTurbL = 0.0f, blowdownTurbR = 0.0f;
        float injExcite = 0.0f;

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

        // Real-ECU Hysteresis DFCO Latch:
        //   - Engages ONLY on off-throttle decel above 2.05x idle (NEVER fights idle or cold-start flare!)
        //   - Stays active through coastdown until rpm drops below rate-aware dfcoResumeRpm (~1.30x..1.65x idle)
        {
            double dfcoEngageRpm = targetIdleRpmLive * ((cfg.id == EngineId::LamborghiniAventador_SVJ) ? 2.35 : 2.05);
            double dfcoCapMult   = (cfg.id == EngineId::LamborghiniAventador_SVJ) ? 2.15 : 1.68;
            double dfcoRateGain  = (cfg.id == EngineId::LamborghiniAventador_SVJ) ? 0.24 : (cfg.isITB ? 0.06 : 0.13);
            double dfcoResumeRpm = std::min(targetIdleRpmLive * dfcoCapMult,
                targetIdleRpmLive * 1.26 + std::max(0.0, -rpmDotIdleSmooth) * dfcoRateGain);
            bool dfcoAllowed = (ctrl.throttle < 0.025 && coldStartFlareTimer <= 0.0
                             && overrunBurbleTimer <= 0.0 && !dynoSweepActive && ctrl.ignitionOn);
            if (!dfcoAllowed) {
                dfcoActive = false;
            } else if (!dfcoActive && rpm > dfcoEngageRpm) {
                dfcoActive = true;
            } else if (dfcoActive && rpm <= dfcoResumeRpm) {
                dfcoActive = false;
            }
        }
        // Authentic Crank/Cam Position Sensor Sync Gate (2 crank revolutions before firing from cold stop!)
        if (ctrl.ignitionOn && omega > 1.0) {
            crankSyncAngleRad = std::min(crankSyncAngleRad + dThetaRad, 8.0 * TWO_PI);
        } else if (!ctrl.ignitionOn || omega < 1.0) {
            crankSyncAngleRad = 0.0;
            wasCrankingCold = true;
        }
        const bool camSynced = (crankSyncAngleRad >= 2.0 * TWO_PI);

        // Advance crank angle before evaluating cylinders so post-step crankAngle & cyl[i] state are 100% synchronized!
        crankAngle += dThetaRad;
        if (crankAngle >= FOUR_PI) crankAngle -= FOUR_PI;

        // Compute sin/cos(crankAngle) ONCE and rotate per cylinder via exact angle-difference identity!
        const double crankDeg = crankAngle * RAD2DEG;
        const double sinCrank = std::sin(crankAngle);
        const double cosCrank = std::cos(crankAngle);

        for (int i = 0; i < nCyl; ++i) {
            auto& c = cyl[i];
            int bank = cfg.cylBank[i];
            double thetaDeg = wrap720(crankDeg - cfg.firingOffsetDeg[i]);

            const double sCyl = sinCrank * cfg.firingOffsetCos[i] - cosCrank * cfg.firingOffsetSin[i];
            const double cCyl = cosCrank * cfg.firingOffsetCos[i] + sinCrank * cfg.firingOffsetSin[i];
            auto kin = computeKinematicsSinCos(cfg, sCyl, cCyl);
            const double invVol = 1.0 / kin.volume;
            double dVdt = kin.dVdTheta * omega;

            double uIn = (thetaDeg - ivoDeg) / inDurDeg;
            double inLift = (uIn > 0.0 && uIn < 1.0) ? (evalCamLift(uIn) * cfg.intakeMaxLift) : 0.0;
            double uEx = (thetaDeg - evoDeg) / exDurDeg;
            double exLift = (uEx > 0.0 && uEx < 1.0) ? (evalCamLift(uEx) * cfg.exhaustMaxLift) : 0.0;

            // Finite-width jittered valvetrain lash-seating impulse (eliminates coherent 36x/42x Dirac comb!)
            const float vlvCharScale = (cfg.id == EngineId::PorscheGT3_992) ? 1.00f
                                     : (cfg.id == EngineId::LamborghiniAventador_SVJ) ? 0.72f
                                     : (cfg.isMotorcycle) ? 1.05f : 0.68f;
            if (uIn > 0.1 && uIn < 0.5 && c.prevUIn <= 0.1) {
                c.inSeatThresh = 1.0 + 0.004 * static_cast<double>(randSigned());
            }
            if (uEx > 0.1 && uEx < 0.5 && c.prevUEx <= 0.1) {
                c.exSeatThresh = 1.0 + 0.004 * static_cast<double>(randSigned());
            }
            if (c.prevUIn > 0.5 && c.prevUIn < c.inSeatThresh && uIn >= c.inSeatThresh) {
                double vSeat = (cfg.intakeMaxLift * (omega * RAD2DEG) / std::max(inDurDeg, 120.0)) * 0.85;
                double vSeatEff = std::sqrt(vSeat * vSeat + 0.18 * 0.18);
                float areaScale = static_cast<float>((cfg.intakeValveDiam * cfg.intakeValveDiam * cfg.intakeValvesPerCyl) / 0.0020);
                float imp = static_cast<float>(std::min(vSeatEff, 4.5)) * std::clamp(areaScale, 0.25f, 1.8f) * vlvCharScale * 1.80f
                          * (0.80f + 0.35f * randSigned());
                if (bank == 0) valveExciteL += imp; else valveExciteR += imp;
            }
            if (c.prevUEx > 0.5 && c.prevUEx < c.exSeatThresh && uEx >= c.exSeatThresh) {
                double vSeat = (cfg.exhaustMaxLift * (omega * RAD2DEG) / std::max(exDurDeg, 120.0)) * 0.85;
                double vSeatEff = std::sqrt(vSeat * vSeat + 0.18 * 0.18);
                float areaScale = static_cast<float>((cfg.exhaustValveDiam * cfg.exhaustValveDiam * cfg.exhaustValvesPerCyl) / 0.0018);
                float imp = static_cast<float>(std::min(vSeatEff, 4.5)) * std::clamp(areaScale, 0.25f, 1.8f) * vlvCharScale * 2.00f
                          * (0.80f + 0.35f * randSigned());
                if (bank == 0) valveExciteL += imp; else valveExciteR += imp;
            }
            c.prevUIn = uIn;
            c.prevUEx = uEx;
            c.prevInLift = inLift;
            c.prevExLift = exLift;

            double xb = std::clamp(c.mBurned / std::max(c.m, 1e-7), 0.0, 1.0);
            // The previous step finishes with this exact T and composition.
            auto gp = c.lastGp;
            c.P = std::clamp(c.m * gp.R * c.T * invVol, 8000.0, 2.2e7);

            double aEffIn = (inLift > 1e-6)
                ? (valveEffectiveArea(inLift, cfg.intakeValveDiam, cfg.valveStemDiam, cfg.intakeValvesPerCyl, false) * cfg.portCdScale * cylCdTrim[i])
                : 0.0;
            double aEffEx = (exLift > 1e-6)
                ? (valveEffectiveArea(exLift, cfg.exhaustValveDiam, cfg.valveStemDiam, cfg.exhaustValvesPerCyl, true) * cfg.portCdScale * cylCdTrim[i])
                : 0.0;

            if (health.valveFloat > 0 && (thetaDeg>630 || thetaDeg<100))
                aEffEx += health.valveFloat*0.05*cfg.pistonArea;
            double mdotIn = 0.0;
            double gpInH  = 0.0;
            if (aEffIn > 1e-10) {
                double pInPort = std::max(6000.0, pAmb + pipes.intakeRunners[i].p[0]);
                double TInPort = pipes.intakeRunners[i].T[0];
                auto gpIn = gas.evalFresh(TInPort);
                gpInH = gpIn.h;
                mdotIn = compressibleOrificeFlow(aEffIn, pInPort, TInPort, gpIn.R, gpIn.gamma,
                                                 c.P, c.T, gp.R, gp.gamma);
            }

            double mdotEx = 0.0;
            double gpExH  = 0.0;
            if (aEffEx > 1e-10) {
                double pExPort = std::max(6000.0, pAmb + pipes.exhPrimaries[i].p[0]);
                double TExPort = pipes.exhPrimaries[i].T[0];
                auto gpEx = gas.evalBurned(TExPort);
                gpExH = gpEx.h;
                mdotEx = compressibleOrificeFlow(aEffEx, c.P, c.T, gp.R, gp.gamma,
                                                 pExPort, TExPort, gpEx.R, gpEx.gamma);
                // Choked/high-Mach EVO exhaust-valve curtain blowdown shear turbulence (Curle 1955 / Davies 1988)
                if (mdotEx > 1e-5 && aEffEx > 1e-8 && c.P > pExPort) {
                    float ma2 = std::min(static_cast<float>((c.P - pExPort) / pExPort) * 1.18f, 1.0f);
                    float bdDrive = std::sqrt(static_cast<float>(aEffEx)) * 0.78f * ma2;
                    if (bank == 0) blowdownTurbL += bdDrive; else blowdownTurbR += bdDrive;
                }
            }

            double maxFlow = 0.25 * c.m / DT;
            mdotIn = std::clamp(mdotIn, -maxFlow, maxFlow * 3.0);
            mdotEx = std::clamp(mdotEx, -maxFlow * 2.0, maxFlow);

            cylInMdot[i] = static_cast<float>(mdotIn);
            cylExMdot[i] = static_cast<float>(mdotEx);
            cylTempF[i] = static_cast<float>(c.T);
            totalExhMdot += std::max(0.0, mdotEx);

            if (c.prevThetaDeg < ivcDeg && thetaDeg >= ivcDeg) {
                double trappedFreshAir = std::max(0.0, c.m - c.mBurned);
                double mRefAir = (pAmb * cfg.displacementCyl) / (gas.R_fresh * tAmb);
                c.lastVE = std::clamp(trappedFreshAir / mRefAir, 0.0, 2.85);

                // BS6 Soft Rev Limiter (Swift): progressive staggered fuel cut with hard ceiling +45 RPM (zero unloaded overshoot!)
                bool limCutCyl = revLimiterCut;
                if (cfg.softRevLimiter && revLimiterCut) {
                    ++softCutCounter;
                    if (rpmRevSmooth >= effectiveRevCutRpm(ctrl) + 45.0) {
                        limCutCyl = true;
                    } else {
                        limCutCyl = ((softCutCounter & 1) == 0);
                    }
                }
                c.cutThisCycle = (!ctrl.ignitionOn) || (!camSynced) || limCutCyl || dfcoActive;

                // Continuous overrun burble scaled by cfg.overrunBurbleGain
                bool doBurble = cfg.hasOverrunBurble && (cfg.overrunBurbleGain > 0.01f)
                             && (overrunBurbleTimer > 0.0) && (ctrl.throttle < 0.03) && turboVentQuiet;

                if (!c.cutThisCycle && trappedFreshAir > 1e-6) {
                    if (doBurble) {
                        float probGate = 1.0f - 1.6f * std::clamp(cfg.overrunBurbleGain, 0.10f, 0.90f);
                        bool popChance = (randSigned() > probGate);
                        c.isBurbleCycle = popChance;
                        double retardBase = (cfg.overrunBurbleGain < 0.35f) ? 48.0 : 66.0;
                        c.targetSparkDeg = retardBase + 26.0 * (0.5 + 0.5 * randSigned());
                        c.cycleAfr = PhysicalConstants::STOICH_AFR;
                        double fuelFrac = (cfg.id == EngineId::RoyalEnfield_650) ? 0.075
                                        : (0.09 + 0.20 * static_cast<double>(cfg.overrunBurbleGain));
                        c.mFuel = popChance ? (trappedFreshAir / PhysicalConstants::STOICH_AFR) * fuelFrac : 0.0;
                    } else {
                        c.isBurbleCycle = false;
                        c.targetSparkDeg = wrap720(720.0 - sparkAdvanceDeg);
                        c.cycleAfr = targetAfr;
                        if (shiftSparkCutTimer > 0.0 && cfg.gearbox.hasShiftSparkCut) {
                            bool hotWot = (throttleActual > 0.55 && rpm > effectiveRedlineRpm(ctrl) * 0.55);
                            c.mFuel = hotWot ? ((trappedFreshAir / targetAfr) * cfg.gearbox.shiftCutFuelFrac) : 0.0;
                        } else {
                            c.mFuel = trappedFreshAir / targetAfr;
                        }
                    }
                    // Include injected fuel mass inside cylinder mass c.m (exact mass conservation!)
                    c.m += c.mFuel;
                    c.fuelCycleMass = c.mFuel;
                    c.fuelInjected = (c.mFuel > 1e-8);
                    if (c.fuelInjected) {
                        float injBase = (cfg.injectorsPerCyl >= 2) ? 0.11f : 0.12f;
                        injExcite += (injBase * static_cast<float>(cfg.injectorsPerCyl) * cachedInvSqrtNCyl)
                                   * (0.85f + 0.30f * randSigned());
                    }
                    // Update pressure consistently with added fuel vapor mass before locking P_ivc!
                    double xbPost = std::clamp(c.mBurned / std::max(c.m, 1e-7), 0.0, 1.0);
                    auto gpPost = gas.eval(c.T, xbPost);
                    c.P = std::clamp(c.m * gpPost.R * c.T / kin.volume, 8000.0, 2.2e7);
                } else {
                    c.isBurbleCycle = false;
                    c.mFuel = 0.0; c.fuelCycleMass = 0.0; c.fuelInjected = false;
                }
                c.P_ivc = c.P; c.T_ivc = c.T; c.V_ivc = kin.volume;
                c.combActive = false; c.combDone = false; c.hasFiredThisCycle = false; c.prevXb = 0.0;
                // Heywood (Ch. 9.4) residual-gas & load-dependent ignition-delay + IMEP COV (exact zero mean!)
                double loadQuiet = std::clamp(throttleActual * 1.35, 0.0, 1.0);
                double idleCovMult = 1.0 + (1.0 - loadQuiet) * (1.25 + 3.5 * std::min(xb, 0.30));
                double g1 = (randSigned() + randSigned()) * 0.55;
                double g2 = (randSigned() + randSigned()) * 0.55;
                c.cycleDispersion  = std::clamp(1.0 + cfg.cyclicDispersion * idleCovMult * g1, 0.84, 1.18);
                c.cycleSparkJitter = std::clamp(cfg.cyclicDispersion * idleCovMult * 65.0 * g2, -4.5, 4.5);
                c.cycleEffJitter   = std::clamp(1.0 + cfg.cyclicDispersion * idleCovMult * 0.55 * g1, 0.90, 1.10);
            }

            // Cycle-latched spark angle with Heywood zero-mean ignition kernel delay jitter
            double sparkDeg = c.isBurbleCycle ? c.targetSparkDeg : wrap720(720.0 - sparkAdvanceDeg + c.cycleSparkJitter);

            bool crossedSpark = false;
            if (!c.combActive && !c.combDone && c.fuelInjected && c.mFuel > 1e-8 && ctrl.ignitionOn && camSynced &&
                (!revLimiterCut || cfg.softRevLimiter) && (shiftSparkCutTimer <= 0.0)) {
                if (thetaDeg >= c.prevThetaDeg) crossedSpark = (c.prevThetaDeg < sparkDeg && thetaDeg >= sparkDeg);
                else crossedSpark = (c.prevThetaDeg < sparkDeg || thetaDeg >= sparkDeg);
            }
            c.sparkNow = false;
            if (crossedSpark) {
                c.combActive = true;
                c.hasFiredThisCycle = true;
                c.sparkAngleDeg = sparkDeg;
                double idleBurnScale = (cfg.layout == EngineLayout::ParallelTwin270) ? 5.0 : 8.5;
                double dur = (cfg.baseBurnDurDeg + 1.35 * (rpm / 1000.0) + idleBurnScale * (1.0 - throttleActual)) * c.cycleDispersion;
                if (c.isBurbleCycle) dur = cfg.hasTurbo ? 34.0 : ((cfg.id == EngineId::LamborghiniAventador_SVJ) ? 24.0 : 28.0);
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
                    double xbNow = 1.0 - fastExpNeg(5.0 * u * u * u);
                    double dXb = std::max(0.0, xbNow - c.prevXb);
                    c.prevXb = xbNow;

                    double dmFuelBurn = std::min(c.mFuel, c.fuelCycleMass * dXb);
                    c.mFuel -= dmFuelBurn;
                    c.fuelBurnedCycle += dmFuelBurn;
                    double dmBurnedGas = dmFuelBurn * (1.0 + c.cycleAfr);
                    c.mBurned = std::min(c.m, c.mBurned + dmBurnedGas);

                    double oxyFactor = std::min(1.0, c.cycleAfr / PhysicalConstants::STOICH_AFR);
                    qDotComb = (dmFuelBurn / DT) * PhysicalConstants::FUEL_LHV * (0.980 * c.cycleEffJitter) * oxyFactor;
                    if (relDeg < 14.0) c.sparkNow = true;
                } else if (relDeg > c.burnDurDeg) {
                    c.mFuel = 0.0; // Consume final 0.67% Wiebe tail so zero stale fuel residue persists across cycles!
                    c.combActive = false; c.combDone = true;
                }
            }

            bool isGasEx = (inLift > 1e-4 || exLift > 1e-4);
            // Woschni (1967): C2 combustion-turbulence term stays active across ENTIRE combustion & expansion until EVO!
            bool woschniCombExp = c.combActive || (c.hasFiredThisCycle && !isGasEx && (thetaDeg < evoDeg || thetaDeg > 650.0));
            // Sample the slowly changing heat transfer coefficient at
            // 24 kHz, but follow firing pressure and wall flux every tick.
            if (c.combActive || ((health.ticks+i)&3)==0 || c.heatTransfer==0) {
                double pMotored = woschniCombExp ? c.P_ivc*fastPowPos(c.V_ivc*invVol,1.33) : c.P;
                c.heatTransfer = woschniHeatTransferCoeff(
                    cfg.bore,cfg.displacementCyl,c.P,c.T,meanPistonSpeed,
                    pMotored,c.P_ivc,c.T_ivc,c.V_ivc,isGasEx,woschniCombExp,
                    cfg.boreNeg02,gp.invT053);
            }
            double aWall = 2.02 * cfg.pistonArea + PI * cfg.bore * kin.dispFromTDC;
            double tWallMean = wallTemperature;
            double qDotWall = c.heatTransfer * aWall * (c.T - tWallMean);
            health.wallJ += qDotWall*DT;
            if (c.combActive) health.maxPressure = std::max(health.maxPressure,c.P*1e-5);

            // Exact NASA-7 integrated sensible enthalpy transfer (h_in(T) - u_cyl(T)), eliminating -24% inflow cooling error!
            double dE_in = (mdotIn >= 0.0) ? mdotIn * (gpInH - gp.u) : mdotIn * (gp.R * c.T);
            double dE_ex = (mdotEx >= 0.0) ? -mdotEx * (gp.R * c.T) : -mdotEx * (gpExH - gp.u);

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
            if (c.portEgrMass > 0.0) {
                c.portEgrMass *= 0.99990; // realistic turbulent mixing purge in intake tract
                if (c.portEgrMass < 1e-18) c.portEgrMass = 0.0;
            }
            if (mdotEx > 0.0) {
                c.mBurned -= (mdotEx * DT) * xb;
                // Advect unburned fuel from spark-cut cylinder into exhaust collector for physical WOT shift crack!
                if (c.mFuel > 1e-9 && !c.combActive && !c.hasFiredThisCycle && cfg.gearbox.hasShiftSparkCut) {
                    double dmFuelEx = std::min(c.mFuel, (mdotEx * DT) * (c.mFuel / std::max(c.m, 1e-6)));
                    c.mFuel -= dmFuelEx;
                    pipes.primUnburnedFuel[bank] = std::min(
                        pipes.primUnburnedFuel[bank] + static_cast<float>(dmFuelEx),
                        cfg.gearbox.shiftCutMaxFuelKg
                    );
                }
            }
            else if (mdotEx < 0.0) c.mBurned -= (mdotEx * DT) * 1.00; // Exhaust backflow is 100% burned gas!
            c.mBurned = std::clamp(c.mBurned, 0.0, mNew);

            double dTdt = (qDotComb - qDotWall - c.P * dVdt + dE_in + dE_ex) / std::max(c.m * gp.cv, 1e-6);
            c.T = std::clamp(c.T + dTdt * DT, 220.0, 3550.0);
            c.m = mNew;

            double xbNew = std::clamp(c.mBurned / c.m, 0.0, 1.0);
            auto gpNew = gas.eval(c.T, xbNew);
            c.lastGp = gpNew;

            c.P = std::clamp(c.m * gpNew.R * c.T * invVol, 8000.0, 2.2e7);

            // Intensive dP/dt Combustion Block Excitation (bore-invariant!) + Piston-Slap Side-Thrust
            double dPdt = (c.P - c.prevP) / DT;
            if (dPdt > 1.0e7) {
                float rawImp = static_cast<float>((dPdt - 1.0e7) * 7.5e-10) * cachedBoreScale;
                float blkImp = rawImp / (1.0f + 0.85f * rawImp);
                if (bank == 0) blockExciteL += blkImp; else blockExciteR += blkImp;
            }
            // Piston-slap lateral side-thrust at TDC/BDC reversal: F_side = (F_gas + F_inert + m_r*g*cos(psi)) * tan(phi)
            if ((c.prevRodSin <= 0.0 && kin.rodAngleSin > 0.0) || (c.prevRodSin >= 0.0 && kin.rodAngleSin < 0.0)) {
                double fNetAxial = (c.P - pAmb) * cfg.pistonArea
                                 - cfg.massRecip * (kin.pistonAccPerW2 * omega * omega)
                                 - cfg.massRecip * env.gravity * cfg.bankGravityCos;
                float slapImp = static_cast<float>(std::min(std::abs(fNetAxial) * 1.4e-6, 0.22));
                if (bank == 0) blockExciteL += slapImp; else blockExciteR += slapImp;
            }
            c.prevRodSin = kin.rodAngleSin;
            c.prevP = c.P;

            c.indicatedWorkAcc += c.P * dVdt * DT;
            if (c.P > c.peakPCycle) c.peakPCycle = c.P;

            if (c.prevThetaDeg < 360.0 && thetaDeg >= 360.0) {
                c.lastImepPa = c.indicatedWorkAcc / cfg.displacementCyl;
                c.lastPeakP = c.peakPCycle;
                c.indicatedWorkAcc = 0.0;
                c.peakPCycle = pAmb;
            }

            int bin = static_cast<int>(thetaDeg * 0.5);
            if (bin < 0) bin = 0;
            else if (bin >= TelemetrySnapshot::TRACE_BINS) bin = TelemetrySnapshot::TRACE_BINS - 1;
            float pBar = static_cast<float>(c.P * 1e-5);
            pThetaBar[i][bin] = pBar;
            if (i == 0) {
                pvVolCC[bin] = static_cast<float>(kin.volume * 1e6);
                pvPressBar[bin] = pBar;
            }

            totalGasTorque += (c.P - pAmb) * kin.dVdTheta;
            // Exact reciprocating inertia + gravitational potential torque m_r * g * cos(psi_bank) * dx/dtheta!
            totalInertTorque += (-cfg.massRecip * (kin.pistonAccPerW2 * omega * omega)
                              - cfg.massRecip * env.gravity * cfg.bankGravityCos) * kin.pistonVelPerW;

            maxCyclePeakP = std::max(maxCyclePeakP, c.lastPeakP);
            sumImep += c.lastImepPa;
            sumVE += c.lastVE;
            c.prevThetaDeg = thetaDeg;
        }

        // Step Forced Induction (Hellcat 3-Pocket Lysholm + Air-Catcher Duct / Supra Dual-Shaft CT12B + Greitzer 2-ODE)
        stepTurbocharger(ctrl, totalExhMdot, rpm, tbOpenArea);

        // Step Conservative AVX2 1D Acoustic-Convective Pipe Network
        float turbNozzleArea = cfg.hasTurbo
            ? static_cast<float>((ctrl.highBoostMode ? 5.4e-4 : 5.1e-4) + 1.5e-4 * lastWgOpen)
            : 0.0f;
        double feedBoostPa = turboBoostPa;
        if (cfg.hasSupercharger && turboBoostPa > 1000.0) {
            // Smooth C^1 transition across 0.50..0.85 throttle (identical WOT dyno, ZERO -18 kPa lift-off step click!)
            double wotRamp = std::clamp((mainThrottleActual - 0.50) / 0.35, 0.0, 1.0);
            double smoothWot = wotRamp * wotRamp * (3.0 - 2.0 * wotRamp);
            feedBoostPa = turboBoostPa * (1.0 + 0.18 * (rpm / 6200.0) * mainThrottleActual * smoothWot);
        }
        if (cfg.hasTurbo) {
            // Pre-spool compressor + intercooler plumbing flow restriction at low-RPM WOT (< 1,900 RPM)
            double preSpoolFrac = std::clamp((1900.0 - rpm) / 500.0, 0.0, 1.0)
                                * std::clamp((mainThrottleActual - 0.45) / 0.45, 0.0, 1.0)
                                * std::clamp((32000.0 - turboRpm) / 14000.0, 0.0, 1.0);
            feedBoostPa -= 22500.0 * preSpoolFrac;
            // Gently back-couple closed-throttle Stage-2 Greitzer AC surge oscillations into the 1D intake pipe network!
            if (ctrl.highBoostMode && mainThrottleActual < 0.18) {
                double surgeGate = std::clamp((0.18 - mainThrottleActual) / 0.13, 0.0, 1.0);
                double surgeAcPa = std::clamp(chargePipeP - chargePipeMeanP, -45000.0, 45000.0);
                feedBoostPa = std::max(0.0, feedBoostPa + 0.35 * surgeAcPa * surgeGate);
            }
        }
        // Physical SRAD Ram-Air dynamic pressure recovery (Hayabusa Gen 3: +3.24 kPa @ 299 km/h!)
        if (cfg.ramAirEfficiency > 0.0 && vehicleSpeed > 1.0) {
            feedBoostPa += cfg.ramAirEfficiency * 0.5 * rhoAmb * vehicleSpeed * vehicleSpeed;
        }
        feedBoostPa = std::max(feedBoostPa, 6000.0 - pAmb);
        float turboBankAsym = cfg.hasTurbo ? static_cast<float>(0.08 + 0.14 * (1.0 - lastEgcvFrac)) : 0.0f;
        pipes.step(
            static_cast<float>(DT), cylInMdot, cylExMdot, cylTempF,
            static_cast<float>(tbOpenArea), resFlap1Open, resFlap2Open, exhaustValveOpen,
            static_cast<float>(feedBoostPa), static_cast<float>(turboChargeTempK), turbNozzleArea,
            env, static_cast<float>(vehicleSpeed), static_cast<float>(warmFraction),
            static_cast<float>(lastWgOpen), turboBankAsym, static_cast<float>(rpm),
            (shiftSparkCutTimer > 0.0), cfg.gearbox.shiftCutDetTauSec,
            cfg.gearbox.shiftCutDetEta, cfg.gearbox.shiftCutMaxQDotW, cfg.gearbox.shiftCutMaxFuelKg
        );

        // Rigid-Body Crankshaft, Friction, Starter, Gearbox, Tire Traction & Dyno Dynamics
        double fmepPa = chenFlynnFMEP_Pa(maxCyclePeakP, meanPistonSpeed, cfg.fmepScale)*health.frictionScale;
        double fricDir = (omega > 32.0) ? 1.0 : std::tanh(omega * 0.25);
        double fricTorque = (fmepPa * cfg.displacementTotal / FOUR_PI) * fricDir;

        // Closed-Form Linear DC Back-EMF + Battery SOC/ESR Voltage Droop + Unilateral ORC/Sprag Reflected Inertia
        double starterTorque = 0.0;
        double starterReflInertia = 0.0;
        if (solenoidCmd || starterEngaged || starterArmOmega > 1.0) {
            const auto& st = cfg.starter;
            const double omegaNlCrank = st.noLoadCrankRpm * TWO_PI / 60.0;
            const double rArm = 12.0 / std::max(st.stallCurrentA, 1.0);
            const double soc = std::clamp(health.charge, 0.0, 1.0);
            const double deadRamp = std::clamp(soc * 10.0, 0.0, 1.0);
            const double coldFrac = std::clamp((60.0 - health.oilC) / 40.0, 0.0, 1.0);
            const double vOc = st.battVocV * (st.hasSupercap
                ? (0.82 + 0.18 * std::sqrt(soc))
                : (0.72 + 0.28 * std::sqrt(soc))) * deadRamp;
            const double rLoop = st.battLoopOhm * (1.0 + 0.25 * coldFrac)
                               * (1.0 + st.weakBattEsrMult * (1.0 - soc));
            const double thermScale = health.protectedMode
                ? 1.0 : std::clamp((190.0 - health.starterC) / 55.0, 0.0, 1.0);

            auto evalMotor = [&](double omegaCrankEquiv, double& outIArm) noexcept -> double {
                double vEff = std::max(0.0, vOc - 12.0 * (omegaCrankEquiv / std::max(omegaNlCrank, 1.0)));
                outIArm = vEff / (rArm + rLoop);
                return st.stallTorqueNm * (outIArm / std::max(st.stallCurrentA, 1.0)) * thermScale;
            };

            if (crankAllowed) {
                starterThrowTimer = std::min(starterThrowTimer + static_cast<float>(DT), 1.0f);
            }

            const bool throwComplete = crankAllowed && (starterThrowTimer >= st.solenoidThrowSec);
            const double omegaStCrank = starterArmOmega / static_cast<double>(st.totalRatio);
            const bool genuineCatchOverrun = (rpmRevSmooth > st.noLoadCrankRpm * 1.25) || (omega > omegaNlCrank * 1.38);

            if (throwComplete && !genuineCatchOverrun) {
                double iArmCand = 0.0;
                double tCand = evalMotor(omega, iArmCand);
                if (omega <= omegaStCrank + 0.5 && tCand > 0.0) {
                    // One-way ORC / Sprag LOCKED: starter drives crankshaft with reflected armature inertia!
                    starterEngaged = true;
                    starterArmOmega = omega * static_cast<double>(st.totalRatio);
                    starterTorque = tCand;
                    starterReflInertia = st.reflectedInertiaKgM2;
                    health.starterJ += starterTorque * (12.0 + 0.30 * omega) * DT;
                    lastStarterLoadFrac = static_cast<float>(std::clamp(iArmCand / std::max(st.stallCurrentA * 0.55, 1.0), 0.12, 1.35));
                    lastCompLoadFrac    = static_cast<float>(std::clamp(-totalGasTorque / std::max(st.compTorqueRefNm, 1.0), 0.0, 1.25));
                } else {
                    // Brief post-TDC expansion rebound (single/twin): unilateral sprag freewheels without firing retraction!
                    starterEngaged = false;
                    double iArm = 0.0;
                    double tMot = evalMotor(omegaStCrank, iArm);
                    if (tMot > 0.0) {
                        double alphaSt = tMot / std::max(st.reflectedInertiaKgM2, 0.001);
                        double newOmegaSt = std::min(omegaStCrank + alphaSt * DT, omega);
                        starterArmOmega = newOmegaSt * static_cast<double>(st.totalRatio);
                    } else if (starterArmOmega > 0.0) {
                        double decel = starterArmOmega / std::max(static_cast<double>(st.spinDownSpeedTauSec), 0.015)
                                     + static_cast<double>(st.brushDragRadS2);
                        starterArmOmega = std::max(0.0, starterArmOmega - decel * DT);
                    }
                    lastStarterLoadFrac = 0.18f;
                    lastCompLoadFrac = 0.0f;
                }
                wasStarterDriving = true;
            } else {
                // Combustion catch overrun OR key release OR seized lockout
                if (wasStarterDriving) {
                    starterReleasePending = true;
                }
                starterEngaged = false;
                wasStarterDriving = false;
                if (health.locked()) {
                    // Seized engine: immovable pinion/crankshaft -> zero armature spin!
                    starterArmOmega = 0.0;
                    lastStarterLoadFrac = 0.0f;
                    lastCompLoadFrac = 0.0f;
                } else if (crankAllowed && genuineCatchOverrun) {
                    // Brief unloaded ORC surge while starter key/relay stays energized during catch!
                    double targetArm = (omegaNlCrank * (1.0 + st.overrunSurgeFrac)) * static_cast<double>(st.totalRatio);
                    starterArmOmega += (targetArm - starterArmOmega) * (DT / 0.025);
                    lastStarterLoadFrac = 0.18f;
                    lastCompLoadFrac = 0.0f;
                } else if (starterArmOmega > 0.0) {
                    // Unloaded PM/brush/oil-bath armature freewheel coast-down (ZERO std::exp at 96 kHz!)
                    double decel = starterArmOmega / std::max(static_cast<double>(st.spinDownSpeedTauSec), 0.015)
                                 + static_cast<double>(st.brushDragRadS2);
                    starterArmOmega = std::max(0.0, starterArmOmega - decel * DT);
                    if (starterArmOmega < 1.0) starterArmOmega = 0.0;
                    lastStarterLoadFrac = 0.0f;
                    lastCompLoadFrac = 0.0f;
                }
            }
        } else {
            starterEngaged = false;
            wasStarterDriving = false;
            lastStarterLoadFrac = 0.0f;
            lastCompLoadFrac = 0.0f;
        }

        double instBrakeT = totalGasTorque - fricTorque - scParasiticTorque;
        double netEngineTorque = totalGasTorque + totalInertTorque - fricTorque - scParasiticTorque + starterTorque;
        double loadTorque = 0.0;
        // Scale absorber rotor inertia appropriately for small-displacement engines (97 cc single vs 6.2 L V8).
        bool coupledDyno = ctrl.simMode == SimMode::DynoHold || ctrl.simMode == SimMode::DynoSweep;
        double dynoAbsorberI = std::min(0.014, cfg.engineInertia * 0.55);
        double totalInertia = cfg.engineInertia + (coupledDyno ? dynoAbsorberI : 0.0) + starterReflInertia;
        double finalDrive = ctrl.shortFinalDrive ? cfg.finalDriveAlt : cfg.finalDriveStd;
        double clutchSlipTorque = 0.0;
        double effRedline = effectiveRedlineRpm(ctrl);

        if (ctrl.simMode == SimMode::RoadManual || ctrl.simMode == SimMode::AutoDrive) {
            double gearRatio = cfg.gearRatios[std::clamp(ctrl.gear, 0, cfg.numGears)];
            double totalRatio = gearRatio * finalDrive;

            // Exact road-grade gravity load F_grade = m*g*sin(theta), F_roll = mu_r*m*g*cos(theta), aero rho(z,T,g)
            double slopeFrac = env.roadGradePct * 0.01;
            double cosSlope = 1.0 / std::sqrt(1.0 + slopeFrac * slopeFrac);
            double sinSlope = slopeFrac * cosSlope;
            double fAero = 0.5 * rhoAmb * cfg.aeroCdA * vehicleSpeed * std::abs(vehicleSpeed);
            double tanhRoll = (vehicleSpeed > 6.5) ? 1.0 : std::tanh(vehicleSpeed * 2.0);
            double tanhBrake = (vehicleSpeed > 4.5) ? 1.0 : std::tanh(vehicleSpeed * 3.0);
            double fRoll = cfg.rollingResist * cfg.vehicleMassKg * env.gravity * cosSlope * tanhRoll;
            double fGrade = cfg.vehicleMassKg * env.gravity * sinSlope;
            double fBrake = ctrl.brake * cfg.maxBrakeForceN * tanhBrake;
            double fResist = fAero + fRoll + fGrade + fBrake;

            // Instant clutch pedal press/disengagement (zero stall on crisp shifts),
            // smoothly rate-limited engagement release (~40 ms slip transit -> zero 1-step shock!)
            double oldClutch = clutchActual;
            if (ctrl.clutch >= clutchActual) {
                clutchActual = ctrl.clutch;
                biteStrokeStartClutch = clutchActual;
                biteStrokeSec = 0.0;
                clutchIdleSec = 0.0;
            } else {
                clutchActual = std::max(ctrl.clutch, clutchActual - 25.0 * DT);
                if (clutchActual >= 0.88) {
                    biteStrokeStartClutch = clutchActual;
                    biteStrokeSec = 0.0;
                    clutchIdleSec = 0.0;
                } else {
                    if (oldClutch - clutchActual < 1e-9) {
                        clutchIdleSec += DT;
                        if (clutchIdleSec > 0.045) {
                            // Genuine pause > 2.5 UI frames resets the stroke origin so a subsequent dump is caught!
                            biteStrokeStartClutch = clutchActual;
                            biteStrokeSec = 0.0;
                        } else {
                            biteStrokeSec += DT;
                        }
                    } else {
                        clutchIdleSec = 0.0;
                        biteStrokeSec += DT;
                    }
                }
            }
            double engageRaw = std::clamp((0.88 - clutchActual) / 0.76, 0.0, 1.0);
            double engage = engageRaw * engageRaw * (3.0 - 2.0 * engageRaw);
            double mEffVeh = cfg.vehicleMassKg * (cfg.isMotorcycle ? 1.055 : 1.045);
            double fGripMax = cfg.tireMu * cfg.drivenAxleFrac * cfg.vehicleMassKg * env.gravity * cosSlope;
            double rW = cfg.rearTireRadius;

            if (clutchActual >= 0.88) biteArmed = true;
            if (biteArmed && totalRatio > 0.1 && engage > 0.60) {
                // Measure physical stroke velocity across the bite approach (immune to 60 Hz UI staircase quantization!)
                double strokeDrop = std::max(0.0, biteStrokeStartClutch - clutchActual);
                double denomSec = (strokeDrop >= 0.15) ? std::max(biteStrokeSec, DT) : std::max(biteStrokeSec, 0.017);
                double physReleaseRate = strokeDrop / denomSec;
                bool wasStripped = health.isGearStripped(ctrl.gear);
                int prevPopped = health.poppedGear;
                health.engage(cfg, ctrl.gear, omega - vehicleSpeed * totalRatio / rW,
                    mEffVeh * rW * rW / (totalRatio * totalRatio), physReleaseRate);
                biteArmed = false;
                if (health.isGearStripped(ctrl.gear) || health.poppedGear == ctrl.gear) {
                    totalRatio = 0;
                    actualGear = 0;
                    if ((!wasStripped && health.isGearStripped(ctrl.gear)) || (health.poppedGear != prevPopped)) {
                        ++gearDropSeq;
                    }
                }
            }
            if (totalRatio > 0.1 && engage > 0.002) {
                double transInputOmega = (vehicleSpeed / rW) * totalRatio;
                double slipOmega = omega - transInputOmega;
                double maxClutchT = cfg.maxClutchTorque * engage * health.clutchScale;
                if (health.locked()) clutchLocked = false;
                // Capacity-scaled dry-friction clutch stiffness (full torque within 1.5 rad/s -> ZERO 450 RPM Hellcat slip!)
                double kClutch = (cfg.maxClutchTorque / 1.5) * engage;

                if (engage <= 0.96) clutchLocked = false;
                if (!health.locked() && !clutchLocked && engage > 0.96 && std::abs(slipOmega) < 0.008) {
                    // Tight momentum-conserving lockup (< 0.008 rad/s -> ZERO 48 kHz diff g-spike!)
                    double reflI0 = mEffVeh * rW * rW / (totalRatio * totalRatio * cfg.drivetrainEff);
                    double omegaLock = (cfg.engineInertia * omega + reflI0 * transInputOmega)
                                     / (cfg.engineInertia + reflI0);
                    omega = std::max(0.0, omegaLock);
                    vehicleSpeed = (omega / totalRatio) * rW;
                    slipOmega = 0.0;
                    clutchLocked = true;
                }

                bool solvedLocked = false;
                if (clutchLocked) {
                    bool driving = (netEngineTorque >= 0.0);
                    double reflInertia = driving
                        ? (mEffVeh * rW * rW / (totalRatio * totalRatio * cfg.drivetrainEff))
                        : (mEffVeh * rW * rW * cfg.drivetrainEff / (totalRatio * totalRatio));
                    double reflResistT = driving
                        ? ((fResist * rW) / (totalRatio * cfg.drivetrainEff))
                        : ((fResist * rW * cfg.drivetrainEff) / totalRatio);

                    double alphaLocked = (netEngineTorque - reflResistT) / (totalInertia + reflInertia);
                    double reqClutchT = netEngineTorque - totalInertia * alphaLocked;

                    // Flywheel / clutch-hub torsion damper absorbs high-freq single-cyl firing spikes:
                    // breakaway slip is governed by cycle-smoothed transmitted torque (prevents spurious 1 ms unhooks!)
                    double meanNetT = prevTorqueSmooth + starterTorque;
                    double meanAlpha = (meanNetT - reflResistT) / (totalInertia + reflInertia);
                    double meanClutchT = meanNetT - totalInertia * meanAlpha;
                    double fDriveMean = (meanClutchT >= 0.0)
                        ? (meanClutchT * totalRatio * cfg.drivetrainEff / rW)
                        : (meanClutchT * totalRatio / (cfg.drivetrainEff * rW));

                    if (std::abs(meanClutchT) <= maxClutchT && std::abs(fDriveMean) <= fGripMax) {
                        omega = std::max(0.0, omega + alphaLocked * DT);
                        vehicleSpeed = (omega / totalRatio) * rW;
                        clutchSlipTorque = reqClutchT;
                        solvedLocked = true;
                    } else if (std::abs(meanClutchT) <= maxClutchT && std::abs(fDriveMean) > fGripMax) {
                        // Longitudinal tire traction limited (wheelspin!) -> release lock cleanly so NO teleport on re-hook!
                        double fDriveCap = std::clamp(fDriveMean, -fGripMax, fGripMax);
                        double aVeh = (fDriveCap - fResist) / mEffVeh;
                        vehicleSpeed = std::max(0.0, vehicleSpeed + aVeh * DT);
                        double maxSlipOmega = (vehicleSpeed / rW) * totalRatio * 1.07 + 8.0;
                        double tRoadCap = (fDriveCap >= 0.0)
                            ? (fDriveCap * rW / (totalRatio * cfg.drivetrainEff))
                            : (fDriveCap * rW * cfg.drivetrainEff / totalRatio);
                        double alphaEng = (netEngineTorque - tRoadCap) / totalInertia;
                        omega = std::clamp(omega + alphaEng * DT, 0.0, maxSlipOmega);
                        clutchSlipTorque = tRoadCap;
                        clutchLocked = false;
                        solvedLocked = true;
                    } else {
                        clutchLocked = false;
                    }
                }

                if (!solvedLocked) {
                    clutchSlipTorque = std::clamp(slipOmega * kClutch, -maxClutchT, maxClutchT);
                    double fDriveRaw = (clutchSlipTorque >= 0.0)
                        ? ((clutchSlipTorque * totalRatio * cfg.drivetrainEff) / rW)
                        : ((clutchSlipTorque * totalRatio) / (cfg.drivetrainEff * rW));
                    double fDrive = std::clamp(fDriveRaw, -fGripMax, fGripMax);
                    double tireSlip = 0.0;
                    double clutchSlipPortion = std::abs(slipOmega);
                    // Newton's 3rd Law: tire traction caps transmitted clutch torque, bounded so wheelspin never runs away!
                    if (std::abs(fDriveRaw) > fGripMax) {
                        double tRoadCap = (fDrive >= 0.0)
                            ? (fDrive * rW / (totalRatio * cfg.drivetrainEff))
                            : (fDrive * rW * cfg.drivetrainEff / totalRatio);
                        double maxSlipOmega = transInputOmega * 1.10 + 18.0;
                        // When tire traction breaks below clutch holding capacity (e.g., locked-wheel skid on seized engine),
                        // 100% of slip is across the tire contact patch — ZERO bogus clutch burn!
                        if (std::abs(tRoadCap) <= maxClutchT) {
                            tireSlip = std::abs(slipOmega);
                            clutchSlipPortion = 0.0;
                        } else {
                            tireSlip = std::min(std::abs(slipOmega), std::max(0.0, maxSlipOmega - transInputOmega)) * engage;
                            clutchSlipPortion = std::max(0.0, std::abs(slipOmega) - tireSlip);
                        }
                        health.tireJ += tireSlip * std::abs(fDrive) * rW / totalRatio * DT;
                        clutchSlipTorque = (omega > maxSlipOmega && clutchSlipTorque > tRoadCap)
                            ? std::min(clutchSlipTorque, tRoadCap + (omega - maxSlipOmega) * 4.0)
                            : tRoadCap;
                    }
                    health.slipJ += clutchSlipPortion * std::abs(clutchSlipTorque) * DT;
                    loadTorque = clutchSlipTorque;
                    double alpha = (netEngineTorque - loadTorque) / totalInertia;
                    omega = std::max(0.0, omega + alpha * DT);
                    vehicleSpeed = std::max(0.0, vehicleSpeed + ((fDrive - fResist) / mEffVeh) * DT);
                }
            } else {
                clutchLocked = false;
                omega = std::max(0.0, omega + (netEngineTorque / totalInertia) * DT);
                vehicleSpeed = std::max(0.0, vehicleSpeed - (fResist / mEffVeh) * DT);
            }
        } else if (ctrl.simMode == SimMode::DynoSweep) {
            clutchLocked = false;
            // Revolution-averaged PID + exact per-bin sample accumulators (ZERO -8% to -23% 1/2-cyl under-read!)
            double dynoScale = std::clamp(totalInertia / 0.148, 0.035, 3.20);
            if (dynoSweepActive) {
                if (dynoSweepSettleTimer > 0.0) {
                    if (rpmRevSmooth >= dynoSweepStartRpm - 120.0) {
                        dynoSweepSettleTimer = std::max(0.0, dynoSweepSettleTimer - DT);
                    }
                } else {
                    double sweepRate = (effRedline - dynoSweepStartRpm) / 10.2;
                    dynoSweepRpm += sweepRate * DT;
                    if (dynoSweepRpm >= effRedline + 25.0) {
                        dynoSweepRpm = effRedline + 25.0;
                        dynoSweepActive = false;
                    }
                }
                double errRpm = rpmRevSmooth - dynoSweepRpm;
                if (errRpm > -80.0) {
                    dynoPidInt = std::clamp(dynoPidInt + errRpm * (2.2 * dynoScale) * DT, 0.0, 1500.0);
                    double rawLoad = std::clamp(dynoPidInt + errRpm * (1.20 * dynoScale) + rpmDotSmooth * (0.040 * dynoScale), 0.0, 1700.0);
                    double belowFade = (errRpm < 0.0) ? std::clamp(1.0 + errRpm / 80.0, 0.0, 1.0) : 1.0;
                    dynoLoadTorque = rawLoad * belowFade;
                } else {
                    dynoLoadTorque = 0.0;
                }
                loadTorque = dynoLoadTorque;
                if (dynoSweepSettleTimer <= 0.0 && rpmRevSmooth >= 1900.0 && dynoSweepRpm >= 1920.0 && rpmRevSmooth <= effRedline + 50.0) {
                    int dBin = static_cast<int>(std::round((rpmRevSmooth - 1000.0) / 200.0));
                    if (dBin >= 0 && dBin < TelemetrySnapshot::DYNO_BINS) {
                        dynoSumT[dBin]  += instBrakeT;
                        dynoSumPS[dBin] += (instBrakeT * omega) / 735.49875;
                        dynoCount[dBin] += 1;
                        dynoTorqueNm[dBin] = static_cast<float>(dynoSumT[dBin] / dynoCount[dBin]);
                        dynoPowerPS[dBin]  = static_cast<float>(dynoSumPS[dBin] / dynoCount[dBin]);
                        dynoValid[dBin] = 1;
                    }
                }
            } else {
                dynoLoadTorque *= (1.0 - DT * 8.0);
                loadTorque = dynoLoadTorque;
            }
            omega = std::max(0.0, omega + ((netEngineTorque - loadTorque) / totalInertia) * DT);
            vehicleSpeed = 0.0;
        } else if (ctrl.simMode == SimMode::DynoHold) {
            clutchLocked = false;
            double dynoScale = std::clamp(totalInertia / 0.148, 0.035, 3.20);
            double errRpm = rpmRevSmooth - ctrl.dynoHoldRpm;
            if (errRpm > -80.0) {
                dynoPidInt = std::clamp(dynoPidInt + errRpm * (1.8 * dynoScale) * DT, 0.0, 1500.0);
                double rawLoad = std::clamp(dynoPidInt + errRpm * (0.95 * dynoScale) + rpmDotSmooth * (0.045 * dynoScale), 0.0, 1700.0);
                // Real absorber dyno fades braking torque to zero below setpoint so DBW tip-in never stalls!
                double belowFade = (errRpm < 0.0) ? std::clamp(1.0 + errRpm / 80.0, 0.0, 1.0) : 1.0;
                dynoLoadTorque = rawLoad * belowFade;
            } else {
                dynoPidInt *= (1.0 - DT * 12.0);
                dynoLoadTorque = 0.0;
            }
            omega = std::max(0.0, omega + ((netEngineTorque - dynoLoadTorque) / totalInertia) * DT);
            vehicleSpeed = 0.0;
        } else {
            clutchLocked = false;
            omega = std::max(0.0, omega + (netEngineTorque / totalInertia) * DT);
            vehicleSpeed = 0.0;
        }

        health.frictionJ += fricTorque*rpm*(TWO_PI/60)*DT;
        if (++health.ticks == 96) {
            health.ticks=0;
            health.step(cfg,tAmb-273.15,vehicleSpeed,omega,effRedline,turboBoostPa,
                        scParasiticTorque,mainThrottleActual,96*DT,coupledDyno);
            wallTemperature = health.wallK(cfg);
            warmFraction = std::clamp((health.headC-25)/(health.air ? 110 : 65),0.,1.);
        }
        // A stationary crank below breakaway torque must not start
        // itself as trapped gas equilibrates with the cold walls.
        if (rpm==0 && starterTorque==0 && clutchSlipTorque==0) omega=0;
        if (health.locked()) {
            omega = instBrakeT = 0;
            clutchLocked = false;
            for (int i=0; i<nCyl; ++i) {
                auto& c=cyl[i];
                c.combActive=c.sparkNow=c.fuelInjected=false;
                c.mFuel=0;
            }
        }
        prevTorqueSmooth += (instBrakeT - prevTorqueSmooth) * (DT / 0.025);
        lastInstBrakeT = instBrakeT;
        lastClutchSlipTorque = clutchSlipTorque;
        double alphaSmooth = DT / ((nCyl == 1) ? 0.160 : 0.045);
        brakeTorqueSmooth += (instBrakeT - brakeTorqueSmooth) * alphaSmooth;
        powerSmoothW += (instBrakeT * omega - powerSmoothW) * alphaSmooth;
        imepSmoothBar += ((sumImep / nCyl) * 1e-5 - imepSmoothBar) * alphaSmooth;
        fmepSmoothBar += (fmepPa * 1e-5 - fmepSmoothBar) * alphaSmooth;
        veSmooth += ((sumVE / nCyl) * 100.0 - veSmooth) * alphaSmooth;
        peakPSmoothBar += (maxCyclePeakP * 1e-5 - peakPSmoothBar) * alphaSmooth;

        // Cycle-averaged physical MAP sensor reading (eliminates single-cylinder HUD flicker!)
        double instMapKpa = 0.0;
        if (!cfg.isITB) {
            instMapKpa = 0.5 * (pipes.plenumP[0] + pipes.plenumP[1]) * 1e-3;
        } else {
            for (int i = 0; i < nCyl; ++i) instMapKpa += pipes.intakeRunners[i].p[1] * 1e-3;
            instMapKpa /= nCyl;
        }
        manifoldPressSmoothKpa += (instMapKpa - manifoldPressSmoothKpa) * (DT / ((nCyl == 1) ? 0.120 : 0.040));

        double tExSum = 0.0;
        for (int i = 0; i < nCyl; ++i) tExSum += pipes.exhPrimaries[i].T[2];
        avgExhTempK += (tExSum / nCyl - avgExhTempK) * (DT / 0.12);

        // ====================================================================
        // 100% COMPUTED PHYSICAL ACOUSTIC PIPELINE (ZERO STATIC ASSETS, ZERO FAKE ELECTRIC SINES!)
        // ====================================================================
        const float dispGain = cachedDispGain;
        const float cAmbF = static_cast<float>(env.speedOfSoundMs());
        const float rhoAmbF = static_cast<float>(rhoAmb);

        // 1. Dynamic Hot-Gas Levine-Schwinger Monopole + 3 Hz DC-Blocked Flow Pulse (preserves 11.7 Hz Splendor!)
        //    + Bandwidth-Limited (850 Hz - 5.6 kHz) Upstream Collector/Primary Radiation (ZERO 7.5*primDp aliasing!)
        const int rIdx = (cfg.singleExitExhaust || !cfg.dualBankExhaust) ? 0 : 1;
        // Compensate CT12B turbine pressure attenuation so 3.0L 2JZ I6 exhaust holds natural headroom vs turbo spool
        const float exhCal = cfg.hasTurbo ? 2.10f : 1.00f;
        float dfL = pipes.exhTailpipes[0].radiatedPressure * 0.024f * dispGain * exhCal;
        float dfR = pipes.exhTailpipes[rIdx].radiatedPressure * 0.024f * dispGain * exhCal;
        if (cachedDfRadAlpha > 0.0f) {
            dfRadLpL += cachedDfRadAlpha * (dfL - dfRadLpL);
            dfL -= dfRadLpL;
            if (rIdx != 0) {
                dfRadLpR += cachedDfRadAlpha * (dfR - dfRadLpR);
                dfR -= dfRadLpR;
            } else {
                dfR = dfL;
            }
        }

        // Upstream thin-wall dp/dt metallic wall/blowdown radiation (normalized at 1.5 kHz, 1/sqrt(primCnt), unmerged banks!):
        constexpr float dpNormScale = static_cast<float>(SIM_RATE_HZ) / 9425.0f;
        float upSumL = 0.0f, upSumR = 0.0f;
        if (cfg.hasTurbo) {
            float dpCol0 = (pipes.exhCollectors[0].p[1] - prevColP1[0]) * dpNormScale;
            float dpCol1 = (pipes.exhCollectors[1].p[1] - prevColP1[1]) * dpNormScale;
            prevColP1[0] = pipes.exhCollectors[0].p[1];
            prevColP1[1] = pipes.exhCollectors[1].p[1];
            float postTurbDp = 0.5f * (dpCol0 + dpCol1);
            float preTurbSum = 0.0f;
            for (int i = 0; i < nCyl; ++i) {
                float p1 = pipes.exhPrimaries[i].p[1];
                preTurbSum += (p1 - cyl[i].prevPrimP1) * dpNormScale;
                cyl[i].prevPrimP1 = p1;
            }
            float preTurbDp = preTurbSum * cachedInvSqrtNCyl;
            float wgScale = 0.35f + 0.65f * static_cast<float>(lastWgOpen);
            upSumL = (0.65f * postTurbDp + 0.35f * preTurbDp) * wgScale;
            upSumR = upSumL;
        } else {
            for (int i = 0; i < nCyl; ++i) {
                float p1 = pipes.exhPrimaries[i].p[1];
                float dpNorm = (p1 - cyl[i].prevPrimP1) * dpNormScale;
                cyl[i].prevPrimP1 = p1;
                if (cfg.cylBank[i] == 0) upSumL += dpNorm;
                else                     upSumR += dpNorm;
            }
            upSumL *= cachedPrimInvSqrtL;
            upSumR = cfg.dualBankExhaust ? (upSumR * cachedPrimInvSqrtR) : upSumL;
            if ((rIdx == 0 || cfg.mergeExhaustAtMuffler) && cfg.dualBankExhaust) {
                float merged = 0.7071f * (upSumL + upSumR);
                upSumL = merged; upSumR = merged;
            }
        }
        float valveBarkGate = cfg.hasActiveExhaust ? (0.06f + 0.94f * exhaustValveOpen) : 1.0f;
        float barkScale = 1.55e-5f * dispGain * exhCal * cfg.headerBarkGain * valveBarkGate;
        float colPunchL = headerBarkLpL.step(headerBarkHpL.step(upSumL)) * barkScale;
        float colPunchR = headerBarkLpR.step(headerBarkHpR.step(upSumR)) * barkScale;

        // Tailpipe-diameter-scaled exitFlowEnvelope HP2 (34-80 Hz -> kills small-pipe sub bloat & keeps large-pipe WOT bass!)
        float rawEnvL = pipes.exhTailpipes[0].exitFlowEnvelope * 0.42f * dispGain * exhCal;
        float rawEnvR = pipes.exhTailpipes[rIdx].exitFlowEnvelope * 0.42f * dispGain * exhCal;
        float envL = envHpL.step(rawEnvL);
        float envR = envHpR.step(rawEnvR);

        float rpmFrac = static_cast<float>(std::clamp((rpm - cfg.idleRpm) / std::max(effRedline - cfg.idleRpm, 1000.0), 0.0, 1.0));
        float idleDfBase = (cfg.id == EngineId::HeroSplendor_100 || cfg.id == EngineId::RoyalEnfield_650) ? 0.84f
                         : (cfg.isMotorcycle) ? 0.78f
                         : (cfg.exhTailpipeDiam < 0.055) ? 0.74f : 0.64f;
        float dfMix = idleDfBase + 0.14f * rpmFrac * (0.40f + 0.60f * static_cast<float>(throttleActual));
        float exhRawL = dfMix * dfL + (1.0f - dfMix) * envL + colPunchL;
        float exhRawR = dfMix * dfR + (1.0f - dfMix) * envR + colPunchR;

        // Accumulate EVO blowdown shear & EFI injector impulse for 48 kHz processing (0 aliasing, 2x faster!)
        frameBdTurbL += blowdownTurbL;
        frameBdTurbR += blowdownTurbR;
        frameInjExcite += injExcite;

        float uTpL = std::abs(pipes.exhTailpipes[0].u[32]);
        float uTpR = std::abs(pipes.exhTailpipes[rIdx].u[32]);
        float invCAmb = 1.0f / std::max(cAmbF, 260.0f);
        float maTpL = uTpL * invCAmb;
        float maTpR = uTpR * invCAmb;
        float dTpF = std::max(static_cast<float>(cfg.exhTailpipeDiam), 0.018f);
        const bool updateTurbCoeffs = (turbCoeffCounter == 0);
        if (++turbCoeffCounter >= 32) turbCoeffCounter = 0;

        if (updateTurbCoeffs) {
            float invDTp = 1.0f / dTpF;
            float eddyMs = std::min(cfg.eddyJitterMs, 0.055f);
            float fEddyL = std::clamp(0.14f * uTpL * invDTp, 18.0f, 160.0f);
            float aEddyL = std::clamp(static_cast<float>(TWO_PI * DT) * fEddyL, 0.0012f, 0.011f);
            cachedEddyAlpha[0] = aEddyL;
            cachedEddyDrive[0] = std::sqrt(3.0f / aEddyL);
            cachedEddyDepth[0] = eddyMs * 96.0f * std::clamp(maTpL * (1.0f / 0.24f), 0.08f, 1.0f);
            if (rIdx != 0) {
                float fEddyR = std::clamp(0.14f * uTpR * invDTp, 18.0f, 160.0f);
                float aEddyR = std::clamp(static_cast<float>(TWO_PI * DT) * fEddyR, 0.0012f, 0.011f);
                cachedEddyAlpha[1] = aEddyR;
                cachedEddyDrive[1] = std::sqrt(3.0f / aEddyR);
                cachedEddyDepth[1] = eddyMs * 96.0f * std::clamp(maTpR * (1.0f / 0.24f), 0.08f, 1.0f);
            }
        }

        // G2.4 Flow-Scaled Thermal-Eddy Acoustic Arrival-Time Micro-Jitter (96 kHz Catmull-Rom cubic, pre-79-tap FIR!)
        exhJitterIdx = (exhJitterIdx + 1) & (EDDY_RING - 1);
        exhJitterBuf[0][exhJitterIdx] = exhRawL;
        exhJitterBuf[1][exhJitterIdx] = exhRawR;
        auto stepEddyCh = [&](int ch, bool shareWithL) noexcept -> float {
            float dSamp;
            if (shareWithL) {
                dSamp = eddyDelayPrev[0];
                eddyDelayPrev[1] = dSamp;
            } else {
                float aEddy = cachedEddyAlpha[ch];
                float drive = randSigned() * cachedEddyDrive[ch];
                eddyLp1[ch] += aEddy * (drive - eddyLp1[ch]);
                eddyLp2[ch] += aEddy * (eddyLp1[ch] - eddyLp2[ch]);
                float eddyNorm = eddyLp2[ch] / (1.0f + 0.5f * std::abs(eddyLp2[ch]));
                float dTarget = 1.5f + cachedEddyDepth[ch] * (1.0f + eddyNorm);
                float dDelta = std::clamp(dTarget - eddyDelayPrev[ch], -0.025f, 0.025f);
                dSamp = std::clamp(eddyDelayPrev[ch] + dDelta, 1.5f, 26.0f);
                eddyDelayPrev[ch] = dSamp;
            }
            int dInt = static_cast<int>(dSamp);
            float frac = dSamp - static_cast<float>(dInt);
            float y0 = exhJitterBuf[ch][(exhJitterIdx - dInt + 1) & (EDDY_RING - 1)];
            float y1 = exhJitterBuf[ch][(exhJitterIdx - dInt    ) & (EDDY_RING - 1)];
            float y2 = exhJitterBuf[ch][(exhJitterIdx - dInt - 1) & (EDDY_RING - 1)];
            float y3 = exhJitterBuf[ch][(exhJitterIdx - dInt - 2) & (EDDY_RING - 1)];
            float c0 = y1;
            float c1 = 0.5f * (y2 - y0);
            float c2 = y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
            float c3 = 0.5f * (y3 - y0) + 1.5f * (y1 - y2);
            return ((c3 * frac + c2) * frac + c1) * frac + c0;
        };
        float exhL = stepEddyCh(0, false);
        float exhR = stepEddyCh(1, rIdx == 0);

        // 2. Calibrated Physical Intake Snorkel + Close-Coupled ITB Runner Bark + Composite Plenum Shell
        //    Smooth linear intake gain ramp (no binary >0.5 cliff on RE650!)
        float inGain = (cfg.id == EngineId::RoyalEnfield_650)
                     ? 0.0038f
                     : (0.0055f + 0.0065f * std::clamp(cfg.intakeRunnerTapGain, 0.0f, 1.0f));
        bool dualSnorkels = (!cfg.singleIntakePlenum && cfg.dualBankExhaust) || (cfg.singleIntakePlenum && cfg.isITB && cfg.dualBankExhaust);
        float inL = pipes.intakeSnorkels[0].radiatedPressure * inGain * dispGain;
        float inR = pipes.intakeSnorkels[dualSnorkels ? 1 : 0].radiatedPressure * inGain * dispGain;

        if (!cfg.isITB && cfg.singleIntakePlenum) {
            // Composite resin plenum wall radiation for quiet central-TB commuters (115 Hz Q=0.65)
            float shellRad = plenumShellBp.step(pipes.plenumP[0] * 1.8e-5f);
            inL += shellRad;
            inR = inL;
        }
        if (cfg.intakeRunnerTapGain > 0.01f) {
            float runSumL = 0.0f, runSumR = 0.0f;
            int rCntL = 0, rCntR = 0;
            for (int i = 0; i < nCyl; ++i) {
                float pRunner = pipes.intakeRunners[i].p[3]; // immediately behind butterfly blade
                if (cfg.singleIntakePlenum) {
                    runSumL += pRunner; rCntL++;
                } else if (cfg.cylBank[i] == 0) {
                    runSumL += pRunner; rCntL++;
                } else {
                    runSumR += pRunner; rCntR++;
                }
            }
            float runAvgL = (rCntL > 0) ? (runSumL / rCntL) : 0.0f;
            float runAvgR = cfg.singleIntakePlenum ? runAvgL : ((rCntR > 0) ? (runSumR / rCntR) : runAvgL);
            float itbOpen = static_cast<float>(std::clamp(0.10 + 0.90 * throttleActual, 0.10, 1.0));
            // Physical diameter-scaled radiation (pRunner is intensive in Pa -> NEVER multiply by dispGain!)
            float diamScale = static_cast<float>(cfg.intakeRunnerDiam / 0.0555);
            float itbBase = (cfg.id == EngineId::PorscheGT3_992) ? 2.6e-5f : 1.65e-5f;
            float itbTapGain = itbBase * diamScale * cfg.intakeRunnerTapGain * itbOpen;
            inL += itbIntakeLpL.step(itbIntakeHpL.step(runAvgL)) * itbTapGain;
            inR += itbIntakeLpR.step(itbIntakeHpR.step(runAvgR)) * itbTapGain;
        }
        if (cfg.layout == EngineLayout::FlatBoxer6 || cfg.layout == EngineLayout::V12_60Deg) {
            // Physically asymmetric left-hand driver / plenum mid-side blend + 2nd-order diffraction HP2 (280 Hz F1, 150 Hz F8):
            // preserves mono-audible 3.0x (V12) & 4.5x (Boxer) AND keeps positive stereo correlation even when valves close!
            float inMid  = 0.62f * inL + 0.38f * inR;
            float inSide = 0.55f * gt3InSideHp.step(0.5f * (inL - inR));
            inL = inMid + inSide;
            inR = inMid - inSide;
        } else if (!cfg.dualBankExhaust) {
            // Energy-conserving mono-to-stereo normalization for single-cylinder engines
            inL *= 0.7071f;
            inR = inL;
        }

        // 3. 100% Physics-Driven Forced-Induction Aeroacoustics (ZERO electric sine oscillators, ZERO TV static!):
        //    - Hellcat V8: 5-Pocket Helical Lysholm ODE (11.8x/11.6x + 23.6x/23.2x + 35.4x/34.8x) + Air-Catcher + Bypass!
        //    - Supra 2JZ-GTE: Soft-knee Spool + 6-Blade CT12B BPF + Dual-Band BOV + Decaying Stage-2 Greitzer Surge!
        float turboSound = 0.0f;
        if (cfg.hasSupercharger && turboRpm > 350.0) {
            // A. Direct 1D Air-Catcher cold-air inlet duct radiation (carries real suction & bypass waves!)
            float airCatcherSig = pipes.scInletPipe.radiatedPressure * 0.0022f;

            // B. Cast-aluminum intercooler lid radiation excited by REAL 5-pocket asymmetric helical backflow pulses!
            float dischDelta = scDischPulse - prevScDischPulse;
            prevScDischPulse = scDischPulse;
            float housingDrive = scHousingLp4.step(0.24f * scDischPulse + 6.5f * dischDelta);
            float housingSig = (0.38f * housingDrive
                              + 0.78f * scBody1.step(housingDrive)
                              + 0.72f * scBody2.step(housingDrive)
                              + 0.58f * scBody3.step(housingDrive)) * 0.185f;

            // C. Physical Mach-scaled 92mm cold-air inlet & bypass recirculation turbulence (LP4 @ 7.6 kHz, 3 kHz cached SVF!)
            float maIn  = std::abs(scInletVelLive) * invCAmb;
            float bypMag = std::abs(scMdotBypassLive);
            if (updateTurbCoeffs) {
                float stHz = std::clamp(680.0f + 3100.0f * std::min(maIn * 3.5f + bypMag * 2.2f, 1.0f), 650.0f, 3800.0f);
                scBypassSvf.updateBandpassCoeffs(stHz, 0.85f, static_cast<float>(SIM_RATE_HZ));
            }
            float turbAmp = std::clamp(0.10f * maIn * maIn * (0.4f + 0.6f * std::min(static_cast<float>(turboBoostPa * 1e-5), 1.3f))
                                     + 0.14f * bypMag * std::sqrt(std::max(bypMag, 0.0f)), 0.0f, 0.18f);
            float scTurbSig = (turbAmp > 1e-5f)
                ? scTurbLp4.step(scBypassSvf.stepCachedBandpass(randSigned() * scBypassSvf.cNorm)) * turbAmp
                : 0.0f;

            float rawSc = airCatcherSig + housingSig + scTurbSig;
            turboSound = rawSc / (1.0f + 1.1f * std::abs(rawSc)); // smooth physical acoustic-radiation headroom
        } else if (cfg.hasTurbo) {
            // A. Broadband Lighthill/Curle Compressor Aero Whoosh (LP4 @ 8.5 kHz, soft-knee ceiling 0.42!)
            float aeroClean = turboAeroLp4.step(turboAeroMid.step(randSigned() * 2.1f));
            float mdotPos = static_cast<float>(std::max(0.0, compMdot));
            float prRatio = static_cast<float>(std::max(0.0, turboBoostPa / std::max(env.ambientPressurePa(), 20000.0)));
            float uTip = static_cast<float>(PI * 0.058 * turboRpm / 60.0); // CT12B 58 mm exducer tip speed
            float cChg = static_cast<float>(std::sqrt(1.395 * 287.5 * std::max(turboChargeTempK, 250.0)));
            float mTip = std::clamp(uTip / std::max(cChg, 280.0f), 0.0f, 1.35f);
            float thrOpen = static_cast<float>(0.18 + 0.82 * mainThrottleActual);
            float rawAeroAmp = 0.62f * (0.04f + mdotPos * 2.2f) * static_cast<float>(fastPowPos(0.08 + prRatio, 0.65))
                             * (mTip * std::sqrt(mTip)) * thrOpen;
            float aeroAmp = 0.42f * (rawAeroAmp / (0.42f + rawAeroAmp));

            // B. Organic Aero-Excited Transient Spool Resonance + 6-Main-Blade CT12B BPF SVF
            float fShaft1 = static_cast<float>(std::clamp(turboRpm  / 60.0, 220.0, 2450.0));
            float fShaft2 = static_cast<float>(std::clamp(turboRpm2 / 60.0, 220.0, 2400.0));
            float accelBoost = 1.0f + 0.90f * static_cast<float>(std::clamp(turboAccelSmooth / 42000.0, 0.0, 1.0));
            float w1 = turboWhistleSvf1.stepBandpass(aeroClean, fShaft1, 11.5f, static_cast<float>(SIM_RATE_HZ));
            float t2Active = static_cast<float>(std::clamp((turboRpm2 - 22000.0) / 35000.0, 0.0, 1.0));
            float w2 = (t2Active > 0.01f)
                     ? (t2Active * turboWhistleSvf2.stepBandpass(aeroClean, fShaft2, 11.5f, static_cast<float>(SIM_RATE_HZ)))
                     : 0.0f;
            float fBpf1 = std::clamp(6.0f * fShaft1, 1200.0f, 9200.0f);
            float bpf1 = turboBpfSvf1.stepBandpass(aeroClean, fBpf1, 5.5f, static_cast<float>(SIM_RATE_HZ));
            float spoolSig = aeroAmp * (0.64f * aeroClean + 0.26f * accelBoost * (w1 + 0.45f * w2) + 0.24f * bpf1);

            // C. Dual-Band Physical Vacuum-Diaphragm Stock Denso Recirculating BOV (3.0-3.5 kHz pshhh!)
            float bovSig = 0.0f;
            if (bovMdotLive > 1e-4) {
                float mBov = static_cast<float>(bovMdotLive);
                float uBov = mBov / std::max(rhoAmbF * 2.7e-3f, 1e-4f);
                float fBov1 = std::clamp(1100.0f + 14.0f * uBov, 1100.0f, 3000.0f);
                float fBov2 = std::clamp(2300.0f + 16.0f * uBov, 2300.0f, 4800.0f);
                float bovEnv = std::clamp(mBov * 1.45f, 0.0f, 0.48f);
                float n1 = randSigned() * std::sqrt(static_cast<float>(SIM_RATE_HZ) / (static_cast<float>(PI) * fBov1 / 1.35f));
                float n2 = randSigned() * std::sqrt(static_cast<float>(SIM_RATE_HZ) / (static_cast<float>(PI) * fBov2 / 0.95f));
                float b1 = bovStrouhalSvf.stepBandpass(n1, fBov1, 1.35f, static_cast<float>(SIM_RATE_HZ));
                float b2 = bovHiSvf.stepBandpass(n2, fBov2, 0.95f, static_cast<float>(SIM_RATE_HZ));
                bovSig = bovEnv * bovLp4.step(0.62f * b1 + 0.48f * b2);
            }

            // D. Emergent Stage-2 Greitzer (1976) Compressor Surge ("STUU-tu-tu-tu!") — decaying velocity + blade-chop band!
            float surgeSig = 0.0f;
            if (surgeRevVelLive > 0.15) {
                float uRev = static_cast<float>(surgeRevVelLive);
                float dRev = static_cast<float>(std::max(0.0, surgeRevVelLive - prevSurgeRevVel));
                float pNorm = static_cast<float>(std::clamp(chargePipeP / 1.3e5, 0.0, 1.2));
                float fPipe1 = 680.0f + 240.0f * pNorm;
                float fPipe2 = 1220.0f + 360.0f * pNorm;
                float fChop  = std::clamp(2100.0f + 1900.0f * pNorm, 1900.0f, 4600.0f);
                float excite = (0.018f * uRev + 0.055f * dRev) * (0.75f + 0.65f * randSigned());
                float pipe1 = surgePipeSvf1.stepBandpass(excite, fPipe1, 4.6f, static_cast<float>(SIM_RATE_HZ));
                float pipe2 = surgePipeSvf2.stepBandpass(excite, fPipe2, 3.2f, static_cast<float>(SIM_RATE_HZ));
                float chopDrive = 0.016f * uRev * randSigned() * std::sqrt(static_cast<float>(SIM_RATE_HZ) / (static_cast<float>(PI) * fChop / 0.85f));
                float chop  = surgeChopSvf.stepBandpass(chopDrive, fChop, 0.85f, static_cast<float>(SIM_RATE_HZ));
                float preSurge = 3.40f * pipe1 + 1.80f * pipe2 + 1.25f * chop;
                surgeSig = surgeChopLp4.step(preSurge / (1.0f + 1.15f * std::abs(preSurge)));
            } else {
                float pipe1 = surgePipeSvf1.stepBandpass(0.0f, 720.0f, 4.6f, static_cast<float>(SIM_RATE_HZ));
                float pipe2 = surgePipeSvf2.stepBandpass(0.0f, 1280.0f, 3.2f, static_cast<float>(SIM_RATE_HZ));
                float chop  = surgeChopSvf.stepBandpass(0.0f, 2200.0f, 0.85f, static_cast<float>(SIM_RATE_HZ));
                surgeSig = surgeChopLp4.step(3.40f * pipe1 + 1.80f * pipe2 + 1.25f * chop);
            }
            turboSound = spoolSig + bovSig + surgeSig;
        }
        // Clean 42 us (4-sample @ 96 kHz) engine-bay stereo micro-width
        fiStereoDelay.push(turboSound);
        float fiL = turboSound;
        float fiR = fiStereoDelay.tap(4);

        // 4. Physical Small-Engine-Normalized Block Ringing + Finite-Width Valvetrain + EFI Injector Tick
        float mechDispScale = cachedMechDispScale;
        float bankNorm = cfg.dualBankExhaust ? 0.5f : 1.0f;
        float blkSum = bankNorm * (blockExciteL + blockExciteR);
        float blkScale = (cfg.id == EngineId::MarutiSwift_K12N) ? 0.85f : 1.05f;
        float blkSound = blkCoverLp.step((0.45f * blockModes[0].step(blkSum)
                                        + 0.35f * blockModes[1].step(blkSum)
                                        + 0.25f * blockModes[2].step(blkSum)) * blkScale * mechDispScale);

        // Finite 0.22 ms contact-pulse envelope (alpha = 1 - 0.9527) + subtle lash roughness -> kills 36x/42x Dirac spikes!
        vlvPulseL = vlvPulseL * 0.9527f + valveExciteL * 0.095f;
        vlvPulseR = vlvPulseR * 0.9527f + valveExciteR * 0.095f;
        float vlvRawL = vlvPulseL * (1.0f + 0.28f * contactNoise());
        float vlvRawR = vlvPulseR * (1.0f + 0.28f * contactNoise());
        float vlvSum = bankNorm * (vlvRawL + vlvRawR);
        float vlvSound = vlvCoverLp.step((0.55f * valveModes[0].step(vlvSum)
                                        + 0.45f * valveModes[1].step(vlvSum)) * 0.95f * mechDispScale);

        // 5. Mechanical Contact, Gear-Grind Crunch & Structural Failure Resonators (Starter & Gearbox run at 48 kHz!)
        contactSound = 0;
        float grindExcite = 0.0f;
        if (shiftGrindTimer > 0.0) {
            float envG = static_cast<float>(std::sin(PI * std::clamp(shiftGrindTimer / 0.28, 0.0, 1.0)));
            grindPhase += static_cast<float>((460.0 + 0.12 * rpm) * TWO_PI * DT);
            if (grindPhase > static_cast<float>(TWO_PI)) grindPhase -= static_cast<float>(TWO_PI);
            float tooth = grindPhase < float((460.+0.12*rpm)*TWO_PI*DT) ? 2.f : 0.f;
            grindExcite = (tooth + contactNoise()) * envG * float(health.grindIntensity) * 0.19f;
        }
        contactSound += meshMode.step(grindExcite);
        // Mechanical energy excites damped structural modes. Noise is only
        // surface roughness inside the resonators, never the failure trigger.
        impactEnv = std::max(impactEnv,health.impact);
        beltEnv = std::max(beltEnv,health.snap);
        toothEnv = std::max(toothEnv,health.clunk);
        knockEnv = std::max(knockEnv,health.ping);
        health.impact=health.snap=health.clunk=health.ping=0;
        // Gate stripped-gear rattle on coupled input shaft (clutchActual < 0.85, NOT when clutch pressed at 0 km/h!)
        bool rattleStripped = health.isGearStripped(reqGear) && clutchActual < 0.85 && rpm > 100.0;
        if (impactEnv+beltEnv+toothEnv+knockEnv>1e-9f || health.beltVelocity>0.02 ||
            health.scuff>0 || health.slipW>200 || health.valveFloat>0 || rattleStripped) {
            float rough = contactNoise();
            float slip = float(std::min(health.slipW/40000.,1.));
            float scrape = float(std::min(health.scuff*3.,1.)*std::min(rpm/500.,1.));
            float squeal = float(std::clamp(health.beltVelocity/9.,0.,1.));
            float tooth = rattleStripped ? 0.08f : 0.0f;
            contactSound += caseMode.step(rough*impactEnv*2.8f)
                + beltMode.step(rough*(beltEnv*1.25f+squeal*0.24f))
                + toothMode.step(rough*(toothEnv*1.35f+tooth+float(health.valveFloat)*0.23f))
                + knockMode.step(rough*knockEnv*0.13f)
                + scuffMode.step(rough*(0.055f*slip+0.55f*scrape));
            impactEnv*=0.99976f; beltEnv*=0.99946f;
            toothEnv*=0.9996f; knockEnv*=0.996f;
            if (impactEnv<1e-10f) impactEnv=0;
            if (beltEnv<1e-10f) beltEnv=0;
            if (toothEnv<1e-10f) toothEnv=0;
            if (knockEnv<1e-10f) knockEnv=0;
        } else {
            // Allow modal resonators to decay smoothly to zero (fast zero-bypass once silent!)
            contactSound += caseMode.step(0.0f) + beltMode.step(0.0f) + toothMode.step(0.0f)
                          + knockMode.step(0.0f) + scuffMode.step(0.0f);
        }

        // 6. Physically-Merged Far-Field Stereo Routing
        //    - ZERO fiL pollution in busExL/R (front-mounted SC/turbo NEVER radiates through rear tailpipe convolver!)
        //    - Open-air motorcycle Rider Seat routing in DriverCockpit (NO car firewall on bikes!)
        //    - Authentic RearExhaust dominance on V8/I6/commuters!
        float tireExcite = (health.tireW > 1.0)
            ? (contactNoise() * 0.075f * float(std::sqrt(std::min(1.0, health.tireW / 15000.0))))
            : 0.0f;
        contactSound += tireMode.step(tireExcite);
        // Keep failure/contact sounds cleanly scaled separately from motorcycle primary gear whine!
        float wMain = (cfg.layout == EngineLayout::V8Supercharged)  ? 0.76f
                    : (cfg.layout == EngineLayout::ParallelTwin270) ? 0.56f
                    : (cfg.layout == EngineLayout::FlatBoxer6)      ? 0.68f
                    : (cfg.layout == EngineLayout::V12_60Deg)       ? 0.62f : 0.58f;
        float wCross = (cfg.layout == EngineLayout::V8Supercharged)  ? 0.28f
                     : (cfg.layout == EngineLayout::ParallelTwin270) ? 0.44f
                     : (cfg.layout == EngineLayout::FlatBoxer6)      ? 0.42f
                     : (cfg.layout == EngineLayout::V12_60Deg)       ? 0.48f : 0.52f;
        float rearFiDir    = cfg.hasSupercharger ? 0.055f : (cfg.hasTurbo ? 0.22f : 0.0f);
        float cockpitFiDir = cfg.hasSupercharger ? 0.26f  : (cfg.hasTurbo ? 0.34f : 0.0f);
        float bayFiDir     = cfg.hasSupercharger ? 0.65f  : (cfg.hasTurbo ? 0.55f : 0.0f);
        float dynoFiDir    = cfg.hasSupercharger ? 0.30f  : (cfg.hasTurbo ? 0.30f : 0.0f);

        const bool isGt3 = (cfg.id == EngineId::PorscheGT3_992);
        const bool isSvj = (cfg.id == EngineId::LamborghiniAventador_SVJ);
        const bool isMidRearEngine = (isSvj || isGt3);
        const float bikeHdrL = cfg.isMotorcycle ? (0.24f * colPunchL) : 0.0f;
        const float bikeHdrR = cfg.isMotorcycle ? (0.24f * colPunchR) : 0.0f;

        // Track AC muffler shell pressure for car cabin 140 Hz floorpan/trunk bass shelf
        float mufPNow = 0.5f * (pipes.mufflerP[0] + pipes.mufflerP[1]);
        mufPMean += 0.00025f * (mufPNow - mufPMean);
        float mufPAc = (mufPNow - mufPMean) * 1.6e-5f * dispGain;
        floorpanLp += 0.00916f * (mufPAc - floorpanLp);

        float busExL = 0.0f, busExR = 0.0f;
        float busDirL = 0.0f, busDirR = 0.0f;
        switch (ctrl.micPos) {
            case MicPosition::RearExhaust: {
                float rearInW  = isSvj ? 0.08f : ((cfg.id == EngineId::MarutiSwift_K12N) ? 0.06f : 0.16f);
                float rearVlvW = cfg.isMotorcycle ? 0.12f : (isGt3 ? 0.030f : (isSvj ? 0.014f : (cfg.id == EngineId::MarutiSwift_K12N ? 0.012f : 0.025f)));
                float rearBlkW = cfg.isMotorcycle ? 0.18f : (isSvj ? 0.030f : (cfg.id == EngineId::MarutiSwift_K12N ? 0.025f : 0.06f));
                busExL  = wMain * exhL + wCross * exhR;
                busExR  = wMain * exhR + wCross * exhL;
                busDirL = rearInW * (0.6f * inL + 0.4f * inR) + rearFiDir * fiL
                        + rearBlkW * blkSound + rearVlvW * vlvSound
                        + 0.35f * contactSound + bikeHdrL;
                busDirR = rearInW * (0.6f * inR + 0.4f * inL) + rearFiDir * fiR
                        + rearBlkW * blkSound + rearVlvW * vlvSound
                        + 0.35f * contactSound + bikeHdrR;
                break;
            }
            case MicPosition::DriverCockpit: {
                float rawExL = 0.56f * exhL + 0.44f * exhR;
                float rawExR = 0.56f * exhR + 0.44f * exhL;
                if (cfg.isMotorcycle) {
                    // Open-air motorcycle Rider Seat: crisp 1/r balance between Rear Exhaust and Engine Side!
                    const bool isRe650 = (cfg.id == EngineId::RoyalEnfield_650);
                    float bikeInW = (cfg.id == EngineId::SuzukiHayabusa_G3) ? 1.05f : (isRe650 ? 0.72f : 0.52f);
                    float bikeExW = isRe650 ? 0.36f : ((cfg.id == EngineId::SuzukiHayabusa_G3) ? 0.52f : 0.56f);
                    float hdrW    = isRe650 ? 2.60f : 1.00f;
                    busExL  = bikeExW * rawExL;
                    busExR  = bikeExW * rawExR;
                    busDirL = bikeInW * (0.65f * inL + 0.35f * inR) + (isRe650 ? 0.62f : 0.38f) * blkSound + (isRe650 ? 0.52f : 0.32f) * vlvSound
                            + 0.75f * contactSound + hdrW * bikeHdrL;
                    busDirR = bikeInW * (0.65f * inR + 0.35f * inL) + (isRe650 ? 0.62f : 0.38f) * blkSound + (isRe650 ? 0.52f : 0.32f) * vlvSound
                            + 0.75f * contactSound + hdrW * bikeHdrR;
                } else {
                    // Car cabin firewall attenuation on BOTH busEx AND busDir + floorpan bass shelf!
                    float cabAlpha = isGt3 ? 0.135f : (isSvj ? 0.015f : 0.060f);
                    cabinLpL += cabAlpha * (rawExL - cabinLpL);
                    cabinLpR += cabAlpha * (rawExR - cabinLpR);
                    float cabExW = isGt3 ? 0.90f : (isMidRearEngine ? 0.84f : 0.76f);
                    float floorW = (cfg.id == EngineId::MarutiSwift_K12N) ? 0.08f
                                 : (isSvj ? 0.90f : (cfg.hasSupercharger ? 0.34f : 0.28f));
                    busExL  = cabExW * cabinLpL + floorW * floorpanLp;
                    busExR  = cabExW * cabinLpR + floorW * floorpanLp;
                    float cabInW = isSvj ? 0.72f : 0.52f;
                    float rawDirL = cabInW * (0.62f * inL + 0.38f * inR) + cockpitFiDir * fiL
                                  + 0.22f * blkSound + 0.14f * vlvSound + 0.85f * contactSound;
                    float rawDirR = cabInW * (0.62f * inR + 0.38f * inL) + cockpitFiDir * fiR
                                  + 0.22f * blkSound + 0.14f * vlvSound + 0.85f * contactSound;
                    busDirL = rawDirL;
                    busDirR = rawDirR;
                }
                break;
            }
            case MicPosition::EngineBayITB: {
                const bool isRe650 = (cfg.id == EngineId::RoyalEnfield_650);
                float bayExW  = isRe650 ? 0.09f
                              : (cfg.id == EngineId::HeroSplendor_100) ? 0.20f
                              : (cfg.id == EngineId::MarutiSwift_K12N) ? 0.09f
                              : (cfg.isMotorcycle ? 0.36f : (isMidRearEngine ? 0.42f : 0.14f));
                float bayInW  = (cfg.id == EngineId::SuzukiHayabusa_G3) ? 0.95f : (isRe650 ? 0.85f : 0.72f);
                float bayBlkW = isRe650 ? 0.85f : (cfg.isMotorcycle ? 0.58f : 0.34f);
                float bayVlvW = isRe650 ? 0.72f : (cfg.isMotorcycle ? 0.46f : (isSvj ? 0.10f : 0.22f));
                float frontHdrL = (!cfg.isMotorcycle && !isMidRearEngine) ? (0.25f * colPunchL) : ((isRe650 ? 3.20f : 1.00f) * bikeHdrL);
                float frontHdrR = (!cfg.isMotorcycle && !isMidRearEngine) ? (0.25f * colPunchR) : ((isRe650 ? 3.20f : 1.00f) * bikeHdrR);
                busExL  = bayExW * (0.58f * exhL + 0.42f * exhR);
                busExR  = bayExW * (0.58f * exhR + 0.42f * exhL);
                busDirL = bayInW * (0.65f * inL + 0.35f * inR) + bayFiDir * fiL
                        + bayBlkW * blkSound + bayVlvW * vlvSound
                        + 0.72f * contactSound + frontHdrL;
                busDirR = bayInW * (0.65f * inR + 0.35f * inL) + bayFiDir * fiR
                        + bayBlkW * blkSound + bayVlvW * vlvSound
                        + 0.72f * contactSound + frontHdrR;
                break;
            }
            case MicPosition::DynoCell: {
                float dynoVlvW = cfg.isMotorcycle ? 0.16f : 0.08f;
                busExL  = wMain * exhL + wCross * exhR;
                busExR  = wMain * exhR + wCross * exhL;
                busDirL = 0.38f * (0.6f * inL + 0.4f * inR) + dynoFiDir * fiL
                        + 0.20f * blkSound + dynoVlvW * vlvSound
                        + 0.45f * contactSound + bikeHdrL;
                busDirR = 0.38f * (0.6f * inR + 0.4f * inL) + dynoFiDir * fiR
                        + 0.20f * blkSound + dynoVlvW * vlvSound
                        + 0.45f * contactSound + bikeHdrR;
                break;
            }
        }

        // Raw 96 kHz buses pass directly into the 79-tap Kaiser -94.7 dB Polyphase Half-Band FIR Decimator in stepAudioFrame48k!
        outExhL = busExL;
        outExhR = busExR;
        outDirL = busDirL;
        outDirR = busDirR;
    }

    inline void stepAudioFrame48k(const SimControls& ctrl, float& outL, float& outR) noexcept {
        frameBdTurbL = 0.0f;
        frameBdTurbR = 0.0f;
        frameInjExcite = 0.0f;
        float exL0, exR0, drL0, drR0;
        float exL1, exR1, drL1, drR1;
        stepOnce(ctrl, exL0, exR0, drL0, drR0);
        stepOnce(ctrl, exL1, exR1, drL1, drR1);

        // 79-Tap Kaiser Polyphase Half-Band FIR Decimation (96 kHz -> 48 kHz, +-0.00016 dB passband, -94.70 dB stopband >= 28 kHz!)
        float exh48L = 0.0f, exh48R = 0.0f, dir48L = 0.0f, dir48R = 0.0f;
        decimator.decimatePair(exL0, exR0, drL0, drR0, exL1, exR1, drL1, drR1, exh48L, exh48R, dir48L, dir48R);

        // 48 kHz Band-Limited Dual-Stage Aeroacoustic Turbulence + EFI Injector + Belt Friction (ALL LP4 <= 7.2 kHz!)
        {
            const int rIdx = (cfg.singleExitExhaust || !cfg.dualBankExhaust) ? 0 : 1;
            const float dispGain = cachedDispGain;
            const float cAmbF = static_cast<float>(env.speedOfSoundMs());
            const float invCAmb = 1.0f / std::max(cAmbF, 260.0f);
            const float rhoRel = static_cast<float>(env.airDensityKgM3()) * (1.0f / 1.2041f);
            const float dTpF = std::max(static_cast<float>(cfg.exhTailpipeDiam), 0.018f);
            const double rpm = std::max(0.0, omega * 60.0 / TWO_PI);
            const double effRed = effectiveRedlineRpm(ctrl);
            const float rpmFrac = static_cast<float>(std::clamp((rpm - cfg.idleRpm) / std::max(effRed - cfg.idleRpm, 1000.0), 0.0, 1.0));
            constexpr float uTpAlpha = static_cast<float>((1.0 / AUDIO_RATE_HZ) / 0.012);
            uTpSmoothL += uTpAlpha * (std::abs(pipes.exhTailpipes[0].u[32]) - uTpSmoothL);
            uTpSmoothR += uTpAlpha * (std::abs(pipes.exhTailpipes[rIdx].u[32]) - uTpSmoothR);
            const float uTpL = uTpSmoothL;
            const float uTpR = (rIdx == 0) ? uTpSmoothL : uTpSmoothR;
            const float maTpL = uTpL * invCAmb;
            const float maTpR = uTpR * invCAmb;
            const bool dualSnorkels = (!cfg.singleIntakePlenum && cfg.dualBankExhaust) || (cfg.singleIntakePlenum && cfg.isITB && cfg.dualBankExhaust);

            if (turbCoeffCounter < 2) {
                float fBd = std::clamp(650.0f + 1350.0f * rpmFrac, 600.0f, 2200.0f);
                blowdownSvfL.updateBandpassCoeffs(fBd, 0.45f, static_cast<float>(AUDIO_RATE_HZ));
                blowdownSvfR.updateBandpassCoeffs(fBd, 0.45f, static_cast<float>(AUDIO_RATE_HZ));
                float invDTp = 1.0f / dTpF;
                float fStLowL = std::clamp(0.20f * uTpL * invDTp, 55.0f, 380.0f);
                float fStLowR = (rIdx == 0) ? fStLowL : std::clamp(0.20f * uTpR * invDTp, 55.0f, 380.0f);
                rumbleSvfL.updateBandpassCoeffs(fStLowL, 0.72f, static_cast<float>(AUDIO_RATE_HZ));
                rumbleSvfR.updateBandpassCoeffs(fStLowR, 0.72f, static_cast<float>(AUDIO_RATE_HZ));
                float fStHiL = std::clamp(1.15f * uTpL * invDTp, 650.0f, 3600.0f);
                float fStHiR = (rIdx == 0) ? fStHiL : std::clamp(1.15f * uTpR * invDTp, 650.0f, 3600.0f);
                jetSvfL.updateBandpassCoeffs(fStHiL, 0.58f, static_cast<float>(AUDIO_RATE_HZ));
                jetSvfR.updateBandpassCoeffs(fStHiR, 0.58f, static_cast<float>(AUDIO_RATE_HZ));
            }

            float bdL_in = 0.5f * frameBdTurbL;
            float bdR_in = 0.5f * frameBdTurbR;
            if (rIdx == 0 || cfg.mergeExhaustAtMuffler) {
                float mergedBd = cfg.dualBankExhaust ? (0.7071f * (bdL_in + bdR_in)) : bdL_in;
                bdL_in = bdR_in = mergedBd;
            }
            float valveTurbGate = cfg.hasActiveExhaust ? (0.04f + 0.96f * exhaustValveOpen) : 1.0f;
            float bdGate = cfg.blowdownTurbScale * valveTurbGate;
            float bdScale = cachedBdScaleBase * bdGate;
            float bdRawL = blowdownSvfL.stepCachedBandpass(randSigned() * blowdownSvfL.cNorm * (bdL_in * bdScale));
            float bdRawR = (rIdx == 0) ? bdRawL : blowdownSvfR.stepCachedBandpass(randSigned() * blowdownSvfR.cNorm * (bdR_in * bdScale));

            float maEffL = maTpL / (1.0f + 1.45f * maTpL);
            float maEffR = maTpR / (1.0f + 1.45f * maTpR);
            float maEffL2 = maEffL * maEffL;
            float maEffR2 = maEffR * maEffR;
            float rmbGate = cfg.blowdownTurbScale * (cfg.hasActiveExhaust ? (0.06f + 0.94f * exhaustValveOpen) : 1.0f);
            float rumbleL = rumbleSvfL.stepCachedBandpass(randSigned() * rumbleSvfL.cNorm * (0.45f * dispGain * rmbGate * rhoRel * maEffL2));
            float rumbleR = (rIdx == 0) ? rumbleL : rumbleSvfR.stepCachedBandpass(randSigned() * rumbleSvfR.cNorm * (0.45f * dispGain * rmbGate * rhoRel * maEffR2));

            float jetGate = cfg.blowdownTurbScale * (cfg.hasActiveExhaust ? (0.05f + 0.95f * exhaustValveOpen) : 1.0f);
            float jetGainL = dispGain * jetGate * rhoRel * (0.24f * maEffL2 + 0.78f * maEffL2 * maEffL);
            float jetGainR = dispGain * jetGate * rhoRel * (0.24f * maEffR2 + 0.78f * maEffR2 * maEffR);
            float jetRawL = jetSvfL.stepCachedBandpass(randSigned() * jetSvfL.cNorm * jetGainL);
            float jetRawR = (rIdx == 0) ? jetRawL : jetSvfR.stepCachedBandpass(randSigned() * jetSvfR.cNorm * jetGainR);

            float exhTurbL = exhTurbLpL.step(bdRawL + jetRawL) + rumbleL;
            float exhTurbR = (rIdx == 0) ? exhTurbL : (exhTurbLpR.step(bdRawR + jetRawR) + rumbleR);

            // NA intake throttle-lip & bellmouth shear turbulence (48 kHz, LP4 @ 6.6 kHz)
            float inTurbL = 0.0f, inTurbR = 0.0f;
            if (!cfg.hasTurbo && !cfg.hasSupercharger) {
                float uInL = 0.0f, uInR = 0.0f;
                if (cfg.isITB) {
                    int cL = 0, cR = 0;
                    for (int i = 0; i < cfg.numCylinders; ++i) {
                        float u4 = std::abs(pipes.intakeRunners[i].u[4]);
                        if (cfg.singleIntakePlenum || !cfg.dualBankExhaust || cfg.cylBank[i] == 0) { uInL += u4; cL++; }
                        else { uInR += u4; cR++; }
                    }
                    uInL = (cL > 0) ? (uInL / cL) : 0.0f;
                    uInR = (cR > 0) ? (uInR / cR) : uInL;
                } else {
                    uInL = std::abs(pipes.intakeSnorkels[0].u[0]);
                    uInR = dualSnorkels ? std::abs(pipes.intakeSnorkels[1].u[0]) : uInL;
                }
                float maInL = uInL * invCAmb;
                float maInR = uInR * invCAmb;
                if (turbCoeffCounter < 2) {
                    float fInL = std::clamp(750.0f + 2400.0f * maInL, 650.0f, 3400.0f);
                    float fInR = (!dualSnorkels) ? fInL : std::clamp(750.0f + 2400.0f * maInR, 650.0f, 3400.0f);
                    inTurbSvfL.updateBandpassCoeffs(fInL, 0.65f, static_cast<float>(AUDIO_RATE_HZ));
                    inTurbSvfR.updateBandpassCoeffs(fInR, 0.65f, static_cast<float>(AUDIO_RATE_HZ));
                }
                float dpNormL = std::clamp(std::abs(pipes.plenumP[0]) * (1.0f / 85000.0f), 0.0f, 1.0f);
                float dpNormR = std::clamp(std::abs(pipes.plenumP[dualSnorkels ? 1 : 0]) * (1.0f / 85000.0f), 0.0f, 1.0f);
                float thrF = static_cast<float>(throttleActual);
                float tapScale = 0.55f + 0.65f * std::clamp(cfg.intakeRunnerTapGain, 0.0f, 1.0f);
                float inAmpL = dispGain * tapScale * (0.11f * maInL * maInL * (0.35f + 0.65f * thrF) + 0.025f * maInL * dpNormL * (1.0f - thrF));
                float inAmpR = dispGain * tapScale * (0.11f * maInR * maInR * (0.35f + 0.65f * thrF) + 0.025f * maInR * dpNormR * (1.0f - thrF));
                inTurbL = inTurbLpL.step(inTurbSvfL.stepCachedBandpass(randSigned() * inTurbSvfL.cNorm * inAmpL));
                inTurbR = (!dualSnorkels) ? inTurbL : inTurbLpR.step(inTurbSvfR.stepCachedBandpass(randSigned() * inTurbSvfR.cNorm * inAmpR));
                if (!cfg.dualBankExhaust) { inTurbL *= 0.7071f; inTurbR = inTurbL; }
            }

            // 48 kHz LP4-bounded EFI solenoid injector rail tick & accessory-belt/chain friction (ZERO >10 kHz hiss/ultra!)
            float injSound = injLp4.step((0.55f * injMode1.step(frameInjExcite)
                                        + 0.45f * injMode2.step(frameInjExcite)) * cachedMechDispScale);
            float beltFric = (rpm > 120.0)
                ? beltFricLp4.step(beltFricBp.step(contactNoise()) * 0.009f * static_cast<float>(std::sqrt(rpm * 0.001)) * cachedMechDispScale)
                : beltFricLp4.step(0.0f);

            // Route 48 kHz turbulence & car cockpit firewall LP2 with exact micPos geometry!
            float wMain = (cfg.layout == EngineLayout::V8Supercharged)  ? 0.76f
                        : (cfg.layout == EngineLayout::ParallelTwin270) ? 0.56f
                        : (cfg.layout == EngineLayout::FlatBoxer6)      ? 0.68f
                        : (cfg.layout == EngineLayout::V12_60Deg)       ? 0.62f : 0.58f;
            float wCross = (cfg.layout == EngineLayout::V8Supercharged)  ? 0.28f
                         : (cfg.layout == EngineLayout::ParallelTwin270) ? 0.44f
                         : (cfg.layout == EngineLayout::FlatBoxer6)      ? 0.42f
                         : (cfg.layout == EngineLayout::V12_60Deg)       ? 0.48f : 0.52f;
            const bool isGt3 = (cfg.id == EngineId::PorscheGT3_992);
            const bool isSvj = (cfg.id == EngineId::LamborghiniAventador_SVJ);
            const bool isMidRearEngine = (isSvj || isGt3);

            // 48 kHz 100%-Physics Gearbox & Transmission Acoustics (T1-T6) + Dual-Bus Firewall Routing
            const auto& gb = cfg.gearbox;
            const TxAudioOut txOut = tx.step48k(
                cfg, omega, vehicleSpeed, clutchActual, throttleActual,
                lastInstBrakeT, prevTorqueSmooth, lastClutchSlipTorque,
                health.viscosity, actualGear, ctrl.shortFinalDrive, ctrl.highBoostMode
            );

            // 48 kHz 100%-Physics Starter Motor Acoustics (S1-S3, strict 1-branch 0.000% running early-out!)
            const auto& st = cfg.starter;
            const StarterAudioOut stOut = starter.step48k(
                st, omega, starterArmOmega,
                lastSolenoidCmd, starterEngaged, (starterSeizedPending || health.locked()),
                lastStarterLoadFrac, lastCompLoadFrac,
                starterEngagePending, starterReleasePending
            );
            starterEngagePending = false;
            starterSeizedPending = false;
            starterReleasePending = false;

            switch (ctrl.micPos) {
                case MicPosition::RearExhaust: {
                    float rearInW = isSvj ? 0.08f : ((cfg.id == EngineId::MarutiSwift_K12N) ? 0.05f : 0.16f);
                    float rearInjW = (cfg.id == EngineId::MarutiSwift_K12N) ? 0.004f : 0.015f;
                    float rearBeltW = cfg.isMotorcycle ? 0.045f : ((cfg.id == EngineId::MarutiSwift_K12N) ? 0.004f : 0.012f);
                    exh48L += wMain * exhTurbL + wCross * exhTurbR;
                    exh48R += wMain * exhTurbR + wCross * exhTurbL;
                    dir48L += rearInW * (0.6f * inTurbL + 0.4f * inTurbR) + rearInjW * injSound + rearBeltW * beltFric
                            + gb.wShiftCabin[0] * txOut.shiftCabL + gb.wGearUnder[0] * txOut.gearUnderL
                            + gb.wDiffOrChain[0] * txOut.diffChainL + gb.wLash[0] * txOut.lash
                            + st.wStarterAir[0] * stOut.airL + st.wStarterStruct[0] * stOut.structL;
                    dir48R += rearInW * (0.6f * inTurbR + 0.4f * inTurbL) + rearInjW * injSound + rearBeltW * beltFric
                            + gb.wShiftCabin[0] * txOut.shiftCabR + gb.wGearUnder[0] * txOut.gearUnderR
                            + gb.wDiffOrChain[0] * txOut.diffChainR + gb.wLash[0] * txOut.lash
                            + st.wStarterAir[0] * stOut.airR + st.wStarterStruct[0] * stOut.structR;
                    break;
                }
                case MicPosition::DriverCockpit: {
                    float rawExTL = 0.56f * exhTurbL + 0.44f * exhTurbR;
                    float rawExTR = 0.56f * exhTurbR + 0.44f * exhTurbL;
                    if (cfg.isMotorcycle) {
                        const bool isRe650 = (cfg.id == EngineId::RoyalEnfield_650);
                        float bikeInW = (cfg.id == EngineId::SuzukiHayabusa_G3) ? 1.05f : (isRe650 ? 0.72f : 0.52f);
                        float bikeExW = isRe650 ? 0.36f : ((cfg.id == EngineId::SuzukiHayabusa_G3) ? 0.52f : 0.56f);
                        exh48L += bikeExW * rawExTL;
                        exh48R += bikeExW * rawExTR;
                        dir48L += bikeInW * (0.65f * inTurbL + 0.35f * inTurbR) + 0.22f * injSound + 0.09f * beltFric
                                + gb.wShiftCabin[1] * txOut.shiftCabL + gb.wGearUnder[1] * txOut.gearUnderL
                                + gb.wDiffOrChain[1] * txOut.diffChainL + gb.wLash[1] * txOut.lash
                                + st.wStarterAir[1] * stOut.airL + st.wStarterStruct[1] * stOut.structL;
                        dir48R += bikeInW * (0.65f * inTurbR + 0.35f * inTurbL) + 0.22f * injSound + 0.09f * beltFric
                                + gb.wShiftCabin[1] * txOut.shiftCabR + gb.wGearUnder[1] * txOut.gearUnderR
                                + gb.wDiffOrChain[1] * txOut.diffChainR + gb.wLash[1] * txOut.lash
                                + st.wStarterAir[1] * stOut.airR + st.wStarterStruct[1] * stOut.structR;
                    } else {
                        float cabAlpha48 = isGt3 ? 0.25f : (isSvj ? 0.030f : 0.116f);
                        cabinTurbLpL += cabAlpha48 * (rawExTL - cabinTurbLpL);
                        cabinTurbLpR += cabAlpha48 * (rawExTR - cabinTurbLpR);
                        float cabExW = isGt3 ? 0.90f : (isMidRearEngine ? 0.84f : 0.76f);
                        exh48L += cabExW * cabinTurbLpL;
                        exh48R += cabExW * cabinTurbLpR;
                        float cabInW = isSvj ? 0.72f : 0.52f;
                        // PRE-firewall: under-hood gear mesh, rear diff, driveline lash, airborne starter
                        float rawDirL = dir48L + cabInW * (0.62f * inTurbL + 0.38f * inTurbR) + 0.14f * injSound + 0.055f * beltFric
                                      + gb.wGearUnder[1] * txOut.gearUnderL + gb.wDiffOrChain[1] * txOut.diffChainL + gb.wLash[1] * txOut.lash
                                      + st.wStarterAir[1] * stOut.airL;
                        float rawDirR = dir48R + cabInW * (0.62f * inTurbR + 0.38f * inTurbL) + 0.14f * injSound + 0.055f * beltFric
                                      + gb.wGearUnder[1] * txOut.gearUnderR + gb.wDiffOrChain[1] * txOut.diffChainR + gb.wLash[1] * txOut.lash
                                      + st.wStarterAir[1] * stOut.airR;
                        dir48L = cabinDirLpL.step(rawDirL);
                        dir48R = cabinDirLpR.step(rawDirR);
                        if (cfg.hasSupercharger) {
                            dir48L += 0.08f * cabinCowlScL.step(rawDirL);
                            dir48R += 0.08f * cabinCowlScR.step(rawDirR);
                        }
                        // POST-firewall bypass: in-cabin console shifter, tunnel whine & structural starter/CFRP bulkhead!
                        dir48L += gb.wShiftCabin[1] * txOut.shiftCabL + gb.wTunnelBypass[1] * txOut.tunnelBypassL
                                + st.wStarterStruct[1] * stOut.structL;
                        dir48R += gb.wShiftCabin[1] * txOut.shiftCabR + gb.wTunnelBypass[1] * txOut.tunnelBypassR
                                + st.wStarterStruct[1] * stOut.structR;
                    }
                    break;
                }
                case MicPosition::EngineBayITB: {
                    const bool isRe650 = (cfg.id == EngineId::RoyalEnfield_650);
                    float bayExW = isRe650 ? 0.09f
                                 : (cfg.id == EngineId::HeroSplendor_100) ? 0.20f
                                 : (cfg.id == EngineId::MarutiSwift_K12N) ? 0.09f
                                 : (cfg.isMotorcycle ? 0.36f : (isMidRearEngine ? 0.42f : 0.14f));
                    float bayInW = (cfg.id == EngineId::SuzukiHayabusa_G3) ? 0.95f : (isRe650 ? 0.85f : 0.72f);
                    exh48L += bayExW * (0.58f * exhTurbL + 0.42f * exhTurbR);
                    exh48R += bayExW * (0.58f * exhTurbR + 0.42f * exhTurbL);
                    dir48L += bayInW * (0.65f * inTurbL + 0.35f * inTurbR) + 0.82f * injSound + 0.68f * beltFric
                            + gb.wShiftCabin[2] * txOut.shiftCabL + gb.wGearUnder[2] * txOut.gearUnderL
                            + gb.wDiffOrChain[2] * txOut.diffChainL + gb.wLash[2] * txOut.lash
                            + st.wStarterAir[2] * stOut.airL + st.wStarterStruct[2] * stOut.structL;
                    dir48R += bayInW * (0.65f * inTurbR + 0.35f * inTurbL) + 0.82f * injSound + 0.68f * beltFric
                            + gb.wShiftCabin[2] * txOut.shiftCabR + gb.wGearUnder[2] * txOut.gearUnderR
                            + gb.wDiffOrChain[2] * txOut.diffChainR + gb.wLash[2] * txOut.lash
                            + st.wStarterAir[2] * stOut.airR + st.wStarterStruct[2] * stOut.structR;
                    break;
                }
                case MicPosition::DynoCell:
                    exh48L += wMain * exhTurbL + wCross * exhTurbR;
                    exh48R += wMain * exhTurbR + wCross * exhTurbL;
                    dir48L += 0.38f * (0.6f * inTurbL + 0.4f * inTurbR) + 0.14f * injSound + 0.045f * beltFric
                            + gb.wShiftCabin[3] * txOut.shiftCabL + gb.wGearUnder[3] * txOut.gearUnderL
                            + gb.wDiffOrChain[3] * txOut.diffChainL + gb.wLash[3] * txOut.lash
                            + st.wStarterAir[3] * stOut.airL + st.wStarterStruct[3] * stOut.structL;
                    dir48R += 0.38f * (0.6f * inTurbR + 0.4f * inTurbL) + 0.14f * injSound + 0.045f * beltFric
                            + gb.wShiftCabin[3] * txOut.shiftCabR + gb.wGearUnder[3] * txOut.gearUnderR
                            + gb.wDiffOrChain[3] * txOut.diffChainR + gb.wLash[3] * txOut.lash
                            + st.wStarterAir[3] * stOut.airR + st.wStarterStruct[3] * stOut.structR;
                    break;
            }
        }

        // 100% WET Real-Time AVX2 2,048-Tap Physical Acoustic FIR Convolver @ 48 kHz (ZERO dry-bypass phase notches!)
        convolver.configureIfNeeded(cfg.id, ctrl.micPos, exhaustValveOpen < 0.45f, cfg.isMotorcycle, env);
        float convL = 0.0f, convR = 0.0f;
        convolver.processStereo48k(exh48L, exh48R, convL, convR);

        float mixL = convL * 1.15f + dir48L;
        float mixR = convR * 1.15f + dir48R;

        // Calibrated True-RMS Soft Bus Governor (active-valve aware!) + 2 ms Lookahead Peak Limiter
        float sq = 0.5f * (mixL * mixL + mixR * mixR);
        float lvlGain = leveler.computeGovernorGain(sq, exhaustValveOpen, cfg.hasActiveExhaust);
        float g = ctrl.masterGain * lvlGain * cfg.acousticPresenceGain;

        float limL = 0.0f, limR = 0.0f;
        leveler.applyLookaheadLimiter(mixL * g, mixR * g, limL, limR);

        // 2x Oversampled ADAA1 tanh Soft Saturation (<= -85 dBc aliasing!)
        float satL = 0.0f, satR = 0.0f;
        adaaSat.process48k(limL, limR, satL, satR);

        // Suppress residual ultrasonic energy above 15.6 kHz and remove subsonic DC (< 6.0 Hz 2nd-order Butterworth)
        satL = antiImagingL.step(satL);
        satR = antiImagingR.step(satR);
        outL = dcBlockL.step(satL);
        outR = dcBlockR.step(satR);
    }

    void fillTelemetry(TelemetrySnapshot& snap, const SimControls& ctrl, double cpuLoadPct) const noexcept {
        snap.health = health;
        snap.damageEnabled = ctrl.damageEnabled;
        if (cfg.hasTurbo || cfg.hasSupercharger) {
            snap.intakeC = turboChargeTempK - 273.15;
        } else {
            double plenC = 0.5 * (pipes.plenumT[0] + pipes.plenumT[1]) - 273.15;
            snap.intakeC = std::max(plenC, health.airboxC);
        }
        snap.catC = pipes.exhCollectors[0].Twall[9]-273.15;
        snap.mufflerC = pipes.silencerWallK[0]-273.15;
        snap.engineId = cfg.id;
        snap.layout = cfg.layout;
        snap.numCylinders = cfg.numCylinders;
        snap.hasTurbo = cfg.hasTurbo;
        snap.hasSupercharger = cfg.hasSupercharger;
        snap.scBypassOpen = static_cast<float>(scBypassOpen);
        snap.crankAngleRad = crankAngle;
        snap.rpm = omega * 60.0 / TWO_PI;
        snap.redlineRpm = effectiveRedlineRpm(ctrl);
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
        snap.manifoldPressKpa = manifoldPressSmoothKpa;
        snap.turboRpm = turboRpm;
        snap.turboBoostBar = turboBoostPa * 1e-5;
        snap.turboAngleRad = turboAngleRad;
        snap.secondShaftAngle = secondShaftAngle;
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
        snap.gear = actualGear;
        snap.gearDropSeq = gearDropSeq;
        snap.ignitionOn = isAuto ? autoIgnition : ctrl.ignitionOn;
        snap.starterActive = (health.protectedMode || (health.starterC < 190 && health.charge > 0.02))
                          && !health.locked() && (isAuto ? autoStarterCrank : ctrl.starterHeld);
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
                snap.exhTailPress[b][k] = pipes.exhTailpipes[b].p[k * 2 + 1];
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
