#pragma once
#include <immintrin.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include "engine_spec.h"

namespace gt3 {

enum class MicPosition : int {
    RearExhaust   = 0,
    DriverCockpit = 1,
    EngineBayITB  = 2,
    DynoCell      = 3
};

// ============================================================================
// 2nd-Order Butterworth Low-Pass Biquad (Exact 0 dB Passband, -12 dB/oct Roll-off)
// ============================================================================
struct ButterworthLP2 {
    float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f;
    float a1 = 0.0f, a2 = 0.0f;
    float x1 = 0.0f, x2 = 0.0f, y1 = 0.0f, y2 = 0.0f;

    void configure(float cutoffHz, float sampleRate) noexcept {
        float fc = std::clamp(cutoffHz, 20.0f, sampleRate * 0.45f);
        float K = std::tan(static_cast<float>(PI) * fc / sampleRate);
        float K2 = K * K;
        float sqrt2K = 1.41421356237f * K;
        float norm = 1.0f / (1.0f + sqrt2K + K2);
        b0 = K2 * norm;
        b1 = 2.0f * b0;
        b2 = b0;
        a1 = 2.0f * (K2 - 1.0f) * norm;
        a2 = (1.0f - sqrt2K + K2) * norm;
    }

    void reset() noexcept { x1 = x2 = y1 = y2 = 0.0f; }

    inline float step(float x) noexcept {
        float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
        x2 = x1; x1 = x;
        y2 = y1; y1 = y;
        return y;
    }
};

// ============================================================================
// 2nd-Order Butterworth High-Pass Biquad (Clean >900 Hz Header Bark Extraction)
// ============================================================================
struct ButterworthHP2 {
    float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f;
    float a1 = 0.0f, a2 = 0.0f;
    float x1 = 0.0f, x2 = 0.0f, y1 = 0.0f, y2 = 0.0f;

    void configure(float cutoffHz, float sampleRate) noexcept {
        float fc = std::clamp(cutoffHz, 20.0f, sampleRate * 0.45f);
        float K = std::tan(static_cast<float>(PI) * fc / sampleRate);
        float K2 = K * K;
        float sqrt2K = 1.41421356237f * K;
        float norm = 1.0f / (1.0f + sqrt2K + K2);
        b0 = norm;
        b1 = -2.0f * norm;
        b2 = norm;
        a1 = 2.0f * (K2 - 1.0f) * norm;
        a2 = (1.0f - sqrt2K + K2) * norm;
    }

    void reset() noexcept { x1 = x2 = y1 = y2 = 0.0f; }

    inline float step(float x) noexcept {
        float y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
        x2 = x1; x1 = x;
        y2 = y1; y1 = y;
        return y;
    }
};

// ============================================================================
// Zero-Asset AVX2+FMA3 Physical Acoustic Space & Exhaust Tailpipe Convolver
//
// Audited Design Rules:
//   1. Flat broadband radiation response (<= +-2.5 dB passband ripple; shell
//      sheen normalized by 1/(tau*SR) so ZERO +15 dB vowel-formant spikes!).
//   2. Pure all-pass ITD stereo delay (0.00 dB L/R comb notch across 0..24 kHz!).
//   3. Pre-LPF passband gain normalization (closing exhaust valve attenuates
//      highs cleanly with ZERO +12.5 dB muffled bass boost!).
//   4. Smooth 25 ms crossfade on Open/Muffled exhaust valve transitions
//      (ZERO live valve-switch clicks!).
// ============================================================================
class PhysicalAcousticConvolver {
public:
    static constexpr int IR_TAPS = 2048; // 42.7 ms @ 48 kHz (8 KB/ch -> 100% L1D cache resident!)
    static constexpr int XFADE_LEN = 1200; // 25 ms click-free crossfade @ 48 kHz

    alignas(32) float irL[IR_TAPS]{};
    alignas(32) float irR[IR_TAPS]{};
    alignas(32) float prevIrL[IR_TAPS]{};
    alignas(32) float prevIrR[IR_TAPS]{};
    alignas(32) float histL[IR_TAPS * 2]{};
    alignas(32) float histR[IR_TAPS * 2]{};
    int writeIdx = 0;
    int xfadeSamplesLeft = 0;

    // Subtle Stereo Late-Room Air Tail (active primarily in DynoCell)
    struct CombTail {
        static constexpr int MAX_D = 4096;
        float buf[MAX_D]{};
        int idx = 0;
        int len = 1800;
        float damp = 0.0f;
        float fb = 0.30f;
        float lp = 0.20f;

        void init(int delaySamples, float feedback, float lpAlpha) noexcept {
            len = std::clamp(delaySamples, 64, MAX_D - 1);
            fb = feedback; lp = lpAlpha;
            idx = 0; damp = 0.0f;
            std::memset(buf, 0, sizeof(buf));
        }

        // Update room tail feedback/LPF without wiping active delay buffers (zero click on live valve/mic switches!)
        void setParams(int delaySamples, float feedback, float lpAlpha) noexcept {
            len = std::clamp(delaySamples, 64, MAX_D - 1);
            if (idx >= len) idx = 0;
            fb = feedback; lp = lpAlpha;
        }

        inline float step(float x) noexcept {
            float out = buf[idx];
            damp += lp * (out - damp);
            buf[idx] = x + damp * fb;
            if (++idx >= len) idx = 0;
            return out;
        }
    };

    CombTail lateL[2], lateR[2];
    float lateMix = 0.04f;

    EngineId builtEngine = EngineId::PorscheGT3_992;
    MicPosition builtMic = MicPosition::RearExhaust;
    bool builtMuffled = false;
    bool initialized = false;

    void resetHistory() noexcept {
        std::memset(histL, 0, sizeof(histL));
        std::memset(histR, 0, sizeof(histR));
        writeIdx = 0;
        xfadeSamplesLeft = 0;
        for (int i = 0; i < 2; ++i) {
            lateL[i].init(lateL[i].len, lateL[i].fb, lateL[i].lp);
            lateR[i].init(lateR[i].len, lateR[i].fb, lateR[i].lp);
        }
    }

    void configureIfNeeded(EngineId eng, MicPosition mic, bool muffled) noexcept {
        if (initialized && eng == builtEngine && mic == builtMic && muffled == builtMuffled) return;
        bool smoothXfade = initialized && (eng == builtEngine) && ((muffled != builtMuffled) || (mic != builtMic));
        if (smoothXfade) {
            if (xfadeSamplesLeft > 0) {
                float wNew = 1.0f - static_cast<float>(xfadeSamplesLeft) / static_cast<float>(XFADE_LEN);
                for (int k = 0; k < IR_TAPS; ++k) {
                    prevIrL[k] = prevIrL[k] + wNew * (irL[k] - prevIrL[k]);
                    prevIrR[k] = prevIrR[k] + wNew * (irR[k] - prevIrR[k]);
                }
            } else {
                std::memcpy(prevIrL, irL, sizeof(irL));
                std::memcpy(prevIrR, irR, sizeof(irR));
            }
            xfadeSamplesLeft = XFADE_LEN;
        } else {
            xfadeSamplesLeft = 0;
        }
        builtEngine = eng;
        builtMic = mic;
        builtMuffled = muffled;
        initialized = true;
        synthesizePhysicalIR(eng, mic, muffled, !smoothXfade);
    }

    inline void processStereo48k(float inL, float inR, float& outL, float& outR) noexcept {
        if (--writeIdx < 0) writeIdx = IR_TAPS - 1;
        histL[writeIdx] = inL;
        histL[writeIdx + IR_TAPS] = inL;
        histR[writeIdx] = inR;
        histR[writeIdx + IR_TAPS] = inR;

        const float* hL = &histL[writeIdx];
        const float* hR = &histR[writeIdx];

        float convL = 0.0f, convR = 0.0f;
        convolvePair(hL, hR, irL, irR, convL, convR);

        if (xfadeSamplesLeft > 0) {
            float oldL = 0.0f, oldR = 0.0f;
            convolvePair(hL, hR, prevIrL, prevIrR, oldL, oldR);
            float wNew = 1.0f - static_cast<float>(xfadeSamplesLeft) / static_cast<float>(XFADE_LEN);
            convL = oldL + wNew * (convL - oldL);
            convR = oldR + wNew * (convR - oldR);
            --xfadeSamplesLeft;
        }

        float tailL = 0.5f * (lateL[0].step(convL) + lateL[1].step(convR));
        float tailR = 0.5f * (lateR[0].step(convR) + lateR[1].step(convL));
        outL = convL + lateMix * tailL;
        outR = convR + lateMix * tailR;
    }

private:
    static inline void convolvePair(
        const float* hL, const float* hR,
        const float* kL, const float* kR,
        float& convL, float& convR
    ) noexcept {
#if defined(__AVX2__) && defined(__FMA__)
        __m256 accL0 = _mm256_setzero_ps(), accL1 = _mm256_setzero_ps();
        __m256 accL2 = _mm256_setzero_ps(), accL3 = _mm256_setzero_ps();
        __m256 accR0 = _mm256_setzero_ps(), accR1 = _mm256_setzero_ps();
        __m256 accR2 = _mm256_setzero_ps(), accR3 = _mm256_setzero_ps();
        for (int k = 0; k < IR_TAPS; k += 32) {
            accL0 = _mm256_fmadd_ps(_mm256_loadu_ps(hL + k),      _mm256_load_ps(kL + k),      accL0);
            accL1 = _mm256_fmadd_ps(_mm256_loadu_ps(hL + k + 8),  _mm256_load_ps(kL + k + 8),  accL1);
            accL2 = _mm256_fmadd_ps(_mm256_loadu_ps(hL + k + 16), _mm256_load_ps(kL + k + 16), accL2);
            accL3 = _mm256_fmadd_ps(_mm256_loadu_ps(hL + k + 24), _mm256_load_ps(kL + k + 24), accL3);

            accR0 = _mm256_fmadd_ps(_mm256_loadu_ps(hR + k),      _mm256_load_ps(kR + k),      accR0);
            accR1 = _mm256_fmadd_ps(_mm256_loadu_ps(hR + k + 8),  _mm256_load_ps(kR + k + 8),  accR1);
            accR2 = _mm256_fmadd_ps(_mm256_loadu_ps(hR + k + 16), _mm256_load_ps(kR + k + 16), accR2);
            accR3 = _mm256_fmadd_ps(_mm256_loadu_ps(hR + k + 24), _mm256_load_ps(kR + k + 24), accR3);
        }
        accL0 = _mm256_add_ps(_mm256_add_ps(accL0, accL1), _mm256_add_ps(accL2, accL3));
        accR0 = _mm256_add_ps(_mm256_add_ps(accR0, accR1), _mm256_add_ps(accR2, accR3));

        auto hsum8 = [](__m256 v) noexcept -> float {
            __m128 lo = _mm256_castps256_ps128(v);
            __m128 hi = _mm256_extractf128_ps(v, 1);
            __m128 s = _mm_add_ps(lo, hi);
            s = _mm_hadd_ps(s, s);
            s = _mm_hadd_ps(s, s);
            return _mm_cvtss_f32(s);
        };
        convL = hsum8(accL0);
        convR = hsum8(accR0);
#else
        convL = 0.0f; convR = 0.0f;
        for (int k = 0; k < IR_TAPS; ++k) {
            convL += hL[k] * kL[k];
            convR += hR[k] * kR[k];
        }
#endif
    }

    static inline float detRand(uint32_t& st) noexcept {
        st ^= st << 13; st ^= st >> 17; st ^= st << 5;
        return static_cast<float>(static_cast<int32_t>(st)) * 4.656612875e-10f;
    }

    static inline float evalIrMagAtHz(const float* ir, float hz, float sr) noexcept {
        double re = 0.0, im = 0.0;
        double w = TWO_PI * static_cast<double>(hz) / static_cast<double>(sr);
        for (int k = 0; k < IR_TAPS; ++k) {
            double ang = w * k;
            re += ir[k] * std::cos(ang);
            im -= ir[k] * std::sin(ang);
        }
        return static_cast<float>(std::hypot(re, im));
    }

    void synthesizePhysicalIR(EngineId eng, MicPosition mic, bool muffled, bool resetLateBuffers = true) noexcept {
        constexpr float SR = 48000.0f;
        std::memset(irL, 0, sizeof(irL));
        std::memset(irR, 0, sizeof(irR));

        // 1. Clean Broadband Acoustic Radiation Ceiling & Properly Scaled Metallic Wall Sheen
        //    shellPeakGain is target frequency-domain lift (<= 0.16 => <= +1.3 dB!),
        //    divided by (0.5 * tau * SR) so the FIR sum NEVER creates +15 dB formant spikes!
        float irCutoffHz = 6800.0f;
        float shellPeakGain = 0.14f;
        float shellFreq1 = 920.0f, shellFreq2 = 2150.0f;

        switch (eng) {
            case EngineId::PorscheGT3_992:
                irCutoffHz = muffled ? 2400.0f : 7800.0f; // Crisp titanium motorsport shriek
                shellPeakGain = muffled ? 0.06f : 0.16f;
                shellFreq1 = 1050.0f; shellFreq2 = 2650.0f;
                break;
            case EngineId::ToyotaSupra_2JZ:
                irCutoffHz = muffled ? 1900.0f : 4800.0f; // Warm turbine-smoothed 3" stainless
                shellPeakGain = 0.10f;
                shellFreq1 = 680.0f; shellFreq2 = 1650.0f;
                break;
            case EngineId::SuzukiHayabusa_G3:
                irCutoffHz = muffled ? 2800.0f : 9200.0f; // Ultra-crisp short titanium hyperbike canister (3-8 kHz intact!)
                shellPeakGain = muffled ? 0.08f : 0.16f;
                shellFreq1 = 1280.0f; shellFreq2 = 3150.0f;
                break;
            case EngineId::MarutiSwift_K12N:
                irCutoffHz = muffled ? 2200.0f : 4600.0f; // Clean refined BS6 commuter stainless muffler
                shellPeakGain = 0.07f;
                shellFreq1 = 820.0f; shellFreq2 = 1920.0f;
                break;
            case EngineId::RoyalEnfield_650:
                irCutoffHz = muffled ? 3800.0f : 5400.0f; // Classic twin chrome pea-shooter megaphone bark
                shellPeakGain = 0.14f;
                shellFreq1 = 740.0f; shellFreq2 = 1880.0f;
                break;
            case EngineId::HeroSplendor_100:
                irCutoffHz = muffled ? 2050.0f : 3800.0f; // Authentic mild commuter single-pipe chrome silencer
                shellPeakGain = 0.08f;
                shellFreq1 = 960.0f; shellFreq2 = 2350.0f;
                break;
            case EngineId::DodgeHellcat_62V8:
                irCutoffHz = muffled ? 2000.0f : 6200.0f; // Deep thunderous 2.75" dual stainless HEMI V8 roar
                shellPeakGain = muffled ? 0.06f : 0.13f;
                shellFreq1 = 580.0f; shellFreq2 = 1480.0f;
                break;
        }

        float diffuseAmp = 0.018f;
        float diffuseTauMs = 16.0f;
        float reflScale = 0.34f;
        if (mic == MicPosition::DriverCockpit) {
            irCutoffHz *= 0.56f;
            diffuseAmp = 0.022f; diffuseTauMs = 14.0f; reflScale = 0.40f; lateMix = 0.04f;
        } else if (mic == MicPosition::EngineBayITB) {
            irCutoffHz *= 1.12f;
            diffuseAmp = 0.012f; diffuseTauMs = 10.0f; reflScale = 0.24f; lateMix = 0.02f;
        } else if (mic == MicPosition::DynoCell) {
            irCutoffHz *= 0.96f;
            diffuseAmp = 0.045f; diffuseTauMs = 26.0f; reflScale = 0.72f; lateMix = 0.15f;
        } else {
            // Rear Exhaust: crisp direct tailpipe wave + natural asphalt bounce
            diffuseAmp = 0.016f; diffuseTauMs = 15.0f; reflScale = 0.34f; lateMix = 0.04f;
        }

        // 2. Pure Flat-Response Direct Wave (ZERO irL[1]/irR[2] comb notch!)
        irL[0] = 1.0f;
        irR[0] = 1.0f;

        // 3. Properly Normalized Ultra-Short Exhaust Wall Sheen (<= +1.4 dB peak!)
        constexpr float tau1 = 0.0028f;
        constexpr float tau2 = 0.0018f;
        const float amp1 = shellPeakGain / (0.5f * tau1 * SR);         // ~0.0020 - 0.0024
        const float amp2 = (0.65f * shellPeakGain) / (0.5f * tau2 * SR);
        for (int k = 1; k < 420; ++k) {
            float t = k / SR;
            float e1 = std::exp(-t / tau1);
            float e2 = std::exp(-t / tau2);
            irL[k] += amp1 * e1 * std::sin(static_cast<float>(TWO_PI) * shellFreq1 * t)
                    + amp2 * e2 * std::sin(static_cast<float>(TWO_PI) * shellFreq2 * t);
            irR[k] += amp1 * e1 * std::sin(static_cast<float>(TWO_PI) * (shellFreq1 * 1.015f) * t + 0.35f)
                    + amp2 * e2 * std::sin(static_cast<float>(TWO_PI) * (shellFreq2 * 0.985f) * t + 0.70f);
        }

        // 4. Physical Early Acoustic Reflections (Asphalt Bounce + Rear Diffuser + Dyno Walls)
        struct Tap { float msL; float msR; float gain; };
        const Tap earlyTaps[8] = {
            {  2.6f,  2.9f,  0.14f }, // Asphalt road bounce (~0.9 m path diff)
            {  5.1f,  5.6f, -0.095f }, // Underbody / diffuser scatter
            {  8.4f,  7.9f,  0.072f },
            { 12.8f, 13.7f, -0.054f },
            { 18.2f, 17.1f,  0.040f },
            { 24.5f, 26.1f, -0.028f },
            { 31.0f, 29.4f,  0.020f },
            { 37.5f, 38.8f, -0.014f }
        };
        for (const auto& tp : earlyTaps) {
            int iL = std::clamp(static_cast<int>(tp.msL * 0.001f * SR), 1, IR_TAPS - 1);
            int iR = std::clamp(static_cast<int>(tp.msR * 0.001f * SR), 1, IR_TAPS - 1);
            irL[iL] += tp.gain * reflScale;
            irR[iR] += tp.gain * reflScale;
        }

        // 5. Subtle Phase-Randomized Diffuse Air Tail (dense spatial realism, zero resonant hum)
        uint32_t rngL = 0x51A7F311u ^ (static_cast<uint32_t>(eng) * 2654435761u);
        uint32_t rngR = 0x9E3779B9u ^ (static_cast<uint32_t>(mic) * 2246822519u);
        float dTauS = diffuseTauMs * 0.001f;
        for (int k = 110; k < IR_TAPS; ++k) {
            float t = k / SR;
            float env = std::exp(-t / dTauS) * std::min(1.0f, (k - 110) / 180.0f);
            if (k > IR_TAPS - 192) {
                float u = (IR_TAPS - k) / 192.0f;
                env *= 0.5f * (1.0f - std::cos(static_cast<float>(PI) * u));
            }
            irL[k] += diffuseAmp * env * detRand(rngL);
            irR[k] += diffuseAmp * env * detRand(rngR);
        }

        // 6. All-Pass Fractional ITD on Right Channel (0.45 samples = 9.4 us, EXACT 0.00 dB magnitude change!)
        {
            constexpr float d = 0.45f;
            constexpr float apA = (1.0f - d) / (1.0f + d);
            float xPrev = 0.0f, yPrev = 0.0f;
            for (int k = 0; k < IR_TAPS; ++k) {
                float x = irR[k];
                float y = apA * x + xPrev - apA * yPrev;
                xPrev = x; yPrev = y;
                irR[k] = y;
            }
        }

        // 7. Pre-LPF Passband Normalization (DC / Low-Mid Unity = 1.0 BEFORE Butterworth Roll-Off!)
        //    Guarantees closing the exhaust valve attenuates highs WITHOUT boosting bass by +12.5 dB!
        float midGainL = (evalIrMagAtHz(irL, 140.0f, SR) + evalIrMagAtHz(irL, 280.0f, SR) + evalIrMagAtHz(irL, 460.0f, SR)) / 3.0f;
        float midGainR = (evalIrMagAtHz(irR, 140.0f, SR) + evalIrMagAtHz(irR, 280.0f, SR) + evalIrMagAtHz(irR, 460.0f, SR)) / 3.0f;
        float normL = 1.0f / std::max(midGainL, 0.25f);
        float normR = 1.0f / std::max(midGainR, 0.25f);
        for (int k = 0; k < IR_TAPS; ++k) {
            irL[k] *= normL;
            irR[k] *= normR;
        }

        // 8. Smooth 2nd-Order Butterworth Natural Acoustic Rolloff (exact 0 dB passband!)
        ButterworthLP2 lpL, lpR;
        lpL.configure(irCutoffHz, SR);
        lpR.configure(irCutoffHz, SR);
        for (int k = 0; k < IR_TAPS; ++k) {
            irL[k] = lpL.step(irL[k]);
            irR[k] = lpR.step(irR[k]);
        }

        float fb = (mic == MicPosition::DynoCell) ? 0.42f : 0.22f;
        float lpAlpha = (mic == MicPosition::DriverCockpit) ? 0.14f : 0.24f;
        if (resetLateBuffers) {
            lateL[0].init(1697, fb, lpAlpha);
            lateL[1].init(2411, fb * 0.88f, lpAlpha * 0.85f);
            lateR[0].init(1783, fb, lpAlpha);
            lateR[1].init(2531, fb * 0.88f, lpAlpha * 0.85f);
        } else {
            lateL[0].setParams(1697, fb, lpAlpha);
            lateL[1].setParams(2411, fb * 0.88f, lpAlpha * 0.85f);
            lateR[0].setParams(1783, fb, lpAlpha);
            lateR[1].setParams(2531, fb * 0.88f, lpAlpha * 0.85f);
        }
    }
};

} // namespace gt3
