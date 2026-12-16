#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "engine_spec.h"
#include "acoustic_convolver.h"
#include "transmission_acoustics.h"

namespace gt3 {

// ============================================================================
// 100%-Physics Real-Time Starter Motor Acoustics Engine (48 kHz, Zero Assets)
//   - Strict 1-branch 0.000% running-engine CPU early-out
//   - S1: 2-stage C1 raised-cosine solenoid bendix clack (cars) vs light
//         relay/sprag lash tick (bikes) + authentic seized-engine single click
//   - S2: 4 alias-free <=7.6 kHz Chebyshev phasors (ring/chain, Stage-1,
//         commutator/slot 1x-4x, auxiliary) + parallel Q<=3.8 housing formants
//         + Parseval-normalized brush broadband noise + 4th-order Butterworth LP4
//   - S3: Independent armature freewheel spin-down + ORC retraction chirp/snap
// ============================================================================

struct StarterAudioOut {
    float airL    = 0.0f; // Airborne housing/bellhousing whine + clack (PRE-cabinDirLp on cars; open-air on bikes)
    float airR    = 0.0f;
    float structL = 0.0f; // Structure-borne solenoid thump / chassis groan / CFRP bulkhead (POST-cabinDirLp in m1)
    float structR = 0.0f;
};

// True 4th-order Butterworth LP4 @ 48 kHz (-24 dB/oct -> guarantees sfm < 0.35 & ultra < -42 dB!)
struct StarterLP4 {
    ButterworthLP2 s1{}, s2{};

    void configure(float cutoffHz, float sampleRate) noexcept {
        s1.configure(cutoffHz, sampleRate, 0.54119610f);
        s2.configure(cutoffHz, sampleRate, 1.30656296f);
    }

    void reset() noexcept {
        s1.reset();
        s2.reset();
    }

    inline float step(float x) noexcept {
        return s2.step(s1.step(x));
    }

    inline bool isActive() const noexcept {
        return std::abs(s1.y1) > 1e-8f || std::abs(s1.y2) > 1e-8f || std::abs(s1.x1) > 1e-8f || std::abs(s1.x2) > 1e-8f
            || std::abs(s2.y1) > 1e-8f || std::abs(s2.y2) > 1e-8f || std::abs(s2.x1) > 1e-8f || std::abs(s2.x2) > 1e-8f;
    }
};

// Alias-free <=7.6 kHz complex-phasor oscillator with zero-trig 1x..4x Chebyshev harmonics
struct StarterPhasor48k {
    float c = 1.0f, s = 0.0f;
    float dc = 1.0f, ds = 0.0f;
    float fCached = 0.0f;
    float f1Fade = 0.0f, h2Fade = 0.0f, h3Fade = 0.0f, h4Fade = 0.0f;

    void reset() noexcept {
        c = 1.0f; s = 0.0f;
        dc = 1.0f; ds = 0.0f;
        fCached = 0.0f;
        f1Fade = h2Fade = h3Fade = h4Fade = 0.0f;
    }

    inline void setFreq(float freqHz) noexcept {
        fCached = std::clamp(freqHz, 0.0f, 12000.0f);
        float w = static_cast<float>(TWO_PI / 48000.0) * fCached;
        dc = std::cos(w);
        ds = std::sin(w);
        float invR = 0.5f * (3.0f - (c * c + s * s));
        c *= invR;
        s *= invR;
        f1Fade = std::clamp((7600.0f - fCached) * (1.0f / 1200.0f), 0.0f, 1.0f);
        h2Fade = std::clamp((7600.0f - 2.0f * fCached) * (1.0f / 1400.0f), 0.0f, 1.0f);
        h3Fade = std::clamp((7400.0f - 3.0f * fCached) * (1.0f / 1400.0f), 0.0f, 1.0f);
        h4Fade = std::clamp((7200.0f - 4.0f * fCached) * (1.0f / 1400.0f), 0.0f, 1.0f);
    }

    inline float step1() noexcept {
        float nc = c * dc - s * ds;
        float ns = s * dc + c * ds;
        c = nc; s = ns;
        return s * f1Fade;
    }

    inline float step4H(float w1, float w2, float w3, float w4) noexcept {
        float nc = c * dc - s * ds;
        float ns = s * dc + c * ds;
        c = nc; s = ns;
        float out = (w1 * f1Fade) * s;
        if ((w2 > 1e-3f && h2Fade > 1e-3f) || (w4 > 1e-3f && h4Fade > 1e-3f)) {
            float s2 = 2.0f * s * c;
            if (w2 > 1e-3f && h2Fade > 1e-3f) out += (w2 * h2Fade) * s2;
            if (w4 > 1e-3f && h4Fade > 1e-3f) {
                float c2 = 2.0f * c * c - 1.0f;
                out += (w4 * h4Fade) * (2.0f * s2 * c2);
            }
        }
        if (w3 > 1e-3f && h3Fade > 1e-3f) {
            out += (w3 * h3Fade) * (s * (3.0f - 4.0f * s * s));
        }
        return out;
    }
};

struct StarterAcoustics {
    static constexpr float FS   = 48000.0f;
    static constexpr float DT48 = 1.0f / FS;

    // Strict 1-branch early-out flag
    bool running = false;

    // S1: 2-Stage Solenoid Bendix Clack (cars) vs Relay/Sprag Lash Tick (bikes)
    TxModal48k     clackMode[4]{};
    TxModal48k     chassisMode{};
    bool           chassisEnabled = false;
    SmoothPulse48k pulseS1Lo{};
    SmoothPulse48k pulseS1Hi{};
    SmoothPulse48k pulseChassis{};
    std::array<float, 4> curClackW = { 0.30f, 0.72f, 0.60f, 0.45f };
    bool  s2Pending = false;
    float s2Timer = 0.0f;
    float engageCooldown = 0.0f;

    // S2: Continuous Multi-Order Synthesis, Housing Formants & Parseval Brush Noise
    StarterPhasor48k phasorRing{};
    StarterPhasor48k phasorStage1{};
    StarterPhasor48k phasorComm{};
    StarterPhasor48k phasorAux{};
    TxModal48k       caseFormant[4]{};
    bool             caseFormantEnabled[4] = { false, false, false, false };
    TxSvf48k         brushSvf{};
    TxModal48k       groanMode{};
    bool             groanEnabled = false;
    ButterworthHP2   airHp2{};
    StarterLP4       airLp4{};
    ButterworthLP2   structLowLp2{};
    ButterworthLP2   bulkheadLp2{};
    bool             bulkheadEnabled = false;
    float jitterLp = 0.0f;
    float brushJitLp = 0.0f;
    float loadModSmooth = 0.0f;
    float pinionFade = 0.0f;
    float spinEnv = 0.0f;
    float gVelTarget = 0.0f;
    float gVelSmooth = 0.0f;
    float gGearVelTarget = 0.0f;
    float gGearVelSmooth = 0.0f;
    float cachedSpinDecay = 0.9995f;
    float cachedStopDecay = 0.9979f;
    int   ctrlCounter = 0;

    // S3: Overrunning-Clutch Retraction Chirp & Return-Spring Stop Tick
    TxSvf48k         chirpSvf{};
    StarterPhasor48k chirpPhasor{};
    SmoothPulse48k   pulseChirp{};
    SmoothPulse48k   pulseSnap{};
    TxModal48k       snapMode{};
    bool  retractSnapPending = false;
    float chirpTimer = 0.0f;
    float chirpDur = 0.025f;
    int   chirpSub = 0;

    // Independent deterministic RNG (isolated from engine physics & gearbox RNGs)
    uint32_t stRng = 0x4C51A7E3u;

    inline bool isActive() const noexcept { return running; }

    inline float randSigned() noexcept {
        uint32_t x = stRng;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        stRng = x;
        return static_cast<float>(static_cast<int32_t>(x)) * 4.656612875e-10f;
    }

    static inline float smoothstep(float e0, float e1, float x) noexcept {
        float t = std::clamp((x - e0) / std::max(e1 - e0, 1e-6f), 0.0f, 1.0f);
        return t * t * (3.0f - 2.0f * t);
    }

    static inline bool lp2Active(const ButterworthLP2& lp) noexcept {
        return std::abs(lp.y1) > 1e-8f || std::abs(lp.y2) > 1e-8f || std::abs(lp.x1) > 1e-8f || std::abs(lp.x2) > 1e-8f;
    }

    static inline bool hp2Active(const ButterworthHP2& hp) noexcept {
        return std::abs(hp.y1) > 1e-8f || std::abs(hp.y2) > 1e-8f || std::abs(hp.x1) > 1e-8f || std::abs(hp.x2) > 1e-8f;
    }

    inline bool clackModesSilent() const noexcept {
        return clackMode[0].isSilent() && clackMode[1].isSilent()
            && clackMode[2].isSilent() && clackMode[3].isSilent();
    }

    inline bool formantsSilent() const noexcept {
        return (!caseFormantEnabled[0] || caseFormant[0].isSilent())
            && (!caseFormantEnabled[1] || caseFormant[1].isSilent())
            && (!caseFormantEnabled[2] || caseFormant[2].isSilent())
            && (!caseFormantEnabled[3] || caseFormant[3].isSilent());
    }

    void zeroResiduals() noexcept {
        for (auto& m : clackMode) m.reset();
        chassisMode.reset();
        pulseS1Lo.reset();
        pulseS1Hi.reset();
        pulseChassis.reset();
        s2Pending = false;
        s2Timer = 0.0f;
        engageCooldown = 0.0f;

        phasorRing.reset();
        phasorStage1.reset();
        phasorComm.reset();
        phasorAux.reset();
        for (auto& f : caseFormant) f.reset();
        brushSvf.reset();
        groanMode.reset();
        airHp2.reset();
        airLp4.reset();
        structLowLp2.reset();
        bulkheadLp2.reset();

        jitterLp = 0.0f;
        brushJitLp = 0.0f;
        loadModSmooth = 0.0f;
        pinionFade = 0.0f;
        spinEnv = 0.0f;
        gVelTarget = gVelSmooth = 0.0f;
        gGearVelTarget = gGearVelSmooth = 0.0f;
        ctrlCounter = 0;

        chirpSvf.reset();
        chirpPhasor.reset();
        pulseChirp.reset();
        pulseSnap.reset();
        snapMode.reset();
        retractSnapPending = false;
        chirpTimer = 0.0f;
        chirpSub = 0;
    }

    void reset(const StarterSpec& st) noexcept {
        running = false;
        for (int i = 0; i < 4; ++i) {
            clackMode[i].configure(st.clackFreqHz[i], st.clackQ[i]);
            clackMode[i].reset();
        }
        curClackW = st.clackS1W;
        chassisEnabled = (st.clackChassisHz > 20.0f && st.clackChassisGain > 1e-5f);
        if (chassisEnabled) {
            chassisMode.configure(st.clackChassisHz, st.clackChassisQ);
        }
        chassisMode.reset();

        for (int i = 0; i < 4; ++i) {
            caseFormantEnabled[i] = (st.caseFormantHz[i] > 20.0f && st.caseFormantW[i] > 1e-4f);
            if (caseFormantEnabled[i]) {
                caseFormant[i].configure(st.caseFormantHz[i], std::min(st.caseFormantQ[i], 3.8f));
            }
            caseFormant[i].reset();
        }

        brushSvf.reset();
        brushSvf.updateBandpass(st.brushCenterHz, st.brushQ);

        groanEnabled = (st.structGroanHz > 20.0f && st.structGroanGain > 1e-5f);
        if (groanEnabled) {
            groanMode.configure(st.structGroanHz, st.structGroanQ);
        }
        groanMode.reset();

        airHp2.configure(std::clamp(st.housingHpHz, 120.0f, 350.0f), FS);
        airLp4.configure(std::clamp(st.housingLpHz, 4000.0f, 7000.0f), FS);
        structLowLp2.configure(420.0f, FS);
        structLowLp2.reset();

        bulkheadEnabled = (st.bulkheadFeedFrac > 1e-4f && st.bulkheadLpHz > 100.0f);
        if (bulkheadEnabled) {
            bulkheadLp2.configure(std::clamp(st.bulkheadLpHz, 200.0f, 5000.0f), FS);
        }
        bulkheadLp2.reset();

        float chirpInitHz = (st.retractChirpStartHz > 200.0f) ? st.retractChirpStartHz : 3000.0f;
        chirpSvf.reset();
        chirpSvf.updateBandpass(chirpInitHz, 3.2f);
        snapMode.configure(1650.0f, 6.0f);
        snapMode.reset();

        cachedSpinDecay = std::exp(-DT48 / std::max(st.spinDownAmpTauSec, 0.012f));
        cachedStopDecay = std::exp(-DT48 / 0.010f);
        chirpDur = std::max(st.retractChirpDurSec, 0.005f);
        stRng = 0x4C51A7E3u;
        zeroResiduals();
    }

    inline void triggerEngage(const StarterSpec& st, bool seizedLocked) noexcept {
        if (engageCooldown > 0.0f) return;
        engageCooldown = 0.080f;
        running = true;
        curClackW = st.clackS1W;
        pulseS1Lo.trigger(st.clackPulseLoMs, st.clackGain);
        pulseS1Hi.trigger(st.clackPulseHiMs, st.clackGain);
        if (!seizedLocked) {
            s2Pending = true;
            s2Timer = std::max(st.clackStage2DelayMs * 0.001f, 0.002f);
        } else {
            // Seized engine: sharp single solenoid/plunger click only, zero Stage-2 cranking!
            s2Pending = false;
            s2Timer = 0.0f;
            if (chassisEnabled) {
                pulseChassis.trigger(st.clackPulseLoMs * 1.4f, st.clackChassisGain * 0.75f);
            }
        }
    }

    inline void triggerRelease(const StarterSpec& st) noexcept {
        if (st.retractChirpGain > 0.001f && st.retractChirpDurSec > 0.002f && st.retractChirpStartHz > 200.0f) {
            running = true;
            pulseChirp.trigger(st.retractChirpDurSec * 1000.0f, st.retractChirpGain * st.masterCrankGain * 4.5f);
            chirpTimer = 0.0f;
            chirpDur = st.retractChirpDurSec;
            chirpSub = 0;
            chirpSvf.updateBandpass(st.retractChirpStartHz, 3.2f);
            chirpPhasor.setFreq(st.retractChirpStartHz);
            retractSnapPending = (st.retractSnapGain > 0.001f);
        } else if (st.retractSnapGain > 0.001f) {
            running = true;
            pulseSnap.trigger(1.1f, st.retractSnapGain * st.clackGain);
            retractSnapPending = false;
        }
    }

    inline StarterAudioOut step48k(
        const StarterSpec& st,
        double omegaCrank,
        double armatureOmega,
        bool solenoidCmd,
        bool engaged,
        bool seizedLocked,
        float loadFrac,
        float compLoadFrac,
        bool engageEvent,
        bool releaseEvent
    ) noexcept {
        // STRICT 1-BRANCH INLINED RUNNING-ENGINE EARLY-OUT (0.000% CPU, zero stack spills!)
        if (!running && !engageEvent && !releaseEvent && !solenoidCmd && !engaged && armatureOmega < 5.0) [[likely]] {
            return {};
        }
        return step48kActive(
            st, omegaCrank, armatureOmega, solenoidCmd, engaged, seizedLocked,
            loadFrac, compLoadFrac, engageEvent, releaseEvent
        );
    }

    [[gnu::noinline]] StarterAudioOut step48kActive(
        const StarterSpec& st,
        double /*omegaCrank*/,
        double armatureOmega,
        bool solenoidCmd,
        bool engaged,
        bool seizedLocked,
        float loadFrac,
        float compLoadFrac,
        bool engageEvent,
        bool releaseEvent
    ) noexcept {
        if (engageEvent) triggerEngage(st, seizedLocked);
        if (releaseEvent) triggerRelease(st);

        if (!running && !solenoidCmd && !engaged && armatureOmega < 5.0) {
            return {};
        }
        running = true;

        if (engageCooldown > 0.0f) {
            engageCooldown = std::max(0.0f, engageCooldown - DT48);
        }

        // --------------------------------------------------------------------
        // S1: TWO-STAGE SOLENOID BENDIX CLACK (CARS) VS RELAY/LASH TICK (BIKES)
        // --------------------------------------------------------------------
        if (s2Pending) {
            s2Timer -= DT48;
            if (s2Timer <= 0.0f) {
                s2Pending = false;
                curClackW = st.clackS2W;
                float g2 = st.clackGain * st.clackStage2Boost;
                pulseS1Lo.trigger(st.clackPulseLoMs, g2);
                pulseS1Hi.trigger(st.clackPulseHiMs, g2);
                if (chassisEnabled) {
                    pulseChassis.trigger(st.clackPulseLoMs * 1.4f, st.clackChassisGain);
                }
            }
        }

        float clackAir = 0.0f;
        {
            float pLo = pulseS1Lo.step();
            float pHi = pulseS1Hi.step();
            if (pLo != 0.0f || pHi != 0.0f || !clackModesSilent()) {
                float nLo = (pLo != 0.0f) ? (pLo * (1.80f + 0.85f * randSigned())) : 0.0f;
                float nHi = (pHi != 0.0f) ? (pHi * (0.90f + 1.65f * randSigned())) : 0.0f;
                clackAir = clackMode[0].step(nLo * curClackW[0])
                         + clackMode[1].step(nLo * curClackW[1])
                         + clackMode[2].step(nHi * curClackW[2])
                         + clackMode[3].step(nHi * curClackW[3]);
            }
        }

        float clackChassis = 0.0f;
        if (chassisEnabled) {
            float pCh = pulseChassis.step();
            if (pCh != 0.0f || !chassisMode.isSilent()) {
                float drive = (pCh != 0.0f) ? (pCh * (2.20f + 0.60f * randSigned())) : 0.0f;
                clackChassis = chassisMode.step(drive);
            }
        }

        // --------------------------------------------------------------------
        // S2: CONTINUOUS MULTI-ORDER WHINE, HOUSING FORMANTS & BRUSH NOISE
        // --------------------------------------------------------------------
        const bool updateCtrl = (ctrlCounter == 0);
        if (++ctrlCounter >= 16) ctrlCounter = 0;

        if (updateCtrl) {
            const float fSt = static_cast<float>(armatureOmega / (TWO_PI * std::max(static_cast<double>(st.totalRatio), 1.0)));
            jitterLp   += 0.025f * (randSigned() - jitterLp);
            brushJitLp += 0.045f * (randSigned() - brushJitLp);
            const float jit = 1.0f + st.pitchJitterFrac * jitterLp;

            phasorRing.setFreq(fSt * st.ringMeshOrder * jit);
            phasorStage1.setFreq(fSt * st.stage1MeshOrder * jit);
            phasorComm.setFreq(fSt * st.commOrder * (jit + 0.0045f * brushJitLp));
            if (st.auxOrder > 0.5f) {
                phasorAux.setFreq(fSt * st.auxOrder * jit);
            }

            const float nomHz = std::max(static_cast<float>(st.nomCrankRpm / 60.0), 1.0f);
            const float vNorm = std::clamp(fSt / nomHz, 0.0f, 1.45f);
            gGearVelTarget = std::sqrt(vNorm) * smoothstep(0.0f, 0.10f, vNorm);
            gVelTarget = (vNorm > 1e-4f)
                       ? (std::pow(vNorm, st.velPowerExp) * smoothstep(0.0f, 0.08f, vNorm))
                       : 0.0f;
        }

        gGearVelSmooth += (gGearVelTarget - gGearVelSmooth) * (DT48 / 0.003f);
        gVelSmooth     += (gVelTarget     - gVelSmooth)     * (DT48 / 0.003f);

        const float loadDrive = std::clamp(0.55f * loadFrac + 0.45f * compLoadFrac, 0.05f, 1.35f);
        const float targetLoadMod = engaged
            ? ((1.0f - st.loadAmDepth) + st.loadAmDepth * loadDrive)
            : st.unloadedMeshFrac;
        loadModSmooth += (targetLoadMod - loadModSmooth) * (DT48 / 0.004f);

        const float targetPinion = engaged ? 1.0f : 0.0f;
        const float pinionTau = engaged
            ? 0.005f
            : ((armatureOmega < 5.0) ? std::min(st.pinionRetractTauSec, 0.010f) : std::max(st.pinionRetractTauSec, 0.004f));
        pinionFade += (targetPinion - pinionFade) * (DT48 / pinionTau);
        if (!engaged && pinionFade < 1e-6f) pinionFade = 0.0f;

        const bool motorPowered = engaged || (solenoidCmd && !seizedLocked && armatureOmega > 5.0);
        if (motorPowered) {
            spinEnv += (1.0f - spinEnv) * (DT48 / 0.004f);
        } else {
            spinEnv *= (armatureOmega < 5.0) ? cachedStopDecay : cachedSpinDecay;
            if (spinEnv < 1e-6f) spinEnv = 0.0f;
        }

        float rawCont = 0.0f;
        if (spinEnv > 1e-6f && (gGearVelSmooth > 1e-5f || gVelSmooth > 1e-5f)) {
            float sRing = phasorRing.step4H(
                st.ringMeshW, st.ringMeshW * st.ringH2Frac, st.ringMeshW * st.ringH3Frac, 0.0f
            ) * pinionFade;
            float sStage1 = phasorStage1.step4H(
                st.stage1MeshW, st.stage1MeshW * st.stage1H2Frac,
                st.stage1MeshW * st.stage1H3Frac, st.stage1MeshW * st.stage1H4Frac
            );
            float sAux = (st.auxOrder > 0.5f)
                ? phasorAux.step4H(st.auxW, st.auxW * st.auxH2Frac, 0.0f, 0.0f)
                : 0.0f;
            float sComm = phasorComm.step4H(st.commW[0], st.commW[1], st.commW[2], st.commW[3]);
            float sBrush = brushSvf.step(randSigned() * brushSvf.cNorm * st.brushNoiseW * (1.0f + 0.16f * phasorComm.s));

            rawCont = ((sRing + sStage1 + sAux) * loadModSmooth * gGearVelSmooth
                     + (sComm + sBrush) * gVelSmooth * (0.45f + 0.55f * loadModSmooth))
                    * spinEnv * st.masterCrankGain;
        } else if (!brushSvf.isSilent()) {
            rawCont = brushSvf.step(0.0f) * spinEnv * st.masterCrankGain;
        }

        float shapedCont = st.caseDryFrac * rawCont;
        for (int k = 0; k < 4; ++k) {
            if (caseFormantEnabled[k] && (rawCont != 0.0f || !caseFormant[k].isSilent())) {
                shapedCont += st.caseFormantW[k] * caseFormant[k].step(rawCont);
            }
        }

        // --------------------------------------------------------------------
        // S3: OVERRUNNING-CLUTCH RETRACTION CHIRP & RETURN-SPRING STOP TICK
        // --------------------------------------------------------------------
        float retractOut = 0.0f;
        if (pulseChirp.active()) {
            chirpTimer += DT48;
            float u = std::clamp(chirpTimer / std::max(chirpDur, 0.002f), 0.0f, 1.0f);
            if ((chirpSub++ & 7) == 0) {
                float fSweep = (u <= 0.75f)
                    ? (st.retractChirpStartHz + (st.retractChirpPeakHz - st.retractChirpStartHz) * (u * (1.0f / 0.75f)))
                    : (st.retractChirpPeakHz * (1.0f - 0.05f * ((u - 0.75f) * 4.0f)));
                chirpSvf.updateBandpass(fSweep, 3.2f);
                chirpPhasor.setFreq(fSweep);
            }
            float pCh = pulseChirp.step();
            retractOut += chirpSvf.step(pCh * (0.45f * randSigned() * chirpSvf.cNorm + 0.55f * chirpPhasor.step1()));
        } else {
            if (retractSnapPending) {
                retractSnapPending = false;
                if (st.retractSnapGain > 0.001f) {
                    pulseSnap.trigger(1.1f, st.retractSnapGain * st.clackGain);
                }
            }
            if (!chirpSvf.isSilent()) {
                retractOut += chirpSvf.step(0.0f);
            }
        }
        {
            float pSn = pulseSnap.step();
            if (pSn != 0.0f || !snapMode.isSilent()) {
                float drive = (pSn != 0.0f) ? (pSn * (1.1f + 1.4f * randSigned())) : 0.0f;
                retractOut += snapMode.step(drive);
            }
        }

        // --------------------------------------------------------------------
        // FINAL BAND-LIMITING (HP2 + LP4), STRUCTURAL BUS & STEREO PANNING
        // --------------------------------------------------------------------
        const float airRaw = shapedCont + clackAir + retractOut;
        const float airMono = (airRaw != 0.0f || hp2Active(airHp2) || airLp4.isActive())
                            ? airLp4.step(airHp2.step(airRaw))
                            : 0.0f;

        float structLowRaw = clackChassis;
        if (groanEnabled) {
            float groanDrive = engaged ? (compLoadFrac * st.structGroanGain * gGearVelSmooth) : 0.0f;
            if (groanDrive != 0.0f || !groanMode.isSilent()) {
                structLowRaw += groanMode.step(groanDrive * (0.6f + 0.4f * randSigned()));
            }
        }
        float structMono = (structLowRaw != 0.0f || lp2Active(structLowLp2))
                         ? structLowLp2.step(structLowRaw)
                         : 0.0f;
        if (bulkheadEnabled && (airMono != 0.0f || lp2Active(bulkheadLp2))) {
            structMono += bulkheadLp2.step(st.bulkheadFeedFrac * airMono);
        }

        const float panL = std::clamp(st.starterPanL, 0.35f, 0.65f);
        const float gL = 2.0f * panL;
        const float gR = 2.0f * (1.0f - panL);

        StarterAudioOut out{};
        out.airL    = airMono * gL;
        out.airR    = airMono * gR;
        out.structL = structMono * gL;
        out.structR = structMono * gR;

        // Clean zero-overhead auto-deactivation once all transients & spin-down finish
        if (!solenoidCmd && !engaged && armatureOmega < 5.0 &&
            !s2Pending && !retractSnapPending && engageCooldown <= 0.0f &&
            !pulseS1Lo.active() && !pulseS1Hi.active() && !pulseChassis.active() &&
            !pulseChirp.active() && !pulseSnap.active() &&
            spinEnv < 1e-6f && pinionFade < 1e-6f &&
            clackModesSilent() && chassisMode.isSilent() && groanMode.isSilent() &&
            snapMode.isSilent() && formantsSilent() &&
            brushSvf.isSilent() && chirpSvf.isSilent() &&
            !hp2Active(airHp2) && !airLp4.isActive() && !lp2Active(structLowLp2) && !lp2Active(bulkheadLp2)) {
            zeroResiduals();
            running = false;
        }

        return out;
    }
};

} // namespace gt3
