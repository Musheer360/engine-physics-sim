#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdint>
#include <vector>
#include <algorithm>
#include "../src/engine_physics.h"

using namespace gt3;

static void writeWav(const char* path, const std::vector<float>& L, const std::vector<float>& R, uint32_t sr = 48000) {
    FILE* fp = std::fopen(path, "wb");
    if (!fp) return;
    uint32_t n = static_cast<uint32_t>(L.size());
    uint32_t dataBytes = n * 2 * sizeof(int16_t);
    uint32_t riffSize = 36 + dataBytes;
    uint16_t fmt = 1, ch = 2, ba = 4, bps = 16;
    uint32_t byteRate = sr * ba, fmtLen = 16;
    std::fwrite("RIFF", 1, 4, fp); std::fwrite(&riffSize, 4, 1, fp);
    std::fwrite("WAVEfmt ", 1, 8, fp); std::fwrite(&fmtLen, 4, 1, fp);
    std::fwrite(&fmt, 2, 1, fp); std::fwrite(&ch, 2, 1, fp);
    std::fwrite(&sr, 4, 1, fp); std::fwrite(&byteRate, 4, 1, fp);
    std::fwrite(&ba, 2, 1, fp); std::fwrite(&bps, 2, 1, fp);
    std::fwrite("data", 1, 4, fp); std::fwrite(&dataBytes, 4, 1, fp);
    for (uint32_t i = 0; i < n; ++i) {
        int16_t sL = static_cast<int16_t>(std::clamp(L[i], -1.0f, 1.0f) * 32767.0f);
        int16_t sR = static_cast<int16_t>(std::clamp(R[i], -1.0f, 1.0f) * 32767.0f);
        std::fwrite(&sL, 2, 1, fp); std::fwrite(&sR, 2, 1, fp);
    }
    std::fclose(fp);
}

static void diagnoseCase(EngineId id, const char* tag, SimMode mode, double holdRpm, double thr) {
    GT3EngineSimulator sim(id);
    SimControls ctrl{};
    ctrl.engineId = id;
    ctrl.simMode = mode;
    ctrl.dynoHoldRpm = holdRpm;
    ctrl.throttle = thr;
    ctrl.ignitionOn = true;
    ctrl.exhMode = ExhaustValveMode::ForceOpen;
    ctrl.micPos = MicPosition::RearExhaust;
    ctrl.masterGain = 0.85f;

    if (mode == SimMode::DynoHold) {
        sim.omega = holdRpm * TWO_PI / 60.0;
    }

    // Warm up 2.5s for steady-state idle / dyno equilibrium
    for (int s = 0; s < 48000 * 5 / 2; ++s) {
        float l, r; sim.stepAudioFrame48k(ctrl, l, r);
    }

    // Record 2.0 seconds (96,000 samples) + log 50 ms envelope chunks + physics traces!
    constexpr int N = 96000;
    std::vector<float> L(N), R(N), rawExh(N), rawEnv(N), rawDf(N);
    double minRpm = 1e9, maxRpm = 0.0;
    float minLvl = 1e9f, maxLvl = 0.0f;
    float minMufP = 1e9f, maxMufP = -1e9f;
    float minColP = 1e9f, maxColP = -1e9f;
    float minPlenP = 1e9f, maxPlenP = -1e9f;

    // 20ms RMS bins (100 bins over 2s) to detect low-frequency "grunting in waves" (1-25 Hz AM)!
    constexpr int BIN_SZ = 960; // 20 ms
    std::vector<float> binRms;
    std::vector<float> binRpm;
    std::vector<float> binFlowRms;
    std::vector<float> binDfRms;
    std::vector<float> binLvl;

    double accAudio = 0, accFlow = 0, accDf = 0;
    for (int s = 0; s < N; ++s) {
        float l, r;
        sim.stepAudioFrame48k(ctrl, l, r);
        L[s] = l; R[s] = r;
        double rpm = sim.omega * 60.0 / TWO_PI;
        minRpm = std::min(minRpm, rpm); maxRpm = std::max(maxRpm, rpm);
        minLvl = std::min(minLvl, sim.leveler.gain); maxLvl = std::max(maxLvl, sim.leveler.gain);
        minMufP = std::min(minMufP, sim.pipes.mufflerP[0]); maxMufP = std::max(maxMufP, sim.pipes.mufflerP[0]);
        minColP = std::min(minColP, sim.pipes.collectorP[0]); maxColP = std::max(maxColP, sim.pipes.collectorP[0]);
        minPlenP = std::min(minPlenP, sim.pipes.plenumP[0]); maxPlenP = std::max(maxPlenP, sim.pipes.plenumP[0]);

        float fl = sim.pipes.exhTailpipes[0].exitFlowEnvelope * 0.95f;
        float df = sim.pipes.exhTailpipes[0].radiatedPressure * 0.024f;
        rawEnv[s] = fl;
        rawDf[s] = df;
        accAudio += l * l;
        accFlow += fl * fl;
        accDf += df * df;

        if ((s + 1) % BIN_SZ == 0) {
            binRms.push_back(static_cast<float>(std::sqrt(accAudio / BIN_SZ)));
            binFlowRms.push_back(static_cast<float>(std::sqrt(accFlow / BIN_SZ)));
            binDfRms.push_back(static_cast<float>(std::sqrt(accDf / BIN_SZ)));
            binRpm.push_back(static_cast<float>(rpm));
            binLvl.push_back(sim.leveler.gain);
            accAudio = accFlow = accDf = 0;
        }
    }

    char wavPath[128];
    std::snprintf(wavPath, sizeof(wavPath), "tests/captures/diag_%s.wav", tag);
    writeWav(wavPath, L, R);

    // Compute modulation depth (crest / variation of 20ms RMS envelope!)
    float rmsMin = 1e9f, rmsMax = 0.0f, rmsMean = 0.0f;
    for (float v : binRms) { rmsMin = std::min(rmsMin, v); rmsMax = std::max(rmsMax, v); rmsMean += v; }
    rmsMean /= binRms.size();

    // Count low-frequency amplitude-modulation peaks (0.5 - 20 Hz "wave grunting"!)
    float bestModHz = 0.0f, bestModRatio = 0.0f;
    for (int k = 1; k <= 40; ++k) { // 0.5 Hz .. 20 Hz on 100 bins @ 50 Hz
        double re = 0, im = 0;
        for (size_t i = 0; i < binRms.size(); ++i) {
            double v = binRms[i] - rmsMean;
            double ang = -TWO_PI * k * i / binRms.size();
            re += v * std::cos(ang); im += v * std::sin(ang);
        }
        float amp = static_cast<float>(2.0 * std::hypot(re, im) / binRms.size());
        float ratio = amp / std::max(rmsMean, 1e-6f);
        if (ratio > bestModRatio) { bestModRatio = ratio; bestModHz = k * 0.5f; }
    }

    // Check DC/sub-sonic energy (< 40 Hz), low (40-150 Hz), mid (150-1000 Hz), high (1000-6000 Hz), fizz (>6000 Hz)
    printf("\n=== DIAG [%s] ===\n", tag);
    printf("  RPM: %.1f..%.1f (span %.1f) | LevelerGain: %.3f..%.3f\n", minRpm, maxRpm, maxRpm - minRpm, minLvl, maxLvl);
    printf("  PlenumP: %.1f..%.1f kPa | CollP: %.1f..%.1f kPa | MufP: %.1f..%.1f kPa\n",
           minPlenP * 1e-3f, maxPlenP * 1e-3f, minColP * 1e-3f, maxColP * 1e-3f, minMufP * 1e-3f, maxMufP * 1e-3f);
    printf("  20ms RMS Env: min=%.3f mean=%.3f max=%.3f (max/min=%.2fx) | Top AM Wave: %.1f Hz (depth %.1f%%)\n",
           rmsMin, rmsMean, rmsMax, rmsMax / std::max(rmsMin, 1e-5f), bestModHz, bestModRatio * 100.0f);
    printf("  20ms Audio RMS timeline (first 25 bins = 0.5s): ");
    for (int i = 0; i < 25; ++i) printf("%.2f ", binRms[i]);
    printf("\n  20ms Flow  RMS timeline (first 25 bins = 0.5s): ");
    for (int i = 0; i < 25; ++i) printf("%.3f ", binFlowRms[i]);
    printf("\n  20ms dF/dt RMS timeline (first 25 bins = 0.5s): ");
    for (int i = 0; i < 25; ++i) printf("%.2f ", binDfRms[i]);
    printf("\n  20ms RPM       timeline (first 25 bins = 0.5s): ");
    for (int i = 0; i < 25; ++i) printf("%.0f ", binRpm[i]);
    printf("\n");
}

int main() {
    diagnoseCase(EngineId::PorscheGT3_992,    "gt3_idle",     SimMode::FreeRev,  0,    0.0);
    diagnoseCase(EngineId::PorscheGT3_992,    "gt3_4000",     SimMode::DynoHold, 4000, 1.0);
    diagnoseCase(EngineId::PorscheGT3_992,    "gt3_8000",     SimMode::DynoHold, 8000, 1.0);
    diagnoseCase(EngineId::SuzukiHayabusa_G3, "busa_idle",    SimMode::FreeRev,  0,    0.0);
    diagnoseCase(EngineId::SuzukiHayabusa_G3, "busa_5000",    SimMode::DynoHold, 5000, 1.0);
    diagnoseCase(EngineId::SuzukiHayabusa_G3, "busa_9700",    SimMode::DynoHold, 9700, 1.0);
    diagnoseCase(EngineId::ToyotaSupra_2JZ,   "supra_idle",   SimMode::FreeRev,  0,    0.0);
    diagnoseCase(EngineId::ToyotaSupra_2JZ,   "supra_5500",   SimMode::DynoHold, 5500, 1.0);
    diagnoseCase(EngineId::MarutiSwift_K12N,  "swift_idle",   SimMode::FreeRev,  0,    0.0);
    diagnoseCase(EngineId::MarutiSwift_K12N,  "swift_5500",   SimMode::DynoHold, 5500, 1.0);
    diagnoseCase(EngineId::RoyalEnfield_650,  "re650_idle",   SimMode::FreeRev,  0,    0.0);
    diagnoseCase(EngineId::RoyalEnfield_650,  "re650_5150",   SimMode::DynoHold, 5150, 1.0);
    return 0;
}
