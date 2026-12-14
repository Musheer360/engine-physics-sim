#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <vector>
#include "../src/engine_physics.h"

using namespace gt3;

static void fftRadix2(std::vector<std::complex<double>>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        double ang = -TWO_PI / static_cast<double>(len);
        std::complex<double> wlen(std::cos(ang), std::sin(ang));
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w(1.0, 0.0);
            for (size_t j = 0; j < len / 2; ++j) {
                auto u = a[i + j];
                auto v = a[i + j + len / 2] * w;
                a[i + j] = u + v;
                a[i + j + len / 2] = u - v;
                w *= wlen;
            }
        }
    }
}

static void validateOneEngine(EngineId id, bool highBoost = false) {
    GT3EngineSimulator sim(id);
    const auto& cfg = sim.cfg;
    printf("===========================================================================\n");
    printf("  ENGINE: %s %s\n", cfg.fullName, highBoost ? "[STAGE-2 HIGH BOOST]" : "[STOCK FACTORY SPEC]");
    printf("  Disp: %.1f cc | Bore x Stroke: %.1f x %.1f mm | CR: %.1f:1 | Firing: %s\n",
           cfg.displacementTotal * 1e6, cfg.bore * 1000.0, cfg.stroke * 1000.0,
           cfg.compressionRatio, cfg.firingOrderStr);
    printf("===========================================================================\n");

    SimControls ctrl{};
    ctrl.engineId = id;
    ctrl.simMode = SimMode::FreeRev;
    ctrl.throttle = 0.0;
    ctrl.ignitionOn = true;
    ctrl.highBoostMode = highBoost;
    ctrl.exhMode = ExhaustValveMode::AutoDME;

    // 1. Idle test (2.5 sec)
    auto t0 = std::chrono::steady_clock::now();
    bool nanFound = false;
    double idleRms = 0.0;
    for (int s = 0; s < 48000 * 2 + 24000; ++s) {
        float l, r;
        sim.stepAudioFrame48k(ctrl, l, r);
        if (!std::isfinite(l) || !std::isfinite(r) || !std::isfinite(sim.omega)) nanFound = true;
        if (s >= 48000 * 2) idleRms += 0.5 * (l * l + r * r);
    }
    double idleElapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    idleRms = std::sqrt(idleRms / 24000.0);
    printf("  [IDLE] RPM: %6.1f (Target: %.0f) | Vac: %5.1f kPa | AudioRMS: %.3f | CPU: %.1f%% of 1 core | NaN: %s\n",
           sim.omega * 60.0 / TWO_PI, cfg.idleRpm,
           sim.pipes.intakeRunners[0].p[1] * 1e-3, idleRms,
           100.0 * idleElapsed / 2.5, nanFound ? "FAIL" : "NONE");

    // 2. WOT Steady-State Dyno Curve vs Factory Spec
    ctrl.simMode = SimMode::DynoHold;
    ctrl.throttle = 1.0;
    ctrl.exhMode = ExhaustValveMode::ForceOpen;

    printf("  [DYNO] %-6s | %-15s (%-6s) | %-7s (%-6s) | %-6s | %-6s | %-6s | %-5s\n",
           "RPM", "Sim Nm", "Ref Nm", "Sim PS", "Ref PS", "VE%", "Boost", "Pmax", "ExhC");
    printf("         -------+--------------------------+-----------------+--------+--------+--------+------\n");

    std::vector<float> fftSamples;
    fftSamples.reserve(8192);
    double fftTestRpm = cfg.factoryDynoRef[cfg.factoryDynoRef.size() - 2].rpm;
    double errSqSum = 0.0;
    int errCnt = 0;

    for (const auto& ref : cfg.factoryDynoRef) {
        if (ref.rpm < 2000.0) continue;
        ctrl.dynoHoldRpm = ref.rpm;
        sim.omega = ref.rpm * TWO_PI / 60.0;
        sim.dynoPidInt = ref.torqueNm;
        if (cfg.hasTurbo) sim.turboRpm = std::clamp(22000.0 + (ref.rpm - 1500.0) * 28.0, 22000.0, 128000.0);

        double sumT = 0.0, sumW = 0.0;
        int cnt = 0;
        for (int s = 0; s < 36000; ++s) {
            float l, r;
            sim.stepAudioFrame48k(ctrl, l, r);
            if (s >= 24000) {
                sumT += sim.brakeTorqueSmooth;
                sumW += sim.powerSmoothW;
                cnt++;
                if (std::abs(ref.rpm - fftTestRpm) < 1.0 && fftSamples.size() < 8192) {
                    fftSamples.push_back(l);
                }
            }
        }
        double simNm = sumT / cnt;
        double simPS = (sumW / cnt) / 735.49875;
        double pctErr = 100.0 * (simNm - ref.torqueNm) / std::max(ref.torqueNm, 1.0);
        errSqSum += pctErr * pctErr;
        errCnt++;
        printf("         %6.0f | %7.1f  (%6.1f) %+5.1f%% | %6.1f  (%6.1f) | %5.1f%% | %+5.2fb | %5.1fb | %4.0fC\n",
               ref.rpm, simNm, ref.torqueNm, pctErr, simPS, ref.powerPS,
               sim.veSmooth, sim.turboBoostPa * 1e-5, sim.peakPSmoothBar, sim.avgExhTempK - 273.15);
    }
    printf("  [CURVE MATCH] Full-Range Torque/Power RMS Error vs Factory Curve: %.1f%%\n",
           std::sqrt(errSqSum / std::max(errCnt, 1)));

    // 2b. Neutral Redline-Drop Survival & Settling Check
    if (!highBoost) {
        sim.reset(true);
        SimControls dctrl{}; dctrl.engineId = id; dctrl.simMode = SimMode::FreeRev;
        dctrl.ignitionOn = true; dctrl.exhMode = ExhaustValveMode::ForceOpen; dctrl.throttle = 1.0;
        for (int s = 0; s < 48000 * 3 / 2; ++s) { float l, r; sim.stepAudioFrame48k(dctrl, l, r); }
        double pkDrop = sim.omega * 60.0 / TWO_PI;
        dctrl.throttle = 0.0;
        double mnDrop = 1e9;
        for (int s = 0; s < 48000 * 4; ++s) {
            float l, r; sim.stepAudioFrame48k(dctrl, l, r);
            mnDrop = std::min(mnDrop, sim.omega * 60.0 / TWO_PI);
        }
        printf("  [REDLINE DROP] Peak %.0f -> Min %.0f -> Settled %.0f RPM (Target %.0f) | %s\n",
               pkDrop, mnDrop, sim.omega * 60.0 / TWO_PI, cfg.idleRpm,
               (sim.omega * 60.0 / TWO_PI > cfg.idleRpm * 0.78 && sim.omega * 60.0 / TWO_PI < cfg.idleRpm * 1.25) ? "PASS" : "CHECK");

        // 2c. Real-World 1:1 On-Road Clutch Launch + Manual Gear-Shift 0-100 km/h Benchmark!
        sim.reset(true);
        SimControls rctrl{}; rctrl.engineId = id; rctrl.simMode = SimMode::RoadManual;
        rctrl.ignitionOn = true; rctrl.exhMode = ExhaustValveMode::ForceOpen;
        rctrl.gear = 1; rctrl.clutch = 1.0; rctrl.throttle = 0.75;
        // Build launch RPM (~55% of redline) while holding clutch!
        double launchRpm = cfg.redlineRpm * 0.50;
        for (int s = 0; s < 24000; ++s) {
            float l, r; sim.stepAudioFrame48k(rctrl, l, r);
            if (sim.omega * 60.0 / TWO_PI >= launchRpm) break;
        }
        rctrl.throttle = 1.0;
        double t0to100 = -1.0;
        double maxSpeedKmh = 0.0;
        double shiftPause = 0.0;
        int nextGear = 1;
        for (int s = 0; s < 48000 * 16; ++s) { // up to 16 sec road pull
            double tSec = s / 48000.0;
            // Smooth 0.45s clutch launch slip
            if (shiftPause > 0.0) {
                rctrl.clutch = 1.0;
                rctrl.throttle = 0.0;
                shiftPause -= (1.0 / 48000.0);
                if (shiftPause <= 0.0) { rctrl.gear = nextGear; rctrl.clutch = 0.0; rctrl.throttle = 1.0; }
            } else {
                rctrl.clutch = std::max(0.0, 1.0 - tSec / 0.45);
                rctrl.throttle = 1.0;
                double curRpm = sim.omega * 60.0 / TWO_PI;
                if (curRpm >= cfg.redlineRpm * 0.975 && rctrl.gear < cfg.numGears) {
                    nextGear = rctrl.gear + 1;
                    shiftPause = 0.18; // realistic 180ms manual clutch shift!
                }
            }
            float l, r; sim.stepAudioFrame48k(rctrl, l, r);
            double kmh = sim.vehicleSpeed * 3.6;
            maxSpeedKmh = std::max(maxSpeedKmh, kmh);
            double targetKmh = (cfg.displacementTotal < 0.0002) ? 60.0 : 100.0;
            if (t0to100 < 0.0 && kmh >= targetKmh) { t0to100 = tSec; break; }
        }
        if (cfg.displacementTotal < 0.0002)
            printf("  [ROAD 0-60 ] Simulated Clutch-Launch 0-60 km/h: %.2f s (peak %.1f km/h, gear %d)\n", t0to100, maxSpeedKmh, rctrl.gear);
        else
            printf("  [ROAD 0-100] Simulated Clutch-Launch 0-100 km/h: %.2f s (shifted to gear %d)\n", t0to100, rctrl.gear);
    }

    // 3. FFT Firing Order Check
    const size_t NFFT = 8192;
    std::vector<std::complex<double>> spec(NFFT);
    double wotRms = 0.0;
    for (size_t i = 0; i < NFFT; ++i) {
        double w = 0.5 * (1.0 - std::cos(TWO_PI * i / (NFFT - 1)));
        double x = (i < fftSamples.size()) ? fftSamples[i] : 0.0;
        wotRms += x * x;
        spec[i] = std::complex<double>(x * w, 0.0);
    }
    wotRms = std::sqrt(wotRms / NFFT);
    fftRadix2(spec);

    struct Peak { double hz; double db; };
    std::vector<Peak> peaks;
    for (size_t k = 2; k < NFFT / 2 - 2; ++k) {
        double m0 = std::abs(spec[k]);
        if (m0 > std::abs(spec[k - 1]) && m0 > std::abs(spec[k + 1]) && m0 > std::abs(spec[k - 2]) && m0 > std::abs(spec[k + 2])) {
            double hz = k * 48000.0 / NFFT;
            double db = 20.0 * std::log10(m0 / NFFT + 1e-12);
            if (hz > 50.0 && hz < 9000.0) peaks.push_back({ hz, db });
        }
    }
    std::sort(peaks.begin(), peaks.end(), [](const Peak& a, const Peak& b) { return a.db > b.db; });
    double expOrder = cfg.numCylinders * 0.5;
    printf("  [FFT @ %.0f RPM] Expected Firing Order %.1fx = %.1f Hz | WOT RMS: %.3f\n",
           fftTestRpm, expOrder, expOrder * fftTestRpm / 60.0, wotRms);
    printf("     Top 4 Peaks: ");
    for (size_t i = 0; i < std::min<size_t>(4, peaks.size()); ++i) {
        printf("%.0fHz(%.2fx,%.0fdB)  ", peaks[i].hz, peaks[i].hz / (fftTestRpm / 60.0), peaks[i].db);
    }
    printf("\n\n");
}

int main() {
    validateOneEngine(EngineId::PorscheGT3_992, false);
    validateOneEngine(EngineId::ToyotaSupra_2JZ, false);
    validateOneEngine(EngineId::ToyotaSupra_2JZ, true);
    validateOneEngine(EngineId::SuzukiHayabusa_G3, false);
    validateOneEngine(EngineId::MarutiSwift_K12N, false);
    validateOneEngine(EngineId::RoyalEnfield_650, false);
    validateOneEngine(EngineId::HeroSplendor_100, false);
    validateOneEngine(EngineId::DodgeHellcat_62V8, false);
    validateOneEngine(EngineId::DodgeHellcat_62V8, true);
    return 0;
}
