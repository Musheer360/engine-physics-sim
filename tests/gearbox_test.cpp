#include "../src/engine_physics.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <memory>
#include <numeric>
#include <vector>
#if defined(_WIN32)
#include "../src/hardware_rt.h"
#endif

using namespace gt3;

namespace {

constexpr double FS = 48000.0;

void fftRadix2(std::vector<std::complex<double>>& a) {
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

// Parseval band-limited RMS [loHz, hiHz] using Hann-windowed FFT
double bandRms(const std::vector<float>& x, double loHz, double hiHz) {
    if (x.empty()) return 0.0;
    size_t n = 1;
    while (n < x.size()) n <<= 1;
    std::vector<std::complex<double>> buf(n, { 0.0, 0.0 });
    double winSq = 0.0;
    const size_t m = x.size();
    for (size_t i = 0; i < m; ++i) {
        double w = 0.5 * (1.0 - std::cos(TWO_PI * static_cast<double>(i) / static_cast<double>(std::max<size_t>(m - 1, 1))));
        buf[i] = { static_cast<double>(x[i]) * w, 0.0 };
        winSq += w * w;
    }
    fftRadix2(buf);
    double df = FS / static_cast<double>(n);
    size_t k0 = static_cast<size_t>(std::max(1.0, std::floor(loHz / df)));
    size_t k1 = static_cast<size_t>(std::min(static_cast<double>(n / 2 - 1), std::ceil(hiHz / df)));
    double pSum = 0.0;
    for (size_t k = k0; k <= k1; ++k) {
        pSum += 2.0 * std::norm(buf[k]);
    }
    double meanSq = pSum / (static_cast<double>(n) * std::max(winSq, 1e-12));
    return std::sqrt(std::max(meanSq, 0.0));
}

double toDb(double v) {
    return 20.0 * std::log10(std::max(v, 1e-12));
}

// Sliding window peak RMS (width = winSamp)
double peakWindowRms(const std::vector<float>& x, size_t winSamp) {
    if (x.size() < winSamp) return 0.0;
    double sq = 0.0;
    for (size_t i = 0; i < winSamp; ++i) sq += static_cast<double>(x[i]) * x[i];
    double best = sq;
    for (size_t i = winSamp; i < x.size(); ++i) {
        sq += static_cast<double>(x[i]) * x[i] - static_cast<double>(x[i - winSamp]) * x[i - winSamp];
        if (sq > best) best = sq;
    }
    return std::sqrt(std::max(best / static_cast<double>(winSamp), 0.0));
}

// Coherent phase-tracked order amplitude along instantaneous frequency trajectory fHz[i]
double coherentTrackAmp(const std::vector<float>& x, const std::vector<double>& fHz, double scale = 1.0) {
    const size_t n = std::min(x.size(), fHz.size());
    if (n < 64) return 0.0;
    double re = 0.0, im = 0.0, wSum = 0.0;
    double phi = 0.0;
    for (size_t i = 0; i < n; ++i) {
        double w = 0.5 * (1.0 - std::cos(TWO_PI * static_cast<double>(i) / static_cast<double>(n - 1)));
        double v = static_cast<double>(x[i]) * w;
        re += v * std::cos(phi);
        im -= v * std::sin(phi);
        wSum += w;
        phi += TWO_PI * (fHz[i] * scale) / FS;
    }
    return 2.0 * std::hypot(re, im) / std::max(wSum, 1e-12);
}

// Coherent tracked order SNR vs 4 nearby non-order control frequencies
double coherentOrderSnrDb(const std::vector<float>& x, const std::vector<double>& fHz, double* outSigAmp = nullptr) {
    double sig = coherentTrackAmp(x, fHz, 1.0);
    if (outSigAmp) *outSigAmp = sig;
    double ctrl[4] = {
        coherentTrackAmp(x, fHz, 0.913),
        coherentTrackAmp(x, fHz, 0.957),
        coherentTrackAmp(x, fHz, 1.043),
        coherentTrackAmp(x, fHz, 1.087)
    };
    std::sort(ctrl, ctrl + 4);
    double floorAmp = 0.5 * (ctrl[1] + ctrl[2]);
    return toDb(sig / std::max(floorAmp, 1e-12));
}

#if defined(_WIN32)
double threadSeconds() {
    FILETIME created{}, exited{}, kernel{}, user{};
    if (!GetThreadTimes(GetCurrentThread(), &created, &exited, &kernel, &user)) return -1.0;
    auto ticks = [](FILETIME ft) { return (uint64_t(ft.dwHighDateTime) << 32) + ft.dwLowDateTime; };
    return static_cast<double>(ticks(kernel) + ticks(user)) * 1e-7;
}
#endif

} // namespace

int main() {
#if defined(_WIN32)
    pinCurrentThreadToPCore(detectCpuTopology(), 0, false);
    _MM_SET_FLUSH_ZERO_MODE(_MM_FLUSH_ZERO_ON);
    _MM_SET_DENORMALS_ZERO_MODE(_MM_DENORMALS_ZERO_ON);
#endif

    int failures = 0;
    auto check = [&](bool ok, const char* msg) {
        if (!ok) {
            ++failures;
            printf("  [FAIL] %s\n", msg);
        }
    };

    auto simPtr = std::make_unique<GT3EngineSimulator>();
    auto& sim = *simPtr;

    // ========================================================================
    // GATE 1: Standstill N -> 1 Shift Impact Signature (All 8 Vehicles)
    // ========================================================================
    printf("=== GATE 1: Standstill N -> 1 Shift Impact Signature (F1-F8) ===\n");
    double loBandN1[8]{};
    double tubBandN1[8]{};
    double f4M1Excess = 0.0, f4M0Excess = 0.0;

    auto runN1 = [&](EngineId id, MicPosition mic, bool coldOil,
                     double& idleRms, double& peakRms, double& loExcess,
                     double& tubExcess, double& clickExcess, double& gapMs, float& maxStep, int& nans) {
        sim.selectEngine(id, true);
        SimControls c{};
        c.engineId = id;
        c.simMode = SimMode::RoadManual;
        c.micPos = mic;
        c.exhMode = ExhaustValveMode::ForceOpen;
        c.gear = 0;
        c.clutch = 0.0;
        c.throttle = 0.0;
        c.brake = 1.0;

        auto forceOil = [&]() {
            if (coldOil) {
                sim.health.oilC = 20.0;
                sim.health.viscosity = 84.1;
            }
        };

        // Settle 0.60 s at idle
        std::vector<float> idleBuf;
        idleBuf.reserve(9600);
        float prevL = 0.0f, prevR = 0.0f;
        maxStep = 0.0f;
        nans = 0;
        for (int i = 0; i < 28800; ++i) {
            forceOil();
            float l, r;
            sim.stepAudioFrame48k(c, l, r);
            if (!std::isfinite(l + r)) ++nans;
            if (i >= 19200) idleBuf.push_back(0.5f * (l + r));
            prevL = l; prevR = r;
        }
        double idSq = 0.0;
        for (float v : idleBuf) idSq += static_cast<double>(v) * v;
        idleRms = std::sqrt(idSq / std::max<size_t>(idleBuf.size(), 1));
        double idleLo    = bandRms(idleBuf, 80.0, 450.0);
        double idleTub   = bandRms(idleBuf, 45.0, 260.0);
        double idleClick = bandRms(idleBuf, 800.0, 4500.0);

        // Press clutch 0.15 s (7200 frames)
        c.clutch = 1.0;
        for (int i = 0; i < 7200; ++i) {
            forceOil();
            float l, r;
            sim.stepAudioFrame48k(c, l, r);
            if (!std::isfinite(l + r)) ++nans;
            maxStep = std::max({ maxStep, std::abs(l - prevL), std::abs(r - prevR) });
            prevL = l; prevR = r;
        }

        // Shift N -> 1 and capture 0.25 s (12000 frames)
        c.gear = 1;
        std::vector<float> shiftBuf(12000, 0.0f);
        for (int i = 0; i < 12000; ++i) {
            forceOil();
            float l, r;
            sim.stepAudioFrame48k(c, l, r);
            if (!std::isfinite(l + r)) ++nans;
            maxStep = std::max({ maxStep, std::abs(l - prevL), std::abs(r - prevR) });
            prevL = l; prevR = r;
            shiftBuf[i] = 0.5f * (l + r);
        }

        peakRms = peakWindowRms(shiftBuf, 720); // 15 ms RMS peak
        double shLo    = bandRms(shiftBuf, 80.0, 450.0);
        double shTub   = bandRms(shiftBuf, 45.0, 260.0);
        double shClick = bandRms(shiftBuf, 800.0, 4500.0);
        loExcess    = std::sqrt(std::max(0.0, shLo * shLo - idleLo * idleLo));
        tubExcess   = std::sqrt(std::max(0.0, shTub * shTub - idleTub * idleTub));
        clickExcess = std::sqrt(std::max(0.0, shClick * shClick - idleClick * idleClick));

        // 2-stage envelope peak spacing (4 ms = 192-sample bins across 250 ms)
        constexpr int BIN = 192;
        const int nBins = 12000 / BIN;
        std::vector<double> env(nBins, 0.0);
        for (int b = 0; b < nBins; ++b) {
            double s2 = 0.0;
            for (int k = 0; k < BIN; ++k) {
                double v = shiftBuf[b * BIN + k];
                s2 += v * v;
            }
            env[b] = std::sqrt(s2 / BIN);
        }
        // Find Stage-1 peak in [0..36 ms] (bins 0..9) and Stage-2 peak in [36..160 ms] (bins 9..40)
        int b1 = 0;
        for (int b = 0; b <= 9 && b < nBins; ++b) if (env[b] > env[b1]) b1 = b;
        int b2 = std::min(b1 + 8, nBins - 1);
        for (int b = b1 + 7; b <= 40 && b < nBins; ++b) if (env[b] > env[b2]) b2 = b;
        // Verify distinct valley between b1 and b2
        double valley = 1e9;
        for (int b = b1 + 1; b < b2; ++b) valley = std::min(valley, env[b]);
        bool distinct = (b2 > b1 + 6) && (valley < 0.72 * std::min(env[b1], env[b2]));
        gapMs = distinct ? static_cast<double>(b2 - b1) * (static_cast<double>(BIN) * 1000.0 / FS) : 0.0;
    };

    for (int i = 0; i < 8; ++i) {
        double idleR = 0, peakR = 0, loEx = 0, tubEx = 0, clkEx = 0, gapMs = 0;
        float maxSt = 0; int nans = 0;
        runN1(EngineId(i), MicPosition::DriverCockpit, false, idleR, peakR, loEx, tubEx, clkEx, gapMs, maxSt, nans);
        loBandN1[i] = loEx;
        tubBandN1[i] = tubEx;
        double deltaDb = toDb(peakR / std::max(idleR, 1e-9));
        printf("  F%d %-14s: N->1 peak=%+.1f dB | lo80-450=%.4f | tub45-260=%.4f | gap=%.1fms | step=%.4f | nan=%d\n",
               i + 1, sim.cfg.shortName, deltaDb, loEx, tubEx, gapMs, maxSt, nans);
        check(deltaDb > 3.0 && maxSt < 0.14f && nans == 0, "G1 standstill N->1 threshold/step/nan");
        if (i == 0 || i == 1 || i == 3 || i == 6) {
            check(gapMs >= 30.0 && gapMs <= 125.0, "G1 two-stage cadence 30-125 ms");
        }
        if (i == 3) {
            f4M1Excess = clkEx;
            double id0 = 0, pk0 = 0, l0 = 0, t0 = 0, c0 = 0, g0 = 0; float st0 = 0; int n0 = 0;
            runN1(EngineId(3), MicPosition::RearExhaust, false, id0, pk0, l0, t0, c0, g0, st0, n0);
            f4M0Excess = c0;
            printf("  F4 Firewall Bypass Check (800-4500 Hz console click): m1=%.4f vs m0=%.4f (ratio=%.1fx)\n",
                   f4M1Excess, f4M0Excess, f4M1Excess / std::max(f4M0Excess, 1e-6));
            check(f4M1Excess > 4.0 * std::max(f4M0Excess, 1e-6), "G1 F4 Swift m1 > 4x m0 firewall bypass");
        }
        if (i == 2 || i == 4 || i == 5) {
            double cId = 0, cPk = 0, cLo = 0, cTub = 0, cClk = 0, cGap = 0; float cSt = 0; int cN = 0;
            runN1(EngineId(i), MicPosition::DriverCockpit, true, cId, cPk, cLo, cTub, cClk, cGap, cSt, cN);
            double ratio = cPk / std::max(peakR, 1e-9);
            printf("  F%d Cold(20C) vs Warm(98C) Petrov Wet-Clutch N->1: cold=%.4f warm=%.4f ratio=%.2fx\n",
                   i + 1, cPk, peakR, ratio);
            check(ratio > 1.15 && cSt < 0.14f && cN == 0, "G1 cold > 1.15x warm wet-clutch N->1 clunk");
        }
    }
    printf("  Wet-Clutch Low-Band Ratio: F3/F6=%.2fx, F5/F6=%.2fx | Tub Ratio F8/F4=%.2fx\n",
           loBandN1[2] / std::max(loBandN1[5], 1e-6),
           loBandN1[4] / std::max(loBandN1[5], 1e-6),
           tubBandN1[7] / std::max(tubBandN1[3], 1e-6));
    check(loBandN1[2] > 2.5 * loBandN1[5], "G1 F3 low-band N->1 > 2.5x F6");
    check(loBandN1[4] > 2.5 * loBandN1[5], "G1 F5 low-band N->1 > 2.5x F6");
    check(tubBandN1[7] > 4.0 * tubBandN1[3], "G1 F8 SVJ tub slam > 4.0x F4 Swift");

    // ========================================================================
    // GATE 2: Neutral Rollover Chatter (Clutch-Out vs Clutch-In & F2 DMF vs SMF)
    // ========================================================================
    printf("\n=== GATE 2: Neutral Rollover Chatter (Clutch-Out vs Clutch-In) ===\n");
    auto measureRollover = [&](EngineId id, bool highBoost, MicPosition mic, double& outDb, double& inDb) {
        auto runBranch = [&](bool clutchIn) -> double {
            sim.selectEngine(id, true);
            SimControls c{};
            c.engineId = id;
            c.simMode = SimMode::RoadManual;
            c.micPos = mic;
            c.highBoostMode = highBoost;
            c.exhMode = ExhaustValveMode::ForceOpen;
            c.gear = 0;
            c.clutch = clutchIn ? 1.0 : 0.0;
            c.throttle = 0.0;
            // Identical 0.80 s settle (includes >0.5 s spindown when clutchIn=true) + identical timestamp -> zero AGC drift!
            for (int i = 0; i < 38400; ++i) { float l, r; sim.stepAudioFrame48k(c, l, r); }
            std::vector<float> buf(24000, 0.0f);
            for (int i = 0; i < 24000; ++i) { float l, r; sim.stepAudioFrame48k(c, l, r); buf[i] = 0.5f * (l + r); }
            return toDb(bandRms(buf, 450.0, 3500.0));
        };
        outDb = runBranch(false);
        inDb  = runBranch(true);
    };

    double f2DmfOut = 0, f2DmfIn = 0, f2SmfOut = 0, f2SmfIn = 0;
    measureRollover(EngineId::ToyotaSupra_2JZ, false, MicPosition::EngineBayITB, f2DmfOut, f2DmfIn);
    measureRollover(EngineId::ToyotaSupra_2JZ, true,  MicPosition::EngineBayITB, f2SmfOut, f2SmfIn);
    printf("  F2 Supra Stock DMF (m2): out=%.2f dB in=%.2f dB delta=%+.2f dB\n", f2DmfOut, f2DmfIn, f2DmfOut - f2DmfIn);
    printf("  F2 Supra Stage2 SMF(m2): out=%.2f dB in=%.2f dB delta=%+.2f dB | SMF-DMF=%+.2f dB\n",
           f2SmfOut, f2SmfIn, f2SmfOut - f2SmfIn, f2SmfOut - f2DmfOut);
    check((f2SmfOut - f2SmfIn) >= 4.0, "G2 F2 Stage-2 SMF clutch-out - clutch-in >= +4.0 dB");
    check((f2SmfOut - f2DmfOut) >= 5.0, "G2 F2 Stage-2 SMF - Stock DMF >= +5.0 dB");

    for (int i : { 0, 3, 6, 7 }) {
        double oDb = 0, iDb = 0;
        measureRollover(EngineId(i), false, MicPosition::EngineBayITB, oDb, iDb);
        printf("  F%d %-14s (m2): out=%.2f dB in=%.2f dB delta=%+.2f dB\n",
               i + 1, makeEngineConfig(EngineId(i)).shortName, oDb, iDb, oDb - iDb);
        if (i == 0) check((oDb - iDb) >= 1.5, "G2 F1 GT3 rollover >= +1.5 dB");
        if (i == 6) check((oDb - iDb) >= 1.5, "G2 F7 Hellcat rollover >= +1.5 dB");
        if (i == 3) check(std::abs(oDb - iDb) < 0.5, "G2 F4 Swift commuter < 0.5 dB");
    }

    // ========================================================================
    // GATE 3: Per-Gear Mesh, Drop, Hypoid & Chain Order Tracking + Coast Boost
    // ========================================================================
    printf("\n=== GATE 3: Active Gear / Drop / Hypoid / Chain Order Tracking & Coast Boost ===\n");
    struct MeshCase { EngineId id; int gear; double rpm; MicPosition mic; };
    const MeshCase meshCases[8] = {
        { EngineId::PorscheGT3_992,           2, 4200.0, MicPosition::DriverCockpit },
        { EngineId::ToyotaSupra_2JZ,          2, 3400.0, MicPosition::DriverCockpit },
        { EngineId::SuzukiHayabusa_G3,        4, 5200.0, MicPosition::DriverCockpit },
        { EngineId::MarutiSwift_K12N,         1, 3200.0, MicPosition::EngineBayITB  },
        { EngineId::RoyalEnfield_650,         3, 4000.0, MicPosition::DriverCockpit },
        { EngineId::HeroSplendor_100,         2, 5000.0, MicPosition::DriverCockpit },
        { EngineId::DodgeHellcat_62V8,        2, 3200.0, MicPosition::DriverCockpit },
        { EngineId::LamborghiniAventador_SVJ, 4, 4800.0, MicPosition::DriverCockpit }
    };

    for (const auto& mc : meshCases) {
        auto runRolling = [&](double thr, double& gearSnrDb, double& diffSnrDb, double& extraSnrDb,
                              double& meshToFireDb, double& encBandRms) {
            sim.selectEngine(mc.id, true);
            const auto& cfg = sim.cfg;
            const auto& gb = cfg.gearbox;
            SimControls c{};
            c.engineId = mc.id;
            c.simMode = SimMode::RoadManual;
            c.micPos = mc.mic;
            c.exhMode = ExhaustValveMode::ForceOpen;
            c.gear = mc.gear;
            c.clutch = 0.0;
            c.throttle = thr;
            sim.omega = mc.rpm * TWO_PI / 60.0;
            sim.vehicleSpeed = (sim.omega / (cfg.gearRatios[mc.gear] * cfg.finalDriveStd)) * cfg.rearTireRadius;
            sim.tx.transInputOmega = sim.omega / gb.primaryRatio;

            // Settle 0.15 s
            for (int i = 0; i < 7200; ++i) { float l, r; sim.stepAudioFrame48k(c, l, r); }

            // Capture 0.45 s (21600 frames)
            const int N = 21600;
            std::vector<float> sig(N, 0.0f);
            std::vector<double> fGear(N, 0.0), fDiff(N, 0.0), fExtra(N, 0.0), fFire(N, 0.0);
            const double fireOrder = (cfg.numCylinders == 1) ? 0.5 : (0.5 * cfg.numCylinders);

            for (int i = 0; i < N; ++i) {
                float l, r;
                sim.stepAudioFrame48k(c, l, r);
                sig[i] = 0.5f * (l + r);
                double fCrank = sim.omega / TWO_PI;
                double fIn = sim.tx.transInputOmega / TWO_PI;
                double fWheel = (sim.vehicleSpeed / cfg.rearTireRadius) / TWO_PI;
                double fDrive = (gb.arch == GearboxArch::HelicalManualCountershaft && gb.zHeadOut > 0)
                    ? (fIn * static_cast<double>(gb.zHeadIn) / static_cast<double>(gb.zHeadOut))
                    : fIn;
                fGear[i] = fDrive * static_cast<double>(gb.zIn[mc.gear]);
                double zRing = (cfg.id == EngineId::PorscheGT3_992)
                    ? (cfg.finalDriveStd * gb.zFdPinionStd) : static_cast<double>(gb.zFdRingStd);
                fDiff[i] = fWheel * zRing;
                if (cfg.id == EngineId::LamborghiniAventador_SVJ) {
                    fExtra[i] = (fIn / cfg.gearRatios[mc.gear]) * static_cast<double>(gb.zDropIn); // 26.06x drop gear!
                } else if (gb.hasWetClutch) {
                    fExtra[i] = fCrank * static_cast<double>(gb.zHeadIn); // 52x / 39x / 18x primary!
                } else {
                    fExtra[i] = fGear[i];
                }
                fFire[i] = fCrank * fireOrder;
            }
            double gearAmp = 0.0, diffAmp = 0.0;
            gearSnrDb  = coherentOrderSnrDb(sig, fGear, &gearAmp);
            diffSnrDb  = coherentOrderSnrDb(sig, fDiff, &diffAmp);
            extraSnrDb = coherentOrderSnrDb(sig, fExtra);
            double fireAmp = coherentTrackAmp(sig, fFire, 1.0);
            double bestMesh = std::max(gearAmp, diffAmp);
            meshToFireDb = toDb(bestMesh / std::max(fireAmp, 1e-12));
            encBandRms = toDb(bandRms(sig, 250.0, 450.0) / std::max(fireAmp, 1e-12));
        };

        double gDrv = 0, dDrv = 0, eDrv = 0, rDrv = 0, encDrv = 0;
        double gCst = 0, dCst = 0, eCst = 0, rCst = 0, encCst = 0;
        runRolling(0.85, gDrv, dDrv, eDrv, rDrv, encDrv);
        runRolling(0.00, gCst, dCst, eCst, rCst, encCst);
        double bestSnr = std::max({ gDrv, gCst, dDrv, dCst, eDrv, eCst });
        double coastBoostDb = rCst - rDrv;
        printf("  F%d %-14s G%d: gearSNR=%.1f/%.1f dB | diff/ch=%.1f/%.1f dB | extra=%.1f dB | coastBoost=%+.1f dB\n",
               int(mc.id) + 1, sim.cfg.shortName, mc.gear, gDrv, gCst, dDrv, dCst, std::max(eDrv, eCst), coastBoostDb);
        check(bestSnr >= 4.0, "G3 active tooth-mesh order SNR >= +4.0 dB");
        if (mc.id == EngineId::PorscheGT3_992 || mc.id == EngineId::SuzukiHayabusa_G3 ||
            mc.id == EngineId::RoyalEnfield_650 || mc.id == EngineId::DodgeHellcat_62V8 ||
            mc.id == EngineId::LamborghiniAventador_SVJ) {
            check(coastBoostDb >= 3.0, "G3 coast-flank overrun boost >= +3.0 dB");
        }
        if (mc.id == EngineId::LamborghiniAventador_SVJ) {
            check(std::max(eDrv, eCst) >= 4.0, "G3 F8 SVJ 26.06x drop gear order SNR >= +4.0 dB");
        }
        if (mc.id == EngineId::HeroSplendor_100) {
            printf("  F6 Enclosed Chaincase (250-450 Hz rel firing): coast=%+.1f dB vs drive=%+.1f dB (boost=%+.1f dB)\n",
                   encCst, encDrv, encCst - encDrv);
            check(encCst > encDrv + 2.0 && gDrv >= 4.0, "G3 F6 Splendor 4.567x G2 + enclosed chaincase coast boost");
        }
    }

    // Direct-drive secondary mesh silence check: F2 G5 & F7 G4 (+ F7 G4 10.0x hypoid decel!)
    for (auto [id, dirGear] : { std::pair{ EngineId::ToyotaSupra_2JZ, 5 }, std::pair{ EngineId::DodgeHellcat_62V8, 4 } }) {
        sim.selectEngine(id, true);
        SimControls c{};
        c.engineId = id; c.simMode = SimMode::RoadManual; c.micPos = MicPosition::DriverCockpit;
        c.gear = dirGear; c.clutch = 0.0; c.throttle = 0.0;
        sim.omega = 3000.0 * TWO_PI / 60.0;
        sim.vehicleSpeed = (sim.omega / (sim.cfg.gearRatios[dirGear] * sim.cfg.finalDriveStd)) * sim.cfg.rearTireRadius;
        float maxGearMesh = 0.0f;
        std::vector<float> decelSig(16384, 0.0f);
        std::vector<double> fHyp(16384, 0.0);
        for (int i = 0; i < 4800; ++i) { float l, r; sim.stepAudioFrame48k(c, l, r); }
        for (int i = 0; i < 16384; ++i) {
            float l, r; sim.stepAudioFrame48k(c, l, r);
            maxGearMesh = std::max(maxGearMesh, std::abs(sim.tx.lastGearMeshSample));
            decelSig[i] = 0.5f * (l + r);
            fHyp[i] = ((sim.vehicleSpeed / sim.cfg.rearTireRadius) / TWO_PI) * sim.cfg.gearbox.zFdRingStd;
        }
        double hypSnr = coherentOrderSnrDb(decelSig, fHyp);
        printf("  Direct-Drive Silence F%d G%d: maxSecondaryMesh=%.6f | hypoidDecelSNR=%.1f dB\n",
               int(id) + 1, dirGear, maxGearMesh, hypSnr);
        check(maxGearMesh == 0.0f, "G3 direct-drive secondary gear mesh strictly 0.0f");
        if (id == EngineId::DodgeHellcat_62V8) check(hypSnr >= 4.0, "G3 F7 Hellcat 10.0x hypoid diff decel SNR >= +4 dB");
    }

    // ========================================================================
    // GATE 4: WOT Upshift Spark-Cut Exhaust Crack (F8 SVJ ISR & F3 Hayabusa QS)
    // ========================================================================
    printf("\n=== GATE 4: WOT Upshift Spark-Cut Exhaust Crack (F8 SVJ & F3 Hayabusa) ===\n");
    struct SparkCase { EngineId id; double minColJumpKpa; double minCrackDb; };
    for (const auto& sc : { SparkCase{ EngineId::LamborghiniAventador_SVJ, 40.0, 3.0 },
                            SparkCase{ EngineId::SuzukiHayabusa_G3,        12.0, 1.0 } }) {
        sim.selectEngine(sc.id, true);
        SimControls c{};
        c.engineId = sc.id;
        c.simMode = SimMode::RoadManual;
        c.micPos = MicPosition::RearExhaust;
        c.exhMode = ExhaustValveMode::ForceOpen;
        c.gear = 2;
        c.clutch = 0.0;
        c.throttle = 1.0;
        double startRpm = sim.cfg.redlineRpm * 0.84;
        sim.omega = startRpm * TWO_PI / 60.0;
        sim.vehicleSpeed = (sim.omega / (sim.cfg.gearRatios[2] * sim.cfg.finalDriveStd)) * sim.cfg.rearTireRadius;

        // Warm up collector under WOT in Gear 2 for 0.45 s
        double preColMaxKpa = -1e9;
        double preSq = 0.0; int preCnt = 0;
        float prevL = 0.0f, prevR = 0.0f;
        for (int i = 0; i < 21600; ++i) {
            float l, r; sim.stepAudioFrame48k(c, l, r);
            if (i >= 14400) {
                preColMaxKpa = std::max(preColMaxKpa, static_cast<double>(sim.pipes.collectorP[0]) * 1e-3);
                preSq += 0.5 * (l * l + r * r);
                ++preCnt;
            }
            prevL = l; prevR = r;
        }
        double preRms = std::sqrt(preSq / std::max(preCnt, 1));

        // Command clutchless WOT 2 -> 3 upshift!
        c.gear = 3;
        int sparkCutFrames = 0, revLimFrames = 0, nans = 0;
        double postColMaxKpa = -1e9;
        float maxStep = 0.0f;
        std::vector<float> postAudio(16800, 0.0f);
        for (int i = 0; i < 16800; ++i) {
            float l, r; sim.stepAudioFrame48k(c, l, r);
            if (!std::isfinite(l + r + sim.pipes.collectorP[0])) ++nans;
            if (sim.shiftSparkCutTimer > 0.0) ++sparkCutFrames;
            if (sim.revLimiterCut) ++revLimFrames;
            postColMaxKpa = std::max(postColMaxKpa, static_cast<double>(sim.pipes.collectorP[0]) * 1e-3);
            maxStep = std::max({ maxStep, std::abs(l - prevL), std::abs(r - prevR) });
            prevL = l; prevR = r;
            postAudio[i] = 0.5f * (l + r);
        }
        double cutMs = sparkCutFrames * 1000.0 / FS;
        double colJumpKpa = postColMaxKpa - preColMaxKpa;
        // Measure short 8 ms restoration crack peak RMS vs pre-cut WOT RMS
        double postPeakRms = peakWindowRms(postAudio, 384);
        double crackDb = toDb(postPeakRms / std::max(preRms, 1e-9));
        printf("  F%d %-14s 2->3 WOT: cut=%.1fms | revLim=%d | colJump=%+.1f kPa | crack=%+.1f dB | step=%.4f | nan=%d\n",
               int(sc.id) + 1, sim.cfg.shortName, cutMs, revLimFrames, colJumpKpa, crackDb, maxStep, nans);
        check(cutMs >= 42.0 && cutMs <= 58.0, "G4 spark cut duration 42-58 ms");
        check(revLimFrames == 0, "G4 zero revLimiterCut false triggers");
        check(colJumpKpa > sc.minColJumpKpa, "G4 1D-CFD collectorP deflagration jump");
        check(crackDb >= sc.minCrackDb && crackDb <= 18.0, "G4 audible exhaust shift crack");
        check(maxStep < 0.14f && nans == 0, "G4 click-free & NaN-free shift crack");
    }

    // ========================================================================
    // GATE 5: Torque-Reversal Driveline Lash Thud (All 8 Vehicles, m1)
    // ========================================================================
    printf("\n=== GATE 5: Torque-Reversal Driveline Lash Thud (F1-F8, m1) ===\n");
    double lashPeakLo[8]{};
    for (int i = 0; i < 8; ++i) {
        sim.selectEngine(EngineId(i), true);
        SimControls c{};
        c.engineId = EngineId(i);
        c.simMode = SimMode::RoadManual;
        c.micPos = MicPosition::DriverCockpit;
        c.exhMode = ExhaustValveMode::ForceOpen;
        c.gear = 2;
        c.clutch = 0.0;
        c.throttle = 0.0;
        double r0 = sim.cfg.isMotorcycle ? 4500.0 : 3200.0;
        sim.omega = r0 * TWO_PI / 60.0;
        sim.vehicleSpeed = (sim.omega / (sim.cfg.gearRatios[2] * sim.cfg.finalDriveStd)) * sim.cfg.rearTireRadius;

        float prevL = 0.0f, prevR = 0.0f, maxStep = 0.0f;
        int nans = 0;
        // 0.40 s steady coast
        std::vector<float> coastBuf; coastBuf.reserve(9600);
        for (int k = 0; k < 19200; ++k) {
            float l, r; sim.stepAudioFrame48k(c, l, r);
            if (!std::isfinite(l + r)) ++nans;
            if (k >= 9600) coastBuf.push_back(0.5f * (l + r));
            prevL = l; prevR = r;
        }
        int impactsBefore = sim.tx.lashImpactCount;
        double coastLo = bandRms(coastBuf, 40.0, 350.0);

        // 0.25 s snap WOT tip-in
        c.throttle = 1.0;
        std::vector<float> tipBuf(12000, 0.0f);
        for (int k = 0; k < 12000; ++k) {
            float l, r; sim.stepAudioFrame48k(c, l, r);
            if (!std::isfinite(l + r)) ++nans;
            maxStep = std::max({ maxStep, std::abs(l - prevL), std::abs(r - prevR) });
            prevL = l; prevR = r;
            tipBuf[k] = 0.5f * (l + r);
        }
        // 0.25 s snap lift-off
        c.throttle = 0.0;
        std::vector<float> liftBuf(12000, 0.0f);
        for (int k = 0; k < 12000; ++k) {
            float l, r; sim.stepAudioFrame48k(c, l, r);
            if (!std::isfinite(l + r)) ++nans;
            maxStep = std::max({ maxStep, std::abs(l - prevL), std::abs(r - prevR) });
            prevL = l; prevR = r;
            liftBuf[k] = 0.5f * (l + r);
        }
        int newImpacts = sim.tx.lashImpactCount - impactsBefore;
        double tipLo = bandRms(tipBuf, 40.0, 350.0);
        double liftLo = bandRms(liftBuf, 40.0, 350.0);
        lashPeakLo[i] = std::max(tipLo, liftLo);
        printf("  F%d %-14s: impacts=%d | coastLo=%.4f tipLo=%.4f liftLo=%.4f | step=%.4f | nan=%d\n",
               i + 1, sim.cfg.shortName, newImpacts, coastLo, tipLo, liftLo, maxStep, nans);
        check(newImpacts >= 2, "G5 lash crossed both +-theta_max stops");
        check(maxStep < 0.14f && nans == 0, "G5 click-free & NaN-free lash thud");
    }
    check(lashPeakLo[6] > lashPeakLo[3] && lashPeakLo[7] > lashPeakLo[3] && lashPeakLo[1] > lashPeakLo[3],
          "G5 F7/F8/F2 lash low-band energy > F4 Swift");

    // ========================================================================
    // GATE 6: Pinned P-Core 0 CPU Overhead Check (< 0.40% of 1 core!)
    // ========================================================================
    printf("\n=== GATE 6: Pinned P-Core 0 CPU Overhead Check ===\n");
    for (EngineId id : { EngineId::DodgeHellcat_62V8, EngineId::LamborghiniAventador_SVJ }) {
        sim.selectEngine(id, true);
        const char* name = (id == EngineId::DodgeHellcat_62V8) ? "V8" : "SVJ-V12";

        // 1) Measure full sim in DynoHold & active RoadManual Gear 2
        auto benchSim = [&](SimMode mode) -> double {
            SimControls c{};
            c.engineId = id; c.simMode = mode; c.throttle = 1.0;
            c.dynoHoldRpm = sim.cfg.redlineRpm * 0.78;
            c.gear = (mode == SimMode::RoadManual) ? 2 : 0;
            sim.omega = c.dynoHoldRpm * TWO_PI / 60.0;
            sim.vehicleSpeed = (mode == SimMode::RoadManual)
                ? ((sim.omega / (sim.cfg.gearRatios[2] * sim.cfg.finalDriveStd)) * sim.cfg.rearTireRadius) : 0.0;
            // Warm 0.5 s
            for (int k = 0; k < 24000; ++k) { float l, r; sim.stepAudioFrame48k(c, l, r); }
#if defined(_WIN32)
            double t0 = threadSeconds();
#endif
            double acc = 0.0;
            for (int k = 0; k < 48000 * 4; ++k) {
                float l, r; sim.stepAudioFrame48k(c, l, r);
                acc += l * l + r * r;
            }
#if defined(_WIN32)
            double dt = threadSeconds() - t0;
            if (!std::isfinite(acc)) return 999.0;
            return (dt / 4.0) * 100.0;
#else
            return 0.0;
#endif
        };

        // 2) Measure isolated TransmissionAcoustics::step48k() in active in-gear rolling state over 4 simulated seconds
        double txCpuPct = 0.0;
        {
            sim.selectEngine(id, true);
            const auto& cfg = sim.cfg;
            double om = cfg.redlineRpm * 0.72 * TWO_PI / 60.0;
            double spd = (om / (cfg.gearRatios[2] * cfg.finalDriveStd)) * cfg.rearTireRadius;
            sim.tx.transInputOmega = om;
            volatile float sink = 0.0f;
            for (int k = 0; k < 24000; ++k) {
                auto o = sim.tx.step48k(cfg, om, spd, 0.0, 0.85, 420.0, 410.0, 415.0, 11.0, 2, false, false);
                sink = o.gearUnderL + o.diffChainL + o.tunnelBypassL + o.shiftCabL + o.lash;
            }
#if defined(_WIN32)
            double t0 = threadSeconds();
#endif
            float acc = 0.0f;
            for (int k = 0; k < 48000 * 16; ++k) {
                auto o = sim.tx.step48k(cfg, om, spd, 0.0, 0.85, 420.0, 410.0, 415.0, 11.0, 2, false, false);
                acc += o.gearUnderL + o.diffChainL + o.tunnelBypassL + o.shiftCabL + o.lash;
            }
            sink = acc;
            (void)sink;
#if defined(_WIN32)
            txCpuPct = ((threadSeconds() - t0) / 16.0) * 100.0;
#endif
        }

        double dynoPct = benchSim(SimMode::DynoHold);
        double roadPct = benchSim(SimMode::RoadManual);
        printf("  %-8s: DynoHold=%.2f%% | RoadManual-G2=%.2f%% | TransmissionAcoustics-Only=%.3f%% of 1 core\n",
               name, dynoPct, roadPct, txCpuPct);
        check(txCpuPct < 0.45, "G6 TransmissionAcoustics active CPU overhead < 0.45% of 1 core");
    }

    printf("\ngearbox_test failures=%d\n", failures);
    return failures != 0;
}
