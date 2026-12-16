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

// Power-weighted spectral centroid in [loHz, hiHz]
double spectralCentroidHz(const std::vector<float>& x, double loHz, double hiHz) {
    if (x.empty()) return 0.0;
    size_t n = 1;
    while (n < x.size()) n <<= 1;
    std::vector<std::complex<double>> buf(n, { 0.0, 0.0 });
    const size_t m = x.size();
    for (size_t i = 0; i < m; ++i) {
        double w = 0.5 * (1.0 - std::cos(TWO_PI * static_cast<double>(i) / static_cast<double>(std::max<size_t>(m - 1, 1))));
        buf[i] = { static_cast<double>(x[i]) * w, 0.0 };
    }
    fftRadix2(buf);
    double df = FS / static_cast<double>(n);
    size_t k0 = static_cast<size_t>(std::max(1.0, std::floor(loHz / df)));
    size_t k1 = static_cast<size_t>(std::min(static_cast<double>(n / 2 - 1), std::ceil(hiHz / df)));
    double num = 0.0, den = 0.0;
    for (size_t k = k0; k <= k1; ++k) {
        double p = std::norm(buf[k]);
        num += p * (static_cast<double>(k) * df);
        den += p;
    }
    return (den > 1e-24) ? (num / den) : 0.0;
}

// Acoustic spectral peak frequency inside [loHz, hiHz] (Hann-windowed FFT with local centroid refinement)
double bandPeakFreqHz(const std::vector<float>& x, double loHz, double hiHz) {
    if (x.empty()) return 0.0;
    size_t n = 1;
    while (n < x.size()) n <<= 1;
    std::vector<std::complex<double>> buf(n, { 0.0, 0.0 });
    const size_t m = x.size();
    for (size_t i = 0; i < m; ++i) {
        double w = 0.5 * (1.0 - std::cos(TWO_PI * static_cast<double>(i) / static_cast<double>(std::max<size_t>(m - 1, 1))));
        buf[i] = { static_cast<double>(x[i]) * w, 0.0 };
    }
    fftRadix2(buf);
    double df = FS / static_cast<double>(n);
    size_t k0 = static_cast<size_t>(std::max(1.0, std::floor(loHz / df)));
    size_t k1 = static_cast<size_t>(std::min(static_cast<double>(n / 2 - 1), std::ceil(hiHz / df)));
    size_t bestK = k0;
    double bestP = -1.0;
    for (size_t k = k0; k <= k1; ++k) {
        double p = std::norm(buf[k]);
        if (p > bestP) {
            bestP = p;
            bestK = k;
        }
    }
    // Power-weighted local peak centroid (+-4% bandwidth around peak handles live compression FM cleanly)
    double fBest = static_cast<double>(bestK) * df;
    size_t j0 = static_cast<size_t>(std::max<double>(static_cast<double>(k0), std::floor((fBest * 0.94) / df)));
    size_t j1 = static_cast<size_t>(std::min<double>(static_cast<double>(k1), std::ceil((fBest * 1.06) / df)));
    double num = 0.0, den = 0.0;
    for (size_t k = j0; k <= j1; ++k) {
        double p = std::norm(buf[k]);
        num += p * (static_cast<double>(k) * df);
        den += p;
    }
    return (den > 1e-24) ? (num / den) : fBest;
}

double rmsVec(const std::vector<float>& x) {
    if (x.empty()) return 0.0;
    double sq = 0.0;
    for (float v : x) sq += static_cast<double>(v) * v;
    return std::sqrt(sq / static_cast<double>(x.size()));
}

double toDb(double v) {
    return 20.0 * std::log10(std::max(v, 1e-12));
}

double peakWindowRms(const std::vector<float>& x, size_t winSamp) {
    if (x.size() < winSamp || winSamp == 0) return 0.0;
    double sq = 0.0;
    for (size_t i = 0; i < winSamp; ++i) sq += static_cast<double>(x[i]) * x[i];
    double best = sq;
    for (size_t i = winSamp; i < x.size(); ++i) {
        sq += static_cast<double>(x[i]) * x[i] - static_cast<double>(x[i - winSamp]) * x[i - winSamp];
        if (sq > best) best = sq;
    }
    return std::sqrt(std::max(best / static_cast<double>(winSamp), 0.0));
}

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

// Compute bandpass-filtered [loHz, hiHz] 10 ms RMS envelope p90 - p10 depth (dB)
double bandAmDepthDb(const std::vector<float>& x, float loHz, float hiHz) {
    ButterworthHP2 hp{};
    ButterworthLP2 lp{};
    hp.configure(loHz, static_cast<float>(FS));
    lp.configure(hiHz, static_cast<float>(FS));
    constexpr size_t BIN = 480; // 10 ms @ 48 kHz
    std::vector<double> binDb;
    const size_t nBins = x.size() / BIN;
    binDb.reserve(nBins);
    // Skip first 20 ms filter settle
    for (size_t i = 0; i < x.size(); ++i) {
        float y = lp.step(hp.step(x[i]));
        if (i >= 960 && (i % BIN) == 0 && i + BIN <= x.size()) {
            double sq = static_cast<double>(y) * y;
            for (size_t k = 1; k < BIN; ++k) {
                float yk = lp.step(hp.step(x[i + k]));
                sq += static_cast<double>(yk) * yk;
            }
            binDb.push_back(toDb(std::sqrt(sq / static_cast<double>(BIN))));
            i += BIN - 1;
        }
    }
    if (binDb.size() < 6) return 0.0;
    std::sort(binDb.begin(), binDb.end());
    size_t i10 = static_cast<size_t>(std::floor(0.10 * static_cast<double>(binDb.size() - 1)));
    size_t i90 = static_cast<size_t>(std::ceil(0.90 * static_cast<double>(binDb.size() - 1)));
    return binDb[i90] - binDb[i10];
}

double percentile(std::vector<double> v, double p) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    double idx = std::clamp(p, 0.0, 1.0) * static_cast<double>(v.size() - 1);
    size_t lo = static_cast<size_t>(std::floor(idx));
    size_t hi = static_cast<size_t>(std::ceil(idx));
    double f = idx - static_cast<double>(lo);
    return v[lo] * (1.0 - f) + v[hi] * f;
}

#if defined(_WIN32)
double qpcSeconds() {
    LARGE_INTEGER freq{}, cnt{};
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&cnt);
    return static_cast<double>(cnt.QuadPart) / static_cast<double>(freq.QuadPart);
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
    // GATE 1: Solenoid Bendix Two-Stage Clack (5 Cars) vs Zero Low-Freq Slam
    //         (3 Sprag Bikes) + F8 CFRP Bulkhead vs F7 Steel Firewall Contrast
    // ========================================================================
    printf("=== GATE 1: Solenoid Bendix Clack vs Sprag Lash & Bulkhead Contrast ===\n");
    double carOnset180_1200[8]{};
    double bikeOnsetLt350[8]{};
    double carOnsetLt400Sum = 0.0;
    double bikeOnsetLt400Sum = 0.0;
    int carCount = 0, bikeCount = 0;

    for (int id = 0; id < 8; ++id) {
        EngineId eid = static_cast<EngineId>(id);
        sim.selectEngine(eid, false);
        SimControls c{};
        c.engineId = eid;
        c.simMode = SimMode::FreeRev;
        c.micPos = MicPosition::EngineBayITB;
        c.exhMode = ExhaustValveMode::ForceOpen;
        c.ignitionOn = false;
        c.starterHeld = false;

        float prevL = 0.0f, prevR = 0.0f, maxStep = 0.0f;
        int nans = 0;

        // 0.05 s quiet baseline
        for (int i = 0; i < 2400; ++i) {
            float l, r;
            sim.stepAudioFrame48k(c, l, r);
            if (!std::isfinite(l + r)) ++nans;
            prevL = l; prevR = r;
        }

        // 0.45 s starter held (21,600 frames)
        c.starterHeld = true;
        std::vector<float> buf(21600, 0.0f);
        for (int i = 0; i < 21600; ++i) {
            float l, r;
            sim.stepAudioFrame48k(c, l, r);
            if (!std::isfinite(l + r)) ++nans;
            maxStep = std::max({ maxStep, std::abs(l - prevL), std::abs(r - prevR) });
            prevL = l; prevR = r;
            buf[i] = 0.5f * (l + r);
        }

        std::vector<float> onset45(buf.begin(), buf.begin() + 2160);          // [0..45 ms]
        std::vector<float> onset25(buf.begin(), buf.begin() + 1200);          // [0..25 ms]
        std::vector<float> steady(buf.begin() + 4800, buf.begin() + 19200);   // [100..400 ms]

        double onsetPeak2ms = peakWindowRms(onset45, 96);
        double steadyRms = rmsVec(steady);
        double excessDb = toDb(onsetPeak2ms / std::max(steadyRms, 1e-12));
        double rmsLt400 = bandRms(onset45, 40.0, 400.0);

        if (!sim.cfg.isMotorcycle) {
            carOnset180_1200[id] = bandRms(onset45, 180.0, 1200.0);
            carOnsetLt400Sum += rmsLt400;
            ++carCount;
            printf("  F%d %-13s [CAR ] onset2ms=%.4f steady=%.4f excess=%+.2fdB band180-1.2k=%.5f lt400=%.5f step=%.4f\n",
                   id + 1, sim.cfg.shortName, onsetPeak2ms, steadyRms, excessDb, carOnset180_1200[id], rmsLt400, maxStep);
            check(excessDb >= 3.0, "Car onset [0..45ms] 2ms peak RMS must exceed steady cranking by >= +3.0 dB");
            check(maxStep < 0.14f && nans == 0, "Car onset zero clicks / NaNs");
        } else {
            double lf25 = bandRms(onset25, 40.0, 320.0);
            double hf25 = bandRms(onset25, 1000.0, 5500.0);
            double lfHfRatio = lf25 / std::max(hf25, 1e-9);
            bikeOnsetLt350[id] = bandRms(onset25, 40.0, 350.0);
            bikeOnsetLt400Sum += bandRms(onset25, 40.0, 400.0);
            ++bikeCount;
            printf("  F%d %-13s [BIKE] onset2ms=%.4f steady=%.4f lf/hf=%.3f lt350=%.5f lt400=%.5f step=%.4f\n",
                   id + 1, sim.cfg.shortName, onsetPeak2ms, steadyRms, lfHfRatio, bikeOnsetLt350[id], bandRms(onset25, 40.0, 400.0), maxStep);
            check(lfHfRatio < 0.35, "Sprag bike onset [0..25ms] LF(40-320)/HF(1k-5.5k) ratio must be < 0.35");
            check(maxStep < 0.14f && nans == 0, "Bike onset zero clicks / NaNs");
        }
    }

    double bikeMaxLt350 = 0.0;
    for (int id : { 2, 4, 5 }) bikeMaxLt350 = std::max(bikeMaxLt350, bikeOnsetLt350[id]);
    for (int id : { 0, 1, 3, 6, 7 }) {
        check(carOnset180_1200[id] > 2.5 * bikeMaxLt350,
              "Each car onset 180-1200 Hz Bendix slam must be > 2.5x sprag-bike <350 Hz onset energy");
    }
    double carMeanLt400 = carOnsetLt400Sum / std::max(carCount, 1);
    double bikeMeanLt400 = bikeOnsetLt400Sum / std::max(bikeCount, 1);
    printf("  [CONTRAST] Car mean <400Hz=%.5f vs Bike mean <400Hz=%.5f (ratio=%.2fx, req >3.5x)\n",
           carMeanLt400, bikeMeanLt400, carMeanLt400 / std::max(bikeMeanLt400, 1e-12));
    check(carMeanLt400 > 3.5 * bikeMeanLt400, "Car mean <400 Hz onset clack RMS must be > 3.5x bike mean");

    // F8 SVJ CFRP Bulkhead vs F7 Hellcat Steel Firewall at DriverCockpit (m1)
    auto measureCockpit = [&](EngineId eid, double& hfFracDb, double& centroidHz) {
        sim.selectEngine(eid, false);
        SimControls c{};
        c.engineId = eid;
        c.simMode = SimMode::FreeRev;
        c.micPos = MicPosition::DriverCockpit;
        c.exhMode = ExhaustValveMode::ForceOpen;
        c.ignitionOn = false;
        c.starterHeld = true;
        // 0.08 s spin-up
        for (int i = 0; i < 3840; ++i) { float l, r; sim.stepAudioFrame48k(c, l, r); }
        std::vector<float> seg(24000, 0.0f); // 0.50 s steady
        for (int i = 0; i < 24000; ++i) {
            float l, r;
            sim.stepAudioFrame48k(c, l, r);
            seg[i] = 0.5f * (l + r);
        }
        double pBand = bandRms(seg, 1200.0, 2800.0);
        double pTot  = bandRms(seg, 40.0, 10000.0);
        hfFracDb = toDb(pBand / std::max(pTot, 1e-12));
        centroidHz = spectralCentroidHz(seg, 40.0, 10000.0);
    };
    double f8HfFracDb = 0.0, f8CentM1 = 0.0;
    double f7HfFracDb = 0.0, f7CentM1 = 0.0;
    measureCockpit(EngineId::LamborghiniAventador_SVJ, f8HfFracDb, f8CentM1);
    measureCockpit(EngineId::DodgeHellcat_62V8, f7HfFracDb, f7CentM1);
    printf("  [BULKHEAD m1] F8 SVJ 1.2-2.8k=%+.2fdB cent=%.0fHz | F7 Hellcat 1.2-2.8k=%+.2fdB cent=%.0fHz | delta=%+.2fdB\n",
           f8HfFracDb, f8CentM1, f7HfFracDb, f7CentM1, f8HfFracDb - f7HfFracDb);
    check((f8HfFracDb - f7HfFracDb) >= 6.0, "F8 SVJ CFRP bulkhead m1 1.2-2.8kHz fraction must exceed F7 by >= +6.0 dB");
    check(f8CentM1 >= 850.0, "F8 SVJ m1 cranking spectral centroid must be >= 850 Hz");
    check(f7CentM1 <= 420.0, "F7 Hellcat m1 cranking spectral centroid must be <= 420 Hz");

    // ========================================================================
    // GATE 2: Real Kinematic Order Tracking, Centroid Lift & Compression Cadence
    // ========================================================================
    printf("\n=== GATE 2: Kinematic Order Tracking, Centroid Lift & Cadence (F1-F8) ===\n");
    const double rpmMinWin[8] = { 215, 170, 285, 225, 265, 420, 180, 250 };
    const double rpmMaxWin[8] = { 270, 220, 365, 280, 340, 520, 235, 310 };

    for (int id = 0; id < 8; ++id) {
        EngineId eid = static_cast<EngineId>(id);
        sim.selectEngine(eid, false);
        SimControls c{};
        c.engineId = eid;
        c.simMode = SimMode::FreeRev;
        c.micPos = MicPosition::EngineBayITB;
        c.exhMode = ExhaustValveMode::ForceOpen;
        c.ignitionOn = false;
        c.starterHeld = true;

        // 0.08 s spin-up
        for (int i = 0; i < 3840; ++i) { float l, r; sim.stepAudioFrame48k(c, l, r); }

        const int nCap = (id == 4) ? 45600 : 28800; // 0.95 s on F5, 0.60 s on others
        std::vector<float> audio(nCap, 0.0f);
        std::vector<double> fCrankHz(nCap, 0.0);
        std::vector<double> rpmTrace(nCap, 0.0);
        double rpmSum = 0.0;

        for (int i = 0; i < nCap; ++i) {
            float l, r;
            sim.stepAudioFrame48k(c, l, r);
            audio[i] = 0.5f * (l + r);
            double rNow = sim.omega * (60.0 / TWO_PI);
            rpmTrace[i] = rNow;
            fCrankHz[i] = sim.omega / TWO_PI;
            rpmSum += rNow;
        }

        const double meanRpm = rpmSum / static_cast<double>(nCap);
        const auto& st = sim.cfg.starter;
        const double primOrder = (id == 5) ? (2.0 * static_cast<double>(st.commOrder))
                               : (id == 7) ? static_cast<double>(st.commOrder)
                                           : static_cast<double>(st.stage1MeshOrder);
        const double secOrder  = static_cast<double>(st.ringMeshOrder);

        std::vector<double> fPrim(nCap), fSec(nCap);
        for (int i = 0; i < nCap; ++i) {
            fPrim[i] = fCrankHz[i] * primOrder;
            fSec[i]  = fCrankHz[i] * secOrder;
        }

        double primSnr = coherentOrderSnrDb(audio, fPrim);
        double secSnr  = coherentOrderSnrDb(audio, fSec);
        double bestSnr = std::max(primSnr, secSnr);
        double centHz  = spectralCentroidHz(audio, 40.0, 10000.0);
        double amDb    = bandAmDepthDb(audio, 350.0f, 4500.0f);

        printf("  F%d %-13s rpm=%5.1f [%3.0f..%3.0f] prim(%.1fx)=%+5.1fdB ring(%.0fx)=%+5.1fdB cent=%4.0fHz AM=%.2fdB\n",
               id + 1, sim.cfg.shortName, meanRpm, rpmMinWin[id], rpmMaxWin[id],
               primOrder, primSnr, secOrder, secSnr, centHz, amDb);

        check(meanRpm >= rpmMinWin[id] && meanRpm <= rpmMaxWin[id], "Cold cranking RPM within OEM window");
        check(bestSnr >= 6.0, "Coherent tracked OEM starter order SNR must be >= +6.0 dB");
        check(centHz >= 1100.0 && centHz <= 4500.0, "m2 cranking spectral centroid must be in [1100, 4500] Hz");
        check(amDb >= ((id == 7) ? 2.0 : 3.5), "Compression cadence AM depth (350-4500 Hz) threshold");

        // F5 RE 650: 270 / 450 deg uneven compression gap ratio
        if (id == 4) {
            // Downsample RPM trace to 1 ms (48-sample) bins and detect local TDC compression minima
            std::vector<double> rpmMs(nCap / 48, 0.0);
            for (size_t k = 0; k < rpmMs.size(); ++k) {
                double s = 0.0;
                for (int j = 0; j < 48; ++j) s += rpmTrace[k * 48 + j];
                rpmMs[k] = s / 48.0;
            }
            // Light 7 ms triangular smooth to suppress tiny high-freq noise
            std::vector<double> sm = rpmMs;
            for (size_t k = 3; k + 3 < rpmMs.size(); ++k) {
                sm[k] = (rpmMs[k-3] + 2*rpmMs[k-2] + 3*rpmMs[k-1] + 4*rpmMs[k] + 3*rpmMs[k+1] + 2*rpmMs[k+2] + rpmMs[k+3]) / 16.0;
            }
            double p10Rpm = percentile(sm, 0.10);
            double troughThresh = meanRpm - 0.58 * (meanRpm - p10Rpm);
            std::vector<int> minima;
            for (int k = 15; k + 15 < static_cast<int>(sm.size()); ++k) {
                if (sm[k] >= troughThresh) continue; // Genuine compression TDC troughs lug deeply below mean RPM
                bool isMin = true;
                for (int d = -20; d <= 20; ++d) {
                    if (d != 0 && sm[k + d] < sm[k]) { isMin = false; break; }
                }
                if (isMin && (minima.empty() || (k - minima.back()) >= 95)) {
                    minima.push_back(k);
                }
            }
            double ratioMean = 0.0;
            int ratioCnt = 0;
            for (size_t m = 0; m + 2 < minima.size(); ++m) {
                double g1 = static_cast<double>(minima[m + 1] - minima[m]);
                double g2 = static_cast<double>(minima[m + 2] - minima[m + 1]);
                double sh = std::min(g1, g2);
                double lg = std::max(g1, g2);
                ratioMean += sh / (sh + lg);
                ++ratioCnt;
            }
            double gapRatio = (ratioCnt > 0) ? (ratioMean / static_cast<double>(ratioCnt)) : 0.0;
            printf("    [F5 270/450] detected %zu TDC minima, short/(short+long)=%.3f (ideal 0.375, req [0.32..0.43])\n",
                   minima.size(), gapRatio);
            check(ratioCnt >= 2 && gapRatio >= 0.32 && gapRatio <= 0.43, "F5 270/450 deg compression gap asymmetry");
        }

        // F6 Splendor: 0.5x single-cylinder lug swing (zero flat-top clamping)
        if (id == 5) {
            double p05 = percentile(rpmTrace, 0.05);
            double p95 = percentile(rpmTrace, 0.95);
            double swingFrac = (p95 - p05) / std::max(meanRpm, 1.0);
            printf("    [F6 0.5x LUG] p05=%.1f p95=%.1f mean=%.1f swing=%.3f (req >= 0.180)\n",
                   p05, p95, meanRpm, swingFrac);
            check(swingFrac >= 0.18, "F6 Splendor 0.5x single-cylinder compression lug swing >= 0.18");
        }
    }

    // ========================================================================
    // GATE 3: Overrunning-Clutch / Sprag Freewheel Spin-Down & Catch Transition
    // ========================================================================
    printf("\n=== GATE 3: Catch Transition & Freewheel Spin-Down Tail (F1-F8) ===\n");
    for (int id = 0; id < 8; ++id) {
        EngineId eid = static_cast<EngineId>(id);

        // Part A: Live Cold-Start Catch & Transition
        sim.selectEngine(eid, false);
        SimControls c{};
        c.engineId = eid;
        c.simMode = SimMode::FreeRev;
        c.micPos = MicPosition::EngineBayITB;
        c.exhMode = ExhaustValveMode::ForceOpen;
        c.ignitionOn = true;
        c.starterHeld = true;

        float prevL = 0.0f, prevR = 0.0f, maxStepA = 0.0f;
        int nansA = 0;
        int catchFrame = -1;
        for (int i = 0; i < 96000; ++i) {
            float l, r;
            sim.stepAudioFrame48k(c, l, r);
            if (!std::isfinite(l + r)) ++nansA;
            if (i > 0) maxStepA = std::max({ maxStepA, std::abs(l - prevL), std::abs(r - prevR) });
            prevL = l; prevR = r;
            if (sim.rpmRevSmooth >= 0.75 * sim.cfg.idleRpm) {
                catchFrame = i;
                break;
            }
        }
        c.starterHeld = false;
        for (int i = 0; i < 19200; ++i) { // 0.40 s post-catch
            float l, r;
            sim.stepAudioFrame48k(c, l, r);
            if (!std::isfinite(l + r)) ++nansA;
            maxStepA = std::max({ maxStepA, std::abs(l - prevL), std::abs(r - prevR) });
            prevL = l; prevR = r;
        }
        double catchSec = (catchFrame >= 0) ? (catchFrame / FS) : 9.99;
        double postRpm = sim.omega * (60.0 / TWO_PI);

        // Part B: Unmasked Key-Off Spin-Down Tail & Auto-Deactivation
        sim.selectEngine(eid, false);
        c.ignitionOn = false;
        c.starterHeld = true;
        for (int i = 0; i < 14400; ++i) { float l, r; sim.stepAudioFrame48k(c, l, r); prevL = l; prevR = r; } // 0.30 s crank

        double arm0 = sim.starterArmOmega;
        c.starterHeld = false;
        const int nTail = 31200; // 0.65 s
        std::vector<float> tail(nTail, 0.0f);
        double armAt20ms = 0.0, armAt550ms = 0.0;
        double prevArm = arm0;
        bool monotonic = true;
        float maxStepB = 0.0f;
        int nansB = 0;
        for (int i = 0; i < nTail; ++i) {
            float l, r;
            sim.stepAudioFrame48k(c, l, r);
            if (!std::isfinite(l + r)) ++nansB;
            maxStepB = std::max({ maxStepB, std::abs(l - prevL), std::abs(r - prevR) });
            prevL = l; prevR = r;
            tail[i] = 0.5f * (l + r);
            if (sim.starterArmOmega > prevArm + 1e-3) monotonic = false;
            prevArm = sim.starterArmOmega;
            if (i == 960)   armAt20ms  = sim.starterArmOmega;
            if (i == 26400) armAt550ms = sim.starterArmOmega;
        }
        bool activeAt650ms = sim.starter.isActive();

        std::vector<float> earlyTail(tail.begin() + 480, tail.begin() + 1920);     // [10..40 ms]
        std::vector<float> lateTail(tail.begin() + 21600, tail.begin() + 28800);   // [450..600 ms]
        double earlyRms = bandRms(earlyTail, 400.0, 6000.0);
        double lateRms  = bandRms(lateTail,  400.0, 6000.0);
        double decayDb  = toDb(earlyRms / std::max(lateRms, 1e-12));

        printf("  F%d %-13s catch=%.3fs postRpm=%4.0f | arm0=%5.0f ->20ms=%.2f ->550ms=%.3f | tail=%.5f decay=%.1fdB active650=%d step=%.4f\n",
               id + 1, sim.cfg.shortName, catchSec, postRpm, arm0,
               armAt20ms / std::max(arm0, 1.0), armAt550ms / std::max(arm0, 1.0),
               earlyRms, decayDb, int(activeAt650ms), std::max(maxStepA, maxStepB));

        check(catchFrame >= 0 && catchSec < 1.60, "Cold-start catch time < 1.60 s");
        check(postRpm >= 0.65 * sim.cfg.idleRpm, "Post-catch engine RPM remains >= 0.65 * idleRpm");
        check(maxStepA < 0.14f && nansA == 0, "Cold-start catch zero clicks / NaNs");
        check(monotonic, "Armature coast-down must be smooth and monotonic");
        check(arm0 > 50.0 && armAt20ms > 0.15 * arm0, "Armature speed at t_rel+20ms > 15% (no 2.6ms cliff)");
        check(armAt550ms < 0.05 * arm0, "Armature speed at t_rel+550ms < 5%");
        check(earlyRms > 1e-4, "Non-zero post-release spin-down audio tail [10..40ms]");
        check(decayDb >= 15.0, "Post-release spin-down audio decays >= 15 dB by [450..600ms]");
        check(!activeAt650ms, "StarterAcoustics auto-deactivates (isActive()==false) by t_rel+650ms");
        check(maxStepB < 0.14f && nansB == 0, "Key-off spin-down zero clicks / NaNs");
    }

    // ========================================================================
    // GATE 4: Weak-Battery (charge=0.25) Droop & Seized-Engine Solenoid Lockout
    // ========================================================================
    printf("\n=== GATE 4: Weak-Battery Droop (SOC=0.25) & Seized-Engine Lockout (F1-F8) ===\n");
    for (int id = 0; id < 8; ++id) {
        EngineId eid = static_cast<EngineId>(id);
        auto runCrankSoc = [&](double soc, double& outMeanRpm, double& outPeakHz) {
            sim.selectEngine(eid, false);
            sim.health.charge = soc;
            SimControls c{};
            c.engineId = eid;
            c.simMode = SimMode::FreeRev;
            c.micPos = MicPosition::EngineBayITB;
            c.exhMode = ExhaustValveMode::ForceOpen;
            c.ignitionOn = false;
            c.starterHeld = true;

            // 0.50 s total (24,000 frames), analyze steady window [120..480 ms] (5,760..23,040)
            std::vector<float> steady;
            steady.reserve(17280);
            double rpmSum = 0.0;
            for (int i = 0; i < 24000; ++i) {
                float l, r;
                sim.stepAudioFrame48k(c, l, r);
                if (i >= 5760 && i < 23040) {
                    steady.push_back(0.5f * (l + r));
                    rpmSum += sim.omega * (60.0 / TWO_PI);
                }
            }
            outMeanRpm = rpmSum / 17280.0;
            const auto& st = sim.cfg.starter;
            const double primOrder = (id == 5) ? (2.0 * static_cast<double>(st.commOrder))
                                   : (id == 7) ? static_cast<double>(st.commOrder)
                                               : static_cast<double>(st.stage1MeshOrder);
            double fExp = (outMeanRpm / 60.0) * primOrder;
            outPeakHz = bandPeakFreqHz(steady, std::max(120.0, fExp * 0.78), std::min(7400.0, fExp * 1.22));
        };

        double rpm100 = 0.0, f100 = 0.0;
        double rpm25  = 0.0, f25  = 0.0;
        runCrankSoc(1.00, rpm100, f100);
        runCrankSoc(0.25, rpm25,  f25);

        // Part B: Seized-Engine Lockout
        sim.selectEngine(eid, false);
        sim.health.failure = MechanicalHealth::Failure::Seized;
        SimControls cs{};
        cs.engineId = eid;
        cs.simMode = SimMode::FreeRev;
        cs.micPos = MicPosition::EngineBayITB;
        cs.exhMode = ExhaustValveMode::ForceOpen;
        cs.ignitionOn = false;
        cs.starterHeld = true;

        std::vector<float> seizedBuf(12000, 0.0f); // 0.25 s
        bool omegaZeroAll = true, armZeroAll = true;
        float prevL = 0.0f, prevR = 0.0f, maxStepS = 0.0f;
        int nansS = 0;
        for (int i = 0; i < 12000; ++i) {
            float l, r;
            sim.stepAudioFrame48k(cs, l, r);
            if (!std::isfinite(l + r)) ++nansS;
            if (i > 0) maxStepS = std::max({ maxStepS, std::abs(l - prevL), std::abs(r - prevR) });
            prevL = l; prevR = r;
            seizedBuf[i] = 0.5f * (l + r);
            if (sim.omega != 0.0) omegaZeroAll = false;
            if (sim.starterArmOmega != 0.0) armZeroAll = false;
        }

        std::vector<float> seizedOnset(seizedBuf.begin(), seizedBuf.begin() + 2160);     // [0..45 ms]
        std::vector<float> seizedLate(seizedBuf.begin() + 6720, seizedBuf.begin() + 11520); // [140..240 ms]
        double seizedPeakRms = peakWindowRms(seizedOnset, 96);
        double seizedLateRms = rmsVec(seizedLate);

        printf("  F%d %-13s SOC1.0=%5.1frpm(%4.0fHz) SOC0.25=%5.1frpm(%4.0fHz) droop=%5.1f%% | seized click=%.5f late=%.6f lock=%d/%d\n",
               id + 1, sim.cfg.shortName, rpm100, f100, rpm25, f25,
               100.0 * (1.0 - rpm25 / std::max(rpm100, 1.0)),
               seizedPeakRms, seizedLateRms, int(omegaZeroAll), int(armZeroAll));

        check(rpm25 <= 0.90 * rpm100 && rpm25 >= 0.55 * rpm100, "Weak battery SOC=0.25 RPM droop in [10%, 45%]");
        check(f25 < 0.91 * f100, "Weak battery SOC=0.25 acoustic frequency drops proportionally (< 0.91 * f100)");
        check(omegaZeroAll && armZeroAll, "Seized engine locks omega==0 and starterArmOmega==0 on every frame");
        double clickMin = sim.cfg.isMotorcycle ? 3e-5 : 3e-4;
        check(seizedPeakRms > clickMin, "Seized engine fires authentic solenoid click / relay tick");
        check(seizedLateRms < 0.08 * seizedPeakRms, "Seized engine click decays cleanly to silence (zero continuous whir)");
        check(maxStepS < 0.14f && nansS == 0, "Seized engine solenoid click zero glitches / NaNs");
    }

    // ========================================================================
    // GATE 5: 0.00% Running-Engine CPU Early-Out Verification
    // ========================================================================
    printf("\n=== GATE 5: 0.00%% Running-Engine CPU Early-Out Verification ===\n");
    for (auto [eid, rpmHold] : { std::pair{ EngineId::DodgeHellcat_62V8, 5900.0 },
                                 std::pair{ EngineId::LamborghiniAventador_SVJ, 8500.0 } }) {
        sim.selectEngine(eid, true);
        SimControls c{};
        c.engineId = eid;
        c.simMode = SimMode::DynoHold;
        c.dynoHoldRpm = rpmHold;
        c.throttle = 1.0;
        c.starterHeld = false;
        c.micPos = MicPosition::RearExhaust;

        bool anyActive = false;
        for (int i = 0; i < 96000; ++i) { // 2.0 s WOT
            float l, r;
            sim.stepAudioFrame48k(c, l, r);
            if (sim.starter.isActive()) anyActive = true;
        }
        printf("  %-13s @ %.0f RPM WOT (2.0s): starter.isActive() ever true = %d\n",
               sim.cfg.shortName, rpmHold, int(anyActive));
        check(!anyActive, "StarterAcoustics must remain inactive on 100% of warm running WOT frames");
    }

#if defined(_WIN32)
    // High-resolution QPC benchmark on pinned P-Core 0 (min of 3 runs eliminates OS scheduling jitter)
    sim.selectEngine(EngineId::LamborghiniAventador_SVJ, true);
    const StarterSpec stBench = sim.cfg.starter;
    float sink = 0.0f;
    bool allZero = true;
    double bestEarlyPct = 1e9;
    for (int trial = 0; trial < 3; ++trial) {
        double t0 = qpcSeconds();
        for (int i = 0; i < 16 * 48000; ++i) {
            StarterAudioOut o = sim.starter.step48k(stBench, 890.0, 0.0, false, false, false, 0.0f, 0.0f, false, false);
            if (o.airL != 0.0f || o.airR != 0.0f || o.structL != 0.0f || o.structR != 0.0f) allZero = false;
            sink += o.airL;
            asm volatile("" : "+x"(sink) : : "memory");
        }
        double t1 = qpcSeconds();
        bestEarlyPct = std::min(bestEarlyPct, 100.0 * (t1 - t0) / 16.0);
    }

    double armCrank = 279.0 * (TWO_PI / 60.0) * static_cast<double>(stBench.totalRatio);
    double bestActivePct = 1e9;
    for (int trial = 0; trial < 3; ++trial) {
        sim.starter.reset(stBench);
        double t2 = qpcSeconds();
        for (int i = 0; i < 4 * 48000; ++i) {
            StarterAudioOut o = sim.starter.step48k(stBench, 29.2, armCrank, true, true, false, 0.72f, 0.55f, (i == 0), false);
            sink += o.airL + o.structL;
            asm volatile("" : "+x"(sink) : : "memory");
        }
        double t3 = qpcSeconds();
        bestActivePct = std::min(bestActivePct, 100.0 * (t3 - t2) / 4.0);
    }
    volatile float keepSink = sink;
    (void)keepSink;

    printf("  [CPU] Early-out (16s / 768k calls, min-of-3 QPC): %.4f%% of 1 core (allZero=%d, req <0.02%%)\n",
           bestEarlyPct, int(allZero));
    printf("  [CPU] Active crank (4s / 192k calls, min-of-3 QPC): %.4f%% of 1 core (req <0.35%%)\n",
           bestActivePct);
    check(allZero, "Running-engine early-out must return exact {0,0,0,0}");
    check(bestEarlyPct < 0.02, "Running-engine early-out CPU must be < 0.02% of 1 core");
    check(bestActivePct < 0.35, "Active cranking CPU must be < 0.35% of 1 core");
#endif

    printf("\nstarter_test failures=%d\n", failures);
    return failures != 0;
}
