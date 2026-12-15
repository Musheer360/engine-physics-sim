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

static bool validateOneEngine(EngineId id, bool highBoost = false) {
    GT3EngineSimulator sim(id);
    const auto& cfg = sim.cfg;
    printf("===========================================================================\n");
    printf("  ENGINE: %s %s\n", cfg.fullName, highBoost ? (cfg.hasTurbo ? "[STAGE-2]" : "[REDEYE]") : "[STOCK SPEC]");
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

    bool pass = true;
    // 1. Idle test (2.5 sec)
    auto t0 = std::chrono::steady_clock::now();
    bool nanFound = false;
    auto frame = [&](const SimControls& controls,float& l,float& r) {
        sim.stepAudioFrame48k(controls,l,r);
        if (!std::isfinite(l+r+sim.omega+sim.vehicleSpeed+sim.brakeTorqueSmooth+sim.peakPSmoothBar+
            sim.chargePipeP+sim.turboBoostPa+sim.health.oilC+sim.health.headC+sim.health.clutchC+
            sim.avgExhTempK+sim.veSmooth+sim.afrSmooth)) nanFound=true;
        for(int i=0;i<cfg.numCylinders;++i)
            if (!std::isfinite(sim.cyl[i].P+sim.cyl[i].T+sim.cyl[i].m)) nanFound=true;
    };
    double idleRms = 0.0, idleMean=0, idleLo=1e6,idleHi=0;
    for (int s = 0; s < 48000 * 2 + 24000; ++s) {
        float l, r;
        frame(ctrl, l, r);
        if (s >= 48000 * 2) {
            idleRms += 0.5 * (l * l + r * r);
            idleMean+=sim.omega*60/TWO_PI/24000;
            idleLo=std::min(idleLo,sim.rpmIdleSmooth);
            idleHi=std::max(idleHi,sim.rpmIdleSmooth);
        }
    }
    double idleElapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    idleRms = std::sqrt(idleRms / 24000.0);
    printf("  [IDLE] Mean: %6.1f rpm (target %.0f, filtered span %.1f) | MAP: %5.1f kPa | AudioRMS: %.3f | CPU: %.1f%% of 1 core | NaN: %s\n",
           idleMean, cfg.idleRpm, idleHi-idleLo, sim.manifoldPressSmoothKpa, idleRms,
           100.0 * idleElapsed / 2.5, nanFound ? "FAIL" : "NONE");

    pass &= std::abs(idleMean-cfg.idleRpm)<0.12*cfg.idleRpm && idleHi-idleLo<cfg.idleRpm*0.20 && idleRms>1e-5;
    // 2. WOT Steady-State Dyno Curve vs Factory Spec
    ctrl.simMode = SimMode::DynoHold;
    ctrl.throttle = 1.0;
    ctrl.exhMode = ExhaustValveMode::ForceOpen;

    if (highBoost) printf("  [DYNO] rpm | Nm | PS | VE | boost | Pmax | EGT | AFR | measured rpm\n");
    else printf("  [DYNO] %-6s | %-15s (%-6s) | %-7s (%-6s) | %-6s | %-6s | %-6s | %-5s\n",
           "RPM", "Sim Nm", "Ref Nm", "Sim PS", "Ref PS", "VE%", "Boost", "Pmax", "ExhC");
    printf("         -------+--------------------------+-----------------+--------+--------+--------+------\n");

    std::vector<float> fftSamples;
    fftSamples.reserve(8192);
    double fftTestRpm = cfg.factoryDynoRef[cfg.factoryDynoRef.size() - 2].rpm;
    double errSqSum = 0.0;
    int errCnt = 0;

    double peakT=0, peakPS=0, tRpm=0, pRpm=0, psSq=0, vmax=0, legacySq=0;
    double lastRpm=0,lastPower=0;
    int legacyN=0;
    auto points = cfg.factoryDynoRef;
    if (highBoost) points.push_back({sim.effectiveRedlineRpm(ctrl),0,0});
    for (const auto& ref : points) {
        ctrl.dynoHoldRpm = ref.rpm;
        sim.omega = ref.rpm * TWO_PI / 60.0;
        sim.dynoPidInt = std::max(0.,sim.brakeTorqueSmooth);
        if (cfg.hasTurbo) sim.turboRpm = std::clamp(22000.0 + (ref.rpm - 1500.0) * 28.0, 22000.0, 128000.0);

        double sumT = 0.0, sumW = 0.0, sumRPM=0;
        int cnt = 0;
        for (int s = 0; s < 60000; ++s) {
            float l, r;
            frame(ctrl, l, r);
            if (s >= 42000) {
                sumT += sim.brakeTorqueSmooth;
                sumW += sim.powerSmoothW;
                sumRPM += sim.omega*60/TWO_PI;
                cnt++;
                if (std::abs(ref.rpm - fftTestRpm) < 1.0 && fftSamples.size() < 8192) {
                    fftSamples.push_back(l);
                }
            }
        }
        double simNm = sumT / cnt;
        double simPS = (sumW / cnt) / 735.49875;
        double pctErr = 100.0 * (simNm - ref.torqueNm) / std::max(ref.torqueNm, 1.0);
        double actual = sumRPM/cnt;
        if (simNm>peakT) { peakT=simNm; tRpm=actual; }
        if (simPS>peakPS) { peakPS=simPS; pRpm=actual; }
        if (!highBoost) {
            errSqSum += pctErr * pctErr;
            double pErr=100*(simPS/ref.powerPS-1);
            psSq += pErr*pErr;
            ++errCnt;
            if (ref.rpm>=2000 && !(cfg.hasTurbo && ref.rpm==6800)) { legacySq+=pctErr*pctErr; ++legacyN; }
        }
        // Interpolate measured crank power at 10 rpm intervals and
        // compare the wheel power with flat-road load in every gear.
        for (double r=lastRpm; r>0 && actual>lastRpm && r<=std::min(actual,sim.effectiveRedlineRpm(ctrl)); r+=10) {
            double available=std::lerp(lastPower,simPS,(r-lastRpm)/(actual-lastRpm));
            for (int g=1;g<=cfg.numGears;g++) {
                double v=r*TWO_PI/60*cfg.rearTireRadius/(cfg.gearRatios[g]*cfg.finalDriveStd);
                double roadW=v*(cfg.rollingResist*cfg.vehicleMassKg*sim.env.gravity+0.5*sim.env.airDensityKgM3()*cfg.aeroCdA*v*v);
                if (roadW <= available*735.49875*cfg.drivetrainEff) vmax=std::max(vmax,v*3.6);
            }
        }
        lastRpm=actual; lastPower=simPS;
        if (highBoost) printf("         %6.0f | %7.1f Nm | %6.1f PS | %5.1f%% | %+5.2fb | %5.1fb | %4.0fC | AFR %.2f | actual %.0f rpm\n",
               ref.rpm, simNm, simPS, sim.veSmooth, sim.turboBoostPa*1e-5, sim.peakPSmoothBar, sim.avgExhTempK-273.15,sim.afrSmooth,actual);
        else printf("         %6.0f | %7.1f  (%6.1f) %5.1f%% | %6.1f  (%6.1f) | %5.1f%% | %+5.2fb | %5.1fb | %4.0fC | AFR %.2f | actual %.0f rpm\n",
               ref.rpm, simNm, ref.torqueNm, pctErr, simPS, ref.powerPS,
               sim.veSmooth, sim.turboBoostPa * 1e-5, sim.peakPSmoothBar, sim.avgExhTempK - 273.15,sim.afrSmooth,actual);
        pass &= std::abs(actual-ref.rpm)<0.06*ref.rpm && simNm>0 && !sim.health.locked();
    }
    if (cfg.speedGovernorKmh>0) vmax=std::min(vmax,cfg.speedGovernorKmh);
    printf("  [PEAK] %.1f Nm at %.0f rpm, %.1f PS at %.0f rpm | power-balance Vmax estimate %.1f km/h\n",peakT,tRpm,peakPS,pRpm,vmax);
    if (!highBoost) {
        double tRms=std::sqrt(errSqSum/errCnt), pRms=std::sqrt(psSq/errCnt);
        printf("  [CURVE MATCH] vs stock reference points: torque %.2f%%, power %.2f%% RMS | 2k+ subset %.2f%%\n",tRms,pRms,std::sqrt(legacySq/legacyN));
        pass &= tRms<12 && pRms<14;
    } else printf("  [CURVE MATCH] No independent tuned curve.\n");

    // 2b. Neutral Redline-Drop Survival & Settling Check
    {
        sim.reset(true);
        SimControls dctrl{}; dctrl.engineId = id; dctrl.simMode = SimMode::FreeRev;
        dctrl.highBoostMode=highBoost; dctrl.ignitionOn = true; dctrl.exhMode = ExhaustValveMode::ForceOpen; dctrl.throttle = 1.0;
        double pkDrop=0;
        for (int s=0;s<48000*3/2;++s) {
            float l,r;
            frame(dctrl,l,r);
            pkDrop=std::max(pkDrop,sim.omega*60/TWO_PI);
        }
        double liftRpm=sim.omega*60/TWO_PI;
        dctrl.throttle = 0.0;
        double mnDrop = 1e9;
        for (int s = 0; s < 48000 * 6; ++s) {
            float l, r; frame(dctrl, l, r);
            mnDrop = std::min(mnDrop, sim.omega * 60.0 / TWO_PI);
        }
        bool recovered=mnDrop>120 && std::abs(sim.omega*60/TWO_PI-cfg.idleRpm)<cfg.idleRpm*0.25 &&
            pkDrop>0.95*sim.effectiveRedlineRpm(dctrl) && !sim.health.locked() && !sim.dfcoActive;
        pass &= recovered;
        printf("  [REDLINE DROP] Peak %.0f -> Lift %.0f -> Min %.0f -> Settled %.0f RPM (Target %.0f) | %s\n",
               pkDrop, liftRpm, mnDrop, sim.omega * 60.0 / TWO_PI, cfg.idleRpm,
               recovered ? "PASS" : "FAIL");

        // 2c. Real-World 1:1 On-Road Clutch Launch + Manual Gear-Shift 0-100 km/h Benchmark!
        sim.reset(true);
        SimControls rctrl{}; rctrl.engineId = id; rctrl.simMode = SimMode::RoadManual;
        rctrl.highBoostMode=highBoost; rctrl.ignitionOn = true; rctrl.exhMode = ExhaustValveMode::ForceOpen;
        rctrl.gear = 1; rctrl.clutch = 1.0; rctrl.throttle = 0.75;
        // Build launch RPM (50% of nominal redline, 66% for turbo/AWD-ISR Thrust Mode launch control) with clutch open.
        double launchRpm = cfg.redlineRpm * ((cfg.hasTurbo || cfg.numGears == 7) ? 0.66 : 0.50);
        for (int s = 0; s < 32000; ++s) {
            float l, r; frame(rctrl, l, r);
            if (!cfg.hasTurbo && sim.omega * 60.0 / TWO_PI >= launchRpm) break;
            if (cfg.hasTurbo && sim.omega * 60.0 / TWO_PI >= launchRpm) rctrl.throttle = 0.55;
            else rctrl.throttle = 0.90;
        }
        rctrl.throttle = 1.0;
        double t0to100 = -1.0;
        double maxSpeedKmh = 0.0;
        double shiftPause = 0.0;
        double shiftCooldown = 0.0;
        int nextGear = 1;
        double launchSlipSec = (cfg.hasTurbo || cfg.numGears == 7) ? 0.24 : 0.45;
        for (int s = 0; s < 48000 * 16; ++s) { // up to 16 sec road pull
            double tSec = s / 48000.0;
            if (shiftCooldown > 0.0) shiftCooldown -= (1.0 / 48000.0);
            // Smooth progressive clutch launch slip
            if (shiftPause > 0.0) {
                rctrl.clutch = 1.0;
                rctrl.throttle = 0.0;
                shiftPause -= (1.0 / 48000.0);
                if (shiftPause <= 0.0) {
                    rctrl.gear = nextGear;
                    rctrl.clutch = 0.0;
                    rctrl.throttle = 1.0;
                    shiftCooldown = 0.45;
                }
            } else {
                rctrl.clutch = std::max(0.0, 1.0 - tSec / launchSlipSec);
                rctrl.throttle = 1.0;
                double curRpm = sim.omega * 60.0 / TWO_PI;
                double shiftFrac = cfg.hasTurbo ? 0.955 : 0.992;
                if (shiftCooldown <= 0.0 && sim.clutchActual < 0.10 &&
                    curRpm >= sim.effectiveRedlineRpm(rctrl) * shiftFrac && rctrl.gear < cfg.numGears) {
                    nextGear = rctrl.gear + 1;
                    shiftPause = cfg.hasTurbo ? 0.12 : 0.18; // realistic brisk manual clutch shift!
                }
            }
            float l, r; frame(rctrl, l, r);
            double kmh = sim.vehicleSpeed * 3.6;
            maxSpeedKmh = std::max(maxSpeedKmh, kmh);
            double targetKmh = (cfg.displacementTotal < 0.0002) ? 60.0 : 100.0;
            if (t0to100 < 0.0 && kmh >= targetKmh) { t0to100 = tSec; break; }
        }
        pass &= t0to100>0 && !sim.health.locked() && !sim.health.failedGear;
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
    printf("\n  [RESULT] %s | NaN/Inf: %s\n\n",pass&&!nanFound?"PASS":"FAIL",nanFound?"YES":"NONE");
    return pass&&!nanFound;
}

int main(int argc, char** argv) {
    bool ok=true;
    int only = (argc > 1) ? std::atoi(argv[1]) : -1;
    auto run = [&](EngineId id, bool hb) {
        if (only >= 0 && static_cast<int>(id) != only) return;
        ok &= validateOneEngine(id, hb);
    };
    run(EngineId::PorscheGT3_992, false);
    run(EngineId::ToyotaSupra_2JZ, false);
    run(EngineId::ToyotaSupra_2JZ, true);
    run(EngineId::SuzukiHayabusa_G3, false);
    run(EngineId::MarutiSwift_K12N, false);
    run(EngineId::RoyalEnfield_650, false);
    run(EngineId::HeroSplendor_100, false);
    run(EngineId::DodgeHellcat_62V8, false);
    run(EngineId::DodgeHellcat_62V8, true);
    run(EngineId::LamborghiniAventador_SVJ, false);
    return !ok;
}
