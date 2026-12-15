#include "../src/engine_physics.h"
#include <cstdio>
#include <cstdlib>
#include <memory>

using namespace gt3;
int main(int argc, char** argv) {
    int failures = 0;
    for (int index = 0; index < 8; ++index) {
        if (argc > 1 && index != std::atoi(argv[1])) continue;
        auto id = EngineId(index);
        auto engine = std::make_unique<GT3EngineSimulator>(id);
        auto& s = *engine;
        SimControls c;
        c.engineId = id;
        c.simMode = SimMode::AutoDrive;
        c.triggerAutoDrive = true;
        unsigned phases = 0;
        int up = 0, down = 0, hold = 0, gear = 0, cuts = 0, stalls = 0;
        double peak = 0, lo = 1e6, hi = 0, downRpm = 0, throttleTravel = 0, lastPedal = 0;
        double neutralRevPeak = 0, postRevEndRpm = 1e6, drivePeakRpm = 0;
        bool ok = true;
        int i = 0;
        for (; i < 200 * 48000; ++i) {
            float l,r;
            s.stepAudioFrame48k(c,l,r);
            c.triggerAutoDrive = false;
            auto p = s.autoDrivePhase;
            phases |= 1u << int(p);
            const double rpm = s.omega * 60 / TWO_PI;
            if (i == 0 && rpm > 0.01) ok = false;
            if (!std::isfinite(rpm + l + r + s.vehicleSpeed)) { ok = false; break; }
            if (p >= AutoDrivePhase::WarmIdle && rpm < 120) ++stalls;
            if (s.revLimiterCut) ++cuts;
            if (p == AutoDrivePhase::NeutralRev) neutralRevPeak = std::max(neutralRevPeak, rpm);
            if (p == AutoDrivePhase::PostRevIdle) postRevEndRpm = rpm;
            if (p == AutoDrivePhase::Accelerating) drivePeakRpm = std::max(drivePeakRpm, rpm);
            peak = std::max(peak,3.6*s.vehicleSpeed);
            if (s.autoGear != gear) {
                if (gear && s.autoGear > gear) ++up;
                if (s.autoGear && s.autoGear < gear) ++down;
                if (std::abs(gear-s.autoGear) > 1) ok = false;
                gear = s.autoGear;
            }
            if (p == AutoDrivePhase::ShiftDown || p == AutoDrivePhase::Braking)
                downRpm = std::max(downRpm, rpm);
            if (p == AutoDrivePhase::TopGearHold) {
                if (gear != s.cfg.numGears) ok = false;
                if (hold++) throttleTravel += std::abs(lastPedal - s.autoThrottle);
                lastPedal = s.autoThrottle;
                lo = std::min(lo,s.vehicleSpeed*3.6);
                hi = std::max(hi,s.vehicleSpeed*3.6);
            }
            if (s.autoDriveCompleted) break;
        }
        // Must traverse all 15 phases (0..14 = 0x7fff), rev hard in neutral (>=80% redline),
        // settle back near idle before launching, push near redline (>=94% redline) in gears,
        // and reach strong high-speed top-gear pull cleanly with zero stalls & zero limiter cuts!
        constexpr double minVmaxKmh[8] = { 300.0, 255.0, 294.0, 155.0, 160.0, 76.0, 305.0, 330.0 };
        ok &= phases == 32767 && stalls == 0 && cuts==0 && hi-lo<2.5 && throttleTravel<1.5 && !s.health.locked() && !s.health.burned && !s.health.snapped && s.autoDriveCompleted && !gear &&
            s.vehicleSpeed == 0 && up == s.cfg.numGears-1 && up == down &&
            std::abs(hold - 192000) <= 1 && downRpm <= s.cfg.redlineRpm &&
            neutralRevPeak >= s.cfg.redlineRpm * 0.80 && postRevEndRpm <= s.cfg.idleRpm * 1.40 &&
            drivePeakRpm >= s.cfg.redlineRpm * 0.94 && peak >= minVmaxKmh[index];
        printf("F%d %s t=%.2fs phases=%x stalls=%d cut=%.3fs nRev=%.0f postIdle=%.0f driveMax=%.0f up/down=%d/%d peak=%.1f hold=%.4fs spread=%.2f km/h pedalTravel=%.3f downMax=%.0f end=%.1fkm/h G%d %.0frpm\n",
            index+1,ok?"PASS":"FAIL",i/48000.,phases,stalls,cuts/48000.,neutralRevPeak,postRevEndRpm,drivePeakRpm,up,down,peak,hold/48000.,hi-lo,throttleTravel,downRpm,s.vehicleSpeed*3.6,gear,s.omega*60/TWO_PI);
        fflush(stdout);
        if (!ok) ++failures;
    }
    return failures;
}
