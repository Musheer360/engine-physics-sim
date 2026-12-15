#include "../src/engine_physics.h"
#include <cstdio>
#include <memory>

using namespace gt3;

int main() {
    auto state=std::make_unique<GT3EngineSimulator>();
    auto& s=*state;
    int errors=0;
    for(int i=0;i<7;++i) {
        SimControls c;
        c.engineId=EngineId(i);
        s.selectEngine(c.engineId,false);
        const auto& a=s.cfg;
        auto check=[&](bool pass,const char* message) {
            if (!pass && ++errors < 20) printf("FAIL F%d %s\n",i+1,message);
        };
        printf("F%d bore/stroke/rod=%.2f/%.2f/%.1fmm CR=%.2f reciprocating=%.4fkg inertia=%.4fkg.m2\n",
            i+1,1e3*a.bore,1e3*a.stroke,1e3*a.conrodLength,a.compressionRatio,a.massRecip,a.engineInertia);
        printf("  valves I/E mm=%.2f/%.2f lift=%.2f/%.2f timing I=%.0f..%.0f E=%.0f..%.0f VVT=%d plate delay=%.1fms slew=%.1f/s\n",
            1e3*a.intakeValveDiam,1e3*a.exhaustValveDiam,1e3*a.intakeMaxLift,1e3*a.exhaustMaxLift,
            a.baseIVO,a.baseIVC,a.baseEVO,a.baseEVC,int(a.hasVarioCam),1e3*a.throttleDelaySec,a.throttleSlewOpen);
        printf("  runner=%.1fx%.1fmm plenum=%.2fL snorkel=%.1fx%.1fmm primary lengths mm",
            1e3*a.intakeRunnerLen,1e3*a.intakeRunnerDiam,1e3*a.plenumBankVol,1e3*a.snorkelLen,1e3*a.snorkelDiam);
        for(int j=0;j<a.numCylinders;j++) printf(" %.0f",1e3*a.exhPrimaryLen[j]);
        printf(" d=%.1fmm collector=%.1fx%.1fmm muffler=%.2fL cat loss=%.1f tail=%.1fx%.1fmm\n",
            1e3*a.exhPrimaryDiam,1e3*a.exhCollectorLen,1e3*a.exhCollectorDiam,1e3*a.exhMufflerVol,
            a.exhCatResistance,1e3*a.exhTailpipeLen,1e3*a.exhTailpipeDiam);
        printf("  ratios");
        for (int j=1;j<=a.numGears;j++) printf(" %.3f",a.gearRatios[j]);
        printf(" final=%.3f/%.3f mass=%.1fkg CdA=%.4fm2 Crr=%.4f mu=%.2f tire=%.4fm clutch=%.1fNm\n",
            a.finalDriveStd,a.finalDriveAlt,a.vehicleMassKg,a.aeroCdA,a.rollingResist,a.tireMu,a.rearTireRadius,a.maxClutchTorque);
        auto frame=[&] {
            float l,r;
            s.stepAudioFrame48k(c,l,r);
            check(std::isfinite(l+r+s.omega+s.health.headC+s.health.oilC+s.cyl[0].T),"finite state");
        };
        c.ignitionOn=false;
        for(int n=0;n<4800;++n) frame();
        check(std::abs(s.pipes.silencerWallK[0]-s.env.ambientTempK)<0.05,"cold silencer");
        check(!s.omega && !s.health.locked() && !s.health.snapped && !s.health.burned,"engine switch at rest");
        c.ignitionOn=true;
        int catchFrame=-1;
        double peak=0, minCharge=1;
        for (int n=0;n<4*48000;++n) {
            c.starterHeld=catchFrame<0 && n<2*48000;
            frame();
            minCharge=std::min(minCharge,s.health.charge);
            if (catchFrame<0 && s.rpmRevSmooth>0.75*a.idleRpm) catchFrame=n;
            peak=std::max(peak,s.rpmRevSmooth);
        }
        printf("  cold catch=%.3fs peak=%.0f rpm starter=%.2fC batteryMin=%.5f head/oil=%.2f/%.2fC\n",
            catchFrame/48000.,peak,s.health.starterC,minCharge,s.health.headC,s.health.oilC);
        check(catchFrame>0 && s.rpmRevSmooth>0.5*a.idleRpm && minCharge<1 && s.health.headC>20,"cold start");
        s.reset();
        c.throttle=1;
        c.simMode=SimMode::DynoHold;
        c.dynoHoldRpm=a.redlineRpm*0.8;
        s.omega=c.dynoHoldRpm*TWO_PI/60;
        int t10=-1,t90=-1;
        double tgas=0;
        for(int n=0;n<144000;++n) {
            frame();
            if(t10<0 && s.mainThrottleActual>=0.1)t10=n;
            if(t90<0 && s.mainThrottleActual>=0.9)t90=n;
            if(n>=96000)tgas=std::max(tgas,s.cyl[0].T);
        }
        printf("  warm WOT t10/t90=%.1f/%.1fms rpm=%.0f charge/runner=%.1f/%.1fC TgasMax=%.0fK EGT=%.0fC header/collector/silencerWall/gas=%.0f/%.0f/%.0f/%.0fC head/oil=%.1f/%.1fC\n",
            t10/48.,t90/48.,s.rpmRevSmooth,s.turboChargeTempK-273.15,s.pipes.intakeRunners[0].T[0]-273.15,
            tgas,s.avgExhTempK-273.15,s.pipes.exhPrimaries[0].Twall[0]-273.15,
            s.pipes.exhCollectors[0].Twall[9]-273.15,s.pipes.silencerWallK[0]-273.15,s.pipes.mufflerT[0]-273.15,s.health.headC,s.health.oilC);
        check(t10>=0 && t90>t10 && tgas>1000 && tgas<6000 && s.pipes.silencerWallK[0]<s.pipes.mufflerT[0],"plate or temperature");
        c.simMode=SimMode::FreeRev;
        c.throttle=0;
        int cuts=0;
        for(int n=0;n<48000*6;++n) { frame(); cuts+=s.dfcoActive; }
        printf("  DFCO=%.3fs post-lift=%.0frpm",cuts/48000.,s.rpmRevSmooth);
        check(cuts>0 && !s.dfcoActive && s.rpmRevSmooth>0.4*a.idleRpm,"DFCO catch");
        s.reset(false);
        c.simMode=SimMode::RoadManual;
        c.gear=3;
        c.throttle=0.18;
        s.vehicleSpeed=2700*TWO_PI/60*a.rearTireRadius/(a.finalDriveStd*a.gearRatios[3]);
        int lit=0;
        for (int n=0;n<48000;++n) {
            c.clutch=std::max(0.,1.-n/14000.);
            frame();
            lit+=s.cyl[0].combActive;
        }
        double bump=s.rpmRevSmooth, pressure=s.peakPSmoothBar;
        c.gear=0;
        c.clutch=1;
        c.throttle=0;
        for(int n=0;n<48000*2;++n) frame();
        printf(" bump=%.0frpm Pmax=%.1fbar running in neutral=%.0frpm\n",bump,pressure,s.rpmRevSmooth);
        check(s.rpmRevSmooth>500 && s.crankSyncAngleRad>=2*TWO_PI && lit>0 && s.rpmRevSmooth>0.5*a.idleRpm,"bump start");
        fflush(stdout);
    }
    printf("operating point failures=%d\n",errors);
    return errors!=0;
}
