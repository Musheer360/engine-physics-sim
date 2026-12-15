#include "../src/engine_physics.h"
#include <cstdio>
#include <memory>
#include <string>
#ifdef _WIN32
#include "../src/audio_wasapi.h"
#endif

using namespace gt3;
int main(){
    int bad=0;
    auto check=[&](bool ok,const char* tag) {if(!ok && ++bad<20) printf("FAIL %s\n",tag);};
    auto state=std::make_unique<GT3EngineSimulator>();
    auto& s=*state;
    const char* sequence[]={"1-6-2-4-3-5","1-5-3-6-2-4","1-2-4-3","1-3-4-2","1-2","1","1-8-4-3-6-5-7-2","1-12-4-9-2-11-6-7-3-10-5-8"};
    for (int id=0;id<8;++id) {
        s.selectEngine(EngineId(id));
        const auto& cfg=s.cfg;
        double vmin=computeKinematics(cfg,0).volume, vmax=computeKinematics(cfg,PI).volume;
        check(std::abs(vmax/vmin-cfg.compressionRatio)<1e-8,"compression");
        check(std::abs((vmax-vmin)*cfg.numCylinders-cfg.displacementTotal)<1e-10,"displacement");
        std::array<int,MAX_CYLINDERS> indices{0,1,2,3,4,5,6,7,8,9,10,11};
        std::sort(indices.begin(),indices.begin()+cfg.numCylinders,[&](int a,int b){
            return cfg.firingOffsetDeg[a]<cfg.firingOffsetDeg[b];});
        std::string order;
        for(int j=0;j<cfg.numCylinders;++j) {
            int i=indices[j];
            if (j) order+='-';
            order+=std::to_string(cfg.cylNumber[i]);
            double offset=id==4 ? j*270. : j*720./cfg.numCylinders;
            check(std::abs(cfg.firingOffsetDeg[i]-offset)<1e-6,"phase");
            check(cfg.cylBank[i]==0 || cfg.cylBank[i]==1,"bank");
            check(cfg.exhPrimaryLen[i]>0,"header");
        }
        check(order==sequence[id],"firing order");
        check(cfg.baseIVC>cfg.baseIVO && cfg.baseEVC>cfg.baseEVO && cfg.intakeMaxLift>0 &&
              cfg.exhaustMaxLift>0 && cfg.maxClutchTorque>0 && cfg.massRecip>0 && cfg.engineInertia>0 &&
              cfg.aeroCdA>0 && cfg.conrodLength>cfg.crankRadius && cfg.vehicleMassKg>0,"config");
        for(int j=2;j<=cfg.numGears;j++) check(cfg.gearRatios[j]<cfg.gearRatios[j-1],"gear order");
        SimControls c;
        c.engineId=cfg.id;
        c.simMode=SimMode::DynoSweep;
        c.triggerDynoSweep=true;
        int n=0;
        do {
            float l,r;
            s.stepAudioFrame48k(c,l,r);
            c.triggerDynoSweep=false;
            check(std::isfinite(l+r+s.omega+s.chargePipeP+s.health.oilBar+s.health.headC),"finite");
            if (bad>20) return 1;
        } while (++n<48000*16 && s.dynoSweepActive);
        int bins=int(std::count(s.dynoValid.begin(),s.dynoValid.end(),1));
        printf("F%d %s %.1f cc | sweep %.3fs bins=%d head=%.1f oil=%.1f C\n",id+1,order.c_str(),
               cfg.displacementTotal*1e6,n/48000.,bins,s.health.headC,s.health.oilC);
        check(n>=48000*10 && !s.dynoSweepActive && bins>=18 && !s.health.locked() &&
              !s.health.snapped && !s.health.burned,"sweep");
        std::fflush(stdout);
    }

    // Direct impulse check of all 79 taps and out-of-band folding under
    // 2:1 decimation. The center is odd input sample 2*n-39.
    PolyphaseHalfBand79x4 filter;
    for (int n=0;n<100;n++) {
        float a,b,d,e;
        filter.decimatePair(n==0,0,0,0,0,n==0,0,0,a,b,d,e);
        int tap=std::abs(2*n-39)/2;
        check(a==(tap<20 ? filter.COEFF[tap] : 0.f) && b==(n==20 ? 0.5f:0.f) && !d && !e,"impulse");
    }
    double worst=-300;
    for (int hz=28000;hz<=47000;hz+=250) {
        filter.reset();
        double sum=0;
        for (int i=0;i<1024;++i) {
            float a,b,d,e;
            double phase=TWO_PI*hz/96000;
            filter.decimatePair(float(std::cos(2*i*phase)),0,0,0,float(std::cos((2*i+1)*phase)),0,0,0,a,b,d,e);
            if (i>=64) sum+=a*a;
        }
        worst=std::max(worst,10*std::log10(2*sum/960+1e-30));
    }
    printf("decimator stopband scan %.2f dB\n",worst);
    check(worst<-65,"stopband");

    // Direct unity DC + stopband check on ADAA 71-tap Kaiser half-band decimator (P0-6)
    AdaaTanh2xStereo adaa;
    double adaaDcSum = 0.0;
    for (int k = 0; k < 18; ++k) adaaDcSum += 2.0 * adaa.COEFF[k];
    adaaDcSum += 0.5;
    check(std::abs(adaaDcSum - 1.0) < 1e-6, "ADAA decimator unity DC");
    double adaaWorst = -300.0;
    for (int hz = 28000; hz <= 47000; hz += 500) {
        double re = 0.5;
        double w = TWO_PI * hz / 96000.0;
        for (int k = 0; k < 18; ++k) re += 2.0 * adaa.COEFF[k] * std::cos((2 * k + 1) * w);
        adaaWorst = std::max(adaaWorst, 20.0 * std::log10(std::abs(re) + 1e-30));
    }
    printf("ADAA 71-tap stopband %.2f dB (DC=%.9f)\n", adaaWorst, adaaDcSum);
    check(adaaWorst < -85.0, "ADAA decimator stopband");

    // True 4th-order Butterworth LP4 must be -3.01 dB (0.7071) at cutoff, NOT -6.02 dB LR4!
    ButterworthLP4 lp4;
    lp4.configure(10000.0f, 48000.0f);
    double sumSq = 0.0;
    for (int i = 0; i < 4096; ++i) {
        float y = lp4.step(static_cast<float>(std::sin(TWO_PI * 10000.0 * i / 48000.0)));
        if (i >= 512) sumSq += y * y;
    }
    double lp4CutoffDb = 10.0 * std::log10(2.0 * sumSq / 3584.0 + 1e-30);
    printf("ButterworthLP4 cutoff gain %.2f dB\n", lp4CutoffDb);
    check(std::abs(lp4CutoffDb - (-3.01)) < 0.25, "true ButterworthLP4 -3dB cutoff");

    // NA GT3 IAT must reflect upstream intake charge (~20-35 C), NOT 115 C valve reversion (P0-8)
    s.selectEngine(EngineId::PorscheGT3_992, true);
    SimControls cIat{}; cIat.engineId = EngineId::PorscheGT3_992; cIat.simMode = SimMode::DynoHold;
    cIat.dynoHoldRpm = 7200.0; cIat.throttle = 1.0;
    for (int i = 0; i < 48000; ++i) { float l, r; s.stepAudioFrame48k(cIat, l, r); }
    TelemetrySnapshot snapIat{}; s.fillTelemetry(snapIat, cIat, 0.0);
    printf("NA GT3 WOT IAT %.1f C\n", snapIat.intakeC);
    check(snapIat.intakeC >= 18.0 && snapIat.intakeC <= 42.0, "NA GT3 realistic IAT");

    // Hellcat & Swift alternators must reliably charge at warm idle (P0-5)
    for (EngineId eid : { EngineId::DodgeHellcat_62V8, EngineId::MarutiSwift_K12N }) {
        s.selectEngine(eid, true);
        s.health.charge = 0.70;
        SimControls cIdle{}; cIdle.engineId = eid; cIdle.simMode = SimMode::FreeRev;
        for (int i = 0; i < 48000 * 3; ++i) { float l, r; s.stepAudioFrame48k(cIdle, l, r); }
        check(s.health.charge > 0.7005, "alternator charges at warm idle");
    }
    s.selectEngine(EngineId::DodgeHellcat_62V8, true);
    auto flow=[](double a,double b){return compressibleOrificeFlow(0.001,a,300,287,1.4,b,300,287,1.4);};
    double seam=std::abs(flow(100000,99900.001)/flow(100000,99899.999)-1);
    printf("orifice seam %.6f%%\n",100*seam);
    check(seam<0.0001 && flow(100000,100000)==0 && flow(50000,100000)==-flow(100000,50000),"orifice");
    // Heat and wear should be independent of the UI and audio clocks.
    MechanicalHealth h;
    h.reset(s.cfg,20,true,100);
    h.slipJ=10000;
    h.step(s.cfg,20,0,100,6200,0,0,0,0.001);
    check(std::abs((h.clutchC-20)*(650+220*s.cfg.displacementTotal*1000)-10000)<1e-5,"clutch work");
    h.protectedMode=true;
    h.clutchC=450; h.beltC=220;
    for(int i=0;i<100;++i) h.step(s.cfg,20,0,1100,6200,100000,160,1,0.001);
    check(!h.locked()&&!h.burned&&!h.snapped,"protection");

#ifdef _WIN32
    auto host=std::make_unique<WasapiPhysicsAudioHost>();
    SimControls live, next;
    next.throttle=1;
    next.simMode=SimMode::DynoHold;
    next.dynoHoldRpm=4200;
    float prevL=0,prevR=0,jump=0;
    for(int k=0;k<11;++k) {
        next.engineId=EngineId(k<8?k:7);
        if (k==8 || k==9) host->requestReset(k==9);
        if (k==10) { next.simMode=SimMode::AutoDrive; next.triggerAutoDrive=true; }
        host->setControls(next);
        host->pullControlsFromMailbox(live);
        check(host->sim.cfg.id==next.engineId,"mailbox selection");
        for (int n=0;n<24000;++n) {
            float l,r;
            host->renderNative(live,l,r);
            if (n<480) jump=std::max({jump,std::abs(l-prevL),std::abs(r-prevR)});
            prevL=l; prevR=r;
        }
        if (k==8) check(host->sim.omega==0,"stopped reset");
        if (k==10) check(host->sim.autoDriveActive && !live.triggerAutoDrive,"auto edge");
    }
    printf("host transition max step %.6f\n",jump);
    check(jump<0.15f,"switch step");
    AudioScopeRing<8> ring;
    float data[10];
    ring.push(0.25f,0.75f); ring.copyLatestMono(data,10);
    check(data[9]==0.5f && std::count(data,data+10,0)==9,"startup scope");
    for (uint32_t rate:{44100,48000,96000,192000}) {
        PolyphaseSincResampler16 resampler;
        resampler.init(rate);
        for (int i=0;i<16;++i) resampler.push48k(0.25f,-0.5f);
        for(int k=0;k<128;++k) {
            float l,r;
            resampler.eval(k/128.,l,r);
            check(std::abs(l-0.25)<1e-6 && std::abs(r+0.5)<1e-6,"resampler unity");
        }
    }
#endif
    printf("invariant failures=%d\n",bad);
    return bad!=0;
}
