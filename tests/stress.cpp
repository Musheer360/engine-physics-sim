#include "../src/engine_physics.h"
#include <cstdio>
#include <memory>
using namespace gt3;
using Failure = MechanicalHealth::Failure;

struct Rig {
    GT3EngineSimulator s;
    SimControls c;
    double peakRpm{}, peakSlip{}, peakHeat{}, peakKnock{}, peakFloat{}, peakAudio{}, peakStep{};
    double previous{}, eventEnergy{}, sourceEnergy{}, maxF{}, peakClunk{};
    int samples{}, bad{};
    explicit Rig(EngineId id) : s(id) { c.engineId=id; c.micPos=MicPosition::EngineBayITB; }
    void check(bool pass, const char* message) {
        if (!pass) { ++bad; printf("FAIL %s\n",message); }
    }
    void run(int frames, bool untilFailure=false) {
        for (int i=0;i<frames;++i) {
            float l,r;
            s.stepAudioFrame48k(c,l,r);
            auto& h=s.health;
            ++samples;
            check(std::isfinite(l+r+s.omega+h.headC+h.skirtC+h.oilBar+h.clutchC+h.beltC+s.turboRpm+s.chargePipeP),"finite");
            if (bad>10) return;
            maxF=std::max(maxF,h.tensileN);
            sourceEnergy+=s.contactSound*s.contactSound;
            peakClunk=std::max(peakClunk,double(s.toothEnv));
            peakAudio=std::max(peakAudio,double(std::max(std::abs(l),std::abs(r))));
            peakStep=std::max(peakStep,std::abs(l-previous)); previous=l;
            peakRpm=std::max(peakRpm,s.omega*60/TWO_PI);
            peakSlip=std::max(peakSlip,h.beltVelocity);
            peakHeat=std::max(peakHeat,h.slipW);
            peakFloat=std::max(peakFloat,h.valveFloat);
            peakKnock=std::max(peakKnock,h.knock);
            if (h.locked() || h.snapped || h.burned || h.failedGear || s.shiftGrindTimer>0)
                eventEnergy+=l*l+r*r;
            if (untilFailure && (h.locked()||h.snapped||h.burned)) return;
        }
    }
    void rolling(int gear,double rpm) {
        c.gear=gear; c.simMode=SimMode::RoadManual;
        s.health.meanOmega=s.health.lastOmega=s.omega=rpm*TWO_PI/60;
        s.vehicleSpeed=s.omega*s.cfg.rearTireRadius/(s.cfg.gearRatios[gear]*s.cfg.finalDriveStd);
    }
    int finish(const char* name, bool expectFailureAudio = true) {
        auto& h=s.health;
        printf("%s %.3fs rpmMax=%.0f float=%.2f F=%.0fN head/oil=%.1f/%.1fC gap=%.1fum oil=%.2fbar knock=%.2f belt=%.1fC slipMax=%.2fm/s wear=%.2f clutch=%.1fC %.1fkW scale=%.3f failure=%d gear=%d audioPeak=%.3f step=%.3f eventEnergy=%.3f sourceEnergy=%.3f\n",
            name,samples/48000.,peakRpm,peakFloat,maxF,h.headC,h.oilC,h.clearanceUm,h.oilBar,peakKnock,h.beltC,peakSlip,h.beltWear,h.clutchC,peakHeat/1000,h.clutchScale,int(h.failure),h.failedGear,peakAudio,peakStep,eventEnergy,sourceEnergy);
        check(peakAudio<1 && peakStep<0.15,"audio ceiling");
        if (expectFailureAudio)
            check(eventEnergy>1e-6 && std::isfinite(sourceEnergy) && sourceEnergy>1e-6,"failure audio");
        if (h.locked()) {
            c.starterHeld=true;
            run(6000);
            check(s.omega==0,"locked even with starter");
        }
        s.reset();
        check(!h.locked()&&!h.snapped&&!h.burned&&!h.failedGear&&h.clutchScale==1&&h.beltWear==0&&
            h.synchro==std::array<double,7>{}&&h.teeth==std::array<double,7>{}&&s.omega>0&&
            s.veSmooth==0&&s.peakPSmoothBar==1&&s.impactEnv==0&&s.beltEnv==0,"warm reset");
        s.reset(false);
        check(s.omega==0 && std::abs(h.oilC-(s.env.ambientTempK-273.15))<1e-6 &&
            std::abs(s.pipes.exhPrimaries[0].T[0]-s.env.ambientTempK)<0.01,"cold reset");
        fflush(stdout);
        return bad;
    }
};

int main(int argc,char** argv) {
    int failures=0;
    auto test = [&](const char* name,EngineId id,auto work,bool expectFailureAudio=true) {
        if (argc>1 && std::string(argv[1])!=name) return;
        auto rig=std::make_unique<Rig>(id); work(*rig); failures+=rig->finish(name,expectFailureAudio);
    };
    test("downshift",EngineId::PorscheGT3_992,[](Rig& r){
        r.rolling(5,6900);
        r.c.clutch=1; r.run(3000); r.c.gear=2;
        for(int i=0;i<9600;++i) { r.c.clutch=1.-i/9600.; r.run(1); }
        r.c.clutch=0; r.run(96000,true); r.run(4000);
        r.check(r.peakFloat>0 && r.s.health.failure==Failure::Rod,"mechanical overrev");
    });
    test("timing",EngineId::HeroSplendor_100,[](Rig& r){
        r.rolling(4,8200);
        r.c.clutch=1; r.run(3500); r.c.gear=2;
        for(int i=0;i<6000;++i) {r.c.clutch=1-i/6000.; r.run(1);}
        r.c.clutch=0; r.run(96000,true); r.run(4800);
        r.check(r.s.health.failure==Failure::Timing,"timing drive shock");
    });
    test("knock",EngineId::DodgeHellcat_62V8,[](Rig& r){
        r.rolling(4,4900); r.c.throttle=1; r.c.highBoostMode=true;
        r.s.health.headC=158; // Hot-soak initial condition
        r.run(48000*8,true); r.run(4800);
        r.check(r.peakKnock>0 && r.s.health.failure==Failure::Piston,"knock pressure work");
    });
    test("belt",EngineId::DodgeHellcat_62V8,[](Rig& r){
        r.rolling(4,5200); r.c.throttle=1; r.c.highBoostMode=true;
        r.s.health.beltC=213; // Preheated belt, no initial fatigue
        r.run(48000*8,true);
        r.check(r.peakSlip>0 && r.s.health.snapped,"belt snap");
        r.run(48000);
        r.check(!r.s.health.locked()&&r.s.turboRpm==0&&r.s.turboBoostPa==0&&r.s.omega>0&&
            r.s.scParasiticTorque==0&&r.s.brakeTorqueSmooth>0,"naturally aspirated fallback");
    });
    test("grind",EngineId::ToyotaSupra_2JZ,[](Rig& r){
        r.rolling(4,4000);
        for(int k=0;k<15;++k) {
            r.c.grindGear=1; r.c.triggerShiftGrind=true;
            r.run(1); r.c.triggerShiftGrind=false; r.run(3200);
        }
        r.check(r.s.health.synchro[1]>=1 && r.s.health.synchro[2]==0,"target gear wear");
        r.rolling(1,2800); r.c.throttle=1; r.run(24000);
        r.check(r.s.health.poppedGear==1 && r.s.actualGear==0,"worn gear releases under load");
    });
    test("teeth",EngineId::ToyotaSupra_2JZ,[](Rig& r){
        r.c.highBoostMode=true; r.c.simMode=SimMode::RoadManual;
        r.c.gear=1; r.c.clutch=1; r.c.throttle=1;
        r.run(48000*2); r.c.clutch=0; r.run(9600);
        double coast=r.s.vehicleSpeed; r.run(4800);
        r.check(r.peakClunk>0 && r.s.health.failedGear==1 && r.s.actualGear==0 && r.s.vehicleSpeed<=coast,"stripped first gear");
        r.c.clutch=1; r.c.gear=2; r.run(1000);
        for(int k=0;k<20000;++k) {r.c.clutch=1-k/20000.; r.run(1);}
        r.check(r.s.actualGear==2 && r.s.vehicleSpeed>0.5,"second still drives");
    });
    test("clutch",EngineId::DodgeHellcat_62V8,[](Rig& r){
        r.c.simMode=SimMode::RoadManual;
        r.c.gear=4; r.c.clutch=1; r.c.throttle=1; r.c.brake=1;
        r.run(42000); r.c.clutch=0.515;
        r.run(48000*14,true); r.run(2000);
        r.check(r.s.health.burned && r.s.health.clutchScale<0.1,"slip burn");
    });
    test("seizure",EngineId::HeroSplendor_100,[](Rig& r){
        r.c.throttle=1; r.run(48000*240,true); r.run(4000);
        r.check(r.s.health.failure==Failure::Seized && r.s.health.clearanceUm<=0,"hot seizure");
    });
    test("ui_clutch_rate",EngineId::ToyotaSupra_2JZ,[](Rig& r){
        // P0-1: 60 Hz UI-stepped gentle mouse (0.5/s) & keyboard (4.5/s) clutch releases must cause ZERO gear shock!
        r.c.highBoostMode=true; r.c.simMode=SimMode::RoadManual;
        for (double rate : { 0.5, 4.5 }) {
            r.s.reset(true);
            r.previous = 0.0;
            r.c.gear=1; r.c.clutch=1.0; r.c.throttle=0.85;
            r.run(48000); // rev up with clutch pressed
            int steps = int(std::ceil(60.0 / rate)) + 4;
            for (int f=0; f<steps; ++f) {
                r.c.clutch = std::max(0.0, 1.0 - (f + 1) * (rate / 60.0));
                r.run(800); // exact 60 Hz UI quantization (800 audio frames per UI tick)
            }
            r.run(12000);
            r.check(r.s.health.teeth[1]==0.0 && !r.s.health.anyGearStripped() && r.s.actualGear==1 && r.s.vehicleSpeed>1.0,
                    "60Hz UI gentle clutch release zero tooth damage");
        }
        // P0-4: Stripping a 2nd gear preserves BOTH stripped bits in strippedMask, and rattle silences when clutch pressed!
        r.s.reset(true);
        r.previous = 0.0;
        r.c.gear=1; r.c.clutch=1.0; r.c.throttle=1.0; r.run(48000*2);
        r.c.clutch=0.0; r.run(9600);
        r.check(r.s.health.isGearStripped(1) && r.s.actualGear==0,"strip G1 bitmask");
        r.c.clutch=1.0; r.c.gear=2; r.run(48000*2);
        r.c.clutch=0.0; r.run(9600);
        r.check(r.s.health.isGearStripped(1) && r.s.health.isGearStripped(2),"strip G2 keeps G1 bitmask");
        // Verify stripped rattle does not fire when clutch is pressed at 0 km/h
        r.c.clutch=1.0; r.c.throttle=0.0; r.s.vehicleSpeed=0.0; r.run(24000);
        double contactPressed = 0.0;
        for (int i=0; i<4800; ++i) { float l,rr; r.s.stepAudioFrame48k(r.c,l,rr); contactPressed += r.s.contactSound*r.s.contactSound; }
        r.check(contactPressed < 1e-8,"no stripped rattle with clutch pressed");
    });
    test("heat_soak",EngineId::DodgeHellcat_62V8,[](Rig& r){
        // P1-2: Stationary heat soak raises intercoolerC & IAT, pulls ECU spark timing, reduces WOT torque, then road airflow cools it!
        r.c.simMode=SimMode::DynoHold; r.c.dynoHoldRpm=4800.0; r.c.throttle=1.0; r.c.highBoostMode=false;
        r.run(48000*2);
        double coolIat = r.s.turboChargeTempK - 273.15;
        double coolSpark = r.s.sparkAdvanceDeg;
        double coolTorque = r.s.brakeTorqueSmooth;
        // Stationary heat soak (RoadManual with vehicleSpeed=0 so dynoCellFan=false!)
        r.c.simMode=SimMode::RoadManual; r.c.gear=0; r.c.clutch=0.0; r.s.vehicleSpeed=0.0;
        for (int k=0; k<24; ++k) {
            r.c.throttle = 0.85; r.run(28000);
            r.c.throttle = 0.05; r.run(20000);
        }
        // Re-measure WOT torque & spark immediately while heat-soaked
        r.c.simMode=SimMode::DynoHold; r.c.dynoHoldRpm=4800.0; r.c.throttle=1.0;
        r.run(24000);
        double hotIat = r.s.turboChargeTempK - 273.15;
        double hotSpark = r.s.sparkAdvanceDeg;
        double hotTorque = r.s.brakeTorqueSmooth;
        double hotIc = r.s.health.intercoolerC;
        printf("  [HEAT SOAK] cool IAT=%.1fC spk=%.1fdeg T=%.1fNm -> hot IAT=%.1fC (IC=%.1fC) spk=%.1fdeg T=%.1fNm\n",
               coolIat, coolSpark, coolTorque, hotIat, hotIc, hotSpark, hotTorque);
        r.check(hotIat > coolIat + 12.0 && hotIat > 62.0,"stationary heat soak raises IAT");
        r.check(hotSpark < coolSpark - 2.0,"ECU high-IAT spark retard active");
        r.check(hotTorque < coolTorque - 25.0,"heat soak + retard reduces WOT torque");
        // Road-speed airflow cools intercooler back down & restores power
        r.c.simMode=SimMode::RoadManual; r.c.gear=4; r.c.clutch=0.0; r.c.throttle=0.20;
        r.s.vehicleSpeed=36.0; r.s.omega=3000.0*TWO_PI/60.0;
        for (int k=0; k<12; ++k) { r.s.vehicleSpeed=36.0; r.run(48000); }
        double cooledIc = r.s.health.intercoolerC;
        r.c.simMode=SimMode::DynoHold; r.c.dynoHoldRpm=4800.0; r.c.throttle=1.0;
        r.run(24000);
        double recTorque = r.s.brakeTorqueSmooth;
        printf("  [HEAT SOAK] road cooled IC=%.1fC -> recovered T=%.1fNm\n", cooledIc, recTorque);
        r.check(cooledIc < hotIc - 18.0 && recTorque > hotTorque + 15.0,"road airflow cools IC and restores power");
    },false);
    test("seized_skid",EngineId::PorscheGT3_992,[](Rig& r){
        // P0-5: Rolling in gear with a seized engine skids tires rather than burning the clutch when |tRoadCap| <= maxClutchT!
        r.rolling(3, 5500);
        r.s.health.failure = Failure::Seized;
        r.s.omega = 0.0;
        r.c.clutch = 0.0; r.c.throttle = 0.0;
        double peakTireW = 0.0;
        for (int k=0; k<24000; ++k) {
            float l, rr; r.s.stepAudioFrame48k(r.c, l, rr);
            peakTireW = std::max(peakTireW, r.s.health.tireW);
        }
        r.check(peakTireW > 1000.0 && !r.s.health.burned && r.s.health.clutchC < 80.0,"seized rolling skid burns tire not clutch");
    },false);
    test("damage_off_preserve",EngineId::DodgeHellcat_62V8,[](Rig& r){
        // P0-5: Turning Damage OFF preserves existing damage while stopping new wear/battery drain/starter heat!
        r.s.health.burned = true; r.s.health.scuff = 0.4; r.s.health.teeth[1] = 1.0; r.s.health.strippedMask = (1u << 1);
        r.s.health.synchro[2] = 0.65; r.s.health.snapped = true;
        r.c.damageEnabled = false; r.c.simMode = SimMode::RoadManual; r.c.gear = 0;
        r.c.starterHeld = true; r.c.throttle = 0.5;
        r.run(48000*2);
        r.check(r.s.health.burned && r.s.health.clutchScale < 0.1 && r.s.health.frictionScale > 1.0 &&
                r.s.health.isGearStripped(1) && r.s.health.synchro[2] >= 0.65 && r.s.health.snapped,
                "Damage OFF preserves existing accumulated damage");
        r.check(r.s.health.charge > 0.99 && r.s.health.starterC < 30.0,
                "Damage OFF protects starter and battery");
    },false);
    printf("stress failures=%d\n",failures);
    return failures!=0;
}
