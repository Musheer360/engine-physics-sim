// Offline only. Use the same stereo output path as WASAPI at its native rate.
#include "../src/engine_physics.h"
#include <atomic>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace gt3;
namespace {
constexpr int rate = 48000;
struct Scenario { std::string name; int mic; bool boost; };
void capture(EngineId id, const Scenario& sc, const std::string& dir) {
    const std::string& tag = sc.name;
    const bool cold = tag == "coldstart";
    const bool neutral = tag == "rev_lift" || tag == "neutral_boost_lift";
    const bool lift = tag == "shift_lift" || tag == "highboost_lift";
    const bool road = tag == "road_g3" || lift;
    auto state = std::make_unique<GT3EngineSimulator>(id);
    auto& s = *state;
    SimControls c;
    c.engineId = id;
    c.highBoostMode = sc.boost;
    c.micPos = MicPosition(sc.mic);
    c.exhMode = tag == "valve_closed" ? ExhaustValveMode::ForceClose : ExhaustValveMode::ForceOpen;
    c.simMode = road ? SimMode::RoadManual : (neutral || cold || tag=="idle") ? SimMode::FreeRev : SimMode::DynoHold;
    c.throttle = cold || tag=="idle" ? 0 : tag=="cruise" ? 0.32 : 1;
    c.dynoHoldRpm = s.effectiveRedlineRpm(c) * (tag=="cruise" ? 0.35 : tag=="wot_mid" ? 0.60 : 0.88);
    if (cold) s.reset(false);
    if (road) {
        c.gear = 3;
        s.omega = s.effectiveRedlineRpm(c) * 0.56 * TWO_PI/60;
        s.vehicleSpeed = s.omega*s.cfg.rearTireRadius/(s.cfg.gearRatios[3]*s.cfg.finalDriveStd);
    } else if (c.simMode == SimMode::DynoHold) s.omega = c.dynoHoldRpm*TWO_PI/60;
    const auto path = dir + "/F" + std::to_string(int(id)+1) + "_" + tag + "_m" + std::to_string(sc.mic);
    FILE* trace = std::fopen((path+".csv").c_str(),"w");
    if (!trace) throw std::runtime_error(path);
    std::fprintf(trace,"time,rpm,shaft,boost,charge,bov,reverse,bypass,recirc,gain,limiter,plate,locked\n");
    const int pre = cold ? 0 : neutral ? rate/3 : road ? rate : rate*2;
    const int n = cold ? 3*rate : 2*rate;
    std::vector<int32_t> audio;
    audio.reserve(2*n);
    double minGain = 10, maxGain = 0;
    for (int i = -pre; i < n; ++i) {
        if (cold) { c.ignitionOn = i >= rate/10; c.starterHeld = i >= rate/4 && s.rpmRevSmooth < s.cfg.idleRpm*0.75 && i < 2*rate; }
        if ((lift || neutral) && i == rate/2) { c.throttle = 0; if (lift) c.clutch = 1; }
        if (lift && i == rate*3/4) c.gear = 4;
        if (lift && i == rate) { c.throttle = 1; c.clutch = 0; }
        float l,r;
        s.stepAudioFrame48k(c,l,r);
        if (!std::isfinite(l+r+s.omega+s.turboRpm+s.chargePipeP+s.compMdot+s.health.headC+s.health.oilC) || std::max(std::abs(l),std::abs(r)) >= 1)
            throw std::runtime_error(path+" nonfinite/clip");
        if (i < 0) continue;
        minGain = std::min(minGain,double(s.leveler.gain));
        maxGain = std::max(maxGain,double(s.leveler.gain));
        if (i%48==0) std::fprintf(trace,"%.3f,%.3f,%.3f,%.1f,%.1f,%.6f,%.5f,%.5f,%.6f,%.6f,%.6f,%.5f,%d\n",
            i/double(rate),s.omega*60/TWO_PI,s.turboRpm,s.turboBoostPa,s.chargePipeP,s.bovMdotLive,s.surgeRevVelLive,
            s.scBypassOpen,s.scMdotBypassLive,s.leveler.gain,s.leveler.limGain,s.mainThrottleActual,int(s.clutchLocked));
        audio.push_back(int32_t(std::llround(l*2147483647.)));
        audio.push_back(int32_t(std::llround(r*2147483647.)));
    }
    if (std::fclose(trace)) throw std::runtime_error(path+" CSV write");
    if (minGain <= 0.1001 || maxGain >= 3.5999) throw std::runtime_error(path+" governor pinned");
    FILE* fp = std::fopen((path+".wav").c_str(),"wb");
    if (!fp) throw std::runtime_error(path);
    auto put = [&](uint32_t x, size_t size=4){ std::fwrite(&x,1,size,fp); };
    const uint32_t bytes = uint32_t(audio.size()*4);
    std::fwrite("RIFF",1,4,fp); put(bytes+36); std::fwrite("WAVEfmt ",1,8,fp);
    put(16); put(1,2); put(2,2); put(rate); put(rate*8); put(8,2); put(32,2);
    std::fwrite("data",1,4,fp); put(bytes);
    auto written = std::fwrite(audio.data(),1,bytes,fp);
    if (std::fclose(fp) || written!=bytes) throw std::runtime_error(path+" WAV write");
}
}

int main(int argc,char** argv) {
    const std::string dir = argc>1 ? argv[1] : "tests/captures";
    std::filesystem::create_directories(dir);
    std::vector<std::pair<EngineId,Scenario>> jobs;
    for (int id=0;id<7;id++) {
        if (argc>2 && std::string(argv[2]).find(char('1'+id))==std::string::npos) continue;
        for (int mic=0; mic<(argc>3 ? 1 : 4); ++mic) {
            for (std::string tag : {"coldstart","idle","cruise","wot_mid","wot_high","rev_lift","road_g3","valve_closed",
                                    "shift_lift","highboost_wot","highboost_lift","neutral_boost_lift"}) {
                bool boost = tag.find("boost")!=std::string::npos;
                if ((boost || tag=="shift_lift") && id!=1 && id!=6) continue;
                if (tag=="wot_high" && mic==1) tag="wot_cockpit";
                if (tag=="wot_high" && mic==2) tag="wot_bay";
                jobs.push_back({EngineId(id),{tag,mic,boost}});
            }
        }
    }
    std::atomic<size_t> next{0};
    std::vector<std::thread> workers;
    for (int k=0; k<4; ++k) workers.emplace_back([&]{
        for (;;) {
            auto j=next.fetch_add(1);
            if (j>=jobs.size()) return;
            capture(jobs[j].first, jobs[j].second, dir);
        }
    });
    for (auto& w:workers) w.join();
    printf("%zu stereo cases written to %s\n",jobs.size(),dir.c_str());
}
