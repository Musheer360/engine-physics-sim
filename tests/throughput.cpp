#include "../src/engine_physics.h"
#include <chrono>
#include <cstdio>
#include <memory>
#if defined(_WIN32)
#include "../src/hardware_rt.h"
#endif
using namespace gt3;
#if defined(_WIN32)
// OS-accounted thread time excludes time descheduled by another process.
static double threadSeconds(){
    FILETIME created{},exited{},kernel{},user{};
    if (!GetThreadTimes(GetCurrentThread(),&created,&exited,&kernel,&user)) return -1;
    auto ticks=[](FILETIME ft){return (uint64_t(ft.dwHighDateTime)<<32)+ft.dwLowDateTime;};
    return double(ticks(kernel)+ticks(user))*1.e-7;
}
#endif
int main(){
#if defined(_WIN32)
    pinCurrentThreadToPCore(detectCpuTopology(),0,false);
#endif
    _MM_SET_FLUSH_ZERO_MODE(_MM_FLUSH_ZERO_ON);
    _MM_SET_DENORMALS_ZERO_MODE(_MM_DENORMALS_ZERO_ON);
    struct Case { const char* label; EngineId id; bool high; double rpm; };
    const Case cases[3] = {
        { "V8",     EngineId::DodgeHellcat_62V8,        false, 5900.0 },
        { "Redeye", EngineId::DodgeHellcat_62V8,        true,  5900.0 },
        { "SVJ-V12",EngineId::LamborghiniAventador_SVJ, false, 8500.0 }
    };
    auto state=std::make_unique<GT3EngineSimulator>(cases[0].id);
    for (const auto& tc : cases) {
        state->selectEngine(tc.id, true);
        SimControls c;
        c.engineId=tc.id;
        c.highBoostMode=tc.high;
        c.simMode=SimMode::DynoHold;
        c.dynoHoldRpm=tc.rpm;
        c.throttle=1;
        state->omega=tc.rpm*TWO_PI/60.0;
        double sum=0;
#if defined(_WIN32)
        double busy=0;
#endif
        for (int trial=0;trial<4;++trial) {
#if defined(_WIN32)
            double before=threadSeconds();
#endif
            auto start=std::chrono::steady_clock::now();
            for (int i=0;i<48000*2;++i){
                float l,r;
                state->stepAudioFrame48k(c,l,r);
                sum+=l*l+r*r;
            }
            double seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
#if defined(_WIN32)
            if (trial) {
                double after=threadSeconds();
                if (after<=before || before<0) return 1;
                busy+=after-before;
            }
#endif
            if (!std::isfinite(sum) || sum<=0) return 1;
            printf("%s %s CPU wall/realtime %.2f%% rpm=%.0f sum=%.1f\n",tc.label,trial?"test":"warm",seconds*50,state->omega*60/TWO_PI,sum);
        }
#if defined(_WIN32)
        printf("%s thread CPU %.2f%% of one core over 6 simulated seconds\n",tc.label,busy*100/6);
#endif
    }
}
