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
    auto id=EngineId::DodgeHellcat_62V8;
    auto state=std::make_unique<GT3EngineSimulator>(id);
    SimControls c;
    c.engineId=id;
    c.simMode=SimMode::DynoHold;
    c.dynoHoldRpm=5900;
    c.throttle=1;
    for (bool high:{false,true}) {
        c.highBoostMode=high;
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
            printf("%s %s CPU wall/realtime %.2f%% rpm=%.0f sum=%.1f\n",high?"Redeye":"V8",trial?"test":"warm",seconds*50,state->omega*60/TWO_PI,sum);
        }
#if defined(_WIN32)
        printf("%s thread CPU %.2f%% of one core over 6 simulated seconds\n",high?"Redeye":"V8",busy*100/6);
#endif
    }
}
