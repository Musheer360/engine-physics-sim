#pragma once
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <mmdeviceapi.h>
#include <audioclient.h>
#include <ksmedia.h>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>
#include <thread>
#include <vector>
#if defined(__x86_64__) || defined(_M_X64) || defined(__SSE2__)
#include <xmmintrin.h>
#include <pmmintrin.h>
#endif
#include "engine_physics.h"
#include "hardware_rt.h"

namespace gt3 {

// ============================================================================
// Native Windows WASAPI Real-Time Audio + 96 kHz Physics Engine Host
// Runs pinned to Physical P-Core 0 with Windows MMCSS "Pro Audio" priority!
// 100% Lock-Free Wait-Free RT Audio Thread:
//   - Wait-free 3-slot triple-buffered TelemetrySnapshot (Audio -> UI)
//   - Wait-free 3-slot triple-buffered SimControls + atomic edge flags (UI -> Audio)
//   - Exact one-shot edge-trigger consumption INSIDE stepAudioFrame48k (safe on 96/192 kHz DACs!)
//   - Overflow-guarded SPSC WAV recording ring buffer
// ============================================================================
class WasapiPhysicsAudioHost {
public:
    GT3EngineSimulator sim;
    AudioScopeRing<8192> scopeRing;

    // Wait-Free Triple-Buffered TelemetrySnapshot (Audio writes backSnapIdx -> exchanges sharedSnapIdx -> UI claims frontSnapIdx)
    TelemetrySnapshot snapshots[3]{};
    mutable std::atomic<int> sharedSnapIdx{1}; // bits [0..1] = index, bit 2 (0x4) = dirty/new frame
    mutable int frontSnapIdx = 0;      // UI thread exclusive
    int backSnapIdx = 2;               // Audio thread exclusive

    // Wait-Free Triple-Buffered Control Mailbox (UI writes uiCtrlIdx -> exchanges sharedCtrlIdx -> Audio claims rtCtrlIdx)
    SimControls ctrlSlots[3]{};
    std::atomic<int> sharedCtrlIdx{1}; // bits [0..1] = index, bit 2 (0x4) = dirty/updated
    int uiCtrlIdx = 0;                 // UI thread exclusive
    int rtCtrlIdx = 2;                 // Audio thread exclusive

    // Lock-free atomic bitmask for one-shot edge triggers & resets (NEVER lost, ZERO mutex!)
    enum EdgeBits : uint32_t {
        EDGE_DYNO_SWEEP    = 1u << 0,
        EDGE_CLEAR_DYNO    = 1u << 1,
        EDGE_AUTO_START    = 1u << 2,
        EDGE_AUTO_STOP     = 1u << 3,
        EDGE_SHIFT_GRIND   = 1u << 4,
        EDGE_SHIFT_CLICK   = 1u << 5,
        EDGE_RESET_RUN     = 1u << 6,
        EDGE_RESET_STOPPED = 1u << 7
    };
    std::atomic<uint32_t> pendingEdges{0};

    // Live Recording Ring (overflow-guarded SPSC Audio -> UI disk writer)
    std::atomic<bool> recording{false};
    std::atomic<uint64_t> recordedFrames{0};
    std::atomic<uint64_t> recDroppedFrames{0};
    std::atomic<bool> audioReady{false};
    std::atomic<uint32_t> deviceSampleRate{48000};
    std::atomic<uint32_t> bufferFrames{480};
    std::atomic<uint64_t> underrunCount{0};
    std::atomic<const char*> deviceStatus{"Initializing WASAPI..."};

    static constexpr size_t REC_RING_CAP = 65536;
    float recBufL[REC_RING_CAP]{};
    float recBufR[REC_RING_CAP]{};
    std::atomic<uint64_t> recWritePos{0};
    std::atomic<uint64_t> recReadPos{0};

    WasapiPhysicsAudioHost() = default;
    ~WasapiPhysicsAudioHost() { stop(); }

    // Called from UI thread: 100% wait-free, zero lock contention with RT audio thread!
    void setControls(const SimControls& c) noexcept {
        uint32_t bits = 0;
        if (c.triggerDynoSweep)  bits |= EDGE_DYNO_SWEEP;
        if (c.clearDynoCurve)    bits |= EDGE_CLEAR_DYNO;
        if (c.triggerAutoDrive)  bits |= EDGE_AUTO_START;
        if (c.stopAutoDrive)     bits |= EDGE_AUTO_STOP;
        if (c.triggerShiftGrind) bits |= EDGE_SHIFT_GRIND;
        if (c.triggerShiftClick) bits |= EDGE_SHIFT_CLICK;
        if (bits) pendingEdges.fetch_or(bits, std::memory_order_release);

        SimControls clean = c;
        clean.triggerDynoSweep = false;
        clean.clearDynoCurve = false;
        clean.triggerAutoDrive = false;
        clean.stopAutoDrive = false;
        clean.triggerShiftGrind = false;
        clean.triggerShiftClick = false;
        ctrlSlots[uiCtrlIdx] = clean;
        int prev = sharedCtrlIdx.exchange(uiCtrlIdx | 0x4, std::memory_order_acq_rel);
        uiCtrlIdx = prev & 0x3;
    }

    void requestReset(bool startRunning) noexcept {
        pendingEdges.fetch_or(startRunning ? EDGE_RESET_RUN : EDGE_RESET_STOPPED, std::memory_order_release);
    }

    // Called from UI thread: wait-free tear-free triple-buffer claim!
    const TelemetrySnapshot& getLatestTelemetry() const noexcept {
        int s = sharedSnapIdx.load(std::memory_order_acquire);
        if (s & 0x4) {
            int prev = sharedSnapIdx.exchange(frontSnapIdx, std::memory_order_acq_rel);
            frontSnapIdx = prev & 0x3;
        }
        return snapshots[frontSnapIdx];
    }

    bool start(const CpuTopologyInfo& topo) {
        if (running.load()) return true;
        topoInfo = topo;
        running.store(true);
        workerThread = std::thread([this]() { audioPhysicsThreadMain(); });
        return true;
    }

    void stop() {
        running.store(false);
        if (workerThread.joinable()) workerThread.join();
    }

    // Drain any recorded audio frames to an open binary WAV file stream (called on UI thread)
    void drainRecordingToStream(std::ofstream& out) {
        uint64_t rp = recReadPos.load(std::memory_order_relaxed);
        uint64_t wp = recWritePos.load(std::memory_order_acquire);
        while (rp < wp) {
            size_t idx = static_cast<size_t>(rp & (REC_RING_CAP - 1));
            int16_t sL = static_cast<int16_t>(std::clamp(recBufL[idx], -1.0f, 1.0f) * 32767.0f);
            int16_t sR = static_cast<int16_t>(std::clamp(recBufR[idx], -1.0f, 1.0f) * 32767.0f);
            int16_t pair[2] = { sL, sR };
            out.write(reinterpret_cast<const char*>(pair), 4);
            rp++;
        }
        recReadPos.store(rp, std::memory_order_release);
    }

    // Wait-free RT control mailbox pull (engine switch applied BEFORE reset edges so switch+stopped-reset works!)
    void pullControlsFromMailbox(SimControls& ctrl) noexcept {
        int s = sharedCtrlIdx.load(std::memory_order_acquire);
        if (s & 0x4) {
            int prev = sharedCtrlIdx.exchange(rtCtrlIdx, std::memory_order_acq_rel);
            rtCtrlIdx = prev & 0x3;
            bool kSweep = ctrl.triggerDynoSweep;
            bool kClear = ctrl.clearDynoCurve;
            bool kAutoS = ctrl.triggerAutoDrive;
            bool kAutoE = ctrl.stopAutoDrive;
            bool kGrind = ctrl.triggerShiftGrind;
            bool kClick = ctrl.triggerShiftClick;
            ctrl = ctrlSlots[rtCtrlIdx];
            ctrl.triggerDynoSweep  = kSweep;
            ctrl.clearDynoCurve    = kClear;
            ctrl.triggerAutoDrive  = kAutoS;
            ctrl.stopAutoDrive     = kAutoE;
            ctrl.triggerShiftGrind = kGrind;
            ctrl.triggerShiftClick = kClick;
        }
        uint32_t edges = pendingEdges.exchange(0u, std::memory_order_acq_rel);
        bool engineChanged = (ctrl.engineId != sim.cfg.id);
        if (engineChanged) {
            bool startRun = !(edges & EDGE_RESET_STOPPED);
            sim.selectEngine(ctrl.engineId, startRun);
            edges &= ~(EDGE_RESET_RUN | EDGE_RESET_STOPPED);
        }
        if (edges) {
            if (edges & EDGE_DYNO_SWEEP)    ctrl.triggerDynoSweep = true;
            if (edges & EDGE_CLEAR_DYNO)    ctrl.clearDynoCurve = true;
            if (edges & EDGE_AUTO_START)    ctrl.triggerAutoDrive = true;
            if (edges & EDGE_AUTO_STOP)     ctrl.stopAutoDrive = true;
            if (edges & EDGE_SHIFT_GRIND)   ctrl.triggerShiftGrind = true;
            if (edges & EDGE_SHIFT_CLICK)   ctrl.triggerShiftClick = true;
            if (edges & EDGE_RESET_RUN)     sim.reset(true);
            else if (edges & EDGE_RESET_STOPPED) sim.reset(false);
        }
    }

    // Step one output frame at arbitrary device sample rate (44.1 / 48 / 96 / 192 kHz)
    // Clears one-shot triggers strictly INSIDE the 48 kHz physics step (0% drop on 96/192 kHz DACs!).
    inline void stepDeviceFrame(
        SimControls& ctrl, uint32_t sr, double stepRatio,
        double& resampleFrac, float& prevL, float& prevR, float& curL, float& curR,
        float& outL, float& outR
    ) noexcept {
        if (sr == 48000) {
            sim.stepAudioFrame48k(ctrl, outL, outR);
            clearOneShots(ctrl);
        } else {
            resampleFrac += stepRatio;
            while (resampleFrac >= 1.0) {
                resampleFrac -= 1.0;
                prevL = curL; prevR = curR;
                sim.stepAudioFrame48k(ctrl, curL, curR);
                clearOneShots(ctrl);
            }
            float alpha = static_cast<float>(resampleFrac);
            outL = prevL + alpha * (curL - prevL);
            outR = prevR + alpha * (curR - prevR);
        }
    }

    // Overflow-guarded SPSC WAV recording push
    inline void pushRecordingFrame(float outL, float outR) noexcept {
        if (recording.load(std::memory_order_relaxed)) {
            uint64_t wp = recWritePos.load(std::memory_order_relaxed);
            uint64_t rp = recReadPos.load(std::memory_order_acquire);
            if ((wp - rp) < REC_RING_CAP) {
                size_t rIdx = static_cast<size_t>(wp & (REC_RING_CAP - 1));
                recBufL[rIdx] = outL;
                recBufR[rIdx] = outR;
                recWritePos.store(wp + 1, std::memory_order_release);
                recordedFrames.fetch_add(1, std::memory_order_relaxed);
            } else {
                recDroppedFrames.fetch_add(1, std::memory_order_relaxed);
            }
        }
    }

    // Wait-free RT telemetry publish (Audio -> UI)
    inline void publishTelemetrySnapshot(const SimControls& c, double cpuLoad) noexcept {
        sim.fillTelemetry(snapshots[backSnapIdx], c, cpuLoad);
        int prev = sharedSnapIdx.exchange(backSnapIdx | 0x4, std::memory_order_acq_rel);
        backSnapIdx = prev & 0x3;
    }

private:
    CpuTopologyInfo topoInfo{};
    std::atomic<bool> running{false};
    std::thread workerThread;

    static inline void clearOneShots(SimControls& c) noexcept {
        c.triggerDynoSweep = false;
        c.clearDynoCurve = false;
        c.triggerAutoDrive = false;
        c.stopAutoDrive = false;
        c.triggerShiftGrind = false;
        c.triggerShiftClick = false;
    }

    void audioPhysicsThreadMain() {
        pinCurrentThreadToPCore(topoInfo, 0, true);
#if defined(__x86_64__) || defined(_M_X64) || defined(__SSE2__)
        // Mandatory RT-DSP hygiene: flush subnormal/denormal floats in hardware (prevents +15-20% idle CPU spikes!)
        _MM_SET_FLUSH_ZERO_MODE(_MM_FLUSH_ZERO_ON);
        _MM_SET_DENORMALS_ZERO_MODE(_MM_DENORMALS_ZERO_ON);
#endif
        CoInitializeEx(nullptr, COINIT_MULTITHREADED);

        IMMDeviceEnumerator* pEnum = nullptr;
        IMMDevice* pDevice = nullptr;
        IAudioClient* pClient = nullptr;
        IAudioRenderClient* pRender = nullptr;
        WAVEFORMATEX* pwfx = nullptr;
        HANDLE hEvent = CreateEventW(nullptr, FALSE, FALSE, nullptr);

        bool wasapiOk = false;
        uint32_t sr = 48000;
        uint32_t ch = 2;
        bool isFloat = true;
        uint32_t bufFrames = 480;

        HRESULT hr = CoCreateInstance(__uuidof(MMDeviceEnumerator), nullptr, CLSCTX_ALL,
                                      __uuidof(IMMDeviceEnumerator), (void**)&pEnum);
        if (SUCCEEDED(hr) && pEnum) {
            hr = pEnum->GetDefaultAudioEndpoint(eRender, eConsole, &pDevice);
            if (SUCCEEDED(hr) && pDevice) {
                hr = pDevice->Activate(__uuidof(IAudioClient), CLSCTX_ALL, nullptr, (void**)&pClient);
                if (SUCCEEDED(hr) && pClient) {
                    hr = pClient->GetMixFormat(&pwfx);
                    if (SUCCEEDED(hr) && pwfx) {
                        sr = pwfx->nSamplesPerSec;
                        ch = pwfx->nChannels;
                        isFloat = (pwfx->wFormatTag == WAVE_FORMAT_IEEE_FLOAT);
                        if (pwfx->wFormatTag == WAVE_FORMAT_EXTENSIBLE) {
                            auto* ext = reinterpret_cast<WAVEFORMATEXTENSIBLE*>(pwfx);
                            isFloat = (IsEqualGUID(ext->SubFormat, KSDATAFORMAT_SUBTYPE_IEEE_FLOAT) != 0);
                        }
                        REFERENCE_TIME defPeriod = 0, minPeriod = 0;
                        pClient->GetDevicePeriod(&defPeriod, &minPeriod);
                        REFERENCE_TIME reqDuration = std::max<REFERENCE_TIME>(defPeriod * 2, 160000);
                        hr = pClient->Initialize(AUDCLNT_SHAREMODE_SHARED,
                                                 AUDCLNT_STREAMFLAGS_EVENTCALLBACK,
                                                 reqDuration, 0, pwfx, nullptr);
                        if (SUCCEEDED(hr)) {
                            pClient->SetEventHandle(hEvent);
                            pClient->GetBufferSize(&bufFrames);
                            hr = pClient->GetService(__uuidof(IAudioRenderClient), (void**)&pRender);
                            if (SUCCEEDED(hr) && pRender) {
                                BYTE* pData = nullptr;
                                if (SUCCEEDED(pRender->GetBuffer(bufFrames, &pData))) {
                                    std::memset(pData, 0, bufFrames * pwfx->nBlockAlign);
                                    pRender->ReleaseBuffer(bufFrames, 0);
                                }
                                hr = pClient->Start();
                                if (SUCCEEDED(hr)) {
                                    wasapiOk = true;
                                    deviceSampleRate.store(sr);
                                    bufferFrames.store(bufFrames);
                                    audioReady.store(true);
                                    deviceStatus.store("WASAPI Active", std::memory_order_release);
                                }
                            }
                        }
                    }
                }
            }
        }

        double stepRatio = 48000.0 / static_cast<double>(sr);
        double resampleFrac = 0.0;
        float prevL = 0.0f, prevR = 0.0f;
        float curL = 0.0f, curR = 0.0f;
        double cpuLoadSmooth = 0.0;
        bool streamPrimed = false;
        SimControls ctrl{};

        auto publishTelemetry = [&](const SimControls& c, double cpuLoad) noexcept {
            sim.fillTelemetry(snapshots[backSnapIdx], c, cpuLoad);
            int prev = sharedSnapIdx.exchange(backSnapIdx | 0x4, std::memory_order_acq_rel);
            backSnapIdx = prev & 0x3;
        };

        auto pullControls = [&]() noexcept {
            pullControlsFromMailbox(ctrl);
        };

        while (running.load(std::memory_order_relaxed)) {
            pullControls();

            if (wasapiOk) {
                DWORD waitRes = WaitForSingleObject(hEvent, 40);
                if (waitRes != WAIT_OBJECT_0 && waitRes != WAIT_TIMEOUT) continue;

                UINT32 padding = 0;
                if (FAILED(pClient->GetCurrentPadding(&padding))) continue;
                if (streamPrimed && (waitRes == WAIT_TIMEOUT || padding == 0)) {
                    underrunCount.fetch_add(1, std::memory_order_relaxed);
                }
                UINT32 framesToWrite = bufFrames - padding;
                if (framesToWrite == 0) continue;

                BYTE* pData = nullptr;
                if (SUCCEEDED(pRender->GetBuffer(framesToWrite, &pData))) {
                    auto tStart = std::chrono::steady_clock::now();

                    for (UINT32 f = 0; f < framesToWrite; ++f) {
                        float outL = 0.0f, outR = 0.0f;
                        stepDeviceFrame(ctrl, sr, stepRatio, resampleFrac, prevL, prevR, curL, curR, outL, outR);
                        scopeRing.push(outL, outR);
                        pushRecordingFrame(outL, outR);

                        if (isFloat) {
                            float* dst = reinterpret_cast<float*>(pData) + f * ch;
                            dst[0] = outL;
                            if (ch >= 2) dst[1] = outR;
                            for (uint32_t c = 2; c < ch; ++c) dst[c] = 0.0f;
                        } else {
                            int16_t* dst = reinterpret_cast<int16_t*>(pData) + f * ch;
                            dst[0] = static_cast<int16_t>(std::clamp(outL, -1.0f, 1.0f) * 32767.0f);
                            if (ch >= 2) dst[1] = static_cast<int16_t>(std::clamp(outR, -1.0f, 1.0f) * 32767.0f);
                            for (uint32_t c = 2; c < ch; ++c) dst[c] = 0;
                        }
                    }

                    pRender->ReleaseBuffer(framesToWrite, 0);
                    streamPrimed = true;

                    auto tEnd = std::chrono::steady_clock::now();
                    double workSec = std::chrono::duration<double>(tEnd - tStart).count();
                    double quantumSec = static_cast<double>(framesToWrite) / static_cast<double>(sr);
                    double loadPct = 100.0 * workSec / std::max(quantumSec, 1e-6);
                    cpuLoadSmooth += 0.15 * (loadPct - cpuLoadSmooth);

                    publishTelemetry(ctrl, cpuLoadSmooth);
                }
            } else {
                auto tStart = std::chrono::steady_clock::now();
                for (int f = 0; f < 480; ++f) {
                    float l, r;
                    sim.stepAudioFrame48k(ctrl, l, r);
                    clearOneShots(ctrl);
                    scopeRing.push(l, r);
                    pushRecordingFrame(l, r);
                }
                auto tEnd = std::chrono::steady_clock::now();
                double workSec = std::chrono::duration<double>(tEnd - tStart).count();
                cpuLoadSmooth += 0.15 * (100.0 * workSec / 0.010 - cpuLoadSmooth);
                publishTelemetry(ctrl, cpuLoadSmooth);
                Sleep(8);
            }
        }

        if (pClient) { pClient->Stop(); pClient->Release(); }
        if (pRender) pRender->Release();
        if (pwfx) CoTaskMemFree(pwfx);
        if (pDevice) pDevice->Release();
        if (pEnum) pEnum->Release();
        if (hEvent) CloseHandle(hEvent);
        CoUninitialize();
    }
};

} // namespace gt3
