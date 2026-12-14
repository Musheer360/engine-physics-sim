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
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "engine_physics.h"
#include "hardware_rt.h"

namespace gt3 {

// ============================================================================
// Native Windows WASAPI Real-Time Audio + 96 kHz Physics Engine Host
// Runs pinned to Physical P-Core 0 with Windows MMCSS "Pro Audio" priority!
// ============================================================================
class WasapiPhysicsAudioHost {
public:
    GT3EngineSimulator sim;
    AudioScopeRing<8192> scopeRing;

    // Triple-buffered lock-free TelemetrySnapshot (Physics -> GPU Render)
    TelemetrySnapshot snapshots[3]{};
    std::atomic<int> latestSnapIdx{0};

    // Atomic/mutex-light control snapshot (UI -> Physics, copied once per ~10ms audio quantum)
    std::mutex ctrlMutex;
    SimControls pendingCtrl{};
    bool pendingReset = false;
    bool pendingStartRunning = true;

    // Live Recording Ring (lock-free Audio -> UI disk writer)
    std::atomic<bool> recording{false};
    std::atomic<uint64_t> recordedFrames{0};
    std::atomic<bool> audioReady{false};
    std::atomic<uint32_t> deviceSampleRate{48000};
    std::atomic<uint32_t> bufferFrames{480};
    std::atomic<uint64_t> underrunCount{0};
    std::string deviceStatus = "Initializing WASAPI...";

    // SPSC ring for optional WAV recording (drained by UI thread)
    static constexpr size_t REC_RING_CAP = 65536;
    float recBufL[REC_RING_CAP]{};
    float recBufR[REC_RING_CAP]{};
    std::atomic<uint64_t> recWritePos{0};
    std::atomic<uint64_t> recReadPos{0};

    WasapiPhysicsAudioHost() = default;
    ~WasapiPhysicsAudioHost() { stop(); }

    void setControls(const SimControls& c) {
        std::lock_guard<std::mutex> lk(ctrlMutex);
        bool keepSweep = pendingCtrl.triggerDynoSweep || c.triggerDynoSweep;
        bool keepClear = pendingCtrl.clearDynoCurve || c.clearDynoCurve;
        bool keepAutoStart = pendingCtrl.triggerAutoDrive || c.triggerAutoDrive;
        bool keepAutoStop  = pendingCtrl.stopAutoDrive || c.stopAutoDrive;
        bool keepGrind = pendingCtrl.triggerShiftGrind || c.triggerShiftGrind;
        bool keepClick = pendingCtrl.triggerShiftClick || c.triggerShiftClick;
        pendingCtrl = c;
        pendingCtrl.triggerDynoSweep = keepSweep;
        pendingCtrl.clearDynoCurve = keepClear;
        pendingCtrl.triggerAutoDrive = keepAutoStart;
        pendingCtrl.stopAutoDrive = keepAutoStop;
        pendingCtrl.triggerShiftGrind = keepGrind;
        pendingCtrl.triggerShiftClick = keepClick;
    }

    void requestReset(bool startRunning) {
        std::lock_guard<std::mutex> lk(ctrlMutex);
        pendingReset = true;
        pendingStartRunning = startRunning;
    }

    const TelemetrySnapshot& getLatestTelemetry() const noexcept {
        return snapshots[latestSnapIdx.load(std::memory_order_acquire)];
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

private:
    CpuTopologyInfo topoInfo{};
    std::atomic<bool> running{false};
    std::thread workerThread;

    void audioPhysicsThreadMain() {
        // Pin strictly to Performance Core 0 + Pro Audio MMCSS real-time priority!
        pinCurrentThreadToPCore(topoInfo, 0, true);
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
                        // Request crisp ~15 ms shared buffer (zero crackles even under heavy GPU shader activity)
                        REFERENCE_TIME reqDuration = std::max<REFERENCE_TIME>(defPeriod * 2, 160000);
                        hr = pClient->Initialize(AUDCLNT_SHAREMODE_SHARED,
                                                 AUDCLNT_STREAMFLAGS_EVENTCALLBACK,
                                                 reqDuration, 0, pwfx, nullptr);
                        if (SUCCEEDED(hr)) {
                            pClient->SetEventHandle(hEvent);
                            pClient->GetBufferSize(&bufFrames);
                            hr = pClient->GetService(__uuidof(IAudioRenderClient), (void**)&pRender);
                            if (SUCCEEDED(hr) && pRender) {
                                // Pre-fill silence to prevent startup glitch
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
                                    deviceStatus = "WASAPI Active";
                                }
                            }
                        }
                    }
                }
            }
        }

        // Resampler accumulator if endpoint is not 48000 Hz (e.g., 44100 Hz Bluetooth device)
        double stepRatio = 48000.0 / static_cast<double>(sr);
        double resampleFrac = 0.0;
        float prevL = 0.0f, prevR = 0.0f;
        float curL = 0.0f, curR = 0.0f;
        int writeSnapSlot = 1;
        double cpuLoadSmooth = 0.0;

        while (running.load(std::memory_order_relaxed)) {
            SimControls ctrl{};
            bool doReset = false;
            bool doStartRun = true;
            {
                std::lock_guard<std::mutex> lk(ctrlMutex);
                ctrl = pendingCtrl;
                // Consume one-shot triggers
                pendingCtrl.triggerDynoSweep = false;
                pendingCtrl.clearDynoCurve = false;
                pendingCtrl.triggerAutoDrive = false;
                pendingCtrl.stopAutoDrive = false;
                pendingCtrl.triggerShiftGrind = false;
                pendingCtrl.triggerShiftClick = false;
                if (pendingReset) {
                    doReset = true;
                    doStartRun = pendingStartRunning;
                    pendingReset = false;
                }
            }
            if (doReset) sim.reset(doStartRun);
            if (ctrl.engineId != sim.cfg.id) {
                sim.selectEngine(ctrl.engineId, true);
            }

            if (wasapiOk) {
                DWORD waitRes = WaitForSingleObject(hEvent, 40);
                if (waitRes != WAIT_OBJECT_0 && waitRes != WAIT_TIMEOUT) continue;

                UINT32 padding = 0;
                if (FAILED(pClient->GetCurrentPadding(&padding))) continue;
                UINT32 framesToWrite = bufFrames - padding;
                if (framesToWrite == 0) continue;

                BYTE* pData = nullptr;
                if (SUCCEEDED(pRender->GetBuffer(framesToWrite, &pData))) {
                    auto tStart = std::chrono::steady_clock::now();

                    for (UINT32 f = 0; f < framesToWrite; ++f) {
                        float outL = 0.0f, outR = 0.0f;
                        if (sr == 48000) {
                            sim.stepAudioFrame48k(ctrl, outL, outR);
                        } else {
                            // Linear interpolation resampler from 48 kHz physics audio to endpoint rate
                            resampleFrac += stepRatio;
                            while (resampleFrac >= 1.0) {
                                resampleFrac -= 1.0;
                                prevL = curL; prevR = curR;
                                sim.stepAudioFrame48k(ctrl, curL, curR);
                            }
                            float alpha = static_cast<float>(resampleFrac);
                            outL = prevL + alpha * (curL - prevL);
                            outR = prevR + alpha * (curR - prevR);
                        }
                        // Clear one-shot edge triggers after first audio frame of quantum
                        ctrl.triggerDynoSweep = false;
                        ctrl.clearDynoCurve = false;
                        ctrl.triggerAutoDrive = false;
                        ctrl.stopAutoDrive = false;
                        ctrl.triggerShiftGrind = false;
                        ctrl.triggerShiftClick = false;

                        // Push to lock-free oscilloscope & live FFT ring
                        scopeRing.push(outL, outR);

                        // Optional WAV recording push
                        if (recording.load(std::memory_order_relaxed)) {
                            uint64_t wp = recWritePos.load(std::memory_order_relaxed);
                            size_t rIdx = static_cast<size_t>(wp & (REC_RING_CAP - 1));
                            recBufL[rIdx] = outL;
                            recBufR[rIdx] = outR;
                            recWritePos.store(wp + 1, std::memory_order_release);
                            recordedFrames.fetch_add(1, std::memory_order_relaxed);
                        }

                        // Write to WASAPI hardware buffer (IEEE Float32 or PCM16)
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

                    auto tEnd = std::chrono::steady_clock::now();
                    double workSec = std::chrono::duration<double>(tEnd - tStart).count();
                    double quantumSec = static_cast<double>(framesToWrite) / static_cast<double>(sr);
                    double loadPct = 100.0 * workSec / std::max(quantumSec, 1e-6);
                    cpuLoadSmooth += 0.15 * (loadPct - cpuLoadSmooth);

                    // Publish lock-free telemetry snapshot for GPU renderer
                    sim.fillTelemetry(snapshots[writeSnapSlot], ctrl, cpuLoadSmooth);
                    int prevPublished = latestSnapIdx.exchange(writeSnapSlot, std::memory_order_release);
                    writeSnapSlot = (writeSnapSlot + 1) % 3;
                    if (writeSnapSlot == prevPublished) writeSnapSlot = (writeSnapSlot + 1) % 3;
                }
            } else {
                // Headless/no-audio-device fallback: still step real-time physics at 48 kHz in 10ms quanta!
                auto tStart = std::chrono::steady_clock::now();
                for (int f = 0; f < 480; ++f) {
                    float l, r;
                    sim.stepAudioFrame48k(ctrl, l, r);
                    ctrl.triggerDynoSweep = false;
                    ctrl.clearDynoCurve = false;
                    ctrl.triggerAutoDrive = false;
                    ctrl.stopAutoDrive = false;
                    ctrl.triggerShiftGrind = false;
                    ctrl.triggerShiftClick = false;
                    scopeRing.push(l, r);
                }
                auto tEnd = std::chrono::steady_clock::now();
                double workSec = std::chrono::duration<double>(tEnd - tStart).count();
                cpuLoadSmooth += 0.15 * (100.0 * workSec / 0.010 - cpuLoadSmooth);
                sim.fillTelemetry(snapshots[writeSnapSlot], ctrl, cpuLoadSmooth);
                latestSnapIdx.exchange(writeSnapSlot, std::memory_order_release);
                writeSnapSlot = (writeSnapSlot + 1) % 3;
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
