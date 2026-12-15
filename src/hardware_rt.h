#pragma once
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <avrt.h>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace gt3 {

struct CpuTopologyInfo {
    int totalLogical = 0;
    int pCoreCount = 0;
    int eCoreCount = 0;
    std::vector<uint64_t> pCoreAffinityMasks; // one mask per physical P-core (primary thread)
    std::string cpuBrand;
};

// Dynamically discover Meteor Lake (or any hybrid x86) P-core vs E-core topology via Win32 API
inline CpuTopologyInfo detectCpuTopology() {
    CpuTopologyInfo info{};
    DWORD len = 0;
    GetLogicalProcessorInformationEx(RelationProcessorCore, nullptr, &len);
    if (len > 0) {
        std::vector<uint8_t> buf(len);
        if (GetLogicalProcessorInformationEx(RelationProcessorCore,
            reinterpret_cast<PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX>(buf.data()), &len)) {
            struct CoreRec { uint8_t eff; uint64_t mask; };
            std::vector<CoreRec> cores;
            uint8_t maxEff = 0;
            DWORD off = 0;
            while (off < len) {
                auto* rec = reinterpret_cast<PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX>(buf.data() + off);
                if (rec->Relationship == RelationProcessorCore) {
                    uint8_t eff = rec->Processor.EfficiencyClass;
                    uint64_t mask = static_cast<uint64_t>(rec->Processor.GroupMask[0].Mask);
                    maxEff = std::max(maxEff, eff);
                    cores.push_back({ eff, mask });
                    // Count logical CPUs in mask
                    uint64_t m = mask;
                    while (m) { info.totalLogical += static_cast<int>(m & 1ULL); m >>= 1; }
                }
                off += rec->Size;
            }
            for (const auto& c : cores) {
                if (c.eff == maxEff) {
                    info.pCoreCount++;
                    // Isolate primary logical thread of this P-core (lowest set bit)
                    uint64_t firstBit = c.mask & (~c.mask + 1ULL);
                    info.pCoreAffinityMasks.push_back(firstBit);
                } else {
                    info.eCoreCount++;
                }
            }
        }
    }
    if (info.pCoreAffinityMasks.empty()) {
        info.pCoreAffinityMasks.push_back(1ULL);
        info.pCoreCount = 1;
    }
    return info;
}

// Pin current thread to the requested physical Performance Core (0 = Physics/Audio, 1 = D3D11 Render)
inline bool pinCurrentThreadToPCore(const CpuTopologyInfo& topo, int pCoreIdx, bool enableProAudioMMCSS) {
    if (!topo.pCoreAffinityMasks.empty()) {
        uint64_t mask = topo.pCoreAffinityMasks[pCoreIdx % topo.pCoreAffinityMasks.size()];
        SetThreadAffinityMask(GetCurrentThread(), static_cast<DWORD_PTR>(mask));
    }
    if (enableProAudioMMCSS) {
        DWORD taskIdx = 0;
        HANDLE hTask = AvSetMmThreadCharacteristicsW(L"Pro Audio", &taskIdx);
        if (hTask) {
            AvSetMmThreadPriority(hTask, AVRT_PRIORITY_CRITICAL);
        } else {
            SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
        }
        return true;
    } else {
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);
        return true;
    }
}

// Lock-free Single-Producer Single-Consumer ring buffer for Audio Oscilloscope & Live FFT
template <size_t CAPACITY>
class AudioScopeRing {
    static_assert((CAPACITY & (CAPACITY - 1)) == 0, "CAPACITY must be a power of 2");
    // A paused reader can be lapped. Publish one atomic mono value per
    // slot so even a concurrent overwrite is a valid C++ read.
    static_assert(std::atomic<float>::is_always_lock_free);
    std::atomic<float> mono[CAPACITY]{};
    std::atomic<uint64_t> writePos{0};

public:
    inline void push(float l, float r) noexcept {
        uint64_t wp = writePos.load(std::memory_order_relaxed);
        size_t idx = static_cast<size_t>(wp & (CAPACITY - 1));
        mono[idx].store(0.5f*(l+r),std::memory_order_relaxed);
        writePos.store(wp + 1, std::memory_order_release);
    }

    // Copy latest `count` mono samples for UI Oscilloscope & FFT
    void copyLatestMono(float* dst, size_t count) const noexcept {
        uint64_t wp = writePos.load(std::memory_order_acquire);
        size_t available = std::min<size_t>(wp,std::min(count,CAPACITY));
        std::fill_n(dst,count-available,0.f);
        dst+=count-available;
        count=available;
        uint64_t start=wp-count;
        for (size_t i = 0; i < count; ++i) {
            size_t idx = static_cast<size_t>((start + i) & (CAPACITY - 1));
            dst[i] = mono[idx].load(std::memory_order_relaxed);
        }
    }
};

// Fast in-place Radix-2 FFT for real-time 2048-pt Acoustic Spectrum Display (on Render Thread)
inline void computeMagnitudeSpectrumDB(const float* samples, float* outDb, int N) noexcept {
    if (N<2 || N>2048 || (N&(N-1))) return;
    alignas(32) float re[2048];
    alignas(32) float im[2048];

    const float invNm1 = 1.0f / static_cast<float>(N - 1);
    for (int i = 0; i < N; ++i) {
        // Hann window
        float w = 0.5f * (1.0f - std::cos(6.28318530718f * i * invNm1));
        re[i] = samples[i] * w;
        im[i] = 0.0f;
    }

    // Bit-reversal permutation
    for (int i = 1, j = 0; i < N; ++i) {
        int bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            std::swap(re[i], re[j]);
            std::swap(im[i], im[j]);
        }
    }

    // Cooley-Tukey butterflies
    for (int len = 2; len <= N; len <<= 1) {
        float ang = -6.28318530718f / static_cast<float>(len);
        float wlenRe = std::cos(ang);
        float wlenIm = std::sin(ang);
        int half = len >> 1;
        for (int i = 0; i < N; i += len) {
            float wRe = 1.0f, wIm = 0.0f;
            for (int j = 0; j < half; ++j) {
                int i1 = i + j;
                int i2 = i1 + half;
                float uRe = re[i1], uIm = im[i1];
                float vRe = re[i2] * wRe - im[i2] * wIm;
                float vIm = re[i2] * wIm + im[i2] * wRe;
                re[i1] = uRe + vRe; im[i1] = uIm + vIm;
                re[i2] = uRe - vRe; im[i2] = uIm - vIm;
                float nwRe = wRe * wlenRe - wIm * wlenIm;
                wIm = wRe * wlenIm + wIm * wlenRe;
                wRe = nwRe;
            }
        }
    }

    const float invN = 2.0f / static_cast<float>(N);
    for (int k = 0; k < N / 2; ++k) {
        float mag = std::sqrt(re[k] * re[k] + im[k] * im[k]) * invN;
        outDb[k] = 20.0f * std::log10(mag + 1e-6f);
    }
}

} // namespace gt3
