#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace gravity::dsp
{

struct WaveSample
{
    float l = 0.0f;
    float r = 0.0f;
    float chirp = 0.0f;
};

class StereoWaveFifo
{
public:
    static constexpr size_t kCapacity = 1024U;
    static constexpr size_t kMask = kCapacity - 1U;

    void reset() noexcept
    {
        writePos.store (0U, std::memory_order_relaxed);
        readPos.store (0U, std::memory_order_relaxed);
    }

    bool push (WaveSample s) noexcept
    {
        const uint32_t w = writePos.load (std::memory_order_relaxed);
        const uint32_t next = (w + 1U) & static_cast<uint32_t> (kMask);
        if (next == readPos.load (std::memory_order_acquire))
            return false;

        ring[static_cast<size_t> (w)] = s;
        writePos.store (next, std::memory_order_release);
        return true;
    }

    size_t pop (WaveSample* dst, size_t maxCount) noexcept
    {
        if (dst == nullptr || maxCount == 0U)
            return 0U;

        uint32_t r = readPos.load (std::memory_order_relaxed);
        const uint32_t w = writePos.load (std::memory_order_acquire);

        size_t count = 0U;
        while (r != w && count < maxCount)
        {
            dst[count++] = ring[static_cast<size_t> (r)];
            r = (r + 1U) & static_cast<uint32_t> (kMask);
        }

        if (count > 0U)
            readPos.store (r, std::memory_order_release);

        return count;
    }

private:
    std::array<WaveSample, kCapacity> ring {};
    std::atomic<uint32_t> writePos { 0U };
    std::atomic<uint32_t> readPos { 0U };
};

struct AtomicPhysicsTelemetry
{
    std::atomic<float> inputRmsL { 0.0f };
    std::atomic<float> inputRmsR { 0.0f };
    std::atomic<float> stereoDiff { 0.0f };

    std::atomic<float> dilationWellNorm { 0.0f };
    std::atomic<float> dilationDragNorm { 0.0f };
    std::atomic<float> dilationStretchNorm { 0.0f };
    std::atomic<bool> dilationFrozen { false };

    std::atomic<float> stiffnessAlpha { 0.0f };
    std::atomic<float> stiffnessShock { 0.0f };

    std::atomic<float> inspiralPhase { 0.0f };
    std::atomic<float> inspiralPitchNorm { 0.0f };
    std::atomic<float> inspiralAmpNorm { 0.0f };
    std::atomic<float> inspiralStrain { 0.0f };

    std::atomic<float> memoryL { 0.0f };
    std::atomic<float> memoryR { 0.0f };
    std::atomic<float> memoryAvg { 0.0f };

    std::atomic<bool> ligoActive { false };
    std::atomic<bool> sidechainActive { false };
    std::atomic<bool> offlineActive { false };
    std::atomic<uint32_t> resetPulseCount { 0U };

    void reset() noexcept
    {
        inputRmsL.store (0.0f, std::memory_order_relaxed);
        inputRmsR.store (0.0f, std::memory_order_relaxed);
        stereoDiff.store (0.0f, std::memory_order_relaxed);
        dilationWellNorm.store (0.0f, std::memory_order_relaxed);
        dilationDragNorm.store (0.0f, std::memory_order_relaxed);
        dilationStretchNorm.store (0.0f, std::memory_order_relaxed);
        dilationFrozen.store (false, std::memory_order_relaxed);
        stiffnessAlpha.store (0.0f, std::memory_order_relaxed);
        stiffnessShock.store (0.0f, std::memory_order_relaxed);
        inspiralPhase.store (0.0f, std::memory_order_relaxed);
        inspiralPitchNorm.store (0.0f, std::memory_order_relaxed);
        inspiralAmpNorm.store (0.0f, std::memory_order_relaxed);
        inspiralStrain.store (0.0f, std::memory_order_relaxed);
        memoryL.store (0.0f, std::memory_order_relaxed);
        memoryR.store (0.0f, std::memory_order_relaxed);
        memoryAvg.store (0.0f, std::memory_order_relaxed);
        ligoActive.store (false, std::memory_order_relaxed);
        sidechainActive.store (false, std::memory_order_relaxed);
        offlineActive.store (false, std::memory_order_relaxed);
    }
};

struct TelemetryBridge
{
    StereoWaveFifo waveFifo;
    AtomicPhysicsTelemetry metrics;

    void reset() noexcept
    {
        waveFifo.reset();
        metrics.reset();
    }
};

} // namespace gravity::dsp
